//! A PVA gateway's held upstream channel and the downstream channels open on
//! it. p4p closes every downstream channel of an upstream that disconnects
//! (`pvxs_gw.cpp:111-123`) and its sweep keeps an upstream a downstream
//! channel still holds (`pvxs_gw.cpp:919`).
#![cfg(all(feature = "pva-gateway", tokio_backend))]

use std::net::SocketAddr;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::sync::mpsc::{UnboundedReceiver, UnboundedSender};
use epics_base_rs::runtime::task::Period;
use epics_bridge_rs::pva_gateway::{PvaGateway, PvaGatewayConfig};
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::client_native::context::ConnectHandle;
use epics_pva_rs::client_native::ops_v2::MonitorEvent;
use epics_pva_rs::error::PvaError;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;

fn reactor() -> epics_base_rs::runtime::task::Reactor {
    epics_base_rs::runtime::task::Reactor::current().expect("in an executor")
}

fn upstream(name: &str) -> (PvaServer, SocketAddr) {
    upstream_of(name, 1.0)
}

fn double(value: f64) -> PvField {
    let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
    s.set("value", PvField::Scalar(ScalarValue::Double(value)));
    PvField::Structure(s)
}

/// An NTScalar double PV at `value`.
fn double_pv(value: f64) -> SharedPV {
    let pv = SharedPV::new();
    pv.open(
        FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        },
        double(value),
    )
    .unwrap();
    pv
}

/// An upstream serving `name` at `value`.
fn upstream_of(name: &str, value: f64) -> (PvaServer, SocketAddr) {
    let source = SharedSource::new();
    source.add(name, double_pv(value));
    let server = PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).unwrap();
    let addr = server.tcp_addr();
    (server, addr)
}

fn client(addr: SocketAddr) -> PvaClient {
    PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build()
}

fn gateway(upstream: Arc<PvaClient>, cleanup: Duration) -> (PvaGateway, PvaClient) {
    let cfg = PvaGatewayConfig {
        upstream_client: Some(upstream),
        server_config: PvaServerConfig::isolated(),
        cleanup_interval: Period::new(cleanup).unwrap(),
        connect_timeout: Duration::from_secs(2),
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
    let gw = PvaGateway::start(&reactor(), cfg).expect("gateway");
    let ds = client(SocketAddr::from(([127, 0, 0, 1], gw.report().tcp_port)));
    (gw, ds)
}

/// A downstream connect on `name`, reporting each edge.
async fn watch(ds: &PvaClient, name: &str) -> (ConnectHandle, UnboundedReceiver<&'static str>) {
    let (tx, rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    (report(ds, name, tx, ("up", "down")).await, rx)
}

/// A downstream connect on `name` that sends `edges.0` to `tx` on each
/// connect and `edges.1` on each disconnect.
async fn report(
    ds: &PvaClient,
    name: &str,
    tx: UnboundedSender<&'static str>,
    edges: (&'static str, &'static str),
) -> ConnectHandle {
    let up = tx.clone();
    ds.connect(name)
        .on_connect(move || {
            let _ = up.send(edges.0);
        })
        .on_disconnect(move || {
            let _ = tx.send(edges.1);
        })
        .exec()
        .await
        .expect("exec")
}

/// Whether `want` arrives on `rx`.
async fn wait_for(rx: &mut UnboundedReceiver<&'static str>, want: &str) -> bool {
    tokio::time::timeout(FACT_BUDGET, async {
        while let Some(e) = rx.recv().await {
            if e == want {
                return;
            }
        }
    })
    .await
    .is_ok()
}

/// Until the gateway's cleaner has run `n` more times.
async fn cleaner_runs(gw: &PvaGateway, n: u64) {
    let target = gw.cache().cleaner_runs() + n;
    let deadline = epics_base_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    while gw.cache().cleaner_runs() < target {
        assert!(Instant::now() < deadline, "the cleaner stopped running");
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
}

fn pvlist(text: &str) -> Option<Arc<epics_bridge_rs::pvlist::PvList>> {
    Some(Arc::new(
        epics_bridge_rs::pvlist::parse_pvlist(text, epics_bridge_rs::pvlist::PvListSyntax::P4P)
            .expect("pvlist parses"),
    ))
}

fn created(us: &PvaServer) -> u64 {
    us.report()
        .peers
        .into_iter()
        .map(|(_, p)| p.channels_created)
        .sum()
}

/// p4p closes every downstream channel of an upstream that disconnects
/// (pvxs_gw.cpp:111-123); pva2pva fans DISCONNECTED out to them
/// (chancache.cpp:64-98). A downstream connect with no monitor must see it.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn rev_upstream_loss_reaches_a_downstream_connect() {
    let (us, us_addr) = upstream("REV:X");
    let (_gw, ds) = gateway(Arc::new(client(us_addr)), Duration::from_secs(60));
    let (_h, mut rx) = watch(&ds, "REV:X").await;
    assert!(
        wait_for(&mut rx, "up").await,
        "the downstream never connected"
    );
    us.stop();
    drop(us);
    assert!(
        wait_for(&mut rx, "down").await,
        "the downstream connect never saw the upstream go away"
    );
}

/// p4p keeps an upstream while a downstream channel references it
/// (pvxs_gw.cpp:915-917). Count upstream CREATE_CHANNELs across the
/// gateway's cleaner passes and the upstream client's own two-pass sweep of
/// an open downstream channel.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn rev_an_open_downstream_channel_keeps_its_upstream() {
    let (us, us_addr) = upstream("REV:Y");
    let up = Arc::new(client(us_addr));
    let (gw, ds) = gateway(up.clone(), Duration::from_secs(1));
    let (_h, mut rx) = watch(&ds, "REV:Y").await;
    assert!(
        wait_for(&mut rx, "up").await,
        "the downstream never connected"
    );
    ds.pvget("REV:Y").await.expect("first get");
    let first = created(&us);
    cleaner_runs(&gw, 3).await;
    // The upstream client's cleaner collects a channel on the second of its
    // passes that finds it unused (pvxs `cacheClean`).
    up.cache_clear("REV:Y").await;
    up.cache_clear("REV:Y").await;
    ds.pvget("REV:Y").await.expect("second get");
    assert_eq!(
        created(&us),
        first,
        "the upstream channel was recreated under an open downstream channel"
    );
}

/// admit_connection's doc: the held channel "is reachable by `:drop`/`:flush`".
/// An operator drop force-disconnects the downstream channel only while the
/// cache still has the entry.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn rev_an_open_downstream_channel_stays_reachable_by_drop() {
    let (_us, us_addr) = upstream("REV:Z");
    let (gw, ds) = gateway(Arc::new(client(us_addr)), Duration::from_secs(1));
    let (_h, mut rx) = watch(&ds, "REV:Z").await;
    assert!(
        wait_for(&mut rx, "up").await,
        "the downstream never connected"
    );
    assert!(
        gw.cache().drop_entry("REV:Z").await,
        "no entry right after connect"
    );
    assert!(
        wait_for(&mut rx, "down").await,
        "a drop right after connect never reached the downstream channel"
    );
    assert!(
        wait_for(&mut rx, "up").await,
        "the downstream never reconnected"
    );
    cleaner_runs(&gw, 3).await;
    assert!(
        gw.cache().drop_entry("REV:Z").await,
        "an operator drop no longer finds the open downstream channel's entry"
    );
    assert!(
        wait_for(&mut rx, "down").await,
        "an operator drop no longer reaches the open downstream channel"
    );
}

/// A downstream channel opened under an alias is one of its upstream's
/// channels, so an operator drop of that upstream closes it, as p4p's
/// `GWUpstream::dschans` holds the channel whatever name it was opened as.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_operator_drop_closes_a_channel_opened_under_an_alias() {
    let (_us, us_addr) = upstream("US:ALIASED");
    let (gw, ds) = gateway(Arc::new(client(us_addr)), Duration::from_secs(60));
    gw.source()
        .set_pvlist(pvlist(".* ALLOW\nGW:(.*) ALIAS US:\\1\n"));
    let (_h, mut rx) = watch(&ds, "GW:ALIASED").await;
    assert!(wait_for(&mut rx, "up").await, "the alias never connected");
    assert!(
        gw.cache().drop_entry("US:ALIASED").await,
        "no entry for the aliased upstream"
    );
    assert!(
        wait_for(&mut rx, "down").await,
        "an operator drop of the upstream left its alias open"
    );
}

/// A client of the two upstreams at `addrs`.
fn client_of(addrs: [SocketAddr; 2]) -> PvaClient {
    PvaClient::builder()
        .name_servers(addrs.to_vec())
        .addr_list(Vec::new())
        .auto_addr_list(false)
        .timeout(FACT_BUDGET)
        .build()
}

/// A monitor open on a name follows a pvlist reload that aliases it to
/// another upstream PV: its channel closes, and the client's next one is on
/// the new.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_monitor_follows_a_reload_that_aliases_its_name_elsewhere() {
    let (_old, old_addr) = upstream_of("US:OLD", 1.0);
    let (_new, new_addr) = upstream_of("US:NEW", 2.0);
    let (gw, ds) = gateway(
        Arc::new(client_of([old_addr, new_addr])),
        Duration::from_secs(60),
    );
    gw.source()
        .set_pvlist(pvlist(".* ALLOW\nGW:N ALIAS US:OLD\n"));
    let (tx, mut events) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let monitor = tokio::spawn(async move {
        ds.pvmonitor_events("GW:N", None, Default::default(), move |event| {
            let _ = tx.send(match &event {
                MonitorEvent::Data { value, .. } => format!("{:?}", value_of(value)),
                MonitorEvent::Disconnected => "disconnected".into(),
                other => format!("{other:?}"),
            });
        })
        .await
    });
    let mut next = async || {
        tokio::time::timeout(FACT_BUDGET, events.recv())
            .await
            .expect("no event")
            .expect("the monitor ended")
    };
    assert_eq!(next().await, "Some(1.0)");
    gw.source()
        .set_pvlist(pvlist(".* ALLOW\nGW:N ALIAS US:NEW\n"));
    assert_eq!(next().await, "disconnected");
    assert_eq!(next().await, "Some(2.0)");
    monitor.abort();
}

fn value_of(value: &PvField) -> Option<f64> {
    let PvField::Structure(s) = value else {
        return None;
    };
    match s.get_field("value")? {
        PvField::Scalar(ScalarValue::Double(v)) => Some(*v),
        _ => None,
    }
}

/// An NTScalar string PV at `value`.
fn text_pv(value: &str) -> SharedPV {
    let pv = SharedPV::new();
    let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
    s.set("value", PvField::Scalar(ScalarValue::String(value.into())));
    pv.open(
        FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::String))].into(),
        },
        PvField::Structure(s),
    )
    .unwrap();
    pv
}

/// A reload that aliases a name elsewhere while its channel waits for the old
/// upstream's type: a get, a monitor and a type query waiting then, and those
/// made later, all have the new upstream's type and value.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_reload_while_the_type_is_awaited_gives_the_new_upstreams() {
    let late = SharedPV::new();
    let source = SharedSource::new();
    source.add("US:OLD", late.clone());
    source.add("US:NEW", text_pv("new"));
    let us = PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).unwrap();
    let (gw, ds) = gateway(Arc::new(client(us.tcp_addr())), Duration::from_secs(60));
    gw.source().set_pvlist(pvlist("GW:N ALIAS US:OLD\n"));

    let (tx, mut first) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let monitoring = ds.clone();
    let monitor = tokio::spawn(async move {
        monitoring
            .pvmonitor_events("GW:N", None, Default::default(), move |event| {
                if let MonitorEvent::Data { value, .. } = event {
                    let _ = tx.send(format!("{value:?}"));
                }
            })
            .await
    });
    let getting = ds.clone();
    let get = tokio::spawn(async move { getting.pvget("GW:N").await });
    let asking = ds.clone();
    let info = tokio::spawn(async move { asking.pvinfo("GW:N").await });
    let deadline = epics_base_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    while created(&us) < 1 {
        assert!(Instant::now() < deadline, "nothing waits on the old PV");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }

    gw.source().set_pvlist(pvlist("GW:N ALIAS US:NEW\n"));
    let (_h, mut up) = watch(&ds, "GW:N").await;
    assert!(wait_for(&mut up, "up").await, "the name never came back");
    let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
    s.set("value", PvField::Scalar(ScalarValue::Double(1.0)));
    late.open(
        FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        },
        PvField::Structure(s),
    )
    .unwrap();

    let is_new = |what: &str, got: String| {
        assert!(got.contains("String"), "{what}: {got}");
        assert!(!got.contains("Double"), "{what}: {got}");
    };
    is_new(
        "the waiting get",
        format!("{:?}", get.await.unwrap().unwrap()),
    );
    is_new(
        "the waiting query",
        format!("{:?}", info.await.unwrap().unwrap()),
    );
    let value = tokio::time::timeout(FACT_BUDGET, first.recv())
        .await
        .expect("the waiting monitor got no value")
        .expect("the waiting monitor ended");
    is_new("the waiting monitor", value);
    monitor.abort();
    is_new(
        "a later get",
        format!("{:?}", ds.pvget("GW:N").await.unwrap()),
    );
    is_new(
        "a later query",
        format!("{:?}", ds.pvinfo("GW:N").await.unwrap()),
    );
}

/// The same wait on a name the reload takes away: refused then, and that on a
/// name still served goes on until the upstream has the type.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_reload_while_the_type_is_awaited_refuses_a_name_no_longer_served() {
    let source = SharedSource::new();
    let late = SharedPV::new();
    source.add("GOES", SharedPV::new());
    source.add("STAYS", late.clone());
    let us = PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).unwrap();
    let (gw, ds) = gateway(Arc::new(client(us.tcp_addr())), Duration::from_secs(60));
    gw.source().set_pvlist(pvlist(".* ALLOW\n"));
    let get = |pv: &'static str| {
        let ds = ds.clone();
        tokio::spawn(async move { ds.pvget(pv).await })
    };
    let (goes, stays) = (get("GOES"), get("STAYS"));
    let asked = || {
        let peers = us.report().peers.into_iter();
        let channels = peers.flat_map(|(_, p)| p.channels_detail);
        channels.filter(|channel| channel.rx > 0).count()
    };
    let deadline = epics_base_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    while asked() < 2 {
        assert!(Instant::now() < deadline, "the gets do not wait");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }

    gw.source().set_pvlist(pvlist(".* ALLOW\nGOES DENY\n"));
    let refused = tokio::time::timeout(FACT_BUDGET / 2, goes)
        .await
        .expect("the refusal arrives")
        .unwrap();
    assert!(
        matches!(refused, Err(PvaError::RemoteError(_))),
        "{refused:?}"
    );
    assert!(!stays.is_finished());
    late.open(
        FieldDesc::Scalar(ScalarType::Double),
        PvField::Scalar(ScalarValue::Double(1.0)),
    )
    .unwrap();
    stays.await.unwrap().expect("the type came");
}

/// Two peers open two names on two upstreams: the loss of the first upstream
/// closes the first peer's channel and leaves the second peer's, open on the
/// upstream still there.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn the_loss_of_one_upstream_closes_only_the_channels_open_on_it() {
    let (lost, lost_addr) = upstream("US:LOST");
    let (_kept, kept_addr) = upstream("US:KEPT");
    let up = client_of([lost_addr, kept_addr]);
    let (gw, first) = gateway(Arc::new(up), Duration::from_secs(1));
    let second = client(SocketAddr::from(([127, 0, 0, 1], gw.report().tcp_port)));
    gw.source()
        .set_pvlist(pvlist(".* ALLOW\nGW:(.*) ALIAS US:\\1\n"));
    let (_h1, mut first_rx) = watch(&first, "GW:LOST").await;
    assert!(
        wait_for(&mut first_rx, "up").await,
        "the first peer never connected"
    );
    let (second_tx, mut second_rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let _h2 = report(&second, "GW:KEPT", second_tx.clone(), ("up", "down")).await;
    assert!(
        wait_for(&mut second_rx, "up").await,
        "the second peer never connected"
    );

    lost.stop();
    drop(lost);
    assert!(
        wait_for(&mut first_rx, "down").await,
        "the lost upstream's downstream channel stayed open"
    );
    second
        .pvget("GW:KEPT")
        .await
        .expect("the second peer's get");
    cleaner_runs(&gw, 2).await;
    second
        .pvget("GW:KEPT")
        .await
        .expect("the second peer's get after the cleaner");
    // A close of the second peer's channel, sent with the first one or by a
    // cleaner pass, reaches its circuit ahead of the probe's channel, and the
    // client runs both edges on its one callback thread in that order.
    let _probe = report(&second, "US:KEPT", second_tx, ("probe", "probe lost")).await;
    fact_budget::barrier::until_async(
        "the loss of one upstream closed a channel open on the other",
        |e: &&str| *e == "down",
        |e: &&str| *e == "probe",
        async |remaining| {
            tokio::time::timeout(remaining, second_rx.recv())
                .await
                .ok()
                .flatten()
        },
    )
    .await;
}

/// Monitors of a fast upstream go on past a flush and a drop of their names:
/// each channel closes and its client opens it again, where a FINISH would
/// have ended the monitor for good.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_flushed_or_dropped_names_monitors_go_on() {
    const NAMES: usize = 40;
    const PEERS: usize = 10;
    let source = SharedSource::new();
    let name = |i: usize| format!("US:{i}");
    let pvs: Vec<SharedPV> = (0..NAMES)
        .map(|i| {
            let pv = double_pv(0.0);
            source.add(name(i), pv.clone());
            pv
        })
        .collect();
    let us = PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).unwrap();
    let (gw, _ds) = gateway(Arc::new(client(us.tcp_addr())), Duration::from_secs(60));
    let downstream = SocketAddr::from(([127, 0, 0, 1], gw.report().tcp_port));

    let (tx, mut seen) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let mut tasks = tokio::task::JoinSet::new();
    for peer in 0..PEERS {
        let ds = client(downstream);
        for i in 0..NAMES {
            let (ds, tx, at) = (ds.clone(), tx.clone(), peer * NAMES + i);
            tasks.spawn(async move {
                ds.pvmonitor_events(&name(i), None, Default::default(), move |event| {
                    let _ = tx.send(match event {
                        MonitorEvent::Data { value, .. } => (at, value_of(&value)),
                        MonitorEvent::Finished => (at, None),
                        _ => return,
                    });
                })
                .await
            });
        }
    }
    let posted = Arc::new(std::sync::atomic::AtomicU32::new(0));
    let posting = Arc::clone(&posted);
    tasks.spawn(async move {
        loop {
            let v = posting.fetch_add(1, std::sync::atomic::Ordering::SeqCst) + 1;
            for pv in &pvs {
                pv.try_post(double(f64::from(v)));
            }
            // not-a-wait: the upstream's pace.
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
    });

    let mut all_past = async |what: &str| {
        let after = f64::from(posted.load(std::sync::atomic::Ordering::SeqCst));
        let mut behind: std::collections::HashSet<usize> = (0..NAMES * PEERS).collect();
        tokio::time::timeout(FACT_BUDGET, async {
            while !behind.is_empty() {
                let (at, value) = seen.recv().await.expect("the monitors run");
                let value = value.unwrap_or_else(|| panic!("{what} finished monitor {at}"));
                if value > after {
                    behind.remove(&at);
                }
            }
        })
        .await
        .unwrap_or_else(|_| panic!("{} monitors got nothing after {what}", behind.len()));
    };
    all_past("the start").await;
    for _ in 0..3 {
        assert_eq!(gw.cache().flush().await, NAMES);
        all_past("a flush").await;
        for i in 0..NAMES {
            assert!(gw.cache().drop_entry(&name(i)).await);
        }
        all_past("a drop").await;
    }
}
