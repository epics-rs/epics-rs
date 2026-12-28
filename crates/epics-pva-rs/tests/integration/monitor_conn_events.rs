//! The monitor-handle API's connection-state stream.
//!
//! **Invariant.** A monitor consumer MUST learn connection transitions from
//! the monitor's own event/state stream and MUST NOT infer them from the
//! subscription handle/future terminating.
//!
//! The handle loops (`op_monitor_handle`, `spawn_raw_frames_handle`)
//! re-subscribe INTERNALLY on `MonitorEnd::ConnectionLost`: announce, sleep
//! 200 ms, loop. So a dead upstream never makes the handle's task return, and
//! a consumer watching only the task reports a dead upstream as connected and
//! keeps serving its last value — measured on the RTEMS stage-5 target.
//!
//! These are the OWNER-path tests: with a real server dropped underneath a
//! real subscription, `MonitorConnEvent::Disconnected` must reach the
//! consumer **while the handle's task is still running** — that is exactly
//! the case termination-based inference cannot see.
//!
//! Reactor-dependent, and it is the RE-dial that needs the reactor: losing
//! the peer makes the client re-dial, and on the exec backend that runs on a
//! background-executor thread with no tokio reactor while `dial_pva`'s hosted
//! arm is still `tokio::net`. Gated out on the exec backend, same as
//! `upstream_death_disconnects_the_inp_monitor_link` in epics-bridge-rs.
#![cfg(tokio_backend)]
#![cfg(feature = "client")]

use std::sync::Arc;
use std::time::Duration;

use epics_pva_rs::client::PvaClient;
use epics_pva_rs::client_native::ops_v2::MonitorConnEvent;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};

fn nt_double(v: f64) -> PvField {
    PvField::Structure(PvStructure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(v)))],
    })
}

fn nt_double_desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    }
}

/// A one-PV isolated server plus a client pinned to it.
fn fixture(pv_name: &str) -> (PvaServer, PvaClient) {
    let pv = SharedPV::build_mailbox();
    pv.open(nt_double_desc(), nt_double(1.0))
        .expect("SharedPV must open");
    let source = SharedSource::new();
    source.add(pv_name, pv);
    let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
    let addr = server.tcp_addr();
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(fact_budget::FACT_BUDGET)
        .build();
    (server, client)
}

async fn next_event(
    rx: &mut epics_base_rs::runtime::sync::mpsc::UnboundedReceiver<MonitorConnEvent>,
    what: &str,
) -> MonitorConnEvent {
    tokio::time::timeout(fact_budget::FACT_BUDGET, rx.recv())
        .await
        .unwrap_or_else(|_| panic!("timed out waiting for {what}"))
        .unwrap_or_else(|| panic!("the connection-event channel closed before {what}"))
}

/// RAW-FRAMES handle (the gateway's path — doc §12.10's "the raw-frames
/// monitor path has no connection-state hook"): a dead upstream must reach
/// the consumer as `Disconnected` while the handle's task is still alive.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn raw_frames_handle_reports_upstream_loss_without_terminating() {
    let (server, client) = fixture("CONN:RAW:PV");
    let (tx, mut rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();

    let handle = client
        .pvmonitor_raw_frames_handle(
            "CONN:RAW:PV",
            |_desc, _body, _order| {},
            move |ev| {
                let _ = tx.send(ev);
            },
        )
        .await
        .expect("raw monitor must start");

    let first = next_event(&mut rx, "the initial Connected").await;
    assert!(
        matches!(first, MonitorConnEvent::Connected { .. }),
        "a live subscription announces Connected first, got {first:?}"
    );
    assert_eq!(
        next_event(&mut rx, "the INIT reply").await,
        MonitorConnEvent::Initialized {
            introspection: Arc::new(nt_double_desc())
        }
    );

    drop(server);

    let ev = next_event(&mut rx, "Disconnected after the upstream died").await;
    assert_eq!(
        ev,
        MonitorConnEvent::Disconnected,
        "a dead upstream must reach the consumer as a connection-state \
         transition, not as the handle terminating"
    );
    // The point of the whole change: the transition arrived and the loop is
    // STILL RUNNING (it re-subscribes internally). A consumer that waited on
    // `wait_terminal()` would still be waiting here, reporting the dead
    // upstream as connected.
    assert!(
        !handle.is_done(),
        "the handle's task must still be running when the disconnect is \
         reported — termination is not the disconnect signal"
    );
}

/// TYPED handle (`op_monitor_handle`): same invariant, same owner. Both
/// handle constructors drive one `ConnEventOwner`, so neither can drift into
/// having no connection-state hook.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn typed_handle_reports_upstream_loss_without_terminating() {
    let (server, client) = fixture("CONN:TYPED:PV");
    let (tx, mut rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();

    let handle = client
        .pvmonitor_handle(
            "CONN:TYPED:PV",
            |_desc, _value| {},
            move |ev| {
                let _ = tx.send(ev);
            },
        )
        .await
        .expect("typed monitor must start");

    let first = next_event(&mut rx, "the initial Connected").await;
    assert!(
        matches!(first, MonitorConnEvent::Connected { .. }),
        "a live subscription announces Connected first, got {first:?}"
    );
    assert_eq!(
        next_event(&mut rx, "the INIT reply").await,
        MonitorConnEvent::Initialized {
            introspection: Arc::new(nt_double_desc())
        }
    );

    drop(server);

    let ev = next_event(&mut rx, "Disconnected after the upstream died").await;
    assert_eq!(
        ev,
        MonitorConnEvent::Disconnected,
        "a dead upstream must reach the consumer as a connection-state \
         transition, not as the handle terminating"
    );
    assert!(
        !handle.is_done(),
        "the handle's task must still be running when the disconnect is \
         reported — termination is not the disconnect signal"
    );
}

/// Boundary, not narrative: `ConnEventOwner` emits at most ONE departure per
/// `Connected`. With the upstream gone the loop retries the dial forever
/// (500 ms cadence), and each failed dial is NOT a new outage — a consumer
/// that revokes its cache on every `Disconnected` must not be handed a storm
/// of them.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn one_departure_per_connect_no_disconnect_storm() {
    let (server, client) = fixture("CONN:ONCE:PV");
    let (tx, mut rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();

    let _handle = client
        .pvmonitor_raw_frames_handle(
            "CONN:ONCE:PV",
            |_desc, _body, _order| {},
            move |ev| {
                let _ = tx.send(ev);
            },
        )
        .await
        .expect("raw monitor must start");

    let first = next_event(&mut rx, "the initial Connected").await;
    assert!(matches!(first, MonitorConnEvent::Connected { .. }));
    assert_eq!(
        next_event(&mut rx, "the INIT reply").await,
        MonitorConnEvent::Initialized {
            introspection: Arc::new(nt_double_desc())
        }
    );

    drop(server);
    assert_eq!(
        next_event(&mut rx, "the single Disconnected").await,
        MonitorConnEvent::Disconnected
    );

    // Several dial-retry cycles' worth of quiet. No reconnect is possible
    // (the server is gone), so no further transition may be announced.
    let extra = tokio::time::timeout(Duration::from_millis(2500), rx.recv()).await;
    assert!(
        extra.is_err(),
        "one outage must announce exactly one departure; got a second \
         transition {extra:?} from failed dial retries"
    );
}

/// A server that refuses the INIT does not answer it as `Initialized`: the
/// subscription ends with its departure alone, as pvxs calls `onInit` only
/// for a successful INIT reply (`clientmon.cpp:627-650`).
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_refused_init_is_not_initialized() {
    let (_server, client) = fixture("CONN:REFUSED:PV");
    let (tx, mut rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let refused = epics_pva_rs::pv_request::PvRequestExpr::parse("record[_filter=notjson]")
        .expect("the request parses")
        .to_pv_field();

    let handle = client
        .pvmonitor_raw_frames_handle_with_request(
            "CONN:REFUSED:PV",
            refused,
            |_desc, _body, _order| {},
            move |ev| {
                let _ = tx.send(ev);
            },
        )
        .await
        .expect("raw monitor must start");

    let first = next_event(&mut rx, "the initial Connected").await;
    assert!(matches!(first, MonitorConnEvent::Connected { .. }));
    assert_eq!(
        next_event(&mut rx, "the departure of the refused monitor").await,
        MonitorConnEvent::Disconnected
    );
    let end = tokio::time::timeout(fact_budget::FACT_BUDGET, handle.wait_terminal())
        .await
        .expect("the refused monitor ends");
    assert!(
        matches!(
            end,
            epics_pva_rs::client_native::ops_v2::MonitorTermination::Failed(_)
        ),
        "{end:?}"
    );
}

/// `SharedSource::remove` disconnects a monitor of the name, which then
/// reaches the PV added under it next (pvxs `StaticSource::remove`,
/// `sharedpv.cpp:584-604`).
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_removed_shared_pv_lets_its_monitor_reach_the_next_one() {
    let open_pv = |v| {
        let pv = SharedPV::build_mailbox();
        pv.open(nt_double_desc(), nt_double(v))
            .expect("SharedPV must open");
        pv
    };
    let source = Arc::new(SharedSource::new());
    source.add("CONN:SWAP:PV", open_pv(1.0));
    let server = PvaServer::isolated(source.clone()).expect("test PVA server must start");
    let client = PvaClient::builder()
        .server_addr(server.tcp_addr())
        .timeout(fact_budget::FACT_BUDGET)
        .build();
    let (tx, mut rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let (value_tx, mut value_rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let _handle = client
        .pvmonitor_handle(
            "CONN:SWAP:PV",
            move |_desc, value| {
                let _ = value_tx.send(value.clone());
            },
            move |ev| {
                let _ = tx.send(ev);
            },
        )
        .await
        .expect("typed monitor must start");
    let mut next_value = async |what: &str| {
        tokio::time::timeout(fact_budget::FACT_BUDGET, value_rx.recv())
            .await
            .unwrap_or_else(|_| panic!("timed out waiting for {what}"))
            .expect("the monitor is held")
    };
    assert_eq!(next_value("the first PV's value").await, nt_double(1.0));

    source.remove("CONN:SWAP:PV").expect("the PV was served");
    while next_event(&mut rx, "Disconnected after the removal").await
        != MonitorConnEvent::Disconnected
    {}

    source.add("CONN:SWAP:PV", open_pv(2.0));
    assert_eq!(next_value("the second PV's value").await, nt_double(2.0));
}

/// One source on two servers: closing a PV added once both run disconnects
/// the channels of both.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn close_disconnects_the_channels_of_every_server_of_the_source() {
    let source = Arc::new(SharedSource::new());
    let servers =
        [(); 2].map(|()| PvaServer::isolated(source.clone()).expect("test PVA server must start"));
    let pv = SharedPV::build_mailbox();
    pv.open(nt_double_desc(), nt_double(1.0))
        .expect("SharedPV must open");
    source.add("CONN:TWO:PV", pv.clone());

    let mut watches = Vec::new();
    for server in &servers {
        let client = PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let (tx, mut edges) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let down = tx.clone();
        let watch = client
            .connect("CONN:TWO:PV")
            .on_connect(move || {
                let _ = tx.send(true);
            })
            .on_disconnect(move || {
                let _ = down.send(false);
            })
            .exec()
            .await
            .expect("connect must start");
        while !next_edge(&mut edges, "connect").await {}
        watches.push((client, watch, edges));
    }

    pv.close();
    for (_, _, edges) in &mut watches {
        assert!(!next_edge(edges, "disconnect after close()").await);
    }
}

async fn next_edge(
    rx: &mut epics_base_rs::runtime::sync::mpsc::UnboundedReceiver<bool>,
    what: &str,
) -> bool {
    tokio::time::timeout(fact_budget::FACT_BUDGET, rx.recv())
        .await
        .unwrap_or_else(|_| panic!("timed out waiting for {what}"))
        .expect("the watcher is held")
}
