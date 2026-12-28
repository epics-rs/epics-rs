//! `CacheAction::Disconnect` disconnects a cached channel's operations and
//! lets them run again on a new channel.
//!
//! pvxs `ContextImpl::cacheClean` with `Disconnect` erases the cache entry
//! and runs `trash->disconnect(trash)` (`client.cpp:1339-1372`), the same
//! `Channel::disconnect` a lost circuit runs: every op goes back to pending
//! through its `disconnected` (`client.cpp:198-203`; a monitor queues a
//! `Disconnect` event, `clientmon.cpp:391-428`) and the channel re-searches,
//! or reconnects to its forced server (`client.cpp:205-226`). The op's
//! `shared_ptr<Channel>` keeps that uncached channel alive, so a monitor
//! resumes on it.

#![cfg(tokio_backend)]
#![cfg(feature = "client")]

use std::sync::Arc;

use epics_pva_rs::client::PvaClient;
use epics_pva_rs::client_native::CacheAction;
use epics_pva_rs::client_native::ops_v2::MonitorConnEvent;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;

const NAME: &str = "B77:PV";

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

fn value_of(v: &PvField) -> Option<f64> {
    let PvField::Structure(s) = v else {
        return None;
    };
    s.fields.iter().find_map(|(n, f)| match (n.as_str(), f) {
        ("value", PvField::Scalar(ScalarValue::Double(d))) => Some(*d),
        _ => None,
    })
}

#[derive(Debug)]
enum Ev {
    Conn(MonitorConnEvent),
    Value(f64),
}

async fn next(
    rx: &mut epics_base_rs::runtime::sync::mpsc::UnboundedReceiver<Ev>,
    what: &str,
) -> Ev {
    tokio::time::timeout(FACT_BUDGET, rx.recv())
        .await
        .unwrap_or_else(|_| panic!("timed out waiting for {what}"))
        .unwrap_or_else(|| panic!("the event channel closed before {what}"))
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_monitor_runs_again_after_its_channel_is_disconnected_from_the_cache() {
    let pv = SharedPV::build_mailbox();
    pv.open(nt_double_desc(), nt_double(1.0))
        .expect("SharedPV must open");
    let source = SharedSource::new();
    source.add(NAME, pv.clone());
    let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
    let client = PvaClient::builder()
        .server_addr(server.tcp_addr())
        .timeout(FACT_BUDGET)
        .build();

    let (tx, mut rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let tx_conn = tx.clone();
    let handle = client
        .pvmonitor_handle(
            NAME,
            move |_desc, v| {
                if let Some(d) = value_of(v) {
                    let _ = tx.send(Ev::Value(d));
                }
            },
            move |ev| {
                let _ = tx_conn.send(Ev::Conn(ev));
            },
        )
        .await
        .expect("monitor must start");

    // Connected, the INIT reply and the initial value.
    let (mut connected, mut initialized, mut first) = (false, false, false);
    while !(connected && initialized && first) {
        match next(&mut rx, "the initial Connected and value").await {
            Ev::Conn(MonitorConnEvent::Connected { .. }) => connected = true,
            Ev::Conn(MonitorConnEvent::Initialized { .. }) => initialized = true,
            Ev::Value(1.0) => first = true,
            other => panic!("before the cache clear: {other:?}"),
        }
    }

    client
        .cache_clear_action(NAME, CacheAction::Disconnect)
        .await;

    let mut events = Vec::new();
    let deadline = epics_base_rs::runtime::task::deadline_from_now(FACT_BUDGET);
    let reconnected = loop {
        match tokio::time::timeout_at(deadline, rx.recv()).await {
            Ok(Some(Ev::Conn(MonitorConnEvent::Connected { .. }))) => break true,
            Ok(Some(ev)) => events.push(ev),
            Ok(None) | Err(_) => break false,
        }
    };
    assert!(
        reconnected && !handle.is_done(),
        "after CacheAction::Disconnect the monitor did not connect again (handle done: {}); \
         pvxs cacheClean runs Channel::disconnect, which puts the op back to pending and \
         re-searches (client.cpp:1339-1372, 198-226). Events after the clear: {events:?}",
        handle.is_done()
    );

    pv.try_post(nt_double(2.0));
    loop {
        match next(&mut rx, "the value posted after the reconnect").await {
            Ev::Value(2.0) => break,
            _ => continue,
        }
    }
}
