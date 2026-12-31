//! A `dbnd` filter on a group's monitor drops the update of one member and
//! passes the next, of another: the client is sent both, as the group was at
//! the one that passed.
#![cfg(feature = "qsrv")]

// RTEMS-EXEC-MODEL-ALLOW(1): checked - this runs under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.

use std::net::Ipv4Addr;
use std::sync::Arc;

use epics_base_rs::runtime::task::Reactor;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ai::AiRecord;
use epics_base_rs::types::EpicsValue;
use epics_bridge_rs::qsrv::{BridgeProvider, QsrvPvStore};
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
use epics_pva_rs::pv_request::PvRequestBuilder;
use epics_pva_rs::pvdata::{PvField, ScalarValue};
use epics_pva_rs::server_native::blocking::BlockingPvaServer;
use epics_pva_rs::server_native::config::PvaServerConfig;
use fact_budget::FACT_BUDGET;
use parking_lot::Mutex;

const ROUNDS: i32 = 300;

fn told(value: &PvField) -> [f64; 3] {
    let PvField::Structure(value) = value else {
        panic!("a group's value is a structure");
    };
    ["value", "before", "after"].map(|m| match value.get_field(m) {
        Some(PvField::Scalar(ScalarValue::Double(v))) => *v,
        other => panic!("{m} is {other:?}"),
    })
}

#[tokio::test]
async fn a_member_whose_update_was_dropped_comes_with_the_next_that_passes() {
    let db = Arc::new(PvDatabase::new());
    for rec in ["DG:value", "DG:before", "DG:after"] {
        db.add_record(rec, Box::new(AiRecord::new(0.0)))
            .await
            .expect("record");
    }
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider
        .load_group_config(
            r#"{"DG:G": {
                "value": {"+channel": "DG:value.VAL", "+type": "plain"},
                "before": {"+channel": "DG:before.VAL", "+type": "plain"},
                "after": {"+channel": "DG:after.VAL", "+type": "plain"}
            }}"#,
        )
        .expect("group");
    provider.process_groups().await;
    let reactor = Reactor::current().expect("inside the test runtime");
    let server = Arc::new(
        BlockingPvaServer::bind(
            (Ipv4Addr::LOCALHOST, 0),
            Arc::new(QsrvPvStore::new(reactor.clone(), provider)),
            PvaServerConfig::isolated(),
        )
        .expect("server"),
    );
    let serving = server.clone();
    let thread = std::thread::spawn(move || serving.serve(&reactor, || true));
    let client = PvaClient::builder()
        .server_addr(server.local_addr().expect("addr"))
        .timeout(FACT_BUDGET)
        .build();
    let request = PvRequestBuilder::new()
        .record("queueSize", "8")
        .record("_filter", r#"{"dbnd":{"d":5}}"#)
        .build();
    let seen: Arc<Mutex<Vec<[f64; 3]>>> = Arc::default();
    let sink = seen.clone();
    let monitor = client.pvmonitor_events(
        "DG:G",
        Some(&request),
        MonitorEventMask::default(),
        move |event| {
            if let MonitorEvent::Data { value, .. } = event {
                sink.lock().push(told(&value));
            }
        },
    );
    let put = async |rec: &str, v: f64| {
        db.put_record_field_from_ca(rec, "VAL", EpicsValue::Double(v))
            .await
            .expect("put");
    };
    let rounds = async {
        while seen.lock().is_empty() {
            tokio::task::yield_now().await;
        }
        for n in 1..=ROUNDS {
            let (now, passes) = (f64::from(n), f64::from(10 * n));
            put("DG:before", now).await;
            put("DG:value", passes).await;
            put("DG:after", now).await;
            let passed = loop {
                let last = *seen.lock().last().expect("the first");
                if last[0] == passes {
                    break last;
                }
                tokio::task::yield_now().await;
            };
            let after = [now - 1.0, now];
            assert!(
                passed[1] == now && after.contains(&passed[2]),
                "round {n}: {passed:?}"
            );
        }
    };
    tokio::time::timeout(FACT_BUDGET, async {
        tokio::select! {
            end = monitor => panic!("monitor ended: {end:?}"),
            () = rounds => {}
        }
    })
    .await
    .expect("every round");
    server.shutdown();
    let _ = thread.join();
}
