//! PVA tells its clients the type of the value a PV holds, which one that is
//! `typed_by_ca` may change with each value: no server driver opens a channel
//! on it. One that is not keeps its type through every post.
#![cfg(feature = "client")]

use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::pv::ProcessVariable;
use epics_base_rs::types::EpicsValue;
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
use epics_pva_rs::pvdata::{PvField, ScalarValue};
use fact_budget::FACT_BUDGET;

use crate::a_pv_s_end_ends_its_channels::Driver;

const POSTS: i64 = 100;

fn value_of(field: &PvField) -> ScalarValue {
    let PvField::Structure(nt) = field else {
        panic!("not a structure: {field:?}");
    };
    match nt.get_field("value") {
        Some(PvField::Scalar(value)) => value.clone(),
        other => panic!("not a scalar: {other:?}"),
    }
}

#[epics_macros_rs::epics_test]
async fn a_pv_s_posts_keep_its_type_and_one_typed_by_ca_has_no_channel() {
    for &driver in Driver::ALL {
        let int = |name| ProcessVariable::new(name, EpicsValue::Int64(0));
        let db = Arc::new(PvDatabase::new());
        db.add_simple_pv(int("CA").typed_by_ca()).expect("CA");
        let pv = db.add_simple_pv(int("BOTH")).expect("BOTH");
        db.add_simple_pv(int("NEXT")).expect("NEXT");
        let server = driver.serve(&db);
        let client = PvaClient::builder()
            .server_addr(server.addr)
            .timeout(FACT_BUDGET)
            .build();
        let (tx, mut seen) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let mask = MonitorEventMask {
            mask_connected: true,
            mask_disconnected: false,
        };
        let monitor = client.pvmonitor_events("BOTH", None, mask, move |event| {
            let _ = tx.send(match event {
                MonitorEvent::Data { value, .. } => Ok(value_of(&value)),
                other => Err(format!("{other:?}")),
            });
        });
        let ops = async {
            assert_eq!(
                seen.recv().await,
                Some(Ok(ScalarValue::Long(0))),
                "{driver:?}"
            );
            for n in 1..=POSTS {
                pv.set(EpicsValue::Double(n as f64 + 0.7))
                    .expect("a number");
            }
            // Posts a slow client did not take in time are one update.
            loop {
                match seen.recv().await {
                    Some(Ok(ScalarValue::Long(POSTS))) => break,
                    Some(Ok(ScalarValue::Long(_))) => {}
                    other => panic!("{driver:?}: {other:?}"),
                }
            }
            // Each step of the GET of CA would come before the same step of
            // the one of NEXT.
            let refused = client.pvget("CA");
            let served = async {
                let got = client.pvget("NEXT").await.expect("GET");
                assert_eq!(value_of(&got), ScalarValue::Long(0), "{driver:?}");
            };
            tokio::select! {
                biased;
                got = refused => panic!("{driver:?}: a GET of CA ended: {got:?}"),
                () = served => {}
            }
        };
        epics_base_rs::runtime::task::timeout(FACT_BUDGET, async {
            tokio::select! {
                end = monitor => panic!("{driver:?}: the monitor ended: {end:?}"),
                () = ops => {}
            }
        })
        .await
        .unwrap_or_else(|_| panic!("{driver:?}: not done"));
    }
}
