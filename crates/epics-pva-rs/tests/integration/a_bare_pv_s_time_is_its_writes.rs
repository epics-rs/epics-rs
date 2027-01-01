//! Two GETs of a bare PV, a monitor opened between them and the write's own
//! update carry one time, on every server driver: no reader is given the time
//! of its reading.
#![cfg(feature = "client")]

use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::types::EpicsValue;
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
use epics_pva_rs::pvdata::PvField;
use fact_budget::FACT_BUDGET;
use futures_util::future::join_all;

use crate::a_pv_s_end_ends_its_channels::Driver;

const PV: &str = "BARE";

/// The value and the time of `update`.
fn read(update: &PvField) -> (String, String) {
    let PvField::Structure(top) = update else {
        panic!("{update:?}");
    };
    let member = |name| format!("{:?}", top.get_field(name).expect(name));
    (member("value"), member("timeStamp"))
}

async fn one_time_per_write(driver: Driver) {
    let db = Arc::new(PvDatabase::new());
    db.add_pv(PV, EpicsValue::Double(0.0)).await.expect("PV");
    let pv = db.find_pv(PV).expect("added");
    let server = driver.serve(&db);
    let client = PvaClient::builder()
        .server_addr(server.addr)
        .timeout(FACT_BUDGET)
        .build();
    let get = async || read(&client.pvget(PV).await.expect("GET"));
    let monitor = || {
        let (tx, seen) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let silent = MonitorEventMask {
            mask_connected: true,
            mask_disconnected: true,
        };
        let run = client.pvmonitor_events(PV, None, silent, move |event| {
            if let MonitorEvent::Data { value, .. } = event {
                let _ = tx.send(read(&value));
            }
        });
        (run, seen)
    };
    let (run, mut seen) = monitor();
    let ops = async {
        let created = seen.recv().await.expect("the first update");
        assert_eq!(get().await, created, "{driver:?}");
        pv.set(EpicsValue::Double(1.0)).expect("set");
        let update = seen.recv().await.expect("the write's update");
        assert_ne!(update, created, "{driver:?}");
        assert_eq!(get().await, update, "{driver:?}");
        let (late, mut late_seen) = monitor();
        tokio::select! {
            end = late => panic!("{driver:?}: the late monitor ended: {end:?}"),
            first = late_seen.recv() => assert_eq!(first, Some(update.clone()), "{driver:?}"),
        }
        assert_eq!(get().await, update, "{driver:?}");
    };
    epics_base_rs::runtime::task::timeout(FACT_BUDGET, async {
        tokio::select! {
            end = run => panic!("{driver:?}: the monitor ended: {end:?}"),
            () = ops => {}
        }
    })
    .await
    .unwrap_or_else(|_| panic!("{driver:?}: an answer did not come"));
}

#[epics_macros_rs::epics_test]
async fn on_every_driver() {
    join_all(Driver::ALL.iter().map(|&driver| one_time_per_write(driver))).await;
}
