//! `NDArrayBase.template`'s AcquireBusy, which holds a put-callback on Acquire,
//! ends once Acquire and AcquireBusyCB both read 0. A driver posts the two in
//! one order; their records may process in either, and the 1 of AcquireBusyCB
//! may pass unseen.
#![cfg(feature = "ioc")]

use std::collections::HashMap;
use std::sync::Arc;

use asyn_rs::adapter::register_asyn_device_support_for_builder;
use epics_base_rs::runtime::task::{self, timeout};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::busy::BusyRecord;
use epics_base_rs::types::EpicsValue;
use fact_budget::FACT_BUDGET;

/// The template with the two records of the driver's parameters fed by hand.
const BY_HAND: &str = r#"
record(bo, "T:R:Acquire") { field(DTYP, "Soft Channel") field(OUT, "") }
record(bi, "T:R:AcquireBusyCB") { field(DTYP, "Soft Channel") field(INP, "") field(SCAN, "Passive") }
"#;

struct Rig(Arc<PvDatabase>);

impl Rig {
    async fn new() -> Self {
        let macros: HashMap<String, String> = [("P", "T:"), ("R", "R:"), ("PORT", "PORT")]
            .into_iter()
            .map(|(k, v)| (k.into(), v.into()))
            .collect();
        let ioc = register_asyn_device_support_for_builder(IocBuilder::new())
            .register_record_type("busy", || Box::new(BusyRecord::default()))
            .db_string(include_str!("../../db/NDArrayBase.template"), &macros)
            .unwrap()
            .db_string(BY_HAND, &HashMap::new())
            .unwrap()
            .build_ioc()
            .await
            .expect("iocBuild");
        let rig = Rig(Arc::clone(ioc.database()));
        assert!(ioc.run().await, "iocRun");
        rig
    }

    fn get(&self, field: &str) -> f64 {
        let v = self.0.get_pv(format!("T:R:{field}")).unwrap();
        v.to_f64().unwrap()
    }

    async fn put(&self, record: &str, value: i32) {
        let name = format!("T:R:{record}");
        self.0
            .put_record_field_from_ca(&name, "VAL", EpicsValue::Long(value))
            .await
            .unwrap();
    }

    async fn until(&self, field: &str, value: f64) {
        let seen = async {
            while self.get(field) != value {
                task::yield_now().await;
            }
        };
        timeout(FACT_BUDGET, seen)
            .await
            .unwrap_or_else(|_| panic!("{field} is {}, not {value}", self.get(field)));
    }

    /// AcquireBusy still 1 after the pass a change of `trigger` to 0 started,
    /// and after one more.
    async fn still_busy_after(&self, trigger: &str) {
        self.until(trigger, 0.0).await;
        self.0.process_record("T:R:ClearAcquireBusy").await.unwrap();
        assert_eq!(self.get("AcquireBusy"), 1.0);
    }
}

#[epics_base_rs::epics_test]
async fn the_driver_s_0_processed_before_acquire_s_own_leaves_it_busy() {
    let rig = Rig::new().await;
    rig.put("Acquire", 1).await;
    rig.put("AcquireBusyCB", 1).await;
    rig.until("ClearAcquireBusy.A", 1.0).await;
    rig.put("AcquireBusyCB", 0).await;
    rig.still_busy_after("ClearAcquireBusy.A").await;
    rig.put("Acquire", 0).await;
    rig.until("AcquireBusy", 0.0).await;
}

#[epics_base_rs::epics_test]
async fn plugins_at_work_after_acquire_ended_leave_it_busy() {
    let rig = Rig::new().await;
    rig.put("Acquire", 1).await;
    rig.put("AcquireBusyCB", 1).await;
    rig.until("ClearAcquireBusy.B", 1.0).await;
    rig.put("Acquire", 0).await;
    rig.still_busy_after("ClearAcquireBusy.B").await;
    rig.put("AcquireBusyCB", 0).await;
    rig.until("AcquireBusy", 0.0).await;
}

#[epics_base_rs::epics_test]
async fn it_ends_though_no_pass_saw_the_driver_s_1() {
    let rig = Rig::new().await;
    rig.put("Acquire", 1).await;
    assert_eq!(rig.get("AcquireBusy"), 1.0);
    rig.put("Acquire", 0).await;
    rig.until("AcquireBusy", 0.0).await;
}
