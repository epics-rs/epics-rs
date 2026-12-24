//! `deviceCallbackFunc` (scalerRecord.c:191-200) calls the record's
//! `process()` itself: `dbProcess`'s `DISA == DISV` test does not stand
//! before the done interrupt, only before the scans and the puts.

use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{DbLinkType, DevSup, Dset};
use epics_base_rs::types::EpicsValue;
use fact_budget::FACT_BUDGET;
use scaler_rs::device_support::scaler_asyn::ScalerAsynDeviceSupport;
use scaler_rs::device_support::scaler_soft::SoftScalerDriver;

static ASYN_SCALER: DevSup = DevSup {
    name: "devScalerAsyn",
    choice: "Asyn Scaler",
    link_type: DbLinkType::InstIo,
    dset: Dset::new(7, &[2, 4, 5, 6], false),
};

#[epics_base_rs::epics_test]
async fn the_done_interrupt_ends_a_count_while_disa_equals_disv() {
    let slot = Arc::new(Mutex::new(None));
    let made = slot.clone();
    let (name, factory) = scaler_rs::scaler_record_factory();
    let (db, _) = IocBuilder::new()
        .register_record_type(name, factory)
        .register_device_support("scaler", &ASYN_SCALER, move || {
            let driver = SoftScalerDriver::new(8);
            *made.lock().unwrap() = Some(driver.shared_counts());
            Box::new(ScalerAsynDeviceSupport::new(Box::new(driver)))
        })
        .db_string(
            r#"record(scaler, "SC") {
    field(DTYP, "Asyn Scaler")
    field(OUT,  "@asyn(S0 0 0)")
    field(FREQ, "10000000")
    field(TP,   "1")
    field(FLNK, "N")
}
record(calc, "N") { field(CALC, "VAL+1") }"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    db.scan_control().run();
    let get = |pv: &str| db.get_pv(pv).unwrap().to_f64().unwrap();

    db.put_record_field_from_ca_no_notify("SC", "CNT", EpicsValue::Short(1))
        .await
        .unwrap();
    db.put_record_field_from_ca_no_notify("SC", "DISA", EpicsValue::Short(1))
        .await
        .unwrap();
    let before = get("N");
    db.put_record_field_from_ca_no_notify("SC", "PROC", EpicsValue::Char(1))
        .await
        .unwrap();
    assert_eq!((get("SC.CNT"), get("N")), (1.0, before), "PROC is disabled");

    // the preset of channel 1: FREQ times TP
    let counts = slot.lock().unwrap().take().unwrap();
    counts.lock().unwrap()[0] = 10_000_000;
    let ended = async {
        while (get("SC.CNT"), get("N")) != (0.0, before + 1.0) {
            epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
        }
    };
    epics_base_rs::runtime::task::timeout(FACT_BUDGET, ended)
        .await
        .expect("the done interrupt ends the count");
}
