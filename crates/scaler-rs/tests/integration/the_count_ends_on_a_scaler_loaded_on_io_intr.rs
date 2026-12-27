//! devScalerAsyn has no `get_ioint_info` and calls `callbackRequest` itself
//! when the count is done (devScalerAsyn.c:391-402): `scanAdd` makes a scaler
//! loaded on `I/O Intr` Passive, and its count ends as any other's.

use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{DbLinkType, DevSup, Dset, ScanType};
use epics_base_rs::types::EpicsValue;
use scaler_rs::device_support::scaler_asyn::ScalerAsynDeviceSupport;
use scaler_rs::device_support::scaler_soft::SoftScalerDriver;

/// `scalerSupport.dbd`'s `device(scaler,INST_IO,devScalerAsyn,"Asyn Scaler")`.
static ASYN_SCALER: DevSup = DevSup {
    name: "devScalerAsyn",
    choice: "Asyn Scaler",
    link_type: DbLinkType::InstIo,
    dset: Dset::new(7, &[2, 4, 5, 6], false),
};

#[epics_base_rs::epics_test]
async fn the_count_ends_on_a_scaler_loaded_on_io_intr() {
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
    field(SCAN, "I/O Intr")
}"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    db.scan_control().run();
    assert_eq!(
        db.get_record("SC").unwrap().read().common.scan,
        ScanType::Passive
    );

    db.put_record_field_from_ca_no_notify("SC", "CNT", EpicsValue::Short(1))
        .await
        .unwrap();
    let cnt = || db.get_pv("SC.CNT").unwrap().to_f64().unwrap();
    assert_eq!(cnt(), 1.0, "counting");

    // the preset of channel 1: FREQ times TP
    let counts = slot.lock().unwrap().take().unwrap();
    counts.lock().unwrap()[0] = 10_000_000;
    while cnt() != 0.0 {
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
}
