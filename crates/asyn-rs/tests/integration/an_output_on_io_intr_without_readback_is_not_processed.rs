//! An asyn output on `SCAN "I/O Intr"` without `asyn:READBACK` is never
//! processed by a driver callback: C's interrupt callback requests
//! `outputCallback`, which only READBACK sets, and `callbackRequest` refuses
//! it (devAsynInt32.c:325-345, :607-614; callback.c:351-353). C prints the
//! refusal per callback; here it is printed once per record.
#![cfg(feature = "epics")]

use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use asyn_rs::param::{ParamType, ParamValue};
use asyn_rs::port::InterfaceMask;
use asyn_rs::port::{PortDriver, PortDriverBase, PortFlags};
use asyn_rs::request::ParamSetValue;
use asyn_rs::runtime::{PortRuntimeHandle, RuntimeConfig, create_port_runtime_unclaimed};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::ScanType;
use epics_base_rs::types::EpicsValue;
use epics_libcom_rs::runtime::log::ErrlogCapture;

struct Device {
    base: PortDriverBase,
}

impl PortDriver for Device {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
}

// I32 is undefined at init, so neither output reads a value then.
const RECORDS: &str = r#"
record(longout, "NORBK:OUT") { field(DTYP, "asynInt32") field(OUT, "@asyn(NORBK,0,1)I32") field(SCAN, "I/O Intr") field(VAL, "5") }
record(longout, "NORBK:RBK") { field(DTYP, "asynInt32") field(OUT, "@asyn(NORBK,0,1)I32") field(SCAN, "I/O Intr") field(VAL, "5") info(asyn:READBACK, "1") }
"#;

const REFUSAL: &str = "NORBK:OUT devAsynInt32::getIoIntInfo output record without asyn:READBACK";

fn port(db: &PvDatabase) -> PortRuntimeHandle {
    let mut base = PortDriverBase::new(
        "NORBK",
        1,
        PortFlags::default(),
        InterfaceMask::DRV_USER.or(InterfaceMask::INT32),
        InterfaceMask::INT32,
    );
    base.create_param("I32", ParamType::Int32).unwrap();
    let (runtime, _actor) =
        create_port_runtime_unclaimed(Device { base }, RuntimeConfig::default()).unwrap();
    asyn_rs::registry::register_port(
        "NORBK",
        runtime.port_handle().clone(),
        db.scan_control().interrupt_gate(),
    )
    .unwrap();
    runtime
}

async fn fire(runtime: &PortRuntimeHandle, value: i32) {
    let update = ParamSetValue::Value {
        reason: 0,
        addr: 0,
        value: ParamValue::Int32(value),
    };
    runtime
        .port_handle()
        .set_params_and_notify(0, vec![update])
        .await
        .unwrap();
}

/// Fires `value`, waits for the READBACK record to show it, then watches the
/// misused output for 200 ms and returns the values it showed.
async fn fire_and_watch(db: &PvDatabase, runtime: &PortRuntimeHandle, value: i32) -> Vec<i32> {
    fire(runtime, value).await;
    let get = |name: &str| match db.get_pv(name).unwrap() {
        EpicsValue::Long(v) => v,
        other => panic!("{name}: {other:?}"),
    };
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while get("NORBK:RBK") != value && Instant::now() < deadline {
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
    assert_eq!(get("NORBK:RBK"), value, "the READBACK output follows");
    let mut seen = Vec::new();
    for _ in 0..40 {
        seen.push(get("NORBK:OUT"));
        // absence-window: a refused output has no client, so nothing follows
        // its would-be process; each record's pump runs apart, so the
        // READBACK record's process orders nothing after it either.
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
    seen.dedup();
    seen
}

async fn put_scan(db: &PvDatabase, scan: &str) {
    db.put_record_field_from_ca("NORBK:OUT", "SCAN", EpicsValue::String(scan.into()))
        .await
        .unwrap();
}

fn refusals(errlog: &mut ErrlogCapture) -> usize {
    errlog.take().iter().filter(|l| l.contains(REFUSAL)).count()
}

#[epics_base_rs::epics_test]
async fn an_output_on_io_intr_without_readback_is_not_processed() {
    let mut errlog = ErrlogCapture::start();
    let db = Arc::new(PvDatabase::new());
    let runtime = port(&db);
    let (db, _) = asyn_rs::adapter::register_asyn_device_support_for_builder(IocBuilder::new())
        .with_database(db)
        .db_string(RECORDS, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    db.scan_control().run();

    assert_eq!(fire_and_watch(&db, &runtime, 7).await, [5]);
    assert_eq!(refusals(&mut errlog), 1, "refused once, at scanAdd");
    assert_eq!(
        db.get_record("NORBK:OUT").unwrap().read().common.scan,
        ScanType::IoIntr,
        "C keeps the record on I/O Intr"
    );

    // scanDelete then scanAdd asks getIoIntInfo again.
    put_scan(&db, "Passive").await;
    put_scan(&db, "I/O Intr").await;
    assert_eq!(fire_and_watch(&db, &runtime, 9).await, [5]);
    assert_eq!(refusals(&mut errlog), 0, "once per record");
}
