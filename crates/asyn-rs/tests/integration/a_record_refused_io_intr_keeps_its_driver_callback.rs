//! The time-series and octet-output dsets have no `get_ioint_info`, so
//! `scanAdd` makes a record of theirs loaded on `I/O Intr` Passive. Their
//! driver callback is not `scanAdd`'s: a time series registers its own when
//! armed (devAsynXXXTimeSeries.h), an `asyn:READBACK` output at init
//! (devAsynOctet.c:517), and each processes the record in every SCAN.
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

/// `port` with an I32 and an MSG parameter, and `records` built on it.
async fn build(port: &str, records: &str) -> (Arc<PvDatabase>, PortRuntimeHandle) {
    let db = Arc::new(PvDatabase::new());
    let mut base = PortDriverBase::new(
        port,
        1,
        PortFlags::default(),
        InterfaceMask::DRV_USER | InterfaceMask::INT32 | InterfaceMask::OCTET,
        InterfaceMask::INT32 | InterfaceMask::OCTET,
    );
    base.create_param("I32", ParamType::Int32).unwrap();
    base.create_param("MSG", ParamType::Octet).unwrap();
    let (runtime, _actor) =
        create_port_runtime_unclaimed(Device { base }, RuntimeConfig::default()).unwrap();
    asyn_rs::registry::register_port(
        port,
        runtime.port_handle().clone(),
        db.scan_control().interrupt_gate(),
    )
    .unwrap();
    let (db, _) = asyn_rs::adapter::register_asyn_device_support_for_builder(IocBuilder::new())
        .with_database(db)
        .db_string(records, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.scan_control().run();
    (db, runtime)
}

async fn fire(runtime: &PortRuntimeHandle, reason: usize, value: ParamValue) {
    let update = ParamSetValue::Value {
        reason,
        addr: 0,
        value,
    };
    runtime
        .port_handle()
        .set_params_and_notify(0, vec![update])
        .await
        .unwrap();
}

/// `pv` once it reads `want`, or what it read at the deadline.
async fn settled(db: &PvDatabase, pv: &str, want: &EpicsValue) -> EpicsValue {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    loop {
        let value = db.get_pv(pv).unwrap();
        if value == *want || Instant::now() >= deadline {
            return value;
        }
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
}

fn scan(db: &PvDatabase, record: &str) -> ScanType {
    db.get_record(record).unwrap().read().common.scan
}

#[epics_base_rs::epics_test]
async fn a_time_series_completes() {
    let (db, runtime) = build(
        "IOINTR_TS",
        r#"record(waveform, "TS") {
    field(DTYP, "asynInt32TimeSeries")
    field(INP,  "@asyn(IOINTR_TS,0,1)I32")
    field(FTVL, "LONG")
    field(NELM, "2")
    field(SCAN, "I/O Intr")
}"#,
    )
    .await;
    assert_eq!(scan(&db, "TS"), ScanType::Passive);
    db.put_record_field_from_ca("TS", "RARM", EpicsValue::Short(1))
        .await
        .unwrap();
    assert_eq!(db.get_pv("TS.BUSY").unwrap(), EpicsValue::Short(1));

    fire(&runtime, 0, ParamValue::Int32(3)).await;
    fire(&runtime, 0, ParamValue::Int32(4)).await;
    let done = EpicsValue::Short(0);
    assert_eq!(settled(&db, "TS.BUSY", &done).await, done);
    assert_eq!(
        db.get_pv("TS").unwrap(),
        EpicsValue::LongArray(vec![3, 4].into())
    );
}

#[epics_base_rs::epics_test]
async fn an_octet_output_follows_the_driver() {
    let (db, runtime) = build(
        "IOINTR_OCT",
        r#"record(stringout, "SO") {
    field(DTYP, "asynOctetWrite")
    field(OUT,  "@asyn(IOINTR_OCT,0,1)MSG")
    field(SCAN, "I/O Intr")
    info(asyn:READBACK, "1")
}"#,
    )
    .await;
    assert_eq!(scan(&db, "SO"), ScanType::Passive);

    fire(&runtime, 1, ParamValue::Octet(b"driver"[..].into())).await;
    let driver = EpicsValue::String("driver".into());
    assert_eq!(settled(&db, "SO", &driver).await, driver);
}
