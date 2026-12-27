//! An asyn record whose `registerInterrupts` fails ends up Passive. C
//! `getIoIntInfo` returns -1 (asynRecord.c:590-591) and `scanAdd` sets
//! `precord->scan = menuScanPassive` (dbScan.c:286-288), whether the record
//! loaded with `SCAN="I/O Intr"` (iocInit's `buildScanLists`) or an operator
//! puts it there later. The refusal is either the port's: no interrupt source
//! on the interface (`getInterruptPvt`), or the record's: "No asynInt32
//! interface".
//!
//! A put that changes what the record is registered for ends at Passive as well
//! (`cancelIOInterruptScan`, asynRecord.c:794-806), and nothing of the old
//! registration outlives it.
#![cfg(feature = "epics")]

use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use asyn_rs::asyn_record::AsynRecord;
use asyn_rs::interfaces::InterfaceType;
use asyn_rs::interrupt::InterruptValue;
use asyn_rs::param::{ParamType, ParamValue};
use asyn_rs::port::InterfaceMask;
use asyn_rs::port::{PortDriver, PortDriverBase, PortFlags};
use asyn_rs::runtime::{PortRuntimeHandle, RuntimeConfig, create_port_runtime_unclaimed};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::ScanType;
use epics_base_rs::types::EpicsValue;

const READ: i32 = 42;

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

fn port(
    name: &str,
    interfaces: InterfaceMask,
    interrupts: InterfaceMask,
    db: &PvDatabase,
) -> PortRuntimeHandle {
    let mut base = PortDriverBase::new(name, 1, PortFlags::default(), interfaces, interrupts);
    base.create_param("I32", ParamType::Int32).unwrap();
    base.create_param("OTHER", ParamType::Int32).unwrap();
    base.set_int32_param(0, 0, READ).unwrap();
    base.set_int32_param(1, 0, READ).unwrap();
    let (runtime, _actor) =
        create_port_runtime_unclaimed(Device { base }, RuntimeConfig::default()).unwrap();
    asyn_rs::registry::register_port(
        name,
        runtime.port_handle().clone(),
        db.scan_control().interrupt_gate(),
    )
    .unwrap();
    runtime
}

fn record(name: &str, port: &str, scan: &str) -> String {
    format!(
        "record(asyn, \"{name}\") {{ field(DTYP, \"asynRecordDevice\") field(PORT, \"{port}\") \
         field(DRVINFO, \"I32\") field(IFACE, \"asynInt32\") field(TMOD, \"Read\") \
         field(SCAN, \"{scan}\") }}\n"
    )
}

fn scan(db: &PvDatabase, name: &str) -> ScanType {
    db.get_record(name).unwrap().read().common.scan
}

async fn start(db: Arc<PvDatabase>, db_text: &str) -> Arc<PvDatabase> {
    let (db, _) = asyn_rs::adapter::register_asyn_device_support_for_builder(
        IocBuilder::new().register_record_type("asyn", || Box::new(AsynRecord::default())),
    )
    .with_database(db)
    .db_string(db_text, &HashMap::new())
    .unwrap()
    .build()
    .await
    .unwrap();
    db.ioc_init().await;
    db
}

async fn put(db: &PvDatabase, name: &str, field: &str, value: &str) {
    db.put_record_field_from_ca(name, field, EpicsValue::String(value.into()))
        .await
        .unwrap();
}

fn fire(port: &PortRuntimeHandle, reason: usize, value: i32) {
    port.port_handle().interrupts().notify(InterruptValue {
        reason,
        value: ParamValue::Int32(value),
        iface: Some(InterfaceType::Int32),
        ..Default::default()
    });
}

#[epics_base_rs::epics_test]
async fn a_refused_interrupt_registration_leaves_the_record_passive() {
    let db = Arc::new(PvDatabase::new());
    let int32 = InterfaceMask::DRV_USER.or(InterfaceMask::INT32);
    let _nosrc = port("ARNOSRC", int32, InterfaceMask::NONE, &db);
    let _noif = port(
        "ARNOIF",
        InterfaceMask::DRV_USER.or(InterfaceMask::OCTET),
        InterfaceMask::OCTET,
        &db,
    );
    let _live = port("ARSRC", int32, InterfaceMask::INT32, &db);
    let db_text = [
        record("NSRC", "ARNOSRC", "I/O Intr"),
        record("NIF", "ARNOIF", "I/O Intr"),
        record("Y", "ARSRC", "I/O Intr"),
        record("PNSRC", "ARNOSRC", "Passive"),
        record("PNIF", "ARNOIF", "Passive"),
        record("PY", "ARSRC", "Passive"),
    ]
    .concat();
    let db = start(db, &db_text).await;

    assert_eq!(scan(&db, "Y"), ScanType::IoIntr, "Y at iocInit");
    assert_eq!(scan(&db, "NSRC"), ScanType::Passive, "NSRC at iocInit");
    assert_eq!(scan(&db, "NIF"), ScanType::Passive, "NIF at iocInit");

    for name in ["PY", "PNSRC", "PNIF"] {
        put(&db, name, "SCAN", "I/O Intr").await;
    }
    assert_eq!(scan(&db, "PY"), ScanType::IoIntr, "PY after the put");
    assert_eq!(scan(&db, "PNSRC"), ScanType::Passive, "PNSRC after the put");
    assert_eq!(scan(&db, "PNIF"), ScanType::Passive, "PNIF after the put");

    // Demoted at iocInit, so not on the list: a later put asks again.
    for name in ["NSRC", "NIF"] {
        put(&db, name, "SCAN", "I/O Intr").await;
        assert_eq!(scan(&db, name), ScanType::Passive, "{name} after the put");
    }
}

/// The interrupt fired after the put would wait in the slot, and the PROC would
/// show it instead of doing its own read.
#[epics_base_rs::epics_test]
async fn a_put_that_moves_the_binding_ends_the_old_registration() {
    let db = Arc::new(PvDatabase::new());
    let int32 = InterfaceMask::DRV_USER.or(InterfaceMask::INT32);
    let old = port("ARMOLD", int32, InterfaceMask::INT32, &db);
    let _new = port("ARMNEW", int32, InterfaceMask::INT32, &db);
    let _nosrc = port("ARMNOSRC", int32, InterfaceMask::NONE, &db);
    let db = start(db, &record("M", "ARMOLD", "Passive")).await;
    db.scan_control().run();

    for (field, value) in [
        ("PORT", "ARMNEW"),
        ("PORT", "ARMNOSRC"),
        ("PORT", "ARMNONE"),
        ("ADDR", "0"),
        ("DRVINFO", "OTHER"),
        ("REASON", "1"),
        ("IFACE", "asynInt32"),
        ("UI32MASK", "1"),
        ("PCNCT", "0"),
        ("PCNCT", "1"),
    ] {
        put(&db, "M", "PORT", "ARMOLD").await;
        put(&db, "M", "DRVINFO", "I32").await;
        put(&db, "M", "SCAN", "I/O Intr").await;
        assert_eq!(scan(&db, "M"), ScanType::IoIntr, "before {field}={value}");

        put(&db, "M", field, value).await;
        assert_eq!(scan(&db, "M"), ScanType::Passive, "{field}={value}");
        fire(&old, 0, 5);
        put(&db, "M", "PROC", "1").await;
        assert_ne!(
            db.get_pv("M.I32INP").unwrap(),
            EpicsValue::Long(5),
            "{field}={value}"
        );
    }
}

/// `cancelIOInterruptScan` returns before its `dbPutField` until
/// `interruptAccept` (asynRecord.c:802), so what a restore file or a PINI
/// record puts leaves SCAN as loaded.
#[epics_base_rs::epics_test]
async fn a_put_before_the_ioc_runs_moves_the_registration_and_keeps_scan() {
    let db = Arc::new(PvDatabase::new());
    let int32 = InterfaceMask::DRV_USER.or(InterfaceMask::INT32);
    let _old = port("ARBOLD", int32, InterfaceMask::INT32, &db);
    let new = port("ARBNEW", int32, InterfaceMask::INT32, &db);
    let _nosrc = port("ARBNOSRC", int32, InterfaceMask::NONE, &db);
    let text = [
        record("B", "ARBOLD", "I/O Intr"),
        record("BNSRC", "ARBOLD", "I/O Intr"),
    ]
    .concat();
    let db = start(db, &text).await;

    put(&db, "BNSRC", "PORT", "ARBNOSRC").await;
    assert_eq!(scan(&db, "BNSRC"), ScanType::Passive, "refused");
    put(&db, "B", "PORT", "ARBNEW").await;
    put(&db, "B", "REASON", "1").await;
    assert_eq!(scan(&db, "B"), ScanType::IoIntr);

    db.scan_control().run();
    // The port posts its own values as the gate opens, so 6 may be overwritten.
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while db.get_pv("B.I32INP").unwrap() != EpicsValue::Long(6) {
        assert!(Instant::now() < deadline, "the new registration's value");
        fire(&new, 1, 6);
        epics_base_rs::runtime::task::sleep(Duration::from_millis(2)).await;
    }
}
