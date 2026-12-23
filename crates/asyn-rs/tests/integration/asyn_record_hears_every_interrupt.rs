//! An asyn record on `SCAN "I/O Intr"` keeps following its driver: C's
//! `gotValue` stands until a pass clears it, so a value whose pass a disabled
//! record or a paused IOC refused silences C's record for good
//! (asynRecord.c:716-719, :341, :370).
#![cfg(feature = "epics")]

use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use asyn_rs::asyn_record::AsynRecord;
use asyn_rs::error::{AsynError, AsynResult, AsynStatus};
use asyn_rs::interfaces::InterfaceType;
use asyn_rs::interrupt::InterruptValue;
use asyn_rs::param::{ParamType, ParamValue};
use asyn_rs::port::{InterfaceMask, PortDriver, PortDriverBase, PortFlags};
use asyn_rs::runtime::{PortRuntimeHandle, RuntimeConfig, create_port_runtime_unclaimed};
use asyn_rs::user::AsynUser;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::alarm_status::DISABLE_ALARM;
use epics_base_rs::types::EpicsValue;

const BESIDE: i32 = 8;
const READ: i32 = 42;
const REASON_READ_FAILS: usize = 1;

/// Every transfer has an interrupt of [`BESIDE`] land while it runs.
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
    fn write_int32(&mut self, user: &mut AsynUser, _value: i32) -> AsynResult<()> {
        self.base.interrupts.notify(interrupt(user.reason, BESIDE));
        Ok(())
    }
    fn read_int32(&mut self, user: &AsynUser) -> AsynResult<i32> {
        self.base.interrupts.notify(interrupt(user.reason, BESIDE));
        if user.reason == REASON_READ_FAILS {
            return Err(AsynError::Status {
                status: AsynStatus::Error,
                message: "no answer".into(),
            });
        }
        Ok(READ)
    }
}

/// What a driver read and `notify_interface_value` send, which no port gate
/// holds back.
fn interrupt(reason: usize, value: i32) -> InterruptValue {
    InterruptValue {
        reason,
        value: ParamValue::Int32(value),
        iface: Some(InterfaceType::Int32),
        ..Default::default()
    }
}

struct Ioc {
    db: Arc<PvDatabase>,
    port: PortRuntimeHandle,
    port_name: String,
}

impl Ioc {
    /// `R` on `port`, and `N` counting the cycles of `R` that completed.
    async fn start(port: &str, can_block: bool, fields: &str) -> Self {
        let db = Arc::new(PvDatabase::new());
        let mut base = PortDriverBase::new(
            port,
            1,
            PortFlags {
                can_block,
                ..PortFlags::default()
            },
            InterfaceMask::DRV_USER | InterfaceMask::INT32,
            InterfaceMask::INT32,
        );
        base.create_param("I32", ParamType::Int32).unwrap();
        base.create_param("FAILS", ParamType::Int32).unwrap();
        let (runtime, _actor) =
            create_port_runtime_unclaimed(Device { base }, RuntimeConfig::default()).unwrap();
        asyn_rs::registry::register_port(
            port,
            runtime.port_handle().clone(),
            db.scan_control().interrupt_gate(),
        )
        .unwrap();
        let text = format!(
            r#"
record(asyn, "{port}:R") {{ field(DTYP, "asynRecordDevice") field(PORT, "{port}") field(IFACE, "asynInt32") field(SCAN, "I/O Intr") field(FLNK, "{port}:N") {fields} }}
record(calc, "{port}:N") {{ field(CALC, "VAL+1") }}
"#
        );
        let (db, _) = asyn_rs::adapter::register_asyn_device_support_for_builder(
            IocBuilder::new().register_record_type("asyn", || Box::new(AsynRecord::default())),
        )
        .with_database(db)
        .db_string(&text, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
        db.ioc_init().await;
        db.scan_control().run();
        Self {
            db,
            port: runtime,
            port_name: port.to_string(),
        }
    }

    fn fire(&self, value: i32) {
        let interrupts = self.port.port_handle().interrupts();
        interrupts.notify(interrupt(0, value));
    }

    async fn put(&self, field: &str, value: i16) {
        let record = format!("{}:R", self.port_name);
        self.db
            .put_record_field_from_ca(&record, field, EpicsValue::Short(value))
            .await
            .unwrap();
    }

    fn i32inp(&self) -> EpicsValue {
        self.db
            .get_pv(format!("{}:R.I32INP", self.port_name))
            .unwrap()
    }

    fn cycles(&self) -> EpicsValue {
        self.db.get_pv(format!("{}:N", self.port_name)).unwrap()
    }

    fn stat(&self) -> u16 {
        let record = self.db.get_record(format!("{}:R", self.port_name));
        record.unwrap().read().common.stat
    }

    async fn until(&self, what: &str, fact: impl Fn(&Self) -> bool) {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !fact(self) {
            assert!(
                Instant::now() < deadline,
                "{what}: I32INP {:?} after {:?} cycles",
                self.i32inp(),
                self.cycles()
            );
            epics_base_rs::runtime::task::sleep(Duration::from_millis(2)).await;
        }
    }

    async fn shows(&self, value: i32, cycles: f64) {
        self.until(&format!("{value} in cycle {cycles}"), |ioc| {
            ioc.i32inp() == EpicsValue::Long(value) && ioc.cycles() == EpicsValue::Double(cycles)
        })
        .await;
    }
}

#[epics_base_rs::epics_test]
async fn a_disabled_record_follows_again_once_enabled() {
    let ioc = Ioc::start("HEARDIS", false, "").await;
    ioc.fire(1);
    ioc.shows(1, 1.0).await;

    ioc.put("DISA", 1).await;
    ioc.fire(2);
    ioc.until("the refused pass", |ioc| ioc.stat() == DISABLE_ALARM)
        .await;
    ioc.put("DISA", 0).await;

    ioc.fire(3);
    ioc.shows(3, 2.0).await;
}

/// The record's database holds the callback back, whether or not the port
/// does.
#[epics_base_rs::epics_test]
async fn a_value_of_a_paused_ioc_is_dropped_and_the_next_one_shows() {
    let ioc = Ioc::start("HEARPAUSE", false, "").await;
    ioc.fire(1);
    ioc.shows(1, 1.0).await;

    ioc.db.scan_control().pause();
    ioc.fire(2);
    ioc.db.scan_control().run();

    ioc.fire(3);
    ioc.shows(3, 2.0).await;
}

/// The value the driver posts during the record's own transfer shows at the
/// transfer's end, in no cycle of its own.
#[epics_base_rs::epics_test]
async fn a_value_beside_a_transfer_shows_at_its_end() {
    for can_block in [false, true] {
        for (kind, fields, after) in [
            ("WRITE", r#"field(TMOD, "Write")"#, BESIDE),
            ("READ", r#"field(TMOD, "Read")"#, READ),
            (
                "FAILED",
                r#"field(TMOD, "Read") field(DRVINFO, "FAILS")"#,
                BESIDE,
            ),
        ] {
            let port = format!("HEAR{kind}{}", u8::from(can_block));
            let ioc = Ioc::start(&port, can_block, fields).await;
            ioc.put("PROC", 1).await;
            ioc.shows(after, 1.0).await;

            if kind != "FAILED" {
                ioc.fire(9);
                ioc.shows(9, 2.0).await;
            }
        }
    }
}

/// SCAN leaves the list while a wake is on its way: that wake still has its
/// pass, so the record hears its driver again once it is back.
#[epics_base_rs::epics_test]
async fn a_record_that_left_the_list_with_a_wake_out_follows_again() {
    let ioc = Ioc::start("HEARLEAVE", false, "").await;
    let record = ioc.db.get_record("HEARLEAVE:R").unwrap();
    for value in 1..=20 {
        {
            // No pass begins while the test holds the record.
            let _held = record.read();
            ioc.fire(-value);
        }
        ioc.put("SCAN", 0).await;
        ioc.put("SCAN", 2).await;
        ioc.fire(value);
        ioc.until(&format!("{value} after a rejoin"), |ioc| {
            ioc.i32inp() == EpicsValue::Long(value)
        })
        .await;
    }
}
