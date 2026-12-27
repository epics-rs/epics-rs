//! An `ao` readback that falls off its breakpoint table raises what its
//! device support raises, and the record raises nothing: devOpcua skips the
//! store on a `cvtRawToEngBpt` failure and leaves RVAL, VAL and the alarm
//! alone (devOpcua.cpp:676-681), while devAsynInt32's WRITE/INVALID is its
//! own (devAsynInt32.c:983-991).

use std::collections::HashMap;
use std::sync::{Arc, Mutex};

use epics_base_rs::error::CaResult;
use epics_base_rs::server::database::ProcStack;
use epics_base_rs::server::device_support::{
    DeviceReadOutcome, DeviceSlot, DeviceSupport, DeviceUdf,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::alarm_status::NO_ALARM;
use epics_base_rs::server::record::{AlarmSeverity, Record};
use epics_base_rs::types::EpicsValue;

/// Offers a raw past the table's last point (4098.87) and, as devOpcua does,
/// raises nothing when the record refuses it. Keeps the RVAL it found.
struct OffersOffTable {
    found: Arc<Mutex<Option<EpicsValue>>>,
}

impl DeviceSupport for OffersOffTable {
    fn dtyp(&self) -> &str {
        "MockDev"
    }
    fn output_callback_readback(&self) -> bool {
        true
    }
    fn read(&mut self, record: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
        *self.found.lock().unwrap() = record.get_field("RVAL");
        let _ = record.apply_raw_readback(999_999);
        Ok(DeviceReadOutcome::computed(DeviceUdf::Untouched))
    }
    fn write(&mut self, _record: &mut dyn Record) -> CaResult<()> {
        Ok(())
    }
}

#[epics_base_rs::epics_test]
async fn an_off_table_readback_leaves_the_record_as_it_was() {
    let (db, _) = IocBuilder::new()
        .db_file(
            concat!(env!("CARGO_MANIFEST_DIR"), "/dbd/bptTypeKdegC.dbd"),
            &HashMap::new(),
        )
        .unwrap()
        .db_string(
            r#"record(ao, "AO") { field(LINR, "typeKdegC") field(VAL, "100") }"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let found = Arc::new(Mutex::new(None));
    {
        let rec = db.get_record("AO").unwrap();
        let mut inst = rec.write();
        inst.common.dtyp = "MockDev".into();
        inst.device = DeviceSlot::Here(Box::new(OffersOffTable {
            found: Arc::clone(&found),
        }));
    }
    db.process_record_readback("AO", &mut ProcStack::new())
        .await
        .unwrap();

    let rec = db.get_record("AO").unwrap();
    let inst = rec.read();
    assert_eq!(
        (inst.common.stat, inst.common.sevr),
        (NO_ALARM, AlarmSeverity::NoAlarm)
    );
    let found = found.lock().unwrap().clone();
    assert!(found.is_some());
    assert_eq!(inst.record.get_field("RVAL"), found);
    assert_eq!(
        inst.record.get_field("VAL").and_then(|v| v.to_f64()),
        Some(100.0)
    );
}
