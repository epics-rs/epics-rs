//! A readback's `TIME` and `UTAG` left to the device (`TSE` -2) are those of
//! the value the same pass posts, though most records stamp ahead of the
//! write in which the device takes it.

use std::collections::HashMap;

use epics_base_rs::error::CaResult;
use epics_base_rs::server::database::ProcStack;
use epics_base_rs::server::device_support::{
    DeviceReadOutcome, DeviceSlot, DeviceSupport, DeviceUdf,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::Record;
use epics_base_rs::types::{EpicsValue, WallTime};

/// Its `n`th read takes the update `n`, of [`time`]`(n)` and tag `n`.
struct Updates(u32);

fn time(n: u32) -> WallTime {
    WallTime::from_unix(1_000_000_000 + u64::from(n), 0)
}

impl DeviceSupport for Updates {
    fn dtyp(&self) -> &str {
        "MockDev"
    }
    fn output_callback_readback(&self) -> bool {
        true
    }
    fn read(&mut self, record: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
        self.0 += 1;
        if record.record_type() == "lso" {
            record.put_field("VAL", EpicsValue::String(self.0.to_string().into()))?;
        } else {
            record.put_field("VAL", EpicsValue::Double(self.0.into()))?;
        }
        Ok(DeviceReadOutcome::computed(DeviceUdf::Defined))
    }
    fn write(&mut self, _record: &mut dyn Record) -> CaResult<()> {
        panic!("a readback writes nothing")
    }
    fn last_timestamp(&self) -> Option<WallTime> {
        (self.0 > 0).then(|| time(self.0))
    }
    fn last_utag(&self) -> Option<u64> {
        (self.0 > 0).then_some(self.0.into())
    }
}

/// `TIME` and `UTAG` of an output with `fields` after each of three
/// readbacks, beside when it began.
async fn readbacks(rtype: &str, fields: &str) -> Vec<(WallTime, WallTime, u64)> {
    let records = format!(
        r#"record(ai, "SRC") {{}} record(longin, "TSE") {{ field(VAL, "-2") }}
           record({rtype}, "OUT") {{ {fields} }}"#
    );
    let (db, _) = IocBuilder::new()
        .db_string(&records, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.get_record("SRC").unwrap().write().common.time = time(100);
    {
        let rec = db.get_record("OUT").unwrap();
        let mut inst = rec.write();
        inst.common.dtyp = "MockDev".into();
        inst.device = DeviceSlot::Here(Box::new(Updates(0)));
    }
    let mut seen = Vec::new();
    for _ in 0..3 {
        let before = WallTime::now();
        db.process_record_readback("OUT", &mut ProcStack::new())
            .await
            .unwrap();
        let rec = db.get_record("OUT").unwrap();
        let inst = rec.read();
        seen.push((before, inst.common.time, inst.common.utag));
    }
    seen
}

/// aoRecord.c stamps ahead of its write, lsoRecord.c behind it.
const OUTPUTS: [&str; 2] = ["ao", "lso"];

#[epics_base_rs::epics_test]
async fn a_time_left_to_the_device_is_this_updates() {
    for rtype in OUTPUTS {
        for fields in [r#"field(TSE, "-2")"#, r#"field(TSEL, "TSE")"#] {
            let seen = readbacks(rtype, fields).await;
            for (n, (_, at, utag)) in (1..).zip(seen) {
                assert_eq!((at, utag), (time(n), n.into()), "{rtype} {fields}");
            }
        }
    }
}

#[epics_base_rs::epics_test]
async fn a_time_of_the_records_own_stands() {
    for rtype in OUTPUTS {
        for fields in ["", r#"field(TSE, "-1")"#] {
            for (before, at, _) in readbacks(rtype, fields).await {
                assert!(at >= before, "{rtype} {fields}: {at:?}");
            }
        }
        for fields in ["", r#"field(TSE, "-2")"#] {
            let fields = format!(r#"field(TSEL, "SRC.TIME") {fields}"#);
            for (_, at, _) in readbacks(rtype, &fields).await {
                assert_eq!(at, time(100), "{rtype} {fields}");
            }
        }
    }
}
