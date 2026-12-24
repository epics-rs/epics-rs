//! motor keeps OUT in the record, not in dbCommon. C's `dbPutFieldLink`
//! relinks it as any link (`dbAccess.c:1115-1208`): the record leaves the old
//! target's lock set and joins the new one's. The sets are
//! `oracleMotorSoftIoc`'s `dblsr` after each put to a "Soft Channel" motor.

use std::collections::HashMap;

use epics_base_rs::error::CaResult;
use epics_base_rs::server::device_support::{DeviceReadOutcome, DeviceSupport};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{DbLinkType, DevSup, Dset, Record};
use epics_base_rs::types::EpicsValue;

static SOFT: DevSup = DevSup {
    name: "devMotorSoft",
    choice: "Soft Channel",
    link_type: DbLinkType::Constant,
    dset: Dset::new(6, &[2, 4, 5], false),
};

struct SoftDevice;

impl DeviceSupport for SoftDevice {
    fn dtyp(&self) -> &str {
        "Soft Channel"
    }
    fn read(&mut self, _record: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
        Ok(DeviceReadOutcome::ok())
    }
    fn write(&mut self, _record: &mut dyn Record) -> CaResult<()> {
        Ok(())
    }
}

#[epics_base_rs::epics_test]
async fn a_put_leaves_the_old_targets_set_and_joins_the_new_ones() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (name, factory) = motor_rs::motor_record_factory();
    let (db, _) = IocBuilder::new()
        .register_device_support("motor", &SOFT, || Box::new(SoftDevice))
        .register_record_type(name, factory)
        .db_string(
            "record(motor, \"R\") { field(DTYP, \"Soft Channel\") field(OUT, \"X.A NPP\") }\n\
             record(calc, \"X\") { field(CALC, \"1\") }\n\
             record(calc, \"Y\") { field(CALC, \"1\") }\n",
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let members = |record: &str| {
        let mut members: Vec<String> = db
            .lock_set_of(record)
            .unwrap()
            .members
            .iter()
            .map(|m| m.to_string())
            .collect();
        members.sort();
        members
    };
    assert_eq!(members("R"), ["R", "X"], "as loaded");
    for (link, with_r) in [
        ("Y.A NPP", ["R", "Y"].as_slice()),
        ("", &["R"]),
        ("X.A NPP", &["R", "X"]),
        ("Y.A CA", &["R"]),
        ("NOSUCH.A", &["R"]),
    ] {
        db.put_record_field_from_ca_no_notify("R", "OUT", EpicsValue::String(link.into()))
            .await
            .unwrap();
        assert_eq!(members("R"), with_r, "{link:?}");
        for other in ["X", "Y"] {
            let alone = !with_r.contains(&other);
            assert_eq!(members(other) == [other], alone, "{link:?}: {other}");
        }
    }
}
