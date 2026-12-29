//! A motor record that takes a target which is not a number, as C's does and
//! ours does not, and keeps what it was put.

use epics_base_rs::error::CaResult;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{FieldDesc, Record};
use epics_base_rs::types::{DbFieldType, EpicsValue};
use std::sync::Mutex;

static SENT: Mutex<Vec<(String, f64)>> = Mutex::new(Vec::new());

/// The fields put since the last call, of all axes, with their values.
pub fn sent() -> Vec<(String, f64)> {
    std::mem::take(&mut *SENT.lock().unwrap())
}

/// `builder` with the record type `axis`.
pub fn register(builder: IocBuilder) -> IocBuilder {
    builder.register_record_type("axis", || Box::new(Axis))
}

struct Axis;

const fn double(name: &'static str) -> FieldDesc {
    FieldDesc::new(name, DbFieldType::Double, false)
}

const fn short(name: &'static str) -> FieldDesc {
    FieldDesc::new(name, DbFieldType::Short, false)
}

static FIELDS: [FieldDesc; 9] = [
    double("VAL"),
    double("RBV"),
    double("RLV"),
    double("MRES"),
    short("DMOV"),
    short("STOP"),
    short("LVIO"),
    short("HLS"),
    short("LLS"),
];

impl Record for Axis {
    fn record_type(&self) -> &'static str {
        "axis"
    }
    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        let field = FIELDS.iter().find(|f| f.name == name)?;
        Some(match field.dbf_type {
            DbFieldType::Double => EpicsValue::Double(0.0),
            _ => EpicsValue::Short((name == "DMOV") as i16),
        })
    }
    fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        if let EpicsValue::Double(v) = value {
            SENT.lock().unwrap().push((name.to_string(), v));
        }
        Ok(())
    }
    fn declared_fields(&self) -> &'static [FieldDesc] {
        &FIELDS
    }
}
