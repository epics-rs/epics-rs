//! A record that makes each `dbPutLink` once the one before has reported
//! ([`Record::set_out_link_write_status`]) puts them as C's loop does: one
//! after another, on no more stack for the last than for the first, and all
//! of them ahead of what its `process()` listed next.

use std::collections::HashMap;

use epics_base_rs::error::{CaError, CaResult, DbResult};
use epics_base_rs::server::device_support::Dpvt;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{
    FieldDesc, ProcessAction, ProcessActions, ProcessOutcome, Record, ReturnPact,
};
use epics_base_rs::types::{DbFieldType, DbfCode, EpicsValue};

static FIELDS: &[FieldDesc] = &[
    FieldDesc::new("VAL", DbFieldType::Double, false),
    FieldDesc {
        declared_dbf: DbfCode::Outlink,
        ..FieldDesc::new("OUT", DbFieldType::String, false)
    },
    FieldDesc {
        declared_dbf: DbfCode::Outlink,
        ..FieldDesc::new("LAST", DbFieldType::String, false)
    },
];

/// Nested, this many puts take tens of megabytes of stack.
const PUTS: f64 = 20_000.0;

/// VAL counts the puts through OUT that have reported, each expected to fail
/// if they are `failing`.
#[derive(Default)]
struct Chained {
    failing: bool,
    val: f64,
    out: String,
    last: String,
}

impl Chained {
    fn put_out(&self, value: f64) -> ProcessAction {
        let (link_field, value) = ("OUT", EpicsValue::Double(value));
        if self.failing {
            ProcessAction::WriteDbLinkOrReturn {
                link_field,
                value,
                pact: ReturnPact::Clear,
            }
        } else {
            ProcessAction::WriteDbLink { link_field, value }
        }
    }
}

impl Record for Chained {
    fn record_type(&self) -> &'static str {
        "chained_puts_test"
    }
    fn process(&mut self) -> CaResult<ProcessOutcome> {
        Ok(ProcessOutcome::complete_with(vec![
            self.put_out(1.0),
            ProcessAction::WriteDbLink {
                link_field: "LAST",
                value: EpicsValue::Double(1.0),
            },
        ]))
    }
    fn set_out_link_write_status(
        &mut self,
        link_field: &'static str,
        value: &EpicsValue,
        status: DbResult,
        _dpvt: &mut Dpvt,
    ) -> ProcessActions {
        assert_eq!(status.is_err(), self.failing);
        if link_field == "LAST" {
            assert_eq!(self.val, PUTS, "ahead of the puts OUT was answered with");
            return ProcessActions::new();
        }
        self.val = value.to_f64().unwrap();
        if self.val == PUTS {
            return ProcessActions::new();
        }
        vec![self.put_out(self.val + 1.0)].into()
    }
    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        match name {
            "VAL" => Some(EpicsValue::Double(self.val)),
            "OUT" => Some(EpicsValue::String(self.out.clone().into())),
            "LAST" => Some(EpicsValue::String(self.last.clone().into())),
            _ => None,
        }
    }
    fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        match name {
            "VAL" => self.val = value.to_f64().unwrap_or(0.0),
            "OUT" => self.out = value.text_g(),
            "LAST" => self.last = value.text_g(),
            _ => return Err(CaError::FieldNotFound(name.into())),
        }
        Ok(())
    }
    fn declared_fields(&self) -> &'static [FieldDesc] {
        FIELDS
    }
}

/// What processing R returned, and R, T and L after it.
async fn run(failing: bool, target: &str) -> (CaResult<()>, [f64; 3]) {
    let (db, _) = IocBuilder::new()
        .register_record_type("chained_puts_test", move || {
            Box::new(Chained {
                failing,
                ..Chained::default()
            })
        })
        .register_subroutine("minusOne", |_| Ok(-1))
        .db_string(
            &format!(
                r#"
record(chained_puts_test, "R") {{ field(OUT, "T PP") field(LAST, "L") }}
{target}
record(ao, "L") {{}}
"#
            ),
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    let processed = db.process_record("R").await;
    let read = ["R", "T", "L"].map(|pv| db.get_pv(pv).unwrap().to_f64().unwrap());
    (processed, read)
}

#[epics_macros_rs::epics_test]
async fn puts_made_from_each_others_answers_do_not_nest() {
    let (processed, read) = run(false, r#"record(ao, "T") {}"#).await;
    processed.unwrap();
    assert_eq!(read, [PUTS, PUTS, 1.0]);
}

/// Each put fails and returns from `process()`: what it was answered with
/// still runs, the rest of the list does not.
#[epics_macros_rs::epics_test]
async fn puts_made_from_the_answers_to_failed_ones_do_not_nest() {
    let (_, read) = run(true, r#"record(sub, "T") { field(SNAM, "minusOne") }"#).await;
    assert_eq!(read, [PUTS, PUTS, 0.0]);
}
