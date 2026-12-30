//! Every action that puts through a link reports to
//! [`Record::set_out_link_write_status`] once, also one that leaves the value
//! to the target's type and one that puts nothing.

use std::collections::HashMap;
use std::sync::{Arc, Mutex};

use epics_base_rs::error::{CaError, CaResult, DbResult};
use epics_base_rs::server::database::{LinkPutOp, LinkRef, LinkSet, PvDatabase};
use epics_base_rs::server::device_support::Dpvt;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{
    FieldDesc, OutTarget, ProcessAction, ProcessActions, ProcessOutcome, Record,
};
use epics_base_rs::types::{DbFieldType, DbfCode, EpicsValue};

static FIELDS: &[FieldDesc] = &[
    FieldDesc::new("VAL", DbFieldType::Double, false),
    FieldDesc {
        declared_dbf: DbfCode::Outlink,
        ..FieldDesc::new("OUT", DbFieldType::String, false)
    },
];

/// Puts 5 through OUT to a target whose type is known, 6 to one whose is not,
/// that only while VAL is 0, and nothing while VAL is negative.
#[derive(Default)]
struct ByTarget {
    val: f64,
    out: String,
    answers: Arc<Mutex<Vec<(f64, bool)>>>,
}

impl Record for ByTarget {
    fn record_type(&self) -> &'static str {
        "by_target_test"
    }
    fn process(&mut self) -> CaResult<ProcessOutcome> {
        let link_field = "OUT";
        Ok(ProcessOutcome::complete_with(vec![
            ProcessAction::WriteDbLinkByTarget { link_field },
        ]))
    }
    fn typed_output_buffer(&self, _: &str, target: &OutTarget) -> Option<EpicsValue> {
        let (value, puts) = match target.field_type {
            Some(_) => (5.0, self.val >= 0.0),
            None => (6.0, self.val == 0.0),
        };
        puts.then_some(EpicsValue::Double(value))
    }
    fn set_out_link_write_status(
        &mut self,
        link_field: &'static str,
        value: &EpicsValue,
        status: DbResult,
        _dpvt: &mut Dpvt,
    ) -> ProcessActions {
        assert_eq!(link_field, "OUT");
        let answer = (value.to_f64().unwrap(), status.is_ok());
        self.answers.lock().unwrap().push(answer);
        ProcessActions::new()
    }
    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        match name {
            "VAL" => Some(EpicsValue::Double(self.val)),
            "OUT" => Some(EpicsValue::String(self.out.clone().into())),
            _ => None,
        }
    }
    fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        match name {
            "VAL" => self.val = value.to_f64().unwrap(),
            "OUT" => self.out = value.text_g(),
            _ => return Err(CaError::FieldNotFound(name.into())),
        }
        Ok(())
    }
    fn declared_fields(&self) -> &'static [FieldDesc] {
        FIELDS
    }
}

/// Tells no type, and takes every put.
#[derive(Default)]
struct Untyped(Mutex<Vec<f64>>);

#[epics_base_rs::async_trait]
impl LinkSet for Untyped {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        true
    }
    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }
    async fn put_value(
        &self,
        _: LinkRef<'_>,
        value: EpicsValue,
        _: LinkPutOp,
    ) -> Result<(), String> {
        self.0.lock().unwrap().push(value.to_f64().unwrap());
        Ok(())
    }
}

/// What one pass of `R` was answered with, `T` after it and what left.
async fn pass(r: &str) -> (Vec<(f64, bool)>, f64, Vec<f64>) {
    let answers = Arc::new(Mutex::new(Vec::new()));
    let (seen, pva) = (answers.clone(), Arc::new(Untyped::default()));
    let lset = pva.clone();
    let ioc = IocBuilder::new()
        .register_record_type("by_target_test", move || {
            Box::new(ByTarget {
                answers: seen.clone(),
                ..ByTarget::default()
            })
        })
        .register_link_type("pva", move |db| async move {
            db.register_link_set("pva", lset).await;
            Vec::new()
        })
        .db_string(
            &format!(
                r#"record(by_target_test, "R") {{ {r} }}
                   record(ao, "T") {{ }}"#
            ),
            &HashMap::new(),
        )
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db: Arc<PvDatabase> = ioc.database().clone();
    assert!(ioc.run().await);
    db.process_record("R").await.unwrap();
    db.sync_external_link_puts().await;
    let answers = answers.lock().unwrap().clone();
    let left = pva.0.lock().unwrap().clone();
    (answers, db.get_pv("T").unwrap().to_f64().unwrap(), left)
}

#[epics_macros_rs::epics_test]
async fn a_put_to_a_record_is_answered_once() {
    let t = pass(r#"field(OUT, "T PP")"#).await;
    assert_eq!(t, (vec![(5.0, true)], 5.0, vec![]));
}

#[epics_macros_rs::epics_test]
async fn a_put_that_fails_is_answered_with_its_failure() {
    let t = pass(r#"field(OUT, "T.SEVR")"#).await;
    assert_eq!(t, (vec![(5.0, false)], 0.0, vec![]));
}

#[epics_macros_rs::epics_test]
async fn a_put_to_a_target_that_tells_no_type_is_answered_once() {
    let t = pass(r#"field(OUT, {pva:"X"})"#).await;
    assert_eq!(t, (vec![(6.0, true)], 0.0, vec![6.0]));
}

#[epics_macros_rs::epics_test]
async fn a_put_that_needs_its_targets_type_is_answered_with_a_doubles_value() {
    let (answers, _, _) = pass(r#"field(OUT, {pva:"X"}) field(VAL, "1")"#).await;
    assert_eq!(answers.iter().map(|a| a.0).collect::<Vec<_>>(), [5.0]);
}

#[epics_macros_rs::epics_test]
async fn a_put_to_no_link_is_answered() {
    assert_eq!(pass("").await, (vec![(6.0, true)], 0.0, vec![]));
}

#[epics_macros_rs::epics_test]
async fn a_put_of_no_value_is_answered() {
    let t = pass(r#"field(OUT, "T PP") field(VAL, "-1")"#).await;
    assert_eq!(t, (vec![(0.0, true)], 0.0, vec![]));
}
