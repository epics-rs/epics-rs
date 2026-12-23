//! C reads a record's own inputs in `process()`'s `if (!prec->pact)` arm
//! (`calcoutRecord.c:229-240`, `sCalcoutRecord.c:335-353`,
//! `aCalcoutRecord.c:389-403`): the pass that ends the delay computes from
//! what the pass that started it read. What a dset reads
//! (`devHistogramSoft.c:52`) it reads on the pass that calls it. A type that
//! declares no `cycle_hooks` reads on every pass.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::device_support::Dpvt;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{
    FieldDesc, ProcessAction, ProcessActions, ProcessOutcome, Record,
};
use epics_base_rs::server::records::acalcout::AcalcoutRecord;
use epics_base_rs::server::records::scalcout::ScalcoutRecord;
use epics_base_rs::types::{DbFieldType, DbfCode, EpicsValue};

/// `SRC` counts how often it was processed, in alarm at 1 alone.
const DB: &str = r#"
record(calc, "SRC") { field(CALC, "VAL+1") field(LOW, "1") field(LSV, "MINOR") }
record(stringin, "TEXT") { field(VAL, "first") }
"#;

const TYPES: &[&str] = &["calcout", "scalcout", "acalcout"];

async fn ioc(records: &str) -> Arc<PvDatabase> {
    let (db, _) = IocBuilder::new()
        .register_record_type("scalcout", || Box::new(ScalcoutRecord::default()))
        .register_record_type("acalcout", || Box::new(AcalcoutRecord::default()))
        .register_record_type("outside", || Box::new(Outside::default()))
        .db_string(&format!("{DB}{records}"), &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    db
}

fn num(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

async fn process(db: &PvDatabase, name: &str) {
    db.process_record_with_links(name, &mut ProcStack::new())
        .await
        .unwrap();
}

async fn resume(db: &PvDatabase, name: &str) {
    db.process_record_continuation(name, &mut ProcStack::new())
        .await
        .unwrap();
}

#[epics_macros_rs::epics_test]
async fn the_output_after_a_delay_is_of_the_inputs_before_it() {
    for rtype in TYPES {
        let db = ioc(&format!(
            r#"record({rtype}, "W") {{
                 field(INPA, "SRC PP MS") field(CALC, "A+1")
                 field(DOPT, "Use OCAL") field(OCAL, "A*10") field(ODLY, "1e6")
               }}"#
        ))
        .await;
        process(&db, "W").await;
        assert_eq!(num(&db, "W.PACT"), 1.0, "{rtype} waits");
        process(&db, "SRC").await;
        assert_eq!(num(&db, "SRC.SEVR"), 0.0);

        resume(&db, "W").await;
        assert_eq!(num(&db, "SRC"), 2.0, "{rtype} did not process SRC again");
        assert_eq!(num(&db, "W.A"), 1.0, "{rtype}");
        assert_eq!(num(&db, "W"), 2.0, "{rtype}");
        assert_eq!(num(&db, "W.OVAL"), 10.0, "{rtype}");
        assert_eq!(num(&db, "W.SEVR"), 1.0, "{rtype} keeps SRC's severity");

        process(&db, "W").await;
        assert_eq!(num(&db, "W.A"), 3.0, "{rtype} reads for its next cycle");
    }
}

#[epics_macros_rs::epics_test]
async fn a_string_input_is_read_once_too() {
    let db = ioc(r#"record(scalcout, "W") {
             field(INAA, "TEXT") field(CALC, "0")
             field(DOPT, "Use OCAL") field(OCAL, "AA") field(ODLY, "1e6")
           }"#)
    .await;
    process(&db, "W").await;
    db.put_pv("TEXT", EpicsValue::String("second".into()))
        .await
        .unwrap();
    resume(&db, "W").await;
    assert_eq!(db.get_pv("W.AA").unwrap().text_g(), "first");
    assert_eq!(db.get_pv("W.OSV").unwrap().text_g(), "first");
}

/// A callback calls `prset->process` whether or not the record waits: one that
/// finds PACT clear starts a cycle.
#[epics_macros_rs::epics_test]
async fn a_callback_that_finds_the_record_idle_reads_its_inputs() {
    for rtype in TYPES {
        let db = ioc(&format!(
            r#"record({rtype}, "W") {{ field(INPA, "SRC PP") field(CALC, "A+1") }}"#
        ))
        .await;
        resume(&db, "W").await;
        assert_eq!((num(&db, "W.A"), num(&db, "W")), (1.0, 2.0), "{rtype}");
    }
    let db = ioc(r#"record(ao, "W") { field(DOL, "SRC PP") field(OMSL, "closed_loop") }"#).await;
    resume(&db, "W").await;
    assert_eq!(num(&db, "W"), 1.0);
}

/// `histogramRecord.c` `readValue` looks at SIMM again when SDLY is over, and
/// calls the dset if simulation ended meanwhile.
#[epics_macros_rs::epics_test]
async fn a_dset_reads_its_link_on_the_pass_that_calls_it() {
    let db = ioc(r#"record(ao, "SIM") { field(VAL, "7") }
           record(histogram, "W") {
             field(NELM, "4") field(ULIM, "8") field(SVL, "SRC PP")
             field(SIMM, "YES") field(SIOL, "SIM") field(SDLY, "1e6")
           }"#)
    .await;
    process(&db, "W").await;
    assert_eq!(num(&db, "W.PACT"), 1.0);
    db.put_pv("W.SIMM", EpicsValue::Short(0)).await.unwrap();
    resume(&db, "W").await;
    assert_eq!(num(&db, "SRC"), 1.0);
    assert_eq!(num(&db, "W.SGNL"), 1.0);
}

static FIELDS: &[FieldDesc] = &[
    FieldDesc::new("VAL", DbFieldType::Double, false),
    FieldDesc::new("A", DbFieldType::Double, false),
    FieldDesc::new("B", DbFieldType::Double, false),
    FieldDesc {
        declared_dbf: DbfCode::Inlink,
        ..FieldDesc::new("INPA", DbFieldType::String, false)
    },
    FieldDesc {
        declared_dbf: DbfCode::Inlink,
        ..FieldDesc::new("INPB", DbFieldType::String, false)
    },
];

/// Another crate's type: waits, then sums what its links hold.
#[derive(Default)]
struct Outside {
    val: f64,
    a: f64,
    b: f64,
    links: [String; 2],
    waiting: bool,
}

impl Record for Outside {
    fn record_type(&self) -> &'static str {
        "outside"
    }
    fn declared_fields(&self) -> &'static [FieldDesc] {
        FIELDS
    }
    fn process(&mut self) -> CaResult<ProcessOutcome> {
        self.waiting = !self.waiting;
        if self.waiting {
            return Ok(ProcessOutcome {
                actions: vec![ProcessAction::ReprocessAfter(Duration::from_secs(
                    1_000_000,
                ))],
                ..ProcessOutcome::async_pending()
            });
        }
        self.val = self.a + self.b;
        Ok(ProcessOutcome::complete())
    }
    fn multi_input_links(&self) -> &'static [(&'static str, &'static str)] {
        &[("INPA", "A")]
    }
    fn pre_input_link_actions(&mut self, _: bool, _: &mut Dpvt) -> ProcessActions {
        vec![ProcessAction::ReadDbLink {
            link_field: "INPB",
            target_field: "B",
        }]
        .into()
    }
    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        Some(match name {
            "VAL" => EpicsValue::Double(self.val),
            "A" => EpicsValue::Double(self.a),
            "B" => EpicsValue::Double(self.b),
            "INPA" => EpicsValue::String(self.links[0].clone().into()),
            "INPB" => EpicsValue::String(self.links[1].clone().into()),
            _ => return None,
        })
    }
    fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        match name {
            "VAL" => self.val = value.to_f64().unwrap_or(0.0),
            "A" => self.a = value.to_f64().unwrap_or(0.0),
            "B" => self.b = value.to_f64().unwrap_or(0.0),
            "INPA" => self.links[0] = value.text_g(),
            "INPB" => self.links[1] = value.text_g(),
            _ => return Err(CaError::FieldNotFound(name.into())),
        }
        Ok(())
    }
}

#[epics_macros_rs::epics_test]
async fn a_type_that_declares_nothing_reads_on_every_pass() {
    let db = ioc(r#"record(ao, "X") { field(VAL, "1") }
           record(ao, "Y") { field(VAL, "10") }
           record(outside, "W") { field(INPA, "X") field(INPB, "Y") }"#)
    .await;
    process(&db, "W").await;
    assert_eq!((num(&db, "W.A"), num(&db, "W.B")), (1.0, 10.0));
    db.put_pv("X", EpicsValue::Double(2.0)).await.unwrap();
    db.put_pv("Y", EpicsValue::Double(20.0)).await.unwrap();
    resume(&db, "W").await;
    assert_eq!(num(&db, "W"), 22.0);
}
