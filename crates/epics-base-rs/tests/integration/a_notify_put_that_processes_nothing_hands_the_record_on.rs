//! A put-notify that drives no process gives its record to whoever queued
//! behind it meanwhile: C runs `restartCheck` or never took the record
//! (`dbNotify.c:257-268`). What queues here is an `Async Soft Channel` input
//! reading the record from inside the put's own `special()`.

use std::collections::HashMap;

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{
    CommonFields, FieldDesc, ProcessAction, ProcessOutcome, Record,
};
use epics_base_rs::types::{DbFieldType, DbfCode, EpicsValue};

/// `CMD` is not `pp(TRUE)`; its `special()` writes `OUT`, and refuses a
/// negative one.
#[derive(Default)]
struct CommandRecord {
    val: i32,
    cmd: i32,
    out: String,
    queued: Vec<ProcessAction>,
}

static FIELDS: &[FieldDesc] = &[
    FieldDesc::new("VAL", DbFieldType::Long, false),
    FieldDesc::new("CMD", DbFieldType::Long, false),
    FieldDesc {
        declared_dbf: DbfCode::Outlink,
        ..FieldDesc::new("OUT", DbFieldType::String, false)
    },
];

impl Record for CommandRecord {
    fn record_type(&self) -> &'static str {
        "command_test"
    }
    fn process(&mut self) -> CaResult<ProcessOutcome> {
        self.val += 1;
        Ok(ProcessOutcome::complete())
    }
    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        match name {
            "VAL" => Some(EpicsValue::Long(self.val)),
            "CMD" => Some(EpicsValue::Long(self.cmd)),
            "OUT" => Some(EpicsValue::String(self.out.clone().into())),
            _ => None,
        }
    }
    fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        match (name, value) {
            ("CMD", EpicsValue::Long(v)) => self.cmd = v,
            ("OUT", value) => self.out = value.text_g(),
            _ => return Err(CaError::FieldNotFound(name.into())),
        }
        Ok(())
    }
    fn declared_fields(&self) -> &'static [FieldDesc] {
        FIELDS
    }
    fn process_passive_fields(&self) -> &'static [&'static str] {
        &["VAL"]
    }
    fn special(&mut self, field: &str, after: bool, _common: &CommonFields) -> CaResult<()> {
        if !after || field != "CMD" {
            return Ok(());
        }
        self.queued.push(ProcessAction::WriteDbLink {
            link_field: "OUT",
            value: EpicsValue::Long(1),
        });
        if self.cmd < 0 {
            return Err(CaError::InvalidValue("CMD".into()));
        }
        Ok(())
    }
    fn take_special_actions(&mut self) -> Vec<ProcessAction> {
        std::mem::take(&mut self.queued)
    }
}

#[epics_macros_rs::epics_test]
async fn a_reader_queued_by_the_puts_special_is_answered() {
    let db = IocBuilder::new()
        .register_record_type("command_test", || Box::new(CommandRecord::default()))
        .db_string(
            r#"
record(command_test, "S") { field(OUT, "AI.PROC PP") }
record(ai, "AI") { field(DTYP, "Async Soft Channel") field(INP, "S") }
"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap()
        .0;
    let ai = db.get_record("AI").unwrap();

    for (cmd, accepted, val) in [(1, true, 1.0), (-1, false, 2.0)] {
        let put = db
            .put_record_field_from_ca("S", "CMD", EpicsValue::Long(cmd))
            .await;
        assert_eq!(put.is_ok(), accepted, "CMD {cmd}: {put:?}");

        let read = async {
            while db.get_pv("AI.VAL").unwrap() != EpicsValue::Double(val)
                || ai.read().is_processing()
            {
                epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(1)).await;
            }
        };
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, read)
            .await
            .unwrap_or_else(|_| panic!("CMD {cmd}: AI waits for a put that is over"));
        assert!(!db.get_record("S").unwrap().read().has_notify());
    }
}
