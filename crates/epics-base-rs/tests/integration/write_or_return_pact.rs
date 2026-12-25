//! A failed [`ProcessAction::WriteDbLinkOrReturn`] is `process()` returning
//! the put's status with no monitor or forward link, ahead of `pact = TRUE`
//! (`scanparmRecord.c:206`, `:219`): the next put processes again.

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::Duration;

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::task::timeout;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::event_queue::EventReader;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::record::{FieldDesc, ProcessAction, ProcessOutcome, Record};
use epics_base_rs::types::{DbFieldType, DbfCode, EpicsValue};

static FIELDS: &[FieldDesc] = &[
    FieldDesc {
        pp: true,
        ..FieldDesc::new("GO", DbFieldType::Short, false)
    },
    FieldDesc::new("VAL", DbFieldType::Double, false),
    FieldDesc {
        declared_dbf: DbfCode::Outlink,
        ..FieldDesc::new("OUT", DbFieldType::String, false)
    },
];

/// Each `process()` bumps VAL and puts it through OUT, returning on failure.
/// GO 2 asks to wait for a timer behind the put.
struct Returning {
    go: i16,
    val: f64,
    out: String,
    processed: Arc<AtomicU32>,
}

impl Record for Returning {
    fn record_type(&self) -> &'static str {
        "or_return_test"
    }
    fn process(&mut self) -> CaResult<ProcessOutcome> {
        self.processed.fetch_add(1, Ordering::Relaxed);
        self.val += 1.0;
        let put = ProcessAction::WriteDbLinkOrReturn {
            link_field: "OUT",
            value: EpicsValue::Double(self.val),
        };
        Ok(match self.go {
            2 => ProcessOutcome {
                actions: vec![put, ProcessAction::ReprocessAfter(Duration::ZERO)],
                ..ProcessOutcome::async_pending()
            },
            _ => ProcessOutcome::complete_with(vec![put]),
        })
    }
    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        match name {
            "GO" => Some(EpicsValue::Short(self.go)),
            "VAL" => Some(EpicsValue::Double(self.val)),
            "OUT" => Some(EpicsValue::String(self.out.clone().into())),
            _ => None,
        }
    }
    fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        match name {
            "GO" => self.go = value.to_f64().unwrap_or(0.0) as i16,
            "VAL" => self.val = value.to_f64().unwrap_or(0.0),
            "OUT" => self.out = value.text_g(),
            _ => return Err(CaError::FieldNotFound(name.into())),
        }
        Ok(())
    }
    fn declared_fields(&self) -> &'static [FieldDesc] {
        FIELDS
    }
}

/// `R:FAIL` returns -1 from every process, which `dbDbPutValue` hands back
/// as the put's status (`dbDbLink.c:387-392`).
const DB: &str = r#"
record(sub, "R:FAIL") { field(SNAM, "minusOne") }
record(calc, "R:F") { field(INPA, "R:F") field(CALC, "A+1") }
record(or_return_test, "R") { field(OUT, "R:FAIL PP") field(FLNK, "R:F") }
"#;

async fn ioc() -> (Arc<PvDatabase>, Arc<AtomicU32>, EventReader) {
    let processed = Arc::new(AtomicU32::new(0));
    let p = processed.clone();
    let (db, _) = IocBuilder::new()
        .register_record_type("or_return_test", move || {
            Box::new(Returning {
                go: 0,
                val: 0.0,
                out: String::new(),
                processed: p.clone(),
            })
        })
        .register_subroutine("minusOne", |_| Ok(-1))
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    let val = db
        .get_record("R")
        .unwrap()
        .write()
        .add_subscriber("VAL", 1, DbFieldType::Double, EventMask::VALUE.bits())
        .unwrap();
    (db, processed, val)
}

fn num(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

fn posts(rx: &mut EventReader) -> usize {
    let mut n = 0;
    while rx.try_recv().is_ok() {
        n += 1;
    }
    n
}

async fn go(db: &PvDatabase, how: i16) -> Result<(), CaError> {
    db.put_record_field_from_ca_no_notify("R", "GO", EpicsValue::Short(how))
        .await
}

#[epics_macros_rs::epics_test]
async fn a_refused_write_leaves_the_record_processable() {
    let (db, processed, mut val) = ioc().await;
    posts(&mut val);
    let put = go(&db, 1).await;
    assert!(
        matches!(put, Err(CaError::ProcessStatus(s)) if s.get() == -1),
        "the put's status, got {put:?}"
    );
    assert!(
        !db.get_record("R").unwrap().read().is_processing(),
        "PACT 0"
    );
    assert_eq!(num(&db, "R:F"), 0.0, "no forward link");
    assert_eq!(posts(&mut val), 0, "no monitor");

    let _ = go(&db, 1).await;
    assert_eq!(processed.load(Ordering::Relaxed), 2, "processed again");
    assert_eq!(num(&db, "R:FAIL"), 2.0, "and put again");
    assert_eq!(num(&db, "R:F"), 0.0);
}

#[epics_macros_rs::epics_test]
async fn a_refused_write_ends_the_put_callback() {
    let (db, processed, mut val) = ioc().await;
    posts(&mut val);
    for cycle in 1..=2 {
        let put = db
            .put_record_field_from_ca("R", "GO", EpicsValue::Short(1))
            .await
            .unwrap();
        if let Some(answered) = put.into_handle() {
            timeout(fact_budget::FACT_BUDGET, answered)
                .await
                .expect("the put callback ends")
                .unwrap();
        }
        assert_eq!(num(&db, "R.PACT"), 0.0);
        assert_eq!(num(&db, "R.PUTF"), 0.0);
        assert_eq!(processed.load(Ordering::Relaxed), cycle);
    }
    assert_eq!(num(&db, "R:F"), 0.0);
    assert_eq!(posts(&mut val), 0);
}

/// The timer it would wait for is never set.
#[epics_macros_rs::epics_test]
async fn a_refused_write_ahead_of_a_wait_ends_the_cycle() {
    let (db, processed, _val) = ioc().await;
    for cycle in 1..=2 {
        let put = go(&db, 2).await;
        assert!(matches!(put, Err(CaError::ProcessStatus(s)) if s.get() == -1));
        assert_eq!(num(&db, "R.PACT"), 0.0);
        assert_eq!(processed.load(Ordering::Relaxed), cycle);
    }
}
