//! C's `dbProcess` tests SDIS, the breakpoints and the trace as a cycle starts
//! (`dbAccess.c:504-569`). The callback that ends a record's wait calls
//! `prset->process` itself (`callback.c` `ProcessCallback`), so a cycle in its
//! wait completes whatever the gate reads by then, and `process()` leaves PACT
//! clear on every way out that is not another wait.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::task::{BlockingBridge, sleep};
use epics_base_rs::runtime::time::deadline_from_now;
use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::record::{
    FieldDesc, ProcessAction, ProcessOutcome, Record, RecordProcessResult,
};
use epics_base_rs::server::records::acalcout::AcalcoutRecord;
use epics_base_rs::server::records::scalcout::ScalcoutRecord;
use epics_base_rs::server::records::sseq::SseqRecord;
use epics_base_rs::server::records::swait::SwaitRecord;
use epics_base_rs::types::{DbFieldType, DbfCode, EpicsValue};

const DB: &str = r#"
record(ao, "GATE") { field(VAL, "0") }
record(ao, "T") {}
record(calc, "F") { field(INPA, "F") field(CALC, "A+1") }
record(ao, "SIM") { field(VAL, "7") }
record(sub, "FAIL") { field(SNAM, "minusOne") }
"#;

/// A record type, its fields, and where its 7 lands. Each waits out a delay
/// no test reaches, so only a resume ends it.
const WAITING: &[(&str, &str, &str)] = &[
    (
        "calcout",
        r#"field(CALC, "7") field(ODLY, "1e6") field(OUT, "T PP")"#,
        "T",
    ),
    (
        "scalcout",
        r#"field(CALC, "7") field(ODLY, "1e6") field(OUT, "T PP")"#,
        "T",
    ),
    (
        "acalcout",
        r#"field(CALC, "7") field(ODLY, "1e6") field(OUT, "T PP")"#,
        "T",
    ),
    // OUTN connects at iocRun alone: FLNK speaks for the second half.
    ("swait", r#"field(CALC, "7") field(ODLY, "1e6")"#, "W"),
    (
        "sseq",
        r#"field(DLY1, "1e6") field(DO1, "7") field(LNK1, "T PP")"#,
        "T",
    ),
    (
        "ai",
        r#"field(SIMM, "YES") field(SIOL, "SIM") field(SDLY, "1e6")"#,
        "W",
    ),
];

async fn ioc(records: &str) -> Arc<PvDatabase> {
    let (db, _) = IocBuilder::new()
        .register_record_type("scalcout", || Box::new(ScalcoutRecord::default()))
        .register_record_type("acalcout", || Box::new(AcalcoutRecord::default()))
        .register_record_type("swait", || Box::new(SwaitRecord::default()))
        .register_record_type("sseq", || Box::new(SseqRecord::default()))
        .register_record_type("scripted", || Box::new(Scripted::default()))
        .register_subroutine("minusOne", |_| Ok(-1))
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

async fn resume(db: &PvDatabase, name: &str) -> CaResult<()> {
    db.process_record_continuation(name, &mut ProcStack::new())
        .await
}

async fn gate(db: &PvDatabase, closed: bool) {
    db.put_pv("GATE", EpicsValue::Double(closed.into()))
        .await
        .unwrap();
}

async fn until(what: &str, mut done: impl FnMut() -> bool) {
    let deadline = deadline_from_now(fact_budget::FACT_BUDGET);
    while !done() {
        assert!(Instant::now() < deadline, "{what}");
        sleep(Duration::from_millis(2)).await;
    }
}

fn shell(db: &Arc<PvDatabase>, line: &'static str) {
    let (db, bridge) = (Arc::clone(db), BlockingBridge::capture());
    std::thread::spawn(move || IocShell::new(db, bridge).execute_line(line))
        .join()
        .unwrap()
        .unwrap();
}

#[epics_macros_rs::epics_test]
async fn a_gate_closed_during_the_wait_stops_the_next_cycle_only() {
    for (rtype, fields, target) in WAITING {
        let db = ioc(&format!(
            r#"record({rtype}, "W") {{ field(SDIS, "GATE") field(FLNK, "F") {fields} }}"#
        ))
        .await;
        process(&db, "W").await;
        assert_eq!(num(&db, "W.PACT"), 1.0, "{rtype} waits");

        gate(&db, true).await;
        resume(&db, "W").await.unwrap();
        let done = format!("{rtype} is done");
        until(&done, || num(&db, "W.PACT") == 0.0).await;
        assert_eq!(num(&db, target), 7.0, "{rtype} finished its cycle");
        assert_eq!(num(&db, "F"), 1.0, "{rtype} ran its FLNK");

        process(&db, "W").await;
        assert_eq!(num(&db, "W.PACT"), 0.0, "{rtype} is disabled");
        assert_eq!(num(&db, "W.DISA"), 1.0, "{rtype} read the gate");

        gate(&db, false).await;
        process(&db, "W").await;
        assert_eq!(num(&db, "W.PACT"), 1.0, "{rtype} waits again");
    }
}

/// `sseqRecord.c` `special(ABORT)` ends a delay through the same callback.
#[epics_macros_rs::epics_test]
async fn a_gate_closed_during_the_wait_leaves_an_abort_to_finish() {
    let db = ioc(
        r#"record(sseq, "W") { field(SDIS, "GATE") field(DLY1, "1e6") field(DO1, "7") field(LNK1, "T PP") }"#,
    )
    .await;
    process(&db, "W").await;
    gate(&db, true).await;
    db.put_pv("W.ABORT", EpicsValue::Short(1)).await.unwrap();
    until("the abort finishes", || num(&db, "W.PACT") == 0.0).await;
    assert_eq!(num(&db, "W.BUSY"), 0.0);
    assert_eq!(num(&db, "T"), 0.0, "an aborted step sends nothing");
}

/// `devAiSoftCallback.c` holds PACT until its source's own cycle ends.
#[epics_macros_rs::epics_test]
async fn a_gate_closed_during_the_wait_leaves_a_callback_read_to_finish() {
    let db = ioc(
        r#"record(calcout, "SRC") { field(CALC, "7") field(ODLY, "1e6") }
           record(ai, "W") { field(SDIS, "GATE") field(FLNK, "F") field(DTYP, "Async Soft Channel") field(INP, "SRC CA") }"#,
    )
    .await;
    process(&db, "W").await;
    assert_eq!(num(&db, "W.PACT"), 1.0, "waits for SRC");
    gate(&db, true).await;
    resume(&db, "SRC").await.unwrap();
    until("the read finishes", || num(&db, "W.PACT") == 0.0).await;
    assert_eq!((num(&db, "W"), num(&db, "F")), (7.0, 1.0));
}

/// A breakpoint is a `dbProcess` test too: set during the wait, it stops the
/// next cycle, not the one it finds waiting.
#[epics_macros_rs::epics_test]
async fn a_breakpoint_set_during_the_wait_leaves_the_cycle_to_finish() {
    let db =
        ioc(r#"record(calcout, "W") { field(CALC, "7") field(ODLY, "1e6") field(OUT, "T PP") }"#)
            .await;
    process(&db, "W").await;
    shell(&db, "dbb W");
    resume(&db, "W").await.unwrap();
    assert_eq!((num(&db, "W.PACT"), num(&db, "T")), (0.0, 7.0));
    shell(&db, "dbd W");
}

static FIELDS: &[FieldDesc] = &[
    FieldDesc::new("VAL", DbFieldType::Double, false),
    FieldDesc::new("END", DbFieldType::Short, false),
    FieldDesc {
        declared_dbf: DbfCode::Outlink,
        ..FieldDesc::new("OUT", DbFieldType::String, false)
    },
    FieldDesc {
        declared_dbf: DbfCode::Outlink,
        ..FieldDesc::new("OK", DbFieldType::String, false)
    },
];

const ENDS: &[&str] = &[
    "complete",
    "error",
    "no emit",
    "notify",
    "return",
    "wait",
    "return after a put",
];

/// Waits, then ends its resumed pass as `ENDS[END]` says.
#[derive(Default)]
struct Scripted {
    end: i16,
    out: String,
    ok: String,
    waiting: bool,
}

impl Scripted {
    fn wait() -> ProcessOutcome {
        ProcessOutcome {
            actions: vec![ProcessAction::ReprocessAfter(Duration::from_secs(
                1_000_000,
            ))],
            ..ProcessOutcome::async_pending()
        }
    }
    /// Puts 1, 2, … through `links`, returning at the first that fails.
    fn put_or_return(links: &[&'static str]) -> ProcessOutcome {
        let put = |(link_field, n): (&&'static str, i32)| ProcessAction::WriteDbLinkOrReturn {
            link_field,
            value: EpicsValue::Double(n.into()),
        };
        ProcessOutcome::complete_with(links.iter().zip(1..).map(put).collect::<Vec<_>>())
    }
}

impl Record for Scripted {
    fn record_type(&self) -> &'static str {
        "scripted"
    }
    fn process(&mut self) -> CaResult<ProcessOutcome> {
        self.waiting = !self.waiting;
        if self.waiting {
            return Ok(Self::wait());
        }
        match ENDS[self.end as usize] {
            "complete" => Ok(ProcessOutcome::complete()),
            "error" => Err(CaError::InvalidValue("scripted".into())),
            "no emit" => Ok(ProcessOutcome::complete_no_emit()),
            "notify" => Ok(ProcessOutcome {
                result: RecordProcessResult::AsyncPendingNotify(Vec::new()),
                ..ProcessOutcome::complete()
            }),
            "return" => Ok(Self::put_or_return(&["OUT"])),
            "wait" => Ok(Self::wait()),
            "return after a put" => Ok(Self::put_or_return(&["OK", "OUT", "OK"])),
            end => unreachable!("{end}"),
        }
    }
    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        match name {
            "VAL" => Some(EpicsValue::Double(0.0)),
            "END" => Some(EpicsValue::Short(self.end)),
            "OUT" => Some(EpicsValue::String(self.out.clone().into())),
            "OK" => Some(EpicsValue::String(self.ok.clone().into())),
            _ => None,
        }
    }
    fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        match name {
            "VAL" => {}
            "END" => self.end = value.to_f64().unwrap_or(0.0) as i16,
            "OUT" => self.out = value.text_g(),
            "OK" => self.ok = value.text_g(),
            _ => return Err(CaError::FieldNotFound(name.into())),
        }
        Ok(())
    }
    fn declared_fields(&self) -> &'static [FieldDesc] {
        FIELDS
    }
}

#[epics_macros_rs::epics_test]
async fn a_resumed_pass_leaves_pact_set_only_to_wait_again() {
    for (end, how) in ENDS.iter().enumerate() {
        let db = ioc(&format!(
            r#"record(scripted, "W") {{ field(END, "{end}") field(OUT, "FAIL PP") field(OK, "T") }}"#
        ))
        .await;
        process(&db, "W").await;
        assert_eq!(num(&db, "W.PACT"), 1.0, "{how}: waits");
        let status = resume(&db, "W").await;
        let returned = how.starts_with("return");
        let failed = returned || *how == "error";
        assert_eq!(status.is_err(), failed, "{how}: {status:?}");
        let waits = *how == "wait";
        assert_eq!(num(&db, "W.PACT"), f64::from(u8::from(waits)), "{how}");
        let landed = *how == "return after a put";
        assert_eq!(num(&db, "T"), f64::from(u8::from(landed)), "{how}");
        if returned {
            process(&db, "W").await;
            assert_eq!(num(&db, "W.PACT"), 1.0, "{how}: waits again");
        }
    }
}
