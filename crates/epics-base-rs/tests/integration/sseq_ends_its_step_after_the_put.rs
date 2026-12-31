//! C `processCallback` puts a step's value, and the chain of the put runs, before
//! `processNextLink` asks for the next step (`sseqRecord.c:596-792`): what the
//! chain writes into the record decides the next delay and the end.

use std::collections::HashMap;
use std::sync::{Arc, Mutex, mpsc};
use std::time::{Duration, Instant};

use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::background::callback_executor::set_parallel_threads;
use epics_base_rs::runtime::task::{self, CallbackPriority, request_callback};
use epics_base_rs::server::database::{
    LinkDbfType, LinkPutDone, LinkPutOp, LinkRef, LinkSet, LinkShape, PutForms, PvDatabase,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{FieldDesc, ProcessOutcome, Record};
use epics_base_rs::server::records::sseq::SseqRecord;
use epics_base_rs::types::{DbFieldType, EpicsValue};

fn read(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

async fn until(what: &str, fact: impl Fn() -> bool) {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !fact() {
        assert!(Instant::now() < deadline, "{what}");
        task::sleep(Duration::from_millis(1)).await;
    }
}

/// `Q`, whose steps put into `T` and `N`; `T` writes on through `t`'s `OUT`.
/// `SEEN` counts its runs that find `Q` busy.
async fn ioc(steps: &str, t: &str) -> Arc<PvDatabase> {
    IocBuilder::new()
        .register_record_type("sseq", || Box::new(SseqRecord::default()))
        .db_string(
            &format!(
                r#"
                record(sseq, "Q") {{ {steps} field(FLNK, "ENDED") }}
                record(ao, "T") {{ {t} }}
                record(ao, "N") {{ }}
                record(calc, "SEEN") {{ field(INPA, "Q.BUSY") field(CALC, "VAL+A") }}
                record(calc, "ENDED") {{ field(CALC, "VAL+1") }}
                "#
            ),
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap()
        .0
}

/// A client's put with completion, up to its answer.
async fn put(db: &PvDatabase, field: &str, value: EpicsValue) {
    let answer = db
        .put_record_field_from_ca("Q", field, value)
        .await
        .unwrap()
        .into_handle();
    if let Some(answer) = answer {
        let answer = task::timeout(fact_budget::FACT_BUDGET, answer).await;
        assert!(matches!(answer, Ok(Ok(_))), "{field} is answered");
    }
}

async fn sequence(db: &PvDatabase) {
    let ended = read(db, "ENDED");
    put(db, "PROC", EpicsValue::Short(1)).await;
    assert_eq!((read(db, "Q.BUSY"), read(db, "ENDED")), (0.0, ended + 1.0));
}

#[epics_macros_rs::epics_test]
async fn an_abort_by_the_last_steps_chain_ends_with_its_sequence() {
    let db = ioc(
        r#"field(DO1, "1") field(LNK1, "T PP")"#,
        r#"field(OUT, "Q.ABORT")"#,
    )
    .await;
    sequence(&db).await;
    assert_eq!((read(&db, "Q.ABORT"), read(&db, "Q.ABORTING")), (0.0, 0.0));

    put(&db, "LNK1", EpicsValue::String("N PP".into())).await;
    put(&db, "DO1", EpicsValue::Double(7.0)).await;
    sequence(&db).await;
    assert_eq!(read(&db, "N"), 7.0, "the next sequence is not aborted");
}

#[epics_macros_rs::epics_test]
async fn an_abort_by_an_earlier_steps_chain_drops_the_later_ones() {
    let db = ioc(
        r#"field(DO1, "1") field(LNK1, "T PP") field(DLY2, "600") field(DO2, "7") field(LNK2, "N PP")"#,
        r#"field(OUT, "Q.ABORT")"#,
    )
    .await;
    sequence(&db).await;
    assert_eq!((read(&db, "Q.ABORT"), read(&db, "N")), (0.0, 0.0));
}

#[epics_macros_rs::epics_test]
async fn an_abort_in_a_delay_leaves_the_step_unput() {
    let db = ioc(r#"field(DO1, "1") field(LNK1, "N PP")"#, "").await;
    sequence(&db).await;

    put(&db, "DLY1", EpicsValue::Double(600.0)).await;
    put(&db, "DO1", EpicsValue::Double(7.0)).await;
    let write = |field| db.put_record_field_from_ca_no_notify("Q", field, EpicsValue::Short(1));
    write("PROC").await.unwrap();
    until("the sequence runs", || read(&db, "Q.BUSY") == 1.0).await;
    write("ABORT").await.unwrap();
    until("the sequence has ended", || read(&db, "Q.BUSY") == 0.0).await;
    assert_eq!(read(&db, "N"), 1.0);
}

/// `processCallback` asks for an abort ahead of the `DOLn` read and
/// `processNextLink` behind the put (`sseqRecord.c:621`, `:446`).
#[epics_macros_rs::epics_test]
async fn an_abort_by_a_steps_own_read_comes_after_its_put() {
    let db = ioc(
        r#"field(DOL1, "T PP") field(LNK1, "N PP")"#,
        r#"field(VAL, "3") field(OUT, "Q.ABORT")"#,
    )
    .await;
    for _ in 0..3 {
        put(&db, "DO1", EpicsValue::Double(0.0)).await;
        sequence(&db).await;
        assert_eq!((read(&db, "Q.ABORT"), read(&db, "Q.ABORTING")), (0.0, 0.0));
        assert_eq!(read(&db, "N"), 3.0);
    }
}

#[epics_macros_rs::epics_test]
async fn an_abort_by_a_steps_own_read_drops_the_later_ones() {
    let db = ioc(
        r#"field(DO1, "5") field(LNK1, "N.HOPR") field(DLY2, "0.01") field(DOL2, "T PP")
           field(LNK2, "N.LOPR") field(DLY3, "600") field(DO3, "7") field(LNK3, "N.HIHI")"#,
        r#"field(VAL, "3") field(OUT, "Q.ABORT")"#,
    )
    .await;
    sequence(&db).await;
    let puts = ["N.HOPR", "N.LOPR", "N.HIHI"].map(|pv| read(&db, pv));
    assert_eq!(puts, [5.0, 3.0, 0.0]);
}

/// `process` holds `PACT` and `BUSY` over the `SELL` read
/// (`sseqRecord.c:300-317`).
#[epics_macros_rs::epics_test]
async fn an_abort_by_the_chain_of_sell_puts_no_step() {
    let db = ioc(
        r#"field(SELM, "Mask") field(SELL, "T PP") field(DO1, "7") field(LNK1, "N PP")"#,
        r#"field(VAL, "1") field(OUT, "Q.ABORT") field(FLNK, "SEEN")"#,
    )
    .await;
    for n in [1.0, 2.0] {
        sequence(&db).await;
        assert_eq!((read(&db, "SEEN"), read(&db, "N")), (n, 0.0));
        assert_eq!((read(&db, "Q.ABORT"), read(&db, "Q.ABORTING")), (0.0, 0.0));
    }
}

/// An `ABORT` behind `asyncFinish` stays for the next start, which raises no
/// `BUSY` (`sseqRecord.c:302`) and so refuses the one its own end brings.
#[epics_macros_rs::epics_test]
async fn an_abort_by_every_forward_link_stops_every_other_sequence() {
    let db = ioc(
        r#"field(DO1, "1") field(LNK1, "SEEN.PROC")"#,
        r#"field(VAL, "1") field(OUT, "Q.ABORT")"#,
    )
    .await;
    db.put_record_field_from_ca("ENDED", "FLNK", EpicsValue::String("T".into()))
        .await
        .unwrap();
    for (steps, abort) in [(1.0, 1.0), (1.0, 0.0), (2.0, 1.0), (2.0, 0.0), (3.0, 1.0)] {
        sequence(&db).await;
        assert_eq!((read(&db, "SEEN"), read(&db, "Q.ABORT")), (steps, abort));
    }

    // One refused on the idle record takes the stored one away (`:1173-1178`).
    let refused = db.put_record_field_from_ca("Q", "ABORT", EpicsValue::Short(1));
    assert!(refused.await.is_err());
    sequence(&db).await;
    assert_eq!((read(&db, "SEEN"), read(&db, "Q.ABORT")), (4.0, 1.0));
}

#[epics_macros_rs::epics_test]
async fn an_abort_by_one_forward_link_stops_one_sequence() {
    let db = ioc(
        r#"field(DO1, "1") field(LNK1, "SEEN.PROC")"#,
        r#"field(VAL, "1") field(OUT, "Q.ABORT")"#,
    )
    .await;
    let flnk =
        |to: &str| db.put_record_field_from_ca("ENDED", "FLNK", EpicsValue::String(to.into()));
    flnk("T").await.unwrap();
    sequence(&db).await;
    flnk("").await.unwrap();
    for steps in [1.0, 2.0, 3.0] {
        sequence(&db).await;
        assert_eq!((read(&db, "SEEN"), read(&db, "Q.ABORT")), (steps, 0.0));
    }
}

/// C asks for the callback twice here, and the second one runs the sequence
/// again from the idle record (`sseqRecord.c:1187-1188` beside `:446`).
#[epics_macros_rs::epics_test]
async fn a_second_abort_by_a_steps_own_read_ends_the_sequence_once() {
    let db = ioc(
        r#"field(DOL1, "T PP") field(LNK1, "N.HOPR") field(DO2, "5") field(LNK2, "N.LOPR")
           field(DO3, "7") field(LNK3, "N.HIHI")"#,
        r#"field(VAL, "3") field(OUT, "Q.ABORT") field(FLNK, "AGAIN") }
           record(ao, "AGAIN") { field(VAL, "1") field(OUT, "Q.ABORT")"#,
    )
    .await;
    for _ in 0..2 {
        sequence(&db).await;
        let puts = ["N.HOPR", "N.LOPR", "N.HIHI"].map(|pv| read(&db, pv));
        assert_eq!(puts, [3.0, 0.0, 0.0]);
    }
}

#[epics_macros_rs::epics_test]
async fn a_refused_put_of_the_last_step_alarms_its_sequence() {
    let db = ioc(r#"field(DO1, "1") field(LNK1, "N.SEVR")"#, "").await;
    sequence(&db).await;
    assert_eq!([read(&db, "Q.STAT"), read(&db, "Q.SEVR")], [14.0, 3.0]);
}

#[epics_macros_rs::epics_test]
async fn a_proc_by_the_chain_of_sell_starts_no_other_sequence() {
    let db = ioc(
        r#"field(SELM, "Mask") field(SELL, "T PP") field(DO1, "7") field(LNK1, "N PP")"#,
        r#"field(VAL, "1") field(OUT, "Q.PROC") field(FLNK, "SEEN")"#,
    )
    .await;
    for n in [1.0, 2.0] {
        sequence(&db).await;
        assert_eq!((read(&db, "SEEN"), read(&db, "N")), (n, 7.0));
    }
}

#[epics_macros_rs::epics_test]
async fn a_delay_taken_away_by_the_step_before_is_not_waited() {
    let db = ioc(
        r#"field(DO1, "0") field(LNK1, "T PP") field(DLY2, "600") field(DO2, "7") field(LNK2, "N PP")"#,
        r#"field(OUT, "Q.DLY2")"#,
    )
    .await;
    sequence(&db).await;
    assert_eq!(read(&db, "N"), 7.0);
}

#[epics_macros_rs::epics_test]
async fn a_delay_written_by_the_step_before_is_waited() {
    let db = ioc(
        r#"field(DO1, "0.5") field(LNK1, "T PP") field(DO2, "7") field(LNK2, "N PP")"#,
        r#"field(OUT, "Q.DLY2")"#,
    )
    .await;
    sequence(&db).await;
    let time = |record: &str| {
        let time = db.get_record(record).unwrap().read().common.time;
        time.since_unix_epoch()
    };
    let between = time("N") - time("T");
    assert!(between >= Duration::from_millis(400), "{between:?}");
}

/// Its first pass leaves a callback on band Low that lasts until `held` ends.
struct HoldsTheBand {
    passes: f64,
    held: Mutex<Option<mpsc::Receiver<()>>>,
}

impl Record for HoldsTheBand {
    fn record_type(&self) -> &'static str {
        "holds_the_band"
    }
    fn process(&mut self) -> CaResult<ProcessOutcome> {
        self.passes += 1.0;
        if let Some(held) = self.held.get_mut().unwrap().take() {
            request_callback(CallbackPriority::Low, move || {
                let _ = held.recv();
            })
            .unwrap();
        }
        Ok(ProcessOutcome::complete())
    }
    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        (name == "VAL").then_some(EpicsValue::Double(self.passes))
    }
    fn put_field(&mut self, _: &str, _: EpicsValue) -> CaResult<()> {
        Ok(())
    }
    fn declared_fields(&self) -> &'static [FieldDesc] {
        static VAL: &[FieldDesc] = &[FieldDesc::new("VAL", DbFieldType::Double, false)];
        VAL
    }
}

/// `PACT` holds until `asyncFinish`: a `PROC` before it asks for one more
/// sequence (`dbAccess.c`, `RPRO`), as one during a delay does.
#[epics_macros_rs::epics_test]
async fn a_proc_between_the_last_put_and_the_end_runs_the_sequence_again() {
    // The worker count of the low band is the process's.
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    set_parallel_threads(1, Some(CallbackPriority::Low));
    let (release, held) = mpsc::channel();
    let db = IocBuilder::new()
        .register_record_type("sseq", || Box::new(SseqRecord::default()))
        .db_string(
            r#"
            record(sseq, "Q") { field(DO1, "1") field(LNK1, "T PP") field(FLNK, "ENDED") }
            record(calc, "ENDED") { field(CALC, "VAL+1") }
            "#,
            &HashMap::new(),
        )
        .unwrap()
        .record(
            "T",
            HoldsTheBand {
                passes: 0.0,
                held: Mutex::new(Some(held)),
            },
        )
        .build()
        .await
        .unwrap()
        .0;
    let state = || ["Q.BUSY", "Q.RPRO", "ENDED", "T"].map(|pv| read(&db, pv));
    let proc = || db.put_record_field_from_ca_no_notify("Q", "PROC", EpicsValue::Short(1));
    proc().await.unwrap();
    until("the last put", || read(&db, "T") == 1.0).await;
    proc().await.unwrap();
    assert_eq!(state(), [1.0, 1.0, 0.0, 1.0]);
    release.send(()).unwrap();
    until("the end", || state() == [0.0, 0.0, 2.0, 2.0]).await;
}

/// Tells its target's type, `Double`, only as it sends.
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
    async fn put_forms_done(
        &self,
        _: LinkRef<'_>,
        _: Option<&[u8]>,
        forms: PutForms,
        _: LinkPutOp,
    ) -> (LinkPutDone, Result<(), String>) {
        let double = LinkShape {
            dbf_type: Some(LinkDbfType::Double),
            element_count: Some(1),
        };
        let value = forms.for_target(Some(double)).unwrap();
        self.0.lock().unwrap().push(value.to_f64().unwrap());
        (LinkPutDone::Callback, Ok(()))
    }
}

/// Such a link's put is on its way when the step ends, so no chain of its
/// target is in time for the next delay.
#[epics_macros_rs::epics_test]
async fn a_step_to_a_target_that_tells_no_type_goes_on_once() {
    let pva = Arc::new(Untyped::default());
    let lset = pva.clone();
    let ioc = IocBuilder::new()
        .register_record_type("sseq", || Box::new(SseqRecord::default()))
        .register_link_type("pva", move |db| async move {
            db.register_link_set("pva", lset).await;
            Vec::new()
        })
        .db_string(
            r#"
            record(sseq, "Q") {
                field(DO1, "5") field(LNK1, {pva:"X"})
                field(DO2, "6") field(LNK2, "N.A PP")
                field(DO3, "7") field(LNK3, {pva:"X"})
                field(FLNK, "ENDED")
            }
            record(calc, "N") { field(CALC, "VAL+1") }
            record(calc, "ENDED") { field(CALC, "VAL+1") }
            "#,
            &HashMap::new(),
        )
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = ioc.database().clone();
    assert!(ioc.run().await);
    for n in [1.0, 2.0] {
        sequence(&db).await;
        assert_eq!((read(&db, "N"), read(&db, "ENDED")), (n, n));
        db.sync_external_link_puts().await;
        assert_eq!(std::mem::take(&mut *pva.0.lock().unwrap()), [5.0, 7.0]);
    }
}
