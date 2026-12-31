//! C `processNextLink` past the last step calls `process()` itself, under the
//! `dbScanLock` its caller holds (`sseqRecord.c:407-417`): from the last put to
//! `asyncFinish` nobody finds the record active, so no trigger is refused there.

use std::collections::HashMap;
use std::fmt::Debug;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, mpsc};
use std::time::{Duration, Instant};

use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::background::callback_executor::set_parallel_threads;
use epics_base_rs::runtime::task::{self, CallbackPriority, request_callback};
use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::database::{
    LinkDbfType, LinkMetadata, LinkPutOp, LinkRef, LinkSet, ProcStack, PvDatabase,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{FieldDesc, ProcessOutcome, Record};
use epics_base_rs::server::records::sseq::SseqRecord;
use epics_base_rs::types::{DbFieldType, EpicsValue};

/// Goes async at each pass, until the test completes it, and leaves a callback
/// on band Low, `Q`'s, that lasts until the test releases one.
struct Async {
    passes: f64,
    released: Arc<Mutex<mpsc::Receiver<()>>>,
}

impl Record for Async {
    fn record_type(&self) -> &'static str {
        "async"
    }
    fn process(&mut self) -> CaResult<ProcessOutcome> {
        self.passes += 1.0;
        let released = self.released.clone();
        request_callback(CallbackPriority::Low, move || {
            let _ = released.lock().unwrap().recv();
        })
        .unwrap();
        Ok(ProcessOutcome::async_pending())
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

/// A put with a callback is on its way until the test has answered as many.
#[derive(Default)]
struct Ca {
    sent: AtomicUsize,
    answered: AtomicUsize,
    returned: AtomicUsize,
}

#[epics_base_rs::async_trait]
impl LinkSet for Ca {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        true
    }
    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }
    async fn put_value(&self, _: LinkRef<'_>, _: EpicsValue, op: LinkPutOp) -> Result<(), String> {
        assert_eq!(op, LinkPutOp::Async);
        let nth = self.sent.fetch_add(1, Ordering::SeqCst);
        while self.answered.load(Ordering::SeqCst) <= nth {
            task::sleep(Duration::from_millis(1)).await;
        }
        self.returned.fetch_add(1, Ordering::SeqCst);
        Ok(())
    }
    fn link_metadata(&self, _: LinkRef<'_>) -> Option<LinkMetadata> {
        Some(LinkMetadata {
            dbf_type: Some(LinkDbfType::Double),
            element_count: Some(1),
            ..Default::default()
        })
    }
}

/// `Q`, and `N` whose forward link triggers it. `ENDED` counts `Q`'s ends with
/// the `BUSY` and `TIME` it finds, and its own forward link leads back to `Q`.
/// Band Low has one thread, which each pass of `N` takes until a `release`.
struct Ioc {
    db: Arc<PvDatabase>,
    ca: Arc<Ca>,
    release: mpsc::Sender<()>,
}

impl Ioc {
    async fn new(steps: &str, others: &str) -> Self {
        set_parallel_threads(1, Some(CallbackPriority::Low));
        let (release, released) = mpsc::channel();
        let ca = Arc::new(Ca::default());
        let ioc = IocBuilder::new()
            .register_record_type("sseq", || Box::new(SseqRecord::default()))
            .db_string(
                &format!(
                    r#"
                    record(sseq, "Q") {{ {steps} field(FLNK, "ENDED") }}
                    record(calc, "ENDED") {{
                        field(INPA, "Q.BUSY") field(CALC, "VAL+A") field(TSEL, "Q.TIME")
                        field(FLNK, "Q")
                    }}
                    record(calc, "MARK") {{ field(CALC, "VAL+1") }}
                    record(calc, "LAST") {{ field(CALC, "VAL+1") }}
                    {others}
                    "#
                ),
                &HashMap::new(),
            )
            .unwrap()
            .record(
                "N",
                Async {
                    passes: 0.0,
                    released: Arc::new(Mutex::new(released)),
                },
            )
            .build_ioc()
            .await
            .unwrap();
        let db = ioc.database().clone();
        db.register_link_set("ca", ca.clone()).await;
        assert!(ioc.run().await);
        db.put_record_field_from_ca("N", "FLNK", EpicsValue::String("Q".into()))
            .await
            .unwrap();
        Self { db, ca, release }
    }

    fn read<const N: usize>(&self, pvs: [&str; N]) -> [f64; N] {
        pvs.map(|pv| self.db.get_pv(pv).unwrap().to_f64().unwrap())
    }

    async fn until<const N: usize>(&self, what: &str, pvs: [&str; N], want: [f64; N]) {
        self.fact(what, || self.read(pvs), want).await;
    }

    async fn fact<T: PartialEq + Debug>(&self, what: &str, read: impl Fn() -> T, want: T) {
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        loop {
            let is = read();
            if is == want {
                return;
            }
            assert!(Instant::now() < deadline, "{what}: {is:?}, not {want:?}");
            task::sleep(Duration::from_millis(1)).await;
        }
    }

    /// A scan of `record`, no client's put: a busy target drops its trigger.
    async fn scan(&self, record: &str) {
        self.db
            .process_record_with_links(record, &mut ProcStack::new())
            .await
            .unwrap();
    }

    /// A client's put to `Q`.
    async fn put(&self, field: &str, value: i16) {
        self.db
            .put_record_field_from_ca_no_notify("Q", field, EpicsValue::Short(value))
            .await
            .unwrap();
    }

    /// Whatever the `scanOnce` ring holds has run.
    async fn once_queue_ran(&self) {
        let [mark] = self.read(["MARK"]);
        self.db.scan_once(b"MARK");
        self.until("the scanOnce ring", ["MARK"], [mark + 1.0])
            .await;
    }

    /// `N` is done: its forward link goes to `Q`.
    async fn complete_n(&self) {
        self.db.complete_async_record("N").await.unwrap();
    }

    fn time(&self, record: &str) -> Duration {
        let time = self.db.get_record(record).unwrap().read().common.time;
        time.since_unix_epoch()
    }
}

const STATE: [&str; 3] = ["Q.BUSY", "Q.RPRO", "ENDED"];

macro_rules! own_process_tests {
    ($($(#[$doc:meta])* async fn $name:ident() $body:block)*) => {$(
        $(#[$doc])*
        #[epics_macros_rs::epics_test]
        async fn $name() {
            // The worker count of the low band is the process's.
            if own_process::rerun_with_env::<&str>(&[]) {
                return;
            }
            $body
        }
    )*};
}

own_process_tests! {
    async fn a_plain_last_put_ends_its_sequence_before_its_target_is_done() {
        let ioc = Ioc::new(r#"field(DO1, "1") field(LNK1, "N PP")"#, "").await;
        let mut val = DbSubscription::subscribe(&ioc.db, "Q.VAL").await.unwrap();
        ioc.scan("Q").await;
        ioc.until("the last put", ["N"], [1.0]).await;
        assert_eq!(ioc.read(STATE), [0.0, 0.0, 1.0]);
        let posted = task::timeout(fact_budget::FACT_BUDGET, val.recv_f64()).await;
        assert!(matches!(posted, Ok(Some(_))), "VAL's post");
        // `recGblGetTimeStamp` is behind `recGblFwdLink` (:499-501).
        assert!(ioc.time("ENDED") < ioc.time("Q"));

        ioc.complete_n().await;
        assert_eq!(ioc.read(["Q.BUSY"]), [1.0], "N's trigger is taken");
        ioc.release.send(()).unwrap();
        ioc.until("the next sequence", ["Q.BUSY", "ENDED", "N"], [0.0, 2.0, 2.0]).await;
    }

    /// `putCallbackCB` ends the sequence in its own pass (:552-581).
    async fn the_callback_of_a_last_put_that_waits_ends_its_sequence() {
        let ioc = Ioc::new(
            r#"field(DO1, "1") field(LNK1, "A CA") field(WAIT1, "Wait")"#,
            "",
        )
        .await;
        ioc.scan("Q").await;
        ioc.fact("the put", || ioc.ca.sent.load(Ordering::SeqCst), 1).await;
        ioc.scan("Q").await;
        assert_eq!(ioc.read(STATE), [1.0, 0.0, 0.0]);
        ioc.ca.answered.store(1, Ordering::SeqCst);
        ioc.until("the end", STATE, [0.0, 0.0, 1.0]).await;
        ioc.scan("Q").await;
        assert_eq!(ioc.read(["Q.BUSY"]), [1.0], "the next trigger is taken");
    }

    /// The switch's `default:` arm (:790).
    async fn a_last_step_that_puts_nothing_ends_in_its_pass() {
        let ioc = Ioc::new(r#"field(DOL1, "N PP")"#, "").await;
        ioc.scan("Q").await;
        ioc.until("the last step", ["N"], [1.0]).await;
        assert_eq!(ioc.read(STATE), [0.0, 0.0, 1.0]);
    }

    async fn a_sequence_of_no_step_ends_in_the_pass_that_starts_it() {
        let ioc = Ioc::new(
            r#"field(SELM, "Mask") field(SELN, "0") field(DO1, "1") field(LNK1, "LAST.B PP")"#,
            "",
        )
        .await;
        ioc.scan("N").await;
        for ended in [1.0, 2.0] {
            ioc.scan("Q").await;
            assert_eq!(ioc.read(STATE), [0.0, 0.0, ended]);
        }
        assert_eq!(ioc.read(["LAST"]), [0.0]);
    }

    /// `asyncFinish` drops a reprocess asked for ahead of an abort (:483-490).
    async fn an_abort_by_the_last_puts_chain_ends_its_sequence_there() {
        let ioc = Ioc::new(
            r#"field(DO1, "1") field(LNK1, "N PP") field(DO2, "1") field(LNK2, "T PP")"#,
            r#"record(ao, "T") { field(OUT, "Q.ABORT") field(FLNK, "N") }"#,
        )
        .await;
        ioc.scan("Q").await;
        ioc.until("the first put", ["N"], [1.0]).await;
        ioc.put("PROC", 1).await;
        assert_eq!(ioc.read(STATE), [1.0, 1.0, 0.0]);
        ioc.complete_n().await;
        ioc.release.send(()).unwrap();
        ioc.until("the last put", ["N"], [2.0]).await;
        assert_eq!(ioc.read(STATE), [0.0, 0.0, 1.0]);
        assert_eq!(ioc.read(["Q.ABORT", "Q.ABORTING"]), [0.0, 0.0]);
        ioc.once_queue_ran().await;
        assert_eq!(ioc.read(STATE), [0.0, 0.0, 1.0], "the reprocess is dropped");

        ioc.complete_n().await;
        assert_eq!(ioc.read(["Q.BUSY"]), [1.0], "N's trigger is taken");
    }

    async fn a_reprocess_asked_for_in_a_sequence_makes_one_more() {
        let ioc = Ioc::new(
            r#"field(DO1, "1") field(LNK1, "N PP") field(DO2, "1") field(LNK2, "LAST.B PP")"#,
            "",
        )
        .await;
        ioc.scan("Q").await;
        ioc.until("the first put", ["N"], [1.0]).await;
        ioc.put("PROC", 1).await;
        assert_eq!(ioc.read(STATE), [1.0, 1.0, 0.0]);
        ioc.complete_n().await;
        for _ in 0..2 {
            ioc.release.send(()).unwrap();
        }
        ioc.until("the one more", ["Q.BUSY", "ENDED", "LAST"], [0.0, 2.0, 2.0]).await;
        ioc.once_queue_ran().await;
        assert_eq!(ioc.read(STATE), [0.0, 0.0, 2.0]);
    }

    /// `callbackRequest` brings the next step (:443-450): the record is active
    /// and not locked until then, in C as here.
    async fn a_trigger_between_two_steps_is_dropped() {
        let ioc = Ioc::new(
            r#"field(DO1, "1") field(LNK1, "N PP") field(DO2, "1") field(LNK2, "LAST.B PP")"#,
            "",
        )
        .await;
        ioc.scan("Q").await;
        ioc.until("the first put", ["N"], [1.0]).await;
        ioc.complete_n().await;
        assert_eq!(ioc.read(STATE), [1.0, 0.0, 0.0]);
        ioc.release.send(()).unwrap();
        ioc.until("the end", ["Q.BUSY", "ENDED", "LAST"], [0.0, 1.0, 1.0]).await;
        ioc.once_queue_ran().await;
        assert_eq!(ioc.read(["Q.BUSY", "ENDED", "N"]), [0.0, 1.0, 1.0]);
    }

    /// The second `ABORT` gives the callback up (:1194-1212). `R`, answered
    /// after it, has ended by the way the late answer takes.
    async fn a_put_callback_given_up_ends_no_later_sequence() {
        let ioc = Ioc::new(
            r#"field(SELM, "Specified") field(SELN, "1")
               field(DO1, "1") field(LNK1, "A CA") field(WAIT1, "Wait")
               field(DO2, "2") field(LNK2, "B CA") field(WAIT2, "Wait")"#,
            r#"record(sseq, "R") { field(DO1, "1") field(LNK1, "C CA") field(WAIT1, "Wait") }"#,
        )
        .await;
        let sent = || ioc.ca.sent.load(Ordering::SeqCst);
        ioc.scan("Q").await;
        ioc.fact("the first put", sent, 1).await;
        ioc.scan("R").await;
        ioc.fact("the put of R", sent, 2).await;
        for _ in 0..2 {
            ioc.put("ABORT", 1).await;
        }
        ioc.until("the abort", STATE, [0.0, 0.0, 1.0]).await;
        ioc.put("SELN", 2).await;
        ioc.scan("Q").await;
        ioc.fact("the second put", sent, 3).await;

        ioc.ca.answered.store(1, Ordering::SeqCst);
        ioc.fact("the late answer", || ioc.ca.returned.load(Ordering::SeqCst), 1).await;
        assert_eq!(ioc.read(["R.BUSY"]), [1.0]);
        ioc.ca.answered.store(2, Ordering::SeqCst);
        ioc.until("the end of R", ["R.BUSY"], [0.0]).await;
        assert_eq!(ioc.read(["Q.BUSY", "Q.WTG2", "ENDED"]), [1.0, 1.0, 1.0]);
        ioc.ca.answered.store(3, Ordering::SeqCst);
        ioc.until("the end", ["Q.BUSY", "Q.WTG2", "ENDED"], [0.0, 0.0, 2.0]).await;
    }
}
