//! C `processCallback` calls `dbCaPutLinkCallback` itself, under the record's
//! lock (`sseqRecord.c:717-782`), so a step's put is in the link's work list
//! before `processNextLink` asks for the next step, whichever `cbLow` thread
//! runs that one.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::background::callback_executor::{
    CallbackPriority, set_parallel_threads,
};
use epics_base_rs::runtime::task::timeout;
use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::database::{
    LinkDbfType, LinkMetadata, LinkPutOp, LinkRef, LinkSet, PvDatabase,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{FieldDesc, ProcessOutcome, Record};
use epics_base_rs::server::records::sseq::SseqRecord;
use epics_base_rs::types::{DbFieldType, EpicsValue};

type Puts = Arc<Mutex<Vec<f64>>>;

/// Takes every put as it is sent; a put with a callback is answered once
/// `answers` is set.
struct Sent {
    puts: Puts,
    answers: Arc<AtomicBool>,
}

#[epics_base_rs::async_trait]
impl LinkSet for Sent {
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
        op: LinkPutOp,
    ) -> Result<(), String> {
        self.puts.lock().unwrap().push(value.to_f64().unwrap());
        while op == LinkPutOp::Async && !self.answers.load(Ordering::SeqCst) {
            epics_base_rs::runtime::task::sleep(Duration::from_millis(1)).await;
        }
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

/// The local target: takes every put it is processed by.
struct Taken {
    val: f64,
    puts: Puts,
}

impl Record for Taken {
    fn record_type(&self) -> &'static str {
        "taken"
    }
    fn process(&mut self) -> CaResult<ProcessOutcome> {
        self.puts.lock().unwrap().push(self.val);
        Ok(ProcessOutcome::complete())
    }
    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        (name == "VAL").then_some(EpicsValue::Double(self.val))
    }
    fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        assert_eq!(name, "VAL");
        self.val = value.to_f64().unwrap();
        Ok(())
    }
    fn declared_fields(&self) -> &'static [FieldDesc] {
        static VAL: &[FieldDesc] = &[FieldDesc::new("VAL", DbFieldType::Double, false)];
        VAL
    }
}

/// `Q` puts 1, 2 and 3 through `links`, `waits` giving each step's `WAITn`.
struct Ioc {
    db: Arc<PvDatabase>,
    puts: Puts,
    answers: Arc<AtomicBool>,
}

impl Ioc {
    async fn new(threads: usize, links: [&str; 3], waits: [&str; 3]) -> Self {
        set_parallel_threads(threads, Some(CallbackPriority::Low));
        let (puts, answers) = (Puts::default(), Arc::new(AtomicBool::new(true)));
        let mut q = String::from("record(sseq, \"Q\") {\n");
        for (i, (link, wait)) in links.iter().zip(waits).enumerate() {
            let n = i + 1;
            q += &format!(
                "field(DO{n}, \"{n}\") field(LNK{n}, {link}) field(WAIT{n}, \"{wait}\")\n"
            );
        }
        q += "field(FLNK, \"ENDED\") }\nrecord(calc, \"ENDED\") { field(CALC, \"VAL+1\") }\n";
        let taken = puts.clone();
        let sent = Arc::new(Sent {
            puts: puts.clone(),
            answers: answers.clone(),
        });
        let pva = sent.clone();
        let ioc = IocBuilder::new()
            .register_record_type("sseq", || Box::new(SseqRecord::default()))
            .register_link_type("pva", move |db| async move {
                db.register_link_set("pva", pva).await;
                Vec::new()
            })
            .db_string(&q, &HashMap::new())
            .unwrap()
            .record(
                "D",
                Taken {
                    val: 0.0,
                    puts: taken,
                },
            )
            .build_ioc()
            .await
            .unwrap();
        let db = ioc.database().clone();
        db.register_link_set("ca", sent).await;
        assert!(ioc.run().await);
        Self { db, puts, answers }
    }

    async fn put(&self, field: &str) {
        self.db
            .put_record_field_from_ca_no_notify("Q", field, EpicsValue::Short(1))
            .await
            .unwrap();
    }

    fn read(&self, field: &str) -> f64 {
        let v = self.db.get_pv(format!("Q.{field}")).unwrap();
        v.to_f64().unwrap()
    }

    async fn until(&self, what: &str, fact: impl Fn() -> bool) {
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !fact() {
            assert!(Instant::now() < deadline, "{what}");
            epics_base_rs::runtime::task::sleep(Duration::from_millis(1)).await;
        }
    }

    /// One whole sequence and what it sent.
    async fn sequence(&self) -> Vec<f64> {
        self.put("PROC").await;
        self.until("the sequence ends", || self.read("BUSY") == 0.0)
            .await;
        self.db.sync_external_link_puts().await;
        std::mem::take(&mut *self.puts.lock().unwrap())
    }
}

const CA: [&str; 3] = ["\"A CA\"", "\"B CA\"", "\"C CA\""];
const ONE_CA: [&str; 3] = ["\"A CA\"", "\"A CA\"", "\"A CA\""];
const PVA: [&str; 3] = [r#""{pva:\"A\"}""#, r#""{pva:\"B\"}""#, r#""{pva:\"C\"}""#];
const DB: [&str; 3] = ["\"D PP\"", "\"D PP\"", "\"D PP\""];

/// A step that waits yet lets every later one go.
const W: &str = "AfterA";
const N: &str = "NoWait";

async fn every_sequence_is_in_order(threads: usize, links: [&str; 3], waits: [&str; 3]) {
    let ioc = Ioc::new(threads, links, waits).await;
    let mut late = Vec::new();
    for _ in 0..200 {
        let sent = ioc.sequence().await;
        if sent != [1.0, 2.0, 3.0] {
            late.push(sent);
        }
    }
    assert!(late.is_empty(), "{} of 200: {:?}", late.len(), late[0]);
}

macro_rules! in_order {
    ($($name:ident: $threads:expr, $links:expr, $waits:expr;)*) => {$(
        #[epics_base_rs::epics_test]
        async fn $name() {
            // The worker count of the low band is the process's.
            if own_process::rerun_with_env::<&str>(&[]) {
                return;
            }
            every_sequence_is_in_order($threads, $links, $waits).await;
        }
    )*};
}

in_order! {
    a_first_step_that_waits_keeps_its_place: 8, CA, [W, N, N];
    a_middle_step_that_waits_keeps_its_place: 8, CA, [N, W, N];
    a_last_step_that_waits_keeps_its_place: 8, CA, [N, N, W];
    steps_that_all_wait_keep_their_places: 8, CA, [W, W, W];
    a_step_that_waits_keeps_its_place_on_one_thread: 1, CA, [W, N, N];
    steps_to_one_pv_leave_the_last_value: 8, ONE_CA, [W, N, N];
    a_wait_on_a_pva_link_keeps_its_place: 8, PVA, [W, N, N];
    a_wait_on_a_db_link_keeps_its_place: 8, DB, [W, N, N];
}

/// `putCallbackCB` ends an aborted sequence once the put it waits for is
/// answered (`sseqRecord.c:563-576`), and no later step puts.
#[epics_base_rs::epics_test]
async fn an_abort_before_the_answer_ends_the_sequence_at_the_answer() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new(8, CA, ["Wait", N, N]).await;
    ioc.answers.store(false, Ordering::SeqCst);
    ioc.put("PROC").await;
    ioc.until("the first step waits", || ioc.read("WTG1") == 1.0)
        .await;
    ioc.put("ABORT").await;
    ioc.until("the put is sent", || !ioc.puts.lock().unwrap().is_empty())
        .await;
    assert_eq!((ioc.read("BUSY"), ioc.read("WTG1")), (1.0, 1.0));
    ioc.answers.store(true, Ordering::SeqCst);
    ioc.until("the answer ends the sequence", || ioc.read("BUSY") == 0.0)
        .await;
    assert_eq!(ioc.read("WTG1"), 0.0);
    ioc.db.sync_external_link_puts().await;
    assert_eq!(*ioc.puts.lock().unwrap(), [1.0]);
}

/// Between two plain steps, one that waits for its answer over CA.
#[epics_base_rs::epics_test]
async fn plain_steps_go_before_and_after_one_that_waits() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = Ioc::new(8, [DB[0], CA[0], DB[0]], [N, "Wait", N]).await;
    let mut posts = Vec::new();
    let start_wait_end: [(&str, &[f64]); 2] =
        [("Q.BUSY", &[1.0, 0.0]), ("Q.WTG2", &[0.0, 1.0, 0.0])];
    for (field, expected) in start_wait_end {
        let subscribed = DbSubscription::subscribe(&ioc.db, field).await;
        posts.push((field, expected, subscribed.unwrap()));
    }
    ioc.answers.store(false, Ordering::SeqCst);
    ioc.put("PROC").await;
    let sent = || ioc.puts.lock().unwrap().clone();
    ioc.until("the step that waits is sent", || sent() == [1.0, 2.0])
        .await;
    let ended = || ioc.db.get_pv("ENDED").unwrap().to_f64().unwrap();
    assert_eq!((ioc.read("WTG2"), ended()), (1.0, 0.0));
    ioc.answers.store(true, Ordering::SeqCst);
    ioc.until("the sequence ends", || ioc.read("BUSY") == 0.0)
        .await;
    assert_eq!((sent(), ended()), (vec![1.0, 2.0, 3.0], 1.0));
    for (field, expected, posted) in &mut posts {
        for &value in *expected {
            let next = timeout(fact_budget::FACT_BUDGET, posted.recv_f64()).await;
            assert_eq!(next.expect(field), Some(value), "{field}");
        }
    }
}
