//! C hands a CA put to `dbCaTask` and makes a PVA one on the record's own
//! thread (`dbCa.c:593-595`, `pvalink_lset.cpp:568-672`), so nothing orders
//! the two. Here a PVA put or forward leaves once the CA puts its record or
//! its processing chain made before it are handed over, of those whose target
//! may see its own: one of the same lock set, or both in other IOCs, or both
//! here and one a group or simple PV.

use std::collections::{HashMap, HashSet};
use std::num::NonZeroU64;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock, Weak};
use std::time::{Duration, Instant};

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::task::{sleep, timeout};
use epics_base_rs::runtime::time::{deadline_from_now, duration_from_secs};
use epics_base_rs::server::database::{
    AsyncDbHandle, FieldPut, HeldInstance, LinkDbfType, LinkForward, LinkMetadata, LinkPutDone,
    LinkPutOp, LinkRef, LinkSet, LinkShape, PutAdmission, PvDatabase, StagedValue, Unsent,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{
    CommonFields, FieldDesc, ProcessAction, ProcessActions, ProcessOutcome, Record,
};
use epics_base_rs::server::records::sseq::SseqRecord;
use epics_base_rs::server::records::swait::SwaitRecord;
use epics_base_rs::types::{DbFieldType, DbfCode, EpicsValue, RecordName};
use fact_budget::FACT_BUDGET;

/// How long a slow target is watched to hold up what waits for it.
#[cfg(tokio_backend)]
const LONG: Duration = Duration::from_millis(100);

const SOURCES: usize = 30;
const ROUNDS: usize = 40;

/// What a target's `A` was as a put of the link set reached it; NaN of one
/// not read.
type Reached = Arc<Mutex<Vec<(String, f64)>>>;

/// A `pva` link set over records of this database and of another IOC, and the
/// network half of the `ca` one, whose `GONE` loses its connection each time
/// a put is staged on it. It reads the targets of `db`, each as soon as the
/// lock set is free; beside a slow target nobody may wait for that.
#[derive(Clone, Default)]
struct Pva {
    db: Option<Arc<OnceLock<Weak<PvDatabase>>>>,
    reached: Reached,
    connection: Arc<AtomicU64>,
    first: Option<Arc<First>>,
}

/// The first put to reach the link set says so and is on its way until told to
/// go on, or the test has failed.
struct First {
    begins: std::sync::mpsc::Sender<()>,
    told: Mutex<std::sync::mpsc::Receiver<()>>,
}

impl Pva {
    fn reach(&self, target: &[u8]) {
        let target = String::from_utf8_lossy(target).into_owned();
        let a = self.db.as_ref().map_or(f64::NAN, |db| {
            let db = db.get().and_then(Weak::upgrade).expect("the database");
            let record = target.split('.').next().unwrap();
            number(&db, &format!("{record}.A"))
        });
        self.reached.lock().unwrap().push((target, a));
        if let Some(First { begins, told }) = self.first.as_deref() {
            let _ = begins.send(());
            let _ = told.lock().unwrap().recv();
        }
    }
}

#[epics_base_rs::async_trait]
impl LinkSet for Pva {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        true
    }
    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }
    async fn put_value(
        &self,
        link: LinkRef<'_>,
        _: EpicsValue,
        _: LinkPutOp,
    ) -> Result<(), String> {
        self.reach(link.name);
        Ok(())
    }
    fn admit_put(&self, link: LinkRef<'_>) -> (PutAdmission, Option<NonZeroU64>) {
        let staged_on = || 1 + self.connection.fetch_add(2, Ordering::Relaxed);
        let connection = (link.name == b"GONE").then(staged_on);
        (
            PutAdmission::Connected,
            connection.and_then(NonZeroU64::new),
        )
    }
    async fn put_staged(
        &self,
        link: LinkRef<'_>,
        _: Option<&[u8]>,
        value: StagedValue,
    ) -> (LinkPutDone, Result<(), String>) {
        let now = NonZeroU64::new(1 + self.connection.load(Ordering::Relaxed));
        match value.take(LinkShape::default(), now) {
            Ok((value, op)) => (LinkPutDone::Callback, self.put_value(link, value, op).await),
            Err(Unsent::ConnectionLost) => (LinkPutDone::NotIssued, Err("lost".into())),
            Err(Unsent::Answer(done, answer)) => (done, answer),
        }
    }
    fn link_metadata(&self, _: LinkRef<'_>) -> Option<LinkMetadata> {
        Some(LinkMetadata {
            dbf_type: Some(LinkDbfType::Double),
            element_count: Some(1),
            ..Default::default()
        })
    }
    fn forward_handle(&self, link: LinkRef<'_>) -> Box<dyn LinkForward> {
        Box::new(Forward(self.clone(), link.name.to_vec()))
    }
}

struct Forward(Pva, Vec<u8>);

impl LinkForward for Forward {
    fn admission(&self) -> PutAdmission {
        PutAdmission::Connected
    }
    fn forward(&self) {
        self.0.reach(&self.1);
    }
}

fn number(db: &PvDatabase, name: &str) -> f64 {
    db.get_pv(name).unwrap().to_f64().unwrap()
}

async fn dbpf(db: &PvDatabase, name: &str, value: EpicsValue) {
    let (record, field) = name.split_once('.').unwrap();
    let put = db.put_record_field_from_ca_no_notify(record, field, value);
    put.await.unwrap();
}

/// A put to its `VAL` puts it through `COUTP`, as the scaler's `special()`
/// does, then processes the record. A pass puts through `DOUTP` when it is
/// over, as the throttle's `delayFuncCallback` does, and counts that in `VAL`.
/// A put to its `CNT` scans it, as the scaler's, and one to its `ONCE`, by its
/// handle, as the sscan's. With `ACQT` its first pass
/// waits so long and forwards nothing, but consumes `RPRO`, as the mca's.
#[derive(Default)]
struct PutsBesideItsPass {
    val: f64,
    coutp: String,
    doutp: String,
    cnt: f64,
    acqt: f64,
    passes: u32,
    queued: Vec<ProcessAction>,
    own: Option<(String, AsyncDbHandle)>,
}

const fn output_link(name: &'static str) -> FieldDesc {
    FieldDesc {
        declared_dbf: DbfCode::Outlink,
        ..FieldDesc::new(name, DbFieldType::String, false)
    }
}

static PUTS_BESIDE_ITS_PASS: &[FieldDesc] = &[
    FieldDesc::new("VAL", DbFieldType::Double, false),
    output_link("COUTP"),
    output_link("DOUTP"),
    FieldDesc::new("CNT", DbFieldType::Double, false),
    FieldDesc::new("ACQT", DbFieldType::Double, false),
    FieldDesc::new("ONCE", DbFieldType::Double, false),
];

impl Record for PutsBesideItsPass {
    fn record_type(&self) -> &'static str {
        "puts_beside_its_pass"
    }
    fn process_passive_fields(&self) -> &'static [&'static str] {
        &["VAL"]
    }
    fn process(&mut self) -> CaResult<ProcessOutcome> {
        if self.acqt > 0.0 {
            self.passes += 1;
            let acquired = duration_from_secs(self.acqt);
            return Ok(match self.passes {
                1 => ProcessOutcome {
                    actions: vec![ProcessAction::ReprocessAfter(acquired)],
                    ..ProcessOutcome::async_pending()
                },
                2 => ProcessOutcome::complete_with(vec![ProcessAction::ConsumeRpro]),
                _ => ProcessOutcome::complete(),
            });
        }
        let mut owes = Vec::new();
        if !self.doutp.is_empty() {
            owes.push(ProcessAction::ValuePutAfter(Duration::from_millis(1)));
        }
        Ok(ProcessOutcome::complete_with(owes))
    }
    fn should_fire_forward_link(&self) -> bool {
        self.passes != 2
    }
    fn delayed_value_put(&mut self) -> ProcessActions {
        self.val += 1.0;
        let mut actions = ProcessActions::new();
        actions.push(ProcessAction::WriteDbLink {
            link_field: "DOUTP",
            value: EpicsValue::Double(self.val),
        });
        actions
    }
    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        match name {
            "VAL" => Some(EpicsValue::Double(self.val)),
            "COUTP" => Some(EpicsValue::String(self.coutp.clone().into())),
            "DOUTP" => Some(EpicsValue::String(self.doutp.clone().into())),
            "CNT" => Some(EpicsValue::Double(self.cnt)),
            "ACQT" => Some(EpicsValue::Double(self.acqt)),
            "ONCE" => Some(EpicsValue::Double(0.0)),
            _ => None,
        }
    }
    fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        match name {
            "VAL" => self.val = value.to_f64().unwrap(),
            "COUTP" => self.coutp = value.text_g(),
            "DOUTP" => self.doutp = value.text_g(),
            "CNT" => self.cnt = value.to_f64().unwrap(),
            "ACQT" => self.acqt = value.to_f64().unwrap(),
            "ONCE" => {}
            _ => return Err(CaError::FieldNotFound(name.into())),
        }
        Ok(())
    }
    fn declared_fields(&self) -> &'static [FieldDesc] {
        PUTS_BESIDE_ITS_PASS
    }
    fn special(&mut self, field: &str, after: bool, _: &CommonFields) -> CaResult<()> {
        if after && field == "VAL" {
            self.queued.push(ProcessAction::WriteDbLink {
                link_field: "COUTP",
                value: EpicsValue::Double(self.val),
            });
        }
        if after && field == "CNT" {
            self.queued.push(ProcessAction::ScanOnce);
        }
        if after && field == "ONCE" {
            let (name, db) = self.own.as_ref().unwrap();
            db.scan_once(name);
        }
        Ok(())
    }
    fn set_async_context(&mut self, name: RecordName, db: AsyncDbHandle) {
        self.own = Some((name.to_string(), db));
    }
    fn take_special_actions(&mut self) -> Vec<ProcessAction> {
        std::mem::take(&mut self.queued)
    }
}

async fn ioc_of(records: &str) -> (Arc<PvDatabase>, Reached) {
    let pva = Pva {
        db: Some(Arc::default()),
        ..Pva::default()
    };
    ioc_with(pva, records, |ioc| ioc).await
}

async fn ioc_with(
    pva: Pva,
    records: &str,
    more: impl FnOnce(IocBuilder) -> IocBuilder,
) -> (Arc<PvDatabase>, Reached) {
    own_process::assert_alone("an IOC");
    let lset = Arc::new(pva.clone());
    let ioc = more(IocBuilder::new())
        .register_record_type("sseq", || Box::new(SseqRecord::default()))
        .register_record_type("puts_beside_its_pass", || {
            Box::new(PutsBesideItsPass::default())
        })
        .register_record_type("swait", || Box::new(SwaitRecord::default()))
        .register_link_type("pva", move |db| async move {
            db.register_link_set("ca", lset.clone()).await;
            db.register_link_set("pva", lset).await;
            Vec::new()
        })
        .db_string(records, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = Arc::clone(ioc.database());
    if let Some(reads) = &pva.db {
        reads.set(Arc::downgrade(&db)).unwrap();
    }
    assert!(ioc.run().await);
    (db, pva.reached)
}

/// On a runtime with several threads to put from; the hosted build's test
/// runtime has one.
fn on_the_runtime_of_an_ioc(test: impl Future<Output = ()>) {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    #[cfg(tokio_backend)]
    epics_base_rs::runtime::task::ioc_runtime_builder()
        .build()
        .expect("the runtime")
        .block_on(test);
    #[cfg(not(tokio_backend))]
    epics_base_rs::runtime::task::test_block_on(test);
}

enum By {
    Scan,
    /// Each round's are answered before the next.
    PutCallback,
    /// Three passes a round, one on the other's heels.
    ScanThrice,
    /// The round's number, put to `VAL`.
    PutToVal,
}

async fn until(what: &str, mut holds: impl FnMut() -> bool) {
    let deadline = deadline_from_now(FACT_BUDGET);
    while !holds() {
        assert!(Instant::now() < deadline, "{what}");
        sleep(Duration::from_millis(1)).await;
    }
}

/// Each pass of `S#` counts up its `VAL`, which reaches `T#.A` through a CA
/// link; then a PVA link puts to `T#`. As many CA puts of others are before
/// it.
fn every_pva_put_finds_the_value(source: &str, by: By) {
    on_the_runtime_of_an_ioc(async {
        let of_all = |records: &str| -> String {
            (0..SOURCES)
                .map(|n| records.replace('#', &n.to_string()))
                .collect()
        };
        let (db, reached) = ioc_of(&of_all(&format!(
            r#"
record(ao, "P#") {{ field(OUT, "U#.PROC CA") }}
record(calc, "U#") {{ field(CALC, "VAL+1") }}
record(calc, "T#") {{ field(CALC, "A") }}
{source}"#
        )))
        .await;
        for round in 1..=ROUNDS {
            for n in 0..SOURCES {
                db.process_record(&format!("P{n}")).await.unwrap();
            }
            let mut owed = Vec::new();
            let passes = if matches!(by, By::ScanThrice) { 3 } else { 1 };
            for n in 0..SOURCES {
                let source = format!("S{n}");
                if matches!(by, By::PutCallback) {
                    let one = EpicsValue::Double(1.0);
                    let put = db.put_record_field_from_ca(&source, "PROC", one).await;
                    owed.extend(put.unwrap().into_handle());
                } else if matches!(by, By::PutToVal) {
                    let value = EpicsValue::Double(round as f64);
                    let put = db.put_record_field_from_ca(&source, "VAL", value).await;
                    put.unwrap();
                } else {
                    for _ in 0..passes {
                        db.process_record(&source).await.unwrap();
                    }
                }
            }
            for answer in owed {
                timeout(FACT_BUDGET, answer)
                    .await
                    .expect("the put is answered")
                    .expect("the put succeeded");
            }
            until("a PVA put to each target", || {
                let reached = reached.lock().unwrap();
                let targets: HashSet<_> = reached.iter().map(|(target, ..)| target).collect();
                targets.len() == SOURCES
            })
            .await;
            // The next round's forward to a record still at its steps would be
            // dropped, as in C.
            until("every record idle", || {
                db.all_record_names().iter().all(|name| {
                    let pact = db.get_pv(format!("{name}.PACT")).unwrap();
                    pact.to_f64() == Some(0.0)
                })
            })
            .await;
            db.sync_external_link_puts().await;
            let mut last = HashMap::new();
            for (target, a) in std::mem::take(&mut *reached.lock().unwrap()) {
                last.insert(target, a);
            }
            let value = (round * passes) as f64;
            let without: Vec<_> = last.into_iter().filter(|(_, a)| *a != value).collect();
            assert!(
                without.is_empty(),
                "round {round}: put without it: {without:?}"
            );
        }
    });
}

#[test]
fn a_forward_link() {
    every_pva_put_finds_the_value(
        r#"record(calcout, "S#") { field(CALC, "VAL+1") field(OUT, "T#.A CA") field(FLNK, {pva:"T#"}) }"#,
        By::Scan,
    );
}

#[test]
fn a_forward_link_of_a_pass_a_put_callback_waits_for() {
    every_pva_put_finds_the_value(
        r#"record(calcout, "S#") { field(CALC, "VAL+1") field(OUT, "T#.A CA") field(FLNK, {pva:"T#"}) }"#,
        By::PutCallback,
    );
}

#[test]
fn a_forward_link_behind_a_put_of_special() {
    every_pva_put_finds_the_value(
        r#"record(puts_beside_its_pass, "S#") { field(COUTP, "T#.A CA") field(FLNK, {pva:"T#"}) }"#,
        By::PutToVal,
    );
}

/// The value and the forward of one PVA link, each pass's behind its own CA
/// put.
#[test]
fn a_value_and_a_forward_of_three_passes() {
    every_pva_put_finds_the_value(
        r#"
record(calcout, "S#") { field(CALC, "VAL+1") field(OUT, "T#.A CA") field(FLNK, "V#") }
record(ao, "V#") { field(OUT, {pva:"T#"}) field(FLNK, {pva:"T#"}) }"#,
        By::ScanThrice,
    );
}

#[test]
fn an_output_link_of_the_next_record() {
    every_pva_put_finds_the_value(
        r#"
record(calcout, "S#") { field(CALC, "VAL+1") field(OUT, "T#.A CA") field(FLNK, "V#") }
record(ao, "V#") { field(OUT, {pva:"T#"}) }"#,
        By::Scan,
    );
}

#[test]
fn a_link_between_two_ca_links() {
    every_pva_put_finds_the_value(
        r#"
record(calc, "S#") { field(CALC, "VAL+1") field(FLNK, "D#") }
record(dfanout, "D#") {
    field(OMSL, "closed_loop") field(DOL, "S#")
    field(OUTA, "T#.A CA") field(OUTB, {pva:"T#"}) field(OUTC, "T#.B CA")
}"#,
        By::Scan,
    );
}

#[test]
fn a_step_of_a_seq() {
    every_pva_put_finds_the_value(
        r#"
record(calc, "S#") { field(CALC, "VAL+1") field(FLNK, "Q#") }
record(seq, "Q#") {
    field(DOL1, "S#") field(LNK1, "T#.A CA")
    field(DO2, "1") field(LNK2, {pva:"T#"})
    field(DO3, "1") field(LNK3, "T#.B CA")
}"#,
        By::Scan,
    );
}

#[test]
fn a_step_of_an_sseq() {
    every_pva_put_finds_the_value(
        r#"
record(calc, "S#") { field(CALC, "VAL+1") field(FLNK, "Q#") }
record(sseq, "Q#") {
    field(DOL1, "S#") field(LNK1, "T#.A CA")
    field(DO2, "1") field(LNK2, {pva:"T#"})
    field(DO3, "1") field(LNK3, "T#.B CA")
}"#,
        By::Scan,
    );
}

/// Each step waits for the link before it.
#[test]
fn a_step_of_an_sseq_that_waits() {
    every_pva_put_finds_the_value(
        r#"
record(calc, "S#") { field(CALC, "VAL+1") field(FLNK, "Q#") }
record(sseq, "Q#") {
    field(DOL1, "S#") field(LNK1, "T#.A CA") field(WAIT1, "Wait")
    field(DO2, "1") field(LNK2, {pva:"T#"}) field(WAIT2, "Wait")
    field(DO3, "1") field(LNK3, "T#.B CA") field(WAIT3, "Wait")
}"#,
        By::PutCallback,
    );
}

/// For the field a pass is put to: the holds of `R`'s device put to `S` and
/// `PUTB`.
const HOLDS: &str = "R";

async fn pass_by(db: &PvDatabase, field: &str) {
    if field != HOLDS {
        return dbpf(db, field, EpicsValue::Double(1.0)).await;
    }
    for name in ["S", "PUTB"] {
        put_in_a_hold_of_r(&db.async_handle(), name);
    }
}

/// `R`'s device puts to `name`, in a hold of its own.
fn put_in_a_hold_of_r(device: &AsyncDbHandle, name: &str) {
    let put = device.with_held("R", |held| device_puts(held, device, name));
    assert!(put.is_some());
}

fn device_puts(held: &HeldInstance<'_>, device: &AsyncDbHandle, name: &str) {
    let to = device.name_to_dbaddr(name, None).unwrap();
    let put = held.db_put_field(&to, EpicsValue::Double(1.0));
    assert!(matches!(put, FieldPut::Done(Ok(()))));
}

/// The puts of `passes` to `A`, then to `B`, through PVA links, while the first
/// of all is on its way: the last to `A` leaves before the last to `B`, as the
/// record's thread makes them in C. Each pass is put to, then waited for until
/// `DONE` has counted so many to their end.
fn passes_that_overrun_one_leave_in_order(records: &str, passes: &[(&str, f64)]) {
    let first = if passes[0].0 == HOLDS {
        HOLDS
    } else {
        "S.PROC"
    };
    on_the_runtime_of_an_ioc(async {
        let (begins, begun) = std::sync::mpsc::channel();
        let (go_on, told) = std::sync::mpsc::channel();
        let told = Mutex::new(told);
        let pva = Pva {
            first: Some(Arc::new(First { begins, told })),
            ..Pva::default()
        };
        let records = format!(
            r#"
record(calc, "DONE") {{ field(CALC, "VAL+1") }}
record(ao, "LAST") {{ field(OUT, {{pva:"LAST"}}) }}
{records}"#
        );
        let (db, reached) = ioc_with(pva, &records, |ioc| ioc).await;
        let has_run = |runs: f64| {
            let db = &db;
            async move { until("a run ends", || number(db, "DONE") >= runs).await }
        };
        pass_by(&db, first).await;
        until("the first put begins", || begun.try_recv().is_ok()).await;
        has_run(1.0).await;
        for &(pass, runs) in passes {
            pass_by(&db, pass).await;
            has_run(runs).await;
        }
        db.process_record("LAST").await.unwrap();
        drop(go_on);
        let left = || {
            let reached = reached.lock().unwrap();
            (reached.iter().map(|(target, _)| target.clone())).collect::<Vec<_>>()
        };
        until("the last put leaves", || left().ends_with(&["LAST".into()])).await;
        let in_order = ["B", "A", "B", "LAST"].map(String::from);
        assert!(left().ends_with(&in_order), "{:?}", left());
    });
}

#[test]
fn the_values_of_two_records() {
    passes_that_overrun_one_leave_in_order(
        r#"
record(ao, "S") { field(OUT, {pva:"A"}) field(FLNK, "PUTB") }
record(ao, "PUTB") { field(OUT, {pva:"B"}) field(FLNK, "DONE") }"#,
        &[("S.PROC", 2.0)],
    );
}

#[test]
fn the_forwards_of_a_fanout() {
    passes_that_overrun_one_leave_in_order(
        r#"
record(fanout, "S") { field(LNK1, {pva:"A"}) field(LNK2, {pva:"B"}) field(FLNK, "DONE") }"#,
        &[("S.PROC", 2.0)],
    );
}

/// A device puts to the two, each in a hold of its own.
#[test]
fn the_values_of_two_holds() {
    passes_that_overrun_one_leave_in_order(
        r#"
record(ao, "R") { }
record(ao, "S") { field(OUT, {pva:"A"}) }
record(ao, "PUTB") { field(OUT, {pva:"B"}) field(FLNK, "DONE") }"#,
        &[(HOLDS, 2.0)],
    );
}

/// Each step is made by a callback.
#[test]
fn the_steps_of_an_sseq() {
    passes_that_overrun_one_leave_in_order(
        r#"
record(sseq, "S") {
    field(DO1, "1") field(LNK1, {pva:"A"})
    field(DO2, "1") field(LNK2, {pva:"B"})
    field(FLNK, "DONE")
}"#,
        &[("S.PROC", 2.0)],
    );
}

/// The last pass finds `BUSY` active and leaves it `RPRO`.
#[test]
fn a_value_of_a_run_asked_of_a_busy_record() {
    passes_that_overrun_one_leave_in_order(
        r#"
record(ao, "S") { field(OUT, {pva:"A"}) field(FLNK, "BUSY") }
record(sseq, "BUSY") { field(DLY1, ".2") field(DO1, "1") field(LNK1, "X") field(FLNK, "PUTB") }
record(ao, "X") { }
record(ao, "PUTB") { field(OUT, {pva:"B"}) field(FLNK, "DONE") }"#,
        &[("BUSY.PROC", 1.0), ("S.PROC", 3.0)],
    );
}

/// `S` puts to `A` and then, by `asks`, for a run of `BUSY`, which it finds
/// active at last and whose own pass goes on to its end before that one's.
fn a_run_asked_of_a_busy_record_whose_own_goes_on(asks: &str) {
    passes_that_overrun_one_leave_in_order(
        &format!(
            r#"
record(ao, "S") {{ field(OUT, "X CA") field(FLNK, "PUTA") }}
record(ao, "PUTA") {{ field(OUT, {{pva:"A"}}) field(FLNK, "ASKS") }}
{asks}
record(sseq, "BUSY") {{ field(DLY1, ".2") field(DO1, "1") field(LNK1, "Y CA") field(FLNK, "PUTB") }}
record(ao, "X") {{ }}
record(ao, "Y") {{ }}
record(ao, "PUTB") {{ field(OUT, {{pva:"B"}}) field(FLNK, "DONE") }}"#
        ),
        &[("BUSY.PROC", 2.0), ("BUSY.PROC", 2.0), ("S.PROC", 4.0)],
    );
}

#[test]
fn a_run_by_rpro_whose_own_goes_on() {
    a_run_asked_of_a_busy_record_whose_own_goes_on(
        r#"record(fanout, "ASKS") { field(LNK1, "BUSY") }"#,
    );
}

#[test]
fn a_run_an_async_soft_input_asks_for_whose_own_goes_on() {
    a_run_asked_of_a_busy_record_whose_own_goes_on(
        r#"record(ai, "ASKS") { field(DTYP, "Async Soft Channel") field(INP, "BUSY.DO1") }"#,
    );
}

/// `S#` puts to `T#.C` through a PVA link behind a CA put of its own, and the
/// next record of the scan list, which made none, puts to `T#`: a value to
/// process it with.
#[test]
fn two_records_puts_to_one_target_stay_in_order() {
    on_the_runtime_of_an_ioc(async {
        let of_all = |records: &str| -> String {
            (0..SOURCES)
                .map(|n| records.replace('#', &n.to_string()))
                .collect()
        };
        let (db, reached) = ioc_of(&of_all(
            r#"
record(ao, "S#") { field(OUT, "U#.A CA") field(FLNK, "V#") }
record(ao, "V#") { field(OUT, {pva:"T#.C"}) }
record(ao, "VALUE#") { field(OUT, {pva:"T#"}) }
record(ao, "FORWARD#") { field(FLNK, {pva:"T#"}) }
record(calc, "U#") { field(CALC, "A") }
record(calc, "T#") { field(INPB, "U#") }"#,
        ))
        .await;
        for round in 0..ROUNDS {
            let next = ["VALUE", "FORWARD"][round % 2];
            for n in 0..SOURCES {
                db.process_record(&format!("S{n}")).await.unwrap();
                db.process_record(&format!("{next}{n}")).await.unwrap();
            }
            let count = || reached.lock().unwrap().len();
            until("each put arrives", || count() == 2 * SOURCES).await;
            let mut order: HashMap<String, Vec<String>> = HashMap::new();
            for (target, ..) in std::mem::take(&mut *reached.lock().unwrap()) {
                let record = target.split('.').next().unwrap().to_string();
                order.entry(record).or_default().push(target);
            }
            let turned: Vec<_> = order
                .values()
                .filter(|puts| !puts[0].contains('.'))
                .collect();
            assert!(turned.is_empty(), "round {round}, {next}: {turned:?}");
        }
    });
}

/// `records` beside `HELD` and `LATER`, which process until told to go on, or
/// the test has failed: `begun` once one does. A CA put to it takes as long. On the exec
/// backend one thread runs every link's puts, and they keep it.
#[cfg(tokio_backend)]
struct Held {
    db: Arc<PvDatabase>,
    reached: Reached,
    begun: std::sync::mpsc::Receiver<()>,
    go_on: std::sync::mpsc::Sender<()>,
}

#[cfg(tokio_backend)]
impl Held {
    async fn beside(records: &str) -> Self {
        use std::sync::mpsc::channel;

        let (go_on, told) = channel::<()>();
        let told = Mutex::new(told);
        let (begins, begun) = channel();
        let records = format!(
            r#"
record(sub, "HELD") {{ field(SNAM, "held") }}
record(sub, "LATER") {{ field(SNAM, "held") }}
{records}"#
        );
        let (db, reached) = ioc_with(Pva::default(), &records, |ioc| {
            ioc.register_subroutine("held", move |_| {
                begins.send(()).unwrap();
                let _ = told.lock().unwrap().recv();
                Ok(0)
            })
            .register_context_subroutine(
                "asksForR",
                Box::new(|_, asub| {
                    asub.scan_once(b"R");
                    Ok(0)
                }),
            )
        })
        .await;
        Self {
            db,
            reached,
            begun,
            go_on,
        }
    }

    async fn put(&self, name: &str, value: f64) {
        let value = EpicsValue::Double(value);
        self.db.put_pv(name, value).await.unwrap();
    }

    /// By a client, whose put a record that is active runs again for.
    async fn process(&self, name: &str) {
        let one = EpicsValue::Double(1.0);
        let answer = self.db.put_record_field_from_ca(name, "PROC", one).await;
        drop(answer.unwrap().into_handle());
    }

    fn targets(&self) -> Vec<String> {
        let reached = self.reached.lock().unwrap();
        reached.iter().map(|(target, _)| target.clone()).collect()
    }

    /// Puts to these and no other target leave, in this order.
    async fn leaves(&self, targets: &[&str]) {
        let all = async {
            while self.targets().len() < targets.len() {
                sleep(Duration::from_millis(1)).await;
            }
        };
        let _ = timeout(FACT_BUDGET, all).await;
        assert_eq!(self.targets(), targets);
    }

    /// The same, and those that are `behind` a CA put do not follow.
    async fn stays(&self, targets: &[&str], behind: &str) {
        self.leaves(targets).await;
        let waiting = Instant::now();
        until(behind, || waiting.elapsed() > LONG).await;
        assert_eq!(self.targets(), targets, "{behind}");
    }
}

/// `V` puts to `T0` in the pass that made the CA put to `HELD`, or once a delay
/// in it is over, then alone to `T1`, and to `T3` and `T4` as no chain asks for
/// its run, nor its device's event behind a CA put.
#[cfg(tokio_backend)]
fn a_later_run_waits_for_nothing(on: &str) {
    use epics_base_rs::server::device_support::{IoIntrAction, IoIntrRun};

    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(&(format!(
            r#"record(ao, "FIRST") {{ field(OUT, "HELD.PROC CA") field(FLNK, "{on}") }}"#
        ) + r#"
record(calcout, "DELAY") { field(CALC, "1") field(OOPT, "Every Time") field(ODLY, ".05") field(FLNK, "V") }
record(dfanout, "V") { field(SELM, "Specified") field(OUTA, {pva:"T0"}) field(OUTB, {pva:"T1"}) field(OUTC, {pva:"T3"}) field(OUTD, {pva:"T4"}) field(FLNK, "COUNT") }
record(calc, "COUNT") { field(CALC, "VAL+1") }
record(ao, "OTHER") { field(OUT, {pva:"T2"}) }
record(calc, "T0") { field(INPB, "HELD") }
record(calc, "T1") { field(INPB, "HELD") }
record(calc, "T2") { field(INPB, "HELD") }
record(calc, "T3") { field(INPB, "HELD") }
record(calc, "T4") { field(INPB, "HELD") }"#))
        .await;
        ioc.put("V.SELN", 1.0).await;
        ioc.db.process_record("FIRST").await.unwrap();
        until("the CA put begins", || ioc.begun.try_recv().is_ok()).await;
        until("V has run", || number(&ioc.db, "COUNT") == 1.0).await;
        ioc.put("V.SELN", 2.0).await;
        ioc.db.process_record("V").await.unwrap();
        ioc.db.process_record("OTHER").await.unwrap();
        until("the others leave", || ioc.targets().len() >= 2).await;
        ioc.put("V.SELN", 3.0).await;
        ioc.db.scan_once_behind_no_chain(b"V");
        until("the one asked for leaves", || ioc.targets().len() >= 3).await;
        ioc.put("V.SELN", 4.0).await;
        let device = ioc.db.async_handle();
        let ran = device.run_io_intr_callback_with("V", |_| IoIntrAction::ScanOnce);
        assert_eq!(ran, IoIntrRun::Ran);
        until("the event's leaves", || ioc.targets().len() >= 4).await;
        assert_eq!(ioc.targets(), ["T1", "T2", "T3", "T4"], "by {on}");
        ioc.go_on.send(()).unwrap();
        until("the one behind it leaves", || ioc.targets().len() == 5).await;
    });
}

#[cfg(tokio_backend)]
#[test]
fn a_chains_ca_put_holds_up_no_other_chain_nor_its_records_next_run() {
    a_later_run_waits_for_nothing("V");
}

#[cfg(tokio_backend)]
#[test]
fn nor_the_next_run_of_a_record_the_chain_reached_after_a_delay() {
    a_later_run_waits_for_nothing("DELAY");
}

/// `FIRST#`, of a chain whose CA put is to `HELD`, and of one whose CA put is
/// to another IOC and stands behind a stranger's to `HELD`: a PVA put waits for
/// it, as long as it takes, if its own target may see that one, and leaves at
/// once if neither that nor a PVA put before it on its side does.
#[cfg(tokio_backend)]
#[test]
fn a_pva_put_waits_for_the_ca_puts_its_target_may_see() {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(
            r#"
record(ao, "FIRST1") { field(OUT, "HELD.PROC CA") field(FLNK, "V") }
record(ao, "STRANGER") { field(OUT, "HELD.PROC CA") }
record(ao, "FIRST2") { field(OUT, "ELSE CA") field(FLNK, "V2") }
record(fanout, "V") {
    field(LNK1, {pva:"ALONE"}) field(LNK2, {pva:"READS_HELD"}) field(LNK3, {pva:"HELD"})
    field(LNK4, {pva:"AWAY"}) field(LNK5, {pva:"ALONE2"})
}
record(fanout, "V2") { field(LNK1, {pva:"ALONE"}) field(LNK2, {pva:"AWAY"}) }
record(calc, "READS_HELD") { field(INPB, "HELD") }
record(calc, "ALONE") { }
record(calc, "ALONE2") { }"#,
        )
        .await;
        ioc.db.process_record("FIRST1").await.unwrap();
        until("the CA put begins", || ioc.begun.try_recv().is_ok()).await;
        ioc.stays(&["ALONE", "AWAY"], "behind HELD").await;
        ioc.go_on.send(()).unwrap();
        let last = ["READS_HELD", "HELD", "ALONE2"];
        ioc.leaves(&[&["ALONE", "AWAY"], &last[..]].concat()).await;
        ioc.reached.lock().unwrap().clear();

        ioc.db.process_record("STRANGER").await.unwrap();
        until("a stranger's begins", || ioc.begun.try_recv().is_ok()).await;
        ioc.db.process_record("FIRST2").await.unwrap();
        ioc.stays(&["ALONE"], "behind ELSE").await;
        ioc.go_on.send(()).unwrap();
        ioc.leaves(&["ALONE", "ELSE", "AWAY"]).await;
    });
}

/// The same chain puts to `GROUP` and `TANK.1` while they are of another IOC, groups
/// of this one, which may have `HELD` for a member, and of another again.
#[cfg(tokio_backend)]
#[test]
fn a_pva_put_to_a_group_of_this_ioc_waits_for_a_ca_put_in_it() {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(
            r#"
record(ao, "FIRST") { field(OUT, "HELD.PROC CA") field(FLNK, "V") }
record(fanout, "V") { field(LNK1, {pva:"GROUP"}) field(LNK2, {pva:"TANK.1"}) field(LNK3, {pva:"AWAY"}) }"#,
        )
        .await;
        for (groups, first, last) in [
            (&[][..], &["GROUP", "TANK.1", "AWAY"][..], &[][..]),
            (&["GROUP", "TANK.1"], &["AWAY"], &["GROUP", "TANK.1"]),
            (&[], &["GROUP", "TANK.1", "AWAY"], &[]),
        ] {
            ioc.db.set_served_groups(groups.iter().copied());
            ioc.db.process_record("FIRST").await.unwrap();
            until("the CA put begins", || ioc.begun.try_recv().is_ok()).await;
            ioc.leaves(first).await;
            ioc.go_on.send(()).unwrap();
            ioc.leaves(&[first, last].concat()).await;
            ioc.reached.lock().unwrap().clear();
        }
    });
}

/// `A` may see `HELD`, which a CA put of the chain processes, `B` sees neither:
/// what the chain puts to `B` after `A` stays behind it, by value, by forward
/// and with callback.
#[cfg(tokio_backend)]
#[test]
fn the_pva_puts_of_a_chain_leave_in_its_order() {
    const RECORDS: &str = r#"
record(calc, "A") { field(INPB, "HELD") }
record(calc, "B") { }
record(ao, "FIRST") { field(OUT, "HELD.PROC CA") field(FLNK, "V") }"#;
    const PUT_A: &str = r#"record(ao, "V") { field(OUT, {pva:"A"}) field(FLNK, "W") }"#;
    const PUT_B: &str = r#"record(ao, "W") { field(OUT, {pva:"B"}) }"#;
    let shapes = [
        [PUT_A, PUT_B],
        [
            r#"record(ao, "V") { field(OUT, {pva:"A"}) field(FLNK, {pva:"B"}) }"#,
            "",
        ],
        [
            r#"record(fanout, "V") { field(LNK1, {pva:"A"}) field(LNK2, "W") }"#,
            PUT_B,
        ],
        [
            r#"record(fanout, "V") { field(LNK1, {pva:"A"}) field(LNK2, {pva:"B"}) }"#,
            "",
        ],
        [
            PUT_A,
            r#"record(sseq, "W") { field(DO1, "1") field(LNK1, {pva:"B"}) field(WAIT1, "Wait") }"#,
        ],
        [
            r#"record(sseq, "V") {
    field(DO1, "1") field(LNK1, {pva:"A"}) field(WAIT1, "After2")
    field(DO2, "1") field(LNK2, {pva:"B"}) field(WAIT2, "Wait")
}"#,
            "",
        ],
    ];
    on_the_runtime_of_an_ioc(async {
        let of_shape = |(n, shape): (usize, &[&str; 2])| {
            let text = [&[RECORDS], &shape[..]].concat().join("\n");
            ["A", "B", "FIRST", "V", "W"]
                .iter()
                .fold(text, |text, name| {
                    text.replace(&format!("\"{name}\""), &format!("\"{name}{n}\""))
                })
        };
        let records: Vec<_> = shapes.iter().enumerate().map(of_shape).collect();
        let ioc = Held::beside(&records.join("\n")).await;
        for n in 0..shapes.len() {
            let first = format!("FIRST{n}");
            ioc.db.process_record(&first).await.unwrap();
            until("the CA put begins", || ioc.begun.try_recv().is_ok()).await;
            ioc.stays(&[], &first).await;
            ioc.go_on.send(()).unwrap();
            ioc.leaves(&[&format!("A{n}"), &format!("B{n}")]).await;
            ioc.reached.lock().unwrap().clear();
        }
    });
}

/// The CA put it waits for stands behind a stranger's to `HELD`, and has lost
/// its connection by its turn.
#[cfg(tokio_backend)]
#[test]
fn a_ca_put_that_lost_its_connection_lets_go_of_the_pva_put_behind_it() {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(
            r#"
record(ao, "STRANGER") { field(OUT, "HELD.PROC CA") }
record(ao, "FIRST") { field(OUT, "GONE CA") field(FLNK, "V") }
record(ao, "V") { field(OUT, {pva:"AWAY"}) field(FLNK, "OTHER") }
record(ao, "OTHER") { field(OUT, {pva:"ALONE"}) }
record(calc, "ALONE") { }"#,
        )
        .await;
        ioc.db.process_record("STRANGER").await.unwrap();
        until("a stranger's begins", || ioc.begun.try_recv().is_ok()).await;
        ioc.db.process_record("FIRST").await.unwrap();
        ioc.leaves(&["ALONE"]).await;
        ioc.go_on.send(()).unwrap();
        ioc.leaves(&["ALONE", "AWAY"]).await;
    });
}

/// `T0` and `T1` see `U` alone, both behind the CA puts to `U` and to `LATER`,
/// which stand behind a stranger's to `HELD`. New links have `T1` see none of
/// them and `T0` see both.
#[cfg(tokio_backend)]
#[test]
fn a_link_put_moves_the_ca_puts_a_pva_put_waits_for() {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(
            r#"
record(ao, "STRANGER") { field(OUT, "HELD.PROC CA") }
record(ao, "FIRST") { field(OUT, "U.A CA") field(FLNK, "MORE") }
record(ao, "MORE") { field(OUT, "LATER.PROC CA") field(FLNK, "V") }
record(fanout, "V") { field(LNK1, {pva:"T1"}) field(LNK2, {pva:"T0"}) }
record(calc, "U") { }
record(calc, "T0") { field(INPB, "U") }
record(calc, "T1") { field(INPB, "U") }"#,
        )
        .await;
        let relink = |field, to: &str| dbpf(&ioc.db, field, EpicsValue::String(to.into()));
        ioc.db.process_record("STRANGER").await.unwrap();
        until("a stranger's begins", || ioc.begun.try_recv().is_ok()).await;
        ioc.db.process_record("FIRST").await.unwrap();
        relink("T1.INPB", "").await;
        ioc.stays(&["T1"], "behind U").await;
        relink("T0.INPC", "LATER").await;
        ioc.go_on.send(()).unwrap();
        until("the one to LATER begins", || ioc.begun.try_recv().is_ok()).await;
        ioc.stays(&["T1"], "behind LATER").await;
        ioc.go_on.send(()).unwrap();
        ioc.leaves(&["T1", "T0"]).await;
    });
}

/// `T` and a name of `U` leave this IOC before the second pass of `V`. `PV` comes to it before
/// the third and leaves it as its put waits.
#[cfg(tokio_backend)]
#[test]
fn a_target_that_leaves_the_ioc_waits_for_no_ca_put_to_it() {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(
            r#"
record(ao, "STRANGER") { field(OUT, "HELD.PROC CA") }
record(ao, "FIRST") { field(OUT, "U.A CA") field(FLNK, "V") }
record(fanout, "V") { field(LNK1, {pva:"PV"}) field(LNK2, {pva:"T"}) field(LNK3, {pva:"OLD"}) }
record(calc, "U") { alias("OLD") }
record(calc, "T") { field(INPB, "U") }"#,
        )
        .await;
        ioc.db.process_record("FIRST").await.unwrap();
        ioc.leaves(&["PV", "T", "OLD"]).await;
        for name in ["T", "OLD"] {
            assert!(ioc.db.remove_record(name).await);
        }
        ioc.db.process_record("STRANGER").await.unwrap();
        until("a stranger's begins", || ioc.begun.try_recv().is_ok()).await;
        ioc.db.process_record("FIRST").await.unwrap();
        let mut left = vec!["PV", "T", "OLD", "PV", "T", "OLD"];
        ioc.leaves(&left).await;
        ioc.db.add_pv("PV", EpicsValue::Long(0)).await.unwrap();
        ioc.db.process_record("FIRST").await.unwrap();
        left.extend(["T", "OLD"]);
        ioc.stays(&left, "behind U").await;
        ioc.db.remove_simple_pv("PV").await.unwrap();
        left.push("PV");
        ioc.leaves(&left).await;
        ioc.go_on.send(()).unwrap();
    });
}

/// `PV.X` is a PV of this IOC, and no field of a record. `T` goes by two names,
/// and by a third after a put to that.
#[cfg(tokio_backend)]
#[test]
fn a_put_goes_to_what_serves_its_channel() {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(
            r#"
record(ao, "STRANGER") { field(OUT, "HELD.PROC CA") }
record(ao, "FIRST") { field(OUT, "PV.X CA") field(FLNK, "V") }
record(fanout, "V") { field(LNK1, {pva:"T"}) field(LNK2, {pva:"AWAY"}) }
record(ao, "OTHER") { field(OUT, {pva:"T_TOO"}) }
record(ao, "THIRD") { field(OUT, {pva:"T_NEW"}) }
record(calc, "T") { alias("T_TOO") }"#,
        )
        .await;
        ioc.db.process_record("THIRD").await.unwrap();
        ioc.leaves(&["T_NEW"]).await;
        ioc.db.add_alias("T_NEW", "T").await.unwrap();
        // A CA link that first opens once PV.X is here is one to PV.X itself.
        ioc.db.sync_external_link_puts().await;
        ioc.db.add_pv("PV.X", EpicsValue::Long(0)).await.unwrap();
        ioc.db.process_record("STRANGER").await.unwrap();
        until("a stranger's begins", || ioc.begun.try_recv().is_ok()).await;
        ioc.db.process_record("FIRST").await.unwrap();
        ioc.stays(&["T_NEW", "AWAY"], "behind PV.X").await;
        for other in ["OTHER", "THIRD"] {
            ioc.db.process_record(other).await.unwrap();
        }
        ioc.stays(&["T_NEW", "AWAY"], "behind the put to T").await;
        ioc.go_on.send(()).unwrap();
        let after = ["T_NEW", "AWAY", "PV.X", "T", "T_TOO", "T_NEW"];
        ioc.leaves(&after).await;
    });
}

/// The target is in a run of its own when its CA put comes, and still is when
/// its PVA put does.
#[test]
fn a_put_to_a_busy_target_finds_the_value() {
    on_the_runtime_of_an_ioc(async {
        let (db, reached) = ioc_of(
            r#"
record(ao, "S") { field(OUT, "T.A CA") field(FLNK, {pva:"T"}) }
record(calc, "T") { }"#,
        )
        .await;
        db.get_record("T").unwrap().write().enter_pact();
        dbpf(&db, "S.VAL", EpicsValue::Double(1.0)).await;
        until("its PVA put arrives", || {
            !reached.lock().unwrap().is_empty()
        })
        .await;
        assert_eq!(*reached.lock().unwrap(), [("T".to_string(), 1.0)]);
    });
}

/// `S` puts to `T.C` behind a CA put to `U`, which `T` reads, and that one
/// stands behind two of other chains to `HELD`. `NEXT`, which made none, puts
/// to `T`: it stays behind `S`'s.
#[cfg(tokio_backend)]
#[test]
fn puts_to_one_target_wait_as_long_as_the_ca_put_of_the_first() {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(
            r#"
record(ao, "SLOW1") { field(OUT, "HELD.PROC CA") }
record(ao, "SLOW2") { field(OUT, "HELD.PROC CA") }
record(ao, "S") { field(OUT, "U.A CA") field(FLNK, "V") }
record(ao, "V") { field(OUT, {pva:"T.C"}) }
record(ao, "NEXT") { field(OUT, {pva:"T"}) }
record(ao, "OTHER") { field(OUT, {pva:"T2"}) }
record(calc, "U") { field(CALC, "A") }
record(calc, "T") { field(INPB, "U") }
record(calc, "T2") { }"#,
        )
        .await;
        ioc.db.process_record("SLOW1").await.unwrap();
        until("the first CA put begins", || ioc.begun.try_recv().is_ok()).await;
        for name in ["SLOW2", "S", "NEXT", "OTHER"] {
            ioc.db.process_record(name).await.unwrap();
        }
        ioc.stays(&["T2"], "behind the first").await;
        ioc.go_on.send(()).unwrap();
        until("the second CA put begins", || ioc.begun.try_recv().is_ok()).await;
        ioc.stays(&["T2"], "behind the second").await;
        ioc.go_on.send(()).unwrap();
        ioc.leaves(&["T2", "T.C", "T"]).await;
    });
}

/// `NEXT` puts to `T0` after its pass, behind the CA put to `HELD` of the
/// record before it, then `NEXT.VAL` or `COUNT` is no longer 0. `OTHER` shares
/// the lock set.
#[cfg(tokio_backend)]
fn a_put_after_the_pass_stays_behind(records: &str, counts: &str) {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(&format!(
            r#"
record(ao, "FIRST") {{ field(OUT, "HELD.PROC CA") field(FLNK, "NEXT") }}
record(ao, "OTHER") {{ field(DOL, "NEXT.VAL") field(OUT, {{pva:"T1"}}) }}
record(calc, "T0") {{ field(INPB, "HELD") }}
record(calc, "T1") {{ field(INPB, "HELD") }}
{records}"#
        ))
        .await;
        ioc.db.process_record("FIRST").await.unwrap();
        until("the CA put begins", || ioc.begun.try_recv().is_ok()).await;
        until("the put after the pass", || number(&ioc.db, counts) != 0.0).await;
        ioc.db.process_record("OTHER").await.unwrap();
        until("another chain's leaves", || !ioc.targets().is_empty()).await;
        assert_eq!(ioc.targets(), ["T1"]);
        ioc.go_on.send(()).unwrap();
        until("the one behind it leaves", || ioc.targets().len() == 2).await;
    });
}

/// `notifyCallback` calls `recGblFwdLink` (`swaitRecord.c:378-386`).
#[cfg(tokio_backend)]
#[test]
fn a_forward_link_from_a_swaits_put_callback() {
    a_put_after_the_pass_stays_behind(
        r#"
record(swait, "NEXT") { field(OUTN, "OUT") field(FLNK, "BOTH") }
record(ao, "OUT") { }
record(fanout, "BOTH") { field(LNK1, {pva:"T0"}) field(LNK2, "COUNT") }
record(calc, "COUNT") { field(CALC, "VAL+1") }"#,
        "COUNT",
    );
}

/// The put is still out when `NEXT` runs once more, of itself.
#[cfg(tokio_backend)]
#[test]
fn a_forward_link_from_a_swaits_put_callback_after_its_next_run() {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(
            r#"
record(ao, "FIRST") { field(OUT, "HELD.PROC CA") field(FLNK, "NEXT") }
record(swait, "NEXT") { field(CALC, "VAL+1") field(OUTN, "OUT.PROC") field(FLNK, "BOTH") }
record(calcout, "OUT") { field(CALC, "1") field(ODLY, ".5") }
record(fanout, "BOTH") { field(LNK1, {pva:"T0"}) field(LNK2, "COUNT") }
record(calc, "COUNT") { field(CALC, "VAL+1") }
record(calc, "T0") { field(INPB, "HELD") }"#,
        )
        .await;
        ioc.db.process_record("FIRST").await.unwrap();
        until("the CA put begins", || ioc.begun.try_recv().is_ok()).await;
        until("NEXT has put", || number(&ioc.db, "OUT.DLYA") == 1.0).await;
        ioc.db.process_record("NEXT").await.unwrap();
        assert_eq!(number(&ioc.db, "NEXT"), 2.0);
        assert_eq!(number(&ioc.db, "COUNT"), 0.0);
        until("the callback", || number(&ioc.db, "COUNT") != 0.0).await;
        ioc.stays(&[], "behind the CA put").await;
        ioc.go_on.send(()).unwrap();
        ioc.leaves(&["T0"]).await;
    });
}

#[cfg(tokio_backend)]
#[test]
fn a_put_a_record_makes_when_its_delay_ends() {
    a_put_after_the_pass_stays_behind(
        r#"record(puts_beside_its_pass, "NEXT") { field(DOUTP, {pva:"T0"}) }"#,
        "NEXT.VAL",
    );
}

/// The run of `Q` that made the CA put is given up in its second step's delay.
/// The next one makes none.
#[cfg(tokio_backend)]
#[test]
fn a_ca_put_of_a_run_given_up_holds_up_no_later_one() {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(
            r#"
record(seq, "Q") {
    field(SELM, "Mask") field(SELN, "3")
    field(LNK1, "HELD.PROC CA") field(DLY2, "1000") field(LNK2, "T0")
    field(LNK3, {pva:"T1"})
}
record(calc, "T0") { }
record(calc, "T1") { field(INPB, "HELD") }"#,
        )
        .await;
        ioc.db.process_record("Q").await.unwrap();
        until("the CA put begins", || ioc.begun.try_recv().is_ok()).await;
        let record = ioc.db.get_record("Q").unwrap();
        assert!(record.read().is_processing());
        let _ = record.write().leave_pact();
        ioc.put("Q.SELN", 4.0).await;
        ioc.db.process_record("Q").await.unwrap();
        until("its PVA put leaves", || ioc.targets() == ["T1"]).await;
        ioc.go_on.send(()).unwrap();
    });
}

/// The same of a CA put behind what `R`'s device put in the run given up.
#[cfg(tokio_backend)]
#[test]
fn a_device_put_in_a_run_given_up_holds_up_no_later_one() {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(
            r#"
record(ao, "R") { field(OUT, {pva:"T0"}) }
record(ao, "X") { field(OUT, "HELD.PROC CA") }
record(calc, "T0") { field(INPB, "HELD") }"#,
        )
        .await;
        let record = ioc.db.get_record("R").unwrap();
        record.write().enter_pact();
        let device = ioc.db.async_handle();
        let x = device.name_to_dbaddr("X", None).unwrap();
        let put = device.with_held("R", |held| held.db_put_field(&x, EpicsValue::Double(1.0)));
        assert!(matches!(put, Some(FieldPut::Done(Ok(())))));
        until("the CA put begins", || ioc.begun.try_recv().is_ok()).await;
        let _ = record.write().leave_pact();
        ioc.db.process_record("R").await.unwrap();
        until("its PVA put leaves", || ioc.targets() == ["T0"]).await;
        ioc.go_on.send(()).unwrap();
    });
}

/// `FIRST`'s chain comes to `Q` while `Q` waits for its own CA put. What `Q`
/// puts next does not wait for `FIRST`'s.
#[cfg(tokio_backend)]
#[test]
fn a_chain_leaves_its_ca_put_with_no_record_it_finds_busy() {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(
            r#"
record(sseq, "Q") {
    field(DO1, "1") field(LNK1, "HELD.PROC CA") field(WAIT1, "Wait")
    field(DO2, "1") field(LNK2, {pva:"T0"})
}
record(ao, "FIRST") { field(OUT, "HELD.PROC CA") field(FLNK, "Q") }
record(calc, "T0") { field(INPB, "HELD") }"#,
        )
        .await;
        ioc.db.process_record("Q").await.unwrap();
        until("its CA put begins", || ioc.begun.try_recv().is_ok()).await;
        ioc.db.process_record("FIRST").await.unwrap();
        assert!(ioc.db.get_record("Q").unwrap().read().is_processing());
        ioc.go_on.send(()).unwrap();
        until("the other CA put begins", || ioc.begun.try_recv().is_ok()).await;
        until("the second step's put leaves", || ioc.targets() == ["T0"]).await;
        ioc.go_on.send(()).unwrap();
    });
}

/// `FIRST`'s chain makes the CA put to `HELD` and asks for a run of another
/// record, whose `PUTS` makes a PVA put: that one waits, an earlier run's and
/// another chain's do not. `BUSY`, if there, is in a run when the chain comes.
#[cfg(tokio_backend)]
fn a_run_a_chain_asks_for_stays_behind_its_ca_put(records: &str) {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(&format!(
            r#"
{records}
record(fanout, "PUTS") {{ field(LNK1, {{pva:"T0"}}) field(LNK2, "COUNT") }}
record(calc, "COUNT") {{ field(CALC, "VAL+1") }}
record(ao, "OTHER") {{ field(OUT, {{pva:"T1"}}) }}
record(calc, "T0") {{ field(INPB, "HELD") }}
record(calc, "T1") {{ field(INPB, "HELD") }}"#
        ))
        .await;
        if let Some(busy) = ioc.db.get_record("BUSY") {
            ioc.db.process_record("BUSY").await.unwrap();
            assert!(busy.read().is_processing());
        } else {
            until("the run of the start", || ioc.targets() == ["T0"]).await;
        }
        ioc.process("FIRST").await;
        until("the CA put begins", || ioc.begun.try_recv().is_ok()).await;
        until("both runs are over", || number(&ioc.db, "COUNT") == 2.0).await;
        ioc.db.process_record("OTHER").await.unwrap();
        until("another chain's leaves", || {
            ioc.targets().contains(&"T1".to_string())
        })
        .await;
        assert_eq!(ioc.targets(), ["T0", "T1"]);
        ioc.go_on.send(()).unwrap();
        until("the one behind it leaves", || ioc.targets().len() == 3).await;
    });
}

/// `S`'s own put to `HELD`, by the client's put that leaves it `RPRO`. The run
/// that ends puts to `T0`, the one asked for to `T2`.
#[cfg(tokio_backend)]
#[test]
fn a_run_a_put_asks_of_a_busy_record_after_its_special() {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(
            r#"
record(puts_beside_its_pass, "S") { field(COUTP, "HELD.PROC CA") field(FLNK, "PUTS") }
record(fanout, "PUTS") {
    field(SELM, "Specified") field(SELL, "RUN PP")
    field(LNK1, {pva:"T0"}) field(LNK2, {pva:"T2"}) field(FLNK, "COUNT")
}
record(calc, "RUN") { field(CALC, "VAL+1") }
record(calc, "COUNT") { field(CALC, "VAL+1") }
record(ao, "OTHER") { field(OUT, {pva:"T1"}) }
record(calc, "T0") { field(INPB, "HELD") }
record(calc, "T1") { field(INPB, "HELD") }
record(calc, "T2") { field(INPB, "HELD") }"#,
        )
        .await;
        ioc.db.get_record("S").unwrap().write().enter_pact();
        let one = EpicsValue::Double(1.0);
        let put = ioc.db.put_record_field_from_ca_no_notify("S", "VAL", one);
        put.await.unwrap();
        until("the CA put begins", || ioc.begun.try_recv().is_ok()).await;
        ioc.db.complete_async_record("S").await.unwrap();
        until("both runs are over", || number(&ioc.db, "COUNT") == 2.0).await;
        ioc.db.process_record("OTHER").await.unwrap();
        until("another chain's leaves", || !ioc.targets().is_empty()).await;
        assert_eq!(ioc.targets(), ["T1"]);
        ioc.go_on.send(()).unwrap();
        until("the two behind it leave", || ioc.targets().len() == 3).await;
    });
}

/// `dbBkpt` stops the pass of the CP link, and `dbBkptCont` runs it.
#[cfg(tokio_backend)]
#[test]
fn a_run_by_a_cp_link_that_a_breakpoint_stops() {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(
            r#"
record(calcout, "FIRST") { field(CALC, "VAL+1") field(OUT, "HELD.PROC CA") }
record(calc, "R") { field(INPA, "FIRST CP") field(FLNK, "PUTS") }
record(fanout, "PUTS") { field(LNK1, {pva:"T0"}) field(LNK2, "COUNT") }
record(calc, "COUNT") { field(CALC, "VAL+1") }
record(ao, "OTHER") { field(OUT, {pva:"T1"}) }
record(calc, "T0") { field(INPB, "HELD") }
record(calc, "T1") { field(INPB, "HELD") }"#,
        )
        .await;
        until("the run of the start", || ioc.targets() == ["T0"]).await;
        assert!(shell(&ioc.db, "dbb R"));
        ioc.db.process_record("FIRST").await.unwrap();
        until("the CA put begins", || ioc.begun.try_recv().is_ok()).await;
        until("the pass stops", || shell(&ioc.db, "dbc R")).await;
        until("both runs are over", || number(&ioc.db, "COUNT") == 2.0).await;
        ioc.db.process_record("OTHER").await.unwrap();
        until("another chain's leaves", || ioc.targets().len() > 1).await;
        assert_eq!(ioc.targets(), ["T0", "T1"]);
        ioc.go_on.send(()).unwrap();
        until("the one behind it leaves", || ioc.targets().len() == 3).await;
        assert!(shell(&ioc.db, "dbd R"));
    });
}

/// Whether the command did what it says.
#[cfg(tokio_backend)]
fn shell(db: &Arc<PvDatabase>, line: &'static str) -> bool {
    use epics_base_rs::runtime::task::BlockingBridge;
    use epics_base_rs::server::iocsh::IocShell;
    use epics_base_rs::server::iocsh::registry::CommandOutcome;

    let (db, bridge) = (Arc::clone(db), BlockingBridge::capture());
    let run = move || IocShell::new(db, bridge).execute_line(line);
    let outcome = std::thread::spawn(run).join().unwrap();
    matches!(outcome, Ok(CommandOutcome::Continue))
}

/// As StreamDevice's bus callback does with `%(OTHER)f`: `X`, which it puts
/// to, makes the CA put, the record's completion the PVA put, and so does the
/// CP link on the record.
#[cfg(tokio_backend)]
#[test]
fn a_put_of_a_record_whose_device_put_to_another_before() {
    a_put_after_the_device_put_to_another(|_| {});
}

/// The callback between them processes the record and finds it active.
#[cfg(tokio_backend)]
#[test]
fn a_put_of_a_record_whose_device_was_refused_a_run_before() {
    a_put_after_the_device_put_to_another(|device| {
        assert!(device.with_held("R", |held| held.db_process("R")).is_some());
    });
}

#[cfg(tokio_backend)]
fn a_put_after_the_device_put_to_another(
    between: fn(&epics_base_rs::server::database::AsyncDbHandle),
) {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(
            r#"
record(ao, "R") { field(MDEL, "-1") field(FLNK, "PUTS") }
record(calc, "C") { field(INPA, "R CP") field(FLNK, "PUTS2") }
record(ao, "X") { field(OUT, "HELD.PROC CA") }
record(fanout, "PUTS") { field(LNK1, {pva:"T0"}) field(LNK2, "COUNT") }
record(fanout, "PUTS2") { field(LNK1, {pva:"T2"}) field(LNK2, "COUNT") }
record(calc, "T2") { field(INPB, "HELD") }
record(calc, "COUNT") { field(CALC, "VAL+1") }
record(ao, "OTHER") { field(OUT, {pva:"T1"}) }
record(calc, "T0") { field(INPB, "HELD") }
record(calc, "T1") { field(INPB, "HELD") }"#,
        )
        .await;
        until("the run of the start", || ioc.targets() == ["T2"]).await;
        ioc.db.get_record("R").unwrap().write().enter_pact();
        let device = ioc.db.async_handle();
        let x = device.name_to_dbaddr("X", None).unwrap();
        let put = device.with_held("R", |held| held.db_put_field(&x, EpicsValue::Double(1.0)));
        assert!(matches!(put, Some(FieldPut::Done(Ok(())))));
        until("the CA put begins", || ioc.begun.try_recv().is_ok()).await;
        between(&device);
        ioc.db.complete_async_record("R").await.unwrap();
        until("both runs are over", || number(&ioc.db, "COUNT") == 3.0).await;
        ioc.db.process_record("OTHER").await.unwrap();
        until("another chain's leaves", || {
            ioc.targets().contains(&"T1".to_string())
        })
        .await;
        assert_eq!(ioc.targets(), ["T2", "T1"]);
        ioc.go_on.send(()).unwrap();
        until("those behind it leave", || ioc.targets().len() == 4).await;
    });
}

/// Each hold of the device, its init's too, goes on with what those before it
/// put, and the pass with all of it.
#[cfg(tokio_backend)]
#[test]
fn a_put_after_several_holds_of_the_device() {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(
            r#"
record(ao, "R") { field(OUT, {pva:"T0"}) field(FLNK, "COUNT") }
record(ao, "X") { field(OUT, "HELD.PROC CA") }
record(ao, "Y") { field(OUT, {pva:"AWAY"}) }
record(ao, "Z") { field(OUT, {pva:"T1"}) }
record(calc, "COUNT") { field(CALC, "VAL+1") }
record(calc, "T0") { field(INPB, "HELD") }
record(calc, "T1") { field(INPB, "HELD") }"#,
        )
        .await;
        let device = ioc.db.async_handle();
        let put = device.with_init_hold("R", |init| {
            init.held(|held| device_puts(held, &device, "X"));
        });
        assert!(put.is_some());
        for name in ["Y", "Z"] {
            put_in_a_hold_of_r(&device, name);
        }
        until("the CA put begins", || ioc.begun.try_recv().is_ok()).await;
        ioc.db.process_record("R").await.unwrap();
        until("R ran", || number(&ioc.db, "COUNT") == 1.0).await;
        ioc.stays(&["AWAY"], "R's puts wait for the CA put").await;
        ioc.go_on.send(()).unwrap();
        ioc.leaves(&["AWAY", "T1", "T0"]).await;
    });
}

/// swait's callbacks process it in its hold: that run is over with the hold,
/// for the next hold too.
#[cfg(tokio_backend)]
#[test]
fn a_run_in_the_hold_of_its_device_holds_up_no_later_one() {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(
            r#"
record(fanout, "R") { field(LNK1, {pva:"T0"}) field(LNK2, "MAKES") }
record(ao, "MAKES") { field(OUT, "HELD.PROC CA") }
record(calc, "T0") { field(INPB, "HELD") }"#,
        )
        .await;
        let device = ioc.db.async_handle();
        let run = device.with_held("R", |held| held.db_process("R"));
        assert!(run.is_some());
        until("the CA put begins", || ioc.begun.try_recv().is_ok()).await;
        until("the PVA put before it leaves", || ioc.targets() == ["T0"]).await;
        assert!(device.with_held("R", |_| ()).is_some());
        ioc.db.process_record("R").await.unwrap();
        until("the next run's leaves", || ioc.targets() == ["T0", "T0"]).await;
        ioc.go_on.send(()).unwrap();
    });
}

/// The same callback while the CA put of the record's own cycle waits: what it
/// has processed goes behind that put, each time.
#[cfg(tokio_backend)]
#[test]
fn a_device_put_of_a_record_with_a_ca_put_before() {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(
            r#"
record(sseq, "R") { field(DO1, "1") field(LNK1, "HELD.PROC CA") field(DLY2, "30") field(DO2, "1") field(LNK2, "Y") }
record(ao, "X") { field(FLNK, "PUTS") }
record(ao, "Y") { }
record(fanout, "PUTS") { field(LNK1, {pva:"T0"}) field(LNK2, "COUNT") }
record(calc, "COUNT") { field(CALC, "VAL+1") }
record(ao, "OTHER") { field(OUT, {pva:"T1"}) }
record(calc, "T0") { field(INPB, "HELD") }
record(calc, "T1") { field(INPB, "HELD") }"#,
        )
        .await;
        ioc.db.process_record("R").await.unwrap();
        until("the CA put begins", || ioc.begun.try_recv().is_ok()).await;
        assert!(ioc.db.get_record("R").unwrap().read().is_processing());
        let device = ioc.db.async_handle();
        let x = device.name_to_dbaddr("X", None).unwrap();
        for value in [1.0, 2.0] {
            let put =
                device.with_held("R", |held| held.db_put_field(&x, EpicsValue::Double(value)));
            assert!(matches!(put, Some(FieldPut::Done(Ok(())))));
        }
        until("both runs are over", || number(&ioc.db, "COUNT") == 2.0).await;
        ioc.db.process_record("OTHER").await.unwrap();
        until("another chain's leaves", || !ioc.targets().is_empty()).await;
        assert_eq!(ioc.targets(), ["T1"]);
        ioc.go_on.send(()).unwrap();
        until("those behind it leave", || {
            ioc.targets().contains(&"T0".to_string())
        })
        .await;
    });
}

/// The chain leaves it `RPRO` (`dbDbLink.c:447-460`).
#[cfg(tokio_backend)]
#[test]
fn a_run_asked_of_a_busy_record() {
    a_run_a_chain_asks_for_stays_behind_its_ca_put(
        r#"
record(sseq, "BUSY") { field(DLY1, ".2") field(DO1, "1") field(LNK1, "X") field(FLNK, "PUTS") }
record(ao, "X") { }
record(ao, "FIRST") { field(OUT, "HELD.PROC CA") field(FLNK, "BUSY") }"#,
    );
}

/// The mca's pass while it acquires (`mcaRecord.c:827-839`).
#[cfg(tokio_backend)]
#[test]
fn a_run_asked_of_a_busy_record_that_consumes_rpro_itself() {
    a_run_a_chain_asks_for_stays_behind_its_ca_put(
        r#"
record(puts_beside_its_pass, "BUSY") { field(ACQT, ".2") field(FLNK, "PUTS") }
record(fanout, "FIRST") { field(LNK1, "PUTS") field(LNK2, "MAKES") field(LNK3, "BUSY") }
record(ao, "MAKES") { field(OUT, "HELD.PROC CA") }"#,
    );
}

/// A put to `CNT` of a scanned scaler (`scalerRecord.c:655`).
#[cfg(tokio_backend)]
#[test]
fn a_run_a_records_special_asks_of_the_scan_once_task() {
    a_run_a_chain_asks_for_stays_behind_its_ca_put(
        r#"
record(ao, "FIRST") { field(OUT, "HELD.PROC CA") field(FLNK, "NEXT") }
record(ao, "NEXT") { field(OUT, "S.CNT NPP") }
record(puts_beside_its_pass, "S") { field(SCAN, "Event") field(EVNT, "none") field(PINI, "RUNNING") field(FLNK, "PUTS") }"#,
    );
}

/// A put to `WAIT` of an sscan (`sscanRecord.c:1635-1651`).
#[cfg(tokio_backend)]
#[test]
fn a_run_a_records_special_asks_through_its_handle() {
    a_run_a_chain_asks_for_stays_behind_its_ca_put(
        r#"
record(ao, "FIRST") { field(OUT, "HELD.PROC CA") field(FLNK, "NEXT") }
record(ao, "NEXT") { field(OUT, "S.ONCE NPP") }
record(puts_beside_its_pass, "S") { field(SCAN, "Event") field(EVNT, "none") field(PINI, "RUNNING") field(FLNK, "PUTS") }"#,
    );
}

/// No link of the chain leads to `R`.
#[cfg(tokio_backend)]
#[test]
fn a_run_of_another_record_a_subroutine_asks_for() {
    a_run_a_chain_asks_for_stays_behind_its_ca_put(
        r#"
record(ao, "FIRST") { field(OUT, "HELD.PROC CA") field(FLNK, "ASKS") }
record(aSub, "ASKS") { field(SNAM, "asksForR") }
record(calc, "R") { field(PINI, "RUNNING") field(FLNK, "PUTS") }"#,
    );
}

/// `R`'s device has put to `X` before it asks. A run of `R` before the one
/// asked for goes on with that hold too, and leaves the other its place.
#[cfg(tokio_backend)]
#[test]
fn a_run_the_event_of_a_device_asks_for() {
    use epics_base_rs::runtime::task::background_scan_once;
    use epics_base_rs::server::database::FieldPut;
    use epics_base_rs::server::device_support::{IoIntrAction, IoIntrRun};

    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(
            r#"
record(dfanout, "R") { field(SELM, "Specified") field(SELN, "1") field(OUTA, {pva:"T0"}) field(OUTB, {pva:"T2"}) field(FLNK, "COUNT") }
record(calc, "COUNT") { field(CALC, "VAL+1") }
record(ao, "X") { field(OUT, "HELD.PROC CA") }
record(ao, "OTHER") { field(OUT, {pva:"T1"}) }
record(calc, "T0") { field(INPB, "HELD") }
record(calc, "T1") { field(INPB, "HELD") }
record(calc, "T2") { field(INPB, "HELD") }"#,
        )
        .await;
        let (let_go, held_up) = std::sync::mpsc::channel::<()>();
        let holds_up = move || {
            let _ = held_up.recv();
        };
        background_scan_once("BEFORE", Box::new(holds_up)).unwrap();
        let device = ioc.db.async_handle();
        let x = device.name_to_dbaddr("X", None).unwrap();
        let ran = device.run_io_intr_callback_with("R", move |held| {
            let put = held.db_put_field(&x, EpicsValue::Double(1.0));
            assert!(matches!(put, FieldPut::Done(Ok(()))));
            IoIntrAction::ScanOnce
        });
        assert_eq!(ran, IoIntrRun::Ran);
        until("the CA put begins", || ioc.begun.try_recv().is_ok()).await;
        ioc.db.process_record("R").await.unwrap();
        ioc.put("R.SELN", 2.0).await;
        let_go.send(()).unwrap();
        until("both runs are over", || number(&ioc.db, "COUNT") == 2.0).await;
        ioc.db.process_record("OTHER").await.unwrap();
        until("another chain's leaves", || !ioc.targets().is_empty()).await;
        assert_eq!(ioc.targets(), ["T1"]);
        ioc.go_on.send(()).unwrap();
        until("the two behind it leave", || ioc.targets().len() == 3).await;
    });
}

/// The CP link's pass finds `R` in the run `process_record` began.
#[cfg(tokio_backend)]
#[test]
fn a_run_by_a_cp_link_to_a_busy_record() {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(
            r#"
record(calcout, "FIRST") { field(CALC, "VAL+1") field(OUT, "HELD.PROC CA") }
record(sseq, "R") { field(DOL1, "FIRST CP") field(DLY1, ".2") field(LNK1, "X") field(FLNK, "PUTS") }
record(ao, "X") { }
record(fanout, "PUTS") { field(LNK1, {pva:"T0"}) field(LNK2, "COUNT") }
record(calc, "COUNT") { field(CALC, "VAL+1") }
record(ao, "OTHER") { field(OUT, {pva:"T1"}) }
record(calc, "T0") { field(INPB, "HELD") }
record(calc, "T1") { field(INPB, "HELD") }"#,
        )
        .await;
        until("the run of the start", || ioc.targets() == ["T0"]).await;
        ioc.db.process_record("R").await.unwrap();
        assert!(ioc.db.get_record("R").unwrap().read().is_processing());
        ioc.db.process_record("FIRST").await.unwrap();
        until("the CA put begins", || ioc.begun.try_recv().is_ok()).await;
        until("both runs are over", || number(&ioc.db, "COUNT") == 3.0).await;
        ioc.db.process_record("OTHER").await.unwrap();
        until("another chain's leaves", || {
            ioc.targets().contains(&"T1".to_string())
        })
        .await;
        assert_eq!(ioc.targets(), ["T0", "T0", "T1"]);
        ioc.go_on.send(()).unwrap();
        until("the one behind it leaves", || ioc.targets().len() == 4).await;
    });
}

/// `processNotifyCommon` puts the request on its restart list
/// (`dbNotify.c:213-231`).
#[cfg(tokio_backend)]
#[test]
fn a_run_an_async_soft_input_asks_of_a_busy_record() {
    a_run_a_chain_asks_for_stays_behind_its_ca_put(
        r#"
record(sseq, "BUSY") { field(DLY1, ".2") field(DO1, "1") field(LNK1, "X") field(FLNK, "PUTS") }
record(ao, "X") { }
record(ai, "IN") { field(DTYP, "Async Soft Channel") field(INP, "BUSY.DO1") }
record(ao, "FIRST") { field(OUT, "HELD.PROC CA") field(FLNK, "IN") }"#,
    );
}

#[cfg(tokio_backend)]
#[test]
fn a_run_by_a_cp_link_to_the_record_that_made_the_put() {
    a_run_a_chain_asks_for_stays_behind_its_ca_put(
        r#"
record(calcout, "FIRST") { field(CALC, "VAL+1") field(OUT, "HELD.PROC CA") }
record(calc, "R") { field(INPA, "FIRST CP") field(FLNK, "PUTS") }"#,
    );
}

#[cfg(tokio_backend)]
#[test]
fn a_run_by_a_cp_link_to_a_later_record_of_the_chain() {
    a_run_a_chain_asks_for_stays_behind_its_ca_put(
        r#"
record(ao, "FIRST") { field(OUT, "HELD.PROC CA") field(FLNK, "NEXT") }
record(calc, "NEXT") { field(CALC, "VAL+1") }
record(calc, "R") { field(INPA, "NEXT CP") field(FLNK, "PUTS") }"#,
    );
}

/// `FIRST` posts once `NEXT`, which it processes, has made the put.
#[cfg(tokio_backend)]
#[test]
fn a_run_by_a_cp_link_to_the_record_that_processed_the_one_with_the_put() {
    a_run_a_chain_asks_for_stays_behind_its_ca_put(
        r#"
record(calcout, "FIRST") { field(CALC, "VAL+1") field(OUT, "NEXT.A PP") }
record(calcout, "NEXT") { field(CALC, "A") field(OUT, "HELD.PROC CA") }
record(calc, "R") { field(INPA, "FIRST CP") field(FLNK, "PUTS") }"#,
    );
}

/// The same with the hop of an `OUT` that `process()` leaves to the database.
#[cfg(tokio_backend)]
#[test]
fn a_run_by_a_cp_link_to_an_ao_that_processed_the_one_with_the_put() {
    a_run_a_chain_asks_for_stays_behind_its_ca_put(
        r#"
record(ao, "FIRST") { field(MDEL, "-1") field(OUT, "NEXT PP") }
record(ao, "NEXT") { field(OUT, "HELD.PROC CA") }
record(calc, "R") { field(INPA, "FIRST CP") field(FLNK, "PUTS") }"#,
    );
}

/// The same on a thread short of stack, where `SECOND` parks at its `OUT`.
#[cfg(tokio_backend)]
#[test]
fn a_run_by_a_cp_link_to_an_ao_that_parked_for_the_one_with_the_put() {
    use epics_base_rs::server::database::hop_floor::{Rule, set};
    set(Rule::Park);
    a_run_a_chain_asks_for_stays_behind_its_ca_put(
        r#"
record(ao, "FIRST") { field(FLNK, "SECOND") }
record(ao, "SECOND") { field(MDEL, "-1") field(OUT, "NEXT PP") }
record(ao, "NEXT") { field(OUT, "HELD.PROC CA") }
record(calc, "R") { field(INPA, "SECOND CP") field(FLNK, "PUTS") }"#,
    );
}

/// The chain does not process the record the link reads.
#[cfg(tokio_backend)]
#[test]
fn a_run_by_a_cp_link_to_a_field_the_chain_writes() {
    a_run_a_chain_asks_for_stays_behind_its_ca_put(
        r#"
record(ao, "FIRST") { field(OUT, "HELD.PROC CA") field(FLNK, "NEXT") }
record(calcout, "NEXT") { field(CALC, "VAL+1") field(OUT, "S.B NPP") }
record(calc, "S") { }
record(calc, "R") { field(INPA, "S.B CP") field(FLNK, "PUTS") }"#,
    );
}

#[cfg(tokio_backend)]
#[test]
fn a_run_by_the_event_of_an_event_record() {
    a_run_a_chain_asks_for_stays_behind_its_ca_put(
        r#"
record(ao, "FIRST") { field(OUT, "HELD.PROC CA") field(FLNK, "EVENT") }
record(event, "EVENT") { field(VAL, "go") }
record(calc, "R") { field(SCAN, "Event") field(EVNT, "go") field(PINI, "RUNNING") field(FLNK, "PUTS") }"#,
    );
}

/// `execOutput` posts it after `writeValue` (`calcoutRecord.c:613-650`).
#[cfg(tokio_backend)]
#[test]
fn a_run_by_the_output_event_of_the_record_that_made_the_put() {
    a_run_a_chain_asks_for_stays_behind_its_ca_put(
        r#"
record(calcout, "FIRST") { field(CALC, "VAL+1") field(OUT, "HELD.PROC CA") field(OEVT, "go") }
record(calc, "R") { field(SCAN, "Event") field(EVNT, "go") field(PINI, "RUNNING") field(FLNK, "PUTS") }"#,
    );
}

/// The puts of one run of a record for two chains: `FIRST`'s, whose put to `A`
/// waits for its CA put, and `SECOND`'s, whose put to `Q` leaves at once.
#[cfg(tokio_backend)]
const TWO_CHAINS: &str = r#"
record(ao, "FIRST") { field(OUT, "HELD.PROC CA") field(FLNK, "PUTS_A") }
record(calc, "A") { field(INPB, "HELD") }
record(calc, "Q") { }
record(calc, "B") { }
record(calc, "COUNT") { field(CALC, "VAL+1") }"#;

#[cfg(tokio_backend)]
#[test]
fn a_run_two_chains_ask_of_a_busy_record() {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(&format!(
            r#"{TWO_CHAINS}
record(ao, "PUTS_A") {{ field(OUT, {{pva:"A"}}) field(FLNK, "BUSY") }}
record(ao, "SECOND") {{ field(OUT, {{pva:"Q"}}) field(FLNK, "BUSY") }}
record(calcout, "BUSY") {{
    field(CALC, "VAL+1") field(OOPT, "Every Time") field(ODLY, ".3")
    field(OUT, {{pva:"B"}}) field(FLNK, "COUNT")
}}"#
        ))
        .await;
        ioc.db.process_record("BUSY").await.unwrap();
        ioc.process("FIRST").await;
        until("the CA put begins", || ioc.begun.try_recv().is_ok()).await;
        ioc.process("SECOND").await;
        assert_eq!(number(&ioc.db, "COUNT"), 0.0);
        until("both runs are over", || number(&ioc.db, "COUNT") == 2.0).await;
        ioc.stays(&["Q", "B"], "behind the first chain's").await;
        ioc.go_on.send(()).unwrap();
        ioc.leaves(&["Q", "B", "A", "B"]).await;
    });
}

/// Both chains have written the field before the thread that serves the CP
/// links turns to it.
#[cfg(tokio_backend)]
#[test]
fn a_run_by_a_cp_link_to_a_field_two_chains_write() {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(&format!(
            r#"{TWO_CHAINS}
record(ao, "PUTS_A") {{ field(OUT, {{pva:"A"}}) field(FLNK, "WRITES_1") }}
record(ao, "SECOND") {{ field(OUT, {{pva:"Q"}}) field(FLNK, "WRITES_2") }}
record(calcout, "WRITES_1") {{ field(CALC, "1") field(OUT, "S.B NPP") }}
record(calcout, "WRITES_2") {{ field(CALC, "2") field(OUT, "S.B NPP") field(FLNK, "LAST") }}
record(calc, "LAST") {{ field(CALC, "VAL+1") }}
record(calc, "SEES") {{ field(INPA, "LAST CA") field(SCAN, ".1 second") }}
record(calc, "S") {{ }}
record(calc, "R") {{ field(INPA, "S.B CP") field(FLNK, "PUTS") }}
record(fanout, "PUTS") {{ field(LNK1, {{pva:"B"}}) field(LNK2, "COUNT") }}"#
        ))
        .await;
        ioc.leaves(&["B"]).await;
        let (stops, stopped) = std::sync::mpsc::channel();
        let (go_on, told) = std::sync::mpsc::channel::<()>();
        let _worker = ioc.db.spawn_cp_worker(async move {
            stops.send(()).unwrap();
            let _ = told.recv();
        });
        until("the thread stops", || stopped.try_recv().is_ok()).await;
        ioc.db.process_record("FIRST").await.unwrap();
        ioc.db.process_record("SECOND").await.unwrap();
        // One thread hands the links their events, in the order posted: an
        // event of `S.B` it still held would run `R` once more.
        until("the links have the events", || {
            number(&ioc.db, "SEES.A") == 1.0
        })
        .await;
        go_on.send(()).unwrap();
        until("both have run", || number(&ioc.db, "COUNT") == 2.0).await;
        assert_eq!(number(&ioc.db, "R.A"), 2.0);
        ioc.stays(&["B", "Q"], "behind the first chain's").await;
        ioc.go_on.send(()).unwrap();
        ioc.leaves(&["B", "Q", "A", "B"]).await;
    });
}
