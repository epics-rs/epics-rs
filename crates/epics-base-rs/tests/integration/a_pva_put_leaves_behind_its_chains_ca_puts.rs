//! C hands a CA put to `dbCaTask` and makes a PVA one on the record's own
//! thread (`dbCa.c:593-595`, `pvalink_lset.cpp:568-672`), so nothing orders
//! the two. Here a PVA put or forward leaves once the CA puts its record or
//! its processing chain made before it are handed over, and does not process
//! a target that has not got them.

use std::collections::{HashMap, HashSet};
use std::sync::{Arc, Mutex, OnceLock, Weak};
use std::time::{Duration, Instant};

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::task::{sleep, timeout};
use epics_base_rs::runtime::time::deadline_from_now;
use epics_base_rs::server::database::{
    LinkDbfType, LinkForward, LinkMetadata, LinkPutOp, LinkRef, LinkSet, PutAdmission, PvDatabase,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{
    CommonFields, FieldDesc, ProcessAction, ProcessActions, ProcessOutcome, Record,
};
use epics_base_rs::server::records::sseq::SseqRecord;
use epics_base_rs::server::records::swait::SwaitRecord;
use epics_base_rs::types::{DbFieldType, DbfCode, EpicsValue};
use fact_budget::FACT_BUDGET;

/// How long the CA puts before it may run before a PVA put leaves without
/// its own.
const PATIENCE: Duration = Duration::from_millis(20);

const SOURCES: usize = 30;
const ROUNDS: usize = 40;

/// What a target's `A` was as its PVA put reached it, and when.
type Reached = Arc<Mutex<Vec<(String, f64, Instant)>>>;

/// A `pva` link set over records of this database.
#[derive(Clone, Default)]
struct Pva {
    db: Arc<OnceLock<Weak<PvDatabase>>>,
    reached: Reached,
}

impl Pva {
    fn reach(&self, target: &[u8]) {
        let target = String::from_utf8_lossy(target).into_owned();
        let db = self.db.get().and_then(Weak::upgrade).expect("the database");
        let record = target.split('.').next().unwrap();
        let a = number(&db, &format!("{record}.A"));
        let mut reached = self.reached.lock().unwrap();
        reached.push((target, a, Instant::now()));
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

/// A put to its `VAL` puts it through `COUTP`, as the scaler's `special()`
/// does, then processes the record. A pass puts through `DOUTP` when it is
/// over, as the throttle's `delayFuncCallback` does, and counts that in `VAL`.
#[derive(Default)]
struct PutsBesideItsPass {
    val: f64,
    coutp: String,
    doutp: String,
    queued: Vec<ProcessAction>,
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
];

impl Record for PutsBesideItsPass {
    fn record_type(&self) -> &'static str {
        "puts_beside_its_pass"
    }
    fn process_passive_fields(&self) -> &'static [&'static str] {
        &["VAL"]
    }
    fn process(&mut self) -> CaResult<ProcessOutcome> {
        let mut owes = Vec::new();
        if !self.doutp.is_empty() {
            owes.push(ProcessAction::ValuePutAfter(Duration::from_millis(1)));
        }
        Ok(ProcessOutcome::complete_with(owes))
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
            _ => None,
        }
    }
    fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        match name {
            "VAL" => self.val = value.to_f64().unwrap(),
            "COUTP" => self.coutp = value.text_g(),
            "DOUTP" => self.doutp = value.text_g(),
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
        Ok(())
    }
    fn take_special_actions(&mut self) -> Vec<ProcessAction> {
        std::mem::take(&mut self.queued)
    }
}

async fn ioc_of(records: &str) -> (Arc<PvDatabase>, Reached) {
    ioc_with(records, |ioc| ioc).await
}

async fn ioc_with(
    records: &str,
    more: impl FnOnce(IocBuilder) -> IocBuilder,
) -> (Arc<PvDatabase>, Reached) {
    own_process::assert_alone("an IOC");
    let pva = Pva::default();
    let lset = Arc::new(pva.clone());
    let ioc = more(IocBuilder::new())
        .register_record_type("sseq", || Box::new(SseqRecord::default()))
        .register_record_type("puts_beside_its_pass", || {
            Box::new(PutsBesideItsPass::default())
        })
        .register_record_type("swait", || Box::new(SwaitRecord::default()))
        .register_link_type("pva", move |db| async move {
            db.register_link_set("pva", lset).await;
            Vec::new()
        })
        .db_string(records, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = Arc::clone(ioc.database());
    pva.db.set(Arc::downgrade(&db)).unwrap();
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
            let begun = Instant::now();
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
            db.sync_external_link_puts().await;
            let mut last = HashMap::new();
            for (target, a, at) in std::mem::take(&mut *reached.lock().unwrap()) {
                last.insert(target, (a, at));
            }
            let value = (round * passes) as f64;
            let without: Vec<_> = last
                .into_iter()
                .filter(|(_, (a, at))| *a != value && *at - begun < PATIENCE)
                .collect();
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
record(calc, "T#") { }"#,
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

/// `records` beside `HELD`, which processes until told to go on, or the test
/// has failed: `begun` once it does. A CA put to it takes as long. On the exec
/// backend one thread runs every link's puts, and `HELD` keeps it.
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
        let records = format!(r#"record(sub, "HELD") {{ field(SNAM, "held") }} {records}"#);
        let (db, reached) = ioc_with(&records, |ioc| {
            ioc.register_subroutine("held", move |_| {
                begins.send(()).unwrap();
                let _ = told.lock().unwrap().recv();
                Ok(0)
            })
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

    fn targets(&self) -> Vec<String> {
        let reached = self.reached.lock().unwrap();
        reached.iter().map(|(target, ..)| target.clone()).collect()
    }
}

/// `V` puts to `T0` in the pass that made the CA put to `HELD`, then alone to
/// `T1`.
#[cfg(tokio_backend)]
#[test]
fn a_chains_ca_put_holds_up_no_other_chain_nor_its_records_next_run() {
    on_the_runtime_of_an_ioc(async {
        let ioc = Held::beside(
            r#"
record(ao, "FIRST") { field(OUT, "HELD.PROC CA") field(FLNK, "V") }
record(dfanout, "V") { field(SELM, "Specified") field(OUTA, {pva:"T0"}) field(OUTB, {pva:"T1"}) }
record(ao, "OTHER") { field(OUT, {pva:"T2"}) }
record(calc, "T0") { }
record(calc, "T1") { }
record(calc, "T2") { }"#,
        )
        .await;
        ioc.put("V.SELN", 1.0).await;
        ioc.db.process_record("FIRST").await.unwrap();
        until("the CA put begins", || ioc.begun.try_recv().is_ok()).await;
        ioc.put("V.SELN", 2.0).await;
        ioc.db.process_record("V").await.unwrap();
        ioc.db.process_record("OTHER").await.unwrap();
        until("the others leave", || ioc.targets().len() >= 2).await;
        assert_eq!(ioc.targets(), ["T1", "T2"]);
        ioc.go_on.send(()).unwrap();
        until("the one behind it leaves", || ioc.targets().len() == 3).await;
    });
}

/// `S` puts to `T.C` behind a CA put that two of other chains to `HELD` are
/// before, and `NEXT`, which made none, puts to `T`: neither waits for the
/// second of them.
#[cfg(tokio_backend)]
#[test]
fn puts_to_one_target_wait_for_no_more_than_one_slow_ca_put() {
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
record(calc, "T") { }
record(calc, "T2") { }"#,
        )
        .await;
        ioc.db.process_record("SLOW1").await.unwrap();
        until("the first CA put begins", || ioc.begun.try_recv().is_ok()).await;
        for name in ["SLOW2", "S", "NEXT", "OTHER"] {
            ioc.db.process_record(name).await.unwrap();
        }
        until("another target's leaves", || !ioc.targets().is_empty()).await;
        let waiting = Instant::now();
        until("it takes long", || waiting.elapsed() > PATIENCE).await;
        assert_eq!(ioc.targets(), ["T2"]);
        ioc.go_on.send(()).unwrap();
        until("the second CA put begins", || ioc.begun.try_recv().is_ok()).await;
        until("both leave", || ioc.targets().len() == 3).await;
        assert_eq!(ioc.targets(), ["T2", "T.C", "T"]);
        ioc.go_on.send(()).unwrap();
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
record(calc, "T0") {{ }}
record(calc, "T1") {{ }}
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
record(calc, "T1") { }"#,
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
record(calc, "T0") { }"#,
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
