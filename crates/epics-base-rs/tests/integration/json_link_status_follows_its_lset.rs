//! scalcout, acalcout, transform and sseq show the status of a PVA, calc or
//! state link as base calcout does (`calcoutRecord.c:166-189`, `:744-760`).
//! Their C copies ask only a `CA_LINK` (`aCalcoutRecord.c:1152`,
//! `sCalcoutRecord.c:986`, `transformRecord.c:850`, `sseqRecord.c:863`), so a
//! connected PVA link stays `Ext PV NC` and acalcout's `fetch_values` skips
//! INAA..INLL (`:1078`).

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use epics_base_rs::server::database::{LinkRef, LinkSet, ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::acalcout::AcalcoutRecord;
use epics_base_rs::server::records::scalcout::ScalcoutRecord;
use epics_base_rs::server::records::sseq::SseqRecord;
use epics_base_rs::server::records::transform::TransformRecord;
use epics_base_rs::types::EpicsValue;

const EXT_NC: f64 = 0.0;
const EXT_OK: f64 = 1.0;
const LOC: f64 = 2.0;

#[derive(Default)]
struct Pva {
    connected: AtomicBool,
}

#[async_trait::async_trait]
impl LinkSet for Pva {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        self.connected.load(Ordering::Relaxed)
    }
    fn get_cached_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        self.connected
            .load(Ordering::Relaxed)
            .then(|| EpicsValue::DoubleArray(vec![1.0, 2.0, 3.0, 4.0].into()))
    }
    async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        self.get_cached_value(link)
    }
}

const DB: &str = r#"
record(acalcout, "A") { field(NELM, "4") field(CALC, "SUM(AA)") field(INAA, {pva:"X"}) }
record(scalcout, "S") { field(CALC, "A") field(INPA, {pva:"X"}) }
record(transform, "T") { field(INPA, {pva:"X"}) }
record(sseq, "Q") { field(DOL1, {pva:"X"}) field(LNK1, {pva:"X"}) }
record(acalcout, "AC") { field(NELM, "4") field(CALC, "SUM(AA)") field(INAA, {calc:{expr:"5"}}) }
record(acalcout, "AS") { field(NELM, "4") field(CALC, "SUM(AA)") field(INAA, {state:"jls"}) }
record(acalcout, "AB") { field(NELM, "4") field(CALC, "SUM(AA)+7") field(INAA, "{b}w") }
record(scalcout, "SK") { field(CALC, "A") }
record(transform, "TK") { }
"#;

const PVA_STATUSES: [&str; 5] = ["A.IAAV", "S.INAV", "T.IAV", "Q.DOL1V", "Q.LNK1V"];

async fn build(connected: bool) -> (Arc<PvDatabase>, Arc<Pva>) {
    let pva = Arc::new(Pva::default());
    pva.connected.store(connected, Ordering::Relaxed);
    let lset = pva.clone();
    let ioc = IocBuilder::new()
        .register_record_type("sseq", || Box::new(SseqRecord::default()))
        .register_record_type("scalcout", || Box::new(ScalcoutRecord::default()))
        .register_record_type("acalcout", || Box::new(AcalcoutRecord::default()))
        .register_record_type("transform", || Box::new(TransformRecord::default()))
        .register_link_type("pva", move |db| async move {
            db.register_link_set("pva", lset).await;
            Vec::new()
        })
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = ioc.database().clone();
    assert!(ioc.run().await);
    (db, pva)
}

fn read(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

async fn settled(db: &PvDatabase, pv: &str, want: f64) {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while read(db, pv) != want {
        assert!(
            std::time::Instant::now() < deadline,
            "{pv} is {}, not {want}",
            read(db, pv)
        );
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
}

async fn process(db: &PvDatabase, rec: &str) {
    db.process_record_with_links(rec, &mut ProcStack::new())
        .await
        .or_else(epics_base_rs::error::CaError::unless_process_status)
        .unwrap();
}

#[epics_macros_rs::epics_test]
async fn a_pva_links_status_follows_its_connection() {
    let (db, pva) = build(false).await;
    for pv in PVA_STATUSES {
        assert_eq!(read(&db, pv), EXT_NC, "{pv}");
    }
    pva.connected.store(true, Ordering::Relaxed);
    for pv in PVA_STATUSES {
        settled(&db, pv, EXT_OK).await;
    }
    // A pass re-arms only while a link is down; the cycle finds the drop.
    pva.connected.store(false, Ordering::Relaxed);
    for rec in ["A", "S", "T"] {
        process(&db, rec).await;
    }
    for pv in ["A.IAAV", "S.INAV", "T.IAV"] {
        settled(&db, pv, EXT_NC).await;
    }
}

#[epics_macros_rs::epics_test]
async fn acalcout_reads_a_connected_pva_array_link() {
    let (db, pva) = build(true).await;
    settled(&db, "A.IAAV", EXT_OK).await;
    process(&db, "A").await;
    assert_eq!(read(&db, "A.VAL"), 10.0);

    // Down, its read fails: AA keeps its last value.
    pva.connected.store(false, Ordering::Relaxed);
    process(&db, "A").await;
    settled(&db, "A.IAAV", EXT_NC).await;
    process(&db, "A").await;
    assert_eq!(read(&db, "A.VAL"), 10.0);
}

#[epics_macros_rs::epics_test]
async fn acalcout_reads_a_calc_and_a_state_array_link() {
    let (db, _pva) = build(false).await;
    assert_eq!(read(&db, "AC.IAAV"), EXT_OK);
    process(&db, "AC").await;
    assert_eq!(read(&db, "AC.VAL"), 5.0);

    assert_eq!(read(&db, "AS.IAAV"), LOC);
    epics_base_rs::server::database::filters::sync::db_state_registry().set("jls", true);
    process(&db, "AS").await;
    assert_eq!(read(&db, "AS.VAL"), 1.0);
}

#[epics_macros_rs::epics_test]
async fn a_calc_link_connected_when_put_follows_a_later_drop() {
    let (db, pva) = build(true).await;
    let link = r#"{calc:{expr:"A",args:[{pva:"X"}]}}"#;
    for (rec, field, status) in [
        ("AC", "INAA", "AC.IAAV"),
        ("SK", "INPA", "SK.INAV"),
        ("TK", "INPA", "TK.IAV"),
    ] {
        db.put_record_field_from_ca_no_notify(rec, field, EpicsValue::String(link.into()))
            .await
            .unwrap();
        assert_eq!(read(&db, status), EXT_OK, "{status}");
    }
    pva.connected.store(false, Ordering::Relaxed);
    for (rec, status) in [("AC", "AC.IAAV"), ("SK", "SK.INAV"), ("TK", "TK.IAV")] {
        // The put's recheck task has the cycles look, and may still be queued.
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while read(&db, status) != EXT_NC {
            assert!(std::time::Instant::now() < deadline, "{status}");
            process(&db, rec).await;
            epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
        }
    }
}

/// A CA array link that is down is skipped without an alarm
/// (`aCalcoutRecord.c:1078`); C never reads a JSON one there, and its failed
/// read is the only sign that AA is old.
#[epics_macros_rs::epics_test]
async fn a_json_array_link_that_is_down_raises_its_link_alarm() {
    let (db, pva) = build(true).await;
    let link = r#"{calc:{expr:"A",args:[{pva:"X"}]}}"#;
    db.put_record_field_from_ca_no_notify("AC", "INAA", EpicsValue::String(link.into()))
        .await
        .unwrap();
    settled(&db, "A.IAAV", EXT_OK).await;
    for rec in ["A", "AC"] {
        process(&db, rec).await;
        assert_eq!(read(&db, &format!("{rec}.SEVR")), 0.0, "{rec}");
    }
    pva.connected.store(false, Ordering::Relaxed);
    for rec in ["A", "AC"] {
        for _ in 0..2 {
            process(&db, rec).await;
            assert_eq!(read(&db, &format!("{rec}.SEVR")), 3.0, "{rec}");
            assert_eq!(read(&db, &format!("{rec}.IAAV")), EXT_NC, "{rec}");
        }
    }
    pva.connected.store(true, Ordering::Relaxed);
    for rec in ["A", "AC"] {
        process(&db, rec).await;
        assert_eq!(read(&db, &format!("{rec}.SEVR")), 0.0, "{rec}");
    }
}

/// C takes a link for JSON by both of its braces (`dbStaticLib.c:2280-2287`).
#[epics_macros_rs::epics_test]
async fn a_ca_array_link_named_in_braces_is_skipped_while_it_is_down() {
    let (db, _pva) = build(false).await;
    assert_eq!(read(&db, "AB.IAAV"), EXT_NC);
    process(&db, "AB").await;
    assert_eq!(read(&db, "AB.SEVR"), 0.0);
    assert_eq!(read(&db, "AB.VAL"), 7.0);
}
