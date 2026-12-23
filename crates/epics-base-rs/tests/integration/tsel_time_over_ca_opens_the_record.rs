//! C `TSEL_modified` (`dbLink.c:71-87`) cuts a TSEL's name at `.TIME` before
//! the link becomes a DB or a CA link (`:115-128`), so the channel opened is
//! the record's own, and `recGblGetTimeStampSimm` takes that channel's time
//! or, when it has none, nothing at all (`recGbl.c:316-321`).

use std::collections::{BTreeSet, HashMap};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::log::ErrlogCapture;
use epics_base_rs::server::database::{CaLinkInit, LinkRef, LinkSet, ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::{EpicsValue, WallTime};
use parking_lot::Mutex;

const SRC_SECS: i64 = 1_700_000_000;
/// The mock's userTag, which no record may take: C's CA lset has only
/// `getTimeStamp` (`dbCa.c:828`).
const SRC_UTAG: u64 = 7;

#[derive(Default)]
struct Source {
    up: AtomicBool,
    opened: Mutex<Vec<String>>,
    asked: Mutex<BTreeSet<String>>,
}

fn text(link: LinkRef<'_>) -> String {
    String::from_utf8(link.name.to_vec()).unwrap()
}

#[async_trait::async_trait]
impl LinkSet for Source {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        self.up.load(Ordering::SeqCst)
    }
    async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        self.get_cached_value(link)
    }
    fn get_cached_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        self.is_connected(link).then_some(EpicsValue::Double(4.0))
    }
    async fn connect_link(&self, link: LinkRef<'_>, _: Option<CaLinkInit>) {
        self.opened.lock().push(text(link));
    }
    fn time_stamp(&self, link: LinkRef<'_>) -> Option<(i64, i32, u64)> {
        self.asked.lock().insert(text(link));
        self.is_connected(link).then_some((SRC_SECS, 0, SRC_UTAG))
    }
}

async fn ioc(records: &str) -> (Arc<PvDatabase>, Arc<Source>) {
    let source = Arc::new(Source::default());
    let db = Arc::new(PvDatabase::new());
    db.register_link_set("ca", source.clone()).await;
    init(&db, records).await;
    (db, source)
}

async fn init(db: &Arc<PvDatabase>, records: &str) {
    IocBuilder::new()
        .with_database(db.clone())
        .db_string(records, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.initialize_link_locality().await;
    db.setup_cp_links().await;
    db.setup_external_link_opens().await;
    db.process_cp_links_on_connect().await;
    db.sync_external_link_puts().await;
}

async fn process(db: &PvDatabase, rec: &str) {
    db.process_record_with_links(rec, &mut ProcStack::new())
        .await
        .unwrap();
}

/// `TIME`, `UTAG`, `TSE`, `SEVR`.
fn stamp(db: &PvDatabase, rec: &str) -> (WallTime, u64, i16, u16) {
    let rec = db.get_record(rec).unwrap();
    let c = &rec.read().common;
    (c.time, c.utag, c.tse(), c.sevr as u16)
}

fn set_stamp(db: &PvDatabase, rec: &str, time: WallTime, utag: u64) {
    let rec = db.get_record(rec).unwrap();
    let mut rec = rec.write();
    rec.common.time = time;
    rec.common.utag = utag;
}

fn src_time() -> WallTime {
    WallTime::from_unix(SRC_SECS as u64, 0)
}

#[epics_macros_rs::epics_test]
async fn a_loaded_time_link_opens_and_asks_the_record() {
    // (record, TSEL, the channel C opens)
    const LINKS: [(&str, &str, &str); 7] = [
        ("CA", "S:CA.TIME CA", "S:CA"),
        ("BARE", "S:BARE.TIME", "S:BARE"),
        ("CP", "S:CP.TIME CP", "S:CP"),
        ("CPP", "S:CPP.TIME CPP", "S:CPP"),
        ("MS", "S:MS.TIME CA MS", "S:MS"),
        ("TAIL", "S:TAIL.TIME.VAL CA", "S:TAIL"),
        ("FILTER", "S:FILTER.TIME[0] CA", "S:FILTER"),
    ];
    let records: String = LINKS
        .iter()
        .map(|(rec, tsel, _)| {
            format!(r#"record(calc, "{rec}") {{ field(CALC, "1") field(TSEL, "{tsel}") field(TSE, "3") }}"#)
        })
        .collect();
    let (db, source) = ioc(&records).await;
    let want: BTreeSet<String> = LINKS.iter().map(|l| l.2.to_string()).collect();
    assert_eq!(
        source
            .opened
            .lock()
            .iter()
            .cloned()
            .collect::<BTreeSet<_>>(),
        want
    );

    source.up.store(true, Ordering::SeqCst);
    for (rec, tsel, _) in LINKS {
        set_stamp(&db, rec, WallTime::from_unix(1, 0), 5);
        process(&db, rec).await;
        assert_eq!(stamp(&db, rec), (src_time(), 5, 3, 0), "{tsel}");
    }
    assert_eq!(*source.asked.lock(), want);
}

/// A CA link to a record of this IOC, by its name and by an alias. The
/// record's own userTag does not come along: the link is CA.
#[epics_macros_rs::epics_test]
async fn a_ca_time_link_to_a_local_record_takes_its_time() {
    let (db, source) = ioc(
        r#"record(calc, "L") { field(CALC, "1") field(TSE, "-2") alias("LA") }
           record(calc, "NAME") { field(CALC, "1") field(TSEL, "L.TIME CA") }
           record(calc, "ALIAS") { field(CALC, "1") field(TSEL, "LA.TIME CPP") }"#,
    )
    .await;
    set_stamp(&db, "L", src_time(), 9);
    process(&db, "L").await;
    db.ca_sync().await;
    for rec in ["NAME", "ALIAS"] {
        set_stamp(&db, rec, WallTime::from_unix(1, 0), 5);
        process(&db, rec).await;
        assert_eq!(stamp(&db, rec), (src_time(), 5, 0, 0), "{rec}");
    }
    assert_eq!(*source.opened.lock(), [""; 0]);
}

#[epics_macros_rs::epics_test]
async fn a_put_and_a_relink_cut_the_name_too() {
    let (db, source) = ioc(r#"record(calc, "R") { field(CALC, "1") }"#).await;
    source.up.store(true, Ordering::SeqCst);
    let put = async |tsel: &str| {
        db.put_pv_no_process("R.TSEL", EpicsValue::String(tsel.into()))
            .await
            .unwrap();
        db.sync_external_link_puts().await;
        set_stamp(&db, "R", WallTime::from_unix(1, 0), 5);
        process(&db, "R").await;
        std::mem::take(&mut *source.opened.lock())
    };
    for flags in ["CA", "CP", "CPP", ""] {
        assert_eq!(put(&format!("S.TIME {flags}")).await, ["S"], "{flags:?}");
        assert_eq!(stamp(&db, "R"), (src_time(), 5, 0, 0), "{flags:?}");
    }
    // The next put decides anew: a link that loads TSE, a time link again,
    // a constant.
    assert_eq!(put("S CA").await, ["S"]);
    assert_ne!(stamp(&db, "R").0, src_time());
    assert_eq!(stamp(&db, "R").2, 4);
    assert_eq!(put("S.TIME CA").await, ["S"]);
    assert_eq!(stamp(&db, "R"), (src_time(), 5, 4, 0));
    put("0").await;
    assert_ne!(stamp(&db, "R").0, src_time());
}

/// `strstr` (`dbLink.c:79`) knows only the upper case spelling.
#[epics_macros_rs::epics_test]
async fn a_lower_case_time_is_no_time_link() {
    let (_db, source) =
        ioc(r#"record(calc, "R") { field(CALC, "1") field(TSEL, "S.time CA") }"#).await;
    assert_eq!(*source.opened.lock(), ["S.time"]);
}

/// Before the source answered, and after it went away, the record keeps the
/// stamp it has and raises nothing; each pass posts C's line.
#[epics_macros_rs::epics_test]
async fn a_time_link_that_is_down_keeps_the_stamp() {
    let (db, source) =
        ioc(r#"record(calc, "R") { field(CALC, "1") field(TSEL, "S.TIME CA") field(TSE, "3") }"#)
            .await;
    let own = WallTime::from_unix(1_600_000_000, 0);
    set_stamp(&db, "R", own, 5);
    let mut errlog = ErrlogCapture::start();
    let mut failures = || {
        let failed = "recGblGetTimeStamp: dbGetTimeStamp failed for R.TSEL";
        errlog.take().iter().filter(|l| l.contains(failed)).count()
    };

    process(&db, "R").await;
    assert_eq!(stamp(&db, "R"), (own, 5, 3, 0));
    assert_eq!(failures(), 1);

    source.up.store(true, Ordering::SeqCst);
    process(&db, "R").await;
    assert_eq!(stamp(&db, "R"), (src_time(), 5, 3, 0));
    assert_eq!(failures(), 0);

    source.up.store(false, Ordering::SeqCst);
    process(&db, "R").await;
    assert_eq!(stamp(&db, "R"), (src_time(), 5, 3, 0));
    assert_eq!(failures(), 1);
}

/// A failed time link returns ahead of the simulation arm
/// (`recGbl.c:318-332`): neither SIOL's time nor the current one.
#[epics_macros_rs::epics_test]
async fn a_simulated_input_keeps_its_stamp_under_a_time_link_that_is_down() {
    let (db, _source) = ioc(
        r#"record(ai, "SIM") { field(VAL, "2") }
           record(ai, "DEV") { field(SIMM, "YES") field(SIOL, "SIM") field(TSE, "-2") field(TSEL, "S.TIME CA") }
           record(ai, "NOW") { field(SIMM, "YES") field(SIOL, "SIM") field(TSEL, "S.TIME CA") }"#,
    )
    .await;
    let own = WallTime::from_unix(1_600_000_000, 0);
    set_stamp(&db, "SIM", src_time(), 9);
    for (rec, tse) in [("DEV", -2), ("NOW", 0)] {
        set_stamp(&db, rec, own, 5);
        process(&db, rec).await;
        assert_eq!(stamp(&db, rec), (own, 5, tse, 0), "{rec}");
        assert_eq!(db.get_pv(rec).unwrap(), EpicsValue::Double(2.0));
    }
}

/// A simple PV of this IOC lends its time, and no tag, over a DB link as
/// over a CA link to it.
#[epics_macros_rs::epics_test]
async fn a_simple_pv_lends_its_time_over_either_link() {
    let db = Arc::new(PvDatabase::new());
    db.add_pv("SP", EpicsValue::Double(1.0)).await.unwrap();
    let pv = db.find_pv("SP").unwrap();
    pv.put(EpicsValue::Double(2.0)).unwrap();
    let own = pv.snapshot().timestamp;
    init(
        &db,
        r#"record(calc, "DB") { field(CALC, "1") field(TSEL, "SP.TIME") }
           record(calc, "CA") { field(CALC, "1") field(TSEL, "SP.TIME CA") }"#,
    )
    .await;
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    let ca = db.link_set("ca").await.unwrap();
    let mut links = db.record_link_fields("CA").into_iter();
    let (_, _, link) = links.find(|(field, ..)| field == "TSEL").unwrap();
    let link = link.external().expect("a CA link");
    while !ca.is_connected(LinkRef::new(link.name, link.open)) {
        assert!(Instant::now() < deadline, "SP.TIME CA never connects");
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
    for rec in ["DB", "CA"] {
        set_stamp(&db, rec, src_time(), 5);
        process(&db, rec).await;
        assert_eq!(stamp(&db, rec), (own, 5, 0, 0), "{rec}");
    }
}
