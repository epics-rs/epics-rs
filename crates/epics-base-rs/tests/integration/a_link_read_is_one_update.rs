//! A record stores one update of its link's source: the value, the severity it
//! inherits and the time `TSE=-2` takes all belong to the same post. C reads
//! them under one `pca->lock` (`dbCa.c:448-539`, `devAiSoft.c:54-63`). The
//! source posts from its own thread as fast as it can while the readers run.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use epics_base_rs::server::database::{EnumString, LinkRef, LinkSet, ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::AlarmSeverity;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::{EpicsValue, WallTime};

const EPOCH: u64 = 1_000_000_000;
const HIHI: u16 = 3;
const MAJOR: u16 = 2;

const DB: &str = r#"
record(ai, "CA") { field(INP, "SRC CA MS") field(TSE, "-2") }
record(ai, "DB") { field(INP, "SRC") field(TSE, "-2") }
record(ai, "REC") { field(INP, "SRC CP MS") field(TSE, "-2") }
record(ai, "ASYNC") { field(DTYP, "Async Soft Channel") field(INP, "REC MS") field(TSE, "-2") }
record(ai, "SCA") { field(SIOL, "SRC CA MS") field(SIMM, "YES") field(TSE, "-2") }
record(ai, "SDB") { field(SIOL, "SRC") field(SIMM, "YES") field(TSE, "-2") }
record(bi, "B") { field(INP, "ODD CP MS") field(TSE, "-2") field(ZNAM, "even") field(ONAM, "odd") }
record(stringin, "STR") { field(INP, "B CA MS") field(TSE, "-2") }
"#;

/// Post `n` with `value`: its time is `EPOCH + n` and an odd one is in MAJOR.
fn post(n: u64, value: u64) -> Snapshot {
    let (status, severity) = if n % 2 == 1 { (HIHI, MAJOR) } else { (0, 0) };
    let time = WallTime::from_unix(EPOCH + n, 0);
    Snapshot::new(EpicsValue::Double(value as f64), status, severity, time)
}

struct Source {
    stop: Arc<AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl Source {
    fn start(db: &PvDatabase) -> Self {
        let [src, odd] = ["SRC", "ODD"].map(|pv| db.find_pv(pv).unwrap());
        let stop = Arc::new(AtomicBool::new(false));
        let stopped = stop.clone();
        let thread = std::thread::spawn(move || {
            for n in 1.. {
                if stopped.load(Ordering::Relaxed) {
                    return;
                }
                src.set_snapshot(post(n, n)).unwrap();
                odd.set_snapshot(post(n, n % 2)).unwrap();
            }
        });
        Self {
            stop,
            thread: Some(thread),
        }
    }
}

impl Drop for Source {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        let _ = self.thread.take().unwrap().join();
    }
}

/// The post a record's time names, and whether its value and severity are
/// that post's. A DB link to a simple PV lends no severity.
fn stored(db: &PvDatabase, rec: &str, ms: bool) -> (u64, bool) {
    let rec = db.get_record(rec).unwrap();
    let rec = rec.read();
    let n = rec.common.time.unix_secs() - EPOCH;
    let odd = n % 2 == 1;
    let own_value = match rec.record.get_field("VAL").unwrap() {
        EpicsValue::String(s) => s.as_bytes() == if odd { &b"odd"[..] } else { b"even" },
        value => value.to_f64() == Some(n as f64),
    };
    let lent = match odd && ms {
        true => AlarmSeverity::Major,
        false => AlarmSeverity::NoAlarm,
    };
    (n, own_value && rec.common.sevr == lent)
}

async fn booted() -> Arc<PvDatabase> {
    let db = Arc::new(PvDatabase::new());
    for pv in ["SRC", "ODD"] {
        db.add_pv(pv, EpicsValue::Double(0.0)).await.unwrap();
        db.find_pv(pv).unwrap().set_snapshot(post(0, 0)).unwrap();
    }
    let (db, _) = IocBuilder::new()
        .with_database(db)
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.initialize_link_locality().await;
    db.setup_cp_links().await;
    db.scan_control().run();
    db.setup_external_link_opens().await;
    db.process_cp_links_on_connect().await;
    db
}

/// `rec` processed for `WINDOW` and until it has stored `POSTS` posts, or as
/// many as the machine stores in the fact budget: each of them whole. Only a
/// new post ends it, so a record or a source that stops fails.
async fn stores_whole_posts(rec: &str, ms: bool) {
    const POSTS: usize = 300;
    // In fewer a torn read may not have shown yet.
    const FEW: usize = 100;
    // absence-window: every post stored in it has to be whole.
    const WINDOW: Duration = Duration::from_millis(500);
    let db = booted().await;
    let _source = Source::start(&db);
    let window = epics_base_rs::runtime::time::deadline_from_now(WINDOW);
    let enough = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    let mut next = enough;
    let (mut last, mut seen, mut torn) = (0, 0, 0);
    loop {
        assert!(
            Instant::now() < next,
            "{rec} stored {seen} posts and no more"
        );
        let _ = db
            .process_record_with_links(rec, &mut ProcStack::new())
            .await;
        while db.get_pv(format!("{rec}.PACT")).unwrap().to_f64() != Some(0.0) {
            assert!(
                Instant::now() < next,
                "{rec} stays active after {seen} posts"
            );
            epics_base_rs::runtime::task::yield_now().await;
        }
        let served = {
            let rec = db.get_record(rec).unwrap();
            let rec = rec.read();
            rec.common.sevr != AlarmSeverity::Invalid && rec.common.time.unix_secs() > EPOCH
        };
        if !served {
            epics_base_rs::runtime::task::sleep(Duration::from_millis(1)).await;
            continue;
        }
        let (n, whole) = stored(&db, rec, ms);
        if n != last {
            next = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            last = n;
            seen += 1;
            torn += usize::from(!whole);
            if (seen >= POSTS || Instant::now() >= enough) && Instant::now() >= window {
                break;
            }
        }
    }
    assert_eq!(torn, 0, "{rec}: of {seen} posts");
    assert!(seen >= FEW, "{rec} stored {seen} posts");
}

#[epics_macros_rs::epics_test]
async fn a_ca_link_stores_one_post() {
    stores_whole_posts("CA", true).await;
}

#[epics_macros_rs::epics_test]
async fn a_db_link_to_a_simple_pv_stores_one_post() {
    stores_whole_posts("DB", false).await;
}

#[epics_macros_rs::epics_test]
async fn an_async_soft_link_stores_one_post() {
    stores_whole_posts("ASYNC", true).await;
}

#[epics_macros_rs::epics_test]
async fn a_simulated_ca_link_stores_one_post() {
    stores_whole_posts("SCA", true).await;
}

#[epics_macros_rs::epics_test]
async fn a_simulated_db_link_stores_one_post() {
    stores_whole_posts("SDB", false).await;
}

#[epics_macros_rs::epics_test]
async fn an_enum_read_as_a_string_stores_one_post() {
    stores_whole_posts("STR", true).await;
}

/// An lset written before `read_link`: every channel but `GONE` serves state 1
/// of an enum, in the severity its name says.
struct Older(Mutex<Vec<&'static str>>);

impl Older {
    fn asked(&self, method: &'static str) {
        self.0.lock().unwrap().push(method);
    }
}

#[async_trait::async_trait]
impl LinkSet for Older {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        true
    }
    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }
    fn get_cached_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        self.asked("value");
        (link.name != b"GONE").then_some(EpicsValue::Enum(1))
    }
    fn read_time_stamp(&self, _: LinkRef<'_>) -> Option<(i64, i32, u64)> {
        self.asked("read time");
        None
    }
    fn alarm_severity(&self, link: LinkRef<'_>) -> Option<i32> {
        self.asked("severity");
        (link.name == b"MAJOR").then_some(2)
    }
    fn alarm_status(&self, _: LinkRef<'_>) -> Option<i32> {
        self.asked("status");
        Some(3)
    }
    fn alarm_message(&self, _: LinkRef<'_>) -> Option<Arc<str>> {
        self.asked("message");
        None
    }
    fn get_cached_enum_string(&self, _: LinkRef<'_>) -> EnumString {
        self.asked("string");
        EnumString::Got("one".into())
    }
    fn time_stamp(&self, _: LinkRef<'_>) -> Option<(i64, i32, u64)> {
        self.asked("time");
        Some((EPOCH as i64, 0, 0))
    }
}

/// The default `read_link` asks an lset what the separate reads asked it, in
/// their order: the alarm's parts under a severity, the string for a string
/// request, the time for a read that succeeded and whose reader takes it.
#[epics_macros_rs::epics_test]
async fn an_lset_without_read_link_is_asked_as_before() {
    const READERS: &str = r#"
record(longin, "PLAIN") { field(INP, "QUIET CA") }
record(longin, "MS") { field(INP, "MAJOR CA MS") }
record(longin, "STAMPED") { field(INP, "QUIET CA") field(TSE, "-2") }
record(longin, "FAILED") { field(INP, "GONE CA") field(TSE, "-2") }
record(longout, "LOOP") { field(DOL, {pva:"QUIET"}) field(OMSL, "closed_loop") }
record(stringin, "STRING") { field(INP, "QUIET CA") field(TSE, "-2") }
"#;
    let older = Arc::new(Older(Mutex::new(Vec::new())));
    let db = Arc::new(PvDatabase::new());
    db.register_link_set("ca", older.clone()).await;
    let pva = older.clone();
    let (db, _) = IocBuilder::new()
        .with_database(db)
        .register_link_type("pva", move |db| async move {
            db.register_link_set("pva", pva).await;
            Vec::new()
        })
        .db_string(READERS, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.initialize_link_locality().await;
    db.setup_external_link_opens().await;
    db.process_cp_links_on_connect().await;
    for (rec, more) in [
        ("PLAIN", &[][..]),
        ("MS", &["status", "message"]),
        ("STAMPED", &["time"]),
        ("FAILED", &[]),
        ("STRING", &["string", "time"]),
        ("LOOP", &["read time"]),
    ] {
        older.0.lock().unwrap().clear();
        let _ = db
            .process_record_with_links(rec, &mut ProcStack::new())
            .await;
        assert_eq!(
            *older.0.lock().unwrap(),
            [&["value", "severity"], more].concat(),
            "{rec}"
        );
    }
}
