//! `alignParms.db` against a stand-in for the CA link set its scan record is
//! behind: each put is recorded, and one with a completion waits for the test.

use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use epics_base_rs::async_trait;
use epics_base_rs::runtime::task::sleep;
use epics_base_rs::runtime::time::deadline_from_now;
use epics_base_rs::server::database::{LinkPutDone, LinkPutOp, LinkRef, LinkSet, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::swait::SwaitRecord;
use epics_base_rs::server::records::transform::TransformRecord;
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::types::EpicsValue;
use tokio::sync::Semaphore;

struct Put {
    link: String,
    value: EpicsValue,
    op: LinkPutOp,
}

struct Scan {
    puts: Mutex<Vec<Put>>,
    ends: Semaphore,
}

#[async_trait]
impl LinkSet for Scan {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        true
    }
    fn get_cached_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        Some(EpicsValue::Double(match link.name {
            b"X:scan1.MPTS" => 100.0,
            _ => 0.0,
        }))
    }
    async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        self.get_cached_value(link)
    }
    async fn put_value_done(
        &self,
        link: LinkRef<'_>,
        _: Option<&[u8]>,
        value: EpicsValue,
        op: LinkPutOp,
    ) -> (LinkPutDone, Result<(), String>) {
        self.puts.lock().unwrap().push(Put {
            link: String::from_utf8_lossy(link.name).into_owned(),
            value,
            op,
        });
        if op == LinkPutOp::Async {
            self.ends.acquire().await.unwrap().forget();
        }
        (LinkPutDone::Callback, Ok(()))
    }
}

impl Scan {
    /// The starts that came by a link; one by PV name does not get here, and
    /// would not wait for the settings.
    fn starts(&self) -> Vec<LinkPutOp> {
        let puts = self.puts.lock().unwrap();
        let starts = puts.iter().filter(|put| put.link == "X:scan1.EXSC");
        starts
            .map(|put| {
                assert_eq!(put.value.to_f64(), Some(1.0));
                put.op
            })
            .collect()
    }

    fn was_put(&self, link: &str) -> bool {
        self.puts.lock().unwrap().iter().any(|put| put.link == link)
    }
}

async fn ioc() -> (Arc<PvDatabase>, Arc<Scan>, ScanOwner) {
    let (name, factory) = sscan_rs::scanparm_record_factory();
    let scan = Arc::new(Scan {
        puts: Mutex::default(),
        ends: Semaphore::new(0),
    });
    let template = std::fs::read_to_string(format!("{}/alignParms.db", sscan_rs::SSCAN_DB_DIR))
        .expect("alignParms.db");
    let macros = [
        ("P", "X:"),
        ("Q", "al"),
        ("SCANREC", "X:scan1"),
        ("POS", "m1"),
        ("RDBK", "m1.RBV"),
        ("DET", "det"),
        ("TRIG", "trig.PROC"),
        ("CT_TIME_PV", "ct"),
        ("AFTER", "STAY"),
    ];
    let (db, _) = IocBuilder::new()
        .register_record_type(name, factory)
        .register_record_type("swait", || Box::new(SwaitRecord::default()))
        .register_record_type("transform", || Box::new(TransformRecord::default()))
        .register_link_type("ca", {
            let scan = scan.clone();
            move |db| async move {
                db.register_link_set("ca", scan).await;
                Vec::new()
            }
        })
        .db_string(
            &format!("{template}\nrecord(ao, \"ct\") {{ field(VAL, \"0.1\") }}\n"),
            &HashMap::from(macros.map(|(k, v)| (k.to_string(), v.to_string()))),
        )
        .unwrap()
        .build_served()
        .await
        .unwrap();
    let owner = ScanOwner::start(db.clone());
    db.wait_for_pini().await;
    (db, scan, owner)
}

async fn press(db: &PvDatabase, button: &str) {
    db.put_record_field_from_ca_no_notify("X:al:alignParms", button, EpicsValue::Double(1.0))
        .await
        .unwrap();
}

async fn until(what: &str, mut probe: impl FnMut() -> bool) {
    let deadline = deadline_from_now(fact_budget::FACT_BUDGET);
    while !probe() {
        assert!(Instant::now() < deadline, "never came: {what}");
        sleep(Duration::from_millis(5)).await;
    }
}

fn count_time(db: &PvDatabase) -> f64 {
    db.get_pv("ct").unwrap().to_f64().unwrap()
}

#[epics_base_rs::epics_test]
async fn load_sends_the_settings_and_no_start() {
    let (db, scan, _owner) = ioc().await;
    press(&db, "LOAD").await;
    until("P1PV", || scan.was_put("X:scan1.P1PV")).await;
    until("NPTS", || scan.was_put("X:scan1.NPTS")).await;
    assert_eq!(scan.starts(), []);
    assert_eq!(count_time(&db), 0.1);
}

#[epics_base_rs::epics_test]
async fn go_starts_through_a_ca_link_and_restores_the_count_time_after_the_scan() {
    let (db, scan, _owner) = ioc().await;
    for _ in 0..2 {
        scan.puts.lock().unwrap().clear();
        press(&db, "GO").await;
        until("the start", || scan.starts() == [LinkPutOp::Async]).await;
        assert_eq!(count_time(&db), 1.0);
        scan.ends.add_permits(1);
        until("the restore", || count_time(&db) == 0.1).await;
        assert_eq!(scan.starts(), [LinkPutOp::Async]);
    }
}

/// BUSY still reads 0, so scanparm lets the second GO out.
#[epics_base_rs::epics_test]
async fn a_second_go_before_the_scan_runs_goes_out_and_is_not_kept() {
    let (db, scan, _owner) = ioc().await;
    press(&db, "GO").await;
    until("the start", || scan.starts() == [LinkPutOp::Async]).await;
    press(&db, "GO").await;
    let both = [LinkPutOp::Async, LinkPutOp::Plain];
    until("the second start", || scan.starts() == both).await;
    scan.ends.add_permits(1);
    until("the end of the scan", || {
        db.get_pv("X:al:do.PACT").unwrap().to_f64() == Some(0.0)
    })
    .await;
    assert_eq!(scan.starts(), both, "one scan, not another after it");
}
