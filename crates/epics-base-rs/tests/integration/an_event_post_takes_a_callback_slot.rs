//! C `postEvent` (dbScan.c:536-548) makes one `callbackRequest` for each PRIO
//! whose list holds a record, on that PRIO's band: a full band refuses its own
//! list alone and says so once, and an empty list asks for no slot.

use std::collections::HashMap;
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Condvar, Mutex};

use epics_base_rs::runtime::background::CallbackQueueStats;
use epics_base_rs::runtime::background::callback_executor::{set_parallel_threads, set_queue_size};
use epics_base_rs::runtime::task::{
    CallbackPriority, background_callback_stats, spawn_blocking_background,
};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::ScanType;
use epics_base_rs::types::EpicsValue;

const BANDS: [CallbackPriority; 3] = CallbackPriority::ALL;

/// A band whose one worker is held.
struct HeldBand {
    band: CallbackPriority,
    open: Arc<(Mutex<bool>, Condvar)>,
    done: (Sender<()>, Receiver<()>),
    held: usize,
}

impl HeldBand {
    fn new(band: CallbackPriority) -> Self {
        let mut held = Self {
            band,
            open: Arc::default(),
            done: channel(),
            held: 0,
        };
        let (running_tx, running) = channel();
        held.hold(move || running_tx.send(()).unwrap());
        running.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
        held
    }

    /// Every ring slot taken as well, with none refused.
    fn full(band: CallbackPriority) -> Self {
        let mut held = Self::new(band);
        while stats(band).num_used < stats(band).size {
            held.hold(|| {});
        }
        held
    }

    fn hold(&mut self, running: impl FnOnce() + Send + 'static) {
        self.held += 1;
        let (gate, done) = (self.open.clone(), self.done.0.clone());
        drop(spawn_blocking_background(self.band, move |_| {
            running();
            let mut open = gate.0.lock().unwrap();
            while !*open {
                open = gate.1.wait(open).unwrap();
            }
            done.send(()).unwrap();
        }));
    }

    /// Let the band go; every request it was held with has run on return.
    fn release(self) {
        *self.open.0.lock().unwrap() = true;
        self.open.1.notify_all();
        for _ in 0..self.held {
            self.done.1.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
        }
    }
}

fn stats(band: CallbackPriority) -> CallbackQueueStats {
    background_callback_stats(false).unwrap()[band.index()]
}

fn overflows() -> [usize; 3] {
    BANDS.map(|band| stats(band).num_overflow as usize)
}

/// Every request the band has taken so far has run on return.
fn ran(band: CallbackPriority) {
    let (tx, rx) = channel();
    drop(spawn_blocking_background(band, move |_| {
        tx.send(()).unwrap()
    }));
    rx.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
}

async fn put(db: &PvDatabase, rec: &str, field: &str, value: &str) {
    db.put_record_field_from_ca(rec, field, EpicsValue::String(value.into()))
        .await
        .unwrap();
}

/// `EV` processed with `event` in its VAL.
async fn post(db: &PvDatabase, event: &str) {
    put(db, "EV", "VAL", event).await;
    put(db, "EV", "PROC", "1").await;
}

fn cycles(db: &PvDatabase, rec: &str) -> f64 {
    db.get_pv(rec).unwrap().to_f64().unwrap()
}

async fn ioc(records: &str) -> Arc<PvDatabase> {
    let ioc = IocBuilder::new()
        .db_string(records, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = Arc::clone(ioc.database());
    assert!(ioc.run().await);
    db
}

/// One worker and `size` ring slots on every band: `callbackSetQueueSize` and
/// `callbackParallelThreads` before `callbackInit`.
fn bands_of(size: usize) {
    set_queue_size(size);
    set_parallel_threads(1, None);
}

#[epics_macros_rs::epics_test]
async fn a_full_band_refuses_its_own_list_alone_and_counts_the_episode_once() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    bands_of(2);
    let db = ioc(r#"
record(event, "EV") { }
record(calcout, "OEV") { field(CALC, "1") field(OEVT, "heard") }
record(calc, "ON0") { field(SCAN, "Event") field(EVNT, "heard") field(PRIO, "LOW") field(CALC, "VAL+1") }
record(calc, "ON1") { field(SCAN, "Event") field(EVNT, "heard") field(PRIO, "MEDIUM") field(CALC, "VAL+1") }
record(calc, "ON2") { field(SCAN, "Event") field(EVNT, "heard") field(PRIO, "HIGH") field(CALC, "VAL+1") }
"#)
    .await;
    let heard = || ["ON0", "ON1", "ON2"].map(|rec| cycles(&db, rec));

    let mut refused = [0; 3];
    let mut want = [0.0; 3];
    for full in BANDS {
        for _episode in 0..2 {
            let held = HeldBand::full(full);
            let free = BANDS.into_iter().filter(|band| *band != full);
            post(&db, "unheard").await;
            assert_eq!(
                overflows(),
                refused,
                "nobody scans on it: no slot asked for"
            );
            refused[full.index()] += 1;
            for posted in 0..3 {
                match posted {
                    0 => post(&db, "heard").await,
                    1 => post(&db, " heard ").await,
                    _ => put(&db, "OEV", "PROC", "1").await,
                }
                for band in free.clone() {
                    ran(band);
                    want[band.index()] += 1.0;
                }
                assert_eq!(heard(), want, "{full:?} full, post {posted}");
                assert_eq!(overflows(), refused, "one full band, said once");
            }
            held.release();

            post(&db, "heard").await;
            for band in BANDS {
                ran(band);
                want[band.index()] += 1.0;
            }
            assert_eq!(heard(), want, "{full:?} has a slot free again");
        }
    }
}

#[epics_macros_rs::epics_test]
async fn a_prio_no_listener_has_is_asked_for_no_slot() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    bands_of(2);
    let db = ioc(r#"
record(event, "EV") { }
record(calc, "R") { field(SCAN, "Event") field(EVNT, "a") field(CALC, "VAL+1") }
"#)
    .await;
    for (on, prio) in BANDS.into_iter().zip(["LOW", "MEDIUM", "HIGH"]) {
        put(&db, "R", "PRIO", prio).await;
        let before = cycles(&db, "R");
        let held = BANDS.map(|band| (band != on).then(|| HeldBand::full(band)));
        for _ in 0..5 {
            post(&db, "a").await;
            ran(on);
        }
        assert_eq!(cycles(&db, "R") - before, 5.0, "{prio}");
        assert_eq!(overflows(), [0; 3], "{prio}");
        held.into_iter().flatten().for_each(HeldBand::release);
    }
}

#[epics_macros_rs::epics_test]
async fn a_prio_put_moves_the_record_to_its_new_band() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    bands_of(2);
    let db = ioc(r#"
record(event, "EV") { }
record(calc, "R") { field(SCAN, "Event") field(EVNT, "a") field(CALC, "VAL+1") }
"#)
    .await;

    let full = HeldBand::full(CallbackPriority::Low);
    for (prio, want) in [("LOW", 0.0), ("HIGH", 1.0), ("LOW", 1.0), ("MEDIUM", 2.0)] {
        put(&db, "R", "PRIO", prio).await;
        post(&db, "a").await;
        ran(CallbackPriority::Medium);
        ran(CallbackPriority::High);
        assert_eq!(cycles(&db, "R"), want, "LOW is full, PRIO is {prio}");
    }
    full.release();

    // The callback scans the list as it is when it runs.
    put(&db, "R", "PRIO", "LOW").await;
    for (now, want) in [("HIGH", 2.0), ("LOW", 3.0)] {
        let held = HeldBand::new(CallbackPriority::Low);
        put(&db, "R", "PRIO", "LOW").await;
        post(&db, "a").await;
        put(&db, "R", "PRIO", now).await;
        held.release();
        BANDS.into_iter().for_each(ran);
        assert_eq!(cycles(&db, "R"), want, "posted at LOW, scanned at {now}");
    }
}

#[epics_macros_rs::epics_test]
async fn posts_on_one_prio_are_scanned_in_their_order() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    bands_of(8);
    let db = ioc(r#"
record(event, "EV") { }
record(calc, "LOG") { field(CALC, "VAL*10+A") }
record(calcout, "A") { field(SCAN, "Event") field(EVNT, "a") field(CALC, "1") field(OUT, "LOG.A PP") }
record(calcout, "B") { field(SCAN, "Event") field(EVNT, "b") field(CALC, "2") field(OUT, "LOG.A PP") }
"#)
    .await;
    for (band, prio) in BANDS.into_iter().zip(["LOW", "MEDIUM", "HIGH"]) {
        put(&db, "A", "PRIO", prio).await;
        put(&db, "B", "PRIO", prio).await;
        put(&db, "LOG", "VAL", "0").await;
        let held = HeldBand::new(band);
        for event in ["a", "b", "b", "a"] {
            post(&db, event).await;
        }
        assert_eq!(cycles(&db, "LOG"), 0.0);
        held.release();
        ran(band);
        assert_eq!(cycles(&db, "LOG"), 1221.0, "{prio}");
    }
}

/// Each event a record of `EVENTS` has been listed on, posted once.
const EVENTS: [&str; 3] = ["a", "b", "7"];

/// Post every event and expect `R` to process for `listed` alone, once.
async fn listed_on(db: &PvDatabase, listed: Option<&str>) {
    for event in EVENTS {
        let before = cycles(db, "R");
        db.post_event_named(event).await;
        let want = if listed == Some(event) { 1.0 } else { 0.0 };
        assert_eq!(cycles(db, "R") - before, want, "{event}: on {listed:?}");
    }
    let on_list = db.records_for_scan(ScanType::Event).await.len();
    assert_eq!(on_list, usize::from(listed.is_some()));
}

const MOVING: &str = r#"
record(calc, "R") { field(SCAN, "Event") field(EVNT, "a") field(CALC, "VAL+1") }
"#;

#[epics_macros_rs::epics_test]
async fn an_evnt_or_prio_put_leaves_one_entry_on_the_event_named() {
    let db = ioc(MOVING).await;
    listed_on(&db, Some("a")).await;
    put(&db, "R", "EVNT", "b").await;
    listed_on(&db, Some("b")).await;
    put(&db, "R", "EVNT", "b").await;
    listed_on(&db, Some("b")).await;
    put(&db, "R", "EVNT", " 7.5 ").await;
    listed_on(&db, Some("7")).await;
    put(&db, "R", "EVNT", "0").await;
    for event in EVENTS {
        db.post_event_named(event).await;
    }
    let idle = cycles(&db, "R");
    put(&db, "R", "EVNT", "a").await;
    assert_eq!(cycles(&db, "R"), idle);
    listed_on(&db, Some("a")).await;

    for prio in ["HIGH", "MEDIUM", "MEDIUM", "LOW"] {
        put(&db, "R", "PRIO", prio).await;
        listed_on(&db, Some("a")).await;
    }

    put(&db, "R", "SCAN", "Passive").await;
    put(&db, "R", "EVNT", "b").await;
    put(&db, "R", "PRIO", "HIGH").await;
    listed_on(&db, None).await;
    put(&db, "R", "SCAN", "Event").await;
    listed_on(&db, Some("b")).await;
}

/// EVNT, PRIO and SCAN put from three threads: whichever lands last, the record is
/// listed once, on the event EVNT then names, or not at all.
#[epics_macros_rs::epics_test]
async fn evnt_prio_and_scan_put_at_once_leave_one_entry() {
    let db = ioc(MOVING).await;
    let put_all = |field: &'static str, values: [&'static str; 2]| {
        let db = db.clone();
        std::thread::spawn(move || {
            epics_base_rs::runtime::task::test_block_on(async {
                for _ in 0..200 {
                    for value in values {
                        put(&db, "R", field, value).await;
                    }
                }
            })
        })
    };
    for scan in ["Event", "Passive"] {
        let events = put_all("EVNT", ["a", "b"]);
        let prios = put_all("PRIO", ["HIGH", "LOW"]);
        let other = if scan == "Event" { "Passive" } else { "Event" };
        let scans = put_all("SCAN", [other, scan]);
        events.join().unwrap();
        prios.join().unwrap();
        scans.join().unwrap();
        listed_on(&db, (scan == "Event").then_some("b")).await;
    }
}
