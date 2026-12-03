//! A `scan-0.1` cycle of a record reading its links allocates nothing,
//! watched or not: C's `dbProcess` reaches each link through its parsed
//! `DBLINK` (`dbAccess.c` `dbGetLink`) and resolves no link metadata, which
//! `dbGet` reads only when a consumer asks (`dbDbLink.c:414-415`). Counted
//! per thread name with the alloc binary's allocator.
//!
//! Tokio only: the thread backend's scan driver allocates a waker per park
//! (`ThreadWaker::for_current_thread`), a count that varies per tick.

#![cfg(tokio_backend)]

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

use alloc_count::named::{self, Name};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::types::EpicsValue;

static SCAN_THREAD: [Name; 1] = [Name::Exact("scan-0.1")];

const N: usize = 20;

const TICK: &str = "record(calc, \"TICK\") { field(SCAN, \".1 second\") field(PHAS, \"-1\") field(CALC, \"VAL+1\") }\n";

/// `N` calcs reading `TICK` through INPA, the link that backs `A`'s metadata.
fn calcs() -> (String, Vec<String>) {
    let mut db = String::from(TICK);
    let mut pvs = Vec::new();
    for i in 0..N {
        db.push_str(&format!(
            "record(calc, \"C{i}\") {{ field(SCAN, \".1 second\") field(INPA, \"TICK\") \
             field(CALC, \"A+1\") }}\n"
        ));
        pvs.push(format!("C{i}"));
    }
    (db, pvs)
}

/// `N` dfanouts reading `TICK` through DOL and driving two outputs, as the
/// bench's dfanout db does: the SELM selection is resolved every cycle.
fn dfanouts() -> (String, Vec<String>) {
    let mut db = String::from(TICK);
    db.push_str("record(calc, \"SINK\") { field(CALC, \"VAL\") }\n");
    db.push_str("record(calc, \"SINK2\") { field(CALC, \"VAL\") }\n");
    let mut pvs = Vec::new();
    for i in 0..N {
        db.push_str(&format!(
            "record(dfanout, \"D{i}\") {{ field(SCAN, \".1 second\") field(DOL, \"TICK\") \
             field(OMSL, \"closed_loop\") field(OUTA, \"SINK\") field(OUTB, \"SINK2\") }}\n"
        ));
        pvs.push(format!("D{i}"));
    }
    (db, pvs)
}

fn tick(db: &PvDatabase) -> u64 {
    match db.get_pv("TICK").expect("TICK") {
        EpicsValue::Double(v) => v as u64,
        other => panic!("TICK: {other:?}"),
    }
}

/// The tick, read in the idle gap after a sweep, so a window holds whole
/// sweeps only.
fn between_sweeps(db: &PvDatabase) -> u64 {
    let t = tick(db);
    while tick(db) == t {
        std::thread::sleep(Duration::from_millis(1));
    }
    std::thread::sleep(Duration::from_millis(40));
    tick(db)
}

/// Allocations per tick on `scan-0.1`, over at least 20 ticks.
fn allocs_per_tick(db: &PvDatabase) -> (u64, u64) {
    std::thread::sleep(Duration::from_secs(1));
    let t0 = between_sweeps(db);
    let window = named::open(&SCAN_THREAD);
    std::thread::sleep(Duration::from_secs(2));
    let t1 = between_sweeps(db);
    let [allocs] = window.close().map(|c| c.allocs);
    let ticks = t1 - t0;
    assert!(ticks >= 10, "scan-0.1 ran {ticks} ticks in 2 s");
    (allocs, ticks)
}

/// The cycle allocates nothing unwatched, and `monitors` subscribers per
/// record add nothing.
async fn assert_scan_allocates_nothing(
    (db_text, pvs): (String, Vec<String>),
    monitors: usize,
) -> Arc<PvDatabase> {
    let db = IocBuilder::new()
        .db_string(&db_text, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap()
        .0;
    let scan = ScanOwner::start(db.clone());

    let (unwatched, ticks) = allocs_per_tick(&db);
    assert_eq!(
        unwatched, 0,
        "scan-0.1 allocated {unwatched} times in {ticks} ticks, unwatched"
    );

    let mut subs = Vec::new();
    for pv in &pvs {
        for _ in 0..monitors {
            subs.push(
                DbSubscription::subscribe(&db, pv)
                    .await
                    .unwrap_or_else(|e| panic!("{pv} subscribes: {e:?}")),
            );
        }
    }
    let (watched, ticks) = allocs_per_tick(&db);
    assert_eq!(
        watched,
        0,
        "scan-0.1 allocated {watched} times in {ticks} ticks, all {} watched",
        pvs.len()
    );
    for sub in &mut subs {
        assert!(sub.try_recv_event().is_ok(), "a watched record posted");
    }
    drop(scan);
    db
}

/// A post carries no metadata, so the cycle walks no INPA target for it.
#[epics_macros_rs::epics_test]
async fn a_calc_cycle_reading_inpa_allocates_nothing() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = assert_scan_allocates_nothing(calcs(), 1).await;
    let c0 = db.get_pv("C0").expect("C0").to_f64().expect("double");
    assert!(c0 > 10.0, "C0 read TICK through INPA: {c0}");
}

/// The SELM selection is held in place, not collected per cycle.
#[epics_macros_rs::epics_test]
async fn a_dfanout_cycle_driving_its_outputs_allocates_nothing() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = assert_scan_allocates_nothing(dfanouts(), 1).await;
    let sink = db.get_pv("SINK").expect("SINK").to_f64().expect("double");
    assert!(sink > 10.0, "D0 drove TICK into SINK: {sink}");
}

/// Three monitors per record spill the record's subscriber list, which grew
/// at attach: a post to them allocates nothing.
#[epics_macros_rs::epics_test]
async fn three_monitors_per_record_allocate_nothing() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    assert_scan_allocates_nothing(calcs(), 3).await;
}
