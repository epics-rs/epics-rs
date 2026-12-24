//! swait ODLY ("Output Execute Delay") defers the OUT-link write and the OEVT
//! software-event post to the delayed (watchdog) cycle — C
//! `swaitRecord.c::schedOutput` (lines 719-729): when `odly > 0` the OUT write,
//! forward link, and OEVT post are scheduled `odly` seconds later via the
//! watchdog, with the record held active (PACT=1); when `odly == 0` they fire
//! immediately. The value side is NOT deferred: C `process` runs `monitor()`
//! (line 475) on the delay-START cycle — only `execOutput` (the watchdog, at
//! delay-end) is delayed, and it posts no monitors. The Rust port models this
//! with `CompleteDeferOutput` (which runs the full monitor epilogue this cycle —
//! posting VAL at delay-start — while holding PACT and deferring only the
//! OUT/OEVT/FLNK tail via `ReprocessAfter`) plus an `output_wait` continuation
//! branch that emits the output exactly once.
//!
//! These tests pin the framework-observable effects: on the delaying cycle the
//! OUT target keeps its seed and the OEVT event does NOT fire (output deferred),
//! while VAL IS posted to monitors (value side at delay-start, not delay-end);
//! on the continuation the target is driven to OVAL and the event posts once.
//! The continuation is driven directly (`process_record_continuation`, as the
//! scalcout ODLY test does) so the assertion is deterministic and does not race
//! the real timer (ODLY=100s makes the timer unfireable here).

use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

use epics_base_rs::error::CaResult;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::record::{FieldDesc, ProcessOutcome, Record, ScanType};
use epics_base_rs::server::records::ai::AiRecord;
use epics_base_rs::server::records::swait::SwaitRecord;
use epics_base_rs::types::EpicsValue;

/// A `SCAN="Event"` sibling counting one process per OEVT fire.
struct ProcCounter {
    count: Arc<AtomicUsize>,
}

impl Record for ProcCounter {
    fn record_type(&self) -> &'static str {
        "swait_odly_proc_counter"
    }
    fn process(&mut self) -> CaResult<ProcessOutcome> {
        self.count.fetch_add(1, Ordering::SeqCst);
        Ok(ProcessOutcome::complete())
    }
    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        match name {
            "VAL" => Some(EpicsValue::Double(0.0)),
            _ => None,
        }
    }
    fn put_field(&mut self, _name: &str, _value: EpicsValue) -> CaResult<()> {
        Ok(())
    }
    fn declared_fields(&self) -> &'static [FieldDesc] {
        &[]
    }
}

async fn add_event_sibling(db: &PvDatabase, name: &str, evnt: &str, counter: Arc<AtomicUsize>) {
    db.add_record(name, Box::new(ProcCounter { count: counter }))
        .await
        .unwrap();
    {
        let r = db.get_record(name).unwrap();
        let mut inst = r.write();
        inst.common.scan = ScanType::Event;
        inst.common.text.evnt = evnt.into();
    }
    db.update_scan_index(name, ScanType::Passive, ScanType::Event, 0, 0);
}

/// OUTN put as a client puts it: `special` adds the output `recDynLink`.
/// Once per test: it is also C's `callbackInit`, since the link's events are
/// applied on a callback band.
async fn link_out(db: &PvDatabase, rec: &str, target: &str) {
    epics_base_rs::runtime::task::background_init();
    db.put_pv_no_process(&format!("{rec}.OUTN"), EpicsValue::String(target.into()))
        .await
        .unwrap();
    settle(db, &format!("{rec}.OUTV"), 0.0).await;
}

/// Wait until `pv` reads `want` — the OUT write is a CA put — and fail naming
/// it if it never does.
async fn settle(db: &PvDatabase, pv: &str, want: f64) {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while std::time::Instant::now() < deadline {
        if db.get_pv(pv).unwrap().to_f64() == Some(want) {
            return;
        }
        epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(5)).await;
    }
    panic!("{pv} never reached {want}: {:?}", db.get_pv(pv));
}

/// ODLY>0: the delaying cycle defers, the continuation drives OUT to OVAL and
/// posts OEVT exactly once.
#[epics_macros_rs::epics_test]
async fn swait_odly_defers_out_write_and_oevt_to_continuation() {
    let db = PvDatabase::new();
    // No `iocRun` over this database: the running transition is its own.
    db.scan_control().run();
    let count = Arc::new(AtomicUsize::new(0));
    add_event_sibling(&db, "W_SIB", "9", count.clone()).await;

    // OUT target seeded 0.0 — must not be driven to OVAL while deferred.
    db.add_record("W_TGT", Box::new(AiRecord::new(0.0)))
        .await
        .unwrap();

    // swait: CALC="A", A=42 → VAL=42=OVAL (DOPT=0); OOPT=Every → output due;
    // ODLY=100 (real timer cannot fire within the test); OUT→W_TGT; OEVT=9.
    let mut w = SwaitRecord::default();
    w.put_field("CALC", EpicsValue::String("A".into())).unwrap();
    w.put_field("A", EpicsValue::Double(42.0)).unwrap();
    w.put_field("OOPT", EpicsValue::Short(0)).unwrap();
    w.put_field("ODLY", EpicsValue::Float(100.0)).unwrap();
    w.put_field("OEVT", EpicsValue::UShort(9)).unwrap();
    db.add_record("W_ODLY", Box::new(w)).await.unwrap();
    link_out(&db, "W_ODLY", "W_TGT").await;

    // Delaying cycle: ODLY>0 defers. OUT not written, OEVT not posted.
    let mut v1 = epics_base_rs::server::database::ProcStack::new();
    db.process_record_with_links("W_ODLY", &mut v1)
        .await
        .unwrap();
    // Give any erroneous spawned OEVT post time to land before asserting none.
    epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(60)).await;
    assert_eq!(
        db.get_pv("W_TGT").unwrap().to_f64(),
        Some(0.0),
        "ODLY>0 delaying cycle must NOT write OUT (deferred to the watchdog)"
    );
    assert_eq!(
        count.load(Ordering::SeqCst),
        0,
        "ODLY>0 delaying cycle must NOT post OEVT (deferred with the OUT write)"
    );

    // Continuation (delayed watchdog cycle): OUT driven to OVAL=42, OEVT posts.
    let mut v2 = epics_base_rs::server::database::ProcStack::new();
    db.process_record_continuation("W_ODLY", &mut v2)
        .await
        .unwrap();
    // OEVT post is spawned (like dispatch_event_record) — poll then settle.
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while std::time::Instant::now() < deadline {
        if count.load(Ordering::SeqCst) >= 1 {
            break;
        }
        epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(5)).await;
    }
    // Continuation drives OUT to OVAL=42 after the ODLY delay.
    settle(&db, "W_TGT", 42.0).await;
    assert_eq!(
        count.load(Ordering::SeqCst),
        1,
        "continuation must post OEVT exactly once after the ODLY delay"
    );
}

/// PACT is held during the ODLY delay (`CompleteDeferOutput` holds PACT via its
/// `ReprocessAfter` continuation): a foreign `dbProcess` inside the delay window
/// BAILS at the PACT entry guard (the cited construct is a comment, not a
/// statement: `swaitRecord.c:716` "THE RECORD REMAINS ACTIVE WHILE WAITING ON
/// THE WATCHDOG") instead of re-entering the
/// `output_wait` continuation and firing the deferred OUT / OEVT early. Without
/// the PACT hold the foreign process drives the target to OVAL before the delay
/// elapses.
#[epics_macros_rs::epics_test]
async fn swait_odly_holds_pact_foreign_process_does_not_fire_early() {
    let db = PvDatabase::new();
    // No `iocRun` over this database: the running transition is its own.
    db.scan_control().run();
    let count = Arc::new(AtomicUsize::new(0));
    add_event_sibling(&db, "W3_SIB", "13", count.clone()).await;

    db.add_record("W3_TGT", Box::new(AiRecord::new(0.0)))
        .await
        .unwrap();

    let mut w = SwaitRecord::default();
    w.put_field("CALC", EpicsValue::String("A".into())).unwrap();
    w.put_field("A", EpicsValue::Double(42.0)).unwrap();
    w.put_field("OOPT", EpicsValue::Short(0)).unwrap();
    w.put_field("ODLY", EpicsValue::Float(100.0)).unwrap();
    w.put_field("OEVT", EpicsValue::UShort(13)).unwrap();
    db.add_record("W3_ODLY", Box::new(w)).await.unwrap();
    link_out(&db, "W3_ODLY", "W3_TGT").await;

    // Delaying cycle: PACT held, output deferred.
    let mut v1 = epics_base_rs::server::database::ProcStack::new();
    db.process_record_with_links("W3_ODLY", &mut v1)
        .await
        .unwrap();
    assert_eq!(
        db.get_pv("W3_TGT").unwrap().to_f64(),
        Some(0.0),
        "output deferred on the delaying cycle"
    );

    // Foreign dbProcess DURING the delay (is_continuation=false): must bail at
    // the PACT entry guard, NOT fire the deferred output early.
    let mut v2 = epics_base_rs::server::database::ProcStack::new();
    db.process_record_with_links("W3_ODLY", &mut v2)
        .await
        .unwrap();
    epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(40)).await;
    assert_eq!(
        db.get_pv("W3_TGT").unwrap().to_f64(),
        Some(0.0),
        "PACT held: a foreign dbProcess during the ODLY delay must NOT fire the \
         deferred OUT early (it bails at the entry guard, as C does)"
    );
    assert_eq!(
        count.load(Ordering::SeqCst),
        0,
        "PACT held: a foreign dbProcess must NOT post OEVT early"
    );

    // Continuation (bypasses the PACT guard): fires the deferred output once.
    let mut v3 = epics_base_rs::server::database::ProcStack::new();
    db.process_record_continuation("W3_ODLY", &mut v3)
        .await
        .unwrap();
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while std::time::Instant::now() < deadline {
        if count.load(Ordering::SeqCst) >= 1 {
            break;
        }
        epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(5)).await;
    }
    settle(&db, "W3_TGT", 42.0).await;
    assert_eq!(
        count.load(Ordering::SeqCst),
        1,
        "continuation posts OEVT exactly once"
    );
}

/// The value side posts at delay-START, not delay-end. C `swaitRecord.c::process`
/// runs `monitor()` (line 475) on the delaying cycle — `schedOutput` armed the
/// watchdog with `async=TRUE` but `process` falls through to `monitor()` before
/// the `if(!async)` forward-link tail — so a CA/PVA monitor client sees VAL the
/// moment the record processes, with only the OUT write/OEVT/FLNK delayed by
/// ODLY. (Unlike calcout/scalcout/acalcout, whose C `process` returns BEFORE
/// `monitor()` and so post VAL at delay-end.) This is the regression guard for
/// the gross divergence the bare-`AsyncPending` port had: VAL arriving ODLY
/// seconds late.
#[epics_macros_rs::epics_test]
async fn swait_odly_posts_val_at_delay_start_not_delay_end() {
    use epics_base_rs::server::database::db_access::DbSubscription;

    let db = PvDatabase::new();
    db.scan_control().run();
    let count = Arc::new(AtomicUsize::new(0));
    add_event_sibling(&db, "W4_SIB", "17", count.clone()).await;
    db.add_record("W4_TGT", Box::new(AiRecord::new(0.0)))
        .await
        .unwrap();

    // swait: CALC="A", A=42 → VAL=42; OOPT=Every → output due; ODLY=100; OUT→tgt.
    let mut w = SwaitRecord::default();
    w.put_field("CALC", EpicsValue::String("A".into())).unwrap();
    w.put_field("A", EpicsValue::Double(42.0)).unwrap();
    w.put_field("OOPT", EpicsValue::Short(0)).unwrap();
    w.put_field("ODLY", EpicsValue::Float(100.0)).unwrap();
    w.put_field("OEVT", EpicsValue::UShort(17)).unwrap();
    db.add_record("W4_ODLY", Box::new(w)).await.unwrap();
    link_out(&db, "W4_ODLY", "W4_TGT").await;

    // Subscribe to VAL (DBE_VALUE|DBE_LOG) BEFORE processing.
    let mut sub = DbSubscription::subscribe(&db, "W4_ODLY.VAL")
        .await
        .expect("VAL subscription");

    // Delaying cycle: ODLY>0 defers the OUTPUT, but the value side posts NOW.
    let mut v1 = epics_base_rs::server::database::ProcStack::new();
    db.process_record_with_links("W4_ODLY", &mut v1)
        .await
        .unwrap();

    // Decisive: VAL=42 must reach the monitor on the delaying cycle. The buggy
    // bare-`AsyncPending` port posted nothing here (VAL only at the continuation),
    // so this recv would time out.
    let posted = epics_base_rs::runtime::task::timeout(
        std::time::Duration::from_millis(500),
        sub.recv_f64(),
    )
    .await
    .expect("VAL must be posted at delay-START (not deferred to the watchdog)");
    assert_eq!(
        posted,
        Some(42.0),
        "swait posts VAL at the START of the ODLY delay (C monitor() line 475), \
         not at delay-end"
    );
    // The OUTPUT is still deferred: target keeps its seed on the delaying cycle.
    assert_eq!(
        db.get_pv("W4_TGT").unwrap().to_f64(),
        Some(0.0),
        "the OUT write stays deferred even though VAL posted at delay-start"
    );

    // Continuation: drives OUT, but must NOT re-post VAL (C execOutput posts no
    // monitors; the value was already posted at delay-start, so VAL is unchanged
    // and the framework's change-detection skips it).
    let mut v2 = epics_base_rs::server::database::ProcStack::new();
    db.process_record_continuation("W4_ODLY", &mut v2)
        .await
        .unwrap();
    settle(&db, "W4_TGT", 42.0).await;
    let re_post = epics_base_rs::runtime::task::timeout(
        std::time::Duration::from_millis(150),
        sub.recv_f64(),
    )
    .await;
    assert!(
        re_post.is_err(),
        "continuation must NOT re-post VAL — it was already posted at delay-start \
         (C execOutput posts no monitors); got {re_post:?}"
    );
}

/// The forward link (FLNK) is deferred to the continuation too. C swait runs
/// `recGblFwdLink` inside `execOutput` (delay-end), not in `process` on the
/// delaying cycle — when the watchdog is armed (`async=TRUE`) the
/// `if(!async){recGblFwdLink; pact=FALSE;}` tail is skipped. The Rust
/// `CompleteDeferOutput` runs the monitor epilogue at delay-start but skips the
/// forward-link tail, so a passive FLNK target processes only after the delay,
/// alongside the OUT write and OEVT. (Regression guard for the
/// `run_forward_link_tail` skip in the defer branch: without it the new
/// Complete-epilogue path would fire FLNK at delay-start.)
#[epics_macros_rs::epics_test]
async fn swait_odly_defers_forward_link_to_continuation() {
    let db = PvDatabase::new();
    db.scan_control().run();
    let fcount = Arc::new(AtomicUsize::new(0));
    // Passive FLNK target counting each process (no SCAN=Event — FLNK processes
    // it directly).
    db.add_record(
        "W5_FLNK",
        Box::new(ProcCounter {
            count: fcount.clone(),
        }),
    )
    .await
    .unwrap();

    // swait: CALC="A", A=42 → output due; ODLY=100; FLNK→W5_FLNK.
    let mut w = SwaitRecord::default();
    w.put_field("CALC", EpicsValue::String("A".into())).unwrap();
    w.put_field("A", EpicsValue::Double(42.0)).unwrap();
    w.put_field("OOPT", EpicsValue::Short(0)).unwrap();
    w.put_field("ODLY", EpicsValue::Float(100.0)).unwrap();
    db.add_record("W5_ODLY", Box::new(w)).await.unwrap();
    db.put_pv_no_process("W5_ODLY.FLNK", EpicsValue::String("W5_FLNK".into()))
        .await
        .unwrap();

    // The forward links bind at iocInit, as C's do.
    db.ioc_init().await;

    // Delaying cycle: FLNK must NOT fire (C defers recGblFwdLink to execOutput).
    let mut v1 = epics_base_rs::server::database::ProcStack::new();
    db.process_record_with_links("W5_ODLY", &mut v1)
        .await
        .unwrap();
    epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(40)).await;
    assert_eq!(
        fcount.load(Ordering::SeqCst),
        0,
        "FLNK deferred on the delaying cycle (C runs recGblFwdLink in execOutput, \
         at delay-end)"
    );

    // Continuation: FLNK fires exactly once, at delay-end.
    let mut v2 = epics_base_rs::server::database::ProcStack::new();
    db.process_record_continuation("W5_ODLY", &mut v2)
        .await
        .unwrap();
    epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(40)).await;
    assert_eq!(
        fcount.load(Ordering::SeqCst),
        1,
        "FLNK fires exactly once on the continuation (delay-end)"
    );
}

/// ODLY=0: OUT write and OEVT both fire synchronously on the single cycle —
/// the regression guard that the defer is gated strictly on `odly > 0`.
#[epics_macros_rs::epics_test]
async fn swait_no_odly_writes_out_and_posts_oevt_synchronously() {
    let db = PvDatabase::new();
    // No `iocRun` over this database: the running transition is its own.
    db.scan_control().run();
    let count = Arc::new(AtomicUsize::new(0));
    add_event_sibling(&db, "W2_SIB", "11", count.clone()).await;

    db.add_record("W2_TGT", Box::new(AiRecord::new(0.0)))
        .await
        .unwrap();

    let mut w = SwaitRecord::default();
    w.put_field("CALC", EpicsValue::String("A".into())).unwrap();
    w.put_field("A", EpicsValue::Double(7.0)).unwrap();
    w.put_field("OOPT", EpicsValue::Short(0)).unwrap();
    // ODLY default 0 → synchronous.
    w.put_field("OEVT", EpicsValue::UShort(11)).unwrap();
    db.add_record("W2_ODLY", Box::new(w)).await.unwrap();
    link_out(&db, "W2_ODLY", "W2_TGT").await;

    let mut v = epics_base_rs::server::database::ProcStack::new();
    db.process_record_with_links("W2_ODLY", &mut v)
        .await
        .unwrap();
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while std::time::Instant::now() < deadline {
        if count.load(Ordering::SeqCst) >= 1 {
            break;
        }
        epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(5)).await;
    }
    // ODLY=0: OUT written to OVAL=7 from the same cycle.
    settle(&db, "W2_TGT", 7.0).await;
    assert_eq!(
        count.load(Ordering::SeqCst),
        1,
        "ODLY=0: OEVT posts once on the same cycle"
    );
}
