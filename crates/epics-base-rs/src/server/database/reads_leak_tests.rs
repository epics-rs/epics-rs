//! The input stage's owned reads are freed every cycle: a leak of
//! [`Reads::Links`](super::processing) — the one `drop_reads` is the only
//! thing that frees — shows as heap growth over thousands of cycles.

use std::alloc::{GlobalAlloc, Layout};
use std::cell::Cell;
use std::collections::HashMap;

use crate::server::ioc_builder::IocBuilder;
use crate::types::EpicsValue;

thread_local! {
    /// Live bytes allocated by this thread, net of its frees. Per thread so
    /// concurrently running tests cannot move each other's count.
    static LIVE: Cell<isize> = const { Cell::new(0) };
}

struct Counting;

// SAFETY: forwards every call to `alloc_count` unchanged, whose `stall` works
// through this; the counter is a const-initialised thread-local `Cell`, which
// never allocates.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        LIVE.with(|n| n.set(n.get() + layout.size() as isize));
        unsafe { alloc_count::Counting.alloc(layout) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        LIVE.with(|n| n.set(n.get() - layout.size() as isize));
        unsafe { alloc_count::Counting.dealloc(ptr, layout) }
    }
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        LIVE.with(|n| n.set(n.get() + new_size as isize - layout.size() as isize));
        unsafe { alloc_count::Counting.realloc(ptr, layout, new_size) }
    }
}

#[global_allocator]
static ALLOC: Counting = Counting;

const DB: &str = r#"
record(ao, "SRC") { field(VAL, "7") }
record(stringin, "SSRC") { field(VAL, "hi") }
record(waveform, "SRCW") { field(NELM, "4") field(FTVL, "DOUBLE") field(INP, [1,2,3,4]) }
record(waveform, "W") { field(NELM, "4") field(FTVL, "DOUBLE") field(INP, "SRCW NPP") }
record(ao, "AO") { field(OMSL, "closed_loop") field(DOL, "SRC NPP") }
record(calc, "CA") { field(INPA, "SRC NPP") field(CALC, "A") }
record(longin, "LI") { field(INP, "SRC NPP") }
record(stringin, "SI") { field(INP, "SSRC NPP") }
"#;

const CYCLES: usize = 3000;
const NAMES: [&str; 5] = ["W", "AO", "CA", "LI", "SI"];

async fn cycle(db: &super::PvDatabase, name: &str) {
    let mut visited = super::ProcStack::new();
    db.process_record_with_links(name, &mut visited)
        .await
        .expect("process");
}

#[test]
fn input_stage_reads_are_freed_every_cycle() {
    crate::runtime::task::test_ioc_thread(|| {
        crate::runtime::task::test_block_on(input_stage_reads_are_freed_every_cycle_body())
    });
}

async fn input_stage_reads_are_freed_every_cycle_body() {
    let (db, _) = IocBuilder::new()
        .db_string(DB, &HashMap::new())
        .expect("db")
        .build()
        .await
        .expect("ioc");
    db.initialize_link_locality().await;
    db.setup_cp_links().await;
    // Settle one-time growth (record caches, hash tables) before counting.
    for name in NAMES {
        for _ in 0..200 {
            cycle(&db, name).await;
        }
    }
    for name in NAMES {
        let before = LIVE.with(Cell::get);
        for _ in 0..CYCLES {
            cycle(&db, name).await;
        }
        let grown = LIVE.with(Cell::get) - before;
        assert!(
            crate::runtime::task::in_test_ioc_thread(),
            "counted off an IOC thread"
        );
        assert_eq!(
            grown, 0,
            "{name}: {grown} B of heap grown over {CYCLES} cycles"
        );
    }
    // Every read landed, so the zero above is not a stage that read nothing.
    let get = |pv: &'static str| db.get_pv(pv);
    assert_eq!(get("AO").unwrap(), EpicsValue::Double(7.0));
    assert_eq!(get("CA").unwrap(), EpicsValue::Double(7.0));
    assert_eq!(get("LI").unwrap(), EpicsValue::Long(7));
    assert_eq!(get("SI").unwrap(), EpicsValue::String("hi".into()));
    assert_eq!(
        get("W").unwrap(),
        EpicsValue::DoubleArray(vec![1.0, 2.0, 3.0, 4.0].into())
    );
}

const TIMER_DB: &str = r#"
record(bo, "BO") { field(HIGH, "100000") }
record(histogram, "H") { field(SDEL, "100000") }
"#;

const REARMS: usize = 1000;

/// C `callbackRequestDelayed` on a pending `CALLBACK` restarts its one timer
/// (`timer.cpp:65-126`), so re-arming a delayed callback N times leaves one
/// pending entry, not N: neither the heap nor the timer's queue grows with the
/// re-arms. The queue is counted, not the database's strong count, which any
/// other thread's passing upgrade of a weak handle also moves.
#[test]
fn delayed_callback_rearms_keep_one_timer_entry() {
    crate::runtime::task::test_ioc_thread(|| {
        crate::runtime::task::test_block_on(delayed_callback_rearms_keep_one_timer_entry_body())
    });
}

async fn delayed_callback_rearms_keep_one_timer_entry_body() {
    let (db, _) = IocBuilder::new()
        .db_string(TIMER_DB, &HashMap::new())
        .expect("db")
        .build()
        .await
        .expect("ioc");
    // bo `VAL=1` with HIGH > 0 arms its one-shot (`boRecord.c:257-262`); a
    // histogram SDEL put re-arms its watchdog (`histogramRecord.c:282-285`).
    let rearm = |field: &'static str, value: EpicsValue| {
        let db = db.clone();
        async move {
            let rec = if field == "VAL" { "BO" } else { "H" };
            db.put_record_field_from_ca(rec, field, value)
                .await
                .expect("put");
        }
    };
    let arms = [
        ("VAL", EpicsValue::Enum(1)),
        ("SDEL", EpicsValue::Double(1e5)),
    ];
    for (field, value) in arms.clone() {
        rearm(field, value).await;
    }
    for (field, value) in arms {
        let entries = crate::runtime::task::background_timer_scheduled_count();
        let before = LIVE.with(Cell::get);
        for _ in 0..REARMS {
            rearm(field, value.clone()).await;
        }
        let grown = LIVE.with(Cell::get) - before;
        assert!(
            grown < REARMS as isize,
            "{field}: {grown} B of heap grown over {REARMS} re-arms"
        );
        assert_eq!(
            crate::runtime::task::background_timer_scheduled_count(),
            entries,
            "{field}: the re-arms left superseded entries on the timer"
        );
    }
}
