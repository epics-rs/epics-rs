//! R18-96: stringin/stringout gate the VAL monitor on C's `strncmp(oval, val)`
//! plus MPST/APST, not on the analog MDEL/ADEL deadband.
//!
//! C `stringinRecord.c::monitor` (:176-188), `stringoutRecord.c::monitor`
//! (:211-227) — identical bodies:
//!
//! ```c
//! int monitor_mask = recGblResetAlarms(prec);
//! if (strncmp(prec->oval, prec->val, sizeof(prec->val))) {
//!     monitor_mask |= DBE_VALUE | DBE_LOG;
//!     strncpy(prec->oval, prec->val, sizeof(prec->oval));
//! }
//! if (prec->mpst == stringinPOST_Always) monitor_mask |= DBE_VALUE;
//! if (prec->apst == stringinPOST_Always) monitor_mask |= DBE_LOG;
//! if (monitor_mask) db_post_events(prec, prec->val, monitor_mask);
//! ```
//!
//! The port copied VAL→OVAL unconditionally in `process()` and left
//! `uses_monitor_deadband()` at its default `true`, so the string fell into the
//! analog deadband owner — whose `to_f64()` is `None` for a string, and whose
//! `None` arm posts EVERYTHING. MPST/APST were dead fields.
//!
//! Oracle — softIoc 7.0.10.1-DEV, three stringins at `SCAN="1 second"`, VAL
//! never written, `camonitor T:SI T:SIA T:SIN` for 6 s:
//!
//! ```text
//! T:SI   2026-07-13 21:48:12.525536 hello     <- connect update only
//! T:SIA  2026-07-13 21:48:12.525543 hello
//! T:SIN  2026-07-13 21:48:12.525545 12        <- connect update only
//! T:SIA  2026-07-13 21:48:13.525530 hello     <- MPST="Always": one per cycle
//! T:SIA  2026-07-13 21:48:14.525531 hello
//! T:SIA  2026-07-13 21:48:15.525521 hello
//! T:SIA  2026-07-13 21:48:16.525526 hello
//! T:SIA  2026-07-13 21:48:17.525522 hello
//! ```
//!
//! `T:SI` (MPST/APST = On Change) posts NOTHING across six process cycles;
//! `T:SIN`, whose VAL is the numeric-looking `"12"`, likewise posts nothing —
//! C compares strings, never a `to_f64()` deadband. The port emitted one VAL
//! event per subscriber per cycle for all three.

use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::event_queue::EventReader;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::record::Record;
use epics_base_rs::server::records::stringin::StringinRecord;
use epics_base_rs::server::records::stringout::StringoutRecord;
use epics_base_rs::types::{DbFieldType, EpicsValue};

/// MPST/APST = Always (`menu(stringinPOST)` value 1).
const ALWAYS: i16 = 1;

// ---------------------------------------------------------------------------
// The gate itself, per cycle.
// ---------------------------------------------------------------------------

/// What a `DBE_VALUE` and a `DBE_LOG` subscriber of `S.VAL` each receive from
/// one cycle per step: a put of the step's string, which processes the
/// record, or with `None` a scan pass.
async fn val_events(rec: Box<dyn Record>, steps: &[Option<&str>]) -> Vec<(usize, usize)> {
    let db = PvDatabase::new();
    db.add_record("S", rec).await.unwrap();
    let (mut value, mut log) = {
        let inst = db.get_record("S").unwrap();
        let mut inst = inst.write();
        let mut sub = |sid, mask: EventMask| {
            inst.add_subscriber("VAL", sid, DbFieldType::String, mask.bits())
                .unwrap()
        };
        (sub(1, EventMask::VALUE), sub(2, EventMask::LOG))
    };
    let mut cycles = Vec::new();
    for step in steps {
        match step {
            Some(val) => {
                db.put_record_field_from_ca("S", "VAL", EpicsValue::String((*val).into()))
                    .await
                    .unwrap();
            }
            None => db
                .process_record_with_links("S", &mut ProcStack::new())
                .await
                .unwrap(),
        }
        let drain = |rx: &mut EventReader| std::iter::from_fn(|| rx.try_recv().ok()).count();
        cycles.push((drain(&mut value), drain(&mut log)));
    }
    cycles
}

#[epics_macros_rs::epics_test]
async fn stringin_monitor_gate_only_on_change() {
    let rec = StringinRecord::new("hello");
    assert_eq!(
        val_events(Box::new(rec), &[None, Some("world"), None]).await,
        [(0, 0), (1, 1), (0, 0)],
        "init seeds OVAL; hello -> world is the one strncmp change"
    );
}

/// The secondary defect: a numeric-LOOKING string went through the analog
/// deadband, where `"12"` and `"12.0"` compare equal. C's `strncmp` sees a
/// change; `to_f64()` does not.
#[epics_macros_rs::epics_test]
async fn stringin_numeric_looking_value_is_compared_as_a_string() {
    let rec = StringinRecord::new("12");
    assert_eq!(
        val_events(Box::new(rec), &[None, Some("12.0")]).await,
        [(0, 0), (1, 1)],
        "\"12\" -> \"12.0\" is a strncmp change, whatever the MDEL deadband would say"
    );
}

#[epics_macros_rs::epics_test]
async fn stringin_mpst_apst_always_override_the_change_gate() {
    for (field, want) in [("MPST", (1, 0)), ("APST", (0, 1))] {
        let mut rec = StringinRecord::new("hello");
        rec.put_field(field, EpicsValue::Short(ALWAYS)).unwrap();
        assert_eq!(
            val_events(Box::new(rec), &[None, None]).await,
            [want, want],
            "{field}=Always adds its class on an unchanged cycle"
        );
    }
}

#[epics_macros_rs::epics_test]
async fn stringout_monitor_gate_only_on_change() {
    let rec = StringoutRecord::new("hello");
    assert_eq!(
        val_events(Box::new(rec), &[None, Some("world"), None]).await,
        [(0, 0), (1, 1), (0, 0)]
    );
    let mut rec = StringoutRecord::new("hello");
    rec.put_field("MPST", EpicsValue::Short(ALWAYS)).unwrap();
    assert_eq!(val_events(Box::new(rec), &[None]).await, [(1, 0)]);
}

// ---------------------------------------------------------------------------
// End to end: what a `camonitor` subscriber actually receives.
// ---------------------------------------------------------------------------

/// Number of VAL events a `camonitor`-like subscriber RECEIVES across six
/// scan cycles.
///
/// The reader is drained after every cycle because that is what the oracle
/// transcript above is: a live `camonitor` whose event task delivers each post
/// before the next scan. It matters for a string field — `dbChannelFieldSize`
/// 40 exceeds `sizeof(union native_value)` 8, so C queues a stringin monitor
/// BY REFERENCE and an undrained one holds a single entry however many posts
/// arrive (`dbEvent.c:493-500`, `:794-800`). Counting an undrained queue would
/// measure the queue's early-drop, not the record's posting, which is what
/// these two cases are about.
async fn cycles_posted(mpst: i16, name: &str) -> usize {
    let db = PvDatabase::new();
    let mut rec = StringinRecord::new("hello");
    rec.put_field("MPST", EpicsValue::Short(mpst)).unwrap();
    db.add_record(name, Box::new(rec)).await.unwrap();

    let mut rx = {
        let inst = db.get_record(name).unwrap();
        let mut inst = inst.write();
        inst.add_subscriber("VAL", 1, DbFieldType::String, EventMask::VALUE.bits())
            .unwrap()
    };

    // Six scan cycles with VAL never written — the oracle's 6 s window.
    let mut events = 0;
    for _ in 0..6 {
        let mut visited = ProcStack::new();
        db.process_record_with_links(name, &mut visited)
            .await
            .unwrap();
        while rx.try_recv().is_ok() {
            events += 1;
        }
    }
    events
}

/// The whole finding, as the client sees it: six process cycles on an
/// unchanging stringin deliver ZERO VAL monitor events.
#[epics_macros_rs::epics_test]
async fn unchanging_stringin_posts_no_val_events_across_scan_cycles() {
    // `stringinRecord.c:66` seeds OVAL from VAL at init, so no cycle is a
    // change — the oracle's `T:SI` posts nothing.
    let events = cycles_posted(0, "SI:ONCHANGE").await;
    assert_eq!(
        events, 0,
        "MPST=On Change: silence across six unchanging cycles (the port posted six)"
    );
}

/// And MPST=Always is not a dead field: it posts every cycle, as `T:SIA` does.
#[epics_macros_rs::epics_test]
async fn mpst_always_stringin_posts_every_cycle() {
    let events = cycles_posted(ALWAYS, "SI:ALWAYS").await;
    assert_eq!(
        events, 6,
        "MPST=Always: one VAL event per process cycle, unchanged value or not"
    );
}
