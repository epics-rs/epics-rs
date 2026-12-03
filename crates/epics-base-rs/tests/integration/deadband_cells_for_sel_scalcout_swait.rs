//! `sel`, `scalcout` and `swait` must carry the MLST/ALST cells their C
//! records have.
//!
//! All three deadband VAL in C — `selRecord.c:316,319`,
//! `sCalcoutRecord.c:822-828,831-837`, `swaitRecord.c:624-630,633-639` —
//! against `prec->mlst` and `prec->alst`, which their `init_record` leaves at
//! 0. One span per cell: `sel` reaches both through `recGblCheckDeadband`, so
//! a statement each is the whole of it, while its two siblings open-code the
//! same logic twice and the MLST and ALST groups are separate. The port declared
//! both fields in the DBD but served neither, so nothing remembered the last
//! posted value: every cycle was the first one, and a record sitting at its
//! initial 0.0 posted a change that C does not make.
//!
//! `ai` is here as the control — it has always carried the cells, so it pins
//! that these cases measure the new cells rather than a framework-wide change.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::event_queue::EventReader;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::records::{scalcout::ScalcoutRecord, swait::SwaitRecord};
use epics_base_rs::types::{DbFieldType, EpicsValue};

const CASES: [&str; 4] = ["sel", "scalcout", "swait", "ai"];

/// The field a cycle copies into VAL: `sel`'s selected input and the
/// calculation's `A`; `ai` has no input link, so `read_ai` returns 2 and VAL
/// stays what was put.
fn source(rtype: &str) -> &'static str {
    match rtype {
        "ai" => "VAL",
        _ => "A",
    }
}

/// One record of `rtype` and a VALUE|LOG monitor on its VAL.
async fn instance(rtype: &str) -> (Arc<PvDatabase>, EventReader) {
    let calc = match rtype {
        "scalcout" | "swait" => r#"field(CALC, "A")"#,
        _ => "",
    };
    let (db, _) = IocBuilder::new()
        .register_record_type("scalcout", || Box::new(ScalcoutRecord::default()))
        .register_record_type("swait", || Box::new(SwaitRecord::default()))
        .db_string(
            &format!(r#"record({rtype}, "D") {{ {calc} }}"#),
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let reader = db
        .get_record("D")
        .unwrap()
        .write()
        .add_subscriber(
            "VAL",
            1,
            DbFieldType::Double,
            (EventMask::VALUE | EventMask::LOG).bits(),
        )
        .unwrap();
    (db, reader)
}

fn put(db: &PvDatabase, field: &str, v: f64) {
    db.get_record("D")
        .unwrap()
        .write()
        .record
        .put_field(field, EpicsValue::Double(v))
        .unwrap();
}

/// Processes the record with `v` at its source and returns whether VAL was
/// posted with DBE_VALUE and with DBE_LOG.
async fn cycle(db: &PvDatabase, reader: &mut EventReader, rtype: &str, v: f64) -> (bool, bool) {
    put(db, source(rtype), v);
    db.process_record_with_links("D", &mut ProcStack::new())
        .await
        .unwrap();
    let mask = std::iter::from_fn(|| reader.try_recv().ok())
        .fold(EventMask::NONE, |mask, ev| mask | ev.mask());
    (
        mask.contains(EventMask::VALUE),
        mask.contains(EventMask::LOG),
    )
}

fn cells(db: &PvDatabase) -> [Option<EpicsValue>; 2] {
    let rec = db.get_record("D").unwrap();
    let inst = rec.read();
    ["MLST", "ALST"].map(|f| inst.record.get_field(f))
}

#[epics_macros_rs::epics_test]
async fn the_cells_the_dbd_declares_are_served_as_doubles() {
    for rtype in CASES {
        let (db, _reader) = instance(rtype).await;
        assert_eq!(
            cells(&db),
            [const { Some(EpicsValue::Double(0.0)) }; 2],
            "{rtype}: C leaves both at the calloc'd 0 until the first post"
        );
    }
}

/// The boundary the missing cell hid: a record still holding the 0.0 it
/// started at has not moved, and C's `delta > deadband` is `0 > 0` — false.
#[epics_macros_rs::epics_test]
async fn an_unmoved_initial_zero_does_not_post() {
    for rtype in CASES {
        let (db, mut reader) = instance(rtype).await;
        assert_eq!(
            cycle(&db, &mut reader, rtype, 0.0).await,
            (false, false),
            "{rtype}: VAL=0 against MLST=0 with MDEL=0 is not a change"
        );
    }
}

/// The other side of the same boundary — a nonzero first value does cross it,
/// so the fix must not turn the first post off wholesale.
#[epics_macros_rs::epics_test]
async fn a_nonzero_first_value_posts_once_and_then_settles() {
    for rtype in CASES {
        let (db, mut reader) = instance(rtype).await;
        assert_eq!(
            cycle(&db, &mut reader, rtype, 3.0).await,
            (true, true),
            "{rtype}: |0 - 3| crosses a zero deadband"
        );
        assert_eq!(
            cycle(&db, &mut reader, rtype, 3.0).await,
            (false, false),
            "{rtype}: the same 3.0 on the next cycle has not moved"
        );
    }
}

/// The post is what writes the cell — C only assigns `*poldval = newval`
/// inside the `delta > deadband` branch, so a cycle that does not post must
/// leave the cell where it was.
#[epics_macros_rs::epics_test]
async fn only_a_posting_cycle_writes_the_cell() {
    for rtype in CASES {
        let (db, mut reader) = instance(rtype).await;
        let _ = cycle(&db, &mut reader, rtype, 3.0).await;
        let posted = [const { Some(EpicsValue::Double(3.0)) }; 2];
        assert_eq!(cells(&db), posted, "{rtype} after a posting cycle");

        put(&db, "MDEL", 1.0);
        put(&db, "ADEL", 1.0);
        assert_eq!(
            cycle(&db, &mut reader, rtype, 3.5).await,
            (false, false),
            "{rtype}: 0.5 is inside a deadband of 1"
        );
        assert_eq!(cells(&db), posted, "{rtype} after a non-posting cycle");
    }
}
