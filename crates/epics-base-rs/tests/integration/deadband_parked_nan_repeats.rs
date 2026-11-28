//! A record parked at NaN must post its VALUE/LOG monitor once, not once per
//! process cycle.
//!
//! C `calcRecord.c:404` deadbands VAL through `recGblCheckDeadband(&prec->mlst,
//! ...)`, and `calcRecord.c` never seeds MLST, so a `CALC("0/0")` record
//! crosses 0 -> NaN on its first cycle and posts. From the second cycle on, C
//! compares a NaN MLST against a NaN VAL, finds `delta == 0`, adds no bit and
//! leaves MLST alone (recGbl.c:345-370). A `.1 second` record therefore sends
//! one update, not ten a second into every connected archiver.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::event_queue::EventReader;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::types::{DbFieldType, EpicsValue};

const NAME: &str = "R5:NAN";

/// The record and a VALUE|LOG monitor on its VAL.
async fn parked_at_nan() -> (Arc<PvDatabase>, EventReader) {
    let (db, _) = IocBuilder::new()
        .db_string(
            r#"record(calc, "R5:NAN") { field(CALC, "0/0") }"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let reader = db
        .get_record(NAME)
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

/// Whether VAL was posted with DBE_VALUE and with DBE_LOG since the last call.
fn posted(reader: &mut EventReader) -> (bool, bool) {
    let mask = std::iter::from_fn(|| reader.try_recv().ok())
        .fold(EventMask::NONE, |mask, ev| mask | ev.mask());
    (
        mask.contains(EventMask::VALUE),
        mask.contains(EventMask::LOG),
    )
}

async fn cycle(db: &PvDatabase, reader: &mut EventReader) -> (bool, bool) {
    db.process_record_with_links(NAME, &mut ProcStack::new())
        .await
        .unwrap();
    posted(reader)
}

#[epics_macros_rs::epics_test]
async fn a_calc_parked_at_nan_posts_on_the_first_cycle_only() {
    let (db, mut reader) = parked_at_nan().await;

    assert_eq!(
        cycle(&db, &mut reader).await,
        (true, true),
        "0 -> NaN crosses the finite/NaN boundary, so C's delta is +inf"
    );
    for cycle_no in 2..=5 {
        assert_eq!(
            cycle(&db, &mut reader).await,
            (false, false),
            "cycle {cycle_no}: NaN has already been posted and the value has not moved"
        );
    }
}

/// The half of C's rule that makes the first half hold: MLST is written only
/// when the comparison fires (`if (delta > deadband) { ...; *poldval = newval; }`).
/// A NaN that reached MLST must stay there, or every later cycle re-crosses the
/// same boundary.
#[epics_macros_rs::epics_test]
async fn the_posted_nan_is_retained_in_mlst_and_alst() {
    let (db, mut reader) = parked_at_nan().await;
    let _ = cycle(&db, &mut reader).await;

    let rec = db.get_record(NAME).unwrap();
    let inst = rec.read();
    for field in ["MLST", "ALST"] {
        match inst.record.get_field(field) {
            Some(EpicsValue::Double(v)) => {
                assert!(v.is_nan(), "{field} holds {v}, so the NaN was not recorded")
            }
            other => panic!("{field} is not a double: {other:?}"),
        }
    }
}

/// A finite value still leaves NaN behind once, and only once: the record
/// recovering from NaN posts, and the cycle after that does not.
#[epics_macros_rs::epics_test]
async fn recovery_from_nan_posts_once_too() {
    let (db, mut reader) = parked_at_nan().await;
    let _ = cycle(&db, &mut reader).await;
    let _ = cycle(&db, &mut reader).await;

    db.put_record_field_from_ca(NAME, "CALC", EpicsValue::String("4".into()))
        .await
        .unwrap();
    assert_eq!(
        posted(&mut reader),
        (true, true),
        "NaN -> finite crosses the boundary the other way"
    );
    assert_eq!(
        cycle(&db, &mut reader).await,
        (false, false),
        "4.0 -> 4.0 with MDEL 0 is not a change"
    );
}
