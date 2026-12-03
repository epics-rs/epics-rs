//! An input `monitor()` posts from its `*pnew != *pprev` loop
//! (`calcRecord.c:415-423`, `selRecord.c:333-338`) reaches the monitor on
//! that input and no other, wherever the input sits in the run.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::event_queue::EventReader;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::types::{DbFieldType, EpicsValue};

/// No post this cycle.
const NONE: Vec<f64> = Vec::new();

async fn record(rtype: &str, body: &str, fields: &[&str]) -> (Arc<PvDatabase>, Vec<EventReader>) {
    let (db, _) = IocBuilder::new()
        .db_string(
            &format!(r#"record({rtype}, "R") {{ {body} }}"#),
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let readers = fields
        .iter()
        .map(|f| {
            db.get_record("R")
                .unwrap()
                .write()
                .add_subscriber(f, 1, DbFieldType::Double, EventMask::VALUE.bits())
                .unwrap()
        })
        .collect();
    (db, readers)
}

/// Puts each `(field, value)`, processes once, and returns the values each
/// reader was posted.
async fn cycle(
    db: &PvDatabase,
    readers: &mut [EventReader],
    puts: &[(&str, f64)],
) -> Vec<Vec<f64>> {
    for (field, v) in puts {
        db.get_record("R")
            .unwrap()
            .write()
            .record
            .put_field(field, EpicsValue::Double(*v))
            .unwrap();
    }
    db.process_record_with_links("R", &mut ProcStack::new())
        .await
        .unwrap();
    readers
        .iter_mut()
        .map(|r| {
            std::iter::from_fn(|| r.try_recv().ok())
                .map(|ev| ev.value().as_value().and_then(EpicsValue::to_f64).unwrap())
                .collect()
        })
        .collect()
}

/// A monitor on C, inside calc's A..U run, with one on A beside it.
#[epics_macros_rs::epics_test]
async fn a_calc_input_posts_only_to_its_own_monitor() {
    let (db, mut readers) = record("calc", r#"field(CALC, "A+C")"#, &["A", "C"]).await;
    assert_eq!(
        cycle(&db, &mut readers, &[]).await,
        [vec![0.0], vec![0.0]],
        "the cycle that clears UDF posts DBE_ALARM, and with it every input"
    );
    assert_eq!(
        cycle(&db, &mut readers, &[]).await,
        [NONE, NONE],
        "nothing moved"
    );
    assert_eq!(
        cycle(&db, &mut readers, &[("C", 2.0)]).await,
        [NONE, vec![2.0]],
        "C moved, A did not"
    );
    assert_eq!(
        cycle(&db, &mut readers, &[("A", 1.0)]).await,
        [vec![1.0], NONE],
        "A moved, C did not"
    );
    assert_eq!(
        cycle(&db, &mut readers, &[("A", 3.0), ("C", 4.0)]).await,
        [vec![3.0], vec![4.0]],
        "both moved"
    );
}

/// L ends sel's run. Its init NaN (`selRecord.c:104`) is `!=` itself, so C
/// posts it on every cycle.
#[epics_macros_rs::epics_test]
async fn a_nan_sel_input_posts_on_every_cycle() {
    let (db, mut readers) = record("sel", "", &["L"]).await;
    for pass in 0..2 {
        let posted = cycle(&db, &mut readers, &[]).await;
        assert_eq!(posted[0].len(), 1, "pass {pass}: {posted:?}");
        assert!(posted[0][0].is_nan(), "pass {pass}: {posted:?}");
    }
    assert_eq!(
        cycle(&db, &mut readers, &[("L", 5.0)]).await,
        [vec![5.0]],
        "a number posts once"
    );
    assert_eq!(
        cycle(&db, &mut readers, &[]).await,
        [NONE],
        "and then settles"
    );
}
