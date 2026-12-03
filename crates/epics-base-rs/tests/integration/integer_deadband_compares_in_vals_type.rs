//! longin/longout and int64in/int64out deadband with C's integer `DELTA`
//! (`longinRecord.c:370`, `int64inRecord.c:363`), not `recGblCheckDeadband`:
//! `mdel < 0 || DELTA(mlst, val) > (epicsUInt64) mdel`, with MLST/ALST
//! declared `DBF_LONG` / `DBF_INT64`.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::event_queue::EventReader;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::types::{DbFieldType, EpicsValue};

const TWO_53: i64 = 1 << 53;

async fn ioc(db_text: &str) -> Arc<PvDatabase> {
    IocBuilder::new()
        .db_string(db_text, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap()
        .0
}

/// A VALUE|LOG monitor on `name`'s VAL.
fn watch(db: &PvDatabase, name: &str) -> EventReader {
    db.get_record(name)
        .unwrap()
        .write()
        .add_subscriber(
            "VAL",
            1,
            DbFieldType::Int64,
            (EventMask::VALUE | EventMask::LOG).bits(),
        )
        .unwrap()
}

/// Puts `fields`, then VAL, processes the record (no INP or DOL, so VAL
/// stays), and returns whether VAL posted with DBE_VALUE and with DBE_LOG.
async fn crossed(
    db: &PvDatabase,
    reader: &mut EventReader,
    name: &str,
    fields: &[(&str, EpicsValue)],
    val: EpicsValue,
) -> (bool, bool) {
    {
        let rec = db.get_record(name).unwrap();
        let mut inst = rec.write();
        for (field, v) in fields {
            inst.record.put_field(field, v.clone()).unwrap();
        }
        inst.record.put_field("VAL", val).unwrap();
    }
    db.process_record_with_links(name, &mut ProcStack::new())
        .await
        .unwrap();
    let mask = std::iter::from_fn(|| reader.try_recv().ok())
        .fold(EventMask::NONE, |mask, ev| mask | ev.mask());
    (
        mask.contains(EventMask::VALUE),
        mask.contains(EventMask::LOG),
    )
}

#[epics_macros_rs::epics_test]
async fn int64_one_count_past_2_53_crosses_mdel_0() {
    for rtype in ["int64in", "int64out"] {
        let db = ioc(&format!(
            r#"record({rtype}, "R") {{ field(VAL, "{TWO_53}") }}"#
        ))
        .await;
        let rec = db.get_record("R").unwrap();
        let mut r = watch(&db, "R");
        assert_eq!(
            rec.read().record.get_field("MLST"),
            Some(EpicsValue::Int64(TWO_53)),
            "{rtype}: MLST is DBF_INT64 and seeded from VAL"
        );
        assert_eq!(
            crossed(&db, &mut r, "R", &[], EpicsValue::Int64(TWO_53 + 1)).await,
            (true, true),
            "{rtype}: 2^53 -> 2^53+1"
        );
        assert_eq!(
            rec.read().record.get_field("ALST"),
            Some(EpicsValue::Int64(TWO_53 + 1)),
            "{rtype}"
        );
    }
}

#[epics_macros_rs::epics_test]
async fn integer_delta_equal_to_mdel_does_not_cross_and_one_more_does() {
    for rtype in ["longin", "longout"] {
        let v = EpicsValue::Long;
        let db = ioc(&format!(r#"record({rtype}, "R") {{ field(VAL, "10") }}"#)).await;
        let del = [("MDEL", v(2)), ("ADEL", v(3))];
        let mut r = watch(&db, "R");
        assert_eq!(
            crossed(&db, &mut r, "R", &del, v(12)).await,
            (false, false),
            "{rtype} 10->12"
        );
        assert_eq!(
            crossed(&db, &mut r, "R", &[], v(13)).await,
            (true, false),
            "{rtype} 10->13"
        );
        assert_eq!(
            crossed(&db, &mut r, "R", &[], v(14)).await,
            (false, true),
            "{rtype} 10->14"
        );
        assert_eq!(
            db.get_record("R").unwrap().read().record.get_field("MLST"),
            Some(v(13)),
            "{rtype}: MLST is DBF_LONG"
        );
    }
    for rtype in ["int64in", "int64out"] {
        let db = ioc(&format!(r#"record({rtype}, "R") {{ field(VAL, "10") }}"#)).await;
        let v = EpicsValue::Int64;
        let del = [("MDEL", v(2)), ("ADEL", v(3))];
        let mut r = watch(&db, "R");
        assert_eq!(
            crossed(&db, &mut r, "R", &del, v(12)).await,
            (false, false),
            "{rtype} 10->12"
        );
        assert_eq!(
            crossed(&db, &mut r, "R", &[], v(13)).await,
            (true, false),
            "{rtype} 10->13"
        );
        assert_eq!(
            crossed(&db, &mut r, "R", &[], v(14)).await,
            (false, true),
            "{rtype} 10->14"
        );
    }
}

#[epics_macros_rs::epics_test]
async fn negative_mdel_posts_an_unchanged_value() {
    let db = ioc(r#"record(longin, "L") { field(VAL, "5") }
record(int64in, "I") { field(VAL, "5") }"#)
    .await;
    let (mut rl, mut ri) = (watch(&db, "L"), watch(&db, "I"));
    let l = [
        ("MDEL", EpicsValue::Long(-1)),
        ("ADEL", EpicsValue::Long(-1)),
    ];
    assert_eq!(
        crossed(&db, &mut rl, "L", &l, EpicsValue::Long(5)).await,
        (true, true)
    );
    let i = [
        ("MDEL", EpicsValue::Int64(-1)),
        ("ADEL", EpicsValue::Int64(-1)),
    ];
    assert_eq!(
        crossed(&db, &mut ri, "I", &i, EpicsValue::Int64(5)).await,
        (true, true)
    );
}

/// `DELTA(INT_MIN, INT_MAX)` is `0xFFFFFFFF` in `epicsUInt32`, above any
/// non-negative MDEL.
#[epics_macros_rs::epics_test]
async fn full_range_delta_does_not_wrap() {
    let db = ioc(&format!(
        r#"record(longin, "L") {{ field(VAL, "{}") }}
record(int64in, "I") {{ field(VAL, "{}") }}"#,
        i32::MIN,
        i64::MIN
    ))
    .await;
    let (mut rl, mut ri) = (watch(&db, "L"), watch(&db, "I"));
    let l = [
        ("MDEL", EpicsValue::Long(i32::MAX)),
        ("ADEL", EpicsValue::Long(i32::MAX)),
    ];
    assert_eq!(
        crossed(&db, &mut rl, "L", &l, EpicsValue::Long(i32::MAX)).await,
        (true, true)
    );
    let i = [
        ("MDEL", EpicsValue::Int64(i64::MAX)),
        ("ADEL", EpicsValue::Int64(i64::MAX)),
    ];
    assert_eq!(
        crossed(&db, &mut ri, "I", &i, EpicsValue::Int64(i64::MAX)).await,
        (true, true)
    );
}
