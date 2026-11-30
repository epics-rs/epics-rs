//! sCalcout's VAL deadband is the raw `delta = mlst - val; if (delta > mdel)` of
//! `sCalcoutRecord.c:822-838`, not `recGblCheckDeadband`: a NaN VAL makes the
//! comparison false, so C sets neither DBE_VALUE nor DBE_LOG, whatever MDEL is.
//!
//! A NaN calc result never lands in VAL (`:360-364` stores -1), so the NaN is
//! put to VAL during the ODLY delay; the pass that ends it reaches `monitor()`
//! without recomputing VAL (`:421-439`).

use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::event_queue::EventReader;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::record::Record;
use epics_base_rs::server::records::scalcout::ScalcoutRecord;
use epics_base_rs::types::{DbFieldType, EpicsValue};

async fn scalcout_db(mdel: f64) -> (PvDatabase, EventReader) {
    epics_base_rs::runtime::task::background_init();
    let db = PvDatabase::new();
    let mut r = ScalcoutRecord::default();
    r.put_field("CALC", EpicsValue::String("1".into())).unwrap();
    r.special("CALC", true, &Default::default()).unwrap();
    r.put_field("ODLY", EpicsValue::Double(100.0)).unwrap();
    r.put_field("MDEL", EpicsValue::Double(mdel)).unwrap();
    r.put_field("ADEL", EpicsValue::Double(mdel)).unwrap();
    db.add_record("SC", Box::new(r)).await.unwrap();
    let rx = db
        .get_record("SC")
        .unwrap()
        .write()
        .add_subscriber("VAL", 1, DbFieldType::Double, 0x07)
        .unwrap();
    (db, rx)
}

/// One delayed cycle; `nan` puts VAL = NaN while the ODLY delay holds PACT.
async fn cycle(db: &PvDatabase, nan: bool) {
    db.process_record_with_links("SC", &mut ProcStack::new())
        .await
        .unwrap();
    if nan {
        db.get_record("SC")
            .unwrap()
            .write()
            .record
            .put_field("VAL", EpicsValue::Double(f64::NAN))
            .unwrap();
    }
    db.process_record_continuation("SC", &mut ProcStack::new())
        .await
        .unwrap();
}

fn value_or_log_posts(rx: &mut EventReader) -> Vec<EventMask> {
    let mut out = Vec::new();
    while let Ok(ev) = rx.try_recv() {
        if ev.mask().intersects(EventMask::VALUE | EventMask::LOG) {
            out.push(ev.mask());
        }
    }
    out
}

#[epics_macros_rs::epics_test]
async fn finite_to_nan_sets_no_value_or_log_bit() {
    let (db, mut rx) = scalcout_db(0.0).await;
    cycle(&db, false).await;
    assert!(!value_or_log_posts(&mut rx).is_empty(), "VAL 0 -> 1 posts");
    cycle(&db, true).await;
    let got = value_or_log_posts(&mut rx);
    assert!(
        got.is_empty(),
        "C `NaN > mdel` is false; got VAL posts {got:?}"
    );
}

#[epics_macros_rs::epics_test]
async fn negative_mdel_does_not_post_a_nan_val() {
    let (db, mut rx) = scalcout_db(-1.0).await;
    cycle(&db, true).await;
    while rx.try_recv().is_ok() {}
    cycle(&db, true).await;
    let got = value_or_log_posts(&mut rx);
    assert!(
        got.is_empty(),
        "C `NaN > -1` is false; got VAL posts {got:?}"
    );
}
