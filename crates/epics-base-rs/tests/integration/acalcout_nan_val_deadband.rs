//! acalcout's VAL deadband is the raw `delta = mlst - val; if (delta > mdel)` of
//! `aCalcoutRecord.c:951-967`, not `recGblCheckDeadband`: a NaN VAL makes the
//! comparison false, so C sets neither DBE_VALUE nor DBE_LOG, whatever MDEL is.

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::event_queue::EventReader;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::record::Record;
use epics_base_rs::server::records::acalcout::AcalcoutRecord;
use epics_base_rs::types::{DbFieldType, EpicsValue};

async fn acalcout_db(mdel: f64) -> (PvDatabase, EventReader) {
    epics_base_rs::runtime::task::background_init();
    let db = PvDatabase::new();
    let mut r = AcalcoutRecord::default();
    r.put_field("CALC", EpicsValue::String("A".into())).unwrap();
    r.put_field("MDEL", EpicsValue::Double(mdel)).unwrap();
    r.put_field("ADEL", EpicsValue::Double(mdel)).unwrap();
    db.add_record("AC", Box::new(r)).await.unwrap();
    let rx = db
        .get_record("AC")
        .unwrap()
        .write()
        .add_subscriber("VAL", 1, DbFieldType::Double, 0x07)
        .unwrap();
    (db, rx)
}

async fn cycle(db: &PvDatabase, a: f64) {
    db.get_record("AC")
        .unwrap()
        .write()
        .record
        .put_field("A", EpicsValue::Double(a))
        .unwrap();
    let mut visited = epics_base_rs::server::database::ProcStack::new();
    db.process_record_with_links("AC", &mut visited)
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
    let (db, mut rx) = acalcout_db(0.0).await;
    cycle(&db, 1.0).await;
    while rx.try_recv().is_ok() {}
    cycle(&db, f64::NAN).await;
    let got = value_or_log_posts(&mut rx);
    assert!(
        got.is_empty(),
        "C `NaN > mdel` is false; got VAL posts {got:?}"
    );
}

#[epics_macros_rs::epics_test]
async fn negative_mdel_does_not_post_a_nan_val() {
    let (db, mut rx) = acalcout_db(-1.0).await;
    cycle(&db, f64::NAN).await;
    while rx.try_recv().is_ok() {}
    cycle(&db, f64::NAN).await;
    let got = value_or_log_posts(&mut rx);
    assert!(
        got.is_empty(),
        "C `NaN > -1` is false; got VAL posts {got:?}"
    );
}
