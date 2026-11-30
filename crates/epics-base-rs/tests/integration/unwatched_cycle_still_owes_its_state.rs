//! A cycle nobody watches still owes the record's own post state: C's
//! `monitor()` runs whether or not anyone is subscribed, and clears
//! `pcalc->newm` every cycle.

use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::event_queue::EventReader;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::record::Record;
use epics_base_rs::server::records::acalcout::AcalcoutRecord;
use epics_base_rs::server::records::waveform::WaveformRecord;
use epics_base_rs::types::{DbFieldType, EpicsValue};

async fn process(db: &PvDatabase, rec: &str) {
    let mut visited = ProcStack::new();
    db.process_record_with_links(rec, &mut visited)
        .await
        .unwrap();
}

fn subscribe(db: &PvDatabase, rec: &str, field: &str, sid: u32) -> EventReader {
    db.get_record(rec)
        .unwrap()
        .write()
        .add_subscriber(
            field,
            sid,
            DbFieldType::Double,
            (EventMask::VALUE | EventMask::LOG).bits(),
        )
        .unwrap()
}

fn drain(rx: &mut EventReader) -> usize {
    let mut n = 0;
    while rx.try_recv().is_ok() {
        n += 1;
    }
    n
}

/// CYCLE_POSTED: the unwatched cycle whose link changed AA sets NEWM, and
/// `monitor()` clears it then (aCalcoutRecord.c:1036). Left set, the next
/// cycle — same link value, now watched — would post AA from the stale bit.
#[epics_macros_rs::epics_test]
async fn an_unwatched_cycle_clears_newm() {
    let db = PvDatabase::new();
    let mut w = WaveformRecord::new(4, DbFieldType::Double);
    w.put_field(
        "VAL",
        EpicsValue::DoubleArray(vec![1.0, 2.0, 3.0, 4.0].into()),
    )
    .unwrap();
    db.add_record("W", Box::new(w)).await.unwrap();
    let mut a = AcalcoutRecord::new();
    a.put_field("NELM", EpicsValue::ULong(4)).unwrap();
    a.put_field("CALC", EpicsValue::String("SUM(AA)".into()))
        .unwrap();
    a.special("CALC", true, &Default::default()).unwrap();
    a.put_field("INAA", EpicsValue::String("W".into())).unwrap();
    db.add_record("A", Box::new(a)).await.unwrap();

    process(&db, "A").await;
    let mut rx = subscribe(&db, "A", "AA", 1);
    process(&db, "A").await;
    assert_eq!(
        drain(&mut rx),
        0,
        "the link delivered what AA already held; NEWM must have been cleared \
         by the unwatched cycle that set it"
    );
}
