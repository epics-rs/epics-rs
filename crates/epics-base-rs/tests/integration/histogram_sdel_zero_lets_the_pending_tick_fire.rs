//! C `wdogInit` (`histogramRecord.c:126-147`), run by the SDEL
//! `special(SPC_RESET)` (`:266-268`), does nothing when `sdel <= 0`: it
//! neither cancels nor restarts. A tick already pending therefore still
//! fires once, posts VAL and zeroes MCNT (`wdogCallback`, `:111-117`), and
//! only then stops re-arming (`:119-122`).

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::records::histogram::HistogramRecord;
use epics_base_rs::types::{DbFieldType, EpicsValue};

#[epics_macros_rs::epics_test]
async fn histogram_sdel_zero_lets_the_pending_tick_fire() {
    let db = PvDatabase::new();
    let mut hist = HistogramRecord::new(2, 0.0, 10.0);
    // Only the watchdog may post: MDEL holds back the process-time post.
    hist.mdel = 1000;
    db.add_record("HI_SDEL0", Box::new(hist)).await.unwrap();
    let rec = db.get_record("HI_SDEL0").unwrap();
    let mut val_rx = rec
        .write()
        .add_subscriber("VAL", 1, DbFieldType::Long, EventMask::VALUE.bits())
        .expect("VAL subscription accepted");

    db.put_record_field_from_ca("HI_SDEL0", "SGNL", EpicsValue::Double(1.0))
        .await
        .unwrap();
    while val_rx.try_recv().is_ok() {}

    db.put_record_field_from_ca("HI_SDEL0", "SDEL", EpicsValue::Double(0.2))
        .await
        .unwrap();
    db.put_record_field_from_ca("HI_SDEL0", "SDEL", EpicsValue::Double(0.0))
        .await
        .unwrap();

    epics_base_rs::runtime::task::timeout(std::time::Duration::from_secs(5), val_rx.recv())
        .await
        .expect("the tick pending at the SDEL=0 put still fires once")
        .expect("subscription alive");
    assert_eq!(
        rec.read().record.get_field("MCNT"),
        Some(EpicsValue::Short(0)),
        "wdogCallback zeroes MCNT"
    );
}
