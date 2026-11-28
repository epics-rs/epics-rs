//! `calcRecord.c::init_record` never writes MLST, ALST or LALM, so they stay
//! 0 through iocInit and the first `monitor()` posts a VAL loaded as 5.

use std::collections::HashMap;

use epics_base_rs::server::database::ProcStack;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::types::{DbFieldType, EpicsValue};

#[epics_macros_rs::epics_test]
async fn the_first_monitor_posts_the_loaded_val() {
    let (db, _) = IocBuilder::new()
        .db_string(
            "record(calc, \"C\") {\n  field(CALC, \"5\")\n  field(VAL, \"5\")\n}\n",
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let rec = db.get_record("C").unwrap();
    let (trackers, mut reader) = {
        let mut inst = rec.write();
        (
            ["MLST", "ALST", "LALM"].map(|f| inst.record.get_field(f)),
            inst.add_subscriber(
                "VAL",
                1,
                DbFieldType::Double,
                (EventMask::VALUE | EventMask::LOG).bits(),
            )
            .unwrap(),
        )
    };
    assert_eq!(trackers, [const { Some(EpicsValue::Double(0.0)) }; 3]);
    db.process_record_with_links("C", &mut ProcStack::new())
        .await
        .unwrap();
    let mask = std::iter::from_fn(|| reader.try_recv().ok())
        .fold(EventMask::NONE, |mask, ev| mask | ev.mask());
    assert!(
        mask.contains(EventMask::VALUE | EventMask::LOG),
        "value and archive post: {mask:?}"
    );
}
