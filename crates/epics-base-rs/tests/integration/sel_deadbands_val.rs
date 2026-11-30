//! `selRecord.c:316,319` runs `recGblCheckDeadband` on VAL against MDEL and
//! ADEL; the port served neither field, so `field(MDEL,"5")` loaded and every
//! change posted.

use std::collections::HashMap;

use epics_base_rs::server::database::ProcStack;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::types::{DbFieldType, EpicsValue};

#[epics_macros_rs::epics_test]
async fn sel_val_posts_only_past_mdel_and_adel() {
    let (db, _) = IocBuilder::new()
        .db_string(
            r#"record(sel, "S") { field(MDEL, "5") field(ADEL, "2") }"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let rec = db.get_record("S").unwrap();
    let mut reader = {
        let mut inst = rec.write();
        assert_eq!(inst.record.get_field("MDEL"), Some(EpicsValue::Double(5.0)));
        assert_eq!(inst.record.get_field("ADEL"), Some(EpicsValue::Double(2.0)));
        inst.add_subscriber(
            "VAL",
            1,
            DbFieldType::Double,
            (EventMask::VALUE | EventMask::LOG).bits(),
        )
        .unwrap()
    };
    // SELM "Specified" with SELN 0 selects A.
    for (a, want) in [
        (2.0, (false, false)),
        (3.0, (false, true)),
        (5.5, (true, true)),
    ] {
        rec.write()
            .record
            .put_field("A", EpicsValue::Double(a))
            .unwrap();
        db.process_record_with_links("S", &mut ProcStack::new())
            .await
            .unwrap();
        let mask = std::iter::from_fn(|| reader.try_recv().ok())
            .fold(EventMask::NONE, |mask, ev| mask | ev.mask());
        assert_eq!(
            (
                mask.contains(EventMask::VALUE),
                mask.contains(EventMask::LOG)
            ),
            want,
            "A {a}"
        );
    }
}
