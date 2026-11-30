//! `aSubRecord.c:163` seeds `oval = val` below the INAM/SNAM early returns,
//! and `monitor()` posts VAL only on `val != oval` (`:414`). softIoc reads
//! OVAL 3 for `field(VAL,"3")` with no SNAM or with `LFLG=READ`, and 0 when
//! SNAM does not resolve.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::types::{DbFieldType, EpicsValue};

async fn ioc() -> Arc<PvDatabase> {
    IocBuilder::new()
        .register_subroutine("three", |_| Ok(3))
        .register_subroutine("four", |_| Ok(4))
        .db_string(
            r#"record(aSub, "OK") { field(SNAM, "three") field(VAL, "3") }
record(aSub, "FOUR") { field(SNAM, "four") field(VAL, "3") }
record(aSub, "NONE") { field(VAL, "3") }
record(aSub, "READ") { field(LFLG, "READ") field(SNAM, "noSuch") field(VAL, "3") }
record(aSub, "BAD") { field(SNAM, "noSuch") field(VAL, "3") }"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap()
        .0
}

fn oval(db: &PvDatabase, name: &str) -> Option<EpicsValue> {
    db.get_record(name).unwrap().read().record.get_field("OVAL")
}

#[epics_macros_rs::epics_test]
async fn oval_is_val_only_past_the_snam_lookup() {
    let db = ioc().await;
    for (name, want) in [("OK", 3), ("NONE", 3), ("READ", 3), ("BAD", 0)] {
        assert_eq!(oval(&db, name), Some(EpicsValue::Long(want)), "{name}.OVAL");
    }
}

/// The subroutine's 4 against the seeded OVAL 3 posts once and advances
/// OVAL; the next cycle's 4 posts nothing.
#[epics_macros_rs::epics_test]
async fn a_posted_val_advances_oval() {
    let db = ioc().await;
    let mut rx = db
        .get_record("FOUR")
        .unwrap()
        .write()
        .add_subscriber("VAL", 1, DbFieldType::Long, EventMask::VALUE.bits())
        .unwrap();
    for want in [1, 0] {
        db.process_record_with_links("FOUR", &mut ProcStack::new())
            .await
            .unwrap();
        assert_eq!(oval(&db, "FOUR"), Some(EpicsValue::Long(4)));
        assert_eq!(std::iter::from_fn(|| rx.try_recv().ok()).count(), want);
    }
}
