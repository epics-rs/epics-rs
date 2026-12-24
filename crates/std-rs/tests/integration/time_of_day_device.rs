//! End-to-end wiring for the std-module `devTimeOfDay.c` device support
//! ("Sec Past Epoch" ai, "Time of Day" stringin).
//!
//! These DTYPs were fully implemented in
//! `std_rs::device_support::time_of_day` but never registered, while
//! base-rs's `is_soft_dtyp` mis-classified "Sec Past Epoch" as a soft
//! channel — so the device never ran and VAL was silently wrong. With
//! "Sec Past Epoch" removed from `is_soft_dtyp` and `std_device_supports()`
//! registered, a processed record must have its VAL written by the device.

// RTEMS-EXEC-MODEL-ALLOW(4): checked, not waived — all 4 ran and passed
// on the exec backend (measured on this tree:
// `EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run -p std-rs
// --all-features`, 239/239). std-rs became a census subject when its
// `build.rs` began deriving `tokio_backend`; nothing here builds a CA
// server, and the reactor these obtain comes from `#[tokio::test]`
// itself, which the backend does not remove.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::{EpicsValue, WallTime};

async fn read_val(db: &PvDatabase, name: &str) -> EpicsValue {
    let rec = db.get_record(name).expect("record exists");
    let inst = rec.read();
    inst.record.get_field("VAL").expect("VAL field present")
}

/// Build an IOC that registers the std device support via the
/// `std_device_supports()` entry point, then process the two `devTimeOfDay`
/// records and confirm the device wrote VAL.
#[tokio::test]
async fn std_time_of_day_devices_write_val_when_registered() {
    let db_content = r#"
record(ai, "TOD_SEC") {
    field(DTYP, "Sec Past Epoch")
    field(TSE, "0")
}
record(stringin, "TOD_STR") {
    field(DTYP, "Time of Day")
    field(TSE, "0")
}
"#;

    // Register the std-module device support through the new entry point —
    // the boxed factory satisfies `register_device_support`'s `Fn` bound.
    let mut builder = IocBuilder::new();
    for (record_type, devsup, factory) in std_rs::std_device_supports() {
        builder = builder.register_device_support(record_type, devsup, factory);
    }
    let (db, _) = builder
        .db_string(db_content, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();

    let mut visited = epics_base_rs::server::database::ProcStack::new();
    db.process_record_with_links("TOD_SEC", &mut visited)
        .await
        .unwrap();
    let mut visited = epics_base_rs::server::database::ProcStack::new();
    db.process_record_with_links("TOD_STR", &mut visited)
        .await
        .unwrap();

    // "Sec Past Epoch" (PHAS=0): VAL = current secPastEpoch, well over 1e9
    // in 2026. Pre-fix the soft-channel short-circuit left VAL at 0.0.
    match read_val(&db, "TOD_SEC").await {
        EpicsValue::Double(v) => assert!(
            v > 1.0e9,
            "Sec Past Epoch VAL must be the current secPastEpoch (>1e9), got {v}"
        ),
        other => panic!("expected Double VAL, got {other:?}"),
    }

    // "Time of Day" (PHAS=0): VAL = "%b %d, %Y %H:%M:%S", e.g.
    // "Jun 25, 2026 14:30:00" — must carry the current year.
    match read_val(&db, "TOD_STR").await {
        EpicsValue::String(s) => {
            let s = s.as_str_lossy();
            assert!(
                s.contains(", 20"),
                "Time of Day VAL must be a formatted date with a 20xx year, got {s:?}"
            );
        }
        other => panic!("expected String VAL, got {other:?}"),
    }
}

/// 2001-09-09 01:46:40 UTC: 2001 in every time zone.
const SRC_TIME: u64 = 1_000_000_000;
const EPICS_EPOCH: u64 = 631_152_000;

async fn stamped_source(db_text: &str) -> Arc<PvDatabase> {
    let mut builder = IocBuilder::new();
    for (record_type, devsup, factory) in std_rs::std_device_supports() {
        builder = builder.register_device_support(record_type, devsup, factory);
    }
    let (db, _) = builder
        .db_string(db_text, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.get_record("SRC").unwrap().write().common.time =
        WallTime::UNIX_EPOCH + Duration::from_secs(SRC_TIME);
    db
}

async fn processed(db: &PvDatabase, name: &str) -> EpicsValue {
    db.process_record_with_links(name, &mut ProcStack::new())
        .await
        .unwrap();
    read_val(db, name).await
}

/// `recGblGetTimeStamp` in the read (devTimeOfDay.c:121, :145) takes TSEL
/// before TSE.
#[tokio::test]
async fn a_time_tsel_gives_the_read_its_source_s_time() {
    let db = stamped_source(
        r#"
record(ai, "SRC") {}
record(ai, "SEC") { field(DTYP, "Sec Past Epoch") field(TSEL, "SRC.TIME") }
record(stringin, "STR") { field(DTYP, "Time of Day") field(TSEL, "SRC.TIME") }
"#,
    )
    .await;
    assert_eq!(
        processed(&db, "SEC").await.to_f64(),
        Some((SRC_TIME - EPICS_EPOCH) as f64)
    );
    let str = processed(&db, "STR").await.text_g();
    assert!(str.contains(", 2001 "), "{str}");
}

/// Any other TSEL loads TSE first: -2 formats the record's own time, never
/// stamped, over the TSE 0 the record declares.
#[tokio::test]
async fn a_tsel_that_loads_tse_gives_the_read_that_tse() {
    let db = stamped_source(
        r#"
record(longin, "SRC") { field(VAL, "-2") }
record(ai, "SEC") { field(DTYP, "Sec Past Epoch") field(TSEL, "SRC") }
record(stringin, "STR") { field(DTYP, "Time of Day") field(TSEL, "SRC") }
"#,
    )
    .await;
    assert_eq!(processed(&db, "SEC").await.to_f64(), Some(0.0));
    assert_eq!(processed(&db, "STR").await.text_g(), "<undefined>");
}

/// With no TSEL the read goes by TSE alone: -1 is the best time, -2 the
/// record's own.
#[tokio::test]
async fn without_a_tsel_the_read_goes_by_tse() {
    let db = stamped_source(
        r#"
record(ai, "SRC") { field(DTYP, "Sec Past Epoch") field(TSE, "-2") }
record(ai, "BEST") { field(DTYP, "Sec Past Epoch") field(TSE, "-1") }
record(stringin, "OWN") { field(DTYP, "Time of Day") field(TSE, "-2") }
"#,
    )
    .await;
    assert!(processed(&db, "BEST").await.to_f64().unwrap() > 1.0e9);
    assert_eq!(processed(&db, "OWN").await.text_g(), "<undefined>");
    assert_eq!(
        processed(&db, "SRC").await.to_f64(),
        Some((SRC_TIME - EPICS_EPOCH) as f64)
    );
}
