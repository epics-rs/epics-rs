//! End-to-end wiring for the `Soft Timestamp` built-in device support
//! (base `devTimestamp.c`): an `ai`/`stringin` record with
//! `DTYP="Soft Timestamp"` must route through the pre-registered builtin
//! dynamic factory, get the device wired, and have its VAL written from the
//! record's resolved time stamp — not silently left untouched (the bug
//! before `is_soft_dtyp` stopped classifying "Soft Timestamp" as a soft
//! channel).

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::{EpicsValue, WallTime};

/// Read a record's `VAL` field after a process cycle.
async fn read_val(db: &epics_base_rs::server::database::PvDatabase, name: &str) -> EpicsValue {
    let rec = db.get_record(name).expect("record exists");
    let inst = rec.read();
    inst.record.get_field("VAL").expect("VAL field present")
}

/// `devTimestampAI`: a processed `ai` with `DTYP="Soft Timestamp"` and
/// `TSE=0` (wall clock) writes `VAL = secPastEpoch + frac`. In 2026 that is
/// well over 1e9 seconds past the 1990 EPICS epoch, so a `VAL > 1.0e9`
/// proves the device ran (the pre-fix silent no-op left `VAL == 0.0`).
#[epics_macros_rs::epics_test]
async fn soft_timestamp_ai_writes_current_seconds_past_epoch() {
    let db_content = r#"
record(ai, "TS_AI") {
    field(DTYP, "Soft Timestamp")
    field(TSE, "0")
}
"#;
    let (db, _) = IocBuilder::new()
        .db_string(db_content, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();

    let mut visited = epics_base_rs::server::database::ProcStack::new();
    db.process_record_with_links("TS_AI", &mut visited)
        .await
        .unwrap();

    match read_val(&db, "TS_AI").await {
        EpicsValue::Double(v) => assert!(
            v > 1.0e9,
            "ai Soft Timestamp VAL must be the current secPastEpoch (>1e9), got {v}"
        ),
        other => panic!("expected Double VAL, got {other:?}"),
    }
}

/// `devTimestampSI`: a processed `stringin` with `DTYP="Soft Timestamp"`
/// and an INST_IO `INP` strftime format writes the formatted resolved time
/// into VAL. With `INP="@%Y"` (wall clock, TSE=0) that is the current
/// four-digit year — proving the instio `INP` format string reached the
/// device (a missing INP would format an empty string).
#[epics_macros_rs::epics_test]
async fn soft_timestamp_stringin_formats_current_year() {
    let db_content = r#"
record(stringin, "TS_SI") {
    field(DTYP, "Soft Timestamp")
    field(INP, "@%Y")
    field(TSE, "0")
}
"#;
    let (db, _) = IocBuilder::new()
        .db_string(db_content, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();

    let mut visited = epics_base_rs::server::database::ProcStack::new();
    db.process_record_with_links("TS_SI", &mut visited)
        .await
        .unwrap();

    match read_val(&db, "TS_SI").await {
        EpicsValue::String(s) => {
            let s = s.as_str_lossy();
            let year: i32 = s
                .trim()
                .parse()
                .unwrap_or_else(|_| panic!("VAL must be a 4-digit year, got {s:?}"));
            assert!(
                year >= 2024,
                "stringin Soft Timestamp VAL must be the current year, got {year}"
            );
        }
        other => panic!("expected String VAL, got {other:?}"),
    }
}

/// 2001-09-09 01:46:40 UTC: 2001 in every time zone.
const SRC_TIME: u64 = 1_000_000_000;
const EPICS_EPOCH: u64 = 631_152_000;

async fn stamped_source(db_text: &str) -> Arc<PvDatabase> {
    let (db, _) = IocBuilder::new()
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

/// `recGblGetTimeStamp` in the read takes TSEL before TSE (recGbl.c:314-326),
/// and the record's own stamp takes it again.
#[epics_macros_rs::epics_test]
async fn a_time_tsel_gives_the_read_its_source_s_time() {
    let db = stamped_source(
        r#"
record(ai, "SRC") {}
record(ai, "A") { field(DTYP, "Soft Timestamp") field(TSEL, "SRC.TIME") }
record(stringin, "S") { field(DTYP, "Soft Timestamp") field(INP, "@%Y") field(TSEL, "SRC.TIME") }
"#,
    )
    .await;
    assert_eq!(
        processed(&db, "A").await.to_f64(),
        Some((SRC_TIME - EPICS_EPOCH) as f64)
    );
    assert_eq!(processed(&db, "S").await.text_g(), "2001");
}

/// Any other TSEL loads TSE first: -2 formats the record's own time, never
/// stamped, over the TSE 0 the record declares.
#[epics_macros_rs::epics_test]
async fn a_tsel_that_loads_tse_gives_the_read_that_tse() {
    let db = stamped_source(
        r#"
record(longin, "SRC") { field(VAL, "-2") }
record(ai, "A") { field(DTYP, "Soft Timestamp") field(TSEL, "SRC") }
record(stringin, "S") { field(DTYP, "Soft Timestamp") field(INP, "@%Y") field(TSEL, "SRC") }
"#,
    )
    .await;
    assert_eq!(processed(&db, "A").await.to_f64(), Some(0.0));
    assert_eq!(processed(&db, "S").await.text_g(), "<undefined>");
    db.put_pv("SRC", EpicsValue::Long(0)).await.unwrap();
    assert!(processed(&db, "A").await.to_f64().unwrap() > 1.0e9);
}

/// With no TSEL the read goes by TSE alone: -1 is the best time, -2 the
/// record's own.
#[epics_macros_rs::epics_test]
async fn without_a_tsel_the_read_goes_by_tse() {
    let db = stamped_source(
        r#"
record(ai, "SRC") { field(DTYP, "Soft Timestamp") field(TSE, "-2") }
record(ai, "BEST") { field(DTYP, "Soft Timestamp") field(TSE, "-1") }
record(stringin, "OWN") { field(DTYP, "Soft Timestamp") field(INP, "@%Y") field(TSE, "-2") }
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

/// The read's `recGblGetTimeStamp` and the record's each read TSEL, so a
/// `PP` source processes twice a pass; the C softIoc counts 2 for DEV and 1
/// for SOFT.
#[epics_macros_rs::epics_test]
async fn a_pp_tsel_is_read_by_the_device_and_by_the_record() {
    let db = stamped_source(
        r#"
record(calc, "SRC") { field(CALC, "VAL+1") }
record(ai, "SOFT") { field(TSEL, "SRC PP") }
record(ai, "DEV") { field(DTYP, "Soft Timestamp") field(TSEL, "SRC PP") }
"#,
    )
    .await;
    processed(&db, "SOFT").await;
    assert_eq!(read_val(&db, "SRC").await.to_f64(), Some(1.0));
    processed(&db, "DEV").await;
    assert_eq!(read_val(&db, "SRC").await.to_f64(), Some(3.0));
}
