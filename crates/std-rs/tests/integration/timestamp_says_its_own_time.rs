//! VAL and RVAL of a timestamp record are its own TIME (`timestampRecord.c:89-140`):
//! one `recGblGetTimeStamp` per pass, or `time(0)` for a TSE of -2, which C
//! tests before that call reads TSEL.

use std::collections::HashMap;
use std::sync::Arc;

use chrono::{DateTime, Local};
use epics_base_rs::runtime::general_time;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::{EpicsValue, WallTime};

const EPICS_EPOCH: u64 = 631_152_000;

/// What TST 9 shows as `.982`.
const SRC_NSEC: u32 = 982_400_000;

fn src_time() -> WallTime {
    WallTime::from_unix(1_000_000_000, SRC_NSEC)
}

async fn ioc(records: &str) -> Arc<PvDatabase> {
    let (db, _) = IocBuilder::new()
        .register_record_type("timestamp", || Box::new(std_rs::TimestampRecord::default()))
        .db_string(
            &format!(
                r#"
                record(ai, "SRC") {{}}
                record(ai, "NEVER") {{}}
                record(calc, "COUNT") {{ field(CALC, "VAL+1") }}
                {records}
                "#
            ),
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    db.get_record("SRC").unwrap().write().common.time = src_time();
    db
}

struct Pass {
    val: String,
    rval: u32,
    time: WallTime,
}

async fn processed(db: &PvDatabase, name: &str) -> Pass {
    db.process_record(name).await.unwrap();
    let rec = db.get_record(name).unwrap();
    let inst = rec.read();
    let Some(EpicsValue::ULong(rval)) = inst.record.get_field("RVAL") else {
        panic!("RVAL is a DBF_ULONG");
    };
    Pass {
        val: inst.record.get_field("VAL").unwrap().text_g(),
        rval,
        time: inst.common.time,
    }
}

fn count(db: &PvDatabase) -> f64 {
    let rec = db.get_record("COUNT").unwrap();
    let inst = rec.read();
    inst.record.get_field("VAL").unwrap().to_f64().unwrap()
}

fn past_epics_epoch(time: WallTime) -> u32 {
    (time.unix_secs() - EPICS_EPOCH) as u32
}

fn local(time: WallTime, format: &str) -> String {
    DateTime::<Local>::from(std::time::SystemTime::from(time))
        .format(format)
        .to_string()
}

/// A TSE of -2 is `time(0)`: whole seconds, now, in TIME as in VAL and RVAL.
fn assert_whole_seconds_of_now(pass: &Pass, before: WallTime) {
    assert_eq!(pass.time.subsec_nanos(), 0);
    let late = pass.time.unix_secs() - before.unix_secs();
    assert!((0..60).contains(&late), "{late} s after the start");
    assert_eq!(pass.rval, past_epics_epoch(pass.time));
    assert_eq!(pass.val, local(pass.time, "%b %d %Y %H:%M:%S.000"));
}

#[epics_base_rs::epics_test]
async fn every_tst_formats_the_time_a_tsel_gave() {
    let formats = [
        "%y/%m/%d %H:%M:%S",
        "%m/%d/%y %H:%M:%S",
        "%b %d %H:%M:%S %y",
        "%b %d %H:%M:%S",
        "%H:%M:%S",
        "%H:%M",
        "%d/%m/%y %H:%M:%S",
        "%d %b %H:%M:%S %y",
        "%d-%b-%Y %H:%M:%S",
        "%b %d %Y %H:%M:%S.982",
        "%m/%d/%y %H:%M:%S.982",
    ];
    let records: String = (0..formats.len())
        .map(|tst| {
            format!(
                r#"record(timestamp, "T{tst}") {{ field(TST, "{tst}") field(TSEL, "SRC.TIME") }}
                "#
            )
        })
        .collect();
    let db = ioc(&records).await;
    for (tst, format) in formats.iter().enumerate() {
        let pass = processed(&db, &format!("T{tst}")).await;
        assert_eq!(pass.time, src_time(), "TST {tst}");
        assert_eq!(pass.rval, past_epics_epoch(src_time()), "TST {tst}");
        assert_eq!(pass.val, local(src_time(), format), "TST {tst}");
    }
}

/// C's `time.secPastEpoch == 0`: no stamp to show, by a TSEL source that has
/// none and by an event nobody provides.
#[epics_base_rs::epics_test]
async fn a_record_left_without_a_time_says_null() {
    let db = ioc(r#"
        record(timestamp, "LINK") { field(TSEL, "NEVER.TIME") }
        record(timestamp, "EVENT") { field(TSE, "1") }
        "#)
    .await;
    for name in ["LINK", "EVENT"] {
        let pass = processed(&db, name).await;
        assert_eq!((pass.val.as_str(), pass.rval), ("-NULL-", 0), "{name}");
    }
}

#[epics_base_rs::epics_test]
async fn an_event_tse_shows_the_event_s_time() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    general_time::register_event_provider("test", 50, |event| (event == 7).then(src_time));
    let db = ioc(r#"record(timestamp, "T") { field(TST, "4") field(TSE, "7") }"#).await;
    let pass = processed(&db, "T").await;
    assert_eq!(pass.time, src_time());
    assert_eq!(pass.rval, past_epics_epoch(src_time()));
    assert_eq!(pass.val, local(src_time(), "%H:%M:%S"));
}

/// The TSEL read is the stamp's own, once per pass; the -2 it loads is C's
/// `time(0)` from the next pass on.
#[epics_base_rs::epics_test]
async fn a_tsel_that_loads_minus_two_counts_from_the_next_pass() {
    let db = ioc(r#"
        record(longin, "M2") { field(VAL, "-2") }
        record(timestamp, "T") { field(TST, "9") field(TSEL, "M2") }
        "#)
    .await;
    let before = WallTime::now();
    let first = processed(&db, "T").await;
    assert_eq!(db.get_record("T").unwrap().read().common.tse(), -2);
    assert_eq!((first.val.as_str(), first.rval), ("-NULL-", 0));
    assert_whole_seconds_of_now(&processed(&db, "T").await, before);
}

#[epics_base_rs::epics_test]
async fn a_tse_of_minus_two_goes_before_tsel() {
    let db = ioc(r#"
        record(timestamp, "ALONE") { field(TST, "9") field(TSE, "-2") }
        record(timestamp, "TIME") { field(TST, "9") field(TSE, "-2") field(TSEL, "SRC.TIME") }
        record(timestamp, "PP") { field(TST, "9") field(TSE, "-2") field(TSEL, "COUNT PP") }
        record(timestamp, "READS") { field(TSEL, "COUNT PP") }
        "#)
    .await;
    let before = WallTime::now();
    for name in ["ALONE", "TIME", "PP"] {
        assert_whole_seconds_of_now(&processed(&db, name).await, before);
    }
    assert_eq!(count(&db), 0.0, "TSEL is not read");
    processed(&db, "READS").await;
    assert_eq!(count(&db), 1.0, "any other pass reads it once");
}

#[epics_base_rs::epics_test]
async fn a_plain_record_shows_the_time_it_carries() {
    let db = ioc(r#"record(timestamp, "T") { field(TST, "8") }"#).await;
    let before = WallTime::now();
    let pass = processed(&db, "T").await;
    assert!(pass.time >= before);
    assert_eq!(pass.rval, past_epics_epoch(pass.time));
    assert_eq!(pass.val, local(pass.time, "%d-%b-%Y %H:%M:%S"));
}
