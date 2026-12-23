//! C `asyncFinish` clears RPRO under `abort` (`sseqRecord.c:483-491`): the PP
//! of an `ABORT` put finds the sequence running and asks for a reprocess that
//! would start it again.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::sseq::SseqRecord;
use epics_base_rs::types::EpicsValue;

async fn poll(db: &PvDatabase, pv: &str, want: f64, label: &str) {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while std::time::Instant::now() < deadline {
        if read(db, pv) == want {
            return;
        }
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
    panic!("{label}: {pv} is {}, not {want}", read(db, pv));
}

fn read(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

async fn put(db: &PvDatabase, record: &str, field: &str, value: i16) {
    db.put_record_field_from_ca_no_notify(record, field, EpicsValue::Short(value))
        .await
        .unwrap();
}

/// Whether the sequence runs once every reprocess queued so far has run: the
/// scanOnce thread takes its requests in order, so `MARK` goes after them.
async fn restarted(db: &PvDatabase, label: &str) -> bool {
    let mark = read(db, "MARK");
    db.scan_once(b"MARK");
    poll(db, "MARK", mark + 1.0, label).await;
    read(db, "Q.BUSY") == 1.0
}

/// `Q`, processed by a client and past its first step, waits `dly2` seconds.
async fn ioc(dly2: u16) -> Arc<PvDatabase> {
    let db = IocBuilder::new()
        .register_record_type("sseq", || Box::new(SseqRecord::default()))
        .db_string(
            &format!(
                r#"
                record(sseq, "Q") {{
                    field(DO1, "1") field(LNK1, "CNT.PROC") field(DLY2, "{dly2}")
                    field(DO2, "1") field(LNK2, "END.PROC")
                }}
                record(calc, "CNT") {{ field(CALC, "VAL+1") }}
                record(calc, "END") {{ field(CALC, "VAL+1") }}
                record(calc, "MARK") {{ field(CALC, "VAL+1") }}
                record(bo, "STOP") {{ field(ZNAM, "off") field(ONAM, "on") field(OUT, "Q.ABORT PP") }}
                "#
            ),
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap()
        .0;
    put(&db, "Q", "PROC", 1).await;
    poll(&db, "CNT", 1.0, "the first step ran").await;
    db
}

#[epics_macros_rs::epics_test]
async fn an_abort_through_a_pp_link_does_not_start_the_sequence_again() {
    let db = ioc(600).await;
    put(&db, "STOP", "VAL", 1).await;
    poll(&db, "Q.BUSY", 0.0, "the abort ends the sequence").await;
    assert!(!restarted(&db, "aborted by a PP link").await);
    assert_eq!((read(&db, "CNT"), read(&db, "END")), (1.0, 0.0));
}

/// Whatever the value put, as the sequence stops for either.
#[epics_macros_rs::epics_test]
async fn an_abort_drops_a_process_queued_before_it() {
    for value in [1, 0] {
        let db = ioc(600).await;
        put(&db, "Q", "PROC", 1).await;
        assert_eq!(read(&db, "Q.RPRO"), 1.0);
        put(&db, "Q", "ABORT", value).await;
        poll(&db, "Q.BUSY", 0.0, "the abort ends the sequence").await;
        assert!(!restarted(&db, "aborted by a put").await, "ABORT = {value}");
        assert_eq!((read(&db, "CNT"), read(&db, "END")), (1.0, 0.0));
    }
}

#[epics_macros_rs::epics_test]
async fn a_process_queued_in_a_whole_sequence_runs() {
    let db = ioc(1).await;
    put(&db, "Q", "PROC", 1).await;
    poll(&db, "END", 2.0, "the queued process ran the sequence again").await;
}

/// `special()` refuses a put of ABORTING after `dbPut` has stored it, and
/// `asyncFinish` asks `abort` alone.
#[epics_macros_rs::epics_test]
async fn a_refused_put_of_aborting_drops_no_process() {
    let db = ioc(1).await;
    db.put_record_field_from_ca_no_notify("Q", "ABORTING", EpicsValue::Short(1))
        .await
        .unwrap_err();
    assert_eq!(read(&db, "Q.ABORTING"), 1.0);
    put(&db, "Q", "PROC", 1).await;
    poll(&db, "END", 2.0, "the queued process ran the sequence again").await;
}
