//! epid reads OUTL back on the feedback-on edge inside `do_pid`
//! (`devEpidSoft.c:155,181`), so a pass that returns before that line neither
//! processes the `PP` target nor takes its `MS` severity.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::alarm_status;
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::types::EpicsValue;

use crate::common::serve;

const DSETS: &[&str] = &["Soft Channel", "Async Soft Channel"];

async fn epid(dtyp: &str, fmod: &str, fields: &str) -> (Arc<PvDatabase>, ScanOwner) {
    std_rs::register_std_dbd();
    let records = format!(
        r#"
record(ai, "CV") {{ field(VAL, "1") field(PINI, "YES") }}
record(stringout, "TEXT") {{ field(VAL, "abc") }}
record(ao, "T") {{ field(VAL, "7") field(HIGH, "0") field(HSV, "MAJOR") field(FLNK, "COUNT") }}
record(calc, "COUNT") {{ field(CALC, "VAL+1") }}
record(epid, "PID") {{
    field(DTYP, "{dtyp}") field(FMOD, "{fmod}") field(KI, "1")
    field(DRVH, "100") field(DRVL, "-100")
    field(FBON, "1") field(OUTL, "T PP MSS")
    {fields}
}}
"#
    );
    serve(
        IocBuilder::new()
            .register_record_type("epid", || Box::new(std_rs::EpidRecord::default()))
            .db_string(&records, &HashMap::new())
            .unwrap(),
    )
    .await
}

/// Processes the epid: how often the OUTL target has processed, then the
/// epid's STAT, SEVR and I.
async fn process(db: &Arc<PvDatabase>) -> [f64; 4] {
    db.put_record_field_from_ca("PID", "PROC", EpicsValue::Short(1))
        .await
        .unwrap();
    ["COUNT", "PID.STAT", "PID.SEVR", "PID.I"].map(|pv| db.get_pv(pv).unwrap().to_f64().unwrap())
}

/// One process of an epid on its feedback-on edge.
async fn edge(dtyp: &str, fmod: &str, fields: &str) -> [f64; 4] {
    let (db, _scan) = epid(dtyp, fmod, fields).await;
    process(&db).await
}

async fn on_every_edge(fields: &str, want: [f64; 4]) {
    for dtyp in DSETS {
        for fmod in ["PID", "Max/Min"] {
            assert_eq!(edge(dtyp, fmod, fields).await, want, "{dtyp}, {fmod}");
        }
    }
}

#[epics_base_rs::epics_test]
async fn an_undefined_epid_reads_nothing_back() {
    on_every_edge(
        r#"field(INP, "CV") field(MDT, "0")"#,
        [0.0, f64::from(alarm_status::UDF_ALARM), 3.0, 0.0],
    )
    .await;
}

#[epics_base_rs::epics_test]
async fn a_pass_inside_mdt_reads_nothing_back() {
    let fields = r#"field(STPL, "5") field(INP, "CV") field(MDT, "1000") field(FBON, "0")"#;
    for dtyp in DSETS {
        for fmod in ["PID", "Max/Min"] {
            let (db, _scan) = epid(dtyp, fmod, fields).await;
            process(&db).await;
            db.put_record_field_from_ca("PID", "FBON", EpicsValue::Short(1))
                .await
                .unwrap();
            assert_eq!(process(&db).await, [0.0; 4], "{dtyp}, {fmod}");
        }
    }
}

#[epics_base_rs::epics_test]
async fn a_failed_inp_read_reads_nothing_back() {
    on_every_edge(
        r#"field(STPL, "5") field(INP, "TEXT") field(MDT, "0")"#,
        [0.0, f64::from(alarm_status::LINK_ALARM), 3.0, 0.0],
    )
    .await;
}

#[epics_base_rs::epics_test]
async fn a_constant_inp_reads_nothing_back() {
    on_every_edge(
        r#"field(STPL, "5") field(MDT, "0")"#,
        [0.0, f64::from(alarm_status::SOFT_ALARM), 3.0, 0.0],
    )
    .await;
}

/// Read once and written once, both processing the target.
#[epics_base_rs::epics_test]
async fn a_pass_that_runs_the_pid_reads_it_back() {
    let high = f64::from(alarm_status::HIGH_ALARM);
    for dtyp in DSETS {
        for (fmod, i) in [("PID", 7.0), ("Max/Min", 0.0)] {
            assert_eq!(
                edge(
                    dtyp,
                    fmod,
                    r#"field(STPL, "5") field(INP, "CV") field(MDT, "0")"#
                )
                .await,
                [2.0, high, 2.0, i],
                "{dtyp}, {fmod}"
            );
        }
    }
}
