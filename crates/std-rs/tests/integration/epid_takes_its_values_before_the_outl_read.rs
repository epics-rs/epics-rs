//! `do_pid` has all its values before it reads OUTL on the feedback-on edge
//! (`devEpidSoft.c:113-155`), and that read processes a `PP` target: what the
//! target's chain writes into the epid counts from the next pass on, except
//! the limits, the deadband and FBON, which C looks at after the read.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::types::EpicsValue;

use crate::common::serve;

const DSETS: &[&str] = &["Soft Channel", "Async Soft Channel"];

/// An epid with VAL 3 and INP 1, past a pass with INP 0 and feedback off, which
/// leaves I 5, ERR 3 and, in PID mode, OVAL 8. Its OUTL is
/// `outl`: X, which gives 7, or TEXT, which gives no number. Both process W,
/// which puts `write` into the epid.
async fn epid(
    dtyp: &str,
    fmod: &str,
    outl: &str,
    write: (&str, &str),
) -> (Arc<PvDatabase>, ScanOwner) {
    std_rs::register_std_dbd();
    let (field, value) = write;
    let records = format!(
        r#"
record(ao, "CV") {{ field(VAL, "0") field(PINI, "YES") }}
record(epid, "PID") {{
    field(DTYP, "{dtyp}") field(FMOD, "{fmod}") field(STPL, "3") field(INP, "CV")
    field(KP, "1") field(KI, "1") field(I, "5") field(MDT, "0")
    field(DRVH, "1000") field(DRVL, "-1000") field(OUTL, "{outl}")
}}
record(calc, "X") {{ field(INPA, "7") field(CALC, "A+10") field(FLNK, "W") }}
record(stringout, "TEXT") {{ field(VAL, "abc") field(FLNK, "W") }}
record(ao, "W") {{ field(OMSL, "closed_loop") field(DOL, "{value}") field(OUT, "PID.{field} NPP") }}
"#
    );
    let served = serve(
        IocBuilder::new()
            .register_record_type("epid", || Box::new(std_rs::EpidRecord::default()))
            .db_string(&records, &HashMap::new())
            .unwrap(),
    )
    .await;
    process(&served.0).await;
    served
        .0
        .put_pv("CV", EpicsValue::Double(1.0))
        .await
        .unwrap();
    served
}

async fn process(db: &PvDatabase) {
    db.put_record_field_from_ca("PID", "PROC", EpicsValue::Short(1))
        .await
        .unwrap();
}

async fn feedback_on(db: &PvDatabase) {
    db.put_record_field_from_ca("PID", "FBON", EpicsValue::Short(1))
        .await
        .unwrap();
    process(db).await;
}

fn get(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

/// What the edge puts to OUTL, and ERR.
async fn edge(dtyp: &str, fmod: &str, write: (&str, &str)) -> [f64; 2] {
    let (db, _scan) = epid(dtyp, fmod, "X.A PP", write).await;
    feedback_on(&db).await;
    [get(&db, "X.A"), get(&db, "PID.ERR")]
}

/// `P 2 + I 7`, with OUTL read into I.
#[epics_base_rs::epics_test]
async fn a_pid_edge_computes_with_the_values_of_before_the_read() {
    for write in [
        ("VAL", "50"),
        ("KP", "20"),
        ("KI", "0"),
        ("KD", "1e6"),
        ("MDT", "1000"),
        ("FMOD", "1"),
        ("FBOP", "1"),
        ("I", "500"),
    ] {
        for dtyp in DSETS {
            assert_eq!(
                edge(dtyp, "PID", write).await,
                [9.0, 2.0],
                "{dtyp}, {write:?}"
            );
        }
    }
}

/// OVAL 7, with OUTL read into it.
#[epics_base_rs::epics_test]
async fn a_max_min_edge_computes_with_the_values_of_before_the_read() {
    for write in [("VAL", "50"), ("MDT", "1000"), ("FMOD", "0"), ("FBOP", "1")] {
        for dtyp in DSETS {
            assert_eq!(
                edge(dtyp, "Max/Min", write).await,
                [7.0, 0.0],
                "{dtyp}, {write:?}"
            );
        }
    }
}

/// `devEpidSoft.c:201-220`. OVAL is 8 before the edge.
#[epics_base_rs::epics_test]
async fn an_edge_looks_at_its_limits_its_deadband_and_fbon_after_the_read() {
    for (write, put) in [
        (("DRVH", "4"), 4.0),
        (("DRVL", "20"), 20.0),
        (("ODEL", "100"), 8.0),
        // Nothing is put, X.A stays.
        (("FBON", "0"), 7.0),
    ] {
        for dtyp in DSETS {
            assert_eq!(
                edge(dtyp, "PID", write).await,
                [put, 2.0],
                "{dtyp}, {write:?}"
            );
        }
    }
}

/// The pass ran, so the next one with feedback on starts from OUTL again.
#[epics_base_rs::epics_test]
async fn feedback_turned_off_by_the_read_ends_off() {
    for dtyp in DSETS {
        let (db, _scan) = epid(dtyp, "PID", "X.A PP", ("FBON", "0")).await;
        feedback_on(&db).await;
        assert_eq!(
            ["PID.FBON", "PID.FBOP", "PID.I", "PID.OVAL"].map(|pv| get(&db, pv)),
            [0.0, 0.0, 7.0, 9.0],
            "{dtyp}"
        );
    }
}

/// `P 2 + I 5`: a read that brings no number leaves I as it was.
#[epics_base_rs::epics_test]
async fn a_pid_edge_that_reads_no_number_goes_on_from_the_i_of_before_the_read() {
    for dtyp in DSETS {
        let (db, _scan) = epid(dtyp, "PID", "TEXT PP", ("I", "500")).await;
        feedback_on(&db).await;
        assert_eq!(get(&db, "TEXT"), 7.0, "{dtyp}");
    }
}
