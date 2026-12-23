//! `IVOA = Set output to IVOV` puts IVOV in what the record writes
//! (`aoRecord.c:207-214` and its twins, `busyRecord.c:235-243`), so an INVALID
//! cycle sends IVOV down OUT, OUTA and SIOL, by either soft device support.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::acalcout::AcalcoutRecord;
use epics_base_rs::server::records::busy::BusyRecord;
use epics_base_rs::server::records::scalcout::ScalcoutRecord;
use epics_base_rs::types::EpicsValue;

/// `BAD` holds 1 and is INVALID; what reads it `MS` is INVALID with it.
const DB: &str = r#"
record(ao, "BAD") { field(VAL, "1") field(HIHI, "1") field(HHSV, "INVALID") }
record(ao, "T") { field(VAL, "5") }
record(stringout, "S") { field(VAL, "5") }
"#;

const DOL: &str = r#"field(DOL, "BAD MS") field(OMSL, "closed_loop")"#;
const CALC: &str = r#"field(INPA, "BAD MS") field(CALC, "A")"#;
/// `devaCalcoutSoft.c` puts VAL unless DOPT is "Use OCAL"; IVOV goes in OVAL.
const OCAL: &str =
    r#"field(INPA, "BAD MS") field(CALC, "A") field(DOPT, "Use OCAL") field(OCAL, "A")"#;
const OUT: &str = r#"field(OUT, "T")"#;
const RAW: &str = r#"field(DTYP, "Raw Soft Channel") field(OUT, "T")"#;
const SIM: &str = r#"field(SIMM, "YES") field(SIOL, "T")"#;

/// Every record type with an IVOV, and every way it puts its output.
const OUTPUTS: &[(&str, &str, &[&str])] = &[
    ("ao", DOL, &[OUT, RAW, SIM]),
    ("bo", DOL, &[OUT, RAW, SIM]),
    ("busy", DOL, &[OUT, RAW, SIM]),
    ("longout", DOL, &[OUT, SIM]),
    ("int64out", DOL, &[OUT, SIM]),
    ("mbbo", DOL, &[OUT, RAW, SIM]),
    ("mbboDirect", DOL, &[OUT, RAW, SIM]),
    ("stringout", DOL, &[OUT, SIM]),
    ("lso", DOL, &[OUT, SIM]),
    ("calcout", CALC, &[OUT]),
    ("scalcout", CALC, &[OUT]),
    ("acalcout", OCAL, &[OUT]),
    ("dfanout", DOL, &[r#"field(OUTA, "T")"#]),
];

async fn ioc(records: &str) -> Arc<PvDatabase> {
    let (db, _) = IocBuilder::new()
        .register_record_type("busy", || Box::new(BusyRecord::default()))
        .register_record_type("scalcout", || Box::new(ScalcoutRecord::default()))
        .register_record_type("acalcout", || Box::new(AcalcoutRecord::default()))
        .db_string(&format!("{DB}{records}"), &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    process(&db, "BAD").await;
    db
}

async fn process(db: &PvDatabase, name: &str) {
    db.process_record_with_links(name, &mut ProcStack::new())
        .await
        .unwrap();
}

fn num(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

#[epics_base_rs::epics_test]
async fn every_output_record_sends_what_ivoa_says() {
    let mut wrong = Vec::new();
    for (rtype, source, outs) in OUTPUTS {
        for out in *outs {
            for (ivoa, sent) in [
                ("Continue normally", 1.0),
                ("Don't drive outputs", 5.0),
                ("Set output to IVOV", 0.0),
            ] {
                let db = ioc(&format!(
                    r#"record({rtype}, "R") {{ {source} {out} field(IVOA, "{ivoa}") field(IVOV, "0") }}"#
                ))
                .await;
                process(&db, "R").await;
                assert_eq!(num(&db, "R.SEVR"), 3.0, "{rtype} {out} is INVALID");
                let got = num(&db, "T");
                if got != sent {
                    wrong.push(format!("{rtype} {out} {ivoa}: {got}, not {sent}"));
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// The state alarm itself makes the cycle INVALID, and the string target gets
/// the number `dbPutLink(.., DBR_USHORT, &prec->val, 1)` converts. A busy keeps
/// the VAL that was put in OVAL (`busyRecord.c:219`).
#[epics_base_rs::epics_test]
async fn an_invalid_state_sends_ivov() {
    for rtype in ["bo", "busy"] {
        for (alarm, put, ivov) in [("OSV", 1, "0"), ("ZSV", 0, "1")] {
            for mask in ["0", "0x10"] {
                let db = ioc(&format!(
                    r#"
record({rtype}, "R") {{
    field({alarm}, "INVALID") field(IVOA, "Set output to IVOV") field(IVOV, "{ivov}")
    field(MASK, "{mask}") field(OUT, "S")
}}
"#
                ))
                .await;
                db.put_record_field_from_ca("R", "VAL", EpicsValue::Enum(put))
                    .await
                    .unwrap();
                let what = format!("{rtype} {alarm} MASK {mask}");
                let ivov: f64 = ivov.parse().unwrap();
                assert_eq!(num(&db, "R.SEVR"), 3.0, "{what}");
                assert_eq!(num(&db, "R"), ivov, "{what}");
                assert_eq!(num(&db, "S"), ivov, "{what}");
                let raw = if mask == "0" { ivov } else { ivov * 16.0 };
                assert_eq!(num(&db, "R.RVAL"), raw, "{what}");
                if rtype == "busy" {
                    assert_eq!(num(&db, "R.OVAL"), f64::from(put), "{what}");
                }
            }
        }
    }
}
