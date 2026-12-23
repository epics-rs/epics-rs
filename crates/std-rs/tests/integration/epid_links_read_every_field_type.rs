//! epid reads STPL (`epidRecord.c:190`), INP (`devEpidSoft.c:113`) and OUTL on
//! the feedback-on edge (`:155`, `:181`) at `DBR_DOUBLE`, whatever the type of
//! the field the link names.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::alarm_status;
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::types::EpicsValue;

use crate::common::serve;

/// A field of each type, holding 1.
const SOURCES: &[(&str, &str)] = &[
    (r#"record(ao, "S") { field(VAL, "1") }"#, "S"),
    (r#"record(longout, "S") { field(VAL, "1") }"#, "S"),
    (r#"record(int64out, "S") { field(VAL, "1") }"#, "S"),
    (r#"record(bo, "S") { field(VAL, "1") }"#, "S"),
    (
        r#"record(mbbo, "S") { field(ONVL, "4") field(VAL, "1") }"#,
        "S",
    ),
    (r#"record(stringout, "S") { field(VAL, "1.0") }"#, "S"),
    (r#"record(ao, "S") { field(OMSL, "1") }"#, "S.OMSL"),
    (r#"record(ao, "S") { field(PREC, "1") }"#, "S.PREC"),
    (r#"record(ao, "S") { field(DISP, "1") }"#, "S.DISP"),
    (r#"record(ao, "S") { field(ROFF, "1") }"#, "S.ROFF"),
    (r#"record(int64out, "S") { field(HIHI, "1") }"#, "S.HIHI"),
    (r#"record(compress, "S") { field(N, "1") }"#, "S.N"),
    (r#"record(ao, "S") { field(DESC, "1") }"#, "S.DESC"),
];

const DSETS: &[&str] = &["Soft Channel", "Async Soft Channel"];

async fn process(source: &str, dtyp: &str, fields: &str) -> (Arc<PvDatabase>, ScanOwner) {
    std_rs::register_std_dbd();
    let records = format!(
        r#"
{source}
record(epid, "PID") {{
    field(DTYP, "{dtyp}") field(MDT, "0") field(DRVH, "100") field(DRVL, "-100")
    {fields}
}}
"#
    );
    let (db, scan) = serve(
        IocBuilder::new()
            .register_record_type("epid", || Box::new(std_rs::EpidRecord::default()))
            .db_string(&records, &HashMap::new())
            .unwrap(),
    )
    .await;
    db.put_record_field_from_ca("PID", "PROC", EpicsValue::Short(1))
        .await
        .unwrap();
    (db, scan)
}

fn num(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

/// `fields` with `@` as each source's name, then what `PID` must hold.
async fn every_source(fields: &str, want: &[(&str, f64)]) {
    let mut wrong = Vec::new();
    for dtyp in DSETS {
        for (source, pv) in SOURCES {
            let (db, _scan) = process(source, dtyp, &fields.replace('@', pv)).await;
            for (field, want) in want {
                let got = num(&db, field);
                if got != *want {
                    wrong.push(format!("{dtyp}, {source} {pv}: {field} {got}, not {want}"));
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

#[epics_base_rs::epics_test]
async fn a_closed_loop_stpl_is_the_setpoint() {
    every_source(
        r#"field(STPL, "@") field(SMSL, "closed_loop") field(INP, "PID.HIGH") field(KP, "3")"#,
        &[
            ("PID.VAL", 1.0),
            ("PID.P", 3.0),
            ("PID.OVAL", 3.0),
            ("PID.UDF", 0.0),
            ("PID.SEVR", 0.0),
        ],
    )
    .await;
}

#[epics_base_rs::epics_test]
async fn inp_is_the_controlled_value() {
    every_source(
        r#"field(STPL, "5") field(INP, "@") field(KP, "3")"#,
        &[("PID.CVAL", 1.0), ("PID.P", 12.0), ("PID.SEVR", 0.0)],
    )
    .await;
}

#[epics_base_rs::epics_test]
async fn outl_seeds_the_integral_term() {
    every_source(
        r#"field(STPL, "5") field(INP, "PID.HIGH") field(KP, "3") field(KI, "1")
           field(FBON, "1") field(OUTL, "@")"#,
        &[("PID.I", 1.0), ("PID.OVAL", 16.0), ("PID.SEVR", 0.0)],
    )
    .await;
}

#[epics_base_rs::epics_test]
async fn outl_seeds_the_max_min_output() {
    every_source(
        r#"field(STPL, "5") field(INP, "PID.HIGH") field(KP, "3") field(FMOD, "Max/Min")
           field(FBON, "1") field(OUTL, "@")"#,
        &[("PID.OVAL", 1.0), ("PID.SEVR", 0.0)],
    )
    .await;
}

/// A string that is no number fails the `dbGetLink`: no setpoint, so no cycle
/// past the UDF gate (`epidRecord.c:195-202`), and for INP a LINK alarm.
#[epics_base_rs::epics_test]
async fn a_text_that_is_no_number_is_a_failed_read() {
    const TEXT: &str = r#"record(stringout, "S") { field(VAL, "abc") }"#;
    for dtyp in DSETS {
        for (fields, stat, udf) in [
            (
                r#"field(STPL, "S") field(SMSL, "closed_loop") field(INP, "PID.HIGH") field(KP, "3")"#,
                alarm_status::UDF_ALARM,
                1.0,
            ),
            (
                r#"field(STPL, "5") field(INP, "S") field(KP, "3")"#,
                alarm_status::LINK_ALARM,
                0.0,
            ),
        ] {
            let (db, _scan) = process(TEXT, dtyp, fields).await;
            let what = format!("{dtyp}, {fields}");
            assert_eq!(num(&db, "PID.STAT") as u16, stat, "{what}");
            assert_eq!(num(&db, "PID.SEVR"), 3.0, "{what}");
            assert_eq!(num(&db, "PID.UDF"), udf, "{what}");
            assert_eq!(num(&db, "PID.P"), 0.0, "{what}");
        }
    }
}
