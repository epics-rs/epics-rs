//! What a detector and a read-back PV of the scan's own database record, by
//! the target's kind and element count: the values of C's `dbGet` of the
//! `DBADDR`, whose one-element read is element 0 and whose `DBF_STRING` is
//! parsed (`dbAccess.c:996-1036`, `dbConvert.c`).

use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::sleep;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use epics_libcom_rs::runtime::time::deadline_from_now;

const TARGETS: &str = r#"
record(ao, "M") { field(PREC, "3") }
record(waveform, "D1") { field(NELM, "1") field(FTVL, "DOUBLE") }
record(waveform, "D2") { field(NELM, "2") field(FTVL, "DOUBLE") }
record(waveform, "D9") { field(NELM, "9") field(FTVL, "DOUBLE") }
record(waveform, "D0") { field(NELM, "4") field(FTVL, "DOUBLE") }
record(waveform, "C1") { field(NELM, "1") field(FTVL, "CHAR") }
record(waveform, "C3") { field(NELM, "3") field(FTVL, "CHAR") }
record(waveform, "E1") { field(NELM, "1") field(FTVL, "ENUM") }
record(waveform, "E3") { field(NELM, "3") field(FTVL, "ENUM") }
record(waveform, "S0") { field(NELM, "3") field(FTVL, "STRING") }
record(waveform, "S1") { field(NELM, "1") field(FTVL, "STRING") }
record(waveform, "S3") { field(NELM, "3") field(FTVL, "STRING") }
record(waveform, "S5") { field(NELM, "5") field(FTVL, "STRING") }
record(waveform, "BADLAST") { field(NELM, "3") field(FTVL, "STRING") }
record(waveform, "BADPAST") { field(NELM, "4") field(FTVL, "STRING") }
record(waveform, "BADFIRST") { field(NELM, "3") field(FTVL, "STRING") }
record(aai, "AAI") { field(NELM, "1") field(FTVL, "FLOAT") }
record(subArray, "SUB") {
  field(NELM, "1") field(MALM, "1") field(FTVL, "DOUBLE") field(INP, "D1 NPP")
}
record(compress, "COMP") {
  field(NSAM, "1") field(ALG, "Circular Buffer") field(INP, "D1 NPP")
}
record(aSub, "ASUB") {
  field(FTA, "STRING") field(NOA, "1") field(INPA, "TEXT")
  field(FTB, "DOUBLE") field(NOB, "2") field(INPB, "D2")
}
record(stringin, "TEXT") { field(VAL, "3.5") }
record(stringin, "WORD") { field(VAL, "abc") }
record(lsi, "LONG") { field(SIZV, "60") }
record(sscan, "S") {
  field(MPTS, "4") field(NPTS, "3") field(P1PV, "M") field(P1EP, "2")
}
"#;

async fn ioc() -> Arc<PvDatabase> {
    let (name, factory) = sscan_rs::sscan_record_factory();
    let (db, _) = IocBuilder::new()
        .register_record_type(name, factory)
        .db_string(TARGETS, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db
}

fn number(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

fn array(db: &PvDatabase, pv: &str) -> Vec<f64> {
    match db.get_pv(pv).unwrap() {
        EpicsValue::DoubleArray(v) => v[..4].to_vec(),
        EpicsValue::FloatArray(v) => v[..4].iter().map(|x| f64::from(*x)).collect(),
        other => panic!("{pv}: {other:?}"),
    }
}

fn strings(of: &[&str]) -> EpicsValue {
    EpicsValue::StringArray(of.iter().map(|s| (*s).into()).collect())
}

async fn reached(db: &PvDatabase, pv: &str, value: f64) {
    let deadline = deadline_from_now(fact_budget::FACT_BUDGET);
    while number(db, pv) != value {
        assert!(
            Instant::now() < deadline,
            "{pv} is {}, not {value}",
            number(db, pv)
        );
        sleep(Duration::from_millis(10)).await;
    }
}

async fn put(db: &PvDatabase, field: &str, v: EpicsValue) {
    db.put_record_field_from_ca_no_notify("S", field, v)
        .await
        .unwrap();
}

#[epics_base_rs::epics_test]
async fn a_local_array_or_text_is_recorded_as_dbget_reads_it() {
    let db = ioc().await;
    for (target, value) in [
        ("D1", EpicsValue::DoubleArray([5.5].into())),
        ("D2", EpicsValue::DoubleArray([3.25, 4.0].into())),
        (
            "D9",
            EpicsValue::DoubleArray((1..=9).map(f64::from).collect()),
        ),
        ("C1", EpicsValue::CharArray([7].into())),
        ("C3", EpicsValue::CharArray([8, 9, 10].into())),
        ("E1", EpicsValue::EnumArray([3].into())),
        ("E3", EpicsValue::EnumArray([4, 5, 6].into())),
        ("S1", strings(&["7.25"])),
        ("S3", strings(&["1.5", "", "0x10"])),
        ("S5", strings(&["1", "2", "3", "4", "5"])),
        ("BADLAST", strings(&["1.5", "2.5", "x"])),
        ("BADPAST", strings(&["6", "7", "8", "x"])),
        ("BADFIRST", strings(&["x", "2", "3"])),
        ("AAI", EpicsValue::FloatArray([8.5].into())),
        ("LONG", EpicsValue::String("4.5".into())),
    ] {
        db.put_pv(target, value).await.unwrap();
    }
    for source in ["SUB", "COMP", "ASUB"] {
        db.process_record(source).await.unwrap();
    }

    // The arrays, and the current value: element 0, or what it was before
    // when that cannot be read.
    for (target, recorded, current) in [
        ("D1", [5.5, 5.5, 5.5, 5.5], 5.5),
        ("D2", [3.25, 4.0, 0.0, 0.0], 3.25),
        ("D0", [0.0; 4], 3.25),
        ("D9", [1.0, 2.0, 3.0, 3.0], 1.0),
        ("C1", [7.0; 4], 7.0),
        ("C3", [8.0, 9.0, 10.0, 10.0], 8.0),
        ("E1", [3.0; 4], 3.0),
        ("E3", [4.0, 5.0, 6.0, 6.0], 4.0),
        ("S1", [7.25; 4], 7.25),
        ("S0", [0.0; 4], 7.25),
        ("S3", [1.5, 0.0, 16.0, 16.0], 1.5),
        ("S5", [1.0, 2.0, 3.0, 3.0], 1.0),
        ("BADPAST", [6.0, 7.0, 8.0, 8.0], 6.0),
        ("BADLAST", [1.5, 2.5, 0.0, 0.0], 1.5),
        ("BADFIRST", [0.0; 4], 1.5),
        ("AAI", [8.5; 4], 8.5),
        ("SUB", [5.5; 4], 5.5),
        ("COMP", [5.5; 4], 5.5),
        ("ASUB.A", [3.5; 4], 3.5),
        ("ASUB.B", [3.25, 4.0, 0.0, 0.0], 3.25),
        ("TEXT", [3.5; 4], 3.5),
        ("WORD", [3.5; 4], 3.5),
        ("LONG", [4.5; 4], 4.5),
        ("LONG.VAL$", [52.0, 46.0, 53.0, 53.0], 52.0),
    ] {
        for field in ["D01PV", "R1PV"] {
            put(&db, field, EpicsValue::String(target.into())).await;
        }
        for field in ["S.P1NV", "S.D01NV", "S.R1NV"] {
            reached(&db, field, 0.0).await;
        }
        put(&db, "EXSC", EpicsValue::Short(1)).await;
        reached(&db, "S.EXSC", 0.0).await;
        reached(&db, "S.DATA", 1.0).await;
        reached(&db, "S.BUSY", 0.0).await;
        assert_eq!(array(&db, "S.D01DA"), recorded, "D01DA of {target}");
        assert_eq!(array(&db, "S.P1RA"), recorded, "P1RA of {target}");
        assert_eq!(number(&db, "S.D01CV"), current, "D01CV of {target}");
        assert_eq!(number(&db, "S.R1CV"), current, "R1CV of {target}");
    }
}
