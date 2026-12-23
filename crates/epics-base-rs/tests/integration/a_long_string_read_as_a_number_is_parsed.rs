//! `cvt_dbaddr` makes lsi, lso and printf `VAL` one `DBF_STRING`
//! (`lsoRecord.c:178-193`, `printfRecord.c:412-426`), so a DB link that asks
//! for a number parses its text. lsi and lso replace `SPC_DBADDR`; printf
//! keeps it, so `dbGet` counts its LEN and a printf that never processed has
//! no element to give.
//!
//! Every expectation is what softIoc 7.0.10 gives for the same database.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::sleep;
use epics_base_rs::runtime::time::deadline_from_now;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::alarm_status::{DISABLE_ALARM, LINK_ALARM};
use epics_base_rs::server::record::AlarmSeverity;
use epics_base_rs::types::EpicsValue;

/// Reader record type, its link, its other fields, and the field the link
/// fills. Each field starts at 5.
const SCALAR: &[(&str, &str, &str, &str)] = &[
    ("ai", "INP", r#"field(VAL,"5")"#, "VAL"),
    ("longin", "INP", r#"field(VAL,"5")"#, "VAL"),
    ("calc", "INPB", r#"field(B,"5") field(CALC,"B")"#, "B"),
    (
        "ao",
        "DOL",
        r#"field(VAL,"5") field(OMSL,"closed_loop")"#,
        "VAL",
    ),
    (
        "sel",
        "NVL",
        r#"field(SELN,"5") field(SELM,"Specified") field(INPA,"1") field(INPH,"1")"#,
        "SELN",
    ),
    (
        "fanout",
        "SELL",
        r#"field(SELN,"5") field(SELM,"Mask")"#,
        "SELN",
    ),
    (
        "seq",
        "DOL1",
        r#"field(DO1,"5") field(LNK1,"SINK.A NPP")"#,
        "DO1",
    ),
    (
        "bo",
        "SDIS",
        r#"field(DISA,"5") field(DISV,"7") field(UDF,"0")"#,
        "DISA",
    ),
    ("bi", "TSEL", r#"field(TSE,"5") field(UDF,"0")"#, "TSE"),
    (
        "int64in",
        "SIOL",
        r#"field(SVAL,"5") field(SIMM,"YES")"#,
        "SVAL",
    ),
];

const ARRAY: &[(&str, &str)] = &[
    ("waveform", "LONG"),
    ("waveform", "CHAR"),
    ("aai", "DOUBLE"),
];

async fn build(sources: &str, names: &[&str]) -> Arc<PvDatabase> {
    let mut db = format!("record(calc,\"SINK\"){{}}\n{sources}");
    for src in names {
        for (rtyp, link, rest, _) in SCALAR {
            db += &format!(
                "record({rtyp},\"{src}:{rtyp}\"){{field({link},\"{src}.VAL NPP\") {rest}}}\n"
            );
        }
        for (rtyp, ftvl) in ARRAY {
            db += &format!(
                "record({rtyp},\"{src}:{ftvl}\"){{field(INP,\"{src}.VAL NPP\") \
                 field(FTVL,\"{ftvl}\") field(NELM,\"3\")}}\n"
            );
        }
    }
    let (db, _) = IocBuilder::new()
        .db_string(&db, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    crate::calink_ioc::connect(&db).await;
    db
}

/// One cycle, to its end: seq's comes in a callback. A cycle whose link read
/// failed answers with that status, which its alarm shows too.
async fn process(db: &PvDatabase, rec: &str) {
    let _ = db.process_record(rec).await;
    until(rec, || number(db, &format!("{rec}.PACT")) == 0.0).await;
}

async fn until(what: &str, mut done: impl FnMut() -> bool) {
    let deadline = deadline_from_now(fact_budget::FACT_BUDGET);
    while !done() {
        assert!(Instant::now() < deadline, "{what}");
        sleep(Duration::from_millis(2)).await;
    }
}

fn number(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

fn numbers(db: &PvDatabase, pv: &str) -> Vec<f64> {
    match db.get_pv(pv).unwrap() {
        EpicsValue::LongArray(a) => a.iter().map(|&v| v.into()).collect(),
        EpicsValue::CharArray(a) => a.iter().map(|&v| v.into()).collect(),
        EpicsValue::DoubleArray(a) => a.to_vec(),
        v => panic!("{pv}: {v:?}"),
    }
}

fn alarm(db: &PvDatabase, rec: &str) -> (u16, AlarmSeverity) {
    let r = db.get_record(rec).unwrap();
    let i = r.read();
    (i.common.stat, i.common.sevr)
}

const NO_ALARM: (u16, AlarmSeverity) = (0, AlarmSeverity::NoAlarm);
const LINK: (u16, AlarmSeverity) = (LINK_ALARM, AlarmSeverity::Invalid);
const DISABLED: (u16, AlarmSeverity) = (DISABLE_ALARM, AlarmSeverity::NoAlarm);

/// What `src` gives each scalar reader, and each array one: its elements.
async fn check(
    db: &PvDatabase,
    src: &str,
    (value, scalar_alarm): (f64, (u16, AlarmSeverity)),
    (elements, array_alarm): (&[f64], (u16, AlarmSeverity)),
) {
    for (rtyp, link, _, field) in SCALAR {
        let rec = format!("{src}:{rtyp}");
        process(db, &rec).await;
        let want = if *link == "SDIS" && value == 7.0 {
            DISABLED
        } else {
            scalar_alarm
        };
        let pv = format!("{rec}.{field}");
        assert_eq!((number(db, &pv), alarm(db, &rec)), (value, want), "{pv}");
    }
    for (_, ftvl) in ARRAY {
        let rec = format!("{src}:{ftvl}");
        process(db, &rec).await;
        assert_eq!(
            (numbers(db, &rec).as_slice(), alarm(db, &rec)),
            (elements, array_alarm),
            "{rec}"
        );
    }
}

async fn put(db: &PvDatabase, pv: &str, text: &str) {
    db.put_pv(pv, EpicsValue::String(text.into()))
        .await
        .unwrap();
}

#[epics_macros_rs::epics_test]
async fn digits_give_their_number() {
    let db = build(
        r#"record(lso,"O"){} record(lsi,"I"){} record(printf,"P"){field(FMT,"7")}"#,
        &["O", "I", "P"],
    )
    .await;
    put(&db, "O.VAL", "7").await;
    put(&db, "I.VAL", "7").await;
    process(&db, "P").await;
    for src in ["O", "I", "P"] {
        check(&db, src, (7.0, NO_ALARM), (&[7.0], NO_ALARM)).await;
    }
}

#[epics_macros_rs::epics_test]
async fn an_empty_text_gives_zero() {
    let db = build(
        r#"record(lso,"O"){} record(lsi,"I"){} record(printf,"P"){}"#,
        &["O", "I", "P"],
    )
    .await;
    put(&db, "O.VAL", "").await;
    put(&db, "I.VAL", "").await;
    process(&db, "P").await;
    for src in ["O", "I", "P"] {
        check(&db, src, (0.0, NO_ALARM), (&[0.0], NO_ALARM)).await;
    }
}

#[epics_macros_rs::epics_test]
async fn a_text_that_is_no_number_fails_the_read() {
    let db = build(
        r#"record(lso,"O"){} record(lsi,"I"){} record(printf,"P"){field(FMT,"abc")}"#,
        &["O", "I", "P"],
    )
    .await;
    put(&db, "O.VAL", "abc").await;
    put(&db, "I.VAL", "abc").await;
    process(&db, "P").await;
    for src in ["O", "I", "P"] {
        check(&db, src, (5.0, LINK), (&[], LINK)).await;
    }
}

#[epics_macros_rs::epics_test]
async fn an_unwritten_one_has_no_array_element_and_only_printf_no_scalar() {
    let db = build(
        r#"record(lso,"O"){} record(lsi,"I"){} record(printf,"P"){}"#,
        &["O", "I", "P"],
    )
    .await;
    for src in ["O", "I"] {
        check(&db, src, (0.0, NO_ALARM), (&[], NO_ALARM)).await;
    }
    check(&db, "P", (5.0, LINK), (&[], NO_ALARM)).await;
}

/// `VAL$` is a `DBF_CHAR` array, whose first element is a number already.
#[epics_macros_rs::epics_test]
async fn the_characters_and_the_text_are_read_as_before() {
    let db = build(
        r#"record(lso,"O"){field(SIZV,"60")}
           record(ai,"CHARS"){field(INP,"O.VAL$ NPP")}
           record(stringin,"TEXT"){field(INP,"O.VAL NPP")}
           record(printf,"LONG"){field(FMT,"%ls") field(INP0,"O.VAL NPP") field(SIZV,"60")}
           record(ai,"CP"){field(INP,"O.VAL CP")}"#,
        &[],
    )
    .await;
    db.put_record_field_from_ca("O", "VAL", EpicsValue::String("7".into()))
        .await
        .unwrap();
    process(&db, "CHARS").await;
    assert_eq!(number(&db, "CHARS"), 55.0);

    until("CP", || number(&db, "CP") == 7.0).await;

    let long = "7 and what follows it, past the forty characters\0";
    put(&db, "O.VAL", long.trim_end_matches('\0')).await;
    process(&db, "TEXT").await;
    assert_eq!(
        db.get_pv("TEXT").unwrap(),
        EpicsValue::String(long[..39].into())
    );
    process(&db, "LONG").await;
    assert_eq!(
        db.get_pv("LONG").unwrap(),
        EpicsValue::CharArray(long.as_bytes().to_vec().into())
    );
}
