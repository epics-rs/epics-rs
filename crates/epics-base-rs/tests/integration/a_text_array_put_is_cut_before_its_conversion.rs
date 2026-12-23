//! `dbPut` cuts the request to what the field holds and only then runs the
//! converter the field's type names (`dbAccess.c:1355-1367`): a text array
//! into a menu is its first label, and a text past the end of an array field
//! is never parsed. Every row is the compiled softIoc's answer.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::types::EpicsValue;

const DB: &str = r#"
record(ao, "M") { field(PRIO, "MEDIUM") field(DTYP, "Async Soft Channel") field(OMSL, "supervisory") }
record(bo, "B") { field(ZNAM, "HIGH") field(ONAM, "LOW") field(PRIO, "MEDIUM") }
record(compress, "C") { field(ALG, "N to 1 Low Value") field(NSAM, "2") }
record(waveform, "L1") { field(FTVL, "LONG") field(NELM, "1") }
record(waveform, "L2") { field(FTVL, "LONG") field(NELM, "2") }
record(waveform, "S2") { field(FTVL, "STRING") field(NELM, "2") }
record(aSub, "A") { field(FTA, "LONG") field(NOA, "1") field(FTB, "LONG") field(NOB, "2") }
"#;

async fn loaded() -> Arc<PvDatabase> {
    let (db, _) = IocBuilder::new()
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    db
}

fn texts(t: &[&str]) -> EpicsValue {
    EpicsValue::StringArray(t.iter().map(|s| (*s).into()).collect::<Vec<_>>().into())
}

fn index(db: &PvDatabase, pv: &str) -> Option<f64> {
    db.get_pv(pv).unwrap().to_f64()
}

/// `Some` is the index the put stores, `None` a refused put that keeps the
/// index before it. The second text never matters, a one-text array and a
/// scalar text take the same converter.
#[epics_macros_rs::epics_test]
async fn a_text_array_into_a_menu_is_its_first_label() {
    let db = loaded().await;
    let rows: &[(&str, &str, Option<f64>)] = &[
        ("M.PRIO", "HIGH", Some(2.0)),
        ("M.PRIO", "LOW", Some(0.0)),
        ("M.PRIO", "2", Some(2.0)),
        ("M.PRIO", "0x1", Some(1.0)),
        ("M.PRIO", "3", None),
        ("M.PRIO", "-1", None),
        ("M.PRIO", "1x", None),
        ("M.PRIO", "bogus", None),
        ("M.PRIO", "", None),
        // Not the record's own states, which name the same words.
        ("B.PRIO", "HIGH", Some(2.0)),
        ("B.PRIO", "LOW", Some(0.0)),
        ("M.OMSL", "closed_loop", Some(1.0)),
        ("M.OMSL", "2", None),
        ("C.ALG", "Average", Some(3.0)),
        ("C.ALG", "bogus", None),
        ("M.DTYP", "Raw Soft Channel", Some(1.0)),
        ("M.DTYP", "0", Some(0.0)),
        ("M.DTYP", "bogus", None),
        ("M.DTYP", "", None),
    ];
    for &(pv, first, stored) in rows {
        for request in [
            EpicsValue::String(first.into()),
            texts(&[first]),
            texts(&[first, "HIGH"]),
            texts(&[first, "bogus", "1"]),
        ] {
            let case = format!("{pv} {request:?}");
            let before = index(&db, pv);
            let put = db.put_pv(pv, request).await;
            assert_eq!(put.is_ok(), stored.is_some(), "{case}: {put:?}");
            assert_eq!(index(&db, pv), stored.or(before), "{case}");
        }
    }
}

/// A number needs no converter that can refuse it: the first element is the
/// index, in the menu or past it. An array of nothing stores nothing.
#[epics_macros_rs::epics_test]
async fn another_array_into_a_menu_is_its_first_element() {
    let db = loaded().await;
    for (pv, request, stored) in [
        ("M.PRIO", EpicsValue::CharArray(vec![2, 0].into()), 2.0),
        (
            "M.PRIO",
            EpicsValue::CharArray(vec![72, 73, 0].into()),
            72.0,
        ),
        (
            "M.PRIO",
            EpicsValue::DoubleArray(vec![1.7, 2.0].into()),
            1.0,
        ),
        ("M.PRIO", EpicsValue::CharArray(vec![].into()), 1.0),
        ("M.PRIO", texts(&[]), 1.0),
        ("M.DTYP", EpicsValue::CharArray(vec![1, 0].into()), 1.0),
        ("M.DTYP", texts(&[]), 1.0),
    ] {
        let case = format!("{pv} {request:?}");
        db.put_pv(pv, request).await.expect(&case);
        assert_eq!(index(&db, pv), Some(stored), "{case}");
    }
}

/// `None` keeps the array before it.
#[epics_macros_rs::epics_test]
async fn a_text_past_the_end_of_an_array_is_never_parsed() {
    let db = loaded().await;
    let longs = |v: &[i32]| Some(EpicsValue::LongArray(v.to_vec().into()));
    let rows: &[(&str, &[&str], Option<EpicsValue>)] = &[
        ("L1", &["7 s", "x"], longs(&[7])),
        ("L1", &["x", "7"], None),
        ("L2", &["7", "8"], longs(&[7, 8])),
        ("L2", &["9", "10", "x"], longs(&[9, 10])),
        ("L2", &["9", "x", "10"], None),
        ("L2", &["5"], longs(&[5])),
        ("S2", &["a", "b", "c"], Some(texts(&["a", "b"]))),
        ("A.B", &["3", "4", "x"], longs(&[3, 4])),
        ("A.B", &["3", "x", "4"], None),
        ("A.A", &["6", "x"], Some(EpicsValue::Long(6))),
    ];
    for (pv, request, stored) in rows {
        let case = format!("{pv} {request:?}");
        let before = db.get_pv(pv).unwrap();
        let put = db.put_pv(pv, texts(request)).await;
        assert_eq!(put.is_ok(), stored.is_some(), "{case}: {put:?}");
        assert_eq!(
            &db.get_pv(pv).unwrap(),
            stored.as_ref().unwrap_or(&before),
            "{case}"
        );
    }
}

/// `dbpf` hands a one-element field its text whole, JSON or not, and only a
/// longer one is parsed as JSON (`dbTest.c:413-429`).
#[epics_macros_rs::epics_test]
async fn dbpf_puts_one_text_by_the_same_converters() {
    let db = loaded().await;
    for (line, pv, stored) in [
        ("dbpf M.PRIO HIGH", "M.PRIO", 2.0),
        ("dbpf M.PRIO '[\"LOW\",\"HIGH\"]'", "M.PRIO", 2.0),
        ("dbpf M.DTYP \"Raw Soft Channel\"", "M.DTYP", 1.0),
        ("dbpf M.DTYP '[\"Soft Channel\"]'", "M.DTYP", 1.0),
        ("dbpf L1 \"7 s\"", "L1", 7.0),
        ("dbpf L1 \"[8]\"", "L1", 7.0),
    ] {
        let dir = tempfile::tempdir().unwrap();
        let script = dir.path().join("t.cmd");
        std::fs::write(&script, format!("{line}\n")).unwrap();
        let (db_of, bridge) = (
            db.clone(),
            epics_base_rs::runtime::task::BlockingBridge::capture(),
        );
        std::thread::spawn(move || {
            let _ = IocShell::new(db_of, bridge).execute_script(script.to_str().unwrap());
        })
        .join()
        .unwrap();
        let held = db.get_pv(pv).unwrap();
        let held = held.first_element().unwrap_or(held);
        assert_eq!(held.to_f64(), Some(stored), "{line}");
    }
}
