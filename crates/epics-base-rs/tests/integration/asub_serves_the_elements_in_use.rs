//! C `aSubRecord.c:508-519`: `A`..`U` and `VALA`..`VALU` hold their first
//! `NEx`/`NEVx` elements for every reader.

use crate::module_records;

use std::collections::HashMap;
use std::sync::{Arc, Mutex};

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{Record, Subroutine};
use epics_base_rs::types::{DbFieldType, EpicsValue};

const DB: &str = r#"
record(stringout, "SUB") { field(VAL, "sub") }
record(aSub, "IN")
{
    field(FTA, "DOUBLE") field(NOA, "4")
    field(FTB, "STRING") field(NOB, "3")
    field(SUBL, "SUB") field(LFLG, "READ")
}
record(waveform, "WF") { field(INP, "IN.A") field(FTVL, "DOUBLE") field(NELM, "6") }
record(ai, "AI") { field(INP, "IN.A") }
record(aSub, "NEXT")
{
    field(INPA, "IN.A") field(FTA, "DOUBLE") field(NOA, "4")
    field(INPB, "IN.A") field(FTB, "DOUBLE")
    field(INPC, "IN.B") field(FTC, "STRING")
}
record(aSub, "OUT")
{
    field(FTVA, "DOUBLE") field(NOVA, "4") field(OUTA, "TA")
    field(FTVB, "DOUBLE")
    field(SUBL, "SUB") field(LFLG, "READ")
}
record(waveform, "TA") { field(FTVL, "DOUBLE") field(NELM, "6") }
"#;

/// What the subroutine is to leave: `(field, value)` in order.
type Writes = Arc<Mutex<Vec<(&'static str, EpicsValue)>>>;
type Seen = Arc<Mutex<Vec<Option<EpicsValue>>>>;

async fn ioc() -> (Arc<PvDatabase>, Writes, Seen) {
    let writes = Writes::default();
    let seen = Seen::default();
    let sub = {
        let (writes, seen) = (writes.clone(), seen.clone());
        Subroutine::Plain(Box::new(move |rec: &mut dyn Record| {
            seen.lock().unwrap().push(rec.get_field("A"));
            for (field, value) in writes.lock().unwrap().iter() {
                rec.put_field(field, value.clone())?;
            }
            Ok(0)
        }))
    };
    let (db, _) = IocBuilder::new()
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.install_subroutine_registry(HashMap::from([("sub".to_string(), Arc::new(sub))]))
        .await;
    (db, writes, seen)
}

fn doubles(v: &[f64]) -> EpicsValue {
    EpicsValue::DoubleArray(v.to_vec().into())
}

fn strings(v: &[&str]) -> EpicsValue {
    EpicsValue::StringArray(v.iter().map(|s| (*s).into()).collect::<Vec<_>>().into())
}

fn get(db: &PvDatabase, pv: &str) -> EpicsValue {
    db.get_pv(pv).unwrap()
}

fn alarm(db: &PvDatabase, rec: &str) -> (u16, u16) {
    let rec = db.get_record(rec).unwrap();
    let rec = rec.read();
    (rec.common.sevr as u16, rec.common.stat)
}

#[epics_macros_rs::epics_test]
async fn an_input_serves_what_was_put_last() {
    let (db, _, _) = ioc().await;
    for (a, b) in [
        (&[1.0, 2.0, 3.0, 4.0][..], &["x", "y", "z"][..]),
        (&[7.0, 8.0], &["q"]),
        (&[], &[]),
        (&[5.0, 6.0, 7.0], &["r", "s"]),
        (&[9.0], &["t"]),
    ] {
        db.put_record_field_from_ca("IN", "A", doubles(a))
            .await
            .unwrap();
        db.put_record_field_from_ca("IN", "B", strings(b))
            .await
            .unwrap();
        assert_eq!(get(&db, "IN.A"), doubles(a));
        assert_eq!(get(&db, "IN.NEA"), EpicsValue::ULong(a.len() as u32));
        assert_eq!(get(&db, "IN.B"), strings(b));
        assert_eq!(get(&db, "IN.NEB"), EpicsValue::ULong(b.len() as u32));
    }
}

#[epics_macros_rs::epics_test]
async fn a_link_reads_an_emptied_input_as_empty() {
    let (db, _, _) = ioc().await;
    db.put_record_field_from_ca("IN", "A", doubles(&[1.0, 2.0]))
        .await
        .unwrap();
    db.put_record_field_from_ca("IN", "B", strings(&["x"]))
        .await
        .unwrap();
    for rec in ["WF", "AI", "NEXT"] {
        db.process_record(rec).await.unwrap();
    }
    assert_eq!(get(&db, "WF"), doubles(&[1.0, 2.0]));
    assert_eq!(get(&db, "AI"), EpicsValue::Double(1.0));
    assert_eq!(get(&db, "NEXT.A"), doubles(&[1.0, 2.0]));
    assert_eq!(get(&db, "NEXT.B"), EpicsValue::Double(1.0));

    db.put_record_field_from_ca("IN", "A", doubles(&[]))
        .await
        .unwrap();
    db.put_record_field_from_ca("IN", "B", strings(&[]))
        .await
        .unwrap();
    for rec in ["WF", "AI", "NEXT"] {
        let _ = db.process_record(rec).await;
    }
    assert_eq!(get(&db, "WF"), doubles(&[]));
    // `dbGet` of one element out of none is `S_db_onlyOne`.
    assert_eq!(get(&db, "AI"), EpicsValue::Double(1.0));
    assert_eq!(alarm(&db, "AI"), (3, 14));
    assert_eq!(get(&db, "NEXT.A"), doubles(&[]));
    // One element of capacity, none in use.
    for (field, count) in [("NEXT.B", "NEXT.NEB"), ("NEXT.C", "NEXT.NEC")] {
        assert_eq!(get(&db, field).count(), 0, "{field}");
        assert_eq!(get(&db, count), EpicsValue::ULong(0), "{count}");
    }
    assert_eq!(get(&db, "NEXT.B").db_field_type(), DbFieldType::Double);
    assert_eq!(get(&db, "NEXT.C").db_field_type(), DbFieldType::String);
    assert_eq!(alarm(&db, "NEXT"), (0, 0));

    // The emptied one-element channel takes the next put, text or number.
    db.put_record_field_from_ca("NEXT", "B", EpicsValue::Double(6.0))
        .await
        .unwrap();
    assert_eq!(get(&db, "NEXT.B"), EpicsValue::Double(6.0));
    db.process_record("NEXT").await.unwrap();
    assert_eq!(get(&db, "NEXT.B").count(), 0);
    db.put_record_field_from_ca("NEXT", "B", EpicsValue::String("2.5".into()))
        .await
        .unwrap();
    assert_eq!(get(&db, "NEXT.B"), EpicsValue::Double(2.5));
    assert_eq!(get(&db, "NEXT.NEB"), EpicsValue::ULong(1));
}

#[epics_macros_rs::epics_test]
async fn a_subroutine_sees_the_elements_in_use() {
    let (db, _, seen) = ioc().await;
    for a in [&[1.0, 2.0, 3.0, 4.0][..], &[7.0, 8.0], &[]] {
        db.put_record_field_from_ca("IN", "A", doubles(a))
            .await
            .unwrap();
        db.process_record("IN").await.unwrap();
        assert_eq!(seen.lock().unwrap().last(), Some(&Some(doubles(a))));
    }
}

#[epics_macros_rs::epics_test]
async fn an_output_serves_what_the_subroutine_left() {
    let (db, writes, _) = ioc().await;
    for (left, a, b) in [
        (
            vec![
                ("VALA", doubles(&[1.0, 2.0, 3.0, 4.0])),
                ("VALB", EpicsValue::Double(5.0)),
            ],
            &[1.0, 2.0, 3.0, 4.0][..],
            EpicsValue::Double(5.0),
        ),
        (
            vec![("NEVA", EpicsValue::ULong(2))],
            &[1.0, 2.0],
            EpicsValue::Double(5.0),
        ),
        (
            vec![("NEVA", EpicsValue::ULong(1))],
            &[1.0],
            EpicsValue::Double(5.0),
        ),
        (
            vec![
                ("NEVA", EpicsValue::ULong(0)),
                ("NEVB", EpicsValue::ULong(0)),
            ],
            &[],
            doubles(&[]),
        ),
        (
            vec![("VALA", doubles(&[8.0])), ("VALB", doubles(&[6.0]))],
            &[8.0],
            EpicsValue::Double(6.0),
        ),
        (
            vec![("VALA", doubles(&[])), ("VALB", doubles(&[]))],
            &[],
            doubles(&[]),
        ),
    ] {
        *writes.lock().unwrap() = left;
        db.process_record("OUT").await.unwrap();
        assert_eq!(get(&db, "OUT.VALA"), doubles(a));
        assert_eq!(get(&db, "OUT.NEVA"), EpicsValue::ULong(a.len() as u32));
        assert_eq!(get(&db, "TA"), doubles(a));
        assert_eq!(get(&db, "TA.NORD"), EpicsValue::ULong(a.len() as u32));
        assert_eq!(get(&db, "OUT.VALB"), b);
        assert_eq!(get(&db, "OUT.NEVB"), EpicsValue::ULong(b.count()));
    }
}

const EMPTY_PUTS: &str = r#"
record(aSub, "ONE")
{
    field(FTA, "DOUBLE") field(FTB, "STRING") field(FTU, "CHAR")
    field(FTVA, "DOUBLE") field(FTVB, "STRING") field(FTVU, "LONG")
}
record(aSub, "TWO")
{
    field(FTA, "DOUBLE") field(NOA, "2") field(FTB, "STRING") field(NOB, "2")
    field(FTU, "CHAR") field(NOU, "2")
    field(FTVA, "DOUBLE") field(NOVA, "2") field(FTVB, "STRING") field(NOVB, "2")
    field(FTVU, "LONG") field(NOVU, "2")
}
record(waveform, "E0") { field(FTVL, "DOUBLE") field(NELM, "4") }
record(aao, "XA")
{
    field(FTVL, "DOUBLE") field(NELM, "4")
    field(OMSL, "closed_loop") field(DOL, "E0") field(OUT, "ONE.A")
}
record(aao, "XVA")
{
    field(FTVL, "DOUBLE") field(NELM, "4")
    field(OMSL, "closed_loop") field(DOL, "E0") field(OUT, "ONE.VALA")
}
record(mbbo, "MO") { field(ONST, "1") field(ONVL, "7") }
record(mbbi, "MI") { field(ONST, "1") field(ONVL, "7") }
record(scalcout, "SC") { field(CALC, "0") }
record(lsi, "LI") { field(SIZV, "40") }
record(lso, "LO") { field(SIZV, "40") }
"#;

async fn empty_puts_ioc() -> Arc<PvDatabase> {
    let scalcout = module_records::factories().remove("scalcout").unwrap();
    let (db, _) = IocBuilder::new()
        .register_record_type("scalcout", scalcout)
        .db_string(EMPTY_PUTS, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db
}

/// C `put_array_info` (`aSubRecord.c:531-541`) sets `NEx`/`NEVx` from a put of
/// no elements whatever `NOx`/`NOVx` is.
#[epics_macros_rs::epics_test]
async fn an_empty_put_empties_a_channel_of_any_capacity() {
    let db = empty_puts_ioc().await;
    for rec in ["ONE", "TWO"] {
        for (channel, count) in [
            ("A", "NEA"),
            ("B", "NEB"),
            ("U", "NEU"),
            ("VALA", "NEVA"),
            ("VALB", "NEVB"),
            ("VALU", "NEVU"),
        ] {
            let (channel, count) = (format!("{rec}.{channel}"), format!("{rec}.{count}"));
            let field = channel.split_once('.').unwrap().1;
            let ty = get(&db, &channel).db_field_type();
            for text in ["7", "5"] {
                db.put_record_field_from_ca(rec, field, EpicsValue::String(text.into()))
                    .await
                    .unwrap();
                assert_eq!(get(&db, &channel).count(), 1, "{channel}");
                assert_eq!(get(&db, &count), EpicsValue::ULong(1), "{count}");
                for empty in [
                    doubles(&[]),
                    EpicsValue::CharArray(vec![].into()),
                    EpicsValue::UCharArray(vec![].into()),
                    EpicsValue::LongArray(vec![].into()),
                    EpicsValue::StringArray(vec![].into()),
                ] {
                    db.put_record_field_from_ca(rec, field, empty)
                        .await
                        .unwrap();
                    assert_eq!(get(&db, &channel).count(), 0, "{channel}");
                    assert_eq!(get(&db, &channel).db_field_type(), ty, "{channel}");
                    assert_eq!(get(&db, &count), EpicsValue::ULong(0), "{count}");
                }
            }
        }
    }
}

/// The `$` view of a `STRING` channel is the same `SPC_DBADDR` address.
#[epics_macros_rs::epics_test]
async fn an_empty_dollar_put_empties_a_string_channel_of_any_capacity() {
    let db = empty_puts_ioc().await;
    for rec in ["ONE", "TWO"] {
        for (field, count) in [("B", "NEB"), ("VALB", "NEVB")] {
            let (channel, count) = (format!("{rec}.{field}"), format!("{rec}.{count}"));
            for empty in [
                EpicsValue::CharArray(vec![].into()),
                doubles(&[]),
                EpicsValue::StringArray(vec![].into()),
            ] {
                db.put_record_field_from_ca(rec, field, EpicsValue::String("7".into()))
                    .await
                    .unwrap();
                assert_eq!(get(&db, &channel).count(), 1, "{channel}");
                db.put_record_field_from_ca(rec, &format!("{field}$"), empty)
                    .await
                    .unwrap();
                assert_eq!(get(&db, &channel).count(), 0, "{channel}");
                assert_eq!(get(&db, &channel).db_field_type(), DbFieldType::String);
                assert_eq!(get(&db, &count), EpicsValue::ULong(0), "{count}");
                let chars = db
                    .async_handle()
                    .db_get(format!("{channel}$"), DbFieldType::Char, 4, None)
                    .unwrap();
                assert_eq!(chars.value.count(), 0, "{channel}$");
            }
        }
    }
}

#[epics_macros_rs::epics_test]
async fn an_output_link_empties_a_one_element_channel() {
    let db = empty_puts_ioc().await;
    for (writer, field, count) in [("XA", "A", "ONE.NEA"), ("XVA", "VALA", "ONE.NEVA")] {
        let channel = format!("ONE.{field}");
        for v in [7.0, 5.0] {
            db.put_record_field_from_ca("ONE", field, EpicsValue::Double(v))
                .await
                .unwrap();
            assert_eq!(get(&db, &channel), EpicsValue::Double(v));
            db.process_record(writer).await.unwrap();
            assert_eq!(get(&db, &channel), doubles(&[]));
            assert_eq!(get(&db, count), EpicsValue::ULong(0));
        }
    }
}

/// `put_array_info` is NULL for these, or leaves a `DBF_STRING` view alone.
#[epics_macros_rs::epics_test]
async fn an_empty_put_leaves_a_field_without_a_count() {
    let db = empty_puts_ioc().await;
    for (rec, field) in [
        ("MO", "VAL"),
        ("MI", "VAL"),
        ("SC", "AA"),
        ("LI", "VAL"),
        ("LO", "VAL"),
    ] {
        let pv = format!("{rec}.{field}");
        let initial = get(&db, &pv);
        db.put_record_field_from_ca(rec, field, EpicsValue::String("1".into()))
            .await
            .unwrap();
        let before = get(&db, &pv);
        assert_ne!(before, initial, "{pv}");
        let _ = db.put_record_field_from_ca(rec, field, doubles(&[])).await;
        assert_eq!(get(&db, &pv), before, "{pv}");
    }
}
