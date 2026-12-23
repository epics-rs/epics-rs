//! `putCharString`/`putUcharString` (`dbConvert.c:1271`, `:1306`) write one
//! decimal string per element of the request, whoever sends it. The text form
//! of a `DBF_STRING` field is its `$` name. Values measured on softIoc R7.0.10.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

/// Each target's record, field and capacity.
const TARGETS: [(&str, &str, usize); 9] = [
    ("W4", "VAL", 4),
    ("W1", "VAL", 1),
    ("I4", "VAL", 4),
    ("O4", "VAL", 4),
    ("U4", "VAL", 4),
    ("S4", "A", 4),
    ("S1", "A", 1),
    ("S4", "VALA", 4),
    ("S1", "VALA", 1),
];

const DB: &str = r#"
record(waveform, "W4") { field(FTVL, "STRING") field(NELM, "4") }
record(waveform, "W1") { field(FTVL, "STRING") field(NELM, "1") }
record(aai, "I4") { field(FTVL, "STRING") field(NELM, "4") }
record(aao, "O4") { field(FTVL, "STRING") field(NELM, "4") }
record(subArray, "U4") { field(FTVL, "STRING") field(MALM, "4") field(NELM, "4") }
record(aSub, "S4") { field(FTA, "STRING") field(NOA, "4") field(FTVA, "STRING") field(NOVA, "4") }
record(aSub, "S1") { field(FTA, "STRING") field(NOA, "1") field(FTVA, "STRING") field(NOVA, "1") }
record(stringin, "SI") { }
record(stringout, "SO") { }
record(lsi, "LI") { field(SIZV, "40") }
record(lso, "LO") { field(SIZV, "40") }
"#;

async fn ioc() -> Arc<PvDatabase> {
    let mut db = DB.to_string();
    for (rec, field, _) in TARGETS {
        for (tag, ftvl) in [("C", "CHAR"), ("U", "UCHAR")] {
            db += &format!(
                "record(aao, \"{tag}{rec}{field}\") {{ field(FTVL, \"{ftvl}\") field(NELM, \"8\") \
                 field(OUT, \"{rec}.{field} NPP\") }}\n"
            );
        }
    }
    for (rec, field) in PLAIN {
        db += &format!(
            "record(aao, \"C{rec}{field}\") {{ field(FTVL, \"CHAR\") field(NELM, \"8\") \
             field(OUT, \"{rec}.{field} NPP\") }}\n\
             record(aao, \"T{rec}{field}\") {{ field(FTVL, \"CHAR\") field(NELM, \"8\") \
             field(OUT, \"{rec}.{field}$ NPP\") }}\n"
        );
    }
    IocBuilder::new()
        .db_string(&db, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap()
        .0
}

/// The fields of one string.
const PLAIN: [(&str, &str); 6] = [
    ("SI", "VAL"),
    ("SO", "VAL"),
    ("SO", "DESC"),
    ("W4", "DESC"),
    ("LI", "VAL"),
    ("LO", "VAL"),
];

fn texts(value: &EpicsValue) -> Vec<String> {
    match value {
        EpicsValue::StringArray(a) => a.iter().map(|s| s.as_str_lossy().into_owned()).collect(),
        EpicsValue::String(s) => vec![s.as_str_lossy().into_owned()],
        EpicsValue::CharArray(a) => {
            let end = a.iter().position(|&b| b == 0).unwrap_or(a.len());
            vec![String::from_utf8_lossy(&a[..end]).into_owned()]
        }
        other => panic!("no text: {other:?}"),
    }
}

async fn through_link(db: &PvDatabase, source: &str, value: EpicsValue) {
    db.put_record_field_from_ca_no_notify(source, "VAL", value)
        .await
        .unwrap();
    db.process_record_with_links(source, &mut ProcStack::new())
        .await
        .unwrap();
}

#[epics_macros_rs::epics_test]
async fn every_string_array_takes_one_number_per_element() {
    let db = ioc().await;
    let mut wrong = Vec::new();
    for (rec, field, capacity) in TARGETS {
        let pv = format!("{rec}.{field}");
        for sent in [&b"AB"[..], &[65, 0, 200], b"ABCDEF", b"", b"7"] {
            let signed = |b: &u8| (*b as i8).to_string();
            let chars = EpicsValue::CharArray(sent.to_vec().into());
            let uchars = EpicsValue::UCharArray(sent.to_vec().into());
            let want_c: Vec<_> = sent.iter().take(capacity).map(signed).collect();
            let want_u: Vec<_> = sent.iter().take(capacity).map(u8::to_string).collect();
            for (tag, value, want) in [("C", chars, want_c), ("U", uchars, want_u)] {
                through_link(&db, &format!("{tag}{rec}{field}"), value.clone()).await;
                let linked = texts(&db.get_pv(&pv).unwrap());
                db.put_record_field_from_ca_no_notify(
                    rec,
                    field,
                    EpicsValue::StringArray(vec!["old".into()].into()),
                )
                .await
                .unwrap();
                db.put_record_field_from_ca_no_notify(rec, field, value)
                    .await
                    .unwrap();
                let put = texts(&db.get_pv(&pv).unwrap());
                if linked != want || put != want {
                    wrong.push(format!("{pv} {tag}{sent:?}: link {linked:?}, put {put:?}"));
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// A field of one string takes the first char's number by its plain name and
/// the text by its `$` name.
#[epics_macros_rs::epics_test]
async fn a_field_of_one_string_takes_text_only_by_its_dollar_name() {
    let db = ioc().await;
    for (rec, field) in PLAIN {
        let pv = format!("{rec}.{field}");
        let chars = || EpicsValue::CharArray(b"AB\0".to_vec().into());
        for (tag, view, want) in [("T", "$", "AB"), ("C", "", "65")] {
            through_link(&db, &format!("{tag}{rec}{field}"), chars()).await;
            assert_eq!(texts(&db.get_pv(&pv).unwrap()), [want], "{pv}{view} link");
            db.put_record_field_from_ca_no_notify(rec, field, EpicsValue::String("old".into()))
                .await
                .unwrap();
            db.put_record_field_from_ca_no_notify(rec, &format!("{field}{view}"), chars())
                .await
                .unwrap();
            assert_eq!(texts(&db.get_pv(&pv).unwrap()), [want], "{pv}{view} put");
        }
        db.put_record_field_from_ca_no_notify(rec, field, EpicsValue::Char(65))
            .await
            .unwrap();
        assert_eq!(texts(&db.get_pv(&pv).unwrap()), ["65"], "{pv} one CHAR");
    }
}
