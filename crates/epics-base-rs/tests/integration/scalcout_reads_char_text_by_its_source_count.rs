//! scalcout INAA..INLL read a CHAR or UCHAR source as text where the SOURCE
//! has more than one element (`sCalcoutRecord.c:912`, `nelm>1`), however many
//! it holds: `h` in a waveform of 16 is "h" and in a waveform of 1 is "104".
//! Every value below is the C IOC's, on the same db.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::error::CaError;
use epics_base_rs::server::database::{LinkRef, ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::scalcout::ScalcoutRecord;
use epics_base_rs::types::EpicsValue;

/// `(name, NELM, bytes, AA)`; no bytes is a waveform never written.
const CASES: [(&str, usize, &[u8], &str); 7] = [
    ("none", 16, b"", ""),
    ("one", 16, b"h", "h"),
    ("two", 16, b"hi", "hi"),
    ("tab", 16, b"\t", "\\t"),
    ("nul", 16, b"\0", ""),
    ("high", 16, b"\xc8", "\\xc8"),
    ("n1", 1, b"h", "104"),
];

fn text(db: &PvDatabase, pv: &str) -> String {
    match db.get_pv(pv).unwrap() {
        EpicsValue::String(s) => s.as_str_lossy().into_owned(),
        other => panic!("{pv} is {other:?}"),
    }
}

/// The CA link of `rec.INAA` has the bytes `want`.
async fn delivered(db: &PvDatabase, rec: &str, want: &[u8]) {
    let lset = db.link_set("ca").await.expect("the ca link set");
    let (.., link) = db
        .record_link_fields(rec)
        .into_iter()
        .find(|(f, ..)| f == "INAA")
        .unwrap();
    let link = link.external().expect("a CA link");
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    loop {
        let got = lset.get_cached_value(LinkRef::new(link.name, link.open));
        let same = match &got {
            Some(EpicsValue::CharArray(b) | EpicsValue::UCharArray(b)) => b[..] == *want,
            Some(EpicsValue::Char(b) | EpicsValue::UChar(b)) => [*b] == *want,
            _ => false,
        };
        if same {
            return;
        }
        assert!(
            Instant::now() < deadline,
            "{rec}.INAA delivers {want:?}, has {got:?}"
        );
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
}

/// Every case as a CHAR and a UCHAR waveform, read by a scalcout over `link`.
async fn ioc(link: &str) -> Arc<PvDatabase> {
    let mut text = String::new();
    for ftvl in ["CHAR", "UCHAR"] {
        for (name, nelm, ..) in CASES {
            text += &format!(
                r#"record(waveform, "{ftvl}{name}") {{ field(FTVL, "{ftvl}") field(NELM, "{nelm}") }}
                   record(scalcout, "r{ftvl}{name}") {{ field(INAA, "{ftvl}{name}{link}") field(CALC, "AA") }}
                "#
            );
        }
    }
    let (db, _h) = IocBuilder::new()
        .register_record_type("scalcout", || Box::new(ScalcoutRecord::default()))
        .db_string(&text, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.initialize_link_locality().await;
    db.setup_cp_links().await;
    db.scan_control().run();
    db.process_cp_links_on_connect().await;
    db.setup_external_link_opens().await;
    db
}

async fn check(link: &str) {
    let db = ioc(link).await;
    for ftvl in ["CHAR", "UCHAR"] {
        for (name, _, bytes, want) in CASES {
            let (source, reader) = (format!("{ftvl}{name}"), format!("r{ftvl}{name}"));
            if !bytes.is_empty() {
                db.put_record_field_from_ca(&source, "VAL", EpicsValue::CharArray(bytes.into()))
                    .await
                    .unwrap();
            }
            if !link.is_empty() {
                delivered(&db, &reader, bytes).await;
            }
            db.process_record_with_links(&reader, &mut ProcStack::new())
                .await
                .or_else(CaError::unless_process_status)
                .unwrap();
            for field in ["AA", "SVAL"] {
                let got = text(&db, &format!("{reader}.{field}"));
                assert_eq!(got, want, "{source}{link} in {field}");
            }
            assert_eq!(
                db.get_pv(format!("{reader}.SEVR")).unwrap().to_f64(),
                Some(0.0),
                "{source}{link}"
            );
        }
    }
}

#[epics_macros_rs::epics_test]
async fn over_a_db_link() {
    check("").await;
}

#[epics_macros_rs::epics_test]
async fn over_a_ca_link_of_the_same_ioc() {
    check(" CA").await;
}

/// The count is the source's own, before the link's filter: one element out
/// of sixteen is text.
#[epics_macros_rs::epics_test]
async fn one_element_picked_by_a_filter_is_text() {
    let (db, _h) = IocBuilder::new()
        .register_record_type("scalcout", || Box::new(ScalcoutRecord::default()))
        .db_string(
            r#"record(waveform, "W") { field(FTVL, "UCHAR") field(NELM, "16") }
               record(scalcout, "R") { field(INAA, "W.VAL{\"arr\":{\"s\":1,\"e\":1}}") field(CALC, "AA") }"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    db.put_record_field_from_ca("W", "VAL", EpicsValue::CharArray(b"hi".as_slice().into()))
        .await
        .unwrap();
    db.process_record_with_links("R", &mut ProcStack::new())
        .await
        .unwrap();
    assert_eq!(text(&db, "R.AA"), "i");
}
