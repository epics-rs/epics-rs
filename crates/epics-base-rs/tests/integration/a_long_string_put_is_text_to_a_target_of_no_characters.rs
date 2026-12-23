//! C `dbPutLinkLS` (`dbLink.c:525-536`) asks the link for its type and puts
//! one `DBR_STRING` unless that is `DBF_CHAR` or `DBF_UCHAR`; a state link is
//! `DBF_SHORT` (`lnkState.c:128`), a calc link `DBF_DOUBLE`
//! (`lnkCalc.c:521`). Every expectation is softIoc R7.0.10's.

use std::sync::Arc;

use epics_base_rs::server::database::filters::sync::db_state_registry;
use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

const DB: &str = r#"
record(lso, "LS") { field(SIZV, "40") field(OUT, "{state:\"LT:S\"}") }
record(lso, "LN") { field(SIZV, "40") field(OUT, "{state:\"!LT:N\"}") }
record(lso, "LI") { field(SIZV, "40") field(SIMM, "YES") field(SIOL, "{state:\"LT:I\"}") }
record(printf, "P") { field(SIZV, "40") field(FMT, "%d") field(INP0, "0") field(OUT, "{state:\"LT:P\"}") }
record(aao, "AC") { field(FTVL, "CHAR") field(NELM, "4") field(OUT, "{state:\"LT:AC\"}") }
record(lso, "LC") { field(SIZV, "40") field(OUT, "{calc:{expr:\"VAL=21\", out:{state:\"LT:C\"}}}") }
record(lso, "LV") { field(SIZV, "40") field(OUT, "{calc:{out:{state:\"LT:V\"}}}") }
record(lso, "LM") { field(SIZV, "40") field(OUT, "{calc:{expr:\"VAL\", major:\"VAL=7\", out:{state:\"LT:M\"}}}") }
"#;

async fn build() -> Arc<PvDatabase> {
    IocBuilder::new()
        .db_string(DB, &std::collections::HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap()
        .0
}

/// Puts `value` to `rec`'s VAL, processes it, and answers its SEVR. A put that
/// fails is the process's status too.
async fn put(db: &PvDatabase, rec: &str, value: EpicsValue) -> f64 {
    db.put_pv(rec, value).await.unwrap();
    let _ = db
        .process_record_with_links(rec, &mut ProcStack::new())
        .await;
    db.get_pv(format!("{rec}.SEVR")).unwrap().to_f64().unwrap()
}

fn state(name: &str) -> bool {
    db_state_registry().get(name)
}

#[epics_macros_rs::epics_test]
async fn a_long_string_sets_a_state_unless_it_is_empty_or_zero() {
    let db = build().await;
    for (text, truth) in [("0", false), ("00", true), ("", false), ("false", true)] {
        for (rec, name, expect) in [
            ("LS", "LT:S", truth),
            ("LN", "LT:N", !truth),
            ("LI", "LT:I", truth),
        ] {
            db_state_registry().set(name, !expect);
            assert_eq!(put(&db, rec, EpicsValue::String(text.into())).await, 0.0);
            assert_eq!(state(name), expect, "{rec} put {text:?}");
        }
    }

    db_state_registry().set("LT:P", true);
    db.process_record_with_links("P", &mut ProcStack::new())
        .await
        .unwrap();
    assert!(!state("LT:P"), "printf's \"0\"");
}

/// A `DBF_CHAR` array is `DBR_CHAR` to every link: element 0, not its text.
#[epics_macros_rs::epics_test]
async fn a_char_array_sets_a_state_by_its_element_0() {
    let db = build().await;
    for (chars, expect) in [(b"0x", true), (b"\0x", false)] {
        put(&db, "AC", EpicsValue::CharArray(chars.to_vec().into())).await;
        assert_eq!(state("LT:AC"), expect, "{chars:?}");
    }
}

#[epics_macros_rs::epics_test]
async fn a_calc_link_takes_the_number_a_long_string_spells() {
    let db = build().await;
    for (rec, name, text, expect, sevr) in [
        ("LC", "LT:C", "21", true, 0.0),
        ("LC", "LT:C", "20", false, 0.0),
        ("LC", "LT:C", "0x15", true, 0.0),
        ("LV", "LT:V", "5", true, 0.0),
        ("LV", "LT:V", "0", false, 0.0),
        ("LV", "LT:V", "", false, 0.0),
        ("LM", "LT:M", "7", true, 2.0),
        ("LM", "LT:M", "5", true, 0.0),
    ] {
        db_state_registry().set(name, !expect);
        let raised = put(&db, rec, EpicsValue::String(text.into())).await;
        assert_eq!((state(name), raised), (expect, sevr), "{rec} put {text:?}");
    }

    db_state_registry().set("LT:V", true);
    let raised = put(&db, "LV", EpicsValue::String("abc".into())).await;
    assert_eq!((state("LT:V"), raised), (true, 3.0), "no number, no put");
}
