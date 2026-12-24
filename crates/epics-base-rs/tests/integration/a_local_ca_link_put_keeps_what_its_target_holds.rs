//! A text put through a CA link the database serves itself never becomes a
//! `DBR_STRING`: the target takes it whole and cuts it to its own size, 39
//! bytes for a `DBF_STRING` field. C cuts it to 39 bytes for every target.

use std::collections::HashMap;
use std::time::{Duration, Instant};

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

const DB: &str = r#"
record(lso, "TO_LONG") { field(SIZV, "400") field(OUT, "LONG.VAL CA") }
record(lso, "TO_SHORT") { field(SIZV, "400") field(OUT, "SHORT.VAL CA") }
record(lso, "TO_STRING") { field(SIZV, "400") field(OUT, "STRING.VAL CA") }
record(lsi, "LONG") { field(SIZV, "400") }
record(lsi, "SHORT") { field(SIZV, "50") }
record(stringin, "STRING") {}
"#;

async fn until(what: &str, fact: impl Fn() -> bool) {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !fact() {
        assert!(Instant::now() < deadline, "{what}");
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
}

fn text(db: &PvDatabase, pv: &str) -> Vec<u8> {
    let mut bytes = match db.get_pv(pv).unwrap() {
        EpicsValue::String(s) => s.as_bytes().to_vec(),
        EpicsValue::CharArray(a) => a.to_vec(),
        other => panic!("{pv} is {other:?}"),
    };
    let end = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    bytes.truncate(end);
    bytes
}

#[epics_macros_rs::epics_test]
async fn a_local_target_cuts_a_text_to_its_own_size() {
    let ioc = IocBuilder::new()
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = ioc.database().clone();
    assert!(ioc.run().await);
    for (target, holds) in [("LONG", 399), ("SHORT", 49), ("STRING", 39)] {
        let source = format!("TO_{target}");
        let link = db.record_link_fields(&source);
        let link = link.iter().find(|(field, _, _)| *field == "OUT").unwrap();
        let link = link.2.external().expect("a CA link");
        until(&source, || db.external_link_metadata(link).is_some()).await;
        for (fill, len) in [(b'a', 39), (b'b', 40), (b'c', 60), (b'd', 300)] {
            let sent = vec![fill; len];
            db.put_pv(
                &format!("{source}.VAL$"),
                EpicsValue::CharArray(sent.clone().into()),
            )
            .await
            .unwrap();
            db.process_record(&source).await.unwrap();
            let want = &sent[..len.min(holds)];
            until(&format!("{len} bytes to {target}"), || {
                text(&db, target) == want
            })
            .await;
            let sevr = db.get_pv(format!("{source}.SEVR")).unwrap();
            assert_eq!(sevr.to_f64(), Some(0.0), "{source}");
        }
    }
}
