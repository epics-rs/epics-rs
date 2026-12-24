//! A text array through QSRV, on a single channel and on a group member,
//! takes `dbPut`'s order: cut to what the field holds, then converted by the
//! field's own converter (`dbAccess.c:1355-1367`).
#![cfg(feature = "qsrv-core")]

use std::sync::Arc;

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use epics_bridge_rs::qsrv::BridgeProvider;
use epics_bridge_rs::qsrv::provider::Channel;
use epics_pva_rs::pvdata::{PvField, PvStructure, ScalarValue};

const DB: &str = r#"
record(ao, "T:ao") { field(PRIO, "MEDIUM") field(DTYP, "Async Soft Channel") }
record(waveform, "T:l2") { field(FTVL, "LONG") field(NELM, "2") }
"#;

const GROUPS: &str = r#"{ "T:g": {
    "prio": { "+channel": "T:ao.PRIO", "+type": "plain", "+putorder": 0 },
    "dtyp": { "+channel": "T:ao.DTYP", "+type": "plain", "+putorder": 0 },
    "l2": { "+channel": "T:l2", "+type": "plain", "+putorder": 0 }
} }"#;

fn texts(t: &[&str]) -> PvField {
    PvField::ScalarArray(t.iter().map(|s| ScalarValue::String((*s).into())).collect())
}

fn numbers(held: EpicsValue) -> Vec<i32> {
    match held {
        EpicsValue::LongArray(a) => a.to_vec(),
        one => vec![one.to_f64().unwrap() as i32],
    }
}

#[epics_base_rs::epics_test]
async fn a_text_array_stores_what_the_field_holds() {
    let (db, _) = IocBuilder::new()
        .db_string(DB, &Default::default())
        .unwrap()
        .build()
        .await
        .unwrap();
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(GROUPS).unwrap();

    for (field, member, request, stored) in [
        ("T:ao.PRIO", "prio", &["HIGH", "bogus"][..], Some(vec![2])),
        ("T:ao.PRIO", "prio", &["bogus", "HIGH"], None),
        (
            "T:ao.DTYP",
            "dtyp",
            &["Raw Soft Channel", "x"],
            Some(vec![1]),
        ),
        ("T:ao.DTYP", "dtyp", &["bogus", "Soft Channel"], None),
        ("T:l2", "l2", &["7", "8", "x"], Some(vec![7, 8])),
        ("T:l2", "l2", &["7", "x"], None),
    ] {
        for group in [false, true] {
            let case = format!("{field} {request:?} group {group}");
            let mut put = PvStructure::new("");
            let name = if group {
                put.set(member, texts(request));
                "T:g"
            } else {
                put.set("value", texts(request));
                field
            };
            let before = numbers(db.get_pv(field).unwrap());
            let channel = provider
                .create_channel_for(name.as_bytes(), "u", "h")
                .await
                .unwrap();
            let status = channel.put(&put).await;
            assert_eq!(status.is_ok(), stored.is_some(), "{case}: {status:?}");
            let held = numbers(db.get_pv(field).unwrap());
            assert_eq!(&held, stored.as_ref().unwrap_or(&before), "{case}");
        }
    }
}
