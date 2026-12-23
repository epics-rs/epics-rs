//! An NTEnum put whose index is outside `epicsEnum16` fails and leaves the
//! field alone, on a single channel and on a group member; every index the
//! field can hold is stored, named by a state or not.
#![cfg(all(feature = "qsrv-core", tokio_backend))]

use std::sync::Arc;

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_bridge_rs::error::BridgeError;
use epics_bridge_rs::qsrv::BridgeProvider;
use epics_bridge_rs::qsrv::provider::Channel;
use epics_pva_rs::pvdata::{PvField, PvStructure, ScalarValue};

const DB: &str = r#"
record(mbbo, "E:mb") { field(ZRST, "zero") field(ONST, "one") field(VAL, "1") }
record(ao, "E:ao") { field(OMSL, "closed_loop") }
"#;

const GROUPS: &str = r#"{
    "E:atom": { "+atomic": true, "m": { "+channel": "E:mb.VAL", "+type": "scalar", "+putorder": 0 } },
    "E:na": { "+atomic": false, "m": { "+channel": "E:mb.VAL", "+type": "scalar", "+putorder": 0 } },
    "E:plain": { "m": { "+channel": "E:mb.VAL", "+type": "plain", "+putorder": 0 } }
}"#;

fn nt_enum(index: i32) -> PvStructure {
    let mut value = PvStructure::new("enum_t");
    value.set("index", PvField::Scalar(ScalarValue::Int(index)));
    let mut nt = PvStructure::new("epics:nt/NTEnum:1.0");
    nt.set("value", PvField::Structure(value));
    nt
}

#[tokio::test]
async fn an_index_outside_the_field_is_refused_and_every_other_is_stored() {
    let (db, _) = IocBuilder::new()
        .db_string(DB, &Default::default())
        .unwrap()
        .build()
        .await
        .unwrap();
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(GROUPS).unwrap();

    let (state, menu): (&[u16], &[u16]) = (&[0, 65535, 1], &[0, 1]);
    for (name, field, held) in [
        ("E:mb", "E:mb", state),
        ("E:ao.OMSL", "E:ao.OMSL", menu),
        ("E:atom", "E:mb", state),
        ("E:na", "E:mb", state),
        ("E:plain", "E:mb", state),
    ] {
        let channel = provider
            .create_channel_for(name.as_bytes(), "u", "h")
            .await
            .unwrap();
        let put = |index| match name {
            "E:mb" | "E:ao.OMSL" => nt_enum(index),
            _ => {
                let mut group = PvStructure::new("structure");
                let member = match name {
                    "E:plain" => PvField::Scalar(ScalarValue::Int(index)),
                    _ => PvField::Structure(nt_enum(index)),
                };
                group.set("m", member);
                group
            }
        };
        let before = db.get_pv(field).unwrap();
        for index in [-1, 65536, i32::MIN, i32::MAX] {
            let refused = channel.put(&put(index)).await;
            assert!(
                matches!(refused, Err(BridgeError::PutRejected(_))),
                "{name} {index}: {refused:?}"
            );
            assert_eq!(db.get_pv(field).unwrap(), before, "{name} {index}");
        }
        for &index in held {
            channel.put(&put(index.into())).await.unwrap();
            let stored = db.get_pv(field).unwrap().to_f64();
            assert_eq!(stored, Some(index.into()), "{name} {index}");
        }
    }
}
