//! A whole-value typed PUT of a structure (`pvput_pv_field`,
//! `pvput_typed`) sends only the members the structure holds, leaving the
//! rest of the server's value alone: pvxs's struct-to-struct `copyIn`
//! marks only the leaves it copies (`data.cpp:738-760`).
#![cfg(all(feature = "client", tokio_backend))]

use std::sync::Arc;
use std::time::Duration;

use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};

const T: Duration = Duration::from_secs(5);

fn int(v: i32) -> PvField {
    PvField::Scalar(ScalarValue::Int(v))
}

fn structure(fields: Vec<(&str, PvField)>) -> PvField {
    let mut s = PvStructure::new("");
    s.fields = fields
        .into_iter()
        .map(|(n, v)| (n.to_string(), v))
        .collect();
    PvField::Structure(s)
}

fn member<'a>(v: &'a PvField, name: &str) -> &'a PvField {
    match v {
        PvField::Structure(s) => s.get_field(name).unwrap_or_else(|| panic!("no {name}")),
        other => panic!("not a structure: {other:?}"),
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_typed_value_put_leaves_the_members_it_lacks_alone() {
    let inner = FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![
            ("a".to_string(), FieldDesc::Scalar(ScalarType::Int)),
            ("b".to_string(), FieldDesc::Scalar(ScalarType::Int)),
        ]
        .into(),
    };
    let desc = FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![("value".to_string(), inner)].into(),
    };
    let pv = SharedPV::build_mailbox();
    pv.open(
        desc,
        structure(vec![(
            "value",
            structure(vec![("a", int(7)), ("b", int(9))]),
        )]),
    )
    .unwrap();
    let source = SharedSource::new();
    source.add("TVP:S", pv.clone());
    let server = PvaServer::isolated(Arc::new(source)).expect("isolated test server must start");
    let client = server.client_config();

    let put = structure(vec![("value", structure(vec![("a", int(1))]))]);
    tokio::time::timeout(T, client.pvput_pv_field("TVP:S", &put))
        .await
        .expect("timeout")
        .expect("put");

    let now = pv.current().expect("open");
    let value = member(&now, "value");
    assert_eq!(member(value, "a"), &int(1), "the member the put holds");
    assert_eq!(
        member(value, "b"),
        &int(9),
        "a member the put's structure lacks must keep the server's value"
    );
}
