//! A text PUT (`pvput`) into a `value` that is a non-enum structure is
//! refused, as pvAccess `pvput` refuses it ("Don't know how to set field
//! .value", `pvtoolsSrc/pvput.cpp:205-207`) and pvxs `copyIn` of a string
//! into a structure throws `NoConvert` (`src/data.cpp:765`), instead of
//! sending that structure's other members at their defaults.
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
async fn a_text_put_into_a_structured_value_is_refused() {
    let inner = FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![
            ("value".to_string(), FieldDesc::Scalar(ScalarType::Int)),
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
            structure(vec![("value", int(7)), ("b", int(9))]),
        )]),
    )
    .unwrap();
    let source = SharedSource::new();
    source.add("TXT:S", pv.clone());
    let server = PvaServer::isolated(Arc::new(source)).expect("isolated test server must start");
    let client = server.client_config();

    let put = tokio::time::timeout(T, client.pvput("TXT:S", "1"))
        .await
        .expect("timeout");

    let now = pv.current().expect("open");
    let value = member(&now, "value");
    assert_eq!(
        member(value, "b"),
        &int(9),
        "a member the text names nothing of must keep the server's value"
    );
    assert!(
        put.is_err(),
        "C refuses a text value for a non-enum structure .value, got {put:?}"
    );
}

/// A text PUT to an NTEnum writes only `value.index`, as pvAccess `pvput`
/// does (`pvtoolsSrc/pvput.cpp:180-204`), leaving `choices` alone.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_text_put_to_an_ntenum_writes_only_its_index() {
    let nt = epics_pva_rs::nt::NTEnum::new().with_choices(["a", "b", "c"]);
    let pv = SharedPV::build_mailbox();
    pv.open(nt.build(), nt.create()).unwrap();
    let choices = member(member(&nt.create(), "value"), "choices").clone();
    let source = SharedSource::new();
    source.add("TXT:E", pv.clone());
    let server = PvaServer::isolated(Arc::new(source)).expect("isolated test server must start");
    let client = server.client_config();

    tokio::time::timeout(T, client.pvput("TXT:E", "2"))
        .await
        .expect("timeout")
        .expect("put");

    let now = pv.current().expect("open");
    let value = member(&now, "value");
    assert_eq!(member(value, "index"), &int(2));
    assert_eq!(member(value, "choices"), &choices);
}
