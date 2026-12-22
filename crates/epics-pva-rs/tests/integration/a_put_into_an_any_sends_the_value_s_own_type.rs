//! A PUT takes a value whose parts are not of the type declared for them, and
//! one of a type that names a member twice.
#![cfg(all(feature = "client", tokio_backend))]

use std::sync::Arc;

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::client_native::ops_v2::PutLeaf;
use epics_pva_rs::pvdata::encode::default_value_for;
use epics_pva_rs::pvdata::{
    FieldDesc, PvField, PvStructure, ScalarType, ScalarValue, TypedScalarArray, VariantValue,
};
use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;

const INT: FieldDesc = FieldDesc::Scalar(ScalarType::Int);

fn members<T>(m: Vec<(&str, T)>) -> Vec<(String, T)> {
    m.into_iter().map(|(n, t)| (n.to_string(), t)).collect()
}

fn structure(m: Vec<(&str, FieldDesc)>) -> FieldDesc {
    FieldDesc::Structure {
        struct_id: String::new(),
        fields: members(m).into(),
    }
}

fn rows_of(m: Vec<(&str, FieldDesc)>) -> FieldDesc {
    FieldDesc::StructureArray {
        struct_id: String::new(),
        fields: members(m).into(),
    }
}

fn row(m: Vec<(&str, PvField)>) -> PvStructure {
    PvStructure {
        struct_id: String::new(),
        fields: members(m),
    }
}

fn int(x: i32) -> PvField {
    PvField::Scalar(ScalarValue::Int(x))
}

fn any(desc: FieldDesc, value: PvField) -> PvField {
    PvField::Variant(Box::new(VariantValue {
        desc: Some(desc),
        value,
    }))
}

fn serve(desc: FieldDesc) -> (PvaServer, SharedPV, PvaClient) {
    let pv = SharedPV::build_mailbox();
    let initial = default_value_for(&desc);
    pv.open(desc, initial).unwrap();
    let source = SharedSource::new();
    source.add("PV", pv.clone());
    let server = PvaServer::isolated(Arc::new(source)).expect("isolated test server must start");
    let client = PvaClient::builder()
        .server_addr(server.tcp_addr())
        .timeout(FACT_BUDGET)
        .build();
    (server, pv, client)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn rows_with_a_bare_value_where_the_first_row_has_an_any() {
    let (_server, pv, client) = serve(structure(vec![("value", FieldDesc::Variant)]));
    let rows = PvField::StructureArray(vec![
        Some(row(vec![("x", any(INT, int(1)))])),
        Some(row(vec![("x", int(5))])),
    ]);
    client
        .pvput_pv_field("PV", &PvField::Structure(row(vec![("value", rows)])))
        .await
        .expect("PUT");
    let want = any(
        rows_of(vec![("x", FieldDesc::Variant)]),
        PvField::StructureArray(vec![
            Some(row(vec![("x", any(INT, int(1)))])),
            Some(row(vec![("x", any(INT, int(5)))])),
        ]),
    );
    assert_eq!(
        pv.current(),
        Some(PvField::Structure(row(vec![("value", want)])))
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_bare_value_declared_any() {
    let (_server, pv, client) = serve(structure(vec![("value", FieldDesc::Variant)]));
    let leaf = PutLeaf::Declared(FieldDesc::Variant, int(5));
    client
        .pvput_fields_typed("PV", &[("value".into(), leaf)], None)
        .await
        .expect("PUT");
    assert_eq!(
        pv.current(),
        Some(PvField::Structure(row(vec![("value", any(INT, int(5)))])))
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn what_was_read_from_a_type_that_names_a_member_twice() {
    let member = structure(vec![
        ("x", rows_of(vec![("a", FieldDesc::Variant)])),
        ("x", rows_of(vec![("a", INT)])),
        ("y", FieldDesc::ScalarArray(ScalarType::Int)),
    ]);
    let (_server, pv, client) = serve(structure(vec![(
        "value",
        FieldDesc::Union {
            struct_id: String::new(),
            variants: members(vec![("s", member)]),
        },
    )]));
    let held = |a: i32| {
        PvField::Structure(row(vec![(
            "value",
            PvField::Union {
                selector: 0,
                variant_name: "s".into(),
                value: Box::new(PvField::Structure(row(vec![
                    ("x", PvField::StructureArray(vec![])),
                    (
                        "x",
                        PvField::StructureArray(vec![Some(row(vec![("a", int(a))]))]),
                    ),
                    (
                        "y",
                        PvField::ScalarArrayTyped(TypedScalarArray::Int([].into())),
                    ),
                ]))),
            },
        )]))
    };
    pv.try_post(held(7));
    let read = client.pvget("PV").await.expect("GET");
    pv.try_post(held(8));
    client.pvput_pv_field("PV", &read).await.expect("PUT");
    assert_eq!(pv.current(), Some(held(7)));
}
