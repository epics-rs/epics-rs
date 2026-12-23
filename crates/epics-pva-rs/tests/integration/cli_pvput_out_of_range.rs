//! `pvput-rs` refuses a number the PV's type cannot hold, as pvAccessCPP
//! `pvput` does, and sends nothing; one it holds is stored however spelled.
#![cfg(all(feature = "client", tokio_backend))]

use std::ffi::OsString;
use std::sync::Arc;

use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};

use super::cli_trailing_values::pvput;

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn only_a_number_the_type_holds_is_stored() {
    let desc = FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![
            ("value".to_string(), FieldDesc::Scalar(ScalarType::Short)),
            (
                "array".to_string(),
                FieldDesc::ScalarArray(ScalarType::Short),
            ),
        ]
        .into(),
    };
    let mut held = PvStructure::new("");
    held.fields = vec![
        ("value".to_string(), PvField::Scalar(ScalarValue::Short(7))),
        (
            "array".to_string(),
            PvField::ScalarArray(vec![ScalarValue::Short(7)]),
        ),
    ];
    let held = PvField::Structure(held);
    let pv = SharedPV::build_mailbox();
    pv.open(desc, held.clone()).unwrap();
    let source = SharedSource::new();
    source.add("RANGE:S", pv.clone());
    let server = PvaServer::isolated(Arc::new(source)).expect("isolated test server must start");

    let budget = fact_budget::FACT_BUDGET.as_secs().to_string();
    let put = async |value: &str| {
        let args = ["-w", &budget, "RANGE:S", value].map(OsString::from);
        pvput(server.tcp_addr(), args.into()).await
    };
    for (value, why) in [
        ("40000", "Too large to represent"),
        ("value=40000", "Too large to represent"),
        ("array=[40000]", "Too large to represent"),
        (r#"{"value":40000}"#, "Too large to represent"),
        (r#"{"array":[1.5]}"#, "Extraneous characters"),
    ] {
        let refused = format!("error: invalid value: parseToPOD: {why}\n");
        assert_eq!(put(value).await, (String::new(), refused, 1), "{value}");
        assert_eq!(pv.current(), Some(held.clone()), "pvput {value}");
    }
    for (value, n) in [
        ("1e1", 10),
        ("value=11.0", 11),
        (r#"{"value":"12.0"}"#, 12),
        ("value=true", 1),
        ("array=[1.3e1]", 13),
        ("array=['14']", 14),
        (r#"{"array":[1.5e1]}"#, 15),
    ] {
        let (_, stderr, code) = put(value).await;
        assert_eq!((stderr.as_str(), code), ("", 0), "pvput {value}");
        let field = usize::from(value.contains("array"));
        let Some(PvField::Structure(now)) = pv.current() else {
            panic!("expected Structure")
        };
        let stored = match &now.fields[field].1 {
            PvField::Scalar(v) => vec![v.clone()],
            PvField::ScalarArray(vs) => vs.clone(),
            PvField::ScalarArrayTyped(vs) => vs.to_scalar_values(),
            other => panic!("{other:?}"),
        };
        assert_eq!(stored, [ScalarValue::Short(n)], "pvput {value}");
    }
}
