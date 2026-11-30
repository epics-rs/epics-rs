//! B110: a string stored into a string field through `Value::assign`
//! loses the bytes that are not valid UTF-8 (each becomes U+FFFD), for a
//! scalar and for each element of a string array. pvxs copies the
//! `std::string` as is (data.cpp:599; an array of the same element type as
//! is, :646-648).
use epics_base_rs::types::PvString;
use epics_pva_rs::proto::BitSet;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue, Value};

fn one(desc: FieldDesc) -> FieldDesc {
    FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![("value".to_string(), desc)].into(),
    }
}

fn marked(desc: FieldDesc, field: PvField) -> Value {
    let mut st = PvStructure::new("");
    st.set("value", field);
    let mut v = Value::from_parts(one(desc), PvField::Structure(st), BitSet::new());
    v.mark("value").unwrap();
    v
}

/// The bytes of every string at `value`, scalar or array element.
fn bytes_at_value(v: &Value) -> Vec<Vec<u8>> {
    let PvField::Structure(st) = v.field() else {
        panic!("not a structure: {:?}", v.field());
    };
    let as_bytes = |sv: &ScalarValue| match sv {
        ScalarValue::String(s) => s.as_bytes().to_vec(),
        other => panic!("not a string: {other:?}"),
    };
    match st.get_field("value") {
        Some(PvField::Scalar(sv)) => vec![as_bytes(sv)],
        Some(PvField::ScalarArray(items)) => items.iter().map(as_bytes).collect(),
        Some(PvField::ScalarArrayTyped(arr)) => {
            arr.to_scalar_values().iter().map(as_bytes).collect()
        }
        other => panic!("unexpected value field: {other:?}"),
    }
}

#[test]
fn value_assign_copies_string_bytes_as_is() {
    let raw = vec![b'A', 0xff, b'B'];
    let s = || ScalarValue::String(PvString::from_bytes(raw.clone()));
    let cases = [
        (FieldDesc::Scalar(ScalarType::String), PvField::Scalar(s())),
        (
            FieldDesc::ScalarArray(ScalarType::String),
            PvField::ScalarArray(vec![s()]),
        ),
    ];
    let mut wrong = Vec::new();
    for (desc, field) in cases {
        let src = marked(desc.clone(), field);
        let mut dst = Value::create_from(one(desc.clone()));
        dst.assign(&src).unwrap();
        let got = bytes_at_value(&dst);
        if got != vec![raw.clone()] {
            wrong.push(format!("{desc:?}: {got:02x?}"));
        }
    }
    assert!(
        wrong.is_empty(),
        "assign changed the bytes {raw:02x?}: {wrong:?}"
    );
}
