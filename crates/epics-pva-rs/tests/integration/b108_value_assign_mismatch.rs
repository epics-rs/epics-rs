//! B108: `Value::assign` returns Ok for a marked source leaf it cannot
//! convert and leaves the destination as it was. pvxs `copyIn` throws
//! NoConvert for each of these (data.cpp:552 via copyInScalar :525 and
//! util.cpp:809 for the text, :552 for the array, :659 for the scalar
//! into an array), and `Value::assign` rethrows it per field (:750-752).
use epics_pva_rs::proto::BitSet;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue, Value};

fn one(desc: FieldDesc) -> FieldDesc {
    FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![("value".to_string(), desc)].into(),
    }
}

/// A `Value` of shape `{ value }` holding `field`, with `value` marked.
fn marked(desc: FieldDesc, field: PvField) -> Value {
    let mut st = PvStructure::new("");
    st.set("value", field);
    let mut v = Value::from_parts(one(desc), PvField::Structure(st), BitSet::new());
    v.mark("value").unwrap();
    v
}

#[test]
fn value_assign_refuses_a_marked_leaf_it_cannot_convert() {
    let cases = [
        (
            "text that does not parse into int",
            marked(
                FieldDesc::Scalar(ScalarType::String),
                PvField::Scalar(ScalarValue::from("abc")),
            ),
            FieldDesc::Scalar(ScalarType::Int),
        ),
        (
            "double[] into int",
            marked(
                FieldDesc::ScalarArray(ScalarType::Double),
                PvField::ScalarArray(vec![ScalarValue::Double(1.5)]),
            ),
            FieldDesc::Scalar(ScalarType::Int),
        ),
        (
            "int into double[]",
            marked(
                FieldDesc::Scalar(ScalarType::Int),
                PvField::Scalar(ScalarValue::Int(7)),
            ),
            FieldDesc::ScalarArray(ScalarType::Double),
        ),
    ];
    let mut wrong = Vec::new();
    for (what, src, dst_desc) in &cases {
        let mut dst = Value::create_from(one(dst_desc.clone()));
        if dst.assign(src).is_ok() {
            wrong.push(format!(
                "{what}: Ok, value {:?}, marked {}",
                dst.field(),
                dst.is_marked("value")
            ));
        }
    }
    assert!(
        wrong.is_empty(),
        "Value::assign returned Ok where pvxs throws NoConvert: {wrong:#?}"
    );
}
