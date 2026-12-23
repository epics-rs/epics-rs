//! B116: `Value::assign` copies a union, an `any` or a compound array the
//! way pvxs `copyIn` does (data.cpp:609-769): a scalar or `any` into a
//! union, a union's selected member into an `any`, and compound-array
//! elements into an array of another element type or kind.
use epics_pva_rs::proto::BitSet;
use epics_pva_rs::pvdata::{
    FieldDesc, PvField, PvStructure, ScalarType, ScalarValue, UnionItem, Value, VariantValue,
};

fn one(desc: FieldDesc) -> FieldDesc {
    FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![("value".to_string(), desc)].into(),
    }
}

/// A `Value` of shape `{ value }` holding `field`, unmarked.
fn holding(desc: FieldDesc, field: PvField) -> Value {
    let mut st = PvStructure::new("");
    st.set("value", field);
    Value::from_parts(one(desc), PvField::Structure(st), BitSet::new())
}

/// A `Value` of shape `{ value }` holding `field`, with `value` marked.
fn marked(desc: FieldDesc, field: PvField) -> Value {
    let mut v = holding(desc, field);
    v.mark("value").unwrap();
    v
}

/// `value` of `dst` after it is assigned `src`.
fn assigned(mut dst: Value, src: &Value) -> PvField {
    dst.assign(src).unwrap();
    assert!(dst.is_marked("value"));
    dst.lookup("value").unwrap().clone()
}

fn scalar(t: ScalarType) -> FieldDesc {
    FieldDesc::Scalar(t)
}

fn union(variants: &[(&str, FieldDesc)]) -> FieldDesc {
    FieldDesc::Union {
        struct_id: String::new(),
        variants: variants
            .iter()
            .map(|(n, d)| (n.to_string(), d.clone()))
            .collect(),
    }
}

fn selected(i: i32, name: &str, value: PvField) -> PvField {
    PvField::Union {
        selector: i,
        variant_name: name.to_string(),
        value: Box::new(value),
    }
}

fn int(x: i32) -> PvField {
    PvField::Scalar(ScalarValue::Int(x))
}

fn double(x: f64) -> PvField {
    PvField::Scalar(ScalarValue::Double(x))
}

fn point_desc(x: ScalarType) -> Vec<(String, FieldDesc)> {
    vec![("x".to_string(), scalar(x))]
}

fn point(x: PvField) -> PvStructure {
    let mut s = PvStructure::new("pt");
    s.set("x", x);
    s
}

fn points(x: ScalarType) -> FieldDesc {
    FieldDesc::StructureArray {
        struct_id: "pt".into(),
        fields: point_desc(x).into(),
    }
}

#[test]
fn a_scalar_selects_the_first_union_member_it_converts_into() {
    let dst_desc = union(&[
        ("arr", FieldDesc::ScalarArray(ScalarType::Int)),
        ("d", scalar(ScalarType::Double)),
    ]);
    let src = marked(scalar(ScalarType::Int), int(7));
    assert_eq!(
        assigned(Value::create_from(one(dst_desc)), &src),
        selected(1, "d", double(7.0))
    );
}

#[test]
fn a_scalar_goes_into_the_union_member_already_selected() {
    let dst_desc = union(&[
        ("d", scalar(ScalarType::Double)),
        ("s", scalar(ScalarType::String)),
    ]);
    let dst = holding(
        dst_desc,
        selected(1, "s", PvField::Scalar(ScalarValue::from("old"))),
    );
    let src = marked(scalar(ScalarType::Int), int(7));
    assert_eq!(
        assigned(dst, &src),
        selected(1, "s", PvField::Scalar(ScalarValue::from("7")))
    );
}

#[test]
fn an_any_selects_the_union_member_of_its_type() {
    let dst_desc = union(&[
        ("i", scalar(ScalarType::Int)),
        ("d", scalar(ScalarType::Double)),
    ]);
    let src = marked(
        FieldDesc::Variant,
        PvField::Variant(Box::new(VariantValue {
            desc: Some(scalar(ScalarType::Double)),
            value: double(2.5),
        })),
    );
    assert_eq!(
        assigned(Value::create_from(one(dst_desc)), &src),
        selected(1, "d", double(2.5))
    );
}

#[test]
fn an_any_takes_the_member_a_union_holds() {
    let inner = union(&[("a", scalar(ScalarType::Int))]);
    let cases = [
        ("a scalar member", scalar(ScalarType::Double), double(2.5)),
        ("a union member", inner.clone(), selected(0, "a", int(3))),
        (
            "an empty array member",
            FieldDesc::ScalarArray(ScalarType::Double),
            PvField::ScalarArray(Vec::new()),
        ),
    ];
    let mut wrong = Vec::new();
    for (what, member_desc, member) in cases {
        let src_desc = union(&[("n", scalar(ScalarType::Int)), ("m", member_desc.clone())]);
        let src = marked(src_desc, selected(1, "m", member.clone()));
        let mut dst = Value::create_from(one(FieldDesc::Variant));
        let want = PvField::Variant(Box::new(VariantValue {
            desc: Some(member_desc),
            value: member,
        }));
        match dst.assign(&src) {
            Ok(()) if dst.lookup("value") == Some(&want) => {}
            got => wrong.push(format!("{what}: {got:?}, value {:?}", dst.lookup("value"))),
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

#[test]
fn a_structure_array_converts_into_a_union_array() {
    let dst_desc = FieldDesc::UnionArray {
        struct_id: String::new(),
        variants: vec![
            ("n".to_string(), scalar(ScalarType::Int)),
            (
                "p".to_string(),
                FieldDesc::Structure {
                    struct_id: "pt".into(),
                    fields: point_desc(ScalarType::Int).into(),
                },
            ),
        ],
    };
    let src = marked(
        points(ScalarType::Int),
        PvField::StructureArray(vec![Some(point(int(1))), None]),
    );
    assert_eq!(
        assigned(Value::create_from(one(dst_desc)), &src),
        PvField::UnionArray(vec![
            Some(UnionItem {
                selector: 1,
                variant_name: "p".into(),
                value: PvField::Structure(point(int(1))),
            }),
            None,
        ])
    );
}

#[test]
fn an_any_array_of_structures_converts_into_a_structure_array() {
    let src = marked(
        FieldDesc::VariantArray,
        PvField::VariantArray(vec![
            Some(VariantValue {
                desc: Some(FieldDesc::Structure {
                    struct_id: "pt".into(),
                    fields: point_desc(ScalarType::Int).into(),
                }),
                value: PvField::Structure(point(int(1))),
            }),
            None,
        ]),
    );
    assert_eq!(
        assigned(Value::create_from(one(points(ScalarType::Double))), &src),
        PvField::StructureArray(vec![Some(point(double(1.0))), None])
    );
}

#[test]
fn an_any_array_holds_a_compound_array_as_is() {
    let n = union(&[("n", scalar(ScalarType::Int))]);
    let FieldDesc::Union {
        struct_id,
        variants,
    } = n.clone()
    else {
        unreachable!()
    };
    let cases = [
        (
            "struct[]",
            marked(
                points(ScalarType::Int),
                PvField::StructureArray(vec![Some(point(int(1))), None]),
            ),
            vec![
                Some(VariantValue {
                    desc: Some(FieldDesc::Structure {
                        struct_id: "pt".into(),
                        fields: point_desc(ScalarType::Int).into(),
                    }),
                    value: PvField::Structure(point(int(1))),
                }),
                None,
            ],
        ),
        (
            "union[]",
            marked(
                FieldDesc::UnionArray {
                    struct_id,
                    variants,
                },
                PvField::UnionArray(vec![
                    Some(UnionItem {
                        selector: 0,
                        variant_name: "n".into(),
                        value: int(4),
                    }),
                    None,
                ]),
            ),
            vec![
                Some(VariantValue {
                    desc: Some(n),
                    value: selected(0, "n", int(4)),
                }),
                None,
            ],
        ),
    ];
    let mut wrong = Vec::new();
    for (what, src, want) in cases {
        let mut dst = Value::create_from(one(FieldDesc::VariantArray));
        let want = PvField::VariantArray(want);
        match dst.assign(&src) {
            Ok(()) if dst.lookup("value") == Some(&want) => {}
            got => wrong.push(format!("{what}: {got:?}, value {:?}", dst.lookup("value"))),
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

fn any(ty: ScalarType, x: PvField) -> PvField {
    PvField::Variant(Box::new(VariantValue {
        desc: Some(scalar(ty)),
        value: x,
    }))
}

fn structure(members: &[(&str, FieldDesc)]) -> FieldDesc {
    FieldDesc::Structure {
        struct_id: String::new(),
        fields: members
            .iter()
            .map(|(n, d)| (n.to_string(), d.clone()))
            .collect::<Vec<_>>()
            .into(),
    }
}

fn row(members: &[(&str, PvField)]) -> PvStructure {
    PvStructure {
        struct_id: String::new(),
        fields: members
            .iter()
            .map(|(n, v)| (n.to_string(), v.clone()))
            .collect(),
    }
}

/// `from_parts` takes a value its type does not describe. A bare value
/// declared `any` goes into an `any` as its own type.
#[test]
fn a_bare_value_declared_any_is_an_any_of_its_own_type() {
    let ints = PvField::ScalarArray(vec![ScalarValue::Int(5), ScalarValue::Int(6)]);
    for bare in [int(5), ints] {
        let src = marked(FieldDesc::Variant, bare.clone());
        let got = assigned(Value::create_from(one(FieldDesc::Variant)), &src);
        let PvField::Variant(held) = got else {
            panic!("not an any: {got:?}");
        };
        assert_eq!(held.desc, bare.wire_descriptor());
        assert_eq!(held.value, bare);
    }

    let rows = FieldDesc::StructureArray {
        struct_id: String::new(),
        fields: vec![("x".to_string(), FieldDesc::Variant)].into(),
    };
    let bare = PvField::StructureArray(vec![Some(row(&[("x", int(5))])), None]);
    let src = marked(rows.clone(), bare);
    assert_eq!(
        assigned(Value::create_from(one(rows)), &src),
        PvField::StructureArray(vec![
            Some(row(&[("x", any(ScalarType::Int, int(5)))])),
            None,
        ])
    );
}

/// The type of a peer may name a member twice: each member goes to the one
/// in its place.
#[test]
fn members_of_one_name_are_copied_in_place() {
    let member = structure(&[("x", FieldDesc::Variant), ("x", scalar(ScalarType::Int))]);
    let held = PvField::Structure(row(&[
        ("x", any(ScalarType::Double, double(1.5))),
        ("x", int(7)),
    ]));
    let u = selected(0, "s", held.clone());
    let src = marked(union(&[("s", member.clone())]), u.clone());
    let dst = Value::create_from(one(union(&[("s", member.clone())])));
    assert_eq!(assigned(dst, &src), u);
    assert_eq!(
        assigned(Value::create_from(one(FieldDesc::Variant)), &src),
        PvField::Variant(Box::new(VariantValue {
            desc: Some(member),
            value: held,
        }))
    );
}

/// A value of another type than declared is refused where it does not
/// convert, and the destination keeps what it held.
#[test]
fn a_value_with_no_place_is_refused() {
    let point = PvField::Structure(row(&[("x", int(5))]));
    let src = marked(scalar(ScalarType::Int), point);
    let mut dst = holding(scalar(ScalarType::Int), int(1));
    assert!(dst.assign(&src).is_err());
    assert_eq!(dst.lookup("value"), Some(&int(1)));
}
