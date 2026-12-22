//! pvxs `Value::copyIn` into a field.

use std::borrow::Cow;

use super::{Ty, copy_field};
use crate::pvdata::{FieldDesc, PvField, PvStructure, value_matches_descriptor};

/// pvxs `Value::copyIn` of `src`, of type `src_ty`, into a field of type
/// `dst`, not a structure, that holds `cur` (`data.cpp:544-729`): a union
/// holding a member takes a scalar or array into it (`:724-727`). `None` is
/// its `NoConvert`. A union, `any` or structure is copied in as the value
/// it holds ([`copy_field`]). An undeclared `src` is of type `dst` when it is
/// a value of it, else of the type its value names.
#[cfg(any(feature = "client", test))]
pub(crate) fn copy_in_field(
    dst: &FieldDesc,
    cur: Option<&PvField>,
    src_ty: Option<&FieldDesc>,
    src: &PvField,
) -> Option<PvField> {
    copied_in(dst, cur, src_ty, src).map(Cow::into_owned)
}

/// `copy_in_field`, borrowing `src` when it copies in as itself.
pub(crate) fn copied_in<'a>(
    dst: &FieldDesc,
    cur: Option<&PvField>,
    src_ty: Option<&FieldDesc>,
    src: &'a PvField,
) -> Option<Cow<'a, PvField>> {
    if src_ty.is_none_or(|t| t == dst) && copies_as_is(src, dst) {
        return Some(Cow::Borrowed(src));
    }
    // A scalar array is copied by its elements' type whatever it is
    // declared, so it is not walked for one.
    let ty = match (src_ty, dst) {
        (Some(_), _) => Ty::of(src_ty, src),
        (None, FieldDesc::ScalarArray(_)) => Ty::Own,
        (None, _) => match Ty::of(Some(dst), src) {
            ty @ Ty::Is(_) => ty,
            _ => Ty::Own,
        },
    };
    copy_field(dst, cur, ty, src).ok().map(Cow::Owned)
}

/// Whether `v`, of type `d`, copies into a field of type `d` as itself:
/// every member of its exact type in declared order.
fn copies_as_is(v: &PvField, d: &FieldDesc) -> bool {
    match (v, d) {
        (PvField::Scalar(sv), FieldDesc::Scalar(t)) => sv.scalar_type() == *t,
        // An empty one comes out untyped.
        (PvField::ScalarArrayTyped(a), FieldDesc::ScalarArray(t)) => {
            a.scalar_type() == *t && !a.is_empty()
        }
        (PvField::ScalarArray(items), FieldDesc::ScalarArray(t)) => {
            items.iter().all(|e| e.scalar_type() == *t)
        }
        (PvField::Structure(s), FieldDesc::Structure { struct_id, fields }) => {
            struct_as_is(s, struct_id, fields)
        }
        (PvField::StructureArray(items), FieldDesc::StructureArray { struct_id, fields }) => {
            items.iter().all(|it| {
                it.as_ref()
                    .is_none_or(|s| struct_as_is(s, struct_id, fields))
            })
        }
        (
            PvField::Union {
                selector,
                variant_name,
                value,
            },
            FieldDesc::Union { variants, .. },
        ) => union_as_is(variants, *selector, variant_name, value),
        (PvField::UnionArray(items), FieldDesc::UnionArray { variants, .. }) => {
            items.iter().all(|it| {
                it.as_ref()
                    .is_none_or(|u| union_as_is(variants, u.selector, &u.variant_name, &u.value))
            })
        }
        // An `any` with a type and no value comes out null, one with a
        // value and no type with that value's type.
        (PvField::Variant(vv), FieldDesc::Variant) => {
            vv.desc.is_some() != matches!(vv.value, PvField::Null)
                && value_matches_descriptor(v, d).is_ok()
        }
        (PvField::VariantArray(_), FieldDesc::VariantArray) => {
            value_matches_descriptor(v, d).is_ok()
        }
        _ => false,
    }
}

fn struct_as_is(s: &PvStructure, struct_id: &str, fields: &[(String, FieldDesc)]) -> bool {
    s.struct_id == struct_id
        && s.fields.len() == fields.len()
        && s.fields
            .iter()
            .zip(fields)
            .all(|((n, v), (m, d))| n == m && copies_as_is(v, d))
}

fn union_as_is(
    variants: &[(String, FieldDesc)],
    selector: i32,
    name: &str,
    value: &PvField,
) -> bool {
    match usize::try_from(selector) {
        Err(_) => name.is_empty() && matches!(value, PvField::Null),
        Ok(i) => variants
            .get(i)
            .is_some_and(|(n, d)| n == name && copies_as_is(value, d)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pvdata::{ScalarType, ScalarValue, UnionItem, VariantValue};

    fn pt(x: PvField) -> PvStructure {
        let mut s = PvStructure::new("pt");
        s.fields.push(("x".into(), x));
        s
    }

    fn pt_desc(x: ScalarType) -> FieldDesc {
        FieldDesc::Structure {
            struct_id: "pt".into(),
            fields: vec![("x".into(), FieldDesc::Scalar(x))].into(),
        }
    }

    fn int(x: i32) -> PvField {
        PvField::Scalar(ScalarValue::Int(x))
    }

    // Undeclared and not of the field's type, each element is typed by the
    // value it holds.
    #[test]
    fn copy_in_field_reselects_each_union_array_element_by_type() {
        let dst = FieldDesc::UnionArray {
            struct_id: String::new(),
            variants: vec![
                ("s".into(), FieldDesc::Scalar(ScalarType::String)),
                ("i".into(), FieldDesc::Scalar(ScalarType::Int)),
            ],
        };
        let item = |selector| {
            Some(UnionItem {
                selector,
                variant_name: "i".into(),
                value: int(5),
            })
        };
        let src = PvField::UnionArray(vec![item(0), None]);
        assert_eq!(
            copy_in_field(&dst, None, None, &src),
            Some(PvField::UnionArray(vec![item(1), None]))
        );
    }

    /// The member a union selected is the member written, whatever other
    /// members share its type; `any` carries no choice and takes the first.
    #[test]
    fn copy_in_field_writes_the_member_the_source_selected() {
        let double = |x| PvField::Scalar(ScalarValue::Double(x));
        let member = |n: &str, t| (n.to_string(), FieldDesc::Scalar(t));
        let temps = vec![
            member("celsius", ScalarType::Double),
            member("kelvin", ScalarType::Double),
            member("raw", ScalarType::Int),
        ];
        let turned = vec![
            member("kelvin", ScalarType::Double),
            member("celsius", ScalarType::Double),
        ];
        let kelvin = &turned[..1];
        let renamed = [member("k", ScalarType::Double)];
        let retyped = [
            member("raw", ScalarType::Double),
            member("kelvin", ScalarType::String),
        ];
        // The source's own type, its (selector, name, value), the members
        // written into, and the (selector, name, value) that arrives.
        type Pick<'a> = (i32, &'a str, PvField);
        type Members<'a> = &'a [(String, FieldDesc)];
        let cases: Vec<(&str, Option<Members>, Pick, Members, Option<Pick>)> = vec![
            (
                "of the op's type",
                None,
                (1, "kelvin", double(3.0)),
                &temps,
                Some((1, "kelvin", double(3.0))),
            ),
            (
                "unnamed",
                None,
                (1, "", double(3.0)),
                &temps,
                Some((1, "kelvin", double(3.0))),
            ),
            (
                "a stale name",
                None,
                (1, "celsius", double(3.0)),
                &temps,
                Some((1, "kelvin", double(3.0))),
            ),
            (
                "a value to convert",
                None,
                (1, "kelvin", int(3)),
                &temps,
                Some((1, "kelvin", double(3.0))),
            ),
            (
                "a value that does not convert",
                None,
                (2, "raw", PvField::Scalar(ScalarValue::String("x".into()))),
                &temps,
                None,
            ),
            (
                "past the last member",
                None,
                (3, "", double(3.0)),
                &temps,
                None,
            ),
            (
                "neither selected nor named",
                None,
                (1, "celsius", int(3)),
                &temps,
                None,
            ),
            (
                "another order, undeclared",
                None,
                (2, "kelvin", double(3.0)),
                &temps,
                Some((1, "kelvin", double(3.0))),
            ),
            (
                "another order",
                Some(&turned),
                (0, "kelvin", double(3.0)),
                &temps,
                Some((1, "kelvin", double(3.0))),
            ),
            (
                "fewer members",
                Some(&temps),
                (1, "kelvin", double(3.0)),
                kelvin,
                Some((0, "kelvin", double(3.0))),
            ),
            (
                "another name",
                Some(&temps),
                (1, "kelvin", double(3.0)),
                &renamed,
                Some((0, "k", double(3.0))),
            ),
            (
                "another type",
                Some(&temps),
                (1, "kelvin", double(3.5)),
                &retyped,
                Some((
                    1,
                    "kelvin",
                    PvField::Scalar(ScalarValue::String("3.5".into())),
                )),
            ),
        ];
        let mut wrong = Vec::new();
        for (what, own, (selector, name, value), into, want) in cases {
            let id = String::new;
            let union = |v: Members| FieldDesc::Union {
                struct_id: id(),
                variants: v.to_vec(),
            };
            let unions = |v: Members| FieldDesc::UnionArray {
                struct_id: id(),
                variants: v.to_vec(),
            };
            let one = |(selector, name, value): Pick| PvField::Union {
                selector,
                variant_name: name.into(),
                value: Box::new(value),
            };
            let many = |(selector, name, value): Pick| {
                PvField::UnionArray(vec![Some(UnionItem {
                    selector,
                    variant_name: name.into(),
                    value,
                })])
            };
            let pick = (selector, name, value);
            let got = copy_in_field(
                &union(into),
                None,
                own.map(union).as_ref(),
                &one(pick.clone()),
            );
            if got != want.clone().map(one) {
                wrong.push(format!("{what}: {got:?}"));
            }
            let got = copy_in_field(&unions(into), None, own.map(unions).as_ref(), &many(pick));
            // As the wire has it: the selector and the value.
            let sent = |f: PvField| match f {
                PvField::UnionArray(items) => items
                    .into_iter()
                    .map(|it| it.map(|u| (u.selector, u.value)))
                    .collect::<Vec<_>>(),
                other => panic!("{other:?}"),
            };
            if got.clone().map(sent) != want.map(|w| sent(many(w))) {
                wrong.push(format!("{what}, in a union[]: {got:?}"));
            }
        }
        // The first of a type goes to a value that selects none.
        let any = PvField::Variant(Box::new(VariantValue {
            desc: Some(FieldDesc::Scalar(ScalarType::Double)),
            value: double(3.0),
        }));
        let dst = FieldDesc::Union {
            struct_id: String::new(),
            variants: temps,
        };
        let got = copy_in_field(&dst, None, None, &any);
        if !matches!(got, Some(PvField::Union { selector: 0, .. })) {
            wrong.push(format!("an any: {got:?}"));
        }
        assert!(wrong.is_empty(), "{wrong:#?}");
    }

    #[test]
    fn copy_in_field_rebuilds_structure_array_elements_in_the_field_schema() {
        let dst = FieldDesc::StructureArray {
            struct_id: "pt".into(),
            fields: vec![
                ("x".into(), FieldDesc::Scalar(ScalarType::Double)),
                ("y".into(), FieldDesc::Scalar(ScalarType::Int)),
            ]
            .into(),
        };
        let src = PvField::StructureArray(vec![Some(pt(int(1))), None]);
        let mut want = pt(PvField::Scalar(ScalarValue::Double(1.0)));
        want.fields.push(("y".into(), int(0)));
        assert_eq!(
            copy_in_field(&dst, None, None, &src),
            Some(PvField::StructureArray(vec![Some(want), None]))
        );
    }

    #[test]
    fn copy_in_field_converts_compound_array_elements_across_kinds() {
        let structs = PvField::StructureArray(vec![Some(pt(int(1))), None]);
        let anys = PvField::VariantArray(vec![
            Some(VariantValue {
                desc: Some(pt_desc(ScalarType::Int)),
                value: PvField::Structure(pt(int(1))),
            }),
            None,
        ]);
        let unions = FieldDesc::UnionArray {
            struct_id: String::new(),
            variants: vec![
                ("n".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("p".into(), pt_desc(ScalarType::Int)),
            ],
        };
        let cases = [
            (
                "struct[] into union[]",
                unions,
                &structs,
                PvField::UnionArray(vec![
                    Some(UnionItem {
                        selector: 1,
                        variant_name: "p".into(),
                        value: PvField::Structure(pt(int(1))),
                    }),
                    None,
                ]),
            ),
            (
                "any[] into struct[]",
                FieldDesc::StructureArray {
                    struct_id: "pt".into(),
                    fields: vec![("x".into(), FieldDesc::Scalar(ScalarType::Long))].into(),
                },
                &anys,
                PvField::StructureArray(vec![
                    Some(pt(PvField::Scalar(ScalarValue::Long(1)))),
                    None,
                ]),
            ),
            (
                "struct[] into any[]",
                FieldDesc::VariantArray,
                &structs,
                anys.clone(),
            ),
        ];
        let mut wrong = Vec::new();
        for (what, dst, src, want) in &cases {
            let got = copy_in_field(dst, None, None, src);
            if got.as_ref() != Some(want) {
                wrong.push(format!("{what}: {got:?}"));
            }
        }
        assert!(wrong.is_empty(), "{wrong:#?}");
    }

    /// An `any` whose value does not convert to the type it declares is no
    /// value of either.
    #[test]
    fn copy_in_field_refuses_an_any_whose_value_is_not_of_its_type() {
        let any = VariantValue {
            desc: Some(FieldDesc::Scalar(ScalarType::Double)),
            value: PvField::Scalar(ScalarValue::String("abc".into())),
        };
        let one = PvField::Variant(Box::new(any.clone()));
        let many = PvField::VariantArray(vec![Some(any)]);
        let member = |t| vec![("m".to_string(), FieldDesc::Scalar(t))];
        for (src, dst) in [
            (&one, FieldDesc::Variant),
            (&one, FieldDesc::Scalar(ScalarType::String)),
            (
                &one,
                FieldDesc::Union {
                    struct_id: String::new(),
                    variants: member(ScalarType::Double),
                },
            ),
            (&many, FieldDesc::VariantArray),
            (
                &many,
                FieldDesc::UnionArray {
                    struct_id: String::new(),
                    variants: member(ScalarType::Double),
                },
            ),
        ] {
            assert_eq!(copy_in_field(&dst, None, None, src), None, "{dst}");
        }
        let double = |value| {
            PvField::Variant(Box::new(VariantValue {
                desc: Some(FieldDesc::Scalar(ScalarType::Double)),
                value,
            }))
        };
        assert_eq!(
            copy_in_field(&FieldDesc::Variant, None, None, &double(int(5))),
            Some(double(PvField::Scalar(ScalarValue::Double(5.0))))
        );
        let typed_null = Some(VariantValue {
            desc: Some(FieldDesc::Scalar(ScalarType::Double)),
            value: PvField::Null,
        });
        assert_eq!(
            copy_in_field(
                &FieldDesc::VariantArray,
                None,
                None,
                &PvField::VariantArray(vec![typed_null])
            ),
            Some(PvField::VariantArray(vec![None]))
        );
    }

    /// Of a declared type, a union's member is copied into an `any` as
    /// that type, which a nested union or an untyped empty array cannot
    /// name, and a union[] into an `any[]` as union-typed anys.
    #[test]
    fn copy_in_field_copies_by_the_declared_source_type() {
        let inner = FieldDesc::Union {
            struct_id: String::new(),
            variants: vec![("a".into(), FieldDesc::Scalar(ScalarType::Int))],
        };
        let strings = FieldDesc::ScalarArray(ScalarType::String);
        let variants = vec![
            ("u".to_string(), inner.clone()),
            ("s".to_string(), strings.clone()),
        ];
        let one = FieldDesc::Union {
            struct_id: String::new(),
            variants: variants.clone(),
        };
        let many = FieldDesc::UnionArray {
            struct_id: String::new(),
            variants,
        };
        let nested = PvField::Union {
            selector: 0,
            variant_name: "a".into(),
            value: Box::new(int(3)),
        };
        let empty = PvField::ScalarArray(Vec::new());
        let held = |selector: i32, name: &str, value: &PvField| PvField::Union {
            selector,
            variant_name: name.into(),
            value: Box::new(value.clone()),
        };
        let any = |desc: &FieldDesc, value: PvField| VariantValue {
            desc: Some(desc.clone()),
            value,
        };
        let cases = [
            (
                "a nested union into an any",
                FieldDesc::Variant,
                &one,
                held(0, "u", &nested),
                PvField::Variant(Box::new(any(&inner, nested.clone()))),
            ),
            (
                "an empty array into an any",
                FieldDesc::Variant,
                &one,
                held(1, "s", &empty),
                PvField::Variant(Box::new(any(&strings, empty.clone()))),
            ),
            (
                "union[] into any[]",
                FieldDesc::VariantArray,
                &many,
                PvField::UnionArray(vec![
                    Some(UnionItem {
                        selector: 0,
                        variant_name: "u".into(),
                        value: nested.clone(),
                    }),
                    None,
                ]),
                PvField::VariantArray(vec![Some(any(&one, held(0, "u", &nested))), None]),
            ),
        ];
        let mut wrong = Vec::new();
        for (what, dst, ty, src, want) in &cases {
            let got = copy_in_field(dst, None, Some(ty), src);
            if got.as_ref() != Some(want) {
                wrong.push(format!("{what}: {got:?}"));
            }
        }
        assert!(wrong.is_empty(), "{wrong:#?}");
    }

    /// What does not fit the member or field it is declared to be in is no
    /// value of it, in a single one as in an array of them.
    #[test]
    fn copy_in_field_refuses_a_value_not_of_its_declared_type() {
        let id = String::new;
        let member = || vec![("i".to_string(), FieldDesc::Scalar(ScalarType::Int))];
        let point = pt_desc(ScalarType::Int);
        let points = FieldDesc::StructureArray {
            struct_id: "pt".into(),
            fields: vec![("x".into(), FieldDesc::Scalar(ScalarType::Int))].into(),
        };
        let one = FieldDesc::Union {
            struct_id: id(),
            variants: member(),
        };
        let many = FieldDesc::UnionArray {
            struct_id: id(),
            variants: member(),
        };
        let union = |x: PvField| PvField::Union {
            selector: 0,
            variant_name: "i".into(),
            value: Box::new(x),
        };
        let unions = |x: PvField| {
            PvField::UnionArray(vec![Some(UnionItem {
                selector: 0,
                variant_name: "i".into(),
                value: x,
            })])
        };
        let structure = |x| PvField::Structure(pt(x));
        let structures = |x| PvField::StructureArray(vec![Some(pt(x))]);
        type Make<'a> = &'a dyn Fn(PvField) -> PvField;
        let (any, anys) = (FieldDesc::Variant, FieldDesc::VariantArray);
        let cases: [(&FieldDesc, &FieldDesc, Make); 8] = [
            (&one, &one, &union),
            (&many, &many, &unions),
            (&one, &any, &union),
            (&many, &anys, &unions),
            (&point, &any, &structure),
            (&points, &points, &structures),
            (&points, &anys, &structures),
            (&points, &any, &structures),
        ];
        let mut wrong = Vec::new();
        let abc = PvField::Scalar(ScalarValue::String("abc".into()));
        let seven = PvField::Scalar(ScalarValue::String("7".into()));
        for (ty, dst, make) in cases {
            let copied = |x: &PvField| copy_in_field(dst, None, Some(ty), &make(x.clone()));
            if let Some(got) = copied(&abc) {
                wrong.push(format!("{ty} into {dst}: {got:?}"));
            }
            if copied(&seven) != copied(&int(7)) || copied(&int(7)).is_none() {
                wrong.push(format!("{ty} into {dst}, to convert: {:?}", copied(&seven)));
            }
        }
        assert!(wrong.is_empty(), "{wrong:#?}");
    }

    /// A union member declares its own ids: what an `any` holds under others
    /// takes the member's at every depth, and an `any` in it keeps its own.
    #[test]
    fn copy_in_field_gives_a_union_member_the_ids_it_declares() {
        type Shape = (FieldDesc, PvField);
        let point = |id: &str| -> Shape {
            let mut s = pt(int(1));
            s.struct_id = id.into();
            let desc = FieldDesc::Structure {
                struct_id: id.into(),
                fields: vec![("x".into(), FieldDesc::Scalar(ScalarType::Int))].into(),
            };
            (desc, PvField::Structure(s))
        };
        let list = |id: &str| -> Shape {
            let (FieldDesc::Structure { struct_id, fields }, PvField::Structure(s)) = point(id)
            else {
                unreachable!()
            };
            let desc = FieldDesc::StructureArray { struct_id, fields };
            (desc, PvField::StructureArray(vec![Some(s), None]))
        };
        let union = |id: &str, (d, v): Shape| -> Shape {
            let desc = FieldDesc::Union {
                struct_id: id.into(),
                variants: vec![("m".into(), d)],
            };
            let value = PvField::Union {
                selector: 0,
                variant_name: "m".into(),
                value: Box::new(v),
            };
            (desc, value)
        };
        let unions = |id: &str, (d, value): Shape| -> Shape {
            let desc = FieldDesc::UnionArray {
                struct_id: id.into(),
                variants: vec![("m".into(), d)],
            };
            let item = UnionItem {
                selector: 0,
                variant_name: "m".into(),
                value,
            };
            (desc, PvField::UnionArray(vec![Some(item)]))
        };
        let any = |(d, value): Shape| VariantValue {
            desc: Some(d),
            value,
        };
        let all = |id: &str| -> Shape {
            let members = [
                ("point", point(id)),
                ("list", list(id)),
                ("union", union(id, list(id))),
                ("unions", unions(id, point(id))),
                (
                    "any",
                    (
                        FieldDesc::Variant,
                        PvField::Variant(Box::new(any(list("own")))),
                    ),
                ),
            ];
            let (mut fields, mut s) = (Vec::new(), PvStructure::new(id));
            for (name, (d, v)) in members {
                fields.push((name.to_string(), d));
                s.fields.push((name.into(), v));
            }
            let desc = FieldDesc::Structure {
                struct_id: id.into(),
                fields: fields.into(),
            };
            (desc, PvField::Structure(s))
        };
        let shapes: [&dyn Fn(&str) -> Shape; 6] = [
            &point,
            &list,
            &|id| union(id, list(id)),
            &|id| unions(id, union(id, list(id))),
            &|id| unions(id, point(id)),
            &all,
        ];
        let mut wrong = Vec::new();
        for shape in shapes {
            let (one, one_want) = union("dst", shape("dst"));
            let (many, many_want) = unions("dst", shape("dst"));
            let one_got = copy_in_field(
                &one,
                None,
                None,
                &PvField::Variant(Box::new(any(shape("src")))),
            );
            let many_got = copy_in_field(
                &many,
                None,
                None,
                &PvField::VariantArray(vec![Some(any(shape("src")))]),
            );
            for (dst, got, want) in [(one, one_got, one_want), (many, many_got, many_want)] {
                if got.as_ref() != Some(&want) {
                    wrong.push(format!("into {dst}: {got:?}"));
                }
            }
        }
        assert!(wrong.is_empty(), "{wrong:#?}");
    }
}
