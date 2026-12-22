//! The type of a pvRequest given as a value alone.
//!
//! Such a value can be checked only against itself: whatever the elements of
//! an array hold at one place must have one type. A union names only the
//! members it is seen to hold, so its type lists those alone, and the
//! selectors are renumbered to index that list.
//!
//! A value given with a type is checked against it by [`goes_out_as`].

use std::borrow::Cow;

use crate::pvdata::encode::value_fits_desc;
use crate::pvdata::{
    FieldDesc, Pairing, PvField, PvStructure, ScalarCopy, ScalarType, ScalarValue, StructFields,
    UnionItem, VariantValue, coerce_scalar,
};

/// `value` as it goes out, with the type it goes out under, or why no type
/// describes it.
pub(super) fn with_type(value: &PvField) -> Result<(FieldDesc, Cow<'_, PvField>), String> {
    let mut as_given = true;
    let desc = type_of(value, &[], &mut as_given)?;
    let mut value = Cow::Borrowed(value);
    if !as_given {
        restate(vec![value.to_mut()])?;
    }
    Ok((desc, value))
}

/// The type of one place in a request, which holds `first` and, in the other
/// elements of the arrays around it, `rest`. Clears `as_given` where the
/// values fit that type only after [`restate`].
fn type_of<'v>(
    first: &'v PvField,
    rest: &[&'v PvField],
    as_given: &mut bool,
) -> Result<FieldDesc, String> {
    if is_null(first) {
        let Some(at) = rest.iter().position(|v| !is_null(v)) else {
            return Ok(FieldDesc::Variant);
        };
        let mut nulls_last = rest.to_vec();
        nulls_last[at] = first;
        return type_of(rest[at], &nulls_last, as_given);
    }
    let all = || std::iter::once(first).chain(rest.iter().copied());
    let clash = |other: &PvField| clash(&kind(first), &kind(other));
    Ok(match first {
        PvField::Scalar(held) => {
            let st = held.scalar_type();
            for v in rest {
                if !matches!(v, PvField::Scalar(v) if v.scalar_type() == st) {
                    return Err(clash(v));
                }
            }
            FieldDesc::Scalar(st)
        }
        PvField::ScalarArray(_) | PvField::ScalarArrayTyped(_) => {
            let mut elem = None;
            let mut holds = |st: ScalarType| match *elem.get_or_insert(st) {
                seen if seen == st => Ok(()),
                seen => Err(self::clash(&format!("{seen}[]"), &format!("{st}[]"))),
            };
            for v in all() {
                match v {
                    PvField::ScalarArray(a) => {
                        a.iter().try_for_each(|v| holds(v.scalar_type()))?;
                    }
                    PvField::ScalarArrayTyped(a) => holds(a.scalar_type())?,
                    other => return Err(clash(other)),
                }
            }
            FieldDesc::ScalarArray(elem.unwrap_or(ScalarType::Double))
        }
        PvField::Structure(held) => {
            let mut others = Vec::with_capacity(rest.len());
            for v in rest {
                match v {
                    PvField::Structure(s) => others.push(s),
                    other => return Err(clash(other)),
                }
            }
            FieldDesc::Structure {
                struct_id: held.struct_id.clone(),
                fields: members_of(held, &others, as_given)?,
            }
        }
        PvField::StructureArray(_) => {
            let mut rows = Vec::new();
            for v in all() {
                match v {
                    PvField::StructureArray(a) => rows.extend(a.iter().flatten()),
                    other => return Err(clash(other)),
                }
            }
            let (struct_id, fields) = match rows.split_first() {
                Some((row, others)) => (row.struct_id.clone(), members_of(row, others, as_given)?),
                None => Default::default(),
            };
            FieldDesc::StructureArray { struct_id, fields }
        }
        PvField::Union { .. } => {
            let mut chosen = Vec::new();
            for v in all() {
                match v {
                    PvField::Union {
                        selector,
                        variant_name,
                        value,
                    } if *selector >= 0 => chosen.push((*selector, variant_name, &**value)),
                    v if is_null(v) => {}
                    other => return Err(clash(other)),
                }
            }
            FieldDesc::Union {
                struct_id: String::new(),
                variants: variants_of(chosen, as_given)?,
            }
        }
        PvField::UnionArray(_) => {
            let mut chosen = Vec::new();
            let mut empty = true;
            for v in all() {
                let PvField::UnionArray(a) = v else {
                    return Err(clash(v));
                };
                empty &= a.is_empty();
                chosen.extend(
                    a.iter()
                        .flatten()
                        .filter(|item| item.selector >= 0)
                        .map(|item| (item.selector, &item.variant_name, &item.value)),
                );
            }
            // A union type of no members is refused by pvData peers.
            if chosen.is_empty() {
                *as_given &= empty;
                return Ok(FieldDesc::VariantArray);
            }
            FieldDesc::UnionArray {
                struct_id: String::new(),
                variants: variants_of(chosen, as_given)?,
            }
        }
        PvField::Variant(_) => {
            for v in all() {
                match v {
                    PvField::Variant(any) => check_any(any, as_given)?,
                    v if is_null(v) => {}
                    other => return Err(clash(other)),
                }
            }
            FieldDesc::Variant
        }
        PvField::VariantArray(_) => {
            for v in all() {
                let PvField::VariantArray(a) = v else {
                    return Err(clash(v));
                };
                a.iter()
                    .flatten()
                    .try_for_each(|any| check_any(any, as_given))?;
            }
            FieldDesc::VariantArray
        }
        PvField::Null => FieldDesc::Variant,
    })
}

/// The members of the structures at one place, in `first`'s order.
fn members_of(
    first: &PvStructure,
    rest: &[&PvStructure],
    as_given: &mut bool,
) -> Result<StructFields, String> {
    for s in rest {
        if s.struct_id != first.struct_id {
            return Err(clash(
                &format!("a structure `{}`", first.struct_id),
                &format!("a structure `{}`", s.struct_id),
            ));
        }
        if s.fields.len() != first.fields.len() {
            return Err(clash(
                &format!("a structure of {} members", first.fields.len()),
                &format!("one of {}", s.fields.len()),
            ));
        }
    }
    let mut pairs: Vec<Pairing> = rest.iter().map(|_| Pairing::default()).collect();
    let mut fields = Vec::with_capacity(first.fields.len());
    for (i, (name, value)) in first.fields.iter().enumerate() {
        let mut others = Vec::with_capacity(rest.len());
        for (s, pair) in rest.iter().zip(&mut pairs) {
            let at = pair.find(&first.fields, i, &s.fields).ok_or_else(|| {
                clash(
                    &format!("a structure with a member `{name}`"),
                    "one without it",
                )
            })?;
            others.push(&s.fields[at].1);
        }
        let desc = type_of(value, &others, as_given).map_err(|e| within(name, e))?;
        fields.push((name.clone(), desc));
    }
    Ok(fields.into())
}

/// The members the unions at one place are seen to hold, in selector order.
fn variants_of(
    mut chosen: Vec<(i32, &String, &PvField)>,
    as_given: &mut bool,
) -> Result<Vec<(String, FieldDesc)>, String> {
    chosen.sort_by_key(|c| c.0);
    let mut variants = Vec::new();
    for same in chosen.chunk_by(|a, b| a.0 == b.0) {
        let (selector, name, value) = same[0];
        if let Some(other) = same.iter().find(|c| c.1 != name) {
            return Err(format!(
                "union selector {selector} stands for both `{name}` and `{}`",
                other.1
            ));
        }
        *as_given &= selector as usize == variants.len();
        let others: Vec<&PvField> = same[1..].iter().map(|c| c.2).collect();
        let desc = type_of(value, &others, as_given).map_err(|e| within(name, e))?;
        variants.push((name.clone(), desc));
    }
    Ok(variants)
}

fn check_any(any: &VariantValue, as_given: &mut bool) -> Result<(), String> {
    match &any.desc {
        Some(desc) => goes_out_as(&any.value, desc),
        None if is_null(&any.value) => Ok(()),
        None => {
            *as_given = false;
            type_of(&any.value, &[], as_given).map(drop)
        }
    }
}

/// Refuses `value` where the encoder, given `desc`, would send a default for
/// something it holds or leave that out. It converts scalars and sends the
/// default of a member that `value` lacks.
pub(super) fn goes_out_as(value: &PvField, desc: &FieldDesc) -> Result<(), String> {
    match (value, desc) {
        (v, FieldDesc::Union { .. } | FieldDesc::Variant) if is_null(v) => Ok(()),
        (PvField::Scalar(v), FieldDesc::Scalar(st)) => converts(v, *st),
        (PvField::ScalarArray(a), FieldDesc::ScalarArray(st)) => {
            a.iter().try_for_each(|v| converts(v, *st))
        }
        (PvField::ScalarArrayTyped(a), FieldDesc::ScalarArray(st)) => {
            if a.scalar_type() == *st {
                return Ok(());
            }
            a.to_scalar_values()
                .iter()
                .try_for_each(|v| converts(v, *st))
        }
        (PvField::Structure(s), FieldDesc::Structure { fields, .. }) => {
            members_go_out_as(s, fields)
        }
        (PvField::StructureArray(rows), FieldDesc::StructureArray { fields, .. }) => rows
            .iter()
            .flatten()
            .try_for_each(|row| members_go_out_as(row, fields)),
        (
            PvField::Union {
                selector, value, ..
            },
            FieldDesc::Union { variants, .. },
        ) => selected_goes_out_as(*selector, value, variants),
        (PvField::UnionArray(a), FieldDesc::UnionArray { variants, .. }) => a
            .iter()
            .flatten()
            .try_for_each(|item| selected_goes_out_as(item.selector, &item.value, variants)),
        (bare, FieldDesc::Union { variants, .. }) => {
            match variants.iter().find(|(_, d)| value_fits_desc(bare, d)) {
                Some((name, d)) => goes_out_as(bare, d).map_err(|e| within(name, e)),
                None => Err(refused(value, desc)),
            }
        }
        (PvField::Variant(any), FieldDesc::Variant) => any_goes_out(any),
        (PvField::VariantArray(a), FieldDesc::VariantArray) => {
            a.iter().flatten().try_for_each(any_goes_out)
        }
        (bare, FieldDesc::Variant) => match bare.wire_descriptor() {
            Some(d) => goes_out_as(bare, &d),
            None => Err(refused(value, desc)),
        },
        _ => Err(refused(value, desc)),
    }
}

fn converts(v: &ScalarValue, st: ScalarType) -> Result<(), String> {
    if v.scalar_type() == st || coerce_scalar(v, st, ScalarCopy::Out).is_some() {
        return Ok(());
    }
    Err(format!(
        "the {} `{v}` cannot be sent as {st}",
        v.scalar_type()
    ))
}

fn members_go_out_as(s: &PvStructure, fields: &StructFields) -> Result<(), String> {
    let mut pair = Pairing::default();
    for (i, (name, value)) in s.fields.iter().enumerate() {
        let Some(at) = pair.find(&s.fields, i, fields) else {
            return Err(format!("the type has no member `{name}` for the one given"));
        };
        goes_out_as(value, &fields[at].1).map_err(|e| within(name, e))?;
    }
    Ok(())
}

fn selected_goes_out_as(
    selector: i32,
    value: &PvField,
    variants: &[(String, FieldDesc)],
) -> Result<(), String> {
    let Ok(at) = usize::try_from(selector) else {
        return Ok(());
    };
    match variants.get(at) {
        Some((name, desc)) => goes_out_as(value, desc).map_err(|e| within(name, e)),
        None => Err(format!(
            "union selector {selector} is past the {} members of its type",
            variants.len()
        )),
    }
}

fn any_goes_out(any: &VariantValue) -> Result<(), String> {
    match &any.desc {
        Some(desc) => goes_out_as(&any.value, desc),
        None if is_null(&any.value) => Ok(()),
        None => Err(format!(
            "an any holds {} but not its type",
            kind(&any.value)
        )),
    }
}

fn refused(value: &PvField, desc: &FieldDesc) -> String {
    let desc = desc.to_string();
    format!(
        "{} cannot be sent as {}",
        kind(value),
        desc.lines().next().unwrap_or_default()
    )
}

/// Makes the values at one place fit the type [`type_of`] found for it.
fn restate(mut held: Vec<&mut PvField>) -> Result<(), String> {
    let chosen_in = |a: &[Option<UnionItem>]| a.iter().flatten().any(|item| item.selector >= 0);
    if !held
        .iter()
        .any(|v| matches!(&**v, PvField::UnionArray(a) if chosen_in(a)))
    {
        for v in &mut held {
            if let PvField::UnionArray(a) = &**v {
                **v = PvField::VariantArray(vec![None; a.len()]);
            }
        }
    }
    let mut structures: Vec<&mut PvStructure> = Vec::new();
    let mut chosen: Vec<(&mut i32, &mut PvField)> = Vec::new();
    for v in held {
        match v {
            PvField::Structure(s) => structures.push(s),
            PvField::StructureArray(a) => structures.extend(a.iter_mut().flatten()),
            PvField::Union {
                selector, value, ..
            } if *selector >= 0 => chosen.push((selector, value)),
            PvField::UnionArray(a) => chosen.extend(
                a.iter_mut()
                    .flatten()
                    .filter(|item| item.selector >= 0)
                    .map(|item| (&mut item.selector, &mut item.value)),
            ),
            PvField::Variant(any) => restate_any(any)?,
            PvField::VariantArray(a) => a.iter_mut().flatten().try_for_each(restate_any)?,
            _ => {}
        }
    }

    chosen.sort_by_key(|(selector, _)| **selector);
    for (at, same) in chosen.chunk_by_mut(|a, b| a.0 == b.0).enumerate() {
        let mut values = Vec::with_capacity(same.len());
        for (selector, value) in same {
            **selector = at as i32;
            values.push(&mut **value);
        }
        restate(values)?;
    }

    let Some((first, rest)) = structures.split_first_mut() else {
        return Ok(());
    };
    let mut pairs: Vec<Pairing> = rest.iter().map(|_| Pairing::default()).collect();
    for i in 0..first.fields.len() {
        let mut values = Vec::with_capacity(rest.len() + 1);
        for (s, pair) in rest.iter_mut().zip(&mut pairs) {
            if let Some(at) = pair.find(&first.fields, i, &s.fields) {
                values.push(&mut s.fields[at].1);
            }
        }
        values.push(&mut first.fields[i].1);
        restate(values)?;
    }
    Ok(())
}

fn restate_any(any: &mut VariantValue) -> Result<(), String> {
    if any.desc.is_none() && !is_null(&any.value) {
        let (desc, value) = with_type(&any.value)?;
        *any = VariantValue {
            desc: Some(desc),
            value: value.into_owned(),
        };
    }
    Ok(())
}

/// Whether `value` says nothing of the type of its place.
fn is_null(value: &PvField) -> bool {
    match value {
        PvField::Null => true,
        PvField::Union { selector, .. } => *selector < 0,
        _ => false,
    }
}

fn clash(one: &str, other: &str) -> String {
    format!("one place holds both {one} and {other}")
}

fn within(name: &str, reason: String) -> String {
    format!("in `{name}`, {reason}")
}

fn kind(value: &PvField) -> String {
    match value {
        PvField::Scalar(v) => v.scalar_type().to_string(),
        PvField::ScalarArray(a) => match a.first() {
            Some(v) => format!("{}[]", v.scalar_type()),
            None => "a scalar array".into(),
        },
        PvField::ScalarArrayTyped(a) => format!("{}[]", a.scalar_type()),
        PvField::Structure(_) => "a structure".into(),
        PvField::StructureArray(_) => "a structure array".into(),
        PvField::Union { selector, .. } if *selector < 0 => "a null".into(),
        PvField::Union { .. } => "a union".into(),
        PvField::UnionArray(_) => "a union array".into(),
        PvField::Variant(_) => "an any".into(),
        PvField::VariantArray(_) => "an any array".into(),
        PvField::Null => "a null".into(),
    }
}

#[cfg(test)]
mod tests {
    use std::io::Cursor;

    use crate::client_native::ops_v2::encode_pv_request_value;
    use crate::proto::ByteOrder;
    use crate::pvdata::encode::{decode_pv_field, decode_type_desc};
    use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
    use crate::pvdata::{UnionItem, VariantValue};

    fn bytes(req: &PvField) -> Vec<u8> {
        encode_pv_request_value(req, ByteOrder::Little).unwrap()
    }

    /// `req` as a server decodes it.
    fn sent(req: &PvField) -> PvField {
        let bytes = bytes(req);
        let mut cur = Cursor::new(bytes.as_slice());
        let desc = decode_type_desc(&mut cur, ByteOrder::Little).unwrap();
        let value = decode_pv_field(&desc, &mut cur, ByteOrder::Little).unwrap();
        assert_eq!(cur.position() as usize, bytes.len());
        value
    }

    fn int(v: i32) -> PvField {
        PvField::Scalar(ScalarValue::Int(v))
    }

    fn text(v: &str) -> PvField {
        PvField::Scalar(ScalarValue::String(v.into()))
    }

    fn structure<const N: usize>(members: [(&str, PvField); N]) -> PvStructure {
        let mut s = PvStructure::new("");
        s.fields = members.map(|(n, v)| (n.into(), v)).into();
        s
    }

    fn rows<const N: usize>(rows: [PvStructure; N]) -> PvField {
        PvField::StructureArray(rows.map(Some).into())
    }

    fn union(selector: i32, name: &str, value: PvField) -> PvField {
        PvField::Union {
            selector,
            variant_name: name.into(),
            value: Box::new(value),
        }
    }

    fn any(desc: Option<FieldDesc>, value: PvField) -> PvField {
        PvField::Variant(Box::new(VariantValue { desc, value }))
    }

    /// Rows of one structure array hold what each was given, though they
    /// choose different union members and list their own in another order.
    #[test]
    fn rows_keep_what_each_holds() {
        let sent = sent(&rows([
            structure([("n", int(1)), ("u", union(3, "d", text("x")))]),
            structure([("u", union(1, "b", int(2))), ("n", int(2))]),
            structure([("n", int(3)), ("u", PvField::Null)]),
        ]));
        let PvField::StructureArray(got) = sent else {
            panic!("{sent:?}");
        };
        let got: Vec<_> = got.iter().flatten().collect();
        assert_eq!(got[0].get_field("u"), Some(&union(1, "d", text("x"))));
        assert_eq!(got[1].get_field("u"), Some(&union(0, "b", int(2))));
        assert_eq!(got[1].get_field("n"), Some(&int(2)));
        assert!(
            matches!(got[2].get_field("u"), Some(PvField::Union { selector, .. }) if *selector < 0),
            "{:?}",
            got[2]
        );
    }

    /// Members of one name keep their own values, as they stand.
    #[test]
    fn a_name_given_twice_goes_out_twice() {
        let req = rows([
            structure([("a", int(1)), ("a", text("x"))]),
            structure([("a", int(2)), ("a", text("y"))]),
        ]);
        assert_eq!(sent(&req), req);
    }

    #[test]
    fn an_any_goes_out_with_the_type_of_what_it_holds() {
        let typed = Some(FieldDesc::Scalar(ScalarType::Int));
        assert_eq!(sent(&any(None, int(1))), any(typed, int(1)));
        let PvField::Variant(got) = sent(&any(None, union(2, "c", int(1)))) else {
            panic!("not an any");
        };
        assert_eq!(got.value, union(0, "c", int(1)));
    }

    #[test]
    fn an_any_given_a_type_converts_to_it_or_is_refused() {
        let double = || Some(FieldDesc::Scalar(ScalarType::Double));
        let one = PvField::Scalar(ScalarValue::Double(1.0));
        assert_eq!(sent(&any(double(), int(1))), any(double(), one));
        let refused =
            encode_pv_request_value(&any(double(), text("abc")), ByteOrder::Little).unwrap_err();
        assert_eq!(
            refused.to_string(),
            "invalid value: pvRequest: the string `abc` cannot be sent as double"
        );
    }

    #[test]
    fn an_any_in_a_typed_any_must_have_its_type() {
        let held = |desc, value| any(Some(FieldDesc::Variant), any(desc, value));
        let typed = held(Some(FieldDesc::Scalar(ScalarType::Int)), int(1));
        assert_eq!(sent(&typed), typed);
        let null = held(None, PvField::Null);
        assert_eq!(sent(&null), null);
        let refused = encode_pv_request_value(&held(None, int(1)), ByteOrder::Little).unwrap_err();
        assert_eq!(
            refused.to_string(),
            "invalid value: pvRequest: an any holds int but not its type"
        );
    }

    #[test]
    fn a_null_goes_out_as_a_null() {
        for null in [
            PvField::Null,
            any(None, PvField::Null),
            union(-1, "", PvField::Null),
        ] {
            assert_eq!(sent(&null), any(None, PvField::Null), "{null:?}");
        }
    }

    /// One key per request: what an op would send differs wherever the
    /// requests do.
    #[test]
    fn requests_that_differ_have_different_bytes() {
        let item = |selector, name: &str, value| {
            PvField::UnionArray(vec![Some(UnionItem {
                selector,
                variant_name: name.into(),
                value,
            })])
        };
        let requests = [
            union(-1, "", PvField::Null),
            union(1, "b", int(1)),
            union(1, "b", int(2)),
            union(2, "c", int(1)),
            PvField::UnionArray(vec![None]),
            PvField::UnionArray(vec![None, None]),
            item(1, "b", int(1)),
            item(1, "b", int(2)),
            item(2, "c", int(1)),
        ];
        for (i, a) in requests.iter().enumerate() {
            for b in &requests[..i] {
                assert_ne!(bytes(a), bytes(b), "{a:?} and {b:?}");
            }
        }
    }

    #[test]
    fn rows_no_one_type_describes_are_refused_with_the_reason() {
        let named = |id: &str| {
            let mut s = structure([("a", int(1))]);
            s.struct_id = id.into();
            s
        };
        for (req, reason) in [
            (
                rows([named("x"), named("y")]),
                "one place holds both a structure `x` and a structure `y`",
            ),
            (
                rows([structure([("a", int(1))]), structure([])]),
                "one place holds both a structure of 1 members and one of 0",
            ),
            (
                rows([structure([("a", int(1))]), structure([("b", int(1))])]),
                "one place holds both a structure with a member `a` and one without it",
            ),
            (
                rows([
                    structure([("a", int(1))]),
                    structure([("a", PvField::Null)]),
                ]),
                "in `a`, one place holds both int and a null",
            ),
        ] {
            let refused = encode_pv_request_value(&req, ByteOrder::Little).unwrap_err();
            assert_eq!(
                refused.to_string(),
                format!("invalid value: pvRequest: {reason}")
            );
        }
    }
}
