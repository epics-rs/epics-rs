//! The type of a value that was given without one.
//!
//! What an array's elements hold at one place has one type. Where they hold
//! numbers of several types it is `double`, `long` or `ulong`, whichever
//! holds each of them exactly, and where one is an `any`, `any`; where no
//! type holds them all, the value has none.

use std::borrow::Cow;

use super::value_check::{Pairing, value_label};
use super::{
    FieldDesc, PvField, PvStructure, ScalarType, ScalarValue, StructFields, TypedScalarArray,
};

pub(super) fn own_type(value: &PvField) -> Result<FieldDesc, String> {
    type_at(&[value])
}

pub(super) fn structure_type(s: &PvStructure) -> Result<FieldDesc, String> {
    let (struct_id, fields) = row_type(&[s])?;
    Ok(FieldDesc::Structure { struct_id, fields })
}

/// The type of an untyped array's elements.
pub(super) fn element_type(items: &[ScalarValue]) -> Result<ScalarType, String> {
    scalar_type(&[Part::Untyped(items)])
}

/// [`element_type`], or the first element's where there is none.
pub(super) fn nearest_element_type(items: &[ScalarValue]) -> Option<ScalarType> {
    let first = items.first()?.scalar_type();
    Some(element_type(items).unwrap_or(first))
}

/// The type of `values`, what the elements of an array hold at one place.
fn type_at(values: &[&PvField]) -> Result<FieldDesc, String> {
    if values.iter().any(|v| matches!(v, PvField::Variant(_))) {
        return Ok(FieldDesc::Variant);
    }
    Ok(match values[0] {
        PvField::Scalar(_) => FieldDesc::Scalar(scalar_type(&all(values, |v| match v {
            PvField::Scalar(v) => Some(Part::Untyped(std::slice::from_ref(v))),
            _ => None,
        })?)?),
        PvField::ScalarArray(_) | PvField::ScalarArrayTyped(_) => {
            FieldDesc::ScalarArray(scalar_type(&all(values, |v| match v {
                PvField::ScalarArray(items) => Some(Part::Untyped(items)),
                PvField::ScalarArrayTyped(items) => Some(Part::Typed(items)),
                _ => None,
            })?)?)
        }
        PvField::Structure(_) => {
            let (struct_id, fields) = row_type(&all(values, |v| match v {
                PvField::Structure(s) => Some(s),
                _ => None,
            })?)?;
            FieldDesc::Structure { struct_id, fields }
        }
        PvField::StructureArray(_) => {
            let arrays = all(values, |v| match v {
                PvField::StructureArray(rows) => Some(rows.iter().flatten()),
                _ => None,
            })?;
            let rows: Vec<_> = arrays.into_iter().flatten().collect();
            let (struct_id, fields) = row_type(&rows)?;
            FieldDesc::StructureArray { struct_id, fields }
        }
        PvField::Variant(_) => FieldDesc::Variant,
        PvField::VariantArray(_) => {
            all(values, |v| {
                matches!(v, PvField::VariantArray(_)).then_some(())
            })?;
            FieldDesc::VariantArray
        }
        PvField::Union { .. } | PvField::UnionArray(_) => {
            return Err("a union does not say which members it could hold".into());
        }
        PvField::Null => return Err("a null has no type".into()),
    })
}

/// `part` of every one of `values`, refused where one is of another kind
/// than the first.
fn all<'a, T>(
    values: &[&'a PvField],
    part: fn(&'a PvField) -> Option<T>,
) -> Result<Vec<T>, String> {
    let part = |v: &&'a PvField| {
        part(v).ok_or_else(|| {
            let (one, other) = (value_label(values[0]), value_label(v));
            format!("one array holds both {one} and {other}")
        })
    };
    values.iter().map(part).collect()
}

fn row_type(rows: &[&PvStructure]) -> Result<(String, StructFields), String> {
    let Some((first, rest)) = rows.split_first() else {
        return Err("a structure array without elements has no type".into());
    };
    if let Some(other) = rest.iter().find(|s| s.struct_id != first.struct_id) {
        return Err(format!(
            "one array holds structures `{}` and `{}`",
            first.struct_id, other.struct_id
        ));
    }
    let unlike = || "one array holds structures of different members".to_string();
    if rest.iter().any(|s| s.fields.len() != first.fields.len()) {
        return Err(unlike());
    }
    let mut pairs: Vec<Pairing> = rest.iter().map(|_| Pairing::default()).collect();
    let mut fields = Vec::with_capacity(first.fields.len());
    let mut values = Vec::with_capacity(rows.len());
    for (i, (name, value)) in first.fields.iter().enumerate() {
        values.clear();
        values.push(value);
        for (s, pair) in rest.iter().zip(&mut pairs) {
            let at = pair.find(&first.fields, i, &s.fields).ok_or_else(unlike)?;
            values.push(&s.fields[at].1);
        }
        let desc = type_at(&values).map_err(|e| format!("{name}: {e}"))?;
        fields.push((name.clone(), desc));
    }
    Ok((first.struct_id.clone(), fields.into()))
}

#[derive(Clone, Copy)]
enum Part<'a> {
    Untyped(&'a [ScalarValue]),
    Typed(&'a TypedScalarArray),
}

impl<'a> Part<'a> {
    fn values(self) -> Cow<'a, [ScalarValue]> {
        match self {
            Part::Untyped(items) => items.into(),
            Part::Typed(items) => items.to_scalar_values().into(),
        }
    }
}

fn scalar_type(parts: &[Part<'_>]) -> Result<ScalarType, String> {
    let mut first = None;
    let mut others = Vec::new();
    let mut see = |t| {
        if t != *first.get_or_insert(t) && !others.contains(&t) {
            others.push(t);
        }
    };
    for part in parts {
        match part {
            Part::Untyped(items) => items.iter().for_each(|v| see(v.scalar_type())),
            Part::Typed(items) => see(items.scalar_type()),
        }
    }
    let first = first.ok_or("an array without elements has no type")?;
    if others.is_empty() {
        return Ok(first);
    }
    let is_real = |t: &ScalarType| matches!(t, ScalarType::Float | ScalarType::Double);
    let wide: &[ScalarType] = if is_real(&first) || others.iter().any(is_real) {
        &[ScalarType::Double]
    } else {
        &[ScalarType::Long, ScalarType::ULong]
    };
    let holds_all = |t| parts.iter().all(|p| p.values().iter().all(|v| holds(t, v)));
    wide.iter().copied().find(|t| holds_all(*t)).ok_or_else(|| {
        let others: Vec<_> = others.iter().map(ToString::to_string).collect();
        format!(
            "no type holds each of an array's elements exactly, which are {first} and {}",
            others.join(" and ")
        )
    })
}

/// Whether `wide`, `double`, `long` or `ulong`, holds the number `v` exactly.
fn holds(wide: ScalarType, v: &ScalarValue) -> bool {
    let int = match v {
        ScalarValue::Byte(x) => i128::from(*x),
        ScalarValue::UByte(x) => i128::from(*x),
        ScalarValue::Short(x) => i128::from(*x),
        ScalarValue::UShort(x) => i128::from(*x),
        ScalarValue::Int(x) => i128::from(*x),
        ScalarValue::UInt(x) => i128::from(*x),
        ScalarValue::Long(x) => i128::from(*x),
        ScalarValue::ULong(x) => i128::from(*x),
        ScalarValue::Float(_) | ScalarValue::Double(_) => return wide == ScalarType::Double,
        ScalarValue::Boolean(_) | ScalarValue::String(_) => return false,
    };
    match wide {
        ScalarType::Double => int as f64 as i128 == int,
        ScalarType::Long => i64::try_from(int).is_ok(),
        _ => u64::try_from(int).is_ok(),
    }
}
