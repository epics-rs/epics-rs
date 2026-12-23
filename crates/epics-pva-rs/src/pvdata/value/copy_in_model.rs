//! Copy-in over generated types and values, against a model that finds a
//! value's type before it copies and keeps no state between the two.

use std::io::Cursor;

use proptest::prelude::*;

use super::field_copy::copy_in_field;
use super::{ScalarCopy, Value, coerce_scalar};
use crate::client_native::ops_v2::encode_pv_request_value;
use crate::proto::{BitSet, ByteOrder};
use crate::pvdata::encode::{
    decode_pv_field, decode_scalar_value, decode_type_desc, default_value_for, encode_pv_field,
    encode_type_desc,
};
use crate::pvdata::{
    FieldDesc, PvField, PvStructure, ScalarType, ScalarValue, UnionItem, VariantValue,
    value_goes_as, value_matches_descriptor,
};

type Members = [(String, FieldDesc)];

/// Types and values read off a list of choices: one that ran out chooses 0.
struct Gen<'a> {
    choices: std::slice::Iter<'a, u8>,
    /// One value in this many is of another type than declared; 0 is none.
    mistyped: usize,
    /// Of every scalar type, not only those the model copies.
    every: bool,
}

impl Gen<'_> {
    fn pick(&mut self, n: usize) -> usize {
        self.choices.next().map_or(0, |c| usize::from(*c) % n)
    }

    fn members(&mut self, depth: usize, least: usize) -> Vec<(String, FieldDesc)> {
        (0..least + self.pick(3))
            .map(|_| (["x", "y"][self.pick(2)].to_string(), self.ty(depth)))
            .collect()
    }

    fn structure(&mut self, depth: usize) -> FieldDesc {
        FieldDesc::Structure {
            struct_id: self.id(),
            fields: self.members(depth, 1).into(),
        }
    }

    fn id(&mut self) -> String {
        ["", "s"][self.pick(2)].into()
    }

    fn union_id(&mut self) -> String {
        if self.every { self.id() } else { String::new() }
    }

    fn scalar_type(&mut self) -> ScalarType {
        use ScalarType::*;
        if !self.every {
            return [Int, Double, String][self.pick(3)];
        }
        [
            Int, Double, String, Boolean, Byte, UByte, Short, UShort, UInt, Long, ULong, Float,
        ][self.pick(12)]
    }

    fn ty(&mut self, depth: usize) -> FieldDesc {
        let kinds = if depth == 0 { 4 } else { 8 };
        match self.pick(kinds) {
            0 => FieldDesc::Scalar(self.scalar_type()),
            1 => FieldDesc::Variant,
            2 => FieldDesc::ScalarArray(self.scalar_type()),
            3 => FieldDesc::VariantArray,
            4 => self.structure(depth - 1),
            5 => match self.structure(depth - 1) {
                FieldDesc::Structure { struct_id, fields } => {
                    FieldDesc::StructureArray { struct_id, fields }
                }
                _ => unreachable!(),
            },
            6 => FieldDesc::Union {
                struct_id: self.union_id(),
                variants: self.members(depth - 1, 1),
            },
            _ => FieldDesc::UnionArray {
                struct_id: self.union_id(),
                variants: self.members(depth - 1, 1),
            },
        }
    }

    fn scalar(&mut self, t: ScalarType) -> ScalarValue {
        if self.every && t != ScalarType::String {
            let raw: [u8; 8] = std::array::from_fn(|_| self.pick(256) as u8);
            return decode_scalar_value(t, &mut Cursor::new(&raw[..]), ByteOrder::Little).unwrap();
        }
        let n = self.pick(4) as i32;
        match t {
            ScalarType::Int => ScalarValue::Int(n),
            ScalarType::Double => ScalarValue::Double(f64::from(n) + 0.5),
            _ => ScalarValue::String(["", "7", "a", "1.5"][n as usize].into()),
        }
    }

    fn row(&mut self, struct_id: &str, fields: &Members, depth: usize) -> PvStructure {
        let mut s = PvStructure::new(struct_id);
        for (n, d) in fields {
            if self.mistyped == 0 || self.pick(self.mistyped * 4) != 1 {
                s.fields.push((n.clone(), self.value(d, depth)));
            }
        }
        s
    }

    fn any(&mut self, depth: usize) -> VariantValue {
        if depth == 0 || self.pick(4) == 0 {
            return VariantValue {
                desc: None,
                value: PvField::Null,
            };
        }
        let d = self.ty(depth - 1);
        let value = self.value(&d, depth - 1);
        let tells = own_type(&value).is_some_and(|d| is(&value, &d));
        let untyped = self.pick(4) == 0 && (tells || self.mistyped > 0);
        VariantValue {
            desc: (!untyped).then_some(d),
            value,
        }
    }

    fn arm(&mut self, variants: &Members, depth: usize) -> UnionItem {
        match self.pick(variants.len() + 1) {
            0 => UnionItem {
                selector: -1,
                variant_name: String::new(),
                value: PvField::Null,
            },
            i => {
                // A hand-built one may carry another member's name.
                let misnamed = self.mistyped > 0 && self.pick(4) == 0;
                let named = if misnamed {
                    self.pick(variants.len()) + 1
                } else {
                    i
                };
                UnionItem {
                    selector: i as i32 - 1,
                    variant_name: variants[named - 1].0.clone(),
                    value: self.value(&variants[i - 1].1, depth),
                }
            }
        }
    }

    /// A value of `d`, whose `any`s hold types `depth` deep, or in its place
    /// one of another type.
    fn value(&mut self, d: &FieldDesc, depth: usize) -> PvField {
        if self.mistyped > 0 && self.pick(self.mistyped) == 1 {
            let other = self.ty(1);
            return self.value(&other, depth.saturating_sub(1));
        }
        let items = |g: &mut Self| 0..g.pick(3);
        match d {
            FieldDesc::Scalar(t) => PvField::Scalar(self.scalar(*t)),
            FieldDesc::ScalarArray(t) => {
                let mixed = self.mistyped > 0 && self.pick(4) == 1;
                let item = |g: &mut Self| {
                    let t = if mixed { g.scalar_type() } else { *t };
                    g.scalar(t)
                };
                PvField::ScalarArray(items(self).map(|_| item(self)).collect())
            }
            FieldDesc::Structure { struct_id, fields } => {
                PvField::Structure(self.row(struct_id, fields, depth))
            }
            FieldDesc::StructureArray { struct_id, fields } => PvField::StructureArray(
                items(self)
                    .map(|_| (self.pick(4) != 1).then(|| self.row(struct_id, fields, depth)))
                    .collect(),
            ),
            FieldDesc::Union { variants, .. } => {
                let it = self.arm(variants, depth);
                PvField::Union {
                    selector: it.selector,
                    variant_name: it.variant_name,
                    value: Box::new(it.value),
                }
            }
            FieldDesc::UnionArray { variants, .. } => PvField::UnionArray(
                items(self)
                    .map(|_| (self.pick(4) != 1).then(|| self.arm(variants, depth)))
                    .collect(),
            ),
            FieldDesc::Variant => PvField::Variant(Box::new(self.any(depth))),
            FieldDesc::VariantArray => PvField::VariantArray(
                items(self)
                    .map(|_| (self.pick(4) != 1).then(|| self.any(depth)))
                    .collect(),
            ),
        }
    }
}

// ---- the model ----

/// The type a value has by itself; a union does not say what else it could
/// have held.
fn own_type(v: &PvField) -> Option<FieldDesc> {
    common_type(&[v])
}

/// The one type of what an array's elements hold at one place.
fn common_type(held: &[&PvField]) -> Option<FieldDesc> {
    let kind = |v: &PvField| match v {
        PvField::ScalarArrayTyped(_) => std::mem::discriminant(&PvField::ScalarArray(Vec::new())),
        v => std::mem::discriminant(v),
    };
    let first = held.first()?;
    if held.iter().any(|v| matches!(v, PvField::Variant(_))) {
        return Some(FieldDesc::Variant);
    }
    if held.iter().any(|v| kind(v) != kind(first)) {
        return None;
    }
    let scalar_type = || {
        let types: Vec<_> = held
            .iter()
            .flat_map(|v| match v {
                PvField::Scalar(x) => vec![x.scalar_type()],
                PvField::ScalarArray(x) => x.iter().map(ScalarValue::scalar_type).collect(),
                PvField::ScalarArrayTyped(x) => vec![x.scalar_type()],
                _ => unreachable!(),
            })
            .collect();
        let first = *types.first()?;
        if types.iter().all(|t| *t == first) {
            return Some(first);
        }
        // The other two of the three are numbers.
        (!types.contains(&ScalarType::String)).then_some(ScalarType::Double)
    };
    let row_type = || {
        let rows: Vec<_> = held
            .iter()
            .flat_map(|v| match v {
                PvField::Structure(s) => vec![s],
                PvField::StructureArray(rows) => rows.iter().flatten().collect(),
                _ => unreachable!(),
            })
            .collect();
        let first = rows.first()?;
        let mut fields = Vec::new();
        for (i, (n, _)) in first.fields.iter().enumerate() {
            let mut held = Vec::new();
            for s in &rows {
                let at = paired(&names(&first.fields), i, &names(&s.fields))?;
                held.push(&s.fields[at].1);
            }
            fields.push((n.clone(), common_type(&held)?));
        }
        let alike = |s: &&PvStructure| {
            s.struct_id == first.struct_id && s.fields.len() == first.fields.len()
        };
        rows.iter().all(|s| alike(s)).then(|| FieldDesc::Structure {
            struct_id: first.struct_id.clone(),
            fields: fields.into(),
        })
    };
    match first {
        PvField::Null | PvField::Union { .. } | PvField::UnionArray(_) => None,
        PvField::Variant(_) => unreachable!(),
        PvField::Scalar(_) => scalar_type().map(FieldDesc::Scalar),
        PvField::ScalarArray(_) | PvField::ScalarArrayTyped(_) => {
            scalar_type().map(FieldDesc::ScalarArray)
        }
        PvField::Structure(_) => row_type(),
        PvField::StructureArray(_) => row_type().map(array_of),
        PvField::VariantArray(_) => Some(FieldDesc::VariantArray),
    }
}

fn array_of(d: FieldDesc) -> FieldDesc {
    match d {
        FieldDesc::Structure { struct_id, fields } => {
            FieldDesc::StructureArray { struct_id, fields }
        }
        FieldDesc::Union {
            struct_id,
            variants,
        } => FieldDesc::UnionArray {
            struct_id,
            variants,
        },
        FieldDesc::Variant => FieldDesc::VariantArray,
        d => d,
    }
}

/// What a compound array holds elements of; `None` for any other type.
fn element_of(d: &FieldDesc) -> Option<FieldDesc> {
    Some(match d.clone() {
        FieldDesc::StructureArray { struct_id, fields } => {
            FieldDesc::Structure { struct_id, fields }
        }
        FieldDesc::UnionArray {
            struct_id,
            variants,
        } => FieldDesc::Union {
            struct_id,
            variants,
        },
        FieldDesc::VariantArray => FieldDesc::Variant,
        _ => return None,
    })
}

/// The elements of a compound array as fields; `None` for any other value.
fn elements(v: &PvField) -> Option<Vec<PvField>> {
    let or_null = |v: Option<PvField>| v.unwrap_or(PvField::Null);
    Some(match v {
        PvField::StructureArray(x) => x
            .iter()
            .map(|e| or_null(e.clone().map(PvField::Structure)))
            .collect(),
        PvField::UnionArray(x) => x
            .iter()
            .map(|e| {
                or_null(e.clone().map(|u| PvField::Union {
                    selector: u.selector,
                    variant_name: u.variant_name,
                    value: Box::new(u.value),
                }))
            })
            .collect(),
        PvField::VariantArray(x) => x
            .iter()
            .map(|e| or_null(e.clone().map(|a| PvField::Variant(Box::new(a)))))
            .collect(),
        _ => return None,
    })
}

fn is_array(v: &PvField) -> bool {
    matches!(v, PvField::ScalarArray(_) | PvField::ScalarArrayTyped(_)) || elements(v).is_some()
}

fn len(v: &PvField) -> usize {
    match v {
        PvField::ScalarArray(x) => x.len(),
        PvField::ScalarArrayTyped(x) => x.len(),
        v => elements(v).map_or(0, |x| x.len()),
    }
}

fn same_kind(v: &PvField, d: &FieldDesc) -> bool {
    std::mem::discriminant(v) == std::mem::discriminant(&default_value_for(d))
}

fn is(v: &PvField, d: &FieldDesc) -> bool {
    is_but(v, d, is)
}

/// [`is`], but that an `any` need only hold what goes out as its type.
fn goes_as(v: &PvField, d: &FieldDesc) -> bool {
    is_but(v, d, |v, d| {
        matches!(v, PvField::Null) || on_wire(v, d).is_some()
    })
}

fn is_but(v: &PvField, d: &FieldDesc, held: fn(&PvField, &FieldDesc) -> bool) -> bool {
    match (v, d) {
        (PvField::Null, d) => *d == FieldDesc::Variant,
        (PvField::ScalarArray(x), FieldDesc::ScalarArray(t)) => {
            x.iter().all(|e| e.scalar_type() == *t)
        }
        (PvField::Scalar(_) | PvField::ScalarArrayTyped(_), d) => own_type(v).as_ref() == Some(d),
        (PvField::Structure(s), FieldDesc::Structure { struct_id, fields }) => {
            let mut left: Vec<_> = s.fields.iter().collect();
            s.struct_id == *struct_id
                && fields.iter().all(|(n, d)| {
                    let at = left.iter().position(|(m, _)| m == n);
                    at.is_some_and(|at| is_but(&left.remove(at).1, d, held))
                })
                && left.is_empty()
        }
        (
            PvField::Union {
                selector, value, ..
            },
            FieldDesc::Union { variants, .. },
        ) => {
            *selector < 0
                || variants
                    .get(*selector as usize)
                    .is_some_and(|(_, d)| is_but(value, d, held))
        }
        (PvField::Variant(a), FieldDesc::Variant) => {
            let d = a.desc.clone().or_else(|| own_type(&a.value));
            match d {
                Some(d) => held(&a.value, &d),
                None => matches!(a.value, PvField::Null),
            }
        }
        (
            PvField::StructureArray(_) | PvField::UnionArray(_) | PvField::VariantArray(_),
            FieldDesc::StructureArray { .. }
            | FieldDesc::UnionArray { .. }
            | FieldDesc::VariantArray,
        ) => {
            let absent = |v: &PvField| matches!(v, PvField::Null);
            same_kind(v, d)
                && elements(v)
                    .unwrap()
                    .iter()
                    .all(|e| absent(e) || is_but(e, &element_of(d).unwrap(), held))
        }
        _ => false,
    }
}

/// Same kinds and names, whatever the ids.
fn alike(a: &FieldDesc, b: &FieldDesc) -> bool {
    fn bare(d: &FieldDesc) -> FieldDesc {
        let all = |m: &Members| -> Vec<_> { m.iter().map(|(n, d)| (n.clone(), bare(d))).collect() };
        let struct_id = String::new();
        match d {
            FieldDesc::Structure { fields, .. } => FieldDesc::Structure {
                struct_id,
                fields: all(fields).into(),
            },
            FieldDesc::StructureArray { fields, .. } => FieldDesc::StructureArray {
                struct_id,
                fields: all(fields).into(),
            },
            FieldDesc::Union { variants, .. } => FieldDesc::Union {
                struct_id,
                variants: all(variants),
            },
            FieldDesc::UnionArray { variants, .. } => FieldDesc::UnionArray {
                struct_id,
                variants: all(variants),
            },
            d => d.clone(),
        }
    }
    bare(a) == bare(b)
}

/// The place in `there` of the `i`th of `here`: as many of its name along.
fn paired(here: &[&str], i: usize, there: &[&str]) -> Option<usize> {
    let nth = here[..i].iter().filter(|n| **n == here[i]).count();
    (0..there.len()).filter(|&k| there[k] == here[i]).nth(nth)
}

fn placed(here: &[&str], i: usize, there: &[&str]) -> Option<usize> {
    paired(here, i, there).or_else(|| there.iter().rposition(|n| *n == here[i]))
}

fn names<T>(m: &[(String, T)]) -> Vec<&str> {
    m.iter().map(|(n, _)| n.as_str()).collect()
}

/// A value to copy: what a field, union or `any` holds, with the type it is
/// declared of, if any; `raw` where a field holds it, so that a scalar or
/// array is passed by value and not as a typed one.
#[derive(Clone)]
struct Given {
    v: PvField,
    decl: Option<FieldDesc>,
    raw: bool,
    /// The union member it was selected as: index, name and the members the
    /// index counts in.
    arm: Option<(usize, String, Option<Vec<(String, FieldDesc)>>)>,
}

/// What a field of declared type `decl` that holds `v` passes. `Ok(None)` is
/// null, `Err` an `any` whose value a field of the type it says does not take.
fn passes(v: &PvField, decl: Option<&FieldDesc>) -> Result<Option<Given>, ()> {
    let inner = |v: &PvField, decl: Option<FieldDesc>, arm| {
        // An `any` or a union types only a value that is one.
        let decl = decl.filter(|d| match d {
            FieldDesc::Variant => matches!(v, PvField::Variant(_)),
            FieldDesc::Union { .. } => matches!(v, PvField::Union { .. }),
            _ => true,
        });
        (!matches!(v, PvField::Null)).then(|| Given {
            v: v.clone(),
            decl,
            raw: false,
            arm,
        })
    };
    match v {
        PvField::Union {
            selector,
            variant_name,
            value,
        } => {
            let Ok(i) = usize::try_from(*selector) else {
                return Ok(None);
            };
            let variants = match decl {
                Some(FieldDesc::Union { variants, .. }) if i < variants.len() => {
                    Some(variants.to_vec())
                }
                _ => None,
            };
            let d = variants.as_ref().map(|m| m[i].1.clone());
            Ok(inner(value, d, Some((i, variant_name.clone(), variants))))
        }
        PvField::Variant(a) => {
            let held = match &a.desc {
                Some(d) if a.value != PvField::Null && !is(&a.value, d) => {
                    copied(d, None, passes(&a.value, None)?).ok_or(())?
                }
                _ => a.value.clone(),
            };
            Ok(inner(&held, a.desc.clone(), None))
        }
        v => Ok(inner(v, decl.cloned(), None).map(|from| Given {
            raw: !matches!(v, PvField::Structure(_)),
            ..from
        })),
    }
}

/// What `from` is as a value of `d`.
fn as_type(from: &Given, d: &FieldDesc) -> Option<PvField> {
    if is(&from.v, d) {
        return Some(from.v.clone());
    }
    copied(d, None, passes(&from.v, from.decl.as_ref()).ok()?)
}

fn any_holding(from: &Given) -> Option<VariantValue> {
    let d = from.decl.clone().or_else(|| own_type(&from.v))?;
    Some(VariantValue {
        value: as_type(from, &d)?,
        desc: Some(d),
    })
}

fn copied(dst: &FieldDesc, cur: Option<&PvField>, from: Option<Given>) -> Option<PvField> {
    if let FieldDesc::Union { variants, .. } = dst {
        return into_union(variants, cur, from);
    }
    if *dst == FieldDesc::Variant {
        return Some(PvField::Variant(Box::new(match &from {
            None => VariantValue {
                desc: None,
                value: PvField::Null,
            },
            Some(from) => any_holding(from)?,
        })));
    }
    let from = from?;
    match dst {
        FieldDesc::Structure { struct_id, fields } => {
            let PvField::Structure(s) = &from.v else {
                return None;
            };
            into_struct(struct_id, fields, cur, s, from.decl.as_ref()).map(PvField::Structure)
        }
        _ if !from.raw => None,
        FieldDesc::Scalar(t) => match &from.v {
            PvField::Scalar(x) => coerce_scalar(x, *t, ScalarCopy::In).map(PvField::Scalar),
            _ => None,
        },
        _ if !is_array(&from.v) => None,
        _ if len(&from.v) == 0 => Some(default_value_for(dst)),
        FieldDesc::ScalarArray(t) => {
            let items = match &from.v {
                PvField::ScalarArray(x) => x.clone(),
                PvField::ScalarArrayTyped(x) => x.to_scalar_values(),
                _ => return None,
            };
            let cast = |e| coerce_scalar(e, *t, ScalarCopy::Array);
            items
                .iter()
                .map(cast)
                .collect::<Option<_>>()
                .map(PvField::ScalarArray)
        }
        _ if from.decl.as_ref() == Some(dst) && is(&from.v, dst) => Some(from.v),
        _ => into_array(dst, &from),
    }
}

fn into_array(dst: &FieldDesc, from: &Given) -> Option<PvField> {
    let decl = from.decl.as_ref().filter(|d| same_kind(&from.v, d));
    let one = decl.and_then(element_of);
    let whole = from.decl.as_ref().is_some_and(|d| is(&from.v, d));
    // A union has no type but the one declared for it.
    let unions = one.clone().filter(|d| matches!(d, FieldDesc::Union { .. }));
    let union_rows = matches!(from.v, PvField::UnionArray(_)) && *dst == FieldDesc::VariantArray;
    if union_rows && unions.is_none() {
        return None;
    }
    let mut rows = Vec::new();
    for e in elements(&from.v)? {
        if matches!(e, PvField::Null) {
            rows.push(PvField::Null);
            continue;
        }
        if union_rows {
            let from = Given {
                v: e,
                decl: unions.clone(),
                raw: false,
                arm: None,
            };
            rows.push(PvField::Variant(Box::new(any_holding(&from)?)));
            continue;
        }
        let decl = one
            .as_ref()
            .filter(|d| whole || !matches!(d, FieldDesc::Variant));
        let Some(from) = passes(&e, decl).ok()? else {
            rows.push(PvField::Null);
            continue;
        };
        rows.push(copied(&element_of(dst).unwrap(), None, Some(from))?);
    }
    Some(match dst {
        FieldDesc::StructureArray { .. } => PvField::StructureArray(
            rows.into_iter()
                .map(|r| match r {
                    PvField::Structure(s) => Some(s),
                    _ => None,
                })
                .collect(),
        ),
        FieldDesc::UnionArray { .. } => PvField::UnionArray(
            rows.into_iter()
                .map(|r| match r {
                    PvField::Union {
                        selector,
                        variant_name,
                        value,
                    } => Some(UnionItem {
                        selector,
                        variant_name,
                        value: *value,
                    }),
                    _ => None,
                })
                .collect(),
        ),
        _ => PvField::VariantArray(
            rows.into_iter()
                .map(|r| match r {
                    PvField::Variant(a) => Some(*a),
                    _ => None,
                })
                .collect(),
        ),
    })
}

fn into_struct(
    struct_id: &str,
    fields: &Members,
    cur: Option<&PvField>,
    src: &PvStructure,
    decl: Option<&FieldDesc>,
) -> Option<PvStructure> {
    let mut out = PvStructure::new(struct_id);
    for (i, (n, d)) in fields.iter().enumerate() {
        let held = match cur {
            Some(PvField::Structure(c)) => {
                paired(&names(fields), i, &names(&c.fields)).map(|k| c.fields[k].1.clone())
            }
            _ => None,
        };
        out.fields
            .push((n.clone(), held.unwrap_or_else(|| default_value_for(d))));
    }
    for (i, (_, v)) in src.fields.iter().enumerate() {
        let here = names(&src.fields);
        let to = placed(&here, i, &names(fields))?;
        let d = match decl {
            Some(FieldDesc::Structure { fields, .. }) => {
                paired(&here, i, &names(fields)).map(|k| &fields[k].1)
            }
            _ => None,
        };
        out.fields[to].1 = copied(&fields[to].1, Some(&out.fields[to].1), passes(v, d).ok()?)?;
    }
    Some(out)
}

fn into_union(variants: &Members, cur: Option<&PvField>, from: Option<Given>) -> Option<PvField> {
    let select = |i: usize, value| PvField::Union {
        selector: i as i32,
        variant_name: variants[i].0.clone(),
        value: Box::new(value),
    };
    let Some(from) = from else {
        return Some(default_value_for(&FieldDesc::Union {
            struct_id: String::new(),
            variants: variants.to_vec(),
        }));
    };
    let first_alike = |d: &FieldDesc| variants.iter().position(|(_, m)| alike(m, d));
    if let Some((i, name, counted_in)) = &from.arm {
        let (i, name) = (*i, name.as_str());
        let to = match counted_in {
            Some(m) => placed(&names(m), i, &names(variants)).or_else(|| first_alike(&m[i].1)),
            None => {
                let is_of = |k: usize| goes_as(&from.v, &variants[k].1);
                if i < variants.len() && (name.is_empty() || variants[i].0 == name || is_of(i)) {
                    Some(i)
                } else if name.is_empty() {
                    None
                } else if names(variants).contains(&name) {
                    (0..variants.len()).find(|&k| variants[k].0 == name && is_of(k))
                } else {
                    first_alike(&own_type(&from.v)?)
                }
            }
        }?;
        // What the union held is a field again.
        let held = passes(&from.v, from.decl.as_ref()).ok()?;
        return copied(&variants[to].1, None, held).map(|v| select(to, v));
    }
    if !from.raw {
        let d = from.decl.clone().or_else(|| own_type(&from.v))?;
        let to = first_alike(&d)?;
        return as_type(&from, &variants[to].1).map(|v| select(to, v));
    }
    if let Some(PvField::Union {
        selector, value, ..
    }) = cur
        && let Some((_, d)) = variants.get(usize::try_from(*selector).unwrap_or(usize::MAX))
    {
        return copied(d, Some(value), Some(from)).map(|v| select(*selector as usize, v));
    }
    (0..variants.len())
        .find_map(|i| copied(&variants[i].1, None, Some(from.clone())).map(|v| select(i, v)))
}

fn sent(v: &PvField, d: &FieldDesc) -> Vec<u8> {
    let mut out = Vec::new();
    encode_pv_field(v, d, ByteOrder::Little, &mut out).unwrap();
    out
}

/// `got` is what the model makes of the same input: refused by both, or the
/// same bytes on the wire, which read back as they are.
fn check(
    dst: &FieldDesc,
    got: Option<PvField>,
    model: Option<PvField>,
) -> Result<(), TestCaseError> {
    let (Some(v), Some(m)) = (&got, &model) else {
        prop_assert_eq!(got, model);
        return Ok(());
    };
    prop_assert!(is(v, dst), "not of its type: {:?}", v);
    prop_assert!(value_matches_descriptor(v, dst).is_ok());
    let bytes = sent(v, dst);
    prop_assert_eq!(&bytes, &sent(m, dst), "got {:?}, model {:?}", v, m);
    let back = decode_pv_field(dst, &mut Cursor::new(&bytes[..]), ByteOrder::Little).unwrap();
    prop_assert_eq!(sent(&back, dst), bytes);
    Ok(())
}

fn field_of(d: FieldDesc) -> FieldDesc {
    FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![("value".to_string(), d)].into(),
    }
}

fn holding(d: &FieldDesc, v: PvField, marked: bool) -> Value {
    let mut s = PvStructure::new("");
    s.fields.push(("value".into(), v));
    let mut marks = BitSet::new();
    if marked {
        marks.set(1);
    }
    Value::from_parts(field_of(d.clone()), PvField::Structure(s), marks)
}

fn check_copy(choices: &[u8], mistyped: usize) -> Result<(), TestCaseError> {
    let mut g = Gen {
        choices: choices.iter(),
        mistyped,
        every: false,
    };
    let src_ty = g.ty(3);
    let dst = match g.pick(4) {
        0 | 1 => src_ty.clone(),
        2 => FieldDesc::Variant,
        _ => g.ty(3),
    };
    let src = g.value(&src_ty, 3);
    g.mistyped = 0;
    let cur = g.value(&dst, 2);

    let input = format!("{src_ty} <- {src:?}\n into {dst} holding {cur:?}");
    let declared = passes(
        &src,
        Some(&src_ty).filter(|d| **d != FieldDesc::Variant || is(&src, d)),
    );
    let model = declared
        .ok()
        .and_then(|from| copied(&dst, Some(&cur), from));
    if !matches!(src_ty, FieldDesc::Structure { .. }) {
        let mut to = holding(&dst, cur.clone(), false);
        let got = to.assign(&holding(&src_ty, src.clone(), true));
        let got = got.ok().map(|()| to.lookup("value").unwrap().clone());
        check(&dst, got, model.clone())
            .map_err(|e| TestCaseError::fail(format!("assign: {e}\n{input}")))?;
    }
    let got = copy_in_field(&dst, Some(&cur), Some(&src_ty), &src);
    check(&dst, got, model).map_err(|e| TestCaseError::fail(format!("declared: {e}\n{input}")))?;

    let as_dst = Some(&dst).filter(|d| is(&src, d));
    let model = passes(&src, as_dst)
        .ok()
        .and_then(|from| copied(&dst, Some(&cur), from));
    check(&dst, copy_in_field(&dst, Some(&cur), None, &src), model)
        .map_err(|e| TestCaseError::fail(format!("undeclared: {e}\n{input}")))
}

/// The marked members of `src`, of type `from`, copied into `dst`, each into
/// its place there. `None` where one is refused.
fn assigned(
    from: &Members,
    src: &PvStructure,
    dst: Option<(&Members, &mut PvStructure)>,
    (from_bit, to_bit): (usize, usize),
    marks: &BitSet,
    marked: &mut BitSet,
) -> Option<()> {
    let bit_in =
        |m: &Members, i: usize| 1 + m[..i].iter().map(|(_, d)| d.total_bits()).sum::<usize>();
    let (to, mut dst) = dst.map_or((&[][..], None), |(m, s)| (m, Some(s)));
    for (i, (_, d)) in from.iter().enumerate() {
        let bit = from_bit + bit_in(from, i);
        let v = paired(&names(from), i, &names(&src.fields)).map(|k| &src.fields[k].1);
        let place = placed(&names(from), i, &names(to));
        let place_bit = place.map(|k| to_bit + bit_in(to, k));
        if let FieldDesc::Structure { fields, .. } = d {
            if marks.get(bit) && v.is_some() {
                place_bit.into_iter().for_each(|b| marked.set(b));
            }
            let none = PvStructure::new("");
            let row = match v {
                Some(PvField::Structure(s)) => s,
                _ => &none,
            };
            let below = match (place, &mut dst) {
                (Some(k), Some(s)) => match (&to[k].1, &mut s.fields[k].1) {
                    (FieldDesc::Structure { fields, .. }, PvField::Structure(s)) => {
                        Some((&fields[..], s))
                    }
                    _ => None,
                },
                _ => None,
            };
            let bits = (bit, place_bit.unwrap_or(0));
            assigned(fields, row, below, bits, marks, marked)?;
        } else if marks.get(bit) {
            let k = place?;
            let Some(v) = v else { continue };
            let slot = &mut dst.as_mut()?.fields[k].1;
            let decl = Some(d).filter(|d| **d != FieldDesc::Variant || is(v, d));
            *slot = copied(&to[k].1, Some(slot), passes(v, decl).ok()?)?;
            marked.set(place_bit?);
        }
    }
    Some(())
}

fn check_assign(choices: &[u8], mistyped: usize) -> Result<(), TestCaseError> {
    let mut g = Gen {
        choices: choices.iter(),
        mistyped,
        every: false,
    };
    let from = g.structure(3);
    let to = match g.pick(3) {
        0 | 1 => from.clone(),
        _ => g.structure(3),
    };
    let marks =
        (1..from.total_bits())
            .filter(|_| g.pick(3) != 1)
            .fold(BitSet::new(), |mut marks, bit| {
                marks.set(bit);
                marks
            });
    let (
        FieldDesc::Structure { fields, .. },
        FieldDesc::Structure {
            struct_id,
            fields: places,
        },
    ) = (&from, &to)
    else {
        unreachable!()
    };
    let src = g.row("", fields, 2);
    g.mistyped = 0;
    let cur = g.row(struct_id, places, 2);
    let input = format!("{from} <- {src:?} {marks:?}\n into {to} holding {cur:?}");

    let (mut model, mut marked) = (cur.clone(), BitSet::new());
    let done = assigned(
        fields,
        &src,
        Some((places, &mut model)),
        (0, 0),
        &marks,
        &mut marked,
    );
    let mut got = Value::from_parts(to.clone(), PvField::Structure(cur), BitSet::new());
    let src = Value::from_parts(from, PvField::Structure(src), marks);
    let copied = got.assign(&src).ok().map(|()| {
        let (_, v, marks) = got.into_parts();
        (v, marks)
    });
    let at = |e| TestCaseError::fail(format!("{e}\n{input}"));
    if let (Some((_, got)), Some(())) = (&copied, done) {
        (|| {
            prop_assert_eq!(got, &marked);
            Ok(())
        })()
        .map_err(at)?;
    }
    check(
        &to,
        copied.map(|(v, _)| v),
        done.map(|()| PvField::Structure(model)),
    )
    .map_err(at)
}

/// What goes on the wire for `v` as a `d`: each part of it that fits as it
/// is, the others as what they convert to.
fn on_wire(v: &PvField, d: &FieldDesc) -> Option<PvField> {
    if value_matches_descriptor(v, d).is_ok() {
        return Some(v.clone());
    }
    let any = |a: &VariantValue| {
        if a.value == PvField::Null {
            return Some(VariantValue::null());
        }
        let d = a.desc.clone().or_else(|| own_type(&a.value))?;
        Some(VariantValue {
            value: on_wire(&a.value, &d)?,
            desc: Some(d),
        })
    };
    let row = |s: &PvStructure, struct_id: &str, fields: &Members| {
        let mut out = PvStructure::new(struct_id);
        for (i, (n, d)) in fields.iter().enumerate() {
            let v = match paired(&names(fields), i, &names(&s.fields)) {
                Some(k) => on_wire(&s.fields[k].1, d)?,
                None => default_value_for(d),
            };
            out.fields.push((n.clone(), v));
        }
        let placed = |i| paired(&names(&s.fields), i, &names(fields)).is_some();
        (0..s.fields.len()).all(placed).then_some(out)
    };
    match (v, d) {
        (PvField::Structure(s), FieldDesc::Structure { struct_id, fields }) => {
            return row(s, struct_id, fields).map(PvField::Structure);
        }
        (PvField::StructureArray(rows), FieldDesc::StructureArray { struct_id, fields }) => {
            let rows = rows.iter().map(|s| match s {
                Some(s) => row(s, struct_id, fields).map(Some),
                None => Some(None),
            });
            return rows.collect::<Option<_>>().map(PvField::StructureArray);
        }
        (
            PvField::Union {
                selector,
                variant_name,
                value,
            },
            FieldDesc::Union { variants, .. },
        ) => {
            if **value == PvField::Null {
                return Some(default_value_for(d));
            }
            if let Some((n, d)) = variants.get(*selector as usize)
                && (variant_name.is_empty() || variant_name == n || goes_as(value, d))
            {
                return Some(PvField::Union {
                    selector: *selector,
                    variant_name: n.clone(),
                    value: Box::new(on_wire(value, d)?),
                });
            }
        }
        (PvField::UnionArray(items), FieldDesc::UnionArray { .. }) => {
            let one = element_of(d).unwrap();
            let items = items.iter().map(|e| {
                let Some(e) = e else { return Some(None) };
                let held = PvField::Union {
                    selector: e.selector,
                    variant_name: e.variant_name.clone(),
                    value: Box::new(e.value.clone()),
                };
                match on_wire(&held, &one)? {
                    PvField::Union {
                        selector,
                        variant_name,
                        value,
                    } => Some(Some(UnionItem {
                        selector,
                        variant_name,
                        value: *value,
                    })),
                    _ => None,
                }
            });
            return items.collect::<Option<_>>().map(PvField::UnionArray);
        }
        (PvField::Variant(a), FieldDesc::Variant) => {
            return any(a).map(|a| PvField::Variant(Box::new(a)));
        }
        (PvField::VariantArray(items), FieldDesc::VariantArray) => {
            let items = items.iter().map(|a| match a {
                Some(a) => any(a).map(Some),
                None => Some(None),
            });
            return items.collect::<Option<_>>().map(PvField::VariantArray);
        }
        _ => {}
    }
    copied(d, None, passes(v, None).ok()?)
}

/// A value goes on the wire when it fits its type or converts to it, as what
/// it fits or converts to; one that does neither leaves the buffer as it was.
fn check_encode(choices: &[u8], mistyped: usize) -> Result<(), TestCaseError> {
    let mut g = Gen {
        choices: choices.iter(),
        mistyped,
        every: false,
    };
    let src_ty = g.ty(3);
    let dst = match g.pick(3) {
        0 | 1 => src_ty.clone(),
        _ => g.ty(3),
    };
    let src = g.value(&src_ty, 3);
    let input = format!("{src:?}\n as {dst}");
    let fail = |what: &str| Err(TestCaseError::fail(format!("{what}\n{input}")));

    let want = on_wire(&src, &dst);
    let mut out = vec![0xA5];
    let got = encode_pv_field(&src, &dst, ByteOrder::Little, &mut out);
    let Some(want) = want else {
        prop_assert_eq!(out, [0xA5], "sent, but does not convert\n{}", input);
        prop_assert!(got.is_err());
        return Ok(());
    };
    if let Err(e) = got {
        return fail(&format!("goes as {want:?}, but {e}"));
    }
    let mut rest = Cursor::new(&out[1..]);
    let back = decode_pv_field(&dst, &mut rest, ByteOrder::Little).unwrap();
    prop_assert_eq!(rest.position() as usize, out.len() - 1);
    if sent(&want, &dst) != out[1..] || sent(&back, &dst) != out[1..] {
        return fail(&format!("goes as {want:?}, sent {back:?}"));
    }
    prop_assert!(is(&back, &dst), "{:?} is not of its type\n{}", back, input);
    Ok(())
}

/// An `any` of type T holding v goes out as T and then as a member of type T
/// holding v does, or neither goes, wherever the `any` is.
fn check_any(choices: &[u8], mistyped: usize) -> Result<(), TestCaseError> {
    let mut g = Gen {
        choices: choices.iter(),
        mistyped,
        every: false,
    };
    let d = g.ty(3);
    let v = g.value(&d, 3);
    if v == PvField::Null {
        return Ok(());
    }
    let encoded = |v: &PvField, d: &FieldDesc| {
        let mut out = Vec::new();
        let sent = encode_pv_field(v, d, ByteOrder::Little, &mut out);
        sent.ok().map(|()| out)
    };
    let typed = |d: &FieldDesc, body: Vec<u8>| {
        let mut out = Vec::new();
        encode_type_desc(d, ByteOrder::Little, &mut out);
        out.extend(body);
        out
    };
    let any = VariantValue {
        desc: Some(d.clone()),
        value: v.clone(),
    };
    let one = PvField::Variant(Box::new(any.clone()));
    let mut row = PvStructure::new("");
    row.fields.push(("a".into(), one.clone()));
    let member = vec![("a".to_string(), FieldDesc::Variant)];
    let nested = VariantValue {
        desc: Some(FieldDesc::Variant),
        value: one.clone(),
    };

    // A put into a member looks each name up, so it takes a repeated one the
    // encoder refuses.
    let sent = encoded(&v, &d).map(|body| typed(&d, body));
    let put = copy_in_field(&d, None, None, &v).and_then(|v| encoded(&v, &d));
    let put = put.map(|body| typed(&d, body));
    let after = |head: &[u8]| {
        let after = |w: &Vec<u8>| [head, w].concat();
        [sent.as_ref().map(after), put.as_ref().map(after)]
    };
    let nested_head = typed(&FieldDesc::Variant, Vec::new());
    let (struct_id, fields) = (String::new(), member.clone().into());
    let cases = [
        (one.clone(), FieldDesc::Variant, after(&[])),
        (
            PvField::Variant(Box::new(nested)),
            FieldDesc::Variant,
            after(&nested_head),
        ),
        (
            PvField::VariantArray(vec![Some(any)]),
            FieldDesc::VariantArray,
            after(&[1, 1]),
        ),
        (
            PvField::Structure(row),
            FieldDesc::Structure { struct_id, fields },
            after(&[]),
        ),
        (
            PvField::Union {
                selector: 0,
                variant_name: "a".into(),
                value: Box::new(one),
            },
            FieldDesc::Union {
                struct_id: String::new(),
                variants: member,
            },
            after(&[0]),
        ),
    ];
    for (v, d, [sent, put]) in cases {
        prop_assert_eq!(&encoded(&v, &d), &sent, "sent: {:?}", v);
        let stored = copy_in_field(&d, None, None, &v).and_then(|v| encoded(&v, &d));
        prop_assert_eq!(&stored, &put, "put, then sent: {:?}", v);
        prop_assert_eq!(
            value_goes_as(&v, &d).is_ok(),
            sent.is_some(),
            "fits: {:?}",
            v
        );
    }
    Ok(())
}

/// Whether `b` says what `a` does, a number in whatever type holds it. What
/// an `any` with a type holds is [`check_any`]'s.
fn says(a: &PvField, b: &PvField) -> bool {
    let scalar = |a: &ScalarValue, b: &ScalarValue| match (a, b) {
        (ScalarValue::Int(a), ScalarValue::Double(b)) => f64::from(*a) == *b,
        (a, b) => a == b,
    };
    let array = |v: &PvField| match v {
        PvField::ScalarArray(x) => Some(x.clone()),
        PvField::ScalarArrayTyped(x) => Some(x.to_scalar_values()),
        _ => None,
    };
    if let (Some(a), Some(b)) = (array(a), array(b)) {
        return a.len() == b.len() && a.iter().zip(&b).all(|(a, b)| scalar(a, b));
    }
    if let (Some(a), Some(b)) = (elements(a), elements(b)) {
        return a.len() == b.len() && a.iter().zip(&b).all(|(a, b)| says(a, b));
    }
    let is_none = |v: &PvField| match v {
        PvField::Variant(any) => any.value == PvField::Null,
        PvField::Union { value, .. } => **value == PvField::Null,
        v => *v == PvField::Null,
    };
    if is_none(a) || is_none(b) {
        return is_none(a) && is_none(b);
    }
    match (a, b) {
        (PvField::Scalar(a), PvField::Scalar(b)) => scalar(a, b),
        (PvField::Structure(a), PvField::Structure(b)) => {
            let (here, there) = (names(&a.fields), names(&b.fields));
            let same = |(i, (_, v)): (usize, &(String, PvField))| {
                paired(&here, i, &there).is_some_and(|k| says(v, &b.fields[k].1))
            };
            a.struct_id == b.struct_id
                && here.len() == there.len()
                && a.fields.iter().enumerate().all(same)
        }
        (PvField::Variant(a), PvField::Variant(b)) => a.desc.is_some() || says(&a.value, &b.value),
        // Beside an `any`, the same member of another row goes out as one,
        // which holds what a union selects.
        (PvField::Union { value, .. }, PvField::Variant(b)) => says(value, &b.value),
        (a, PvField::Variant(b)) => says(a, &b.value),
        _ => false,
    }
}

fn check_untyped(choices: &[u8], mistyped: usize) -> Result<(), TestCaseError> {
    let mut g = Gen {
        choices: choices.iter(),
        mistyped,
        every: false,
    };
    let d = g.ty(3);
    let value = g.value(&d, 3);
    let has_type = value == PvField::Null || own_type(&value).is_some();
    let any = PvField::Variant(Box::new(VariantValue { desc: None, value }));
    let mut out = Vec::new();
    if encode_pv_field(&any, &FieldDesc::Variant, ByteOrder::Little, &mut out).is_err() {
        prop_assert!(on_wire(&any, &FieldDesc::Variant).is_none(), "{:?}", any);
        return Ok(());
    }
    prop_assert!(has_type, "sent without a type: {:?}", any);
    let mut cur = Cursor::new(&out[..]);
    let back = decode_pv_field(&FieldDesc::Variant, &mut cur, ByteOrder::Little).unwrap();
    prop_assert!(says(&any, &back), "{:?} arrives as {:?}", any, back);
    Ok(())
}

/// What was read off the wire goes out again as the same bytes under the type
/// it came with, a pvRequest too.
fn check_again(choices: &[u8]) -> Result<(), TestCaseError> {
    let mut g = Gen {
        choices: choices.iter(),
        mistyped: 0,
        every: true,
    };
    let d = g.ty(3);
    let v = g.value(&d, 3);
    for order in [ByteOrder::Little, ByteOrder::Big] {
        let mut came = Vec::new();
        encode_type_desc(&d, order, &mut came);
        let value_at = came.len();
        encode_pv_field(&v, &d, order, &mut came).unwrap();

        let mut cur = Cursor::new(&came[..]);
        let desc = decode_type_desc(&mut cur, order).unwrap();
        let value = decode_pv_field(&desc, &mut cur, order).unwrap();
        prop_assert_eq!(cur.position() as usize, came.len());

        let mut again = Vec::new();
        encode_pv_field(&value, &desc, order, &mut again).unwrap();
        prop_assert_eq!(&again, &came[value_at..], "{:?}", value);
        let request = PvField::Variant(Box::new(VariantValue {
            desc: Some(desc),
            value,
        }));
        let again = encode_pv_request_value(&request, order).unwrap();
        prop_assert_eq!(&again, &came, "{:?}", request);
    }
    Ok(())
}

proptest! {
    #![proptest_config(ProptestConfig { failure_persistence: None, ..ProptestConfig::with_cases(20_000) })]

    #[test]
    fn a_value_copies_in_as_the_model_does(
        choices in proptest::collection::vec(any::<u8>(), 0..160),
    ) {
        check_copy(&choices, 0)?;
        check_assign(&choices, 0)?;
    }

    #[test]
    fn a_value_read_goes_out_again_as_it_came(
        choices in proptest::collection::vec(any::<u8>(), 0..512),
    ) {
        check_again(&choices)?;
    }

    #[test]
    fn a_value_encodes_when_it_fits_or_converts(
        choices in proptest::collection::vec(any::<u8>(), 0..160),
    ) {
        check_encode(&choices, 0)?;
    }

    #[test]
    fn an_any_goes_out_as_a_member_of_its_type(
        choices in proptest::collection::vec(any::<u8>(), 0..160),
        mistyped in 2usize..12,
    ) {
        check_any(&choices, mistyped)?;
    }

    #[test]
    fn an_any_without_a_type_arrives_as_the_value_it_holds(
        choices in proptest::collection::vec(any::<u8>(), 0..160),
        mistyped in 2usize..12,
    ) {
        check_untyped(&choices, mistyped)?;
    }

    #[test]
    fn a_mistyped_value_encodes_when_it_fits_or_converts(
        choices in proptest::collection::vec(any::<u8>(), 0..160),
        mistyped in 3usize..12,
    ) {
        check_encode(&choices, mistyped)?;
    }

    #[test]
    fn a_mistyped_value_copies_in_as_the_model_does(
        choices in proptest::collection::vec(any::<u8>(), 0..160),
        mistyped in 3usize..12,
    ) {
        check_copy(&choices, mistyped)?;
        check_assign(&choices, mistyped)?;
    }
}
