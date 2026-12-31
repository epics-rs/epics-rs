//! Check that a [`PvField`] value
//! structurally matches a [`FieldDesc`].
//!
//! It holds for a value the encoder writes as it is; what it refuses,
//! [`encode_pv_field`] converts to the type or refuses as well. The
//! two trees are walked together, so a leaf of another type under a
//! structure of the right id is found. An `any` brings its own type, and
//! what it holds is checked against that. A `Null` fits only an `any`:
//! pvxs allocates storage per member and has no nested null
//! (`data.cpp:96-121`).

use std::borrow::Cow;

use super::encode::encode_pv_field;
use super::field::{TextParts, member_of_text};
use super::{FieldDesc, PvField, PvStructure, ScalarValue, VariantValue};
use crate::proto::{BitSet, ByteOrder};

/// Reason a value does not fit a descriptor.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum ValueDescMismatch {
    #[error("descriptor type {desc} does not match value variant {value}")]
    VariantMismatch {
        desc: &'static str,
        value: &'static str,
    },
    #[error("scalar type {desc:?} does not match value scalar type {value:?}")]
    ScalarTypeMismatch {
        desc: super::ScalarType,
        value: super::ScalarType,
    },
    #[error("structure id mismatch: descriptor `{desc_id}`, value `{value_id}`")]
    StructureIdMismatch { desc_id: String, value_id: String },
    #[error("union selector {selector} out of range ({variants} variant(s))")]
    UnionSelectorOutOfRange { selector: i32, variants: usize },
    #[error("value is missing descriptor field `{name}`")]
    MissingField { name: String },
    #[error("value carries field `{name}` not present in the descriptor")]
    UnexpectedField { name: String },
    #[error("an `any` holds a value without its type: {0}")]
    UntypedAny(String),
}

/// Whether an `any` that goes out as the type given may hold the value.
type AnyRule = fn(&PvField, &FieldDesc) -> Result<(), ValueDescMismatch>;

/// `Ok` when `value` is a value of type `desc` as it stands, with nothing
/// to convert.
pub fn value_matches_descriptor(
    value: &PvField,
    desc: &FieldDesc,
) -> Result<(), ValueDescMismatch> {
    fits(value, desc, value_matches_descriptor)
}

/// [`value_matches_descriptor`], but for what an `any` holds, which need
/// only encode as the type the `any` goes out with.
pub(crate) fn value_goes_as(value: &PvField, desc: &FieldDesc) -> Result<(), ValueDescMismatch> {
    fits(value, desc, |held, d| match value_goes_as(held, d) {
        Err(_) if matches!(held, PvField::Null) => Ok(()),
        Err(_) if encode_pv_field(held, d, ByteOrder::Little, &mut Vec::new()).is_ok() => Ok(()),
        done => done,
    })
}

fn fits(value: &PvField, desc: &FieldDesc, held: AnyRule) -> Result<(), ValueDescMismatch> {
    match (value, desc) {
        // Scalar
        (PvField::Scalar(v), FieldDesc::Scalar(t)) => {
            let v_ty = scalar_type_of(v);
            if v_ty == *t {
                Ok(())
            } else {
                Err(ValueDescMismatch::ScalarTypeMismatch {
                    desc: *t,
                    value: v_ty,
                })
            }
        }
        // An empty enum-tagged array carries no
        // element type and so always fits.
        (PvField::ScalarArray(items), FieldDesc::ScalarArray(st)) => {
            match items.iter().map(scalar_type_of).find(|t| t != st) {
                Some(value) => Err(ValueDescMismatch::ScalarTypeMismatch { desc: *st, value }),
                None => Ok(()),
            }
        }
        (PvField::ScalarArrayTyped(arr), FieldDesc::ScalarArray(st)) => {
            if arr.scalar_type() == *st {
                Ok(())
            } else {
                Err(ValueDescMismatch::ScalarTypeMismatch {
                    desc: *st,
                    value: arr.scalar_type(),
                })
            }
        }
        (PvField::Structure(s), FieldDesc::Structure { struct_id, fields }) => {
            members_match(s, struct_id, fields, held)
        }
        // Structure array: every present element must carry the
        // descriptor's element `struct_id`, then match its field list.
        // pvxs encodes a present StructA element only after asserting the
        // element value's descriptor IS the array element descriptor
        // (dataencode.cpp:354-365), and decodes each element under that
        // descriptor's id (dataencode.cpp:607-618) — the element body
        // carries no id of its own. Checking only the field list let an
        // `other_t` element ride out under a `row_t[]` descriptor: local
        // diagnostics see `other_t`, every peer decodes `row_t`. A `None`
        // (absent) element emits a presence byte only and cannot corrupt.
        (PvField::StructureArray(items), FieldDesc::StructureArray { struct_id, fields }) => {
            let mut rows = items.iter().flatten();
            rows.try_for_each(|row| members_match(row, struct_id, fields, held))
        }
        (
            PvField::Union {
                selector, value, ..
            },
            FieldDesc::Union { variants, .. },
        ) => check_union_selector(*selector, value, variants, held),
        (PvField::UnionArray(items), FieldDesc::UnionArray { variants, .. }) => {
            for it in items.iter().flatten() {
                check_union_selector(it.selector, &it.value, variants, held)?;
            }
            Ok(())
        }
        (PvField::Variant(any), FieldDesc::Variant) => check_any(any, held),
        (PvField::VariantArray(items), FieldDesc::VariantArray) => {
            let mut items = items.iter().flatten();
            items.try_for_each(|any| check_any(any, held))
        }
        // Null value with any descriptor: allowed only for an
        // unspecified Variant slot (pvxs writes 0xFF for null Any).
        (PvField::Null, FieldDesc::Variant) => Ok(()),
        (val, desc) => Err(ValueDescMismatch::VariantMismatch {
            desc: desc_label(desc),
            value: value_label(val),
        }),
    }
}

/// Copy the marked subtrees of `delta` into `cur`, in place — pvxs
/// `Value::assign`, which is what `SharedPV::post` does to its stored
/// value (`sharedpv.cpp:431`). `marks` uses the wire bit numbering of
/// `desc` (root 0, depth-first): a set structure bit copies the whole
/// subtree, a set leaf bit copies that leaf, and an unmarked leaf of
/// `delta` is neither read nor checked. Every marked subtree is checked
/// against its descriptor, as [`value_matches_descriptor`] but that what an
/// `any` holds need only encode as its type, before anything is copied, so
/// on `Err` `cur` is untouched. A marked subtree that `delta` lacks is
/// `MissingField`; a non-structure where a marked bit lies below is
/// `VariantMismatch`. `cur` must fit `desc`, as an opened value does; a
/// marked child it lacks is appended.
pub fn apply_marked_delta(
    desc: &FieldDesc,
    marks: &crate::proto::BitSet,
    bit_offset: usize,
    delta: &PvField,
    cur: &mut PvField,
) -> Result<(), ValueDescMismatch> {
    check_marked(desc, marks, bit_offset, delta)?;
    copy_marked(desc, marks, bit_offset, delta, cur);
    Ok(())
}

fn check_marked(
    desc: &FieldDesc,
    marks: &crate::proto::BitSet,
    bit: usize,
    delta: &PvField,
) -> Result<(), ValueDescMismatch> {
    if marks.get(bit) {
        return value_goes_as(delta, desc);
    }
    let FieldDesc::Structure { fields, .. } = desc else {
        return Ok(());
    };
    let marked_below = |start: usize, end: usize| (start..end).any(|b| marks.get(b));
    let PvField::Structure(s) = delta else {
        return if marked_below(bit + 1, bit + desc.total_bits()) {
            Err(ValueDescMismatch::VariantMismatch {
                desc: desc_label(desc),
                value: value_label(delta),
            })
        } else {
            Ok(())
        };
    };
    let mut child_bit = bit + 1;
    let mut pairing = Pairing::default();
    for (i, (name, child_desc)) in fields.iter().enumerate() {
        let span = child_desc.total_bits();
        match pairing.find(fields, i, &s.fields) {
            Some(at) => check_marked(child_desc, marks, child_bit, &s.fields[at].1)?,
            None => {
                if marked_below(child_bit, child_bit + span) {
                    return Err(ValueDescMismatch::MissingField { name: name.clone() });
                }
            }
        }
        child_bit += span;
    }
    Ok(())
}

/// [`apply_marked_delta`] for a `delta` known to fit `desc`, as a decoded one
/// does.
pub(crate) fn copy_marked(
    desc: &FieldDesc,
    marks: &crate::proto::BitSet,
    bit: usize,
    delta: &PvField,
    cur: &mut PvField,
) {
    if marks.get(bit) {
        cur.clone_from(delta);
        return;
    }
    let FieldDesc::Structure { fields, .. } = desc else {
        return;
    };
    // `check_marked` proved nothing is marked below a non-structure delta.
    let (PvField::Structure(ds), PvField::Structure(cs)) = (delta, cur) else {
        return;
    };
    let mut child_bit = bit + 1;
    let (mut from, mut to) = (Pairing::default(), Pairing::default());
    for (i, (name, child_desc)) in fields.iter().enumerate() {
        if let Some(at) = from.find(fields, i, &ds.fields) {
            let d = &ds.fields[at].1;
            match to.find(fields, i, &cs.fields) {
                Some(at) => copy_marked(child_desc, marks, child_bit, d, &mut cs.fields[at].1),
                None => {
                    let mut c = d.clone();
                    copy_marked(child_desc, marks, child_bit, d, &mut c);
                    cs.fields.push((name.clone(), c));
                }
            }
        }
        child_bit += child_desc.total_bits();
    }
}

/// [`copy_marked`] for marks given as dotted paths, each read as
/// [`FieldDesc::member_of_text`] reads it. One that names no member of `delta`
/// marks nothing.
pub(crate) fn copy_marked_paths(paths: &[String], delta: &PvField, cur: &mut PvField) {
    fn copy_at(places: &[usize], delta: &PvField, cur: &mut PvField) {
        let (Some((&at, below)), PvField::Structure(ds), PvField::Structure(cs)) =
            (places.split_last(), delta, &mut *cur)
        else {
            cur.clone_from(delta);
            return;
        };
        let member = &ds.fields[at];
        match Pairing::default().find(&ds.fields, at, &cs.fields) {
            Some(to) => copy_at(below, &member.1, &mut cs.fields[to].1),
            None => cs.fields.push(member.clone()),
        }
    }
    let mut places = Vec::new();
    for path in paths {
        places.clear();
        let pieces = [path.as_str()];
        let mut parts = TextParts::of(&pieces);
        let (Some(fields), Some(head)) = (delta.members(), parts.next()) else {
            continue;
        };
        let on = &mut |_: &[_], at| places.push(at);
        if member_of_text(fields, head, parts, &PvField::members, on).is_some() {
            copy_at(&places, delta, cur);
        }
    }
}

/// The leaves of `value` that `paths` mark, as [`copy_marked_paths`] reads
/// them, in structures that hold no other member, by one pass over the members
/// at each depth. `None` where that pass cannot tell, since a member's name may
/// hold a dot, and where `value` is no structure.
pub(crate) fn marked_paths_alone(paths: &[String], value: &PvField) -> Option<PvField> {
    let PvField::Structure(s) = value else {
        return None;
    };
    let mut paths: Vec<_> = paths.iter().map(String::as_str).collect();
    let fields = alone_behind(0, &mut paths, &s.fields, &mut false)?;
    let struct_id = s.struct_id.clone();
    Some(PvField::Structure(PvStructure { struct_id, fields }))
}

/// What the paths behind their first `cut` bytes mark of `members`. Sets `lost`
/// where one of them names none.
fn alone_behind(
    cut: usize,
    paths: &mut [&str],
    members: &[(String, PvField)],
    lost: &mut bool,
) -> Option<Vec<(String, PvField)>> {
    fn head(cut: usize, path: &str) -> &str {
        let end = path[cut..].bytes().position(|b| b == b'.');
        &path[cut..end.map_or(path.len(), |end| cut + end)]
    }
    let mut heads: Vec<_> = paths.iter().map(|path| head(cut, path)).collect();
    heads.dedup();
    heads.sort_unstable();
    if heads.windows(2).any(|pair| pair[0] == pair[1]) {
        paths.sort_by_key(|path| head(cut, path));
    }
    // With whether a path of it names no member, once the member is found.
    let mut wanted: Vec<(&str, &mut [&str], Option<bool>)> = paths
        .chunk_by_mut(|a, b| head(cut, a) == head(cut, b))
        .map(|run| (head(cut, run[0]), run, None))
        .collect();
    wanted.sort_unstable_by_key(|(name, ..)| *name);
    let mut left = wanted.len();
    let mut fields = Vec::with_capacity(left);
    for (name, member) in members {
        if left == 0 {
            break;
        }
        let Ok(at) = wanted.binary_search_by_key(&&name[..], |(name, ..)| name) else {
            continue;
        };
        let (_, paths, lacks) = &mut wanted[at];
        // Of members of one name a path means the first.
        if lacks.is_some() {
            continue;
        }
        let lacks = lacks.insert(false);
        left -= 1;
        let end = cut + name.len();
        let below = member.members().unwrap_or_default();
        let whole = paths.iter().filter(|path| path.len() == end).count();
        let alone = if whole == 0 {
            alone_behind(end + 1, paths, below, lacks)?
        } else {
            if whole < paths.len() {
                let mut deeper: Vec<_> = (paths.iter().copied())
                    .filter(|path| path.len() != end)
                    .collect();
                alone_behind(end + 1, &mut deeper, below, lacks)?;
            }
            Vec::new()
        };
        let member = match member {
            _ if whole > 0 => member.clone(),
            PvField::Structure(s) if !alone.is_empty() => PvField::Structure(PvStructure {
                struct_id: s.struct_id.clone(),
                fields: alone,
            }),
            _ => continue,
        };
        fields.push((name.clone(), member));
    }
    for (head, ..) in wanted.iter().filter(|(.., lacks)| *lacks != Some(false)) {
        *lost = true;
        let dotted = |name: &str| name.strip_prefix(head).is_some_and(|n| n.starts_with('.'));
        if members.iter().any(|(name, _)| dotted(name)) {
            return None;
        }
    }
    Some(fields)
}

/// Pairs the members of one member list with another's: the nth member of a
/// name with the nth of that name, which is the same position when both keep
/// their type's order. A type may repeat a name, so a lookup by name alone
/// takes one member for another.
#[derive(Default)]
pub(crate) struct Pairing {
    /// Leading positions known to hold the same name in both lists.
    same: usize,
}

impl Pairing {
    /// The member of `there` that pairs with `here[i]`. One `Pairing` serves
    /// one pair of lists.
    #[inline]
    pub(crate) fn find<A, B>(
        &mut self,
        here: &[(String, A)],
        i: usize,
        there: &[(String, B)],
    ) -> Option<usize> {
        if i == self.same && there.get(i).is_some_and(|t| t.0 == here[i].0) {
            self.same += 1;
            return Some(i);
        }
        self.find_apart(here, i, there)
    }

    #[inline(never)]
    fn find_apart<A, B>(
        &mut self,
        here: &[(String, A)],
        i: usize,
        there: &[(String, B)],
    ) -> Option<usize> {
        while self.same <= i
            && there
                .get(self.same)
                .is_some_and(|t| t.0 == here[self.same].0)
        {
            self.same += 1;
        }
        if i < self.same {
            return Some(i);
        }
        if self.same == there.len() {
            return None;
        }
        let name = &here[i].0;
        let nth = here[self.same..i].iter().filter(|m| m.0 == *name).count();
        (self.same..there.len())
            .filter(|&at| there[at].0 == *name)
            .nth(nth)
    }
}

/// Where the members of one type are in another, by [`Pairing`] level by
/// level: how marks made under the one are read under the other.
#[derive(Debug, Clone)]
pub(crate) struct Renumber(
    /// The other type's bit for each of this one's; `None` for equal types.
    Option<Vec<Option<usize>>>,
);

impl Renumber {
    pub(crate) fn between(from: &FieldDesc, to: &FieldDesc) -> Self {
        fn pair(
            from: &FieldDesc,
            bit: usize,
            to: &FieldDesc,
            at: usize,
            map: &mut [Option<usize>],
        ) {
            map[bit] = Some(at);
            let (
                FieldDesc::Structure { fields: here, .. },
                FieldDesc::Structure { fields: there, .. },
            ) = (from, to)
            else {
                return;
            };
            let mut starts = Vec::with_capacity(there.len());
            there.iter().fold(at + 1, |start, (_, child)| {
                starts.push(start);
                start + child.total_bits()
            });
            let mut bit = bit + 1;
            let mut pairing = Pairing::default();
            for (i, (_, child)) in here.iter().enumerate() {
                if let Some(n) = pairing.find(here, i, there) {
                    pair(child, bit, &there[n].1, starts[n], map);
                }
                bit += child.total_bits();
            }
        }
        if std::ptr::eq(from, to) || from == to {
            return Self(None);
        }
        let mut map = vec![None; from.total_bits()];
        pair(from, 0, to, 0, &mut map);
        Self(Some(map))
    }

    /// `marks` in the other type's numbering, less those it has no member for.
    pub(crate) fn apply<'a>(&self, marks: &'a BitSet) -> Cow<'a, BitSet> {
        let Some(map) = &self.0 else {
            return Cow::Borrowed(marks);
        };
        let mut out = BitSet::new();
        for bit in marks.iter() {
            if let Some(&Some(bit)) = map.get(bit) {
                out.set(bit);
            }
        }
        Cow::Owned(out)
    }
}

/// Whether `s` is a structure of type `struct_id`/`fields`.
///
/// A full value must carry the descriptor's exact member set: every
/// descriptor field present (and fitting), and no field the descriptor
/// does not name.
///
/// pvxs allocates typed storage for every descriptor member when a
/// `Value` is built (`data.cpp:96-121`) and resolves field access only
/// through the descriptor's `mlookup` table (`data.cpp:827-852`), so a
/// posted value's member set is structurally the descriptor's — never a
/// subset or superset. `SharedPV::post` accepts only the exact opened
/// descriptor (`sharedpv.cpp:417-431`).
///
/// This is the FULL-value contract. Partial PUT deltas are not checked
/// here: they ride a separate changed-BitSet representation and are
/// merged against the prior complete value (`fill_unmarked_from_prior`)
/// into a complete value *before* reaching this check — so a checked
/// path only ever validates a structurally-complete value.
pub(super) fn structure_matches(
    s: &PvStructure,
    struct_id: &str,
    fields: &[(String, FieldDesc)],
) -> Result<(), ValueDescMismatch> {
    members_match(s, struct_id, fields, value_matches_descriptor)
}

fn members_match(
    s: &PvStructure,
    struct_id: &str,
    fields: &[(String, FieldDesc)],
    held: AnyRule,
) -> Result<(), ValueDescMismatch> {
    if s.struct_id != struct_id {
        return Err(ValueDescMismatch::StructureIdMismatch {
            desc_id: struct_id.to_string(),
            value_id: s.struct_id.clone(),
        });
    }
    let mut pairing = Pairing::default();
    for (i, (name, child_desc)) in fields.iter().enumerate() {
        match pairing.find(fields, i, &s.fields) {
            Some(at) => fits(&s.fields[at].1, child_desc, held)?,
            None => return Err(ValueDescMismatch::MissingField { name: name.clone() }),
        }
    }
    if s.fields.len() == fields.len() {
        return Ok(());
    }
    let mut pairing = Pairing::default();
    match (0..s.fields.len()).find(|&i| pairing.find(&s.fields, i, fields).is_none()) {
        Some(i) => Err(ValueDescMismatch::UnexpectedField {
            name: s.fields[i].0.clone(),
        }),
        None => Ok(()),
    }
}

/// Validate a union selector and, when it selects a variant, the held
/// value against that variant's descriptor.
///
/// pvxs decode treats the null selector (`-1` Size sentinel) as null but
/// FAULTS an out-of-range selector — `dataencode.cpp:520-538` for `Union`
/// and `:624-650` for present `UnionA` elements.
fn check_union_selector(
    selector: i32,
    value: &PvField,
    variants: &[(String, FieldDesc)],
    held: AnyRule,
) -> Result<(), ValueDescMismatch> {
    if selector < 0 {
        return Ok(()); // null union — the 0xFF marker, no value bytes
    }
    match variants.get(selector as usize) {
        Some((_, vdesc)) => fits(value, vdesc, held),
        None => Err(ValueDescMismatch::UnionSelectorOutOfRange {
            selector,
            variants: variants.len(),
        }),
    }
}

fn check_any(any: &VariantValue, held: AnyRule) -> Result<(), ValueDescMismatch> {
    if any.desc.is_none() && matches!(any.value, PvField::Null) {
        return Ok(());
    }
    match any.value_type() {
        Ok(desc) => held(&any.value, &desc),
        Err(why) => Err(ValueDescMismatch::UntypedAny(why)),
    }
}

fn scalar_type_of(v: &ScalarValue) -> super::ScalarType {
    use super::ScalarType as S;
    match v {
        ScalarValue::Boolean(_) => S::Boolean,
        ScalarValue::Byte(_) => S::Byte,
        ScalarValue::UByte(_) => S::UByte,
        ScalarValue::Short(_) => S::Short,
        ScalarValue::UShort(_) => S::UShort,
        ScalarValue::Int(_) => S::Int,
        ScalarValue::UInt(_) => S::UInt,
        ScalarValue::Long(_) => S::Long,
        ScalarValue::ULong(_) => S::ULong,
        ScalarValue::Float(_) => S::Float,
        ScalarValue::Double(_) => S::Double,
        ScalarValue::String(_) => S::String,
    }
}

pub(super) fn value_label(v: &PvField) -> &'static str {
    match v {
        PvField::Scalar(_) => "Scalar",
        PvField::ScalarArray(_) => "ScalarArray",
        PvField::ScalarArrayTyped(_) => "ScalarArrayTyped",
        PvField::Structure(_) => "Structure",
        PvField::StructureArray(_) => "StructureArray",
        PvField::Union { .. } => "Union",
        PvField::UnionArray(_) => "UnionArray",
        PvField::Variant(_) => "Variant",
        PvField::VariantArray(_) => "VariantArray",
        PvField::Null => "Null",
    }
}

fn desc_label(d: &FieldDesc) -> &'static str {
    match d {
        FieldDesc::Scalar(_) => "Scalar",
        FieldDesc::ScalarArray(_) => "ScalarArray",
        FieldDesc::Structure { .. } => "Structure",
        FieldDesc::StructureArray { .. } => "StructureArray",
        FieldDesc::Union { .. } => "Union",
        FieldDesc::UnionArray { .. } => "UnionArray",
        FieldDesc::Variant => "Variant",
        FieldDesc::VariantArray => "VariantArray",
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pvdata::{ScalarType, UnionItem, VariantValue};

    const NT_SCALAR: &str = "epics:nt/NTScalar:1.0";

    fn nt_scalar_desc(value_ty: ScalarType) -> FieldDesc {
        FieldDesc::Structure {
            struct_id: NT_SCALAR.to_string(),
            fields: vec![("value".to_string(), FieldDesc::Scalar(value_ty))].into(),
        }
    }

    fn nt_scalar_value(value: ScalarValue) -> PvField {
        let mut s = PvStructure::new(NT_SCALAR);
        s.set("value", PvField::Scalar(value));
        PvField::Structure(s)
    }

    /// The marked leaves come out in the structures around them, one of a kind
    /// that has no members of its own whole.
    #[test]
    fn the_marked_paths_alone_are_every_marked_leaf_and_no_other() {
        let int = |n| PvField::Scalar(ScalarValue::Int(n));
        let of = |id: &str, fields: &[(&str, PvField)]| {
            let mut s = PvStructure::new(id);
            (fields.iter()).for_each(|(name, f)| s.fields.push((name.to_string(), f.clone())));
            s
        };
        let elements = PvField::StructureArray(vec![Some(of("e", &[("k", int(5))]))]);
        let union = PvField::Union {
            selector: 1,
            variant_name: "y".into(),
            value: Box::new(int(6)),
        };
        let any = PvField::Variant(Box::new(VariantValue {
            desc: Some(FieldDesc::Scalar(ScalarType::Int)),
            value: int(7),
        }));
        let time = of("time_t", &[("s", int(1)), ("ns", int(2))]);
        let a = of(
            "a_t",
            &[
                ("value", int(3)),
                ("time", PvField::Structure(time.clone())),
            ],
        );
        let value = PvField::Structure(of(
            "group",
            &[
                ("a", PvField::Structure(a.clone())),
                ("b", int(4)),
                ("x", elements.clone()),
                ("u", union.clone()),
                ("v", any.clone()),
                ("b1", int(8)),
                ("b10", int(9)),
                ("b[1]", int(10)),
                ("b[10]", int(11)),
            ],
        ));
        let nanoseconds = of("time_t", &[("ns", int(2))]);
        let in_a = |fields: &[(&str, PvField)]| PvField::Structure(of("a_t", fields));
        for (paths, fields) in [
            (&[][..], vec![]),
            (&["", "nowhere", "a.nowhere"], vec![]),
            (&["b", "nowhere"], vec![("b", int(4))]),
            (&["b.nowhere", "a.value.nowhere", "x[0].k"], vec![]),
            (&["x[0].k", "x", "b.nowhere"], vec![("x", elements.clone())]),
            (
                &["b", "b1", "b10"],
                vec![("b", int(4)), ("b1", int(8)), ("b10", int(9))],
            ),
            (&["b10", "b1"], vec![("b1", int(8)), ("b10", int(9))]),
            (
                &["b[1]", "b[10]", "b[1].k"],
                vec![("b[1]", int(10)), ("b[10]", int(11))],
            ),
            (
                &["a.time.ns"],
                vec![(
                    "a",
                    in_a(&[("time", PvField::Structure(nanoseconds.clone()))]),
                )],
            ),
            (
                &["a.time.ns", "b", "a.value"],
                vec![
                    (
                        "a",
                        in_a(&[("value", int(3)), ("time", PvField::Structure(nanoseconds))]),
                    ),
                    ("b", int(4)),
                ],
            ),
            (
                &["a.time.ns", "a.time"],
                vec![("a", in_a(&[("time", PvField::Structure(time))]))],
            ),
            (&["a", "a.value"], vec![("a", PvField::Structure(a))]),
            (
                &["u", "x", "v"],
                vec![("x", elements), ("u", union), ("v", any)],
            ),
        ] {
            let paths: Vec<_> = paths.iter().map(|p| p.to_string()).collect();
            assert_eq!(
                marked_paths_alone(&paths, &value),
                Some(PvField::Structure(of("group", &fields))),
                "{paths:?}"
            );
        }
        let dotted = PvField::Structure(of("group", &[("b.k", int(1)), ("b", int(2))]));
        for (paths, value) in [
            (&["b.k"][..], &dotted),
            (&["b", "b.k"], &dotted),
            (&["b"], &int(1)),
        ] {
            let paths: Vec<_> = paths.iter().map(|p| p.to_string()).collect();
            assert_eq!(marked_paths_alone(&paths, value), None, "{paths:?}");
        }
    }

    /// Over types that repeat a name or have one that holds a dot.
    #[test]
    fn a_search_by_member_finds_what_a_search_by_path_does() {
        const NAMES: [&str; 5] = ["a", "b", "a.b", "a", "c"];
        let mut seed = 1u64;
        let mut below = |n: u64| {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (seed >> 33) % n
        };
        fn value(depth: u32, below: &mut impl FnMut(u64) -> u64) -> PvField {
            if depth == 0 || below(3) == 0 {
                return PvField::Scalar(ScalarValue::Int(below(1000) as i32));
            }
            let mut s = PvStructure::new("s");
            for _ in 0..below(5) {
                let name = NAMES[below(5) as usize].to_string();
                s.fields.push((name, value(depth - 1, below)));
            }
            PvField::Structure(s)
        }
        /// Of `value` what is at or below one of `places`.
        fn at(places: &[Vec<usize>], value: &PvField) -> PvField {
            let PvField::Structure(s) = value else {
                return value.clone();
            };
            if places.iter().any(Vec::is_empty) {
                return value.clone();
            }
            let mut alone = PvStructure::new(&s.struct_id);
            for (i, (name, member)) in s.fields.iter().enumerate() {
                let inside = places.iter().filter(|p| p[0] == i);
                let inside: Vec<_> = inside.map(|p| p[1..].to_vec()).collect();
                if !inside.is_empty() {
                    alone.fields.push((name.clone(), at(&inside, member)));
                }
            }
            PvField::Structure(alone)
        }
        let place = |path: &str, value: &PvField| {
            let (pieces, mut place) = ([path], Vec::new());
            let mut parts = TextParts::of(&pieces);
            let (fields, head) = (value.members()?, parts.next()?);
            let on = &mut |_: &[_], at| place.insert(0, at);
            let found = member_of_text(fields, head, parts, &PvField::members, on).is_some();
            found.then_some(place)
        };
        let mut found = 0;
        for _ in 0..100_000 {
            let value = value(3, &mut below);
            let mut paths = vec![String::new(); below(4) as usize];
            for path in &mut paths {
                let parts: Vec<_> = (0..=below(3)).map(|_| NAMES[below(5) as usize]).collect();
                *path = parts.join(".");
            }
            let places: Vec<_> = (paths.iter())
                .filter_map(|path| place(path, &value))
                .collect();
            if let Some(by_member) = marked_paths_alone(&paths, &value) {
                let by_path = at(&places, &value);
                assert_eq!(by_member, by_path, "{paths:?} of {value:?}");
                found += u32::from(!paths.is_empty());
            }
        }
        assert!(found > 3_000, "{found}");
    }

    // ── The cited HIGH defect: a leaf type mismatch nested under a
    //    matching outer NTScalar struct_id. ──────────────────────────

    #[test]
    fn nested_scalar_type_mismatch_in_structure_is_err() {
        // value: Int under an NTScalar<Double> descriptor of the same id.
        let desc = nt_scalar_desc(ScalarType::Double);
        let value = nt_scalar_value(ScalarValue::Int(7));
        assert!(
            matches!(
                value_matches_descriptor(&value, &desc),
                Err(ValueDescMismatch::ScalarTypeMismatch {
                    desc: ScalarType::Double,
                    value: ScalarType::Int,
                })
            ),
            "value: Int must not pass an NTScalar<Double> descriptor"
        );
    }

    #[test]
    fn nested_scalar_type_match_in_structure_is_ok() {
        let desc = nt_scalar_desc(ScalarType::Double);
        let value = nt_scalar_value(ScalarValue::Double(1.5));
        assert!(value_matches_descriptor(&value, &desc).is_ok());
    }

    #[test]
    fn struct_id_mismatch_is_err() {
        let desc = nt_scalar_desc(ScalarType::Double);
        let mut s = PvStructure::new("epics:nt/NTEnum:1.0");
        s.set("value", PvField::Scalar(ScalarValue::Double(1.0)));
        assert!(matches!(
            value_matches_descriptor(&PvField::Structure(s), &desc),
            Err(ValueDescMismatch::StructureIdMismatch { .. })
        ));
    }

    fn value_and_alarm_desc() -> FieldDesc {
        FieldDesc::Structure {
            struct_id: NT_SCALAR.to_string(),
            fields: vec![
                ("value".to_string(), FieldDesc::Scalar(ScalarType::Double)),
                (
                    "alarm".to_string(),
                    FieldDesc::Structure {
                        struct_id: "alarm_t".to_string(),
                        fields: vec![
                            ("severity".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                            ("status".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                        ]
                        .into(),
                    },
                ),
            ]
            .into(),
        }
    }

    fn full_alarm() -> PvField {
        let mut alarm = PvStructure::new("alarm_t");
        alarm.set("severity", PvField::Scalar(ScalarValue::Int(0)));
        alarm.set("status", PvField::Scalar(ScalarValue::Int(0)));
        PvField::Structure(alarm)
    }

    #[test]
    fn structure_missing_top_level_field_is_err() {
        // Descriptor has `value` + `alarm`; value posts only `value`. A
        // full value must carry the descriptor's whole member set — the
        // absent `alarm` would otherwise ship as a default subtree.
        let desc = value_and_alarm_desc();
        let value = nt_scalar_value(ScalarValue::Double(2.0));
        assert!(matches!(
            value_matches_descriptor(&value, &desc),
            Err(ValueDescMismatch::MissingField { ref name }) if name == "alarm"
        ));
    }

    #[test]
    fn structure_missing_nested_field_is_err() {
        // `alarm` is present but its `status` member is absent — the
        // strictness reaches every nesting level, not just the root.
        let desc = value_and_alarm_desc();
        let mut alarm = PvStructure::new("alarm_t");
        alarm.set("severity", PvField::Scalar(ScalarValue::Int(0)));
        let mut s = PvStructure::new(NT_SCALAR);
        s.set("value", PvField::Scalar(ScalarValue::Double(2.0)));
        s.set("alarm", PvField::Structure(alarm));
        assert!(matches!(
            value_matches_descriptor(&PvField::Structure(s), &desc),
            Err(ValueDescMismatch::MissingField { ref name }) if name == "status"
        ));
    }

    #[test]
    fn structure_extra_field_is_err() {
        // An extra `debug` field the descriptor does not name: the
        // encoder never visits it, so no PVA peer can receive it.
        let desc = value_and_alarm_desc();
        let mut s = PvStructure::new(NT_SCALAR);
        s.set("value", PvField::Scalar(ScalarValue::Double(2.0)));
        s.set("alarm", full_alarm());
        s.set("debug", PvField::Scalar(ScalarValue::Int(1)));
        assert!(matches!(
            value_matches_descriptor(&PvField::Structure(s), &desc),
            Err(ValueDescMismatch::UnexpectedField { ref name }) if name == "debug"
        ));
    }

    #[test]
    fn structure_exact_member_set_is_ok() {
        // Every descriptor field present, no extras → accepted.
        let desc = value_and_alarm_desc();
        let mut s = PvStructure::new(NT_SCALAR);
        s.set("value", PvField::Scalar(ScalarValue::Double(2.0)));
        s.set("alarm", full_alarm());
        assert!(value_matches_descriptor(&PvField::Structure(s), &desc).is_ok());
    }

    #[test]
    fn null_nested_field_under_concrete_descriptor_is_err() {
        // A present-but-Null field under a concrete (non-Variant)
        // descriptor would be coerced to that descriptor's default by the
        // encoder, fabricating a value the producer never set — reject it.
        let desc = nt_scalar_desc(ScalarType::Double);
        let mut s = PvStructure::new(NT_SCALAR);
        s.set("value", PvField::Null);
        assert!(matches!(
            value_matches_descriptor(&PvField::Structure(s), &desc),
            Err(ValueDescMismatch::VariantMismatch {
                desc: "Scalar",
                value: "Null",
            })
        ));
    }

    #[test]
    fn null_nested_field_under_variant_descriptor_is_ok() {
        // A Null under a Variant/Any slot is the legitimate 0xFF null
        // marker — accepted at the nested level just as at the top level.
        let desc = FieldDesc::Structure {
            struct_id: NT_SCALAR.to_string(),
            fields: vec![("value".to_string(), FieldDesc::Variant)].into(),
        };
        let mut s = PvStructure::new(NT_SCALAR);
        s.set("value", PvField::Null);
        assert!(value_matches_descriptor(&PvField::Structure(s), &desc).is_ok());
    }

    #[test]
    fn null_nested_field_under_scalar_array_descriptor_is_err() {
        // NTScalarArray<Int>.value = Null would coerce to an empty array.
        let desc = FieldDesc::Structure {
            struct_id: "epics:nt/NTScalarArray:1.0".to_string(),
            fields: vec![("value".to_string(), FieldDesc::ScalarArray(ScalarType::Int))].into(),
        };
        let mut s = PvStructure::new("epics:nt/NTScalarArray:1.0");
        s.set("value", PvField::Null);
        assert!(matches!(
            value_matches_descriptor(&PvField::Structure(s), &desc),
            Err(ValueDescMismatch::VariantMismatch {
                desc: "ScalarArray",
                value: "Null",
            })
        ));
    }

    #[test]
    fn null_deeply_nested_field_is_err() {
        // alarm.severity = Null, two levels down, must still be rejected —
        // the recursion reaches every concrete leaf, not just the top one.
        let desc = FieldDesc::Structure {
            struct_id: NT_SCALAR.to_string(),
            fields: vec![
                ("value".to_string(), FieldDesc::Scalar(ScalarType::Double)),
                (
                    "alarm".to_string(),
                    FieldDesc::Structure {
                        struct_id: "alarm_t".to_string(),
                        fields: vec![("severity".to_string(), FieldDesc::Scalar(ScalarType::Int))]
                            .into(),
                    },
                ),
            ]
            .into(),
        };
        let mut alarm = PvStructure::new("alarm_t");
        alarm.set("severity", PvField::Null);
        let mut s = PvStructure::new(NT_SCALAR);
        s.set("value", PvField::Scalar(ScalarValue::Double(1.0)));
        s.set("alarm", PvField::Structure(alarm));
        assert!(matches!(
            value_matches_descriptor(&PvField::Structure(s), &desc),
            Err(ValueDescMismatch::VariantMismatch {
                desc: "Scalar",
                value: "Null",
            })
        ));
    }

    // ── Scalar-array element-type boundary. ─────────────────────────

    #[test]
    fn enum_tagged_array_element_type_mismatch_is_err() {
        let desc = FieldDesc::ScalarArray(ScalarType::Int);
        let value = PvField::ScalarArray(vec![ScalarValue::UInt(1), ScalarValue::UInt(2)]);
        assert!(matches!(
            value_matches_descriptor(&value, &desc),
            Err(ValueDescMismatch::ScalarTypeMismatch {
                desc: ScalarType::Int,
                value: ScalarType::UInt,
            })
        ));
    }

    #[test]
    fn empty_enum_tagged_array_fits_any_element_type() {
        let desc = FieldDesc::ScalarArray(ScalarType::Int);
        let value = PvField::ScalarArray(Vec::new());
        assert!(value_matches_descriptor(&value, &desc).is_ok());
    }

    #[test]
    fn typed_array_wrong_element_type_is_err() {
        let desc = FieldDesc::ScalarArray(ScalarType::Double);
        let value = PvField::scalar_array_int(vec![1, 2, 3]);
        assert!(matches!(
            value_matches_descriptor(&value, &desc),
            Err(ValueDescMismatch::ScalarTypeMismatch {
                desc: ScalarType::Double,
                value: ScalarType::Int,
            })
        ));
    }

    #[test]
    fn typed_array_matching_element_type_is_ok() {
        let desc = FieldDesc::ScalarArray(ScalarType::Double);
        let value = PvField::scalar_array_double(vec![1.0, 2.0]);
        assert!(value_matches_descriptor(&value, &desc).is_ok());
    }

    // ── Compound recursion: StructureArray + Union. ─────────────────

    #[test]
    fn structure_array_element_nested_mismatch_is_err() {
        let fields = vec![("value".to_string(), FieldDesc::Scalar(ScalarType::Double))];
        let desc = FieldDesc::StructureArray {
            struct_id: "row_t".to_string(),
            fields: fields.clone().into(),
        };
        let mut elem = PvStructure::new("row_t");
        elem.set("value", PvField::Scalar(ScalarValue::Int(1)));
        let value = PvField::StructureArray(vec![Some(elem)]);
        assert!(value_matches_descriptor(&value, &desc).is_err());
    }

    #[test]
    fn structure_array_element_struct_id_mismatch_is_err() {
        // Descriptor is `row_t[]`; the element has identical fields but a
        // different `struct_id` (`other_t`). Field-only checking accepted
        // it; the element id must be compared too.
        let fields = vec![("value".to_string(), FieldDesc::Scalar(ScalarType::Int))];
        let desc = FieldDesc::StructureArray {
            struct_id: "row_t".to_string(),
            fields: fields.clone().into(),
        };
        let mut elem = PvStructure::new("other_t");
        elem.set("value", PvField::Scalar(ScalarValue::Int(1)));
        let value = PvField::StructureArray(vec![Some(elem)]);
        assert!(matches!(
            value_matches_descriptor(&value, &desc),
            Err(ValueDescMismatch::StructureIdMismatch {
                ref desc_id,
                ref value_id,
            }) if desc_id == "row_t" && value_id == "other_t"
        ));
    }

    #[test]
    fn structure_array_element_matching_struct_id_is_ok() {
        let fields = vec![("value".to_string(), FieldDesc::Scalar(ScalarType::Int))];
        let desc = FieldDesc::StructureArray {
            struct_id: "row_t".to_string(),
            fields: fields.clone().into(),
        };
        let mut elem = PvStructure::new("row_t");
        elem.set("value", PvField::Scalar(ScalarValue::Int(1)));
        let value = PvField::StructureArray(vec![Some(elem)]);
        assert!(value_matches_descriptor(&value, &desc).is_ok());
    }

    fn double_or_int_union_desc() -> FieldDesc {
        FieldDesc::Union {
            struct_id: String::new(),
            variants: vec![
                ("d".to_string(), FieldDesc::Scalar(ScalarType::Double)),
                ("i".to_string(), FieldDesc::Scalar(ScalarType::Int)),
            ],
        }
    }

    #[test]
    fn union_selected_variant_type_mismatch_is_err() {
        // selector 0 picks the Double variant; value is Int → coercion.
        let desc = double_or_int_union_desc();
        let value = PvField::Union {
            selector: 0,
            variant_name: "d".to_string(),
            value: Box::new(PvField::Scalar(ScalarValue::Int(1))),
        };
        assert!(value_matches_descriptor(&value, &desc).is_err());
    }

    #[test]
    fn union_null_selector_is_ok() {
        let desc = double_or_int_union_desc();
        let value = PvField::Union {
            selector: -1,
            variant_name: String::new(),
            value: Box::new(PvField::Null),
        };
        assert!(value_matches_descriptor(&value, &desc).is_ok());
    }

    #[test]
    fn union_out_of_range_selector_is_err() {
        // selector == variants.len() is past the last variant (only 0,1
        // are valid for a 2-variant union).
        let desc = double_or_int_union_desc();
        let value = PvField::Union {
            selector: 2,
            variant_name: String::new(),
            value: Box::new(PvField::Scalar(ScalarValue::Double(1.0))),
        };
        assert!(matches!(
            value_matches_descriptor(&value, &desc),
            Err(ValueDescMismatch::UnionSelectorOutOfRange {
                selector: 2,
                variants: 2,
            })
        ));
    }

    #[test]
    fn union_array_out_of_range_selector_is_err() {
        let desc = FieldDesc::UnionArray {
            struct_id: String::new(),
            variants: vec![("d".to_string(), FieldDesc::Scalar(ScalarType::Double))],
        };
        let value = PvField::UnionArray(vec![Some(UnionItem {
            selector: 5,
            variant_name: String::new(),
            value: PvField::Scalar(ScalarValue::Double(1.0)),
        })]);
        assert!(matches!(
            value_matches_descriptor(&value, &desc),
            Err(ValueDescMismatch::UnionSelectorOutOfRange { selector: 5, .. })
        ));
    }

    #[test]
    fn union_array_element_variant_mismatch_is_err() {
        let desc = FieldDesc::UnionArray {
            struct_id: String::new(),
            variants: vec![
                ("d".to_string(), FieldDesc::Scalar(ScalarType::Double)),
                ("i".to_string(), FieldDesc::Scalar(ScalarType::Int)),
            ],
        };
        let value = PvField::UnionArray(vec![Some(UnionItem {
            selector: 0,
            variant_name: "d".to_string(),
            value: PvField::Scalar(ScalarValue::Int(9)),
        })]);
        assert!(value_matches_descriptor(&value, &desc).is_err());
    }

    #[test]
    fn an_any_fits_when_it_holds_the_type_it_declares() {
        let any = |desc: Option<ScalarType>, value| VariantValue {
            desc: desc.map(FieldDesc::Scalar),
            value,
        };
        let string = PvField::Scalar(ScalarValue::String("abc".into()));
        let int = PvField::Scalar(ScalarValue::Int(3));
        let nested = VariantValue {
            desc: Some(FieldDesc::Variant),
            value: PvField::Variant(Box::new(any(Some(ScalarType::Double), string.clone()))),
        };
        for (held, fits) in [
            (any(Some(ScalarType::Int), int.clone()), true),
            (any(None, PvField::Null), true),
            (any(None, int), true),
            (any(Some(ScalarType::Double), string), false),
            (any(Some(ScalarType::Double), PvField::Null), false),
            (nested, false),
        ] {
            let one = PvField::Variant(Box::new(held.clone()));
            let many = PvField::VariantArray(vec![None, Some(held)]);
            for (value, desc) in [(one, FieldDesc::Variant), (many, FieldDesc::VariantArray)] {
                assert_eq!(
                    value_matches_descriptor(&value, &desc).is_ok(),
                    fits,
                    "{value:?}"
                );
            }
        }
    }

    /// { value: Int, alarm { severity: Int, message: String } } — bits: 0
    /// root, 1 value, 2 alarm, 3 severity, 4 message.
    fn alarmed_desc() -> FieldDesc {
        FieldDesc::Structure {
            struct_id: NT_SCALAR.to_string(),
            fields: vec![
                ("value".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                (
                    "alarm".to_string(),
                    FieldDesc::Structure {
                        struct_id: "alarm_t".to_string(),
                        fields: vec![
                            ("severity".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                            ("message".to_string(), FieldDesc::Scalar(ScalarType::String)),
                        ]
                        .into(),
                    },
                ),
            ]
            .into(),
        }
    }

    fn alarmed_value(value: ScalarValue, severity: ScalarValue, message: &str) -> PvField {
        PvField::Structure(PvStructure {
            struct_id: NT_SCALAR.to_string(),
            fields: vec![
                ("value".to_string(), PvField::Scalar(value)),
                (
                    "alarm".to_string(),
                    PvField::Structure(PvStructure {
                        struct_id: "alarm_t".to_string(),
                        fields: vec![
                            ("severity".to_string(), PvField::Scalar(severity)),
                            (
                                "message".to_string(),
                                PvField::Scalar(ScalarValue::String(message.into())),
                            ),
                        ],
                    }),
                ),
            ],
        })
    }

    fn bits(set: &[usize]) -> crate::proto::BitSet {
        let mut b = crate::proto::BitSet::new();
        for &i in set {
            b.set(i);
        }
        b
    }

    /// Per boundary of the mark test: a marked leaf is copied, an unmarked
    /// leaf is left alone even when `delta` differs there, and a marked
    /// structure bit copies its whole subtree.
    #[test]
    fn apply_marked_delta_copies_exactly_the_marked_subtrees() {
        let desc = alarmed_desc();
        let mut cur = alarmed_value(ScalarValue::Int(1), ScalarValue::Int(0), "ok");
        let delta = alarmed_value(ScalarValue::Int(2), ScalarValue::Int(3), "hi");

        apply_marked_delta(&desc, &bits(&[1]), 0, &delta, &mut cur).unwrap();
        assert_eq!(
            cur,
            alarmed_value(ScalarValue::Int(2), ScalarValue::Int(0), "ok"),
            "only the marked leaf moved"
        );

        apply_marked_delta(&desc, &bits(&[4]), 0, &delta, &mut cur).unwrap();
        assert_eq!(
            cur,
            alarmed_value(ScalarValue::Int(2), ScalarValue::Int(0), "hi"),
            "a nested marked leaf moved, its unmarked sibling did not"
        );

        apply_marked_delta(&desc, &bits(&[2]), 0, &delta, &mut cur).unwrap();
        assert_eq!(
            cur,
            alarmed_value(ScalarValue::Int(2), ScalarValue::Int(3), "hi"),
            "a marked structure bit copies the subtree"
        );

        let mut untouched = alarmed_value(ScalarValue::Int(1), ScalarValue::Int(0), "ok");
        apply_marked_delta(&desc, &bits(&[]), 0, &delta, &mut untouched).unwrap();
        assert_eq!(
            untouched,
            alarmed_value(ScalarValue::Int(1), ScalarValue::Int(0), "ok"),
            "nothing marked, nothing copied"
        );
    }

    /// The check covers only what is marked, and it runs before any copy:
    /// a mismatch on an unmarked leaf is invisible, a mismatch on a marked
    /// leaf refuses the whole delta with the earlier marked leaf still
    /// uncopied.
    #[test]
    fn apply_marked_delta_checks_marked_leaves_only_and_before_copying() {
        let desc = alarmed_desc();
        let before = alarmed_value(ScalarValue::Int(1), ScalarValue::Int(0), "ok");
        // `severity` carries a Double: wrong under the descriptor.
        let delta = alarmed_value(ScalarValue::Int(2), ScalarValue::Double(3.0), "hi");

        let mut cur = before.clone();
        apply_marked_delta(&desc, &bits(&[1]), 0, &delta, &mut cur).unwrap();
        assert_eq!(
            cur,
            alarmed_value(ScalarValue::Int(2), ScalarValue::Int(0), "ok"),
            "the unmarked bad leaf is not checked"
        );

        let mut cur = before.clone();
        let err = apply_marked_delta(&desc, &bits(&[1, 3]), 0, &delta, &mut cur).unwrap_err();
        assert!(
            matches!(err, ValueDescMismatch::ScalarTypeMismatch { .. }),
            "{err:?}"
        );
        assert_eq!(cur, before, "a refused delta leaves the value untouched");

        // A marked structure bit checks the subtree it would copy.
        let mut cur = before.clone();
        assert!(apply_marked_delta(&desc, &bits(&[2]), 0, &delta, &mut cur).is_err());
        assert_eq!(cur, before);
    }

    /// A marked subtree the delta does not carry is `MissingField`; an
    /// absent unmarked one is fine. A marked bit below a delta node that is
    /// not a structure is `VariantMismatch`.
    #[test]
    fn apply_marked_delta_refuses_a_marked_subtree_the_delta_lacks() {
        let desc = alarmed_desc();
        let before = alarmed_value(ScalarValue::Int(1), ScalarValue::Int(0), "ok");
        // Only `value`; no `alarm` member at all.
        let delta = PvField::Structure(PvStructure {
            struct_id: NT_SCALAR.to_string(),
            fields: vec![("value".to_string(), PvField::Scalar(ScalarValue::Int(5)))],
        });

        let mut cur = before.clone();
        apply_marked_delta(&desc, &bits(&[1]), 0, &delta, &mut cur).unwrap();
        assert_eq!(
            cur,
            alarmed_value(ScalarValue::Int(5), ScalarValue::Int(0), "ok"),
            "an absent unmarked member is not needed"
        );

        let mut cur = before.clone();
        let err = apply_marked_delta(&desc, &bits(&[3]), 0, &delta, &mut cur).unwrap_err();
        assert_eq!(
            err,
            ValueDescMismatch::MissingField {
                name: "alarm".to_string()
            }
        );
        assert_eq!(cur, before);

        // `alarm` present but not a structure, with a leaf below it marked.
        let flat = PvField::Structure(PvStructure {
            struct_id: NT_SCALAR.to_string(),
            fields: vec![
                ("value".to_string(), PvField::Scalar(ScalarValue::Int(5))),
                ("alarm".to_string(), PvField::Scalar(ScalarValue::Int(9))),
            ],
        });
        let mut cur = before.clone();
        let err = apply_marked_delta(&desc, &bits(&[4]), 0, &flat, &mut cur).unwrap_err();
        assert!(
            matches!(err, ValueDescMismatch::VariantMismatch { .. }),
            "{err:?}"
        );
        assert_eq!(cur, before);
        // ...and harmless when nothing below it is marked.
        apply_marked_delta(&desc, &bits(&[1]), 0, &flat, &mut cur).unwrap();
        assert_eq!(
            cur,
            alarmed_value(ScalarValue::Int(5), ScalarValue::Int(0), "ok")
        );
    }

    /// A type that names a member twice describes a value whose members have
    /// those types in that order, and no other.
    #[test]
    fn members_of_one_name_are_checked_in_place() {
        let desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![
                ("x".into(), FieldDesc::Scalar(ScalarType::Double)),
                ("x".into(), FieldDesc::Scalar(ScalarType::Int)),
            ]
            .into(),
        };
        let double = || ("x".to_string(), PvField::Scalar(ScalarValue::Double(1.5)));
        let int = |x| ("x".to_string(), PvField::Scalar(ScalarValue::Int(x)));
        let of = |fields| {
            PvField::Structure(PvStructure {
                struct_id: String::new(),
                fields,
            })
        };
        assert!(value_matches_descriptor(&of(vec![double(), int(1)]), &desc).is_ok());
        for wrong in [
            vec![int(1), double()],
            vec![double()],
            vec![double(), int(1), int(1)],
        ] {
            assert!(value_matches_descriptor(&of(wrong), &desc).is_err());
        }

        let mut marks = crate::proto::BitSet::new();
        marks.set(2);
        let mut cur = of(vec![double(), int(1)]);
        copy_marked(&desc, &marks, 0, &of(vec![double(), int(2)]), &mut cur);
        assert_eq!(cur, of(vec![double(), int(2)]));
    }
}
