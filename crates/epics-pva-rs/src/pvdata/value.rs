//! High-level [`Value`] container with mark state and dotted-path access.
//!
//! Mirrors pvxs `Value` (data.h / data.cpp) for the most common
//! ergonomic operations:
//!
//! ```ignore
//! use epics_pva_rs::pvdata::{Value, ScalarType};
//! use epics_pva_rs::nt::NTScalar;
//!
//! let mut v = Value::create_from(NTScalar::new(ScalarType::Int).build());
//! v.set("value", 42i64).unwrap();
//! v.mark("value");
//! assert_eq!(v.get_as::<i64>("value").unwrap(), 42);
//! assert!(v.is_marked("value"));
//! ```
//!
//! Differences from pvxs:
//! - We don't expose `operator[]` syntax — Rust forbids overloading. Use
//!   `get`/`set`/`get_as` instead.
//! - `Value` owns its `PvField` + `BitSet`. pvxs uses shared-pointer
//!   semantics; we use `Clone` (deep copy).
//! - Type coercion supports the common cases (int↔float↔string) but not
//!   the full pvData conversion matrix.

pub(super) mod field_copy;

use std::borrow::Cow;
use std::sync::Arc;

use epics_base_rs::types::PvString;

use crate::proto::BitSet;
use crate::pvdata::field::{TextParts, member_of_text};
use crate::pvdata::value_check::{Pairing, structure_matches};
use crate::pvdata::{
    FieldDesc, PvField, PvStructure, ScalarType, ScalarValue, StructFields, UnionItem, VariantValue,
};

/// High-level value container.
#[derive(Clone)]
pub struct Value {
    desc: Arc<FieldDesc>,
    /// Owned PvField tree; defaults are created from `desc` on first use.
    field: PvField,
    /// Mark state — bit positions follow pvData spec §5.4 depth-first.
    marks: BitSet,
}

/// Errors from [`Value`] operations.
#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum ValueError {
    #[error("no field at path '{0}'")]
    NoField(String),
    #[error("type mismatch at '{path}': expected {expected}, got {got}")]
    TypeMismatch {
        path: String,
        expected: String,
        got: String,
    },
    #[error("value at '{path}' cannot be converted to {target}")]
    NoConvert { path: String, target: String },
}

impl Value {
    /// Create a default-initialized value matching `desc`.
    pub fn create_from(desc: FieldDesc) -> Self {
        let field = default_for(&desc);
        Self {
            desc: Arc::new(desc),
            field,
            marks: BitSet::new(),
        }
    }

    /// Construct a `Value` from already-built parts.
    pub fn from_parts(desc: FieldDesc, field: PvField, marks: BitSet) -> Self {
        Self {
            desc: Arc::new(desc),
            field,
            marks,
        }
    }

    /// Borrow the type descriptor.
    pub fn desc(&self) -> &FieldDesc {
        &self.desc
    }

    /// Borrow the value tree.
    pub fn field(&self) -> &PvField {
        &self.field
    }

    /// Borrow the mark state.
    pub fn marks(&self) -> &BitSet {
        &self.marks
    }

    /// Take ownership of the parts (for codec integration).
    pub fn into_parts(self) -> (FieldDesc, PvField, BitSet) {
        let desc = match Arc::try_unwrap(self.desc) {
            Ok(d) => d,
            Err(arc) => (*arc).clone(),
        };
        (desc, self.field, self.marks)
    }

    /// True iff `path` exists: [`Self::set`] would reach it. A union member
    /// does when the type declares it, selected or not; what an `any` or an
    /// array holds is looked up in the value.
    pub fn has(&self, path: &str) -> bool {
        self.bit_for_value_path(path).is_some()
    }

    /// True iff the leaf at `path` is marked.
    pub fn is_marked(&self, path: &str) -> bool {
        match self.bit_for_value_path(path) {
            Some(bit) => self.marks.get(bit),
            None => false,
        }
    }

    /// Mark the leaf at `path`. Returns `Err(NoField)` if missing.
    pub fn mark(&mut self, path: &str) -> Result<(), ValueError> {
        match self.bit_for_value_path(path) {
            Some(bit) => {
                self.marks.set(bit);
                Ok(())
            }
            None => Err(ValueError::NoField(path.into())),
        }
    }

    /// Unmark the leaf at `path` (single bit).
    pub fn unmark(&mut self, path: &str) -> Result<(), ValueError> {
        match self.bit_for_value_path(path) {
            Some(bit) => {
                self.marks.clear(bit);
                Ok(())
            }
            None => Err(ValueError::NoField(path.into())),
        }
    }

    /// Clear all marks (recursive).
    pub fn unmark_all(&mut self) {
        self.marks = BitSet::new();
    }

    /// Mark every bit in this value (root + all descendants).
    pub fn mark_all(&mut self) {
        let total = self.desc.total_bits();
        for i in 0..total {
            self.marks.set(i);
        }
    }

    /// Read the leaf at `path` as a typed value with coercion.
    pub fn get_as<T: FromScalarValue>(&self, path: &str) -> Result<T, ValueError> {
        let leaf = self.lookup_scalar(path)?;
        T::from_scalar(leaf).map_err(|()| ValueError::NoConvert {
            path: path.into(),
            target: std::any::type_name::<T>().into(),
        })
    }

    /// Set the leaf at `path` from a typed value with coercion. Marks
    /// the leaf's container bit. The target scalar type is taken from the
    /// leaf's current (typed) value. The path may traverse union/any
    /// members and compound-array elements (e.g. `value->floatValue`,
    /// `array[0].field`).
    ///
    /// A `->member` segment **selects** the union arm via the mutable
    /// traversal in [`Self::lookup_mut`] (pvxs `traverse(modify=true)`):
    /// a null or differently-selected union is switched to `member` and
    /// its default payload allocated, so the freshly-allocated scalar
    /// carries the descriptor's type that this write then coerces into.
    /// The addressed leaf must still resolve to a scalar — `set()` writes
    /// scalars only and does not grow an array.
    pub fn set<T: IntoScalarValue>(&mut self, path: &str, v: T) -> Result<(), ValueError> {
        let nofield = || ValueError::NoField(path.into());
        let segs = parse_path(path)?;
        let bit = self.bit_of(&segs).ok_or_else(nofield)?;
        let leaf = self.lookup_mut_in(&segs).ok_or_else(nofield)?;
        let target_type = match leaf {
            PvField::Scalar(sv) => sv.scalar_type(),
            _ => return Err(nofield()),
        };
        let new_scalar = v
            .into_scalar(target_type)
            .map_err(|()| ValueError::NoConvert {
                path: path.into(),
                target: format!("{target_type:?}"),
            })?;
        *leaf = PvField::Scalar(new_scalar);
        self.marks.set(bit);
        Ok(())
    }

    /// Same-type empty clone — a fresh `Value` with this `Value`'s
    /// type descriptor, default-initialized fields, and an empty mark
    /// bitset. Mirrors pvxs `Value::cloneEmpty()` (data.cpp:132).
    /// Useful for PUT building: caller `set()`s the fields they want
    /// to update, then sends the `Value` over the wire — only marked
    /// leaves are encoded.
    pub fn clone_empty(&self) -> Self {
        Self::create_from((*self.desc).clone())
    }

    /// pvxs naming alias for [`Self::set`]. `copy_in` (and the
    /// fallible `try_copy_in`) match the pvxs Value API exactly so
    /// callers porting from pvxs code don't have to translate names.
    /// Both share the underlying coercion logic.
    pub fn copy_in<T: IntoScalarValue>(&mut self, path: &str, v: T) -> Result<(), ValueError> {
        self.set(path, v)
    }

    /// pvxs alias — see [`Self::copy_in`]. Returns false on failure
    /// instead of `Err`, matching pvxs's `tryCopyIn` semantics.
    pub fn try_copy_in<T: IntoScalarValue>(&mut self, path: &str, v: T) -> bool {
        self.set(path, v).is_ok()
    }

    /// pvxs naming alias for [`Self::get_as`].
    pub fn copy_out<T: FromScalarValue>(&self, path: &str) -> Result<T, ValueError> {
        self.get_as(path)
    }

    /// pvxs alias — see [`Self::copy_out`]. Returns `None` on failure
    /// instead of `Err`, matching pvxs's `tryCopyOut` semantics.
    pub fn try_copy_out<T: FromScalarValue>(&self, path: &str) -> Option<T> {
        self.get_as(path).ok()
    }

    /// Assign from another `Value`, copying the **marked** source fields
    /// into the destination.
    ///
    /// pvxs `Value::assign()` delegates to `copyIn(&o, StoreType::Compound)`
    /// whose struct branch iterates `src.imarked()` only (data.cpp:731-769):
    /// an unmarked source field is not part of the update and leaves the
    /// destination unchanged, and a marked source *leaf* with no matching
    /// destination field throws `NoField` (data.cpp:746-756) rather than
    /// being silently dropped.
    ///
    /// A marked source structure *node* propagates only its changed-bit:
    /// pvxs calls `dfld.mark()` for it and copies no subtree payload, and
    /// skips one the destination lacks (data.cpp:739-744). Every other
    /// marked field is copied in as pvxs `copyIn` copies it; a union or
    /// `any` source passes the value it holds (data.cpp:750).
    pub fn assign(&mut self, other: &Value) -> Result<(), ValueError> {
        let mut assign = Assign {
            from: &other.marks,
            to: &mut self.marks,
            path: Vec::new(),
        };
        assign.members(
            (&other.desc, 0, Some(&other.field)),
            (Some(&self.desc), 0, Some(&mut self.field)),
        )
    }

    /// Iterate every field path — structure nodes AND leaves — in
    /// pvData bit order, excluding the root.
    ///
    /// Mirrors pvxs `Value::iall()` (testdata.cpp:167-171): an
    /// `NTScalar` yields 9 descendants, including the `alarm` and
    /// `timeStamp` structure nodes, not only scalar leaves. Use
    /// [`Self::iter_all_leaves`] for leaf-only iteration.
    pub fn iter_all(&self) -> impl Iterator<Item = String> + '_ {
        let members = walk_members(&self.desc).into_iter();
        members.map(|member| member.join("."))
    }

    /// Iterate only leaf field paths (no structure nodes), depth-first.
    pub fn iter_all_leaves(&self) -> impl Iterator<Item = String> + '_ {
        walk_leaf_paths(&self.desc, "").into_iter()
    }

    /// Iterate immediate-children paths (depth 1).
    pub fn iter_children(&self) -> Vec<String> {
        match &*self.desc {
            FieldDesc::Structure { fields, .. } => fields.iter().map(|(n, _)| n.clone()).collect(),
            _ => Vec::new(),
        }
    }

    /// Iterate every currently-marked field path, structure nodes
    /// included, in bit order.
    ///
    /// pvxs `imarked()` reports a marked structure node alongside its
    /// leaves (testdata.cpp:180-198): marking `alarm` makes `imarked()`
    /// see the `alarm` node plus its three leaves. A bare structure-node
    /// mark is therefore visible here and flows through
    /// [`Self::assign`], where the previous leaf-only walk dropped it.
    pub fn iter_marked(&self) -> Vec<String> {
        let marked = self.marked_members();
        marked.map(|member| member.join(".")).collect()
    }

    // ── internal helpers ─────────────────────────────────────────────

    /// The names leading to each marked member, in bit order.
    fn marked_members(&self) -> impl Iterator<Item = Vec<&str>> {
        let members = walk_members(&self.desc).into_iter().zip(1..);
        members.filter_map(|(member, bit)| self.marks.get(bit).then_some(member))
    }

    fn lookup_scalar(&self, path: &str) -> Result<ScalarValue, ValueError> {
        match self.lookup(path) {
            Some(PvField::Scalar(s)) => Ok(s.clone()),
            Some(other) => Err(ValueError::TypeMismatch {
                path: path.into(),
                expected: "scalar".into(),
                got: format!("{other:?}"),
            }),
            None => Err(ValueError::NoField(path.into())),
        }
    }

    /// Resolve a pvxs-style path to a borrowed leaf [`PvField`].
    ///
    /// Supports `.` (structure member), `->` / `->member` (union/`any`
    /// dereference and selection), and `[index]` (compound-array
    /// element) — mirroring pvxs `Value::traverse` (data.cpp:783-950).
    /// A name after an `any`'s `->` is a member of the structure it holds.
    /// Returns `None` when a segment is missing, a `->member` names a
    /// variant other than the one currently selected, a union is
    /// null, or an array index is out of range / a null element. The
    /// parent operator `<` is not supported: a root `Value` exposes no
    /// parent handle to walk up to.
    pub fn lookup(&self, path: &str) -> Option<&PvField> {
        let mut at = (Cur::Field(&self.field), Some(self.desc.as_ref()));
        for seg in &parse_path(path).ok()? {
            let Step::To(cur, desc) = step(at.0, at.1, seg)? else {
                return None;
            };
            at = (cur, desc);
        }
        match at.0 {
            Cur::Field(f) => Some(f),
            _ => None,
        }
    }

    /// Mutable counterpart of [`Self::lookup`].
    ///
    /// Unlike the read-only [`Self::lookup`], this is a *mutable*
    /// traversal — pvxs `traverse(name, modify=true, …)` (data.cpp:854-906).
    /// A `->member` segment on a union **selects** that member: when the
    /// union is null or set to a different arm, the member's default
    /// payload is allocated and the selector/variant_name are updated
    /// before descending into it (data.cpp:877-887). The same path may
    /// switch an already-selected arm. Read-only [`Self::lookup`] stays
    /// constrained to the currently-selected arm (data.cpp:888-894 errors
    /// on a const select).
    ///
    /// The descriptor is threaded alongside the value tree so the
    /// selected arm's type is known; selection inside an `any` region
    /// (where the static descriptor is lost) is limited to an
    /// already-selected matching member.
    pub fn lookup_mut(&mut self, path: &str) -> Option<&mut PvField> {
        self.lookup_mut_in(&parse_path(path).ok()?)
    }

    fn lookup_mut_in(&mut self, segs: &[PathSeg<'_>]) -> Option<&mut PvField> {
        // Clone the Arc so the descriptor cursor is independent of the
        // `&mut self.field` borrow taken below — both are needed at once
        // to select a union arm by its descriptor.
        let desc = Arc::clone(&self.desc);
        let mut cur = CurMut::Field(&mut self.field);
        let mut dcur: Option<&FieldDesc> = Some(desc.as_ref());
        for seg in segs {
            let (next_cur, next_desc) = step_mut(cur, dcur, seg)?;
            cur = next_cur;
            dcur = next_desc;
        }
        match cur {
            CurMut::Field(f) => Some(f),
            _ => None,
        }
    }

    /// The mark bit a value path maps to. pvData §5.4 gives a union or
    /// compound array a single bit; its contents are not separately
    /// addressed. A path that descends through `->` or `[index]`
    /// therefore marks its nearest containing structure field. For a
    /// plain dotted path this is just the leaf's own bit, and the type
    /// alone tells whether it exists.
    fn bit_for_value_path(&self, path: &str) -> Option<usize> {
        let segs = parse_path(path).ok()?;
        let bit = self.bit_of(&segs)?;
        let dotted = matches!(segs[..], [] | [PathSeg::Members(_)]);
        (dotted || reaches(Cur::Field(&self.field), Some(&self.desc), &segs)).then_some(bit)
    }

    fn bit_of(&self, segs: &[PathSeg<'_>]) -> Option<usize> {
        let run = match segs.first() {
            Some(PathSeg::Members(run)) => run,
            _ => "",
        };
        self.desc.bit_for_path(run)
    }
}

impl std::fmt::Debug for Value {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Value")
            .field("desc", &self.desc)
            .field("field", &self.field)
            .field("marks", &self.marks.iter().collect::<Vec<_>>())
            .finish()
    }
}

/// Build a default-initialized `PvField` matching `desc`. Mirrors the
/// helper used by `encode::default_value_for` but accessible from
/// the pvdata module surface.
fn default_for(desc: &FieldDesc) -> PvField {
    match desc {
        FieldDesc::Scalar(t) => PvField::Scalar(default_scalar(*t)),
        FieldDesc::ScalarArray(_) => PvField::ScalarArray(Vec::new()),
        FieldDesc::Variant => PvField::Variant(Box::new(crate::pvdata::VariantValue {
            desc: None,
            value: PvField::Null,
        })),
        FieldDesc::VariantArray => PvField::VariantArray(Vec::new()),
        FieldDesc::Structure { struct_id, fields } => {
            let mut s = PvStructure::new(struct_id);
            for (n, child) in fields {
                s.fields.push((n.clone(), default_for(child)));
            }
            PvField::Structure(s)
        }
        FieldDesc::StructureArray { .. } => PvField::StructureArray(Vec::new()),
        FieldDesc::Union {
            struct_id,
            variants,
        } => {
            let _ = struct_id;
            // pvxs default: null union
            let _ = variants;
            PvField::Union {
                selector: -1,
                variant_name: String::new(),
                value: Box::new(PvField::Null),
            }
        }
        FieldDesc::UnionArray { .. } => PvField::UnionArray(Vec::new()),
    }
}

fn default_scalar(t: ScalarType) -> ScalarValue {
    match t {
        ScalarType::Boolean => ScalarValue::Boolean(false),
        ScalarType::Byte => ScalarValue::Byte(0),
        ScalarType::Short => ScalarValue::Short(0),
        ScalarType::Int => ScalarValue::Int(0),
        ScalarType::Long => ScalarValue::Long(0),
        ScalarType::UByte => ScalarValue::UByte(0),
        ScalarType::UShort => ScalarValue::UShort(0),
        ScalarType::UInt => ScalarValue::UInt(0),
        ScalarType::ULong => ScalarValue::ULong(0),
        ScalarType::Float => ScalarValue::Float(0.0),
        ScalarType::Double => ScalarValue::Double(0.0),
        ScalarType::String => ScalarValue::String(PvString::new()),
    }
}

/// The names leading to every member, structure nodes and leaves alike, in
/// pvData bit order (§5.4) without the root: the one at `i` has bit `i + 1`.
/// Names and not a path, which cannot spell every name the wire allows.
fn walk_members(desc: &FieldDesc) -> Vec<Vec<&str>> {
    fn walk<'a>(desc: &'a FieldDesc, at: &mut Vec<&'a str>, out: &mut Vec<Vec<&'a str>>) {
        if let FieldDesc::Structure { fields, .. } = desc {
            for (name, child) in fields {
                at.push(name);
                out.push(at.clone());
                walk(child, at, out);
                at.pop();
            }
        }
    }
    let mut out = Vec::new();
    walk(desc, &mut Vec::new(), &mut out);
    out
}

/// One [`Value::assign`]: the marks it reads and those it sets, and the names
/// leading to the member it is at.
struct Assign<'a, 'b> {
    from: &'a BitSet,
    to: &'b mut BitSet,
    path: Vec<&'a str>,
}

impl<'a> Assign<'a, '_> {
    /// Copy the marked members of a source structure into a destination, each
    /// given as its type, bit and value. The destination has no type where
    /// the source has a structure it lacks.
    fn members(
        &mut self,
        (src_desc, src_bit, src): (&'a FieldDesc, usize, Option<&PvField>),
        (dst_desc, dst_bit, dst): (Option<&FieldDesc>, usize, Option<&mut PvField>),
    ) -> Result<(), ValueError> {
        let FieldDesc::Structure { fields, .. } = src_desc else {
            return Ok(());
        };
        let held = match src {
            Some(PvField::Structure(s)) => &s.fields[..],
            _ => &[],
        };
        let dst_fields = match dst_desc {
            Some(FieldDesc::Structure { fields, .. }) => &fields[..],
            _ => &[],
        };
        let slots = match dst {
            Some(PvField::Structure(s)) => &mut s.fields[..],
            _ => &mut [],
        };
        let mut pairings: [Pairing; 3] = Default::default();
        let [in_held, in_dst, in_slots] = &mut pairings;
        let mut next = src_bit + 1;
        for (i, (name, desc)) in fields.iter().enumerate() {
            let bit = next;
            next += desc.total_bits();
            if !self.from.any_in(bit..next) {
                continue;
            }
            self.path.push(name);
            let value = in_held.find(fields, i, held).map(|at| &held[at].1);
            let to = counterpart(in_dst, fields, i, dst_fields);
            let to_desc = to.map(|to| &dst_fields[to].1);
            let to_bit = dst_fields[..to.unwrap_or(0)]
                .iter()
                .fold(dst_bit + 1, |bit, (_, d)| bit + d.total_bits());
            let mut slot = to
                .and_then(|to| in_slots.find(dst_fields, to, slots))
                .map(|at| &mut slots[at].1);
            let is_node = matches!(desc, FieldDesc::Structure { .. });
            if self.from.get(bit) {
                match (to_desc, value) {
                    (None, _) if !is_node => return Err(ValueError::NoField(self.path.join("."))),
                    (Some(to_desc), Some(value)) => {
                        if !is_node {
                            self.leaf((desc, value), to_desc, slot.as_deref_mut())?;
                        }
                        self.to.set(to_bit);
                    }
                    _ => {}
                }
            }
            self.members((desc, bit, value), (to_desc, to_bit, slot))?;
            self.path.pop();
        }
        Ok(())
    }

    fn leaf(
        &self,
        (src_desc, src): (&FieldDesc, &PvField),
        dst_desc: &FieldDesc,
        dst: Option<&mut PvField>,
    ) -> Result<(), ValueError> {
        let ty = Ty::of(Some(src_desc), src);
        let out = copy_field(dst_desc, dst.as_deref(), ty, src).map_err(|miss| match miss {
            Miss::NoField => ValueError::NoField(self.path.join(".")),
            Miss::NoConvert => ValueError::NoConvert {
                path: self.path.join("."),
                target: dst_desc.to_string(),
            },
        })?;
        if let Some(dst) = dst {
            *dst = out;
        }
        Ok(())
    }
}

/// One parsed segment of a high-level value path.
enum PathSeg<'p> {
    /// `.name.name` or a leading bare `name.name`: structure members, one in
    /// the other. A name may hold dots, so only their type tells them apart.
    Members(&'p str),
    /// `[index]` — a compound-array element.
    Index(usize),
    /// `->` (bare) or `->member`: what a union or `any` holds, or a member
    /// of the union or of the structure the `any` holds.
    Deref(Option<&'p str>),
}

/// Parse a pvxs-style value path into segments: `.`, `->`, `->member`,
/// and `[index]`. `<` (parent) is intentionally unsupported — a root
/// `Value` has no parent handle. A malformed path yields `NoField`.
fn parse_path(path: &str) -> Result<Vec<PathSeg<'_>>, ValueError> {
    let nofield = || ValueError::NoField(path.into());
    let mut segs = Vec::new();
    let mut rest = path;
    while !rest.is_empty() {
        if let Some(r) = rest.strip_prefix("->") {
            let (name, r2) = take_until(r, &['.', '[']);
            segs.push(PathSeg::Deref((!name.is_empty()).then_some(name)));
            rest = r2;
        } else if let Some(r) = rest.strip_prefix('[') {
            let end = r.find(']').ok_or_else(nofield)?;
            // pvxs `parseTo<uint64_t>` (`data.cpp:932`).
            let idx = crate::pvdata::convert::parse_to_u64(&r[..end]).map_err(|_| nofield())?;
            let idx = usize::try_from(idx).map_err(|_| nofield())?;
            segs.push(PathSeg::Index(idx));
            rest = &r[end + 1..];
        } else {
            let (run, r2) = take_until(rest.strip_prefix('.').unwrap_or(rest), &['[']);
            if run.split('.').any(str::is_empty) {
                return Err(nofield());
            }
            segs.push(PathSeg::Members(run));
            rest = r2;
        }
    }
    Ok(segs)
}

/// Read up to the next of `ends` or `->`.
fn take_until<'p>(s: &'p str, ends: &[char]) -> (&'p str, &'p str) {
    let end = [s.find(ends), s.find("->")]
        .into_iter()
        .flatten()
        .min()
        .unwrap_or(s.len());
    (&s[..end], &s[end..])
}

/// The member of a union that `->` or `->member` leads to.
enum Arm<'d> {
    /// The one the union holds, and its type where that is known.
    Selected(Option<&'d FieldDesc>),
    /// Another one that the union's type declares, at this index.
    Declared(usize, &'d (String, FieldDesc)),
}

/// Find the member `->member` names, or for a bare `->` the one selected.
/// The type `dcur` declares the members and `selector` picks one; inside an
/// `any`, where `dcur` is `None`, only the name the value carries is known.
fn union_arm<'d>(
    selector: i32,
    variant_name: &str,
    dcur: Option<&'d FieldDesc>,
    member: Option<&str>,
) -> Option<Arm<'d>> {
    let selected = usize::try_from(selector).ok();
    let (Some(FieldDesc::Union { variants, .. }) | Some(FieldDesc::UnionArray { variants, .. })) =
        dcur
    else {
        let named = member.is_none_or(|m| m == variant_name);
        return (selected.is_some() && named).then_some(Arm::Selected(None));
    };
    let Some(member) = member else {
        return Some(Arm::Selected(variants.get(selected?).map(|(_, d)| d)));
    };
    let index = variants.iter().position(|(n, _)| n == member)?;
    let variant = &variants[index];
    Some(if selected == Some(index) {
        Arm::Selected(Some(&variant.1))
    } else {
        Arm::Declared(index, variant)
    })
}

/// Read-side traversal cursor — the value tree's array elements are not
/// themselves `PvField`, so the cursor tracks the concrete container.
#[derive(Clone, Copy)]
enum Cur<'a> {
    Field(&'a PvField),
    Struct(&'a PvStructure),
    Union(&'a UnionItem),
    Variant(&'a VariantValue),
}

/// Where one read-side step leads.
enum Step<'a> {
    /// To this part of the value, of this type where that is known.
    To(Cur<'a>, Option<&'a FieldDesc>),
    /// To a union member of this type that is not the selected one: there is
    /// no value to read, and a write would select it.
    Unselected(&'a FieldDesc),
}

/// One read-side traversal step, over the value and its type alike, as
/// [`step_mut`] takes it.
fn step<'a>(cur: Cur<'a>, dcur: Option<&'a FieldDesc>, seg: &PathSeg<'_>) -> Option<Step<'a>> {
    let members = |s: &'a PvStructure, run| {
        let mut names = names_in(run, dcur, s)?.into_iter();
        let (cur, desc) = names.try_fold((Cur::Struct(s), dcur), |(cur, dcur), name| {
            let (Cur::Field(PvField::Structure(s)) | Cur::Struct(s)) = cur else {
                return None;
            };
            Some((
                Cur::Field(s.get_field(name)?),
                struct_child_desc(dcur, name),
            ))
        })?;
        Some(Step::To(cur, desc))
    };
    let union = |selector, variant_name, value, name| {
        Some(match union_arm(selector, variant_name, dcur, name)? {
            Arm::Selected(desc) => Step::To(Cur::Field(value), desc),
            Arm::Declared(_, (_, desc)) => Step::Unselected(desc),
        })
    };
    match (seg, cur) {
        (PathSeg::Members(run), Cur::Field(PvField::Structure(s)) | Cur::Struct(s)) => {
            members(s, run)
        }
        (PathSeg::Index(i), Cur::Field(PvField::StructureArray(items))) => {
            Some(Step::To(Cur::Struct(items.get(*i)?.as_ref()?), dcur))
        }
        (PathSeg::Index(i), Cur::Field(PvField::UnionArray(items))) => {
            Some(Step::To(Cur::Union(items.get(*i)?.as_ref()?), dcur))
        }
        (PathSeg::Index(i), Cur::Field(PvField::VariantArray(items))) => {
            Some(Step::To(Cur::Variant(items.get(*i)?.as_ref()?), None))
        }
        (
            PathSeg::Deref(m),
            Cur::Field(PvField::Union {
                selector,
                variant_name,
                value,
            }),
        ) => union(*selector, variant_name, value, *m),
        (PathSeg::Deref(m), Cur::Union(it)) => union(it.selector, &it.variant_name, &it.value, *m),
        (PathSeg::Deref(m), Cur::Field(PvField::Variant(v))) => {
            Some(Step::To(any_member(v, *m)?, None))
        }
        (PathSeg::Deref(m), Cur::Variant(v)) => Some(Step::To(any_member(v, *m)?, None)),
        _ => None,
    }
}

/// Whether [`Value::lookup_mut_in`] would get through `segs`. A member it
/// would select on the way is looked at as the default it would allocate.
fn reaches(cur: Cur<'_>, dcur: Option<&FieldDesc>, segs: &[PathSeg<'_>]) -> bool {
    let Some((seg, rest)) = segs.split_first() else {
        return true;
    };
    match step(cur, dcur, seg) {
        Some(Step::To(cur, desc)) => reaches(cur, desc, rest),
        Some(Step::Unselected(desc)) => reaches(Cur::Field(&default_for(desc)), Some(desc), rest),
        None => false,
    }
}

/// What `->` leads to in an `any`: the value it holds, or with a name that
/// member of the structure it holds (pvxs `data.cpp:877-878`, where the name
/// is left for the structure step).
fn any_member<'a>(v: &'a VariantValue, member: Option<&str>) -> Option<Cur<'a>> {
    Some(Cur::Field(match (member, &v.value) {
        (None, held) => held,
        (Some(name), PvField::Structure(s)) => s.get_field(name)?,
        _ => return None,
    }))
}

/// Mutable counterpart of [`Cur`].
enum CurMut<'a> {
    Field(&'a mut PvField),
    Struct(&'a mut PvStructure),
    Union(&'a mut UnionItem),
    Variant(&'a mut VariantValue),
}

/// One mutable traversal step, threading the type descriptor alongside
/// the value cursor so a union `->member` segment can **select** the
/// member by descriptor (pvxs `traverse(modify=true)`, data.cpp:854-906).
/// `dcur` is `None` once traversal enters an `any` region whose content
/// descriptor is dynamic; union selection there is limited to an
/// already-selected member.
fn step_mut<'f, 'd>(
    cur: CurMut<'f>,
    dcur: Option<&'d FieldDesc>,
    seg: &PathSeg<'_>,
) -> Option<(CurMut<'f>, Option<&'d FieldDesc>)> {
    match (seg, cur) {
        (PathSeg::Members(run), CurMut::Field(PvField::Structure(s)) | CurMut::Struct(s)) => {
            let mut names = names_in(run, dcur, s)?.into_iter();
            names.try_fold((CurMut::Struct(s), dcur), |(cur, dcur), name| {
                let (CurMut::Field(PvField::Structure(s)) | CurMut::Struct(s)) = cur else {
                    return None;
                };
                let child = CurMut::Field(s.get_field_mut(name)?);
                Some((child, struct_child_desc(dcur, name)))
            })
        }
        (PathSeg::Index(i), CurMut::Field(PvField::StructureArray(items))) => {
            // The element's fields live in the StructureArray descriptor,
            // which `struct_child_desc` reads the same as a Structure.
            Some((CurMut::Struct(items.get_mut(*i)?.as_mut()?), dcur))
        }
        (PathSeg::Index(i), CurMut::Field(PvField::UnionArray(items))) => {
            // The element's variants live in the UnionArray descriptor.
            Some((CurMut::Union(items.get_mut(*i)?.as_mut()?), dcur))
        }
        (PathSeg::Index(i), CurMut::Field(PvField::VariantArray(items))) => {
            Some((CurMut::Variant(items.get_mut(*i)?.as_mut()?), None))
        }
        (
            PathSeg::Deref(m),
            CurMut::Field(PvField::Union {
                selector,
                variant_name,
                value,
            }),
        ) => select_union_member(selector, variant_name, value, dcur, *m),
        (PathSeg::Deref(m), CurMut::Field(PvField::Variant(v))) => {
            Some((any_member_mut(v, *m)?, None))
        }
        (PathSeg::Deref(m), CurMut::Union(it)) => select_union_member(
            &mut it.selector,
            &mut it.variant_name,
            &mut it.value,
            dcur,
            *m,
        ),
        (PathSeg::Deref(m), CurMut::Variant(v)) => Some((any_member_mut(v, *m)?, None)),
        _ => None,
    }
}

/// Mutable counterpart of [`any_member`].
fn any_member_mut<'a>(v: &'a mut VariantValue, member: Option<&str>) -> Option<CurMut<'a>> {
    Some(CurMut::Field(match (member, &mut v.value) {
        (None, held) => held,
        (Some(name), PvField::Structure(s)) => s.get_field_mut(name)?,
        _ => return None,
    }))
}

/// Descend the descriptor cursor into a structure member named `name`.
/// Reads both `Structure` and `StructureArray` (whose element fields are
/// the array's `fields`). Returns `None` when the descriptor is absent or
/// the member is missing.
fn struct_child_desc<'d>(dcur: Option<&'d FieldDesc>, name: &str) -> Option<&'d FieldDesc> {
    let mut fields = struct_fields(dcur)?.iter();
    fields.find(|(n, _)| n == name).map(|(_, d)| d)
}

fn struct_fields(dcur: Option<&FieldDesc>) -> Option<&StructFields> {
    match dcur {
        Some(FieldDesc::Structure { fields, .. } | FieldDesc::StructureArray { fields, .. }) => {
            Some(fields)
        }
        _ => None,
    }
}

/// The member names `run` holds: those of the type `dcur` of `s`, or, where
/// the type is not known, those `s` itself has.
fn names_in<'p>(run: &'p str, dcur: Option<&FieldDesc>, s: &PvStructure) -> Option<Vec<&'p str>> {
    fn among<'p, 'a, N>(
        run: &'p str,
        fields: &'a [(String, N)],
        members: &impl Fn(&'a N) -> Option<&'a [(String, N)]>,
    ) -> Option<Vec<&'p str>> {
        let mut names = Vec::new();
        let mut left = run;
        let run = [run];
        let mut parts = TextParts::of(&run);
        member_of_text(fields, parts.next()?, parts, members, &mut |fields, at| {
            let (outer, name) = left.split_at(left.len() - fields[at].0.len());
            names.push(name);
            left = outer.strip_suffix('.').unwrap_or(outer);
        })?;
        names.reverse();
        Some(names)
    }
    let typed = struct_fields(dcur).and_then(|fields| among(run, fields, &FieldDesc::members));
    typed.or_else(|| among(run, &s.fields, &PvField::members))
}

/// Mutable union dereference / selection — pvxs `traverse(modify=true)`
/// union branch (data.cpp:867-905). Shared by the plain-union field arm
/// and the union-array-element arm.
///
/// - bare `->` (no member): dereference the current selection; a null
///   union (no arm selected) has nothing to dereference → `None`
///   (data.cpp:900-904).
/// - `->member` with a descriptor: look the member up in the union
///   descriptor; when it is not the currently-selected arm, allocate its
///   default payload and update the selector (select/switch,
///   data.cpp:877-887); then descend into it.
/// - `->member` without a descriptor (inside an `any` region): may only
///   dereference an already-selected matching member.
fn select_union_member<'f, 'd>(
    selector: &mut i32,
    variant_name: &mut String,
    value: &'f mut PvField,
    dcur: Option<&'d FieldDesc>,
    member: Option<&str>,
) -> Option<(CurMut<'f>, Option<&'d FieldDesc>)> {
    let desc = match union_arm(*selector, variant_name, dcur, member)? {
        Arm::Selected(desc) => desc,
        Arm::Declared(index, (name, desc)) => {
            *value = default_for(desc);
            *selector = index as i32;
            variant_name.clone_from(name);
            Some(desc)
        }
    };
    Some((CurMut::Field(value), desc))
}

/// Walk leaf paths for `desc` (depth-first §5.4).
fn walk_leaf_paths(desc: &FieldDesc, prefix: &str) -> Vec<String> {
    let mut out = Vec::new();
    match desc {
        FieldDesc::Structure { fields, .. } => {
            for (name, child) in fields {
                let path = if prefix.is_empty() {
                    name.clone()
                } else {
                    format!("{prefix}.{name}")
                };
                if matches!(child, FieldDesc::Structure { .. }) {
                    out.extend(walk_leaf_paths(child, &path));
                } else {
                    out.push(path);
                }
            }
        }
        _ => {
            if !prefix.is_empty() {
                out.push(prefix.to_string());
            }
        }
    }
    out
}

/// Why a copy-in failed: pvxs `NoField` or `NoConvert`.
enum Miss {
    NoField,
    NoConvert,
}

/// The type of a source value, always checked against the value by
/// [`Ty::of`]: converting by a type the value is not one of need not end.
#[derive(Clone, Copy)]
enum Ty<'a> {
    /// The value is one of this type.
    Is(&'a FieldDesc),
    /// Declared of this type, and not one: converted where a type is needed.
    Not(&'a FieldDesc),
    /// Read off the value: none is declared, or an `any` or a union, which
    /// says nothing of a value given without one.
    Own,
}

impl<'a> Ty<'a> {
    fn of(decl: Option<&'a FieldDesc>, v: &PvField) -> Self {
        match decl {
            Some(FieldDesc::Variant) if !matches!(v, PvField::Variant(_)) => Ty::Own,
            Some(FieldDesc::Union { .. }) if !matches!(v, PvField::Union { .. }) => Ty::Own,
            _ => Self::checked(decl, |d| super::value_matches_descriptor(v, d).is_ok()),
        }
    }

    fn checked(decl: Option<&'a FieldDesc>, is: impl FnOnce(&FieldDesc) -> bool) -> Self {
        match decl {
            None => Ty::Own,
            Some(d) if is(d) => Ty::Is(d),
            Some(d) => Ty::Not(d),
        }
    }

    /// The type of `v`, which a value of type `self` holds in a member
    /// declared `decl`.
    fn part(self, decl: Option<&'a FieldDesc>, v: &PvField) -> Self {
        match (self, decl) {
            (Ty::Is(_), Some(d)) => Ty::Is(d),
            _ => Self::of(decl, v),
        }
    }

    /// [`Ty::part`] of a row of a structure array.
    fn row(self, decl: Option<&'a FieldDesc>, s: &PvStructure) -> Self {
        match (self, decl) {
            (Ty::Is(_), Some(d)) => Ty::Is(d),
            _ => Self::checked(decl, |d| {
                matches!(d, FieldDesc::Structure { struct_id, fields }
                    if structure_matches(s, struct_id, fields).is_ok())
            }),
        }
    }

    fn declared(self) -> Option<&'a FieldDesc> {
        match self {
            Ty::Is(d) | Ty::Not(d) => Some(d),
            Ty::Own => None,
        }
    }
}

/// A source as pvxs `copyIn` receives it (`data.cpp:154-166`, `:750`):
/// null, a scalar or array it unpacks (`Plain`), or a typed compound
/// `Value`: a structure, or the non-structure value an `any` holds
/// (`Held`), or what a union holds and the member it selected (`Member`).
#[derive(Clone, Copy)]
enum Src<'a> {
    Null,
    Plain(Ty<'a>, &'a PvField),
    Struct(Ty<'a>, &'a PvStructure),
    Held(Ty<'a>, &'a PvField),
    Member(Member<'a>),
}

/// The value a union holds, and its choice of member: out of `decl` where
/// the source's own type declares one, else by the name the value carries.
#[derive(Clone, Copy)]
struct Member<'a> {
    selector: usize,
    name: &'a str,
    decl: Option<&'a [(String, FieldDesc)]>,
    ty: Ty<'a>,
    value: &'a PvField,
}

impl<'a> Member<'a> {
    /// What a union declared of `variants` holds, in a value of type `ty`.
    fn of(
        ty: Ty<'a>,
        variants: Option<&'a [(String, FieldDesc)]>,
        selector: i32,
        name: &'a str,
        value: &'a PvField,
    ) -> Src<'a> {
        let Ok(selector) = usize::try_from(selector) else {
            return Src::Null;
        };
        if matches!(value, PvField::Null) {
            return Src::Null;
        }
        let decl = variants.and_then(|variants| Some((variants, variants.get(selector)?)));
        Src::Member(match decl {
            Some((variants, (name, d))) => Member {
                selector,
                name,
                decl: Some(variants),
                ty: ty.part(Some(d), value),
                value,
            },
            None => Member {
                selector,
                name,
                decl: None,
                ty: Ty::Own,
                value,
            },
        })
    }

    /// The member of `variants` this one goes into. A choice made in a
    /// declared type carries over by name, and to the first member of its
    /// type where the name is unknown (`data.cpp:690-704`). An undeclared
    /// value counts in `variants`, unless both its name and what it holds
    /// say it was selected in another type.
    fn index_in(&self, variants: &[(String, FieldDesc)]) -> Option<usize> {
        let i = self.selector;
        if let Some(decl) = self.decl {
            return counterpart(&mut Pairing::default(), decl, i, variants)
                .or_else(|| first_of_type(variants, &decl[i].1));
        }
        let is_of = |i: usize| super::value_goes_as(self.value, &variants[i].1).is_ok();
        let is_named = |i: usize| variants[i].0 == self.name;
        if i < variants.len() && (self.name.is_empty() || is_named(i) || is_of(i)) {
            return Some(i);
        }
        let mut named = (0..variants.len()).filter(|&i| is_named(i)).peekable();
        if self.name.is_empty() {
            None
        } else if named.peek().is_some() {
            named.find(|&i| is_of(i))
        } else {
            first_of_type(variants, &self.value.wire_descriptor()?)
        }
    }
}

/// How a typed value that selects no member is placed (`data.cpp:690-704`).
fn first_of_type(variants: &[(String, FieldDesc)], ty: &FieldDesc) -> Option<usize> {
    variants.iter().position(|(_, d)| same_type(ty, d))
}

/// Where `here[i]` goes among the members `there` of another type: the one
/// it pairs with, or the last of its name, as pvxs looks one up, where
/// `there` repeats the name less often.
fn counterpart<A, B>(
    pairing: &mut Pairing,
    here: &[(String, A)],
    i: usize,
    there: &[(String, B)],
) -> Option<usize> {
    pairing
        .find(here, i, there)
        .or_else(|| there.iter().rposition(|(n, _)| *n == here[i].0))
}

impl<'a> Src<'a> {
    fn held(ty: Ty<'a>, v: &'a PvField) -> Self {
        match v {
            PvField::Null => Src::Null,
            PvField::Structure(s) => Src::Struct(ty, s),
            _ => Src::Held(ty, v),
        }
    }

    /// What a union passes to any field but a union (`data.cpp:750`).
    fn deref(self) -> Self {
        match self {
            Src::Member(m) => Src::held(m.ty, m.value),
            _ => self,
        }
    }

    fn ty(&self) -> Option<Cow<'a, FieldDesc>> {
        let own = match self.deref() {
            Src::Null | Src::Member(_) => return None,
            Src::Struct(Ty::Own, s) => s.wire_descriptor()?,
            Src::Plain(Ty::Own, v) | Src::Held(Ty::Own, v) => v.wire_descriptor()?,
            Src::Struct(Ty::Is(d) | Ty::Not(d), _)
            | Src::Plain(Ty::Is(d) | Ty::Not(d), _)
            | Src::Held(Ty::Is(d) | Ty::Not(d), _) => return Some(Cow::Borrowed(d)),
        };
        Some(Cow::Owned(own))
    }
}

/// [`copy_in`] of the field `v` of type `ty`: a structure, or what a union
/// or an `any` holds, passes as a typed value.
fn copy_field(
    dst: &FieldDesc,
    cur: Option<&PvField>,
    ty: Ty<'_>,
    v: &PvField,
) -> Result<PvField, Miss> {
    let src = match v {
        PvField::Null => Src::Null,
        PvField::Structure(s) => Src::Struct(ty, s),
        PvField::Union {
            selector,
            variant_name,
            value,
        } => {
            let variants = match ty.declared() {
                Some(FieldDesc::Union { variants, .. }) => Some(&variants[..]),
                _ => None,
            };
            Member::of(ty, variants, *selector, variant_name, value)
        }
        PvField::Variant(any) => return with_held(ty, any, |src| copy_in(dst, cur, src)),
        _ => Src::Plain(ty, v),
    };
    copy_in(dst, cur, src)
}

/// `f` of what an `any`, or an element of an `any[]`, of type `ty` holds, as
/// a field of the type the `any` declares takes it.
fn with_held<T>(
    ty: Ty<'_>,
    any: &VariantValue,
    f: impl FnOnce(Src<'_>) -> Result<T, Miss>,
) -> Result<T, Miss> {
    let v = &any.value;
    let d = match &any.desc {
        Some(d) if !matches!(v, PvField::Null) => d,
        _ => return f(Src::held(Ty::Own, v)),
    };
    if matches!(ty, Ty::Is(_)) || super::value_matches_descriptor(v, d).is_ok() {
        return f(Src::held(Ty::Is(d), v));
    }
    let v = field_copy::copied_in(d, None, None, v).ok_or(Miss::NoConvert)?;
    f(Src::held(Ty::Is(d), &v))
}

/// pvxs `Value::copyIn` of `src` into a field of type `dst` holding `cur`
/// (`data.cpp:536-772`).
fn copy_in(dst: &FieldDesc, cur: Option<&PvField>, src: Src<'_>) -> Result<PvField, Miss> {
    let src = match dst {
        FieldDesc::Union { .. } => src,
        _ => src.deref(),
    };
    match dst {
        FieldDesc::Scalar(t) => match src {
            Src::Plain(_, PvField::Scalar(sv)) => coerce_scalar(sv, *t, ScalarCopy::In)
                .map(PvField::Scalar)
                .ok_or(Miss::NoConvert),
            _ => Err(Miss::NoConvert),
        },
        FieldDesc::ScalarArray(t) => match src {
            // An empty array clears, whatever it held (`data.cpp:614-616`).
            Src::Plain(_, v) if is_empty_array(v) => Ok(PvField::ScalarArray(Vec::new())),
            // As is (`data.cpp:646-648`).
            Src::Plain(_, v @ PvField::ScalarArrayTyped(a)) if a.scalar_type() == *t => {
                Ok(v.clone())
            }
            // `convertArr` casts each element, a real into a bool too
            // (`sharedarray.cpp:161-167`): copyOut's rule, not copyIn's.
            Src::Plain(_, PvField::ScalarArray(v)) => cast_elems(v, *t).ok_or(Miss::NoConvert),
            Src::Plain(_, PvField::ScalarArrayTyped(a)) => {
                cast_elems(&a.to_scalar_values(), *t).ok_or(Miss::NoConvert)
            }
            _ => Err(Miss::NoConvert),
        },
        FieldDesc::Structure { struct_id, fields } => match src {
            Src::Struct(ty, s) => struct_in(struct_id, fields, cur, ty, s).map(PvField::Structure),
            _ => Err(Miss::NoConvert),
        },
        FieldDesc::Union { variants, .. } => union_in(variants, cur, src),
        FieldDesc::Variant => Ok(PvField::Variant(Box::new(match src {
            Src::Null => VariantValue {
                desc: None,
                value: PvField::Null,
            },
            _ => any_of(src)?,
        }))),
        FieldDesc::StructureArray { struct_id, fields } => {
            let (ty, arr) = array_src(src)?;
            if is_empty_array(arr) {
                return Ok(PvField::StructureArray(Vec::new()));
            }
            if matches!(ty, Ty::Is(d) if d == dst) {
                return Ok(arr.clone());
            }
            map_elems(ty, arr, |e| match e.deref() {
                Src::Null => Ok(None),
                Src::Struct(ty, s) => struct_in(struct_id, fields, None, ty, s).map(Some),
                _ => Err(Miss::NoConvert),
            })
            .map(PvField::StructureArray)
        }
        FieldDesc::UnionArray { variants, .. } => {
            let (ty, arr) = array_src(src)?;
            if is_empty_array(arr) {
                return Ok(PvField::UnionArray(Vec::new()));
            }
            if matches!(ty, Ty::Is(d) if d == dst) {
                return Ok(arr.clone());
            }
            map_elems(ty, arr, |e| {
                Ok(match union_in(variants, None, e)? {
                    PvField::Union {
                        selector,
                        variant_name,
                        value,
                    } if selector >= 0 => Some(UnionItem {
                        selector,
                        variant_name,
                        value: *value,
                    }),
                    _ => None,
                })
            })
            .map(PvField::UnionArray)
        }
        // An `any[]` holds the source elements as is (`data.cpp:623`,
        // `:642-643`): a union[] element stays a union.
        FieldDesc::VariantArray => {
            let (ty, arr) = array_src(src)?;
            match arr {
                _ if is_empty_array(arr) => Ok(PvField::VariantArray(Vec::new())),
                PvField::UnionArray(items) => {
                    let Some(FieldDesc::UnionArray {
                        struct_id,
                        variants,
                    }) = ty.declared()
                    else {
                        return Err(Miss::NoConvert);
                    };
                    let one = FieldDesc::Union {
                        struct_id: struct_id.clone(),
                        variants: variants.clone(),
                    };
                    let held = |u: &UnionItem| {
                        let value = PvField::Union {
                            selector: u.selector,
                            variant_name: u.variant_name.clone(),
                            value: Box::new(u.value.clone()),
                        };
                        let value = match ty.part(Some(&one), &value) {
                            Ty::Is(_) => value,
                            ty => of_type(Src::held(ty, &value), &one)?,
                        };
                        Ok(VariantValue {
                            value,
                            desc: Some(one.clone()),
                        })
                    };
                    items
                        .iter()
                        .map(|it| it.as_ref().map(held).transpose())
                        .collect::<Result<_, _>>()
                        .map(PvField::VariantArray)
                }
                _ => map_elems(ty, arr, |e| {
                    Ok(match e {
                        Src::Null => None,
                        _ => Some(any_of(e)?),
                    })
                })
                .map(PvField::VariantArray),
            }
        }
    }
}

/// An `any` holding `src`, refused where `src` has no type.
fn any_of(src: Src<'_>) -> Result<VariantValue, Miss> {
    let ty = src.ty().ok_or(Miss::NoConvert)?;
    Ok(VariantValue {
        value: of_type(src, &ty)?,
        desc: Some(ty.into_owned()),
    })
}

/// What `src` holds as a value of `ty`: itself where it is one, else
/// converted.
fn of_type(src: Src<'_>, ty: &FieldDesc) -> Result<PvField, Miss> {
    let is_one = |t| matches!(t, Ty::Is(d) if d == ty);
    match src.deref() {
        Src::Struct(t, s) => {
            let is_one = is_one(t)
                || matches!(ty, FieldDesc::Structure { struct_id, fields }
                    if structure_matches(s, struct_id, fields).is_ok());
            if is_one {
                return Ok(PvField::Structure(s.clone()));
            }
            copy_in(ty, None, src)
        }
        Src::Plain(t, v) | Src::Held(t, v) => {
            if is_one(t) || super::value_matches_descriptor(v, ty).is_ok() {
                return Ok(v.clone());
            }
            copy_field(ty, None, t, v)
        }
        src => copy_in(ty, None, src),
    }
}

/// A structure `src` copied into one of type `struct_id`/`fields` holding
/// `cur`, field by field as pvxs copies struct to struct
/// (`data.cpp:735-757`): every source field, `NoField` for one the
/// destination lacks.
fn struct_in(
    struct_id: &str,
    fields: &[(String, FieldDesc)],
    cur: Option<&PvField>,
    ty: Ty<'_>,
    src: &PvStructure,
) -> Result<PvStructure, Miss> {
    let cur = match cur {
        Some(PvField::Structure(s)) => &s.fields[..],
        _ => &[],
    };
    let mut pairing = Pairing::default();
    let mut out: Vec<_> = (0..fields.len())
        .map(|i| {
            let (name, d) = &fields[i];
            let held = pairing.find(fields, i, cur).map(|at| cur[at].1.clone());
            (name.clone(), held.unwrap_or_else(|| default_for(d)))
        })
        .collect();
    let decl = match ty.declared() {
        Some(FieldDesc::Structure { fields, .. }) => &fields[..],
        _ => &[],
    };
    let (mut typed, mut placed) = (Pairing::default(), Pairing::default());
    for (i, (_, value)) in src.fields.iter().enumerate() {
        let to = counterpart(&mut placed, &src.fields, i, fields).ok_or(Miss::NoField)?;
        let d = typed.find(&src.fields, i, decl).map(|at| &decl[at].1);
        out[to].1 = copy_field(&fields[to].1, Some(&out[to].1), ty.part(d, value), value)?;
    }
    Ok(PvStructure {
        struct_id: struct_id.to_string(),
        fields: out,
    })
}

/// pvxs `copyIn` into a union (`data.cpp:683-727`): a scalar or array
/// goes into the selected member, else into the first member it converts
/// into; what a union holds goes into the member it selected; any other
/// typed value selects the first member of its type and takes its ids.
fn union_in(
    variants: &[(String, FieldDesc)],
    cur: Option<&PvField>,
    src: Src<'_>,
) -> Result<PvField, Miss> {
    let select = |i: usize, value: PvField| PvField::Union {
        selector: i as i32,
        variant_name: variants[i].0.clone(),
        value: Box::new(value),
    };
    match src {
        Src::Null => Ok(PvField::Union {
            selector: -1,
            variant_name: String::new(),
            value: Box::new(PvField::Null),
        }),
        Src::Plain(..) => {
            if let Some(PvField::Union {
                selector, value, ..
            }) = cur
                && let Some((_, d)) = usize::try_from(*selector)
                    .ok()
                    .and_then(|i| variants.get(i))
            {
                return Ok(select(*selector as usize, copy_in(d, Some(value), src)?));
            }
            variants
                .iter()
                .enumerate()
                .find_map(|(i, (_, d))| copy_in(d, None, src).ok().map(|v| select(i, v)))
                .ok_or(Miss::NoConvert)
        }
        Src::Member(m) => {
            let i = m.index_in(variants).ok_or(Miss::NoConvert)?;
            copy_field(&variants[i].1, None, m.ty, m.value).map(|v| select(i, v))
        }
        Src::Struct(..) | Src::Held(..) => {
            let ty = src.ty().ok_or(Miss::NoConvert)?;
            let i = first_of_type(variants, &ty).ok_or(Miss::NoConvert)?;
            of_type(src, &variants[i].1).map(|v| select(i, v))
        }
    }
}

/// The array a compound-array field takes: pvxs copies only an array into
/// one (`data.cpp:659`).
fn array_src(src: Src<'_>) -> Result<(Ty<'_>, &PvField), Miss> {
    match src {
        Src::Plain(ty, v) => Ok((ty, v)),
        _ => Err(Miss::NoConvert),
    }
}

/// `f` over the elements of compound array `arr`, each as the value it
/// holds: a structure, a union's member, an `any`'s value.
fn map_elems<T>(
    ty: Ty<'_>,
    arr: &PvField,
    mut f: impl FnMut(Src<'_>) -> Result<T, Miss>,
) -> Result<Vec<T>, Miss> {
    match arr {
        PvField::StructureArray(items) => {
            let one = match ty.declared() {
                Some(FieldDesc::StructureArray { struct_id, fields }) => {
                    Some(FieldDesc::Structure {
                        struct_id: struct_id.clone(),
                        fields: fields.clone(),
                    })
                }
                _ => None,
            };
            items
                .iter()
                .map(|it| {
                    f(match it {
                        Some(s) => Src::Struct(ty.row(one.as_ref(), s), s),
                        None => Src::Null,
                    })
                })
                .collect()
        }
        PvField::UnionArray(items) => {
            let variants = match ty.declared() {
                Some(FieldDesc::UnionArray { variants, .. }) => Some(&variants[..]),
                _ => None,
            };
            items
                .iter()
                .map(|it| {
                    f(match it {
                        Some(u) => Member::of(ty, variants, u.selector, &u.variant_name, &u.value),
                        None => Src::Null,
                    })
                })
                .collect()
        }
        PvField::VariantArray(items) => items
            .iter()
            .map(|it| match it {
                Some(any) => with_held(ty, any, &mut f),
                None => f(Src::Null),
            })
            .collect(),
        _ => Err(Miss::NoConvert),
    }
}

fn cast_elems(elems: &[ScalarValue], t: ScalarType) -> Option<PvField> {
    elems
        .iter()
        .map(|e| coerce_scalar(e, t, ScalarCopy::Array))
        .collect::<Option<Vec<_>>>()
        .map(PvField::ScalarArray)
}

/// Whether scalar array `held` has the elements [`cast_elems`] makes of those
/// of `src`, found without making them; `None` for what it does not cast.
#[cfg(feature = "client")]
pub(crate) fn holds_cast(src: &PvField, t: ScalarType, held: &PvField) -> Option<bool> {
    let len = |of: &PvField| match of {
        PvField::ScalarArray(v) => Some(v.len()),
        PvField::ScalarArrayTyped(a) => Some(a.len()),
        _ => None,
    };
    let at = |of: &PvField, i| match of {
        PvField::ScalarArray(v) => v.get(i).cloned(),
        PvField::ScalarArrayTyped(a) => a.get(i),
        _ => None,
    };
    if matches!(src, PvField::ScalarArrayTyped(a) if a.scalar_type() == t) {
        return None;
    }
    let (n, held_n) = (len(src)?, len(held)?);
    Some(
        n == held_n
            && (0..n).all(|i| {
                let made = at(src, i).and_then(|e| coerce_scalar(&e, t, ScalarCopy::Array));
                (made.zip(at(held, i)))
                    .is_some_and(|(made, held)| crate::pvdata::structure::same_scalar(&made, &held))
            }),
    )
}

pub(crate) fn is_empty_array(f: &PvField) -> bool {
    match f {
        PvField::ScalarArray(v) => v.is_empty(),
        PvField::ScalarArrayTyped(a) => a.is_empty(),
        PvField::StructureArray(v) => v.is_empty(),
        PvField::UnionArray(v) => v.is_empty(),
        PvField::VariantArray(v) => v.is_empty(),
        _ => false,
    }
}

/// pvxs `Value::_equal` (`data.cpp:325-370`): the same kinds and member
/// names in the same order at every depth, ids not compared.
fn same_type(a: &FieldDesc, b: &FieldDesc) -> bool {
    let members = |x: &[(String, FieldDesc)], y: &[(String, FieldDesc)]| {
        x.len() == y.len()
            && x.iter()
                .zip(y)
                .all(|((n, d), (m, e))| n == m && same_type(d, e))
    };
    match (a, b) {
        (FieldDesc::Structure { fields: x, .. }, FieldDesc::Structure { fields: y, .. })
        | (
            FieldDesc::StructureArray { fields: x, .. },
            FieldDesc::StructureArray { fields: y, .. },
        ) => members(x, y),
        (FieldDesc::Union { variants: x, .. }, FieldDesc::Union { variants: y, .. })
        | (FieldDesc::UnionArray { variants: x, .. }, FieldDesc::UnionArray { variants: y, .. }) => {
            members(x, y)
        }
        _ => a == b,
    }
}

/// Which way a scalar crosses a pvxs `Value`: `In` is `copyIn`, a store into
/// a field (`set`, `assign`, a put); `Out` is `copyOut`, a read of one
/// (`get_as`, pvxs `as<T>()`); `Array` is `convertArr`, an element cast into
/// an array of another type (`sharedarray.cpp:161-167`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum ScalarCopy {
    In,
    Out,
    Array,
}

/// Coerce one scalar value into another scalar type. Returns `None`
/// for unsupported pairs. Currently covers numeric↔numeric, numeric↔string,
/// string↔string, and bool↔bool.
pub(crate) fn coerce_scalar(
    sv: &ScalarValue,
    target: ScalarType,
    side: ScalarCopy,
) -> Option<ScalarValue> {
    use ScalarValue::*;
    let as_i64: Option<i64> = match sv {
        // As is, a string's bytes too (`data.cpp:599`).
        _ if sv.scalar_type() == target => return Some(sv.clone()),
        // The same parse on both sides (`data.cpp:442-463`, `:525`).
        String(s) => {
            return crate::pvdata::convert::scalar_from_str(target, &s.as_str_lossy()).ok();
        }
        // A string target takes the text form and no number.
        _ if target == ScalarType::String => return Some(String(text_form(sv).into())),
        Boolean(b) => Some(if *b { 1 } else { 0 }),
        Byte(x) => Some(*x as i64),
        Short(x) => Some(*x as i64),
        Int(x) => Some(*x as i64),
        Long(x) => Some(*x),
        UByte(x) => Some(*x as i64),
        UShort(x) => Some(*x as i64),
        UInt(x) => Some(*x as i64),
        ULong(x) => Some(*x as i64),
        // C++ cast semantics for the double → integer step, as pvxs's
        // `Value::copyIn` performs it (`data.cpp:551-578`): out of range
        // overflows rather than saturating. See `pvdata::cpp_cast`.
        Float(x) => Some(crate::pvdata::cpp_cast::double_to_i64(*x as f64)),
        Double(x) => Some(crate::pvdata::cpp_cast::double_to_i64(*x)),
    };
    // pvxs dispatches on the STORE's signedness (`data.cpp:551` vs `:565`):
    // an unsigned leaf casts the double to `uint64_t`, not to `int64_t`. The
    // two agree once truncated to a narrower width — the low bits are the
    // same — but differ at full width, where `uint64_t(2^64)` is 0 while
    // `int64_t(2^64)` is `INT64_MIN` (2^63 reinterpreted).
    let as_u64: Option<u64> = match sv {
        Float(x) => Some(crate::pvdata::cpp_cast::double_to_u64(*x as f64)),
        Double(x) => Some(crate::pvdata::cpp_cast::double_to_u64(*x)),
        _ => as_i64.map(|i| i as u64),
    };
    // `convertArr` casts a real straight into the element type, not through
    // a 64-bit store: a narrower signed one, and `uint8_t`/`uint16_t`, come
    // from a 32-bit conversion, `uint32_t` from a 64-bit one.
    let real = match sv {
        Float(x) => Some(f64::from(*x)),
        Double(x) => Some(*x),
        _ => None,
    };
    if side == ScalarCopy::Array
        && let Some(x) = real
    {
        let narrow = crate::pvdata::cpp_cast::double_to_i32(x);
        match target {
            ScalarType::Byte => return Some(Byte(narrow as i8)),
            ScalarType::Short => return Some(Short(narrow as i16)),
            ScalarType::Int => return Some(Int(narrow)),
            ScalarType::UByte => return Some(UByte(narrow as u8)),
            ScalarType::UShort => return Some(UShort(narrow as u16)),
            ScalarType::UInt => return Some(UInt(as_i64? as u32)),
            _ => {}
        }
    }
    let as_f64: Option<f64> = match sv {
        Float(x) => Some(*x as f64),
        Double(x) => Some(*x),
        // `double(src)` of the uint64 itself (`data.cpp:405`): through
        // int64, past `i64::MAX` it goes negative.
        ULong(x) => Some(*x as f64),
        _ => as_i64.map(|i| i as f64),
    };
    Some(match target {
        // pvxs `copyIn` into a bool takes a bool or an integer; a real has no
        // arm (`data.cpp:579-593`). `copyOut` casts it, `bool(src)`
        // (`data.cpp:408`).
        ScalarType::Boolean => Boolean(match sv {
            Float(_) | Double(_) if side == ScalarCopy::In => return None,
            Float(x) => *x != 0.0,
            Double(x) => *x != 0.0,
            _ => as_i64? != 0,
        }),
        ScalarType::Byte => Byte(as_i64? as i8),
        ScalarType::Short => Short(as_i64? as i16),
        ScalarType::Int => Int(as_i64? as i32),
        ScalarType::Long => Long(as_i64?),
        ScalarType::UByte => UByte(as_u64? as u8),
        ScalarType::UShort => UShort(as_u64? as u16),
        ScalarType::UInt => UInt(as_u64? as u32),
        ScalarType::ULong => ULong(as_u64?),
        ScalarType::Float => Float(as_f64? as f32),
        ScalarType::Double => Double(as_f64?),
        ScalarType::String => String(text_form(sv).into()),
    })
}

/// `SB()<<` of `sv`, the text a scalar takes in a string field.
fn text_form(sv: &ScalarValue) -> std::string::String {
    use ScalarValue::*;
    match sv {
        Boolean(b) => b.to_string(),
        Byte(x) => x.to_string(),
        Short(x) => x.to_string(),
        Int(x) => x.to_string(),
        Long(x) => x.to_string(),
        UByte(x) => x.to_string(),
        UShort(x) => x.to_string(),
        UInt(x) => x.to_string(),
        ULong(x) => x.to_string(),
        // `SB()<<double` (`data.cpp:602`).
        Float(x) => crate::pvdata::fmt::render_real(f64::from(*x)),
        Double(x) => crate::pvdata::fmt::render_real(*x),
        String(s) => s.as_str_lossy().into_owned(),
    }
}

// ── from/into conversion traits ──────────────────────────────────────────

/// Trait for typed reads via [`Value::get_as`].
#[allow(clippy::result_unit_err)]
pub trait FromScalarValue: Sized {
    fn from_scalar(sv: ScalarValue) -> Result<Self, ()>;
}

/// Trait for typed writes via [`Value::set`]. Implementors convert
/// themselves into the descriptor's target scalar type.
#[allow(clippy::result_unit_err)]
pub trait IntoScalarValue {
    fn into_scalar(self, target: ScalarType) -> Result<ScalarValue, ()>;
}

macro_rules! impl_from_scalar_int {
    ($($t:ty),*) => {
        $(impl FromScalarValue for $t {
            fn from_scalar(sv: ScalarValue) -> Result<Self, ()> {
                let target = match std::any::type_name::<$t>() {
                    "i8" => ScalarType::Byte,
                    "i16" => ScalarType::Short,
                    "i32" => ScalarType::Int,
                    "i64" => ScalarType::Long,
                    "u8" => ScalarType::UByte,
                    "u16" => ScalarType::UShort,
                    "u32" => ScalarType::UInt,
                    "u64" => ScalarType::ULong,
                    _ => return Err(()),
                };
                let coerced = coerce_scalar(&sv, target, ScalarCopy::Out).ok_or(())?;
                match coerced {
                    ScalarValue::Byte(x) => Ok(x as $t),
                    ScalarValue::Short(x) => Ok(x as $t),
                    ScalarValue::Int(x) => Ok(x as $t),
                    ScalarValue::Long(x) => Ok(x as $t),
                    ScalarValue::UByte(x) => Ok(x as $t),
                    ScalarValue::UShort(x) => Ok(x as $t),
                    ScalarValue::UInt(x) => Ok(x as $t),
                    ScalarValue::ULong(x) => Ok(x as $t),
                    _ => Err(()),
                }
            }
        })*
    };
}

impl_from_scalar_int!(i8, i16, i32, i64, u8, u16, u32, u64);

impl FromScalarValue for f32 {
    fn from_scalar(sv: ScalarValue) -> Result<Self, ()> {
        let coerced = coerce_scalar(&sv, ScalarType::Float, ScalarCopy::Out).ok_or(())?;
        if let ScalarValue::Float(f) = coerced {
            Ok(f)
        } else {
            Err(())
        }
    }
}

impl FromScalarValue for f64 {
    fn from_scalar(sv: ScalarValue) -> Result<Self, ()> {
        let coerced = coerce_scalar(&sv, ScalarType::Double, ScalarCopy::Out).ok_or(())?;
        if let ScalarValue::Double(f) = coerced {
            Ok(f)
        } else {
            Err(())
        }
    }
}

impl FromScalarValue for bool {
    fn from_scalar(sv: ScalarValue) -> Result<Self, ()> {
        let coerced = coerce_scalar(&sv, ScalarType::Boolean, ScalarCopy::Out).ok_or(())?;
        if let ScalarValue::Boolean(b) = coerced {
            Ok(b)
        } else {
            Err(())
        }
    }
}

impl FromScalarValue for String {
    fn from_scalar(sv: ScalarValue) -> Result<Self, ()> {
        let coerced = coerce_scalar(&sv, ScalarType::String, ScalarCopy::Out).ok_or(())?;
        if let ScalarValue::String(s) = coerced {
            Ok(s.as_str_lossy().into_owned())
        } else {
            Err(())
        }
    }
}

macro_rules! impl_into_scalar_int {
    ($($t:ty),*) => {
        $(impl IntoScalarValue for $t {
            fn into_scalar(self, target: ScalarType) -> Result<ScalarValue, ()> {
                coerce_scalar(&ScalarValue::from(self), target, ScalarCopy::In).ok_or(())
            }
        })*
    };
}

impl_into_scalar_int!(i8, i16, i32, i64, u8, u16, u32, u64);

impl IntoScalarValue for f32 {
    fn into_scalar(self, target: ScalarType) -> Result<ScalarValue, ()> {
        coerce_scalar(&ScalarValue::Float(self), target, ScalarCopy::In).ok_or(())
    }
}

impl IntoScalarValue for f64 {
    fn into_scalar(self, target: ScalarType) -> Result<ScalarValue, ()> {
        coerce_scalar(&ScalarValue::Double(self), target, ScalarCopy::In).ok_or(())
    }
}

impl IntoScalarValue for bool {
    fn into_scalar(self, target: ScalarType) -> Result<ScalarValue, ()> {
        coerce_scalar(&ScalarValue::Boolean(self), target, ScalarCopy::In).ok_or(())
    }
}

impl IntoScalarValue for &str {
    fn into_scalar(self, target: ScalarType) -> Result<ScalarValue, ()> {
        coerce_scalar(&ScalarValue::String(self.into()), target, ScalarCopy::In).ok_or(())
    }
}

impl IntoScalarValue for String {
    fn into_scalar(self, target: ScalarType) -> Result<ScalarValue, ()> {
        coerce_scalar(&ScalarValue::String(self.into()), target, ScalarCopy::In).ok_or(())
    }
}

#[cfg(test)]
mod copy_in_model;

#[cfg(test)]
mod tests {
    use super::*;

    #[cfg(feature = "client")]
    #[test]
    fn an_array_is_held_where_it_equals_the_cast_one() {
        use ScalarType as T;
        let types = [
            (T::Boolean, vec!["true", "false"]),
            (T::Byte, vec!["-128", "7"]),
            (T::Short, vec!["-32768", "7"]),
            (T::Int, vec!["-2147483648", "7"]),
            (T::Long, vec!["-9007199254740993", "7"]),
            (T::UByte, vec!["255", "7"]),
            (T::UShort, vec!["65535", "7"]),
            (T::UInt, vec!["4294967295", "7"]),
            (T::ULong, vec!["18446744073709551615", "7"]),
            (T::Float, vec!["nan", "-1e30", "0.1", "7"]),
            (T::Double, vec!["nan", "1e300", "-0.1", "7"]),
            (T::String, vec!["7", "1", "0"]),
            (T::String, vec!["7", "no number"]),
        ];
        let number = |v, t| coerce_scalar(&ScalarValue::Int(v), t, ScalarCopy::In).unwrap();
        let typed = |v: &[ScalarValue], t| {
            PvField::ScalarArrayTyped(
                crate::pvdata::TypedScalarArray::from_scalar_values(v, t).unwrap(),
            )
        };
        let (mut same, mut other) = (0, 0);
        for (from, texts) in &types {
            let values: Vec<ScalarValue> = (texts.iter())
                .map(|text| ScalarValue::String((*text).into()))
                .map(|text| coerce_scalar(&text, *from, ScalarCopy::In).unwrap())
                .collect();
            for src in [PvField::ScalarArray(values.clone()), typed(&values, *from)] {
                for (to, _) in &types {
                    let desc = FieldDesc::ScalarArray(*to);
                    let made = field_copy::copy_in_field(&desc, None, None, &src);
                    let cast = match &made {
                        Some(PvField::ScalarArray(v)) => v.clone(),
                        Some(PvField::ScalarArrayTyped(a)) => a.to_scalar_values(),
                        _ => vec![number(7, *to); values.len()],
                    };
                    let mut last = cast.clone();
                    *last.last_mut().unwrap() = number(1, *to);
                    for held in [&cast[..], &cast[1..], &last, &[]] {
                        for held in [PvField::ScalarArray(held.to_vec()), typed(held, *to)] {
                            let want = made.as_ref().is_some_and(|made| made.same_value(&held));
                            let own = matches!(src, PvField::ScalarArrayTyped(_)) && from == to;
                            let found = holds_cast(&src, *to, &held);
                            assert_eq!(found, (!own).then_some(want), "{src:?} in {held:?}");
                            *if want { &mut same } else { &mut other } += 1;
                        }
                    }
                }
            }
        }
        assert!(same > 300 && other > 900, "{same} and {other}");
    }

    /// A real stored into a string field is `SB()<<double` (`data.cpp:602`).
    #[test]
    fn a_real_coerces_to_the_stream_default_text() {
        let text = |sv| match coerce_scalar(&sv, ScalarType::String, ScalarCopy::In) {
            Some(ScalarValue::String(s)) => s.as_str_lossy().into_owned(),
            other => panic!("{other:?}"),
        };
        assert_eq!(text(ScalarValue::Double(1e20)), "1e+20");
        assert_eq!(text(ScalarValue::Double(1.0 / 3.0)), "0.333333");
        assert_eq!(text(ScalarValue::Float(0.1)), "0.1");
    }

    /// A string read or stored as a number is pvxs `parseTo` on both sides:
    /// base 0, C whitespace either side, glibc `strtod` with ERANGE refused.
    #[test]
    fn a_string_converts_through_parse_to_on_both_sides() {
        // copyOut (`data.cpp:446-457`).
        let mut v = Value::create_from(NTScalar::new(ScalarType::String).build());
        for (s, want) in [("0x10", 16), (" 12\t", 12), ("010", 8)] {
            v.set("value", s).unwrap();
            assert_eq!(v.get_as::<i32>("value").unwrap(), want, "{s:?}");
        }
        v.set("value", "-1").unwrap();
        assert_eq!(v.get_as::<u32>("value").unwrap(), u32::MAX);
        v.set("value", "18446744073709551615").unwrap();
        assert_eq!(v.get_as::<u64>("value").unwrap(), u64::MAX);
        v.set("value", "0x1p4").unwrap();
        assert_eq!(v.get_as::<f64>("value").unwrap(), 16.0);
        for s in ["1e400", "1e-310"] {
            v.set("value", s).unwrap();
            assert!(v.get_as::<f64>("value").is_err(), "{s:?}");
        }
        v.set("value", "08").unwrap();
        assert!(v.get_as::<i64>("value").is_err());
        // copyIn (`copyInScalar`, `data.cpp:525`).
        let mut i = Value::create_from(NTScalar::new(ScalarType::Int).build());
        i.set("value", "0x10").unwrap();
        assert_eq!(i.get_as::<i32>("value").unwrap(), 16);
        let mut u = Value::create_from(NTScalar::new(ScalarType::ULong).build());
        u.set("value", "18446744073709551615").unwrap();
        assert_eq!(u.get_as::<u64>("value").unwrap(), u64::MAX);
        let mut d = Value::create_from(NTScalar::new(ScalarType::Double).build());
        d.set("value", "0x1p4 ").unwrap();
        assert_eq!(d.get_as::<f64>("value").unwrap(), 16.0);
        assert!(d.set("value", "1e-310").is_err());
    }

    /// A uint64 crosses to a double as `double(src)` both ways
    /// (`copyOutScalar`, `data.cpp:405`; `copyInScalar`), and to a string as
    /// `SB()<<src`: never through int64, where `u64::MAX` is -1.
    #[test]
    fn a_uint64_converts_to_double_and_string_unsigned() {
        let big = u64::MAX as f64;
        assert_eq!(
            coerce_scalar(
                &ScalarValue::ULong(u64::MAX),
                ScalarType::Double,
                ScalarCopy::Out
            ),
            Some(ScalarValue::Double(big))
        );
        let mut u = Value::create_from(NTScalar::new(ScalarType::ULong).build());
        u.set("value", u64::MAX).unwrap();
        assert_eq!(u.get_as::<f64>("value").unwrap(), big);
        let mut d = Value::create_from(NTScalar::new(ScalarType::Double).build());
        d.set("value", u64::MAX).unwrap();
        assert_eq!(d.get_as::<f64>("value").unwrap(), big);
        let mut s = Value::create_from(NTScalar::new(ScalarType::String).build());
        s.set("value", u64::MAX).unwrap();
        assert_eq!(s.get_as::<String>("value").unwrap(), u64::MAX.to_string());
    }

    /// A real read as a bool is `copyOut`'s `bool(src)` (`data.cpp:408`),
    /// though `copyIn` will not store one (`data.cpp:579-593`).
    #[test]
    fn a_real_reads_as_a_bool_but_is_not_stored_into_one() {
        let mut v = Value::create_from(NTScalar::new(ScalarType::Double).build());
        v.set("value", 1.0f64).unwrap();
        assert!(v.get_as::<bool>("value").unwrap());
        v.set("value", f64::NAN).unwrap();
        assert!(v.get_as::<bool>("value").unwrap());
        v.set("value", 0.0f64).unwrap();
        assert!(!v.get_as::<bool>("value").unwrap());
        let mut b = Value::create_from(NTScalar::new(ScalarType::Boolean).build());
        assert!(b.set("value", 1.0f64).is_err());
    }
    use crate::nt::NTScalar;

    fn make_nt_int() -> Value {
        Value::create_from(NTScalar::new(ScalarType::Int).build())
    }

    #[test]
    fn create_from_default_inits_value() {
        let v = make_nt_int();
        assert_eq!(v.get_as::<i64>("value").unwrap(), 0);
        assert!(!v.is_marked("value"));
    }

    #[test]
    fn set_marks_and_stores() {
        let mut v = make_nt_int();
        v.set("value", 42i32).unwrap();
        assert!(v.is_marked("value"));
        assert_eq!(v.get_as::<i32>("value").unwrap(), 42);
    }

    #[test]
    fn set_with_type_coercion_int_to_string() {
        let mut v = Value::create_from(NTScalar::new(ScalarType::String).build());
        v.set("value", 42i64).unwrap();
        assert_eq!(v.get_as::<String>("value").unwrap(), "42");
    }

    #[test]
    fn set_with_type_coercion_string_to_int() {
        let mut v = make_nt_int();
        v.set("value", "123").unwrap();
        assert_eq!(v.get_as::<i64>("value").unwrap(), 123);
    }

    #[test]
    fn unmark_clears_individual_bit() {
        let mut v = make_nt_int();
        v.mark("value").unwrap();
        v.mark("alarm.severity").unwrap();
        assert!(v.is_marked("value"));
        v.unmark("value").unwrap();
        assert!(!v.is_marked("value"));
        assert!(v.is_marked("alarm.severity"));
    }

    #[test]
    fn unmark_all_clears_everything() {
        let mut v = make_nt_int();
        v.mark("value").unwrap();
        v.mark("alarm.severity").unwrap();
        v.unmark_all();
        assert!(!v.is_marked("value"));
        assert!(!v.is_marked("alarm.severity"));
    }

    #[test]
    fn iter_children_returns_top_level_field_names() {
        let v = make_nt_int();
        let children = v.iter_children();
        assert_eq!(children, vec!["value", "alarm", "timeStamp"]);
    }

    #[test]
    fn iter_all_includes_structure_nodes_in_bit_order() {
        // pvxs iall() = 9 descendants for NTScalar (the `alarm` and
        // `timeStamp` structure nodes plus 7 scalar leaves), in bit order.
        let v = make_nt_int();
        let all: Vec<String> = v.iter_all().collect();
        assert_eq!(
            all,
            vec![
                "value",
                "alarm",
                "alarm.severity",
                "alarm.status",
                "alarm.message",
                "timeStamp",
                "timeStamp.secondsPastEpoch",
                "timeStamp.nanoseconds",
                "timeStamp.userTag",
            ]
        );
    }

    #[test]
    fn iter_all_leaves_excludes_structure_nodes() {
        let v = make_nt_int();
        let leaves: Vec<String> = v.iter_all_leaves().collect();
        assert_eq!(leaves.len(), 7);
        assert!(!leaves.contains(&"alarm".to_string()));
    }

    #[test]
    fn iter_marked_only_lists_marked_fields() {
        let mut v = make_nt_int();
        v.mark("value").unwrap();
        v.mark("alarm.message").unwrap();
        let marked = v.iter_marked();
        assert_eq!(marked, vec!["value", "alarm.message"]);
    }

    #[test]
    fn iter_marked_reports_marked_structure_node() {
        // pvxs: marking `alarm` makes imarked() see the alarm node; the
        // leaves stay unmarked unless marked individually.
        let mut v = make_nt_int();
        v.mark("alarm").unwrap();
        assert_eq!(v.iter_marked(), vec!["alarm"]);
        assert!(v.is_marked("alarm"));
        assert!(!v.is_marked("alarm.severity"));
    }

    #[test]
    fn assign_marked_structure_node_marks_only_no_subtree_copy() {
        // pvxs copyIn's struct branch (data.cpp:739-744) calls dfld.mark()
        // for a marked sub-struct and copies NO subtree payload. A bare
        // `alarm` mark therefore propagates only the changed-bit; the
        // destination's own alarm leaves stay untouched.
        let mut src = make_nt_int();
        src.set("alarm.severity", 3i32).unwrap();
        src.set("alarm.status", 1i32).unwrap();
        src.unmark("alarm.severity").unwrap();
        src.unmark("alarm.status").unwrap();
        src.mark("alarm").unwrap(); // only the structure node is marked
        let mut dst = make_nt_int();
        dst.set("alarm.severity", 7i32).unwrap();
        dst.set("alarm.status", 9i32).unwrap();
        dst.assign(&src).unwrap();
        // Destination leaves preserved — no subtree payload was copied.
        assert_eq!(dst.get_as::<i32>("alarm.severity").unwrap(), 7);
        assert_eq!(dst.get_as::<i32>("alarm.status").unwrap(), 9);
        // The structure-node changed-bit still propagates.
        assert!(dst.is_marked("alarm"));
    }

    #[test]
    fn assign_parent_plus_leaf_mark_copies_only_marked_leaf() {
        // Marking the `alarm` node AND the `alarm.severity` leaf transfers
        // only the individually-marked leaf; the unmarked sibling
        // (`alarm.status`) keeps the destination's own value.
        let mut src = make_nt_int();
        src.set("alarm.severity", 3i32).unwrap();
        src.set("alarm.status", 1i32).unwrap();
        src.unmark("alarm.status").unwrap();
        src.mark("alarm").unwrap(); // node + the still-marked severity leaf
        let mut dst = make_nt_int();
        dst.set("alarm.severity", 7i32).unwrap();
        dst.set("alarm.status", 9i32).unwrap();
        dst.assign(&src).unwrap();
        assert_eq!(dst.get_as::<i32>("alarm.severity").unwrap(), 3);
        assert_eq!(dst.get_as::<i32>("alarm.status").unwrap(), 9);
        assert!(dst.is_marked("alarm"));
        assert!(dst.is_marked("alarm.severity"));
    }

    /// Every way to spell a path reaches the member and its mark bit alike.
    #[test]
    fn a_path_marks_the_member_it_writes() {
        let int = || FieldDesc::Scalar(ScalarType::Int);
        let inner = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![("x-y".into(), int())].into(),
        };
        let desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![
                ("value".into(), int()),
                ("a-b".into(), inner),
                ("u".into(), union_value_desc()),
            ]
            .into(),
        };
        for (path, member) in [
            ("value", "value"),
            (".value", "value"),
            ("a-b.x-y", "a-b.x-y"),
            (".a-b.x-y", "a-b.x-y"),
        ] {
            let mut v = Value::create_from(desc.clone());
            v.set(path, 7i32).unwrap();
            assert_eq!(v.iter_marked(), [member], "{path}");
            assert_eq!(v.get_as::<i32>(path).unwrap(), 7, "{path}");
            assert!(v.has(path) && v.is_marked(path), "{path}");
        }
        for path in [".", "value.", "..value", "a-b..x-y", "u.->floatValue"] {
            let mut v = Value::create_from(desc.clone());
            let before = v.field().clone();
            assert!(
                matches!(v.set(path, 7i32), Err(ValueError::NoField(p)) if p == path),
                "{path}"
            );
            assert!(!v.has(path), "{path}");
            assert_eq!(v.field(), &before, "{path}");
        }
    }

    #[test]
    fn set_unknown_path_errors() {
        let mut v = make_nt_int();
        let err = v.set("nonexistent.path", 1i32).unwrap_err();
        assert!(matches!(err, ValueError::NoField(_)));
    }

    #[test]
    fn assign_copies_marked_fields() {
        let mut a = make_nt_int();
        let mut b = make_nt_int();
        b.set("value", 17i32).unwrap();
        b.mark("alarm.severity").unwrap();
        a.assign(&b).unwrap();
        assert_eq!(a.get_as::<i32>("value").unwrap(), 17);
        assert!(a.is_marked("value"));
        assert!(a.is_marked("alarm.severity"));
    }

    // ── path traversal of union/any/array ──

    fn struct_of(name: &str, fdesc: FieldDesc, field: PvField) -> Value {
        let desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![(name.into(), fdesc)].into(),
        };
        let mut s = PvStructure::new("");
        s.fields.push((name.into(), field));
        Value::from_parts(desc, PvField::Structure(s), BitSet::new())
    }

    fn union_value_desc() -> FieldDesc {
        FieldDesc::Union {
            struct_id: String::new(),
            variants: vec![
                ("floatValue".into(), FieldDesc::Scalar(ScalarType::Float)),
                ("intValue".into(), FieldDesc::Scalar(ScalarType::Int)),
            ],
        }
    }

    #[test]
    fn lookup_union_selected_member() {
        let v = struct_of(
            "value",
            union_value_desc(),
            PvField::Union {
                selector: 0,
                variant_name: "floatValue".into(),
                value: Box::new(PvField::Scalar(ScalarValue::Float(1.5))),
            },
        );
        assert_eq!(v.get_as::<f32>("value->floatValue").unwrap(), 1.5);
        // A non-selected member is not reachable.
        assert!(v.lookup("value->intValue").is_none());
        // Bare `->` dereferences the current selection.
        assert!(matches!(
            v.lookup("value->"),
            Some(PvField::Scalar(ScalarValue::Float(_)))
        ));
    }

    #[test]
    fn set_union_selected_member_and_marks_container() {
        let mut v = struct_of(
            "value",
            union_value_desc(),
            PvField::Union {
                selector: 0,
                variant_name: "floatValue".into(),
                value: Box::new(PvField::Scalar(ScalarValue::Float(0.0))),
            },
        );
        v.set("value->floatValue", 2.5f32).unwrap();
        assert_eq!(v.get_as::<f32>("value->floatValue").unwrap(), 2.5);
        // The union occupies one bit; marking its member marks `value`.
        assert!(v.is_marked("value"));
        assert!(v.is_marked("value->floatValue"));
    }

    #[test]
    fn set_selects_null_union_member() {
        // A freshly-created value has a null union (selector -1); pvxs
        // mutable traversal (data.cpp:877-887) selects the named member
        // when writing, so `set("value->floatValue", …)` must succeed and
        // allocate the Float arm. Previously the value-only traversal
        // returned NoField on a null union.
        let desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![("value".into(), union_value_desc())].into(),
        };
        let mut v = Value::create_from(desc);
        v.set("value->floatValue", 2.5f32).unwrap();
        assert_eq!(v.get_as::<f32>("value->floatValue").unwrap(), 2.5);
        assert!(v.is_marked("value"));
        // Bare `->` now dereferences the freshly-selected Float arm.
        assert!(matches!(
            v.lookup("value->"),
            Some(PvField::Scalar(ScalarValue::Float(_)))
        ));
    }

    #[test]
    fn set_switches_selected_union_member() {
        // Writing a *different* member switches the arm (pvxs reselects
        // when fld.desc != the requested member, data.cpp:879-883).
        let mut v = struct_of(
            "value",
            union_value_desc(),
            PvField::Union {
                selector: 0,
                variant_name: "floatValue".into(),
                value: Box::new(PvField::Scalar(ScalarValue::Float(1.0))),
            },
        );
        v.set("value->intValue", 7i32).unwrap();
        assert_eq!(v.get_as::<i32>("value->intValue").unwrap(), 7);
        // The Float arm is no longer selected, so the const read can't
        // reach it.
        assert!(v.lookup("value->floatValue").is_none());
        assert!(v.is_marked("value"));
    }

    #[test]
    fn lookup_mut_selects_null_union_member_allocating_default() {
        // The public mutable lookup selects too: on a null union it
        // allocates the member's default payload (here Float(0.0)).
        let mut v = struct_of(
            "value",
            union_value_desc(),
            PvField::Union {
                selector: -1,
                variant_name: String::new(),
                value: Box::new(PvField::Null),
            },
        );
        let leaf = v.lookup_mut("value->floatValue").unwrap();
        assert!(matches!(leaf, PvField::Scalar(ScalarValue::Float(f)) if *f == 0.0));
    }

    #[test]
    fn set_switches_union_array_element_member() {
        // Member selection also applies to an *existing* union-array
        // element (allocating a new array element is the separately
        // deferred half of this finding). Switch a present `d` element to
        // the `i` arm and write it.
        let mut v = struct_of(
            "cells",
            FieldDesc::UnionArray {
                struct_id: String::new(),
                variants: vec![
                    ("d".into(), FieldDesc::Scalar(ScalarType::Double)),
                    ("i".into(), FieldDesc::Scalar(ScalarType::Int)),
                ],
            },
            PvField::UnionArray(vec![Some(UnionItem {
                selector: 0,
                variant_name: "d".into(),
                value: PvField::Scalar(ScalarValue::Double(3.5)),
            })]),
        );
        v.set("cells[0]->i", 9i32).unwrap();
        assert_eq!(v.get_as::<i32>("cells[0]->i").unwrap(), 9);
        assert!(v.lookup("cells[0]->d").is_none());
    }

    #[test]
    fn lookup_any_deref() {
        let v = struct_of(
            "any",
            FieldDesc::Variant,
            PvField::Variant(Box::new(crate::pvdata::VariantValue {
                desc: Some(FieldDesc::Scalar(ScalarType::Int)),
                value: PvField::Scalar(ScalarValue::Int(7)),
            })),
        );
        assert_eq!(v.get_as::<i32>("any->").unwrap(), 7);
    }

    /// `path` names nothing in `v`, to every reader and writer of a path.
    #[track_caller]
    fn assert_refused(v: &mut Value, path: &str) {
        let before = v.field().clone();
        let missing = Err(ValueError::NoField(path.into()));
        assert!(v.lookup(path).is_none(), "lookup {path}");
        assert!(v.lookup_mut(path).is_none(), "lookup_mut {path}");
        assert_eq!(v.set(path, 1i32), missing, "set {path}");
        assert_eq!(v.mark(path), missing, "mark {path}");
        assert_eq!(v.unmark(path), missing, "unmark {path}");
        assert!(!v.has(path), "has {path}");
        v.mark_all();
        assert!(!v.is_marked(path), "is_marked {path}");
        v.unmark_all();
        assert_eq!(v.field(), &before, "{path}");
    }

    /// A name after `any->` is a member of the structure the `any` holds
    /// (pvxs `testdata.cpp:491-498`).
    #[test]
    fn a_name_after_an_any_is_a_member_of_what_it_holds() {
        let int = || FieldDesc::Scalar(ScalarType::Int);
        let structure = |fields: Vec<(String, FieldDesc)>| FieldDesc::Structure {
            struct_id: String::new(),
            fields: fields.into(),
        };
        let held_desc = structure(vec![
            ("a".into(), int()),
            ("b".into(), int()),
            ("sub".into(), structure(vec![("c".into(), int())])),
        ]);
        let held = VariantValue {
            value: default_for(&held_desc),
            desc: Some(held_desc),
        };
        for (at, fdesc, field) in [
            (
                "any",
                FieldDesc::Variant,
                PvField::Variant(Box::new(held.clone())),
            ),
            (
                "any[0]",
                FieldDesc::VariantArray,
                PvField::VariantArray(vec![Some(held)]),
            ),
        ] {
            let mut v = struct_of("any", fdesc, field);
            let members = [("a", 1), ("b", 2), ("sub.c", 3)];
            for (member, i) in members {
                for path in [format!("{at}->.{member}"), format!("{at}->{member}")] {
                    v.unmark_all();
                    v.set(&path, i).unwrap();
                    assert_eq!(v.iter_marked(), ["any"], "{path}");
                }
            }
            for (member, i) in members {
                for path in [format!("{at}->.{member}"), format!("{at}->{member}")] {
                    assert_eq!(v.get_as::<i32>(&path), Ok(i), "{path}");
                }
            }
            for name in ["bogus", "bogus.c", "sub.bogus"] {
                assert_refused(&mut v, &format!("{at}->{name}"));
            }
            assert!(matches!(
                v.lookup(&format!("{at}->")),
                Some(PvField::Structure(_))
            ));
        }
        // What is no structure has no members.
        let seven = Box::new(VariantValue::scalar(ScalarValue::Int(7)));
        let mut v = struct_of("any", FieldDesc::Variant, PvField::Variant(seven));
        assert_eq!(v.get_as::<i32>("any->"), Ok(7));
        assert_refused(&mut v, "any->value");
        assert_refused(&mut Value::create_from(v.desc().clone()), "any->value");
    }

    /// A path exists when `set` would reach it; asking selects nothing.
    #[test]
    fn a_path_exists_when_a_write_would_reach_it() {
        let int = || FieldDesc::Scalar(ScalarType::Int);
        let rows = || FieldDesc::StructureArray {
            struct_id: String::new(),
            fields: vec![("a".into(), int())].into(),
        };
        let variants = vec![
            ("i".into(), int()),
            ("in".into(), union_value_desc()),
            ("rows".into(), rows()),
            (
                "s".into(),
                FieldDesc::Structure {
                    struct_id: String::new(),
                    fields: vec![("c".into(), int())].into(),
                },
            ),
        ];
        let union = FieldDesc::Union {
            struct_id: String::new(),
            variants,
        };
        let desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![("u".into(), union), ("rows".into(), rows())].into(),
        };
        let mut row = PvStructure::new("");
        row.fields
            .push(("a".into(), PvField::Scalar(ScalarValue::Int(5))));
        for selected in [None, Some("u->i"), Some("u->s")] {
            let mut v = Value::create_from(desc.clone());
            *v.lookup_mut("rows").unwrap() = PvField::StructureArray(vec![Some(row.clone())]);
            if let Some(member) = selected {
                v.lookup_mut(member).unwrap();
            }
            for (path, exists) in [
                ("u->", selected.is_some()),
                ("u->i", true),
                ("u->s", true),
                ("u->s.c", true),
                ("u->in->intValue", true),
                ("u->rows", true),
                ("u->bogus", false),
                ("u->i.c", false),
                ("u->s.bogus", false),
                ("u->in->bogus", false),
                ("u->in->", false),
                ("u->rows[0]", false),
                ("u->rows.a", false),
                ("u.i", false),
                ("rows[0]", true),
                ("rows[0].a", true),
                ("rows[0].bogus", false),
                ("rows[1].a", false),
                ("rows.a", false),
                ("rows->a", false),
                ("bogus->i", false),
            ] {
                let at = format!("{path} with {selected:?}");
                let before = v.field().clone();
                assert_eq!(v.has(path), exists, "has {at}");
                assert_eq!(v.mark(path).is_ok(), exists, "mark {at}");
                assert_eq!(v.is_marked(path), exists, "is_marked {at}");
                assert_eq!(v.marks().is_empty(), !exists, "marks {at}");
                assert_eq!(v.unmark(path).is_ok(), exists, "unmark {at}");
                assert!(v.marks().is_empty(), "marks {at}");
                assert_eq!(v.field(), &before, "{at}");
                assert_eq!(v.clone().lookup_mut(path).is_some(), {
                    // `lookup_mut` lends a field, and an element is not one.
                    exists && path != "rows[0]"
                });
            }
        }
    }

    /// The selector names the member, whatever name the value carries.
    #[test]
    fn a_union_member_is_found_by_its_selector() {
        let mut v = struct_of(
            "value",
            union_value_desc(),
            PvField::Union {
                selector: 1,
                variant_name: String::new(),
                value: Box::new(PvField::Scalar(ScalarValue::Int(3))),
            },
        );
        assert_eq!(v.get_as::<i32>("value->intValue"), Ok(3));
        v.set("value->intValue", 4i32).unwrap();
        assert_eq!(v.get_as::<i32>("value->intValue"), Ok(4));
        assert!(v.lookup("value->floatValue").is_none());
    }

    /// A marked member is copied under any name the wire gave it, also one a
    /// path cannot spell.
    #[test]
    fn assign_copies_a_member_whose_name_is_no_path() {
        let names = ["a.b", "c[0]", "d->e", "", "plain"];
        let desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: names
                .map(|n| (n.to_string(), FieldDesc::Scalar(ScalarType::Int)))
                .to_vec()
                .into(),
        };
        let mut held = PvStructure::new("");
        for (n, i) in names.into_iter().zip(1..) {
            held.fields
                .push((n.into(), PvField::Scalar(ScalarValue::Int(i))));
        }
        let mut src = Value::from_parts(desc.clone(), PvField::Structure(held), BitSet::new());
        src.mark_all();
        assert_eq!(src.iter_marked(), names);
        let mut dst = Value::create_from(desc);
        dst.assign(&src).unwrap();
        assert_eq!(dst.field(), src.field());
        assert_eq!(dst.iter_marked(), names);
    }

    #[test]
    fn lookup_structure_array_element_field() {
        let mut elem = PvStructure::new("");
        elem.fields
            .push(("a".into(), PvField::Scalar(ScalarValue::Int(5))));
        let v = struct_of(
            "rows",
            FieldDesc::StructureArray {
                struct_id: String::new(),
                fields: vec![("a".into(), FieldDesc::Scalar(ScalarType::Int))].into(),
            },
            PvField::StructureArray(vec![Some(elem)]),
        );
        assert_eq!(v.get_as::<i32>("rows[0].a").unwrap(), 5);
        // The subscript is `parseTo<uint64_t>` (pvxs `data.cpp:932`).
        assert_eq!(v.get_as::<i32>("rows[0x0].a").unwrap(), 5);
        assert_eq!(v.get_as::<i32>("rows[ 0].a").unwrap(), 5);
        // Out-of-range index is not reachable.
        assert!(v.lookup("rows[5].a").is_none());
    }

    #[test]
    fn lookup_union_array_element_member() {
        let v = struct_of(
            "cells",
            FieldDesc::UnionArray {
                struct_id: String::new(),
                variants: vec![("d".into(), FieldDesc::Scalar(ScalarType::Double))],
            },
            PvField::UnionArray(vec![Some(UnionItem {
                selector: 0,
                variant_name: "d".into(),
                value: PvField::Scalar(ScalarValue::Double(3.5)),
            })]),
        );
        assert_eq!(v.get_as::<f64>("cells[0]->d").unwrap(), 3.5);
    }

    // ── assign() is driven by the source mark set ──

    #[test]
    fn assign_does_not_copy_unmarked_source_scalar() {
        // Source carries value=5 but it is NOT marked: pvxs leaves the
        // destination unchanged for unmarked source fields.
        let mut src = make_nt_int();
        src.set("value", 5i32).unwrap();
        src.unmark("value").unwrap();
        let mut dst = make_nt_int();
        dst.assign(&src).unwrap();
        assert_eq!(dst.get_as::<i32>("value").unwrap(), 0);
        assert!(!dst.is_marked("value"));
    }

    #[test]
    fn assign_marked_field_absent_in_dest_errors() {
        // Source marks `b`, which the destination descriptor lacks: pvxs
        // throws NoField rather than silently skipping it.
        let src_desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![
                ("a".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("b".into(), FieldDesc::Scalar(ScalarType::Int)),
            ]
            .into(),
        };
        let dst_desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![("a".into(), FieldDesc::Scalar(ScalarType::Int))].into(),
        };
        let mut src = Value::create_from(src_desc);
        src.set("b", 1i32).unwrap();
        let mut dst = Value::create_from(dst_desc);
        let err = dst.assign(&src).unwrap_err();
        assert!(matches!(err, ValueError::NoField(ref p) if p == "b"));
    }

    #[test]
    fn assign_skips_a_marked_structure_absent_in_dest() {
        let mut src = make_nt_int();
        src.set("value", 5i32).unwrap();
        src.mark("alarm").unwrap();
        let mut dst = Value::create_from(FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Int))].into(),
        });
        dst.assign(&src).unwrap();
        assert_eq!(dst.iter_marked(), ["value"]);
        assert_eq!(dst.get_as::<i32>("value").unwrap(), 5);

        src.set("alarm.severity", 1i32).unwrap();
        let err = dst.assign(&src).unwrap_err();
        assert!(matches!(err, ValueError::NoField(p) if p == "alarm.severity"));
    }

    // ── assign() copies non-scalar payloads ──
    //
    // pvxs copyIn() (data.cpp:609-769) copies array / union / any store
    // types; the old scalar-only loop dropped them while still copying
    // the mark, leaving the destination empty but advertising a change.

    /// Build a single-field structure value carrying `field` at `name`,
    /// with that field marked.
    fn one_field_value(name: &str, fdesc: FieldDesc, field: PvField) -> Value {
        let desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![(name.into(), fdesc)].into(),
        };
        let mut s = PvStructure::new("");
        s.fields.push((name.into(), field));
        let mut marks = BitSet::new();
        marks.set(1); // root=0, first child=1
        Value::from_parts(desc, PvField::Structure(s), marks)
    }

    #[test]
    fn assign_copies_scalar_array_payload() {
        let src = one_field_value(
            "value",
            FieldDesc::ScalarArray(ScalarType::Double),
            PvField::ScalarArray(vec![ScalarValue::Double(1.5), ScalarValue::Double(2.5)]),
        );
        let mut dst = Value::create_from((*src.desc).clone());
        dst.assign(&src).unwrap();
        match dst.lookup("value").unwrap() {
            PvField::ScalarArray(v) => {
                assert_eq!(v.len(), 2);
                assert_eq!(v[1], ScalarValue::Double(2.5));
            }
            other => panic!("expected ScalarArray, got {other:?}"),
        }
        assert!(dst.is_marked("value"));
    }

    #[test]
    fn assign_scalar_array_converts_element_type() {
        // Source element type Int, destination element type Long: pvxs
        // converts; we must not drop the payload.
        let src = one_field_value(
            "value",
            FieldDesc::ScalarArray(ScalarType::Int),
            PvField::ScalarArray(vec![ScalarValue::Int(7), ScalarValue::Int(8)]),
        );
        let dst_desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![("value".into(), FieldDesc::ScalarArray(ScalarType::Long))].into(),
        };
        let mut dst = Value::create_from(dst_desc);
        dst.assign(&src).unwrap();
        match dst.lookup("value").unwrap() {
            PvField::ScalarArray(v) => {
                assert_eq!(v[0], ScalarValue::Long(7));
                assert_eq!(v[1], ScalarValue::Long(8));
            }
            other => panic!("expected ScalarArray, got {other:?}"),
        }
    }

    #[test]
    fn assign_copies_selected_union_payload() {
        let union_desc = FieldDesc::Union {
            struct_id: String::new(),
            variants: vec![
                ("i".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("s".into(), FieldDesc::Scalar(ScalarType::String)),
            ],
        };
        let src = one_field_value(
            "u",
            union_desc.clone(),
            PvField::Union {
                selector: 0,
                variant_name: "i".into(),
                value: Box::new(PvField::Scalar(ScalarValue::Int(42))),
            },
        );
        let mut dst = Value::create_from((*src.desc).clone());
        dst.assign(&src).unwrap();
        match dst.lookup("u").unwrap() {
            PvField::Union {
                selector, value, ..
            } => {
                assert_eq!(*selector, 0);
                assert_eq!(**value, PvField::Scalar(ScalarValue::Int(42)));
            }
            other => panic!("expected Union, got {other:?}"),
        }
        assert!(dst.is_marked("u"));
    }

    #[test]
    fn assign_union_reselects_destination_arm_by_descriptor() {
        // Source union has a single `s` (String) variant selected at
        // index 0; destination is `{i: Int, s: String}` where `s` is at
        // index 1. pvxs reselects by descriptor, so the destination must
        // end up selecting arm 1 (`s`), not the source's literal selector
        // 0 (which on the destination is the `i` Int arm).
        let src = one_field_value(
            "u",
            FieldDesc::Union {
                struct_id: String::new(),
                variants: vec![("s".into(), FieldDesc::Scalar(ScalarType::String))],
            },
            PvField::Union {
                selector: 0,
                variant_name: "s".into(),
                value: Box::new(PvField::Scalar(ScalarValue::String("hi".into()))),
            },
        );
        let dst_desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![(
                "u".into(),
                FieldDesc::Union {
                    struct_id: String::new(),
                    variants: vec![
                        ("i".into(), FieldDesc::Scalar(ScalarType::Int)),
                        ("s".into(), FieldDesc::Scalar(ScalarType::String)),
                    ],
                },
            )]
            .into(),
        };
        let mut dst = Value::create_from(dst_desc);
        dst.assign(&src).unwrap();
        match dst.lookup("u").unwrap() {
            PvField::Union {
                selector,
                variant_name,
                value,
            } => {
                assert_eq!(*selector, 1, "must reselect the `s` arm, not keep src 0");
                assert_eq!(variant_name, "s");
                assert_eq!(**value, PvField::Scalar(ScalarValue::String("hi".into())));
            }
            other => panic!("expected Union, got {other:?}"),
        }
    }

    #[test]
    fn assign_union_no_matching_variant_errors() {
        // Source selects a String arm the destination union does not
        // offer — pvxs throws NoConvert.
        let src = one_field_value(
            "u",
            FieldDesc::Union {
                struct_id: String::new(),
                variants: vec![("s".into(), FieldDesc::Scalar(ScalarType::String))],
            },
            PvField::Union {
                selector: 0,
                variant_name: "s".into(),
                value: Box::new(PvField::Scalar(ScalarValue::String("x".into()))),
            },
        );
        let dst_desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![(
                "u".into(),
                FieldDesc::Union {
                    struct_id: String::new(),
                    variants: vec![("i".into(), FieldDesc::Scalar(ScalarType::Int))],
                },
            )]
            .into(),
        };
        let mut dst = Value::create_from(dst_desc);
        let err = dst.assign(&src).unwrap_err();
        assert!(matches!(err, ValueError::NoConvert { .. }));
    }

    #[test]
    fn assign_union_array_reselects_each_element() {
        // Source union-array element selects `s` at index 0 in a
        // single-variant `{s}`; destination is `{i, s}` so the element
        // must reselect to dest index 1.
        let src = one_field_value(
            "ua",
            FieldDesc::UnionArray {
                struct_id: String::new(),
                variants: vec![("s".into(), FieldDesc::Scalar(ScalarType::String))],
            },
            PvField::UnionArray(vec![
                Some(UnionItem {
                    selector: 0,
                    variant_name: "s".into(),
                    value: PvField::Scalar(ScalarValue::String("a".into())),
                }),
                None,
            ]),
        );
        let dst_desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![(
                "ua".into(),
                FieldDesc::UnionArray {
                    struct_id: String::new(),
                    variants: vec![
                        ("i".into(), FieldDesc::Scalar(ScalarType::Int)),
                        ("s".into(), FieldDesc::Scalar(ScalarType::String)),
                    ],
                },
            )]
            .into(),
        };
        let mut dst = Value::create_from(dst_desc);
        dst.assign(&src).unwrap();
        match dst.lookup("ua").unwrap() {
            PvField::UnionArray(items) => {
                assert_eq!(items.len(), 2);
                let it = items[0].as_ref().expect("present element");
                assert_eq!(it.selector, 1);
                assert_eq!(it.variant_name, "s");
                assert_eq!(it.value, PvField::Scalar(ScalarValue::String("a".into())));
                assert!(items[1].is_none());
            }
            other => panic!("expected UnionArray, got {other:?}"),
        }
    }

    /// The name a hand-built union carries does not say what it selected:
    /// its selector does, wherever the union stands and whatever it goes into.
    #[test]
    fn a_union_goes_by_its_selector_into_an_any_as_into_a_union() {
        let variants = vec![
            ("i".to_string(), FieldDesc::Scalar(ScalarType::Int)),
            ("s".to_string(), FieldDesc::Scalar(ScalarType::String)),
        ];
        let union_type = FieldDesc::Union {
            struct_id: "u_t".into(),
            variants: variants.clone(),
        };
        let choice = |selector: i32, name: &str, value: ScalarValue| PvField::Union {
            selector,
            variant_name: name.into(),
            value: Box::new(PvField::Scalar(value)),
        };
        let item = |u: &PvField| match u.clone() {
            PvField::Union {
                selector,
                variant_name,
                value,
            } => UnionItem {
                selector,
                variant_name,
                value: *value,
            },
            _ => unreachable!(),
        };
        let row = |u: &PvField| PvStructure {
            struct_id: "row_t".into(),
            fields: vec![("u".into(), u.clone())],
        };
        let row_fields = || vec![("u".to_string(), union_type.clone())].into();
        for (sent, stored) in [
            (
                choice(0, "s", ScalarValue::Double(5.0)),
                choice(0, "i", ScalarValue::Int(5)),
            ),
            (
                choice(1, "i", ScalarValue::Double(5.0)),
                choice(1, "s", ScalarValue::String("5".into())),
            ),
            (
                choice(1, "", ScalarValue::Double(5.0)),
                choice(1, "s", ScalarValue::String("5".into())),
            ),
        ] {
            for (decl, held, expected) in [
                (
                    FieldDesc::UnionArray {
                        struct_id: "u_t".into(),
                        variants: variants.clone(),
                    },
                    PvField::UnionArray(vec![Some(item(&sent))]),
                    PvField::UnionArray(vec![Some(item(&stored))]),
                ),
                (
                    FieldDesc::StructureArray {
                        struct_id: "row_t".into(),
                        fields: row_fields(),
                    },
                    PvField::StructureArray(vec![Some(row(&sent))]),
                    PvField::StructureArray(vec![Some(row(&stored))]),
                ),
            ] {
                let as_declared =
                    super::field_copy::copied_in(&decl, None, Some(&decl), &held).unwrap();
                assert_eq!(*as_declared, expected);
                let any = super::field_copy::copied_in(
                    &FieldDesc::VariantArray,
                    None,
                    Some(&decl),
                    &held,
                )
                .unwrap();
                let PvField::VariantArray(any) = &*any else {
                    panic!("not an any[]: {any:?}");
                };
                let (desc, value) = match expected {
                    PvField::UnionArray(_) => (union_type.clone(), stored.clone()),
                    _ => (
                        FieldDesc::Structure {
                            struct_id: "row_t".into(),
                            fields: row_fields(),
                        },
                        PvField::Structure(row(&stored)),
                    ),
                };
                assert_eq!(
                    any[..],
                    [Some(crate::pvdata::VariantValue {
                        desc: Some(desc),
                        value
                    })],
                    "from {held:?}"
                );
            }
        }
    }

    #[test]
    fn assign_copies_variant_payload() {
        let src = one_field_value(
            "any",
            FieldDesc::Variant,
            PvField::Variant(Box::new(crate::pvdata::VariantValue {
                desc: Some(FieldDesc::Scalar(ScalarType::Int)),
                value: PvField::Scalar(ScalarValue::Int(99)),
            })),
        );
        let mut dst = Value::create_from((*src.desc).clone());
        dst.assign(&src).unwrap();
        match dst.lookup("any").unwrap() {
            PvField::Variant(v) => {
                assert_eq!(v.value, PvField::Scalar(ScalarValue::Int(99)));
            }
            other => panic!("expected Variant, got {other:?}"),
        }
        assert!(dst.is_marked("any"));
    }

    #[test]
    fn assign_copies_structure_array_payload() {
        let elem_fields = vec![("a".into(), FieldDesc::Scalar(ScalarType::Int))];
        let mut elem = PvStructure::new("");
        elem.fields
            .push(("a".into(), PvField::Scalar(ScalarValue::Int(5))));
        let src = one_field_value(
            "rows",
            FieldDesc::StructureArray {
                struct_id: String::new(),
                fields: elem_fields.into(),
            },
            PvField::StructureArray(vec![Some(elem)]),
        );
        let mut dst = Value::create_from((*src.desc).clone());
        dst.assign(&src).unwrap();
        match dst.lookup("rows").unwrap() {
            PvField::StructureArray(rows) => {
                assert_eq!(rows.len(), 1);
                let row = rows[0].as_ref().expect("present element");
                assert_eq!(
                    row.get_field("a"),
                    Some(&PvField::Scalar(ScalarValue::Int(5)))
                );
            }
            other => panic!("expected StructureArray, got {other:?}"),
        }
        assert!(dst.is_marked("rows"));
    }

    #[test]
    fn assign_structure_array_cross_schema_copies_field_by_field() {
        // Source element schema differs from the destination's (`a` is a
        // Long here, an Int in the destination), so pvxs takes the
        // `convert` path: each present element is rebuilt in the
        // destination schema and copied field-by-field with coercion
        // (data.cpp:623-642). A verbatim clone would store `a` as a Long
        // under an Int descriptor; this asserts the per-element rebuild
        // instead, and that a null element survives.
        let mut elem = PvStructure::new("");
        elem.fields
            .push(("a".into(), PvField::Scalar(ScalarValue::Long(5))));
        elem.fields
            .push(("b".into(), PvField::Scalar(ScalarValue::Double(2.5))));
        let src = one_field_value(
            "rows",
            FieldDesc::StructureArray {
                struct_id: String::new(),
                fields: vec![
                    ("a".into(), FieldDesc::Scalar(ScalarType::Long)),
                    ("b".into(), FieldDesc::Scalar(ScalarType::Double)),
                ]
                .into(),
            },
            PvField::StructureArray(vec![Some(elem), None]),
        );
        let dst_desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![(
                "rows".into(),
                FieldDesc::StructureArray {
                    struct_id: String::new(),
                    fields: vec![
                        ("a".into(), FieldDesc::Scalar(ScalarType::Int)),
                        ("b".into(), FieldDesc::Scalar(ScalarType::Double)),
                    ]
                    .into(),
                },
            )]
            .into(),
        };
        let mut dst = Value::create_from(dst_desc);
        dst.assign(&src).unwrap();
        match dst.lookup("rows").unwrap() {
            PvField::StructureArray(rows) => {
                assert_eq!(rows.len(), 2);
                let row = rows[0].as_ref().expect("present element");
                // `a` is now an Int (destination schema), not the source's
                // Long — proof the element was rebuilt, not cloned verbatim.
                assert_eq!(
                    row.get_field("a"),
                    Some(&PvField::Scalar(ScalarValue::Int(5)))
                );
                assert_eq!(
                    row.get_field("b"),
                    Some(&PvField::Scalar(ScalarValue::Double(2.5)))
                );
                assert!(rows[1].is_none(), "null element must stay null");
            }
            other => panic!("expected StructureArray, got {other:?}"),
        }
        assert!(dst.is_marked("rows"));
    }

    #[test]
    fn assign_scalar_array_conversion_failure_errors() {
        // A non-numeric string element cannot convert to Int: pvxs faults;
        // we return NoConvert rather than Ok after dropping the array.
        let src = one_field_value(
            "value",
            FieldDesc::ScalarArray(ScalarType::String),
            PvField::ScalarArray(vec![ScalarValue::String("not a number".into())]),
        );
        let dst_desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![("value".into(), FieldDesc::ScalarArray(ScalarType::Int))].into(),
        };
        let mut dst = Value::create_from(dst_desc);
        let err = dst.assign(&src).unwrap_err();
        assert!(matches!(err, ValueError::NoConvert { .. }));
    }
}
