//! Composite (`PvStructure`) and field (`PvField`) value types.

use std::borrow::Cow;
use std::fmt;

use super::field::FieldDesc;
use super::own_type::{nearest_element_type, own_type, structure_type};
use super::scalar::ScalarValue;
use super::typed_array::TypedScalarArray;

/// Runtime PV field value (recursive). Mirrors the full pvData value space.
#[derive(Debug, Clone, PartialEq)]
pub enum PvField {
    Scalar(ScalarValue),
    /// Generic scalar array — backwards-compatible enum-tagged form.
    /// Cloning is O(n) (deep copy). For new code prefer
    /// [`Self::ScalarArrayTyped`] which carries an `Arc<[T]>` and
    /// clones in O(1). Encoders accept either variant; the typed
    /// path takes a single bulk `memcpy` when host endian matches
    /// wire endian.
    ScalarArray(Vec<ScalarValue>),
    /// Typed scalar array — refcount-shared, zero-copy-friendly.
    /// pvxs `shared_array<T>` analogue. Constructors:
    /// [`PvField::scalar_array_double`], `_float`, `_int`, etc.
    ScalarArrayTyped(TypedScalarArray),
    Structure(PvStructure),
    /// Structure array. each element is `Option` — `None` is a
    /// pvxs `0x00` null element (absent), `Some(s)` a `0x01`-present
    /// element. This is distinct from a *present* element whose body is
    /// empty; overloading an inner sentinel could not express that.
    StructureArray(Vec<Option<PvStructure>>),
    /// A union value — `selector >= 0` and `value` is the chosen variant's
    /// concrete `PvField`. `selector == -1` indicates a null union (no
    /// variant selected).
    Union {
        selector: i32,
        variant_name: String,
        value: Box<PvField>,
    },
    /// Union array. `None` is a `0x00` null element (absent); `Some(item)`
    /// is a present element selecting a real variant (`selector >= 0`).
    /// A `Some(item)` whose selector is `-1`/out-of-range selects no
    /// variant and is *not* a distinct wire state: pvxs's UnionA decoder
    /// collapses a present null selector to absent
    /// (`dataencode.cpp:635-637`), so the encoder canonicalizes such an
    /// element to the absent (`0x00`) form and a round trip yields `None`.
    UnionArray(Vec<Option<UnionItem>>),
    /// "Any" — variant carries its own [`FieldDesc`]. Empty descriptor +
    /// null value indicates "no value".
    Variant(Box<VariantValue>),
    /// Variant ("any") array. `None` is a `0x00` null element (absent);
    /// `Some(v)` is a present element carrying a descriptor + value.
    /// A `Some(v)` with no descriptor is *not* a distinct wire state: pvxs's
    /// AnyA decoder collapses a present null descriptor to absent
    /// (`dataencode.cpp:669-675`), so the encoder canonicalizes such an
    /// element to the absent (`0x00`) form and a round trip yields `None`.
    VariantArray(Vec<Option<VariantValue>>),
    /// Explicit empty value (used by null union / null variant).
    Null,
}

/// One element of a union array — same shape as the [`PvField::Union`] arm.
#[derive(Debug, Clone, PartialEq)]
pub struct UnionItem {
    pub selector: i32,
    pub variant_name: String,
    pub value: PvField,
}

/// Variant value: a [`FieldDesc`] paired with its concrete value. An empty
/// variant (no value present) carries the `null` field discriminator. A
/// value given without a type has its own, [`PvField::wire_descriptor`].
#[derive(Debug, Clone, PartialEq)]
pub struct VariantValue {
    pub desc: Option<FieldDesc>,
    pub value: PvField,
}

impl VariantValue {
    /// The type the value has here, or why it has none.
    pub(crate) fn value_type(&self) -> Result<Cow<'_, FieldDesc>, String> {
        match &self.desc {
            Some(d) => Ok(Cow::Borrowed(d)),
            None => own_type(&self.value).map(Cow::Owned),
        }
    }

    /// An `any` variant carrying a scalar value, tagged with the scalar's
    /// own descriptor. Mirrors pvxs assigning a scalar `Value` into an
    /// `Any` member — the common case for filling an advertised `any`
    /// slot (e.g. an NTAttribute `value`) without hand-building the
    /// descriptor/value pair.
    pub fn scalar(v: ScalarValue) -> Self {
        Self {
            desc: Some(FieldDesc::Scalar(v.scalar_type())),
            value: PvField::Scalar(v),
        }
    }

    /// An empty (`null`) variant — the `any` slot is present but carries
    /// no value, the field-discriminator `null` case on the wire.
    pub fn null() -> Self {
        Self {
            desc: None,
            value: PvField::Null,
        }
    }
}

impl fmt::Display for PvField {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Scalar(v) => write!(f, "{v}"),
            Self::ScalarArray(arr) => {
                write!(f, "[")?;
                for (i, v) in arr.iter().enumerate() {
                    if i > 0 {
                        write!(f, ", ")?;
                    }
                    write!(f, "{v}")?;
                }
                write!(f, "]")
            }
            Self::ScalarArrayTyped(arr) => write!(f, "{arr}"),
            Self::Structure(s) => write!(f, "{s}"),
            Self::StructureArray(arr) => {
                write!(f, "[")?;
                for (i, s) in arr.iter().enumerate() {
                    if i > 0 {
                        write!(f, ", ")?;
                    }
                    match s {
                        Some(s) => write!(f, "{s}")?,
                        None => write!(f, "(null)")?,
                    }
                }
                write!(f, "]")
            }
            Self::Union {
                selector,
                variant_name,
                value,
            } => {
                if *selector < 0 {
                    write!(f, "(null)")
                } else {
                    write!(f, "{variant_name}={value}")
                }
            }
            Self::UnionArray(items) => {
                write!(f, "[")?;
                for (i, it) in items.iter().enumerate() {
                    if i > 0 {
                        write!(f, ", ")?;
                    }
                    match it {
                        // `None` = absent element; a present item with
                        // `selector < 0` = present null-selector union.
                        None => write!(f, "(null)")?,
                        Some(it) if it.selector < 0 => write!(f, "(null)")?,
                        Some(it) => write!(f, "{}={}", it.variant_name, it.value)?,
                    }
                }
                write!(f, "]")
            }
            Self::Variant(v) => write!(f, "{}", v.value),
            Self::VariantArray(items) => {
                write!(f, "[")?;
                for (i, it) in items.iter().enumerate() {
                    if i > 0 {
                        write!(f, ", ")?;
                    }
                    match it {
                        Some(it) => write!(f, "{}", it.value)?,
                        None => write!(f, "(null)")?,
                    }
                }
                write!(f, "]")
            }
            Self::Null => write!(f, "null"),
        }
    }
}

impl PvField {
    /// Construct a typed `Double` scalar array. Wraps `data` in a
    /// [`PvArray<f64>`](super::PvArray) so subsequent clones are refcount bumps.
    pub fn scalar_array_double(data: impl Into<super::PvArray<f64>>) -> Self {
        Self::ScalarArrayTyped(super::TypedScalarArray::Double(data.into()))
    }
    pub fn scalar_array_float(data: impl Into<super::PvArray<f32>>) -> Self {
        Self::ScalarArrayTyped(super::TypedScalarArray::Float(data.into()))
    }
    pub fn scalar_array_int(data: impl Into<super::PvArray<i32>>) -> Self {
        Self::ScalarArrayTyped(super::TypedScalarArray::Int(data.into()))
    }
    pub fn scalar_array_long(data: impl Into<super::PvArray<i64>>) -> Self {
        Self::ScalarArrayTyped(super::TypedScalarArray::Long(data.into()))
    }
    pub fn scalar_array_short(data: impl Into<super::PvArray<i16>>) -> Self {
        Self::ScalarArrayTyped(super::TypedScalarArray::Short(data.into()))
    }
    pub fn scalar_array_byte(data: impl Into<super::PvArray<i8>>) -> Self {
        Self::ScalarArrayTyped(super::TypedScalarArray::Byte(data.into()))
    }
    pub fn scalar_array_ubyte(data: impl Into<super::PvArray<u8>>) -> Self {
        Self::ScalarArrayTyped(super::TypedScalarArray::UByte(data.into()))
    }

    /// Dereference a *selected* union / non-empty variant ("any") to the
    /// concrete value it carries, mirroring pvxs `Value::lookup("->")`.
    ///
    /// pvxs follows a union/`Any` to its active member before reading the
    /// payload — e.g. `pvaGetValue` does
    /// `if(value.type()==Any || value.type()==Union) value =
    /// value.lookup("->")` before the array/scalar conversion
    /// (`pvxs/ioc/pvalink_lset.cpp:278-279`). The standard EPICS
    /// `NTNDArray` carries its image data as a discriminated `Union`
    /// `value` member (`pvxs/src/nt.cpp:208-220`), so a consumer that
    /// stops at the union sees no usable value.
    ///
    /// * [`PvField::Union`] with a selected variant (`selector >= 0`)
    ///   resolves to the chosen variant's value.
    /// * [`PvField::Variant`] holding a value resolves to it.
    /// * A null union (`selector == -1`) or empty variant
    ///   has no selected payload and resolves to itself — the caller then
    ///   sees a union/variant and treats it as "no concrete value".
    /// * Every other field resolves to itself.
    ///
    /// Idempotent on non-union/variant fields, and recursive: a union
    /// whose selected variant is itself a union/variant is followed
    /// through to the leaf concrete value.
    pub fn deref_selected(&self) -> &PvField {
        match self {
            PvField::Union {
                selector, value, ..
            } if *selector >= 0 => value.deref_selected(),
            PvField::Variant(v) if !matches!(v.value, PvField::Null) => v.value.deref_selected(),
            other => other,
        }
    }

    /// Recover a [`FieldDesc`] from a concrete value. Used by paths
    /// that cache values without a separate descriptor (e.g. QSRV
    /// PVA-plugin PV registry, gateway snapshot replay).
    ///
    /// **Lossy paths.** Several variants cannot be fully reconstructed
    /// from the value alone and produce a best-effort or degraded
    /// descriptor. Callers that need wire-faithful introspection
    /// (e.g. archiver-engine forwarding the original channel
    /// descriptor through a gateway) must thread the original
    /// [`FieldDesc`] alongside the value rather than rely on this
    /// recovery:
    ///
    /// - An untyped `ScalarArray` falls back to its first element's type
    ///   where no type holds every element, and to `Double` with none.
    /// - `StructureArray` falls back to its first element's type where the
    ///   elements are of different types, and yields `struct_id=""` and no
    ///   fields with none.
    /// - `Union` reports only the currently-selected variant — sibling
    ///   variants in the original descriptor are not recoverable.
    /// - `UnionArray` returns an **empty** variants list. The per-item
    ///   `selector` is an index into the original variants vector, so
    ///   a best-effort reconstruction from the items would either
    ///   misalign indices (when not every slot is exercised) or omit
    ///   types entirely; both are wrong on the wire. Top-level
    ///   `UnionArray` PVs routed through this recovery are therefore
    ///   not round-trippable here. Producers that need wire-faithful
    ///   introspection should hand the canonical descriptor through
    ///   the PV's `open` (`SharedPV::open`) so the server emits it
    ///   directly instead of calling this recovery.
    /// - Bare `Null` degrades to `FieldDesc::Variant`.
    pub fn descriptor(&self) -> FieldDesc {
        match self {
            Self::Scalar(v) => FieldDesc::Scalar(v.scalar_type()),
            Self::ScalarArray(arr) => FieldDesc::ScalarArray(
                nearest_element_type(arr).unwrap_or(super::ScalarType::Double),
            ),
            Self::ScalarArrayTyped(arr) => FieldDesc::ScalarArray(arr.scalar_type()),
            Self::Structure(s) => FieldDesc::Structure {
                struct_id: s.struct_id.clone(),
                fields: s
                    .fields
                    .iter()
                    .map(|(n, f)| (n.clone(), f.descriptor()))
                    .collect(),
            },
            Self::StructureArray(arr) => {
                if let Ok(desc) = own_type(self) {
                    return desc;
                }
                let (struct_id, fields) = arr
                    .iter()
                    .flatten()
                    .next()
                    .map(|s| {
                        (
                            s.struct_id.clone(),
                            s.fields
                                .iter()
                                .map(|(n, f)| (n.clone(), f.descriptor()))
                                .collect(),
                        )
                    })
                    .unwrap_or_default();
                FieldDesc::StructureArray { struct_id, fields }
            }
            Self::Union {
                variant_name,
                value,
                ..
            } => FieldDesc::Union {
                struct_id: String::new(),
                variants: vec![(variant_name.clone(), value.descriptor())],
            },
            // Lossy: see `descriptor()` doc. Reconstructing variants
            // from items would misalign per-item `selector` indices.
            Self::UnionArray(_) => FieldDesc::UnionArray {
                struct_id: String::new(),
                variants: Vec::new(),
            },
            Self::Variant(_) => FieldDesc::Variant,
            Self::VariantArray(_) => FieldDesc::VariantArray,
            Self::Null => FieldDesc::Variant,
        }
    }

    /// Like [`Self::descriptor`] but **wire-faithful or nothing**:
    /// returns `Some(desc)` only when the descriptor can be fully
    /// recovered from the value, and `None` for the lossy shapes
    /// [`Self::descriptor`] documents. Used by the `any`
    /// encoder so a bare value never advertises a degraded/wrong
    /// schema on the wire — see `encode.rs` `FieldDesc::Variant`.
    ///
    /// Mixed numbers in one place of an array are of the type that holds
    /// each of them exactly: `double` where one of them is a real number,
    /// else `long` or `ulong`. One place that holds an `any` in some element
    /// is an `any` in all.
    ///
    /// `None` cases (cannot be reconstructed from the value alone):
    /// - an untyped `ScalarArray` that is empty, or whose elements no one
    ///   type holds,
    /// - a `StructureArray` that is empty, or whose elements are of
    ///   different types,
    /// - `Union` (sibling variants unknown),
    /// - `UnionArray` (variant list / selector indices unknown),
    /// - bare `Null`,
    /// - any `Structure`/`StructureArray` that *contains* a `None`
    ///   field (the loss propagates).
    ///
    /// Faithful cases: scalars, the other scalar and structure arrays,
    /// fully-recoverable structures, and `Variant` and `VariantArray`
    /// (whose `FieldDesc` is complete on its own).
    pub fn wire_descriptor(&self) -> Option<FieldDesc> {
        own_type(self).ok()
    }

    /// `==`, but that a NaN is the same as another and an array is by its
    /// elements, whichever form holds them.
    #[cfg(any(feature = "client", test))]
    pub(crate) fn same_value(&self, other: &Self) -> bool {
        use TypedScalarArray::{Double, Float};
        match (self, other) {
            (Self::Scalar(a), Self::Scalar(b)) => same_scalar(a, b),
            (Self::ScalarArrayTyped(Double(a)), Self::ScalarArrayTyped(Double(b))) => {
                same_floats(a, b, f64::is_nan)
            }
            (Self::ScalarArrayTyped(Float(a)), Self::ScalarArrayTyped(Float(b))) => {
                same_floats(a, b, f32::is_nan)
            }
            (Self::ScalarArray(a), Self::ScalarArray(b)) => {
                a.len() == b.len() && a.iter().zip(b).all(|(a, b)| same_scalar(a, b))
            }
            (Self::ScalarArray(a), Self::ScalarArrayTyped(b))
            | (Self::ScalarArrayTyped(b), Self::ScalarArray(a)) => {
                let same = |(i, a)| b.get(i).is_some_and(|b| same_scalar(a, &b));
                a.len() == b.len() && a.iter().enumerate().all(same)
            }
            (Self::Structure(a), Self::Structure(b)) => {
                a.fields.len() == b.fields.len()
                    && (a.fields.iter().zip(&b.fields))
                        .all(|((n, a), (m, b))| n == m && a.same_value(b))
            }
            (
                Self::Union {
                    selector, value, ..
                },
                Self::Union {
                    selector: other,
                    value: held,
                    ..
                },
            ) => selector == other && value.same_value(held),
            (Self::Variant(a), Self::Variant(b)) => a.value.same_value(&b.value),
            _ => self == other,
        }
    }
}

#[cfg(any(feature = "client", test))]
pub(super) fn same_scalar(a: &ScalarValue, b: &ScalarValue) -> bool {
    use ScalarValue::{Double, Float};
    match (a, b) {
        (Double(a), Double(b)) => same_floats(&[*a], &[*b], f64::is_nan),
        (Float(a), Float(b)) => same_floats(&[*a], &[*b], f32::is_nan),
        _ => a == b,
    }
}

/// In blocks without a branch, which the compiler makes vectors of.
#[cfg(any(feature = "client", test))]
fn same_floats<T: Copy + PartialEq>(a: &[T], b: &[T], nan: impl Fn(T) -> bool) -> bool {
    a.len() == b.len()
        && a.chunks(256).zip(b.chunks(256)).all(|(a, b)| {
            (a.iter().zip(b)).fold(true, |same, (&a, &b)| same & ((a == b) | (nan(a) & nan(b))))
        })
}

/// A PVA structure with ordered named fields.
#[derive(Debug, Clone, PartialEq)]
pub struct PvStructure {
    pub struct_id: String,
    pub fields: Vec<(String, PvField)>,
}

impl PvStructure {
    pub fn new(struct_id: &str) -> Self {
        Self {
            struct_id: struct_id.to_string(),
            fields: Vec::new(),
        }
    }

    /// [`PvField::wire_descriptor`] of the structure.
    pub(crate) fn wire_descriptor(&self) -> Option<FieldDesc> {
        structure_type(self).ok()
    }

    pub fn get_field(&self, name: &str) -> Option<&PvField> {
        self.fields.iter().find(|(n, _)| n == name).map(|(_, v)| v)
    }

    pub fn get_field_mut(&mut self, name: &str) -> Option<&mut PvField> {
        self.fields
            .iter_mut()
            .find(|(n, _)| n == name)
            .map(|(_, v)| v)
    }

    pub fn get_value(&self) -> Option<&ScalarValue> {
        match self.get_field("value")? {
            PvField::Scalar(v) => Some(v),
            _ => None,
        }
    }

    pub fn get_alarm(&self) -> Option<&PvStructure> {
        match self.get_field("alarm")? {
            PvField::Structure(s) => Some(s),
            _ => None,
        }
    }

    pub fn get_timestamp(&self) -> Option<&PvStructure> {
        match self.get_field("timeStamp")? {
            PvField::Structure(s) => Some(s),
            _ => None,
        }
    }

    /// Add (or overwrite) a field.
    pub fn set(&mut self, name: &str, value: PvField) {
        for entry in &mut self.fields {
            if entry.0 == name {
                entry.1 = value;
                return;
            }
        }
        self.fields.push((name.to_string(), value));
    }
}

impl fmt::Display for PvStructure {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // For display, just show the value field if it exists (NTScalar-like).
        if let Some(val) = self.get_value() {
            write!(f, "{val}")
        } else {
            write!(f, "structure {} {{", self.struct_id)?;
            for (name, field) in &self.fields {
                write!(f, " {name}={field}")?;
            }
            write!(f, " }}")
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `wire_descriptor` is `Some` only for shapes whose
    /// descriptor is fully recoverable from the value, `None` for the
    /// lossy ones (so the `any` encoder won't emit a wrong schema).
    #[test]
    fn wire_descriptor_faithful_vs_lossy() {
        // Faithful.
        assert!(
            PvField::Scalar(ScalarValue::Int(1))
                .wire_descriptor()
                .is_some()
        );
        assert!(
            PvField::scalar_array_int(Vec::<i32>::new())
                .wire_descriptor()
                .is_some()
        ); // typed empty: type known
        assert!(
            PvField::ScalarArray(vec![ScalarValue::Int(1)])
                .wire_descriptor()
                .is_some()
        );
        assert!(
            PvField::VariantArray(Vec::new())
                .wire_descriptor()
                .is_some()
        );
        let s = {
            let mut s = PvStructure::new("x");
            s.fields
                .push(("v".into(), PvField::Scalar(ScalarValue::Double(1.0))));
            PvField::Structure(s)
        };
        assert!(s.wire_descriptor().is_some());

        // Lossy → None.
        assert!(
            PvField::ScalarArray(Vec::new()).wire_descriptor().is_none(),
            "empty untyped array has no element type"
        );
        assert!(
            PvField::StructureArray(Vec::new())
                .wire_descriptor()
                .is_none(),
            "empty structure array has no element schema"
        );
        assert!(
            PvField::Union {
                selector: 0,
                variant_name: "i".into(),
                value: Box::new(PvField::Scalar(ScalarValue::Int(1))),
            }
            .wire_descriptor()
            .is_none(),
            "union loses sibling variants"
        );
        assert!(
            PvField::UnionArray(Vec::new()).wire_descriptor().is_none(),
            "union array loses variant list / selector indices"
        );
        assert!(PvField::Null.wire_descriptor().is_none());

        // Loss propagates: a structure containing a lossy field is lossy.
        let nested = {
            let mut s = PvStructure::new("x");
            s.fields
                .push(("u".into(), PvField::ScalarArray(Vec::new())));
            PvField::Structure(s)
        };
        assert!(
            nested.wire_descriptor().is_none(),
            "lossy field makes the whole structure lossy"
        );
    }

    #[test]
    fn mixed_elements_take_the_type_that_holds_each_exactly() {
        use crate::pvdata::{ScalarType, VariantValue};
        use ScalarValue::*;
        let array = |items: &[ScalarValue]| PvField::ScalarArray(items.to_vec());
        let row = |id: &str, fields: Vec<(&str, PvField)>| {
            let mut s = PvStructure::new(id);
            s.fields = fields.into_iter().map(|(n, v)| (n.into(), v)).collect();
            Some(s)
        };
        let scalar = |v: ScalarValue| PvField::Scalar(v);

        let past_f64 = (1i64 << 53) + 1;
        for (items, want) in [
            (vec![Int(1), Double(2.5)], Some(ScalarType::Double)),
            (vec![Float(0.5), UShort(7)], Some(ScalarType::Double)),
            (vec![Float(0.5), Double(0.1)], Some(ScalarType::Double)),
            (
                vec![Double(0.5), Long(past_f64 - 1)],
                Some(ScalarType::Double),
            ),
            (vec![Double(0.5), Long(past_f64)], None),
            (vec![ULong(u64::MAX), Double(0.5)], None),
            (vec![Byte(-1), UInt(u32::MAX)], Some(ScalarType::Long)),
            (vec![Long(1), ULong(1)], Some(ScalarType::Long)),
            (vec![Long(1), ULong(u64::MAX)], Some(ScalarType::ULong)),
            (vec![Long(-1), ULong(u64::MAX)], None),
            (vec![Int(1), String("2".into())], None),
            (vec![Boolean(true), Int(1)], None),
        ] {
            let desc = array(&items).wire_descriptor();
            assert_eq!(desc, want.map(FieldDesc::ScalarArray), "{items:?}");
        }

        let desc = |rows: Vec<Option<PvStructure>>| PvField::StructureArray(rows).wire_descriptor();
        let of = |fields: Vec<(&str, FieldDesc)>| {
            let fields = fields.into_iter().map(|(n, d)| (n.to_string(), d));
            Some(FieldDesc::StructureArray {
                struct_id: "s".into(),
                fields: fields.collect(),
            })
        };
        let double = || FieldDesc::Scalar(ScalarType::Double);
        let doubles = || FieldDesc::ScalarArray(ScalarType::Double);
        // Each member by what all the rows hold there, in any order.
        assert_eq!(
            desc(vec![
                None,
                row("s", vec![("x", scalar(Int(1))), ("a", array(&[]))]),
                row(
                    "s",
                    vec![("a", array(&[Double(2.0)])), ("x", scalar(Double(1.5)))]
                ),
            ]),
            of(vec![("x", double()), ("a", doubles())])
        );
        let any = PvField::Variant(Box::new(VariantValue::scalar(Int(2))));
        let x = || row("s", vec![("x", scalar(Int(1)))]);
        for rows in [
            vec![x(), row("s", vec![("x", any.clone())])],
            vec![row("s", vec![("x", any)]), x()],
        ] {
            assert_eq!(desc(rows), of(vec![("x", FieldDesc::Variant)]));
        }
        for other in [
            row("t", vec![("x", scalar(Int(1)))]),
            row("s", vec![("y", scalar(Int(1)))]),
            row("s", vec![]),
            row("s", vec![("x", array(&[Int(1)]))]),
            row("s", vec![("x", scalar(String("1".into())))]),
        ] {
            assert_eq!(desc(vec![x(), other.clone()]), None, "{other:?}");
        }

        let why = |value| VariantValue { desc: None, value }.value_type().unwrap_err();
        assert_eq!(
            why(PvField::StructureArray(vec![
                x(),
                row("s", vec![("x", scalar(String("1".into())))]),
            ])),
            "x: no type holds each of an array's elements exactly, which are int and string"
        );
    }

    /// What an `any` holds goes out under the descriptor the value gives.
    #[test]
    fn a_value_holding_an_any_encodes_under_its_own_descriptor() {
        use crate::proto::ByteOrder;
        use crate::pvdata::VariantValue;
        use crate::pvdata::encode::{decode_pv_field, encode_pv_field};
        for held in [
            VariantValue::scalar(ScalarValue::Double(3.5)),
            VariantValue::null(),
        ] {
            let any = PvField::Variant(Box::new(held));
            let mut s = PvStructure::new("req_t");
            s.set("arg", any.clone());
            for value in [any, PvField::Structure(s)] {
                let desc = value.descriptor();
                let mut buf = Vec::new();
                encode_pv_field(&value, &desc, ByteOrder::Little, &mut buf).unwrap();
                let mut cur = std::io::Cursor::new(buf.as_slice());
                assert_eq!(
                    decode_pv_field(&desc, &mut cur, ByteOrder::Little).unwrap(),
                    value
                );
            }
        }
    }

    #[test]
    fn a_nan_is_the_same_value_and_an_array_is_by_its_elements() {
        let double = |v| PvField::Scalar(ScalarValue::Double(v));
        let doubles = |v: Vec<f64>| PvField::ScalarArrayTyped(TypedScalarArray::Double(v.into()));
        let floats = |v: Vec<f32>| PvField::ScalarArrayTyped(TypedScalarArray::Float(v.into()));
        let items =
            |v: &[f64]| PvField::ScalarArray(v.iter().map(|v| ScalarValue::Double(*v)).collect());
        let long = |last| {
            let mut long = vec![f64::NAN; 700];
            long[699] = last;
            doubles(long)
        };
        let holds = |value: PvField| {
            let any = PvField::Variant(Box::new(VariantValue {
                desc: value.wire_descriptor(),
                value,
            }));
            let mut s = PvStructure::new("");
            s.set("any", any);
            PvField::Structure(s)
        };
        let union = |selector| PvField::Union {
            selector,
            variant_name: "v".into(),
            value: Box::new(double(f64::NAN)),
        };
        let same = [
            (double(f64::NAN), double(f64::NAN)),
            (double(0.0), double(-0.0)),
            (long(1.0), long(1.0)),
            (floats(vec![f32::NAN]), floats(vec![f32::NAN])),
            (doubles(Vec::new()), items(&[])),
            (items(&[f64::NAN, 2.0]), doubles(vec![f64::NAN, 2.0])),
            (holds(long(f64::NAN)), holds(long(f64::NAN))),
            (union(1), union(1)),
        ];
        for (a, b) in &same {
            assert!(a.same_value(b) && b.same_value(a), "{a:?} and {b:?}");
        }
        let others = [
            (double(f64::NAN), double(1.0)),
            (double(1.0), PvField::Scalar(ScalarValue::Float(1.0))),
            (long(1.0), long(2.0)),
            (long(1.0), long(f64::NAN)),
            (doubles(vec![1.0]), doubles(vec![1.0, 2.0])),
            (doubles(vec![1.0, 2.0]), items(&[1.0])),
            (doubles(vec![1.0]), floats(vec![1.0])),
            (holds(double(1.0)), holds(double(2.0))),
            (union(1), union(2)),
        ];
        for (a, b) in &others {
            assert!(!a.same_value(b) && !b.same_value(a), "{a:?} and {b:?}");
        }
    }

    #[test]
    fn empty_structure() {
        let s = PvStructure::new("epics:nt/NTScalar:1.0");
        assert_eq!(s.struct_id, "epics:nt/NTScalar:1.0");
        assert!(s.fields.is_empty());
        assert!(s.get_value().is_none());
    }

    #[test]
    fn lookup_value_alarm_timestamp() {
        let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
        s.set("value", PvField::Scalar(ScalarValue::Double(7.5)));
        s.set("alarm", PvField::Structure(PvStructure::new("alarm_t")));
        s.set("timeStamp", PvField::Structure(PvStructure::new("time_t")));
        assert_eq!(s.get_value(), Some(&ScalarValue::Double(7.5)));
        assert_eq!(s.get_alarm().unwrap().struct_id, "alarm_t");
        assert_eq!(s.get_timestamp().unwrap().struct_id, "time_t");
    }

    #[test]
    fn set_overwrites() {
        let mut s = PvStructure::new("test");
        s.set("v", PvField::Scalar(ScalarValue::Int(1)));
        s.set("v", PvField::Scalar(ScalarValue::Int(2)));
        assert_eq!(s.fields.len(), 1);
        if let Some(PvField::Scalar(ScalarValue::Int(n))) = s.get_field("v") {
            assert_eq!(*n, 2);
        } else {
            panic!("expected scalar int");
        }
    }
}
