//! `epics:nt/NTNDArray:1.0` — areaDetector image PV.
//!
//! areaDetector serves two shapes of this type, one per C++ builder; see
//! [`NtNdArrayLayout`]. Produces both a [`FieldDesc`] introspection and a
//! [`PvField`] value composed entirely of native types.
//!
//! pvxs structure ([`NtNdArrayLayout::Pvxs`]):
//!
//! ```text
//! epics:nt/NTNDArray:1.0
//!   union value           // signed-first then unsigned, then float/double
//!     boolean[] booleanValue
//!     byte[]    byteValue
//!     short[]   shortValue
//!     int[]     intValue
//!     long[]    longValue
//!     ubyte[]   ubyteValue
//!     ushort[]  ushortValue
//!     uint[]    uintValue
//!     ulong[]   ulongValue
//!     float[]   floatValue
//!     double[]  doubleValue
//!   codec_t codec
//!     string name
//!     any    parameters
//!   long compressedSize
//!   long uncompressedSize
//!   int uniqueId
//!   time_t dataTimeStamp
//!   alarm_t alarm
//!   time_t timeStamp
//!   dimension_t[] dimension
//!     int     size, offset, fullSize, binning
//!     boolean reverse
//!   epics:nt/NTAttribute:1.0[] attribute
//!     string   name
//!     any      value
//!     string[] tags
//!     string   descriptor
//!     alarm_t  alarm
//!     time_t   timeStamp
//!     int      sourceType
//!     string   source
//! ```
//!
//! normativeTypesCPP structure ([`NtNdArrayLayout::NormativeTypes`]):
//!
//! ```text
//! epics:nt/NTNDArray:1.0
//!   union value           // same 11 arms as above
//!   codec_t codec
//!   long compressedSize
//!   long uncompressedSize
//!   dimension_t[] dimension
//!   int uniqueId
//!   time_t dataTimeStamp
//!   epics:nt/NTAttribute:1.0[] attribute
//!     string name
//!     any    value
//!     string descriptor
//!     int    sourceType
//!     string source
//!   string descriptor
//!   alarm_t alarm
//!   time_t timeStamp
//!   display_t display
//!     double limitLow, limitHigh
//!     string description, format, units
//! ```

use crate::pvdata::{
    FieldDesc, PvArray, PvField, PvStructure, ScalarType, ScalarValue, TypedScalarArray,
    VariantValue,
};

/// Per-array data buffer. Caller chooses one variant; the builder produces
/// the corresponding union selector.
#[derive(Debug, Clone)]
pub enum NdArrayBuffer {
    Boolean(PvArray<bool>),
    Byte(PvArray<i8>),
    UByte(PvArray<u8>),
    Short(PvArray<i16>),
    UShort(PvArray<u16>),
    Int(PvArray<i32>),
    UInt(PvArray<u32>),
    Long(PvArray<i64>),
    ULong(PvArray<u64>),
    Float(PvArray<f32>),
    Double(PvArray<f64>),
}

impl NdArrayBuffer {
    /// Index into the value union (matches the descriptor produced by
    /// [`value_union_desc`]). pvxs `nt.cpp::NTNDArray::build` orders
    /// variants as all signed types first (bool, byte, short, int,
    /// long) then all unsigned (ubyte, ushort, uint, ulong) then
    /// float, double — not ScalarType-enum order.
    pub fn selector(&self) -> i32 {
        match self {
            Self::Boolean(_) => 0,
            Self::Byte(_) => 1,
            Self::Short(_) => 2,
            Self::Int(_) => 3,
            Self::Long(_) => 4,
            Self::UByte(_) => 5,
            Self::UShort(_) => 6,
            Self::UInt(_) => 7,
            Self::ULong(_) => 8,
            Self::Float(_) => 9,
            Self::Double(_) => 10,
        }
    }

    pub fn variant_name(&self) -> &'static str {
        match self {
            Self::Boolean(_) => "booleanValue",
            Self::Byte(_) => "byteValue",
            Self::UByte(_) => "ubyteValue",
            Self::Short(_) => "shortValue",
            Self::UShort(_) => "ushortValue",
            Self::Int(_) => "intValue",
            Self::UInt(_) => "uintValue",
            Self::Long(_) => "longValue",
            Self::ULong(_) => "ulongValue",
            Self::Float(_) => "floatValue",
            Self::Double(_) => "doubleValue",
        }
    }

    pub fn len(&self) -> usize {
        match self {
            Self::Boolean(v) => v.len(),
            Self::Byte(v) => v.len(),
            Self::UByte(v) => v.len(),
            Self::Short(v) => v.len(),
            Self::UShort(v) => v.len(),
            Self::Int(v) => v.len(),
            Self::UInt(v) => v.len(),
            Self::Long(v) => v.len(),
            Self::ULong(v) => v.len(),
            Self::Float(v) => v.len(),
            Self::Double(v) => v.len(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    pub fn element_size_bytes(&self) -> usize {
        match self {
            Self::Boolean(_) | Self::Byte(_) | Self::UByte(_) => 1,
            Self::Short(_) | Self::UShort(_) => 2,
            Self::Int(_) | Self::UInt(_) | Self::Float(_) => 4,
            Self::Long(_) | Self::ULong(_) | Self::Double(_) => 8,
        }
    }

    /// Convert into a `PvField::ScalarArrayTyped`.
    ///
    /// Was `PvField::ScalarArray(Vec<ScalarValue>)`, which boxed every element
    /// into a 24-byte enum: a 640x480 RGB8 frame became a 22 MB vector from
    /// 0.9 MB of pixels, and the encoder then walked it element by element (the
    /// slow arm in `encode.rs` says as much -- "allocator- and CPU-bound").
    /// Measured on a RealSense D405 IOC at 15 fps, that one conversion cost
    /// ~106% CPU for colour and ~30% for depth, and the two tracked element
    /// COUNT rather than byte count, which is the signature of per-element
    /// boxing.
    ///
    /// `ScalarArrayTyped` carries an `Arc<[T]>` the encoder can bulk-memcpy
    /// when host endian matches wire endian. Building it costs one allocation
    /// and one copy, independent of element count.
    pub fn into_scalar_array(self) -> PvField {
        PvField::ScalarArrayTyped(self.into_typed_scalar_array())
    }

    /// Borrowing counterpart of [`Self::into_scalar_array`]: a refcount bump,
    /// the elements are shared.
    pub fn to_scalar_array(&self) -> PvField {
        PvField::ScalarArrayTyped(self.to_typed_scalar_array())
    }

    /// Move the buffer into a [`TypedScalarArray`].
    pub fn into_typed_scalar_array(self) -> TypedScalarArray {
        match self {
            Self::Boolean(v) => TypedScalarArray::Boolean(v),
            Self::Byte(v) => TypedScalarArray::Byte(v),
            Self::UByte(v) => TypedScalarArray::UByte(v),
            Self::Short(v) => TypedScalarArray::Short(v),
            Self::UShort(v) => TypedScalarArray::UShort(v),
            Self::Int(v) => TypedScalarArray::Int(v),
            Self::UInt(v) => TypedScalarArray::UInt(v),
            Self::Long(v) => TypedScalarArray::Long(v),
            Self::ULong(v) => TypedScalarArray::ULong(v),
            Self::Float(v) => TypedScalarArray::Float(v),
            Self::Double(v) => TypedScalarArray::Double(v),
        }
    }

    /// Share the buffer with a [`TypedScalarArray`] without consuming it.
    pub fn to_typed_scalar_array(&self) -> TypedScalarArray {
        match self {
            Self::Boolean(v) => TypedScalarArray::Boolean(v.clone()),
            Self::Byte(v) => TypedScalarArray::Byte(v.clone()),
            Self::UByte(v) => TypedScalarArray::UByte(v.clone()),
            Self::Short(v) => TypedScalarArray::Short(v.clone()),
            Self::UShort(v) => TypedScalarArray::UShort(v.clone()),
            Self::Int(v) => TypedScalarArray::Int(v.clone()),
            Self::UInt(v) => TypedScalarArray::UInt(v.clone()),
            Self::Long(v) => TypedScalarArray::Long(v.clone()),
            Self::ULong(v) => TypedScalarArray::ULong(v.clone()),
            Self::Float(v) => TypedScalarArray::Float(v.clone()),
            Self::Double(v) => TypedScalarArray::Double(v.clone()),
        }
    }

    pub fn variant_field_desc(&self) -> FieldDesc {
        FieldDesc::ScalarArray(match self {
            Self::Boolean(_) => ScalarType::Boolean,
            Self::Byte(_) => ScalarType::Byte,
            Self::UByte(_) => ScalarType::UByte,
            Self::Short(_) => ScalarType::Short,
            Self::UShort(_) => ScalarType::UShort,
            Self::Int(_) => ScalarType::Int,
            Self::UInt(_) => ScalarType::UInt,
            Self::Long(_) => ScalarType::Long,
            Self::ULong(_) => ScalarType::ULong,
            Self::Float(_) => ScalarType::Float,
            Self::Double(_) => ScalarType::Double,
        })
    }
}

#[derive(Debug, Clone, Default)]
pub struct NdDimension {
    pub size: i32,
    pub offset: i32,
    pub full_size: i32,
    pub binning: i32,
    pub reverse: bool,
}

#[derive(Debug, Clone)]
pub struct NdAttribute {
    pub name: String,
    /// pvxs advertises this member as `Any("value")` (`nt.cpp:240`):
    /// the attribute value is a variant that may carry a scalar, scalar
    /// array, structure, union, or be null. It is stored as a
    /// [`VariantValue`] — the same `any` modeling [`NdCodec::parameters`]
    /// uses — so the public builder can express the full advertised
    /// schema rather than scalars only. Use [`NdAttribute::scalar`] for
    /// the common scalar case.
    pub value: VariantValue,
    /// `tags`, `alarm` and `time_stamp` exist only in the
    /// [`NtNdArrayLayout::Pvxs`] attribute (`nt.cpp:238-247`).
    pub tags: Vec<String>,
    pub descriptor: String,
    pub alarm: NdAlarm,
    pub time_stamp: NdTimeStamp,
    pub source_type: i32,
    pub source: String,
}

impl Default for NdAttribute {
    fn default() -> Self {
        Self {
            name: String::new(),
            // An unset `any` value is the null variant (present member,
            // no value) — not a zero scalar, which would silently narrow
            // the advertised `any` slot to a typed scalar.
            value: VariantValue::null(),
            tags: Vec::new(),
            descriptor: String::new(),
            alarm: NdAlarm::default(),
            time_stamp: NdTimeStamp::default(),
            source_type: 0,
            source: String::new(),
        }
    }
}

impl NdAttribute {
    /// Convenience constructor for the common scalar-valued attribute.
    /// The `any` value carries the scalar's own descriptor, matching what
    /// pvxs emits for a scalar `NTAttribute.value`. For array/structure/
    /// union/null attribute values, set [`NdAttribute::value`] to the
    /// desired [`VariantValue`] directly.
    pub fn scalar(name: impl Into<String>, value: ScalarValue) -> Self {
        Self {
            name: name.into(),
            value: VariantValue::scalar(value),
            ..Default::default()
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct NdAlarm {
    pub severity: i32,
    pub status: i32,
    pub message: String,
}

#[derive(Debug, Clone, Default)]
pub struct NdTimeStamp {
    pub seconds_past_epoch: i64,
    pub nanoseconds: i32,
    pub user_tag: i32,
}

#[derive(Debug, Clone, Default)]
pub struct NdCodec {
    pub name: String,
    /// Codec parameters as a variant value. `None` = empty/no parameters.
    pub parameters: Option<VariantValue>,
}

/// pvData `standardField->display()` (`StandardField.cpp:63-69`).
#[derive(Debug, Clone, Default)]
pub struct NdDisplay {
    pub limit_low: f64,
    pub limit_high: f64,
    pub description: String,
    pub format: String,
    pub units: String,
}

/// Every member either layout serves; [`NtNdArrayLayout`] picks which and in
/// what order.
#[derive(Debug, Clone)]
pub struct NtNdArray {
    pub value: NdArrayBuffer,
    pub codec: NdCodec,
    pub compressed_size: i64,
    pub uncompressed_size: i64,
    pub dimension: Vec<NdDimension>,
    pub unique_id: i32,
    pub data_time_stamp: NdTimeStamp,
    pub attribute: Vec<NdAttribute>,
    /// `descriptor` and `display` exist only in
    /// [`NtNdArrayLayout::NormativeTypes`].
    pub descriptor: String,
    pub alarm: NdAlarm,
    pub time_stamp: NdTimeStamp,
    pub display: NdDisplay,
}

/// The C++ builder whose NTNDArray shape is served.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NtNdArrayLayout {
    /// pvxs `nt::NTNDArray{}.build()` (`nt.cpp:196-251`), which NDPluginPvxs
    /// serves.
    Pvxs,
    /// normativeTypesCPP `NTNDArray::createBuilder()` with `addDescriptor()`,
    /// `addTimeStamp()`, `addAlarm()` and `addDisplay()`
    /// (`ntndarray.cpp:31-130`; attribute `ntndarrayAttribute.cpp`), which
    /// NDPluginPva serves (`NDPluginPva.cpp:49-50`).
    NormativeTypes,
}

#[derive(Debug, Clone, Copy)]
enum Member {
    Value,
    Codec,
    CompressedSize,
    UncompressedSize,
    Dimension,
    UniqueId,
    DataTimeStamp,
    Attribute,
    Descriptor,
    Alarm,
    TimeStamp,
    Display,
}

#[derive(Debug, Clone, Copy)]
enum AttrMember {
    Name,
    Value,
    Tags,
    Descriptor,
    Alarm,
    TimeStamp,
    SourceType,
    Source,
}

impl NtNdArrayLayout {
    fn members(self) -> &'static [Member] {
        use Member::*;
        match self {
            Self::Pvxs => &[
                Value,
                Codec,
                CompressedSize,
                UncompressedSize,
                UniqueId,
                DataTimeStamp,
                Alarm,
                TimeStamp,
                Dimension,
                Attribute,
            ],
            Self::NormativeTypes => &[
                Value,
                Codec,
                CompressedSize,
                UncompressedSize,
                Dimension,
                UniqueId,
                DataTimeStamp,
                Attribute,
                Descriptor,
                Alarm,
                TimeStamp,
                Display,
            ],
        }
    }

    fn attribute_members(self) -> &'static [AttrMember] {
        use AttrMember::*;
        match self {
            Self::Pvxs => &[
                Name, Value, Tags, Descriptor, Alarm, TimeStamp, SourceType, Source,
            ],
            Self::NormativeTypes => &[Name, Value, Descriptor, SourceType, Source],
        }
    }

    pub fn desc(self) -> FieldDesc {
        FieldDesc::Structure {
            struct_id: "epics:nt/NTNDArray:1.0".into(),
            fields: self
                .members()
                .iter()
                .map(|m| (m.name().into(), m.desc(self)))
                .collect::<Vec<_>>()
                .into(),
        }
    }

    /// `nt` shaped according to [`Self::desc`].
    pub fn value(self, nt: &NtNdArray) -> PvField {
        let mut s = PvStructure::new("epics:nt/NTNDArray:1.0");
        for m in self.members() {
            s.fields.push((m.name().into(), m.value(self, nt)));
        }
        PvField::Structure(s)
    }

    fn attribute_desc(self) -> FieldDesc {
        FieldDesc::StructureArray {
            struct_id: "epics:nt/NTAttribute:1.0".into(),
            fields: self
                .attribute_members()
                .iter()
                .map(|m| (m.name().into(), m.desc()))
                .collect::<Vec<_>>()
                .into(),
        }
    }

    fn attribute_value(self, attrs: &[NdAttribute]) -> PvField {
        PvField::StructureArray(
            attrs
                .iter()
                .map(|a| {
                    let mut s = PvStructure::new("epics:nt/NTAttribute:1.0");
                    for m in self.attribute_members() {
                        s.fields.push((m.name().into(), m.value(a)));
                    }
                    Some(s)
                })
                .collect(),
        )
    }
}

impl Member {
    fn name(self) -> &'static str {
        match self {
            Self::Value => "value",
            Self::Codec => "codec",
            Self::CompressedSize => "compressedSize",
            Self::UncompressedSize => "uncompressedSize",
            Self::Dimension => "dimension",
            Self::UniqueId => "uniqueId",
            Self::DataTimeStamp => "dataTimeStamp",
            Self::Attribute => "attribute",
            Self::Descriptor => "descriptor",
            Self::Alarm => "alarm",
            Self::TimeStamp => "timeStamp",
            Self::Display => "display",
        }
    }

    fn desc(self, layout: NtNdArrayLayout) -> FieldDesc {
        match self {
            Self::Value => value_union_desc(),
            Self::Codec => codec_desc(),
            Self::CompressedSize | Self::UncompressedSize => FieldDesc::Scalar(ScalarType::Long),
            Self::Dimension => dimension_desc(),
            Self::UniqueId => FieldDesc::Scalar(ScalarType::Int),
            Self::DataTimeStamp | Self::TimeStamp => time_t_desc(),
            Self::Attribute => layout.attribute_desc(),
            Self::Descriptor => FieldDesc::Scalar(ScalarType::String),
            Self::Alarm => alarm_desc(),
            Self::Display => display_desc(),
        }
    }

    fn value(self, layout: NtNdArrayLayout, nt: &NtNdArray) -> PvField {
        match self {
            // `to_scalar_array` shares the `PvArray` buffer, so building the
            // union costs one reference count bump, not a frame copy.
            Self::Value => PvField::Union {
                selector: nt.value.selector(),
                variant_name: nt.value.variant_name().to_string(),
                value: Box::new(nt.value.to_scalar_array()),
            },
            Self::Codec => codec_value(&nt.codec),
            Self::CompressedSize => PvField::Scalar(ScalarValue::Long(nt.compressed_size)),
            Self::UncompressedSize => PvField::Scalar(ScalarValue::Long(nt.uncompressed_size)),
            Self::Dimension => dimension_value(&nt.dimension),
            Self::UniqueId => PvField::Scalar(ScalarValue::Int(nt.unique_id)),
            Self::DataTimeStamp => time_t_value(&nt.data_time_stamp),
            Self::Attribute => layout.attribute_value(&nt.attribute),
            Self::Descriptor => PvField::Scalar(ScalarValue::String(nt.descriptor.clone().into())),
            Self::Alarm => alarm_value(&nt.alarm),
            Self::TimeStamp => time_t_value(&nt.time_stamp),
            Self::Display => display_value(&nt.display),
        }
    }
}

impl AttrMember {
    fn name(self) -> &'static str {
        match self {
            Self::Name => "name",
            Self::Value => "value",
            Self::Tags => "tags",
            Self::Descriptor => "descriptor",
            Self::Alarm => "alarm",
            Self::TimeStamp => "timeStamp",
            Self::SourceType => "sourceType",
            Self::Source => "source",
        }
    }

    fn desc(self) -> FieldDesc {
        match self {
            Self::Name | Self::Descriptor | Self::Source => FieldDesc::Scalar(ScalarType::String),
            Self::Value => FieldDesc::Variant,
            Self::Tags => FieldDesc::ScalarArray(ScalarType::String),
            Self::Alarm => alarm_desc(),
            Self::TimeStamp => time_t_desc(),
            Self::SourceType => FieldDesc::Scalar(ScalarType::Int),
        }
    }

    fn value(self, a: &NdAttribute) -> PvField {
        let string = |s: &String| PvField::Scalar(ScalarValue::String(s.clone().into()));
        match self {
            Self::Name => string(&a.name),
            // The `any` slot carries the caller's variant verbatim, so a
            // scalar-array, structure, union, or null value reaches the wire.
            Self::Value => PvField::Variant(Box::new(a.value.clone())),
            Self::Tags => PvField::ScalarArray(
                a.tags
                    .iter()
                    .map(|t| ScalarValue::String(t.clone().into()))
                    .collect(),
            ),
            Self::Descriptor => string(&a.descriptor),
            Self::Alarm => alarm_value(&a.alarm),
            Self::TimeStamp => time_t_value(&a.time_stamp),
            Self::SourceType => PvField::Scalar(ScalarValue::Int(a.source_type)),
            Self::Source => string(&a.source),
        }
    }
}

// ── Descriptors ─────────────────────────────────────────────────────────

fn alarm_desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "alarm_t".into(),
        fields: vec![
            ("severity".into(), FieldDesc::Scalar(ScalarType::Int)),
            ("status".into(), FieldDesc::Scalar(ScalarType::Int)),
            ("message".into(), FieldDesc::Scalar(ScalarType::String)),
        ]
        .into(),
    }
}

fn time_t_desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "time_t".into(),
        fields: vec![
            (
                "secondsPastEpoch".into(),
                FieldDesc::Scalar(ScalarType::Long),
            ),
            ("nanoseconds".into(), FieldDesc::Scalar(ScalarType::Int)),
            ("userTag".into(), FieldDesc::Scalar(ScalarType::Int)),
        ]
        .into(),
    }
}

fn dimension_desc() -> FieldDesc {
    // pvxs `nt.cpp::NTNDArray::build` names this inner struct
    // `dimension_t`; an empty struct_id makes Rust's descriptor
    // tree decode as a different anonymous type than pvxs's.
    FieldDesc::StructureArray {
        struct_id: "dimension_t".into(),
        fields: vec![
            ("size".into(), FieldDesc::Scalar(ScalarType::Int)),
            ("offset".into(), FieldDesc::Scalar(ScalarType::Int)),
            ("fullSize".into(), FieldDesc::Scalar(ScalarType::Int)),
            ("binning".into(), FieldDesc::Scalar(ScalarType::Int)),
            ("reverse".into(), FieldDesc::Scalar(ScalarType::Boolean)),
        ]
        .into(),
    }
}

fn display_desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "display_t".into(),
        fields: vec![
            ("limitLow".into(), FieldDesc::Scalar(ScalarType::Double)),
            ("limitHigh".into(), FieldDesc::Scalar(ScalarType::Double)),
            ("description".into(), FieldDesc::Scalar(ScalarType::String)),
            ("format".into(), FieldDesc::Scalar(ScalarType::String)),
            ("units".into(), FieldDesc::Scalar(ScalarType::String)),
        ]
        .into(),
    }
}

fn codec_desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "codec_t".into(),
        fields: vec![
            ("name".into(), FieldDesc::Scalar(ScalarType::String)),
            ("parameters".into(), FieldDesc::Variant),
        ]
        .into(),
    }
}

/// Descriptor of the `value` union (11 typed-array variants).
///
/// pvxs `nt.cpp::NTNDArray::build` orders the variants
/// signed-first then unsigned: bool, byte, short, int, long,
/// ubyte, ushort, uint, ulong, float, double — **not**
/// ScalarType-enum order. Selector indices must match (see
/// [`NdArrayBuffer::selector`]).
pub fn value_union_desc() -> FieldDesc {
    FieldDesc::Union {
        struct_id: String::new(),
        variants: vec![
            (
                "booleanValue".into(),
                FieldDesc::ScalarArray(ScalarType::Boolean),
            ),
            ("byteValue".into(), FieldDesc::ScalarArray(ScalarType::Byte)),
            (
                "shortValue".into(),
                FieldDesc::ScalarArray(ScalarType::Short),
            ),
            ("intValue".into(), FieldDesc::ScalarArray(ScalarType::Int)),
            ("longValue".into(), FieldDesc::ScalarArray(ScalarType::Long)),
            (
                "ubyteValue".into(),
                FieldDesc::ScalarArray(ScalarType::UByte),
            ),
            (
                "ushortValue".into(),
                FieldDesc::ScalarArray(ScalarType::UShort),
            ),
            ("uintValue".into(), FieldDesc::ScalarArray(ScalarType::UInt)),
            (
                "ulongValue".into(),
                FieldDesc::ScalarArray(ScalarType::ULong),
            ),
            (
                "floatValue".into(),
                FieldDesc::ScalarArray(ScalarType::Float),
            ),
            (
                "doubleValue".into(),
                FieldDesc::ScalarArray(ScalarType::Double),
            ),
        ],
    }
}

/// [`NtNdArrayLayout::Pvxs`]'s descriptor.
pub fn nt_nd_array_desc() -> FieldDesc {
    NtNdArrayLayout::Pvxs.desc()
}

// ── Value builders ──────────────────────────────────────────────────────

fn alarm_value(a: &NdAlarm) -> PvField {
    let mut s = PvStructure::new("alarm_t");
    s.fields.push((
        "severity".into(),
        PvField::Scalar(ScalarValue::Int(a.severity)),
    ));
    s.fields
        .push(("status".into(), PvField::Scalar(ScalarValue::Int(a.status))));
    s.fields.push((
        "message".into(),
        PvField::Scalar(ScalarValue::String(a.message.clone().into())),
    ));
    PvField::Structure(s)
}

fn time_t_value(t: &NdTimeStamp) -> PvField {
    let mut s = PvStructure::new("time_t");
    s.fields.push((
        "secondsPastEpoch".into(),
        PvField::Scalar(ScalarValue::Long(t.seconds_past_epoch)),
    ));
    s.fields.push((
        "nanoseconds".into(),
        PvField::Scalar(ScalarValue::Int(t.nanoseconds)),
    ));
    s.fields.push((
        "userTag".into(),
        PvField::Scalar(ScalarValue::Int(t.user_tag)),
    ));
    PvField::Structure(s)
}

fn dimension_value(dims: &[NdDimension]) -> PvField {
    PvField::StructureArray(
        dims.iter()
            .map(|d| {
                // Paired with `dimension_desc` — must use the same
                // pvxs-canonical struct_id.
                let mut s = PvStructure::new("dimension_t");
                s.fields
                    .push(("size".into(), PvField::Scalar(ScalarValue::Int(d.size))));
                s.fields
                    .push(("offset".into(), PvField::Scalar(ScalarValue::Int(d.offset))));
                s.fields.push((
                    "fullSize".into(),
                    PvField::Scalar(ScalarValue::Int(d.full_size)),
                ));
                s.fields.push((
                    "binning".into(),
                    PvField::Scalar(ScalarValue::Int(d.binning)),
                ));
                s.fields.push((
                    "reverse".into(),
                    PvField::Scalar(ScalarValue::Boolean(d.reverse)),
                ));
                Some(s)
            })
            .collect(),
    )
}

fn display_value(d: &NdDisplay) -> PvField {
    let mut s = PvStructure::new("display_t");
    s.fields.push((
        "limitLow".into(),
        PvField::Scalar(ScalarValue::Double(d.limit_low)),
    ));
    s.fields.push((
        "limitHigh".into(),
        PvField::Scalar(ScalarValue::Double(d.limit_high)),
    ));
    for (name, text) in [
        ("description", &d.description),
        ("format", &d.format),
        ("units", &d.units),
    ] {
        s.fields.push((
            name.into(),
            PvField::Scalar(ScalarValue::String(text.clone().into())),
        ));
    }
    PvField::Structure(s)
}

fn codec_value(c: &NdCodec) -> PvField {
    let mut s = PvStructure::new("codec_t");
    s.fields.push((
        "name".into(),
        PvField::Scalar(ScalarValue::String(c.name.clone().into())),
    ));
    let parameters = match &c.parameters {
        Some(v) => PvField::Variant(Box::new(v.clone())),
        None => PvField::Variant(Box::new(VariantValue {
            desc: None,
            value: PvField::Null,
        })),
    };
    s.fields.push(("parameters".into(), parameters));
    PvField::Structure(s)
}

/// [`NtNdArrayLayout::Pvxs`]'s value of `nt`.
pub fn nt_nd_array_value(nt: &NtNdArray) -> PvField {
    NtNdArrayLayout::Pvxs.value(nt)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn descriptor_matches_canonical_layout() {
        let d = nt_nd_array_desc();
        match &d {
            FieldDesc::Structure { struct_id, fields } => {
                assert_eq!(struct_id, "epics:nt/NTNDArray:1.0");
                // pvxs nt.cpp:196-251 produces exactly 10 top-level
                // fields. The earlier `12` reflected the pre-fix
                // Rust shape that included `descriptor` + `display`.
                assert_eq!(fields.len(), 10);
                let names: Vec<&str> = fields.iter().map(|(n, _)| n.as_str()).collect();
                assert_eq!(
                    names,
                    vec![
                        "value",
                        "codec",
                        "compressedSize",
                        "uncompressedSize",
                        "uniqueId",
                        "dataTimeStamp",
                        "alarm",
                        "timeStamp",
                        "dimension",
                        "attribute",
                    ]
                );
            }
            _ => panic!("expected structure"),
        }
    }

    /// The tree `pvxinfo` prints for a C NDPluginPva image PV.
    #[test]
    fn normative_types_layout_orders_fields_as_ndpluginpva() {
        fn names(d: &FieldDesc) -> Vec<&str> {
            match d {
                FieldDesc::Structure { fields, .. } | FieldDesc::StructureArray { fields, .. } => {
                    fields.iter().map(|(n, _)| n.as_str()).collect()
                }
                other => panic!("expected a structure, got {other:?}"),
            }
        }
        fn member<'a>(d: &'a FieldDesc, name: &str) -> &'a FieldDesc {
            let FieldDesc::Structure { fields, .. } = d else {
                panic!("expected a structure, got {d:?}");
            };
            &fields.iter().find(|(n, _)| n == name).expect(name).1
        }
        fn value_names(v: &PvField) -> Vec<&str> {
            let PvField::Structure(s) = v else {
                panic!("expected a structure, got {v:?}");
            };
            s.fields.iter().map(|(n, _)| n.as_str()).collect()
        }

        let top = [
            "value",
            "codec",
            "compressedSize",
            "uncompressedSize",
            "dimension",
            "uniqueId",
            "dataTimeStamp",
            "attribute",
            "descriptor",
            "alarm",
            "timeStamp",
            "display",
        ];
        let attribute = ["name", "value", "descriptor", "sourceType", "source"];
        let layout = NtNdArrayLayout::NormativeTypes;
        let desc = layout.desc();
        assert_eq!(names(&desc), top);
        assert_eq!(names(member(&desc, "attribute")), attribute);
        assert_eq!(
            names(member(&desc, "display")),
            ["limitLow", "limitHigh", "description", "format", "units"]
        );

        let nt = NtNdArray {
            value: NdArrayBuffer::UByte(vec![0].into()),
            codec: NdCodec::default(),
            compressed_size: 1,
            uncompressed_size: 1,
            dimension: Vec::new(),
            unique_id: 1,
            data_time_stamp: NdTimeStamp::default(),
            attribute: vec![NdAttribute::scalar("a", ScalarValue::Int(1))],
            descriptor: String::new(),
            alarm: NdAlarm::default(),
            time_stamp: NdTimeStamp::default(),
            display: NdDisplay::default(),
        };
        let value = layout.value(&nt);
        assert_eq!(value_names(&value), top);
        let PvField::Structure(s) = &value else {
            unreachable!()
        };
        let Some(PvField::StructureArray(attrs)) = s.get_field("attribute") else {
            panic!("expected the attribute structure array");
        };
        let a0 = attrs[0]
            .clone()
            .map(PvField::Structure)
            .expect("attribute 0");
        assert_eq!(value_names(&a0), attribute);
    }

    #[test]
    fn value_round_trips_through_encode() {
        use crate::proto::ByteOrder;
        use crate::pvdata::encode::{decode_pv_field, encode_pv_field};
        use std::io::Cursor;

        let nt = NtNdArray {
            value: NdArrayBuffer::UByte(vec![1, 2, 3, 4].into()),
            codec: NdCodec::default(),
            compressed_size: 4,
            uncompressed_size: 4,
            dimension: vec![NdDimension {
                size: 4,
                ..NdDimension::default()
            }],
            unique_id: 1,
            data_time_stamp: NdTimeStamp::default(),
            alarm: NdAlarm::default(),
            time_stamp: NdTimeStamp::default(),
            attribute: Vec::new(),
            descriptor: String::new(),
            display: NdDisplay::default(),
        };
        let value = nt_nd_array_value(&nt);
        let desc = nt_nd_array_desc();
        let mut buf = Vec::new();
        encode_pv_field(&value, &desc, ByteOrder::Little, &mut buf).unwrap();
        let mut cur = Cursor::new(buf.as_slice());
        let _decoded = decode_pv_field(&desc, &mut cur, ByteOrder::Little).unwrap();
    }

    #[test]
    fn attribute_value_carries_non_scalar_variants() {
        // pvxs advertises NTAttribute.value as `Any` (nt.cpp:240).
        // The builder must be able to populate scalar-array, structure,
        // and null attribute values — not just scalars — and they must
        // survive an encode/decode/re-encode round trip against the
        // Variant descriptor.
        use crate::proto::ByteOrder;
        use crate::pvdata::encode::{decode_pv_field, encode_pv_field};
        use std::io::Cursor;

        let scalar_array = VariantValue {
            desc: Some(FieldDesc::ScalarArray(ScalarType::Double)),
            value: PvField::ScalarArray(vec![ScalarValue::Double(1.0), ScalarValue::Double(2.0)]),
        };
        let structure = VariantValue {
            desc: Some(FieldDesc::Structure {
                struct_id: String::new(),
                fields: vec![("n".into(), FieldDesc::Scalar(ScalarType::Int))].into(),
            }),
            value: PvField::Structure({
                let mut s = PvStructure::new("");
                s.fields
                    .push(("n".into(), PvField::Scalar(ScalarValue::Int(7))));
                s
            }),
        };

        let nt = NtNdArray {
            value: NdArrayBuffer::UByte(vec![0].into()),
            codec: NdCodec::default(),
            compressed_size: 1,
            uncompressed_size: 1,
            unique_id: 1,
            data_time_stamp: NdTimeStamp::default(),
            alarm: NdAlarm::default(),
            time_stamp: NdTimeStamp::default(),
            dimension: Vec::new(),
            attribute: vec![
                NdAttribute {
                    name: "arr".into(),
                    value: scalar_array,
                    ..NdAttribute::default()
                },
                NdAttribute {
                    name: "struct".into(),
                    value: structure,
                    ..NdAttribute::default()
                },
                // Null attribute value — the `any` slot is present but
                // empty (NdAttribute::default uses the null variant).
                NdAttribute {
                    name: "null".into(),
                    ..NdAttribute::default()
                },
                // Scalar convenience constructor still works.
                NdAttribute::scalar("scalar", ScalarValue::Int(3)),
            ],
            descriptor: String::new(),
            display: NdDisplay::default(),
        };

        let desc = nt_nd_array_desc();
        let value = nt_nd_array_value(&nt);
        for order in [ByteOrder::Little, ByteOrder::Big] {
            let mut once = Vec::new();
            encode_pv_field(&value, &desc, order, &mut once).unwrap();
            let mut cur = Cursor::new(once.as_slice());
            let decoded = decode_pv_field(&desc, &mut cur, order)
                .unwrap_or_else(|e| panic!("decode failed ({order:?}): {e:?}"));
            let mut twice = Vec::new();
            encode_pv_field(&decoded, &desc, order, &mut twice).unwrap();
            assert_eq!(
                once, twice,
                "attribute variant round-trip diverged ({order:?})"
            );
        }
    }
}
