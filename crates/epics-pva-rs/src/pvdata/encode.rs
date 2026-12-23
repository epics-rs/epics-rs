//! pvData wire codec — encodes/decodes [`FieldDesc`] (introspection) and
//! [`PvField`] (values).
//!
//! Source: pvxs `dataencode.cpp` + `data.cpp`. Designed to be byte-exact with
//! the pvAccess wire format for the shapes our `FieldDesc` covers (scalars,
//! scalar arrays, structures, structure arrays, unions, union arrays,
//! variants).
//!
//! Wire-format type tags (from pvxs `dataencode.cpp`):
//!
//! | tag    | meaning                                  |
//! |--------|------------------------------------------|
//! | 0x00   | boolean                                  |
//! | 0x20-7 | signed/unsigned ints (Byte..ULong)       |
//! | 0x42-3 | float / double                           |
//! | 0x60   | string                                   |
//! | 0x80   | structure (followed by descriptor body)  |
//! | 0x81   | union     (followed by descriptor body)  |
//! | 0x82   | variant ("any")                          |
//! | 0x88   | structure array (followed by 0x80 + body)|
//! | 0x89   | union array     (followed by 0x81 + body)|
//! | 0x8A   | variant array                            |
//! | scalar + 0x08 | scalar array of the tag above            |

use std::borrow::Cow;
use std::io::Cursor;
use std::sync::Arc;

use epics_base_rs::types::PvString;

use super::TypedScalarArray;
use super::value_check::Pairing;
use super::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue, UnionItem, VariantValue};
use crate::decode_err;

/// Bulk-emit a [`TypedScalarArray`] body (no length prefix; caller
/// emits the Size). pvxs `to_wire(shared_array)` parity:
///
/// - For POD primitives (i8/u8/i16/u16/i32/u32/i64/u64/f32/f64) and a
///   matching host/wire endian, this is **a single
///   `Vec::extend_from_slice` call** which LLVM lowers to SIMD
///   memcpy. 1 M f64 elements = ~one memcpy invocation.
/// - For mismatched endian, one [`copy_byte_reversed`] into the
///   output's spare capacity.
/// - Boolean is encoded as 1-byte 0/1; we still use a tight loop
///   because Rust `bool` and wire `Boolean` have the same layout but
///   strict spec says only 0x00/0x01 are valid.
/// - String falls back to per-element `encode_string_bytes_into`.
#[inline]
pub(crate) fn encode_typed_scalar_array(
    arr: &TypedScalarArray,
    order: ByteOrder,
    out: &mut Vec<u8>,
) {
    let host_be = cfg!(target_endian = "big");
    let wire_be = matches!(order, ByteOrder::Big);
    let same_endian = host_be == wire_be;
    match arr {
        TypedScalarArray::Boolean(a) => {
            for &b in a.iter() {
                out.put_u8(if b { 1 } else { 0 });
            }
        }
        TypedScalarArray::Byte(a) => {
            // 1-byte primitive: endian doesn't apply. Single memcpy.
            out.extend_from_slice(pod_bytes::<i8>(a));
        }
        TypedScalarArray::UByte(a) => {
            out.extend_from_slice(a);
        }
        TypedScalarArray::Short(a) => emit_pod::<_, 2>(a, same_endian, out),
        TypedScalarArray::UShort(a) => emit_pod::<_, 2>(a, same_endian, out),
        TypedScalarArray::Int(a) => emit_pod::<_, 4>(a, same_endian, out),
        TypedScalarArray::UInt(a) => emit_pod::<_, 4>(a, same_endian, out),
        TypedScalarArray::Long(a) => emit_pod::<_, 8>(a, same_endian, out),
        TypedScalarArray::ULong(a) => emit_pod::<_, 8>(a, same_endian, out),
        TypedScalarArray::Float(a) => emit_pod::<_, 4>(a, same_endian, out),
        TypedScalarArray::Double(a) => emit_pod::<_, 8>(a, same_endian, out),
        TypedScalarArray::String(a) => {
            for s in a.iter() {
                encode_string_bytes_into(s.as_bytes(), order, out);
            }
        }
    }
}

/// Decode a scalar array of length `n` into a [`TypedScalarArray`].
/// Returns `Ok(Some(_))` for every one of the 12 scalar element types
/// (each maps to a typed `Arc<[T]>` variant) and `Err` on a wire decode
/// error. The `Option` wrapper is retained as an extension point: a
/// caller seeing `Ok(None)` would fall back to the generic
/// `Vec<ScalarValue>` loop in [`decode_pv_field`]. No element type
/// currently exercises that branch — pvData has exactly 12 scalar codes
/// and all are covered here, so the typed fast path is total.
#[inline]
pub(crate) fn decode_typed_scalar_array(
    st: ScalarType,
    n: usize,
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
) -> Result<Option<TypedScalarArray>, DecodeError> {
    let host_be = cfg!(target_endian = "big");
    let wire_be = matches!(order, ByteOrder::Big);
    let same_endian = host_be == wire_be;
    Ok(Some(match st {
        ScalarType::Boolean => {
            let bytes = take_slice(cur, n)?;
            TypedScalarArray::Boolean(bytes.iter().map(|&b| b != 0).collect::<Arc<[_]>>().into())
        }
        ScalarType::Byte => {
            let bytes = take_slice(cur, n)?;
            TypedScalarArray::Byte(bytes.iter().map(|&b| b as i8).collect::<Arc<[_]>>().into())
        }
        ScalarType::UByte => TypedScalarArray::UByte(Arc::<[u8]>::from(take_slice(cur, n)?).into()),
        ScalarType::Short => {
            TypedScalarArray::Short(read_pod_array::<i16, 2>(n, cur, same_endian)?)
        }
        ScalarType::UShort => {
            TypedScalarArray::UShort(read_pod_array::<u16, 2>(n, cur, same_endian)?)
        }
        ScalarType::Int => TypedScalarArray::Int(read_pod_array::<i32, 4>(n, cur, same_endian)?),
        ScalarType::UInt => TypedScalarArray::UInt(read_pod_array::<u32, 4>(n, cur, same_endian)?),
        ScalarType::Long => TypedScalarArray::Long(read_pod_array::<i64, 8>(n, cur, same_endian)?),
        ScalarType::ULong => {
            TypedScalarArray::ULong(read_pod_array::<u64, 8>(n, cur, same_endian)?)
        }
        ScalarType::Float => {
            TypedScalarArray::Float(read_pod_array::<f32, 4>(n, cur, same_endian)?)
        }
        ScalarType::Double => {
            TypedScalarArray::Double(read_pod_array::<f64, 8>(n, cur, same_endian)?)
        }
        ScalarType::String => {
            // A string is a byte or more, so the slots are paid for before they
            // are taken, and taken once.
            if n > cur.remaining() {
                return Err(decode_err!(
                    "string array of {n} in {} bytes",
                    cur.remaining()
                ));
            }
            let mut a: Arc<[PvString]> = (0..n).map(|_| PvString::default()).collect();
            for slot in Arc::get_mut(&mut a).expect("not shared yet") {
                *slot = decode_string_value(cur, order)?.unwrap_or_default();
            }
            TypedScalarArray::String(a.into())
        }
    }))
}

/// Read `n` POD-T elements from `cur`. Single memcpy when endian
/// matches; one [`copy_byte_reversed`] otherwise. Returns an `Arc<[T]>`
/// to share data with downstream consumers without copying.
#[inline]
fn read_pod_array<T: Pod + Send + Sync + 'static, const N: usize>(
    n: usize,
    cur: &mut Cursor<&[u8]>,
    same_endian: bool,
) -> Result<super::PvArray<T>, DecodeError> {
    const { assert!(std::mem::size_of::<T>() == N) };
    let nbytes = n
        .checked_mul(N)
        .ok_or_else(|| decode_err!("scalar array element count × size overflows"))?;
    // a hostile peer can declare `n` up to u32::MAX; `get_bytes`
    // would eagerly `vec![0u8; nbytes]` (multi-GB) before `read_exact`
    // can fail. The frame can only ever carry `remaining` bytes, so a
    // declared length larger than that is unsatisfiable — reject it
    // before allocating.
    let remaining = cur.get_ref().len().saturating_sub(cur.position() as usize);
    if nbytes > remaining {
        return Err(decode_err!(
            "scalar array length {n} ({nbytes} bytes) exceeds {remaining} remaining"
        ));
    }
    let bytes = take_slice(cur, nbytes)?;
    // Decode straight into an `Arc<[T]>` so the array is adopted, not
    // copied, by every later holder (`PvArray::as_arc`): a `Vec` here
    // would cost a second copy when the elements become a record's VAL.
    let mut arc = std::sync::Arc::<[T]>::new_uninit_slice(n);
    let slots = std::sync::Arc::get_mut(&mut arc).expect("a fresh Arc has no other holder");
    if same_endian {
        copy_native(bytes, slots);
    } else {
        copy_byte_reversed::<N, _, _>(bytes, slots);
    }
    // SAFETY: both branches wrote every one of the n slots.
    Ok(unsafe { arc.assume_init() }.into())
}

/// Helper: emit a `Pod` slice as bulk bytes when endian matches, byte
/// reversed otherwise.
#[inline]
fn emit_pod<T: Pod, const N: usize>(a: &[T], same_endian: bool, out: &mut Vec<u8>) {
    const { assert!(std::mem::size_of::<T>() == N) };
    if same_endian {
        out.extend_from_slice(pod_bytes(a));
    } else {
        let len = std::mem::size_of_val(a);
        out.reserve(len);
        copy_byte_reversed::<N, _, _>(a, &mut out.spare_capacity_mut()[..len]);
        // SAFETY: `copy_byte_reversed` wrote all `len` bytes past the length.
        unsafe { out.set_len(out.len() + len) };
    }
}
use crate::proto::buffer::take_slice;
use crate::proto::{
    ByteOrder, DecodeError, ReadExt, WriteExt, decode_size, decode_size_nonnull, decode_string,
    decode_string_value, encode_size_into, encode_string_bytes_into, encode_string_into,
    room_for_next,
};
use epics_base_rs::{Pod, copy_byte_reversed, copy_native, pod_bytes};

pub(crate) const TAG_STRUCTURE: u8 = 0x80;
const TAG_UNION: u8 = 0x81;
const TAG_VARIANT: u8 = 0x82;
const TAG_BOUNDED_STRING: u8 = 0x83;
const TAG_STRUCTURE_ARRAY: u8 = 0x88;
const TAG_UNION_ARRAY: u8 = 0x89;
const TAG_VARIANT_ARRAY: u8 = 0x8A;
/// pvxs `TypeCode::Null` — the type code of an absent (invalid) `Value`.
/// `to_wire(Buf&, const FieldDesc*)` emits it for a null descriptor
/// (`dataencode.cpp:29-33`) and `from_wire` accepts it, leaving the
/// descriptor list empty and the buffer good (`dataencode.cpp:79-80`).
pub const TAG_NULL: u8 = 0xFF;

// ── FieldDesc encode ─────────────────────────────────────────────────────

/// Encode a top-level `FieldDesc`. The output starts with a name field
/// (top-level descriptors carry an empty name) followed by the type
/// description; this matches the pvData "field" wire format used by
/// `pvRequest` and operation INIT responses.
pub fn encode_field_desc(name: &str, desc: &FieldDesc, order: ByteOrder, out: &mut Vec<u8>) {
    encode_string_into(name, order, out);
    encode_type_desc(desc, order, out);
}

/// Encode just the type-tag portion (no name) of a `FieldDesc`. Always
/// emits the inline form — never produces 0xFD/0xFE cache markers. Use
/// [`encode_type_desc_cached`] when sharing type slots across messages
/// on a single connection.
pub fn encode_type_desc(desc: &FieldDesc, order: ByteOrder, out: &mut Vec<u8>) {
    match desc {
        FieldDesc::Scalar(st) => out.put_u8(st.type_code()),
        FieldDesc::ScalarArray(st) => out.put_u8(st.array_type_code()),
        FieldDesc::Structure { struct_id, fields } => {
            out.put_u8(TAG_STRUCTURE);
            encode_structure_body(struct_id, fields, order, out);
        }
        FieldDesc::StructureArray { struct_id, fields } => {
            out.put_u8(TAG_STRUCTURE_ARRAY);
            out.put_u8(TAG_STRUCTURE);
            encode_structure_body(struct_id, fields, order, out);
        }
        FieldDesc::Union {
            struct_id,
            variants,
        } => {
            out.put_u8(TAG_UNION);
            encode_structure_body(struct_id, variants, order, out);
        }
        FieldDesc::UnionArray {
            struct_id,
            variants,
        } => {
            out.put_u8(TAG_UNION_ARRAY);
            out.put_u8(TAG_UNION);
            encode_structure_body(struct_id, variants, order, out);
        }
        FieldDesc::Variant => out.put_u8(TAG_VARIANT),
        FieldDesc::VariantArray => out.put_u8(TAG_VARIANT_ARRAY),
    }
}

fn encode_structure_body(
    struct_id: &str,
    fields: &[(String, FieldDesc)],
    order: ByteOrder,
    out: &mut Vec<u8>,
) {
    encode_string_into(struct_id, order, out);
    encode_size_into(fields.len() as u32, order, out);
    for (name, child) in fields {
        encode_field_desc(name, child, order, out);
    }
}

// ── FieldDesc encode (cached / 0xFD-0xFE emitter) ────────────────────────

/// Per-connection state for emitting `0xFD`/`0xFE` type-cache markers.
///
/// Mirror of the receiver-side [`TypeCache`]: when the same compound
/// `FieldDesc` is sent twice on a single connection the second emission
/// is replaced with a 3-byte `0xFE <slot>` reference instead of the full
/// inline body. For NTScalar/NTTable-class descriptors this saves
/// 100–500 bytes per repeat.
///
/// Only compound types (`Structure`, `StructureArray`, `Union`,
/// `UnionArray`) are cached — scalars and other 1–2 byte tags are smaller
/// inline than the 3-byte marker would be.
///
/// The receiver populates its decode `TypeCache` post-order from the
/// inline body of `0xFD <slot>` frames; the slot we allocate here is
/// arbitrary (a monotonic counter) and the decoder honours whatever key
/// we pick. Slots overflow `u16`; we panic on exhaustion (65 535 distinct
/// compound descriptors per connection — far beyond realistic use).
#[derive(Debug, Default, Clone)]
pub struct EncodeTypeCache {
    next: u16,
    map: std::collections::HashMap<FieldDesc, u16>,
}

impl EncodeTypeCache {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn len(&self) -> usize {
        self.map.len()
    }

    pub fn is_empty(&self) -> bool {
        self.map.is_empty()
    }

    fn cacheable(desc: &FieldDesc) -> bool {
        matches!(
            desc,
            FieldDesc::Structure { .. }
                | FieldDesc::StructureArray { .. }
                | FieldDesc::Union { .. }
                | FieldDesc::UnionArray { .. }
        )
    }
}

/// [`encode_field_desc`] threading an [`EncodeTypeCache`] so repeat
/// compound descriptors emit `0xFE <slot>` instead of the full body.
pub fn encode_field_desc_cached(
    name: &str,
    desc: &FieldDesc,
    order: ByteOrder,
    cache: &mut EncodeTypeCache,
    out: &mut Vec<u8>,
) {
    encode_string_into(name, order, out);
    encode_type_desc_cached(desc, order, cache, out);
}

/// [`encode_type_desc`] threading an [`EncodeTypeCache`]. On first sight
/// of a cacheable descriptor emits `0xFD <slot>` followed by the inline
/// body; on later sights of the same descriptor emits `0xFE <slot>`.
/// Non-cacheable descriptors (scalars, variants) always
/// fall through to the inline encoding.
pub fn encode_type_desc_cached(
    desc: &FieldDesc,
    order: ByteOrder,
    cache: &mut EncodeTypeCache,
    out: &mut Vec<u8>,
) {
    if EncodeTypeCache::cacheable(desc) {
        if let Some(&slot) = cache.map.get(desc) {
            out.put_u8(0xFE);
            out.put_u16(slot, order);
            return;
        }
        let slot = cache.next;
        cache.next = cache
            .next
            .checked_add(1)
            .expect("encode type cache slot overflow (>65535 compound descriptors)");
        cache.map.insert(desc.clone(), slot);
        out.put_u8(0xFD);
        out.put_u16(slot, order);
        // fall through and emit the inline body
    }
    encode_type_desc_inline_cached(desc, order, cache, out);
}

/// Emit the descriptor's inline body. Children may still consult the
/// cache and emit their own 0xFD/0xFE markers.
fn encode_type_desc_inline_cached(
    desc: &FieldDesc,
    order: ByteOrder,
    cache: &mut EncodeTypeCache,
    out: &mut Vec<u8>,
) {
    match desc {
        FieldDesc::Scalar(st) => out.put_u8(st.type_code()),
        FieldDesc::ScalarArray(st) => out.put_u8(st.array_type_code()),
        FieldDesc::Structure { struct_id, fields } => {
            out.put_u8(TAG_STRUCTURE);
            encode_structure_body_cached(struct_id, fields, order, cache, out);
        }
        FieldDesc::StructureArray { struct_id, fields } => {
            out.put_u8(TAG_STRUCTURE_ARRAY);
            out.put_u8(TAG_STRUCTURE);
            encode_structure_body_cached(struct_id, fields, order, cache, out);
        }
        FieldDesc::Union {
            struct_id,
            variants,
        } => {
            out.put_u8(TAG_UNION);
            encode_structure_body_cached(struct_id, variants, order, cache, out);
        }
        FieldDesc::UnionArray {
            struct_id,
            variants,
        } => {
            out.put_u8(TAG_UNION_ARRAY);
            out.put_u8(TAG_UNION);
            encode_structure_body_cached(struct_id, variants, order, cache, out);
        }
        FieldDesc::Variant => out.put_u8(TAG_VARIANT),
        FieldDesc::VariantArray => out.put_u8(TAG_VARIANT_ARRAY),
    }
}

fn encode_structure_body_cached(
    struct_id: &str,
    fields: &[(String, FieldDesc)],
    order: ByteOrder,
    cache: &mut EncodeTypeCache,
    out: &mut Vec<u8>,
) {
    encode_string_into(struct_id, order, out);
    encode_size_into(fields.len() as u32, order, out);
    for (name, child) in fields {
        encode_field_desc_cached(name, child, order, cache, out);
    }
}

// ── FieldDesc decode ─────────────────────────────────────────────────────

/// pvData type-descriptor cache. Stream-scoped: pvAccessJava (and
/// some pvxs paths) emit `0xFD <u16 key> <full desc>` to define a
/// slot, then `0xFE <u16 key>` to reference it later — saving wire
/// bytes for repeated NTScalar/etc descriptors in monitor streams.
///
/// Per-connection state. The wire emit-side encoder in this module
/// never produces 0xFD/0xFE; we accept them for interop only.
///
/// The cache also owns the memory budget of what is decoded through it. A
/// peer pays in message bytes for the memory a decode takes, except where a
/// descriptor makes it: a `0xFE` reference, or a structure whose value is no
/// bytes on the wire. That memory is charged here before it is allocated,
/// against `MESSAGE_FLOOR`, `MESSAGE_FACTOR` and `MESSAGE_CEILING` for
/// one message and against `MAX_HELD_BYTES` for the slots, which live as
/// long as the connection. A decode function opens the message's allowance
/// itself, so its callers have nothing to remember; a client's reader is
/// built [`without_ceiling`](Self::without_ceiling).
///
/// An `any` pays for its type spelled out, however many of them share a slot:
/// the client's reader writes the type out in the frame it hands on
/// (`flatten_value_markers`), as does whoever sends the value again, and a
/// decode of those longer bytes is allowed for more than these.
#[derive(Debug, Clone)]
pub struct TypeCache {
    slots: std::collections::HashMap<u16, CachedType>,
    held: usize,
    /// Most memory one message may take.
    ceiling: usize,
    message: Allowance,
}

impl Default for TypeCache {
    fn default() -> Self {
        Self {
            slots: Default::default(),
            held: 0,
            ceiling: MESSAGE_CEILING,
            message: Allowance::default(),
        }
    }
}

impl TypeCache {
    pub fn new() -> Self {
        Self::default()
    }

    /// A cache for what a client receives. Its user chose the server and asked
    /// for the value, so a long message may take what its length allows.
    pub fn without_ceiling() -> Self {
        Self {
            ceiling: usize::MAX,
            ..Self::default()
        }
    }

    /// Bind `key` to a type of the caller's own. It is not charged to the
    /// connection, whose budget is for what the peer defines.
    pub fn insert(&mut self, key: u16, slot: CachedType) -> Option<CachedType> {
        self.slots.insert(key, slot)
    }

    pub fn get(&self, key: &u16) -> Option<&CachedType> {
        self.slots.get(key)
    }

    pub fn contains_key(&self, key: &u16) -> bool {
        self.slots.contains_key(key)
    }

    pub fn len(&self) -> usize {
        self.slots.len()
    }

    pub fn is_empty(&self) -> bool {
        self.slots.is_empty()
    }

    pub fn clear(&mut self) {
        *self = Self {
            ceiling: self.ceiling,
            ..Self::default()
        };
    }

    /// Start decoding from a message of `len` bytes.
    fn open(&mut self, len: usize) {
        self.message = Allowance {
            for_length: len
                .saturating_mul(MESSAGE_FACTOR)
                .saturating_add(MESSAGE_FLOOR),
            under_ceiling: self.ceiling,
        };
    }

    /// Bind the peer's `0xFD` definition of `key`; `own` is the total of `desc`
    /// alone, which shares what the slot holds from then on.
    ///
    /// pvxs uses `std::map::emplace` (dataencode.cpp:91-95), which is a no-op
    /// when the slot is already bound: a duplicate `0xFD` is consumed and
    /// validated but later `0xFE` references resolve to the FIRST definition.
    fn define(
        &mut self,
        key: u16,
        desc: &FieldDesc,
        own: &mut TreeTotal,
    ) -> Result<(), DecodeError> {
        if self.slots.contains_key(&key) {
            return Ok(());
        }
        let metrics = TreeMetrics {
            height: own.height,
            nodes: own.below + 1,
            text: own.text,
            copy: clone_bytes(desc),
        };
        let held = self
            .held
            .saturating_add(size_of::<CachedType>())
            .saturating_add(metrics.memory() - own.shared);
        if held > MAX_HELD_BYTES {
            return Err(decode_err!(
                "type cache would hold more than {MAX_HELD_BYTES} bytes of descriptors"
            ));
        }
        self.message.charge(metrics.copy)?;
        self.held = held;
        self.slots
            .insert(key, CachedType::new_with_metrics(desc.clone(), metrics));
        own.shared = metrics.memory() - metrics.copy;
        Ok(())
    }

    /// The type a `0xFE` reference to `key` stands for, added to `tree`.
    fn resolve(&mut self, key: u16, tree: &mut TreeTotal) -> Result<FieldDesc, DecodeError> {
        let slot = self
            .slots
            .get(&key)
            .ok_or_else(|| decode_err!("typecache miss for slot {key}"))?;
        self.message.charge(slot.metrics.copy)?;
        tree.add(&slot.metrics.shared_total())?;
        Ok(slot.desc.clone())
    }
}

/// What a decode of any message may allocate beyond [`MESSAGE_FACTOR`] times
/// its length: room for a short message that names a large type by reference,
/// such as the pvRequest of an op opened a second time.
const MESSAGE_FLOOR: usize = 1 << 20;

/// Bytes of memory a message byte pays for. The costliest thing a peer sends
/// in earnest, a one-byte leaf alone in a named structure, takes about 200.
const MESSAGE_FACTOR: usize = 256;

/// Most memory a message may take on a server, whatever its length: one for
/// each connection there is.
#[cfg(not(target_os = "rtems"))]
const MESSAGE_CEILING: usize = 256 << 20;
#[cfg(target_os = "rtems")]
const MESSAGE_CEILING: usize = 32 << 20;

/// Most descriptor memory a connection's type-cache slots may hold: 1 KiB for
/// each of the 65536 keys there are.
#[cfg(not(target_os = "rtems"))]
const MAX_HELD_BYTES: usize = 64 << 20;
#[cfg(target_os = "rtems")]
const MAX_HELD_BYTES: usize = 8 << 20;

/// The memory the message being decoded may still take.
#[derive(Debug, Clone, Default)]
struct Allowance {
    /// Of what its length allows.
    for_length: usize,
    /// Of the cache's ceiling.
    under_ceiling: usize,
}

impl Allowance {
    #[inline]
    fn charge(&mut self, bytes: usize) -> Result<(), DecodeError> {
        self.for_length = self.for_length.checked_sub(bytes).ok_or_else(|| {
            decode_err!(
                "message expands to too much memory: \
                 more than {MESSAGE_FACTOR} bytes for each received"
            )
        })?;
        self.charge_ceiling(bytes)
    }

    /// Charge for what the message's own bytes always pay for.
    fn charge_ceiling(&mut self, bytes: usize) -> Result<(), DecodeError> {
        self.under_ceiling = self.under_ceiling.checked_sub(bytes).ok_or_else(|| {
            decode_err!("message takes too much memory: at most {MESSAGE_CEILING} bytes")
        })?;
        Ok(())
    }
}

/// The length of an array of `T`s, charging the message for their slots: a null
/// element is one byte and takes as much room as any other.
fn decode_slots<T>(
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
    what: &str,
) -> Result<usize, DecodeError> {
    const { assert!(size_of::<T>() <= MESSAGE_FACTOR) }
    let n = decode_size_nonnull(cur, order, what)? as usize;
    cache
        .message
        .charge_ceiling(n.saturating_mul(size_of::<T>()))?;
    Ok(n)
}

/// The length of a scalar array. Only strings outgrow their own bytes.
fn decode_scalar_count(
    st: ScalarType,
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
) -> Result<usize, DecodeError> {
    const WHAT: &str = "scalar array length";
    if st == ScalarType::String {
        return decode_slots::<PvString>(cur, order, cache, WHAT);
    }
    Ok(decode_size_nonnull(cur, order, WHAT)? as usize)
}

/// A resolved type-cache slot: a descriptor and the measurements a later
/// `0xFE` reference to it is admitted on, taken once when the slot is bound.
#[derive(Debug, Clone)]
pub struct CachedType {
    pub desc: FieldDesc,
    metrics: TreeMetrics,
}

impl CachedType {
    /// Build a slot from an already-resolved descriptor, measuring it by one
    /// traversal. For callers that seed the cache with a ready `FieldDesc`;
    /// the decoder stores the metrics it already threaded up from the parse
    /// via `new_with_metrics`.
    pub fn new(desc: FieldDesc) -> Self {
        let m = TreeMetrics::measure(&desc);
        Self::new_with_metrics(desc, m)
    }

    fn new_with_metrics(desc: FieldDesc, metrics: TreeMetrics) -> Self {
        Self { desc, metrics }
    }
}

/// Hard ceiling on FieldDesc / PvField nesting depth during decode.
/// Matches pvxs `dataencode.cpp:71` (`from_wire(... depth) { if(depth>20)
/// fault; }`) — without parity here, a Rust-emitted FieldDesc deeper than
/// 20 would round-trip through Rust but be rejected by pvxs as an
/// invalid descriptor, breaking interop with the reference client/server.
/// 20 is also the value the spec doc implies (typical NT* trees nest ≤6).
/// The cap also keeps an adversarial peer's deeply-nested Structure
/// tree from blowing the per-task stack (tokio default 2 MB / ~256 KB on
/// macOS).
///
/// On embedded targets the limit drops to 10, matching pvxs's lower cap
/// there (`dataencode.cpp:69-73`: `#if __rtems__ || vxWorks` → 10): the
/// embedded stacks are smaller and the reference peer rejects a 11..=20
/// tree, so accepting one would be a one-sided interop divergence.
#[cfg(target_os = "rtems")]
const MAX_FIELD_DEPTH: u32 = 10;
#[cfg(not(target_os = "rtems"))]
const MAX_FIELD_DEPTH: u32 = 20;

/// Hard ceiling on the number of `FieldDesc` nodes in one resolved type
/// descriptor. A `0xFE` reference splices a *clone* of a cached subtree,
/// and a `0xFD`/`0xFE` chain can make each slot reference the previous one
/// twice — doubling the node count per define, so a few hundred wire bytes
/// expand into a multi-gigabyte tree before any value is decoded. It is
/// reachable before authentication (CONNECTION_VALIDATION and pvRequest
/// INIT both decode descriptors), which the recursion-`depth` guard alone
/// does not stop: that guard counts wire-nesting, and a `0xFE` splice adds
/// neither nesting nor a recursive call. pvxs bounds the same thing only
/// implicitly — its field-offset `BitMask` is sized to `desc->size()` in a
/// `uint16_t` (`bitmask.cpp:48`, `dataencode.cpp:428,722`), so a descriptor
/// past 65535 nodes already breaks there; we reject it outright instead.
const MAX_FIELD_NODES: u32 = u16::MAX as u32;

/// Hard ceiling on the field-name and structure-id bytes in one resolved type
/// descriptor, a name counted at every place it appears: 64 for each of
/// [`MAX_FIELD_NODES`]. The two together bound what one value of the type,
/// or its inline encoding, can take.
const MAX_FIELD_TEXT: usize = 64 * MAX_FIELD_NODES as usize;

/// What one member adds to its parent's list.
const MEMBER_BYTES: usize = size_of::<(String, FieldDesc)>();

/// What a slot's type measures. `height` is its nesting depth in edges (a
/// scalar leaf is 0, a struct is `1 + max child height`) and bounds consumer
/// recursion — clone, drop, re-encode — against the per-task stack; `nodes` is
/// its `FieldDesc` count and `text` its name and id bytes, which bound a value
/// of the type and its inline encoding.
#[derive(Debug, Clone, Copy)]
struct TreeMetrics {
    height: u32,
    nodes: u32,
    text: usize,
    /// Heap memory a clone allocates ([`clone_bytes`]).
    copy: usize,
}

impl TreeMetrics {
    /// Heap memory a decode of the type's inline encoding takes. It is more
    /// than that encoding is long.
    fn memory(&self) -> usize {
        (self.nodes as usize - 1) * MEMBER_BYTES + self.text
    }

    /// The total of a clone of the slot's descriptor.
    fn shared_total(&self) -> TreeTotal {
        TreeTotal {
            level: 0,
            height: self.height,
            below: self.nodes - 1,
            text: self.text,
            shared: self.memory() - self.copy,
        }
    }

    /// Measure an already-built descriptor iteratively, so measuring a
    /// hostile tree cannot itself overflow the stack.
    fn measure(desc: &FieldDesc) -> Self {
        let mut m = Self {
            height: 0,
            nodes: 0,
            text: 0,
            copy: clone_bytes(desc),
        };
        // (node, edge-depth-from-root); the root sits at depth 0.
        let mut stack = vec![(desc, 0u32)];
        while let Some((d, lvl)) = stack.pop() {
            m.nodes = m.nodes.saturating_add(1);
            m.height = m.height.max(lvl);
            let (id, members): (&str, &[(String, FieldDesc)]) = match d {
                FieldDesc::Structure { struct_id, fields }
                | FieldDesc::StructureArray { struct_id, fields } => (struct_id, fields),
                FieldDesc::Union {
                    struct_id,
                    variants,
                }
                | FieldDesc::UnionArray {
                    struct_id,
                    variants,
                } => (struct_id, variants),
                _ => continue,
            };
            m.text += id.len();
            for (name, c) in members {
                m.text += name.len();
                stack.push((c, lvl + 1));
            }
        }
        m
    }
}

/// Heap memory a clone of `desc` allocates: a structure shares its members, a
/// union copies them.
fn clone_bytes(desc: &FieldDesc) -> usize {
    match desc {
        FieldDesc::Structure { struct_id, .. } | FieldDesc::StructureArray { struct_id, .. } => {
            struct_id.len()
        }
        FieldDesc::Union {
            struct_id,
            variants,
        }
        | FieldDesc::UnionArray {
            struct_id,
            variants,
        } => variants.iter().fold(struct_id.len(), |sum, (name, c)| {
            sum + MEMBER_BYTES + name.len() + clone_bytes(c)
        }),
        _ => 0,
    }
}

/// The measurements of a descriptor being decoded, summed over the whole of
/// it as each node arrives. The decode enforces the `MAX_FIELD_*` limits on
/// the sum, so they hold by construction on every descriptor the decoder
/// returns — including one spliced in from the cache, which the
/// recursion-`depth` guard never saw.
#[derive(Default)]
struct TreeTotal {
    /// Edges from the root down to the node being decoded.
    level: u32,
    height: u32,
    /// Nodes other than the root.
    below: u32,
    text: usize,
    /// Of [`TreeMetrics::memory`], what a type-cache slot already holds.
    shared: usize,
}

impl TreeTotal {
    /// Go down to the `n` members of a composite.
    fn enter(&mut self, struct_id: &str, n: usize) -> Result<(), DecodeError> {
        self.text += struct_id.len();
        self.level += 1;
        if n > 0 {
            self.height = self.height.max(self.level);
        }
        self.check()
    }

    fn leave(&mut self) {
        self.level -= 1;
    }

    fn member(&mut self, name: &str) -> Result<(), DecodeError> {
        self.below += 1;
        self.text += name.len();
        self.check()
    }

    /// Splice in a descriptor that has a total of its own, as the node being
    /// decoded. An exponential `0xFE` expansion is refused here, at the first
    /// reference that breaches a limit.
    fn add(&mut self, own: &Self) -> Result<(), DecodeError> {
        self.height = self.height.max(self.level + own.height);
        self.below += own.below;
        self.text += own.text;
        self.shared += own.shared;
        self.check()
    }

    #[inline]
    fn check(&self) -> Result<(), DecodeError> {
        if self.below < MAX_FIELD_NODES
            && self.text <= MAX_FIELD_TEXT
            && self.height <= MAX_FIELD_DEPTH
        {
            return Ok(());
        }
        Err(self.refusal())
    }

    #[cold]
    fn refusal(&self) -> DecodeError {
        if self.below >= MAX_FIELD_NODES {
            decode_err!(
                "FieldDesc node count exceeds MAX_FIELD_NODES ({MAX_FIELD_NODES}) — type-cache expansion too large"
            )
        } else if self.text > MAX_FIELD_TEXT {
            decode_err!("FieldDesc names and ids exceed MAX_FIELD_TEXT ({MAX_FIELD_TEXT}) bytes")
        } else {
            decode_err!(
                "FieldDesc nesting exceeds MAX_FIELD_DEPTH ({MAX_FIELD_DEPTH}) after type-cache expansion"
            )
        }
    }
}

/// Policy for the EPICS base pvData / pvAccessCPP bounded-string descriptor
/// tag (`0x83`). pvxs never emits this tag and faults on a bounded/fixed
/// descriptor (`dataencode.cpp:120-123,186-206`); EPICS base pvAccessCPP
/// serializes a `BoundedString` as `0x83` + `writeSize(maxLength)` and reads
/// it back into a `BoundedString` whose value is a normal string with a
/// maximum length (`FieldCreateFactory.cpp:201-206,1512-1523`). The two
/// dialects disagree on the wire, so the inbound decode rule is made explicit
/// rather than hard-coded.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum BoundedStringPolicy {
    /// Broad pvAccessCPP interop (default): decode `0x83` + size as plain
    /// `String` introspection, dropping the bound, so GET/MONITOR/PUT work
    /// against a Base pvAccessCPP server. There is no `FieldDesc` variant that
    /// carries a bound, so re-encoding the decoded field emits the plain
    /// string tag (`0x60`) — a descriptor relayed toward a pvxs peer is
    /// normalized by construction.
    #[default]
    Interop,
    /// Strict pvxs conformance: reject `0x83` as an invalid type code (the
    /// pre-interop behavior). pvxs peers never emit it, so this only matters
    /// when asserting that a stream is pvxs-pure.
    StrictPvxs,
}

/// Decode a top-level `FieldDesc` (`name` + type description).
pub fn decode_field_desc(
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
) -> Result<(String, FieldDesc), DecodeError> {
    decode_field_desc_cached(cur, order, &mut TypeCache::new())
}

/// Variant of [`decode_field_desc`] threading a stream-scoped
/// [`TypeCache`] for 0xFD/0xFE marker support.
pub fn decode_field_desc_cached(
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
) -> Result<(String, FieldDesc), DecodeError> {
    cache.open(cur.get_ref().len());
    let name = decode_string(cur, order)?.unwrap_or_default();
    let policy = BoundedStringPolicy::Interop;
    let desc =
        decode_type_desc_cached_at_depth(cur, order, cache, policy, 0, &mut Default::default())?;
    Ok((name, desc))
}

fn decode_member(
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
    policy: BoundedStringPolicy,
    depth: u32,
    tree: &mut TreeTotal,
) -> Result<(String, FieldDesc), DecodeError> {
    let name = decode_string(cur, order)?.unwrap_or_default();
    tree.member(&name)?;
    let desc = decode_type_desc_cached_at_depth(cur, order, cache, policy, depth, tree)?;
    Ok((name, desc))
}

/// Decode just the type-tag portion of a descriptor (no cache).
pub fn decode_type_desc(
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
) -> Result<FieldDesc, DecodeError> {
    decode_type_desc_cached(cur, order, &mut TypeCache::new())
}

/// Decode a type descriptor honouring 0xFD (define) / 0xFE (lookup)
/// markers against `cache`. Mirrors pvxs `dataencode.cpp::from_wire(buf,
/// descs, cache)`.
///
/// 0xFD: read a u16 key, recursively decode the full descriptor, store
/// in cache, return it. Anywhere a fresh inline descriptor would
/// appear, a peer may insert this prefix to populate the cache.
///
/// 0xFE: read a u16 key, return the cached descriptor, sharing the slot's
/// structure members. If the slot is empty an error is returned.
///
/// 0xFF: NULL — rejected here, because a bare descriptor decode has no
/// value to be absent. Callers that decode a pvxs `Value` (a descriptor
/// that may legitimately be null) use [`decode_type_desc_cached_opt`].
pub fn decode_type_desc_cached(
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
) -> Result<FieldDesc, DecodeError> {
    decode_type_desc_cached_with_policy(cur, order, cache, BoundedStringPolicy::Interop)
}

/// Decode a type descriptor that may be the NULL (`0xFF`) type code, the
/// single owner of pvxs's "absent Value" rule.
///
/// This is pvxs `from_wire_type` (`dataencode.cpp:729-745`): `from_wire(buf,
/// descs, cache)` short-circuits on `TypeCode::Null` (`:79-80`) leaving
/// `descs` empty and **the buffer still good**, and `from_wire_type` then
/// yields `val = Value()` — an invalid/absent Value, not a wire fault. It is
/// the byte pvxs's own `to_wire(Buf&, const FieldDesc*)` emits for a null
/// descriptor (`dataencode.cpp:29-33`).
///
/// `Ok(None)` is that absent Value. Every other tag decodes exactly as
/// [`decode_type_desc_cached`], including `0xFD`/`0xFE` cache markers.
///
/// Callers that then read the value body must skip it when this returns
/// `None` — pvxs's `from_wire_type_value` guards it with
/// `if(buf.good() && val)` (`dataencode.cpp:747-753`).
pub fn decode_type_desc_cached_opt(
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
) -> Result<Option<FieldDesc>, DecodeError> {
    // Peek: a `0xFF` is consumed and reported as the absent Value; anything
    // else (including EOF) falls through to the normal decoder so its error
    // reporting is unchanged.
    let pos = cur.position();
    if cur.get_u8()? == TAG_NULL {
        return Ok(None);
    }
    cur.set_position(pos);
    decode_type_desc_cached(cur, order, cache).map(Some)
}

/// Variant of [`decode_type_desc_cached`] that selects the
/// [`BoundedStringPolicy`] explicitly. The default entry points decode an
/// EPICS base pvAccessCPP `0x83` bounded-string descriptor as a plain
/// `String` ([`BoundedStringPolicy::Interop`]); pass
/// [`BoundedStringPolicy::StrictPvxs`] to reject it instead — the explicit
/// pvxs-strict opt-in.
pub fn decode_type_desc_cached_with_policy(
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
    policy: BoundedStringPolicy,
) -> Result<FieldDesc, DecodeError> {
    cache.open(cur.get_ref().len());
    decode_type_desc_cached_at_depth(cur, order, cache, policy, 0, &mut Default::default())
}

fn decode_type_desc_cached_at_depth(
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
    policy: BoundedStringPolicy,
    depth: u32,
    tree: &mut TreeTotal,
) -> Result<FieldDesc, DecodeError> {
    if depth > MAX_FIELD_DEPTH {
        return Err(decode_err!(
            "FieldDesc nesting exceeds MAX_FIELD_DEPTH ({MAX_FIELD_DEPTH})"
        ));
    }
    let tag = cur.get_u8()?;
    match tag {
        0xFD => {
            // define new cache slot, then full inline descriptor.
            let key = cur.get_u16(order)?;
            let mut own = TreeTotal::default();
            let desc =
                decode_type_desc_cached_at_depth(cur, order, cache, policy, depth + 1, &mut own)?;
            cache.define(key, &desc, &mut own)?;
            tree.add(&own)?;
            Ok(desc)
        }
        0xFE => {
            let key = cur.get_u16(order)?;
            cache.resolve(key, tree)
        }
        TAG_STRUCTURE => {
            decode_structure_body_cached_at_depth(cur, order, cache, policy, depth + 1, tree)
        }
        TAG_UNION => decode_union_body_cached_at_depth(cur, order, cache, policy, depth + 1, tree),
        TAG_STRUCTURE_ARRAY => {
            // pvxs decodes the StructA element through a full recursive
            // `from_wire`, which accepts `0xFD` (FULL_WITH_ID) / `0xFE`
            // (ONLY_ID) type-cache markers in element position — a
            // pvData-family peer (pvAccessCPP/Java, pva2pva) may cache an
            // element struct independently of the array carrying it — then
            // validates the resolved element is a plain Structure
            // (`dataencode.cpp:130-137`: `members[0].code == scalarOf()`).
            // Recurse so a marker resolves, then lift the resolved
            // Structure to its array form. The literal-`0x80` element is
            // the same byte stream (tag + body) decoded by the same arm.
            // Lifting Structure→StructureArray is the same node shape, so
            // `tree` counts the element as this node.
            let elem =
                decode_type_desc_cached_at_depth(cur, order, cache, policy, depth + 1, tree)?;
            match elem {
                FieldDesc::Structure { struct_id, fields } => {
                    Ok(FieldDesc::StructureArray { struct_id, fields })
                }
                other => Err(decode_err!(
                    "structure-array element resolved to a non-structure descriptor ({other:?})"
                )),
            }
        }
        TAG_UNION_ARRAY => {
            // Same as StructA — recurse (accepting `0xFD`/`0xFE` cache
            // markers), then require the resolved element to be a plain
            // Union.
            let elem =
                decode_type_desc_cached_at_depth(cur, order, cache, policy, depth + 1, tree)?;
            match elem {
                FieldDesc::Union {
                    struct_id,
                    variants,
                } => Ok(FieldDesc::UnionArray {
                    struct_id,
                    variants,
                }),
                other => Err(decode_err!(
                    "union-array element resolved to a non-union descriptor ({other:?})"
                )),
            }
        }
        TAG_VARIANT => Ok(FieldDesc::Variant),
        TAG_VARIANT_ARRAY => Ok(FieldDesc::VariantArray),
        // EPICS base pvData/pvAccessCPP serializes a `BoundedString` as the
        // `0x83` tag followed by `writeSize(maxLength)` and deserializes it
        // back into a `BoundedString` whose value is a normal string with a
        // maximum length (`FieldCreateFactory.cpp:201-206,1512-1523`). pvxs
        // never emits `0x83` and faults on a bounded/fixed descriptor
        // (`dataencode.cpp:120-123,186-206`). The two dialects disagree, so
        // the rule is policy-driven (see `BoundedStringPolicy`).
        TAG_BOUNDED_STRING => match policy {
            // Interop: consume the size and surface the field as a plain
            // `String`. The bound is dropped — pvData treats a bounded
            // string's value as a normal string, and no `FieldDesc` variant
            // carries a bound, so re-encoding emits the plain `0x60` string
            // tag (normalized toward pvxs by construction).
            BoundedStringPolicy::Interop => {
                decode_size_nonnull(cur, order, "bounded string size")?;
                Ok(FieldDesc::Scalar(ScalarType::String))
            }
            // Strict pvxs: reject the tag (also rejects the legacy Rust-only
            // `0x83` that pre-interop builds emitted).
            BoundedStringPolicy::StrictPvxs => Err(decode_err!(
                "bounded string descriptor (0x{TAG_BOUNDED_STRING:02X}) is not a pvxs type code"
            )),
        },
        b if b & 0x08 != 0 => {
            let scalar = ScalarType::from_array_type_code(b)
                .ok_or_else(|| decode_err!("unknown scalar array tag 0x{b:02X}"))?;
            Ok(FieldDesc::ScalarArray(scalar))
        }
        b => {
            let scalar = ScalarType::from_type_code(b)
                .ok_or_else(|| decode_err!("unknown type tag 0x{b:02X}"))?;
            Ok(FieldDesc::Scalar(scalar))
        }
    }
}

// Decode a struct body (id + field count + fields) into the *scalar*
// `FieldDesc::Structure`. The array form (`StructA`, `0x88`) is produced by
// its arm in [`decode_type_desc_cached_at_depth`], which decodes the
// element through the recursive descriptor path (so `0xFD`/`0xFE` cache
// markers resolve) and lifts the resulting Structure to `StructureArray` —
// so this decoder never needs to know whether it sits under an array.
fn decode_structure_body_cached_at_depth(
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
    policy: BoundedStringPolicy,
    depth: u32,
    tree: &mut TreeTotal,
) -> Result<FieldDesc, DecodeError> {
    let struct_id = decode_string(cur, order)?.unwrap_or_default();
    let n = decode_size_nonnull(cur, order, "structure field count")? as usize;
    tree.enter(&struct_id, n)?;
    let fields = decode_members(n, || decode_member(cur, order, cache, policy, depth, tree))?;
    tree.leave();
    Ok(FieldDesc::Structure { struct_id, fields })
}

/// Most members a composite is given room for before they are read.
const MEMBERS_AT_ONCE: usize = 64;

/// The `n` members of a composite, each from `read`. A list of the usual
/// length is allocated once, at that length.
fn decode_members<L: FromIterator<(String, FieldDesc)>>(
    n: usize,
    mut read: impl FnMut() -> Result<(String, FieldDesc), DecodeError>,
) -> Result<L, DecodeError> {
    if n > MEMBERS_AT_ONCE {
        let mut members = Vec::new();
        for _ in 0..n {
            room_for_next(&mut members, n);
            members.push(read()?);
        }
        return Ok(members.into_iter().collect());
    }
    // A map of a range has a length `collect` relies on, a `Result` has not:
    // after an error the rest of the list, which is dropped, is filled up.
    let mut outcome = Ok(());
    let list = (0..n)
        .map(|_| {
            if outcome.is_ok() {
                match read() {
                    Ok(member) => return member,
                    Err(e) => outcome = Err(e),
                }
            }
            (String::new(), FieldDesc::Variant)
        })
        .collect();
    outcome.map(|()| list)
}

// Union twin of [`decode_structure_body_cached_at_depth`] — decodes into
// the scalar `FieldDesc::Union`; `UnionA` is lifted by the array arm.
fn decode_union_body_cached_at_depth(
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
    policy: BoundedStringPolicy,
    depth: u32,
    tree: &mut TreeTotal,
) -> Result<FieldDesc, DecodeError> {
    let struct_id = decode_string(cur, order)?.unwrap_or_default();
    let n = decode_size_nonnull(cur, order, "union variant count")? as usize;
    tree.enter(&struct_id, n)?;
    let variants = decode_members(n, || decode_member(cur, order, cache, policy, depth, tree))?;
    tree.leave();
    Ok(FieldDesc::Union {
        struct_id,
        variants,
    })
}

// ── ScalarValue encode/decode ────────────────────────────────────────────

pub fn encode_scalar_value(v: &ScalarValue, order: ByteOrder, out: &mut Vec<u8>) {
    match v {
        ScalarValue::Boolean(b) => out.put_u8(if *b { 1 } else { 0 }),
        ScalarValue::Byte(x) => out.put_i8(*x),
        ScalarValue::UByte(x) => out.put_u8(*x),
        ScalarValue::Short(x) => out.put_i16(*x, order),
        ScalarValue::UShort(x) => out.put_u16(*x, order),
        ScalarValue::Int(x) => out.put_i32(*x, order),
        ScalarValue::UInt(x) => out.put_u32(*x, order),
        ScalarValue::Long(x) => out.put_i64(*x, order),
        ScalarValue::ULong(x) => out.put_u64(*x, order),
        ScalarValue::Float(x) => out.put_f32(*x, order),
        ScalarValue::Double(x) => out.put_f64(*x, order),
        ScalarValue::String(s) => encode_string_bytes_into(s.as_bytes(), order, out),
    }
}

pub fn decode_scalar_value(
    st: ScalarType,
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
) -> Result<ScalarValue, DecodeError> {
    Ok(match st {
        ScalarType::Boolean => ScalarValue::Boolean(cur.get_u8()? != 0),
        ScalarType::Byte => ScalarValue::Byte(cur.get_i8()?),
        ScalarType::UByte => ScalarValue::UByte(cur.get_u8()?),
        ScalarType::Short => ScalarValue::Short(cur.get_i16(order)?),
        ScalarType::UShort => ScalarValue::UShort(cur.get_u16(order)?),
        ScalarType::Int => ScalarValue::Int(cur.get_i32(order)?),
        ScalarType::UInt => ScalarValue::UInt(cur.get_u32(order)?),
        ScalarType::Long => ScalarValue::Long(cur.get_i64(order)?),
        ScalarType::ULong => ScalarValue::ULong(cur.get_u64(order)?),
        ScalarType::Float => ScalarValue::Float(cur.get_f32(order)?),
        ScalarType::Double => ScalarValue::Double(cur.get_f64(order)?),
        ScalarType::String => {
            ScalarValue::String(decode_string_value(cur, order)?.unwrap_or_default())
        }
    })
}

// ── PvField encode/decode (full value; descriptor-driven) ────────────────

/// A value that neither is of the type it was to be encoded as nor converts
/// to it. The text names the declared type, what was found and the field.
#[derive(Clone, PartialEq, Eq)]
pub struct EncodeError(Box<Refusal>);

#[derive(Clone, PartialEq, Eq)]
struct Refusal {
    path: String,
    reason: String,
}

impl EncodeError {
    #[cold]
    fn unconverted(desc: &FieldDesc, value: &PvField) -> Self {
        // A structure's text goes on with its members.
        let line = |d: &FieldDesc| d.to_string().lines().next().unwrap_or_default().to_owned();
        let to = line(desc);
        let held = match value {
            PvField::Variant(any) if any.value != PvField::Null => any.value_type().ok(),
            _ => None,
        };
        let reason = match (super::value_goes_as(value, &FieldDesc::Variant), held) {
            (Ok(()), Some(d)) => format!("Unable to assign {to} with {}", line(&d)),
            (Err(e), _) if matches!(value, PvField::Variant(_)) => {
                format!("Unable to assign {to} with any: {e}")
            }
            _ => format!("Unable to assign {to} with {}", line(&value.descriptor())),
        };
        Self::at_root(reason)
    }

    #[cold]
    fn unknown_member(desc_fields: &[(String, FieldDesc)], s: &PvStructure) -> Self {
        let mut pairing = Pairing::default();
        let name = (0..s.fields.len())
            .find(|&i| pairing.find(&s.fields, i, desc_fields).is_none())
            .map_or("", |i| &s.fields[i].0);
        Self::at_root(format!("Unable to assign: the type has no field '{name}'"))
    }

    fn at_root(reason: String) -> Self {
        let path = String::new();
        Self(Box::new(Refusal { path, reason }))
    }

    /// The same refusal, seen from the value that holds this one at `step`.
    #[cold]
    pub(crate) fn within(mut self, step: &str) -> Self {
        let path = &mut self.0.path;
        if !path.is_empty() && !path.starts_with(['[', '-']) {
            path.insert(0, '.');
        }
        path.insert_str(0, step);
        self
    }
}

impl std::fmt::Display for EncodeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0.reason)?;
        match &*self.0.path {
            "" => Ok(()),
            path => write!(f, " in field '{path}'"),
        }
    }
}

impl std::fmt::Debug for EncodeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "EncodeError({:?})", self.to_string())
    }
}

impl std::error::Error for EncodeError {}

/// Append the value bytes of `value` as a value of type `desc`.
///
/// A field of another type goes out as what a put of it into a `desc` field
/// stores (pvxs `Value::copyIn`), a member `value` lacks at its type's
/// default, and a union that selects nothing or an `any` that holds nothing
/// as null. An `any` goes out as a value of the type it declares or, without
/// one, of its value's own ([`PvField::wire_descriptor`]). A field that does
/// not convert or has no type, and a member `desc` does not have, is an
/// `Err`, and `out` is as it was.
pub fn encode_pv_field(
    value: &PvField,
    desc: &FieldDesc,
    order: ByteOrder,
    out: &mut Vec<u8>,
) -> Result<(), EncodeError> {
    let start = out.len();
    write_value(value, desc, order, out).inspect_err(|_| out.truncate(start))
}

fn write_value(
    value: &PvField,
    desc: &FieldDesc,
    order: ByteOrder,
    out: &mut Vec<u8>,
) -> Result<(), EncodeError> {
    match (desc, value) {
        (FieldDesc::Scalar(st), PvField::Scalar(sv)) if sv.scalar_type() == *st => {
            encode_scalar_value(sv, order, out);
        }
        (FieldDesc::ScalarArray(st), PvField::ScalarArrayTyped(arr))
            if arr.scalar_type() == *st =>
        {
            encode_size_into(arr.len() as u32, order, out);
            encode_typed_scalar_array(arr, order, out);
        }
        (FieldDesc::ScalarArray(st), PvField::ScalarArray(items))
            if items.iter().all(|v| v.scalar_type() == *st) =>
        {
            encode_size_into(items.len() as u32, order, out);
            for sv in items {
                encode_scalar_value(sv, order, out);
            }
        }
        (FieldDesc::Structure { fields, .. }, PvField::Structure(s)) => {
            write_members(s, fields, order, out)?;
        }
        (FieldDesc::StructureArray { fields, .. }, PvField::StructureArray(items)) => {
            encode_size_into(items.len() as u32, order, out);
            // A presence byte before each element (pvxs
            // dataencode.cpp:354-365).
            for (i, s) in items.iter().enumerate() {
                match s {
                    None => out.put_u8(0x00),
                    Some(s) => {
                        out.put_u8(0x01);
                        write_members(s, fields, order, out)
                            .map_err(|e| e.within(&format!("[{i}]")))?;
                    }
                }
            }
        }
        (
            FieldDesc::Union { variants, .. },
            PvField::Union {
                selector,
                variant_name,
                value: held,
            },
        ) => match selected(variants, *selector, variant_name, held) {
            Selected::Null => out.put_u8(0xFF),
            Selected::Member(i, name, member) => {
                encode_size_into(i, order, out);
                write_value(held, member, order, out)
                    .map_err(|e| e.within(&format!("->{name}")))?;
            }
            Selected::Unclear => write_converted(value, desc, order, out)?,
        },
        (
            FieldDesc::UnionArray {
                struct_id,
                variants,
            },
            PvField::UnionArray(items),
        ) => {
            encode_size_into(items.len() as u32, order, out);
            for (i, it) in items.iter().enumerate() {
                let Some(it) = it else {
                    out.put_u8(0x00);
                    continue;
                };
                match selected(variants, it.selector, &it.variant_name, &it.value) {
                    // An absent element: pvxs's decoder has no present null
                    // (`dataencode.cpp:368-379`, `:635-637`).
                    Selected::Null => out.put_u8(0x00),
                    Selected::Member(at, name, member) => {
                        out.put_u8(0x01);
                        encode_size_into(at, order, out);
                        write_value(&it.value, member, order, out)
                            .map_err(|e| e.within(&format!("[{i}]->{name}")))?;
                    }
                    Selected::Unclear => {
                        let one = FieldDesc::Union {
                            struct_id: struct_id.clone(),
                            variants: variants.clone(),
                        };
                        let it = PvField::Union {
                            selector: it.selector,
                            variant_name: it.variant_name.clone(),
                            value: Box::new(it.value.clone()),
                        };
                        out.put_u8(0x01);
                        write_converted(&it, &one, order, out)
                            .map_err(|e| e.within(&format!("[{i}]")))?;
                    }
                }
            }
        }
        (FieldDesc::Variant, PvField::Variant(any)) => match type_sent(any)? {
            None => out.put_u8(0xFF),
            Some(d) => {
                encode_type_desc(&d, order, out);
                write_value(&any.value, &d, order, out)?;
            }
        },
        (FieldDesc::VariantArray, PvField::VariantArray(items)) => {
            encode_size_into(items.len() as u32, order, out);
            for (i, it) in items.iter().enumerate() {
                // As in a union array, one that holds nothing is absent
                // (`dataencode.cpp:382-394`, `:669-675`).
                let at = |e: EncodeError| e.within(&format!("[{i}]"));
                let d = it.as_ref().map_or(Ok(None), type_sent).map_err(at)?;
                let (Some(any), Some(d)) = (it, d) else {
                    out.put_u8(0x00);
                    continue;
                };
                out.put_u8(0x01);
                encode_type_desc(&d, order, out);
                write_value(&any.value, &d, order, out).map_err(at)?;
            }
        }
        _ => write_converted(value, desc, order, out)?,
    }
    Ok(())
}

/// Write what a put of `value` into a field of type `desc` stores.
#[cold]
fn write_converted(
    value: &PvField,
    desc: &FieldDesc,
    order: ByteOrder,
    out: &mut Vec<u8>,
) -> Result<(), EncodeError> {
    match super::copied_in(desc, None, None, value) {
        Some(Cow::Owned(v)) => write_value(&v, desc, order, out),
        _ => Err(EncodeError::unconverted(desc, value)),
    }
}

enum Selected<'a> {
    /// Holds nothing.
    Null,
    Member(u32, &'a str, &'a FieldDesc),
    /// Past the last member, or named after another than it selects and not
    /// of the selected one's type.
    Unclear,
}

fn selected<'a>(
    variants: &'a [(String, FieldDesc)],
    selector: i32,
    name: &str,
    held: &PvField,
) -> Selected<'a> {
    let Ok(i) = u32::try_from(selector) else {
        return Selected::Null;
    };
    match (variants.get(i as usize), held) {
        (Some((n, d @ FieldDesc::Variant)), PvField::Null) => Selected::Member(i, n, d),
        (_, PvField::Null) => Selected::Null,
        (Some((n, d)), _)
            if name == n || name.is_empty() || super::value_goes_as(held, d).is_ok() =>
        {
            Selected::Member(i, n, d)
        }
        _ => Selected::Unclear,
    }
}

/// The type what an `any` holds goes out as, `None` when it holds nothing.
fn type_sent(any: &VariantValue) -> Result<Option<Cow<'_, FieldDesc>>, EncodeError> {
    if matches!(any.value, PvField::Null) {
        return Ok(None);
    }
    any.value_type().map(Some).map_err(|_| {
        let given = PvField::Variant(Box::new(any.clone()));
        EncodeError::unconverted(&FieldDesc::Variant, &given)
    })
}

/// The members of `s` as `fields` declares them.
fn write_members(
    s: &PvStructure,
    fields: &[(String, FieldDesc)],
    order: ByteOrder,
    out: &mut Vec<u8>,
) -> Result<(), EncodeError> {
    let mut paired = 0;
    for ((name, child_desc), (held, value)) in fields.iter().zip(&s.fields) {
        if name != held {
            break;
        }
        write_value(value, child_desc, order, out).map_err(|e| e.within(name))?;
        paired += 1;
    }
    let mut pairing = Pairing::default();
    for (i, (name, child_desc)) in fields.iter().enumerate().skip(paired) {
        match pairing.find(fields, i, &s.fields) {
            Some(at) => {
                paired += 1;
                write_value(&s.fields[at].1, child_desc, order, out).map_err(|e| e.within(name))?;
            }
            None => write_value(&default_value_for(child_desc), child_desc, order, out)?,
        }
    }
    if paired < s.fields.len() {
        return Err(EncodeError::unknown_member(fields, s));
    }
    Ok(())
}

/// Canonicalize a *selection* bitset (e.g. the output of
/// [`crate::pv_request::request_to_mask`]) into a wire *changed*-bitset,
/// mirroring pvxs `to_wire_valid` (`src/dataencode.cpp:414-439`).
///
/// **pvxs's changed-bitset is a set of LEAF bits.** `to_wire_valid` sets
/// wire bit `b` iff `store[b].valid && mask[b]`, and `Value::mark`
/// (`src/data.cpp:256-270`) sets `valid` on the *assigned* field and then
/// walks only `store->top->enclosing` (Union / StructArray nesting) — it
/// never touches a parent structure's `parent_index`. So assigning a leaf
/// never makes its enclosing structure's bit valid, and the
/// `bit += desc[bit].size()` skip in `to_wire_valid` only ever fires for a
/// structure a source explicitly marked. pvxs's own serialization
/// regression pins this: `test/testxcode.cpp:111-116` assigns
/// `timeStamp.nanoseconds` + `alarm.message` on an `NTScalar<UInt32>` and
/// expects the 2-byte BitMask `"\x02 \x01"` = bits `{5, 8}` — the two
/// leaves, with no `alarm` (2), no `timeStamp` (6) and no root (0) bit.
///
/// Hence: emit exactly the selected LEAF bits. Structure bits — including
/// the root's — are never emitted. A structure bit in a *selection* mask is
/// a PERMISSION bit, not a select-whole-subtree bit: `request2mask`
/// (`src/pvrequest.cpp:33-40`) sets the matched structure's bit for a
/// nested request such as `field(alarm.status)` while selecting only the
/// named leaf. The whole-subtree case is carried by the selection itself —
/// `request2mask`'s `crdesc->mlookup.empty()` branch (`pvrequest.cpp:41-46`)
/// sets every descendant bit for a bare `field(alarm)`, so its leaves are
/// already in `selection` and land in the result individually.
///
/// Consequences, all matching pvxs:
///
/// * `field(alarm.status)` → `{alarm.status}`, one `int32` of payload —
///   `alarm.severity` / `alarm.message` are NOT shipped.
/// * `field(alarm)` → `{alarm.severity, alarm.status, alarm.message}`.
/// * wildcard on an NTScalar → `{1,3,4,5,7,8,9}`.
///
/// The encoder/decoder still honour a set structure bit as "whole subtree"
/// (`from_wire_valid` does too), so decoding a peer's parent-compressed
/// bitset keeps working; this function simply never *produces* one.
pub fn canonical_changed_bitset(
    desc: &FieldDesc,
    selection: &crate::proto::BitSet,
) -> crate::proto::BitSet {
    fn walk(
        desc: &FieldDesc,
        bit_offset: usize,
        selection: &crate::proto::BitSet,
        out: &mut crate::proto::BitSet,
    ) {
        match desc {
            FieldDesc::Structure { fields, .. } => {
                // Never emit the structure's own bit — pvxs's `Value::mark`
                // cannot set it (data.cpp:256-270). Recurse; the selected
                // leaves below carry the update.
                let mut child_bit = bit_offset + 1;
                for (_, child) in fields {
                    walk(child, child_bit, selection, out);
                    child_bit += child.total_bits();
                }
            }
            _ => {
                if selection.get(bit_offset) {
                    out.set(bit_offset);
                }
            }
        }
    }

    let mut out = crate::proto::BitSet::new();
    walk(desc, 0, selection, &mut out);
    out
}

/// build a wire *selection* bitset that marks every bit
/// under each field path in `marked_paths`.
///
/// Paths are dot-separated and relative to the root structure — for a
/// QSRV group monitor they are the triggered target members'
/// `field_name` paths. Marking a node sets its entire subtree, which
/// reproduces pvxs's *assigned-not-changed* semantics
/// (`groupsource.cpp:328-346` marks each `+trigger` target whether or not
/// its value changed since the last post). The port has no
/// value-diffing counterpart — pvxs never reconstructs a marked set by
/// comparing consecutive values.
///
/// The result is a *selection* mask in the same sense as
/// [`request_to_mask`](crate::pv_request::request_to_mask): the caller
/// intersects it with the request mask and runs it through
/// [`canonical_changed_bitset`] before encoding.
///
/// Bit numbering matches the rest of this module (pvData §5.4): root is
/// bit 0, fields depth-first in declaration order.
///
/// Each path is resolved to its bit span (`FieldDesc::bit_span_for_path`)
/// and the span set: work proportional to the marked paths, not to the
/// descriptor — this runs on every monitor post. A path that names no field
/// marks nothing, and so does the empty path: the root is not a markable
/// node (only its leaves ever reach the wire).
pub fn marked_changed_bitset(desc: &FieldDesc, marked_paths: &[String]) -> crate::proto::BitSet {
    let mut out = crate::proto::BitSet::new();
    for path in marked_paths {
        if path.is_empty() {
            continue;
        }
        if let Some((start, end)) = desc.bit_span_for_path(path) {
            for bit in start..end {
                out.set(bit);
            }
        }
    }
    out
}

/// The wire changed-bitset a `marked_paths` post actually frames: the
/// marked subtrees intersected with the request `mask`, canonicalized to
/// leaf bits ([`canonical_changed_bitset`]).
///
/// **Single owner for both the enqueue gate and the wire.** pvxs decides
/// whether a post is `real` with `testmask` (`pvrequest.cpp:73-92`), which
/// scans `store[idx].valid && mask[idx]` — and only *leaves* ever carry
/// `valid` (`Value::mark`, `data.cpp:256-270`), so its gate ranges over
/// exactly the bits `to_wire_valid` would emit. Computing the gate from the
/// raw [`marked_changed_bitset`] instead would test STRUCTURE bits too: a
/// request such as `field(timeStamp.bogus)` yields a mask holding the
/// `timeStamp` structure bit and no leaf under it (`request2mask`
/// `pvrequest.cpp:33-40` sets the matched structure's bit; the non-existent
/// child selects nothing), so a `timeStamp` post would pass a structure-bit
/// gate and then frame an EMPTY changed-bitset — full-rate empty MONITOR
/// DATA where pvxs posts nothing at all.
///
/// So: gate on `!result.is_empty()`, frame `result`. One computation, so the
/// two can never disagree.
pub fn marked_wire_changed_bitset(
    desc: &FieldDesc,
    marked_paths: &[String],
    mask: &crate::proto::BitSet,
) -> crate::proto::BitSet {
    let target = marked_changed_bitset(desc, marked_paths);
    let mut selected = crate::proto::BitSet::new();
    for bit in target.iter() {
        if mask.get(bit) {
            selected.set(bit);
        }
    }
    canonical_changed_bitset(desc, &selected)
}

/// [`marked_wire_changed_bitset`] for marks given as a changed bitset in
/// `desc`'s numbering instead of as paths: a set node marks its whole
/// subtree and the root bit marks nothing. Equal to
/// `marked_wire_changed_bitset(desc, &changed_bitset_paths(desc, marks), mask)`,
/// walking only the subtrees that hold a mark.
pub fn marked_bits_wire_changed_bitset(
    desc: &FieldDesc,
    marks: &crate::proto::BitSet,
    mask: &crate::proto::BitSet,
) -> crate::proto::BitSet {
    fn walk(
        desc: &FieldDesc,
        bit_offset: usize,
        covered: bool,
        marks: &crate::proto::BitSet,
        mask: &crate::proto::BitSet,
        out: &mut crate::proto::BitSet,
    ) {
        match desc {
            FieldDesc::Structure { fields, .. } => {
                let mut child_bit = bit_offset + 1;
                for (_, child) in fields {
                    let span = child.total_bits();
                    if covered || marks.any_in(child_bit..child_bit + span) {
                        let covered = covered || marks.get(child_bit);
                        walk(child, child_bit, covered, marks, mask, out);
                    }
                    child_bit += span;
                }
            }
            _ => {
                if covered && mask.get(bit_offset) {
                    out.set(bit_offset);
                }
            }
        }
    }
    let mut out = crate::proto::BitSet::new();
    walk(desc, 0, false, marks, mask, &mut out);
    out
}

/// Inverse of [`marked_changed_bitset`]: collect the dot-separated field
/// paths whose bit is set in `changed`, respecting pvData parent-bit
/// compression — a node whose OWN bit is set yields that node's path and
/// its subtree is not descended (matching how `marked_changed_bitset`
/// expands a marked parent path back into the whole subtree). The walk's
/// bit numbering and `total_bits` stride are those of
/// `FieldDesc::bit_span_for_path`, which `marked_changed_bitset` resolves
/// through, so the round trip
/// `marked_changed_bitset(desc, &changed_bitset_paths(desc, &bs))`
/// reproduces any node-aligned `bs`.
///
/// The root bit (0) carries no path and is NOT emitted: a set root bit
/// denotes "the whole structure changed", which the caller represents as
/// `marked == None` (full request mask) rather than an empty path list.
/// Used by the PVA gateway to forward the upstream monitor's real changed
/// leaves downstream (pva2pva `p2pApp/moncache.cpp:142,187` copy the
/// upstream `changedBitSet` verbatim) instead of a synthesised full mask.
///
/// Only subtrees holding a set bit are visited, and a path is allocated only
/// for a node returned, so the cost follows the bits set, not the fields.
pub fn changed_bitset_paths(desc: &FieldDesc, changed: &crate::proto::BitSet) -> Vec<String> {
    fn walk(
        desc: &FieldDesc,
        bit_offset: usize,
        path: &mut String,
        changed: &crate::proto::BitSet,
        out: &mut Vec<String>,
    ) {
        let FieldDesc::Structure { fields, .. } = desc else {
            return;
        };
        let mut child_bit = bit_offset + 1;
        for (name, child) in fields {
            let span = child.total_bits();
            if changed.any_in(child_bit..child_bit + span) {
                let len = path.len();
                if len != 0 {
                    path.push('.');
                }
                path.push_str(name);
                // A node whose own bit is set contributes its whole subtree;
                // emit its path and stop descending (parent-bit compression).
                if changed.get(child_bit) {
                    out.push(path.clone());
                } else {
                    walk(child, child_bit, path, changed, out);
                }
                path.truncate(len);
            }
            child_bit += span;
        }
    }
    let mut out = Vec::new();
    walk(desc, 0, &mut String::new(), changed, &mut out);
    out
}

/// Append the value bytes of the fields of `value` that `bitset` marks, as
/// pvxs `to_wire_valid(buf, value)`; each goes out, or is refused, as
/// [`encode_pv_field`] has it.
///
/// pvData spec §5.4 bit numbering: the root structure is bit 0, then
/// nested fields are numbered depth-first in declaration order.
///
/// A COMPOUND (structure) node whose OWN bit is set means the *entire*
/// subtree changed — pvxs `BitSet` compresses "all descendants set" into
/// the parent bit, so when the own bit is set we emit every descendant
/// leaf regardless of whether its individual bit is set. When only some
/// descendant bits are set we recurse per-child. A subtree with neither
/// the own bit nor any descendant bit set produces *no bytes*.
pub fn encode_pv_field_with_bitset(
    value: &PvField,
    desc: &FieldDesc,
    bitset: &crate::proto::BitSet,
    bit_offset: usize,
    order: ByteOrder,
    out: &mut Vec<u8>,
) -> Result<(), EncodeError> {
    if !bitset.any_in(bit_offset..bit_offset + desc.total_bits()) {
        return Ok(());
    }
    let start = out.len();
    write_marked(value, desc, bitset, bit_offset, order, out).inspect_err(|_| out.truncate(start))
}

/// [`encode_pv_field_with_bitset`] for a subtree with some bit set. A member
/// is looked up only once its own span tests set, as pvxs `to_wire_valid`
/// touches storage only at valid bits.
fn write_marked(
    value: &PvField,
    desc: &FieldDesc,
    bitset: &crate::proto::BitSet,
    bit_offset: usize,
    order: ByteOrder,
    out: &mut Vec<u8>,
) -> Result<(), EncodeError> {
    let fields = match desc {
        FieldDesc::Structure { fields, .. } if !bitset.get(bit_offset) => fields,
        _ => return write_value(value, desc, order, out),
    };
    let PvField::Structure(s) = value else {
        return match super::copied_in(desc, None, None, value) {
            Some(Cow::Owned(v)) => write_marked(&v, desc, bitset, bit_offset, order, out),
            _ => Err(EncodeError::unconverted(desc, value)),
        };
    };
    let mut child_bit = bit_offset + 1;
    let mut pairing = Pairing::default();
    for (i, (name, child_desc)) in fields.iter().enumerate() {
        let span = child_desc.total_bits();
        if bitset.any_in(child_bit..child_bit + span) {
            match pairing.find(fields, i, &s.fields) {
                Some(at) => {
                    write_marked(&s.fields[at].1, child_desc, bitset, child_bit, order, out)
                        .map_err(|e| e.within(name))?;
                }
                None => write_marked(
                    &default_value_for(child_desc),
                    child_desc,
                    bitset,
                    child_bit,
                    order,
                    out,
                )?,
            }
        }
        child_bit += span;
    }
    Ok(())
}

/// Decode a `PvField` matching `desc`, consulting `bitset` to know which
/// fields are actually present on the wire.
///
/// pvxs / pvData encode only the fields whose bit (or whose descendants'
/// bits) is set; the rest are omitted entirely. Callers that want
/// "everything is present" semantics can pass a fully-set bitset of size
/// `desc.total_bits()`.
///
/// `bit_offset` is the bit position assigned to `desc` in the parent's
/// bitset numbering scheme — pvData spec §5.4 depth-first.
///
/// Holds the value to a server's memory ceiling: what a client received goes
/// through [`decode_pv_field_with_bitset_cached`] and a
/// [`TypeCache::without_ceiling`].
pub fn decode_pv_field_with_bitset(
    desc: &FieldDesc,
    bitset: &crate::proto::BitSet,
    bit_offset: usize,
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
) -> Result<PvField, DecodeError> {
    decode_pv_field_with_bitset_cached(desc, bitset, bit_offset, cur, order, &mut TypeCache::new())
}

/// Like [`decode_pv_field_with_bitset`] but threads `cache` through leaf
/// decodes so that 0xFD/0xFE markers inside Variant/VariantArray payloads
/// resolve against the connection-scope cache.
pub fn decode_pv_field_with_bitset_cached(
    desc: &FieldDesc,
    bitset: &crate::proto::BitSet,
    bit_offset: usize,
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
) -> Result<PvField, DecodeError> {
    cache.open(cur.get_ref().len());
    decode_marked(desc, bitset, bit_offset, cur, order, cache)
}

/// `desc` is the type the op agreed on at INIT, so its one instance, bounded
/// by the `MAX_FIELD_*` limits, is not charged to the message.
fn decode_marked(
    desc: &FieldDesc,
    bitset: &crate::proto::BitSet,
    bit_offset: usize,
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
) -> Result<PvField, DecodeError> {
    match desc {
        FieldDesc::Scalar(_)
        | FieldDesc::ScalarArray(_)
        | FieldDesc::Variant
        | FieldDesc::VariantArray
        | FieldDesc::Union { .. }
        | FieldDesc::UnionArray { .. }
        | FieldDesc::StructureArray { .. } => {
            if bitset.get(bit_offset) {
                decode_pv_field_at_depth(desc, cur, order, cache, 0)
            } else {
                Ok(default_value_for(desc))
            }
        }
        FieldDesc::Structure { struct_id, fields } => {
            if bitset.get(bit_offset) {
                return decode_pv_field_at_depth(desc, cur, order, cache, 0);
            }
            if !bitset.any_in(bit_offset..bit_offset + desc.total_bits()) {
                return Ok(default_value_for(desc));
            }
            let mut s = structure_with_room(struct_id, fields.len());
            let mut child_bit = bit_offset + 1;
            for (name, child) in fields {
                let v = decode_marked(child, bitset, child_bit, cur, order, cache)?;
                s.fields.push((name.clone(), v));
                child_bit += child.total_bits();
            }
            Ok(PvField::Structure(s))
        }
    }
}

/// In-place variant of [`decode_pv_field_with_bitset_cached`]: overwrite
/// exactly the marked fields of `dst`, leaving unmarked slots untouched.
/// The wire cursor consumes the same bytes as the allocating variant.
///
/// `dst` must be shaped like `desc` (a [`default_value_for`] tree or a
/// previous decode against the same descriptor); a shape mismatch falls
/// back to the allocating decoder for that subtree, so the call is total
/// either way.
///
/// This exists for the server PUT hot path: a PUT delta usually marks a
/// couple of leaves of a many-field NT structure, and rebuilding the
/// unmarked remainder per EXEC (`default_value_for` — a full tree of
/// field-name Strings) was ~10% of server CPU under a scalar-PUT load.
/// After this decode, unmarked slots hold values from an earlier EXEC
/// rather than type defaults; both are semantically dead to the
/// `put_delta_checked` contract, which reads marked fields only.
pub fn decode_pv_field_with_bitset_into(
    dst: &mut PvField,
    desc: &FieldDesc,
    bitset: &crate::proto::BitSet,
    bit_offset: usize,
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
) -> Result<(), DecodeError> {
    cache.open(cur.get_ref().len());
    decode_marked_into(dst, desc, bitset, bit_offset, cur, order, cache)
}

fn decode_marked_into(
    dst: &mut PvField,
    desc: &FieldDesc,
    bitset: &crate::proto::BitSet,
    bit_offset: usize,
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
) -> Result<(), DecodeError> {
    match desc {
        FieldDesc::Scalar(_)
        | FieldDesc::ScalarArray(_)
        | FieldDesc::Variant
        | FieldDesc::VariantArray
        | FieldDesc::Union { .. }
        | FieldDesc::UnionArray { .. }
        | FieldDesc::StructureArray { .. } => {
            if bitset.get(bit_offset) {
                *dst = decode_pv_field_at_depth(desc, cur, order, cache, 0)?;
            }
            Ok(())
        }
        FieldDesc::Structure { fields, .. } => {
            if bitset.get(bit_offset) {
                *dst = decode_pv_field_at_depth(desc, cur, order, cache, 0)?;
                return Ok(());
            }
            if !bitset.any_in(bit_offset..bit_offset + desc.total_bits()) {
                return Ok(());
            }
            match dst {
                PvField::Structure(s) if s.fields.len() == fields.len() => {
                    let mut child_bit = bit_offset + 1;
                    for ((_, slot), (_, child_desc)) in s.fields.iter_mut().zip(fields) {
                        decode_marked_into(slot, child_desc, bitset, child_bit, cur, order, cache)?;
                        child_bit += child_desc.total_bits();
                    }
                    Ok(())
                }
                _ => {
                    *dst = decode_marked(desc, bitset, bit_offset, cur, order, cache)?;
                    Ok(())
                }
            }
        }
    }
}

// ── Value-region type-cache marker flattening (reader-task owned) ─────────
//
// Used by the connection reader to rewrite 0xFD/0xFE type-cache markers that
// appear INSIDE `any` (Variant / VariantArray) value payloads — not only in
// the leading FieldDesc region. pvxs resolves these the same way it resolves
// INIT descriptors: through the one connection `rxRegistry`
// (`dataencode.cpp:542` Any branch → `from_wire(buf, *descs, ctxt)`), so a
// peer whose introspection registry assigns ids (e.g. pvAccessCPP) may send
// `0xFD <slot> <desc>` in the value of one frame and `0xFE <slot>` in a
// later frame. The reader walks the value in wire order against the single
// connection cache, inlining every embedded descriptor so the routed frame
// is self-contained and per-op decoders need no shared cache.
//
// The walk is byte-faithful and cheap: scalar arrays (e.g. a multi-MiB
// NTNDArray image) are skipped by cursor arithmetic, never materialized;
// only `any` descriptors are decoded + re-emitted. Verbatim regions are
// copied lazily (copy-on-write), so a frame whose `any` descriptors are all
// inline — every pvxs / epics-rs server emits them inline — produces no
// output and is routed untouched.

/// True iff `desc` contains a `Variant` or `VariantArray` anywhere in its
/// tree — i.e. a value of this type *could* carry an embedded 0xFD/0xFE
/// type-cache marker. The reader gates the value walk on this so plain
/// NTScalar / NTScalarArray frames keep the zero-copy verbatim path.
pub(crate) fn desc_contains_variant(desc: &FieldDesc) -> bool {
    match desc {
        FieldDesc::Variant | FieldDesc::VariantArray => true,
        FieldDesc::Scalar(_) | FieldDesc::ScalarArray(_) => false,
        FieldDesc::Structure { fields, .. } | FieldDesc::StructureArray { fields, .. } => {
            fields.iter().any(|(_, c)| desc_contains_variant(c))
        }
        FieldDesc::Union { variants, .. } | FieldDesc::UnionArray { variants, .. } => {
            variants.iter().any(|(_, c)| desc_contains_variant(c))
        }
    }
}

/// Whether `hit` accepts a byte of `bytes`. It looks at them a block at a time,
/// so that the test compiles to vector instructions.
pub(crate) fn any_byte(bytes: &[u8], hit: impl Fn(u8) -> bool) -> bool {
    let any = |block: &[u8]| block.iter().fold(false, |found, &b| found | hit(b));
    let (blocks, tail) = bytes.as_chunks::<64>();
    blocks.iter().any(|block| any(block)) || any(tail)
}

/// The type descriptor `wire`, which was read as `desc`, written out inline;
/// `None` when it is that already. Only a cache marker, a null or long size
/// and a bounded string are written another way than they were read, and each
/// begins with a byte of its own.
pub(crate) fn spelled_out(desc: &FieldDesc, wire: &[u8], order: ByteOrder) -> Option<Vec<u8>> {
    if !any_byte(wire, |b| b >= 0xFD || b == TAG_BOUNDED_STRING) {
        return None;
    }
    let mut inline = Vec::new();
    encode_type_desc(desc, order, &mut inline);
    (inline != wire).then_some(inline)
}

/// Copy-on-write accumulator for value-region marker flattening. Holds the
/// frame payload and the source position up to which bytes are already
/// accounted for; emits nothing until the first rewrite, then copies the
/// intervening verbatim gap before each replacement.
struct ValueCow<'a> {
    src: &'a [u8],
    flushed: usize,
    out: Vec<u8>,
    dirty: bool,
}

impl<'a> ValueCow<'a> {
    fn new(src: &'a [u8], start: usize) -> Self {
        Self {
            src,
            flushed: start,
            out: Vec::new(),
            dirty: false,
        }
    }

    /// Replace `src[start..end]` with `repl`, flushing the verbatim gap
    /// `src[flushed..start]` first. `start >= flushed` always holds because
    /// the walker advances the cursor monotonically.
    fn replace(&mut self, start: usize, end: usize, repl: &[u8]) {
        self.out.extend_from_slice(&self.src[self.flushed..start]);
        self.out.extend_from_slice(repl);
        self.flushed = end;
        self.dirty = true;
    }

    /// Replace the type descriptor `src[start..end]` with `desc` written out.
    fn spell_out(&mut self, desc: &FieldDesc, start: usize, end: usize, order: ByteOrder) {
        if let Some(inline) = spelled_out(desc, &self.src[start..end], order) {
            self.replace(start, end, &inline);
        }
    }

    /// Finish the value region at `end`: `Some(rewritten)` if any
    /// replacement happened (trailing gap flushed), else `None` (the value
    /// is byte-identical and the caller routes it verbatim).
    fn finish(mut self, end: usize) -> Option<Vec<u8>> {
        if !self.dirty {
            return None;
        }
        self.out.extend_from_slice(&self.src[self.flushed..end]);
        Some(self.out)
    }
}

/// Flatten 0xFD/0xFE markers embedded in `any` payloads of a bitset-gated
/// value of type `desc`, starting at `value_start` in `src`. `bitset` is the
/// changed-field set (pvData §5.4 numbering, root = bit 0). Used for
/// GET/PUT/MONITOR DATA values.
///
/// Returns the cursor position at the end of the value and, when a marker
/// was actually rewritten, the replacement bytes for `src[value_start..end]`.
/// `Ok((end, None))` means the value carried no markers and spans
/// `src[value_start..end]` verbatim.
pub(crate) fn flatten_value_markers(
    src: &[u8],
    value_start: usize,
    desc: &FieldDesc,
    bitset: &crate::proto::BitSet,
    order: ByteOrder,
    cache: &mut TypeCache,
) -> Result<(usize, Option<Vec<u8>>), DecodeError> {
    cache.open(src.len());
    let mut cur = Cursor::new(src);
    cur.set_position(value_start as u64);
    let mut cow = ValueCow::new(src, value_start);
    walk_value_bitset(desc, bitset, 0, &mut cur, order, cache, &mut cow, 0)?;
    let end = cur.position() as usize;
    Ok((end, cow.finish(end)))
}

/// Like [`flatten_value_markers`] but for a value that comes with its own type,
/// starting at `type_start`: an RPC reply. A value whose type holds no `any`
/// and had no marker is not walked.
pub(crate) fn flatten_typed_value_markers(
    src: &[u8],
    type_start: usize,
    order: ByteOrder,
    cache: &mut TypeCache,
) -> Result<(usize, Option<Vec<u8>>), DecodeError> {
    cache.open(src.len());
    let mut cur = Cursor::new(src);
    cur.set_position(type_start as u64);
    let mut cow = ValueCow::new(src, type_start);
    let (desc, _) = decode_value_type(&mut cur, order, cache)?;
    cow.spell_out(&desc, type_start, cur.position() as usize, order);
    if cow.dirty || desc_contains_variant(&desc) {
        walk_value_present(&desc, &mut cur, order, cache, &mut cow, 0)?;
    }
    let end = cur.position() as usize;
    Ok((end, cow.finish(end)))
}

/// Advance the cursor over a bitset-gated value, mirroring
/// [`decode_pv_field_with_bitset_cached`] exactly so the walker and the
/// decoder agree on byte spans. Rewrites embedded `any` descriptors via
/// [`walk_any`].
#[allow(clippy::too_many_arguments)]
fn walk_value_bitset(
    desc: &FieldDesc,
    bitset: &crate::proto::BitSet,
    bit_offset: usize,
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
    cow: &mut ValueCow,
    depth: u32,
) -> Result<(), DecodeError> {
    check_value_depth(depth)?;
    match desc {
        FieldDesc::Scalar(_)
        | FieldDesc::ScalarArray(_)
        | FieldDesc::Variant
        | FieldDesc::VariantArray
        | FieldDesc::Union { .. }
        | FieldDesc::UnionArray { .. }
        | FieldDesc::StructureArray { .. } => {
            if bitset.get(bit_offset) {
                walk_value_present(desc, cur, order, cache, cow, depth)?;
            }
        }
        FieldDesc::Structure { fields, .. } => {
            // Own bit set → the whole subtree is on the wire (pvxs BitSet
            // compression). Else present only if some descendant bit is set.
            if bitset.get(bit_offset) {
                walk_value_present(desc, cur, order, cache, cow, depth)?;
                return Ok(());
            }
            let total = desc.total_bits();
            let mut any_descendant = false;
            for i in 0..total {
                if bitset.get(bit_offset + i) {
                    any_descendant = true;
                    break;
                }
            }
            if !any_descendant {
                return Ok(());
            }
            let mut child_bit = bit_offset + 1;
            for (_, child) in fields {
                walk_value_bitset(child, bitset, child_bit, cur, order, cache, cow, depth + 1)?;
                child_bit += child.total_bits();
            }
        }
    }
    Ok(())
}

/// Advance the cursor over a fully-present value, mirroring
/// [`decode_pv_field_at_depth`] exactly. Rewrites embedded `any` descriptors
/// via [`walk_any`]; everything else is advanced without materializing. It
/// charges what the decoder charges, so a decode of the rewritten bytes takes
/// what the received ones allowed.
fn walk_value_present(
    desc: &FieldDesc,
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
    cow: &mut ValueCow,
    depth: u32,
) -> Result<(), DecodeError> {
    check_value_depth(depth)?;
    match desc {
        FieldDesc::Scalar(st) => advance_scalar(*st, cur, order)?,
        FieldDesc::ScalarArray(st) => {
            let n = decode_scalar_count(*st, cur, order, cache)?;
            advance_scalar_array(*st, n, cur, order)?;
        }
        FieldDesc::Structure { fields, .. } => {
            walk_members(fields, cur, order, cache, cow, depth)?;
        }
        FieldDesc::StructureArray { struct_id, fields } => {
            let n =
                decode_slots::<Option<PvStructure>>(cur, order, cache, "structure array length")?;
            let mut element_bytes = None;
            for _ in 0..n {
                match cur.get_u8()? {
                    0x00 => {}
                    0x01 => {
                        cache.message.charge(
                            *element_bytes.get_or_insert_with(|| fields.value_bytes(struct_id)),
                        )?;
                        walk_members(fields, cur, order, cache, cow, depth + 1)?;
                    }
                    other => {
                        return Err(decode_err!(
                            "structure array element presence byte 0x{other:02X} (expected 0x00 or 0x01)"
                        ));
                    }
                }
            }
        }
        FieldDesc::Union { variants, .. } => {
            if let Some(sel_u32) = decode_size(cur, order)? {
                let (name, vdesc) = variants
                    .get(sel_u32 as usize)
                    .ok_or_else(|| decode_err!("union selector {sel_u32} out of range"))?;
                cache.message.charge(name.len() + vdesc.value_bytes())?;
                walk_value_present(vdesc, cur, order, cache, cow, depth + 1)?;
            }
        }
        FieldDesc::UnionArray { variants, .. } => {
            let n = decode_slots::<Option<UnionItem>>(cur, order, cache, "union array length")?;
            for _ in 0..n {
                match cur.get_u8()? {
                    0x00 => {}
                    0x01 => {
                        if let Some(sel_u32) = decode_size(cur, order)? {
                            let (name, vdesc) =
                                variants.get(sel_u32 as usize).ok_or_else(|| {
                                    decode_err!("union array selector {sel_u32} out of range")
                                })?;
                            cache.message.charge(name.len() + vdesc.value_bytes())?;
                            walk_value_present(vdesc, cur, order, cache, cow, depth + 1)?;
                        }
                    }
                    other => {
                        return Err(decode_err!(
                            "union array element presence byte 0x{other:02X} (expected 0x00 or 0x01)"
                        ));
                    }
                }
            }
        }
        FieldDesc::Variant => walk_any(cur, order, cache, cow, depth)?,
        FieldDesc::VariantArray => {
            let n =
                decode_slots::<Option<VariantValue>>(cur, order, cache, "variant array length")?;
            for _ in 0..n {
                match cur.get_u8()? {
                    0x00 => {}
                    0x01 => walk_any(cur, order, cache, cow, depth)?,
                    other => {
                        return Err(decode_err!(
                            "variant array element presence byte 0x{other:02X} (expected 0x00 or 0x01)"
                        ));
                    }
                }
            }
        }
    }
    Ok(())
}

/// [`walk_value_present`] over the members of a structure at `depth`.
fn walk_members(
    fields: &[(String, FieldDesc)],
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
    cow: &mut ValueCow,
    depth: u32,
) -> Result<(), DecodeError> {
    check_value_depth(depth)?;
    for (_, child) in fields {
        walk_value_present(child, cur, order, cache, cow, depth + 1)?;
    }
    Ok(())
}

/// Flatten one `any` payload at the cursor. The payload begins with either
/// `0xFF` (null — one byte, no descriptor, no value) or an embedded type
/// descriptor (possibly a `0xFD` define / `0xFE` reference) followed by the
/// carried value, which is walked too (it may itself nest anys).
fn walk_any(
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
    cow: &mut ValueCow,
    depth: u32,
) -> Result<(), DecodeError> {
    let desc_start = cur.position() as usize;
    if cur.get_u8()? == 0xFF {
        // Null `any` — one byte, no descriptor, no value (mirrors the
        // `peek == 0xFF` arms of `decode_pv_field_at_depth`).
        return Ok(());
    }
    cur.set_position(desc_start as u64);
    let inner = decode_any_type(cur, order, cache)?;
    cow.spell_out(&inner, desc_start, cur.position() as usize, order);
    // Walk the carried value (fully present); nested anys resolve too.
    walk_value_present(&inner, cur, order, cache, cow, depth + 1)
}

/// Fixed wire width of a scalar type, or `None` for the variable-length
/// `String`. Matches [`decode_scalar_value`].
fn scalar_fixed_size(st: ScalarType) -> Option<usize> {
    Some(match st {
        ScalarType::Boolean | ScalarType::Byte | ScalarType::UByte => 1,
        ScalarType::Short | ScalarType::UShort => 2,
        ScalarType::Int | ScalarType::UInt | ScalarType::Float => 4,
        ScalarType::Long | ScalarType::ULong | ScalarType::Double => 8,
        ScalarType::String => return None,
    })
}

/// Advance the cursor past one scalar value without materializing it.
fn advance_scalar(
    st: ScalarType,
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
) -> Result<(), DecodeError> {
    match scalar_fixed_size(st) {
        Some(sz) => advance_cursor(cur, sz),
        None => {
            decode_string_value(cur, order)?;
            Ok(())
        }
    }
}

/// Advance the cursor past a scalar array of `n` elements. Fixed-width
/// elements are skipped by cursor arithmetic (the multi-MiB NTNDArray image
/// never materializes); String elements are read one at a time.
fn advance_scalar_array(
    st: ScalarType,
    n: usize,
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
) -> Result<(), DecodeError> {
    match scalar_fixed_size(st) {
        Some(sz) => {
            let nbytes = n
                .checked_mul(sz)
                .ok_or_else(|| decode_err!("scalar array size overflow"))?;
            advance_cursor(cur, nbytes)
        }
        None => {
            for _ in 0..n {
                decode_string_value(cur, order)?;
            }
            Ok(())
        }
    }
}

/// Advance the cursor by `n` bytes, erroring (rather than panicking) if that
/// would run past the end of the frame.
fn advance_cursor(cur: &mut Cursor<&[u8]>, n: usize) -> Result<(), DecodeError> {
    let pos = cur.position() as usize;
    let end = pos
        .checked_add(n)
        .ok_or_else(|| decode_err!("cursor advance overflow"))?;
    if end > cur.get_ref().len() {
        return Err(decode_err!("value flatten ran past end of frame"));
    }
    cur.set_position(end as u64);
    Ok(())
}

/// pvxs cc5d382 (2022-11) "monitor yield 'complete' updates":
/// merge a freshly-decoded sparse `decoded` value with a previously
/// captured `prior` "complete" snapshot, so the result has every leaf
/// either freshly updated (bit set in `bitset`) OR carried over from
/// `prior` (bit not set). Used by client-side monitor delivery to
/// hand the user a complete value instead of a delta with default-
/// filled holes.
///
/// `bit_offset` matches `decode_pv_field_with_bitset`'s numbering
/// scheme — depth-first per pvData spec §5.4.
pub fn fill_unmarked_from_prior(
    desc: &FieldDesc,
    bitset: &crate::proto::BitSet,
    bit_offset: usize,
    decoded: PvField,
    prior: &PvField,
) -> PvField {
    match desc {
        FieldDesc::Scalar(_)
        | FieldDesc::ScalarArray(_)
        | FieldDesc::Variant
        | FieldDesc::VariantArray
        | FieldDesc::Union { .. }
        | FieldDesc::UnionArray { .. }
        | FieldDesc::StructureArray { .. } => {
            if bitset.get(bit_offset) {
                // Marked leaf: keep the freshly-decoded value.
                decoded
            } else {
                // Unmarked leaf: carry over from prior.
                prior.clone()
            }
        }
        FieldDesc::Structure { .. } if bitset.get(bit_offset) => {
            // Own bit set → the decoder emitted the whole subtree fresh
            // (pvxs BitSet compression). Every descendant leaf is
            // freshly updated; keep the decoded value verbatim.
            decoded
        }
        FieldDesc::Structure { struct_id, fields } => {
            // Walk each child; recurse to honour per-field marking.
            // Pull the child PvField slots out of `decoded`'s structure
            // so we can move (not clone) them into the merged output.
            let mut decoded_children: Vec<(String, PvField)> = match decoded {
                PvField::Structure(s) => s.fields,
                _ => Vec::new(),
            };
            let prior_struct = match prior {
                PvField::Structure(s) => Some(s),
                _ => None,
            };
            let mut out = structure_with_room(struct_id, fields.len());
            let mut child_bit = bit_offset + 1;
            let (mut fresh, mut carried) = (Pairing::default(), Pairing::default());
            for (i, (name, child_desc)) in fields.iter().enumerate() {
                // Take this child's decoded value out of the moved
                // vec; default-fill if it's missing (defensive — the
                // decoder always emits every field).
                let decoded_child = fresh
                    .find(fields, i, &decoded_children)
                    .map(|at| std::mem::replace(&mut decoded_children[at].1, PvField::Null))
                    .unwrap_or_else(|| default_value_for(child_desc));
                let prior_child = prior_struct
                    .and_then(|s| Some(s.fields[carried.find(fields, i, &s.fields)?].1.clone()))
                    .unwrap_or_else(|| default_value_for(child_desc));
                let merged = fill_unmarked_from_prior(
                    child_desc,
                    bitset,
                    child_bit,
                    decoded_child,
                    &prior_child,
                );
                out.fields.push((name.clone(), merged));
                child_bit += child_desc.total_bits();
            }
            PvField::Structure(out)
        }
    }
}

/// Reduce a wire PUT delta to exactly its marked leaves, dropping every
/// unmarked field/subtree, so a *present* field means "the client
/// marked it" and an absent one means "unchanged".
///
/// This is the structural representation of the pvxs mark-bit contract
/// (`Value::isMarked`, `data.cpp:213-251`): a group apply that selects
/// members by field presence then writes only the members the client
/// actually marked, matching `groupsource.cpp:547-567` (write only when
/// `marked = leafNode.isMarked(true,true) && field.value`). It differs
/// from [`fill_unmarked_from_prior`], which keeps every leaf (filling
/// unmarked ones from a prior snapshot) and is the read-merge-write
/// shape correct for whole-PV sources but wrong for groups.
///
/// `bit_offset` uses the same depth-first numbering as
/// [`fill_unmarked_from_prior`] / `decode_pv_field_with_bitset`. Returns
/// `None` when the whole subtree is unmarked (nothing to apply).
///
/// Members of one name are told apart by their order, so an unmarked one
/// that stands before a marked one of its name is kept, as `PvField::Null`.
pub fn prune_to_marked(
    desc: &FieldDesc,
    bitset: &crate::proto::BitSet,
    bit_offset: usize,
    decoded: &PvField,
) -> Option<PvField> {
    match desc {
        FieldDesc::Scalar(_)
        | FieldDesc::ScalarArray(_)
        | FieldDesc::Variant
        | FieldDesc::VariantArray
        | FieldDesc::Union { .. }
        | FieldDesc::UnionArray { .. }
        | FieldDesc::StructureArray { .. } => {
            if bitset.get(bit_offset) {
                Some(decoded.clone())
            } else {
                None
            }
        }
        FieldDesc::Structure { .. } if bitset.get(bit_offset) => {
            // Own bit set → the whole subtree was sent fresh (pvxs
            // BitSet compression); every descendant is marked.
            Some(decoded.clone())
        }
        FieldDesc::Structure { struct_id, fields } => {
            let decoded_struct = match decoded {
                PvField::Structure(s) => Some(s),
                _ => None,
            };
            let mut out = PvStructure::new(struct_id);
            let mut child_bit = bit_offset + 1;
            let mut pairing = Pairing::default();
            let mut dropped = false;
            for (i, (name, child_desc)) in fields.iter().enumerate() {
                // Borrow this child's decoded value; only marked leaves
                // below are cloned into the pruned output, so the cost is
                // proportional to what the client actually sent. The
                // default fill is defensive — the decoder emits every
                // field — and cheap here because an unmarked default is
                // pruned without cloning.
                let default_child;
                let paired = decoded_struct
                    .and_then(|s| Some(&s.fields[pairing.find(fields, i, &s.fields)?].1));
                let decoded_child = match paired {
                    Some(c) => c,
                    None => {
                        default_child = default_value_for(child_desc);
                        &default_child
                    }
                };
                match prune_to_marked(child_desc, bitset, child_bit, decoded_child) {
                    Some(kept) => {
                        if dropped {
                            let before = fields[..i].iter().filter(|m| m.0 == *name).count();
                            let there = out.fields.iter().filter(|m| m.0 == *name).count();
                            let unsent = (there..before).map(|_| (name.clone(), PvField::Null));
                            out.fields.extend(unsent);
                        }
                        out.fields.push((name.clone(), kept));
                    }
                    None => dropped = true,
                }
                child_bit += child_desc.total_bits();
            }
            if out.fields.is_empty() {
                None
            } else {
                Some(PvField::Structure(out))
            }
        }
    }
}

/// Decode a `PvField` matching `desc` — assumes every field is present
/// on the wire (i.e. bitset is "all bits set"). Used for cases like
/// CONNECTION_VALIDATION authnz where there's no bitset.
///
/// Holds the value to a server's memory ceiling: what a client received goes
/// through [`decode_pv_field_cached`] and a [`TypeCache::without_ceiling`].
pub fn decode_pv_field(
    desc: &FieldDesc,
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
) -> Result<PvField, DecodeError> {
    decode_pv_field_cached(desc, cur, order, &mut TypeCache::new())
}

/// Like [`decode_pv_field`] but threads `cache` through Variant and
/// VariantArray decode so that 0xFD/0xFE type-cache markers inside
/// Variant payloads resolve against the connection-scope cache.
/// Mirrors pvxs `dataencode.cpp::from_wire_full(buf, ctxt, fld)`.
pub fn decode_pv_field_cached(
    desc: &FieldDesc,
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
) -> Result<PvField, DecodeError> {
    cache.open(cur.get_ref().len());
    cache.message.charge(desc.value_bytes())?;
    decode_pv_field_at_depth(desc, cur, order, cache, 0)
}

fn check_value_depth(depth: u32) -> Result<(), DecodeError> {
    if depth > MAX_FIELD_DEPTH {
        return Err(decode_err!(
            "PvField nesting exceeds MAX_FIELD_DEPTH ({MAX_FIELD_DEPTH})"
        ));
    }
    Ok(())
}

/// Decode a type that a value of it follows, charging the message for the
/// memory that value takes. With it comes the memory it shares with a slot.
fn decode_value_type(
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
) -> Result<(FieldDesc, usize), DecodeError> {
    let mut tree = TreeTotal::default();
    let policy = BoundedStringPolicy::Interop;
    let desc = decode_type_desc_cached_at_depth(cur, order, cache, policy, 0, &mut tree)?;
    cache.message.charge(desc.value_bytes())?;
    Ok((desc, tree.shared))
}

/// Decode the type an `any` carries, which the message also pays for spelled
/// out ([`TypeCache`]).
fn decode_any_type(
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
) -> Result<FieldDesc, DecodeError> {
    let (desc, shared) = decode_value_type(cur, order, cache)?;
    cache.message.charge(shared)?;
    Ok(desc)
}

/// Decode a value that comes with its own type, `None` for the NULL type of
/// [`decode_type_desc_cached_opt`].
pub(crate) fn decode_typed_value_cached(
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
) -> Result<Option<(FieldDesc, PvField)>, DecodeError> {
    cache.open(cur.get_ref().len());
    let start = cur.position();
    if cur.get_u8()? == TAG_NULL {
        return Ok(None);
    }
    cur.set_position(start);
    let (desc, _) = decode_value_type(cur, order, cache)?;
    let value = decode_pv_field_at_depth(&desc, cur, order, cache, 0)?;
    Ok(Some((desc, value)))
}

/// The members of a structure at `depth`; the caller has charged for it.
fn decode_structure_at_depth(
    struct_id: &str,
    fields: &[(String, FieldDesc)],
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
    depth: u32,
) -> Result<PvStructure, DecodeError> {
    check_value_depth(depth)?;
    let mut s = structure_with_room(struct_id, fields.len());
    for (name, child_desc) in fields {
        let v = decode_pv_field_at_depth(child_desc, cur, order, cache, depth + 1)?;
        s.fields.push((name.clone(), v));
    }
    Ok(s)
}

fn decode_pv_field_at_depth(
    desc: &FieldDesc,
    cur: &mut Cursor<&[u8]>,
    order: ByteOrder,
    cache: &mut TypeCache,
    depth: u32,
) -> Result<PvField, DecodeError> {
    check_value_depth(depth)?;
    Ok(match desc {
        FieldDesc::Scalar(st) => PvField::Scalar(decode_scalar_value(*st, cur, order)?),
        FieldDesc::ScalarArray(st) => {
            let n = decode_scalar_count(*st, cur, order, cache)?;
            // Fast path: decode straight into a typed Arc<[T]>
            // when the element is a fixed-size POD primitive. Single
            // memcpy when host endian matches wire; per-element
            // byte-swap loop otherwise. Same semantics as pvxs
            // `from_wire(shared_array)`.
            if let Some(typed) = decode_typed_scalar_array(*st, n, cur, order)? {
                return Ok(PvField::ScalarArrayTyped(typed));
            }
            let mut items = Vec::new();
            for _ in 0..n {
                room_for_next(&mut items, n);
                items.push(decode_scalar_value(*st, cur, order)?);
            }
            PvField::ScalarArray(items)
        }
        FieldDesc::Structure { struct_id, fields } => PvField::Structure(
            decode_structure_at_depth(struct_id, fields, cur, order, cache, depth)?,
        ),
        FieldDesc::StructureArray { struct_id, fields } => {
            let n =
                decode_slots::<Option<PvStructure>>(cur, order, cache, "structure array length")?;
            let mut element_bytes = None;
            let mut out = Vec::new();
            for _ in 0..n {
                room_for_next(&mut out, n);
                // pvxs dataencode.cpp:359-361 — `to_wire(buf, uint8_t(0u))`
                // for null, `uint8_t(1u)` for present. Anything else is a
                // protocol violation.
                let presence = cur.get_u8()?;
                match presence {
                    // 0x00 is a null (absent) element — push
                    // `None`, not an empty struct, so the absent-vs-
                    // present-empty distinction survives the round trip.
                    0x00 => {
                        out.push(None);
                    }
                    0x01 => {
                        cache.message.charge(
                            *element_bytes.get_or_insert_with(|| fields.value_bytes(struct_id)),
                        )?;
                        out.push(Some(decode_structure_at_depth(
                            struct_id,
                            fields,
                            cur,
                            order,
                            cache,
                            depth + 1,
                        )?));
                    }
                    other => {
                        return Err(decode_err!(
                            "structure array element presence byte 0x{other:02X} (expected 0x00 or 0x01)"
                        ));
                    }
                }
            }
            PvField::StructureArray(out)
        }
        FieldDesc::Union { variants, .. } => {
            // Selector wire format = Size with 0xFF == null. pvxs
            // pvaproto.h:340-358 (`from_wire(buf, Selector&)`) routes
            // through the same Size codec. `decode_size` already returns
            // `None` for 0xFF, so no peek-and-pushback is needed.
            match decode_size(cur, order)? {
                None => PvField::Union {
                    selector: -1,
                    variant_name: String::new(),
                    value: Box::new(PvField::Null),
                },
                Some(sel_u32) => {
                    let sel = sel_u32 as i32;
                    let (variant_name, vdesc) = variants
                        .get(sel as usize)
                        .ok_or_else(|| decode_err!("union selector {sel} out of range"))?;
                    cache
                        .message
                        .charge(variant_name.len() + vdesc.value_bytes())?;
                    let value = decode_pv_field_at_depth(vdesc, cur, order, cache, depth + 1)?;
                    PvField::Union {
                        selector: sel,
                        variant_name: variant_name.clone(),
                        value: Box::new(value),
                    }
                }
            }
        }
        FieldDesc::UnionArray { variants, .. } => {
            let n = decode_slots::<Option<UnionItem>>(cur, order, cache, "union array length")?;
            let mut items = Vec::new();
            for _ in 0..n {
                room_for_next(&mut items, n);
                // pvxs `dataencode.cpp:624-650` reads a per-
                // element presence byte before the union body. 0x00
                // = null element; 0x01 = present (then selector +
                // value).
                let presence = cur.get_u8()?;
                match presence {
                    // 0x00 = null (absent) element → `None`.
                    0x00 => items.push(None),
                    // 0x01 = present. pvxs `dataencode.cpp:635-637` treats a
                    // present byte followed by a null selector "the same as
                    // 0 case" — the element stays the default empty Value,
                    // i.e. absent. Collapse it to `None` rather than
                    // retaining a distinct present null-selector union,
                    // which pvxs never preserves across a round trip.
                    0x01 => match decode_size(cur, order)? {
                        None => items.push(None),
                        Some(sel_u32) => {
                            let sel = sel_u32 as i32;
                            let (variant_name, vdesc) =
                                variants.get(sel as usize).ok_or_else(|| {
                                    decode_err!("union array selector {sel} out of range")
                                })?;
                            cache
                                .message
                                .charge(variant_name.len() + vdesc.value_bytes())?;
                            let value =
                                decode_pv_field_at_depth(vdesc, cur, order, cache, depth + 1)?;
                            items.push(Some(UnionItem {
                                selector: sel,
                                variant_name: variant_name.clone(),
                                value,
                            }));
                        }
                    },
                    other => {
                        return Err(decode_err!(
                            "union array element presence byte 0x{other:02X} (expected 0x00 or 0x01)"
                        ));
                    }
                }
            }
            PvField::UnionArray(items)
        }
        FieldDesc::Variant => {
            // First byte is the type tag of the carried value, OR 0xFF for null.
            let peek = cur.get_u8()?;
            if peek == 0xFF {
                PvField::Variant(Box::new(VariantValue {
                    desc: None,
                    value: PvField::Null,
                }))
            } else {
                let pos = cur.position();
                cur.set_position(pos - 1);
                // Variant peeling: each FieldDesc::Variant value
                // carries an inline FieldDesc + recursive PvField,
                // costing only 1 byte on the wire per peel but one
                // Rust stack frame. Cap the recursion via the depth
                // counter so an adversary can't blow the per-task
                // stack with chained Variant tags.
                let inner = decode_any_type(cur, order, cache)?;
                let value = decode_pv_field_at_depth(&inner, cur, order, cache, depth + 1)?;
                PvField::Variant(Box::new(VariantValue {
                    desc: Some(inner),
                    value,
                }))
            }
        }
        FieldDesc::VariantArray => {
            let n =
                decode_slots::<Option<VariantValue>>(cur, order, cache, "variant array length")?;
            let mut items = Vec::new();
            for _ in 0..n {
                room_for_next(&mut items, n);
                // pvxs `dataencode.cpp:656-674` reads a per-
                // element presence byte before the inner descriptor.
                // 0x00 = null element; 0x01 = present (then descriptor
                // + value). A `0xFF` "null" tag in its place is a
                // presence byte ≠ 0/1 to a pvxs peer, a protocol fault.
                let presence = cur.get_u8()?;
                match presence {
                    // 0x00 = null (absent) element → `None`.
                    0x00 => items.push(None),
                    0x01 => {
                        // Present element. pvxs `dataencode.cpp:669-675`
                        // reads the inner descriptor after the present byte;
                        // if it is the null type tag (`0xFF`, an empty
                        // descriptor vector) the element stays the default
                        // empty Value, i.e. absent. Collapse it to `None`
                        // rather than retaining a distinct present-but-empty
                        // "any", which pvxs never preserves across a round
                        // trip.
                        let peek = cur.get_u8()?;
                        if peek == 0xFF {
                            items.push(None);
                            continue;
                        }
                        let pos = cur.position();
                        cur.set_position(pos - 1);
                        let inner = decode_any_type(cur, order, cache)?;
                        let value = decode_pv_field_at_depth(&inner, cur, order, cache, depth + 1)?;
                        items.push(Some(VariantValue {
                            desc: Some(inner),
                            value,
                        }));
                    }
                    other => {
                        return Err(decode_err!(
                            "variant array element presence byte 0x{other:02X} (expected 0x00 or 0x01)"
                        ));
                    }
                }
            }
            PvField::VariantArray(items)
        }
    })
}

/// An empty structure with room for `n` fields, so pushing every field of a
/// descriptor allocates the list once.
fn structure_with_room(struct_id: &str, n: usize) -> PvStructure {
    PvStructure {
        struct_id: struct_id.to_owned(),
        fields: Vec::with_capacity(n),
    }
}

/// Default-zero value for a descriptor — used to fill missing fields when a
/// caller-supplied `PvStructure` is sparser than its descriptor.
pub fn default_value_for(desc: &FieldDesc) -> PvField {
    match desc {
        FieldDesc::Scalar(st) => PvField::Scalar(zero_scalar(*st)),
        FieldDesc::ScalarArray(_) => PvField::ScalarArray(Vec::new()),
        FieldDesc::Structure { struct_id, fields } => {
            let mut s = structure_with_room(struct_id, fields.len());
            for (name, child) in fields {
                s.fields.push((name.clone(), default_value_for(child)));
            }
            PvField::Structure(s)
        }
        FieldDesc::StructureArray { .. } => PvField::StructureArray(Vec::new()),
        FieldDesc::Union { .. } => PvField::Union {
            selector: -1,
            variant_name: String::new(),
            value: Box::new(PvField::Null),
        },
        FieldDesc::UnionArray { .. } => PvField::UnionArray(Vec::new()),
        FieldDesc::Variant => PvField::Variant(Box::new(VariantValue {
            desc: None,
            value: PvField::Null,
        })),
        FieldDesc::VariantArray => PvField::VariantArray(Vec::new()),
    }
}

fn zero_scalar(st: ScalarType) -> ScalarValue {
    match st {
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

#[cfg(test)]
mod budget_tests;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pvdata::{UnionItem, VariantValue};

    /// Members stored in another order than the descriptor's still encode
    /// by name, through both the full and the bitset encoder.
    #[test]
    fn out_of_order_members_encode_like_descriptor_order() {
        let desc = crate::nt::NTScalar::new(ScalarType::Double)
            .with_display()
            .build();
        let PvField::Structure(mut s) = default_value_for(&desc) else {
            unreachable!()
        };
        s.fields[0].1 = PvField::Scalar(ScalarValue::Double(4.5));
        let ordered = PvField::Structure(s.clone());
        s.fields.reverse();
        let reversed = PvField::Structure(s);
        let order = ByteOrder::Little;
        let (mut a, mut b) = (Vec::new(), Vec::new());
        encode_pv_field(&ordered, &desc, order, &mut a).unwrap();
        encode_pv_field(&reversed, &desc, order, &mut b).unwrap();
        assert_eq!(a, b);
        let mut bits = crate::proto::BitSet::new();
        bits.set(1); // value
        bits.set(desc.bit_for_path("display.units").unwrap());
        let (mut a, mut b) = (Vec::new(), Vec::new());
        encode_pv_field_with_bitset(&ordered, &desc, &bits, 0, order, &mut a).unwrap();
        encode_pv_field_with_bitset(&reversed, &desc, &bits, 0, order, &mut b).unwrap();
        assert_eq!(a, b);
        assert_eq!(&a[..8], &4.5f64.to_le_bytes());
    }

    /// A PUT into `union { double celsius; double kelvin; }` holding kelvin
    /// goes out under kelvin's selector.
    #[test]
    fn a_put_delta_sends_the_selected_union_member() {
        let member = |n: &str| (n.to_string(), FieldDesc::Scalar(ScalarType::Double));
        let desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![(
                "value".to_string(),
                FieldDesc::Union {
                    struct_id: String::new(),
                    variants: vec![member("celsius"), member("kelvin")],
                },
            )]
            .into(),
        };
        let mut root = PvStructure::new("");
        root.fields.push((
            "value".into(),
            PvField::Union {
                selector: 1,
                variant_name: "kelvin".into(),
                value: Box::new(PvField::Scalar(ScalarValue::Double(3.0))),
            },
        ));
        let mut marked = crate::proto::BitSet::new();
        marked.set(1);
        let mut out = Vec::new();
        encode_pv_field_with_bitset(
            &PvField::Structure(root),
            &desc,
            &marked,
            0,
            ByteOrder::Little,
            &mut out,
        )
        .unwrap();
        assert_eq!(out, [&[1u8][..], &3.0f64.to_le_bytes()].concat());
    }

    /// `decode_type_desc_cached_opt` is pvxs `from_wire_type`
    /// (`dataencode.cpp:729-745`): the NULL (`0xFF`) type code consumes
    /// exactly one byte and yields the absent `Value` (`Ok(None)`) with the
    /// buffer still good — it is not a fault. Every other tag, including the
    /// `0xFD`/`0xFE` cache markers, decodes as usual. The strict
    /// `decode_type_desc_cached` still rejects `0xFF`.
    #[test]
    fn decode_type_desc_opt_accepts_the_null_type_code() {
        let order = ByteOrder::Little;
        let mut cache = TypeCache::new();

        // `0xFF` alone, followed by a trailing byte that must survive.
        let bytes = [TAG_NULL, 0x42];
        let mut cur = Cursor::new(&bytes[..]);
        assert_eq!(
            decode_type_desc_cached_opt(&mut cur, order, &mut cache).expect("null is not a fault"),
            None
        );
        assert_eq!(cur.position(), 1, "the NULL type code consumes one byte");

        // The strict decoder still rejects it — a bare descriptor has no
        // value that could be absent.
        let mut cur = Cursor::new(&bytes[..]);
        assert!(decode_type_desc_cached(&mut cur, order, &mut cache).is_err());

        // A non-null descriptor decodes identically through both entry points
        // and leaves the cursor in the same place.
        let desc = FieldDesc::Scalar(ScalarType::Int);
        let mut buf = Vec::new();
        encode_type_desc(&desc, order, &mut buf);
        let mut cur = Cursor::new(buf.as_slice());
        assert_eq!(
            decode_type_desc_cached_opt(&mut cur, order, &mut cache).expect("scalar decodes"),
            Some(desc)
        );
        assert_eq!(cur.position() as usize, buf.len());
    }

    /// A bare faithful value (scalar) through `any` still encodes its
    /// inferred descriptor + value.
    #[test]
    fn any_bare_faithful_value_encodes_descriptor() {
        let mut out = Vec::new();
        encode_pv_field(
            &PvField::Scalar(ScalarValue::Int(0x01020304)),
            &FieldDesc::Variant,
            ByteOrder::Big,
            &mut out,
        )
        .unwrap();
        // type tag 0x22 (Int) + 4 BE value bytes — not a null `any`.
        assert_eq!(out, vec![0x22, 0x01, 0x02, 0x03, 0x04]);
    }

    /// The faithful way to carry a descriptor-sensitive value through
    /// `any`: wrap it in Variant with an explicit descriptor. That path
    /// uses the canonical descriptor (not lossy inference).
    #[test]
    fn any_explicit_variant_desc_is_faithful() {
        // UnionArray descriptor carried explicitly.
        let union_desc = FieldDesc::UnionArray {
            struct_id: String::new(),
            variants: vec![
                ("i".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("f".into(), FieldDesc::Scalar(ScalarType::Double)),
            ],
        };
        let value = PvField::Variant(Box::new(VariantValue {
            desc: Some(union_desc.clone()),
            value: PvField::UnionArray(vec![Some(UnionItem {
                selector: 0,
                variant_name: "i".into(),
                value: PvField::Scalar(ScalarValue::Int(7)),
            })]),
        }));
        let mut out = Vec::new();
        encode_pv_field(&value, &FieldDesc::Variant, ByteOrder::Big, &mut out).unwrap();
        // Must NOT be a null `any`; the canonical union-array descriptor
        // (tag bytes) leads the output.
        assert_ne!(out, vec![0xFF], "explicit-desc `any` must be faithful");
        let mut desc_bytes = Vec::new();
        encode_type_desc(&union_desc, ByteOrder::Big, &mut desc_bytes);
        assert!(
            out.starts_with(&desc_bytes),
            "explicit `any` must lead with the canonical descriptor"
        );
    }

    #[test]
    fn a_byte_is_found_at_every_place() {
        for len in 0..200 {
            let mut bytes = vec![0u8; len];
            assert!(!any_byte(&bytes, |b| b == 7), "{len}");
            for at in 0..len {
                bytes[at] = 7;
                assert!(any_byte(&bytes, |b| b == 7), "{at} of {len}");
                bytes[at] = 0;
            }
        }
    }

    /// A type is written out again when the peer wrote it in any other way
    /// than we do, and only then.
    #[test]
    fn a_type_is_spelled_out_unless_it_is_already() {
        let plain = [&[TAG_STRUCTURE, 0, 1, 1, b'a'][..], &[0x60]].concat();
        let read_as = |wire: &[u8]| {
            let mut cache = TypeCache::new();
            cache.insert(7, CachedType::new(FieldDesc::Scalar(ScalarType::String)));
            let mut cur = Cursor::new(wire);
            let desc = decode_type_desc_cached(&mut cur, ByteOrder::Little, &mut cache).unwrap();
            assert_eq!(cur.position() as usize, wire.len());
            spelled_out(&desc, wire, ByteOrder::Little)
        };
        assert_eq!(read_as(&plain), None);
        for (what, wire) in [
            ("reference", &[TAG_STRUCTURE, 0, 1, 1, b'a', 0xFE, 7, 0][..]),
            (
                "definition",
                &[TAG_STRUCTURE, 0, 1, 1, b'a', 0xFD, 8, 0, 0x60],
            ),
            ("null id", &[TAG_STRUCTURE, 0xFF, 1, 1, b'a', 0x60]),
            (
                "long size",
                &[TAG_STRUCTURE, 0, 0xFE, 1, 0, 0, 0, 1, b'a', 0x60],
            ),
            (
                "bounded",
                &[TAG_STRUCTURE, 0, 1, 1, b'a', TAG_BOUNDED_STRING, 9],
            ),
        ] {
            assert_eq!(read_as(wire).as_ref(), Some(&plain), "{what}");
        }
    }

    /// A present UnionArray/VariantArray element that selects no real
    /// variant/descriptor is not a distinct wire state: pvxs collapses it to
    /// absent on decode (`dataencode.cpp:635-637`, `:669-675`), so the
    /// encoder must emit the same bytes as an absent (`None`) element and a
    /// hand-crafted `0x01`+null wire form must round-trip to `None`.
    #[test]
    fn union_variant_array_present_null_collapses_to_absent() {
        let union_desc = FieldDesc::UnionArray {
            struct_id: String::new(),
            variants: vec![("i".into(), FieldDesc::Scalar(ScalarType::Int))],
        };
        let any_desc = FieldDesc::VariantArray;

        for order in [ByteOrder::Big, ByteOrder::Little] {
            // (a) encode: a present null-selector union element produces the
            //     same bytes as an absent (`None`) element.
            let present_null_union = PvField::UnionArray(vec![Some(UnionItem {
                selector: -1,
                variant_name: String::new(),
                value: PvField::Null,
            })]);
            let absent_union = PvField::UnionArray(vec![None]);
            let mut a = Vec::new();
            let mut b = Vec::new();
            encode_pv_field(&present_null_union, &union_desc, order, &mut a).unwrap();
            encode_pv_field(&absent_union, &union_desc, order, &mut b).unwrap();
            assert_eq!(
                a, b,
                "present null-selector UnionA element must encode as absent ({order:?})"
            );
            // length 1 (Size) + one presence byte 0x00
            assert_eq!(a.last(), Some(&0x00), "absent presence byte ({order:?})");

            // (b) encode: a present descriptor-less "any" element produces
            //     the same bytes as an absent element.
            let present_null_any = PvField::VariantArray(vec![Some(VariantValue {
                desc: None,
                value: PvField::Null,
            })]);
            let absent_any = PvField::VariantArray(vec![None]);
            let mut c = Vec::new();
            let mut d = Vec::new();
            encode_pv_field(&present_null_any, &any_desc, order, &mut c).unwrap();
            encode_pv_field(&absent_any, &any_desc, order, &mut d).unwrap();
            assert_eq!(
                c, d,
                "present null-descriptor AnyA element must encode as absent ({order:?})"
            );
            assert_eq!(c.last(), Some(&0x00), "absent presence byte ({order:?})");

            // (c) decode: a hand-crafted `0x01`+null-selector UnionA element
            //     and `0x01`+0xFF AnyA element both decode to `None`.
            let union_wire = vec![0x01, 0x01, 0xFF];
            let mut cur = Cursor::new(union_wire.as_slice());
            match decode_pv_field(&union_desc, &mut cur, order).unwrap() {
                PvField::UnionArray(items) => {
                    assert_eq!(items, vec![None], "0x01+null selector → None ({order:?})");
                }
                other => panic!("expected UnionArray, got {other:?}"),
            }

            let any_wire = vec![0x01, 0x01, 0xFF];
            let mut cur = Cursor::new(any_wire.as_slice());
            match decode_pv_field(&any_desc, &mut cur, order).unwrap() {
                PvField::VariantArray(items) => {
                    assert_eq!(items, vec![None], "0x01+0xFF desc → None ({order:?})");
                }
                other => panic!("expected VariantArray, got {other:?}"),
            }
        }
    }

    fn nt_scalar_double_desc() -> FieldDesc {
        FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![
                ("value".into(), FieldDesc::Scalar(ScalarType::Double)),
                (
                    "alarm".into(),
                    FieldDesc::Structure {
                        struct_id: "alarm_t".into(),
                        fields: vec![
                            ("severity".into(), FieldDesc::Scalar(ScalarType::Int)),
                            ("status".into(), FieldDesc::Scalar(ScalarType::Int)),
                            ("message".into(), FieldDesc::Scalar(ScalarType::String)),
                        ]
                        .into(),
                    },
                ),
            ]
            .into(),
        }
    }

    #[test]
    #[allow(clippy::approx_constant)]
    fn scalar_value_round_trip() {
        for v in [
            ScalarValue::Boolean(true),
            ScalarValue::Int(-12345),
            ScalarValue::ULong(u64::MAX - 1),
            ScalarValue::Double(2.71828),
            ScalarValue::String("hello".into()),
        ] {
            for order in [ByteOrder::Little, ByteOrder::Big] {
                let mut buf = Vec::new();
                encode_scalar_value(&v, order, &mut buf);
                let mut cur = Cursor::new(buf.as_slice());
                let decoded = decode_scalar_value(v.scalar_type(), &mut cur, order).unwrap();
                assert_eq!(decoded, v, "{:?} order={:?}", v, order);
                assert_eq!(cur.remaining(), 0);
            }
        }
    }

    #[test]
    fn field_desc_round_trip_structure() {
        let desc = nt_scalar_double_desc();
        for order in [ByteOrder::Little, ByteOrder::Big] {
            let mut buf = Vec::new();
            encode_field_desc("", &desc, order, &mut buf);
            let mut cur = Cursor::new(buf.as_slice());
            let (name, dec) = decode_field_desc(&mut cur, order).unwrap();
            assert_eq!(name, "");
            assert_eq!(format!("{dec}"), format!("{desc}"));
        }
    }

    #[test]
    fn field_desc_round_trip_union() {
        let desc = FieldDesc::Union {
            struct_id: String::new(),
            variants: vec![
                (
                    "doubleValue".into(),
                    FieldDesc::ScalarArray(ScalarType::Double),
                ),
                ("intValue".into(), FieldDesc::ScalarArray(ScalarType::Int)),
            ],
        };
        for order in [ByteOrder::Little, ByteOrder::Big] {
            let mut buf = Vec::new();
            encode_type_desc(&desc, order, &mut buf);
            let mut cur = Cursor::new(buf.as_slice());
            let dec = decode_type_desc(&mut cur, order).unwrap();
            assert_eq!(format!("{dec}"), format!("{desc}"));
        }
    }

    #[test]
    fn field_desc_round_trip_structure_array() {
        let desc = FieldDesc::StructureArray {
            struct_id: "epics:nt/NTAttribute:1.0".into(),
            fields: vec![
                ("name".into(), FieldDesc::Scalar(ScalarType::String)),
                ("value".into(), FieldDesc::Variant),
            ]
            .into(),
        };
        for order in [ByteOrder::Little, ByteOrder::Big] {
            let mut buf = Vec::new();
            encode_type_desc(&desc, order, &mut buf);
            let mut cur = Cursor::new(buf.as_slice());
            let dec = decode_type_desc(&mut cur, order).unwrap();
            assert_eq!(format!("{dec}"), format!("{desc}"));
        }
    }

    /// PVX-21: a `StructA` whose element descriptor arrives as a type-cache
    /// marker (`0xFD` define-inline or `0xFE` reference) must decode, matching
    /// pvxs `dataencode.cpp:130-137` (which decodes the element through a full
    /// recursive `from_wire`, then validates the resolved code is `Struct`). A
    /// pvData-family peer (pvAccessCPP/Java, pva2pva) can cache an element
    /// struct independently of the array carrying it, so the element tag is
    /// not always the literal `0x80`.
    #[test]
    fn struct_array_element_accepts_type_cache_markers() {
        let element = FieldDesc::Structure {
            struct_id: "elem_t".into(),
            fields: vec![("x".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        };
        let expected = FieldDesc::StructureArray {
            struct_id: "elem_t".into(),
            fields: vec![("x".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        };
        for order in [ByteOrder::Little, ByteOrder::Big] {
            // Inline element struct descriptor bytes (`0x80 ...`).
            let mut elem_bytes = Vec::new();
            encode_type_desc(&element, order, &mut elem_bytes);
            let key: u16 = 7;
            let key_bytes = match order {
                ByteOrder::Little => key.to_le_bytes(),
                ByteOrder::Big => key.to_be_bytes(),
            };

            // (a) `0x88 0xFD <key> <inline struct>` — the StructA element
            //     defines a cache slot then supplies the struct inline.
            let mut define = vec![TAG_STRUCTURE_ARRAY, 0xFD];
            define.extend_from_slice(&key_bytes);
            define.extend_from_slice(&elem_bytes);
            let mut cache = TypeCache::new();
            let mut cur = Cursor::new(define.as_slice());
            let dec = decode_type_desc_cached(&mut cur, order, &mut cache)
                .expect("StructA with 0xFD-define element must decode");
            assert_eq!(dec, expected, "0xFD-define element ({order:?})");
            assert_eq!(
                cur.remaining(),
                0,
                "0xFD-define consumed all bytes ({order:?})"
            );

            // (b) `0x88 0xFE <key>` — the StructA element references the slot
            //     just cached.
            let mut reference = vec![TAG_STRUCTURE_ARRAY, 0xFE];
            reference.extend_from_slice(&key_bytes);
            let mut cur = Cursor::new(reference.as_slice());
            let dec = decode_type_desc_cached(&mut cur, order, &mut cache)
                .expect("StructA with 0xFE-reference element must decode");
            assert_eq!(dec, expected, "0xFE-reference element ({order:?})");
            assert_eq!(
                cur.remaining(),
                0,
                "0xFE-reference consumed all bytes ({order:?})"
            );
        }
    }

    /// PVX-21 union twin: a `UnionA` element delivered as a `0xFE` cache
    /// reference must decode (same recursive-element path as StructA).
    #[test]
    fn union_array_element_accepts_type_cache_reference() {
        let order = ByteOrder::Little;
        let element = FieldDesc::Union {
            struct_id: "u_t".into(),
            variants: vec![
                ("i".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("d".into(), FieldDesc::Scalar(ScalarType::Double)),
            ],
        };
        let expected = FieldDesc::UnionArray {
            struct_id: "u_t".into(),
            variants: vec![
                ("i".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("d".into(), FieldDesc::Scalar(ScalarType::Double)),
            ],
        };
        let key: u16 = 3;
        // Seed the cache with a standalone `0xFD <key> 0x81 ...` union define.
        let mut union_bytes = Vec::new();
        encode_type_desc(&element, order, &mut union_bytes);
        let mut seed = vec![0xFD];
        seed.extend_from_slice(&key.to_le_bytes());
        seed.extend_from_slice(&union_bytes);
        let mut cache = TypeCache::new();
        let mut cur = Cursor::new(seed.as_slice());
        decode_type_desc_cached(&mut cur, order, &mut cache).expect("seed union define decodes");

        // `0x89 0xFE <key>` — UnionA referencing the cached union element.
        let mut reference = vec![TAG_UNION_ARRAY, 0xFE];
        reference.extend_from_slice(&key.to_le_bytes());
        let mut cur = Cursor::new(reference.as_slice());
        let dec = decode_type_desc_cached(&mut cur, order, &mut cache)
            .expect("UnionA with 0xFE-reference element must decode");
        assert_eq!(dec, expected);
        assert_eq!(cur.remaining(), 0);
    }

    #[test]
    fn pv_field_round_trip_through_desc() {
        let desc = nt_scalar_double_desc();
        let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
        s.set("value", PvField::Scalar(ScalarValue::Double(42.5)));
        let mut alarm = PvStructure::new("alarm_t");
        alarm.set("severity", PvField::Scalar(ScalarValue::Int(0)));
        alarm.set("status", PvField::Scalar(ScalarValue::Int(0)));
        alarm.set("message", PvField::Scalar(ScalarValue::String("OK".into())));
        s.set("alarm", PvField::Structure(alarm));

        let value = PvField::Structure(s);
        let mut buf = Vec::new();
        encode_pv_field(&value, &desc, ByteOrder::Little, &mut buf).unwrap();
        let mut cur = Cursor::new(buf.as_slice());
        let dec = decode_pv_field(&desc, &mut cur, ByteOrder::Little).unwrap();
        assert_eq!(format!("{dec}"), format!("{value}"));
        assert_eq!(cur.remaining(), 0);
    }

    #[test]
    fn scalar_array_round_trip() {
        let desc = FieldDesc::ScalarArray(ScalarType::Int);
        let v = PvField::ScalarArray(vec![
            ScalarValue::Int(1),
            ScalarValue::Int(2),
            ScalarValue::Int(3),
        ]);
        let mut buf = Vec::new();
        encode_pv_field(&v, &desc, ByteOrder::Little, &mut buf).unwrap();
        let mut cur = Cursor::new(buf.as_slice());
        let dec = decode_pv_field(&desc, &mut cur, ByteOrder::Little).unwrap();
        // The decoder lands the typed fast path.
        match dec {
            PvField::ScalarArrayTyped(arr) => {
                assert_eq!(arr.as_ints().unwrap(), &[1, 2, 3]);
            }
            PvField::ScalarArray(items) => {
                assert_eq!(items.len(), 3);
                assert_eq!(items[0], ScalarValue::Int(1));
                assert_eq!(items[2], ScalarValue::Int(3));
            }
            other => panic!("expected ScalarArray or ScalarArrayTyped, got {other:?}"),
        }
    }

    #[test]
    fn union_round_trip() {
        let desc = FieldDesc::Union {
            struct_id: String::new(),
            variants: vec![
                ("intValue".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("doubleValue".into(), FieldDesc::Scalar(ScalarType::Double)),
            ],
        };
        let v = PvField::Union {
            selector: 1,
            variant_name: "doubleValue".into(),
            value: Box::new(PvField::Scalar(ScalarValue::Double(1.5))),
        };
        let mut buf = Vec::new();
        encode_pv_field(&v, &desc, ByteOrder::Little, &mut buf).unwrap();
        let mut cur = Cursor::new(buf.as_slice());
        let dec = decode_pv_field(&desc, &mut cur, ByteOrder::Little).unwrap();
        match dec {
            PvField::Union {
                selector,
                variant_name,
                value,
            } => {
                assert_eq!(selector, 1);
                assert_eq!(variant_name, "doubleValue");
                assert_eq!(*value, PvField::Scalar(ScalarValue::Double(1.5)));
            }
            other => panic!("expected union, got {other:?}"),
        }
    }

    #[test]
    fn variant_round_trip() {
        let desc = FieldDesc::Variant;
        let v = PvField::Variant(Box::new(VariantValue {
            desc: Some(FieldDesc::Scalar(ScalarType::Int)),
            value: PvField::Scalar(ScalarValue::Int(42)),
        }));
        let mut buf = Vec::new();
        encode_pv_field(&v, &desc, ByteOrder::Little, &mut buf).unwrap();
        let mut cur = Cursor::new(buf.as_slice());
        let dec = decode_pv_field(&desc, &mut cur, ByteOrder::Little).unwrap();
        match dec {
            PvField::Variant(vv) => {
                assert!(matches!(vv.value, PvField::Scalar(ScalarValue::Int(42))));
            }
            other => panic!("expected variant, got {other:?}"),
        }
    }

    // ── TypeStore (0xFD/0xFE) encode tests ──────────────────────────────

    #[test]
    fn cached_first_emission_starts_with_fd() {
        let desc = nt_scalar_double_desc();
        for order in [ByteOrder::Little, ByteOrder::Big] {
            let mut cache = EncodeTypeCache::new();
            let mut buf = Vec::new();
            encode_type_desc_cached(&desc, order, &mut cache, &mut buf);
            assert_eq!(buf[0], 0xFD, "first emission must define a slot");
            // cache holds outer NTScalar + nested alarm
            assert_eq!(cache.len(), 2);
        }
    }

    #[test]
    fn cached_second_emission_is_three_byte_reference() {
        let desc = nt_scalar_double_desc();
        let order = ByteOrder::Little;
        let mut cache = EncodeTypeCache::new();
        let mut first = Vec::new();
        encode_type_desc_cached(&desc, order, &mut cache, &mut first);

        let mut second = Vec::new();
        encode_type_desc_cached(&desc, order, &mut cache, &mut second);

        // Repeat must collapse to exactly 3 bytes: 0xFE + u16 slot.
        assert_eq!(second.len(), 3);
        assert_eq!(second[0], 0xFE);
        assert!(
            second.len() < first.len() / 4,
            "repeat must shrink dramatically (first={}, second={})",
            first.len(),
            second.len()
        );
    }

    #[test]
    fn cached_round_trip_through_decoder() {
        let desc = nt_scalar_double_desc();
        for order in [ByteOrder::Little, ByteOrder::Big] {
            let mut enc_cache = EncodeTypeCache::new();
            let mut buf = Vec::new();
            // Two consecutive INIT-like emissions on the same connection.
            encode_type_desc_cached(&desc, order, &mut enc_cache, &mut buf);
            encode_type_desc_cached(&desc, order, &mut enc_cache, &mut buf);

            let mut dec_cache = TypeCache::new();
            let mut cur = Cursor::new(buf.as_slice());
            let first = decode_type_desc_cached(&mut cur, order, &mut dec_cache).unwrap();
            let second = decode_type_desc_cached(&mut cur, order, &mut dec_cache).unwrap();
            assert_eq!(format!("{first}"), format!("{desc}"));
            assert_eq!(format!("{second}"), format!("{desc}"));
            assert_eq!(cur.remaining(), 0);
        }
    }

    #[test]
    fn cached_shares_nested_struct_across_outer_types() {
        // Two distinct outer descriptors that share an inner `alarm_t`.
        let alarm = FieldDesc::Structure {
            struct_id: "alarm_t".into(),
            fields: vec![
                ("severity".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("status".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("message".into(), FieldDesc::Scalar(ScalarType::String)),
            ]
            .into(),
        };
        let nt_double = FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![
                ("value".into(), FieldDesc::Scalar(ScalarType::Double)),
                ("alarm".into(), alarm.clone()),
            ]
            .into(),
        };
        let nt_int = FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![
                ("value".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("alarm".into(), alarm.clone()),
            ]
            .into(),
        };

        let order = ByteOrder::Little;
        let mut enc_cache = EncodeTypeCache::new();
        let mut buf = Vec::new();
        encode_type_desc_cached(&nt_double, order, &mut enc_cache, &mut buf);
        let len_after_first = buf.len();
        encode_type_desc_cached(&nt_int, order, &mut enc_cache, &mut buf);
        let len_after_second = buf.len();
        let second_size = len_after_second - len_after_first;

        // Second NTScalar should be smaller than the first because the
        // shared `alarm_t` body collapses to a 3-byte 0xFE reference.
        assert!(
            second_size < len_after_first,
            "shared inner struct should compress: first={}, second={}",
            len_after_first,
            second_size
        );

        let mut dec_cache = TypeCache::new();
        let mut cur = Cursor::new(buf.as_slice());
        let dec_double = decode_type_desc_cached(&mut cur, order, &mut dec_cache).unwrap();
        let dec_int = decode_type_desc_cached(&mut cur, order, &mut dec_cache).unwrap();
        assert_eq!(format!("{dec_double}"), format!("{nt_double}"));
        assert_eq!(format!("{dec_int}"), format!("{nt_int}"));
    }

    #[test]
    fn cached_does_not_wrap_scalars() {
        // Scalar tags are 1 byte inline; 0xFD/0xFE markers would inflate.
        let order = ByteOrder::Little;
        let mut cache = EncodeTypeCache::new();
        let mut buf = Vec::new();
        encode_type_desc_cached(
            &FieldDesc::Scalar(ScalarType::Double),
            order,
            &mut cache,
            &mut buf,
        );
        assert_eq!(buf, vec![ScalarType::Double.type_code()]);
        assert!(cache.is_empty());
    }

    #[test]
    fn fill_unmarked_carries_prior_for_unmarked_leaves() {
        // Two-leaf NTScalar-like struct: { value: Double, alarm: Int }.
        // Bit layout (depth-first): root=0, value=1, alarm=2.
        let desc = FieldDesc::Structure {
            struct_id: "test:S:1.0".into(),
            fields: vec![
                ("value".into(), FieldDesc::Scalar(ScalarType::Double)),
                ("alarm".into(), FieldDesc::Scalar(ScalarType::Int)),
            ]
            .into(),
        };

        let mut prior_struct = PvStructure::new("test:S:1.0");
        prior_struct
            .fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(1.0))));
        prior_struct
            .fields
            .push(("alarm".into(), PvField::Scalar(ScalarValue::Int(7))));
        let prior = PvField::Structure(prior_struct);

        // "Decoded" delta: value=42.0 marked, alarm absent (default 0).
        let mut decoded_struct = PvStructure::new("test:S:1.0");
        decoded_struct
            .fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(42.0))));
        decoded_struct
            .fields
            .push(("alarm".into(), PvField::Scalar(ScalarValue::Int(0))));
        let decoded = PvField::Structure(decoded_struct);

        let mut bs = crate::proto::BitSet::new();
        bs.set(1); // value bit only

        let merged = fill_unmarked_from_prior(&desc, &bs, 0, decoded, &prior);

        if let PvField::Structure(s) = merged {
            // value: from decoded (marked → fresh)
            assert!(matches!(
                s.get_field("value"),
                Some(PvField::Scalar(ScalarValue::Double(v))) if (*v - 42.0).abs() < 1e-9
            ));
            // alarm: carried over from prior (unmarked → prior wins)
            assert!(matches!(
                s.get_field("alarm"),
                Some(PvField::Scalar(ScalarValue::Int(7)))
            ));
        } else {
            panic!("merged must be Structure");
        }
    }

    #[test]
    fn fill_unmarked_keeps_decoded_when_marked() {
        let desc = FieldDesc::Scalar(ScalarType::Int);
        let prior = PvField::Scalar(ScalarValue::Int(99));
        let decoded = PvField::Scalar(ScalarValue::Int(42));
        let mut bs = crate::proto::BitSet::new();
        bs.set(0); // leaf bit set

        let merged = fill_unmarked_from_prior(&desc, &bs, 0, decoded, &prior);
        assert!(matches!(merged, PvField::Scalar(ScalarValue::Int(42))));
    }

    #[test]
    fn fill_unmarked_carries_prior_when_leaf_unmarked() {
        let desc = FieldDesc::Scalar(ScalarType::Int);
        let prior = PvField::Scalar(ScalarValue::Int(99));
        let decoded = PvField::Scalar(ScalarValue::Int(0));
        let bs = crate::proto::BitSet::new(); // no bits set

        let merged = fill_unmarked_from_prior(&desc, &bs, 0, decoded, &prior);
        assert!(matches!(merged, PvField::Scalar(ScalarValue::Int(99))));
    }

    /// Build a Structure tree nested `n` levels deep:
    /// `Struct { f0: Struct { f0: ... { f0: Scalar(Int) } } }`.
    fn nested_struct(n: u32) -> FieldDesc {
        let mut d = FieldDesc::Scalar(ScalarType::Int);
        for _ in 0..n {
            d = FieldDesc::Structure {
                struct_id: String::new(),
                fields: vec![("f0".into(), d)].into(),
            };
        }
        d
    }

    /// pvxs `dataencode.cpp:71` rejects FieldDesc with nesting depth >20.
    /// Rust must reach the same conclusion or a Rust client could ingest
    /// a 30-deep tree that the pvxs reference server would have rejected
    /// — interop divergence.
    #[test]
    fn decode_field_desc_caps_nesting_at_pvxs_parity_depth() {
        // depth = 20 (the cap) must decode fine.
        let ok = nested_struct(19); // 19 levels of Struct wrapping = depth 20 at innermost Struct's check
        let mut buf = Vec::new();
        encode_type_desc(&ok, ByteOrder::Little, &mut buf);
        let mut cur = Cursor::new(buf.as_slice());
        let decoded =
            decode_type_desc(&mut cur, ByteOrder::Little).expect("depth-20 descriptor must decode");
        assert_eq!(format!("{decoded}"), format!("{ok}"));

        // depth = 25 (>20) must be rejected: the per-level cap engages.
        let too_deep = nested_struct(25);
        let mut buf2 = Vec::new();
        encode_type_desc(&too_deep, ByteOrder::Little, &mut buf2);
        let mut cur2 = Cursor::new(buf2.as_slice());
        let err = decode_type_desc(&mut cur2, ByteOrder::Little)
            .expect_err("depth-25 descriptor must be rejected (pvxs parity)");
        let msg = format!("{err:?}");
        assert!(
            msg.contains("MAX_FIELD_DEPTH"),
            "expected MAX_FIELD_DEPTH error, got: {msg}"
        );
    }

    /// Value-decode recursion: a chain of nested `Any`
    /// *values* must be bounded by the same depth cap as the descriptor
    /// decoder. Each `0x82` (`TAG_VARIANT`) byte costs exactly one wire
    /// byte but one `decode_pv_field_at_depth` stack frame, so an
    /// unbounded run is a remote stack overflow — a hard SIGSEGV that the
    /// `catch(std::exception)`-equivalent dispatch guard cannot catch.
    /// It is reachable pre-auth: CONNECTION_VALIDATION decodes a
    /// peer-supplied value via `decode_pv_field`, whose top type may be
    /// `Any`. The descriptor-depth test above exercises only
    /// `decode_type_desc`; this feeds the `0x82` value-recursion vector
    /// through `decode_pv_field` directly.
    #[test]
    fn decode_pv_field_caps_nested_any_value_recursion() {
        // A 20-deep Any value (20 × `0x82` tags, terminated by a `0xFF`
        // null at depth 20) sits exactly at the cap and must decode.
        let mut ok = vec![TAG_VARIANT; 20];
        ok.push(0xFF);
        let mut cur = Cursor::new(ok.as_slice());
        decode_pv_field(&FieldDesc::Variant, &mut cur, ByteOrder::Little)
            .expect("depth-20 nested Any value must decode");

        // A longer run (>20) must be rejected by the depth guard, NOT by
        // EOF: 64 tags with no terminator faults at depth 21 while ~43
        // bytes remain unread, so the cap — not a short read — is what
        // stops the recursion.
        let too_deep = vec![TAG_VARIANT; 64];
        let mut cur2 = Cursor::new(too_deep.as_slice());
        let err = decode_pv_field(&FieldDesc::Variant, &mut cur2, ByteOrder::Little)
            .expect_err("a >20-deep nested Any value must be rejected");
        let msg = format!("{err:?}");
        assert!(
            msg.contains("MAX_FIELD_DEPTH"),
            "expected MAX_FIELD_DEPTH error, got: {msg}"
        );
    }

    // ── type-cache (0xFD/0xFE) resolved-tree bounds ──────────────────────

    /// Wrap `inner` in `w` single-field structs, outermost first on the wire:
    /// `struct{ x: struct{ x: ... inner } }`. Each layer is
    /// `0x80 0xFF 0x01 0x01 'x'` (TAG_STRUCTURE, null id, 1 field, name "x").
    #[cfg(test)]
    fn nest_structs(w: usize, inner: &[u8]) -> Vec<u8> {
        let mut b = inner.to_vec();
        for _ in 0..w {
            let mut s = vec![0x80u8, 0xFF, 0x01, 0x01, b'x'];
            s.extend_from_slice(&b);
            b = s;
        }
        b
    }

    /// A `0xFD <slot>` define carrying `body` as its inline descriptor (big
    /// endian slot key, matching the decode calls below).
    #[cfg(test)]
    fn define_frame(slot: u16, body: &[u8]) -> Vec<u8> {
        let mut f = vec![0xFDu8];
        f.extend_from_slice(&slot.to_be_bytes());
        f.extend_from_slice(body);
        f
    }

    /// A `0xFD`/`0xFE` chain must be bounded by the RESOLVED nesting depth,
    /// not just the wire-nesting the recursion `depth` guard counts: a slot
    /// whose body nests only a few structs but bottoms out in a `0xFE` to a
    /// previously-defined slot splices that slot's whole height in with no
    /// extra wire nesting. Without the resolved-height check a chain of such
    /// defines grows the tree one slot-height per define while the per-frame
    /// wire depth stays flat — a pre-auth stack-overflow vector (clone/drop
    /// of the resolved tree recurses). The ICSA-26-300-01 / pvDataCPP #109
    /// RecurseGuard bounds the same thing on the C++ side.
    #[test]
    fn typecache_reference_is_bounded_by_resolved_depth() {
        // 9 structs per define, each bottoming out in the previous slot:
        // slot 0 → height 9, slot 1 → 18 (both ≤ MAX_FIELD_DEPTH=20), slot 2
        // → 27, which must be refused.
        const W: usize = 9;
        let mut cache = TypeCache::new();

        // slot 0: 9 structs around an Int leaf.
        let s0 = define_frame(0, &nest_structs(W, &[0x22]));
        decode_type_desc_cached(&mut Cursor::new(s0.as_slice()), ByteOrder::Big, &mut cache)
            .expect("slot 0 (height 9) decodes");

        // slot 1: 9 structs around 0xFE(0) → resolved height 18, still fine.
        let r0 = [0xFEu8, 0x00, 0x00];
        let s1 = define_frame(1, &nest_structs(W, &r0));
        decode_type_desc_cached(&mut Cursor::new(s1.as_slice()), ByteOrder::Big, &mut cache)
            .expect("slot 1 (height 18) decodes");

        // slot 2: 9 structs around 0xFE(1) → resolved height 27 > 20: refused
        // while assembling the body, before the referenced subtree recurses.
        let r1 = [0xFEu8, 0x00, 0x01];
        let s2 = define_frame(2, &nest_structs(W, &r1));
        let err =
            decode_type_desc_cached(&mut Cursor::new(s2.as_slice()), ByteOrder::Big, &mut cache)
                .expect_err("slot 2 (height 27) must be refused");
        let msg = format!("{err:?}");
        assert!(
            msg.contains("MAX_FIELD_DEPTH"),
            "expected a depth-limit error, got: {msg}"
        );
    }

    /// A width-doubling (here ×10) `0xFE` chain inflates the node count
    /// exponentially in the resolved tree while costing a fixed handful of
    /// wire bytes per define: slot k is a struct whose ten members each
    /// reference slot k−1, so `nodes(k) = 1 + 10·nodes(k−1)`. A few hundred
    /// wire bytes would otherwise materialize a multi-gigabyte tree. The
    /// node-count check must refuse the chain within a handful of defines,
    /// and — because it fires as each member is folded in — after cloning at
    /// most one over-budget subtree rather than the whole tree.
    #[test]
    fn typecache_reference_is_bounded_by_node_count() {
        const M: u16 = 10; // members per define, all referencing the prior slot
        let mut cache = TypeCache::new();

        // slot 0: Int leaf (1 node).
        let s0 = define_frame(0, &[0x22]);
        decode_type_desc_cached(&mut Cursor::new(s0.as_slice()), ByteOrder::Big, &mut cache)
            .expect("slot 0 decodes");

        // nodes(k) = 1 + 10·nodes(k-1): 1, 11, 111, 1111, 11111, then 111111
        // which exceeds MAX_FIELD_NODES (65535) — refused no later than a few
        // defines in, proving the blow-up never reaches memory exhaustion.
        let mut rejected_at = None;
        for k in 1..=20u16 {
            let mut body = vec![0x80u8, 0xFF, M as u8];
            for i in 0..M {
                body.push(0x01);
                body.push(b'a' + i as u8);
                body.push(0xFE);
                body.extend_from_slice(&(k - 1).to_be_bytes());
            }
            let frame = define_frame(k, &body);
            match decode_type_desc_cached(
                &mut Cursor::new(frame.as_slice()),
                ByteOrder::Big,
                &mut cache,
            ) {
                Ok(_) => {}
                Err(e) => {
                    rejected_at = Some((k, format!("{e:?}")));
                    break;
                }
            }
        }
        let (k, msg) =
            rejected_at.expect("a ×10 width-doubling chain must be refused within 20 defines");
        assert!(
            msg.contains("MAX_FIELD_NODES"),
            "expected a node-count error, got: {msg}"
        );
        assert!(
            k <= 6,
            "a ×10 chain crosses 65535 nodes by slot 6; refused at slot {k}"
        );
    }

    // ── generic encode fallback ──────────────────────────────────

    /// `PvField::Null` against a Union descriptor must emit the `0xFF`
    /// null selector — not zero bytes — so the stream stays in sync.
    #[test]
    fn generic_null_union_round_trips() {
        let desc = FieldDesc::Union {
            struct_id: String::new(),
            variants: vec![
                ("intValue".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("doubleValue".into(), FieldDesc::Scalar(ScalarType::Double)),
            ],
        };
        for order in [ByteOrder::Little, ByteOrder::Big] {
            let mut buf = Vec::new();
            encode_pv_field(&PvField::Null, &desc, order, &mut buf).unwrap();
            assert_eq!(buf, vec![0xFF], "null union must encode as single 0xFF");
            let mut cur = Cursor::new(buf.as_slice());
            let dec = decode_pv_field(&desc, &mut cur, order).unwrap();
            assert!(
                matches!(dec, PvField::Union { selector: -1, .. }),
                "decoded {dec:?}"
            );
            assert_eq!(cur.remaining(), 0);
        }
    }

    /// `PvField::Null` against a Variant descriptor must emit `0xFF`.
    #[test]
    fn generic_null_variant_round_trips() {
        let desc = FieldDesc::Variant;
        for order in [ByteOrder::Little, ByteOrder::Big] {
            let mut buf = Vec::new();
            encode_pv_field(&PvField::Null, &desc, order, &mut buf).unwrap();
            assert_eq!(buf, vec![0xFF]);
            let mut cur = Cursor::new(buf.as_slice());
            let dec = decode_pv_field(&desc, &mut cur, order).unwrap();
            match dec {
                PvField::Variant(vv) => assert!(vv.desc.is_none()),
                other => panic!("expected null variant, got {other:?}"),
            }
            assert_eq!(cur.remaining(), 0);
        }
    }

    /// A bare `PvField::Scalar` handed against a `Variant` descriptor
    /// must encode `<inferred desc><value>` and round-trip — mirroring
    /// pvxs `to_wire_field` reading the value's stored descriptor.
    #[test]
    fn generic_bare_scalar_against_variant_desc() {
        let desc = FieldDesc::Variant;
        let value = PvField::Scalar(ScalarValue::Int(0x1234_5678));
        for order in [ByteOrder::Little, ByteOrder::Big] {
            let mut buf = Vec::new();
            encode_pv_field(&value, &desc, order, &mut buf).unwrap();
            assert!(!buf.is_empty(), "must not emit zero bytes");
            let mut cur = Cursor::new(buf.as_slice());
            let dec = decode_pv_field(&desc, &mut cur, order).unwrap();
            match dec {
                PvField::Variant(vv) => {
                    assert_eq!(vv.desc, Some(FieldDesc::Scalar(ScalarType::Int)));
                    assert_eq!(vv.value, PvField::Scalar(ScalarValue::Int(0x1234_5678)));
                }
                other => panic!("expected variant, got {other:?}"),
            }
            assert_eq!(cur.remaining(), 0);
        }
    }

    /// An Int under a Double goes out as the Double a put of it stores.
    #[test]
    fn a_scalar_of_another_type_is_converted() {
        let desc = FieldDesc::Scalar(ScalarType::Double);
        let value = PvField::Scalar(ScalarValue::Int(42));
        let mut buf = Vec::new();
        encode_pv_field(&value, &desc, ByteOrder::Little, &mut buf).unwrap();
        assert_eq!(buf.len(), 8, "must occupy a full f64 slot");
        let mut cur = Cursor::new(buf.as_slice());
        let dec = decode_pv_field(&desc, &mut cur, ByteOrder::Little).unwrap();
        assert_eq!(dec, PvField::Scalar(ScalarValue::Double(42.0)));
        assert_eq!(cur.remaining(), 0);
    }

    /// A string against an integer descriptor parses as pvxs `parseTo`.
    #[test]
    fn a_string_against_an_integer_descriptor_parses_at_base_zero() {
        let desc = FieldDesc::Scalar(ScalarType::Int);
        let value = PvField::Scalar(ScalarValue::String("010".into()));
        let mut buf = Vec::new();
        encode_pv_field(&value, &desc, ByteOrder::Little, &mut buf).unwrap();
        let mut cur = Cursor::new(buf.as_slice());
        let dec = decode_pv_field(&desc, &mut cur, ByteOrder::Little).unwrap();
        assert_eq!(dec, PvField::Scalar(ScalarValue::Int(8)));
    }

    /// As a put does, it goes to the first member it converts to, though a
    /// later one is of its very type.
    #[test]
    fn a_bare_value_goes_to_the_first_union_member_it_converts_to() {
        let desc = FieldDesc::Union {
            struct_id: String::new(),
            variants: vec![
                ("s".into(), FieldDesc::Scalar(ScalarType::String)),
                ("d".into(), FieldDesc::Scalar(ScalarType::Double)),
            ],
        };
        let value = PvField::Scalar(ScalarValue::Double(3.5));
        let mut buf = Vec::new();
        encode_pv_field(&value, &desc, ByteOrder::Little, &mut buf).unwrap();
        let mut cur = Cursor::new(buf.as_slice());
        let dec = decode_pv_field(&desc, &mut cur, ByteOrder::Little).unwrap();
        match dec {
            PvField::Union {
                selector, value, ..
            } => {
                assert_eq!(selector, 0);
                assert_eq!(*value, PvField::Scalar(ScalarValue::String("3.5".into())));
            }
            other => panic!("expected union, got {other:?}"),
        }
        assert_eq!(cur.remaining(), 0);
    }

    /// An `any` goes out as if the type its value has had been given with
    /// it: null only when it holds nothing, and refused when the value tells
    /// no type.
    #[test]
    fn an_any_without_a_type_goes_out_with_its_values_own() {
        let sent = |any: VariantValue| {
            let one = PvField::Variant(Box::new(any.clone()));
            let many = PvField::VariantArray(vec![Some(any)]);
            [(one, FieldDesc::Variant), (many, FieldDesc::VariantArray)].map(|(value, desc)| {
                let mut out = Vec::new();
                encode_pv_field(&value, &desc, ByteOrder::Little, &mut out).map(|()| out)
            })
        };
        let untyped = |value| VariantValue { desc: None, value };
        let int = |n| PvField::Scalar(ScalarValue::Int(n));
        let mut point = PvStructure::new("point_t");
        point.set("x", int(3));
        point.set("note", PvField::Variant(Box::new(VariantValue::null())));
        let point_t = FieldDesc::Structure {
            struct_id: "point_t".into(),
            fields: vec![
                ("x".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("note".into(), FieldDesc::Variant),
            ]
            .into(),
        };
        let doubles = [1.0, 2.0].map(ScalarValue::Double).to_vec();
        for (value, own) in [
            (int(72), FieldDesc::Scalar(ScalarType::Int)),
            (
                PvField::ScalarArray(doubles),
                FieldDesc::ScalarArray(ScalarType::Double),
            ),
            (
                PvField::scalar_array_double(Vec::new()),
                FieldDesc::ScalarArray(ScalarType::Double),
            ),
            (PvField::Structure(point), point_t),
            (
                PvField::Variant(Box::new(untyped(int(5)))),
                FieldDesc::Variant,
            ),
        ] {
            let typed = VariantValue {
                desc: Some(own),
                value: value.clone(),
            };
            assert_eq!(sent(untyped(value)), sent(typed));
        }

        assert_eq!(sent(VariantValue::null()), [Ok(vec![0xff]), Ok(vec![1, 0])]);
        for tells_none in [
            PvField::ScalarArray(Vec::new()),
            PvField::StructureArray(Vec::new()),
            PvField::Union {
                selector: 0,
                variant_name: "i".into(),
                value: Box::new(int(1)),
            },
        ] {
            assert!(sent(untyped(tells_none)).iter().all(Result::is_err));
        }
    }

    // ── CRITICAL 1: compressed-bitset structure delta semantics ──────────

    /// `{ value: Double, alarm: Struct { severity: Int, status: Int } }`.
    /// Bit layout (depth-first §5.4): root=0, value=1, alarm=2,
    /// severity=3, status=4. total_bits = 5.
    fn nested_alarm_desc() -> FieldDesc {
        FieldDesc::Structure {
            struct_id: "test:S:1.0".into(),
            fields: vec![
                ("value".into(), FieldDesc::Scalar(ScalarType::Double)),
                (
                    "alarm".into(),
                    FieldDesc::Structure {
                        struct_id: "alarm_t".into(),
                        fields: vec![
                            ("severity".into(), FieldDesc::Scalar(ScalarType::Int)),
                            ("status".into(), FieldDesc::Scalar(ScalarType::Int)),
                        ]
                        .into(),
                    },
                ),
            ]
            .into(),
        }
    }

    fn nested_alarm_value(value: f64, sev: i32, status: i32) -> PvField {
        let mut alarm = PvStructure::new("alarm_t");
        alarm
            .fields
            .push(("severity".into(), PvField::Scalar(ScalarValue::Int(sev))));
        alarm
            .fields
            .push(("status".into(), PvField::Scalar(ScalarValue::Int(status))));
        let mut root = PvStructure::new("test:S:1.0");
        root.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(value))));
        root.fields
            .push(("alarm".into(), PvField::Structure(alarm)));
        PvField::Structure(root)
    }

    /// `NTScalar<UInt32>` exactly as pvxs's `nt::NTScalar{TypeCode::UInt32}`
    /// builds it (`test/testxcode.cpp:88`): bits 0=root, 1=value,
    /// 2=alarm, 3=alarm.severity, 4=alarm.status, 5=alarm.message,
    /// 6=timeStamp, 7=timeStamp.secondsPastEpoch, 8=timeStamp.nanoseconds,
    /// 9=timeStamp.userTag.
    fn ntscalar_uint32_desc() -> FieldDesc {
        FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![
                ("value".into(), FieldDesc::Scalar(ScalarType::UInt)),
                (
                    "alarm".into(),
                    FieldDesc::Structure {
                        struct_id: "alarm_t".into(),
                        fields: vec![
                            ("severity".into(), FieldDesc::Scalar(ScalarType::Int)),
                            ("status".into(), FieldDesc::Scalar(ScalarType::Int)),
                            ("message".into(), FieldDesc::Scalar(ScalarType::String)),
                        ]
                        .into(),
                    },
                ),
                (
                    "timeStamp".into(),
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
                    },
                ),
            ]
            .into(),
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn ntscalar_uint32_value(
        value: u32,
        severity: i32,
        status: i32,
        message: &str,
        secs: i64,
        nsec: i32,
        user_tag: i32,
    ) -> PvField {
        let mut alarm = PvStructure::new("alarm_t");
        alarm.fields.push((
            "severity".into(),
            PvField::Scalar(ScalarValue::Int(severity)),
        ));
        alarm
            .fields
            .push(("status".into(), PvField::Scalar(ScalarValue::Int(status))));
        alarm.fields.push((
            "message".into(),
            PvField::Scalar(ScalarValue::String(message.into())),
        ));
        let mut ts = PvStructure::new("time_t");
        ts.fields.push((
            "secondsPastEpoch".into(),
            PvField::Scalar(ScalarValue::Long(secs)),
        ));
        ts.fields.push((
            "nanoseconds".into(),
            PvField::Scalar(ScalarValue::Int(nsec)),
        ));
        ts.fields.push((
            "userTag".into(),
            PvField::Scalar(ScalarValue::Int(user_tag)),
        ));
        let mut root = PvStructure::new("epics:nt/NTScalar:1.0");
        root.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::UInt(value))));
        root.fields
            .push(("alarm".into(), PvField::Structure(alarm)));
        root.fields
            .push(("timeStamp".into(), PvField::Structure(ts)));
        PvField::Structure(root)
    }

    /// pvxs `BitSet` compresses "all descendants set" into the parent
    /// structure bit. When that compressed parent bit is set but the
    /// descendant leaf bits are clear, the encoder must emit the WHOLE
    /// subtree and the decoder must consume it — otherwise the cursor
    /// desyncs and the next field decodes garbage.
    #[test]
    fn compressed_bitset_struct_bit_round_trips() {
        let desc = nested_alarm_desc();
        let value = nested_alarm_value(42.0, 2, 5);
        for order in [ByteOrder::Little, ByteOrder::Big] {
            // Compressed delta: only the `alarm` struct's own bit (2) is
            // set; its children (3, 4) are clear. value (bit 1) clear.
            let mut bs = crate::proto::BitSet::new();
            bs.set(2);

            let mut buf = Vec::new();
            encode_pv_field_with_bitset(&value, &desc, &bs, 0, order, &mut buf).unwrap();

            // The whole `alarm` subtree (2 Int = 8 bytes) must be emitted;
            // `value` (bit 1 clear) must NOT be.
            assert_eq!(buf.len(), 8, "alarm subtree only, order={order:?}");

            // Append a sentinel Int so a desynced decode would be caught.
            buf.put_i32(0x7EAD, order);

            let mut cur = Cursor::new(buf.as_slice());
            let decoded = decode_pv_field_with_bitset(&desc, &bs, 0, &mut cur, order).unwrap();
            if let PvField::Structure(s) = decoded {
                // alarm subtree decoded fresh from the wire.
                if let Some(PvField::Structure(a)) = s.get_field("alarm") {
                    assert!(matches!(
                        a.get_field("severity"),
                        Some(PvField::Scalar(ScalarValue::Int(2)))
                    ));
                    assert!(matches!(
                        a.get_field("status"),
                        Some(PvField::Scalar(ScalarValue::Int(5)))
                    ));
                } else {
                    panic!("alarm must be a Structure");
                }
            } else {
                panic!("decoded must be Structure");
            }
            // Cursor must sit exactly on the sentinel — proof the
            // subtree was fully consumed.
            assert_eq!(cur.get_i32(order).unwrap(), 0x7EAD, "cursor desync");
            assert_eq!(cur.remaining(), 0);
        }
    }

    /// `fill_unmarked_from_prior` must honour the compressed parent bit
    /// too: when the `alarm` struct bit is set the whole subtree was
    /// decoded fresh, so the merged value keeps the decoded subtree
    /// rather than carrying leaves over from `prior`.
    #[test]
    fn compressed_bitset_fill_unmarked_keeps_decoded_subtree() {
        let desc = nested_alarm_desc();
        let prior = nested_alarm_value(1.0, 9, 9);
        let decoded = nested_alarm_value(0.0, 2, 5);

        let mut bs = crate::proto::BitSet::new();
        bs.set(2); // alarm struct bit only (children clear)

        let merged = fill_unmarked_from_prior(&desc, &bs, 0, decoded, &prior);
        if let PvField::Structure(s) = merged {
            // value (bit 1 clear) → carried from prior.
            assert!(matches!(
                s.get_field("value"),
                Some(PvField::Scalar(ScalarValue::Double(v))) if (*v - 1.0).abs() < 1e-9
            ));
            // alarm subtree → kept from decoded (struct bit set).
            if let Some(PvField::Structure(a)) = s.get_field("alarm") {
                assert!(matches!(
                    a.get_field("severity"),
                    Some(PvField::Scalar(ScalarValue::Int(2)))
                ));
                assert!(matches!(
                    a.get_field("status"),
                    Some(PvField::Scalar(ScalarValue::Int(5)))
                ));
            } else {
                panic!("alarm must be a Structure");
            }
        } else {
            panic!("merged must be Structure");
        }
    }

    /// Single-leaf delta: only `alarm.severity` (bit 3) changed. The
    /// encoder emits just that 4-byte Int; the decoder consumes exactly
    /// it and default-fills the rest.
    #[test]
    fn single_leaf_bitset_round_trips() {
        let desc = nested_alarm_desc();
        let value = nested_alarm_value(42.0, 7, 5);
        for order in [ByteOrder::Little, ByteOrder::Big] {
            let mut bs = crate::proto::BitSet::new();
            bs.set(3); // alarm.severity only

            let mut buf = Vec::new();
            encode_pv_field_with_bitset(&value, &desc, &bs, 0, order, &mut buf).unwrap();
            assert_eq!(buf.len(), 4, "one Int leaf only, order={order:?}");

            buf.put_i32(0x7EAD, order); // sentinel

            let mut cur = Cursor::new(buf.as_slice());
            let decoded = decode_pv_field_with_bitset(&desc, &bs, 0, &mut cur, order).unwrap();
            if let PvField::Structure(s) = decoded {
                if let Some(PvField::Structure(a)) = s.get_field("alarm") {
                    assert!(matches!(
                        a.get_field("severity"),
                        Some(PvField::Scalar(ScalarValue::Int(7)))
                    ));
                    // status not marked → default 0.
                    assert!(matches!(
                        a.get_field("status"),
                        Some(PvField::Scalar(ScalarValue::Int(0)))
                    ));
                } else {
                    panic!("alarm must be a Structure");
                }
                // value not marked → default 0.0.
                assert!(matches!(
                    s.get_field("value"),
                    Some(PvField::Scalar(ScalarValue::Double(v))) if v.abs() < 1e-9
                ));
            } else {
                panic!("decoded must be Structure");
            }
            assert_eq!(cur.get_i32(order).unwrap(), 0x7EAD, "cursor desync");
            assert_eq!(cur.remaining(), 0);
        }
    }

    /// `marked_changed_bitset` marks each named path's
    /// whole subtree (assigned-not-changed), independent of any value
    /// diff. Structure desc: root=0, value(leaf)=1, alarm(struct)=2,
    /// alarm.severity=3, alarm.status=4.
    #[test]
    fn br_fr12_marked_changed_bitset_marks_target_subtrees() {
        let desc = nested_alarm_desc();

        // Leaf target: only its own bit.
        let m_value = marked_changed_bitset(&desc, &["value".to_string()]);
        assert!(m_value.get(1), "value leaf marked → bit 1");
        assert_eq!(m_value.count(), 1, "leaf target marks only itself");

        // Structure target: the node bit plus every descendant.
        let m_alarm = marked_changed_bitset(&desc, &["alarm".to_string()]);
        assert!(m_alarm.get(2), "alarm structure bit set");
        assert!(m_alarm.get(3), "alarm.severity set");
        assert!(m_alarm.get(4), "alarm.status set");
        assert_eq!(m_alarm.count(), 3, "whole alarm subtree marked");

        // Nested leaf via dotted path.
        let m_sev = marked_changed_bitset(&desc, &["alarm.severity".to_string()]);
        assert!(m_sev.get(3), "alarm.severity marked");
        assert_eq!(m_sev.count(), 1);

        // Empty target set and an unknown path both produce nothing.
        assert_eq!(marked_changed_bitset(&desc, &[]).count(), 0);
        assert_eq!(
            marked_changed_bitset(&desc, &[String::new()]).count(),
            0,
            "the empty path names the root, which is never a marked node"
        );
        assert_eq!(
            marked_changed_bitset(&desc, &["nope".to_string()]).count(),
            0,
            "unknown path marks nothing"
        );
    }

    /// `changed_bitset_paths` is the faithful inverse of
    /// `marked_changed_bitset`: it recovers the changed-leaf paths from a
    /// wire `changed` bitset, respecting parent-bit compression, so the
    /// PVA gateway can forward the upstream monitor's real changed leaves
    /// (pva2pva copies the upstream changedBitSet verbatim). Structure
    /// desc: root=0, value(leaf)=1, alarm(struct)=2, alarm.severity=3,
    /// alarm.status=4.
    #[test]
    fn changed_bitset_paths_inverts_marked_changed_bitset() {
        let desc = nested_alarm_desc();

        // Single leaf bit → its path; round-trips to exactly that bit.
        let mut bs = crate::proto::BitSet::new();
        bs.set(1);
        assert_eq!(changed_bitset_paths(&desc, &bs), vec!["value".to_string()]);
        let rt = marked_changed_bitset(&desc, &changed_bitset_paths(&desc, &bs));
        assert!(rt.get(1) && rt.count() == 1, "value round-trips to bit 1");

        // Two disjoint leaves (value + alarm.status) → both paths, exact
        // round trip to bits {1, 4}.
        let mut bs2 = crate::proto::BitSet::new();
        bs2.set(1);
        bs2.set(4);
        let mut paths2 = changed_bitset_paths(&desc, &bs2);
        paths2.sort();
        assert_eq!(
            paths2,
            vec!["alarm.status".to_string(), "value".to_string()]
        );
        let rt2 = marked_changed_bitset(&desc, &changed_bitset_paths(&desc, &bs2));
        assert!(
            rt2.get(1) && rt2.get(4) && rt2.count() == 2,
            "two leaves round-trip to bits {{1,4}}"
        );

        // Parent-bit compression: a set struct own-bit yields the parent
        // path (subtree not descended); round trip re-expands the subtree.
        let mut bs_parent = crate::proto::BitSet::new();
        bs_parent.set(2); // alarm struct own bit
        assert_eq!(
            changed_bitset_paths(&desc, &bs_parent),
            vec!["alarm".to_string()]
        );
        let expanded = marked_changed_bitset(&desc, &changed_bitset_paths(&desc, &bs_parent));
        assert!(
            expanded.get(2) && expanded.get(3) && expanded.get(4) && expanded.count() == 3,
            "parent path re-expands the whole alarm subtree"
        );

        // The root bit carries no path: the helper emits nothing (the
        // caller maps a set root bit to `marked == None` = full mask).
        let mut bs_root = crate::proto::BitSet::new();
        bs_root.set(0);
        assert!(changed_bitset_paths(&desc, &bs_root).is_empty());
    }

    /// Framing marks from bits frames exactly what framing their paths
    /// does, for every mark set and mask over a three-level descriptor.
    #[test]
    fn marked_bits_frame_what_their_paths_frame() {
        let leaf = || FieldDesc::Scalar(ScalarType::Int);
        let s = |fields: Vec<(&str, FieldDesc)>| FieldDesc::Structure {
            struct_id: String::new(),
            fields: fields
                .into_iter()
                .map(|(n, d)| (n.to_string(), d))
                .collect::<Vec<_>>()
                .into(),
        };
        let desc = s(vec![
            (
                "a",
                s(vec![
                    ("b", s(vec![("c", leaf()), ("d", leaf())])),
                    ("e", leaf()),
                ]),
            ),
            ("f", leaf()),
        ]);
        let bits = |n: u32| {
            let mut bs = crate::proto::BitSet::new();
            for b in (0..8).filter(|b| n & (1 << b) != 0) {
                bs.set(b);
            }
            bs
        };
        for m in 0..256 {
            for k in 0..256 {
                let (marks, mask) = (bits(m), bits(k));
                let by_bits = marked_bits_wire_changed_bitset(&desc, &marks, &mask);
                let paths = changed_bitset_paths(&desc, &marks);
                let by_paths = marked_wire_changed_bitset(&desc, &paths, &mask);
                assert_eq!(
                    by_bits.iter().collect::<Vec<_>>(),
                    by_paths.iter().collect::<Vec<_>>(),
                    "marks {m:#b} mask {k:#b}"
                );
            }
        }
    }

    /// Paths three levels deep come out whole after a sibling subtree, and
    /// bits past the descriptor name nothing. Bits: root=0, a=1, a.b=2,
    /// a.b.c=3, a.b.d=4, a.e=5, f=6.
    #[test]
    fn changed_bitset_paths_names_deep_nodes_exactly() {
        let leaf = || FieldDesc::Scalar(ScalarType::Int);
        let s = |fields: Vec<(&str, FieldDesc)>| FieldDesc::Structure {
            struct_id: String::new(),
            fields: fields
                .into_iter()
                .map(|(n, d)| (n.to_string(), d))
                .collect::<Vec<_>>()
                .into(),
        };
        let desc = s(vec![
            (
                "a",
                s(vec![
                    ("b", s(vec![("c", leaf()), ("d", leaf())])),
                    ("e", leaf()),
                ]),
            ),
            ("f", leaf()),
        ]);
        let paths = |bits: &[usize]| {
            let mut bs = crate::proto::BitSet::new();
            for &b in bits {
                bs.set(b);
            }
            changed_bitset_paths(&desc, &bs)
        };
        assert_eq!(paths(&[3, 5]), ["a.b.c", "a.e"]);
        assert_eq!(paths(&[4, 6]), ["a.b.d", "f"]);
        assert_eq!(paths(&[2, 3]), ["a.b"]);
        assert!(paths(&[7, 40]).is_empty());
    }

    /// Root bit set → the entire value (every leaf) is emitted and
    /// consumed, regardless of descendant bits.
    #[test]
    fn root_bit_set_emits_whole_value() {
        let desc = nested_alarm_desc();
        let value = nested_alarm_value(3.5, 1, 2);
        let order = ByteOrder::Little;
        let mut bs = crate::proto::BitSet::new();
        bs.set(0); // root only

        let mut buf = Vec::new();
        encode_pv_field_with_bitset(&value, &desc, &bs, 0, order, &mut buf).unwrap();
        // value(8) + severity(4) + status(4) = 16 bytes.
        assert_eq!(buf.len(), 16);

        let mut cur = Cursor::new(buf.as_slice());
        let decoded = decode_pv_field_with_bitset(&desc, &bs, 0, &mut cur, order).unwrap();
        assert_eq!(decoded, value);
        assert_eq!(cur.remaining(), 0);
    }

    /// `request2mask`'s matched-structure bit is a PERMISSION bit, not a
    /// select-whole-subtree bit. pvxs `to_wire_valid`
    /// (dataencode.cpp:414-439) sets a wire bit only where
    /// `store[bit].valid && mask[bit]`, and `Value::mark`
    /// (data.cpp:256-270) never makes a parent structure valid — so for
    /// `field(alarm.status)` pvxs emits the changed-bitset `{alarm.status}`
    /// and one `int32` of payload. `alarm.severity` is NOT shipped: the
    /// client did not select it.
    #[test]
    fn named_nested_struct_request_sends_only_the_named_leaf() {
        use crate::pv_request::request_to_mask;

        let desc = nested_alarm_desc(); // root=0,value=1,alarm=2,severity=3,status=4
        // pvRequest `field(alarm.status)`.
        let req = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![(
                "field".into(),
                FieldDesc::Structure {
                    struct_id: String::new(),
                    fields: vec![(
                        "alarm".into(),
                        FieldDesc::Structure {
                            struct_id: String::new(),
                            fields: vec![(
                                "status".into(),
                                FieldDesc::Structure {
                                    struct_id: String::new(),
                                    fields: Vec::new().into(),
                                },
                            )]
                            .into(),
                        },
                    )]
                    .into(),
                },
            )]
            .into(),
        };

        // request_to_mask names alarm (bit 2) + alarm.status (bit 4); the
        // root wildcard (bit 0) is set; severity (bit 3) and value
        // (bit 1) are NOT selected.
        let mask = request_to_mask(&desc, Some(&req)).unwrap();
        assert_eq!(mask.iter().collect::<Vec<_>>(), vec![0, 2, 4]);

        // Canonicalization is LEAF-enumerated: the `alarm` permission bit
        // (2) is dropped, only the selected leaf `alarm.status` (4)
        // survives. pvxs sets a wire bit only where the store is valid,
        // and only `alarm.status` was selected.
        let changed = canonical_changed_bitset(&desc, &mask);
        assert_eq!(
            changed.iter().collect::<Vec<_>>(),
            vec![4],
            "leaf bits only — pvxs to_wire_valid (dataencode.cpp:414-439) \
             emits `store[bit].valid && mask[bit]`, and Value::mark \
             (data.cpp:256-270) never validates a parent structure"
        );

        // GET-response round-trip: only the selected leaf is on the wire.
        let value = nested_alarm_value(42.0, 7, 5); // value, severity=7, status=5
        for order in [ByteOrder::Little, ByteOrder::Big] {
            let mut buf = Vec::new();
            encode_pv_field_with_bitset(&value, &desc, &changed, 0, order, &mut buf).unwrap();
            // alarm.status only (one Int = 4 bytes).
            assert_eq!(
                buf.len(),
                4,
                "alarm.status only; severity and value omitted, order={order:?}"
            );

            let mut cur = Cursor::new(buf.as_slice());
            let decoded = decode_pv_field_with_bitset(&desc, &changed, 0, &mut cur, order).unwrap();
            if let PvField::Structure(s) = decoded {
                // value not requested → default 0.0.
                assert!(matches!(
                    s.get_field("value"),
                    Some(PvField::Scalar(ScalarValue::Double(v))) if v.abs() < 1e-9
                ));
                if let Some(PvField::Structure(a)) = s.get_field("alarm") {
                    // severity was NOT selected → default 0, not the
                    // source's 7.
                    assert!(matches!(
                        a.get_field("severity"),
                        Some(PvField::Scalar(ScalarValue::Int(0)))
                    ));
                    assert!(matches!(
                        a.get_field("status"),
                        Some(PvField::Scalar(ScalarValue::Int(5)))
                    ));
                } else {
                    panic!("alarm must be a Structure");
                }
            } else {
                panic!("decoded must be Structure");
            }
            assert_eq!(cur.remaining(), 0);
        }
    }

    /// Mirror of pvxs `testpvreq.cpp:58-71`: `field(timeStamp,alarm.status)`
    /// against an NTScalar descriptor yields request mask
    /// {0,2,4,6,7,8,9}. The wire changed-bitset is the LEAF projection of
    /// that mask — `{4,7,8,9}`: `alarm.status` plus `timeStamp`'s three
    /// leaves (the bare `field(timeStamp)` selected the whole subtree, so
    /// its leaves are already in the mask). The `alarm` (2) and `timeStamp`
    /// (6) structure bits are permission bits and never reach the wire
    /// (`dataencode.cpp:414-439`, `data.cpp:256-270`).
    #[test]
    fn ntscalar_alarm_status_request_emits_leaf_bits() {
        use crate::pv_request::request_to_mask;

        let value_desc = FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![
                ("value".into(), FieldDesc::Scalar(ScalarType::String)),
                (
                    "alarm".into(),
                    FieldDesc::Structure {
                        struct_id: "alarm_t".into(),
                        fields: vec![
                            ("severity".into(), FieldDesc::Scalar(ScalarType::Int)),
                            ("status".into(), FieldDesc::Scalar(ScalarType::Int)),
                            ("message".into(), FieldDesc::Scalar(ScalarType::String)),
                        ]
                        .into(),
                    },
                ),
                (
                    "timeStamp".into(),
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
                    },
                ),
            ]
            .into(),
        };
        // pvRequest `field(timeStamp, alarm.status)`.
        let req = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![(
                "field".into(),
                FieldDesc::Structure {
                    struct_id: String::new(),
                    fields: vec![
                        (
                            "timeStamp".into(),
                            FieldDesc::Structure {
                                struct_id: String::new(),
                                fields: Vec::new().into(),
                            },
                        ),
                        (
                            "alarm".into(),
                            FieldDesc::Structure {
                                struct_id: String::new(),
                                fields: vec![(
                                    "status".into(),
                                    FieldDesc::Structure {
                                        struct_id: String::new(),
                                        fields: Vec::new().into(),
                                    },
                                )]
                                .into(),
                            },
                        ),
                    ]
                    .into(),
                },
            )]
            .into(),
        };

        let mask = request_to_mask(&value_desc, Some(&req)).unwrap();
        assert_eq!(
            mask.iter().collect::<Vec<_>>(),
            vec![0, 2, 4, 6, 7, 8, 9],
            "pvxs testpvreq.cpp:70 request mask"
        );

        let changed = canonical_changed_bitset(&value_desc, &mask);
        assert_eq!(
            changed.iter().collect::<Vec<_>>(),
            vec![4, 7, 8, 9],
            "leaf bits only — alarm.status (4) + timeStamp's three leaves \
             (7,8,9); the alarm (2) and timeStamp (6) permission bits are \
             not emitted, and value (1) is not requested"
        );
    }

    /// pvxs's own serialization regression, byte-for-byte:
    /// `test/testxcode.cpp:111-116` — on an `NTScalar<UInt32>`, assign
    /// `timeStamp.nanoseconds = 0xab` and `alarm.message = "hello world"`,
    /// then `to_wire_valid` yields
    /// `"\x02 \x01\x0bhello world\x00\x00\x00\xab"`:
    ///
    /// * `\x02` — BitMask length 2,
    /// * `\x20\x01` — bits {5, 8} = `alarm.message`, `timeStamp.nanoseconds`.
    ///   NOT bit 0 (root), NOT bit 2 (`alarm`), NOT bit 6 (`timeStamp`).
    /// * payload: `alarm.message` (length-prefixed string) then
    ///   `timeStamp.nanoseconds` (big-endian `int32` 0xab).
    ///
    /// This pins that the port's changed-bitset is leaf-enumerated. The
    /// test drives the marked-leaf path the QSRV monitor sources use
    /// ([`marked_changed_bitset`] → [`canonical_changed_bitset`]).
    #[test]
    fn to_wire_valid_marked_leaves_match_pvxs_testxcode() {
        let desc = ntscalar_uint32_desc();

        // Assign exactly what testxcode.cpp:111-112 assigns.
        let value = ntscalar_uint32_value(0, 0, 0, "hello world", 0, 0xab, 0);

        // Marked set = the two assigned leaves; request mask = wildcard.
        let marked = marked_changed_bitset(
            &desc,
            &[
                "timeStamp.nanoseconds".to_string(),
                "alarm.message".to_string(),
            ],
        );
        let changed = canonical_changed_bitset(&desc, &marked);
        assert_eq!(
            changed.iter().collect::<Vec<_>>(),
            vec![5, 8],
            "pvxs testxcode.cpp:116 BitMask bits"
        );

        // Big-endian: pvxs's testToBytes(true, ...) serializes big-endian.
        let mut buf = Vec::new();
        changed.write_into(ByteOrder::Big, &mut buf);
        encode_pv_field_with_bitset(&value, &desc, &changed, 0, ByteOrder::Big, &mut buf).unwrap();
        assert_eq!(
            buf,
            b"\x02\x20\x01\x0bhello world\x00\x00\x00\xab".to_vec(),
            "pvxs testxcode.cpp:113-116 to_wire_valid bytes"
        );

        // Same descriptor, every leaf valid (a wildcard pvRequest on a
        // freshly-read source value). pvxs enumerates all seven leaves;
        // there is no whole-structure compression, because no `store[bit]`
        // for a structure is ever `valid`.
        let wildcard =
            canonical_changed_bitset(&desc, &crate::proto::BitSet::all_set(desc.total_bits()));
        assert_eq!(
            wildcard.iter().collect::<Vec<_>>(),
            vec![1, 3, 4, 5, 7, 8, 9],
            "wildcard → leaf enumeration; NOT the root bit {{0}}"
        );

        // A bare `field(alarm)` — `request2mask`'s `mlookup.empty()` branch
        // (pvrequest.cpp:41-46) selects alarm's whole subtree, so its three
        // leaves land on the wire individually; the `alarm` bit (2) does
        // not.
        let mut bare_alarm = crate::proto::BitSet::new();
        for b in [0usize, 2, 3, 4, 5] {
            bare_alarm.set(b);
        }
        assert_eq!(
            canonical_changed_bitset(&desc, &bare_alarm)
                .iter()
                .collect::<Vec<_>>(),
            vec![3, 4, 5],
            "field(alarm) → alarm's leaves, not the alarm structure bit"
        );
    }

    // ── BUG 2: unbounded allocation from wire-supplied array length ──────

    /// A frame declaring a huge scalar-array length must fail fast
    /// instead of eagerly allocating gigabytes. The declared length far
    /// exceeds the bytes the frame can carry, so decode rejects it.
    #[test]
    fn oversized_scalar_array_length_rejected() {
        for st in [
            ScalarType::Double,
            ScalarType::Float,
            ScalarType::Long,
            ScalarType::ULong,
            ScalarType::Int,
            ScalarType::UInt,
            ScalarType::Short,
            ScalarType::UShort,
            ScalarType::Byte,
            ScalarType::UByte,
            ScalarType::Boolean,
        ] {
            for order in [ByteOrder::Little, ByteOrder::Big] {
                let desc = FieldDesc::ScalarArray(st);
                // Hostile frame: Size-encoded length 0xFFFF_FFFF then a
                // handful of payload bytes. ~9 bytes total.
                let mut buf = Vec::new();
                encode_size_into(u32::MAX, order, &mut buf);
                buf.extend_from_slice(&[0u8; 4]);

                let mut cur = Cursor::new(buf.as_slice());
                let res = decode_pv_field(&desc, &mut cur, order);
                assert!(
                    res.is_err(),
                    "huge length must be rejected for {st:?} order={order:?}"
                );
            }
        }
    }

    /// A correctly-sized scalar array still decodes fine after the
    /// length-bound check.
    #[test]
    fn well_sized_scalar_array_still_decodes() {
        let desc = FieldDesc::ScalarArray(ScalarType::Int);
        for order in [ByteOrder::Little, ByteOrder::Big] {
            let value = PvField::ScalarArrayTyped(TypedScalarArray::Int(vec![1, 2, 3, -4].into()));
            let mut buf = Vec::new();
            encode_pv_field(&value, &desc, order, &mut buf).unwrap();
            let mut cur = Cursor::new(buf.as_slice());
            let decoded = decode_pv_field(&desc, &mut cur, order).unwrap();
            assert_eq!(decoded, value);
            assert_eq!(cur.remaining(), 0);
        }
    }

    /// Duplicate `0xFD` definition of an already-bound slot must NOT
    /// overwrite it: pvxs `std::map::emplace` keeps the first definition,
    /// so a later `0xFE` reference resolves to the original descriptor.
    /// The field carrying the second `0xFD` still decodes as its inline
    /// descriptor.
    #[test]
    fn duplicate_typecache_slot_keeps_first_definition() {
        for order in [ByteOrder::Little, ByteOrder::Big] {
            // Inline wire bytes for the two descriptors.
            let mut int_bytes = Vec::new();
            encode_type_desc(&FieldDesc::Scalar(ScalarType::Int), order, &mut int_bytes);
            let mut dbl_bytes = Vec::new();
            encode_type_desc(
                &FieldDesc::Scalar(ScalarType::Double),
                order,
                &mut dbl_bytes,
            );

            let mut buf = Vec::new();
            // 0xFD define slot 1 = Int
            buf.put_u8(0xFD);
            buf.put_u16(1, order);
            buf.extend_from_slice(&int_bytes);
            // 0xFD define slot 1 again = Double (duplicate)
            buf.put_u8(0xFD);
            buf.put_u16(1, order);
            buf.extend_from_slice(&dbl_bytes);
            // 0xFE reference slot 1
            buf.put_u8(0xFE);
            buf.put_u16(1, order);

            let mut cur = Cursor::new(buf.as_slice());
            let mut cache = TypeCache::new();
            // First define: current field is Int; slot 1 := Int.
            let d1 = decode_type_desc_cached(&mut cur, order, &mut cache).unwrap();
            assert_eq!(d1, FieldDesc::Scalar(ScalarType::Int));
            // Second define: current field is the inline Double, but the
            // slot is NOT overwritten (emplace no-op).
            let d2 = decode_type_desc_cached(&mut cur, order, &mut cache).unwrap();
            assert_eq!(d2, FieldDesc::Scalar(ScalarType::Double));
            // Reference resolves to the FIRST definition (Int), not Double.
            let d3 = decode_type_desc_cached(&mut cur, order, &mut cache).unwrap();
            assert_eq!(
                d3,
                FieldDesc::Scalar(ScalarType::Int),
                "0xFE must resolve to the first 0xFD definition (pvxs emplace)"
            );
            assert_eq!(cur.remaining(), 0);
        }
    }

    fn member(name: &str, d: FieldDesc) -> (String, FieldDesc) {
        (name.into(), d)
    }

    fn holding(fields: Vec<(&str, PvField)>) -> PvStructure {
        let mut s = PvStructure::new("");
        s.fields = fields.into_iter().map(|(n, v)| (n.into(), v)).collect();
        s
    }

    fn text(t: &str) -> PvField {
        PvField::Scalar(ScalarValue::String(t.into()))
    }

    fn one_of(selector: i32, name: &str, value: PvField) -> UnionItem {
        UnionItem {
            selector,
            variant_name: name.into(),
            value,
        }
    }

    fn any_of(desc: Option<FieldDesc>, value: PvField) -> VariantValue {
        VariantValue { desc, value }
    }

    /// Every place a value can be, holding what its type does not take: the
    /// error says where and what, and nothing of the value is left behind.
    #[test]
    fn a_value_that_does_not_convert_is_refused_where_it_stands() {
        let double = || FieldDesc::Scalar(ScalarType::Double);
        let variants = || {
            vec![
                member("d", double()),
                member("s", FieldDesc::Scalar(ScalarType::Int)),
            ]
        };
        let (id, fields) = (String::new, || vec![member("x", double())].into());
        let row = |v| Some(holding(vec![("x", v)]));
        let union = |i: UnionItem| PvField::Union {
            selector: i.selector,
            variant_name: i.variant_name,
            value: Box::new(i.value),
        };
        let one = PvField::Scalar(ScalarValue::Double(1.0));
        let rows = FieldDesc::StructureArray {
            struct_id: id(),
            fields: fields(),
        };
        let items = FieldDesc::UnionArray {
            struct_id: id(),
            variants: variants(),
        };
        let choice = FieldDesc::Union {
            struct_id: id(),
            variants: variants(),
        };
        let row_type = FieldDesc::Structure {
            struct_id: id(),
            fields: fields(),
        };
        let doubles = FieldDesc::ScalarArray(ScalarType::Double);
        let cases = [
            (double(), text("abc"), "double with string in field 'v'"),
            (double(), PvField::Null, "double with any in field 'v'"),
            (
                double(),
                PvField::Structure(PvStructure::new("")),
                "double with structure in field 'v'",
            ),
            (
                doubles.clone(),
                text("abc"),
                "double[] with string in field 'v'",
            ),
            (
                doubles.clone(),
                PvField::Null,
                "double[] with any in field 'v'",
            ),
            (
                doubles,
                PvField::ScalarArray(vec![
                    ScalarValue::Double(1.0),
                    ScalarValue::String("abc".into()),
                ]),
                "double[] with double[] in field 'v'",
            ),
            (
                row_type.clone(),
                one.clone(),
                "structure with double in field 'v'",
            ),
            (
                row_type.clone(),
                PvField::Structure(row(text("abc")).unwrap()),
                "double with string in field 'v.x'",
            ),
            (
                row_type,
                PvField::Structure(holding(vec![("x", one.clone()), ("y", one.clone())])),
                ": the type has no field 'y' in field 'v'",
            ),
            (
                rows.clone(),
                one.clone(),
                "structure[] with double in field 'v'",
            ),
            (
                rows.clone(),
                PvField::Null,
                "structure[] with any in field 'v'",
            ),
            (
                rows,
                PvField::StructureArray(vec![row(one.clone()), None, row(text("abc"))]),
                "double with string in field 'v[2].x'",
            ),
            (
                choice.clone(),
                union(one_of(7, "", one.clone())),
                "union with union in field 'v'",
            ),
            (
                choice.clone(),
                union(one_of(0, "d", text("abc"))),
                "double with string in field 'v->d'",
            ),
            (
                choice,
                PvField::Structure(PvStructure::new("")),
                "union with structure in field 'v'",
            ),
            (
                items.clone(),
                PvField::Null,
                "union[] with any in field 'v'",
            ),
            (
                items.clone(),
                PvField::UnionArray(vec![None, Some(one_of(7, "", one.clone()))]),
                "union with union in field 'v[1]'",
            ),
            (
                items,
                PvField::UnionArray(vec![Some(one_of(0, "d", text("abc")))]),
                "double with string in field 'v[0]->d'",
            ),
            (
                FieldDesc::Variant,
                PvField::Variant(Box::new(any_of(Some(double()), text("abc")))),
                "double with string in field 'v'",
            ),
            (
                FieldDesc::Variant,
                PvField::StructureArray(Vec::new()),
                "any with structure[] in field 'v'",
            ),
            (
                FieldDesc::Variant,
                PvField::ScalarArray(Vec::new()),
                "any with double[] in field 'v'",
            ),
            (
                FieldDesc::VariantArray,
                PvField::Null,
                "any[] with any in field 'v'",
            ),
            (
                FieldDesc::VariantArray,
                PvField::VariantArray(vec![None, Some(any_of(Some(double()), text("abc")))]),
                "double with string in field 'v[1]'",
            ),
        ];
        for (d, v, want) in cases {
            let desc = FieldDesc::Structure {
                struct_id: String::new(),
                fields: vec![member("before", double()), member("v", d)].into(),
            };
            let whole = PvField::Structure(holding(vec![("before", one.clone()), ("v", v)]));
            let marked = |bit| {
                let mut b = crate::proto::BitSet::new();
                b.set(bit);
                b
            };
            let want = format!("Unable to assign {want}").replace("assign :", "assign:");
            for order in [ByteOrder::Little, ByteOrder::Big] {
                let mut out = vec![7];
                let e = encode_pv_field(&whole, &desc, order, &mut out).unwrap_err();
                assert_eq!((e.to_string(), &out[..]), (want.clone(), &[7][..]));
                for bit in [0, 2] {
                    let sent = encode_pv_field_with_bitset(
                        &whole,
                        &desc,
                        &marked(bit),
                        0,
                        order,
                        &mut out,
                    );
                    assert_eq!(
                        (sent.unwrap_err().to_string(), &out[..]),
                        (want.clone(), &[7][..])
                    );
                }
                encode_pv_field_with_bitset(&whole, &desc, &marked(1), 0, order, &mut out)
                    .expect("what is not marked is not sent");
            }
        }
    }

    /// What a type allows a value to leave unset still goes out as that.
    #[test]
    fn what_a_type_leaves_unset_is_sent_as_its_default_or_null() {
        let double = || FieldDesc::Scalar(ScalarType::Double);
        let choice = FieldDesc::Union {
            struct_id: String::new(),
            variants: vec![member("d", double()), member("a", FieldDesc::Variant)],
        };
        let union = |selector, value| PvField::Union {
            selector,
            variant_name: String::new(),
            value: Box::new(value),
        };
        let lacks = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![member("x", FieldDesc::Scalar(ScalarType::Byte))].into(),
        };
        for (d, v, want) in [
            (lacks, PvField::Structure(PvStructure::new("")), &[0u8][..]),
            (choice.clone(), PvField::Null, &[0xFF]),
            (choice.clone(), union(-1, PvField::Null), &[0xFF]),
            (choice.clone(), union(0, PvField::Null), &[0xFF]),
            (choice, union(1, PvField::Null), &[1, 0xFF]),
            (FieldDesc::Variant, PvField::Null, &[0xFF]),
            (
                FieldDesc::Variant,
                PvField::Variant(Box::new(any_of(None, PvField::Null))),
                &[0xFF],
            ),
            (
                FieldDesc::VariantArray,
                PvField::VariantArray(vec![None, Some(any_of(None, PvField::Null))]),
                &[2, 0, 0],
            ),
        ] {
            let mut out = Vec::new();
            encode_pv_field(&v, &d, ByteOrder::Little, &mut out).unwrap();
            assert_eq!(out, want, "{v:?} as {d}");
        }
    }

    /// Regression: a Variant whose inner descriptor is a 0xFE
    /// back-reference must resolve against the connection-scope cache, not
    /// a fresh empty cache. Wire layout:
    ///   peek(0xFE) != 0xFF → push back → decode_type_desc_cached reads
    ///   0xFE + u16 slot key → cache lookup → Int descriptor → Int value.
    #[test]
    fn pva_r3_nested_variant_uses_typecache() {
        // Simulate a connection-scope cache already populated by an earlier
        // frame: slot 5 = Int (the 0xFD define arrived in a prior message).
        let mut cache = TypeCache::new();
        cache.insert(5, CachedType::new(FieldDesc::Scalar(ScalarType::Int)));

        // Variant wire bytes: 0xFE (backref), slot=5 (LE u16), Int value=42 (LE i32).
        let buf: &[u8] = &[0xFEu8, 0x05, 0x00, 0x2A, 0x00, 0x00, 0x00];
        let desc = FieldDesc::Variant;

        // With shared cache: 0xFE resolves to Int, value decodes to 42.
        let mut cur = Cursor::new(buf);
        let got = decode_pv_field_cached(&desc, &mut cur, ByteOrder::Little, &mut cache).unwrap();
        match got {
            PvField::Variant(vv) => {
                assert_eq!(vv.desc, Some(FieldDesc::Scalar(ScalarType::Int)));
                assert!(matches!(vv.value, PvField::Scalar(ScalarValue::Int(42))));
            }
            other => panic!("expected Variant, got {other:?}"),
        }
        assert_eq!(cur.remaining(), 0);

        // Without shared cache: decode_pv_field creates an empty cache internally,
        // so the 0xFE reference to slot 5 is a cache miss → error.
        let mut cur2 = Cursor::new(buf);
        let err = decode_pv_field(&desc, &mut cur2, ByteOrder::Little);
        assert!(
            err.is_err(),
            "must fail: 0xFE ref without prior 0xFD define in same call"
        );
    }

    // ---- prune_to_marked: mark-bit-driven group apply primitive ----

    fn two_member_group_desc() -> FieldDesc {
        // Depth-first bit numbering: root = 0, member `a` = 1, `b` = 2.
        FieldDesc::Structure {
            struct_id: "group".into(),
            fields: vec![
                ("a".into(), FieldDesc::Scalar(ScalarType::Long)),
                ("b".into(), FieldDesc::Scalar(ScalarType::Long)),
            ]
            .into(),
        }
    }

    fn two_member_delta() -> PvField {
        let mut s = PvStructure::new("group");
        s.fields
            .push(("a".into(), PvField::Scalar(ScalarValue::Long(11))));
        s.fields
            .push(("b".into(), PvField::Scalar(ScalarValue::Long(0))));
        PvField::Structure(s)
    }

    #[test]
    fn prune_to_marked_keeps_only_marked_member() {
        let desc = two_member_group_desc();
        let mut changed = crate::proto::BitSet::new();
        changed.set(1); // member `a` only
        let pruned = prune_to_marked(&desc, &changed, 0, &two_member_delta());
        let s = match pruned {
            Some(PvField::Structure(s)) => s,
            other => panic!("expected a structure, got {other:?}"),
        };
        assert!(
            s.get_field("a").is_some(),
            "marked member a must be present"
        );
        assert!(
            s.get_field("b").is_none(),
            "unmarked member b must be dropped"
        );
    }

    #[test]
    fn prune_to_marked_nothing_marked_is_none() {
        let desc = two_member_group_desc();
        let changed = crate::proto::BitSet::new(); // nothing set
        assert!(
            prune_to_marked(&desc, &changed, 0, &two_member_delta()).is_none(),
            "an unmarked delta prunes to None (nothing to apply)"
        );
    }

    #[test]
    fn prune_to_marked_root_bit_keeps_whole_subtree() {
        // Own structure bit set → pvxs BitSet compression: the whole
        // subtree was sent fresh, so every member is kept.
        let desc = two_member_group_desc();
        let mut changed = crate::proto::BitSet::new();
        changed.set(0);
        let pruned = prune_to_marked(&desc, &changed, 0, &two_member_delta());
        let s = match pruned {
            Some(PvField::Structure(s)) => s,
            other => panic!("expected a structure, got {other:?}"),
        };
        assert!(s.get_field("a").is_some() && s.get_field("b").is_some());
    }

    // ---- decode_pv_field_with_bitset_into: scratch-reuse decode ----

    /// Boundary: marked leaf overwritten, unmarked leaf untouched. The
    /// unmarked slot deliberately holds a non-default sentinel (99) to
    /// prove the in-place decode does not rebuild it.
    #[test]
    fn decode_into_overwrites_marked_and_keeps_unmarked() {
        let desc = two_member_group_desc();
        let mut changed = crate::proto::BitSet::new();
        changed.set(1); // member `a` only
        // Wire bytes: just the marked `a` leaf (Long 42).
        let mut wire = Vec::new();
        encode_scalar_value(&ScalarValue::Long(42), ByteOrder::Little, &mut wire);

        let mut dst = two_member_delta(); // a=11, b=0
        if let PvField::Structure(s) = &mut dst {
            s.fields[1].1 = PvField::Scalar(ScalarValue::Long(99)); // stale sentinel
        }
        let mut cur = Cursor::new(wire.as_slice());
        let mut cache = TypeCache::new();
        decode_pv_field_with_bitset_into(
            &mut dst,
            &desc,
            &changed,
            0,
            &mut cur,
            ByteOrder::Little,
            &mut cache,
        )
        .unwrap();
        assert_eq!(
            cur.remaining(),
            0,
            "cursor must consume exactly the marked leaf"
        );
        let s = match &dst {
            PvField::Structure(s) => s,
            other => panic!("expected structure, got {other:?}"),
        };
        assert_eq!(
            s.get_field("a"),
            Some(&PvField::Scalar(ScalarValue::Long(42))),
            "marked leaf must carry the decoded value"
        );
        assert_eq!(
            s.get_field("b"),
            Some(&PvField::Scalar(ScalarValue::Long(99))),
            "unmarked leaf must keep its previous (stale) value untouched"
        );
    }

    /// Boundary: nothing marked → dst untouched, no bytes consumed.
    #[test]
    fn decode_into_nothing_marked_leaves_dst_and_cursor() {
        let desc = two_member_group_desc();
        let changed = crate::proto::BitSet::new();
        let mut dst = two_member_delta();
        let before = dst.clone();
        let wire: [u8; 0] = [];
        let mut cur = Cursor::new(&wire[..]);
        let mut cache = TypeCache::new();
        decode_pv_field_with_bitset_into(
            &mut dst,
            &desc,
            &changed,
            0,
            &mut cur,
            ByteOrder::Little,
            &mut cache,
        )
        .unwrap();
        assert_eq!(dst, before);
    }

    /// Boundary: root bit set (pvxs BitSet compression) and shape-mismatch
    /// fallback must both yield exactly what the allocating decoder yields
    /// from the same bytes.
    #[test]
    fn decode_into_matches_allocating_decoder() {
        let desc = two_member_group_desc();
        for (mark_root, dst_seed) in [
            (true, two_member_delta()),
            (false, PvField::Null), // shape mismatch → fallback path
        ] {
            let mut changed = crate::proto::BitSet::new();
            if mark_root {
                changed.set(0);
            } else {
                changed.set(1);
                changed.set(2);
            }
            let mut wire = Vec::new();
            encode_scalar_value(&ScalarValue::Long(7), ByteOrder::Little, &mut wire);
            encode_scalar_value(&ScalarValue::Long(8), ByteOrder::Little, &mut wire);

            let mut dst = dst_seed;
            let mut cur = Cursor::new(wire.as_slice());
            let mut cache = TypeCache::new();
            decode_pv_field_with_bitset_into(
                &mut dst,
                &desc,
                &changed,
                0,
                &mut cur,
                ByteOrder::Little,
                &mut cache,
            )
            .unwrap();

            let mut cur2 = Cursor::new(wire.as_slice());
            let mut cache2 = TypeCache::new();
            let allocated = decode_pv_field_with_bitset_cached(
                &desc,
                &changed,
                0,
                &mut cur2,
                ByteOrder::Little,
                &mut cache2,
            )
            .unwrap();
            assert_eq!(dst, allocated, "mark_root={mark_root}");
            assert_eq!(cur.position(), cur2.position(), "mark_root={mark_root}");
        }
    }

    /// PVA-89: a `ScalarValue::String` carrying non-UTF-8 bytes must
    /// survive `encode_scalar_value` → `decode_scalar_value` byte-for-byte.
    /// pvxs stores `std::string((char*)buf,len)` with no UTF-8 validation
    /// (`pvaproto.h:403`); the Rust port preserves the raw bytes in
    /// `PvString` so a gateway pass-through is lossless. Covers both
    /// endianesses (the size prefix is the only endian-sensitive part).
    #[test]
    fn scalar_string_value_round_trips_non_utf8_losslessly() {
        // 0xFF would be the null marker as a *size* byte, but here it is
        // payload (the size prefix precedes it), so it must come back verbatim.
        let raw = vec![0xff, 0x00, 0x80, b'h', b'i', 0xfe, 0xc3, 0x28];
        for order in [ByteOrder::Little, ByteOrder::Big] {
            let original = ScalarValue::String(PvString::from_bytes(raw.clone()));
            let mut out = Vec::new();
            encode_scalar_value(&original, order, &mut out);
            let mut cur = Cursor::new(out.as_slice());
            let decoded = decode_scalar_value(ScalarType::String, &mut cur, order).unwrap();
            match &decoded {
                ScalarValue::String(s) => assert_eq!(
                    s.as_bytes(),
                    raw.as_slice(),
                    "scalar String value must round-trip raw bytes ({order:?})"
                ),
                other => panic!("expected String, got {other:?}"),
            }
            assert_eq!(original, decoded, "value equality preserved ({order:?})");
        }
    }

    /// PVA-89: a `TypedScalarArray::String` element carrying non-UTF-8
    /// bytes must survive `encode_typed_scalar_array` →
    /// `decode_typed_scalar_array` byte-for-byte, including an empty
    /// element (single `0x00` size byte) and a mixed UTF-8 element.
    #[test]
    fn string_array_value_round_trips_non_utf8_losslessly() {
        let elems: Vec<PvString> = vec![
            PvString::from_bytes(vec![0xff, 0xfe, 0x80]),
            PvString::new(),
            PvString::from_bytes("ascii".as_bytes().to_vec()),
            PvString::from_bytes(vec![0xc3, 0x28, 0x00, b'z']),
        ];
        for order in [ByteOrder::Little, ByteOrder::Big] {
            let arr = TypedScalarArray::String(elems.clone().into());
            let mut out = Vec::new();
            encode_typed_scalar_array(&arr, order, &mut out);
            let mut cur = Cursor::new(out.as_slice());
            let decoded =
                decode_typed_scalar_array(ScalarType::String, elems.len(), &mut cur, order)
                    .unwrap()
                    .expect("String element type is covered by the typed fast path");
            match decoded {
                TypedScalarArray::String(got) => {
                    assert_eq!(
                        got.len(),
                        elems.len(),
                        "element count preserved ({order:?})"
                    );
                    for (i, (g, e)) in got.iter().zip(elems.iter()).enumerate() {
                        assert_eq!(
                            g.as_bytes(),
                            e.as_bytes(),
                            "String array element {i} must round-trip raw bytes ({order:?})"
                        );
                    }
                }
                other => panic!("expected String array, got {other:?}"),
            }
        }
    }

    /// Every fixed-width element type round-trips byte for byte in both
    /// byte orders, from any source alignment, and the wire holds each
    /// element in that order: on this host one order is the memcpy, the
    /// other `copy_byte_reversed`.
    #[test]
    fn fixed_width_arrays_round_trip_byte_exact_in_both_orders() {
        fn check<T: Pod + Send + Sync + 'static, const N: usize>(
            st: ScalarType,
            wrap: fn(crate::pvdata::PvArray<T>) -> TypedScalarArray,
            from_le: fn([u8; N]) -> T,
            to_be: fn(T) -> [u8; N],
            to_le: fn(T) -> [u8; N],
        ) {
            let mut seed = 0x9E37_79B9_7F4A_7C15u64;
            let mut next = || {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                seed
            };
            for count in [0, 1, 3, 17, 65, 1001, 4099] {
                let values: Vec<T> = (0..count)
                    .map(|_| from_le(next().to_le_bytes()[..N].try_into().unwrap()))
                    .collect();
                for (order, wire) in [(ByteOrder::Big, to_be), (ByteOrder::Little, to_le)] {
                    let at = format!("{st:?} x{count} {order:?}");
                    let mut out = Vec::new();
                    encode_typed_scalar_array(&wrap(values.clone().into()), order, &mut out);
                    let want: Vec<u8> = values.iter().flat_map(|&v| wire(v)).collect();
                    assert_eq!(out, want, "{at}: wire");
                    for offset in [0, 1, 3] {
                        let mut buf = vec![0xEE; offset];
                        buf.extend_from_slice(&out);
                        let mut cur = Cursor::new(buf.as_slice());
                        cur.set_position(offset as u64);
                        let decoded = decode_typed_scalar_array(st, count, &mut cur, order)
                            .unwrap()
                            .expect("fixed-width types take the typed path");
                        assert_eq!(cur.position() as usize, buf.len(), "{at}: consumed");
                        let mut again = Vec::new();
                        encode_typed_scalar_array(&decoded, order, &mut again);
                        assert_eq!(again, out, "{at} offset {offset}: round trip");
                    }
                }
            }
        }
        check::<i16, 2>(
            ScalarType::Short,
            TypedScalarArray::Short,
            i16::from_le_bytes,
            i16::to_be_bytes,
            i16::to_le_bytes,
        );
        check::<u16, 2>(
            ScalarType::UShort,
            TypedScalarArray::UShort,
            u16::from_le_bytes,
            u16::to_be_bytes,
            u16::to_le_bytes,
        );
        check::<i32, 4>(
            ScalarType::Int,
            TypedScalarArray::Int,
            i32::from_le_bytes,
            i32::to_be_bytes,
            i32::to_le_bytes,
        );
        check::<u32, 4>(
            ScalarType::UInt,
            TypedScalarArray::UInt,
            u32::from_le_bytes,
            u32::to_be_bytes,
            u32::to_le_bytes,
        );
        check::<f32, 4>(
            ScalarType::Float,
            TypedScalarArray::Float,
            f32::from_le_bytes,
            f32::to_be_bytes,
            f32::to_le_bytes,
        );
        check::<i64, 8>(
            ScalarType::Long,
            TypedScalarArray::Long,
            i64::from_le_bytes,
            i64::to_be_bytes,
            i64::to_le_bytes,
        );
        check::<u64, 8>(
            ScalarType::ULong,
            TypedScalarArray::ULong,
            u64::from_le_bytes,
            u64::to_be_bytes,
            u64::to_le_bytes,
        );
        check::<f64, 8>(
            ScalarType::Double,
            TypedScalarArray::Double,
            f64::from_le_bytes,
            f64::to_be_bytes,
            f64::to_le_bytes,
        );
    }

    /// A value holding only its marked leaves encodes the bytes the whole
    /// default tree with those leaves assigned does: an unmarked member is
    /// never read, and a marked one it lacks encodes as its default.
    #[test]
    fn a_sparse_value_encodes_as_the_full_tree() {
        use crate::proto::BitSet;
        let leaf = |t| FieldDesc::Scalar(t);
        let st = |id: &str, fields: Vec<(&str, FieldDesc)>| FieldDesc::Structure {
            struct_id: id.to_string(),
            fields: fields
                .into_iter()
                .map(|(n, d)| (n.to_string(), d))
                .collect::<Vec<_>>()
                .into(),
        };
        let desc = st(
            "top",
            vec![
                ("value", leaf(ScalarType::Double)),
                (
                    "alarm",
                    st(
                        "alarm_t",
                        vec![
                            ("severity", leaf(ScalarType::Int)),
                            ("message", leaf(ScalarType::String)),
                        ],
                    ),
                ),
                (
                    "timeStamp",
                    st(
                        "time_t",
                        vec![
                            ("secondsPastEpoch", leaf(ScalarType::Long)),
                            ("userTag", leaf(ScalarType::Int)),
                        ],
                    ),
                ),
            ],
        );
        let sparse_of = |fields: Vec<(&str, PvField)>| {
            let mut s = PvStructure::new("top");
            s.fields = fields
                .into_iter()
                .map(|(n, v)| (n.to_string(), v))
                .collect();
            PvField::Structure(s)
        };
        let mut user_tag = PvStructure::new("time_t");
        user_tag
            .fields
            .push(("userTag".into(), PvField::Scalar(ScalarValue::Int(7))));
        let value = || PvField::Scalar(ScalarValue::Double(1.5));
        let mut full = default_value_for(&desc);
        let PvField::Structure(f) = &mut full else {
            unreachable!()
        };
        f.fields[0].1 = value();
        let PvField::Structure(ts) = &mut f.fields[2].1 else {
            unreachable!()
        };
        ts.fields[1].1 = PvField::Scalar(ScalarValue::Int(7));
        let bits = |of: &[usize]| {
            let mut b = BitSet::new();
            of.iter().for_each(|&i| b.set(i));
            b
        };
        let encode = |v: &PvField, bs: &BitSet| {
            let mut out = Vec::new();
            encode_pv_field_with_bitset(v, &desc, bs, 0, ByteOrder::Little, &mut out).unwrap();
            out
        };
        // value is bit 1, alarm 2-4, timeStamp 5, userTag 7.
        for (marks, sparse) in [
            (vec![1], sparse_of(vec![("value", value())])),
            (
                vec![1, 7],
                sparse_of(vec![
                    ("value", value()),
                    ("timeStamp", PvField::Structure(user_tag.clone())),
                ]),
            ),
            (vec![1, 3], sparse_of(vec![("value", value())])),
            (
                vec![2, 7],
                sparse_of(vec![("timeStamp", PvField::Structure(user_tag.clone()))]),
            ),
            (
                vec![5],
                sparse_of(vec![("timeStamp", PvField::Structure(user_tag.clone()))]),
            ),
        ] {
            let bs = bits(&marks);
            assert_eq!(encode(&sparse, &bs), encode(&full, &bs), "marks {marks:?}");
        }
    }

    /// Marks, a prior value and a pruned one each go with the member in their
    /// place when a type names it twice.
    #[test]
    fn a_marked_member_of_a_repeated_name_is_its_own() {
        let mut first = crate::proto::BitSet::new();
        first.set(1);
        let int = |x| PvField::Scalar(ScalarValue::Int(x));
        let desc = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![
                ("x".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("x".into(), FieldDesc::Scalar(ScalarType::Int)),
            ]
            .into(),
        };
        let pair = |a, b| {
            PvField::Structure(PvStructure {
                struct_id: String::new(),
                fields: vec![("x".into(), int(a)), ("x".into(), int(b))],
            })
        };
        let mut second = crate::proto::BitSet::new();
        second.set(2);
        let order = ByteOrder::Little;

        let mut whole = Vec::new();
        encode_pv_field(&pair(1, 2), &desc, order, &mut whole).unwrap();
        assert_eq!(whole, [1, 0, 0, 0, 2, 0, 0, 0]);

        let mut delta = Vec::new();
        encode_pv_field_with_bitset(&pair(1, 2), &desc, &second, 0, order, &mut delta).unwrap();
        assert_eq!(delta, [2, 0, 0, 0]);
        let mut cur = Cursor::new(&delta[..]);
        let read = decode_pv_field_with_bitset(&desc, &second, 0, &mut cur, order).unwrap();
        assert_eq!(
            fill_unmarked_from_prior(&desc, &second, 0, read, &pair(7, 8)),
            pair(7, 2)
        );
        assert_eq!(
            prune_to_marked(&desc, &second, 0, &pair(1, 2)),
            Some(PvField::Structure(PvStructure {
                struct_id: String::new(),
                fields: vec![("x".into(), PvField::Null), ("x".into(), int(2))],
            }))
        );
        assert_eq!(
            prune_to_marked(&desc, &first, 0, &pair(1, 2)),
            Some(PvField::Structure(PvStructure {
                struct_id: String::new(),
                fields: vec![("x".into(), int(1))],
            }))
        );
    }
}
