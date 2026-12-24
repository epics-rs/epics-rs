use std::sync::Weak;

use epics_libcom_rs::cfmt::CFloat;

use crate::attributes::NDAttributeList;
use crate::codec::Codec;
use crate::error::{ADError, ADResult};
use crate::memory::{checked_product, zeroed};
use crate::ndarray_pool::{NDArrayPool, PoolOnly};
use crate::timestamp::EpicsTimestamp;

/// Maximum number of NDArray dimensions (C++ `ND_ARRAY_MAX_DIMS`,
/// NDArray.h:26). The `Dimensions` int32-array param is always posted at this
/// fixed length, zero-filled beyond the array's actual `ndims`, matching
/// `doCallbacksInt32Array(dimsPrev_, ND_ARRAY_MAX_DIMS, …)`.
pub const ND_ARRAY_MAX_DIMS: usize = 10;

/// NDArray data types matching areaDetector NDDataType_t.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum NDDataType {
    Int8 = 0,
    UInt8 = 1,
    Int16 = 2,
    UInt16 = 3,
    Int32 = 4,
    UInt32 = 5,
    Int64 = 6,
    UInt64 = 7,
    Float32 = 8,
    Float64 = 9,
}

impl NDDataType {
    pub fn element_size(&self) -> usize {
        match self {
            Self::Int8 | Self::UInt8 => 1,
            Self::Int16 | Self::UInt16 => 2,
            Self::Int32 | Self::UInt32 | Self::Float32 => 4,
            Self::Int64 | Self::UInt64 | Self::Float64 => 8,
        }
    }

    pub fn from_ordinal(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Int8),
            1 => Some(Self::UInt8),
            2 => Some(Self::Int16),
            3 => Some(Self::UInt16),
            4 => Some(Self::Int32),
            5 => Some(Self::UInt32),
            6 => Some(Self::Int64),
            7 => Some(Self::UInt64),
            8 => Some(Self::Float32),
            9 => Some(Self::Float64),
            _ => None,
        }
    }
}

/// The storage unit of an [`NDDataBuffer`]: the widest element, aligned to
/// it, so its bytes are aligned for every element type they can be retyped
/// to. No wider: above the allocator's minimum alignment `zeros` stops being
/// a zeroed allocation and writes every byte.
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
#[repr(C, align(8))]
struct Chunk([u8; CHUNK]);

const CHUNK: usize = 8;

/// The chunks that hold `bytes`.
fn chunks_for(bytes: usize) -> usize {
    bytes.div_ceil(CHUNK)
}

/// NDArray data, C's `pData` plus `dataType`: untyped bytes and the element
/// type they are read as, through [`view`](Self::view) or
/// [`as_slice`](Self::as_slice). The bytes are not tied to one type, so a
/// pooled buffer is reused for any element type it holds.
pub struct NDDataBuffer {
    data_type: NDDataType,
    /// Elements in use: `len * element_size <= storage.len() * CHUNK`.
    len: usize,
    storage: Vec<Chunk>,
    /// The bytes its pool charged for it (C's `dataSize`), past which no
    /// method grows it; set with its array's pool tie ([`NDArray::tie`]),
    /// `None` off the pool.
    charge: Option<usize>,
}

/// An [`NDDataBuffer`]'s elements read as its element type: C's `pData` cast
/// by `dataType`.
#[derive(Debug, Clone, Copy)]
pub enum NDDataView<'a> {
    I8(&'a [i8]),
    U8(&'a [u8]),
    I16(&'a [i16]),
    U16(&'a [u16]),
    I32(&'a [i32]),
    U32(&'a [u32]),
    I64(&'a [i64]),
    U64(&'a [u64]),
    F32(&'a [f32]),
    F64(&'a [f64]),
}

/// [`NDDataView`] for writing.
#[derive(Debug)]
pub enum NDDataViewMut<'a> {
    I8(&'a mut [i8]),
    U8(&'a mut [u8]),
    I16(&'a mut [i16]),
    U16(&'a mut [u16]),
    I32(&'a mut [i32]),
    U32(&'a mut [u32]),
    I64(&'a mut [i64]),
    U64(&'a mut [u64]),
    F32(&'a mut [f32]),
    F64(&'a mut [f64]),
}

macro_rules! view_common {
    ($view:ident) => {
        impl $view<'_> {
            pub fn data_type(&self) -> NDDataType {
                match self {
                    Self::I8(_) => NDDataType::Int8,
                    Self::U8(_) => NDDataType::UInt8,
                    Self::I16(_) => NDDataType::Int16,
                    Self::U16(_) => NDDataType::UInt16,
                    Self::I32(_) => NDDataType::Int32,
                    Self::U32(_) => NDDataType::UInt32,
                    Self::I64(_) => NDDataType::Int64,
                    Self::U64(_) => NDDataType::UInt64,
                    Self::F32(_) => NDDataType::Float32,
                    Self::F64(_) => NDDataType::Float64,
                }
            }

            pub fn len(&self) -> usize {
                match self {
                    Self::I8(v) => v.len(),
                    Self::U8(v) => v.len(),
                    Self::I16(v) => v.len(),
                    Self::U16(v) => v.len(),
                    Self::I32(v) => v.len(),
                    Self::U32(v) => v.len(),
                    Self::I64(v) => v.len(),
                    Self::U64(v) => v.len(),
                    Self::F32(v) => v.len(),
                    Self::F64(v) => v.len(),
                }
            }

            pub fn is_empty(&self) -> bool {
                self.len() == 0
            }
        }
    };
}

view_common!(NDDataView);
view_common!(NDDataViewMut);

mod sealed {
    /// Outside this crate no type can be an [`NDElement`](super::NDElement).
    pub trait Sealed: bytemuck::Pod {}
}

/// One of the ten element types of an [`NDDataBuffer`], C's `NDDataType_t`.
pub trait NDElement: sealed::Sealed + crate::pixel_cast::PixelCast {
    const DATA_TYPE: NDDataType;
}

macro_rules! nd_element {
    ($($t:ty => $data_type:ident;)*) => {$(
        impl sealed::Sealed for $t {}

        impl NDElement for $t {
            const DATA_TYPE: NDDataType = NDDataType::$data_type;
        }
    )*};
}

nd_element! {
    i8 => Int8;
    u8 => UInt8;
    i16 => Int16;
    u16 => UInt16;
    i32 => Int32;
    u32 => UInt32;
    i64 => Int64;
    u64 => UInt64;
    f32 => Float32;
    f64 => Float64;
}

/// An empty `UInt8` buffer: what [`NDArray`]'s destructor leaves behind once
/// the real buffer has gone back to its pool. Allocates nothing.
impl Default for NDDataBuffer {
    fn default() -> Self {
        Self::zeros(NDDataType::UInt8, 0)
    }
}

/// The elements in use, in an allocation of their size, off the pool.
impl Clone for NDDataBuffer {
    fn clone(&self) -> Self {
        Self {
            data_type: self.data_type,
            len: self.len,
            storage: self.storage[..chunks_for(self.total_bytes())].to_vec(),
            charge: None,
        }
    }
}

/// As its [`view`](NDDataBuffer::view): `U16([1, 2])`.
impl std::fmt::Debug for NDDataBuffer {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.view().fmt(f)
    }
}

impl NDDataBuffer {
    /// A buffer holding a copy of `v`.
    pub fn from_vec<T: NDElement>(v: Vec<T>) -> Self {
        Self::from_slice(&v)
    }

    /// A buffer holding a copy of `v`.
    pub fn from_slice<T: NDElement>(v: &[T]) -> Self {
        let mut buf = Self::zeros(T::DATA_TYPE, v.len());
        buf.elements_mut().copy_from_slice(v);
        buf
    }

    /// Panics on memory the system refuses: for a size the program chose. One
    /// from a PV, a file or an array's dimensions goes through the pool.
    pub fn zeros(data_type: NDDataType, count: usize) -> Self {
        Self::try_zeros(data_type, count).unwrap_or_else(|e| panic!("{e}"))
    }

    pub(crate) fn try_zeros(data_type: NDDataType, count: usize) -> ADResult<Self> {
        let bytes = checked_product([count, data_type.element_size()])?;
        Ok(Self {
            data_type,
            len: count,
            storage: zeroed(chunks_for(bytes))?,
            charge: None,
        })
    }

    /// The elements in use as `T`, which the caller has matched to
    /// `data_type`.
    fn elements<T: NDElement>(&self) -> &[T] {
        &bytemuck::cast_slice(&self.storage)[..self.len]
    }

    /// [`elements`](Self::elements) for writing.
    fn elements_mut<T: NDElement>(&mut self) -> &mut [T] {
        &mut bytemuck::cast_slice_mut(&mut self.storage)[..self.len]
    }

    /// The elements as their element type.
    pub fn view(&self) -> NDDataView<'_> {
        match self.data_type {
            NDDataType::Int8 => NDDataView::I8(self.elements()),
            NDDataType::UInt8 => NDDataView::U8(self.elements()),
            NDDataType::Int16 => NDDataView::I16(self.elements()),
            NDDataType::UInt16 => NDDataView::U16(self.elements()),
            NDDataType::Int32 => NDDataView::I32(self.elements()),
            NDDataType::UInt32 => NDDataView::U32(self.elements()),
            NDDataType::Int64 => NDDataView::I64(self.elements()),
            NDDataType::UInt64 => NDDataView::U64(self.elements()),
            NDDataType::Float32 => NDDataView::F32(self.elements()),
            NDDataType::Float64 => NDDataView::F64(self.elements()),
        }
    }

    /// [`view`](Self::view) for writing the elements in place.
    pub fn view_mut(&mut self) -> NDDataViewMut<'_> {
        match self.data_type {
            NDDataType::Int8 => NDDataViewMut::I8(self.elements_mut()),
            NDDataType::UInt8 => NDDataViewMut::U8(self.elements_mut()),
            NDDataType::Int16 => NDDataViewMut::I16(self.elements_mut()),
            NDDataType::UInt16 => NDDataViewMut::U16(self.elements_mut()),
            NDDataType::Int32 => NDDataViewMut::I32(self.elements_mut()),
            NDDataType::UInt32 => NDDataViewMut::U32(self.elements_mut()),
            NDDataType::Int64 => NDDataViewMut::I64(self.elements_mut()),
            NDDataType::UInt64 => NDDataViewMut::U64(self.elements_mut()),
            NDDataType::Float32 => NDDataViewMut::F32(self.elements_mut()),
            NDDataType::Float64 => NDDataViewMut::F64(self.elements_mut()),
        }
    }

    /// The elements as `T`, `None` unless `T` is the element type.
    pub fn as_slice<T: NDElement>(&self) -> Option<&[T]> {
        (T::DATA_TYPE == self.data_type).then(|| self.elements())
    }

    /// [`as_slice`](Self::as_slice) for writing.
    pub fn as_mut_slice<T: NDElement>(&mut self) -> Option<&mut [T]> {
        (T::DATA_TYPE == self.data_type).then(|| self.elements_mut())
    }

    pub fn data_type(&self) -> NDDataType {
        self.data_type
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn total_bytes(&self) -> usize {
        self.len * self.data_type.element_size()
    }

    /// The bytes the allocation holds.
    pub fn capacity_bytes(&self) -> usize {
        self.storage.capacity() * CHUNK
    }

    /// `len` elements of the element type, or as many as the pool charged
    /// for, growing the storage only when it is too small. Elements that
    /// were not in use keep whatever bytes the storage held. Every method
    /// that grows the buffer goes through here.
    fn set_len(&mut self, len: usize) {
        let elem = self.data_type.element_size();
        let len = self.charge.map_or(len, |bytes| len.min(bytes / elem));
        let chunks = chunks_for(len * elem);
        if chunks > self.storage.len() {
            self.storage.resize(chunks, Chunk([0; CHUNK]));
        }
        self.len = len;
    }

    /// `len` elements of `data_type` in this buffer's storage, which grows
    /// only when it is too small; the bytes keep whatever they held. C's
    /// pool setting `pArray->dataType` on an array it reuses
    /// (NDArrayPool.cpp:191); only the pool holds a [`PoolOnly`].
    pub(crate) fn retype(&mut self, _: PoolOnly, data_type: NDDataType, len: usize) {
        self.data_type = data_type;
        self.set_len(len);
    }

    /// Resize the buffer, zeroing new elements if growing, up to its pool
    /// charge.
    pub fn resize(&mut self, new_len: usize) {
        let old_bytes = self.total_bytes();
        self.set_len(new_len);
        if let Some(grown) = self.as_u8_slice_mut().get_mut(old_bytes..) {
            grown.fill(0);
        }
    }

    /// The elements as bytes, for payloads that arrive as bytes (a decoded
    /// frame, a compressed stream).
    pub fn as_u8_slice_mut(&mut self) -> &mut [u8] {
        let n = self.total_bytes();
        &mut bytemuck::cast_slice_mut(&mut self.storage)[..n]
    }

    /// The elements as bytes.
    pub fn as_u8_slice(&self) -> &[u8] {
        &bytemuck::cast_slice(&self.storage)[..self.total_bytes()]
    }

    /// Get element at index as f64.
    pub fn get_as_f64(&self, index: usize) -> Option<f64> {
        crate::with_buffer!(self, |v| v
            .get(index)
            .map(|&x| crate::pixel_cast::PixelCast::to_f64(x)))
    }

    /// Set element at index from f64 value.
    pub fn set_from_f64(&mut self, index: usize, value: f64) {
        crate::with_buffer_mut_typed!(self, |v: T| if let Some(e) = v.get_mut(index) {
            *e = value as T;
        })
    }

    /// Every element as f64, converted on the typed slice: the per-frame form
    /// of [`get_as_f64`](Self::get_as_f64), for a plugin that works in
    /// `double` as C's `pNDArrayPool->convert(pArray, &pOut, NDFloat64)` does.
    pub fn to_f64_vec(&self) -> Vec<f64> {
        let mut out = Vec::new();
        self.copy_to_f64(&mut out);
        out
    }

    /// [`to_f64_vec`](Self::to_f64_vec) into a buffer the caller keeps: `out`
    /// is emptied and refilled, so a plugin that converts every frame reuses
    /// the mapping instead of faulting in a fresh frame-sized allocation
    /// each time (at 2048x2048 the fault-in costs several times the
    /// conversion).
    pub fn copy_to_f64(&self, out: &mut Vec<f64>) {
        #[cfg(feature = "simd")]
        {
            use crate::simd;
            out.resize(self.len(), 0.0);
            macro_rules! kernel {
                ($v:expr, $k:ident) => {
                    fearless_simd::dispatch!(simd::level(), s => simd::$k(s, $v, out))
                };
            }
            match self.view() {
                NDDataView::I8(v) => kernel!(v, to_f64_i8),
                NDDataView::U8(v) => kernel!(v, to_f64_u8),
                NDDataView::I16(v) => kernel!(v, to_f64_i16),
                NDDataView::U16(v) => kernel!(v, to_f64_u16),
                NDDataView::I32(v) => kernel!(v, to_f64_i32),
                NDDataView::U32(v) => kernel!(v, to_f64_u32),
                NDDataView::I64(v) => kernel!(v, to_f64_i64),
                NDDataView::U64(v) => kernel!(v, to_f64_u64),
                NDDataView::F32(v) => kernel!(v, to_f64_f32),
                NDDataView::F64(v) => out.copy_from_slice(v),
            }
        }
        #[cfg(not(feature = "simd"))]
        {
            out.clear();
            crate::with_buffer!(self, |v| out
                .extend(v.iter().map(|&x| crate::pixel_cast::PixelCast::to_f64(x))));
        }
    }

    /// A buffer of `data_type` holding `values`, each cast as
    /// [`set_from_f64`](Self::set_from_f64) casts it: `as`, which truncates,
    /// saturates the integer types and takes a NaN to 0.
    pub fn from_f64(data_type: NDDataType, values: &[f64]) -> Self {
        let mut out = Self::zeros(data_type, 0);
        out.fill_from_f64(values);
        out
    }

    /// Refill this buffer with `values`, as many as its pool charge holds,
    /// keeping its element type and, when the capacity suffices, its
    /// allocation: the in-place form of [`from_f64`](Self::from_f64) for a
    /// pooled output buffer.
    pub fn fill_from_f64(&mut self, values: &[f64]) {
        self.set_len(values.len());
        let values = &values[..self.len];
        #[cfg(feature = "simd")]
        {
            use crate::simd;
            macro_rules! kernel {
                ($v:expr, $k:ident) => {
                    fearless_simd::dispatch!(simd::level(), s => simd::$k(s, values, $v))
                };
            }
            match self.view_mut() {
                NDDataViewMut::I8(v) => kernel!(v, from_f64_i8),
                NDDataViewMut::U8(v) => kernel!(v, from_f64_u8),
                NDDataViewMut::I16(v) => kernel!(v, from_f64_i16),
                NDDataViewMut::U16(v) => kernel!(v, from_f64_u16),
                NDDataViewMut::I32(v) => kernel!(v, from_f64_i32),
                NDDataViewMut::U32(v) => kernel!(v, from_f64_u32),
                NDDataViewMut::I64(v) => kernel!(v, from_f64_i64),
                NDDataViewMut::U64(v) => kernel!(v, from_f64_u64),
                NDDataViewMut::F32(v) => kernel!(v, from_f64_f32),
                NDDataViewMut::F64(v) => v.copy_from_slice(values),
            }
        }
        #[cfg(not(feature = "simd"))]
        crate::with_buffer_mut_typed!(self, |v: T| {
            for (o, &x) in v.iter_mut().zip(values) {
                *o = x as T;
            }
        });
    }

    /// Make this buffer a copy of `src`, which has its element type, as much
    /// as its pool charge holds, in its own storage when that holds it (C's
    /// pool `copy` memcpy's into the buffer it already holds). A buffer of
    /// another type is retyped by its pool first.
    pub(crate) fn copy_from(&mut self, src: &NDDataBuffer) {
        assert_eq!(
            self.data_type, src.data_type,
            "copy_from across element types"
        );
        self.set_len(src.len);
        let n = self.total_bytes();
        self.as_u8_slice_mut()
            .copy_from_slice(&src.as_u8_slice()[..n]);
    }
}

/// A single dimension of an NDArray.
#[derive(Debug, Clone)]
pub struct NDDimension {
    pub size: usize,
    pub offset: usize,
    pub binning: usize,
    pub reverse: bool,
}

impl NDDimension {
    pub fn new(size: usize) -> Self {
        Self {
            size,
            offset: 0,
            binning: 1,
            reverse: false,
        }
    }
}

/// Computed info about an NDArray's layout (matching C++ NDArrayInfo_t).
#[derive(Debug, Clone)]
pub struct NDArrayInfo {
    pub total_bytes: usize,
    pub bytes_per_element: usize,
    pub num_elements: usize,
    pub x_size: usize,
    pub y_size: usize,
    pub color_size: usize,
    /// Which dimension index is X.
    pub x_dim: usize,
    /// Which dimension index is Y.
    pub y_dim: usize,
    /// Which dimension index is color (0 if mono).
    pub color_dim: usize,
    /// Elements between successive X values.
    pub x_stride: usize,
    /// Elements between successive Y values.
    pub y_stride: usize,
    /// Elements between successive color values.
    pub color_stride: usize,
    /// Resolved color mode.
    pub color_mode: crate::color::NDColorMode,
}

impl NDArrayInfo {
    /// C++ `userDims = {xDim, yDim, colorDim}` (`NDPluginROI.cpp:80-82`,
    /// `NDPluginTransform.cpp:492-494`): the map from a *logical* image axis
    /// (`0` = X, `1` = Y, `2` = color) to the *physical* [`NDArray::dims`] slot
    /// that carries it.
    ///
    /// Any plugin whose user-facing Dim0/Dim1/Dim2 mean X/Y/color must reach
    /// `dims` through this map and never with the logical index itself: the two
    /// only coincide for Mono/Bayer/YUV and RGB3 layouts. For RGB1 the array is
    /// `[color, x, y]`, so the X axis lives in `dims[1]` — indexing `dims[0]`
    /// for "Dim0" hands back the color axis.
    pub fn user_dims(&self) -> [usize; 3] {
        [self.x_dim, self.y_dim, self.color_dim]
    }
}

/// N-dimensional array with typed data buffer.
///
/// An array allocated by an [`NDArrayPool`] hands its buffer back to that
/// pool's free list when it is dropped (C++ `NDArray::release` at refcount
/// zero), so a frame published as `Arc<NDArray>` recycles itself once the last
/// consumer lets go. A [`Clone`] is an ordinary heap array: it owes nothing to
/// the pool and never enters its free list or its accounting.
///
/// Its buffer is written in place and never swapped for another, so a pooled
/// array stays within what its pool charged:
///
/// ```compile_fail,E0616
/// use ad_core_rs::ndarray::{NDDataBuffer, NDDataType, NDDimension};
/// use ad_core_rs::ndarray_pool::DriverPool;
///
/// # let pool = DriverPool::standalone(8);
/// # let mut a = pool.alloc(vec![NDDimension::new(2)], NDDataType::Int32).unwrap();
/// a.data = NDDataBuffer::zeros(NDDataType::Int32, 4);
/// ```
///
/// ```compile_fail,E0616
/// use ad_core_rs::ndarray::{NDDataBuffer, NDDataType, NDDimension};
/// # use ad_core_rs::ndarray_pool::{DriverPool, PersistentArray};
/// # let pool = DriverPool::standalone(8);
/// let array = pool.alloc(vec![NDDimension::new(2)], NDDataType::Int32).unwrap();
/// let mut flat = PersistentArray::new(array);
/// flat.refill().data = NDDataBuffer::zeros(NDDataType::Int32, 4);
/// ```
///
/// ```compile_fail,E0616
/// use ad_core_rs::ndarray::{NDDataType, NDDimension};
/// use ad_core_rs::ndarray_pool::DriverPool;
///
/// # let pool = DriverPool::standalone(8);
/// # let mut a = pool.alloc(vec![NDDimension::new(2)], NDDataType::Int32).unwrap();
/// a.data_size = 16;
/// ```
#[derive(Debug)]
pub struct NDArray {
    pub unique_id: i32,
    pub timestamp: EpicsTimestamp,
    /// Separate double-precision timestamp (C++ `double timeStamp`), independent of `epicsTS`.
    pub time_stamp: f64,
    pub dims: Vec<NDDimension>,
    /// Replaced only by the pool ([`Self::buffer_mut`]); everyone else writes
    /// it in place through [`Self::data_mut`].
    data: NDDataBuffer,
    pub attributes: NDAttributeList,
    pub codec: Option<Codec>,
    /// The pool that allocated this array (C++ `pNDArrayPool`), `None` for an
    /// array built outside any pool. Written only by [`Self::tie`].
    pool: Option<PoolTie>,
    /// Requested byte count at allocation time (C++ `dataSize`). This is the exact
    /// `num_elements * element_size` requested, NOT the allocator-rounded Vec capacity.
    /// Pool memory accounting adds/subtracts this exact value.
    data_size: usize,
}

/// [`NDArray::data_mut`]: an array's buffer to write in place, a pooled
/// array's up to its pool charge. Nothing swaps the buffer for another
/// through it, which would take the array out of its pool's accounting.
///
/// ```compile_fail,E0594
/// # use ad_core_rs::ndarray::{NDDataBuffer, NDDataType, NDDimension};
/// # use ad_core_rs::ndarray_pool::DriverPool;
/// # let pool = DriverPool::standalone(8);
/// # let mut a = pool.alloc(vec![NDDimension::new(2)], NDDataType::Int32).unwrap();
/// *a.fill().data_mut() = NDDataBuffer::zeros(NDDataType::Int32, 2);
/// ```
pub struct NDDataMut<'a>(&'a mut NDDataBuffer);

impl<'a> NDDataMut<'a> {
    pub fn view_mut(self) -> NDDataViewMut<'a> {
        self.0.view_mut()
    }

    pub fn as_mut_slice<T: NDElement>(self) -> Option<&'a mut [T]> {
        self.0.as_mut_slice()
    }

    pub fn as_u8_slice_mut(self) -> &'a mut [u8] {
        self.0.as_u8_slice_mut()
    }

    pub fn resize(&mut self, new_len: usize) {
        self.0.resize(new_len);
    }

    pub fn set_from_f64(&mut self, index: usize, value: f64) {
        self.0.set_from_f64(index, value);
    }

    pub fn fill_from_f64(&mut self, values: &[f64]) {
        self.0.fill_from_f64(values);
    }
}

impl std::ops::Deref for NDDataMut<'_> {
    type Target = NDDataBuffer;

    fn deref(&self) -> &NDDataBuffer {
        self.0
    }
}

/// A pool-owned array to write in place: [`DriverArray::fill`] and
/// [`PersistentArray::refill`]. It never yields `&mut NDArray`, so the
/// array cannot be replaced or swapped out of its pool charge.
///
/// ```compile_fail,E0594
/// # use ad_core_rs::ndarray::{NDArray, NDDataType, NDDimension};
/// # use ad_core_rs::ndarray_pool::{DriverPool, PersistentArray};
/// # let pool = DriverPool::standalone(8);
/// # let mut a = pool.alloc(vec![NDDimension::new(2)], NDDataType::Int32).unwrap();
/// # let mut other = NDArray::new(vec![NDDimension::new(1000)], NDDataType::Int32);
/// *a = other;
/// ```
///
/// ```compile_fail,E0596
/// # use ad_core_rs::ndarray::{NDArray, NDDataType, NDDimension};
/// # use ad_core_rs::ndarray_pool::{DriverPool, PersistentArray};
/// # let pool = DriverPool::standalone(8);
/// # let mut a = pool.alloc(vec![NDDimension::new(2)], NDDataType::Int32).unwrap();
/// # let mut other = NDArray::new(vec![NDDimension::new(1000)], NDDataType::Int32);
/// std::mem::swap(&mut *a, &mut other);
/// ```
///
/// ```compile_fail,E0594
/// # use ad_core_rs::ndarray::{NDArray, NDDataType, NDDimension};
/// # use ad_core_rs::ndarray_pool::{DriverPool, PersistentArray};
/// # let pool = DriverPool::standalone(8);
/// # let mut a = pool.alloc(vec![NDDimension::new(2)], NDDataType::Int32).unwrap();
/// # let mut other = NDArray::new(vec![NDDimension::new(1000)], NDDataType::Int32);
/// let mut flat = PersistentArray::new(a);
/// *flat.refill() = other;
/// ```
///
/// ```compile_fail,E0596
/// # use ad_core_rs::ndarray::{NDArray, NDDataType, NDDimension};
/// # use ad_core_rs::ndarray_pool::{DriverPool, PersistentArray};
/// # let pool = DriverPool::standalone(8);
/// # let mut a = pool.alloc(vec![NDDimension::new(2)], NDDataType::Int32).unwrap();
/// # let mut other = NDArray::new(vec![NDDimension::new(1000)], NDDataType::Int32);
/// let mut flat = PersistentArray::new(a);
/// std::mem::swap(&mut *flat.refill(), &mut other);
/// ```
///
/// ```compile_fail,E0594
/// # use ad_core_rs::ndarray::{NDArray, NDDataType, NDDimension};
/// # use ad_core_rs::ndarray_pool::{DriverPool, PersistentArray};
/// # let pool = DriverPool::standalone(8);
/// # let mut a = pool.alloc(vec![NDDimension::new(2)], NDDataType::Int32).unwrap();
/// # let mut other = NDArray::new(vec![NDDimension::new(1000)], NDDataType::Int32);
/// # let owner = pool.owner().clone();
/// let _ = owner.refill(0, a.share(), |a| **a = other);
/// ```
///
/// ```compile_fail,E0596
/// # use ad_core_rs::ndarray::{NDArray, NDDataType, NDDimension};
/// # use ad_core_rs::ndarray_pool::{DriverPool, PersistentArray};
/// # let pool = DriverPool::standalone(8);
/// # let mut a = pool.alloc(vec![NDDimension::new(2)], NDDataType::Int32).unwrap();
/// # let mut other = NDArray::new(vec![NDDimension::new(1000)], NDDataType::Int32);
/// # let owner = pool.owner().clone();
/// let _ = owner.refill(0, a.share(), |a| std::mem::swap(&mut **a, &mut other));
/// ```
///
/// [`DriverArray::fill`]: crate::ndarray_pool::DriverArray::fill
/// [`PersistentArray::refill`]: crate::ndarray_pool::PersistentArray::refill
pub struct NDArrayMut<'a>(&'a mut NDArray);

impl<'a> NDArrayMut<'a> {
    pub(crate) fn new(_: PoolOnly, array: &'a mut NDArray) -> Self {
        Self(array)
    }

    pub fn set_unique_id(&mut self, unique_id: i32) {
        self.0.unique_id = unique_id;
    }

    /// C's `epicsTS` alone; [`NDArray::update_time_stamps`] sets both.
    pub fn set_timestamp(&mut self, timestamp: EpicsTimestamp) {
        self.0.timestamp = timestamp;
    }

    /// C's `timeStamp` alone, as a driver with its own clock sets it.
    pub fn set_time_stamp(&mut self, time_stamp: f64) {
        self.0.time_stamp = time_stamp;
    }

    /// [`NDArray::update_time_stamps`].
    pub fn update_time_stamps(&mut self, epics_ts: EpicsTimestamp) {
        self.0.update_time_stamps(epics_ts);
    }

    pub fn set_dims(&mut self, dims: Vec<NDDimension>) {
        self.0.dims = dims;
    }

    pub fn set_codec(&mut self, codec: Option<Codec>) {
        self.0.codec = codec;
    }

    pub fn attributes_mut(&mut self) -> &mut NDAttributeList {
        &mut self.0.attributes
    }

    pub fn data_mut(&mut self) -> NDDataMut<'_> {
        self.0.data_mut()
    }
}

impl std::ops::Deref for NDArrayMut<'_> {
    type Target = NDArray;

    fn deref(&self) -> &NDArray {
        self.0
    }
}

/// How an array belongs to its pool.
#[derive(Debug)]
pub(crate) enum PoolTie {
    /// Charged on the pool; the destructor returns the buffer to it.
    Charged(Weak<NDArrayPool>),
    /// A [`crate::ndarray_pool::PersistentArray`] or a publish of it: one
    /// charge they all hold, returned when the last of them goes.
    Shared(std::sync::Arc<crate::ndarray_pool::SharedCharge>),
}

impl PoolTie {
    fn pool(&self) -> &Weak<NDArrayPool> {
        match self {
            Self::Charged(pool) => pool,
            Self::Shared(charge) => charge.pool(),
        }
    }
}

impl Drop for NDArray {
    fn drop(&mut self) {
        if let Some(PoolTie::Charged(pool)) = self.pool.take()
            && let Some(pool) = pool.upgrade()
        {
            pool.recycle(
                std::mem::take(&mut self.data),
                std::mem::take(&mut self.dims),
                std::mem::take(&mut self.attributes),
                self.data_size,
            );
        }
    }
}

impl Clone for NDArray {
    fn clone(&self) -> Self {
        Self {
            unique_id: self.unique_id,
            timestamp: self.timestamp,
            time_stamp: self.time_stamp,
            dims: self.dims.clone(),
            data: self.data.clone(),
            attributes: self.attributes.clone(),
            codec: self.codec.clone(),
            pool: None,
            data_size: self.data_size,
        }
    }
}

impl NDArray {
    /// Create a new NDArray with zeroed buffer matching dimensions; panics as
    /// [`NDDataBuffer::zeros`] does.
    pub fn new(dims: Vec<NDDimension>, data_type: NDDataType) -> Self {
        let num_elements = if dims.is_empty() {
            0
        } else {
            checked_product(dims.iter().map(|d| d.size)).unwrap_or_else(|e| panic!("{e}"))
        };
        Self {
            unique_id: 0,
            timestamp: EpicsTimestamp::default(),
            time_stamp: 0.0,
            dims,
            data: NDDataBuffer::zeros(data_type, num_elements),
            attributes: NDAttributeList::new(),
            codec: None,
            pool: None,
            data_size: num_elements * data_type.element_size(),
        }
    }

    /// Create an NDArray wrapping an already-built data buffer.
    ///
    /// The array is not pool-allocated (`pool_id() == 0`); `data_size` is taken
    /// from the buffer's element count. Use this when a producer fills its own
    /// buffer instead of allocating through an [`crate::ndarray_pool::NDArrayPool`].
    pub fn with_data(dims: Vec<NDDimension>, data: NDDataBuffer) -> Self {
        let data_size = data.len() * data.data_type().element_size();
        Self {
            unique_id: 0,
            timestamp: EpicsTimestamp::default(),
            time_stamp: 0.0,
            dims,
            data,
            attributes: NDAttributeList::new(),
            codec: None,
            pool: None,
            data_size,
        }
    }

    /// An array of nothing, off any pool: what a kept shared allocation holds
    /// until its next share. Allocates nothing.
    pub(crate) fn vacant() -> Self {
        Self::with_data(Vec::new(), NDDataBuffer::default())
    }

    /// The pool that allocated this array (C++ `pNDArrayPool`), `None` when it
    /// came from no pool or that pool is gone.
    pub fn pool(&self) -> Option<std::sync::Arc<NDArrayPool>> {
        self.pool.as_ref().and_then(|tie| tie.pool().upgrade())
    }

    /// The driver this array belongs to (C++ `pArray->pDriver`): its pool's
    /// owner. `None` outside an owned pool.
    pub fn owner(&self) -> Option<std::sync::Arc<crate::driver::ndarray_driver::ArrayOwner>> {
        self.pool()?.owner()
    }

    /// Identity of the pool that allocated this array, `0` when it came from
    /// no pool or that pool is gone (C++ `pNDArrayPool`).
    pub fn pool_id(&self) -> u64 {
        self.pool().map_or(0, |pool| pool.id())
    }

    pub fn data(&self) -> &NDDataBuffer {
        &self.data
    }

    /// The buffer to write in place; a pooled array's grows no further than
    /// its pool charged for it.
    pub fn data_mut(&mut self) -> NDDataMut<'_> {
        NDDataMut(&mut self.data)
    }

    /// The bytes its pool charged for it (C++ `dataSize`); for an array off
    /// any pool, what it was built with.
    pub fn data_size(&self) -> usize {
        self.data_size
    }

    /// C++ `compressedSize`: the bytes the array carries, its encoded stream
    /// under a codec, its pixels otherwise. Never [`Self::data_size`], which a
    /// reused pool buffer leaves larger.
    pub fn compressed_size(&self) -> usize {
        self.data.total_bytes()
    }

    /// The buffer itself, for the pool to fill or take back.
    pub(crate) fn buffer_mut(&mut self, _: PoolOnly) -> &mut NDDataBuffer {
        &mut self.data
    }

    /// An array of the pool's, its buffer charged `data_size` bytes.
    pub(crate) fn pooled(
        token: PoolOnly,
        dims: Vec<NDDimension>,
        data: NDDataBuffer,
        attributes: NDAttributeList,
        data_size: usize,
        unique_id: i32,
        tie: PoolTie,
    ) -> Self {
        let mut array = Self::with_data(dims, data);
        array.attributes = attributes;
        array.unique_id = unique_id;
        array.data_size = data_size;
        array.tie(token, tie);
        array
    }

    /// Tie the array to its pool and charge its buffer what that pool
    /// accounts for it: C's `dataSize`, at which its pool's copy stops
    /// (NDArrayPool.cpp:296). The one writer of both, so no pool-tied buffer
    /// goes uncharged.
    pub(crate) fn tie(&mut self, _: PoolOnly, tie: PoolTie) {
        self.data.charge = Some(match &tie {
            PoolTie::Charged(_) => self.data_size,
            PoolTie::Shared(charge) => charge.data_size(),
        });
        self.pool = Some(tie);
    }

    pub(crate) fn pool_tie(&self) -> Option<&PoolTie> {
        self.pool.as_ref()
    }

    /// Stamp both timestamps from one time source.
    ///
    /// The single owner of the timestamp pair, mirroring C++
    /// `asynNDArrayDriver::updateTimeStamps` (asynNDArrayDriver.cpp:832-836):
    ///
    /// ```text
    /// updateTimeStamp(&pArray->epicsTS);
    /// pArray->timeStamp = pArray->epicsTS.secPastEpoch + pArray->epicsTS.nsec/1.e9;
    /// ```
    ///
    /// `timeStamp` is *derived* from `epicsTS`, so the two can never disagree.
    /// Nothing else may write one without the other — `NDArrayPool::alloc` sets
    /// neither, exactly as C does.
    pub fn update_time_stamps(&mut self, epics_ts: EpicsTimestamp) {
        self.timestamp = epics_ts;
        self.time_stamp = epics_ts.as_f64();
    }

    /// Stamp both timestamps from the current wall clock.
    ///
    /// Convenience form of [`NDArray::update_time_stamps`] for drivers with no
    /// custom time source (C++ `updateTimeStamp` falls back to
    /// `epicsTimeGetCurrent` when no timestamp source is registered).
    pub fn update_time_stamps_now(&mut self) {
        self.update_time_stamps(EpicsTimestamp::now());
    }

    /// Carry `src`'s timestamp pair onto this array.
    ///
    /// The single owner of timestamp *propagation*, as
    /// [`NDArray::update_time_stamps`] is the single owner of stamping. The two
    /// fields are independent in C (a hardware clock feeds `timeStamp` while
    /// the registered time source feeds `epicsTS`), so a derived frame must
    /// carry both or it carries neither correctly — C copies the pair together
    /// in `NDArrayPool::copy`/`convert` (NDArrayPool.cpp:284-285, 658-659).
    /// Every plugin that builds an output from an input goes through here, so
    /// no site can copy one half and leave the other at the recycled buffer's
    /// value.
    pub fn copy_time_stamps_from(&mut self, src: &NDArray) {
        self.timestamp = src.timestamp;
        self.time_stamp = src.time_stamp;
    }

    /// Compute layout info for this array (matching C++ NDArray::getInfo).
    ///
    /// For 3D arrays, reads the `ColorMode` attribute to determine which
    /// dimension is X, Y, and color (RGB1, RGB2, or RGB3 layout).
    ///
    /// The sizes are the dims' in C's `dataType`, which for a compressed
    /// frame is the type it was compressed from; the compressed bytes are
    /// [`compressed_size`](Self::compressed_size).
    pub fn info(&self) -> NDArrayInfo {
        use crate::color::NDColorMode;

        let data_type = self
            .codec
            .as_ref()
            .map_or(self.data.data_type(), |c| c.original_data_type);
        let bytes_per_element = data_type.element_size();
        let num_elements: usize = self.dims.iter().map(|d| d.size).product();
        let total_bytes = num_elements * bytes_per_element;

        let ndims = self.dims.len();

        // Read ColorMode attribute if present (C++ does this for 3D arrays)
        let color_mode = self
            .attributes
            .get("ColorMode")
            .and_then(|a| a.value.as_i64())
            .map(|v| NDColorMode::from_i32(v as i32))
            .unwrap_or(NDColorMode::Mono);

        let (x_size, y_size, color_size, x_dim, y_dim, color_dim, x_stride, y_stride, color_stride) =
            match ndims {
                // C++ getInfo: ySize/colorSize/strides stay 0-initialized for <2-D.
                // The `colorSize == 0` idiom signals "no color dimension"; keeping it
                // at 0 (not 1) preserves C parity for that check.
                0 => (0, 0, 0, 0, 0, 0, 0, 0, 0),
                1 => (self.dims[0].size, 0, 0, 0, 0, 0, 1, 0, 0),
                2 => {
                    let xs = self.dims[0].size;
                    let ys = self.dims[1].size;
                    // C++ getInfo for 2-D: yStride = xSize, colorSize/colorStride = 0.
                    (xs, ys, 0, 0, 1, 0, 1, xs, 0)
                }
                3 => {
                    // 3D: layout depends on ColorMode
                    match color_mode {
                        NDColorMode::RGB1 => {
                            // dim[0]=color, dim[1]=X, dim[2]=Y
                            let cs = self.dims[0].size;
                            let xs = self.dims[1].size;
                            let ys = self.dims[2].size;
                            (xs, ys, cs, 1, 2, 0, cs, xs * cs, 1)
                        }
                        NDColorMode::RGB2 => {
                            // dim[0]=X, dim[1]=color, dim[2]=Y
                            let xs = self.dims[0].size;
                            let cs = self.dims[1].size;
                            let ys = self.dims[2].size;
                            (xs, ys, cs, 0, 2, 1, 1, xs * cs, xs)
                        }
                        NDColorMode::RGB3 => {
                            // dim[0]=X, dim[1]=Y, dim[2]=color
                            let xs = self.dims[0].size;
                            let ys = self.dims[1].size;
                            let cs = self.dims[2].size;
                            (xs, ys, cs, 0, 1, 2, 1, xs, xs * ys)
                        }
                        _ => {
                            // Mono / Bayer / YUV444 / YUV422 / YUV411: treated
                            // as a plain 3-D array (dim[0]=X, dim[1]=Y,
                            // dim[2]=Z). G4: C++ NDArray::getInfo has the SAME
                            // limitation — it only special-cases RGB1/RGB2/RGB3
                            // and falls through to this generic 3-D layout for
                            // YUV modes. This is a shared C-parity gap, not a
                            // Rust regression; YUV layout-awareness would have
                            // to be added to both implementations together.
                            let xs = self.dims[0].size;
                            let ys = self.dims[1].size;
                            let cs = self.dims[2].size;
                            (xs, ys, cs, 0, 1, 2, 1, xs, xs * ys)
                        }
                    }
                }
                // C++ getInfo gates the color-dimension block on
                // `ndims == 3` exactly. For 4-D and higher arrays it leaves
                // colorSize/colorDim/colorStride at 0 and only fills xDim/yDim
                // from the first two dimensions — same as the 2-D case.
                _ => {
                    let xs = self.dims[0].size;
                    let ys = self.dims[1].size;
                    (xs, ys, 0, 0, 1, 0, 1, xs, 0)
                }
            };

        NDArrayInfo {
            total_bytes,
            bytes_per_element,
            num_elements,
            x_size,
            y_size,
            color_size,
            x_dim,
            y_dim,
            color_dim,
            x_stride,
            y_stride,
            color_stride,
            color_mode,
        }
    }

    /// Produce a diagnostic text dump (matching C++ `NDArray::report`).
    ///
    /// `details > 5` additionally lists attributes.
    pub fn report(&self, details: i32) -> String {
        let mut out = String::new();
        out.push('\n');
        out.push_str("NDArray:\n");
        let dim_sizes: Vec<String> = self.dims.iter().map(|d| d.size.to_string()).collect();
        out.push_str(&format!(
            "  ndims={} dims=[{}]\n",
            self.dims.len(),
            dim_sizes.join(" ")
        ));
        out.push_str(&format!(
            "  dataType={:?}, dataSize={}, numElements={}\n",
            self.data.data_type(),
            self.data_size,
            self.data.len()
        ));
        out.push_str(&format!(
            "  uniqueId={}, timeStamp={}, epicsTS.secPastEpoch={}, epicsTS.nsec={}\n",
            self.unique_id,
            CFloat(self.time_stamp),
            self.timestamp.sec,
            self.timestamp.nsec
        ));
        out.push_str(&format!("  poolId={}\n", self.pool_id()));
        match &self.codec {
            Some(c) => out.push_str(&format!(
                "  codec={:?}, compressedSize={}\n",
                c.name,
                self.compressed_size()
            )),
            None => out.push_str("  codec=none\n"),
        }
        out.push_str(&format!(
            "  number of attributes={}\n",
            self.attributes.len()
        ));
        if details > 5 {
            for attr in self.attributes.iter() {
                out.push_str(&format!(
                    "    attribute name={}, value={}, source={:?}\n",
                    attr.name,
                    attr.value.as_string(),
                    attr.source
                ));
            }
        }
        out
    }

    /// Validate that buffer length matches dimension product.
    pub fn validate(&self) -> ADResult<()> {
        let expected: usize = if self.dims.is_empty() {
            0
        } else {
            self.dims.iter().map(|d| d.size).product()
        };
        if self.data.len() != expected {
            return Err(ADError::BufferSizeMismatch {
                expected,
                actual: self.data.len(),
            });
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_element_size_all_types() {
        assert_eq!(NDDataType::Int8.element_size(), 1);
        assert_eq!(NDDataType::UInt8.element_size(), 1);
        assert_eq!(NDDataType::Int16.element_size(), 2);
        assert_eq!(NDDataType::UInt16.element_size(), 2);
        assert_eq!(NDDataType::Int32.element_size(), 4);
        assert_eq!(NDDataType::UInt32.element_size(), 4);
        assert_eq!(NDDataType::Int64.element_size(), 8);
        assert_eq!(NDDataType::UInt64.element_size(), 8);
        assert_eq!(NDDataType::Float32.element_size(), 4);
        assert_eq!(NDDataType::Float64.element_size(), 8);
    }

    #[test]
    fn test_from_ordinal_roundtrip() {
        for i in 0..10u8 {
            let dt = NDDataType::from_ordinal(i).unwrap();
            assert_eq!(dt as u8, i);
        }
        assert!(NDDataType::from_ordinal(10).is_none());
    }

    #[test]
    fn test_buffer_zeros_type_and_len() {
        let buf = NDDataBuffer::zeros(NDDataType::UInt16, 100);
        assert_eq!(buf.data_type(), NDDataType::UInt16);
        assert_eq!(buf.len(), 100);
        assert_eq!(buf.total_bytes(), 200);
    }

    #[test]
    fn test_buffer_zeros_all_types() {
        for i in 0..10u8 {
            let dt = NDDataType::from_ordinal(i).unwrap();
            let buf = NDDataBuffer::zeros(dt, 10);
            assert_eq!(buf.data_type(), dt);
            assert_eq!(buf.len(), 10);
            assert_eq!(buf.total_bytes(), 10 * dt.element_size());
        }
    }

    #[test]
    fn test_buffer_as_u8_slice() {
        let buf = NDDataBuffer::from_vec::<u8>(vec![1, 2, 3]);
        assert_eq!(buf.as_u8_slice(), &[1, 2, 3]);
    }

    #[test]
    fn test_ndarray_new_allocates() {
        let dims = vec![NDDimension::new(256), NDDimension::new(256)];
        let arr = NDArray::new(dims, NDDataType::UInt8);
        assert_eq!(arr.data.len(), 256 * 256);
        assert_eq!(arr.data.data_type(), NDDataType::UInt8);
    }

    #[test]
    fn test_ndarray_validate_ok() {
        let dims = vec![NDDimension::new(10), NDDimension::new(20)];
        let arr = NDArray::new(dims, NDDataType::Float64);
        arr.validate().unwrap();
    }

    #[test]
    fn test_ndarray_validate_mismatch() {
        let mut arr = NDArray::new(
            vec![NDDimension::new(10), NDDimension::new(20)],
            NDDataType::UInt8,
        );
        arr.data = NDDataBuffer::from_vec::<u8>(vec![0; 100]);
        assert!(arr.validate().is_err());
    }

    #[test]
    fn test_ndarray_info_2d_mono() {
        let dims = vec![NDDimension::new(640), NDDimension::new(480)];
        let arr = NDArray::new(dims, NDDataType::UInt16);
        let info = arr.info();
        assert_eq!(info.x_size, 640);
        assert_eq!(info.y_size, 480);
        // C parity: 2-D arrays have colorSize == 0 (no color dimension).
        assert_eq!(info.color_size, 0);
        assert_eq!(info.num_elements, 640 * 480);
        assert_eq!(info.bytes_per_element, 2);
        assert_eq!(info.total_bytes, 640 * 480 * 2);
    }

    /// C `getInfo` sizes a compressed frame by its dims and `dataType`, the
    /// type it was compressed from (NDArray.cpp:131-137), not by its bytes.
    #[test]
    fn a_compressed_frame_s_info_is_its_original_type_s() {
        let mut arr = NDArray::new(
            vec![NDDimension::new(64), NDDimension::new(48)],
            NDDataType::UInt8,
        );
        arr.data = NDDataBuffer::from_vec::<u8>(vec![0; 100]);
        arr.codec = Some(Codec {
            name: crate::codec::CodecName::LZ4,
            level: Codec::UNSET,
            shuffle: Codec::UNSET,
            compressor: Codec::UNSET,
            original_data_type: NDDataType::UInt32,
        });
        let info = arr.info();
        assert_eq!(
            (info.num_elements, info.bytes_per_element, info.total_bytes),
            (64 * 48, 4, 64 * 48 * 4)
        );
        assert_eq!(arr.compressed_size(), 100);
    }

    #[test]
    fn test_ndarray_info_3d_rgb() {
        use crate::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        use crate::color::NDColorMode;

        // Without ColorMode attribute: defaults to Mono (x=dim0, y=dim1, color=dim2)
        let dims = vec![
            NDDimension::new(3),
            NDDimension::new(640),
            NDDimension::new(480),
        ];
        let arr = NDArray::new(dims, NDDataType::UInt8);
        let info = arr.info();
        assert_eq!(info.x_size, 3);
        assert_eq!(info.y_size, 640);
        assert_eq!(info.color_size, 480);

        // With ColorMode=RGB1: dim[0]=color, dim[1]=x, dim[2]=y
        let dims = vec![
            NDDimension::new(3),
            NDDimension::new(640),
            NDDimension::new(480),
        ];
        let mut arr = NDArray::new(dims, NDDataType::UInt8);
        arr.attributes.add(NDAttribute {
            name: "ColorMode".into(),
            description: "Color Mode".into(),
            source: NDAttrSource::Driver,
            value: NDAttrValue::Int32(NDColorMode::RGB1 as i32),
            source_impl: None,
        });
        let info = arr.info();
        assert_eq!(info.color_size, 3);
        assert_eq!(info.x_size, 640);
        assert_eq!(info.y_size, 480);
        assert_eq!(info.x_dim, 1);
        assert_eq!(info.y_dim, 2);
        assert_eq!(info.color_dim, 0);
        assert_eq!(info.num_elements, 3 * 640 * 480);
    }

    #[test]
    fn test_ndarray_info_1d() {
        let dims = vec![NDDimension::new(1024)];
        let arr = NDArray::new(dims, NDDataType::Float64);
        let info = arr.info();
        assert_eq!(info.x_size, 1024);
        // C parity: 1-D arrays leave ySize / colorSize at 0.
        assert_eq!(info.y_size, 0);
        assert_eq!(info.color_size, 0);
    }

    #[test]
    fn test_ndarray_info_4d_not_color() {
        // C++ getInfo gates the color block on `ndims == 3` exactly.
        // A 4-D array must leave color_size / color_dim / color_stride at 0
        // and only fill x/y from the first two dimensions.
        let dims = vec![
            NDDimension::new(8),
            NDDimension::new(640),
            NDDimension::new(480),
            NDDimension::new(5),
        ];
        let arr = NDArray::new(dims, NDDataType::UInt8);
        let info = arr.info();
        assert_eq!(info.x_size, 8);
        assert_eq!(info.y_size, 640);
        assert_eq!(info.color_size, 0, "4-D array must not get a color size");
        assert_eq!(info.x_dim, 0);
        assert_eq!(info.y_dim, 1);
        assert_eq!(info.color_dim, 0);
        assert_eq!(info.x_stride, 1);
        assert_eq!(info.y_stride, 8);
        assert_eq!(info.color_stride, 0);
        assert_eq!(info.num_elements, 8 * 640 * 480 * 5);
    }

    #[test]
    fn test_buffer_is_empty() {
        let buf = NDDataBuffer::zeros(NDDataType::UInt8, 0);
        assert!(buf.is_empty());
        let buf2 = NDDataBuffer::zeros(NDDataType::UInt8, 1);
        assert!(!buf2.is_empty());
    }

    #[test]
    fn test_codec_field_preserved() {
        let mut arr = NDArray::new(vec![NDDimension::new(10)], NDDataType::UInt8);
        arr.codec = Some(Codec {
            name: crate::codec::CodecName::JPEG,
            level: 0,
            shuffle: 0,
            compressor: 0,
            original_data_type: NDDataType::UInt8,
        });
        let cloned = arr.clone();
        assert_eq!(
            cloned.codec.as_ref().unwrap().name,
            crate::codec::CodecName::JPEG
        );
        assert_eq!(cloned.compressed_size(), 10);
    }

    /// `to_f64_vec` is `get_as_f64` over every index, and `from_f64` is
    /// `set_from_f64` at every index, for every element type — including
    /// the values the `as` cast saturates or zeroes.
    #[test]
    fn frame_wide_f64_conversions_match_the_per_element_ones() {
        let values = [
            -3.7,
            -0.2,
            0.0,
            0.6,
            1.4,
            200.5,
            70_000.9,
            5e9,
            -5e9,
            1e300,
            f64::NAN,
        ];
        for data_type in (0..10).map(|o| NDDataType::from_ordinal(o).unwrap()) {
            let from = NDDataBuffer::from_f64(data_type, &values);
            let mut set = NDDataBuffer::zeros(data_type, values.len());
            for (i, &v) in values.iter().enumerate() {
                set.set_from_f64(i, v);
            }
            assert_eq!(
                from.as_u8_slice(),
                set.as_u8_slice(),
                "{data_type:?} from_f64"
            );
            let to = from.to_f64_vec();
            let mut reused = vec![7.0; 3];
            let capacity_before = {
                reused.reserve(values.len());
                reused.capacity()
            };
            from.copy_to_f64(&mut reused);
            assert_eq!(reused.capacity(), capacity_before, "{data_type:?} reused");
            assert_eq!(reused.len(), to.len());
            assert!(
                reused
                    .iter()
                    .zip(&to)
                    .all(|(a, b)| a == b || (a.is_nan() && b.is_nan()))
            );
            for (i, &got) in to.iter().enumerate() {
                let want = from.get_as_f64(i).unwrap();
                assert!(
                    got == want || (got.is_nan() && want.is_nan()),
                    "{data_type:?}[{i}]: {got} vs {want}"
                );
            }
        }
    }

    #[test]
    fn as_u8_slice_mut_writes_the_elements_in_place() {
        let mut buf = NDDataBuffer::from_vec::<u16>(vec![0, 0]);
        buf.as_u8_slice_mut().copy_from_slice(
            &1u16
                .to_ne_bytes()
                .into_iter()
                .chain(2u16.to_ne_bytes())
                .collect::<Vec<_>>(),
        );
        let NDDataView::U16(v) = buf.view() else {
            panic!("the variant does not change");
        };
        assert_eq!(v, &[1, 2]);
        let mut empty = NDDataBuffer::from_vec::<f64>(vec![]);
        assert!(empty.as_u8_slice_mut().is_empty());
    }

    /// The storage still holds what a shrink dropped; growing back must not
    /// show it.
    #[test]
    fn resize_zeroes_growth_after_a_shrink() {
        let mut buf = NDDataBuffer::from_vec::<u16>(vec![7; 20]);
        buf.resize(5);
        buf.resize(20);
        let v = buf.as_slice::<u16>().unwrap();
        assert_eq!(v[..5], [7; 5]);
        assert!(v[5..].iter().all(|&x| x == 0), "{v:?}");
    }

    #[test]
    fn clone_copies_only_the_elements_in_use() {
        let mut buf = NDDataBuffer::from_vec::<u16>(vec![3; 1000]);
        buf.resize(4);
        let c = buf.clone();
        assert_eq!(c.as_slice::<u16>(), Some(&[3u16; 4][..]));
        assert!(c.capacity_bytes() < buf.capacity_bytes());
    }

    #[test]
    fn report_prints_the_time_stamp_as_c_percent_f() {
        let mut arr = NDArray::new(vec![NDDimension::new(2)], NDDataType::UInt8);
        arr.time_stamp = 1.5;
        assert!(arr.report(0).contains(", timeStamp=1.500000, "));
    }
}
