// RTEMS-EXEC-MODEL-ALLOW(1): checked, not waived — all 1 ran and passed
// on the exec backend (measured on this tree:
// `EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run -p ad-plugins-rs
// --all-features`, 556/556). ad-plugins-rs became a census subject when
// its `build.rs` began deriving `tokio_backend`; nothing here builds a
// CA server, and the reactor these obtain comes from `#[tokio::test]`
// itself, which the backend does not remove.
use asyn_rs::port::InterfaceMask;
use std::borrow::Cow;
use std::io::Read;
use std::sync::Arc;

#[cfg(feature = "parallel")]
use crate::par_util;
#[cfg(feature = "parallel")]
use rayon::prelude::*;

use ad_core_rs::codec::{Codec, CodecName, CodecStatus};
use ad_core_rs::ndarray::{NDArray, NDDataType, NDDimension};
use ad_core_rs::ndarray_pool::NDArrayPool;
use ad_core_rs::plugin::runtime::{
    NDPluginProcess, ParamUpdate, ProcessResult, WriteOutcome, WritePort, WriteVerdict,
};

use flate2::bufread::ZlibDecoder;
use flate2::{Compress, Compression, FlushCompress, Status};
use lz4_flex::block::{compress_into, decompress_into, get_maximum_output_size};
use parking_lot::Mutex;
use rust_hdf5::format::messages::filter::{apply_filters_masked, reverse_filters_masked_into};
use rust_hdf5::{
    BloscCompressCtx, BloscCompressor, BloscShuffle, FilterPipeline, blosc_decompress_ctx,
};

/// The original (uncompressed) element type of an NDArray.
///
/// For an uncompressed array this is the buffer's own type. For a compressed
/// array the typed buffer has collapsed to raw bytes (`UInt8`), so the original
/// type is read from [`Codec::original_data_type`], which the codec plugin set
/// on compress — mirroring C ADCore keeping it in `NDArray::dataType`
/// (NDPluginCodec.cpp:35-36). Shared by the decompress round-trip and the
/// NTNDArray converter, which needs it to publish `uncompressedSize` and
/// `codec.parameters` (C `NDDataTypeToScalar[src->dataType]`,
/// ntndArrayConverter.cpp:413-419) since a compressed array's value union no
/// longer carries the element type.
pub fn original_data_type(array: &NDArray) -> NDDataType {
    match &array.codec {
        Some(c) => c.original_data_type,
        None => array.data().data_type(),
    }
}

/// The bytes of the image `src` decodes to: its dims as `data_type`, the
/// output C's `allocArray(input, data_type)` gives every decompressor
/// (NDPluginCodec.cpp:64-84). A frame decoding to more or fewer is refused.
/// `None` when the dims overflow.
fn image_bytes(src: &NDArray, data_type: NDDataType) -> Option<usize> {
    src.dims
        .iter()
        .try_fold(data_type.element_size(), |n, d| n.checked_mul(d.size))
}

/// The `errorMessage` a codec reports when it produces no array
/// (C `result = NULL` + `NDCODEC_ERROR`).
pub type CodecFailure = Cow<'static, str>;

/// C's `allocArray` (NDPluginCodec.cpp:64-84): an output from the input's
/// pool (`input->pNDArrayPool`, or a throwaway pool for a frame that has
/// none), carrying `dims` and the input's identity, whose `len` bytes of
/// `data_type` `fill` writes in place. `alloc_failure` is the text C reports
/// when the pool cannot supply it.
fn codec_output_with(
    src: &NDArray,
    dims: Vec<NDDimension>,
    data_type: NDDataType,
    len: usize,
    alloc_failure: &'static str,
    fill: impl FnOnce(&mut [u8]) -> Result<(), CodecFailure>,
) -> Result<NDArray, CodecFailure> {
    let pool = src.pool().unwrap_or_else(|| NDArrayPool::new(0));
    let mut arr = pool
        .alloc_sized(dims, data_type, len)
        .map_err(|_| CodecFailure::from(alloc_failure))?;
    fill(arr.data_mut().as_u8_slice_mut())?;
    // `pool->copy(input, output, false, true, false)`: the metadata, not the data.
    arr.unique_id = src.unique_id;
    arr.copy_time_stamps_from(src);
    arr.attributes = src.attributes.clone();
    Ok(arr)
}

/// C's `allocArray(input, -1, bound)` for an encoder: `bound` `UInt8` bytes
/// under the input's dims, all charged to the pool as C charges them, which
/// `encode` fills from the start, returning the length the array is cut to
/// (C `compressedSize`).
fn encoded_output(
    src: &NDArray,
    bound: usize,
    codec: Codec,
    alloc_failure: &'static str,
    encode: impl FnOnce(&mut [u8]) -> Result<usize, CodecFailure>,
) -> Result<NDArray, CodecFailure> {
    let mut len = 0;
    let mut arr = codec_output_with(
        src,
        src.dims.clone(),
        NDDataType::UInt8,
        bound,
        alloc_failure,
        |dst| {
            len = encode(dst)?;
            Ok(())
        },
    )?;
    arr.data_mut().resize(len);
    arr.codec = Some(codec);
    Ok(arr)
}

/// [`encoded_output`] for an encoder that hands back its own buffer, copied
/// in. C's `bound` is charged, or the payload's size where C's encoder would
/// have written past it or stored the data raw instead.
fn compressed_output(
    src: &NDArray,
    bound: usize,
    bytes: &[u8],
    codec: Codec,
    alloc_failure: &'static str,
) -> Result<NDArray, CodecFailure> {
    encoded_output(src, bound.max(bytes.len()), codec, alloc_failure, |dst| {
        dst[..bytes.len()].copy_from_slice(bytes);
        Ok(bytes.len())
    })
}

/// C `LZ4_compressBound` (lz4.h:148).
fn lz4_compress_bound(n: usize) -> usize {
    n + n / 255 + 16
}

/// [`codec_output_with`] for a `name`-coded input, as C's decoders use
/// `allocArray(input, data_type)`: the input's dims as `data_type`, which
/// `decode` fills in place, returning the length of the image it decoded.
/// An image of any length but the array's fails. C fails a longer one too,
/// but succeeds on a short Zlib, Blosc, LZ4HDF5 or JPEG image and hands on
/// the reused buffer's stale bytes past it (NDPluginCodec.cpp:413, :517,
/// :684, :304-314); that C defect is not copied.
fn decoded_output(
    src: &NDArray,
    name: CodecName,
    data_type: NDDataType,
    decode_failure: &'static str,
    alloc_failure: &'static str,
    decode: impl FnOnce(&mut [u8]) -> Option<usize>,
) -> Result<NDArray, CodecFailure> {
    if src.codec.as_ref().map(|c| &c.name) != Some(&name) {
        return Err(decode_failure.into());
    }
    codec_output_with(
        src,
        src.dims.clone(),
        data_type,
        image_bytes(src, data_type).ok_or(decode_failure)?,
        alloc_failure,
        |dst| match decode(dst) {
            Some(n) if n == dst.len() => Ok(()),
            _ => Err(decode_failure.into()),
        },
    )
}

/// Compress an NDArray using LZ4.
///
/// The raw bytes of the data buffer are compressed with LZ4 (block mode, size-prepended).
/// The original data type ordinal is stored as an attribute so decompression can
/// reconstruct the correct typed buffer.
pub fn compress_lz4(src: &NDArray) -> Result<NDArray, CodecFailure> {
    let raw = src.data().as_u8_slice();
    let original_size = raw.len();
    let codec = Codec {
        name: CodecName::LZ4,
        level: Codec::UNSET,
        shuffle: Codec::UNSET,
        compressor: Codec::UNSET,
        // The original element type travels in the codec (C `NDArray::dataType`,
        // NDPluginCodec.cpp:35-36), so decompression can rebuild the buffer.
        original_data_type: src.data().data_type(),
    };

    // C allocates `LZ4_compressBound` (NDPluginCodec.cpp:563-564) and reports
    // its own text, typo included (:567). lz4_flex compresses only into room
    // for its own bound, which is more, so that is held and charged.
    // C++ uses raw LZ4_compress_default (no size header).
    let arr = encoded_output(
        src,
        lz4_compress_bound(original_size).max(get_maximum_output_size(original_size)),
        codec,
        "Failed to allocate BZLZ4 output array",
        |dst| Ok(compress_into(raw, dst).expect("room for lz4_flex's bound")),
    )?;

    let compressed_size = arr.data().len();
    tracing::debug!(
        original_size,
        compressed_size,
        ratio = original_size as f64 / compressed_size.max(1) as f64,
        "LZ4 compress"
    );
    Ok(arr)
}

/// Decompress an LZ4-compressed NDArray.
///
/// Returns `None` if the codec is not LZ4 or decompression fails.
/// The original typed buffer is reconstructed using the stored data type attribute.
pub fn decompress_lz4(src: &NDArray) -> Result<NDArray, CodecFailure> {
    // C++ uses LZ4_decompress_fast with a known uncompressed size; the original
    // element type travels in the codec (C `NDArray::dataType`).
    decoded_output(
        src,
        CodecName::LZ4,
        original_data_type(src),
        "Failed to LZ4 decompress",
        "Failed to allocate LZ4 output array",
        |dst| decompress_into(src.data().as_u8_slice(), dst).ok(),
    )
}

// ---------------------------------------------------------------------------
// Zlib (deflate) — port of the C++ NDCodec ZLIB codec
// ---------------------------------------------------------------------------
//
// C++ `compressZlib`/`decompressZlib` call zlib `compress2`/`uncompress` on the
// raw element bytes. We use `flate2`'s `Compress`/`ZlibDecoder`, which emit
// and parse the same zlib (RFC 1950) stream. The original data type is stored
// as an attribute so decompression can rebuild the typed buffer.

/// C seeds `ZLIB_CLEVEL` with 6 (NDPluginCodec.cpp:1109).
const ZLIB_DEFAULT_LEVEL: i32 = 6;

/// Compress an NDArray using zlib (deflate).
///
/// Mirrors C++ `compressZlib`. The raw bytes of the data buffer are compressed
/// with a zlib stream. The original data type ordinal is stored as an attribute
/// so decompression can reconstruct the correct typed buffer. `level` is
/// `ZLIB_CLEVEL`, which the port write clamps to 0..=9 (NDPluginCodec.cpp:1007-1011).
pub fn compress_zlib(src: &NDArray, level: i32) -> Result<NDArray, CodecFailure> {
    let raw = src.data().as_u8_slice();
    let original_data_type = src.data().data_type();
    let original_size = raw.len();

    let codec = Codec {
        name: CodecName::Zlib,
        level,
        shuffle: Codec::UNSET,
        compressor: Codec::UNSET,
        original_data_type,
    };

    // C `compress2` into `compressBound` bytes (NDPluginCodec.cpp:362-372,
    // compress.c:78); a stream that does not fit is an error (:376-381), not
    // the frame handed on uncompressed.
    let bound =
        original_size + (original_size >> 12) + (original_size >> 14) + (original_size >> 25) + 13;
    let deflate = |level: u32, dst: &mut [u8]| {
        let mut z = Compress::new(Compression::new(level), true);
        match z.compress(raw, dst, FlushCompress::Finish) {
            Ok(Status::StreamEnd) => Some(z.total_out() as usize),
            _ => None,
        }
    };
    let arr = encoded_output(
        src,
        bound,
        codec,
        "Failed to allocate zlib output array",
        |dst| {
            // zlib stores a block that does not shrink, which is what keeps
            // it in `compressBound`; miniz's level 1 keeps blocks past its
            // 32 KiB window Huffman-coded and can overrun it on noise. Such a
            // frame is stored instead: 31 KiB blocks of 5 bytes overhead fit.
            deflate(level.clamp(0, 9) as u32, dst)
                .or_else(|| deflate(0, dst))
                .ok_or_else(|| "zlib compress2 failed".into())
        },
    )?;

    let compressed_size = arr.data().len();
    tracing::debug!(
        original_size,
        compressed_size,
        ratio = original_size as f64 / compressed_size.max(1) as f64,
        "Zlib compress"
    );
    Ok(arr)
}

/// Decompress a zlib-compressed NDArray.
///
/// Returns `None` if the codec is not Zlib or decompression fails.
/// The original typed buffer is reconstructed using the stored data type attribute.
pub fn decompress_zlib(src: &NDArray) -> Result<NDArray, CodecFailure> {
    decoded_output(
        src,
        CodecName::Zlib,
        original_data_type(src),
        "Failed to Zlib decompress",
        "Failed to allocate zlib output array",
        |dst| decode_zlib_into(src, dst),
    )
}

/// Inflate the zlib stream of `src` into `dst`, returning its length; `None`
/// for a corrupt stream or one that inflates past `dst`.
fn decode_zlib_into(src: &NDArray, dst: &mut [u8]) -> Option<usize> {
    let mut decoder = ZlibDecoder::new(src.data().as_u8_slice());
    let mut len = 0;
    while len < dst.len() {
        match decoder.read(&mut dst[len..]).ok()? {
            0 => return Some(len),
            n => len += n,
        }
    }
    // `dst` is full: the stream has to end here.
    (decoder.read(&mut [0u8]).ok()? == 0).then_some(len)
}

// ---------------------------------------------------------------------------
// LZ4HDF5 — port of the C++ NDCodec LZ4HDF5 codec
// ---------------------------------------------------------------------------
//
// C++ `compressLZ4`/`decompressLZ4` (the HAVE_BITSHUFFLE LZ4 variant) use the
// HDF5 LZ4 filter block framing. The container layout is:
//
//   8 bytes  total uncompressed size  (big-endian u64)
//   4 bytes  block size in bytes      (big-endian u32)
//   then, per block:
//     4 bytes  compressed block byte length (big-endian u32)
//     LZ4-block-compressed payload
//
// Each block compresses up to `block_size` raw bytes with the LZ4 block codec.
// The HDF5 LZ4 filter stores a block uncompressed when LZ4 does not shrink it;
// the framed length then equals the raw block length, which decompression uses
// to detect and copy the block verbatim.

/// Default LZ4HDF5 block size in bytes, lz4hdf5.c:36 `DEFAULT_BLOCK_SIZE` (1 GiB).
const LZ4HDF5_DEFAULT_BLOCK_SIZE: usize = 1 << 30;

/// Compress an NDArray with the HDF5 LZ4 filter framing (`lz4hdf5`).
///
/// Mirrors C++ `compressLZ4` (the HDF5 LZ4 filter variant). The raw data buffer
/// is split into fixed-size blocks, each LZ4-block-compressed, and the HDF5 LZ4
/// container header is prepended. The original data type is stored as an
/// attribute so decompression can rebuild the typed buffer. `block_size` is
/// `LZ4HDF5_BLOCKSIZE`: 0 selects the default and a block larger than the data
/// shrinks to it, as `lz4hdf5_compressBound` does (lz4hdf5.c:38-47).
pub fn compress_lz4hdf5(src: &NDArray, block_size: usize) -> Result<NDArray, CodecFailure> {
    let raw = src.data().as_u8_slice();
    let data_type = src.data().data_type();
    let original_size = raw.len();
    let mut block_size = if block_size == 0 {
        LZ4HDF5_DEFAULT_BLOCK_SIZE
    } else {
        block_size
    };
    if block_size > original_size && original_size > 0 {
        block_size = original_size;
    }

    let codec = Codec {
        name: CodecName::LZ4HDF5,
        level: Codec::UNSET,
        shuffle: Codec::UNSET,
        compressor: Codec::UNSET,
        original_data_type: data_type,
    };

    // C `lz4hdf5_compressBound` (lz4hdf5.c:38-47, NDPluginCodec.cpp:635-637),
    // which holds every block stored raw, or the room lz4_flex needs where
    // that is more.
    let bound = (lz4_compress_bound(original_size) + 12 + original_size.div_ceil(block_size) * 4)
        .max(lz4hdf5_in_place_size(original_size, block_size));
    let arr = encoded_output(
        src,
        bound,
        codec,
        "Failed to allocate LZ4HDF5 output array",
        |dst| encode_lz4hdf5_into(raw, block_size, dst).ok_or("Internal LZ4HDF5 error".into()),
    )?;

    let compressed_size = arr.data().len();
    tracing::debug!(
        original_size,
        compressed_size,
        ratio = original_size as f64 / compressed_size.max(1) as f64,
        "LZ4HDF5 compress"
    );
    Ok(arr)
}

/// The output lz4_flex needs to compress every `block`-byte block of an
/// `n`-byte HDF5 LZ4 container in place: a block's own bound past the blocks
/// before it, which take at most their raw size. The last full block can
/// need more than a short last block.
fn lz4hdf5_in_place_size(n: usize, block: usize) -> usize {
    let room = |k: usize, len: usize| 12 + 4 * (k + 1) + k * block + get_maximum_output_size(len);
    match n.div_ceil(block) {
        0 => 12,
        1 => room(0, n),
        k => room(k - 1, n - (k - 1) * block).max(room(k - 2, block)),
    }
}

/// Write the HDF5 LZ4 container of `raw` into `dst`, returning its length;
/// `None` when it does not fit.
fn encode_lz4hdf5_into(raw: &[u8], block_size: usize, dst: &mut [u8]) -> Option<usize> {
    // HDF5 LZ4 header: 8-byte total uncompressed size, 4-byte block size.
    let header = dst.get_mut(..12)?;
    header[..8].copy_from_slice(&(raw.len() as u64).to_be_bytes());
    header[8..].copy_from_slice(&(block_size as u32).to_be_bytes());

    let mut pos = 12;
    for block in raw.chunks(block_size) {
        let n = block.len();
        let (frame_len, payload) = dst.get_mut(pos..)?.split_at_mut_checked(4)?;
        let clen = compress_into(block, payload).ok()?;
        // The HDF5 LZ4 filter stores the block uncompressed when LZ4 does not
        // shrink it; the framed length then equals the raw block length.
        let clen = if clen < n {
            clen
        } else {
            payload.get_mut(..n)?.copy_from_slice(block);
            n
        };
        frame_len.copy_from_slice(&(clen as u32).to_be_bytes());
        pos += 4 + clen;
    }
    Some(pos)
}

/// Decompress an LZ4HDF5-compressed NDArray.
///
/// Returns `None` if the codec is not LZ4HDF5 or the container is malformed.
pub fn decompress_lz4hdf5(src: &NDArray) -> Result<NDArray, CodecFailure> {
    decoded_output(
        src,
        CodecName::LZ4HDF5,
        original_data_type(src),
        "Failed to LZ4 decompress",
        "Failed to allocate LZ4HDF5 output array",
        |dst| decode_lz4hdf5_into(src, dst),
    )
}

/// The block size `decompress_lz4hdf5` reports from an HDF5 LZ4 header, no
/// larger than the data (lz4hdf5.c:67-71); C writes it to `LZ4HDF5_BLOCKSIZE`
/// after every LZ4HDF5 decompress (NDPluginCodec.cpp:956-961).
fn lz4hdf5_header_block_size(src: &NDArray) -> Option<usize> {
    let buf = src.data().as_u8_slice();
    let total = u64::from_be_bytes(buf.get(0..8)?.try_into().ok()?) as usize;
    let block = u32::from_be_bytes(buf.get(8..12)?.try_into().ok()?) as usize;
    Some(block.min(total))
}

/// Decode the HDF5 LZ4 container of `src` into `dst`, returning its total
/// length; `None` when it is malformed or longer than `dst`
/// (lz4hdf5.c:61-64).
fn decode_lz4hdf5_into(src: &NDArray, dst: &mut [u8]) -> Option<usize> {
    let buf = src.data().as_u8_slice();
    if buf.len() < 12 {
        return None;
    }
    let total_bytes = u64::from_be_bytes(buf[0..8].try_into().ok()?) as usize;
    let block_size = u32::from_be_bytes(buf[8..12].try_into().ok()?) as usize;
    if block_size == 0 {
        return None;
    }

    let mut pos = 12usize;
    for block in dst.get_mut(..total_bytes)?.chunks_mut(block_size) {
        let n = block.len();
        if pos + 4 > buf.len() {
            return None;
        }
        let clen = u32::from_be_bytes(buf[pos..pos + 4].try_into().ok()?) as usize;
        pos += 4;
        if pos + clen > buf.len() {
            return None;
        }
        let block_payload = &buf[pos..pos + clen];
        if clen == n {
            // Block was stored uncompressed (LZ4 did not shrink it).
            block.copy_from_slice(block_payload);
        } else if decompress_into(block_payload, block).ok()? != n {
            return None;
        }
        pos += clen;
    }
    Some(total_bytes)
}

// ---------------------------------------------------------------------------
// Bitshuffle / LZ4 (bslz4) — port of the C++ NDCodec BSLZ4 codec
// ---------------------------------------------------------------------------
//
// C++ `compressBSLZ4`/`decompressBSLZ4` call `bshuf_compress_lz4` /
// `bshuf_decompress_lz4` from the Bitshuffle library. We reproduce both the
// bitshuffle bit-transpose and the bslz4 container format here so the output
// is byte-compatible with the HDF5 `bslz4` filter:
//
//   8 bytes  total uncompressed size  (big-endian u64)
//   4 bytes  block size in elements   (big-endian u32)
//   then, per block:
//     4 bytes  compressed block byte length (big-endian u32)
//     LZ4-block-compressed, bit-shuffled block payload
//
// Bitshuffle transposes the *bit* matrix of a block: a block of `n` elements
// of `elem_size` bytes is viewed as an `n` x `(elem_size*8)` bit matrix and
// transposed to `(elem_size*8)` x `n`. Bitshuffle requires the per-block
// element count to be a multiple of 8 for the bit transpose; a trailing
// partial block is byte-transposed only (this matches the reference library).

/// Bitshuffle target block size in bytes (library `BSHUF_TARGET_BLOCK_SIZE_B`).
const BSHUF_TARGET_BLOCK_SIZE_B: usize = 8192;
/// Block element count must be a multiple of this (`BSHUF_BLOCKED_MULT`).
const BSHUF_BLOCKED_MULT: usize = 8;
/// Recommended minimum block size in elements (`BSHUF_MIN_RECOMMEND_BLOCK`).
const BSHUF_MIN_RECOMMEND_BLOCK: usize = 128;

/// Default bitshuffle block size in elements for a given element size.
///
/// Mirrors `bshuf_default_block_size` (bitshuffle_core.c:1828): `TARGET /
/// elem_size` rounded down to a multiple of `BSHUF_BLOCKED_MULT`, floored at
/// `BSHUF_MIN_RECOMMEND_BLOCK`. This value must stay stable across versions or
/// previously-encoded streams become undecodable.
pub(crate) fn bshuf_default_block_size(elem_size: usize) -> usize {
    let bs = BSHUF_TARGET_BLOCK_SIZE_B / elem_size.max(1);
    let bs = (bs / BSHUF_BLOCKED_MULT) * BSHUF_BLOCKED_MULT;
    bs.max(BSHUF_MIN_RECOMMEND_BLOCK)
}

/// 8x8 bit-matrix transpose of a quadword, little-endian convention
/// (library macro `TRANS_BIT_8X8`, bitshuffle_core.c:89).
#[inline]
fn trans_bit_8x8(mut x: u64) -> u64 {
    let t = (x ^ (x >> 7)) & 0x00AA_00AA_00AA_00AA;
    x = x ^ t ^ (t << 7);
    let t = (x ^ (x >> 14)) & 0x0000_CCCC_0000_CCCC;
    x = x ^ t ^ (t << 14);
    let t = (x ^ (x >> 28)) & 0x0000_0000_F0F0_F0F0;
    x = x ^ t ^ (t << 28);
    x
}

/// Read 8 bytes at `off` as a little-endian quadword.
#[inline]
fn read_u64_le(b: &[u8], off: usize) -> u64 {
    u64::from_le_bytes(b[off..off + 8].try_into().unwrap())
}

/// Transpose bytes within elements (library `bshuf_trans_byte_elem_scal`,
/// bitshuffle_core.c:174). `size` is a multiple of 8 for every shuffled block.
/// With the `simd` feature the 2-, 4- and 8-byte elements go through
/// `bshuf_simd::trans_byte_elem` first; the loops pick up where it stopped.
fn bshuf_trans_byte_elem(input: &[u8], out: &mut [u8], size: usize, elem_size: usize) {
    if elem_size == 1 {
        out[..size].copy_from_slice(&input[..size]);
        return;
    }
    #[cfg(feature = "simd")]
    let done = fearless_simd::dispatch!(ad_core_rs::simd::level(), s => bshuf_simd::trans_byte_elem(s, input, out, size, elem_size));
    #[cfg(not(feature = "simd"))]
    let done = 0;
    bshuf_trans_byte_elem_from(done, input, out, size, elem_size);
}

/// The element loops of [`bshuf_trans_byte_elem`] from element `from`, a
/// multiple of 8.
fn bshuf_trans_byte_elem_from(
    from: usize,
    input: &[u8],
    out: &mut [u8],
    size: usize,
    elem_size: usize,
) {
    let mut ii = from;
    while ii + 7 < size {
        for jj in 0..elem_size {
            for kk in 0..8 {
                out[jj * size + ii + kk] = input[ii * elem_size + kk * elem_size + jj];
            }
        }
        ii += 8;
    }
    // Remainder (size % 8); never taken for a shuffled block but kept faithful.
    let mut ii = size - size % 8;
    while ii < size {
        for jj in 0..elem_size {
            out[jj * size + ii] = input[ii * elem_size + jj];
        }
        ii += 1;
    }
}

/// Transpose bits within bytes (library `bshuf_trans_bit_byte_scal`,
/// bitshuffle_core.c:219, little-endian path). With the `simd` feature
/// `bshuf_simd::trans_bit_byte` runs first; the loop picks up where it
/// stopped.
fn bshuf_trans_bit_byte(input: &[u8], out: &mut [u8], size: usize, elem_size: usize) {
    let nbyte = elem_size * size;
    #[cfg(feature = "simd")]
    let done = fearless_simd::dispatch!(ad_core_rs::simd::level(), s => bshuf_simd::trans_bit_byte(s, input, out, nbyte));
    #[cfg(not(feature = "simd"))]
    let done = 0;
    bshuf_trans_bit_byte_from(done, input, out, nbyte);
}

/// The quadword loop of [`bshuf_trans_bit_byte`] from byte `from`, a
/// multiple of 8.
fn bshuf_trans_bit_byte_from(from: usize, input: &[u8], out: &mut [u8], nbyte: usize) {
    let nbyte_bitrow = nbyte / 8;
    for ii in from / 8..nbyte_bitrow {
        let mut x = trans_bit_8x8(read_u64_le(input, ii * 8));
        for kk in 0..8 {
            out[kk * nbyte_bitrow + ii] = x as u8;
            x >>= 8;
        }
    }
}

/// Transpose rows of shuffled bits within groups of eight (library
/// `bshuf_trans_bitrow_eight` -> `bshuf_trans_elem`, lda=8, ldb=elem_size).
fn bshuf_trans_bitrow_eight(input: &[u8], out: &mut [u8], size: usize, elem_size: usize) {
    let nbyte_bitrow = size / 8;
    for ii in 0..8 {
        for jj in 0..elem_size {
            let src = (ii * elem_size + jj) * nbyte_bitrow;
            let dst = (jj * 8 + ii) * nbyte_bitrow;
            out[dst..dst + nbyte_bitrow].copy_from_slice(&input[src..src + nbyte_bitrow]);
        }
    }
}

/// The stage buffers of one block's transposes, sized for the largest
/// block of a stream and reused across its blocks.
struct BshufScratch {
    a: Vec<u8>,
    b: Vec<u8>,
    c: Vec<u8>,
}

impl BshufScratch {
    fn new(nbyte: usize) -> Self {
        Self {
            a: vec![0u8; nbyte],
            b: vec![0u8; nbyte],
            c: vec![0u8; nbyte],
        }
    }
}

/// Bit-transpose one block of `size` elements (a multiple of 8) — library
/// `bshuf_trans_bit_elem_scal` (bitshuffle_core.c:256): byte transpose, then
/// bit-within-byte transpose, then bit-row transpose — into `out`.
fn bshuf_trans_bit_elem_into(
    input: &[u8],
    scratch: &mut BshufScratch,
    out: &mut [u8],
    size: usize,
    elem_size: usize,
) {
    debug_assert_eq!(size % 8, 0);
    let nbyte = size * elem_size;
    let (a, b) = (&mut scratch.a[..nbyte], &mut scratch.b[..nbyte]);
    bshuf_trans_byte_elem(input, a, size, elem_size);
    bshuf_trans_bit_byte(a, b, size, elem_size);
    bshuf_trans_bitrow_eight(b, out, size, elem_size);
}

/// [`bshuf_trans_bit_elem_into`] into a fresh buffer.
#[cfg(test)]
fn bshuf_trans_bit_elem(input: &[u8], size: usize, elem_size: usize) -> Vec<u8> {
    let nbyte = size * elem_size;
    let mut out = vec![0u8; nbyte];
    bshuf_trans_bit_elem_into(
        input,
        &mut BshufScratch::new(nbyte),
        &mut out,
        size,
        elem_size,
    );
    out
}

/// Transpose bytes for data organized as one row per bit (library
/// `bshuf_trans_byte_bitrow_scal`, bitshuffle_core.c:281). With the `simd`
/// feature `bshuf_simd::trans_byte_bitrow` runs first; the loops pick up
/// at the column where it stopped.
fn bshuf_trans_byte_bitrow(input: &[u8], out: &mut [u8], size: usize, elem_size: usize) {
    #[cfg(feature = "simd")]
    let done = fearless_simd::dispatch!(ad_core_rs::simd::level(), s => bshuf_simd::trans_byte_bitrow(s, input, out, size, elem_size));
    #[cfg(not(feature = "simd"))]
    let done = 0;
    bshuf_trans_byte_bitrow_from(done, input, out, size, elem_size);
}

/// The column loops of [`bshuf_trans_byte_bitrow`] from column `from`.
fn bshuf_trans_byte_bitrow_from(
    from: usize,
    input: &[u8],
    out: &mut [u8],
    size: usize,
    elem_size: usize,
) {
    let nbyte_row = size / 8;
    for jj in 0..elem_size {
        for ii in from..nbyte_row {
            for kk in 0..8 {
                out[ii * 8 * elem_size + jj * 8 + kk] = input[(jj * 8 + kk) * nbyte_row + ii];
            }
        }
    }
}

/// Shuffle bits within the bytes of eight-element groups (library
/// `bshuf_shuffle_bit_eightelem_scal`, bitshuffle_core.c:308, LE path). With
/// the `simd` feature `bshuf_simd::shuffle_bit_eightelem` runs first; the
/// loop picks up at the quadword where it stopped.
fn bshuf_shuffle_bit_eightelem(input: &[u8], out: &mut [u8], size: usize, elem_size: usize) {
    let nbyte = elem_size * size;
    #[cfg(feature = "simd")]
    let done = fearless_simd::dispatch!(ad_core_rs::simd::level(), s => bshuf_simd::shuffle_bit_eightelem(s, input, out, nbyte, elem_size));
    #[cfg(not(feature = "simd"))]
    let done = 0;
    bshuf_shuffle_bit_eightelem_from(done, input, out, nbyte, elem_size);
}

/// The quadword loop of [`bshuf_shuffle_bit_eightelem`] from byte `from`, a
/// multiple of 8: the library walks the quadwords group-column first, this
/// walks them in address order, and every quadword lands in the same place.
fn bshuf_shuffle_bit_eightelem_from(
    from: usize,
    input: &[u8],
    out: &mut [u8],
    nbyte: usize,
    elem_size: usize,
) {
    let group = 8 * elem_size;
    let mut p = from;
    while p + 7 < nbyte {
        let mut x = trans_bit_8x8(read_u64_le(input, p));
        let base = p / group * group + p % group / 8;
        for kk in 0..8 {
            out[base + kk * elem_size] = x as u8;
            x >>= 8;
        }
        p += 8;
    }
}

/// The bitshuffle transposes on `fearless_simd` lanes. Each kernel covers
/// the vector-sized prefix of its input and returns where it stopped, so
/// the scalar loop after it finishes the rest.
#[cfg(feature = "simd")]
mod bshuf_simd {
    use fearless_simd::{Simd, prelude::*};
    use fearless_simd_macros::simd;

    // The kernels reinterpret byte vectors as quadword lanes and back, which
    // is `read_u64_le` only on a little-endian host.
    const _: () = assert!(cfg!(target_endian = "little"));

    /// [`super::trans_bit_8x8`] on every quadword lane of `x`, back as
    /// bytes: byte `8 * k + r` holds bit `r` of each byte of quadword `k`.
    #[inline(always)]
    fn bit_transposed<S: Simd>(simd: S, x: S::u8s) -> S::u8s {
        let mut x = S::u64s::from_bytes(x);
        let m = S::u64s::splat(simd, 0x00AA_00AA_00AA_00AA);
        let t = (x ^ (x >> 7)) & m;
        x = x ^ t ^ (t << 7);
        let m = S::u64s::splat(simd, 0x0000_CCCC_0000_CCCC);
        let t = (x ^ (x >> 14)) & m;
        x = x ^ t ^ (t << 14);
        let m = S::u64s::splat(simd, 0x0000_0000_F0F0_F0F0);
        let t = (x ^ (x >> 28)) & m;
        x = x ^ t ^ (t << 28);
        x.to_bytes()
    }

    /// The byte shuffle that turns [`bit_transposed`] output into its eight
    /// bit rows, `LEN / 8` bytes each: byte `r * q + k` takes byte
    /// `8 * k + r`.
    #[inline(always)]
    fn row_order<S: Simd>(simd: S) -> S::u8s {
        let q = S::u8s::LEN / 8;
        S::u8s::from_fn(simd, |i| (8 * (i % q) + i / q) as u8)
    }

    /// [`super::bshuf_trans_byte_elem`] for 2-, 4- and 8-byte elements: the
    /// vector's worth of elements is `elem_size` byte vectors, and each
    /// deinterleave level halves the byte stride, so after `log2(elem_size)`
    /// levels vector `k` holds byte `k` of every element. Returns the
    /// elements done, 0 for any other element size.
    #[simd]
    pub(super) fn trans_byte_elem<S: Simd>(
        simd: S,
        input: &[u8],
        out: &mut [u8],
        size: usize,
        elem_size: usize,
    ) -> usize {
        if !matches!(elem_size, 2 | 4 | 8) {
            return 0;
        }
        let n = S::u8s::LEN;
        let mut v = [S::u8s::splat(simd, 0); 8];
        let mut ii = 0;
        while ii + n <= size {
            let chunk = &input[ii * elem_size..(ii + n) * elem_size];
            for (k, x) in v[..elem_size].iter_mut().enumerate() {
                *x = S::u8s::from_slice(simd, &chunk[k * n..(k + 1) * n]);
            }
            let mut stride = elem_size;
            while stride > 1 {
                let mut next = v;
                for k in 0..elem_size / 2 {
                    let (lo, hi) = v[2 * k].deinterleave(v[2 * k + 1]);
                    next[k] = lo;
                    next[elem_size / 2 + k] = hi;
                }
                v = next;
                stride /= 2;
            }
            for (k, x) in v[..elem_size].iter().enumerate() {
                x.store_slice(&mut out[k * size + ii..k * size + ii + n]);
            }
            ii += n;
        }
        ii
    }

    /// [`super::bshuf_trans_bit_byte`]: a vector of bytes at a time, its bit
    /// rows stored as `LEN / 8` bytes into the eight output rows. Returns
    /// the bytes done.
    #[simd]
    pub(super) fn trans_bit_byte<S: Simd>(
        simd: S,
        input: &[u8],
        out: &mut [u8],
        nbyte: usize,
    ) -> usize {
        let n = S::u8s::LEN;
        let q = n / 8;
        let nbyte_bitrow = nbyte / 8;
        let order = row_order(simd);
        let mut ii = 0;
        while ii + n <= nbyte {
            let rows = bit_transposed(simd, S::u8s::from_slice(simd, &input[ii..ii + n]))
                .swizzle_dyn(order);
            for (r, bytes) in rows.as_slice().chunks_exact(q).enumerate() {
                let o = r * nbyte_bitrow + ii / 8;
                out[o..o + q].copy_from_slice(bytes);
            }
            ii += n;
        }
        ii
    }

    /// One zip level of the row transpose: units `w` bytes wide, row groups
    /// `2m` and `2m + 1` of the same column range interleaved into the two
    /// column halves of group `m`. Units of 16 bytes and up are the quadword
    /// zip followed by `perm`, the lane permutation that regroups its
    /// alternating quadwords into alternating units.
    #[inline(always)]
    fn zip<S: Simd>(a: S::u8s, b: S::u8s, w: usize, perm: S::u8s) -> (S::u8s, S::u8s) {
        match w {
            1 => a.interleave(b),
            2 => {
                let (lo, hi) = S::u16s::from_bytes(a).interleave(S::u16s::from_bytes(b));
                (lo.to_bytes(), hi.to_bytes())
            }
            4 => {
                let (lo, hi) = S::u32s::from_bytes(a).interleave(S::u32s::from_bytes(b));
                (lo.to_bytes(), hi.to_bytes())
            }
            8 => {
                let (lo, hi) = S::u64s::from_bytes(a).interleave(S::u64s::from_bytes(b));
                (lo.to_bytes(), hi.to_bytes())
            }
            _ => {
                let (lo, hi) = S::u64s::from_bytes(a).interleave(S::u64s::from_bytes(b));
                (
                    lo.to_bytes().swizzle_dyn(perm),
                    hi.to_bytes().swizzle_dyn(perm),
                )
            }
        }
    }

    /// The permutation [`zip`] applies after the quadword zip for a unit of
    /// `w` bytes: unit `t`'s `u = w / 8` quadwords of the first operand sit
    /// at even lanes `2 * (t * u + s)`, the second operand's at the odd
    /// lanes after them.
    #[inline(always)]
    fn zip_perm<S: Simd>(simd: S, w: usize) -> S::u8s {
        let u = (w / 8).max(1);
        S::u8s::from_fn(simd, |i| {
            let lane = i / 8;
            let (t, s) = (lane / (2 * u), lane % (2 * u));
            let src = if s < u {
                2 * (t * u + s)
            } else {
                2 * (t * u + s - u) + 1
            };
            (src * 8 + i % 8) as u8
        })
    }

    /// [`super::bshuf_trans_byte_bitrow`], a plain `8 * elem_size` rows by
    /// `size / 8` columns byte transpose: a vector of columns at a time, the
    /// rows zipped level by level (bytes, then 16-, 32-, 64-bit units, and
    /// on up) until each vector holds whole columns of a group of `g` row
    /// groups, or one column piece when the column is taller than the
    /// vector; the vectors then go out column by column, row group by row
    /// group. Returns the columns done.
    #[simd]
    pub(super) fn trans_byte_bitrow<S: Simd>(
        simd: S,
        input: &[u8],
        out: &mut [u8],
        size: usize,
        elem_size: usize,
    ) -> usize {
        if !matches!(elem_size, 1 | 2 | 4 | 8) {
            return 0;
        }
        let n = S::u8s::LEN;
        let nbyte_row = size / 8;
        let nrows = 8 * elem_size;
        let perms = [zip_perm(simd, 16), zip_perm(simd, 32)];
        let mut a = [S::u8s::splat(simd, 0); 64];
        let mut b = [S::u8s::splat(simd, 0); 64];
        let mut ii = 0;
        while ii + n <= nbyte_row {
            for (k, x) in a[..nrows].iter_mut().enumerate() {
                let s = k * nbyte_row + ii;
                *x = S::u8s::from_slice(simd, &input[s..s + n]);
            }
            let (mut src, mut dst) = (&mut a, &mut b);
            let (mut g, mut c, mut w) = (nrows, 1, 1);
            while g > 1 && w < n {
                let perm = perms[usize::from(w == 32)];
                for m in 0..g / 2 {
                    for j in 0..c {
                        let (lo, hi) =
                            zip::<S>(src[2 * m * c + j], src[(2 * m + 1) * c + j], w, perm);
                        dst[2 * m * c + 2 * j] = lo;
                        dst[2 * m * c + 2 * j + 1] = hi;
                    }
                }
                std::mem::swap(&mut src, &mut dst);
                g /= 2;
                c *= 2;
                w *= 2;
            }
            for j in 0..c {
                for rg in 0..g {
                    let o = ii * nrows + (j * g + rg) * n;
                    src[rg * c + j].store_slice(&mut out[o..o + n]);
                }
            }
            ii += n;
        }
        ii
    }

    /// [`super::bshuf_shuffle_bit_eightelem`]: a vector of bytes at a time.
    /// When a vector sits inside one eight-element group its bit rows are
    /// runs of consecutive quadwords, one copy per row; when it covers
    /// whole groups the output bytes are a permutation of the transposed
    /// bytes, one byte shuffle and one store. Returns the bytes done.
    #[simd]
    pub(super) fn shuffle_bit_eightelem<S: Simd>(
        simd: S,
        input: &[u8],
        out: &mut [u8],
        nbyte: usize,
        elem_size: usize,
    ) -> usize {
        let n = S::u8s::LEN;
        let q = n / 8;
        let group = 8 * elem_size;
        let mut ii = 0;
        if group >= n {
            let order = row_order(simd);
            while ii + n <= nbyte {
                let rows = bit_transposed(simd, S::u8s::from_slice(simd, &input[ii..ii + n]))
                    .swizzle_dyn(order);
                let base = ii / group * group + ii % group / 8;
                for (r, bytes) in rows.as_slice().chunks_exact(q).enumerate() {
                    let o = base + r * elem_size;
                    out[o..o + q].copy_from_slice(bytes);
                }
                ii += n;
            }
        } else {
            let order = S::u8s::from_fn(simd, |i| {
                let (t, rem) = (i / group, i % group);
                let (r, e) = (rem / elem_size, rem % elem_size);
                (8 * (t * elem_size + e) + r) as u8
            });
            while ii + n <= nbyte {
                bit_transposed(simd, S::u8s::from_slice(simd, &input[ii..ii + n]))
                    .swizzle_dyn(order)
                    .store_slice(&mut out[ii..ii + n]);
                ii += n;
            }
        }
        ii
    }
}

/// Inverse of [`bshuf_trans_bit_elem_into`] — library
/// `bshuf_untrans_bit_elem_scal` (bitshuffle_core.c:349) — into `out`.
fn bshuf_untrans_bit_elem_into(
    input: &[u8],
    scratch: &mut BshufScratch,
    out: &mut [u8],
    size: usize,
    elem_size: usize,
) {
    debug_assert_eq!(size % 8, 0);
    let nbyte = size * elem_size;
    let tmp = &mut scratch.b[..nbyte];
    bshuf_trans_byte_bitrow(input, tmp, size, elem_size);
    bshuf_shuffle_bit_eightelem(tmp, out, size, elem_size);
}

/// [`bshuf_untrans_bit_elem_into`] into a fresh buffer.
#[cfg(test)]
fn bshuf_untrans_bit_elem(input: &[u8], size: usize, elem_size: usize) -> Vec<u8> {
    let nbyte = size * elem_size;
    let mut out = vec![0u8; nbyte];
    bshuf_untrans_bit_elem_into(
        input,
        &mut BshufScratch::new(nbyte),
        &mut out,
        size,
        elem_size,
    );
    out
}

/// Bit-transpose and LZ4-block-compress one block (a multiple of 8
/// elements) and write its frame `[u32 nbytes_BE][lz4]` at the start of
/// `out`, which holds its [`bslz4_frame_bound`], returning the frame's length
/// (library `bshuf_compress_lz4_block`, bitshuffle.c:32).
fn bshuf_compress_lz4_block(
    out: &mut [u8],
    block: &[u8],
    elem_size: usize,
    scratch: &mut BshufScratch,
) -> usize {
    let nbyte = block.len();
    let mut shuffled = std::mem::take(&mut scratch.c);
    bshuf_trans_bit_elem_into(
        block,
        scratch,
        &mut shuffled[..nbyte],
        nbyte / elem_size,
        elem_size,
    );
    let (len, lz4) = out.split_at_mut(4);
    let clen =
        compress_into(&shuffled[..nbyte], lz4).expect("out holds the frame's lz4_flex bound");
    len.copy_from_slice(&(clen as u32).to_be_bytes());
    scratch.c = shuffled;
    4 + clen
}

/// The most an `nbyte`-byte block's frame takes: lz4_flex compresses only
/// into room for its own bound.
fn bslz4_frame_bound(nbyte: usize) -> usize {
    4 + get_maximum_output_size(nbyte)
}

thread_local! {
    /// [`compress_bslz4`]'s frame staging, taken for a frame and put back.
    static BSLZ4_STAGING: std::cell::Cell<Vec<u8>> = const { std::cell::Cell::new(Vec::new()) };
}

/// LZ4-decode and bit-untranspose one frame's payload (library
/// `bshuf_decompress_lz4_block`, bitshuffle.c:78) into `dst`, its block.
fn bshuf_decompress_lz4_block(
    lz4: &[u8],
    elem_size: usize,
    scratch: &mut BshufScratch,
    dst: &mut [u8],
) -> Option<()> {
    let nbyte = dst.len();
    let mut shuffled = std::mem::take(&mut scratch.a);
    let n = decompress_into(lz4, &mut shuffled[..nbyte]).ok();
    if n == Some(nbyte) {
        bshuf_untrans_bit_elem_into(
            &shuffled[..nbyte],
            scratch,
            dst,
            nbyte / elem_size,
            elem_size,
        );
    }
    scratch.a = shuffled;
    (n == Some(nbyte)).then_some(())
}

/// Whether [`bslz4_compress_blocks`] runs `blocked` bytes in blocks of
/// `block_bytes` on the pool. 800 ps per byte serially; the split measured
/// faster at u16 1024x1024 and 2048x2048 at every frame gap, node0 and both
/// sockets (0.19-0.44x serial), and is taken from 1500 us, under a
/// 1024x1024 u16 frame. Smaller frames were not measured.
#[cfg(feature = "parallel")]
fn bslz4_compress_pooled(blocked: usize, block_bytes: usize) -> bool {
    par_util::pool_wins(blocked, 800, 1500, blocked.div_ceil(block_bytes))
}

/// The runs of frames [`bslz4_compress_blocks`] staged, each a start and
/// length, in block order, and the pool that compressed them, which the
/// copy out runs on.
struct Runs {
    spans: Vec<(usize, usize)>,
    #[cfg(feature = "parallel")]
    pool: Option<&'static rayon::ThreadPool>,
}

/// Compress `blocked` (whole blocks of `block_bytes`, then the partial
/// block) into runs of frames in `staging`, which holds every frame's bound.
/// C runs these blocks as one
/// OpenMP loop when built with it (`bshuf_blocked_wrap_fun`,
/// bitshuffle_core.c:1689), which ADSupport is not.
fn bslz4_compress_blocks(
    blocked: &[u8],
    block_bytes: usize,
    elem_size: usize,
    staging: &mut [u8],
) -> Runs {
    let compress_run = |run: &[u8], slot: &mut [u8], scratch: &mut BshufScratch| {
        run.chunks(block_bytes).fold(0, |len, block| {
            len + bshuf_compress_lz4_block(&mut slot[len..], block, elem_size, scratch)
        })
    };
    #[cfg(feature = "parallel")]
    if bslz4_compress_pooled(blocked.len(), block_bytes) {
        let pool = par_util::thread_pool();
        // A few runs per worker, each into a slot of its frames' bounds.
        let runs = 4 * pool.current_num_threads();
        let run_blocks = blocked.len().div_ceil(block_bytes).div_ceil(runs);
        let slot_bytes = run_blocks * bslz4_frame_bound(block_bytes);
        let spans = pool.install(|| {
            blocked
                .par_chunks(run_blocks * block_bytes)
                .zip(staging.par_chunks_mut(slot_bytes))
                .enumerate()
                .map_init(
                    || BshufScratch::new(block_bytes),
                    |scratch, (k, (run, slot))| (k * slot_bytes, compress_run(run, slot, scratch)),
                )
                .collect()
        });
        return Runs {
            spans,
            pool: Some(pool),
        };
    }
    Runs {
        spans: vec![(
            0,
            compress_run(blocked, staging, &mut BshufScratch::new(block_bytes)),
        )],
        #[cfg(feature = "parallel")]
        pool: None,
    }
}

/// Write the `runs` of `staging` back to back, then the raw `leftover`,
/// into `dst`.
fn bslz4_write_runs(staging: &[u8], runs: &Runs, leftover: &[u8], dst: &mut [u8]) {
    let (mut framed, tail) = dst.split_at_mut(dst.len() - leftover.len());
    tail.copy_from_slice(leftover);
    let slots: Vec<&mut [u8]> = runs
        .spans
        .iter()
        .map(|&(_, len)| {
            let (slot, rest) = std::mem::take(&mut framed).split_at_mut(len);
            framed = rest;
            slot
        })
        .collect();
    let copy = |&(start, len): &(usize, usize), slot: &mut [u8]| {
        slot.copy_from_slice(&staging[start..start + len]);
    };
    // The copy pools with the blocks, where that was measured.
    #[cfg(feature = "parallel")]
    if let Some(pool) = runs.pool {
        pool.install(|| {
            runs.spans
                .par_iter()
                .zip(slots)
                .for_each(|(run, slot)| copy(run, slot));
        });
        return;
    }
    for (run, slot) in runs.spans.iter().zip(slots) {
        copy(run, slot);
    }
}

/// Decode `frames`, the LZ4 payloads in block order, into `blocked`, the
/// [`bslz4_compress_blocks`] layout.
fn bslz4_decode_blocks(
    frames: &[&[u8]],
    blocked: &mut [u8],
    block_bytes: usize,
    elem_size: usize,
) -> Option<()> {
    // 800 ps per byte serially, as compress; the split measured faster at
    // u16 1024x1024 and 2048x2048 at every frame gap, node0 and both sockets
    // (0.17-0.53x serial). Smaller frames were not measured.
    #[cfg(feature = "parallel")]
    if par_util::pool_wins(blocked.len(), 800, 1500, frames.len()) {
        return par_util::thread_pool().install(|| {
            frames
                .par_iter()
                .zip(blocked.par_chunks_mut(block_bytes))
                .try_for_each_init(
                    || BshufScratch::new(block_bytes),
                    |scratch, (lz4, block)| {
                        bshuf_decompress_lz4_block(lz4, elem_size, scratch, block)
                    },
                )
        });
    }
    let mut scratch = BshufScratch::new(block_bytes);
    frames
        .iter()
        .zip(blocked.chunks_mut(block_bytes))
        .try_for_each(|(lz4, block)| {
            bshuf_decompress_lz4_block(lz4, elem_size, &mut scratch, block)
        })
}

/// Compress an NDArray with the Bitshuffle + LZ4 (`bslz4`) codec.
///
/// Produces the per-block stream exactly as the bitshuffle library's
/// `bshuf_compress_lz4` emits it (bitshuffle.c:153, blocked via
/// `bshuf_blocked_wrap_fun`, bitshuffle_core.c:1667): every full block plus one
/// trailing partial block (the remainder rounded down to a multiple of 8) is
/// bit-transposed, LZ4-block-compressed and framed `[u32 nbytes_BE][lz4]`; the
/// final `size % 8` elements are copied verbatim. There is NO global
/// `[total][block_bytes]` header — that HDF5-chunk framing is added by the file
/// writer (NDFileHDF5Dataset::writeFile), so this payload matches C
/// `pArray->pData`. The original element type is recorded in the codec so
/// decompression can rebuild the typed buffer and derive the element count.
pub fn compress_bslz4(src: &NDArray) -> Result<NDArray, CodecFailure> {
    let raw = src.data().as_u8_slice();
    let data_type = src.data().data_type();
    let elem_size = data_type.element_size();
    let total_elems = raw.len().checked_div(elem_size).unwrap_or(0);
    let block_bytes = bshuf_default_block_size(elem_size) * elem_size;

    // Every full block plus one trailing partial block, rounded down to a
    // multiple of 8; the final `size % 8` elements are copied raw (no
    // shuffle, no frame).
    let (blocked, leftover) = raw[..total_elems * elem_size]
        .split_at((total_elems - total_elems % BSHUF_BLOCKED_MULT) * elem_size);
    let codec = Codec {
        name: CodecName::BSLZ4,
        level: Codec::UNSET,
        shuffle: Codec::UNSET,
        compressor: Codec::UNSET,
        original_data_type: data_type,
    };

    // lz4_flex compresses only into room for a frame's bound, so the frames
    // go to staging first: off the pool, as C stages each frame in malloc'd
    // scratch (bitshuffle.c:42-45), and kept for this thread's next frame.
    let room = blocked.len() / block_bytes * bslz4_frame_bound(block_bytes)
        + match blocked.len() % block_bytes {
            0 => 0,
            n => bslz4_frame_bound(n),
        };
    let mut staging = BSLZ4_STAGING.take();
    if staging.len() < room {
        staging = vec![0; room];
    }
    let staged = &mut staging[..room];
    let runs = bslz4_compress_blocks(blocked, block_bytes, elem_size, staged);
    let compressed_size = runs.spans.iter().map(|&(_, len)| len).sum::<usize>() + leftover.len();
    // C allocates the input's size (NDPluginCodec.cpp:708) and writes past it
    // for a stream that does not shrink; that one is charged its own size.
    let arr = encoded_output(
        src,
        raw.len().max(compressed_size),
        codec,
        // C's own text, typo included (NDPluginCodec.cpp:711).
        "Failed to allocate BZLZ4 output array",
        |dst| {
            let dst = &mut dst[..compressed_size];
            bslz4_write_runs(staged, &runs, leftover, dst);
            Ok(compressed_size)
        },
    );
    BSLZ4_STAGING.set(staging);
    let arr = arr?;

    let compressed_size = arr.data().len();
    tracing::debug!(
        original_size = raw.len(),
        compressed_size,
        ratio = raw.len() as f64 / compressed_size.max(1) as f64,
        "BSLZ4 compress"
    );
    Ok(arr)
}

/// Decompress a Bitshuffle + LZ4 (`bslz4`) NDArray.
///
/// Inverse of [`compress_bslz4`], mirroring `bshuf_decompress_lz4`
/// (bitshuffle.c:160). The uncompressed element count comes from the preserved
/// array dims (matching C, which passes `nElements` from the NDArray, not from
/// the payload), so the codec buffer carries no global header. Returns `None`
/// if the codec is not BSLZ4 or the stream is malformed.
pub fn decompress_bslz4(src: &NDArray) -> Result<NDArray, CodecFailure> {
    decoded_output(
        src,
        CodecName::BSLZ4,
        original_data_type(src),
        // C's own text (NDPluginCodec.cpp): the BSLZ4 branch reports as Blosc.
        "Failed to Blosc decompress",
        "Failed to allocate BSLZ4 output array",
        |dst| decode_bslz4_into(src, dst).map(|()| dst.len()),
    )
}

/// Decode the block stream of `src` into `dst`, the bytes of its dims.
fn decode_bslz4_into(src: &NDArray, dst: &mut [u8]) -> Option<()> {
    let elem_size = original_data_type(src).element_size();
    let block_bytes = bshuf_default_block_size(elem_size) * elem_size;
    // Walk the frame prefixes first, so the blocks decode independently.
    let (frames, tail) = bshuf_frames(src.data().as_u8_slice(), dst.len(), elem_size)?;
    let (blocked, leftover) = dst.split_at_mut(dst.len() - tail.len());
    leftover.copy_from_slice(tail);
    bslz4_decode_blocks(&frames, blocked, block_bytes, elem_size)
}

/// The block frames of a BSLZ4 or bszstd stream whose image is `image`
/// bytes of `elem_size`-byte elements, and the final `size % 8` elements,
/// copied raw, that end it. `None` when the stream does not end there: one
/// with more blocks decodes past the image.
fn bshuf_frames(buf: &[u8], image: usize, elem_size: usize) -> Option<(Vec<&[u8]>, &[u8])> {
    let total_elems = image / elem_size;
    let block_bytes = bshuf_default_block_size(elem_size) * elem_size;
    let blocked = (total_elems - total_elems % BSHUF_BLOCKED_MULT) * elem_size;
    let n_blocks = blocked.div_ceil(block_bytes);
    let mut frames = Vec::with_capacity(n_blocks);
    let mut pos = 0usize;
    for _ in 0..n_blocks {
        let clen = u32::from_be_bytes(buf.get(pos..pos + 4)?.try_into().ok()?) as usize;
        frames.push(buf.get(pos + 4..)?.get(..clen)?);
        pos += 4 + clen;
    }
    let tail = &buf[pos..];
    (tail.len() == image - blocked).then_some((frames, tail))
}

/// C seeds `JPEG_QUALITY` with 85 (NDPluginCodec.cpp:1108).
const JPEG_DEFAULT_QUALITY: u8 = 85;

/// Compress an NDArray to JPEG.
///
/// Mirrors C `compressJPEG` (NDPluginCodec.cpp:109-266), which decides the JPEG
/// geometry from the dimension count (:146-169) and the *source pixel layout*
/// from the `ColorMode` attribute (:181-227):
/// - 2-D: grayscale, `[x, y]`.
/// - 3-D RGB1 `[3, x, y]`: already pixel-interleaved, encoded as-is.
/// - 3-D RGB2 `[x, 3, y]` and RGB3 `[x, y, 3]`: C walks the three colour planes
///   (`pRed`/`pGreen`/`pBlue`, plane step `sizeX*3` for RGB2 and `sizeX` for
///   RGB3) and re-interleaves each scanline into an RGB row before encoding.
///
/// The libjpeg calls are NDFileJPEG's (jpeg_set_defaults, jpeg_set_quality),
/// so the image goes through the JPEG file writer's encoder, which takes the
/// three RGB layouts as they lie.
///
/// Both 8-bit types are accepted, as in C (`case NDInt8: case NDUInt8:`,
/// :135-143). Returns `None` for anything C rejects: a non-8-bit type, a
/// dimension count other than 2 or 3, or a 3-D array whose `ColorMode` is not
/// one of the three RGB layouts.
pub fn compress_jpeg(src: &NDArray, quality: u8) -> Result<NDArray, JpegCompressError> {
    use ad_core_rs::color::NDColorMode;

    // C `:135-143` — the dataType switch comes first.
    match src.data().data_type() {
        NDDataType::UInt8 | NDDataType::Int8 => {}
        _ => return Err(JpegCompressError::NotEightBit),
    }

    let info = src.info();

    // C `:146-169` — the ndims switch: 2-D and 3-D have arms, anything else is
    // "Unsupported array structure".
    if !matches!(src.dims.len(), 2 | 3) {
        return Err(JpegCompressError::UnsupportedArrayStructure);
    }

    // C `:181-204` — the colorMode switch: Mono/RGB1/RGB2/RGB3 have arms, and
    // every other mode (Bayer, the three YUVs) falls to "Unknown color mode %d".
    // `info.color_mode` is the ColorMode attribute defaulting to Mono, exactly
    // C's `int colorMode = NDColorModeMono; if (pAttribute) getValue(...)` (:117-121).
    match info.color_mode {
        NDColorMode::Mono | NDColorMode::RGB1 | NDColorMode::RGB2 | NDColorMode::RGB3 => {}
        mode => return Err(JpegCompressError::UnknownColorMode(mode as i32)),
    }

    let layout = match (src.dims.len(), info.color_mode) {
        (2, NDColorMode::Mono | NDColorMode::RGB1) => NDColorMode::Mono,
        (3, mode @ (NDColorMode::RGB1 | NDColorMode::RGB2 | NDColorMode::RGB3))
            if info.color_size == 3 =>
        {
            mode
        }
        // Layouts C leaves `image_width`/`image_height` unset for, or reads out
        // of bounds on — see `JpegCompressError::EncodeFailed`.
        _ => return Err(JpegCompressError::EncodeFailed),
    };
    let jpeg_buf = crate::jpeg_encode::encode(
        src.data().as_u8_slice(),
        info.x_size,
        info.y_size,
        layout,
        quality,
    )
    .map_err(|_| JpegCompressError::EncodeFailed)?;

    let compressed_size = jpeg_buf.len();
    let original_size = src.data().as_u8_slice().len();

    let codec = Codec {
        name: CodecName::JPEG,
        level: Codec::UNSET,
        shuffle: Codec::UNSET,
        compressor: Codec::UNSET,
        // Record the source type so the codec carries the original element type
        // uniformly (C `NDArray::dataType`, NDPluginCodec.cpp:35-36).
        original_data_type: src.data().data_type(),
    };

    tracing::debug!(
        original_size,
        compressed_size,
        ratio = original_size as f64 / compressed_size.max(1) as f64,
        "JPEG compress (quality={})",
        quality,
    );

    // C hands libjpeg's buffer to the pool, which charges its size
    // (NDPluginCodec.cpp:246, NDArrayPool.cpp:207-210).
    compressed_output(src, jpeg_buf.len(), &jpeg_buf, codec, "")
        .map_err(|_| JpegCompressError::AllocFailed)
}

/// Why `compress_jpeg` refused an array, carrying the exact `errorMessage` C
/// writes at that rejection point.
///
/// C's `compressJPEG` sets a *different* string at each failure and the plugin
/// copies it verbatim into the `CodecError` PV, so the message is part of the
/// observable contract — which means the encoder, not its caller, has to name the
/// failure. A bare `Option` forced the caller to invent one generic text for all
/// of them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JpegCompressError {
    /// C `:135-143` — only `NDInt8`/`NDUInt8` reach the encoder.
    NotEightBit,
    /// C `:165-169` — `ndims` is neither 2 nor 3.
    UnsupportedArrayStructure,
    /// C `:200-204` (and the identical guard inside the scanline loop, `:228-232`)
    /// — the colorMode switch has no arm for this mode: Bayer and the YUVs.
    UnknownColorMode(i32),
    /// C `:234-238` — libjpeg would not take the data.
    ///
    /// The port also lands here for the arrays C hands to libjpeg's *fatal* error
    /// handler: `jpeg_std_error` (`:115`) exits the process on error, so C has no
    /// recovery path for dimensions past libjpeg's limit, nor for the 3-D layouts
    /// its `else if` chain (`:155-164`) leaves `image_width`/`image_height` unset
    /// for — a 3-D array whose ColorMode is Mono, or whose colour axis is not 3.
    /// The port reports the failure instead of aborting the IOC, under C's own
    /// text for "the encoder would not take this array".
    EncodeFailed,
    /// C `:250-254` — the pool could not supply the output array.
    AllocFailed,
}

impl JpegCompressError {
    /// The `errorMessage` C writes (NDPluginCodec.cpp:140, :166, :201, :235).
    pub fn message(&self) -> Cow<'static, str> {
        match self {
            Self::NotEightBit => "JPEG only supports 8-bit data".into(),
            Self::UnsupportedArrayStructure => "Unsupported array structure".into(),
            // C `sprintf(errorMessage, "Unknown color mode %d", colorMode)` —
            // NDColorMode's discriminants are C's NDColorMode_t values.
            Self::UnknownColorMode(mode) => format!("Unknown color mode {}", mode).into(),
            Self::EncodeFailed => "Error writing JPEG data".into(),
            Self::AllocFailed => "Failed to allocate JPEG array".into(),
        }
    }
}

/// Decompress a JPEG-compressed NDArray.
///
/// zune-jpeg decodes into C's `allocArray(input, NDUInt8)` (NDPluginCodec.cpp
/// :291), so each dimension keeps the input's offset, binning and reverse; its
/// size and the color layout (mono or RGB1) are the image's. C leaves an
/// RGB2/RGB3 input's dims in their own order under RGB1 data; here they move
/// with the data.
///
/// A decoded JPEG is always 8-bit mono or 8-bit RGB1 (C comment at
/// NDPluginCodec.cpp:268-272), whatever the layout of the array that was
/// compressed, so C overwrites the `ColorMode` attribute on the output
/// (:318-322). Without that write an RGB2/RGB3 source's stale `ColorMode` would
/// survive onto RGB1 data and every downstream `getInfo` would read the planes
/// in the wrong order.
///
/// Returns `None` if the codec is not JPEG or decoding fails.
pub fn decompress_jpeg(src: &NDArray) -> Result<NDArray, CodecFailure> {
    use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
    use ad_core_rs::color::{NDColorMode, moved_dims};

    let mut layout = None;
    let mut arr = decoded_output(
        src,
        CodecName::JPEG,
        NDDataType::UInt8,
        "Error decoding JPEG",
        "Failed to allocate JPEG output array",
        |dst| {
            let (sizes, color_mode, len) = decode_jpeg_into(src.data().as_u8_slice(), dst)?;
            layout = Some((sizes, color_mode));
            Some(len)
        },
    )?;
    let (sizes, color_mode) = layout.ok_or("Error decoding JPEG")?;
    let from = match (src.dims.len(), src.info().color_mode) {
        (3, mode @ (NDColorMode::RGB1 | NDColorMode::RGB2 | NDColorMode::RGB3)) => mode,
        // Nothing says which dimension is which: each stays in its place, as
        // in C's copy of them.
        (3, _) => color_mode,
        _ => NDColorMode::Mono,
    };
    arr.dims = moved_dims(&src.dims, from, color_mode);
    for (dim, size) in arr.dims.iter_mut().zip(sizes) {
        dim.size = size;
    }
    arr.attributes.add(NDAttribute::new_static(
        "ColorMode",
        "Color Mode",
        NDAttrSource::Driver,
        NDAttrValue::Int32(color_mode as i32),
    ));
    Ok(arr)
}

/// Decode the JPEG stream `jpeg` into `dst`, returning the image's sizes,
/// layout and length; `None` when it is malformed, longer than `dst`, or
/// neither 1- nor 3-component.
fn decode_jpeg_into(
    jpeg: &[u8],
    dst: &mut [u8],
) -> Option<(Vec<usize>, ad_core_rs::color::NDColorMode, usize)> {
    use ad_core_rs::color::NDColorMode;
    use zune_jpeg::zune_core::bytestream::ZCursor;
    use zune_jpeg::zune_core::colorspace::ColorSpace;
    use zune_jpeg::zune_core::options::DecoderOptions;

    // zune's default caps an image at 16384 a side; JPEG allows 65535.
    let options = DecoderOptions::default()
        .set_max_width(usize::MAX)
        .set_max_height(usize::MAX);
    let mut decoder = zune_jpeg::JpegDecoder::new_with_options(ZCursor::new(jpeg), options);
    decoder.decode_headers().ok()?;
    let info = decoder.info()?;
    let (width, height) = (info.width as usize, info.height as usize);
    let (colorspace, sizes, color_mode) = match info.components {
        1 => (ColorSpace::Luma, vec![width, height], NDColorMode::Mono),
        3 => (ColorSpace::RGB, vec![3, width, height], NDColorMode::RGB1),
        _ => return None,
    };
    decoder.set_options(decoder.options().jpeg_set_out_colorspace(colorspace));
    let len = decoder.output_buffer_size()?;
    decoder.decode_into(dst).ok()?;
    Some((sizes, color_mode, len))
}

/// Blosc compression settings.
#[derive(Debug, Clone, Copy)]
pub struct BloscConfig {
    /// Sub-compressor: 0=BloscLZ, 1=LZ4, 2=LZ4HC, 3=Snappy, 4=Zlib, 5=Zstd
    pub compressor: u32,
    /// Compression level (0-9).
    pub clevel: u32,
    /// Shuffle mode: 0=None, 1=ByteShuffle, 2=BitShuffle.
    pub shuffle: u32,
    /// `numinternalthreads`: 1 compresses on the calling thread.
    pub num_threads: usize,
}

impl Default for BloscConfig {
    fn default() -> Self {
        Self {
            compressor: 0,
            // C NDPluginCodec sets the default NDCodecBloscCLevel to 5
            // (NDPluginCodec.cpp:1111); a lower default would yield different
            // compressed bytes and NDCompressedSize than C for an unconfigured
            // plugin.
            clevel: 5,
            shuffle: 0,
            num_threads: 1,
        }
    }
}

/// The block size to force on a blosc frame of `nbytes`: for zstd the one
/// c-blosc 1.12's `compute_blocksize` chooses (ADSupport blosc.c:909-973),
/// which areaDetector's C plugins link; 0, c-blosc's own choice, for every
/// other compressor. 1.21.6 gives zstd blocks 4x larger at clevel 5, whose
/// match tables overflow L2 for 20% more CPU and no better ratio.
pub fn blosc_forced_blocksize(
    compressor: BloscCompressor,
    clevel: u32,
    typesize: usize,
    nbytes: usize,
) -> usize {
    const L1: usize = 32 * 1024;
    if compressor != BloscCompressor::Zstd {
        return 0;
    }
    if nbytes < typesize {
        return 1;
    }
    let mut blocksize = nbytes;
    if nbytes >= L1 {
        // Doubled for a high-compression-ratio codec, as zstd is.
        let base = 2 * L1;
        blocksize = match clevel {
            0 => base / 4,
            1..=3 => base / 2,
            4 | 5 => base,
            6 => base * 2,
            7 => base * 4,
            8 => base * 8,
            _ => base * 16,
        };
    }
    blocksize = blocksize.min(nbytes);
    if blocksize > typesize {
        blocksize = blocksize / typesize * typesize;
    }
    blocksize
}

/// Compress an NDArray with c-blosc's `blosc_compress_ctx`.
pub fn compress_blosc(src: &NDArray, config: &BloscConfig) -> Result<NDArray, CodecFailure> {
    let raw = src.data().as_u8_slice();
    let element_size = src.data().data_type().element_size();
    let internal = || CodecFailure::from("Internal Blosc error");
    let shuffle = match config.shuffle {
        0 => BloscShuffle::None,
        1 => BloscShuffle::Byte,
        2 => BloscShuffle::Bit,
        _ => return Err(internal()),
    };
    let compressor = match config.compressor {
        0 => BloscCompressor::BloscLz,
        1 => BloscCompressor::Lz4,
        2 => BloscCompressor::Lz4Hc,
        3 => BloscCompressor::Snappy,
        4 => BloscCompressor::Zlib,
        5 => BloscCompressor::Zstd,
        _ => return Err(internal()),
    };
    // C allocates `totalBytes + BLOSC_MAX_OVERHEAD` (NDPluginCodec.cpp:466,
    // blosc.h:39) and hands that room to blosc_compress_ctx (:476-478),
    // which its memcpy fallback always fits.
    let destsize = raw.len() + 16;
    // C reports a failed blosc_compress_ctx as an error (NDPluginCodec.cpp:
    // 480-484), it does not hand the frame on uncompressed.
    let compressed = BloscCompressCtx {
        clevel: config.clevel,
        shuffle,
        typesize: element_size,
        compressor,
        blocksize: blosc_forced_blocksize(compressor, config.clevel, element_size, raw.len()),
        numinternalthreads: config.num_threads,
    }
    .compress(raw, destsize)
    .map_err(|_| internal())?;

    let original_data_type = src.data().data_type();
    let codec = Codec {
        name: CodecName::Blosc,
        // C records the real Blosc params in the codec (NDPluginCodec.cpp:
        // 400-402: codec.level = clevel; shuffle; compressor), not zeros.
        level: config.clevel as i32,
        shuffle: config.shuffle as i32,
        compressor: config.compressor as i32,
        original_data_type,
    };
    compressed_output(
        src,
        destsize,
        &compressed,
        codec,
        "Failed to allocate Blosc output array",
    )
}

/// Decompress a Blosc-compressed NDArray with c-blosc's
/// `blosc_decompress_ctx` (NDPluginCodec.cpp:514-515), which refuses a frame
/// whose nbytes the image cannot hold.
pub fn decompress_blosc(src: &NDArray, num_threads: usize) -> Result<NDArray, CodecFailure> {
    decoded_output(
        src,
        CodecName::Blosc,
        original_data_type(src),
        "Failed to Blosc decompress",
        "Failed to allocate Blosc output array",
        |dst| blosc_decompress_ctx(src.data().as_u8_slice(), dst, num_threads).ok(),
    )
}

/// `ZSTD_CLEVEL` at start: zstd's `ZSTD_CLEVEL_DEFAULT`.
const ZSTD_DEFAULT_LEVEL: i32 = 3;

/// The bitshuffle filter's chunk header, big-endian `[u64 image bytes][u32
/// block bytes]`, which a BSLZ4 or bszstd frame leaves to the file writer.
const BSHUF_HEADER_LEN: usize = 12;

/// The HDF5 pipeline whose stored chunk the `name` codec's frame is, as a
/// dataset of `elem_size`-byte elements records it: the zstd filter
/// (32015), or bitshuffle (32008) compressing with Zstandard. `None` for a
/// level the filter refuses, or another codec.
fn zstd_pipeline(name: &CodecName, elem_size: usize, level: i32) -> Option<FilterPipeline> {
    let level = u32::try_from(level).ok()?;
    match name {
        CodecName::Zstd => Some(FilterPipeline::zstd(level)),
        CodecName::BSZstd => {
            let mut pipeline = FilterPipeline::bshuf_zstd(level)?;
            // bshuf_h5_set_local puts the filter version and the element
            // size ahead of the block size, compression and level.
            pipeline.filters[0]
                .cd_values
                .splice(0..0, [0, 4, elem_size as u32]);
            Some(pipeline)
        }
        _ => None,
    }
}

/// Compress an NDArray to the chunk the HDF5 zstd filter (32015) stores for
/// it at `level`, so a direct chunk write can store it as it is. Not in C.
pub fn compress_zstd(src: &NDArray, level: i32) -> Result<NDArray, CodecFailure> {
    compress_as_stored(
        src,
        CodecName::Zstd,
        level,
        "Failed to allocate zstd output array",
    )
}

/// Compress an NDArray to the chunk the HDF5 bitshuffle filter (32008)
/// stores for it, compressing with Zstandard at `level`, less the chunk
/// header: framed as [`compress_bslz4`] is, the file writer adds the header.
/// Not in C.
pub fn compress_bszstd(src: &NDArray, level: i32) -> Result<NDArray, CodecFailure> {
    compress_as_stored(
        src,
        CodecName::BSZstd,
        level,
        "Failed to allocate bszstd output array",
    )
}

fn compress_as_stored(
    src: &NDArray,
    name: CodecName,
    level: i32,
    alloc_failure: &'static str,
) -> Result<NDArray, CodecFailure> {
    let raw = src.data().as_u8_slice();
    let original_data_type = src.data().data_type();
    let failure = || CodecFailure::from(format!("Failed to {} compress", name.as_str()));
    let pipeline =
        zstd_pipeline(&name, original_data_type.element_size(), level).ok_or_else(failure)?;
    // An optional filter that fails stores the chunk raw under a filter
    // mask, which a codec frame has no field for.
    let stored = match apply_filters_masked(&pipeline, raw) {
        Ok((stored, 0)) => stored,
        _ => return Err(failure()),
    };
    let payload = match name {
        CodecName::BSZstd => &stored[BSHUF_HEADER_LEN..],
        _ => &stored[..],
    };
    let codec = Codec {
        name,
        level,
        shuffle: Codec::UNSET,
        compressor: Codec::UNSET,
        original_data_type,
    };
    compressed_output(src, payload.len(), payload, codec, alloc_failure)
}

/// Decompress a [`compress_zstd`] frame.
pub fn decompress_zstd(src: &NDArray) -> Result<NDArray, CodecFailure> {
    decompress_as_stored(
        src,
        CodecName::Zstd,
        "Failed to zstd decompress",
        "Failed to allocate zstd output array",
    )
}

/// Decompress a [`compress_bszstd`] frame.
pub fn decompress_bszstd(src: &NDArray) -> Result<NDArray, CodecFailure> {
    decompress_as_stored(
        src,
        CodecName::BSZstd,
        "Failed to bszstd decompress",
        "Failed to allocate bszstd output array",
    )
}

fn decompress_as_stored(
    src: &NDArray,
    name: CodecName,
    decode_failure: &'static str,
    alloc_failure: &'static str,
) -> Result<NDArray, CodecFailure> {
    let data_type = original_data_type(src);
    let elem_size = data_type.element_size();
    // No decoder reads the level.
    let pipeline = zstd_pipeline(&name, elem_size, ZSTD_DEFAULT_LEVEL);
    let headed = name == CodecName::BSZstd;
    decoded_output(src, name, data_type, decode_failure, alloc_failure, |dst| {
        let payload = src.data().as_u8_slice();
        let chunk: std::borrow::Cow<[u8]> = if headed {
            // The filter ignores what follows the blocks its header plans.
            bshuf_frames(payload, dst.len(), elem_size)?;
            let block_bytes = bshuf_default_block_size(elem_size) * elem_size;
            let mut chunk = Vec::with_capacity(BSHUF_HEADER_LEN + payload.len());
            chunk.extend_from_slice(&(dst.len() as u64).to_be_bytes());
            chunk.extend_from_slice(&(block_bytes as u32).to_be_bytes());
            chunk.extend_from_slice(payload);
            chunk.into()
        } else {
            payload.into()
        };
        reverse_filters_masked_into(pipeline.as_ref()?, &chunk, 0, dst).ok()
    })
}

/// Codec operation mode, with the settings a processor starts from.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CodecMode {
    /// Compress using the specified codec. `quality` is used for JPEG (1-100).
    Compress { codec: CodecName, quality: u8 },
    /// Decompress: auto-detect codec from the array's codec field.
    Decompress,
}

/// C `NDCodecMode_t`: the direction alone. The codec Compress uses is the
/// COMPRESSOR setting, [`CodecState::compressor`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Direction {
    Compress,
    Decompress,
}

/// Pure codec processing logic.
///
/// Reports compression ratio after each operation via `compression_ratio()`.
#[derive(Default)]
struct CodecParamIndices {
    mode: Option<usize>,
    compressor: Option<usize>,
    comp_factor: Option<usize>,
    jpeg_quality: Option<usize>,
    zlib_clevel: Option<usize>,
    blosc_compressor: Option<usize>,
    blosc_clevel: Option<usize>,
    blosc_shuffle: Option<usize>,
    blosc_numthreads: Option<usize>,
    zstd_clevel: Option<usize>,
    lz4hdf5_block_size: Option<usize>,
    codec_status: Option<usize>,
    codec_error: Option<usize>,
}

/// The operator-selected codec settings plus the ratio the last frame
/// produced.
struct CodecState {
    direction: Direction,
    /// COMPRESSOR, written in either mode by the operator and by every
    /// decompressed frame (NDPluginCodec.cpp:931-966); C reads it on every
    /// frame (:844-845).
    compressor: CodecName,
    compression_ratio: f64,
    jpeg_quality: u8,
    zlib_clevel: i32,
    blosc_config: BloscConfig,
    zstd_clevel: i32,
    lz4hdf5_block_size: usize,
}

pub struct CodecProcessor {
    state: Mutex<CodecState>,
    params: CodecParamIndices,
}

impl CodecProcessor {
    pub fn new(mode: CodecMode) -> Self {
        let (direction, compressor, quality) = match mode {
            CodecMode::Compress { codec, quality } => (Direction::Compress, codec, quality),
            CodecMode::Decompress => (Direction::Decompress, CodecName::None, JPEG_DEFAULT_QUALITY),
        };
        Self {
            state: Mutex::new(CodecState {
                direction,
                compressor,
                compression_ratio: 1.0,
                jpeg_quality: quality,
                zlib_clevel: ZLIB_DEFAULT_LEVEL,
                blosc_config: BloscConfig::default(),
                zstd_clevel: ZSTD_DEFAULT_LEVEL,
                lz4hdf5_block_size: 0,
            }),
            params: CodecParamIndices::default(),
        }
    }

    /// Last computed compression ratio (original_size / compressed_size).
    /// Returns 1.0 if no compression has been performed yet or on decompression.
    pub fn compression_ratio(&self) -> f64 {
        self.state.lock().compression_ratio
    }
}

/// What the codec plugin decided for one input array, mirroring the exits of C
/// `NDPluginCodec::processCallbacks` (NDPluginCodec.cpp:649-782).
///
/// C distinguishes "the input *is* the result" (`result = pArray`, no error,
/// codecStatus untouched) from "the codec produced nothing" (`result = NULL` +
/// errorMessage, and the `finish:` block then substitutes `pArray` so the frame
/// still flows downstream). Both end up publishing the input array, so an
/// `Option<NDArray>` cannot tell them apart — collapsing them is what made an
/// uncompressed input to a Decompress plugin report a codec failure.
///
/// The reported severity and error string are derived from the variant
/// ([`CodecOutcome::status`] / [`CodecOutcome::error_message`]), so they are a
/// property of what happened rather than integers picked at the publish site: a
/// benign skip cannot be reported with a failure's severity, and no site can
/// invent a level C does not have.
enum CodecOutcome {
    /// C `result = pArray`, codecStatus SUCCESS: the input is the output,
    /// unchanged and not an error.
    PassThrough,
    /// C `result = pArray` + errorMessage + `NDCODEC_WARNING` (:671-676, and the
    /// same guard inside each compressor, e.g. :466-469): the operation was
    /// skipped, not failed — the frame flows on unchanged.
    Skipped(&'static str),
    /// C `result = <new array>`, codecStatus SUCCESS: the codec produced a new
    /// array.
    Converted(NDArray),
    /// C `result = NULL` + errorMessage + `NDCODEC_ERROR`: the codec failed; the
    /// input is republished but the error is reported.
    ///
    /// Owned, because C composes some of these with `sprintf` (e.g. "Unknown
    /// color mode %d", NDPluginCodec.cpp:201) — the text belongs to the codec
    /// that failed, not to the caller.
    Failed(Cow<'static, str>),
}

impl From<Result<NDArray, CodecFailure>> for CodecOutcome {
    fn from(result: Result<NDArray, CodecFailure>) -> Self {
        match result {
            Ok(out) => Self::Converted(out),
            Err(message) => Self::Failed(message),
        }
    }
}

impl CodecOutcome {
    /// Severity reported in `CodecStatus` (C `NDCodecStatus_t`).
    fn status(&self) -> CodecStatus {
        match self {
            Self::PassThrough | Self::Converted(_) => CodecStatus::Success,
            Self::Skipped(_) => CodecStatus::Warning,
            Self::Failed(_) => CodecStatus::Error,
        }
    }

    /// Text reported in `CodecError` (C `errorMessage`, empty unless the codec
    /// had something to say).
    fn error_message(&self) -> &str {
        match self {
            Self::PassThrough | Self::Converted(_) => "",
            Self::Skipped(message) => message,
            Self::Failed(message) => message,
        }
    }
}

impl NDPluginProcess for CodecProcessor {
    const ASYN_FLAGS: asyn_rs::port::PortFlags = ad_core_rs::plugin::runtime::ASYN_NONE;
    // NDPluginCodec.cpp:1081-1082, the same mask for both.
    const INTERFACE_MASK: InterfaceMask = InterfaceMask::GENERIC_POINTER;
    const INTERRUPT_MASK: InterfaceMask = Self::INTERFACE_MASK;
    fn process_array(&self, array: &Arc<NDArray>, _pool: &NDArrayPool) -> ProcessResult {
        // C reads the codec selection under the port lock and releases it
        // around every codec call (`NDPluginCodec.cpp:689-756`), so the
        // compression itself never holds it. `direction`, `compressor`,
        // `jpeg_quality` and `blosc_config` are the selection;
        // `compression_ratio` is this frame's result and goes back under the
        // lock at the end.
        let (
            direction,
            algo,
            jpeg_quality,
            zlib_clevel,
            blosc_config,
            zstd_clevel,
            lz4hdf5_block_size,
        ) = {
            let state = self.state.lock();
            (
                state.direction,
                state.compressor.clone(),
                state.jpeg_quality,
                state.zlib_clevel,
                state.blosc_config,
                state.zstd_clevel,
                state.lz4hdf5_block_size,
            )
        };
        let original_bytes = array.data().as_u8_slice().len();

        // C sets NDCodecCompressor from the codec it found on the input on every
        // decompress branch, including the empty-codec one (NDPluginCodec.cpp:
        // 732-757). Compress mode never writes it — there it is the operator's
        // selection.
        let mut compressor: Option<i32> = None;
        let mut decoded_block_size: Option<usize> = None;

        let outcome = match (direction, &algo) {
            // C: `algo` NONE short-circuits both the already-compressed check
            // (:671, gated on `algo`) and the codec switch (:680-683
            // `case NDCODEC_NONE: default: result = pArray`) — a pass-through,
            // never a failure.
            (Direction::Compress, CodecName::None) => CodecOutcome::PassThrough,
            (Direction::Compress, _) if array.codec.is_some() => {
                // Already compressed — C passes the input through, but reports it
                // as a benign WARNING with an error string (:671-676).
                CodecOutcome::Skipped("Array already compressed")
            }
            // The codec names its own failure (C writes a different
            // errorMessage at each rejection, NDPluginCodec.cpp:140, :166,
            // :201, :235); the caller must not invent one.
            (Direction::Compress, codec) => match codec {
                CodecName::LZ4 => CodecOutcome::from(compress_lz4(array)),
                CodecName::JPEG => match compress_jpeg(array, jpeg_quality) {
                    Ok(out) => CodecOutcome::Converted(out),
                    Err(e) => CodecOutcome::Failed(e.message()),
                },
                CodecName::Zlib => CodecOutcome::from(compress_zlib(array, zlib_clevel)),
                CodecName::Blosc => CodecOutcome::from(compress_blosc(array, &blosc_config)),
                CodecName::LZ4HDF5 => {
                    CodecOutcome::from(compress_lz4hdf5(array, lz4hdf5_block_size))
                }
                CodecName::BSLZ4 => CodecOutcome::from(compress_bslz4(array)),
                CodecName::Zstd => CodecOutcome::from(compress_zstd(array, zstd_clevel)),
                CodecName::BSZstd => CodecOutcome::from(compress_bszstd(array, zstd_clevel)),
                // `None` is matched by the first arm above, and
                // `from_ordinal` never selects an `Other` name.
                CodecName::None | CodecName::Other(_) => CodecOutcome::PassThrough,
            },
            (Direction::Decompress, _) => {
                // C keys the decompress dispatch on the input's codec *name*, so
                // an empty name is simply "not compressed" (`codec.empty()`,
                // Codec.h:37-39) — the Rust `Option` and a `CodecName::None`
                // inside it mean the same thing and must decide the same way.
                let name = array
                    .codec
                    .as_ref()
                    .map(|c| c.name.clone())
                    .unwrap_or(CodecName::None);
                compressor = name.ordinal();
                match name {
                    // C `NDPluginCodec.cpp:732-735` — uncompressed input: result = pArray,
                    // COMPRESSOR = NDCODEC_NONE, codecStatus stays SUCCESS.
                    CodecName::None => CodecOutcome::PassThrough,
                    CodecName::LZ4 => CodecOutcome::from(decompress_lz4(array)),
                    CodecName::JPEG => CodecOutcome::from(decompress_jpeg(array)),
                    CodecName::Zlib => CodecOutcome::from(decompress_zlib(array)),
                    CodecName::Blosc => {
                        CodecOutcome::from(decompress_blosc(array, blosc_config.num_threads))
                    }
                    CodecName::LZ4HDF5 => {
                        decoded_block_size = lz4hdf5_header_block_size(array);
                        CodecOutcome::from(decompress_lz4hdf5(array))
                    }
                    // C's decompressBSLZ4 reports "Failed to Blosc decompress"
                    // (NDPluginCodec.cpp:601) — a copy-paste from decompressBlosc
                    // (:431), but it is the text the CodecError PV shows for a
                    // corrupt BSLZ4 frame, so it is the contract.
                    CodecName::BSLZ4 => CodecOutcome::from(decompress_bslz4(array)),
                    CodecName::Zstd => CodecOutcome::from(decompress_zstd(array)),
                    CodecName::BSZstd => CodecOutcome::from(decompress_bszstd(array)),
                    // C :966-970: no compressor value, the frame republished.
                    CodecName::Other(name) => {
                        CodecOutcome::Failed(format!("Unexpected codec: '{name}'").into())
                    }
                }
            }
        };

        let status = outcome.status();
        let error = outcome.error_message().to_string();

        // C recomputes NDCodecCompFactor only when `result != pArray`
        // (:726-730, :763-767); on any exit that republishes the input it stays
        // at 1.0.
        let mut compression_ratio = 1.0;
        let output = match outcome {
            CodecOutcome::Converted(out) => {
                let output_bytes = out.data().as_u8_slice().len();
                compression_ratio = match direction {
                    Direction::Compress => original_bytes as f64 / output_bytes.max(1) as f64,
                    Direction::Decompress => output_bytes as f64 / original_bytes.max(1) as f64,
                };
                Some(out)
            }
            CodecOutcome::PassThrough | CodecOutcome::Skipped(_) | CodecOutcome::Failed(_) => None,
        };
        {
            let mut state = self.state.lock();
            state.compression_ratio = compression_ratio;
            if let Some(value) = compressor {
                state.compressor = CodecName::from_ordinal(value);
            }
        }

        let mut updates = Vec::new();
        if let Some(idx) = self.params.comp_factor {
            updates.push(ParamUpdate::float64(idx, compression_ratio));
        }
        if let (Some(idx), Some(value)) = (self.params.compressor, compressor) {
            updates.push(ParamUpdate::int32(idx, value));
        }
        if let (Some(idx), Some(block)) = (self.params.lz4hdf5_block_size, decoded_block_size) {
            self.state.lock().lz4hdf5_block_size = block;
            updates.push(ParamUpdate::int32(idx, block as i32));
        }
        if let Some(idx) = self.params.codec_status {
            updates.push(ParamUpdate::int32(idx, status.as_i32()));
        }
        if let Some(idx) = self.params.codec_error {
            updates.push(ParamUpdate::Octet {
                reason: idx,
                addr: 0,
                value: error.into(),
            });
        }

        match output {
            Some(out) => {
                let mut r = ProcessResult::arrays(vec![Arc::new(out)]);
                r.param_updates = updates;
                r
            }
            None => ProcessResult::forward(array, updates),
        }
    }

    fn plugin_type(&self) -> &str {
        "NDPluginCodec"
    }

    /// NDPluginCodec.cpp:1117
    fn array_callbacks_seed(&self) -> Option<bool> {
        Some(true)
    }

    /// C `NDPluginCodec` passes `compressionAware=true` to the base constructor
    /// (`NDPluginCodec.cpp:1079-1084`), unconditionally regardless of mode, so
    /// compressed arrays reach it for decompression. Without this override the
    /// runtime drop gate (`if compressed && !compression_aware`) would discard
    /// every compressed input before `process_array`, making `Decompress` dead.
    /// Returned unconditionally because the same instance can switch
    /// Compress↔Decompress at runtime, while this flag is read once at
    /// construction.
    fn compression_aware(&self) -> bool {
        true
    }

    fn register_params(
        &mut self,
        base: &mut asyn_rs::port::PortDriverBase,
    ) -> asyn_rs::error::AsynResult<()> {
        use asyn_rs::param::ParamType;
        let mode = base.create_param("MODE", ParamType::Int32)?;
        let compressor = base.create_param("COMPRESSOR", ParamType::Int32)?;
        let comp_factor = base.create_param("COMP_FACTOR", ParamType::Float64)?;
        let jpeg_quality = base.create_param("JPEG_QUALITY", ParamType::Int32)?;
        let zlib_clevel = base.create_param("ZLIB_CLEVEL", ParamType::Int32)?;
        let blosc_compressor = base.create_param("BLOSC_COMPRESSOR", ParamType::Int32)?;
        let blosc_clevel = base.create_param("BLOSC_CLEVEL", ParamType::Int32)?;
        let blosc_shuffle = base.create_param("BLOSC_SHUFFLE", ParamType::Int32)?;
        let blosc_numthreads = base.create_param("BLOSC_NUMTHREADS", ParamType::Int32)?;
        let zstd_clevel = base.create_param("ZSTD_CLEVEL", ParamType::Int32)?;
        let lz4hdf5_block_size = base.create_param("LZ4HDF5_BLOCKSIZE", ParamType::Int32)?;
        let codec_status = base.create_param("CODEC_STATUS", ParamType::Int32)?;
        let codec_error = base.create_param("CODEC_ERROR", ParamType::Octet)?;

        // NDPluginCodec.cpp:1104-1113: Compressor None, CompFactor 1, status
        // Success, JPEG 85, Blosc BloscLZ level 5 on 1 thread.
        {
            let mut state = self.state.lock();
            state.compressor = CodecName::None;
            state.jpeg_quality = JPEG_DEFAULT_QUALITY;
        }
        base.set_int32_param(compressor, 0, 0)?;
        base.set_float64_param(comp_factor, 0, 1.0)?;
        base.set_int32_param(codec_status, 0, 0)?;
        base.set_string_param(codec_error, 0, "")?;
        base.set_int32_param(jpeg_quality, 0, JPEG_DEFAULT_QUALITY as i32)?;
        base.set_int32_param(zlib_clevel, 0, ZLIB_DEFAULT_LEVEL)?;
        base.set_int32_param(blosc_compressor, 0, 0)?;
        base.set_int32_param(blosc_clevel, 0, 5)?;
        base.set_int32_param(blosc_numthreads, 0, 1)?;
        base.set_int32_param(zstd_clevel, 0, ZSTD_DEFAULT_LEVEL)?;
        base.set_int32_param(lz4hdf5_block_size, 0, 0)?;

        self.params.mode = Some(mode);
        self.params.compressor = Some(compressor);
        self.params.comp_factor = Some(comp_factor);
        self.params.jpeg_quality = Some(jpeg_quality);
        self.params.zlib_clevel = Some(zlib_clevel);
        self.params.blosc_compressor = Some(blosc_compressor);
        self.params.blosc_clevel = Some(blosc_clevel);
        self.params.blosc_shuffle = Some(blosc_shuffle);
        self.params.blosc_numthreads = Some(blosc_numthreads);
        self.params.zstd_clevel = Some(zstd_clevel);
        self.params.lz4hdf5_block_size = Some(lz4hdf5_block_size);
        self.params.codec_status = Some(codec_status);
        self.params.codec_error = Some(codec_error);
        Ok(())
    }

    /// C `NDPluginCodec::writeInt32` (NDPluginCodec.cpp:999-1031) clamps
    /// these and stores the clamp with success, so the readback shows it.
    /// For a base class param C stores the written value over the base
    /// clamp and drops its refusal (:1031); not copied. A kept refusal prints
    /// C's `if (status)` line (:1037-1041).
    fn validate_int32(
        &self,
        reason: usize,
        _addr: i32,
        value: i32,
        verdict: WriteVerdict<i32>,
        params: &mut WritePort<'_>,
    ) -> WriteOutcome<i32> {
        let p = &self.params;
        let r = Some(reason);
        let kept = if r == p.jpeg_quality {
            value.clamp(1, 100)
        } else if r == p.zlib_clevel {
            value.clamp(0, 9)
        } else if r == p.blosc_compressor {
            // NDCODEC_BLOSC_BLOSCLZ..=NDCODEC_BLOSC_ZSTD (NDCodec.h:21-28)
            value.clamp(0, 5)
        } else if r == p.blosc_clevel || r == p.blosc_shuffle {
            value.max(0)
        } else if r == p.blosc_numthreads {
            value.max(1)
        } else if r == p.zstd_clevel {
            value.clamp(0, 22)
        } else if let WriteVerdict::Refuse { .. } = verdict {
            let name = params.params.param_name(reason).unwrap_or("");
            return WriteOutcome::from(verdict).print(
                asyn_rs::trace::TraceMask::ERROR,
                format!("NDPluginCodec:writeInt32: function={reason} {name}, value={value}\n"),
            );
        } else {
            return verdict.into();
        };
        WriteVerdict::Accept(kept).into()
    }

    fn on_param_change(
        &self,
        reason: usize,
        params: &ad_core_rs::plugin::runtime::PluginParamSnapshot,
    ) -> ad_core_rs::plugin::runtime::ParamChangeResult {
        let mut state = self.state.lock();
        if Some(reason) == self.params.mode {
            // C `mode == NDCODEC_COMPRESS` (NDPluginCodec.cpp:854).
            state.direction = if params.value.as_i32() == 0 {
                Direction::Compress
            } else {
                Direction::Decompress
            };
        } else if Some(reason) == self.params.compressor {
            // C `NDCodecCompressor_t` (Codec.h:12-18) — the ordinal mapping lives
            // in `CodecName::from_ordinal`, shared with the COMPRESSOR value the
            // decompress path reports back.
            state.compressor = CodecName::from_ordinal(params.value.as_i32());
        } else if Some(reason) == self.params.jpeg_quality {
            state.jpeg_quality = params.value.as_i32().clamp(1, 100) as u8;
        } else if Some(reason) == self.params.zlib_clevel {
            state.zlib_clevel = params.value.as_i32();
        } else if Some(reason) == self.params.lz4hdf5_block_size {
            state.lz4hdf5_block_size = params.value.as_i32().max(0) as usize;
        } else if Some(reason) == self.params.blosc_compressor {
            state.blosc_config.compressor = params.value.as_i32().max(0) as u32;
        } else if Some(reason) == self.params.blosc_clevel {
            state.blosc_config.clevel = params.value.as_i32().clamp(0, 9) as u32;
        } else if Some(reason) == self.params.blosc_shuffle {
            state.blosc_config.shuffle = params.value.as_i32().max(0) as u32;
        } else if Some(reason) == self.params.blosc_numthreads {
            state.blosc_config.num_threads = params.value.as_i32().max(1) as usize;
        } else if Some(reason) == self.params.zstd_clevel {
            state.zstd_clevel = params.value.as_i32();
        }

        ad_core_rs::plugin::runtime::ParamChangeResult::updates(vec![])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ad_core_rs::ndarray::{NDDataBuffer, NDDataViewMut};
    use lz4_flex::block::compress;

    #[test]
    fn test_register_params_seeds_the_c_constructor_values() {
        // Every value NDPluginCodec.cpp:1104-1113 sets; Mode and BloscShuffle
        // stay undefined.
        use asyn_rs::port::InterfaceMask;
        use asyn_rs::port::{PortDriverBase, PortFlags};
        let mut base = PortDriverBase::new(
            "CODEC_INIT",
            1,
            PortFlags::default(),
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        );
        let mut proc = CodecProcessor::new(CodecMode::Decompress);
        proc.register_params(&mut base).unwrap();
        let idx = |name: &str| base.find_param(name).unwrap();
        let int = |name: &str| base.get_int32_param(idx(name), 0);
        for (name, v) in [
            ("COMPRESSOR", 0),
            ("CODEC_STATUS", 0),
            ("JPEG_QUALITY", 85),
            ("ZLIB_CLEVEL", 6),
            ("BLOSC_COMPRESSOR", 0),
            ("BLOSC_CLEVEL", 5),
            ("BLOSC_NUMTHREADS", 1),
            ("ZSTD_CLEVEL", 3),
            ("LZ4HDF5_BLOCKSIZE", 0),
        ] {
            assert_eq!(int(name).unwrap(), v, "{name}");
        }
        assert_eq!(base.get_float64_param(idx("COMP_FACTOR"), 0).unwrap(), 1.0);
        assert_eq!(base.get_string_param(idx("CODEC_ERROR"), 0).unwrap(), b"");
        for name in ["MODE", "BLOSC_SHUFFLE"] {
            assert!(int(name).is_err(), "{name}");
        }
    }

    #[test]
    fn unset_codec_fields_are_minus_one() {
        // C allocates the output through NDArrayPool::alloc, whose
        // codec.clear() leaves every field the compressor does not set at -1
        // (NDCodec.h:44-49); NDFileHDF5 verifyChunking compares all three.
        let src = make_u8_array(16, 16);
        let fields = |out: NDArray| {
            let c = out.codec.as_ref().expect("codec");
            (c.level, c.shuffle, c.compressor)
        };
        assert_eq!(fields(compress_lz4(&src).unwrap()), (-1, -1, -1));
        assert_eq!(fields(compress_zlib(&src, 4).unwrap()), (4, -1, -1));
        assert_eq!(fields(compress_lz4hdf5(&src, 0).unwrap()), (-1, -1, -1));
        assert_eq!(fields(compress_bslz4(&src).unwrap()), (-1, -1, -1));
        assert_eq!(fields(compress_jpeg(&src, 90).unwrap()), (-1, -1, -1));
    }

    /// NDPluginDriver.cpp:229-230 posts the input's codec name and size, so
    /// a compressing plugin reads back the raw input's.
    #[test]
    fn the_rbvs_describe_the_input_not_the_compressed_output() {
        let processor = CodecProcessor::new(CodecMode::Compress {
            codec: CodecName::LZ4,
            quality: 90,
        });
        let got = crate::test_util::begin_params("CODEC_BEGIN", processor, &make_u8_array(4, 4));
        assert_eq!(got.codec, b"\0");
        assert_eq!(got.compressed_size, 16);
    }

    fn make_u8_array(width: usize, height: usize) -> NDArray {
        let mut arr = NDArray::new(
            vec![NDDimension::new(width), NDDimension::new(height)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for i in 0..v.len() {
                v[i] = (i % 256) as u8;
            }
        }
        arr
    }

    fn make_rgb_array(width: usize, height: usize) -> NDArray {
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        let mut arr = NDArray::new(
            vec![
                NDDimension::new(3),
                NDDimension::new(width),
                NDDimension::new(height),
            ],
            NDDataType::UInt8,
        );
        // info() reads ColorMode for 3D arrays
        arr.attributes.add(NDAttribute::new_static(
            "ColorMode",
            "Color Mode",
            NDAttrSource::Driver,
            NDAttrValue::Int32(2), // RGB1
        ));
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for i in 0..v.len() {
                v[i] = (i % 256) as u8;
            }
        }
        arr
    }

    /// Every compressor must record the original element type STRUCTURALLY in
    /// `codec.original_data_type` (C `NDArray::dataType`, NDPluginCodec.cpp:35-36)
    /// and must attach NO carrier attribute, so the attribute list a compressed
    /// frame carries holds only genuine driver/user attributes at every output
    /// boundary by construction.
    #[test]
    fn compressors_record_type_in_codec_not_an_attribute() {
        let mut arr = NDArray::new(vec![NDDimension::new(8)], NDDataType::UInt16);
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i * 7) as u16;
            }
        }
        for compressed in [
            compress_lz4(&arr).unwrap(),
            compress_zlib(&arr, 6).unwrap(),
            compress_lz4hdf5(&arr, 0).unwrap(),
            compress_bslz4(&arr).unwrap(),
            compress_blosc(&arr, &BloscConfig::default()).unwrap(),
        ] {
            assert_eq!(
                compressed.codec.as_ref().unwrap().original_data_type,
                NDDataType::UInt16,
                "the original element type must travel in the codec"
            );
            assert!(
                compressed
                    .attributes
                    .get("CODEC_ORIGINAL_DATA_TYPE")
                    .is_none(),
                "no codec carrier attribute may be attached to a compressed frame"
            );
        }
    }

    #[test]
    fn test_adp29_blosc_default_clevel_and_codec_params() {
        // C NDPluginCodec default BloscCLevel = 5 (NDPluginCodec.cpp:1111); a
        // lower default would change the compressed bytes and NDCompressedSize.
        assert_eq!(
            BloscConfig::default().clevel,
            5,
            "default Blosc clevel must be 5 (C parity)"
        );

        // C records the real level/shuffle/compressor in the codec
        // (NDPluginCodec.cpp:400-402), not zeros.
        let mut arr = NDArray::new(vec![NDDimension::new(8)], NDDataType::UInt16);
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i * 7) as u16;
            }
        }
        let out = compress_blosc(&arr, &BloscConfig::default()).unwrap();
        let codec = out.codec.as_ref().expect("blosc codec metadata");
        // codec.level = 5 (not the old hardcoded 0) proves the real clevel is
        // recorded; shuffle/compressor likewise mirror the config.
        assert_eq!(codec.level, 5, "codec.level records the default clevel 5");
        assert_eq!(codec.shuffle, 0, "codec.shuffle records shuffle");
        assert_eq!(codec.compressor, 0, "codec.compressor records compressor");
    }

    #[test]
    fn test_blosc_roundtrip_u16_default_compressor() {
        // Regression: the cd_values were mis-ordered so the sub-compressor slot
        // (index 6) held the clevel, selecting ZSTD instead of the configured
        // BloscLZ; the buffer then failed to reverse. Round-trip with the
        // default config (compressor 0 = BloscLZ, clevel 5) must reconstruct the
        // exact bytes.
        let mut arr = NDArray::new(
            vec![NDDimension::new(100), NDDimension::new(20)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i * 37 % 65521) as u16;
            }
        }
        let original = arr.data().as_u8_slice().to_vec();

        let compressed = compress_blosc(&arr, &BloscConfig::default()).unwrap();
        assert_eq!(compressed.codec.as_ref().unwrap().name, CodecName::Blosc);
        assert_ne!(
            compressed.data().as_u8_slice(),
            original.as_slice(),
            "blosc must actually compress (not fall back to the raw clone)"
        );

        let decompressed = decompress_blosc(&compressed, 1).expect("blosc round-trip");
        assert!(decompressed.codec.is_none());
        assert_eq!(decompressed.data().data_type(), NDDataType::UInt16);
        assert_eq!(decompressed.data().as_u8_slice(), original.as_slice());
    }

    #[test]
    fn test_blosc_roundtrip_u16_lz4_subcompressor() {
        // A non-default sub-compressor (LZ4 = 1) must round-trip too — the
        // recorded cd_values[6] drives the reader's sub-codec dispatch.
        let cfg = BloscConfig {
            compressor: 1,
            clevel: 5,
            shuffle: 1,
            num_threads: 1,
        };
        let mut arr = NDArray::new(vec![NDDimension::new(256)], NDDataType::UInt16);
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i * 13 % 65521) as u16;
            }
        }
        let original = arr.data().as_u8_slice().to_vec();

        let compressed = compress_blosc(&arr, &cfg).unwrap();
        let codec = compressed.codec.as_ref().unwrap();
        assert_eq!(codec.compressor, 1, "records the LZ4 sub-compressor");
        assert_eq!(codec.shuffle, 1, "records byte shuffle");

        let decompressed = decompress_blosc(&compressed, 1).expect("blosc lz4 round-trip");
        assert_eq!(decompressed.data().as_u8_slice(), original.as_slice());
    }

    /// BLOSC_NUMTHREADS reaches compressBlosc and decompressBlosc
    /// (NDPluginCodec.cpp:478, :515), where it changes who runs the blocks,
    /// never the frame.
    #[test]
    fn blosc_numthreads_is_stored_and_changes_no_byte() {
        use ad_core_rs::plugin::runtime::{ParamChangeValue, PluginParamSnapshot};
        let proc = {
            let mut p = CodecProcessor::new(CodecMode::Decompress);
            p.params.blosc_numthreads = Some(3);
            p
        };
        for (write, stored) in [(0, 1), (4, 4)] {
            let snapshot = PluginParamSnapshot {
                enable_callbacks: true,
                reason: 3,
                addr: 0,
                value: ParamChangeValue::Int32(write),
            };
            proc.on_param_change(3, &snapshot);
            assert_eq!(proc.state.lock().blosc_config.num_threads, stored);
        }
        // 1 MiB in BloscLZ's 16 KiB blocks at clevel 1.
        let mut arr = NDArray::new(vec![NDDimension::new(512 * 1024)], NDDataType::UInt16);
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i / 9 % 300) as u16;
            }
        }
        let one = BloscConfig {
            clevel: 1,
            ..BloscConfig::default()
        };
        let four = BloscConfig {
            num_threads: 4,
            ..one
        };
        let frame = compress_blosc(&arr, &one).unwrap();
        assert!(frame.data().len() < arr.data().as_u8_slice().len() / 4);
        assert_eq!(
            compress_blosc(&arr, &four).unwrap().data().as_u8_slice(),
            frame.data().as_u8_slice()
        );
        for n in [1, 4] {
            let out = decompress_blosc(&frame, n).unwrap();
            assert_eq!(out.data().as_u8_slice(), arr.data().as_u8_slice(), "{n}");
        }
    }

    /// The frame is c-blosc's, which C `blosc_decompress_ctx` reads: its one
    /// block starts past its bstarts entry, where rust-hdf5 0.7.8 put the
    /// codec stream straight after the header.
    #[test]
    fn blosc_output_is_a_c_blosc_frame() {
        let arr = NDArray::new(vec![NDDimension::new(256)], NDDataType::UInt16);
        let compressed = compress_blosc(&arr, &BloscConfig::default()).unwrap();
        let frame = compressed.data().as_u8_slice();
        let word = |at: usize| u32::from_le_bytes(frame[at..at + 4].try_into().unwrap()) as usize;
        // nbytes, blocksize, cbytes, bstarts[0]
        assert_eq!(
            [word(4), word(8), word(12), word(16)],
            [512, 512, frame.len(), 20]
        );
    }

    /// What ADSupport's c-blosc 1.12.0 `blosc_compress_ctx` records as the
    /// block size of a zstd frame of (clevel, typesize, nbytes).
    #[test]
    fn blosc_forced_blocksize_is_c_blosc_1_12s_for_zstd_only() {
        #[rustfmt::skip]
        let c112: [(u32, usize, usize, usize); 16] = [
            (0, 2, 1 << 20, 16384), (3, 2, 1 << 20, 32768), (5, 2, 1 << 20, 65536),
            (6, 2, 1 << 20, 131072), (8, 4, 1 << 20, 524288), (9, 2, 1 << 20, 1 << 20),
            (9, 8, (4 << 20) + 6, 1 << 20), (1, 8, 65539, 32768), (5, 1, 65539, 65536),
            (7, 3, 100000, 99999), (5, 3, 32768, 32766), (5, 3, 32767, 32766),
            (5, 2, 1001, 1000), (0, 1, 130, 130), (5, 2, 3, 2), (5, 4, 3, 1),
        ];
        for (clevel, typesize, nbytes, blocksize) in c112 {
            assert_eq!(
                blosc_forced_blocksize(BloscCompressor::Zstd, clevel, typesize, nbytes),
                blocksize,
                "clevel {clevel} typesize {typesize} nbytes {nbytes}"
            );
        }
        for compressor in [
            BloscCompressor::BloscLz,
            BloscCompressor::Lz4,
            BloscCompressor::Lz4Hc,
            BloscCompressor::Snappy,
            BloscCompressor::Zlib,
        ] {
            assert_eq!(blosc_forced_blocksize(compressor, 5, 2, 1 << 20), 0);
        }
    }

    /// A zstd frame carries 1.12's block size; lz4 keeps 1.21.6's.
    #[test]
    fn blosc_zstd_frames_carry_c_blosc_1_12s_block_size() {
        let arr = NDArray::new(vec![NDDimension::new(1 << 19)], NDDataType::UInt16);
        for (compressor, blocksize) in [(5, 65536), (1, 262144)] {
            let config = BloscConfig {
                compressor,
                shuffle: 1,
                ..BloscConfig::default()
            };
            let compressed = compress_blosc(&arr, &config).unwrap();
            let frame = compressed.data().as_u8_slice();
            assert_eq!(
                frame[8..12],
                (blocksize as u32).to_le_bytes(),
                "{compressor}"
            );
            let back = decompress_blosc(&compressed, 1).unwrap();
            assert!(back.data().as_u8_slice() == arr.data().as_u8_slice());
        }
    }

    /// Records the largest allocation each thread asks for, for
    /// [`largest_allocation`].
    struct Largest;

    thread_local! {
        static LARGEST: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
    }

    fn note_allocation(size: usize) {
        // A thread being torn down records nothing.
        let _ = LARGEST.try_with(|l| l.set(l.get().max(size)));
    }

    unsafe impl std::alloc::GlobalAlloc for Largest {
        unsafe fn alloc(&self, layout: std::alloc::Layout) -> *mut u8 {
            note_allocation(layout.size());
            unsafe { std::alloc::System.alloc(layout) }
        }

        unsafe fn alloc_zeroed(&self, layout: std::alloc::Layout) -> *mut u8 {
            note_allocation(layout.size());
            unsafe { std::alloc::System.alloc_zeroed(layout) }
        }

        unsafe fn realloc(
            &self,
            ptr: *mut u8,
            layout: std::alloc::Layout,
            new_size: usize,
        ) -> *mut u8 {
            note_allocation(new_size);
            unsafe { std::alloc::System.realloc(ptr, layout, new_size) }
        }

        unsafe fn dealloc(&self, ptr: *mut u8, layout: std::alloc::Layout) {
            unsafe { std::alloc::System.dealloc(ptr, layout) }
        }
    }

    #[global_allocator]
    static ALLOCATOR: Largest = Largest;

    /// `f`'s result and the largest allocation this thread made during it.
    fn largest_allocation<T>(f: impl FnOnce() -> T) -> (T, usize) {
        LARGEST.with(|l| l.set(0));
        let r = f();
        (r, LARGEST.with(|l| l.get()))
    }

    /// A frame decodes to exactly the image its dims give, as C decodes into
    /// `allocArray(input)`: one decoding past it, even by an element, is
    /// refused before anything larger than the image is allocated, and one
    /// decoding short of it is refused where C keeps a stale tail.
    #[test]
    fn a_frame_decoding_to_other_than_its_image_is_refused() {
        type Decoder = fn(&NDArray) -> Result<NDArray, CodecFailure>;
        // 4 MiB of u16, and a 256 x 256 JPEG.
        let elems = 2 << 20;
        let arr = NDArray::new(vec![NDDimension::new(elems)], NDDataType::UInt16);
        let blosc = compress_blosc(&arr, &BloscConfig::default()).unwrap();
        let zlib = compress_zlib(&arr, 6).unwrap();
        let lz4 = compress_lz4(&arr).unwrap();
        let lz4hdf5 = compress_lz4hdf5(&arr, 0).unwrap();
        let bslz4 = compress_bslz4(&arr).unwrap();
        let zstd = compress_zstd(&arr, 3).unwrap();
        let bszstd = compress_bszstd(&arr, 3).unwrap();
        let jpeg = compress_jpeg(&make_u8_array(256, 256), 90).unwrap();
        let dims = [[elems, 1], [elems - 1, 1], [elems + 1, 1]];
        // (codec, decoder, frame, [the dims it fills, dims an element or row
        // under them, dims one over])
        let cases: [(&str, Decoder, NDArray, [[usize; 2]; 3]); 8] = [
            ("blosc", |f| decompress_blosc(f, 1), blosc, dims),
            ("zlib", decompress_zlib, zlib, dims),
            ("lz4", decompress_lz4, lz4, dims),
            ("lz4hdf5", decompress_lz4hdf5, lz4hdf5, dims),
            ("bslz4", decompress_bslz4, bslz4, dims),
            ("zstd", decompress_zstd, zstd, dims),
            ("bszstd", decompress_bszstd, bszstd, dims),
            (
                "jpeg",
                decompress_jpeg,
                jpeg,
                [[256, 256], [256, 255], [256, 257]],
            ),
        ];
        for (name, decode, mut frame, [fills, under, over]) in cases {
            let bytes = original_data_type(&frame).element_size();
            // (image dims, whether the frame fits them)
            for (dims, fits) in [
                (fills, true),
                (under, false),
                ([fills[0] / 4, fills[1]], false),
                (over, false),
            ] {
                frame.dims = dims.map(NDDimension::new).to_vec();
                let image = dims[0] * dims[1] * bytes;
                let (out, largest) = largest_allocation(|| decode(&frame));
                assert_eq!(out.is_ok(), fits, "{name} into {dims:?}");
                if !fits {
                    // The image's own buffer, in whole storage chunks.
                    let buffer = NDDataBuffer::zeros(NDDataType::UInt8, image).capacity_bytes();
                    assert!(
                        largest <= buffer,
                        "{name} into {image} bytes allocated {largest}"
                    );
                }
            }
        }
    }

    // ---- LZ4 tests ----

    #[test]
    fn test_lz4_roundtrip_u8() {
        let arr = make_u8_array(4, 4);
        let original_data = arr.data().as_u8_slice().to_vec();

        let compressed = compress_lz4(&arr).unwrap();
        assert_eq!(compressed.codec.as_ref().unwrap().name, CodecName::LZ4);
        // Data buffer should now be the compressed bytes
        assert_ne!(compressed.data().as_u8_slice(), original_data.as_slice());

        let decompressed = decompress_lz4(&compressed).unwrap();
        assert!(decompressed.codec.is_none());
        assert_eq!(decompressed.data().data_type(), NDDataType::UInt8);
        assert_eq!(decompressed.data().as_u8_slice(), original_data.as_slice());
    }

    #[test]
    fn test_decompress_runtime_does_not_drop_compressed_input() {
        // ADP-98: a Codec plugin in Decompress mode is compression-aware
        // (C NDPluginCodec passes compressionAware=true, NDPluginCodec.cpp:1084),
        // so the runtime drop gate (runtime.rs:1785 `if compressed &&
        // !compression_aware`) must NOT discard its compressed input. Without the
        // compression_aware() override the compressed array is dropped before
        // process_array runs and the entire Decompress path is dead.
        use ad_core_rs::plugin::channel::{NDArrayOutput, ndarray_channel};
        use ad_core_rs::plugin::runtime::create_plugin_runtime_with_output;
        use ad_core_rs::plugin::wiring::WiringRegistry;
        use std::sync::atomic::Ordering;

        // A genuinely-compressed input array (codec = LZ4).
        let mut raw = make_u8_array(4, 4);
        raw.unique_id = 1;
        let original_data = raw.data().as_u8_slice().to_vec();
        let compressed = compress_lz4(&raw).unwrap();
        assert_eq!(compressed.codec.as_ref().unwrap().name, CodecName::LZ4);
        assert_eq!(compressed.unique_id, 1);

        // Sentinel uncompressed array: even if the compressed one is dropped, this
        // reaches downstream, so a wrong first unique_id pinpoints the drop (no
        // reliance on a timeout).
        let mut sentinel = make_u8_array(4, 4);
        sentinel.unique_id = 2;

        let pool = NDArrayPool::new(1_000_000);
        let (ds_sender, mut ds_rx) = ndarray_channel("DS", 10);
        let mut output = NDArrayOutput::new();
        output.add(ds_sender);
        let (handle, _jh) = create_plugin_runtime_with_output(
            &asyn_rs::asyn_record::claim_port("CODEC_DECOMP").unwrap(),
            CodecProcessor::new(CodecMode::Decompress),
            pool.max_memory(),
            10,
            0,
            output,
            "",
            Arc::new(WiringRegistry::new()),
            ad_core_rs::plugin::runtime::DEFAULT_PLUGIN_THREADS,
        );
        let dropped = handle.array_sender().dropped_arrays_counter().clone();
        handle
            .port_runtime()
            .port_handle()
            .write_int32_blocking(handle.plugin_params.enable_callbacks, 0, 1)
            .unwrap();
        // Fence: the write only queues the enable for the data thread.
        assert!(
            handle.wait_params_applied(fact_budget::FACT_BUDGET),
            "data thread did not apply EnableCallbacks"
        );

        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(
            handle.array_sender().publish(
                ad_core_rs::ndarray_pool::DriverPool::standalone(0)
                    .alloc_copy(&compressed)
                    .unwrap(),
            ),
        );
        rt.block_on(
            handle.array_sender().publish(
                ad_core_rs::ndarray_pool::DriverPool::standalone(0)
                    .alloc_copy(&sentinel)
                    .unwrap(),
            ),
        );

        let first = ds_rx.blocking_recv().expect("downstream array");
        assert_eq!(
            first.unique_id, 1,
            "compressed input must be decompressed and delivered, not dropped"
        );
        assert!(
            first.codec.is_none(),
            "delivered array must be decompressed (codec cleared)"
        );
        assert_eq!(first.data().as_u8_slice(), original_data.as_slice());
        assert_eq!(
            dropped.load(Ordering::Acquire),
            0,
            "compression-aware Codec must not count its compressed input as dropped"
        );
    }

    #[test]
    fn test_lz4_roundtrip_u16() {
        let mut arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for i in 0..v.len() {
                v[i] = (i * 100) as u16;
            }
        }
        let original_bytes = arr.data().as_u8_slice().to_vec();

        let compressed = compress_lz4(&arr).unwrap();
        assert_eq!(compressed.codec.as_ref().unwrap().name, CodecName::LZ4);
        // The original data type is recorded structurally in the codec.
        assert_eq!(
            compressed.codec.as_ref().unwrap().original_data_type,
            NDDataType::UInt16
        );
        // No carrier attribute leaks onto the array.
        assert!(
            compressed
                .attributes
                .get("CODEC_ORIGINAL_DATA_TYPE")
                .is_none()
        );

        let decompressed = decompress_lz4(&compressed).unwrap();
        assert!(decompressed.codec.is_none());
        assert_eq!(decompressed.data().data_type(), NDDataType::UInt16);
        assert_eq!(decompressed.data().as_u8_slice(), original_bytes.as_slice());
    }

    #[test]
    fn test_lz4_roundtrip_f64() {
        let mut arr = NDArray::new(vec![NDDimension::new(16)], NDDataType::Float64);
        if let NDDataViewMut::F64(v) = arr.data_mut().view_mut() {
            for i in 0..v.len() {
                v[i] = i as f64 * 1.5;
            }
        }
        let original_bytes = arr.data().as_u8_slice().to_vec();

        let compressed = compress_lz4(&arr).unwrap();
        let decompressed = decompress_lz4(&compressed).unwrap();
        assert_eq!(decompressed.data().data_type(), NDDataType::Float64);
        assert_eq!(decompressed.data().as_u8_slice(), original_bytes.as_slice());
    }

    #[test]
    fn test_lz4_compresses_repetitive_data() {
        // Highly repetitive data should compress well
        let mut arr = NDArray::new(
            vec![NDDimension::new(256), NDDimension::new(256)],
            NDDataType::UInt8,
        );
        // All zeros = very compressible
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for x in v.iter_mut() {
                *x = 0;
            }
        }
        let original_size = arr.data().as_u8_slice().len();

        let compressed = compress_lz4(&arr).unwrap();
        let compressed_size = compressed.compressed_size();
        assert!(
            compressed_size < original_size,
            "compressed ({}) should be smaller than original ({})",
            compressed_size,
            original_size,
        );
    }

    #[test]
    fn test_lz4_preserves_metadata() {
        let mut arr = make_u8_array(4, 4);
        arr.unique_id = 42;

        let compressed = compress_lz4(&arr).unwrap();
        assert_eq!(compressed.unique_id, 42);
        assert_eq!(compressed.dims.len(), 2);
        assert_eq!(compressed.dims[0].size, 4);
        assert_eq!(compressed.dims[1].size, 4);
    }

    // ---- Bitshuffle / LZ4 (bslz4) tests ----

    /// Every bitshuffle kernel, finished by its scalar tail, against the
    /// scalar loops alone, on every level the box offers, for every element
    /// size the codec sees and block sizes that leave every kind of tail.
    #[cfg(feature = "simd")]
    #[test]
    fn bitshuffle_kernels_match_the_scalar_loops_on_every_level() {
        use fearless_simd::dispatch;
        let levels = ad_core_rs::simd::levels();
        for elem_size in [1usize, 2, 4, 8] {
            for size in [8usize, 16, 24, 64, 128, 136, 520, 1024, 1032] {
                let nbyte = size * elem_size;
                let input: Vec<u8> = (0..nbyte)
                    .map(|i| ((i as u32).wrapping_mul(2_654_435_761) >> 24) as u8)
                    .collect();
                let mut want = vec![0u8; nbyte];
                let mut got = vec![0u8; nbyte];
                for &level in &levels {
                    let what = format!("{level:?} elem_size={elem_size} size={size}");

                    bshuf_trans_byte_elem_from(0, &input, &mut want, size, elem_size);
                    got.fill(0);
                    let done = dispatch!(level, s => bshuf_simd::trans_byte_elem(s, &input, &mut got, size, elem_size));
                    assert_eq!(done % 8, 0, "{what} trans_byte_elem done");
                    bshuf_trans_byte_elem_from(done, &input, &mut got, size, elem_size);
                    assert_eq!(got, want, "{what} trans_byte_elem");

                    bshuf_trans_bit_byte_from(0, &input, &mut want, nbyte);
                    got.fill(0);
                    let done = dispatch!(level, s => bshuf_simd::trans_bit_byte(s, &input, &mut got, nbyte));
                    assert_eq!(done % 8, 0, "{what} trans_bit_byte done");
                    bshuf_trans_bit_byte_from(done, &input, &mut got, nbyte);
                    assert_eq!(got, want, "{what} trans_bit_byte");

                    bshuf_trans_byte_bitrow_from(0, &input, &mut want, size, elem_size);
                    got.fill(0);
                    let done = dispatch!(level, s => bshuf_simd::trans_byte_bitrow(s, &input, &mut got, size, elem_size));
                    bshuf_trans_byte_bitrow_from(done, &input, &mut got, size, elem_size);
                    assert_eq!(got, want, "{what} trans_byte_bitrow");

                    bshuf_shuffle_bit_eightelem_from(0, &input, &mut want, nbyte, elem_size);
                    got.fill(0);
                    let done = dispatch!(level, s => bshuf_simd::shuffle_bit_eightelem(s, &input, &mut got, nbyte, elem_size));
                    assert_eq!(done % 8, 0, "{what} shuffle_bit_eightelem done");
                    bshuf_shuffle_bit_eightelem_from(done, &input, &mut got, nbyte, elem_size);
                    assert_eq!(got, want, "{what} shuffle_bit_eightelem");
                }
            }
        }
    }

    #[test]
    fn test_bitshuffle_block_transpose_roundtrip() {
        // The canonical bit transpose must be its own paired inverse for a
        // block whose element count is a multiple of 8, across element sizes.
        for &(n, elem_size) in &[(16usize, 4usize), (8, 2), (256, 8), (128, 1)] {
            let input: Vec<u8> = (0..n * elem_size).map(|i| (i * 7 + 3) as u8).collect();
            let shuffled = bshuf_trans_bit_elem(&input, n, elem_size);
            assert_eq!(shuffled.len(), input.len());
            let restored = bshuf_untrans_bit_elem(&shuffled, n, elem_size);
            assert_eq!(restored, input, "elem_size {elem_size}, n {n}");
        }
    }

    #[test]
    fn test_bitshuffle_matches_c_reference_vector() {
        // Locks the on-disk byte format to the canonical bitshuffle library
        // (the one h5py / libhdf5 / C areaDetector use). The expected vector was
        // produced by compiling hdf5_plugins/BSHUF/src/bitshuffle_core.c
        // (scalar path) and running `bshuf_bitshuffle(in, out, 16, 2, 0)` on the
        // u16 ramp 0..15: bit-row 0 (LSB of each elem) packs elem k -> output
        // bit k (little-endian element order), giving 0xAA/0xCC/0xF0 for the
        // varying low nibble and 0xFF where bit 3 separates elems 8..15.
        let input: Vec<u8> = (0..16u16).flat_map(|v| v.to_le_bytes()).collect();
        let shuffled = bshuf_trans_bit_elem(&input, 16, 2);
        let mut expected = vec![0u8; 32];
        expected[..8].copy_from_slice(&[170, 170, 204, 204, 240, 240, 0, 255]);
        assert_eq!(
            shuffled, expected,
            "canonical bitshuffle transpose must match the C library bytes"
        );
    }

    #[test]
    fn test_bslz4_roundtrip_u8() {
        let mut arr = NDArray::new(
            vec![NDDimension::new(64), NDDimension::new(64)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i % 251) as u8;
            }
        }
        let original = arr.data().as_u8_slice().to_vec();

        let compressed = compress_bslz4(&arr).unwrap();
        assert_eq!(compressed.codec.as_ref().unwrap().name, CodecName::BSLZ4);
        assert_ne!(compressed.data().as_u8_slice(), original.as_slice());

        let decompressed = decompress_bslz4(&compressed).unwrap();
        assert!(decompressed.codec.is_none());
        assert_eq!(decompressed.data().data_type(), NDDataType::UInt8);
        assert_eq!(decompressed.data().as_u8_slice(), original.as_slice());
    }

    #[test]
    fn test_bslz4_roundtrip_u16() {
        let mut arr = NDArray::new(
            vec![NDDimension::new(100), NDDimension::new(20)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i * 37 % 65521) as u16;
            }
        }
        let original = arr.data().as_u8_slice().to_vec();

        let compressed = compress_bslz4(&arr).unwrap();
        assert_eq!(
            compressed.codec.as_ref().unwrap().original_data_type,
            NDDataType::UInt16
        );
        let decompressed = decompress_bslz4(&compressed).unwrap();
        assert_eq!(decompressed.data().data_type(), NDDataType::UInt16);
        assert_eq!(decompressed.data().as_u8_slice(), original.as_slice());
    }

    #[test]
    fn test_bslz4_roundtrip_f64_with_negatives() {
        let mut arr = NDArray::new(vec![NDDimension::new(73)], NDDataType::Float64);
        if let NDDataViewMut::F64(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i as f64 - 36.0) * 2.5;
            }
        }
        let original = arr.data().as_u8_slice().to_vec();

        let compressed = compress_bslz4(&arr).unwrap();
        let decompressed = decompress_bslz4(&compressed).unwrap();
        assert_eq!(decompressed.data().data_type(), NDDataType::Float64);
        assert_eq!(decompressed.data().as_u8_slice(), original.as_slice());
    }

    #[test]
    fn test_bslz4_roundtrip_multi_block() {
        // A buffer larger than the default block size exercises the
        // per-block container framing and a trailing partial block.
        let elem_size = 4usize;
        let block = bshuf_default_block_size(elem_size);
        // 2.5 blocks worth of i32 elements.
        let count = block * 2 + block / 2 + 3;
        let mut arr = NDArray::new(vec![NDDimension::new(count)], NDDataType::Int32);
        if let NDDataViewMut::I32(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i as i32).wrapping_mul(2_654_435_761u32 as i32);
            }
        }
        let original = arr.data().as_u8_slice().to_vec();

        let compressed = compress_bslz4(&arr).unwrap();
        let decompressed = decompress_bslz4(&compressed).unwrap();
        assert_eq!(decompressed.data().as_u8_slice(), original.as_slice());
    }

    /// `full_blocks` full blocks, a 40-element partial block and 3 raw
    /// elements of `data_type`, with an entropy that changes every few
    /// thousand bytes so the frames differ in length.
    fn bslz4_pool_sized_array(data_type: NDDataType, full_blocks: usize) -> NDArray {
        let elem_size = data_type.element_size();
        let count = full_blocks * bshuf_default_block_size(elem_size) + 40 + 3;
        let mut s = 0x9E37_79B9_7F4A_7C15u64;
        let bytes: Vec<u8> = (0..count * elem_size)
            .map(|k| {
                s = s
                    .wrapping_mul(6364136223846793005)
                    .wrapping_add(1442695040888963407);
                (s >> 33) as u8 & (0xFF >> (k / 3001 % 8))
            })
            .collect();
        let mut array = NDArray::new(vec![NDDimension::new(count)], data_type);
        array.data_mut().as_u8_slice_mut().copy_from_slice(&bytes);
        array
    }

    /// The pre-pool encoder: blocks one after another into one buffer, as
    /// `bshuf_blocked_wrap_fun` runs them without OpenMP.
    fn serial_bslz4(raw: &[u8], elem_size: usize) -> Vec<u8> {
        let total = raw.len() / elem_size;
        let block = bshuf_default_block_size(elem_size);
        let mut out = Vec::new();
        let mut frame = |elem: usize, size: usize| {
            let block = &raw[elem * elem_size..(elem + size) * elem_size];
            let lz4 = compress(&bshuf_trans_bit_elem(block, size, elem_size));
            out.extend_from_slice(&(lz4.len() as u32).to_be_bytes());
            out.extend_from_slice(&lz4);
        };
        let mut elem = 0;
        for _ in 0..total / block {
            frame(elem, block);
            elem += block;
        }
        let last = total % block - total % block % BSHUF_BLOCKED_MULT;
        if last > 0 {
            frame(elem, last);
            elem += last;
        }
        out.extend_from_slice(&raw[elem * elem_size..]);
        out
    }

    #[test]
    fn bslz4_on_the_pool_is_byte_identical_to_the_serial_encoder() {
        // bslz4_compress_blocks cuts 4 runs per pool worker; 8 blocks per
        // worker of the largest pool and one more put 2 or more blocks in a
        // run on whichever pool the compress takes.
        #[cfg(feature = "parallel")]
        let threads = crate::par_util::most_workers();
        #[cfg(not(feature = "parallel"))]
        let threads = 1usize;
        let full_blocks = 8 * threads + 1;
        assert!(
            (full_blocks + 1).div_ceil(4 * threads) >= 2,
            "a run must hold several blocks"
        );
        for data_type in [
            NDDataType::UInt8,
            NDDataType::UInt16,
            NDDataType::UInt32,
            NDDataType::UInt64,
        ] {
            let arr = bslz4_pool_sized_array(data_type, full_blocks);
            let raw = arr.data().as_u8_slice();
            #[cfg(feature = "parallel")]
            {
                let elem_size = data_type.element_size();
                assert!(
                    bslz4_compress_pooled(
                        raw.len() - raw.len() % (BSHUF_BLOCKED_MULT * elem_size),
                        bshuf_default_block_size(elem_size) * elem_size,
                    ),
                    "{data_type:?}: the blocks must go to the pool"
                );
            }
            let compressed = compress_bslz4(&arr).unwrap();
            let expected = serial_bslz4(raw, data_type.element_size());
            assert_eq!(compressed.data().as_u8_slice(), expected, "{data_type:?}");
            assert_eq!(compressed.compressed_size(), expected.len());
            let decompressed = decompress_bslz4(&compressed).unwrap();
            assert_eq!(decompressed.data().as_u8_slice(), raw, "{data_type:?}");
        }
    }

    /// A frame's runs copy out on the pool that compressed them, whatever
    /// pool the copying thread's domain has by then: with that pool's one
    /// worker in a job, the copy is the work the job finds when it yields.
    #[cfg(feature = "parallel")]
    #[test]
    fn bslz4_copies_its_runs_out_on_the_pool_that_compressed_them() {
        use std::sync::mpsc::channel;
        use std::time::{Duration, Instant};
        let pool: &'static rayon::ThreadPool = Box::leak(Box::new(
            rayon::ThreadPoolBuilder::new()
                .num_threads(1)
                .build()
                .unwrap(),
        ));
        let (holding, hold) = channel();
        let (ran, copy_ran) = channel();
        pool.spawn(move || {
            holding.send(()).unwrap();
            let deadline =
                epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            let executed = loop {
                if pool.yield_now() == Some(rayon::Yield::Executed) {
                    break true;
                }
                if Instant::now() >= deadline {
                    break false;
                }
                std::thread::sleep(Duration::from_millis(1));
            };
            ran.send(executed).unwrap();
        });
        hold.recv().unwrap();
        let copier = std::thread::spawn(move || {
            let staging: Vec<u8> = (0..16).collect();
            let runs = Runs {
                spans: vec![(0, 3), (8, 5)],
                pool: Some(pool),
            };
            let mut dst = vec![0; 10];
            bslz4_write_runs(&staging, &runs, &[0xee, 0xff], &mut dst);
            dst
        });
        assert!(
            copy_ran.recv().unwrap(),
            "the copy ran off the pool that compressed"
        );
        assert_eq!(
            copier.join().unwrap(),
            [0, 1, 2, 8, 9, 10, 11, 12, 0xee, 0xff]
        );
    }

    /// BSLZ4 stages its frames off the pool, in the thread's buffer that
    /// holds every frame's lz4_flex bound, then gathers them into C's
    /// allocation, the only charge; a later frame reuses both: raw elements
    /// only, one block in one run, and runs on the pool with a partial block,
    /// compressible or not.
    #[test]
    fn bslz4_stages_its_frames_in_a_reused_thread_buffer() {
        #[cfg(feature = "parallel")]
        let threads = crate::par_util::thread_pool().current_num_threads();
        #[cfg(not(feature = "parallel"))]
        let threads = 1usize;
        let frame = |n: usize| 4 + get_maximum_output_size(n);
        let noise = |count: usize| {
            let mut s = 0x2545_F491_4F6C_DD1Du64;
            let bytes: Vec<u8> = (0..count * 2)
                .map(|_| {
                    s ^= s << 13;
                    s ^= s >> 7;
                    s ^= s << 17;
                    s as u8
                })
                .collect();
            let mut array = NDArray::new(vec![NDDimension::new(count)], NDDataType::UInt16);
            array.data_mut().as_u8_slice_mut().copy_from_slice(&bytes);
            array
        };
        let pooled = bslz4_pool_sized_array(NDDataType::UInt16, 8 * threads + 1);
        let blocks = (8 * threads + 1) * frame(8192) + frame(80);
        for (arr, room) in [
            (noise(5), 0),
            (noise(4096), frame(8192)),
            (noise(pooled.data().len()), blocks),
            (pooled, blocks),
        ] {
            let pool = NDArrayPool::new(0);
            let mut src = pool.alloc(arr.dims.clone(), NDDataType::UInt16).unwrap();
            src.data_mut()
                .as_u8_slice_mut()
                .copy_from_slice(arr.data().as_u8_slice());
            let staging = || {
                let v = BSLZ4_STAGING.take();
                let held = (v.as_ptr(), v.len());
                BSLZ4_STAGING.set(v);
                held
            };
            let before = pool.allocated_bytes();
            let out = compress_bslz4(&src).unwrap();
            let raw = src.data().as_u8_slice();
            let c_size = raw.len().max(out.data().len());
            let charged = pool.allocated_bytes();
            assert_eq!((charged - before) as usize, c_size);
            assert_eq!(out.data().as_u8_slice(), serial_bslz4(raw, 2), "{room}");
            let staged = staging();
            assert!(staged.1 >= room, "{room}");
            drop(out);
            drop(compress_bslz4(&src).unwrap());
            assert_eq!(pool.allocated_bytes(), charged, "{room}");
            assert_eq!(staging(), staged, "{room}");
        }
    }

    /// C's pool holds the input and its output, the input's size, while
    /// BSLZ4 runs, and the output alone after: a pool of exactly those
    /// compresses, frame after frame.
    #[test]
    fn bslz4_fits_a_pool_of_the_input_and_cs_output() {
        for count in [4096, 300003, 1 << 20, 2048 * 2048] {
            let bytes = count * 2;
            let pool = NDArrayPool::new(2 * bytes);
            let mut src = pool
                .alloc(vec![NDDimension::new(count)], NDDataType::UInt16)
                .unwrap();
            if let NDDataViewMut::U16(v) = src.data_mut().view_mut() {
                for (i, x) in v.iter_mut().enumerate() {
                    *x = (i % 1000) as u16;
                }
            }
            for _ in 0..2 {
                let out = compress_bslz4(&src).unwrap_or_else(|e| panic!("{count}: {e}"));
                assert!(out.data().len() <= bytes, "{count}");
                assert_eq!(pool.allocated_bytes() as usize, 2 * bytes, "{count}");
            }
            assert_eq!(pool.allocated_bytes() as usize, 2 * bytes, "{count}");
        }
    }

    #[test]
    fn bslz4_corrupt_frames_on_the_pool_report_cs_blosc_text() {
        let arr = bslz4_pool_sized_array(NDDataType::UInt16, 9);
        let good = compress_bslz4(&arr).unwrap();
        let bytes = good.data().as_u8_slice().to_vec();
        let second = 4 + u32::from_be_bytes(bytes[..4].try_into().unwrap()) as usize;
        let corrupt = |edit: &dyn Fn(&mut Vec<u8>)| {
            let mut bad = good.clone();
            let mut v = bytes.clone();
            edit(&mut v);
            let mut data = bad.data_mut();
            data.resize(v.len());
            data.as_u8_slice_mut().copy_from_slice(&v);
            decompress_bslz4(&bad).map(|_| ()).unwrap_err()
        };
        // A block that fails to decode while its neighbours succeed.
        assert_eq!(
            corrupt(&|v| v[second + 4..second + 64].fill(0xFF)),
            "Failed to Blosc decompress"
        );
        // A frame length that runs past the payload.
        assert_eq!(
            corrupt(&|v| v[second..second + 4].fill(0xFF)),
            "Failed to Blosc decompress"
        );
        // An empty frame.
        assert_eq!(
            corrupt(&|v| v[second..second + 4].fill(0)),
            "Failed to Blosc decompress"
        );
        // The raw trailing elements cut short.
        assert_eq!(
            corrupt(&|v| {
                v.pop();
            }),
            "Failed to Blosc decompress"
        );
    }

    #[test]
    fn test_bslz4_compresses_repetitive_data() {
        // Bitshuffle makes near-constant data extremely compressible.
        let arr = NDArray::new(
            vec![NDDimension::new(256), NDDimension::new(256)],
            NDDataType::UInt16,
        );
        let original_size = arr.data().as_u8_slice().len();
        let compressed = compress_bslz4(&arr).unwrap();
        let compressed_size = compressed.compressed_size();
        assert!(
            compressed_size < original_size,
            "bslz4 compressed ({compressed_size}) should be < original ({original_size})"
        );
    }

    #[test]
    fn test_r9_71_corrupt_bslz4_reports_cs_blosc_text() {
        // R9-71. C's decompressBSLZ4 reports "Failed to Blosc decompress"
        // (NDPluginCodec.cpp:601) — a copy-paste from decompressBlosc (:431), but
        // it is what the CodecError PV shows for a corrupt BSLZ4 frame, so the
        // port must emit it verbatim rather than the "corrected" BSLZ4 wording.
        use ad_core_rs::plugin::runtime::ParamUpdate;

        let mut arr = NDArray::new(
            vec![NDDimension::new(32), NDDimension::new(32)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i * 11) as u16;
            }
        }
        let pool = NDArrayPool::new(10_000_000);

        // A genuine BSLZ4 frame, then corrupt the compressed payload.
        let mut compressed = compress_bslz4(&arr).unwrap();
        if let NDDataViewMut::U8(v) = compressed.data_mut().view_mut() {
            for b in v.iter_mut() {
                *b = 0xFF;
            }
        }
        assert!(
            decompress_bslz4(&compressed).is_err(),
            "the corrupted frame must fail to decompress"
        );

        let mut decomp = CodecProcessor::new(CodecMode::Decompress);
        decomp.params.codec_error = Some(13);
        let result = decomp.process_array(&Arc::new(compressed), &pool);
        let text = result
            .param_updates
            .iter()
            .find_map(|u| match u {
                ParamUpdate::Octet {
                    reason: 13, value, ..
                } => String::from_utf8(value.clone()).ok(),
                _ => None,
            })
            .expect("CodecError posted");
        assert_eq!(text, "Failed to Blosc decompress");
    }

    #[test]
    fn test_bslz4_via_processor() {
        // The CodecProcessor must round-trip through the BSLZ4 codec.
        let mut arr = NDArray::new(
            vec![NDDimension::new(32), NDDimension::new(32)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i * 11) as u16;
            }
        }
        let original = arr.data().as_u8_slice().to_vec();
        let pool = NDArrayPool::new(10_000_000);

        let comp = CodecProcessor::new(CodecMode::Compress {
            codec: CodecName::BSLZ4,
            quality: 0,
        });
        let compressed = comp.process_array(&Arc::new(arr), &pool);
        let compressed_arr = &compressed.output_arrays[0];
        assert_eq!(
            compressed_arr.codec.as_ref().unwrap().name,
            CodecName::BSLZ4
        );

        let decomp = CodecProcessor::new(CodecMode::Decompress);
        let result = decomp.process_array(compressed_arr, &pool);
        assert_eq!(
            result.output_arrays[0].data().as_u8_slice(),
            original.as_slice()
        );
    }

    // ---- JPEG tests ----

    #[test]
    fn test_jpeg_compress_mono() {
        let arr = make_u8_array(16, 16);
        let compressed = compress_jpeg(&arr, 90).unwrap();
        assert_eq!(compressed.codec.as_ref().unwrap().name, CodecName::JPEG);
        // Compressed data should be valid JPEG (starts with SOI marker)
        let data = compressed.data().as_u8_slice();
        assert_eq!(&data[0..2], &[0xFF, 0xD8]);
    }

    #[test]
    fn test_jpeg_compress_rgb() {
        let arr = make_rgb_array(16, 16);
        let compressed = compress_jpeg(&arr, 90).unwrap();
        assert_eq!(compressed.codec.as_ref().unwrap().name, CodecName::JPEG);
        let data = compressed.data().as_u8_slice();
        assert_eq!(&data[0..2], &[0xFF, 0xD8]);
    }

    #[test]
    fn test_jpeg_roundtrip_mono() {
        let arr = make_u8_array(16, 16);
        let compressed = compress_jpeg(&arr, 100).unwrap();
        let decompressed = decompress_jpeg(&compressed).unwrap();
        assert!(decompressed.codec.is_none());
        assert_eq!(decompressed.dims.len(), 2);
        assert_eq!(decompressed.dims[0].size, 16); // width
        assert_eq!(decompressed.dims[1].size, 16); // height
        assert_eq!(decompressed.data().data_type(), NDDataType::UInt8);
        // JPEG is lossy, so data won't be identical, but dimensions match
        assert_eq!(decompressed.data().len(), 16 * 16);
    }

    #[test]
    fn test_jpeg_roundtrip_rgb() {
        let arr = make_rgb_array(16, 16);
        let compressed = compress_jpeg(&arr, 100).unwrap();
        let decompressed = decompress_jpeg(&compressed).unwrap();
        assert!(decompressed.codec.is_none());
        assert_eq!(decompressed.dims.len(), 3);
        assert_eq!(decompressed.dims[0].size, 3); // color
        assert_eq!(decompressed.dims[1].size, 16); // width
        assert_eq!(decompressed.dims[2].size, 16); // height
        assert_eq!(decompressed.data().len(), 3 * 16 * 16);
    }

    // ---- R8-62: JPEG compression of RGB2 / RGB3 ----

    /// The same RGB image in one of the three AD layouts. `pixel(x, y, c)` is
    /// deterministic so the three arrays hold identical pixels, only ordered
    /// differently.
    fn make_rgb_layout(mode: ad_core_rs::color::NDColorMode, w: usize, h: usize) -> NDArray {
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        use ad_core_rs::color::NDColorMode;

        let pixel = |x: usize, y: usize, c: usize| ((x * 7 + y * 13 + c * 61) % 256) as u8;
        let dims = match mode {
            NDColorMode::RGB1 => vec![3, w, h],
            NDColorMode::RGB2 => vec![w, 3, h],
            NDColorMode::RGB3 => vec![w, h, 3],
            other => panic!("not an RGB layout: {other:?}"),
        };
        let mut arr = NDArray::new(
            dims.into_iter().map(NDDimension::new).collect(),
            NDDataType::UInt8,
        );
        arr.attributes.add(NDAttribute::new_static(
            "ColorMode",
            "Color Mode",
            NDAttrSource::Driver,
            NDAttrValue::Int32(mode as i32),
        ));
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for y in 0..h {
                for x in 0..w {
                    for c in 0..3 {
                        let idx = match mode {
                            NDColorMode::RGB1 => c + x * 3 + y * w * 3,
                            NDColorMode::RGB2 => x + c * w + y * w * 3,
                            NDColorMode::RGB3 => x + y * w + c * w * h,
                            _ => unreachable!(),
                        };
                        v[idx] = pixel(x, y, c);
                    }
                }
            }
        }
        arr
    }

    #[test]
    fn test_r8_62_jpeg_compresses_rgb2_and_rgb3_as_reinterleaved_rgb() {
        // C compressJPEG walks the RGB2 (plane step sizeX*3) and RGB3 (plane step
        // sizeX) colour planes and re-interleaves each scanline before encoding
        // (NDPluginCodec.cpp:186-227), producing exactly the JPEG of the
        // equivalent RGB1 image. The port rejected both layouts outright.
        use ad_core_rs::color::NDColorMode;

        let rgb1 = make_rgb_layout(NDColorMode::RGB1, 16, 8);
        let reference = compress_jpeg(&rgb1, 90).expect("RGB1 must compress");

        for mode in [NDColorMode::RGB2, NDColorMode::RGB3] {
            let src = make_rgb_layout(mode, 16, 8);
            let out = compress_jpeg(&src, 90)
                .unwrap_or_else(|e| panic!("{mode:?} must compress, C encodes it: {e:?}"));
            assert_eq!(out.codec.as_ref().unwrap().name, CodecName::JPEG);
            assert_eq!(&out.data().as_u8_slice()[0..2], &[0xFF, 0xD8], "SOI marker");
            assert_eq!(
                out.data().as_u8_slice(),
                reference.data().as_u8_slice(),
                "{mode:?} must encode the same pixels as the RGB1 image — a wrong \
                 (or missing) scanline re-interleave changes the JPEG bytes"
            );
            // C's allocArray copies the input dimensions onto the output.
            assert_eq!(out.dims.len(), 3);
        }
    }

    #[test]
    fn test_r8_62_decompressed_jpeg_reports_rgb1_colormode() {
        // A decoded JPEG is always mono or RGB1 (C's comment at :268-272), so C overwrites the
        // ColorMode attribute on the output (:318-322). An RGB2 source's stale
        // ColorMode=3 on RGB1 data would make every downstream getInfo read the
        // planes in the wrong order.
        use ad_core_rs::color::NDColorMode;

        let src = make_rgb_layout(NDColorMode::RGB2, 16, 8);
        let compressed = compress_jpeg(&src, 90).expect("rgb2 jpeg");
        assert_eq!(
            compressed
                .attributes
                .get("ColorMode")
                .unwrap()
                .value
                .as_i64(),
            Some(NDColorMode::RGB2 as i64),
            "the compressed frame keeps the source ColorMode"
        );

        let out = decompress_jpeg(&compressed).expect("jpeg decode");
        assert_eq!(
            out.attributes.get("ColorMode").unwrap().value.as_i64(),
            Some(NDColorMode::RGB1 as i64),
            "decompressed JPEG must be reported as RGB1"
        );
        assert_eq!(out.dims[0].size, 3);
        assert_eq!(out.dims[1].size, 16);
        assert_eq!(out.dims[2].size, 8);
        assert_eq!(out.info().color_mode, NDColorMode::RGB1);

        // Mono round-trip reports Mono, not a stale colour mode.
        let mono = decompress_jpeg(&compress_jpeg(&make_u8_array(16, 16), 90).unwrap()).unwrap();
        assert_eq!(
            mono.attributes.get("ColorMode").unwrap().value.as_i64(),
            Some(NDColorMode::Mono as i64)
        );
    }

    /// C's output keeps `input->dims` (NDPluginCodec.cpp:291), by which
    /// NDPluginBadPixel finds its pixels and NTNDArray places the image.
    #[test]
    fn a_decompressed_jpeg_keeps_where_its_dimensions_lie() {
        use ad_core_rs::color::NDColorMode;

        let place = |d: &NDDimension| (d.size, d.offset, d.binning, d.reverse);
        for (mode, x, y) in [
            (NDColorMode::Mono, 0, 1),
            (NDColorMode::RGB1, 1, 2),
            (NDColorMode::RGB2, 0, 2),
            (NDColorMode::RGB3, 0, 1),
        ] {
            let mut src = match mode {
                NDColorMode::Mono => make_u8_array(16, 8),
                _ => make_rgb_layout(mode, 16, 8),
            };
            for (dim, offset, binning, reverse) in [(x, 100, 2, true), (y, 40, 3, false)] {
                src.dims[dim].offset = offset;
                src.dims[dim].binning = binning;
                src.dims[dim].reverse = reverse;
            }
            let out = decompress_jpeg(&compress_jpeg(&src, 90).unwrap()).unwrap();
            let mut expected = vec![(16, 100, 2, true), (8, 40, 3, false)];
            if mode != NDColorMode::Mono {
                expected.insert(0, (3, 0, 1, false));
            }
            assert_eq!(
                out.dims.iter().map(place).collect::<Vec<_>>(),
                expected,
                "{mode:?}"
            );
        }

        // A stream made elsewhere, on an array whose attribute names no
        // layout: the dimensions stay in their places.
        let mut jpeg = compress_jpeg(&make_rgb_layout(NDColorMode::RGB1, 16, 8), 90).unwrap();
        jpeg.attributes = Default::default();
        jpeg.dims[1].offset = 100;
        jpeg.dims[2].binning = 3;
        let out = decompress_jpeg(&jpeg).unwrap();
        assert_eq!(
            out.dims.iter().map(place).collect::<Vec<_>>(),
            [(3, 0, 1, false), (16, 100, 1, false), (8, 0, 3, false)]
        );
    }

    #[test]
    fn test_r8_62_jpeg_accepts_int8_like_c() {
        // C accepts both 8-bit types (`case NDInt8: case NDUInt8:`, :135-143) and
        // encodes the raw bytes; only wider types are rejected ("JPEG only
        // supports 8-bit data").
        let mut arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::Int8,
        );
        if let NDDataViewMut::I8(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i as i32 - 32) as i8;
            }
        }
        let out = compress_jpeg(&arr, 90).expect("Int8 must compress");
        assert_eq!(&out.data().as_u8_slice()[0..2], &[0xFF, 0xD8]);
        assert_eq!(
            out.codec.as_ref().unwrap().original_data_type,
            NDDataType::Int8
        );
    }

    #[test]
    fn test_r8_62_jpeg_rejects_3d_without_an_rgb_colormode() {
        // A 3-D array whose ColorMode is Mono (the default when the attribute is
        // absent, C :117-121) is not JPEG-encodable: C's `else if` chain (:155-164)
        // matches none of RGB1/2/3, so image_width/image_height are never set, and
        // the empty image reaches libjpeg's FATAL handler (jpeg_std_error, :115 —
        // its error_exit calls exit()). It is NOT the "Unknown color mode" branch,
        // which this test used to claim: C's colorMode switch does have a
        // `case NDColorModeMono` arm (:182). The port refuses instead of aborting,
        // under C's "Error writing JPEG data" (:235).
        let arr = NDArray::new(
            vec![
                NDDimension::new(3),
                NDDimension::new(8),
                NDDimension::new(8),
            ],
            NDDataType::UInt8,
        );
        assert_eq!(
            compress_jpeg(&arr, 90).unwrap_err(),
            JpegCompressError::EncodeFailed,
            "3-D Mono (no ColorMode attribute) is not a JPEG-encodable layout in C"
        );
    }

    #[test]
    fn test_jpeg_rejects_non_u8() {
        // R8-74: C `:139-142` — "JPEG only supports 8-bit data".
        let arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::UInt16,
        );
        let err = compress_jpeg(&arr, 90).unwrap_err();
        assert_eq!(err, JpegCompressError::NotEightBit);
        assert_eq!(err.message(), "JPEG only supports 8-bit data");
    }

    #[test]
    fn test_jpeg_rejects_1d() {
        // R8-74: C `:165-168` — "Unsupported array structure" for ndims ∉ {2,3}.
        let arr = NDArray::new(vec![NDDimension::new(64)], NDDataType::UInt8);
        let err = compress_jpeg(&arr, 90).unwrap_err();
        assert_eq!(err, JpegCompressError::UnsupportedArrayStructure);
        assert_eq!(err.message(), "Unsupported array structure");
    }

    #[test]
    fn test_r8_74_jpeg_compress_failures_carry_the_c_error_texts() {
        // R8-74. C writes a *different* errorMessage at each rejection point and
        // the plugin copies it verbatim into the CodecError PV, so each text is
        // part of the contract. The port reported one generic "JPEG compression
        // failed" for all of them, because compress_jpeg returned a bare Option and
        // the caller had to invent the text.
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        use ad_core_rs::color::NDColorMode;

        // C :140 — dataType is not 8-bit.
        let arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::Float32,
        );
        assert_eq!(
            compress_jpeg(&arr, 90).unwrap_err().message(),
            "JPEG only supports 8-bit data"
        );

        // C :166 — ndims is neither 2 nor 3.
        let arr = NDArray::new(
            vec![
                NDDimension::new(2),
                NDDimension::new(2),
                NDDimension::new(2),
                NDDimension::new(2),
            ],
            NDDataType::UInt8,
        );
        assert_eq!(
            compress_jpeg(&arr, 90).unwrap_err().message(),
            "Unsupported array structure"
        );

        // C :201 — a colorMode with no arm in the switch. Bayer is 1, YUV444 is 5;
        // NDColorMode's discriminants are C's NDColorMode_t values, so the `%d`
        // must print those numbers.
        for (mode, text) in [
            (NDColorMode::Bayer, "Unknown color mode 1"),
            (NDColorMode::YUV444, "Unknown color mode 5"),
            (NDColorMode::YUV411, "Unknown color mode 7"),
        ] {
            let mut arr = NDArray::new(
                vec![NDDimension::new(8), NDDimension::new(8)],
                NDDataType::UInt8,
            );
            arr.attributes.add(NDAttribute::new_static(
                "ColorMode",
                "",
                NDAttrSource::Driver,
                NDAttrValue::Int32(mode as i32),
            ));
            assert_eq!(compress_jpeg(&arr, 90).unwrap_err().message(), text);
        }
    }

    #[test]
    fn test_r8_74_codec_error_pv_carries_the_jpeg_text() {
        // The typed error must reach the CodecError PV, not just the return value:
        // C copies `errorMessage` into it verbatim.
        use ad_core_rs::plugin::runtime::ParamUpdate;

        let mut proc = CodecProcessor::new(CodecMode::Compress {
            codec: CodecName::JPEG,
            quality: 90,
        });
        proc.params.codec_error = Some(13);
        let arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::UInt16,
        );
        let result = proc.process_array(&Arc::new(arr), &NDArrayPool::new(0));
        let text = result
            .param_updates
            .iter()
            .find_map(|u| match u {
                ParamUpdate::Octet {
                    reason: 13, value, ..
                } => String::from_utf8(value.clone()).ok(),
                _ => None,
            })
            .expect("CodecError posted");
        assert_eq!(text, "JPEG only supports 8-bit data");
    }

    #[test]
    fn writes_clamp_as_c_write_int32_does() {
        use ad_core_rs::plugin::runtime::WriteVerdict::Accept;

        let mut proc = CodecProcessor::new(CodecMode::Decompress);
        let mut base = asyn_rs::port::PortDriverBase::new(
            "CODECV",
            1,
            Default::default(),
            asyn_rs::port::InterfaceMask::NONE,
            asyn_rs::port::InterfaceMask::NONE,
        );
        proc.register_params(&mut base).unwrap();
        let threads = base
            .create_param("NUM_THREADS", asyn_rs::param::ParamType::Int32)
            .unwrap();
        let p = &proc.params;
        let mut v = |reason: Option<usize>, value| {
            proc.validate_int32(
                reason.unwrap(),
                0,
                value,
                Accept(value),
                &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
            )
            .verdict
        };
        assert_eq!(v(p.jpeg_quality, 0), Accept(1));
        assert_eq!(v(p.jpeg_quality, 101), Accept(100));
        assert_eq!(v(p.zlib_clevel, -1), Accept(0));
        assert_eq!(v(p.zlib_clevel, 12), Accept(9));
        assert_eq!(v(p.blosc_compressor, -1), Accept(0));
        assert_eq!(v(p.blosc_compressor, 6), Accept(5));
        assert_eq!(v(p.blosc_clevel, -3), Accept(0));
        assert_eq!(v(p.blosc_clevel, 12), Accept(12));
        assert_eq!(v(p.blosc_shuffle, -1), Accept(0));
        assert_eq!(v(p.blosc_numthreads, 0), Accept(1));
        assert_eq!(v(p.zstd_clevel, -1), Accept(0));
        assert_eq!(v(p.zstd_clevel, 23), Accept(22));
        assert_eq!(v(p.mode, -7), Accept(-7));

        // NumThreads=98 over MaxThreads: the base clamps and fails. C
        // stores 98 with success (:1031); the clamp and the failure stand.
        let clamp = ad_core_rs::plugin::runtime::WriteVerdict::Refuse {
            keep: 1,
            message: String::new(),
        };
        let out = proc.validate_int32(
            threads,
            0,
            98,
            clamp.clone(),
            &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
        );
        assert_eq!(out.verdict, clamp);
        assert_eq!(
            out.trace,
            [(
                asyn_rs::trace::TraceMask::ERROR,
                format!("NDPluginCodec:writeInt32: function={threads} NUM_THREADS, value=98\n")
            )]
        );
    }

    /// NDPluginCodec.cpp:1031 drops the base refusal and stores the written
    /// value; a Codec port returns the refusal and keeps the clamp.
    #[test]
    fn a_refused_base_write_fails() {
        let (message, _, _) = crate::test_util::refused_base_write(
            "CODEC_REFUSED",
            CodecProcessor::new(CodecMode::Decompress),
        );
        assert_eq!(message, "");
    }

    #[test]
    fn test_jpeg_quality_affects_size() {
        let arr = make_u8_array(64, 64);
        let high = compress_jpeg(&arr, 95).unwrap();
        let low = compress_jpeg(&arr, 10).unwrap();
        let high_size = high.compressed_size();
        let low_size = low.compressed_size();
        assert!(
            high_size > low_size,
            "high quality ({}) should produce larger output than low quality ({})",
            high_size,
            low_size,
        );
    }

    /// libjpeg's `jpeg_set_defaults` gives luma 2x2 and each chroma 1x1,
    /// 4:2:0, whatever the quality (NDPluginCodec.cpp:171, jcparam.c:484-486).
    #[test]
    fn jpeg_subsamples_chroma_at_every_quality() {
        let arr = make_rgb_array(64, 48);
        for quality in [10, 89, 90, 100] {
            let out = compress_jpeg(&arr, quality).unwrap();
            let bytes = out.data().as_u8_slice();
            let sof = bytes
                .windows(2)
                .position(|m| m == [0xFF, 0xC0])
                .expect("a baseline SOF");
            // Marker, length, precision, height, width, component count,
            // then (id, sampling, table) per component.
            assert_eq!(bytes[sof + 9], 3, "q{quality}: three components");
            let sampling: Vec<u8> = (0..3).map(|c| bytes[sof + 11 + 3 * c]).collect();
            assert_eq!(sampling, [0x22, 0x11, 0x11], "q{quality}");
        }
    }

    /// compressJPEG makes NDFileJPEG's libjpeg calls (NDPluginCodec.cpp:171-174,
    /// NDFileJPEG.cpp:94-103), so a frame compresses to the bytes the JPEG file
    /// writer writes for it, in every layout and across partial blocks.
    #[test]
    fn jpeg_bytes_are_the_jpeg_file_writer_s() {
        use crate::file_jpeg::JpegWriter;
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        use ad_core_rs::color::NDColorMode;
        use ad_core_rs::plugin::file_base::{NDFileOpenMode, NDFileWriter};
        let cases = [
            (vec![33, 17], NDColorMode::Mono),
            (vec![3, 33, 17], NDColorMode::RGB1),
            (vec![33, 3, 17], NDColorMode::RGB2),
            (vec![33, 17, 3], NDColorMode::RGB3),
        ];
        for (dims, mode) in cases {
            let len: usize = dims.iter().product();
            let data: Vec<u8> = (0..len)
                .map(|i| ((i * 37 + i / 7 * 11) % 256) as u8)
                .collect();
            let mut arr = NDArray::with_data(
                dims.into_iter().map(NDDimension::new).collect(),
                NDDataBuffer::from_vec(data),
            );
            arr.attributes.add(NDAttribute::new_static(
                "ColorMode",
                "",
                NDAttrSource::Driver,
                NDAttrValue::Int32(mode as i32),
            ));
            let arr = Arc::new(arr);
            for quality in [10, 75, 90] {
                let path = std::env::temp_dir().join(format!(
                    "codec_jpeg_{}_{}_{quality}.jpg",
                    std::process::id(),
                    mode as i32
                ));
                let mut writer = JpegWriter::new(quality);
                writer
                    .open_file(&path, NDFileOpenMode::WRITE, &arr)
                    .unwrap();
                writer.write_file(&arr).unwrap();
                writer.close_file().unwrap();
                let file = std::fs::read(&path).unwrap();
                std::fs::remove_file(&path).ok();
                let out = compress_jpeg(&arr, quality).unwrap();
                assert_eq!(out.data().as_u8_slice(), file, "{mode:?} q{quality}");
            }
        }
    }

    // ---- Zlib tests ----

    #[test]
    fn test_zlib_roundtrip_u8() {
        let arr = make_u8_array(8, 8);
        let original = arr.data().as_u8_slice().to_vec();

        let compressed = compress_zlib(&arr, 6).unwrap();
        assert_eq!(compressed.codec.as_ref().unwrap().name, CodecName::Zlib);
        assert_ne!(compressed.data().as_u8_slice(), original.as_slice());

        let decompressed = decompress_zlib(&compressed).unwrap();
        assert!(decompressed.codec.is_none());
        assert_eq!(decompressed.data().data_type(), NDDataType::UInt8);
        assert_eq!(decompressed.data().as_u8_slice(), original.as_slice());
    }

    #[test]
    fn test_zlib_roundtrip_u16() {
        let mut arr = NDArray::new(
            vec![NDDimension::new(16), NDDimension::new(16)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i * 257 % 65521) as u16;
            }
        }
        let original = arr.data().as_u8_slice().to_vec();

        let compressed = compress_zlib(&arr, 6).unwrap();
        assert_eq!(
            compressed.codec.as_ref().unwrap().original_data_type,
            NDDataType::UInt16
        );

        let decompressed = decompress_zlib(&compressed).unwrap();
        assert_eq!(decompressed.data().data_type(), NDDataType::UInt16);
        assert_eq!(decompressed.data().as_u8_slice(), original.as_slice());
    }

    #[test]
    fn test_zlib_roundtrip_f64_with_negatives() {
        let mut arr = NDArray::new(vec![NDDimension::new(64)], NDDataType::Float64);
        if let NDDataViewMut::F64(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i as f64 - 32.0) * 3.25;
            }
        }
        let original = arr.data().as_u8_slice().to_vec();

        let compressed = compress_zlib(&arr, 6).unwrap();
        let decompressed = decompress_zlib(&compressed).unwrap();
        assert_eq!(decompressed.data().data_type(), NDDataType::Float64);
        assert_eq!(decompressed.data().as_u8_slice(), original.as_slice());
    }

    #[test]
    fn test_zlib_compresses_repetitive_data() {
        let arr = NDArray::new(
            vec![NDDimension::new(256), NDDimension::new(256)],
            NDDataType::UInt8,
        );
        let original_size = arr.data().as_u8_slice().len();
        let compressed = compress_zlib(&arr, 6).unwrap();
        let compressed_size = compressed.compressed_size();
        assert!(
            compressed_size < original_size,
            "zlib compressed ({compressed_size}) should be < original ({original_size})"
        );
    }

    #[test]
    fn test_zlib_via_processor() {
        let mut arr = NDArray::new(
            vec![NDDimension::new(32), NDDimension::new(32)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i * 13) as u16;
            }
        }
        let original = arr.data().as_u8_slice().to_vec();
        let pool = NDArrayPool::new(10_000_000);

        let comp = CodecProcessor::new(CodecMode::Compress {
            codec: CodecName::Zlib,
            quality: 0,
        });
        let compressed = comp.process_array(&Arc::new(arr), &pool);
        let compressed_arr = &compressed.output_arrays[0];
        assert_eq!(compressed_arr.codec.as_ref().unwrap().name, CodecName::Zlib);

        let decomp = CodecProcessor::new(CodecMode::Decompress);
        let result = decomp.process_array(compressed_arr, &pool);
        assert_eq!(
            result.output_arrays[0].data().as_u8_slice(),
            original.as_slice()
        );
    }

    // ---- LZ4HDF5 tests ----

    #[test]
    fn test_lz4hdf5_roundtrip_u8() {
        let mut arr = NDArray::new(
            vec![NDDimension::new(64), NDDimension::new(64)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i % 251) as u8;
            }
        }
        let original = arr.data().as_u8_slice().to_vec();

        let compressed = compress_lz4hdf5(&arr, 0).unwrap();
        assert_eq!(compressed.codec.as_ref().unwrap().name, CodecName::LZ4HDF5);
        assert_ne!(compressed.data().as_u8_slice(), original.as_slice());

        let decompressed = decompress_lz4hdf5(&compressed).unwrap();
        assert!(decompressed.codec.is_none());
        assert_eq!(decompressed.data().data_type(), NDDataType::UInt8);
        assert_eq!(decompressed.data().as_u8_slice(), original.as_slice());
    }

    #[test]
    fn test_lz4hdf5_roundtrip_u16() {
        let mut arr = NDArray::new(
            vec![NDDimension::new(80), NDDimension::new(40)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i * 37 % 65521) as u16;
            }
        }
        let original = arr.data().as_u8_slice().to_vec();

        let compressed = compress_lz4hdf5(&arr, 0).unwrap();
        assert_eq!(
            compressed.codec.as_ref().unwrap().original_data_type,
            NDDataType::UInt16
        );

        let decompressed = decompress_lz4hdf5(&compressed).unwrap();
        assert_eq!(decompressed.data().data_type(), NDDataType::UInt16);
        assert_eq!(decompressed.data().as_u8_slice(), original.as_slice());
    }

    #[test]
    fn test_lz4hdf5_roundtrip_f64_with_negatives() {
        let mut arr = NDArray::new(vec![NDDimension::new(97)], NDDataType::Float64);
        if let NDDataViewMut::F64(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i as f64 - 48.0) * 1.75;
            }
        }
        let original = arr.data().as_u8_slice().to_vec();

        let compressed = compress_lz4hdf5(&arr, 0).unwrap();
        let decompressed = decompress_lz4hdf5(&compressed).unwrap();
        assert_eq!(decompressed.data().data_type(), NDDataType::Float64);
        assert_eq!(decompressed.data().as_u8_slice(), original.as_slice());
    }

    #[test]
    fn test_lz4hdf5_multi_block_roundtrip() {
        // Per-block container framing and a trailing partial block.
        let block = 4096;
        let count = block * 2 + block / 3 + 7; // 2.33 blocks of u8.
        let mut arr = NDArray::new(vec![NDDimension::new(count)], NDDataType::UInt8);
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i.wrapping_mul(2_654_435_761) % 251) as u8;
            }
        }
        let original = arr.data().as_u8_slice().to_vec();

        let compressed = compress_lz4hdf5(&arr, block).unwrap();
        assert_eq!(lz4hdf5_header_block(&compressed), block as u32);
        let decompressed = decompress_lz4hdf5(&compressed).unwrap();
        assert_eq!(decompressed.data().as_u8_slice(), original.as_slice());
    }

    #[test]
    fn test_lz4hdf5_compresses_repetitive_data() {
        let arr = NDArray::new(
            vec![NDDimension::new(256), NDDimension::new(256)],
            NDDataType::UInt16,
        );
        let original_size = arr.data().as_u8_slice().len();
        let compressed = compress_lz4hdf5(&arr, 0).unwrap();
        let compressed_size = compressed.compressed_size();
        assert!(
            compressed_size < original_size,
            "lz4hdf5 compressed ({compressed_size}) should be < original ({original_size})"
        );
    }

    #[test]
    fn test_lz4hdf5_via_processor() {
        let mut arr = NDArray::new(
            vec![NDDimension::new(48), NDDimension::new(48)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i * 7) as u16;
            }
        }
        let original = arr.data().as_u8_slice().to_vec();
        let pool = NDArrayPool::new(10_000_000);

        let comp = CodecProcessor::new(CodecMode::Compress {
            codec: CodecName::LZ4HDF5,
            quality: 0,
        });
        let compressed = comp.process_array(&Arc::new(arr), &pool);
        let compressed_arr = &compressed.output_arrays[0];
        assert_eq!(
            compressed_arr.codec.as_ref().unwrap().name,
            CodecName::LZ4HDF5
        );

        let decomp = CodecProcessor::new(CodecMode::Decompress);
        let result = decomp.process_array(compressed_arr, &pool);
        assert_eq!(
            result.output_arrays[0].data().as_u8_slice(),
            original.as_slice()
        );
    }

    fn lz4hdf5_header_block(arr: &NDArray) -> u32 {
        u32::from_be_bytes(arr.data().as_u8_slice()[8..12].try_into().unwrap())
    }

    #[test]
    fn lz4hdf5_block_size_follows_the_param_and_shrinks_to_the_data() {
        // lz4hdf5_compressBound (lz4hdf5.c:38-47): 0 is the default, and a block
        // larger than the data shrinks to it.
        let mut arr = NDArray::new(vec![NDDimension::new(1000)], NDDataType::UInt16);
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i * 13 % 997) as u16;
            }
        }
        let original = arr.data().as_u8_slice().to_vec();
        for (param, header) in [(0, 2000), (300, 300), (1 << 16, 2000)] {
            let compressed = compress_lz4hdf5(&arr, param).unwrap();
            assert_eq!(lz4hdf5_header_block(&compressed), header, "param {param}");
            let decompressed = decompress_lz4hdf5(&compressed).unwrap();
            assert_eq!(decompressed.data().as_u8_slice(), original.as_slice());
        }
    }

    /// Under the 1 GiB default (lz4hdf5.c:36) a frame past 1 MiB is one block.
    #[test]
    fn lz4hdf5_default_block_holds_a_frame_up_to_1_gib() {
        let n = 3 * (1 << 20) + 5;
        let mut arr = NDArray::new(vec![NDDimension::new(n)], NDDataType::UInt8);
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i.wrapping_mul(2_654_435_761) % 251) as u8;
            }
        }
        let compressed = compress_lz4hdf5(&arr, 0).unwrap();
        assert_eq!(lz4hdf5_header_block(&compressed), n as u32);
        let bytes = compressed.data().as_u8_slice();
        let clen = u32::from_be_bytes(bytes[12..16].try_into().unwrap()) as usize;
        assert_eq!(16 + clen, bytes.len());
        let decompressed = decompress_lz4hdf5(&compressed).unwrap();
        assert_eq!(decompressed.data().as_u8_slice(), arr.data().as_u8_slice());
    }

    #[test]
    fn lz4hdf5_decompress_reports_the_stream_block_size() {
        // C sets LZ4HDF5_BLOCKSIZE from the stream after a decompress
        // (NDPluginCodec.cpp:956-961).
        let arr = NDArray::new(vec![NDDimension::new(4096)], NDDataType::UInt8);
        let compressed = Arc::new(compress_lz4hdf5(&arr, 512).unwrap());
        let mut decomp = processor_with_params(CodecMode::Decompress);
        decomp.params.lz4hdf5_block_size = Some(14);
        let result = decomp.process_array(&compressed, &NDArrayPool::new(10_000_000));
        assert_eq!(int32_update(&result.param_updates, 14), Some(512));
        assert_eq!(decomp.state.lock().lz4hdf5_block_size, 512);
    }

    #[test]
    fn zlib_clevel_is_stored_and_used() {
        use ad_core_rs::plugin::runtime::{ParamChangeValue, PluginParamSnapshot};
        let proc = {
            let mut p = CodecProcessor::new(CodecMode::Compress {
                codec: CodecName::Zlib,
                quality: 85,
            });
            p.params.zlib_clevel = Some(3);
            p
        };
        for stored in [0, 9, 1] {
            let snapshot = PluginParamSnapshot {
                enable_callbacks: true,
                reason: 3,
                addr: 0,
                value: ParamChangeValue::Int32(stored),
            };
            let result = proc.on_param_change(3, &snapshot);
            assert!(result.param_updates.is_empty());
            assert_eq!(proc.state.lock().zlib_clevel, stored);
        }
        let mut arr = NDArray::new(vec![NDDimension::new(65536)], NDDataType::UInt8);
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i / 7 % 13) as u8;
            }
        }
        let size = |level| compress_zlib(&arr, level).unwrap().compressed_size();
        assert!(size(0) > size(9), "level 0 stores, level 9 compresses");
    }

    fn fields(a: &NDArray) -> Option<(CodecName, i32, i32, i32, NDDataType)> {
        let c = a.codec.as_ref()?;
        Some((
            c.name.clone(),
            c.level,
            c.shuffle,
            c.compressor,
            c.original_data_type,
        ))
    }

    #[test]
    fn zstd_clevel_is_stored_and_used() {
        use ad_core_rs::plugin::runtime::{ParamChangeValue, PluginParamSnapshot};
        let proc = {
            let mut p = CodecProcessor::new(CodecMode::Compress {
                codec: CodecName::Zstd,
                quality: 85,
            });
            p.params.zstd_clevel = Some(3);
            p
        };
        let snapshot = PluginParamSnapshot {
            enable_callbacks: true,
            reason: 3,
            addr: 0,
            value: ParamChangeValue::Int32(19),
        };
        proc.on_param_change(3, &snapshot);
        assert_eq!(proc.state.lock().zstd_clevel, 19);
        let arr = Arc::new(make_u8_array(256, 256));
        let result = proc.process_array(&arr, &NDArrayPool::new(0));
        let [out] = &result.output_arrays[..] else {
            panic!("{} outputs", result.output_arrays.len());
        };
        assert_eq!(out.codec.as_ref().unwrap().level, 19);
        assert_eq!(
            out.data().as_u8_slice(),
            compress_zstd(&arr, 19).unwrap().data().as_u8_slice()
        );
    }

    /// A zstd frame is the chunk the HDF5 zstd filter (32015) stores, and a
    /// bszstd frame the one the bitshuffle filter (32008) stores compressing
    /// with Zstandard, less the big-endian `[u64 image bytes][u32 block
    /// bytes]` header the file writer adds as it does for BSLZ4. Each type
    /// spans full blocks, a short block and a raw tail.
    #[test]
    fn zstd_frames_are_the_chunks_the_hdf5_filters_store() {
        type Stored = fn(&[u8], FilterPipeline) -> Vec<u8>;
        fn stored<T: rust_hdf5::H5Type>(raw: &[u8], pipeline: FilterPipeline) -> Vec<u8> {
            let dir = tempfile::tempdir().unwrap();
            let path = dir.path().join("chunk.h5");
            let n = [(raw.len() / std::mem::size_of::<T>()) as u64];
            let file = rust_hdf5::H5File::create(&path).unwrap();
            let ds = file
                .new_dataset::<T>()
                .shape(n)
                .chunk(&n)
                .filter_pipeline(pipeline)
                .create("data")
                .unwrap();
            ds.write_chunk_at(&[0], raw).unwrap();
            file.close().unwrap();
            let file = rust_hdf5::H5File::open(&path).unwrap();
            let (chunk, mask) = file
                .dataset("data")
                .unwrap()
                .read_chunk_raw_at(&[0])
                .unwrap();
            assert_eq!(mask, 0);
            chunk
        }
        let cases: [(NDDataType, Stored, &[i32]); 6] = [
            (NDDataType::UInt8, stored::<u8>, &[3]),
            (NDDataType::UInt16, stored::<u16>, &[0, 3, 22]),
            (NDDataType::Int32, stored::<i32>, &[3]),
            (NDDataType::Float32, stored::<f32>, &[3]),
            (NDDataType::Int64, stored::<i64>, &[3]),
            (NDDataType::Float64, stored::<f64>, &[3]),
        ];
        for (data_type, stored, levels) in cases {
            let elem_size = data_type.element_size();
            let mut src = NDArray::new(vec![NDDimension::new(20003)], data_type);
            let mut s = 12345u32;
            for (i, b) in src.data_mut().as_u8_slice_mut().iter_mut().enumerate() {
                s = s.wrapping_mul(1664525).wrapping_add(1013904223);
                *b = if s >> 29 == 0 {
                    (s >> 24) as u8
                } else {
                    (i / 97) as u8
                };
            }
            let raw = src.data().as_u8_slice();
            for &level in levels {
                let at = format!("{data_type:?} level {level}");
                let codec = |name| Some((name, level, Codec::UNSET, Codec::UNSET, data_type));

                let zstd = compress_zstd(&src, level).unwrap();
                assert_eq!(fields(&zstd), codec(CodecName::Zstd), "{at}");
                let chunk = stored(raw, FilterPipeline::zstd(level as u32));
                assert_eq!(zstd.data().as_u8_slice(), chunk, "zstd {at}");
                assert_eq!(decompress_zstd(&zstd).unwrap().data().as_u8_slice(), raw);

                let bszstd = compress_bszstd(&src, level).unwrap();
                assert_eq!(fields(&bszstd), codec(CodecName::BSZstd), "{at}");
                let chunk = stored(raw, FilterPipeline::bshuf_zstd(level as u32).unwrap());
                let block_bytes = bshuf_default_block_size(elem_size) * elem_size;
                let (header, payload) = chunk.split_at(BSHUF_HEADER_LEN);
                assert_eq!(
                    header,
                    [
                        &(raw.len() as u64).to_be_bytes()[..],
                        &(block_bytes as u32).to_be_bytes()
                    ]
                    .concat(),
                    "bszstd {at}"
                );
                assert_eq!(bszstd.data().as_u8_slice(), payload, "bszstd {at}");
                assert_eq!(
                    decompress_bszstd(&bszstd).unwrap().data().as_u8_slice(),
                    raw
                );
            }
        }
    }

    /// NumThreads callback threads compress zstd and bszstd frames side by
    /// side, the largest first so later ones finish ahead of it, and SortMode
    /// hands them on in UniqueId order, each the frame one call makes at the
    /// ZSTD_CLEVEL level.
    #[test]
    fn zstd_frames_compress_on_every_thread_and_leave_sorted() {
        const FRAMES: i32 = 8;
        for (ordinal, encode) in [
            (
                7,
                compress_zstd as fn(&NDArray, i32) -> Result<NDArray, CodecFailure>,
            ),
            (8, compress_bszstd),
        ] {
            let (handle, mut rx, _jh) = crate::test_util::running_threads(
                &format!("CODEC_ZSTD_SORT{ordinal}"),
                CodecProcessor::new(CodecMode::Compress {
                    codec: CodecName::None,
                    quality: 85,
                }),
                4,
            );
            let port = handle.port_runtime().port_handle();
            let reason = |name| {
                port.drv_user_create_blocking(&asyn_rs::port::DrvUserRequest::new(name, 0))
                    .unwrap()
                    .reason
            };
            let p = &handle.plugin_params;
            // A downstream plugin not compression-aware drops these frames.
            rx.admission().set_compression_aware(true);
            port.write_int32_blocking(p.num_threads, 0, 4).unwrap();
            port.write_int32_blocking(p.sort_size, 0, FRAMES).unwrap();
            port.write_float64_blocking(p.sort_time, 0, 0.2).unwrap();
            port.write_int32_blocking(p.sort_mode, 0, 1).unwrap();
            port.write_int32_blocking(reason("COMPRESSOR"), 0, ordinal)
                .unwrap();
            port.write_int32_blocking(reason("ZSTD_CLEVEL"), 0, 30)
                .unwrap();
            assert!(handle.wait_params_applied(fact_budget::FACT_BUDGET));
            assert_eq!(
                port.read_int32_blocking(reason("ZSTD_CLEVEL"), 0).unwrap(),
                22
            );
            port.write_int32_blocking(reason("ZSTD_CLEVEL"), 0, 1)
                .unwrap();
            assert!(handle.wait_params_applied(fact_budget::FACT_BUDGET));

            let frames: Vec<NDArray> = (1..=FRAMES)
                .map(|id| {
                    let n = (FRAMES + 1 - id) as usize * 16384;
                    let mut a = NDArray::new(vec![NDDimension::new(n)], NDDataType::UInt16);
                    if let NDDataViewMut::U16(v) = a.data_mut().view_mut() {
                        for (i, x) in v.iter_mut().enumerate() {
                            *x = (i * id as usize % 4099) as u16;
                        }
                    }
                    a.unique_id = id;
                    a
                })
                .collect();
            for f in &frames {
                crate::test_util::publish(&handle, f);
            }
            for f in &frames {
                let out = rx.blocking_recv().unwrap();
                assert_eq!(out.unique_id, f.unique_id, "COMPRESSOR {ordinal}");
                let one = encode(f, 1).unwrap();
                assert_eq!(fields(&out), fields(&one), "frame {}", f.unique_id);
                assert!(
                    out.data().as_u8_slice() == one.data().as_u8_slice(),
                    "frame {}",
                    f.unique_id
                );
            }
        }
    }

    /// C's `compress2` fits any frame in `compressBound`, so every level
    /// compresses noise into exactly that charge and the stream inflates
    /// back: u8 past miniz's 32 KiB window, and each element type.
    #[test]
    fn zlib_fits_noise_in_cs_bound_at_every_level() {
        let c_bound = |n: usize| n + (n >> 12) + (n >> 14) + (n >> 25) + 13;
        let check = |nx: usize, data_type, level| {
            let pool = NDArrayPool::new(0);
            let mut src = pool.alloc(vec![NDDimension::new(nx)], data_type).unwrap();
            let mut s = 12345u32;
            for b in src.data_mut().as_u8_slice_mut() {
                s = s.wrapping_mul(1664525).wrapping_add(1013904223);
                *b = (s >> 24) as u8;
            }
            let n = src.data().len() * data_type.element_size();
            let before = pool.allocated_bytes();
            let out = compress_zlib(&src, level)
                .unwrap_or_else(|e| panic!("{n} B {data_type:?} level {level}: {e}"));
            assert_eq!((pool.allocated_bytes() - before) as usize, c_bound(n));
            let back = decompress_zlib(&out).unwrap();
            assert_eq!(back.data().as_u8_slice(), src.data().as_u8_slice());
        };
        for n in [65536, 300003, 1 << 20, 4 << 20] {
            check(n, NDDataType::UInt8, 1);
        }
        for data_type in [
            NDDataType::UInt8,
            NDDataType::UInt16,
            NDDataType::Int32,
            NDDataType::Float32,
            NDDataType::Float64,
        ] {
            check(65536, data_type, 1);
        }
        for level in 0..=9 {
            check(131072, NDDataType::UInt8, level);
        }
    }

    // ---- COMPRESSOR across Mode changes ----

    /// The processor NDCodecConfigure builds, registered on its port.
    fn registered_codec() -> CodecProcessor {
        let mut base = asyn_rs::port::PortDriverBase::new(
            "CODEC_MODES",
            1,
            Default::default(),
            asyn_rs::port::InterfaceMask::NONE,
            asyn_rs::port::InterfaceMask::NONE,
        );
        let mut proc = CodecProcessor::new(CodecMode::Compress {
            codec: CodecName::LZ4,
            quality: 90,
        });
        proc.register_params(&mut base).unwrap();
        proc
    }

    fn write_int(proc: &CodecProcessor, reason: Option<usize>, value: i32) {
        use ad_core_rs::plugin::runtime::{ParamChangeValue, PluginParamSnapshot};
        let reason = reason.unwrap();
        proc.on_param_change(
            reason,
            &PluginParamSnapshot {
                enable_callbacks: true,
                reason,
                addr: 0,
                value: ParamChangeValue::Int32(value),
            },
        );
    }

    /// The codec of the frame `proc` sends on for an uncompressed input.
    fn compressed_with(proc: &CodecProcessor) -> Option<CodecName> {
        let out = proc.process_array(
            &Arc::new(make_u8_array(32, 32)),
            &NDArrayPool::new(1_000_000),
        );
        out.output_arrays[0].codec.as_ref().map(|c| c.name.clone())
    }

    /// C reads COMPRESSOR on every frame (NDPluginCodec.cpp:844-845), so a
    /// trip through Decompress keeps the operator's compressor, the seeded
    /// None included, and a write made while decompressing takes effect.
    #[test]
    fn compress_after_decompress_uses_the_compressor_setting() {
        let proc = registered_codec();
        let (m, c) = (proc.params.mode, proc.params.compressor);
        write_int(&proc, m, 0);
        assert_eq!(compressed_with(&proc), None, "seeded None");
        write_int(&proc, m, 1);
        write_int(&proc, m, 0);
        assert_eq!(compressed_with(&proc), None, "None round trip");

        write_int(&proc, c, 6);
        write_int(&proc, m, 1);
        write_int(&proc, m, 0);
        assert_eq!(compressed_with(&proc), Some(CodecName::BSLZ4));

        write_int(&proc, m, 1);
        write_int(&proc, c, 3);
        write_int(&proc, m, 0);
        assert_eq!(compressed_with(&proc), Some(CodecName::Blosc));
    }

    /// Decompressing sets COMPRESSOR to the input's codec (NDPluginCodec.cpp:
    /// 931-966), and Compress then uses that value.
    #[test]
    fn compress_uses_the_codec_decompress_found() {
        let proc = registered_codec();
        let m = proc.params.mode;
        write_int(&proc, m, 1);
        let zlib = compress_zlib(&make_u8_array(32, 32), 6).unwrap();
        proc.process_array(&Arc::new(zlib), &NDArrayPool::new(1_000_000));
        write_int(&proc, m, 0);
        assert_eq!(compressed_with(&proc), Some(CodecName::Zlib));
    }

    // ---- COMPRESSOR ordinal mapping ----

    #[test]
    fn test_compressor_ordinal_mapping() {
        // C `NDCodecCompressor_t` (NDCodec.h:7-15). Selecting a compressor by
        // its C ordinal must pick the matching `CodecName`.
        use ad_core_rs::plugin::runtime::{ParamChangeValue, PluginParamSnapshot};

        let cases = [
            (0i32, CodecName::None),
            (1, CodecName::JPEG),
            (2, CodecName::Zlib),
            (3, CodecName::Blosc),
            (4, CodecName::LZ4),
            (5, CodecName::LZ4HDF5),
            (6, CodecName::BSLZ4),
        ];

        for (ordinal, expected) in cases {
            let mut proc = CodecProcessor::new(CodecMode::Compress {
                codec: CodecName::LZ4,
                quality: 85,
            });
            // The compressor param index is otherwise discovered via
            // `register_params`; set it directly for the unit test.
            proc.params.compressor = Some(0);
            let snapshot = PluginParamSnapshot {
                enable_callbacks: true,
                reason: 0,
                addr: 0,
                value: ParamChangeValue::Int32(ordinal),
            };
            proc.on_param_change(0, &snapshot);
            assert_eq!(
                proc.state.lock().compressor,
                expected,
                "ordinal {ordinal} should select {expected:?}"
            );
        }
    }

    // ---- Decompress wrong codec ----

    #[test]
    fn test_decompress_wrong_codec() {
        let arr = make_u8_array(4, 4);
        assert!(decompress_lz4(&arr).is_err());
        assert!(decompress_jpeg(&arr).is_err());
        assert!(decompress_zlib(&arr).is_err());
        assert!(decompress_lz4hdf5(&arr).is_err());
    }

    // ---- CodecProcessor tests ----

    #[test]
    fn test_processor_lz4_compress() {
        let pool = NDArrayPool::new(1_000_000);
        let proc = CodecProcessor::new(CodecMode::Compress {
            codec: CodecName::LZ4,
            quality: 0,
        });
        let arr = make_u8_array(32, 32);
        let result = proc.process_array(&Arc::new(arr), &pool);
        assert_eq!(result.output_arrays.len(), 1);
        assert_eq!(
            result.output_arrays[0].codec.as_ref().unwrap().name,
            CodecName::LZ4
        );
        assert!(proc.compression_ratio() >= 1.0);
    }

    #[test]
    fn test_processor_jpeg_compress() {
        let pool = NDArrayPool::new(1_000_000);
        let proc = CodecProcessor::new(CodecMode::Compress {
            codec: CodecName::JPEG,
            quality: 80,
        });
        let arr = make_u8_array(16, 16);
        let result = proc.process_array(&Arc::new(arr), &pool);
        assert_eq!(result.output_arrays.len(), 1);
        assert_eq!(
            result.output_arrays[0].codec.as_ref().unwrap().name,
            CodecName::JPEG
        );
    }

    #[test]
    fn test_processor_decompress_auto_lz4() {
        let pool = NDArrayPool::new(1_000_000);
        let arr = make_u8_array(16, 16);
        let compressed = compress_lz4(&arr).unwrap();

        let proc = CodecProcessor::new(CodecMode::Decompress);
        let result = proc.process_array(&Arc::new(compressed), &pool);
        assert_eq!(result.output_arrays.len(), 1);
        assert!(result.output_arrays[0].codec.is_none());
        assert_eq!(
            result.output_arrays[0].data().as_u8_slice(),
            arr.data().as_u8_slice()
        );
        assert!(proc.compression_ratio() > 0.0);
    }

    #[test]
    fn test_processor_decompress_auto_jpeg() {
        let pool = NDArrayPool::new(1_000_000);
        let arr = make_u8_array(16, 16);
        let compressed = compress_jpeg(&arr, 90).unwrap();

        let proc = CodecProcessor::new(CodecMode::Decompress);
        let result = proc.process_array(&Arc::new(compressed), &pool);
        assert_eq!(result.output_arrays.len(), 1);
        assert!(result.output_arrays[0].codec.is_none());
    }

    #[test]
    fn test_processor_decompress_no_codec() {
        let pool = NDArrayPool::new(1_000_000);
        let arr = make_u8_array(8, 8);
        let proc = CodecProcessor::new(CodecMode::Decompress);
        let arr = Arc::new(arr);
        let result = proc.process_array(&arr, &pool);
        // C++: on failure, pass through original array unchanged
        assert!(Arc::ptr_eq(&result.output_arrays[0], &arr));
        assert_eq!(result.output_arrays.len(), 1);
        assert_eq!(proc.compression_ratio(), 1.0);
    }

    // ---- R8-61: pass-through vs failure on the Codec plugin's exits ----

    /// Param indices used by the R8-61 tests; `register_params` normally
    /// discovers them from the port, which a unit test has no need to build.
    fn processor_with_params(mode: CodecMode) -> CodecProcessor {
        let mut proc = CodecProcessor::new(mode);
        proc.params.comp_factor = Some(10);
        proc.params.compressor = Some(11);
        proc.params.codec_status = Some(12);
        proc.params.codec_error = Some(13);
        proc
    }

    fn int32_update(updates: &[ParamUpdate], reason: usize) -> Option<i32> {
        updates.iter().find_map(|u| match u {
            ParamUpdate::Int32 {
                reason: r, value, ..
            } if *r == reason => Some(*value),
            _ => None,
        })
    }

    fn octet_update(updates: &[ParamUpdate], reason: usize) -> Option<String> {
        updates.iter().find_map(|u| match u {
            ParamUpdate::Octet {
                reason: r, value, ..
            } if *r == reason => String::from_utf8(value.clone()).ok(),
            _ => None,
        })
    }

    #[test]
    fn test_r8_61_decompress_uncompressed_input_is_success_passthrough() {
        // C NDPluginCodec.cpp:732-735 — Decompress mode on an array with an empty
        // codec: result = pArray, COMPRESSOR = NDCODEC_NONE, codecStatus stays
        // SUCCESS and no error string is set. The port reported CodecStatus=1 +
        // "codec operation failed or unsupported" and never wrote COMPRESSOR.
        let pool = NDArrayPool::new(1_000_000);
        let arr = make_u8_array(8, 8);
        let proc = processor_with_params(CodecMode::Decompress);
        let arr = Arc::new(arr);
        let result = proc.process_array(&arr, &pool);

        assert_eq!(
            int32_update(&result.param_updates, 12),
            Some(0),
            "CodecStatus must stay SUCCESS on an uncompressed input"
        );
        assert_eq!(
            octet_update(&result.param_updates, 13),
            Some(String::new()),
            "no error string on a pass-through"
        );
        assert_eq!(
            int32_update(&result.param_updates, 11),
            Some(0),
            "COMPRESSOR must be set to NDCODEC_NONE"
        );
        assert!(
            Arc::ptr_eq(&result.output_arrays[0], &arr) && result.output_arrays.len() == 1,
            "the input array is passed through unchanged"
        );
        assert_eq!(proc.compression_ratio(), 1.0);
    }

    /// C NDPluginCodec.cpp:966-970: a codec name it has no decoder for is an
    /// error naming it; the input is republished and COMPRESSOR left alone.
    #[test]
    fn decompress_of_an_unknown_codec_reports_it() {
        let pool = NDArrayPool::new(1_000_000);
        let mut arr = make_u8_array(8, 8);
        arr.codec = Some(Codec {
            name: CodecName::from_name("szip"),
            level: 0,
            shuffle: 0,
            compressor: 0,
            original_data_type: NDDataType::UInt8,
        });
        let arr = Arc::new(arr);
        let proc = processor_with_params(CodecMode::Decompress);
        let result = proc.process_array(&arr, &pool);
        assert_eq!(int32_update(&result.param_updates, 12), Some(2));
        assert_eq!(
            octet_update(&result.param_updates, 13),
            Some("Unexpected codec: 'szip'".to_string())
        );
        assert_eq!(int32_update(&result.param_updates, 11), None);
        assert!(Arc::ptr_eq(&result.output_arrays[0], &arr));
    }

    #[test]
    fn test_r8_61_decompress_reports_compressor_of_the_input_codec() {
        // C sets NDCodecCompressor on every decompress branch (:739/:747/:752/
        // :757) from the codec found on the input; the port never wrote it.
        let pool = NDArrayPool::new(1_000_000);
        let src = make_u8_array(16, 16);
        for (codec, ordinal) in [
            (compress_lz4(&src).unwrap(), 4),
            (compress_blosc(&src, &BloscConfig::default()).unwrap(), 3),
            (compress_bslz4(&src).unwrap(), 6),
            (compress_jpeg(&src, 90).expect("jpeg"), 1),
            (compress_zlib(&src, 6).unwrap(), 2),
            (compress_lz4hdf5(&src, 0).unwrap(), 5),
        ] {
            let proc = processor_with_params(CodecMode::Decompress);
            let result = proc.process_array(&Arc::new(codec), &pool);
            assert_eq!(
                int32_update(&result.param_updates, 11),
                Some(ordinal),
                "COMPRESSOR must report the input codec's C ordinal"
            );
            assert_eq!(
                int32_update(&result.param_updates, 12),
                Some(0),
                "a successful decompress is SUCCESS"
            );
        }
    }

    #[test]
    fn test_r8_61_compress_with_compressor_none_is_success_passthrough() {
        // C :671 gates the already-compressed check on `algo`, and :680-683 maps
        // `case NDCODEC_NONE: default:` to `result = pArray` — a COMPRESSOR=None
        // compress plugin is a SUCCESS pass-through, not a codec failure. The
        // port's catch-all `Compress { .. } => None` sent it to the error branch.
        let pool = NDArrayPool::new(1_000_000);
        let arr = make_u8_array(8, 8);
        let proc = processor_with_params(CodecMode::Compress {
            codec: CodecName::None,
            quality: 85,
        });
        let arr = Arc::new(arr);
        let result = proc.process_array(&arr, &pool);

        assert_eq!(int32_update(&result.param_updates, 12), Some(0));
        assert_eq!(octet_update(&result.param_updates, 13), Some(String::new()));
        assert_eq!(
            int32_update(&result.param_updates, 11),
            None,
            "compress mode must not overwrite the operator's COMPRESSOR selection"
        );
        assert!(
            Arc::ptr_eq(&result.output_arrays[0], &arr) && result.output_arrays.len() == 1,
            "the uncompressed input itself is passed through"
        );
    }

    #[test]
    fn test_r8_61_genuine_decompress_failure_still_reports_an_error() {
        // The pass-through paths must not swallow real failures: a truncated LZ4
        // payload still reports a non-zero CodecStatus + an error string, and
        // still republishes the input (C `finish:` block, :770-776).
        let pool = NDArrayPool::new(1_000_000);
        let arr = make_u8_array(16, 16);
        let mut corrupted = compress_lz4(&arr).unwrap();
        corrupted.data_mut().resize(3);
        let proc = processor_with_params(CodecMode::Decompress);
        let corrupted = Arc::new(corrupted);
        let result = proc.process_array(&corrupted, &pool);

        assert_ne!(
            int32_update(&result.param_updates, 12),
            Some(0),
            "a failed decompress must not report SUCCESS"
        );
        assert_eq!(
            octet_update(&result.param_updates, 13),
            Some("Failed to LZ4 decompress".to_string())
        );
        assert_eq!(int32_update(&result.param_updates, 11), Some(4));
        assert!(
            Arc::ptr_eq(&result.output_arrays[0], &corrupted) && result.output_arrays.len() == 1,
            "the input array is republished on failure"
        );
    }

    // ---- R8-63: the three-level CodecStatus contract ----

    #[test]
    fn test_r8_63_status_levels_match_c() {
        // C NDCodecStatus_t (NDPluginCodec.h:42-46): SUCCESS=0, WARNING=1,
        // ERROR=2. These are the values every CodecStatus PV client reads.
        assert_eq!(CodecStatus::Success.as_i32(), 0);
        assert_eq!(CodecStatus::Warning.as_i32(), 1);
        assert_eq!(CodecStatus::Error.as_i32(), 2);
    }

    #[test]
    fn test_r8_63_already_compressed_is_a_warning_not_success() {
        // C `NDPluginCodec.cpp:671-676` — compressing an already-compressed array is benign
        // but not silent: errorMessage "Array already compressed", codecStatus WARNING, and
        // the input passes through. The port reported SUCCESS with no error.
        let pool = NDArrayPool::new(1_000_000);
        let compressed = compress_lz4(&make_u8_array(16, 16)).unwrap();
        let proc = processor_with_params(CodecMode::Compress {
            codec: CodecName::Zlib,
            quality: 85,
        });
        let compressed = Arc::new(compressed);
        let result = proc.process_array(&compressed, &pool);

        assert_eq!(
            int32_update(&result.param_updates, 12),
            Some(CodecStatus::Warning.as_i32()),
            "already-compressed input must report WARNING(1)"
        );
        assert_eq!(
            octet_update(&result.param_updates, 13),
            Some("Array already compressed".to_string())
        );
        // The frame still flows on, still LZ4-compressed: the input itself.
        assert!(
            Arc::ptr_eq(&result.output_arrays[0], &compressed) && result.output_arrays.len() == 1
        );
    }

    #[test]
    fn test_r8_63_genuine_failures_are_error_not_warning() {
        // C `NDPluginCodec.cpp` reports ERROR(2) for real failures: a JPEG-unsupported input
        // (`:141`/`:167`/`:202`/`:252`) and a codec that fails to decode (`:279`, `:760`).
        // The port hardcoded 1 (WARNING) on every failure, making the two levels
        // indistinguishable.
        let pool = NDArrayPool::new(1_000_000);

        // Compress: UInt16 is not JPEG-encodable ("JPEG only supports 8-bit data").
        let wide = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::UInt16,
        );
        let proc = processor_with_params(CodecMode::Compress {
            codec: CodecName::JPEG,
            quality: 85,
        });
        let result = proc.process_array(&Arc::new(wide), &pool);
        assert_eq!(
            int32_update(&result.param_updates, 12),
            Some(CodecStatus::Error.as_i32()),
            "an unsupported JPEG input is an ERROR"
        );

        // Decompress: a truncated payload is a decoder failure.
        let mut corrupted = compress_lz4(&make_u8_array(16, 16)).unwrap();
        corrupted.data_mut().resize(3);
        let proc = processor_with_params(CodecMode::Decompress);
        let result = proc.process_array(&Arc::new(corrupted), &pool);
        assert_eq!(
            int32_update(&result.param_updates, 12),
            Some(CodecStatus::Error.as_i32()),
            "a failed decompress is an ERROR"
        );
    }

    #[test]
    fn test_r8_63_successful_and_passthrough_paths_report_success() {
        // The other two levels must stay at SUCCESS(0): a real compression, and the
        // pass-through exits (C `NDPluginCodec.cpp:659`, `:680-683`, `:732-735`).
        let pool = NDArrayPool::new(1_000_000);
        let arr = make_u8_array(16, 16);

        let proc = processor_with_params(CodecMode::Compress {
            codec: CodecName::LZ4,
            quality: 85,
        });
        let arr = Arc::new(arr);
        let compressed = proc.process_array(&arr, &pool);
        assert_eq!(
            int32_update(&compressed.param_updates, 12),
            Some(CodecStatus::Success.as_i32())
        );

        let proc = processor_with_params(CodecMode::Decompress);
        let passthrough = proc.process_array(&arr, &pool);
        assert_eq!(
            int32_update(&passthrough.param_updates, 12),
            Some(CodecStatus::Success.as_i32())
        );
    }

    #[test]
    fn test_processor_compression_ratio() {
        let pool = NDArrayPool::new(1_000_000);
        // Create highly compressible data (all zeros)
        let mut arr = NDArray::new(
            vec![NDDimension::new(128), NDDimension::new(128)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for x in v.iter_mut() {
                *x = 0;
            }
        }

        let proc = CodecProcessor::new(CodecMode::Compress {
            codec: CodecName::LZ4,
            quality: 0,
        });
        let _ = proc.process_array(&Arc::new(arr), &pool);
        let ratio = proc.compression_ratio();
        assert!(
            ratio > 2.0,
            "all-zeros 128x128 should compress at least 2x, got {}",
            ratio,
        );
    }

    #[test]
    fn test_processor_plugin_type() {
        let proc = CodecProcessor::new(CodecMode::Decompress);
        assert_eq!(proc.plugin_type(), "NDPluginCodec");
    }

    #[test]
    fn codec_output_comes_from_the_input_pool_and_is_reused() {
        // C's allocArray takes `input->pNDArrayPool` (NDPluginCodec.cpp:67).
        let pool = NDArrayPool::new(0);
        let mut src = pool
            .alloc(
                vec![NDDimension::new(16), NDDimension::new(16)],
                NDDataType::UInt8,
            )
            .unwrap();
        if let NDDataViewMut::U8(v) = src.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i % 7) as u8;
            }
        }

        let compressed = compress_lz4(&src).unwrap();
        assert_eq!(compressed.pool_id(), pool.id());
        assert_eq!(pool.num_alloc_buffers(), 2);
        let ptr = compressed.data().as_u8_slice().as_ptr();
        let len = compressed.data().as_u8_slice().len();
        drop(compressed);

        let again = compress_lz4(&src).unwrap();
        assert_eq!(again.data().as_u8_slice().as_ptr(), ptr);
        assert_eq!(again.data().as_u8_slice().len(), len);
        assert_eq!(pool.num_alloc_buffers(), 2);

        let restored = decompress_lz4(&again).unwrap();
        assert_eq!(restored.pool_id(), pool.id());
        assert_eq!(restored.data().as_u8_slice(), src.data().as_u8_slice());
        assert!(restored.codec.is_none());
    }

    /// Every byte-stream codec, compressed from a pooled 64x64 u16 frame.
    fn pooled_u16_frames() -> (Arc<NDArrayPool>, NDArray, Vec<NDArray>) {
        let pool = NDArrayPool::new(0);
        let mut src = pool
            .alloc(
                vec![NDDimension::new(64), NDDimension::new(64)],
                NDDataType::UInt16,
            )
            .unwrap();
        if let NDDataViewMut::U16(v) = src.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i * 37 % 1000) as u16;
            }
        }
        let compressed = vec![
            compress_lz4(&src).unwrap(),
            compress_zlib(&src, 6).unwrap(),
            compress_lz4hdf5(&src, 1024).unwrap(),
            compress_bslz4(&src).unwrap(),
            compress_blosc(&src, &BloscConfig::default()).unwrap(),
            compress_zstd(&src, 3).unwrap(),
            compress_bszstd(&src, 3).unwrap(),
        ];
        (pool, src, compressed)
    }

    fn decompress_any(array: &NDArray) -> Result<NDArray, CodecFailure> {
        match array.codec.as_ref().unwrap().name {
            CodecName::LZ4 => decompress_lz4(array),
            CodecName::Zlib => decompress_zlib(array),
            CodecName::LZ4HDF5 => decompress_lz4hdf5(array),
            CodecName::BSLZ4 => decompress_bslz4(array),
            CodecName::Blosc => decompress_blosc(array, 1),
            CodecName::Zstd => decompress_zstd(array),
            CodecName::BSZstd => decompress_bszstd(array),
            ref other => panic!("{other:?}"),
        }
    }

    /// The decoder writes into the pool's free buffer of another type, as C
    /// decodes into `allocArray(input)`, not into a buffer copied over it.
    #[test]
    fn a_decoder_writes_into_the_pool_buffer_it_reuses() {
        let (pool, src, compressed) = pooled_u16_frames();
        for c in &compressed {
            let mut stale = pool
                .alloc(vec![NDDimension::new(1024)], NDDataType::Float64)
                .unwrap();
            stale.data_mut().as_u8_slice_mut().fill(0xAB);
            let ptr = stale.data().as_u8_slice().as_ptr();
            drop(stale);

            let restored = decompress_any(c).unwrap();
            assert_eq!(restored.data().as_u8_slice().as_ptr(), ptr, "{:?}", c.codec);
            assert_eq!(restored.data().data_type(), NDDataType::UInt16);
            assert_eq!(restored.data().as_u8_slice(), src.data().as_u8_slice());
        }
    }

    /// An image longer than the input's dims fails, as C's decoders do on an
    /// output too small, and so does a shorter one, which C keeps.
    #[test]
    fn a_decoded_image_of_another_size_than_the_dims_fails() {
        let (_pool, src, compressed) = pooled_u16_frames();
        for c in &compressed {
            let name = &c.codec.as_ref().unwrap().name;
            let restored = decompress_any(c).unwrap();
            assert_eq!(restored.data().as_u8_slice(), src.data().as_u8_slice());

            let mut fewer = c.clone();
            fewer.dims = vec![NDDimension::new(64), NDDimension::new(32)];
            // BSLZ4 decodes the frames its dims ask for (C passes nElements).
            if *name != CodecName::BSLZ4 {
                assert!(decompress_any(&fewer).is_err(), "too long: {name:?}");
            }
            let mut more = c.clone();
            more.dims = vec![NDDimension::new(64), NDDimension::new(128)];
            assert!(decompress_any(&more).is_err(), "too short: {name:?}");
        }
    }

    /// The JPEG decoder writes into the pool's free buffer too, as C's
    /// `allocArray(input, NDUInt8)` (NDPluginCodec.cpp:291) under the input's
    /// dims: an image longer or shorter than them fails.
    #[test]
    fn the_jpeg_decoder_writes_into_the_input_dims_pool_buffer() {
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        use ad_core_rs::color::NDColorMode;

        for (dims, mode) in [
            (vec![64, 64], NDColorMode::Mono),
            (vec![3, 64, 64], NDColorMode::RGB1),
        ] {
            let sizes = |a: &NDArray| a.dims.iter().map(|d| d.size).collect::<Vec<_>>();
            let pool = NDArrayPool::new(0);
            let mut src = pool
                .alloc(
                    dims.iter().map(|&d| NDDimension::new(d)).collect(),
                    NDDataType::Int8,
                )
                .unwrap();
            src.attributes.add(NDAttribute::new_static(
                "ColorMode",
                "Color Mode",
                NDAttrSource::Driver,
                NDAttrValue::Int32(mode as i32),
            ));
            for (i, b) in src.data_mut().as_u8_slice_mut().iter_mut().enumerate() {
                *b = (i / 64 * 3) as u8;
            }
            let compressed = compress_jpeg(&src, 90).unwrap();
            let n = src.data().as_u8_slice().len();

            let mut stale = pool
                .alloc(vec![NDDimension::new(n / 8)], NDDataType::Float64)
                .unwrap();
            stale.data_mut().as_u8_slice_mut().fill(0xAB);
            let ptr = stale.data().as_u8_slice().as_ptr();
            drop(stale);
            let out = decompress_jpeg(&compressed).unwrap();
            assert_eq!(out.data().as_u8_slice().as_ptr(), ptr, "{mode:?}");
            assert_eq!(out.data().data_type(), NDDataType::UInt8);
            assert_eq!((sizes(&out), out.data().len()), (dims.clone(), n));

            let last = dims.len() - 1;
            let mut fewer = compressed.clone();
            fewer.dims[last] = NDDimension::new(32);
            assert!(decompress_jpeg(&fewer).is_err(), "too long: {mode:?}");
            let mut more = compressed.clone();
            more.dims[last] = NDDimension::new(128);
            assert!(decompress_jpeg(&more).is_err(), "too short: {mode:?}");
        }
    }

    /// A pooled 64x64 frame of `data_type`: a ramp, or LCG noise no codec
    /// shrinks.
    fn pooled_frame(
        pool: &Arc<NDArrayPool>,
        data_type: NDDataType,
        incompressible: bool,
    ) -> NDArray {
        let mut a = pool
            .alloc(vec![NDDimension::new(64), NDDimension::new(64)], data_type)
            .unwrap();
        let mut s = 12345u32;
        for (i, b) in a.data_mut().as_u8_slice_mut().iter_mut().enumerate() {
            s = s.wrapping_mul(1664525).wrapping_add(1013904223);
            *b = if incompressible {
                (s >> 24) as u8
            } else {
                (i / 64) as u8
            };
        }
        a
    }

    /// The bytes an encoder charges its pool are C's `allocArray` size
    /// (NDPluginCodec.cpp:363-364, 466, 563-564, 635-637, 708, 246), or the
    /// payload's where C writes past that or stores the data raw instead, or
    /// lz4_flex's room where that is more.
    #[test]
    fn an_encoder_charges_the_pool_cs_allocation() {
        let lz4_bound = |n: usize| n + n / 255 + 16;
        for incompressible in [false, true] {
            let charge = |data_type, encode: &dyn Fn(&NDArray) -> NDArray| {
                let pool = NDArrayPool::new(0);
                let src = pooled_frame(&pool, data_type, incompressible);
                let before = pool.allocated_bytes();
                let out = encode(&src);
                ((pool.allocated_bytes() - before) as usize, out.data().len())
            };
            let n = 64 * 64 * 2;
            let u16 = NDDataType::UInt16;

            let (charged, _) = charge(u16, &|a| compress_lz4(a).unwrap());
            assert_eq!(charged, lz4_bound(n).max(get_maximum_output_size(n)));
            let (charged, _) = charge(u16, &|a| compress_zlib(a, 6).unwrap());
            assert_eq!(charged, n + (n >> 12) + (n >> 14) + (n >> 25) + 13);
            let (charged, _) = charge(u16, &|a| compress_lz4hdf5(a, 1024).unwrap());
            let in_place = 12 + 8 * 4 + 7 * 1024 + get_maximum_output_size(1024);
            assert_eq!(charged, (lz4_bound(n) + 12 + n / 1024 * 4).max(in_place));
            let (charged, len) = charge(u16, &|a| compress_bslz4(a).unwrap());
            assert_eq!(charged, n.max(len));
            assert_eq!(len > n, incompressible);
            let (charged, len) = charge(u16, &|a| {
                compress_blosc(a, &BloscConfig::default()).unwrap()
            });
            assert_eq!(charged, n + 16);
            assert!(len <= n + 16);
            let (charged, len) = charge(NDDataType::UInt8, &|a| compress_jpeg(a, 90).unwrap());
            assert_eq!(charged, len);
            for encode in [compress_zstd, compress_bszstd] {
                let (charged, len) = charge(u16, &|a| encode(a, 3).unwrap());
                assert_eq!(charged, len);
            }
        }
    }

    /// LZ4HDF5 holds the room lz4_flex needs to compress every block in place,
    /// past C's bound, with every block stored raw: one block, a full last
    /// block, and a short last block, where the last full block sets it.
    #[test]
    fn lz4hdf5_holds_room_to_compress_every_block_in_place() {
        for (block, room) in [(4096, 4541), (1024, 4246), (1023, 4242)] {
            let pool = NDArrayPool::new(0);
            let src = pooled_frame(&pool, NDDataType::UInt8, true);
            assert_eq!(src.data().len(), 4096);
            let before = pool.allocated_bytes();
            let out = compress_lz4hdf5(&src, block).unwrap();
            assert_eq!((pool.allocated_bytes() - before) as usize, room, "{block}");
            assert_eq!(
                decompress_lz4hdf5(&out).unwrap().data().as_u8_slice(),
                src.data().as_u8_slice()
            );
        }
    }

    /// The in-place encoders write the bytes of the buffered ones they
    /// replaced.
    #[test]
    fn an_in_place_encoder_writes_the_buffered_encoders_bytes() {
        let lz4hdf5 = |raw: &[u8], block: usize| {
            let mut out = (raw.len() as u64).to_be_bytes().to_vec();
            out.extend_from_slice(&(block as u32).to_be_bytes());
            for b in raw.chunks(block) {
                let c = compress(b);
                let payload: &[u8] = if c.len() < b.len() { &c } else { b };
                out.extend_from_slice(&(payload.len() as u32).to_be_bytes());
                out.extend_from_slice(payload);
            }
            out
        };
        let pool = NDArrayPool::new(0);
        for incompressible in [false, true] {
            let src = pooled_frame(&pool, NDDataType::UInt16, incompressible);
            let raw = src.data().as_u8_slice();
            assert_eq!(
                compress_lz4(&src).unwrap().data().as_u8_slice(),
                compress(raw)
            );
            for level in [0, 1, 6, 9] {
                let mut z =
                    flate2::write::ZlibEncoder::new(Vec::new(), Compression::new(level as u32));
                std::io::Write::write_all(&mut z, raw).unwrap();
                assert_eq!(
                    compress_zlib(&src, level).unwrap().data().as_u8_slice(),
                    z.finish().unwrap()
                );
            }
            for block in [1024, raw.len()] {
                assert_eq!(
                    compress_lz4hdf5(&src, block).unwrap().data().as_u8_slice(),
                    lz4hdf5(raw, block)
                );
            }
        }
    }

    #[test]
    fn a_heap_input_gets_a_throwaway_pool() {
        let src = make_u8_array(8, 8);
        let compressed = compress_lz4(&src).unwrap();
        // The pool lived only for the call; the buffer is plainly freed on drop.
        assert_eq!(compressed.pool_id(), 0);
        assert_eq!(
            decompress_lz4(&compressed).unwrap().data().as_u8_slice(),
            src.data().as_u8_slice()
        );
    }
}
