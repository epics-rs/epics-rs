//! The SIMD level the DBR array byte swap dispatches on, detected once per
//! process, and the swap's kernels.
//!
//! A big-endian wire element is its native bytes reversed on a
//! little-endian host. The x86-64 baseline has no byte shuffle, so the
//! plain loop the compiler vectorises for it swaps through SSE2
//! unpack/shuffle chains; these kernels take `pshufb`/`vpshufb` where the
//! CPU has it, and `rev` on NEON.

use std::mem::MaybeUninit;
use std::sync::OnceLock;

use fearless_simd::{Level, Simd, prelude::*};
use fearless_simd_macros::simd;

use crate::types::{BeElem, read_be_into, write_be_body};

/// The detected level, once per process.
pub(crate) fn level() -> Level {
    static LEVEL: OnceLock<Level> = OnceLock::new();
    *LEVEL.get_or_init(Level::new)
}

/// A DBR element's native-width vector, and the unsigned lanes of its width
/// that carry the swap.
pub(crate) trait Lanes: Copy {
    type Vec<S: Simd>: SimdBase<S, Element = Self, ByteVector = S::u8s>;
    type Bits<S: Simd>: SimdInt<S, ByteVector = S::u8s>;
}

macro_rules! lanes {
    ($($t:ty => $vec:ident, $bits:ident);*) => {$(
        impl Lanes for $t {
            type Vec<S: Simd> = S::$vec;
            type Bits<S: Simd> = S::$bits;
        }
    )*};
}

lanes!(
    i16 => i16s, u16s; u16 => u16s, u16s;
    i32 => i32s, u32s; u32 => u32s, u32s; f32 => f32s, u32s;
    i64 => i64s, u64s; u64 => u64s, u64s; f64 => f64s, u64s
);

/// `dst[i] = T::from_be(src[i])`, every element written.
#[simd]
pub(crate) fn from_be<S: Simd, T: BeElem<N>, const N: usize>(
    simd: S,
    src: &[[u8; N]],
    dst: &mut [MaybeUninit<T>],
) {
    let ((src, src_tail), (dst, dst_tail)) = split_lanes::<S, T, _, _>(src, dst);
    for (s, d) in src
        .chunks_exact(T::Vec::<S>::LEN)
        .zip(dst.chunks_exact_mut(T::Vec::<S>::LEN))
    {
        let bits: T::Bits<S> = S::u8s::from_slice(simd, s.as_flattened()).bitcast();
        d.write_copy_of_slice(T::Vec::<S>::from_bytes(bits.swap_bytes().to_bytes()).as_slice());
    }
    read_be_into(src_tail, dst_tail);
}

/// `dst[i] = src[i].to_be()`.
#[simd]
pub(crate) fn to_be<S: Simd, T: BeElem<N>, const N: usize>(
    simd: S,
    src: &[T],
    dst: &mut [[u8; N]],
) {
    let ((src, src_tail), (dst, dst_tail)) = split_lanes::<S, T, _, _>(src, dst);
    for (s, d) in src
        .chunks_exact(T::Vec::<S>::LEN)
        .zip(dst.chunks_exact_mut(T::Vec::<S>::LEN))
    {
        let bits: T::Bits<S> = T::Vec::<S>::from_slice(simd, s).bitcast();
        bits.swap_bytes()
            .to_bytes()
            .store_slice(d.as_flattened_mut());
    }
    write_be_body(dst_tail, src_tail, T::to_be);
}

/// Both slices cut at the last whole vector they share. The kernels zip the
/// cut chunks by value: a zip of `&mut ChunksExact` is not
/// `TrustedRandomAccess`, so it checks both ends every step and does not
/// unroll.
#[inline(always)]
fn split_lanes<'s, 'd, S: Simd, T: Lanes, A, B>(
    src: &'s [A],
    dst: &'d mut [B],
) -> ((&'s [A], &'s [A]), (&'d mut [B], &'d mut [B])) {
    let whole = src.len().min(dst.len()) / T::Vec::<S>::LEN * T::Vec::<S>::LEN;
    (src.split_at(whole), dst.split_at_mut(whole))
}

/// Every level this machine can run, so a kernel is checked on each
/// lowering and not only on the one [`level`] picks.
#[cfg(test)]
pub(crate) fn levels() -> Vec<Level> {
    let top = level();
    #[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
    let lowered = [
        top.as_avx2().map(Level::Avx2),
        top.as_sse4_2().map(Level::Sse4_2),
        top.as_sse2().map(Level::Sse2),
    ];
    #[cfg(not(any(target_arch = "x86", target_arch = "x86_64")))]
    let lowered: [Option<Level>; 0] = [];
    [Some(top), Some(Level::baseline())]
        .into_iter()
        .chain(lowered)
        .flatten()
        .collect()
}
