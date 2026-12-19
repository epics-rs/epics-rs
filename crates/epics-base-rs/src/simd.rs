//! The byte-reversing copy that turns array elements from one byte order
//! into the other, CA's big-endian wire and PVA's opposite-endian peer
//! alike.
//!
//! With the `simd` feature on a little-endian host it runs `#[simd]`
//! kernels on one process-wide fearless_simd level: `pshufb`/`vpshufb` on
//! x86, `rev` on NEON. The x86-64 baseline has no byte shuffle, so the plain
//! loop it otherwise runs swaps through SSE2 unpack/shuffle chains.

use std::mem::MaybeUninit;

mod sealed {
    /// Only `simd` can make one, so a crate that names `T: Pod` cannot call
    /// [`Sealed::bytes`] through that bound.
    pub struct Token(pub(super) ());

    pub trait Sealed: Copy {
        fn bytes(s: &[Self], _: Token) -> &[u8];
    }
}

/// A primitive array element: no padding, and every bit pattern a value.
pub trait Pod: Copy + sealed::Sealed {}

macro_rules! pod {
    ($($t:ty),*) => {$(
        impl sealed::Sealed for $t {
            #[inline]
            fn bytes(s: &[Self], _: sealed::Token) -> &[u8] {
                bytemuck::cast_slice(s)
            }
        }
        impl Pod for $t {}
    )*};
}

/// `s` as the bytes it holds, in host order.
pub fn pod_bytes<T: Pod>(s: &[T]) -> &[u8] {
    T::bytes(s, sealed::Token(()))
}

/// Copies `src` into `dst` byte for byte, in host order, so wire bytes go
/// into typed slots and typed values into byte slots; every byte of `dst`
/// is written.
///
/// # Panics
///
/// If `src` and `dst` differ in byte length.
pub fn copy_native<A: Pod, B: Pod>(src: &[A], dst: &mut [MaybeUninit<B>]) {
    copy_same::<1, A, B>(src, dst);
}

pod!(u8, i8, u16, i16, u32, i32, u64, i64, f32, f64);

/// Copies `src` into `dst` with the bytes of every `N`-byte element
/// reversed, `N` being 2, 4 or 8. Both sides are taken as bytes, so wire
/// bytes go into typed slots and typed values into byte slots; every byte
/// of `dst` is written.
///
/// # Panics
///
/// If `src` and `dst` differ in byte length, or that length is not a
/// multiple of `N`.
pub fn copy_byte_reversed<const N: usize, A: Pod, B: Pod>(src: &[A], dst: &mut [MaybeUninit<B>]) {
    const { assert!(N == 2 || N == 4 || N == 8) };
    let (src, dst) = byte_regions::<N, A, B>(src, dst);
    let src = src.as_chunks::<N>().0;
    let dst = dst.as_chunks_mut::<N>().0;
    #[cfg(all(feature = "simd", target_endian = "little"))]
    kernels::dispatch(kernels::level(), src, dst);
    #[cfg(not(all(feature = "simd", target_endian = "little")))]
    plain(src, dst);
}

/// Copies big-endian `N`-byte elements into native order, or native into
/// big-endian: reversed on a little-endian host, as they are on a
/// big-endian one.
pub(crate) fn copy_be<const N: usize, A: Pod, B: Pod>(src: &[A], dst: &mut [MaybeUninit<B>]) {
    if cfg!(target_endian = "little") {
        copy_byte_reversed::<N, A, B>(src, dst);
    } else {
        copy_same::<N, A, B>(src, dst);
    }
}

/// `src` into `dst` byte for byte, checked as [`byte_regions`] checks.
fn copy_same<const N: usize, A: Pod, B: Pod>(src: &[A], dst: &mut [MaybeUninit<B>]) {
    let (src, dst) = byte_regions::<N, A, B>(src, dst);
    dst.write_copy_of_slice(src);
}

/// `src` and `dst` as bytes, checked to be one whole number of `N`-byte
/// elements long.
fn byte_regions<'s, 'd, const N: usize, A: Pod, B: Pod>(
    src: &'s [A],
    dst: &'d mut [MaybeUninit<B>],
) -> (&'s [u8], &'d mut [MaybeUninit<u8>]) {
    let src = A::bytes(src, sealed::Token(()));
    // SAFETY: the bytes stay `MaybeUninit`, so nothing uninitialized is
    // read, and any bytes written make a valid `B`.
    let dst = unsafe {
        std::slice::from_raw_parts_mut(
            dst.as_mut_ptr().cast::<MaybeUninit<u8>>(),
            std::mem::size_of_val(dst),
        )
    };
    assert!(
        src.len() == dst.len() && src.len().is_multiple_of(N),
        "byte copy: {} bytes into {}, {N}-byte elements",
        src.len(),
        dst.len()
    );
    (src, dst)
}

#[inline(always)]
fn plain<const N: usize>(src: &[[u8; N]], dst: &mut [[MaybeUninit<u8>; N]]) {
    for (s, d) in src.iter().zip(dst) {
        let mut b = *s;
        b.reverse();
        *d = b.map(MaybeUninit::new);
    }
}

#[cfg(all(feature = "simd", target_endian = "little"))]
mod kernels {
    use std::mem::MaybeUninit;
    use std::sync::OnceLock;

    use fearless_simd::{Level, Simd, prelude::*};
    use fearless_simd_macros::simd;

    /// The detected level, once per process.
    pub(super) fn level() -> Level {
        static LEVEL: OnceLock<Level> = OnceLock::new();
        *LEVEL.get_or_init(Level::new)
    }

    /// The unsigned lanes one element fills.
    trait Lanes {
        type Bits<S: Simd>: SimdInt<S, ByteVector = S::u8s>;
    }

    impl Lanes for u16 {
        type Bits<S: Simd> = S::u16s;
    }

    impl Lanes for u32 {
        type Bits<S: Simd> = S::u32s;
    }

    impl Lanes for u64 {
        type Bits<S: Simd> = S::u64s;
    }

    pub(super) fn dispatch<const N: usize>(
        level: Level,
        src: &[[u8; N]],
        dst: &mut [[MaybeUninit<u8>; N]],
    ) {
        match N {
            2 => fearless_simd::dispatch!(level, s => reverse::<_, u16, N>(s, src, dst)),
            4 => fearless_simd::dispatch!(level, s => reverse::<_, u32, N>(s, src, dst)),
            _ => fearless_simd::dispatch!(level, s => reverse::<_, u64, N>(s, src, dst)),
        }
    }

    /// The slices are cut at the last whole vector before the loop and the
    /// chunks zipped by value: a zip of `&mut ChunksExact` is not
    /// `TrustedRandomAccess`, so it checks both ends every step and does not
    /// unroll.
    #[simd]
    fn reverse<S: Simd, W: Lanes, const N: usize>(
        simd: S,
        src: &[[u8; N]],
        dst: &mut [[MaybeUninit<u8>; N]],
    ) {
        let lanes = S::u8s::LEN / N;
        let whole = src.len().min(dst.len()) / lanes * lanes;
        let (src, src_tail) = src.split_at(whole);
        let (dst, dst_tail) = dst.split_at_mut(whole);
        for (s, d) in src.chunks_exact(lanes).zip(dst.chunks_exact_mut(lanes)) {
            let bits: W::Bits<S> = S::u8s::from_slice(simd, s.as_flattened()).bitcast();
            d.as_flattened_mut()
                .write_copy_of_slice(bits.swap_bytes().to_bytes().as_slice());
        }
        super::plain(src_tail, dst_tail);
    }

    /// Every level this machine can run, so a kernel is checked on each
    /// lowering and not only on the one [`level`] picks.
    #[cfg(test)]
    pub(super) fn levels() -> Vec<Level> {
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
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Pseudo-random bytes, so float elements include NaN payloads and
    /// subnormals.
    fn noise(len: usize) -> Vec<u8> {
        let mut seed = 0x9E37_79B9_7F4A_7C15u64;
        (0..len)
            .map(|_| {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                seed as u8
            })
            .collect()
    }

    fn reversed<const N: usize>(wire: &[u8]) -> Vec<u8> {
        wire.as_chunks::<N>()
            .0
            .iter()
            .flat_map(|c| c.iter().rev().copied())
            .collect()
    }

    /// Every buffer here starts initialized, and `copy_byte_reversed` writes
    /// only initialized bytes.
    fn init<T: Copy>(v: &[MaybeUninit<T>]) -> Vec<T> {
        // SAFETY: see above.
        v.iter().map(|b| unsafe { b.assume_init() }).collect()
    }

    /// Bytes through `copy`, then back: the first pass reverses every
    /// element, the second restores the input byte for byte.
    fn round_trip<const N: usize>(
        wire: &[u8],
        copy: impl Fn(&[u8], &mut [MaybeUninit<u8>]),
        at: &str,
    ) {
        let mut once = vec![MaybeUninit::new(0xA5u8); wire.len()];
        copy(wire, &mut once);
        let once = init(&once);
        assert_eq!(
            once,
            reversed::<N>(wire),
            "{N}-byte elements reversed, {at}"
        );
        let mut twice = vec![MaybeUninit::new(0x5Au8); wire.len()];
        copy(&once, &mut twice);
        assert_eq!(init(&twice), wire, "{N}-byte elements round trip, {at}");
    }

    const COUNTS: [usize; 15] = [0, 1, 2, 3, 5, 7, 15, 17, 31, 33, 63, 65, 129, 1001, 4099];

    /// Every width reverses and round-trips byte for byte, whatever the
    /// count and alignment: through the public entry point, which runs the
    /// level the process picked with `simd` and the plain loop without it.
    #[test]
    fn every_width_round_trips_byte_exact() {
        let noise = noise(4099 * 8 + 8);
        for count in COUNTS {
            for offset in [0, 1, 3] {
                let wire = |n: usize| &noise[offset..offset + count * n];
                round_trip::<2>(wire(2), copy_byte_reversed::<2, u8, u8>, "entry point");
                round_trip::<4>(wire(4), copy_byte_reversed::<4, u8, u8>, "entry point");
                round_trip::<8>(wire(8), copy_byte_reversed::<8, u8, u8>, "entry point");
            }
        }
    }

    /// The same through the plain loop, which runs without `simd` and on a
    /// big-endian host. A test build cannot turn `simd` off: the
    /// epics-ca-rs dev-dependency enables the default features.
    #[test]
    fn plain_loop_round_trips_byte_exact() {
        fn plain_n<const N: usize>(src: &[u8], dst: &mut [MaybeUninit<u8>]) {
            plain::<N>(src.as_chunks().0, dst.as_chunks_mut().0)
        }
        let noise = noise(4099 * 8 + 8);
        for count in COUNTS {
            for offset in [0, 1, 3] {
                let wire = |n: usize| &noise[offset..offset + count * n];
                round_trip::<2>(wire(2), plain_n::<2>, "plain loop");
                round_trip::<4>(wire(4), plain_n::<4>, "plain loop");
                round_trip::<8>(wire(8), plain_n::<8>, "plain loop");
            }
        }
    }

    /// The same on every kernel level this machine runs, the scalar
    /// fallback among them.
    #[cfg(all(feature = "simd", target_endian = "little"))]
    #[test]
    fn every_kernel_level_round_trips_byte_exact() {
        fn on<const N: usize>(
            level: fearless_simd::Level,
        ) -> impl Fn(&[u8], &mut [MaybeUninit<u8>]) {
            move |src, dst| kernels::dispatch::<N>(level, src.as_chunks().0, dst.as_chunks_mut().0)
        }
        let noise = noise(4099 * 8 + 8);
        for level in kernels::levels() {
            let at = format!("{level:?}");
            for count in COUNTS {
                for offset in [0, 1, 3] {
                    let wire = |n: usize| &noise[offset..offset + count * n];
                    round_trip::<2>(wire(2), on::<2>(level), &at);
                    round_trip::<4>(wire(4), on::<4>(level), &at);
                    round_trip::<8>(wire(8), on::<8>(level), &at);
                }
            }
        }
    }

    /// Typed values into byte slots and back again agree with
    /// `to_be_bytes`/`from_be_bytes` on this host's opposite order.
    #[test]
    fn typed_and_byte_sides_meet() {
        let values = [1.5f64, -0.0, f64::MIN_POSITIVE, f64::NAN, 1e300];
        let mut wire = vec![MaybeUninit::new(0u8); values.len() * 8];
        copy_byte_reversed::<8, f64, u8>(&values, &mut wire);
        let wire = init(&wire);
        let native: Vec<u8> = values.iter().flat_map(|v| v.to_ne_bytes()).collect();
        assert_eq!(wire, reversed::<8>(&native));
        let mut back = vec![MaybeUninit::new(0f64); values.len()];
        copy_byte_reversed::<8, u8, f64>(&wire, &mut back);
        let back: Vec<u64> = init(&back).iter().map(|v| v.to_bits()).collect();
        let want: Vec<u64> = values.iter().map(|v| v.to_bits()).collect();
        assert_eq!(back, want);
    }

    #[test]
    #[should_panic(expected = "byte copy: ")]
    fn unequal_lengths_panic() {
        copy_byte_reversed::<4, u8, u32>(&[0; 8], &mut [MaybeUninit::new(0); 1]);
    }
}
