use asyn_rs::port::InterfaceMask;
use std::sync::Arc;

use crate::par_util;
use parking_lot::Mutex;

use ad_core_rs::color::{self, NDBayerPattern, NDColorMode};
use ad_core_rs::error::{ADError, ADResult};
use ad_core_rs::ndarray::{NDArray, NDDataView, NDDataViewMut};
use ad_core_rs::ndarray_pool::NDArrayPool;
use ad_core_rs::plugin::runtime::{NDPluginProcess, ProcessResult};
#[cfg(feature = "simd")]
use ad_core_rs::simd::LaneVec;

/// Without lanes [`demosaic_planes`] takes any element type.
#[cfg(not(feature = "simd"))]
trait LaneVec: Copy {}
#[cfg(not(feature = "simd"))]
impl<T: Copy> LaneVec for T {}

/// Bayer demosaic by bilinear interpolation, in the element type, straight
/// into the one output of the layout `target` C allocates: Mono, RGB1, RGB2
/// or RGB3 (NDPluginColorConvert.cpp:192-235). `None` for any other target.
///
/// C runs `convertColor<epicsType>` on the pixels themselves, every data
/// type (`:580-610`), and interpolates in `unsigned int`
/// (NDPluginColorConvert.cpp:262-289): a neighbour sum in the pixel's type
/// divided by 4 or 2, truncating. Only the pixels not touching a border are
/// interpolated (`:267`); a border pixel keeps its native channel and zero
/// in the other two. Mono is `(r + g + b) / 3` of those (`:291`). See
/// `BayerPixel` for values `unsigned int` cannot hold.
pub fn convert_bayer(
    pool: &NDArrayPool,
    src: &NDArray,
    pattern: NDBayerPattern,
    target: NDColorMode,
) -> ADResult<Option<NDArray>> {
    if src.dims.len() != 2 {
        return Ok(None);
    }
    let w = src.dims[0].size;
    let h = src.dims[1].size;

    // Which rows and columns hold the red pixels. C adds the pattern's low
    // bit to the row and its high bit to the column before testing both for
    // even (NDPluginColorConvert.cpp:244-246, 262): GBRG (1) puts red on the
    // odd rows, GRBG (2) on the odd columns, as their names read line by
    // line (NDArray.h:52-55). Odd dimension offsets flip the phase the same
    // way.
    let (mut r_row_even, mut r_col_even) = match pattern {
        NDBayerPattern::RGGB => (true, true),
        NDBayerPattern::GBRG => (false, true),
        NDBayerPattern::GRBG => (true, false),
        NDBayerPattern::BGGR => (false, false),
    };
    if src.dims[0].offset % 2 != 0 {
        r_col_even = !r_col_even;
    }
    if src.dims[1].offset % 2 != 0 {
        r_row_even = !r_row_even;
    }
    let phase = BayerPhase {
        r_row_even,
        r_col_even,
    };

    if target != NDColorMode::Mono && color::rgb_strides(target, w, h).is_none() {
        return Ok(None);
    }
    let dims = color::moved_dims(&src.dims, NDColorMode::Bayer, target);
    let mut arr = pool.alloc(dims, src.data().data_type())?;
    macro_rules! each_type {
        ($($v:ident),*) => {
            match (src.data().view(), arr.data_mut().view_mut()) {
                $((NDDataView::$v(v), NDDataViewMut::$v(out)) => {
                    demosaic(v, w, h, phase, target, out)
                })*
                _ => unreachable!("the output was allocated in the source type"),
            }
        };
    }
    each_type!(I8, U8, I16, U16, I32, U32, I64, U64, F32, F64);
    arr.unique_id = src.unique_id;
    arr.copy_time_stamps_from(src);
    arr.attributes = src.attributes.clone();
    Ok(Some(arr))
}

/// Where the red pixels of a frame lie, after the pattern and the offsets.
#[derive(Clone, Copy)]
struct BayerPhase {
    r_row_even: bool,
    r_col_even: bool,
}

/// A pixel type C's Bayer interpolation runs on. C sums the neighbours in the
/// pixel's own type, converts to `unsigned int` and divides there
/// (NDPluginColorConvert.cpp:261-291): for values that fit, every channel is
/// the floor of its sum over 1, 2, 4 or, for Mono, 3. That floor is what this
/// computes for every value, the sum in an `Acc` wide enough to hold it; C's
/// wrap of a negative or a too-large value through `unsigned int` is a C bug
/// not copied.
trait BayerPixel: Copy + Default + Send + Sync {
    /// The type the neighbour sums are taken in.
    type Acc: Copy + std::ops::Add<Output = Self::Acc>;
    fn acc(self) -> Self::Acc;
    /// `floor(sum / k)` as the pixel type.
    fn mean(sum: Self::Acc, k: u8) -> Self;
    /// The pixel's own channel, `(unsigned int)*pIn` (`:261-263`).
    fn own(self) -> Self;
    /// C's Bayer Mono value, `(r + g + b) / 3` (`:291`).
    fn mono(r: Self, g: Self, b: Self) -> Self;
    /// The interior pixels of an interior row on lanes, as many as fill
    /// whole vectors: see [`simd_kernels`]. Returns the pixels covered.
    #[cfg(feature = "simd")]
    #[inline(always)]
    fn interior_lanes<S: fearless_simd::Simd>(
        _simd: S,
        _above: &[Self],
        _row: &[Self],
        _below: &[Self],
        _even_row: bool,
        _first_even: bool,
        _out: &mut [Self],
    ) -> usize {
        0
    }
}

macro_rules! bayer_int {
    ($t:ty, $acc:ty) => {
        impl BayerPixel for $t {
            type Acc = $acc;
            #[inline(always)]
            fn acc(self) -> $acc {
                self as $acc
            }
            #[inline(always)]
            fn mean(sum: $acc, k: u8) -> Self {
                sum.div_euclid(k as $acc) as $t
            }
            #[inline(always)]
            fn own(self) -> Self {
                self
            }
            #[inline(always)]
            fn mono(r: Self, g: Self, b: Self) -> Self {
                Self::mean(r.acc() + g.acc() + b.acc(), 3)
            }
        }
    };
}
bayer_int!(i8, i32);
bayer_int!(i16, i32);
bayer_int!(i32, i64);
bayer_int!(u32, u64);
bayer_int!(i64, i128);
bayer_int!(u64, u128);

macro_rules! bayer_lanes {
    ($t:ty, $kernel:ident) => {
        impl BayerPixel for $t {
            type Acc = u32;
            #[inline(always)]
            fn acc(self) -> u32 {
                self as u32
            }
            #[inline(always)]
            fn mean(sum: u32, k: u8) -> Self {
                (sum / k as u32) as $t
            }
            #[inline(always)]
            fn own(self) -> Self {
                self
            }
            #[inline(always)]
            fn mono(r: Self, g: Self, b: Self) -> Self {
                Self::mean(r.acc() + g.acc() + b.acc(), 3)
            }
            #[cfg(feature = "simd")]
            #[inline(always)]
            fn interior_lanes<S: fearless_simd::Simd>(
                simd: S,
                above: &[Self],
                row: &[Self],
                below: &[Self],
                even_row: bool,
                first_even: bool,
                out: &mut [Self],
            ) -> usize {
                simd_kernels::$kernel(simd, above, row, below, even_row, first_even, out)
            }
        }
    };
}
bayer_lanes!(u8, demosaic_u8);
bayer_lanes!(u16, demosaic_u16);

macro_rules! bayer_float {
    ($t:ty) => {
        impl BayerPixel for $t {
            type Acc = $t;
            #[inline(always)]
            fn acc(self) -> $t {
                self
            }
            #[inline(always)]
            fn mean(sum: $t, k: u8) -> Self {
                (sum / k as $t).floor()
            }
            #[inline(always)]
            fn own(self) -> Self {
                self.floor()
            }
            #[inline(always)]
            fn mono(r: Self, g: Self, b: Self) -> Self {
                ((r as f64 + g as f64 + b as f64) / 3.0).floor() as $t
            }
        }
    };
}
bayer_float!(f32);
bayer_float!(f64);

/// [`demosaic_row`]'s interior loop on explicit vectors. One vector holds
/// one pixel per lane; its nine inputs are the loads of the three rows at
/// the lane offset and one to either side, summed on lanes twice as wide
/// (four 8-bit values fit 16 bits, four 16-bit values fit 32) with the
/// division as a shift, and the channels picked by a column-parity mask.
/// The three channel vectors then interleave into RGB1 with a byte swizzle
/// per channel and two selects per output vector.
#[cfg(feature = "simd")]
mod simd_kernels {
    use ad_core_rs::simd::{LaneVec, load_vecs, shuffle, split_tables};
    use fearless_simd::{Simd, prelude::*};
    use fearless_simd_macros::simd;

    /// [`super::demosaic_planes`] with the split on lanes, a vector of
    /// pixels per step. The lane tables take about a microsecond to build,
    /// so they are built once for all the rows.
    #[simd]
    pub(super) fn demosaic_planes<S: Simd, T: LaneVec>(
        simd: S,
        y0: usize,
        rows: &mut [[&mut [T]; 3]],
        scratch: &mut [T],
        fill: &dyn Fn(usize, &mut [T]),
    ) {
        let per = T::Vec::<S>::LEN;
        let t = split_tables::<S, 3>(simd, std::mem::size_of::<T>());
        for (k, planes) in rows.iter_mut().enumerate() {
            fill(y0 + k, scratch);
            let x = (planes.iter().map(|p| p.len()).min()).map_or(0, |x| x.min(scratch.len() / 3));
            let x0 = x / per * per;
            for ix in (0..x0).step_by(per) {
                let split = shuffle::<S, 3>(&t, load_vecs::<S, T, 3>(simd, &scratch[3 * ix..]));
                for (p, v) in planes.iter_mut().zip(split) {
                    T::Vec::<S>::from_bytes(v).store_slice(&mut p[ix..][..per]);
                }
            }
            super::split_rgb1_from(scratch, planes, x0);
        }
    }

    macro_rules! demosaic_kernel {
        ($t:ty, $vec:ident, $wide:ty, $wides:ident, $name:ident) => {
            #[simd]
            pub(super) fn $name<S: Simd>(
                simd: S,
                above: &[$t],
                row: &[$t],
                below: &[$t],
                even_row: bool,
                first_even: bool,
                out: &mut [$t],
            ) -> usize {
                let e = std::mem::size_of::<$t>();
                let n = S::$vec::LEN;
                let half = n / 2;
                let len = row.len() - 2;
                // Column parity of each lane, on the low and high wide halves.
                let parity = |off: usize| {
                    S::$wides::from_fn(simd, |k| (((k + off) % 2 == 0) == first_even) as $wide)
                        .simd_eq(S::$wides::splat(simd, 1))
                };
                let (even_lo, even_hi) = (parity(0), parity(half));
                // Output vector `j` of the three per pixel vector: byte `k` is
                // byte `q % e` of element `q / e` of the RGB1 run, so pixel
                // `p = q / e / 3` and channel `c = q / e % 3`.
                let index = |j: usize| {
                    S::u8s::from_fn(simd, |k| {
                        let q = j * n * e + k;
                        ((q / e / 3) * e + q % e) as u8
                    })
                };
                let channel = |j: usize, c: usize| {
                    S::$vec::from_fn(simd, |k| ((j * n + k) % 3 == c) as $t)
                        .simd_eq(S::$vec::splat(simd, 1))
                };
                let indices = [index(0), index(1), index(2)];
                let is_r = [channel(0, 0), channel(1, 0), channel(2, 0)];
                let is_g = [channel(0, 1), channel(1, 1), channel(2, 1)];

                let mut base = 0;
                while base + n <= len {
                    let load = |v: &[$t], off: usize| {
                        S::$vec::from_slice(simd, &v[base + off..base + off + n]).widen()
                    };
                    let (l, c, r) = (load(row, 0), load(row, 1), load(row, 2));
                    let (al, a, ar) = (load(above, 0), load(above, 1), load(above, 2));
                    let (bl, b, br) = (load(below, 0), load(below, 1), load(below, 2));
                    let mut rgb: [[S::$wides; 2]; 3] = [[S::$wides::splat(simd, 0); 2]; 3];
                    for (k, even) in [(0, even_lo), (1, even_hi)].into_iter() {
                        let v = |x: (S::$wides, S::$wides)| if k == 0 { x.0 } else { x.1 };
                        let (l, c, r) = (v(l), v(c), v(r));
                        let (al, a, ar) = (v(al), v(a), v(ar));
                        let (bl, b, br) = (v(bl), v(b), v(br));
                        // The four orthogonal and four diagonal neighbours,
                        // each over 4 (`:269-270`, `:274-275`); the two
                        // horizontal and the two vertical ones, each over 2
                        // (`:279-280`, `:284-285`).
                        let orthogonal = (l + r + a + b) >> 2;
                        let diagonal = (al + ar + bl + br) >> 2;
                        let horizontal = (l + r) >> 1;
                        let vertical = (a + b) >> 1;
                        let (rr, gg, bb) = if even_row {
                            (
                                even.select(c, horizontal),
                                even.select(orthogonal, c),
                                even.select(diagonal, vertical),
                            )
                        } else {
                            (
                                even.select(vertical, diagonal),
                                even.select(c, orthogonal),
                                even.select(horizontal, c),
                            )
                        };
                        rgb[0][k] = rr;
                        rgb[1][k] = gg;
                        rgb[2][k] = bb;
                    }
                    let narrow = |x: [S::$wides; 2]| x[0].narrow(x[1]);
                    let (r, g, b) = (narrow(rgb[0]), narrow(rgb[1]), narrow(rgb[2]));
                    let o = &mut out[base * 3..(base + n) * 3];
                    for j in 0..3 {
                        let v = is_r[j].select(
                            r.swizzle_dyn(indices[j]),
                            is_g[j].select(g.swizzle_dyn(indices[j]), b.swizzle_dyn(indices[j])),
                        );
                        v.store_slice(&mut o[j * n..(j + 1) * n]);
                    }
                    base += n;
                }
                base
            }
        };
    }

    demosaic_kernel!(u8, u8s, u16, u16s, demosaic_u8);
    demosaic_kernel!(u16, u16s, u32, u32s, demosaic_u16);
}

/// The frame of `src` (`w * h` pixels, zero-padded if shorter) into `out`
/// in the layout `target`, row by row across the thread pool when the frame
/// is large enough. A row demosaics as RGB1; any other layout takes it from
/// a row of scratch.
fn demosaic<T: BayerPixel + LaneVec>(
    src: &[T],
    w: usize,
    h: usize,
    phase: BayerPhase,
    target: NDColorMode,
    out: &mut [T],
) {
    let n = w * h;
    let padded: Vec<T>;
    let src = if src.len() >= n {
        &src[..n]
    } else {
        padded = src
            .iter()
            .copied()
            .chain(std::iter::repeat(T::default()))
            .take(n)
            .collect();
        &padded
    };
    if w == 0 {
        return;
    }
    let row = |y: usize, out_row: &mut [T]| demosaic_row(src, w, h, phase, y, out_row);
    // The three channel runs of each output row: RGB2 keeps them inside
    // the row, RGB3 in its three planes.
    let mut planes: Vec<[&mut [T]; 3]> = match target {
        NDColorMode::RGB1 => {
            return by_rows(out, w * 3, 1, n, |y0, rows| {
                for (k, o) in rows.chunks_mut(w * 3).enumerate() {
                    row(y0 + k, o);
                }
            });
        }
        NDColorMode::Mono => {
            return by_rows(out, w, 1, n, |y0, rows| {
                let mut scratch = vec![T::default(); w * 3];
                for (k, o) in rows.chunks_mut(w).enumerate() {
                    row(y0 + k, &mut scratch);
                    for (p, v) in scratch.as_chunks::<3>().0.iter().zip(o) {
                        *v = T::mono(p[0], p[1], p[2]);
                    }
                }
            });
        }
        NDColorMode::RGB2 => out
            .chunks_mut(w * 3)
            .map(|o| {
                let (r, gb) = o.split_at_mut(w);
                let (g, b) = gb.split_at_mut(w);
                [r, g, b]
            })
            .collect(),
        _ => {
            let (r, gb) = out.split_at_mut(n);
            let (g, b) = gb.split_at_mut(n);
            (r.chunks_mut(w).zip(g.chunks_mut(w)).zip(b.chunks_mut(w)))
                .map(|((r, g), b)| [r, g, b])
                .collect()
        }
    };
    // Sixteen rows a chunk, so the split's lane tables are built once per
    // chunk and not per row.
    by_rows(&mut planes, 1, 16, n, |y0, rows| {
        demosaic_planes(y0, rows, &mut vec![T::default(); w * 3], &row);
    });
}

/// `f(y0, rows)` over `out` cut in rows of `unit` elements, `y0` the first
/// row's index, across the pool in chunks of `chunk` rows when a frame of
/// `n` pixels is worth it.
fn by_rows<U: Send>(
    out: &mut [U],
    unit: usize,
    chunk: usize,
    n: usize,
    f: impl Fn(usize, &mut [U]) + Sync,
) {
    // At least 800 ps per pixel serially, u8 and u16 alike; the split
    // measured faster from 30 us at every frame gap (u16 200x200 0.74x
    // serial back-to-back, 0.97x 10 ms apart), but not at 128x128 10 ms
    // apart (1.12x), where it ends before a sleeping worker wakes.
    let split = par_util::Split::new(out.len(), unit, unit * chunk);
    if par_util::pool_wins(n, 800, 30, split.chunks()) {
        par_util::for_each_chunk_mut(out, split, |at, rows| f(at / unit, rows));
    } else {
        f(0, out);
    }
}

/// Rows `y0..` of the frame, each demosaiced by `fill` into `scratch` as
/// RGB1 and split into its three planes in `rows`.
fn demosaic_planes<T: LaneVec>(
    y0: usize,
    rows: &mut [[&mut [T]; 3]],
    scratch: &mut [T],
    fill: &dyn Fn(usize, &mut [T]),
) {
    #[cfg(feature = "simd")]
    fearless_simd::dispatch!(ad_core_rs::simd::level(), s => simd_kernels::demosaic_planes(s, y0, &mut *rows, &mut *scratch, fill));
    #[cfg(not(feature = "simd"))]
    for (k, planes) in rows.iter_mut().enumerate() {
        fill(y0 + k, scratch);
        split_rgb1_from(scratch, planes, 0);
    }
}

/// The RGB1 pixels of `v` from pixel `x0` on into the planes, as many as
/// they hold.
fn split_rgb1_from<T: Copy>(v: &[T], [r, g, b]: &mut [&mut [T]; 3], x0: usize) {
    let px = v.as_chunks::<3>().0[x0..].iter();
    for (((p, r), g), b) in px.zip(&mut r[x0..]).zip(&mut g[x0..]).zip(&mut b[x0..]) {
        (*r, *g, *b) = (p[0], p[1], p[2]);
    }
}

/// Row `y` of the RGB1 output — C's per-pixel arithmetic
/// (NDPluginColorConvert.cpp:262-289) with the row above and below in hand.
///
/// The interior of an interior row runs as one straight loop: every pixel
/// takes the four means from the shifted views of the three rows and picks
/// its channels by column parity, so the loop carries no branch and the
/// compiler keeps it on vectors. The border pixels, which copy their own
/// channel and zero the other two, and every pixel of a border row go
/// through [`demosaic_pixel`].
fn demosaic_row<T: BayerPixel>(
    src: &[T],
    w: usize,
    h: usize,
    phase: BayerPhase,
    y: usize,
    out_row: &mut [T],
) {
    let row = &src[y * w..(y + 1) * w];
    let even_row = (y % 2 == 0) == phase.r_row_even;
    let interior_y = y > 0 && y + 1 < h;
    if !interior_y || w < 3 {
        for (x, px) in out_row.as_chunks_mut::<3>().0.iter_mut().enumerate() {
            let even_col = (x % 2 == 0) == phase.r_col_even;
            demosaic_pixel(row[x], even_row, even_col, px);
        }
        return;
    }
    let above = &src[(y - 1) * w..y * w];
    let below = &src[(y + 1) * w..(y + 2) * w];
    for x in [0, w - 1] {
        let even_col = (x % 2 == 0) == phase.r_col_even;
        demosaic_pixel(row[x], even_row, even_col, &mut out_row[x * 3..x * 3 + 3]);
    }
    // Interior x in 1..w-1: index i = x - 1 into the three shifted views.
    let n = w - 2;
    let (l, c, r) = (&row[..n], &row[1..n + 1], &row[2..n + 2]);
    let (al, a, ar) = (&above[..n], &above[1..n + 1], &above[2..n + 2]);
    let (bl, b, br) = (&below[..n], &below[1..n + 1], &below[2..n + 2]);
    // Whether x = 1, the first interior column, is an even column.
    let first_even = !phase.r_col_even;
    let out = &mut out_row[3..3 * (w - 1)];
    #[cfg(feature = "simd")]
    let done = fearless_simd::dispatch!(ad_core_rs::simd::level(), s => T::interior_lanes(s, above, row, below, even_row, first_even, out));
    #[cfg(not(feature = "simd"))]
    let done = 0;
    let out = &mut out[done * 3..];
    for (i, px) in out.as_chunks_mut::<3>().0.iter_mut().enumerate() {
        let i = i + done;
        let even_col = (i % 2 == 0) == first_even;
        let val = c[i].own();
        let (l, r, a, b) = (l[i].acc(), r[i].acc(), a[i].acc(), b[i].acc());
        // The four orthogonal and four diagonal neighbours, each over 4
        // (`:269-270`, `:274-275`); the two horizontal and the two vertical
        // ones, each over 2 (`:279-280`, `:284-285`). Summed in C's order.
        let orthogonal = T::mean(a + l + r + b, 4);
        let diagonal = T::mean(al[i].acc() + ar[i].acc() + bl[i].acc() + br[i].acc(), 4);
        let horizontal = T::mean(l + r, 2);
        let vertical = T::mean(a + b, 2);
        let (r, g, b) = if even_row {
            if even_col {
                (val, orthogonal, diagonal)
            } else {
                // Green next to red.
                (horizontal, val, vertical)
            }
        } else if even_col {
            // Green next to blue.
            (vertical, val, horizontal)
        } else {
            (diagonal, orthogonal, val)
        };
        px[0] = r;
        px[1] = g;
        px[2] = b;
    }
}

/// A pixel that is not interpolated: its own channel, zero in the others
/// (NDPluginColorConvert.cpp:267 falls through with the zeroed output).
#[inline(always)]
fn demosaic_pixel<T: BayerPixel>(val: T, even_row: bool, even_col: bool, px: &mut [T]) {
    let zero = T::default();
    let channel = match (even_row, even_col) {
        (true, true) => 0,
        (true, false) | (false, true) => 1,
        (false, false) => 2,
    };
    px[0] = zero;
    px[1] = zero;
    px[2] = zero;
    px[channel] = val.own();
}

/// Rainbow false-color lookup table (`falseColor == 1`), 256 RGB entries.
///
/// Ported verbatim from ADCore `colorMaps.h` (RainbowColorR/G/B). C selects
/// this table when the FalseColor parameter is 1
/// (NDPluginColorConvert.cpp:62-66).
const RAINBOW_COLOR_MAP: [[u8; 3]; 256] = [
    [0, 0, 0],
    [0, 0, 4],
    [0, 0, 8],
    [0, 0, 12],
    [0, 0, 16],
    [0, 0, 20],
    [0, 0, 24],
    [0, 0, 28],
    [0, 0, 32],
    [0, 0, 36],
    [0, 0, 40],
    [0, 0, 45],
    [0, 0, 49],
    [0, 0, 53],
    [0, 0, 57],
    [0, 0, 61],
    [0, 0, 65],
    [0, 0, 69],
    [0, 0, 73],
    [0, 0, 77],
    [0, 0, 81],
    [0, 0, 85],
    [0, 0, 89],
    [0, 0, 93],
    [0, 0, 97],
    [0, 0, 101],
    [0, 0, 105],
    [0, 0, 109],
    [0, 0, 113],
    [0, 0, 117],
    [0, 0, 121],
    [0, 0, 125],
    [0, 0, 130],
    [0, 0, 134],
    [0, 0, 138],
    [0, 0, 142],
    [0, 0, 146],
    [0, 0, 150],
    [0, 0, 154],
    [0, 0, 158],
    [0, 0, 162],
    [0, 0, 166],
    [0, 0, 170],
    [0, 0, 174],
    [0, 0, 178],
    [0, 0, 182],
    [0, 0, 186],
    [0, 0, 190],
    [0, 0, 194],
    [0, 0, 198],
    [0, 0, 202],
    [0, 0, 206],
    [0, 0, 210],
    [0, 0, 215],
    [0, 0, 219],
    [0, 0, 223],
    [0, 0, 227],
    [0, 0, 231],
    [0, 0, 235],
    [0, 0, 239],
    [0, 0, 243],
    [0, 0, 247],
    [0, 0, 251],
    [0, 0, 255],
    [0, 4, 255],
    [0, 8, 255],
    [0, 12, 255],
    [0, 16, 255],
    [0, 20, 255],
    [0, 24, 255],
    [0, 28, 255],
    [0, 32, 255],
    [0, 36, 255],
    [0, 40, 255],
    [0, 44, 255],
    [0, 48, 255],
    [0, 52, 255],
    [0, 56, 255],
    [0, 60, 255],
    [0, 64, 255],
    [0, 68, 255],
    [0, 72, 255],
    [0, 76, 255],
    [0, 80, 255],
    [0, 84, 255],
    [0, 88, 255],
    [0, 92, 255],
    [0, 96, 255],
    [0, 100, 255],
    [0, 104, 255],
    [0, 108, 255],
    [0, 112, 255],
    [0, 116, 255],
    [0, 120, 255],
    [0, 124, 255],
    [0, 128, 255],
    [0, 131, 255],
    [0, 135, 255],
    [0, 139, 255],
    [0, 143, 255],
    [0, 147, 255],
    [0, 151, 255],
    [0, 155, 255],
    [0, 159, 255],
    [0, 163, 255],
    [0, 167, 255],
    [0, 171, 255],
    [0, 175, 255],
    [0, 179, 255],
    [0, 183, 255],
    [0, 187, 255],
    [0, 191, 255],
    [0, 195, 255],
    [0, 199, 255],
    [0, 203, 255],
    [0, 207, 255],
    [0, 211, 255],
    [0, 215, 255],
    [0, 219, 255],
    [0, 223, 255],
    [0, 227, 255],
    [0, 231, 255],
    [0, 235, 255],
    [0, 239, 255],
    [0, 243, 255],
    [0, 247, 255],
    [0, 251, 255],
    [0, 255, 255],
    [4, 255, 251],
    [8, 255, 247],
    [12, 255, 243],
    [16, 255, 239],
    [20, 255, 235],
    [24, 255, 231],
    [28, 255, 227],
    [32, 255, 223],
    [36, 255, 219],
    [40, 255, 215],
    [44, 255, 211],
    [48, 255, 207],
    [52, 255, 203],
    [56, 255, 199],
    [60, 255, 195],
    [64, 255, 191],
    [68, 255, 187],
    [72, 255, 183],
    [76, 255, 179],
    [80, 255, 175],
    [84, 255, 171],
    [88, 255, 167],
    [92, 255, 163],
    [96, 255, 159],
    [100, 255, 155],
    [104, 255, 151],
    [108, 255, 147],
    [112, 255, 143],
    [116, 255, 139],
    [120, 255, 135],
    [124, 255, 131],
    [128, 255, 128],
    [131, 255, 124],
    [135, 255, 120],
    [139, 255, 116],
    [143, 255, 112],
    [147, 255, 108],
    [151, 255, 104],
    [155, 255, 100],
    [159, 255, 96],
    [163, 255, 92],
    [167, 255, 88],
    [171, 255, 84],
    [175, 255, 80],
    [179, 255, 76],
    [183, 255, 72],
    [187, 255, 68],
    [191, 255, 64],
    [195, 255, 60],
    [199, 255, 56],
    [203, 255, 52],
    [207, 255, 48],
    [211, 255, 44],
    [215, 255, 40],
    [219, 255, 36],
    [223, 255, 32],
    [227, 255, 28],
    [231, 255, 24],
    [235, 255, 20],
    [239, 255, 16],
    [243, 255, 12],
    [247, 255, 8],
    [251, 255, 4],
    [255, 255, 0],
    [255, 251, 0],
    [255, 247, 0],
    [255, 243, 0],
    [255, 239, 0],
    [255, 235, 0],
    [255, 231, 0],
    [255, 227, 0],
    [255, 223, 0],
    [255, 219, 0],
    [255, 215, 0],
    [255, 211, 0],
    [255, 207, 0],
    [255, 203, 0],
    [255, 199, 0],
    [255, 195, 0],
    [255, 191, 0],
    [255, 187, 0],
    [255, 183, 0],
    [255, 179, 0],
    [255, 175, 0],
    [255, 171, 0],
    [255, 167, 0],
    [255, 163, 0],
    [255, 159, 0],
    [255, 155, 0],
    [255, 151, 0],
    [255, 147, 0],
    [255, 143, 0],
    [255, 139, 0],
    [255, 135, 0],
    [255, 131, 0],
    [255, 128, 0],
    [255, 124, 0],
    [255, 120, 0],
    [255, 116, 0],
    [255, 112, 0],
    [255, 108, 0],
    [255, 104, 0],
    [255, 100, 0],
    [255, 96, 0],
    [255, 92, 0],
    [255, 88, 0],
    [255, 84, 0],
    [255, 80, 0],
    [255, 76, 0],
    [255, 72, 0],
    [255, 68, 0],
    [255, 64, 0],
    [255, 60, 0],
    [255, 56, 0],
    [255, 52, 0],
    [255, 48, 0],
    [255, 44, 0],
    [255, 40, 0],
    [255, 36, 0],
    [255, 32, 0],
    [255, 28, 0],
    [255, 24, 0],
    [255, 20, 0],
    [255, 16, 0],
    [255, 12, 0],
    [255, 8, 0],
    [255, 4, 0],
    [255, 255, 255],
];

/// Iron false-color lookup table (`falseColor == 2`), 256 RGB entries.
///
/// Ported verbatim from ADCore `colorMaps.h` (IronColorR/G/B). C selects this
/// table when the FalseColor parameter is 2
/// (NDPluginColorConvert.cpp:68-72).
const IRON_COLOR_MAP: [[u8; 3]; 256] = [
    [0, 0, 0],
    [1, 0, 1],
    [3, 1, 3],
    [4, 1, 5],
    [6, 2, 6],
    [7, 2, 8],
    [9, 3, 10],
    [10, 3, 11],
    [12, 4, 13],
    [13, 4, 15],
    [15, 5, 17],
    [16, 5, 18],
    [18, 6, 20],
    [19, 6, 22],
    [21, 7, 23],
    [22, 7, 25],
    [24, 8, 27],
    [25, 8, 28],
    [27, 9, 30],
    [28, 9, 32],
    [30, 10, 34],
    [31, 10, 35],
    [33, 11, 37],
    [34, 11, 39],
    [36, 12, 40],
    [37, 12, 42],
    [39, 13, 44],
    [40, 13, 45],
    [42, 14, 47],
    [43, 14, 49],
    [45, 15, 51],
    [46, 15, 52],
    [48, 16, 54],
    [49, 16, 56],
    [51, 17, 57],
    [52, 17, 59],
    [54, 18, 61],
    [55, 18, 62],
    [57, 19, 64],
    [58, 19, 66],
    [60, 20, 68],
    [61, 20, 69],
    [63, 21, 71],
    [64, 21, 73],
    [66, 22, 74],
    [67, 22, 76],
    [69, 23, 78],
    [70, 23, 79],
    [72, 24, 81],
    [73, 24, 83],
    [75, 25, 85],
    [76, 25, 86],
    [78, 26, 88],
    [79, 26, 90],
    [81, 27, 91],
    [82, 27, 93],
    [84, 28, 95],
    [85, 28, 96],
    [87, 29, 98],
    [88, 29, 100],
    [90, 30, 102],
    [91, 30, 103],
    [93, 31, 105],
    [94, 31, 107],
    [96, 32, 108],
    [97, 32, 110],
    [99, 33, 112],
    [100, 33, 113],
    [102, 34, 115],
    [103, 34, 117],
    [105, 35, 119],
    [106, 35, 120],
    [108, 36, 120],
    [109, 36, 119],
    [111, 37, 118],
    [112, 37, 117],
    [114, 38, 116],
    [115, 38, 115],
    [117, 39, 114],
    [118, 39, 113],
    [120, 40, 112],
    [121, 40, 111],
    [123, 41, 110],
    [124, 41, 109],
    [126, 42, 108],
    [127, 42, 107],
    [129, 43, 106],
    [130, 43, 105],
    [132, 44, 104],
    [133, 44, 103],
    [135, 45, 102],
    [136, 45, 101],
    [138, 46, 100],
    [139, 46, 99],
    [141, 47, 98],
    [142, 47, 97],
    [144, 48, 96],
    [145, 48, 95],
    [147, 49, 94],
    [148, 49, 93],
    [150, 50, 92],
    [151, 50, 91],
    [153, 51, 90],
    [154, 51, 89],
    [156, 52, 88],
    [157, 52, 87],
    [159, 53, 86],
    [160, 53, 85],
    [162, 54, 84],
    [163, 54, 83],
    [165, 55, 82],
    [166, 55, 81],
    [168, 56, 80],
    [169, 56, 79],
    [171, 57, 78],
    [172, 57, 77],
    [174, 58, 76],
    [175, 58, 75],
    [177, 59, 74],
    [178, 59, 73],
    [180, 60, 72],
    [181, 60, 71],
    [183, 61, 70],
    [184, 61, 69],
    [186, 62, 68],
    [187, 62, 67],
    [189, 63, 66],
    [190, 63, 65],
    [192, 64, 64],
    [192, 65, 64],
    [192, 67, 64],
    [192, 68, 64],
    [192, 70, 64],
    [192, 71, 64],
    [192, 73, 64],
    [192, 74, 64],
    [192, 76, 64],
    [192, 77, 64],
    [192, 79, 64],
    [192, 80, 64],
    [192, 82, 64],
    [192, 83, 64],
    [192, 85, 64],
    [192, 86, 64],
    [192, 88, 64],
    [192, 89, 64],
    [192, 91, 64],
    [192, 92, 64],
    [192, 94, 64],
    [192, 95, 64],
    [192, 97, 64],
    [192, 98, 64],
    [192, 100, 64],
    [192, 101, 64],
    [192, 103, 64],
    [192, 104, 64],
    [192, 106, 64],
    [192, 107, 64],
    [192, 109, 64],
    [192, 110, 64],
    [192, 112, 64],
    [192, 113, 64],
    [192, 115, 64],
    [192, 116, 64],
    [192, 118, 64],
    [192, 119, 64],
    [192, 121, 64],
    [192, 122, 64],
    [192, 124, 64],
    [192, 125, 64],
    [192, 127, 64],
    [192, 128, 64],
    [192, 130, 64],
    [192, 131, 64],
    [192, 133, 64],
    [192, 134, 64],
    [192, 136, 64],
    [192, 137, 64],
    [192, 139, 64],
    [192, 140, 64],
    [192, 142, 64],
    [192, 143, 64],
    [192, 145, 64],
    [192, 146, 64],
    [192, 148, 64],
    [192, 149, 64],
    [192, 151, 64],
    [192, 152, 64],
    [192, 154, 64],
    [192, 155, 64],
    [192, 157, 64],
    [192, 158, 64],
    [192, 160, 64],
    [192, 161, 64],
    [192, 163, 64],
    [192, 164, 64],
    [192, 166, 64],
    [192, 167, 64],
    [192, 169, 64],
    [192, 170, 64],
    [192, 172, 64],
    [192, 173, 64],
    [192, 175, 64],
    [192, 176, 64],
    [192, 178, 64],
    [192, 179, 64],
    [192, 181, 64],
    [192, 182, 64],
    [192, 184, 64],
    [192, 185, 64],
    [192, 187, 64],
    [192, 188, 64],
    [192, 190, 64],
    [192, 191, 64],
    [192, 193, 64],
    [192, 194, 64],
    [192, 196, 64],
    [192, 197, 64],
    [192, 199, 64],
    [192, 200, 64],
    [192, 202, 64],
    [192, 203, 64],
    [192, 205, 64],
    [192, 206, 64],
    [192, 208, 64],
    [192, 209, 64],
    [192, 211, 64],
    [192, 212, 64],
    [192, 214, 64],
    [192, 215, 64],
    [192, 217, 64],
    [192, 218, 64],
    [192, 220, 64],
    [192, 221, 64],
    [192, 223, 64],
    [192, 224, 64],
    [192, 226, 64],
    [192, 227, 64],
    [192, 229, 64],
    [192, 230, 64],
    [192, 232, 64],
    [192, 233, 64],
    [192, 235, 64],
    [192, 236, 64],
    [192, 238, 64],
    [192, 239, 64],
    [192, 241, 64],
    [192, 242, 64],
    [192, 244, 64],
    [192, 245, 64],
    [192, 247, 64],
    [192, 248, 64],
    [192, 250, 64],
    [192, 251, 64],
    [192, 253, 64],
    [255, 255, 255],
];

/// Select the false-color LUT for a `falseColor` parameter value.
///
/// Matches NDPluginColorConvert.cpp:61-78: 1 => Rainbow, 2 => Iron, any other
/// value => no false color (C resets `falseColor` to 0 in the `default` arm).
fn false_color_lut(false_color: i32) -> Option<&'static [[u8; 3]; 256]> {
    match false_color {
        1 => Some(&RAINBOW_COLOR_MAP),
        2 => Some(&IRON_COLOR_MAP),
        _ => None,
    }
}

/// Convert a mono 8-bit image to the RGB layout `target` using a false-color
/// LUT, straight into the one output C allocates
/// (NDPluginColorConvert.cpp:93-173).
///
/// C reads the `FalseColor` parameter **only** for 8-bit arrays
/// (NDPluginColorConvert.cpp:59-60: `if (pArray->dataType == NDInt8 ||
/// pArray->dataType == NDUInt8)`); for every wider type the local `falseColor`
/// stays at its `0` initializer (`:45`) and the plain grayscale replication runs.
/// So both `NDInt8` and `NDUInt8` are colormapped, and nothing else is.
///
/// The LUT index is the *low byte* of the sample — C writes
/// `colorMapRGB + 3 * ((unsigned char)*pIn)` (`:108`), so a negative `epicsInt8`
/// indexes 128..=255. The output keeps the input data type, and for `NDInt8`
/// C `memcpy`s the LUT's raw bytes into `epicsInt8` cells, so a LUT entry above
/// 127 lands as a negative sample.
///
/// Returns `None` for a non-8-bit or non-2-D input, or a `false_color` value
/// with no table.
fn false_color_mono_to_rgb(
    pool: &NDArrayPool,
    src: &NDArray,
    false_color: i32,
    target: NDColorMode,
) -> ADResult<Option<NDArray>> {
    if src.dims.len() != 2 {
        return Ok(None);
    }
    let Some(lut) = false_color_lut(false_color) else {
        return Ok(None);
    };

    let w = src.dims[0].size;
    let h = src.dims[1].size;
    let n = w * h;

    if !matches!(src.data().view(), NDDataView::U8(_) | NDDataView::I8(_)) {
        return Ok(None);
    }
    let Some((sx, sc, sy)) = color::rgb_strides(target, w, h) else {
        return Ok(None);
    };
    let dims = color::moved_dims(&src.dims, NDColorMode::Mono, target);
    let mut arr = pool.alloc(dims, src.data().data_type())?;
    let at = |i: usize| (i % w) * sx + (i / w) * sy;
    // Map each sample through the LUT by its low byte, keeping the input type.
    match (src.data().view(), arr.data_mut().view_mut()) {
        (NDDataView::U8(src_slice), NDDataViewMut::U8(out)) => {
            for i in 0..n {
                let [r, g, b] = lut[src_slice[i] as usize];
                let o = at(i);
                out[o] = r;
                out[o + sc] = g;
                out[o + 2 * sc] = b;
            }
        }
        (NDDataView::I8(src_slice), NDDataViewMut::I8(out)) => {
            for i in 0..n {
                let [r, g, b] = lut[src_slice[i] as u8 as usize];
                let o = at(i);
                out[o] = r as i8;
                out[o + sc] = g as i8;
                out[o + 2 * sc] = b as i8;
            }
        }
        _ => unreachable!("the output was allocated in the source type"),
    }
    arr.unique_id = src.unique_id;
    arr.copy_time_stamps_from(src);
    arr.attributes = src.attributes.clone();
    Ok(Some(arr))
}

/// Color convert plugin configuration.
#[derive(Debug, Clone)]
pub struct ColorConvertConfig {
    pub target_mode: NDColorMode,
    /// The pattern of a Bayer frame without a `BayerPattern` attribute;
    /// C's is RGGB (NDPluginColorConvert.cpp:43).
    pub bayer_pattern: NDBayerPattern,
    /// False color mode: 0=off, 1=Rainbow, 2=Iron. Nonzero is treated as enabled.
    pub false_color: i32,
}

/// What a frame reads under the lock: ColorModeOut as C's
/// `getIntegerParam` gives it, any value, and the rest of the config.
struct Settings {
    color_mode_out: i32,
    bayer_pattern: NDBayerPattern,
    false_color: i32,
}

/// Pure color conversion processing logic.
pub struct ColorConvertProcessor {
    settings: Mutex<Settings>,
    color_mode_out_idx: Option<usize>,
    false_color_idx: Option<usize>,
    attributes: Option<ad_core_rs::plugin::runtime::PluginAttributes>,
}

impl ColorConvertProcessor {
    pub fn new(config: ColorConvertConfig) -> Self {
        Self {
            settings: Mutex::new(Settings {
                color_mode_out: config.target_mode as i32,
                bayer_pattern: config.bayer_pattern,
                false_color: config.false_color,
            }),
            color_mode_out_idx: None,
            false_color_idx: None,
            attributes: None,
        }
    }

    /// C `getAttributes(pArrayOut->pAttributeList)` (NDPluginColorConvert.cpp:543).
    fn plugin_attributes(&self) -> Option<ad_core_rs::attributes::NDAttributeList> {
        self.attributes.as_ref()?.evaluate(&[])
    }
}

impl NDPluginProcess for ColorConvertProcessor {
    const ASYN_FLAGS: asyn_rs::port::PortFlags = ad_core_rs::plugin::runtime::ASYN_NONE;
    // NDPluginColorConvert.cpp:649-650, the same mask for both.
    const INTERFACE_MASK: InterfaceMask = InterfaceMask::GENERIC_POINTER;
    const INTERRUPT_MASK: InterfaceMask = Self::INTERFACE_MASK;
    /// NDPluginColorConvert.cpp:548.
    const READ_ATTRIBUTES: bool = false;

    fn bind_attributes(&mut self, attributes: ad_core_rs::plugin::runtime::PluginAttributes) {
        self.attributes = Some(attributes);
    }

    fn register_params(
        &mut self,
        base: &mut asyn_rs::port::PortDriverBase,
    ) -> asyn_rs::error::AsynResult<()> {
        use asyn_rs::param::ParamType;
        let color_mode_out = base.create_param("COLOR_MODE_OUT", ParamType::Int32)?;
        base.create_param("FALSE_COLOR", ParamType::Int32)?;
        // The param reads the mode the processor converts to; the IOC builds
        // Mono, as NDPluginColorConvert.cpp:661 seeds it.
        let target = self.settings.lock().color_mode_out;
        base.set_int32_param(color_mode_out, 0, target)?;
        self.color_mode_out_idx = Some(color_mode_out);
        self.false_color_idx = base.find_param("FALSE_COLOR");
        Ok(())
    }

    fn on_param_change(
        &self,
        reason: usize,
        params: &ad_core_rs::plugin::runtime::PluginParamSnapshot,
    ) -> ad_core_rs::plugin::runtime::ParamChangeResult {
        if Some(reason) == self.color_mode_out_idx {
            self.settings.lock().color_mode_out = params.value.as_i32();
        } else if Some(reason) == self.false_color_idx {
            self.settings.lock().false_color = params.value.as_i32();
        }
        ad_core_rs::plugin::runtime::ParamChangeResult::updates(vec![])
    }

    fn process_array(&self, array: &Arc<NDArray>, pool: &NDArrayPool) -> ProcessResult {
        // C `convertColor` (NDPluginColorConvert.cpp:44,54-55) starts from
        // `int colorMode = NDColorModeMono` and overwrites it only from the
        // `ColorMode` attribute; it never infers a layout from the dimensions.
        // It reads the attribute itself, so a value outside the modes reaches
        // its `switch` and matches no case, as does such a ColorModeOut.
        let src_mode = array
            .attributes
            .get("ColorMode")
            .and_then(|a| a.value.as_i64())
            .map_or(0, |v| v as i32);
        let (target, false_color, bayer_pattern) = {
            let s = self.settings.lock();
            (s.color_mode_out, s.false_color, s.bayer_pattern)
        };
        // C takes the pattern from the frame (:55-56) and uses only its two
        // low bits (:245-246).
        let bayer_pattern = array
            .attributes
            .get("BayerPattern")
            .and_then(|a| a.value.as_i64())
            .map_or(bayer_pattern, |v| NDBayerPattern::from_i32(v as i32 & 3));

        // C:540 — `if (!pArrayOut) pArrayOut = this->pNDArrayPool->copy(pArray, NULL, 1);`
        // Every arm that does not convert (same mode, unsupported pair, or a shape the
        // arm rejects, e.g. Mono with `ndims != 2` at :84) leaves `pArrayOut` NULL and
        // a pool copy of the input goes on — with its own ColorMode, since
        // `changedColorMode` stayed 0 (:545) — carrying the plugin's attribute set.
        // A frame is never dropped: where C dereferences a failed copy, the input
        // itself goes on.
        let passthrough = || match pool.alloc_copy(array) {
            Ok(mut copy) => {
                if let Some(attributes) = self.plugin_attributes() {
                    copy.attributes.copy_from(&attributes);
                }
                ProcessResult::arrays(vec![Arc::new(copy)])
            }
            Err(_) => ProcessResult::forward(array, vec![]),
        };

        // C has no YUV conversion: a YUV input or target matches no case and
        // the frame goes on unchanged (NDPluginColorConvert.cpp:536-540).
        let yuv = |m| {
            matches!(
                m,
                NDColorMode::YUV444 | NDColorMode::YUV422 | NDColorMode::YUV411
            )
        };
        let (Ok(src_mode), Ok(target)) = (
            NDColorMode::try_from(src_mode),
            NDColorMode::try_from(target),
        ) else {
            return passthrough();
        };
        if src_mode == target || yuv(src_mode) || yuv(target) {
            return passthrough();
        }

        // A conversion the pair or shape does not support leaves no output
        // (C's NULL pArrayOut); a pool that cannot supply the output is the
        // one failure that drops the frame instead.
        let converted = |r: ADResult<NDArray>| match r {
            Ok(out) => Ok(Some(out)),
            Err(e @ (ADError::PoolExhausted(..) | ADError::OutOfMemory(..))) => Err(e),
            Err(_) => Ok(None),
        };

        // Every conversion writes its target straight from the source, into
        // the one output C allocates for it.
        use NDColorMode::{Bayer, Mono, RGB1, RGB2, RGB3};
        let result = match (src_mode, target) {
            (Mono, RGB1 | RGB2 | RGB3) => {
                let false_colored = if false_color != 0 {
                    false_color_mono_to_rgb(pool, array, false_color, target)
                } else {
                    Ok(None)
                };
                match false_colored {
                    Ok(None) => converted(color::mono_to_rgb(pool, array, target)),
                    other => other,
                }
            }
            (Bayer, _) => convert_bayer(pool, array, bayer_pattern, target),
            (RGB1 | RGB2 | RGB3, Mono) => converted(color::rgb_to_mono(pool, array, src_mode)),
            (RGB1 | RGB2 | RGB3, RGB1 | RGB2 | RGB3) => {
                converted(color::convert_rgb_layout(pool, array, src_mode, target))
            }
            _ => Ok(None),
        };

        match result {
            Err(e) => {
                tracing::warn!(error = %e, "color convert output allocation failed; dropping frame");
                ProcessResult::empty()
            }
            Ok(Some(mut out)) => {
                // C++: set ColorMode attribute on output array
                let color_mode_val = target as i32;
                if let Some(attributes) = self.plugin_attributes() {
                    out.attributes.copy_from(&attributes);
                }
                use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
                out.attributes.add(NDAttribute::new_static(
                    "ColorMode",
                    "Color Mode",
                    NDAttrSource::Driver,
                    NDAttrValue::Int32(color_mode_val),
                ));
                ProcessResult::arrays(vec![Arc::new(out)])
            }
            Ok(None) => passthrough(),
        }
    }

    fn plugin_type(&self) -> &str {
        "NDPluginColorConvert"
    }

    /// NDPluginColorConvert.cpp:665
    fn array_callbacks_seed(&self) -> Option<bool> {
        Some(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ad_core_rs::ndarray::{NDDataBuffer, NDDataType, NDDimension};

    fn pool() -> Arc<NDArrayPool> {
        NDArrayPool::new(0)
    }

    /// NDPluginDriver.cpp:217-227 posts the input's ColorMode and NDimensions,
    /// not the converted output's.
    #[test]
    fn the_rbvs_describe_the_input_not_the_conversion() {
        let input = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        let processor = ColorConvertProcessor::new(ColorConvertConfig {
            target_mode: NDColorMode::RGB1,
            bayer_pattern: NDBayerPattern::RGGB,
            false_color: 0,
        });
        let got = crate::test_util::begin_params("CC_BEGIN", processor, &input);
        assert_eq!(got.color_mode, NDColorMode::Mono as i32);
        assert_eq!(got.n_dimensions, 2);
    }

    /// Both halves of the timestamp pair travel to the output.
    ///
    /// The two are independent in C — a hardware clock feeds `timeStamp` while
    /// the registered time source feeds `epicsTS` — so the source is stamped
    /// with values that cannot be derived from each other, and the output must
    /// carry each. C copies the pair through `NDArrayPool::copy`
    /// (NDArrayPool.cpp:284-285); both of this module's builders are that copy.
    #[test]
    fn both_builders_carry_the_whole_timestamp_pair() {
        let mut src = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        src.timestamp = ad_core_rs::timestamp::EpicsTimestamp { sec: 7, nsec: 11 };
        src.time_stamp = 123.5;

        for out in [
            convert_bayer(&pool(), &src, NDBayerPattern::RGGB, NDColorMode::RGB1)
                .unwrap()
                .unwrap(),
            false_color_mono_to_rgb(&pool(), &src, 1, NDColorMode::RGB1)
                .unwrap()
                .unwrap(),
        ] {
            assert_eq!(out.timestamp, src.timestamp, "epicsTS was dropped");
            assert_eq!(
                out.time_stamp, src.time_stamp,
                "the derived double was dropped"
            );
        }
    }

    #[test]
    fn test_bayer_to_rgb1_basic() {
        // 4x4 RGGB bayer pattern
        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            // Simple pattern: all pixels = 128
            for i in 0..16 {
                v[i] = 128;
            }
        }

        let rgb = convert_bayer(&pool(), &arr, NDBayerPattern::RGGB, NDColorMode::RGB1)
            .unwrap()
            .unwrap();
        assert_eq!(rgb.dims.len(), 3);
        assert_eq!(rgb.dims[0].size, 3); // color
        assert_eq!(rgb.dims[1].size, 4); // x
        assert_eq!(rgb.dims[2].size, 4); // y
    }

    // RGB1 pixel (x,y) channel c lives at out[(y*w + x)*3 + c].
    fn rgb1_pixel(arr: &NDArray, w: usize, x: usize, y: usize) -> [u8; 3] {
        let i = (y * w + x) * 3;
        if let NDDataView::U8(v) = arr.data().view() {
            [v[i], v[i + 1], v[i + 2]]
        } else {
            panic!("expected UInt8 RGB1 output");
        }
    }

    /// The pattern names read line by line (NDArray.h:52-55): GBRG has red
    /// on the second line, GRBG on the first line's second pixel. C derives
    /// that from the enum's bits (NDPluginColorConvert.cpp:244-246); the
    /// port had the two swapped.
    #[test]
    fn bayer_pattern_names_place_red_where_c_does() {
        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for (i, p) in v.iter_mut().enumerate() {
                *p = 10 + i as u8;
            }
        }
        // (pattern, a red border pixel, a blue border pixel) as (x, y).
        for (pattern, red, blue) in [
            (NDBayerPattern::RGGB, (0, 0), (3, 3)),
            (NDBayerPattern::GBRG, (0, 1), (3, 0)),
            (NDBayerPattern::GRBG, (1, 0), (0, 3)),
            (NDBayerPattern::BGGR, (3, 3), (0, 0)),
        ] {
            let rgb = convert_bayer(&pool(), &arr, pattern, NDColorMode::RGB1)
                .unwrap()
                .unwrap();
            let at = |(x, y): (usize, usize)| 10 + (y * 4 + x) as u8;
            assert_eq!(
                rgb1_pixel(&rgb, 4, red.0, red.1),
                [at(red), 0, 0],
                "{pattern:?} red"
            );
            assert_eq!(
                rgb1_pixel(&rgb, 4, blue.0, blue.1),
                [0, 0, at(blue)],
                "{pattern:?} blue"
            );
        }
    }

    #[test]
    fn test_adp4_bayer_border_keeps_native_channel_only() {
        // 4x4 RGGB, all pixels = 100. C interpolates only interior pixels
        // (NDPluginColorConvert.cpp:305); border pixels keep only their native
        // Bayer channel, the other two stay 0. Previously the Rust border was
        // interpolated from available neighbours (e.g. corner -> (100,100,100)).
        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            v.iter_mut().for_each(|p| *p = 100);
        }
        let rgb = convert_bayer(&pool(), &arr, NDBayerPattern::RGGB, NDColorMode::RGB1)
            .unwrap()
            .unwrap();

        // Border pixels: native channel only.
        assert_eq!(rgb1_pixel(&rgb, 4, 0, 0), [100, 0, 0]); // corner, red
        assert_eq!(rgb1_pixel(&rgb, 4, 1, 0), [0, 100, 0]); // top edge, green
        assert_eq!(rgb1_pixel(&rgb, 4, 0, 1), [0, 100, 0]); // left edge, green
        assert_eq!(rgb1_pixel(&rgb, 4, 3, 3), [0, 0, 100]); // corner, blue

        // Interior pixels: fully interpolated (all neighbours = 100).
        assert_eq!(rgb1_pixel(&rgb, 4, 1, 1), [100, 100, 100]); // blue
        assert_eq!(rgb1_pixel(&rgb, 4, 1, 2), [100, 100, 100]); // green
        assert_eq!(rgb1_pixel(&rgb, 4, 2, 2), [100, 100, 100]); // red
    }

    #[test]
    fn test_adp4_bayer_interior_uses_fixed_quarter_divisor() {
        // 3x3 RGGB: the only interior pixel is the blue centre (1,1). Its red is
        // the diagonal mean /4 and green the orthogonal mean /4
        // (NDPluginColorConvert.cpp:308-309). Distinct neighbour values pin the
        // divisor: diagonals all 200 -> red 200; orthogonals 40,40,80,80 ->
        // green 60.
        let mut arr = NDArray::new(
            vec![NDDimension::new(3), NDDimension::new(3)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            // row0: 200 40 200 / row1: 80 128 80 / row2: 200 40 200
            v.copy_from_slice(&[200, 40, 200, 80, 128, 80, 200, 40, 200]);
        }
        let rgb = convert_bayer(&pool(), &arr, NDBayerPattern::RGGB, NDColorMode::RGB1)
            .unwrap()
            .unwrap();

        // Interior blue centre: red = (200*4)/4 = 200, green = (40+40+80+80)/4 = 60.
        assert_eq!(rgb1_pixel(&rgb, 3, 1, 1), [200, 60, 128]);
        // All eight surrounding pixels are border: native channel only.
        assert_eq!(rgb1_pixel(&rgb, 3, 0, 0), [200, 0, 0]); // red
        assert_eq!(rgb1_pixel(&rgb, 3, 1, 0), [0, 40, 0]); // green
    }

    /// C `convertColor<epicsType>`'s Bayer branch (NDPluginColorConvert.cpp
    /// :235-289) in `unsigned int`, pixel by pixel from the nine pointers.
    fn reference_bayer(
        src: &[u32],
        w: usize,
        h: usize,
        off: (usize, usize),
        pattern: u32,
    ) -> Vec<u32> {
        let mut out = vec![0u32; w * h * 3];
        for ipixel in 0..w * h {
            let (x, y) = (ipixel % w, ipixel / w);
            let bx = x + off.0 + ((pattern >> 1) & 1) as usize;
            let by = y + off.1 + (pattern & 1) as usize;
            let p = |dx: isize, dy: isize| {
                src[((y as isize + dy) * w as isize + x as isize + dx) as usize]
            };
            let (mut r, mut g, mut b) = (0u32, 0u32, 0u32);
            let colour = if bx % 2 == 0 && by % 2 == 0 {
                r = p(0, 0);
                0
            } else if bx % 2 == 1 && by % 2 == 1 {
                b = p(0, 0);
                2
            } else {
                g = p(0, 0);
                1
            };
            if x > 0 && x < w - 1 && y > 0 && y < h - 1 {
                let diag = (p(-1, -1) + p(1, -1) + p(-1, 1) + p(1, 1)) / 4;
                let orth = (p(0, -1) + p(-1, 0) + p(1, 0) + p(0, 1)) / 4;
                if colour == 0 {
                    b = diag;
                    g = orth;
                }
                if colour == 2 {
                    r = diag;
                    g = orth;
                }
                if colour == 1 && bx % 2 == 1 {
                    r = (p(-1, 0) + p(1, 0)) / 2;
                    b = (p(0, -1) + p(0, 1)) / 2;
                }
                if colour == 1 && bx % 2 == 0 {
                    b = (p(-1, 0) + p(1, 0)) / 2;
                    r = (p(0, -1) + p(0, 1)) / 2;
                }
            }
            out[ipixel * 3] = r;
            out[ipixel * 3 + 1] = g;
            out[ipixel * 3 + 2] = b;
        }
        out
    }

    /// Every pattern and offset parity on frames from a single pixel up to
    /// one past the parallel threshold, for both element types.
    /// The interior kernel of every SIMD level against the C arithmetic,
    /// on rows wide enough for several vectors and a tail.
    /// The lane split of RGB1 rows into planes is the scalar one on every
    /// level, for every element width and a tail past the last vector.
    #[cfg(feature = "simd")]
    #[test]
    fn demosaic_planes_split_as_scalar_on_every_level() {
        macro_rules! check {
            ($($t:ty),*) => {$(
                for x in [1, 63, 64, 65, 131] {
                    let h = 3;
                    let v: Vec<$t> = (0..3 * x * h).map(|i| (i * 37 + 11) as $t).collect();
                    let fill = |y: usize, s: &mut [$t]| s.copy_from_slice(&v[3 * x * y..][..3 * x]);
                    let mut want = vec![<$t>::default(); 3 * x * h];
                    for (i, p) in v.chunks(3).enumerate() {
                        let (y, ix) = (i / x, i % x);
                        for c in 0..3 {
                            want[c * x * h + y * x + ix] = p[c];
                        }
                    }
                    for level in ad_core_rs::simd::levels() {
                        let mut got = vec![<$t>::default(); 3 * x * h];
                        let (r, gb) = got.split_at_mut(x * h);
                        let (g, b) = gb.split_at_mut(x * h);
                        let mut rows: Vec<[&mut [$t]; 3]> = (r.chunks_mut(x).zip(g.chunks_mut(x)).zip(b.chunks_mut(x)))
                            .map(|((r, g), b)| [r, g, b])
                            .collect();
                        let mut scratch = vec![<$t>::default(); 3 * x];
                        fearless_simd::dispatch!(level, s => simd_kernels::demosaic_planes(s, 0, &mut rows, &mut scratch, &fill));
                        drop(rows);
                        assert_eq!(got, want, "{level:?} {} {x}", stringify!($t));
                    }
                }
            )*};
        }
        check!(i8, u8, i16, u16, i32, u32, i64, u64, f32, f64);
    }

    #[cfg(feature = "simd")]
    #[test]
    fn demosaic_kernels_match_the_c_pixel_arithmetic_on_every_level() {
        use fearless_simd::dispatch;
        let levels = ad_core_rs::simd::levels();
        let (w, h) = (301, 4);
        let vals: Vec<u32> = (0..w * h).map(|i| (i * 7919 + 13) as u32 % 65536).collect();
        for pattern in [
            NDBayerPattern::RGGB,
            NDBayerPattern::GBRG,
            NDBayerPattern::GRBG,
            NDBayerPattern::BGGR,
        ] {
            let (r_row_even, r_col_even) = match pattern {
                NDBayerPattern::RGGB => (true, true),
                NDBayerPattern::GBRG => (false, true),
                NDBayerPattern::GRBG => (true, false),
                NDBayerPattern::BGGR => (false, false),
            };
            let want = reference_bayer(&vals, w, h, (0, 0), pattern as u32);
            let want8 = reference_bayer(
                &vals.iter().map(|&v| v & 0xff).collect::<Vec<_>>(),
                w,
                h,
                (0, 0),
                pattern as u32,
            );
            let u16s: Vec<u16> = vals.iter().map(|&v| v as u16).collect();
            let u8s: Vec<u8> = vals.iter().map(|&v| v as u8).collect();
            for level in &levels {
                for y in 1..h - 1 {
                    let even_row = (y % 2 == 0) == r_row_even;
                    let first_even = !r_col_even;
                    let rows = |v: &[u16]| {
                        (
                            v[(y - 1) * w..y * w].to_vec(),
                            v[y * w..(y + 1) * w].to_vec(),
                            v[(y + 1) * w..(y + 2) * w].to_vec(),
                        )
                    };
                    let (above, row, below) = rows(&u16s);
                    let mut out = vec![0u16; (w - 2) * 3];
                    let done = dispatch!(*level, s => simd_kernels::demosaic_u16(s, &above, &row, &below, even_row, first_even, &mut out));
                    assert!(done > 0, "{level:?}");
                    let got: Vec<u32> = out[..done * 3].iter().map(|&v| v as u32).collect();
                    assert_eq!(
                        got,
                        want[(y * w + 1) * 3..(y * w + 1 + done) * 3],
                        "{level:?} {pattern:?} u16"
                    );

                    let (above, row, below) = (
                        u8s[(y - 1) * w..y * w].to_vec(),
                        u8s[y * w..(y + 1) * w].to_vec(),
                        u8s[(y + 1) * w..(y + 2) * w].to_vec(),
                    );
                    let mut out = vec![0u8; (w - 2) * 3];
                    let done = dispatch!(*level, s => simd_kernels::demosaic_u8(s, &above, &row, &below, even_row, first_even, &mut out));
                    assert!(done > 0, "{level:?}");
                    let got: Vec<u32> = out[..done * 3].iter().map(|&v| v as u32).collect();
                    assert_eq!(
                        got,
                        want8[(y * w + 1) * 3..(y * w + 1 + done) * 3],
                        "{level:?} {pattern:?} u8"
                    );
                }
            }
        }
    }

    #[test]
    fn bayer_to_rgb1_matches_the_c_pixel_arithmetic() {
        let patterns = [
            NDBayerPattern::RGGB,
            NDBayerPattern::GBRG,
            NDBayerPattern::GRBG,
            NDBayerPattern::BGGR,
        ];
        for (w, h) in [(1, 1), (2, 3), (3, 3), (5, 4), (16, 9), (100, 50)] {
            let vals: Vec<u32> = (0..w * h).map(|i| (i * 7919 + 13) as u32 % 65536).collect();
            for off in [(0, 0), (1, 0), (0, 1), (3, 5)] {
                for pattern in patterns {
                    let want = reference_bayer(&vals, w, h, off, pattern as u32);
                    let mut dims = vec![NDDimension::new(w), NDDimension::new(h)];
                    dims[0].offset = off.0;
                    dims[1].offset = off.1;
                    let u16s = NDArray::with_data(
                        dims.clone(),
                        NDDataBuffer::from_vec::<u16>(vals.iter().map(|&v| v as u16).collect()),
                    );
                    let got = convert_bayer(&pool(), &u16s, pattern, NDColorMode::RGB1)
                        .unwrap()
                        .unwrap();
                    let NDDataView::U16(got) = got.data().view() else {
                        panic!("u16 in, u16 out");
                    };
                    assert_eq!(got.len(), want.len(), "{w}x{h} {off:?} {pattern:?}");
                    assert!(
                        got.iter().zip(&want).all(|(&g, &w)| g as u32 == w),
                        "u16 {w}x{h} {off:?} {pattern:?}"
                    );
                    let want8 = reference_bayer(
                        &vals.iter().map(|&v| v & 0xff).collect::<Vec<_>>(),
                        w,
                        h,
                        off,
                        pattern as u32,
                    );
                    let u8s = NDArray::with_data(
                        dims,
                        NDDataBuffer::from_vec::<u8>(vals.iter().map(|&v| v as u8).collect()),
                    );
                    let got = convert_bayer(&pool(), &u8s, pattern, NDColorMode::RGB1)
                        .unwrap()
                        .unwrap();
                    let NDDataView::U8(got) = got.data().view() else {
                        panic!("u8 in, u8 out");
                    };
                    assert!(
                        got.iter().zip(&want8).all(|(&g, &w)| g as u32 == w),
                        "u8 {w}x{h} {off:?} {pattern:?}"
                    );
                }
            }
        }
    }

    /// C demosaics with the frame's BayerPattern attribute
    /// (NDPluginColorConvert.cpp:55-56, :245-246).
    #[test]
    fn the_bayer_pattern_comes_from_the_frame() {
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        let proc = ColorConvertProcessor::new(ColorConvertConfig {
            target_mode: NDColorMode::RGB1,
            bayer_pattern: NDBayerPattern::RGGB,
            false_color: 0,
        });
        for pattern in [
            NDBayerPattern::GBRG,
            NDBayerPattern::GRBG,
            NDBayerPattern::BGGR,
        ] {
            let mut arr = NDArray::with_data(
                vec![NDDimension::new(4), NDDimension::new(4)],
                NDDataBuffer::from_vec::<u8>((0..16).map(|i| i * 10).collect()),
            );
            set_color_mode_attr(&mut arr, NDColorMode::Bayer);
            arr.attributes.add(NDAttribute::new_static(
                "BayerPattern",
                String::new(),
                NDAttrSource::Driver,
                NDAttrValue::Int32(pattern as i32),
            ));
            let want = convert_bayer(&pool(), &arr, pattern, NDColorMode::RGB1)
                .unwrap()
                .unwrap();
            let r = proc.process_array(&Arc::new(arr), &pool());
            assert_eq!(
                r.output_arrays[0].data().as_slice::<u8>(),
                want.data().as_slice::<u8>(),
                "{pattern:?}"
            );
        }
    }

    /// The dimension sizes of a `w` x `h` frame in `mode`.
    fn sizes_in(mode: NDColorMode, w: usize, h: usize) -> Vec<usize> {
        match mode {
            NDColorMode::RGB1 => vec![3, w, h],
            NDColorMode::RGB2 => vec![w, 3, h],
            NDColorMode::RGB3 => vec![w, h, 3],
            _ => vec![w, h],
        }
    }

    /// A `w` x `h` frame in `mode`, u16 values from `seed`, ColorMode set.
    fn frame_in(mode: NDColorMode, w: usize, h: usize, seed: u16) -> NDArray {
        let sizes = sizes_in(mode, w, h);
        let n: usize = sizes.iter().product();
        let mut arr = NDArray::with_data(
            sizes.into_iter().map(NDDimension::new).collect(),
            NDDataBuffer::from_vec::<u16>(
                (0..n as u16)
                    .map(|i| i.wrapping_mul(37).wrapping_add(seed))
                    .collect(),
            ),
        );
        set_color_mode_attr(&mut arr, mode);
        arr
    }

    fn convert_with(pool: &NDArrayPool, src: &NDArray, target: NDColorMode) -> ProcessResult {
        let proc = ColorConvertProcessor::new(ColorConvertConfig {
            target_mode: target,
            bayer_pattern: NDBayerPattern::RGGB,
            false_color: 0,
        });
        proc.process_array(&Arc::new(src.clone()), pool)
    }

    /// C converts every pair into one output (NDPluginColorConvert.cpp:
    /// 84-535): a pool with room for that output alone converts the frame.
    #[test]
    fn every_conversion_takes_one_output_buffer() {
        use NDColorMode::{Bayer, Mono, RGB2, RGB3};
        let (w, h) = (5, 4);
        for (input, target) in [
            (RGB2, RGB3),
            (RGB3, RGB2),
            (RGB3, Mono),
            (Mono, RGB2),
            (Mono, RGB3),
            (Bayer, Mono),
            (Bayer, RGB2),
            (Bayer, RGB3),
        ] {
            let out_elems = if target == Mono { w * h } else { 3 * w * h };
            let pool = NDArrayPool::new(out_elems * 2);
            let r = convert_with(&pool, &frame_in(input, w, h, 1), target);
            assert_eq!(r.output_arrays.len(), 1, "{input:?} -> {target:?}");
            let got: Vec<usize> = r.output_arrays[0].dims.iter().map(|d| d.size).collect();
            assert_eq!(got, sizes_in(target, w, h), "{input:?} -> {target:?}");
        }
    }

    /// Each direct conversion gives what the route through RGB1 gives.
    #[test]
    fn direct_conversions_match_the_rgb1_route() {
        use NDColorMode::{Bayer, Mono, RGB1, RGB2, RGB3};
        let pool = NDArrayPool::new(0);
        let to_rgb1 = |src: &NDArray, mode| match mode {
            Mono => color::mono_to_rgb(&pool, src, RGB1).unwrap(),
            Bayer => convert_bayer(&pool, src, NDBayerPattern::RGGB, RGB1)
                .unwrap()
                .unwrap(),
            RGB1 => src.clone(),
            _ => color::convert_rgb_layout(&pool, src, mode, RGB1).unwrap(),
        };
        let from_rgb1 = |rgb1: &NDArray, target| match target {
            Mono => color::rgb_to_mono(&pool, rgb1, RGB1).unwrap(),
            RGB1 => rgb1.clone(),
            _ => color::convert_rgb_layout(&pool, rgb1, RGB1, target).unwrap(),
        };
        // 131 columns reach the lane paths.
        for ((w, h), input) in [(5, 4), (131, 5)]
            .into_iter()
            .flat_map(|wh| [Mono, Bayer, RGB1, RGB2, RGB3].map(|i| (wh, i)))
        {
            for target in [Mono, RGB1, RGB2, RGB3] {
                if input == target {
                    continue;
                }
                let src = frame_in(input, w, h, 3);
                let want = from_rgb1(&to_rgb1(&src, input), target);
                let r = convert_with(&pool, &src, target);
                assert_eq!(
                    r.output_arrays[0].data().as_slice::<u16>(),
                    want.data().as_slice::<u16>(),
                    "{input:?} -> {target:?} {w}x{h}"
                );
            }
        }
    }

    /// C takes the input's dimension records along on every conversion, each
    /// axis to its place in the output, and leaves a colour axis the input has
    /// none of as allocated (NDPluginColorConvert.cpp:94-101, 195-258,
    /// 382-389, 449-456, 522-527).
    #[test]
    fn every_conversion_carries_the_input_dims() {
        use NDColorMode::{Bayer, Mono, RGB1, RGB2, RGB3};
        type Record = (usize, usize, usize, bool);
        let pool = NDArrayPool::new(0);
        let marked = |mode| {
            let mut arr = frame_in(mode, 4, 2, 0);
            for (i, d) in arr.dims.iter_mut().enumerate() {
                d.offset = 10 + i;
                d.binning = 2 + i;
                d.reverse = i == 1;
            }
            arr
        };
        let records = |arr: &NDArray| -> Vec<Record> {
            arr.dims
                .iter()
                .map(|d| (d.size, d.offset, d.binning, d.reverse))
                .collect()
        };
        // Each layout's (x, y, colour) dimension index.
        let axes = |mode| match mode {
            RGB1 => [1, 2, 0],
            RGB2 => [0, 2, 1],
            _ => [0, 1, 2],
        };
        let want = |src: &NDArray, input, target| {
            let from = records(src);
            let mut want = vec![(3, 0, 1, false); if target == Mono { 2 } else { 3 }];
            for (to, axis) in axes(target).into_iter().zip(axes(input)) {
                if let (Some(to), Some(&from)) = (want.get_mut(to), from.get(axis)) {
                    *to = from;
                }
            }
            want
        };
        for input in [Mono, Bayer, RGB1, RGB2, RGB3] {
            for target in [Mono, RGB1, RGB2, RGB3] {
                if input == target {
                    continue;
                }
                let src = marked(input);
                let r = convert_with(&pool, &src, target);
                assert_eq!(
                    records(&r.output_arrays[0]),
                    want(&src, input, target),
                    "{input:?} -> {target:?}"
                );
            }
        }
        let src = NDArray::with_data(
            marked(Mono).dims.clone(),
            NDDataBuffer::from_vec(vec![0u8; 8]),
        );
        for target in [RGB1, RGB2, RGB3] {
            let out = false_color_mono_to_rgb(&pool, &src, 1, target)
                .unwrap()
                .unwrap();
            assert_eq!(records(&out), want(&src, Mono, target), "false {target:?}");
        }
    }

    /// C demosaics every data type (NDPluginColorConvert.cpp:580-610); for
    /// non-negative whole values that fit `unsigned int` every type gives
    /// the UInt16 result, and a fractional own channel truncates (`:261`).
    #[test]
    fn bayer_converts_every_data_type() {
        let (w, h) = (6, 5);
        let vals: Vec<u16> = (0..(w * h) as u16).map(|i| i * 37 % 100).collect();
        let frame = |data: NDDataBuffer| {
            let mut arr = NDArray::with_data(vec![NDDimension::new(w), NDDimension::new(h)], data);
            set_color_mode_attr(&mut arr, NDColorMode::Bayer);
            arr
        };
        let pool = NDArrayPool::new(0);
        for target in [NDColorMode::RGB1, NDColorMode::Mono] {
            let want: Vec<f64> = {
                let r = convert_with(&pool, &frame(NDDataBuffer::from_vec(vals.clone())), target);
                let NDDataView::U16(v) = r.output_arrays[0].data().view() else {
                    panic!("u16 in, u16 out");
                };
                v.iter().map(|&x| x as f64).collect()
            };
            macro_rules! each {
                ($($t:ty),*) => {$(
                    let data = NDDataBuffer::from_vec::<$t>(vals.iter().map(|&v| v as $t).collect());
                    let r = convert_with(&pool, &frame(data), target);
                    let got: Vec<f64> = (0..want.len())
                        .map(|i| r.output_arrays[0].data().get_as_f64(i).unwrap())
                        .collect();
                    assert_eq!(got, want, "{} {target:?}", stringify!($t));
                )*};
            }
            each!(i8, i16, i32, u32, i64, u64, f32, f64);
        }
        let mut data: Vec<f32> = vec![0.0; w * h];
        data[0] = 2.7;
        let r = convert_with(
            &pool,
            &frame(NDDataBuffer::from_vec(data)),
            NDColorMode::RGB1,
        );
        assert_eq!(r.output_arrays[0].data().get_as_f64(0), Some(2.0));
    }

    #[test]
    fn test_register_params_seeds_the_processor_color_mode_out() {
        // NDPluginColorConvert.cpp:661 seeds ColorModeOut; FalseColor stays
        // undefined.
        use asyn_rs::port::InterfaceMask;
        use asyn_rs::port::{PortDriverBase, PortFlags};
        for target_mode in [NDColorMode::Mono, NDColorMode::RGB1] {
            let mut base = PortDriverBase::new(
                "CC_INIT",
                1,
                PortFlags::default(),
                InterfaceMask::NONE,
                InterfaceMask::NONE,
            );
            let mut proc = ColorConvertProcessor::new(ColorConvertConfig {
                target_mode,
                bayer_pattern: NDBayerPattern::RGGB,
                false_color: 0,
            });
            proc.register_params(&mut base).unwrap();
            let reason = |name: &str| base.find_param(name).unwrap();
            assert_eq!(
                base.get_int32_param(reason("COLOR_MODE_OUT"), 0).unwrap(),
                target_mode as i32
            );
            assert!(base.get_int32_param(reason("FALSE_COLOR"), 0).is_err());
        }
    }

    #[test]
    fn test_color_convert_processor_bayer() {
        let config = ColorConvertConfig {
            target_mode: NDColorMode::RGB1,
            bayer_pattern: NDBayerPattern::RGGB,
            false_color: 0,
        };
        let proc = ColorConvertProcessor::new(config);
        let pool = NDArrayPool::new(1_000_000);

        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for i in 0..16 {
                v[i] = 128;
            }
        }

        let result = proc.process_array(&Arc::new(arr), &pool);
        assert_eq!(result.output_arrays.len(), 1);
        assert_eq!(result.output_arrays[0].dims[0].size, 3); // RGB color dim
    }

    #[test]
    fn test_false_color_conversion() {
        let config = ColorConvertConfig {
            target_mode: NDColorMode::RGB1,
            bayer_pattern: NDBayerPattern::RGGB,
            false_color: 1,
        };
        let proc = ColorConvertProcessor::new(config);
        let pool = NDArrayPool::new(1_000_000);

        // Create a 4x4 mono UInt8 image with a gradient
        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for i in 0..16 {
                v[i] = (i * 17) as u8; // 0, 17, 34, ... 255
            }
        }

        let result = proc.process_array(&Arc::new(arr), &pool);
        assert_eq!(result.output_arrays.len(), 1);
        let out = &result.output_arrays[0];
        assert_eq!(out.dims.len(), 3);
        assert_eq!(out.dims[0].size, 3); // color
        assert_eq!(out.dims[1].size, 4); // x
        assert_eq!(out.dims[2].size, 4); // y

        // false_color=1 selects the Rainbow LUT (NDPluginColorConvert.cpp:62-66).
        // Pixel 0 (value=0) -> Rainbow[0]=(0,0,0); the old jet LUT gave B=127 here.
        if let NDDataView::U8(v) = out.data().view() {
            assert_eq!([v[0], v[1], v[2]], RAINBOW_COLOR_MAP[0]);
            assert_eq!([v[0], v[1], v[2]], [0, 0, 0]);
            // Last pixel (value=255) -> Rainbow[255]=(255,255,255).
            let last = 15 * 3;
            assert_eq!([v[last], v[last + 1], v[last + 2]], RAINBOW_COLOR_MAP[255]);
        } else {
            panic!("expected UInt8 output");
        }
    }

    #[test]
    fn test_false_color_iron_table() {
        let config = ColorConvertConfig {
            target_mode: NDColorMode::RGB1,
            bayer_pattern: NDBayerPattern::RGGB,
            false_color: 2,
        };
        let proc = ColorConvertProcessor::new(config);
        let pool = NDArrayPool::new(1_000_000);

        // 2x1 mono image with values 0 and 192 to probe distinct Iron entries.
        let mut arr = NDArray::new(
            vec![NDDimension::new(2), NDDimension::new(1)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            v[0] = 0;
            v[1] = 192;
        }

        let result = proc.process_array(&Arc::new(arr), &pool);
        let out = &result.output_arrays[0];
        if let NDDataView::U8(v) = out.data().view() {
            // false_color=2 selects Iron (NDPluginColorConvert.cpp:68-72).
            assert_eq!([v[0], v[1], v[2]], IRON_COLOR_MAP[0]);
            assert_eq!([v[3], v[4], v[5]], IRON_COLOR_MAP[192]);
            // Iron[192]=(192,160,64) differs from the Rainbow table at the same index.
            assert_eq!([v[3], v[4], v[5]], [192, 160, 64]);
            assert_ne!(IRON_COLOR_MAP[192], RAINBOW_COLOR_MAP[192]);
        } else {
            panic!("expected UInt8 output");
        }
    }

    #[test]
    fn test_r6_66_false_color_int8_uses_low_byte_index() {
        // R6-66 / NDPluginColorConvert.cpp:59-60 — C reads the FalseColor
        // parameter for NDInt8 as well as NDUInt8, and indexes the map with
        // `(unsigned char)*pIn` (:108), so a negative epicsInt8 selects entries
        // 128..=255. The LUT bytes are memcpy'd into epicsInt8 cells, so an
        // entry above 127 lands as a negative sample.
        let config = ColorConvertConfig {
            target_mode: NDColorMode::RGB1,
            bayer_pattern: NDBayerPattern::RGGB,
            false_color: 2,
        };
        let proc = ColorConvertProcessor::new(config);
        let pool = NDArrayPool::new(1_000_000);

        let mut arr = NDArray::new(
            vec![NDDimension::new(2), NDDimension::new(1)],
            NDDataType::Int8,
        );
        if let NDDataViewMut::I8(v) = arr.data_mut().view_mut() {
            v[0] = 0;
            v[1] = -64; // (unsigned char)(-64) == 192
        }

        let result = proc.process_array(&Arc::new(arr), &pool);
        let out = &result.output_arrays[0];
        let NDDataView::I8(v) = out.data().view() else {
            panic!("Int8 input must stay Int8 (C allocates with pArray->dataType)");
        };
        let e0 = IRON_COLOR_MAP[0];
        let e192 = IRON_COLOR_MAP[192]; // (192, 160, 64)
        assert_eq!(
            [v[0], v[1], v[2]],
            [e0[0] as i8, e0[1] as i8, e0[2] as i8],
            "Int8 mono must be colormapped, not replicated to grayscale"
        );
        assert_eq!(
            [v[3], v[4], v[5]],
            [e192[0] as i8, e192[1] as i8, e192[2] as i8]
        );
        assert_eq!(v[3], -64, "LUT byte 192 reinterpreted as epicsInt8");
    }

    #[test]
    fn test_r6_66_false_color_ignored_for_uint16() {
        // C only reads FalseColor for 8-bit arrays (NDPluginColorConvert.cpp:59);
        // for a UInt16 mono frame the local `falseColor` stays 0 (:45) and the
        // grayscale replication runs. Rust must match — no colormap here.
        let config = ColorConvertConfig {
            target_mode: NDColorMode::RGB1,
            bayer_pattern: NDBayerPattern::RGGB,
            false_color: 1,
        };
        let proc = ColorConvertProcessor::new(config);
        let pool = NDArrayPool::new(1_000_000);

        let mut arr = NDArray::new(
            vec![NDDimension::new(2), NDDimension::new(1)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            v[0] = 1000;
            v[1] = 2000;
        }

        let result = proc.process_array(&Arc::new(arr), &pool);
        let out = &result.output_arrays[0];
        let NDDataView::U16(v) = out.data().view() else {
            panic!("expected UInt16 output");
        };
        assert_eq!(v[..6], [1000, 1000, 1000, 2000, 2000, 2000]);
    }

    #[test]
    fn test_rgb1_to_rgb2_conversion() {
        let config = ColorConvertConfig {
            target_mode: NDColorMode::RGB2,
            bayer_pattern: NDBayerPattern::RGGB,
            false_color: 0,
        };
        let proc = ColorConvertProcessor::new(config);
        let pool = NDArrayPool::new(1_000_000);

        // Create RGB1 image: dims [3, 4, 4]
        let mut arr = NDArray::new(
            vec![
                NDDimension::new(3),
                NDDimension::new(4),
                NDDimension::new(4),
            ],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for i in 0..v.len() {
                v[i] = (i % 256) as u8;
            }
        }
        // The layout is declared, not guessed from the size-3 dimension
        // (NDPluginColorConvert.cpp:54-55).
        set_color_mode_attr(&mut arr, NDColorMode::RGB1);

        let result = proc.process_array(&Arc::new(arr), &pool);
        assert_eq!(result.output_arrays.len(), 1);
        let out = &result.output_arrays[0];
        assert_eq!(out.dims.len(), 3);
        // RGB2 has color dim in position 1
        assert_eq!(out.dims[1].size, 3);
    }

    #[test]
    fn test_rgb2_to_mono_conversion() {
        let config = ColorConvertConfig {
            target_mode: NDColorMode::Mono,
            bayer_pattern: NDBayerPattern::RGGB,
            false_color: 0,
        };
        let proc = ColorConvertProcessor::new(config);
        let pool = NDArrayPool::new(1_000_000);

        // Create RGB2 image: dims [4, 3, 4]
        let mut arr = NDArray::new(
            vec![
                NDDimension::new(4),
                NDDimension::new(3),
                NDDimension::new(4),
            ],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for i in 0..v.len() {
                v[i] = 128;
            }
        }
        // The layout is declared, not guessed from the size-3 dimension
        // (NDPluginColorConvert.cpp:54-55).
        set_color_mode_attr(&mut arr, NDColorMode::RGB2);

        let result = proc.process_array(&Arc::new(arr), &pool);
        assert_eq!(result.output_arrays.len(), 1);
        let out = &result.output_arrays[0];
        // Mono output should be 2D
        assert_eq!(out.dims.len(), 2);
    }

    /// A size-3 dimension is not a color mode. C reads the source mode from the
    /// `ColorMode` attribute alone (NDPluginColorConvert.cpp:54-55); with none
    /// present the mode is the initialiser, `NDColorModeMono` (:44), whatever the
    /// dimensions look like.
    #[test]
    fn r9_80_dims_never_imply_a_color_mode() {
        for dims in [
            vec![
                NDDimension::new(3),
                NDDimension::new(4),
                NDDimension::new(4),
            ],
            vec![
                NDDimension::new(4),
                NDDimension::new(3),
                NDDimension::new(4),
            ],
            vec![
                NDDimension::new(4),
                NDDimension::new(4),
                NDDimension::new(3),
            ],
            vec![NDDimension::new(4), NDDimension::new(4)],
        ] {
            let arr = NDArray::new(dims, NDDataType::UInt8);
            assert_eq!(
                arr.info().color_mode,
                NDColorMode::Mono,
                "no ColorMode attribute -> Mono, never an RGB layout guessed from a \
                 size-3 dimension"
            );
        }
    }

    /// C `getAttributes(pArrayOut->pAttributeList)` (NDPluginColorConvert.cpp
    /// :540-545): the plugin's set reaches a converted and an unconverted
    /// output, and on a converted one its own ColorMode is added after it.
    #[test]
    fn the_plugin_attributes_file_reaches_both_outputs() {
        use crate::test_util::{publish, with_attributes_file};
        use ad_core_rs::attributes::NDAttrValue;
        let xml = r#"<Attributes>
            <Attribute name="Site" type="CONST" source="BL7"/>
            <Attribute name="ColorMode" type="CONST" source="9"/>
        </Attributes>"#;
        let input = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        let value = |a: &NDArray, name: &str| a.attributes.get(name).map(|a| a.value.clone());
        for (port, target, color_mode) in [
            ("CC_ATTR_RGB", NDColorMode::RGB1, NDAttrValue::Int32(2)),
            (
                "CC_ATTR_SAME",
                NDColorMode::Mono,
                NDAttrValue::String("9".into()),
            ),
        ] {
            let proc = ColorConvertProcessor::new(ColorConvertConfig {
                target_mode: target,
                bayer_pattern: NDBayerPattern::RGGB,
                false_color: 0,
            });
            let (handle, mut rx, _jh) = with_attributes_file(port, proc, xml);
            publish(&handle, &input);
            let out = rx.blocking_recv().unwrap();
            assert_eq!(value(&out, "Site"), Some(NDAttrValue::String("BL7".into())));
            assert_eq!(value(&out, "ColorMode"), Some(color_mode));
        }
    }

    #[test]
    fn test_same_mode_passthrough() {
        let config = ColorConvertConfig {
            target_mode: NDColorMode::Mono,
            bayer_pattern: NDBayerPattern::RGGB,
            false_color: 0,
        };
        let proc = ColorConvertProcessor::new(config);
        let pool = NDArrayPool::new(1_000_000);

        // 2D mono input with Mono target -> passthrough
        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        arr.unique_id = 42;
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for i in 0..16 {
                v[i] = i as u8;
            }
        }

        let arr = Arc::new(arr);
        let result = proc.process_array(&arr, &pool);
        assert_eq!(result.output_arrays.len(), 1);
        // C copies the unconverted input into its own pool (:540), which is
        // the buffer an AC0 plugin keeps cached.
        let out = &result.output_arrays[0];
        assert!(!Arc::ptr_eq(out, &arr));
        assert_eq!(out.pool_id(), pool.id());
        assert_eq!(out.unique_id, 42);
        let NDDataView::U8(v) = out.data().view() else {
            panic!("expected U8 buffer");
        };
        assert_eq!(v, (0..16).collect::<Vec<u8>>().as_slice());
    }

    fn set_color_mode_attr(arr: &mut NDArray, mode: NDColorMode) {
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        arr.attributes.add(NDAttribute::new_static(
            "ColorMode",
            String::new(),
            NDAttrSource::Driver,
            NDAttrValue::Int32(mode as i32),
        ));
    }

    #[test]
    fn test_bayer_to_mono_via_rgb1() {
        let config = ColorConvertConfig {
            target_mode: NDColorMode::Mono,
            bayer_pattern: NDBayerPattern::RGGB,
            false_color: 0,
        };
        let proc = ColorConvertProcessor::new(config);
        let pool = NDArrayPool::new(1_000_000);

        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        set_color_mode_attr(&mut arr, NDColorMode::Bayer);
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for i in 0..16 {
                v[i] = 128;
            }
        }

        let result = proc.process_array(&Arc::new(arr), &pool);
        assert_eq!(result.output_arrays.len(), 1);
        assert_eq!(result.output_arrays[0].dims.len(), 2);
    }

    /// C converts nothing to or from YUV: the input goes on unchanged with
    /// its own ColorMode (NDPluginColorConvert.cpp:536-540).
    #[test]
    fn yuv_targets_and_inputs_pass_through() {
        let pool = NDArrayPool::new(1_000_000);
        let rgb1 = |mode| {
            let mut arr = NDArray::with_data(
                vec![
                    NDDimension::new(3),
                    NDDimension::new(2),
                    NDDimension::new(2),
                ],
                NDDataBuffer::from_vec::<u8>((0..12).collect()),
            );
            set_color_mode_attr(&mut arr, mode);
            arr
        };
        let cases = [
            (NDColorMode::RGB1, NDColorMode::YUV444),
            (NDColorMode::RGB1, NDColorMode::YUV422),
            (NDColorMode::RGB1, NDColorMode::YUV411),
            (NDColorMode::YUV444, NDColorMode::RGB1),
            (NDColorMode::YUV422, NDColorMode::Mono),
            (NDColorMode::YUV411, NDColorMode::RGB2),
        ];
        for (input, target) in cases {
            let proc = ColorConvertProcessor::new(ColorConvertConfig {
                target_mode: target,
                bayer_pattern: NDBayerPattern::RGGB,
                false_color: 0,
            });
            let src = rgb1(input);
            let r = proc.process_array(&Arc::new(src.clone()), &pool);
            let out = &r.output_arrays[0];
            assert_eq!(out.data().as_slice::<u8>(), src.data().as_slice::<u8>());
            assert_eq!(out.dims.len(), 3, "{input:?} -> {target:?}");
            assert_eq!(
                out.attributes.get("ColorMode").unwrap().value,
                ad_core_rs::attributes::NDAttrValue::Int32(input as i32),
                "{input:?} -> {target:?}"
            );
        }
    }

    /// A ColorModeOut or a ColorMode attribute outside 0-7 matches no C
    /// `switch` case: the input goes on (NDPluginColorConvert.cpp:536-540).
    #[test]
    fn out_of_range_color_modes_pass_through() {
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        let pool = NDArrayPool::new(1_000_000);
        let frame = |mode: i32, dims: &[usize]| {
            let mut arr = NDArray::with_data(
                dims.iter().map(|&n| NDDimension::new(n)).collect(),
                NDDataBuffer::from_vec::<u8>((0..12).collect()),
            );
            arr.attributes.add(NDAttribute::new_static(
                "ColorMode",
                String::new(),
                NDAttrSource::Driver,
                NDAttrValue::Int32(mode),
            ));
            arr
        };
        for (input, dims, target) in [(2, &[3, 2, 2][..], 8), (8, &[4, 3][..], 2)] {
            use ad_core_rs::plugin::runtime::{ParamChangeValue, PluginParamSnapshot};
            let mut proc = ColorConvertProcessor::new(ColorConvertConfig {
                target_mode: NDColorMode::Mono,
                bayer_pattern: NDBayerPattern::RGGB,
                false_color: 0,
            });
            let mut base = asyn_rs::port::PortDriverBase::new(
                "CC_RANGE",
                1,
                Default::default(),
                InterfaceMask::NONE,
                InterfaceMask::NONE,
            );
            proc.register_params(&mut base).unwrap();
            let reason = proc.color_mode_out_idx.unwrap();
            proc.on_param_change(
                reason,
                &PluginParamSnapshot {
                    enable_callbacks: true,
                    reason,
                    addr: 0,
                    value: ParamChangeValue::Int32(target),
                },
            );
            let src = frame(input, dims);
            let r = proc.process_array(&Arc::new(src.clone()), &pool);
            let out = &r.output_arrays[0];
            assert_eq!(out.dims.len(), dims.len(), "{input} -> {target}");
            assert_eq!(out.data().as_slice::<u8>(), src.data().as_slice::<u8>());
        }
    }

    #[test]
    fn test_color_mode_comes_from_the_attribute() {
        let mut arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(2)],
            NDDataType::UInt8,
        );
        assert_eq!(arr.info().color_mode, NDColorMode::Mono);

        set_color_mode_attr(&mut arr, NDColorMode::YUV422);
        assert_eq!(arr.info().color_mode, NDColorMode::YUV422);
    }

    #[test]
    fn test_false_color_table_endpoints() {
        // Both ADCore tables start at black and end at white (colorMaps.h).
        // The previous jet generator gave (0,0,127) at index 0 — the divergence
        // this fix closes.
        assert_eq!(RAINBOW_COLOR_MAP[0], [0, 0, 0]);
        assert_eq!(RAINBOW_COLOR_MAP[255], [255, 255, 255]);
        assert_eq!(IRON_COLOR_MAP[0], [0, 0, 0]);
        assert_eq!(IRON_COLOR_MAP[255], [255, 255, 255]);

        // Mid-table sample pins the exact ported bytes (RainbowColor at 128,
        // IronColor at 128 per colorMaps.h).
        assert_eq!(RAINBOW_COLOR_MAP[128], [4, 255, 251]);
        assert_eq!(IRON_COLOR_MAP[128], [192, 64, 64]);

        // falseColor selector matches NDPluginColorConvert.cpp:61-78.
        assert_eq!(false_color_lut(1), Some(&RAINBOW_COLOR_MAP));
        assert_eq!(false_color_lut(2), Some(&IRON_COLOR_MAP));
        assert_eq!(false_color_lut(0), None);
        assert_eq!(false_color_lut(3), None);
    }

    #[test]
    fn color_convert_output_comes_from_the_pool_and_is_reused() {
        let pool = pool();
        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            v.fill(128);
        }

        let first = convert_bayer(&pool, &arr, NDBayerPattern::RGGB, NDColorMode::RGB1)
            .unwrap()
            .unwrap();
        assert_eq!(first.pool_id(), pool.id());
        let NDDataView::U8(v) = first.data().view() else {
            panic!("expected U8 output");
        };
        assert_eq!(v.len(), 48);
        let ptr = v.as_ptr();
        drop(first);

        let second = convert_bayer(&pool, &arr, NDBayerPattern::RGGB, NDColorMode::RGB1)
            .unwrap()
            .unwrap();
        let NDDataView::U8(v) = second.data().view() else {
            panic!("expected U8 output");
        };
        assert_eq!(v.as_ptr(), ptr, "the second frame reuses the freed buffer");
        assert_eq!(pool.num_alloc_buffers(), 1);

        // The plugin itself hands the pooled frame downstream.
        let proc = ColorConvertProcessor::new(ColorConvertConfig {
            target_mode: NDColorMode::RGB1,
            bayer_pattern: NDBayerPattern::RGGB,
            false_color: 0,
        });
        set_color_mode_attr(&mut arr, NDColorMode::Bayer);
        drop(second);
        let out = proc
            .process_array(&Arc::new(arr), &pool)
            .output_arrays
            .remove(0);
        assert_eq!(out.pool_id(), pool.id());
        assert_eq!(pool.num_alloc_buffers(), 1);
    }
}
