//! An 8-bit Mono or RGB image compressed as libjpeg 9 compresses it under
//! jpeg_set_defaults, for the JPEG file writer.

use ad_core_rs::color::NDColorMode;
use ad_core_rs::error::{ADError, ADResult};
use jpeg_encoder::{Encoder, ImageBuffer, JpegColorType, SamplingFactor};

/// libjpeg's largest image width or height (jmorecfg.h).
const JPEG_MAX_DIMENSION: usize = 65500;

/// Refuses an image [`encode`] cannot take: one libjpeg refuses, or
/// `pixels` shorter than `width` x `height` in `color_mode`'s layout.
pub(crate) fn check(
    pixels: &[u8],
    width: usize,
    height: usize,
    color_mode: NDColorMode,
) -> ADResult<()> {
    // libjpeg's jpeg_start_compress refuses these (jcmaster.c:250-258)
    // through the error manager C installs, jpeg_std_error's, whose
    // error_exit ends the IOC (NDFileJPEG.cpp:311); not copied.
    if !(1..=JPEG_MAX_DIMENSION).contains(&width) || !(1..=JPEG_MAX_DIMENSION).contains(&height) {
        return Err(ADError::InvalidDimensions(format!(
            "JPEG image {width}x{height} is empty or past {JPEG_MAX_DIMENSION} pixels"
        )));
    }
    let components = if color_mode == NDColorMode::Mono {
        1
    } else {
        3
    };
    let needed = width * height * components;
    if pixels.len() < needed {
        return Err(ADError::InvalidDimensions(format!(
            "JPEG: array holds {} bytes, the {:?} layout needs {needed}",
            pixels.len(),
            color_mode
        )));
    }
    Ok(())
}

/// `pixels`, `width` x `height` in `color_mode`'s layout (Mono, RGB1, RGB2
/// or RGB3), as a JPEG file at `quality`.
pub(crate) fn encode(
    pixels: &[u8],
    width: usize,
    height: usize,
    color_mode: NDColorMode,
    quality: u8,
) -> ADResult<Vec<u8>> {
    check(pixels, width, height, color_mode)?;
    let image = JpegImage::new(pixels, width, height, color_mode);
    let mut buf = Vec::new();
    let mut encoder = Encoder::new(&mut buf, quality);
    // jpeg_set_defaults' 2x2 chroma subsampling, at every quality
    // (jcparam.c:483-486).
    encoder.set_sampling_factor(SamplingFactor::R_4_2_0);
    encoder
        .encode_image(image)
        .map_err(|e| ADError::UnsupportedConversion(format!("JPEG encode error: {}", e)))?;
    Ok(buf)
}

// libjpeg's RGB to YCbCr (jccolor.c rgb_ycc_start): 16-bit fixed point,
// Y rounded half up and Cb, Cr a hair under half.
const HALF: i32 = 1 << 15;
const CBCR_OFFSET: i32 = 128 << 16;

fn luma(r: u8, g: u8, b: u8) -> u8 {
    let (r, g, b) = (i32::from(r), i32::from(g), i32::from(b));
    ((19595 * r + 38470 * g + 7471 * b + HALF) >> 16) as u8
}

fn cb(r: u8, g: u8, b: u8) -> u8 {
    let (r, g, b) = (i32::from(r), i32::from(g), i32::from(b));
    ((-11058 * r - 21710 * g + 32768 * b + CBCR_OFFSET + HALF - 1) >> 16) as u8
}

fn cr(r: u8, g: u8, b: u8) -> u8 {
    let (r, g, b) = (i32::from(r), i32::from(g), i32::from(b));
    ((32768 * r - 27439 * g - 5329 * b + CBCR_OFFSET + HALF - 1) >> 16) as u8
}

/// libjpeg 9's DCT scaling of a 16-sample run to 8 (jcmaster.c:290-310,
/// jfdctint.c jpeg_fdct_16x16): the 16-point DCT cut to its low 8 terms and
/// taken back through the 8-point inverse, orthonormal both ways. Output
/// `i` is the sum over `n` of `taps[n][i]` times input `n`.
fn taps() -> [[f64; 8]; 16] {
    use std::f64::consts::PI;
    let scale = |k: usize, n: f64| {
        if k == 0 {
            (1.0 / n).sqrt()
        } else {
            (2.0 / n).sqrt()
        }
    };
    let mut taps = [[0.0f64; 8]; 16];
    for (n, row) in taps.iter_mut().enumerate() {
        for (i, tap) in row.iter_mut().enumerate() {
            *tap = (0..8)
                .map(|k| {
                    scale(k, 8.0) * scale(k, 16.0) / 2f64.sqrt()
                        * (((2 * i + 1) * k) as f64 * PI / 16.0).cos()
                        * (((2 * n + 1) * k) as f64 * PI / 32.0).cos()
                })
                .sum();
        }
    }
    taps
}

/// Each 16-sample block of the Cb and Cr lines filtered to 8 in `out`.
#[inline(always)]
fn halve_lines(taps: &[[f64; 8]; 16], [cb, cr]: &[Vec<f64>; 2], [cb_out, cr_out]: [&mut [f64]; 2]) {
    let (cb, _) = cb.as_chunks::<16>();
    let (cr, _) = cr.as_chunks::<16>();
    let (cb_out, _) = cb_out.as_chunks_mut::<8>();
    let (cr_out, _) = cr_out.as_chunks_mut::<8>();
    for (((cb, cr), cb_out), cr_out) in cb.iter().zip(cr).zip(cb_out).zip(cr_out) {
        let (mut cb_acc, mut cr_acc) = ([0.0f64; 8], [0.0f64; 8]);
        for ((taps, &b), &r) in taps.iter().zip(cb).zip(cr) {
            for ((cb_acc, cr_acc), &t) in cb_acc.iter_mut().zip(&mut cr_acc).zip(taps) {
                *cb_acc += t * b;
                *cr_acc += t * r;
            }
        }
        *cb_out = cb_acc;
        *cr_out = cr_acc;
    }
}

/// `v` rounded half away from zero into 0..=255. Adding 1.5 * 2^52 to the
/// whole number leaves it, exactly, in the low mantissa bits, which unlike a
/// saturating `as` cast vectorises.
#[inline(always)]
fn to_u8(v: f64) -> u8 {
    (v.round().clamp(0.0, 255.0) + 6_755_399_441_055_744.0).to_bits() as u8
}

/// The Y of a row's red, green and blue, and its Cb and Cr as the filter
/// takes them.
#[inline(always)]
fn split([r, g, b]: [&[u8]; 3], y: &mut [u8], cb_line: &mut [f64], cr_line: &mut [f64]) {
    let out = y.iter_mut().zip(cb_line.iter_mut()).zip(cr_line.iter_mut());
    for (((y, cb_out), cr_out), ((&r, &g), &b)) in out.zip(r.iter().zip(g).zip(b)) {
        *y = luma(r, g, b);
        *cb_out = f64::from(cb(r, g, b));
        *cr_out = f64::from(cr(r, g, b));
    }
}

/// A frame as C's writeFile hands it to libjpeg, a row at a time in the
/// open layout (NDFileJPEG.cpp:111-178), converted to YCbCr and its chroma
/// halved each way as libjpeg does. Int8 samples go in as their bytes.
struct JpegImage<'a> {
    pixels: &'a [u8],
    width: usize,
    height: usize,
    color_mode: NDColorMode,
    /// Y of an RGB frame.
    luma: Vec<u8>,
    /// Cb and Cr halved by [`taps`] in 16x16 blocks, edges replicated:
    /// `chroma_width` samples a row.
    chroma: [Vec<u8>; 2],
    chroma_width: usize,
}

impl<'a> JpegImage<'a> {
    fn new(pixels: &'a [u8], width: usize, height: usize, color_mode: NDColorMode) -> Self {
        let mut image = Self {
            pixels,
            width,
            height,
            color_mode,
            luma: Vec::new(),
            chroma: [Vec::new(), Vec::new()],
            chroma_width: width.div_ceil(16) * 8,
        };
        if color_mode == NDColorMode::Mono {
            return image;
        }
        #[cfg(target_arch = "x86_64")]
        if std::is_x86_feature_detected!("avx2") {
            // SAFETY: the CPU has AVX2.
            unsafe { image.convert_avx2() };
            return image;
        }
        image.convert();
        image
    }

    /// [`Self::convert`] compiled for AVX2: the same operations in the same
    /// order, so the same bytes.
    #[cfg(target_arch = "x86_64")]
    #[target_feature(enable = "avx2")]
    fn convert_avx2(&mut self) {
        self.convert();
    }

    /// Row `y`'s red, green and blue samples, taken apart into `scratch` from
    /// an interleaved frame.
    #[inline(always)]
    fn planes<'s>(&'s self, y: usize, scratch: &'s mut [Vec<u8>; 3]) -> [&'s [u8]; 3] {
        let (w, h, p) = (self.width, self.height, self.pixels);
        match self.color_mode {
            NDColorMode::RGB1 => {
                let [r, g, b] = scratch;
                let (row, _) = p[y * w * 3..][..w * 3].as_chunks::<3>();
                for (((r, g), b), &[pr, pg, pb]) in
                    r.iter_mut().zip(g.iter_mut()).zip(b.iter_mut()).zip(row)
                {
                    (*r, *g, *b) = (pr, pg, pb);
                }
                [&scratch[0][..], &scratch[1][..], &scratch[2][..]]
            }
            NDColorMode::RGB2 => [0, 1, 2].map(|c| &p[(y * 3 + c) * w..][..w]),
            _ => [0, 1, 2].map(|c| &p[(c * h + y) * w..][..w]),
        }
    }

    /// Y, and Cb and Cr halved through [`taps`]: rows first over each band
    /// of 16, then columns.
    #[inline(always)]
    fn convert(&mut self) {
        let taps = taps();
        let (w, h, out_w) = (self.width, self.height, self.chroma_width);
        let bands = h.div_ceil(16);
        let mut luma = vec![0u8; w * h];
        let mut chroma = [vec![0u8; out_w * bands * 8], vec![0u8; out_w * bands * 8]];
        let mut lines = [vec![0.0f64; out_w * 2], vec![0.0f64; out_w * 2]];
        let mut rows = [vec![0.0f64; 16 * out_w], vec![0.0f64; 16 * out_w]];
        let mut scratch = [vec![0u8; w], vec![0u8; w], vec![0u8; w]];
        for band in 0..bands {
            let height = (h - band * 16).min(16);
            for k in 0..height {
                let y = band * 16 + k;
                let [cb_line, cr_line] = &mut lines;
                let rgb = self.planes(y, &mut scratch);
                split(rgb, &mut luma[y * w..][..w], cb_line, cr_line);
                for line in &mut lines {
                    let edge = line[w - 1];
                    line[w..].fill(edge);
                }
                let [cb_rows, cr_rows] = &mut rows;
                let at = k * out_w..(k + 1) * out_w;
                halve_lines(&taps, &lines, [&mut cb_rows[at.clone()], &mut cr_rows[at]]);
            }
            for (rows, chroma) in rows.iter().zip(&mut chroma) {
                let band_out = &mut chroma[band * 8 * out_w..][..8 * out_w];
                for x in (0..out_w).step_by(4) {
                    let mut acc = [[0.0f64; 4]; 8];
                    for (n, taps) in taps.iter().enumerate() {
                        let at = n.min(height - 1) * out_w + x;
                        let src = &rows[at..at + 4];
                        for (acc, &t) in acc.iter_mut().zip(taps) {
                            for (a, &s) in acc.iter_mut().zip(src) {
                                *a += t * s;
                            }
                        }
                    }
                    for (out, acc) in band_out.chunks_exact_mut(out_w).zip(acc) {
                        for (d, a) in out[x..x + 4].iter_mut().zip(acc) {
                            *d = to_u8(a);
                        }
                    }
                }
            }
        }
        self.luma = luma;
        self.chroma = chroma;
    }
}

impl ImageBuffer for JpegImage<'_> {
    fn get_jpeg_color_type(&self) -> JpegColorType {
        if self.color_mode == NDColorMode::Mono {
            JpegColorType::Luma
        } else {
            JpegColorType::Ycbcr
        }
    }

    fn width(&self) -> u16 {
        self.width as u16
    }

    fn height(&self) -> u16 {
        self.height as u16
    }

    fn fill_buffers(&self, y: u16, buffers: &mut [Vec<u8>; 4]) {
        let (y, w) = (usize::from(y), self.width);
        if self.color_mode == NDColorMode::Mono {
            buffers[0].extend_from_slice(&self.pixels[y * w..(y + 1) * w]);
            return;
        }
        buffers[0].extend_from_slice(&self.luma[y * w..(y + 1) * w]);
        // The encoder takes a chroma sample from each 2x2 block's first
        // pixel, so every pixel of the block carries the block's.
        let at = y / 2 * self.chroma_width;
        for (buffer, chroma) in buffers[1..3].iter_mut().zip(&self.chroma) {
            let start = buffer.len();
            buffer.resize(start + w, 0);
            let (pairs, odd) = buffer[start..].as_chunks_mut::<2>();
            let chroma = &chroma[at..at + w.div_ceil(2)];
            for (pair, &c) in pairs.iter_mut().zip(chroma) {
                *pair = [c, c];
            }
            if let [last] = odd {
                *last = chroma[w / 2];
            }
        }
    }
}
