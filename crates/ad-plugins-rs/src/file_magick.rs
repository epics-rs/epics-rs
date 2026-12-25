use asyn_rs::port::InterfaceMask;
use std::borrow::Cow;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use ad_core_rs::color::{NDColorMode, convert_rgb_layout};
use ad_core_rs::error::{ADError, ADResult};
use ad_core_rs::ndarray::{NDArray, NDDataView};
use ad_core_rs::ndarray_pool::NDArrayPool;
use ad_core_rs::plugin::file_base::{NDFileOpenMode, NDFileWriter};
use ad_core_rs::plugin::file_controller::{
    FileControl, FileEnd, FilePluginController, SettingsStore, WriterSettings,
};
use ad_core_rs::plugin::runtime::{NDPluginProcess, ProcessResult};

use image::codecs::png::{CompressionType as PngCompression, FilterType as PngFilter};
use image::{DynamicImage, ImageFormat};
use parking_lot::Mutex;

/// GraphicsMagick `CompressionType` ordinals as used by C++ NDFileMagick.cpp:20
/// (`compressionTypes[]`). The `MAGICK_COMPRESS_TYPE` param indexes this list.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MagickCompression {
    None = 0,
    BZip = 1,
    Fax = 2,
    Group4 = 3,
    Jpeg = 4,
    Lzw = 5,
    Rle = 6,
    Zip = 7,
}

impl MagickCompression {
    fn from_index(idx: i32) -> Self {
        match idx {
            1 => Self::BZip,
            2 => Self::Fax,
            3 => Self::Group4,
            4 => Self::Jpeg,
            5 => Self::Lzw,
            6 => Self::Rle,
            7 => Self::Zip,
            _ => Self::None,
        }
    }
}

/// NDFileMagick: file writer using the `image` crate.
///
/// Format is determined by the file extension (PNG, JPEG, BMP, GIF, TIFF,
/// TGA and the PNM family).
/// Writes every NDArray data type, in mono and RGB color modes.
pub struct MagickWriter {
    current_path: Option<PathBuf>,
    cfg: WriterSettings<MagickSettings>,
}

/// The settings C `writeFile` reads from the param library
/// (NDFileMagick.cpp:118-121).
#[derive(Clone)]
struct MagickSettings {
    quality: u8,
    bit_depth: u32,
    compress_type: MagickCompression,
}

impl MagickWriter {
    pub fn new() -> Self {
        Self {
            current_path: None,
            cfg: WriterSettings::new(MagickSettings {
                quality: 100,
                // 0 = keep the native depth of the NDArray data type. GraphicsMagick
                // `image.depth(0)` is likewise a no-op; an explicit 8/16/32 forces
                // the output sample depth.
                bit_depth: 0,
                compress_type: MagickCompression::None,
            }),
        }
    }

    pub fn set_quality(&mut self, q: u8) {
        self.cfg.store().update(|s| s.quality = q);
    }

    pub fn set_bit_depth(&mut self, depth: u32) {
        self.cfg.store().update(|s| s.bit_depth = depth);
    }

    pub fn set_compress_type(&mut self, idx: i32) {
        self.cfg
            .store()
            .update(|s| s.compress_type = MagickCompression::from_index(idx));
    }

    /// C's `openFile` structure chain (NDFileMagick.cpp:71-95).
    ///
    /// The ColorMode *attribute* is the only source of truth, defaulting to Mono
    /// when it is absent — C `this->colorMode = NDColorModeMono;` (:41) overwritten
    /// only by the attribute (:44-45); `info().color_mode` is that rule's single
    /// owner. Each 3-D branch then requires the attribute to name the layout, so a
    /// 3-D array with no ColorMode attribute matches nothing and C returns
    /// asynError (:90-95). Inferring the layout from the dimensions instead made
    /// such an array look like RGB1 and write a file.
    ///
    /// A 2-D frame is gray whatever the attribute says, as C's 2-D branch is
    /// (:71-75). C's writeFile then reads a Bayer or RGB1 one as red only,
    /// without the `channel(RedChannel)` that makes Mono gray (:131), so its
    /// green and blue stay 0, and an RGB2 or RGB3 one not at all (:136-139);
    /// those C bugs are not copied. And unlike
    /// NDFileTIFF.cpp:180 there is no ndims == 1 branch — a 1-D array is an error.
    fn color_mode(array: &NDArray) -> ADResult<NDColorMode> {
        let attr_mode = array.info().color_mode;
        Ok(match array.dims.as_slice() {
            [_, _] => NDColorMode::Mono,
            [c, _, _] if c.size == 3 && attr_mode == NDColorMode::RGB1 => NDColorMode::RGB1,
            [_, c, _] if c.size == 3 && attr_mode == NDColorMode::RGB2 => NDColorMode::RGB2,
            [_, _, c] if c.size == 3 && attr_mode == NDColorMode::RGB3 => NDColorMode::RGB3,
            _ => {
                return Err(ADError::InvalidDimensions(
                    "unsupported array structure".into(),
                ));
            }
        })
    }

    /// The sample depth a file of `coder` gets. JPEG, BMP, GIF and TGA write
    /// 8 bits whatever the depth. PNG writes 8 below 9 bits and 16 above
    /// (png.c:6283-6290). PNM writes 8, 16 or 32 (pnm.c:1325), and TIFF
    /// the same or 1 (tiff.c:4259-4283). A BitDepth of 0, which only an
    /// unset param has, keeps 8 for a byte type and 16 for any wider one.
    fn sample_depth(coder: Coder, bit_depth: u32, array: &NDArray) -> u32 {
        let depth = match bit_depth {
            0 if array.data().data_type().element_size() == 1 => 8,
            0 => 16,
            d => d,
        };
        match coder {
            Coder::Jpeg | Coder::Bmp | Coder::Gif | Coder::Tga => 8,
            Coder::Tiff if depth == 1 => 1,
            _ if depth <= 8 => 8,
            Coder::Pnm(_) | Coder::Tiff if depth > 16 => 32,
            _ => 16,
        }
    }

    /// The file's bytes, encoded whole before the file is created, so a
    /// failed encode leaves no file.
    fn encode(coder: Coder, px: &Pixels, depth: u32, s: &MagickSettings) -> ADResult<Vec<u8>> {
        let quality = s.quality;
        let mut buf = Vec::new();
        let mut cursor = std::io::Cursor::new(&mut buf);
        let encoded = match coder {
            Coder::Pnm(kind) => return pnm_bytes(px, kind, depth, quality),
            // Below quality 90 GraphicsMagick keeps jpeg_set_defaults' 2x2
            // chroma (jpeg.c:2353-2358), libjpeg's own; from 90 it samples
            // 1x1, which stays with the image crate's encoder, as mono does.
            Coder::Jpeg if px.rgb && quality < 90 => {
                let img = px.image(depth)?;
                let (w, h) = (px.width as usize, px.height as usize);
                return crate::jpeg_encode::encode(
                    img.as_bytes(),
                    w,
                    h,
                    NDColorMode::RGB1,
                    quality,
                );
            }
            Coder::Jpeg => px.image(depth)?.write_with_encoder(
                image::codecs::jpeg::JpegEncoder::new_with_quality(&mut cursor, quality),
            ),
            Coder::Png => {
                let img = px.image(depth)?;
                let (compression, filter) = png_settings(quality, img.color());
                img.write_with_encoder(image::codecs::png::PngEncoder::new_with_quality(
                    &mut cursor,
                    compression,
                    filter,
                ))
            }
            Coder::Tga => return tga_bytes(px),
            // The GIF encoder takes RGB only. A mono frame goes out as its
            // 8-bit steps, which is C's gray palette up to 256 levels. Above
            // that, and for every RGB frame, C reduces the image to at most
            // 256 octree colors with dithering on (gif.c:1330-1338,
            // quantize.c:2437-2473), which is not ported: rs writes the
            // steps undithered, and an RGB frame gets the gif crate's exact
            // palette up to 256 colors and NeuQuant above.
            Coder::Gif => DynamicImage::ImageRgb8(px.image(depth)?.to_rgb8())
                .write_to(&mut cursor, ImageFormat::Gif),
            // bmp.c takes CompressType only for an 8-bit palette image
            // (bmp.c:1840-1841), which NDFileMagick never makes.
            Coder::Bmp => return bmp_bytes(px),
            Coder::Tiff => return tiff_bytes(px, depth, s.compress_type, quality),
        };
        encoded.map_err(|e| ADError::UnsupportedConversion(format!("Magick encode error: {e}")))?;
        Ok(buf)
    }
}

/// The GraphicsMagick coders this writer has, picked as C picks them, by
/// the file's extension.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Coder {
    Png,
    Jpeg,
    Bmp,
    Gif,
    Tga,
    Tiff,
    Pnm(Pnm),
}

/// GraphicsMagick's PNM coders. `Any`, the PNM name itself, writes PGM for
/// the grayscale image a mono frame makes and PPM for a true-color one
/// (pnm.c:1351-1394).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Pnm {
    Pbm,
    Pgm,
    Ppm,
    Pam,
    Any,
}

impl Coder {
    /// The coder GraphicsMagick registers under `path`'s extension (jpeg.c,
    /// png.c, bmp.c, gif.c, tga.c, tiff.c, pnm.c); the image crate's own
    /// table adds .jfif and .apng, which GraphicsMagick has no coder for.
    ///
    /// GraphicsMagick writes dozens of formats this writer has no encoder
    /// for: FITS, WebP (lossy at the Quality, where the pure-Rust encoder
    /// is lossless only), XV thumbnails and the rest. Those give `None`.
    ///
    /// The same coders also take BMP2/BMP3, GIF87, PNG8 to PNG00, BIGTIFF
    /// and PTIF, each a variant with its own header, palette depth, offsets
    /// or pyramid, none of them implemented here; these give `None` too.
    fn of(path: &Path) -> Option<Self> {
        let ext = path.extension()?.to_str()?.to_ascii_lowercase();
        Some(match ext.as_str() {
            "png" => Self::Png,
            "jpg" | "jpeg" => Self::Jpeg,
            "bmp" => Self::Bmp,
            "gif" => Self::Gif,
            "tga" | "icb" | "vda" | "vst" => Self::Tga,
            "tif" | "tiff" => Self::Tiff,
            "pbm" => Self::Pnm(Pnm::Pbm),
            "pgm" => Self::Pnm(Pnm::Pgm),
            "ppm" => Self::Pnm(Pnm::Ppm),
            "pam" => Self::Pnm(Pnm::Pam),
            "pnm" => Self::Pnm(Pnm::Any),
            _ => return None,
        })
    }
}

/// A frame as GraphicsMagick holds it: the quantum of each sample (see
/// [`quanta`]), three interleaved per pixel for a color frame.
struct Pixels {
    width: u32,
    height: u32,
    rgb: bool,
    q: Vec<u32>,
}

impl Pixels {
    fn of(array: &NDArray) -> ADResult<Self> {
        let info = array.info();
        let color = MagickWriter::color_mode(array)?;
        let rgb = color != NDColorMode::Mono;
        // C's writeFile reads no pixels for RGB2 or RGB3 (NDFileMagick.cpp:136-139)
        // and writes GraphicsMagick's empty default image; that C bug is not
        // copied: the frame is converted to RGB1 and written.
        // The scratch comes from the frame's own pool (C `pArray->pNDArrayPool`),
        // or a throwaway one for a frame that has none.
        let rgb1;
        let src = if rgb && color != NDColorMode::RGB1 {
            let pool = array.pool().unwrap_or_else(|| NDArrayPool::new(0));
            rgb1 = convert_rgb_layout(&pool, array, color, NDColorMode::RGB1)?;
            &rgb1
        } else {
            array
        };
        Ok(Self {
            width: info.x_size as u32,
            height: info.y_size as u32,
            rgb,
            q: quanta(src),
        })
    }

    /// One quantum per pixel: a mono frame's own, an RGB frame's
    /// `PixelIntensityToQuantum`, Rec. 601 luma truncated (colorspace.h:35-40).
    fn gray(&self) -> Cow<'_, [u32]> {
        if !self.rgb {
            return Cow::Borrowed(&self.q);
        }
        let luma = |p: &[u32; 3]| {
            let [r, g, b] = p.map(u64::from);
            ((306 * r + 601 * g + 117 * b) / 1024) as u32
        };
        Cow::Owned(self.q.as_chunks::<3>().0.iter().map(luma).collect())
    }

    /// Three quanta per pixel: an RGB frame's own, a mono frame's gray in
    /// each.
    fn rgb(&self) -> Cow<'_, [u32]> {
        if self.rgb {
            return Cow::Borrowed(&self.q);
        }
        Cow::Owned(self.q.iter().flat_map(|&g| [g, g, g]).collect())
    }

    /// An image of `depth`-bit samples, 8 or 16.
    fn image(&self, depth: u32) -> ADResult<DynamicImage> {
        let (width, height) = (self.width, self.height);
        let mismatch = || ADError::UnsupportedConversion("image buffer size mismatch".into());
        if depth == 8 {
            let samples = self.q.iter().map(|&q| scale(q, 8) as u8).collect();
            if self.rgb {
                image::RgbImage::from_raw(width, height, samples).map(DynamicImage::ImageRgb8)
            } else {
                image::GrayImage::from_raw(width, height, samples).map(DynamicImage::ImageLuma8)
            }
            .ok_or_else(mismatch)
        } else {
            let samples = self.q.iter().map(|&q| scale(q, 16) as u16).collect();
            if self.rgb {
                image::ImageBuffer::from_raw(width, height, samples).map(DynamicImage::ImageRgb16)
            } else {
                image::ImageBuffer::from_raw(width, height, samples).map(DynamicImage::ImageLuma16)
            }
            .ok_or_else(mismatch)
        }
    }
}

/// A quantum written as a `depth`-bit sample: `ScaleQuantumToChar`,
/// `ScaleQuantumToShort` or `ScaleQuantumToLong` (image.h:93-96).
fn scale(q: u32, depth: u32) -> u32 {
    match depth {
        8 => q / 16_843_009,
        16 => q / 65_537,
        _ => q,
    }
}

/// Gray quanta as rows of 1-bit samples, eight a byte from the high bit,
/// each row padded to a byte. A quantum above half of MaxRGB is white,
/// 1 unless `miniswhite` makes 1 black (export.c:666-697).
fn bilevel_rows(gray: &[u32], width: usize, miniswhite: bool) -> Vec<u8> {
    let mut out = Vec::with_capacity(gray.len().div_ceil(8));
    for row in gray.chunks(width) {
        for eight in row.chunks(8) {
            let ones = eight
                .iter()
                .enumerate()
                .filter(|(_, q)| (**q > u32::MAX / 2) != miniswhite);
            out.push(ones.fold(0, |byte, (i, _)| byte | 0x80 >> i));
        }
    }
    out
}

/// GraphicsMagick's `WriteTIFFImage` (tiff.c:3731) for the image
/// NDFileMagick makes, whose type picks MINISBLACK for mono and RGB for
/// color (tiff.c:4136-4199). Samples are unsigned (tiff.c:4552) at
/// `depth` bits, and a mono frame at BitDepth 1 gets 1-bit samples, which
/// an RGB one does not (tiff.c:4259-4283). Strips hold libtiff's default
/// 8 KiB of rows (tiff.c:4567-4582).
///
/// CompressType maps as tiff.c:3931-3990 maps it: LZW, RLE as PackBits,
/// and Zip as Deflate at `quality / 10`, from 1 to 9, in strips of at
/// least 32 KiB (tiff.c:4603-4635); LZW and Zip difference 8- and 16-bit
/// samples horizontally first (tiff.c:4618-4623, :4785-4797).
fn tiff_bytes(
    px: &Pixels,
    depth: u32,
    compression: MagickCompression,
    quality: u8,
) -> ADResult<Vec<u8>> {
    use std::io::Write;
    use tiff::encoder::compression::{CompressionAlgorithm, Lzw, Packbits};
    use tiff::tags::{
        CompressionMethod, PhotometricInterpretation, PlanarConfiguration, Predictor, SampleFormat,
        Tag,
    };
    let method = match compression {
        // C writes JPEG-compressed strips (tiff.c:4586-4600), which no
        // pure-Rust encoder writes.
        MagickCompression::Jpeg => {
            return Err(ADError::UnsupportedConversion(
                "NDFileMagick: no encoder for JPEG-compressed TIFF".into(),
            ));
        }
        MagickCompression::Lzw => CompressionMethod::LZW,
        MagickCompression::Rle => CompressionMethod::PackBits,
        MagickCompression::Zip => CompressionMethod::Deflate,
        // C has no BZip TIFF codec (tiff.c:421-425, :3915-3923), and FAX and
        // Group 4 need the MINISWHITE photometric the image type overrides
        // (tiff.c:4218-4237): all three write uncompressed.
        MagickCompression::None
        | MagickCompression::BZip
        | MagickCompression::Fax
        | MagickCompression::Group4 => CompressionMethod::None,
    };
    let (w, h) = (px.width as usize, px.height as usize);
    let (channels, photometric) = if px.rgb {
        (3, PhotometricInterpretation::RGB)
    } else {
        (1, PhotometricInterpretation::BlackIsZero)
    };
    let bits = if px.rgb { depth.max(8) } else { depth };
    let predictor = if matches!(method, CompressionMethod::LZW | CompressionMethod::Deflate)
        && matches!(bits, 8 | 16)
    {
        Predictor::Horizontal
    } else {
        Predictor::None
    };
    let (rows, row_bytes) = if bits == 1 {
        (bilevel_rows(&px.q, w, false), w.div_ceil(8))
    } else {
        let mut samples: Vec<u32> = px.q.iter().map(|&q| scale(q, bits)).collect();
        if predictor == Predictor::Horizontal {
            let mask = (1 << bits) - 1;
            for row in samples.chunks_mut(w * channels) {
                for i in (channels..row.len()).rev() {
                    row[i] = row[i].wrapping_sub(row[i - channels]) & mask;
                }
            }
        }
        let mut rows = Vec::with_capacity(samples.len() * bits as usize / 8);
        for v in samples {
            match bits {
                8 => rows.push(v as u8),
                16 => rows.extend((v as u16).to_ne_bytes()),
                _ => rows.extend(v.to_ne_bytes()),
            }
        }
        (rows, w * channels * bits as usize / 8)
    };
    let mut rows_per_strip = (8192 / row_bytes).max(1);
    if h / rows_per_strip > 32767 {
        rows_per_strip = (h / 32768).max(1);
    }
    if method == CompressionMethod::Deflate {
        rows_per_strip = rows_per_strip.max(32 * 1024 / row_bytes);
    }
    let level = u32::from(quality / 10).clamp(1, 9);
    let compress = |strip: &[u8]| -> std::io::Result<Vec<u8>> {
        let mut out = Vec::new();
        match method {
            CompressionMethod::LZW => {
                Lzw.write_to(&mut out, strip)?;
            }
            // PackBits runs never cross a row.
            CompressionMethod::PackBits => {
                for row in strip.chunks(row_bytes) {
                    Packbits.write_to(&mut out, row)?;
                }
            }
            CompressionMethod::Deflate => {
                let mut z =
                    flate2::write::ZlibEncoder::new(&mut out, flate2::Compression::new(level));
                z.write_all(strip)?;
                z.finish()?;
            }
            _ => out.extend_from_slice(strip),
        }
        Ok(out)
    };

    let file = || -> tiff::TiffResult<Vec<u8>> {
        let mut buf = std::io::Cursor::new(Vec::new());
        let mut tiff = tiff::encoder::TiffEncoder::new(&mut buf)?;
        let mut dir = tiff.image_directory()?;
        let (mut offsets, mut counts) = (Vec::new(), Vec::new());
        for strip in rows.chunks(rows_per_strip * row_bytes) {
            let strip = compress(strip)?;
            offsets.push(u32::try_from(dir.write_data(&strip[..])?)?);
            counts.push(u32::try_from(strip.len())?);
        }
        dir.write_tag(Tag::ImageWidth, px.width)?;
        dir.write_tag(Tag::ImageLength, px.height)?;
        dir.write_tag(Tag::BitsPerSample, &[bits as u16; 3][..channels])?;
        dir.write_tag(Tag::Compression, method)?;
        dir.write_tag(Tag::PhotometricInterpretation, photometric)?;
        if predictor == Predictor::Horizontal {
            dir.write_tag(Tag::Predictor, predictor)?;
        }
        dir.write_tag(Tag::StripOffsets, &offsets[..])?;
        dir.write_tag(Tag::SamplesPerPixel, channels as u16)?;
        dir.write_tag(Tag::RowsPerStrip, u32::try_from(rows_per_strip)?)?;
        dir.write_tag(Tag::StripByteCounts, &counts[..])?;
        dir.write_tag(Tag::PlanarConfiguration, PlanarConfiguration::Chunky)?;
        let uint = SampleFormat::Uint.to_u16();
        dir.write_tag(Tag::SampleFormat, &[uint; 3][..channels])?;
        dir.finish()?;
        Ok(buf.into_inner())
    };
    file().map_err(|e| ADError::UnsupportedConversion(format!("Magick TIFF encode error: {e}")))
}

/// GraphicsMagick's `WritePNMImage` (pnm.c:1278): the raw forms at
/// `depth`-bit big-endian samples (export.c:3331), and at Quality 0 the
/// ASCII forms (pnm.c:1396-1425).
fn pnm_bytes(px: &Pixels, kind: Pnm, depth: u32, quality: u8) -> ADResult<Vec<u8>> {
    let (w, h) = (px.width, px.height);
    let ascii = quality == 0;
    let maxval = match depth {
        8 => 255,
        16 => 65_535,
        _ => u32::MAX,
    };
    let raw = |out: &mut Vec<u8>, samples: &[u32]| {
        for &q in samples {
            let v = scale(q, depth);
            match depth {
                8 => out.push(v as u8),
                16 => out.extend((v as u16).to_be_bytes()),
                _ => out.extend(v.to_be_bytes()),
            }
        }
    };
    let mut out = Vec::new();
    match kind {
        // C dithers the frame to two colors first (pnm.c:1482,
        // image.c:3139-3150), which this writer does not do.
        Pnm::Pbm if ascii => {
            return Err(ADError::UnsupportedConversion(
                "NDFileMagick: no encoder for ASCII PBM (Quality 0)".into(),
            ));
        }
        Pnm::Pbm => {
            out.extend(format!("P4\n{w} {h}\n").bytes());
            out.extend(bilevel_rows(&px.gray(), w as usize, true));
        }
        Pnm::Pgm | Pnm::Ppm | Pnm::Any => {
            let gray = match kind {
                Pnm::Any => !px.rgb,
                _ => kind == Pnm::Pgm,
            };
            let samples = if gray { px.gray() } else { px.rgb() };
            let magic = match (gray, ascii) {
                (true, false) => "P5",
                (false, false) => "P6",
                (true, true) => "P2",
                (false, true) => "P3",
            };
            out.extend(format!("{magic}\n{w} {h}\n{maxval}\n").bytes());
            if ascii {
                use std::io::Write as _;
                // Twelve samples a line, as pnm.c:1592 and :1687 break them.
                // PGM puts the space after an 8-bit value and before a wider
                // one (:1576-1588), PPM after every value (:1652-1672).
                let space_before = gray && depth > 8;
                for line in samples.chunks(12) {
                    for &q in line {
                        let v = scale(q, depth);
                        let _ = if space_before {
                            write!(out, " {v}")
                        } else {
                            write!(out, "{v} ")
                        };
                    }
                    out.push(b'\n');
                }
            } else {
                raw(&mut out, &samples);
            }
        }
        // C labels a grayscale PAM BLACKANDWHITE at any MAXVAL (pnm.c:1852),
        // the bilevel tuple type its own reader takes as monochrome
        // (pnm.c:426-430); GRAYSCALE is the tuple type of a gray image.
        Pnm::Pam => {
            let (samples, channels, tuple) = if px.rgb {
                (px.rgb(), 3, "RGB")
            } else {
                (px.gray(), 1, "GRAYSCALE")
            };
            out.extend(
                format!(
                    "P7\nWIDTH {w}\nHEIGHT {h}\nDEPTH {channels}\nMAXVAL {maxval}\nTUPLTYPE {tuple}\nENDHDR\n"
                )
                .bytes(),
            );
            raw(&mut out, &samples);
        }
    }
    Ok(out)
}

/// GraphicsMagick's `WriteTGAImage` (tga.c:759) for the image NDFileMagick
/// makes: uncompressed 8-bit gray for a mono frame, whose image type is
/// GrayscaleType (tga.c:851), and 24-bit BGR for an RGB one. The attribute
/// byte is 0, so rows run from the bottom (tga.c:911, :1003).
fn tga_bytes(px: &Pixels) -> ADResult<Vec<u8>> {
    // C casts each side to 16 bits (tga.c:908-909), a header that does not
    // describe the pixels; such a frame is refused instead.
    let side = |n: u32| {
        u16::try_from(n).map_err(|_| {
            ADError::UnsupportedConversion(format!("NDFileMagick: TGA side {n} exceeds 65535"))
        })
    };
    let (w, h) = (side(px.width)?, side(px.height)?);
    let (image_type, bits, channels) = if px.rgb { (2, 24, 3) } else { (3, 8, 1) };
    let samples = if px.rgb { px.rgb() } else { px.gray() };
    let mut out = vec![0, 0, image_type, 0, 0, 0, 0, 0, 0, 0, 0, 0];
    out.extend(w.to_le_bytes());
    out.extend(h.to_le_bytes());
    out.extend([bits, 0]);
    let byte = |q: u32| scale(q, 8) as u8;
    for row in samples.chunks(usize::from(w).max(1) * channels).rev() {
        if px.rgb {
            for p in row.chunks(3) {
                out.extend([byte(p[2]), byte(p[1]), byte(p[0])]);
            }
        } else {
            out.extend(row.iter().map(|&q| byte(q)));
        }
    }
    Ok(out)
}

/// GraphicsMagick's `WriteBMPImage` (bmp.c:1521) for the image
/// NDFileMagick makes, DirectClass in either color mode, so a mono frame is
/// 24-bit as well: BGR rows from the bottom, each padded to 4 bytes, under
/// a 40-byte header at 2925 pixels a meter (bmp.c:1629-1690, :1803-1826).
fn bmp_bytes(px: &Pixels) -> ADResult<Vec<u8>> {
    // C refuses a side past i32 (bmp.c:1684); a file past 4 GiB, whose size
    // C writes wrapped, is refused as well.
    let too_big = || ADError::UnsupportedConversion("NDFileMagick: frame too large for BMP".into());
    let width = i32::try_from(px.width).map_err(|_| too_big())?;
    let height = i32::try_from(px.height).map_err(|_| too_big())?;
    let row = (px.width as usize * 3).next_multiple_of(4);
    let image_size = u32::try_from(row * px.height as usize)
        .ok()
        .filter(|&n| n <= u32::MAX - 54)
        .ok_or_else(too_big)?;
    let mut out = Vec::with_capacity(54 + image_size as usize);
    out.extend(b"BM");
    out.extend((54 + image_size).to_le_bytes());
    out.extend(0u32.to_le_bytes());
    out.extend(54u32.to_le_bytes());
    out.extend(40u32.to_le_bytes());
    out.extend(width.to_le_bytes());
    out.extend(height.to_le_bytes());
    out.extend(1u16.to_le_bytes());
    out.extend(24u16.to_le_bytes());
    out.extend(0u32.to_le_bytes());
    out.extend(image_size.to_le_bytes());
    out.extend(2925u32.to_le_bytes());
    out.extend(2925u32.to_le_bytes());
    out.extend([0; 8]);
    let rgb = px.rgb();
    for line in rgb.chunks((px.width as usize * 3).max(1)).rev() {
        for p in line.chunks(3) {
            out.extend([p[2], p[1], p[0]].map(|q| scale(q, 8) as u8));
        }
        out.resize(out.len() + row - line.len(), 0);
    }
    Ok(out)
}

/// GraphicsMagick's PNG deflate level and row filter, both from the
/// quality; CompressType plays no part (png.c:6919-6977). Below quality 10
/// C deflates Huffman-only at level 2, which the encoder does not offer:
/// plain level 2 there, the same pixels in a different size.
fn png_settings(quality: u8, color: image::ColorType) -> (PngCompression, PngFilter) {
    let compression = PngCompression::Level(if quality > 9 {
        (quality / 10).min(9)
    } else {
        2
    });
    let filter = match quality % 10 {
        0 => PngFilter::NoFilter,
        1 => PngFilter::Sub,
        2 => PngFilter::Up,
        3 => PngFilter::Avg,
        4 => PngFilter::Paeth,
        5 if !color.has_color() || quality < 50 => PngFilter::NoFilter,
        _ => PngFilter::Adaptive,
    };
    (compression, filter)
}

/// GraphicsMagick's quantum of each element: `ConstituteImage` scales the
/// storage type NDFileMagick picks (NDFileMagick.cpp:47-67) onto
/// 0..=MaxRGB (constitute.c:466-509), MaxRGB being `u32::MAX` at the
/// QuantumDepth 32 of ADSupport's Linux build (magick_config_Linux.h:538,
/// image.h:87-96). Signed elements are read as unsigned, as C does.
fn quanta(array: &NDArray) -> Vec<u32> {
    const CHAR: u32 = 16_843_009;
    const SHORT: u32 = 65_537;
    match array.data().view() {
        NDDataView::U8(v) => v.iter().map(|&x| u32::from(x) * CHAR).collect(),
        NDDataView::I8(v) => v.iter().map(|&x| u32::from(x as u8) * CHAR).collect(),
        NDDataView::U16(v) => v.iter().map(|&x| u32::from(x) * SHORT).collect(),
        NDDataView::I16(v) => v.iter().map(|&x| u32::from(x as u16) * SHORT).collect(),
        NDDataView::U32(v) => v.to_vec(),
        NDDataView::I32(v) => v.iter().map(|&x| x as u32).collect(),
        // C's LongPixel is read as an LP64 `unsigned long`, whose quantum
        // keeps the low 32 bits (constitute.c:487-492, image.h:91), so a
        // value from 2^32 wraps. Clipped here instead, as floats are.
        NDDataView::U64(v) => v
            .iter()
            .map(|&x| x.min(u64::from(u32::MAX)) as u32)
            .collect(),
        NDDataView::I64(v) => v
            .iter()
            .map(|&x| (x as u64).min(u64::from(u32::MAX)) as u32)
            .collect(),
        NDDataView::F32(v) => v.iter().map(|&x| unit_quantum(f64::from(x))).collect(),
        NDDataView::F64(v) => v.iter().map(|&x| unit_quantum(x)).collect(),
    }
}

/// `RoundDoubleToQuantum(MaxRGB * v)` (constitute.c:494-509, image.h:132):
/// 0 to 1 spans the quantum, below is black and above is white.
fn unit_quantum(v: f64) -> u32 {
    let q = f64::from(u32::MAX) * v;
    if q < 0.0 {
        0
    } else if q > f64::from(u32::MAX) {
        u32::MAX
    } else {
        (q + 0.5) as u32
    }
}

impl NDFileWriter for MagickWriter {
    fn open_file(&mut self, path: &Path, mode: NDFileOpenMode, _array: &NDArray) -> ADResult<()> {
        // NDFileMagick.cpp:35-38
        mode.refuse_read_or_append("NDFileMagick")?;
        self.current_path = Some(path.to_path_buf());
        Ok(())
    }

    fn write_file(&mut self, array: &Arc<NDArray>) -> ADResult<()> {
        let path = self
            .current_path
            .as_ref()
            .ok_or_else(|| ADError::UnsupportedConversion("no file open".into()))?;
        self.cfg.refresh();

        // Refused before anything reaches the disk.
        let coder = Coder::of(path).ok_or_else(|| {
            ADError::UnsupportedConversion(format!(
                "NDFileMagick: no encoder for {}",
                path.display()
            ))
        })?;
        let depth = Self::sample_depth(coder, self.cfg.bit_depth, array);
        let buf = Self::encode(coder, &Pixels::of(array)?, depth, &self.cfg)?;
        std::fs::write(path, &buf)?;

        Ok(())
    }

    /// C `readFile` returns asynError (NDFileMagick.cpp:163-168).
    fn read_file(&mut self, _pool: &NDArrayPool) -> ADResult<NDArray> {
        Err(ADError::UnsupportedConversion(
            "NDFileMagick cannot read".into(),
        ))
    }

    fn close_file(&mut self) -> ADResult<()> {
        self.current_path = None;
        Ok(())
    }

    fn supports_multiple_arrays(&self) -> bool {
        false
    }
}

/// Magick file processor wrapping `FilePluginController<MagickWriter>`.
pub struct MagickFileProcessor {
    ctrl: Mutex<FilePluginController<MagickWriter>>,
    settings: SettingsStore<MagickSettings>,
    quality_idx: Option<usize>,
    bit_depth_idx: Option<usize>,
    compress_type_idx: Option<usize>,
    /// The plugin's driver, for the posts a capture flush makes.
    attributes: Option<ad_core_rs::plugin::runtime::PluginAttributes>,
}

impl MagickFileProcessor {
    pub fn new() -> Self {
        let writer = MagickWriter::new();
        Self {
            settings: writer.cfg.store(),
            ctrl: Mutex::new(FilePluginController::new(writer)),
            quality_idx: None,
            bit_depth_idx: None,
            compress_type_idx: None,
            attributes: None,
        }
    }
}

impl NDPluginProcess for MagickFileProcessor {
    const ASYN_FLAGS: asyn_rs::port::PortFlags = ad_core_rs::plugin::runtime::ASYN_CANBLOCK;
    // NDFileMagick.cpp:202, the same mask for both.
    const INTERFACE_MASK: InterfaceMask = InterfaceMask::GENERIC_POINTER;
    const INTERRUPT_MASK: InterfaceMask = Self::INTERFACE_MASK;

    fn posts_before_write(&self, reason: usize, value: i32) -> bool {
        self.ctrl.lock().posts_before_write(reason, value)
    }

    fn processing_required(&self, array: &NDArray) -> bool {
        self.ctrl.lock().processing_required(array)
    }

    /// C NDPluginFile::writeInt32 (NDPluginFile.cpp:799-870). C reads the
    /// Magick settings from the param library at open (NDFileMagick.cpp:
    /// 118-121), so the writer takes them inside the write, before any file
    /// I/O after it.
    fn validate_int32(
        &self,
        reason: usize,
        _addr: i32,
        value: i32,
        verdict: ad_core_rs::plugin::runtime::WriteVerdict<i32>,
        params: &mut ad_core_rs::plugin::runtime::WritePort<'_>,
    ) -> ad_core_rs::plugin::runtime::WriteOutcome<i32> {
        let mut ctrl = self.ctrl.lock();
        let out = ctrl.write_int32(reason, value, verdict, params);
        let kept = out.verdict.kept();
        if Some(reason) == self.quality_idx {
            let q = kept.clamp(0, 100) as u8;
            self.settings.update(|s| s.quality = q);
        } else if Some(reason) == self.bit_depth_idx {
            self.settings.update(|s| s.bit_depth = kept as u32);
        } else if Some(reason) == self.compress_type_idx {
            let c = MagickCompression::from_index(kept);
            self.settings.update(|s| s.compress_type = c);
        }
        out
    }

    fn off_port_writes(&self) -> Vec<usize> {
        self.ctrl.lock().off_port_writes()
    }

    fn int32_off_port(
        &self,
        reason: usize,
        _addr: i32,
        value: i32,
        verdict: ad_core_rs::plugin::runtime::WriteVerdict<i32>,
        port: ad_core_rs::plugin::runtime::OffPort,
    ) -> ad_core_rs::plugin::runtime::SettledWrite {
        self.ctrl
            .lock()
            .int32_off_port(reason, value, verdict, port)
    }

    /// C NDPluginFile::writeOctet: the setting is stored inside the write.
    fn validate_octet(
        &self,
        reason: usize,
        _addr: i32,
        _value: &[u8],
        verdict: ad_core_rs::plugin::runtime::WriteVerdict<Vec<u8>>,
        _params: &asyn_rs::port::PortDriverBase,
    ) -> ad_core_rs::plugin::runtime::WriteOutcome<Vec<u8>> {
        self.ctrl.lock().write_octet(reason, verdict)
    }
    fn process_array(&self, array: &Arc<NDArray>, _pool: &NDArrayPool) -> ProcessResult {
        // Made before the controller lock: its reads wait on the actor,
        // which takes that lock in its writes.
        let mut post = ad_core_rs::plugin::runtime::PortPost::of(self.attributes.as_ref());
        self.ctrl.lock().process_array(array, &mut post)
    }

    fn file_end(&self) -> Option<&dyn FileEnd> {
        Some(&self.ctrl)
    }

    fn bind_attributes(&mut self, attributes: ad_core_rs::plugin::runtime::PluginAttributes) {
        self.attributes = Some(attributes);
    }

    fn bind_pool(&mut self, pool: ad_core_rs::plugin::runtime::PluginPool) {
        self.ctrl.get_mut().bind_pool(pool);
    }

    fn plugin_type(&self) -> &str {
        "NDFileMagick"
    }

    /// C `NDPluginFile.cpp:948` (base of every file writer) sets
    /// `NDArrayCallbacks = 0`: file plugins write to disk, not downstream.
    fn array_callbacks_seed(&self) -> Option<bool> {
        Some(false)
    }

    fn register_params(
        &mut self,
        base: &mut asyn_rs::port::PortDriverBase,
    ) -> asyn_rs::error::AsynResult<()> {
        self.ctrl.lock().register_params(base)?;
        use asyn_rs::param::ParamType;
        self.quality_idx = Some(base.create_param("MAGICK_QUALITY", ParamType::Int32)?);
        self.bit_depth_idx = Some(base.create_param("MAGICK_BIT_DEPTH", ParamType::Int32)?);
        self.compress_type_idx = Some(base.create_param("MAGICK_COMPRESS_TYPE", ParamType::Int32)?);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ad_core_rs::ndarray::{NDDataType, NDDataViewMut, NDDimension};
    use std::sync::atomic::{AtomicU32, Ordering};

    static TEST_COUNTER: AtomicU32 = AtomicU32::new(0);

    #[test]
    fn test_register_params_leaves_the_magick_controls_undefined() {
        // NDFileMagick.cpp's constructor sets only PluginType.
        use asyn_rs::port::InterfaceMask;
        use asyn_rs::port::{PortDriverBase, PortFlags};
        let mut base = PortDriverBase::new(
            "MAGICK_INIT",
            1,
            PortFlags::default(),
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        );
        let mut proc = MagickFileProcessor::new();
        proc.register_params(&mut base).unwrap();
        for name in ["MAGICK_QUALITY", "MAGICK_BIT_DEPTH", "MAGICK_COMPRESS_TYPE"] {
            let reason = base.find_param(name).unwrap();
            assert!(base.get_int32_param(reason, 0).is_err(), "{name}");
        }
    }

    fn temp_path(ext: &str) -> PathBuf {
        let n = TEST_COUNTER.fetch_add(1, Ordering::Relaxed);
        std::env::temp_dir().join(format!(
            "adcore_test_magick_{}_{n}.{ext}",
            std::process::id()
        ))
    }

    /// C `openFile` refuses NDFileModeRead (NDFileMagick.cpp:35), so ReadFile
    /// fails at the open.
    #[test]
    fn read_file_is_refused_at_the_open() {
        let path = temp_path("png");
        let mut writer = MagickWriter::new();
        let arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();
        let mut proc = MagickFileProcessor::new();
        let (out, _base) = crate::test_util::read_file(&mut proc, &path);
        assert_eq!(
            out.trace,
            crate::test_util::read_refused_lines(&path, &_base)
        );
        assert_eq!(out.publish, ad_core_rs::plugin::runtime::Published::Nothing);
        std::fs::remove_file(&path).ok();
    }

    /// R8-75, Magick writer: same defect as the cited TIFF site. C sets
    /// `this->colorMode = NDColorModeMono` (NDFileMagick.cpp:41) and overwrites it
    /// only from the attribute (:44-45); each 3-D branch requires the attribute
    /// (:76, :81, :86), so a 3-D array without ColorMode returns asynError
    /// (:90-95). The port inferred RGB1 from the dims.
    #[test]
    fn test_r8_75_3d_without_colormode_attribute_is_an_error() {
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};

        let rgb1_dims = || {
            vec![
                NDDimension::new(3),
                NDDimension::new(4),
                NDDimension::new(4),
            ]
        };

        let arr = NDArray::new(rgb1_dims(), NDDataType::UInt8);
        let path = temp_path("png");
        let mut writer = MagickWriter::new();
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .expect("open");
        let err = writer.write_file(&Arc::new(arr)).unwrap_err();
        assert!(
            matches!(err, ADError::InvalidDimensions(_)),
            "3-D without ColorMode must be rejected, got {err:?}"
        );
        // ADP-95(b): C fails this array in `openFile` (NDFileMagick.cpp:90-95),
        // before `image.write()` ever runs, so no file exists on disk. The port
        // reaches the same decision one call later, in `write_file`, but must
        // leave the same absence — a caller that branches on the error code
        // must not then find a file the error says was not written.
        assert!(
            !path.exists(),
            "a rejected array must leave no file: {}",
            path.display()
        );
        std::fs::remove_file(&path).ok();

        // Positive control: WITH ColorMode=RGB1 the same array writes.
        let mut arr = NDArray::new(rgb1_dims(), NDDataType::UInt8);
        arr.attributes.add(NDAttribute::new_static(
            "ColorMode",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(NDColorMode::RGB1 as i32),
        ));
        let path = temp_path("png");
        let mut writer = MagickWriter::new();
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .expect("open");
        writer
            .write_file(&Arc::new(arr))
            .expect("3-D WITH ColorMode=RGB1 must still write");
        assert!(path.exists());
        std::fs::remove_file(&path).ok();
    }

    /// C reads the Magick settings per frame (NDFileMagick.cpp:118-121), so a
    /// setting write during a file write returns at once and the next frame
    /// takes it.
    #[test]
    fn a_setting_write_during_a_busy_write_returns_at_once() {
        use ad_core_rs::plugin::runtime::WriteVerdict;
        use asyn_rs::port::InterfaceMask;
        use asyn_rs::port::{PortDriverBase, PortFlags};
        let mut base = PortDriverBase::new(
            "magick_settings_write",
            1,
            PortFlags::default(),
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        );
        let mut proc = MagickFileProcessor::new();
        proc.register_params(&mut base).unwrap();
        let mut w = |idx: Option<usize>, v| {
            proc.validate_int32(
                idx.unwrap(),
                0,
                v,
                WriteVerdict::Accept(v),
                &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
            );
        };
        let writer = Arc::clone(&proc.ctrl.lock().writer);
        assert!(
            crate::test_util::returns_while_busy(&writer, || {
                w(proc.quality_idx, 70);
                w(proc.bit_depth_idx, 16);
            }),
            "the setting write waited for the file write"
        );
        let mut w = writer.lock();
        assert_eq!(w.cfg.quality, 100, "not read before the next frame");
        w.cfg.refresh();
        assert_eq!((w.cfg.quality, w.cfg.bit_depth), (70, 16));
    }

    #[test]
    fn test_write_read_png_u8() {
        let path = temp_path("png");
        let mut writer = MagickWriter::new();

        let mut arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for i in 0..64 {
                v[i] = (i * 4) as u8;
            }
        }

        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr.clone())).unwrap();
        writer.close_file().unwrap();

        let read_back = image::open(&path).unwrap();
        assert_eq!(read_back.color(), image::ColorType::L8);
        let NDDataView::U8(orig) = arr.data().view() else {
            unreachable!()
        };
        assert_eq!(read_back.as_bytes(), orig);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_write_read_png_u16() {
        let path = temp_path("png");
        let mut writer = MagickWriter::new();

        let mut arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for i in 0..64 {
                v[i] = (i * 1000) as u16;
            }
        }

        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr.clone())).unwrap();
        writer.close_file().unwrap();

        let read_back = image::open(&path).unwrap();
        assert_eq!(read_back.color(), image::ColorType::L16);
        let NDDataView::U16(orig) = arr.data().view() else {
            unreachable!()
        };
        assert_eq!(read_back.into_luma16().into_raw(), *orig);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_write_read_bmp_rgb() {
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};

        let path = temp_path("bmp");
        let mut writer = MagickWriter::new();

        let mut arr = NDArray::new(
            vec![
                NDDimension::new(3),
                NDDimension::new(4),
                NDDimension::new(4),
            ],
            NDDataType::UInt8,
        );
        arr.attributes.add(NDAttribute::new_static(
            "ColorMode",
            "Color Mode",
            NDAttrSource::Driver,
            NDAttrValue::Int32(2), // RGB1
        ));
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for i in 0..48 {
                v[i] = (i * 5) as u8;
            }
        }

        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let read_back = image::open(&path).unwrap();
        assert_eq!(read_back.color(), image::ColorType::Rgb8);
        assert_eq!((read_back.width(), read_back.height()), (4, 4));
        std::fs::remove_file(&path).ok();
    }

    /// bmp.c:1629-1635 writes NDFileMagick's DirectClass image, mono as
    /// well as RGB, as 24-bit BGR, rows from the bottom padded to 4 bytes.
    #[test]
    fn bmp_frames_are_written_24_bit() {
        use ad_core_rs::ndarray::NDDataBuffer;
        let mono = NDArray::with_data(
            vec![NDDimension::new(2), NDDimension::new(2)],
            NDDataBuffer::from_vec::<u16>(vec![0, 1000, 65535, 25700]),
        );
        let rgb = rgb1_row(NDDataBuffer::from_vec::<u8>(vec![10, 200, 30, 255, 0, 0]));
        let header = |file: u8, w: u8, h: u8, image: u8| {
            let mut v = b"BM".to_vec();
            v.extend([file, 0, 0, 0, 0, 0, 0, 0, 54, 0, 0, 0, 40, 0, 0, 0]);
            v.extend([w, 0, 0, 0, h, 0, 0, 0, 1, 0, 24, 0, 0, 0, 0, 0]);
            v.extend([image, 0, 0, 0, 0x6d, 0x0b, 0, 0, 0x6d, 0x0b, 0, 0]);
            v.extend([0; 8]);
            v
        };
        assert_eq!(
            written_bytes(mono, "bmp", 16, 100).unwrap(),
            [
                header(70, 2, 2, 16),
                vec![255, 255, 255, 100, 100, 100, 0, 0, 0, 0, 0, 3, 3, 3, 0, 0],
            ]
            .concat()
        );
        assert_eq!(
            written_bytes(rgb, "bmp", 8, 100).unwrap(),
            [header(62, 2, 1, 8), vec![30, 200, 10, 0, 0, 255, 0, 0]].concat()
        );
    }

    #[test]
    fn test_bit_depth_controls_output_depth() {
        // u16 input with bit_depth 8 → 8-bit output image.
        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i * 4000) as u16;
            }
        }
        let img8 = Pixels::of(&arr).unwrap().image(8).unwrap();
        assert!(matches!(img8, DynamicImage::ImageLuma8(_)));
        let img16 = Pixels::of(&arr).unwrap().image(16).unwrap();
        assert!(matches!(img16, DynamicImage::ImageLuma16(_)));
    }

    /// Write `arr` to a new file of extension `ext` at `bit_depth`; the
    /// path, and what the write returned.
    fn write_as(arr: NDArray, ext: &str, bit_depth: u32) -> (PathBuf, ADResult<()>) {
        let path = temp_path(ext);
        let mut writer = MagickWriter::new();
        writer.set_bit_depth(bit_depth);
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        let written = writer.write_file(&Arc::new(arr));
        writer.close_file().unwrap();
        (path, written)
    }

    /// GraphicsMagick stores a FloatPixel as `MaxRGB * v`, clipped to
    /// 0..=MaxRGB (constitute.c:494-501): a fixed 0-1 scale, the same for
    /// every frame, and a 16-bit file holds `quantum / 65537` (image.h:95).
    #[test]
    fn float_frames_use_the_fixed_unit_scale() {
        let arr = NDArray::with_data(
            vec![NDDimension::new(3), NDDimension::new(2)],
            ad_core_rs::ndarray::NDDataBuffer::from_vec::<f32>(vec![0.2, 0.4, 0.6, 0.8, 1.5, -0.1]),
        );
        let (path, written) = write_as(arr, "png", 16);
        written.unwrap();
        let read = image::open(&path).unwrap().into_luma16().into_raw();
        assert_eq!(read, [13107, 26214, 39321, 52428, 65535, 0]);
        std::fs::remove_file(&path).ok();
    }

    /// NDFileMagick.cpp:55-67 hands the wide types to GraphicsMagick as
    /// IntegerPixel (the quantum itself), LongPixel and DoublePixel.
    #[test]
    fn wide_types_are_written() {
        use ad_core_rs::ndarray::NDDataBuffer;
        let frame = |data: NDDataBuffer| {
            let n = data.len();
            NDArray::with_data(vec![NDDimension::new(n), NDDimension::new(1)], data)
        };
        let cases = [
            (
                NDDataBuffer::from_vec::<u32>(vec![0, 65_537_000, u32::MAX]),
                vec![0, 1000, 65535],
            ),
            (
                NDDataBuffer::from_vec::<i32>(vec![-1, 65_537]),
                vec![65535, 1],
            ),
            (
                NDDataBuffer::from_vec::<u64>(vec![65_537_000, 1 << 40]),
                vec![1000, 65535],
            ),
            (
                NDDataBuffer::from_vec::<i64>(vec![-1, 131_074]),
                vec![65535, 2],
            ),
            (
                NDDataBuffer::from_vec::<f64>(vec![0.5, 2.0]),
                vec![32767, 65535],
            ),
        ];
        for (data, want) in cases {
            let data_type = data.data_type();
            let (path, written) = write_as(frame(data), "png", 16);
            written.unwrap_or_else(|e| panic!("{data_type:?}: {e}"));
            let read = image::open(&path).unwrap().into_luma16().into_raw();
            assert_eq!(read, want, "{data_type:?}");
            std::fs::remove_file(&path).ok();
        }
    }

    /// A mono GIF holds 8-bit samples, `quantum / 16843009`, at every
    /// BitDepth; up to 256 levels that is GraphicsMagick's gray palette.
    #[test]
    fn mono_frames_write_a_gif() {
        use ad_core_rs::ndarray::NDDataBuffer;
        let cases = [
            (
                NDDataBuffer::from_vec::<u8>(vec![0, 50, 100, 255]),
                [0, 50, 100, 255],
            ),
            (
                NDDataBuffer::from_vec::<u16>(vec![0, 1000, 65535, 25700]),
                [0, 3, 255, 100],
            ),
        ];
        for (data, want) in cases {
            for bit_depth in [0, 1, 8, 16] {
                let arr = NDArray::with_data(
                    vec![NDDimension::new(2), NDDimension::new(2)],
                    data.clone(),
                );
                let (path, written) = write_as(arr, "gif", bit_depth);
                written.unwrap_or_else(|e| panic!("{:?} depth {bit_depth}: {e}", data.data_type()));
                let read = image::open(&path).unwrap().into_luma8().into_raw();
                assert_eq!(read, want, "{:?} depth {bit_depth}", data.data_type());
                std::fs::remove_file(&path).ok();
            }
        }
    }

    /// Above 256 gray levels C dithers to 256 octree colors
    /// (quantize.c:2440-2473), which is not ported: this pins rs's
    /// undithered 8-bit steps, not C's bytes.
    #[test]
    fn a_mono_gif_of_more_than_256_levels_keeps_its_8_bit_steps() {
        let data: Vec<u16> = (0..512).map(|i| i * 128).collect();
        let want: Vec<u8> = data.iter().map(|&v| (v / 257) as u8).collect();
        let arr = NDArray::with_data(
            vec![NDDimension::new(32), NDDimension::new(16)],
            ad_core_rs::ndarray::NDDataBuffer::from_vec::<u16>(data),
        );
        let (path, written) = write_as(arr, "gif", 16);
        written.unwrap();
        let read = image::open(&path).unwrap().into_luma8().into_raw();
        std::fs::remove_file(&path).ok();
        assert_eq!(read, want);
    }

    /// GraphicsMagick writes FITS, WebP and the rest; this writer has no
    /// encoder for them, so it refuses the frame and, as every refused
    /// frame, leaves no file, never another format's bytes under the name.
    #[test]
    fn a_format_without_an_encoder_is_refused_and_leaves_no_file() {
        for ext in ["fits", "webp", "nosuch"] {
            let arr = NDArray::new(
                vec![NDDimension::new(4), NDDimension::new(4)],
                NDDataType::UInt8,
            );
            let (path, written) = write_as(arr, ext, 8);
            assert!(written.is_err(), "{ext}");
            assert!(!path.exists(), "{ext}: {}", path.display());
        }
    }

    /// GraphicsMagick registers JPEG, JPG and PNG but no JFIF or APNG
    /// coder (jpeg.c, png.c), so C refuses the names the image crate maps
    /// to JPEG and PNG.
    #[test]
    fn jfif_and_apng_are_refused() {
        for (ext, refused) in [
            ("jfif", true),
            ("apng", true),
            ("jpg", false),
            ("JPEG", false),
            ("png", false),
        ] {
            let arr = NDArray::new(
                vec![NDDimension::new(4), NDDimension::new(4)],
                NDDataType::UInt8,
            );
            let (path, written) = write_as(arr, ext, 8);
            assert_eq!(written.is_err(), refused, "{ext}");
            assert_eq!(path.exists(), !refused, "{ext}");
        }
    }

    /// GraphicsMagick registers ICB, VDA and VST on the TGA writer itself
    /// (tga.c:673-698), as it registers JPG and TIF on theirs.
    #[test]
    fn icb_vda_and_vst_name_the_tga_coder() {
        for ext in ["icb", "vda", "VST"] {
            let path = PathBuf::from(format!("frame.{ext}"));
            assert_eq!(Coder::of(&path), Some(Coder::Tga), "{ext}");
        }
    }

    /// A frame of `data` with ColorMode RGB1, `width` pixels by one row.
    fn rgb1_row(data: ad_core_rs::ndarray::NDDataBuffer) -> NDArray {
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        let width = data.len() / 3;
        let mut arr = NDArray::with_data(
            vec![
                NDDimension::new(3),
                NDDimension::new(width),
                NDDimension::new(1),
            ],
            data,
        );
        arr.attributes.add(NDAttribute::new_static(
            "ColorMode",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(NDColorMode::RGB1 as i32),
        ));
        arr
    }

    /// The bytes a write of `arr` to a new `ext` file puts on disk; a
    /// refused write leaves no file.
    fn written_bytes(arr: NDArray, ext: &str, bit_depth: u32, quality: u8) -> ADResult<Vec<u8>> {
        written_with(arr, ext, |w| {
            w.set_bit_depth(bit_depth);
            w.set_quality(quality);
        })
    }

    /// [`written_bytes`] by a writer `set` configures.
    fn written_with(
        arr: NDArray,
        ext: &str,
        set: impl FnOnce(&mut MagickWriter),
    ) -> ADResult<Vec<u8>> {
        let path = temp_path(ext);
        let mut writer = MagickWriter::new();
        set(&mut writer);
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        let written = writer.write_file(&Arc::new(arr));
        let bytes = std::fs::read(&path).ok();
        std::fs::remove_file(&path).ok();
        assert_eq!(written.is_ok(), bytes.is_some(), "{ext}");
        written.map(|()| bytes.unwrap_or_default())
    }

    /// GraphicsMagick's PNM coders (pnm.c:1278-1900): PGM, PPM, PBM, PAM
    /// and PNM, which is PGM or PPM by the frame's color, at 8, 16 or 32
    /// big-endian bits, ASCII at Quality 0.
    #[test]
    fn pnm_frames_are_written() {
        use ad_core_rs::ndarray::NDDataBuffer;
        let mono = || {
            NDArray::with_data(
                vec![NDDimension::new(2), NDDimension::new(2)],
                NDDataBuffer::from_vec::<u16>(vec![0, 1000, 65535, 25700]),
            )
        };
        let rgb = || rgb1_row(NDDataBuffer::from_vec::<u8>(vec![10, 200, 30, 255, 0, 0]));
        let file = |header: &str, body: &[u8]| [header.as_bytes(), body].concat();

        // At 8 bits a UInt16 is quantum / 16843009: 1000 is 3, 25700 is 100.
        let gray8 = [0, 3, 255, 100];
        assert_eq!(
            written_bytes(mono(), "pgm", 8, 100).unwrap(),
            file("P5\n2 2\n255\n", &gray8)
        );
        assert_eq!(
            written_bytes(mono(), "pgm", 16, 100).unwrap(),
            file("P5\n2 2\n65535\n", &[0, 0, 3, 232, 255, 255, 100, 100])
        );
        let quanta: Vec<u8> = [0, 1000 * 65_537, u32::MAX, 25_700 * 65_537]
            .iter()
            .flat_map(|q: &u32| q.to_be_bytes())
            .collect();
        assert_eq!(
            written_bytes(mono(), "pgm", 32, 100).unwrap(),
            file("P5\n2 2\n4294967295\n", &quanta)
        );
        assert_eq!(
            written_bytes(mono(), "pnm", 8, 100).unwrap(),
            file("P5\n2 2\n255\n", &gray8)
        );
        assert_eq!(
            written_bytes(rgb(), "pnm", 8, 100).unwrap(),
            file("P6\n2 1\n255\n", &[10, 200, 30, 255, 0, 0])
        );
        assert_eq!(
            written_bytes(mono(), "ppm", 8, 100).unwrap(),
            file(
                "P6\n2 2\n255\n",
                &[0, 0, 0, 3, 3, 3, 255, 255, 255, 100, 100, 100]
            )
        );
        // Rec. 601 luma: (10, 200, 30) is 123 and (255, 0, 0) is 76.
        assert_eq!(
            written_bytes(rgb(), "pgm", 8, 100).unwrap(),
            file("P5\n2 1\n255\n", &[123, 76])
        );
        let bilevel = || {
            NDArray::with_data(
                vec![NDDimension::new(2), NDDimension::new(2)],
                NDDataBuffer::from_vec::<u8>(vec![0, 127, 128, 255]),
            )
        };
        assert_eq!(
            written_bytes(bilevel(), "pbm", 8, 100).unwrap(),
            file("P4\n2 2\n", &[0xC0, 0x00])
        );
        assert_eq!(
            written_bytes(mono(), "pam", 8, 100).unwrap(),
            file(
                "P7\nWIDTH 2\nHEIGHT 2\nDEPTH 1\nMAXVAL 255\nTUPLTYPE GRAYSCALE\nENDHDR\n",
                &gray8
            )
        );
        assert_eq!(
            written_bytes(rgb(), "pam", 16, 100).unwrap(),
            file(
                "P7\nWIDTH 2\nHEIGHT 1\nDEPTH 3\nMAXVAL 65535\nTUPLTYPE RGB\nENDHDR\n",
                &[10, 10, 200, 200, 30, 30, 255, 255, 0, 0, 0, 0]
            )
        );
        assert_eq!(
            written_bytes(mono(), "pgm", 8, 0).unwrap(),
            b"P2\n2 2\n255\n0 3 255 100 \n"
        );
        assert_eq!(
            written_bytes(mono(), "pgm", 16, 0).unwrap(),
            b"P2\n2 2\n65535\n 0 1000 65535 25700\n"
        );
        assert_eq!(
            written_bytes(rgb(), "ppm", 8, 0).unwrap(),
            b"P3\n2 1\n255\n10 200 30 255 0 0 \n"
        );
        assert_eq!(
            written_bytes(rgb(), "ppm", 16, 0).unwrap(),
            b"P3\n2 1\n65535\n2570 51400 7710 65535 0 0 \n"
        );
        assert!(written_bytes(bilevel(), "pbm", 8, 0).is_err());
    }

    /// ASCII PGM ends a line after every 12 pixels and PPM after every 4,
    /// counted across row ends, with a last newline for a partial line
    /// (pnm.c:1592-1596, :1620-1621, :1687-1691, :1715-1716).
    #[test]
    fn ascii_pnm_breaks_lines_as_c_does() {
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        use ad_core_rs::ndarray::NDDataBuffer;
        let mono = |data: NDDataBuffer| {
            NDArray::with_data(vec![NDDimension::new(5), NDDimension::new(3)], data)
        };
        assert_eq!(
            written_bytes(
                mono(NDDataBuffer::from_vec::<u8>((0..15).collect())),
                "pgm",
                8,
                0
            )
            .unwrap(),
            b"P2\n5 3\n255\n0 1 2 3 4 5 6 7 8 9 10 11 \n12 13 14 \n"
        );
        assert_eq!(
            written_bytes(
                mono(NDDataBuffer::from_vec::<u16>((0..15).collect())),
                "pgm",
                16,
                0
            )
            .unwrap(),
            b"P2\n5 3\n65535\n 0 1 2 3 4 5 6 7 8 9 10 11\n 12 13 14\n"
        );
        let mut rgb = NDArray::with_data(
            vec![
                NDDimension::new(3),
                NDDimension::new(3),
                NDDimension::new(2),
            ],
            NDDataBuffer::from_vec::<u8>((0..18).collect()),
        );
        rgb.attributes.add(NDAttribute::new_static(
            "ColorMode",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(NDColorMode::RGB1 as i32),
        ));
        assert_eq!(
            written_bytes(rgb, "ppm", 8, 0).unwrap(),
            b"P3\n3 2\n255\n0 1 2 3 4 5 6 7 8 9 10 11 \n12 13 14 15 16 17 \n"
        );
    }

    /// tga.c:759 writes 8-bit gray for a mono frame and 24-bit BGR for an
    /// RGB one, with attribute byte 0 and rows from the bottom (tga.c:911,
    /// :1003), which a reader turns back into the frame.
    #[test]
    fn tga_frames_are_written() {
        use ad_core_rs::ndarray::NDDataBuffer;
        let mono = || {
            NDArray::with_data(
                vec![NDDimension::new(2), NDDimension::new(2)],
                NDDataBuffer::from_vec::<u16>(vec![0, 1000, 65535, 25700]),
            )
        };
        let rgb = || rgb1_row(NDDataBuffer::from_vec::<u8>(vec![10, 200, 30, 255, 0, 0]));
        let header = |image_type: u8, w: u8, h: u8, bits: u8| {
            vec![
                0, 0, image_type, 0, 0, 0, 0, 0, 0, 0, 0, 0, w, 0, h, 0, bits, 0,
            ]
        };
        assert_eq!(
            written_bytes(mono(), "tga", 16, 100).unwrap(),
            [header(3, 2, 2, 8), vec![255, 100, 0, 3]].concat()
        );
        assert_eq!(
            written_bytes(rgb(), "tga", 8, 100).unwrap(),
            [header(2, 2, 1, 24), vec![30, 200, 10, 0, 0, 255]].concat()
        );
        let decode =
            |bytes: Vec<u8>| image::load_from_memory_with_format(&bytes, ImageFormat::Tga).unwrap();
        let gray = decode(written_bytes(mono(), "tga", 16, 100).unwrap());
        assert_eq!(gray.color(), image::ColorType::L8);
        assert_eq!(gray.as_bytes(), [0, 3, 255, 100]);
        let color = decode(written_bytes(rgb(), "tga", 8, 100).unwrap());
        assert_eq!(color.color(), image::ColorType::Rgb8);
        assert_eq!(color.as_bytes(), [10, 200, 30, 255, 0, 0]);
    }

    /// A TIFF's bits per sample, photometric, compression and samples.
    fn read_tiff(bytes: Vec<u8>) -> (Vec<u16>, u32, u32, Vec<u32>) {
        use tiff::decoder::{Decoder, DecodingResult};
        use tiff::tags::Tag;
        let mut d = Decoder::new(std::io::Cursor::new(bytes)).unwrap();
        let bits = d.get_tag_u16_vec(Tag::BitsPerSample).unwrap();
        let photometric = d.get_tag_u32(Tag::PhotometricInterpretation).unwrap();
        let compression = d.get_tag_u32(Tag::Compression).unwrap();
        let samples = match d.read_image().unwrap() {
            DecodingResult::U8(v) => v.into_iter().map(u32::from).collect(),
            DecodingResult::U16(v) => v.into_iter().map(u32::from).collect(),
            DecodingResult::U32(v) => v,
            other => panic!("{other:?}"),
        };
        (bits, photometric, compression, samples)
    }

    /// GraphicsMagick writes TIFF samples of 8, 16 or 32 bits, and 1-bit
    /// MINISBLACK for a mono frame at BitDepth 1, the template's start-up
    /// value; an RGB frame stays at 8 there (tiff.c:4259-4283).
    #[test]
    fn tiff_samples_follow_bit_depth() {
        use ad_core_rs::ndarray::NDDataBuffer;
        let mono = || {
            NDArray::with_data(
                vec![NDDimension::new(2), NDDimension::new(2)],
                NDDataBuffer::from_vec::<u16>(vec![0, 1000, 65535, 25700]),
            )
        };
        let rgb = || rgb1_row(NDDataBuffer::from_vec::<u8>(vec![10, 200, 30, 255, 0, 0]));
        let tif = |arr, bit_depth| read_tiff(written_bytes(arr, "tif", bit_depth, 100).unwrap());
        let bilevel = NDArray::with_data(
            vec![NDDimension::new(2), NDDimension::new(2)],
            NDDataBuffer::from_vec::<u8>(vec![0, 127, 128, 255]),
        );
        // A row of two 1-bit samples, white above half the quantum range.
        assert_eq!(tif(bilevel, 1), (vec![1], 1, 1, vec![0x00, 0xC0]));
        assert_eq!(tif(mono(), 8), (vec![8], 1, 1, vec![0, 3, 255, 100]));
        assert_eq!(
            tif(mono(), 16),
            (vec![16], 1, 1, vec![0, 1000, 65535, 25700])
        );
        assert_eq!(
            tif(mono(), 32),
            (
                vec![32],
                1,
                1,
                vec![0, 1000 * 65_537, u32::MAX, 25_700 * 65_537]
            )
        );
        let rgb8 = vec![10, 200, 30, 255, 0, 0];
        assert_eq!(tif(rgb(), 1), (vec![8; 3], 2, 1, rgb8.clone()));
        let rgb32 = rgb8.iter().map(|v| v * 16_843_009).collect();
        assert_eq!(tif(rgb(), 32), (vec![32; 3], 2, 1, rgb32));
    }

    /// CompressType for TIFF as tiff.c:3931-3990 maps it, every codec
    /// keeping the pixels: LZW, RLE as PackBits and Zip as Deflate at
    /// Quality / 10, the two with the horizontal predictor at 8 and 16
    /// bits; BZip, FAX and Group 4 uncompressed; JPEG refused before any
    /// file exists.
    #[test]
    fn tiff_compression_follows_compress_type() {
        use ad_core_rs::ndarray::NDDataBuffer;
        use tiff::tags::Tag;
        let w = 64;
        let mono = || {
            let ramp = (0..w * w).map(|i| ((i % w + i / w) * 500) as u16).collect();
            NDArray::with_data(
                vec![NDDimension::new(w), NDDimension::new(w)],
                NDDataBuffer::from_vec::<u16>(ramp),
            )
        };
        let rgb = || {
            rgb1_row(NDDataBuffer::from_vec::<u8>(
                (0..3 * w).map(|i| (i * 7) as u8).collect(),
            ))
        };
        let tif = |arr, compress_type, bit_depth, quality| {
            written_with(arr, "tif", |wr| {
                wr.set_compress_type(compress_type);
                wr.set_bit_depth(bit_depth);
                wr.set_quality(quality);
            })
        };
        // The Predictor tag, and FLEVEL of a Deflate strip's zlib header.
        let predictor_and_flevel = |bytes: &[u8]| {
            let mut d = tiff::decoder::Decoder::new(std::io::Cursor::new(bytes)).unwrap();
            let predictor = d.get_tag_u32(Tag::Predictor).ok();
            let strip = d.get_tag_u32_vec(Tag::StripOffsets).unwrap()[0] as usize;
            (predictor, bytes[strip + 1] >> 6)
        };
        for (frame, depths) in [
            (&mono as &dyn Fn() -> NDArray, [1, 8, 16, 32]),
            (&rgb, [1, 8, 16, 32]),
        ] {
            for bit_depth in depths {
                let (bits, photometric, _, plain) =
                    read_tiff(tif(frame(), 0, bit_depth, 100).unwrap());
                for (compress_type, tag) in [(5, 5), (6, 32773), (7, 8), (1, 1), (2, 1), (3, 1)] {
                    let bytes = tif(frame(), compress_type, bit_depth, 100).unwrap();
                    let read = read_tiff(bytes.clone());
                    let case = format!("CompressType {compress_type} at {bit_depth} bits");
                    assert_eq!(
                        read,
                        (bits.clone(), photometric, tag, plain.clone()),
                        "{case}"
                    );
                    let predicted = matches!(compress_type, 5 | 7) && matches!(bits[0], 8 | 16);
                    let (predictor, _) = predictor_and_flevel(&bytes);
                    assert_eq!(predictor, predicted.then_some(2), "{case}");
                }
            }
        }
        // FLEVEL 3 is zlib level 7 to 9, 2 is level 6, 0 is level 0 or 1;
        // Quality 0 still deflates, at level 1.
        let zip = |quality| tif(mono(), 7, 16, quality).unwrap();
        let flevel = |quality| predictor_and_flevel(&zip(quality)).1;
        assert_eq!((flevel(100), flevel(60), flevel(10)), (3, 2, 0));
        assert!(zip(0).len() < tif(mono(), 0, 16, 0).unwrap().len());
        assert!(tif(mono(), 4, 8, 100).is_err());
    }

    /// The zlib stream of a PNG and the filter type of each of its rows.
    fn png_stream(bytes: &[u8], row_bytes: usize) -> (u8, Vec<u8>) {
        let mut idat = Vec::new();
        let mut at = 8;
        while at + 8 <= bytes.len() {
            let len = u32::from_be_bytes(bytes[at..at + 4].try_into().unwrap()) as usize;
            if &bytes[at + 4..at + 8] == b"IDAT" {
                idat.extend_from_slice(&bytes[at + 8..at + 8 + len]);
            }
            at += 12 + len;
        }
        let mut raw = Vec::new();
        std::io::Read::read_to_end(&mut flate2::read::ZlibDecoder::new(&idat[..]), &mut raw)
            .unwrap();
        // FLEVEL, the top two bits of the zlib FLG byte: 3 for level 7-9.
        let flevel = idat[1] >> 6;
        (flevel, raw.chunks(row_bytes + 1).map(|r| r[0]).collect())
    }

    /// GraphicsMagick's PNG takes its deflate level and row filter from
    /// Quality, `min(quality / 10, 9)` and `quality % 10`, and ignores
    /// CompressType (png.c:6919-6977). The template's Quality 100 and
    /// CompressType None give level 9 and unfiltered rows.
    #[test]
    fn png_compression_follows_quality_not_compress_type() {
        let (w, h) = (64, 64);
        let mut arr = NDArray::new(
            vec![NDDimension::new(w), NDDimension::new(h)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i % w + i / w) as u8;
            }
        }
        let write = |quality: u8, compress_type: i32| {
            let path = temp_path("png");
            let mut writer = MagickWriter::new();
            writer.set_quality(quality);
            writer.set_compress_type(compress_type);
            writer
                .open_file(&path, NDFileOpenMode::WRITE, &arr)
                .unwrap();
            writer.write_file(&Arc::new(arr.clone())).unwrap();
            let bytes = std::fs::read(&path).unwrap();
            std::fs::remove_file(&path).ok();
            bytes
        };
        let none = write(100, 0);
        assert_eq!(none, write(100, 7), "CompressType changes nothing");
        assert!(none.len() < w * h / 2, "compressed: {} bytes", none.len());
        let (flevel, filters) = png_stream(&none, w);
        assert_eq!(flevel, 3);
        assert!(filters.iter().all(|&f| f == 0), "{filters:?}");
        for (quality, filter) in [(91, 1), (92, 2), (93, 3), (94, 4), (95, 0)] {
            let (_, filters) = png_stream(&write(quality, 0), w);
            assert!(
                filters.iter().all(|&f| f == filter),
                "q{quality}: {filters:?}"
            );
        }
    }

    /// The Quality record's range is 0 to 100 (NDFileMagick.template) and
    /// C hands the value to GraphicsMagick as it is: Quality 0 writes PNG
    /// rows unfiltered (png.c:6953-6965), where 1 would filter them Sub.
    /// GraphicsMagick's JPEG keeps jpeg_set_defaults' 2x2 chroma below
    /// quality 90 and samples 1x1 from 90 (jpeg.c:2353-2358); mono has one
    /// component.
    #[test]
    fn jpeg_chroma_is_halved_below_quality_90() {
        use ad_core_rs::ndarray::NDDataBuffer;
        let sampling = |bytes: Vec<u8>| {
            let sof = bytes.windows(2).position(|m| m == [0xFF, 0xC0]).unwrap();
            let n = usize::from(bytes[sof + 9]);
            (0..n).map(|c| bytes[sof + 11 + 3 * c]).collect::<Vec<u8>>()
        };
        let rgb = || rgb1_row(NDDataBuffer::from_vec::<u8>((0..96).collect()));
        let mono = || {
            NDArray::with_data(
                vec![NDDimension::new(8), NDDimension::new(4)],
                NDDataBuffer::from_vec::<u8>((0..32).collect()),
            )
        };
        for (quality, want) in [(0, 0x22), (75, 0x22), (89, 0x22), (90, 0x11), (100, 0x11)] {
            let bytes = written_bytes(rgb(), "jpg", 8, quality).unwrap();
            assert_eq!(sampling(bytes), [want, 0x11, 0x11], "q{quality}");
            let bytes = written_bytes(mono(), "jpg", 8, quality).unwrap();
            assert_eq!(sampling(bytes), [0x11], "mono q{quality}");
        }
    }

    #[test]
    fn quality_zero_reaches_the_writer() {
        use ad_core_rs::plugin::runtime::{WritePort, WriteVerdict};
        use asyn_rs::port::{PortDriverBase, PortFlags};
        let mut base = PortDriverBase::new(
            "magick_quality_zero",
            1,
            PortFlags::default(),
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        );
        let mut proc = MagickFileProcessor::new();
        proc.register_params(&mut base).unwrap();
        proc.validate_int32(
            proc.quality_idx.unwrap(),
            0,
            0,
            WriteVerdict::Accept(0),
            &mut WritePort::new(&mut base),
        );
        let w = 16;
        let mut arr = NDArray::new(
            vec![NDDimension::new(w), NDDimension::new(w)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = i as u8;
            }
        }
        let writer = Arc::clone(&proc.ctrl.lock().writer);
        let mut writer = writer.lock();
        let path = temp_path("png");
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        let (_, filters) = png_stream(&std::fs::read(&path).unwrap(), w);
        std::fs::remove_file(&path).ok();
        assert!(filters.iter().all(|&f| f == 0), "{filters:?}");
    }
}
