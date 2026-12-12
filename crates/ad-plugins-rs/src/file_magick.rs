use asyn_rs::port::InterfaceMask;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use ad_core_rs::color::{NDColorMode, convert_rgb_layout};
use ad_core_rs::error::{ADError, ADResult};
use ad_core_rs::ndarray::{NDArray, NDDataView};
use ad_core_rs::ndarray_pool::NDArrayPool;
use ad_core_rs::plugin::file_base::{NDFileOpenMode, NDFileWriter};
use ad_core_rs::plugin::file_controller::{
    FileControl, FilePluginController, SettingsStore, WriterSettings,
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
/// Format is determined by the file extension (PNG, BMP, GIF, TIFF, etc.).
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
    /// C takes the mode from the branch it took, not from the attribute: the 2-D
    /// branch is grayscale whatever the attribute says (:71-75). And unlike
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

    /// The NDArray as an image of `depth`-bit samples (8 or 16), by
    /// GraphicsMagick's two steps: `ConstituteImage` scales each element onto
    /// its quantum (see [`quanta`]), and the coder writes the quantum at the
    /// image depth, `ScaleQuantumToChar` or `ScaleQuantumToShort`
    /// (image.h:93-95).
    fn array_to_image(array: &NDArray, depth: u8) -> ADResult<DynamicImage> {
        let info = array.info();
        let (width, height) = (info.x_size as u32, info.y_size as u32);
        let color = Self::color_mode(array)?;
        let is_rgb = color != NDColorMode::Mono;

        // Convert to RGB1 layout if needed (image crate expects interleaved RGB).
        // The scratch comes from the frame's own pool (C `pArray->pNDArrayPool`),
        // or a throwaway one for a frame that has none.
        let rgb1;
        let src = if is_rgb && color != NDColorMode::RGB1 {
            let pool = array.pool().unwrap_or_else(|| NDArrayPool::new(0));
            rgb1 = convert_rgb_layout(&pool, array, color, NDColorMode::RGB1)?;
            &rgb1
        } else {
            array
        };
        let quanta = quanta(src);
        let mismatch = || ADError::UnsupportedConversion("image buffer size mismatch".into());
        if depth == 8 {
            let samples = quanta.iter().map(|&q| (q / 16_843_009) as u8).collect();
            if is_rgb {
                image::RgbImage::from_raw(width, height, samples).map(DynamicImage::ImageRgb8)
            } else {
                image::GrayImage::from_raw(width, height, samples).map(DynamicImage::ImageLuma8)
            }
            .ok_or_else(mismatch)
        } else {
            let samples = quanta.iter().map(|&q| (q / 65_537) as u16).collect();
            if is_rgb {
                image::ImageBuffer::from_raw(width, height, samples).map(DynamicImage::ImageRgb16)
            } else {
                image::ImageBuffer::from_raw(width, height, samples).map(DynamicImage::ImageLuma16)
            }
            .ok_or_else(mismatch)
        }
    }

    /// The sample depth a file of `format` gets. JPEG, BMP and GIF write 8
    /// bits whatever the depth. PNG writes 8 below 9 bits and 16 above
    /// (png.c:6283-6290); TIFF the same here, as the encoder has no other
    /// depth. A BitDepth of 0, which only an unset param has, keeps 8 for a
    /// byte type and 16 for any wider one.
    fn sample_depth(format: ImageFormat, bit_depth: u32, array: &NDArray) -> u8 {
        match format {
            ImageFormat::Jpeg | ImageFormat::Bmp | ImageFormat::Gif => 8,
            _ if bit_depth == 0 && array.data().data_type().element_size() == 1 => 8,
            _ if bit_depth == 0 => 16,
            _ if bit_depth <= 8 => 8,
            _ => 16,
        }
    }
}

/// The format GraphicsMagick's coder for `path`'s extension writes, among
/// those this writer knows. The coders register these names (jpeg.c,
/// png.c, bmp.c, gif.c, tga.c, tiff.c, pnm.c); the image crate's own table
/// adds .jfif and .apng, which GraphicsMagick has no coder for.
///
/// The same coders also take BMP2/BMP3, GIF87, PNG8 to PNG00, BIGTIFF and
/// PTIF, each a variant with its own header, palette depth, offsets or
/// pyramid, none of them implemented here; these give `None`.
fn magick_format(path: &Path) -> Option<ImageFormat> {
    let ext = path.extension()?.to_str()?.to_ascii_lowercase();
    Some(match ext.as_str() {
        "png" => ImageFormat::Png,
        "jpg" | "jpeg" => ImageFormat::Jpeg,
        "bmp" => ImageFormat::Bmp,
        "gif" => ImageFormat::Gif,
        "tga" | "icb" | "vda" | "vst" => ImageFormat::Tga,
        "tif" | "tiff" => ImageFormat::Tiff,
        "pbm" | "pgm" | "ppm" | "pam" | "pnm" => ImageFormat::Pnm,
        _ => return None,
    })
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

        // GraphicsMagick picks the coder from the extension and writes
        // dozens of formats; one this build has no encoder for is refused
        // here, before anything reaches the disk.
        let format = magick_format(path)
            .filter(ImageFormat::writing_enabled)
            .ok_or_else(|| {
                ADError::UnsupportedConversion(format!(
                    "NDFileMagick: no encoder for {}",
                    path.display()
                ))
            })?;
        let depth = Self::sample_depth(format, self.cfg.bit_depth, array);
        let mut img = Self::array_to_image(array, depth)?;
        if format == ImageFormat::Gif {
            // The GIF encoder takes RGB only. A mono frame goes out as its
            // 8-bit steps, which is C's gray palette up to 256 levels. Above
            // that, and for every RGB frame, C reduces the image to at most
            // 256 octree colors with dithering on (gif.c:1330-1338,
            // quantize.c:2437-2473), which is not ported: rs writes the
            // steps undithered, and an RGB frame gets the gif crate's exact
            // palette up to 256 colors and NeuQuant above.
            img = DynamicImage::ImageRgb8(img.to_rgb8());
        }

        // Encoded whole before the file is created, so a failed encode
        // leaves no file.
        let mut buf = Vec::new();
        let encoded = match format {
            ImageFormat::Jpeg => img.write_with_encoder(
                image::codecs::jpeg::JpegEncoder::new_with_quality(&mut buf, self.cfg.quality),
            ),
            ImageFormat::Png => {
                let (compression, filter) = png_settings(self.cfg.quality, img.color());
                img.write_with_encoder(image::codecs::png::PngEncoder::new_with_quality(
                    &mut buf,
                    compression,
                    filter,
                ))
            }
            // GraphicsMagick's CompressionType does not map onto these
            // codecs' encoders, so the compress-type param has no effect.
            _ => img.write_to(&mut std::io::Cursor::new(&mut buf), format),
        };
        encoded.map_err(|e| ADError::UnsupportedConversion(format!("Magick encode error: {e}")))?;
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
        let img8 = MagickWriter::array_to_image(&arr, 8).unwrap();
        assert!(matches!(img8, DynamicImage::ImageLuma8(_)));
        let img16 = MagickWriter::array_to_image(&arr, 16).unwrap();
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

    /// GraphicsMagick writes FITS, PGM and the rest; this writer has no
    /// encoder for them, so it refuses the frame and, as every refused
    /// frame, leaves no file, never another format's bytes under the name.
    #[test]
    fn a_format_without_an_encoder_is_refused_and_leaves_no_file() {
        for ext in ["fits", "pgm", "tga", "nosuch"] {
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
            assert_eq!(magick_format(&path), Some(ImageFormat::Tga), "{ext}");
        }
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
