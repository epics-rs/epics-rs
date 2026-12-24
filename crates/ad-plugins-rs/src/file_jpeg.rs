use asyn_rs::port::InterfaceMask;
use std::io::Write;
use std::path::Path;
use std::sync::Arc;

use ad_core_rs::color::NDColorMode;
use ad_core_rs::error::{ADError, ADResult};
use ad_core_rs::ndarray::{NDArray, NDDataType};
use ad_core_rs::ndarray_pool::NDArrayPool;
use ad_core_rs::plugin::file_base::{NDFileOpenMode, NDFileWriter};
use ad_core_rs::plugin::file_controller::{
    FileControl, FileEnd, FilePluginController, SettingsStore, WriterSettings,
};
use ad_core_rs::plugin::runtime::{NDPluginProcess, ProcessResult};

use parking_lot::Mutex;

use crate::jpeg_encode;

/// JPEG file writer using `jpeg-encoder`.
pub struct JpegWriter {
    /// The file C's `openFile` created, with the image geometry it set.
    open: Option<(std::fs::File, JpegLayout)>,
    pub(crate) quality: WriterSettings<u8>,
}

/// The image C's `openFile` structure chain sets up (NDFileJPEG.cpp:55-84).
#[derive(Clone, Copy)]
struct JpegLayout {
    width: usize,
    height: usize,
    color_mode: NDColorMode,
}

impl JpegLayout {
    fn of(array: &NDArray) -> ADResult<Self> {
        // The ColorMode *attribute* is the only source of truth, defaulting to
        // Mono when it is absent — C `int colorMode = NDColorModeMono;`
        // (NDFileJPEG.cpp:29) overwritten only by the attribute (:52-53).
        // `info().color_mode` is that rule's single owner.
        let color_mode = array.info().color_mode;
        // Each 3-D branch requires the *attribute* to name the layout, so a
        // 3-D array with no ColorMode attribute (colorMode stays Mono) matches
        // nothing and C returns asynError (:79-84). C also takes
        // `this->colorMode` from the branch it took, not from the attribute:
        // the 2-D branch forces Mono (:60). And unlike NDFileTIFF.cpp:180
        // there is no ndims == 1 branch here — a 1-D array is an error.
        let (width, height, color_mode) = match array.dims.as_slice() {
            [x, y] => (x, y, NDColorMode::Mono),
            [c, x, y] if c.size == 3 && color_mode == NDColorMode::RGB1 => (x, y, color_mode),
            [x, c, y] if c.size == 3 && color_mode == NDColorMode::RGB2 => (x, y, color_mode),
            [x, y, c] if c.size == 3 && color_mode == NDColorMode::RGB3 => (x, y, color_mode),
            _ => {
                return Err(ADError::InvalidDimensions(
                    "unsupported array structure".into(),
                ));
            }
        };
        Ok(Self {
            width: width.size,
            height: height.size,
            color_mode,
        })
    }
}

impl JpegWriter {
    pub fn new(quality: u8) -> Self {
        Self {
            open: None,
            quality: WriterSettings::new(quality),
        }
    }

    pub fn set_quality(&mut self, quality: u8) {
        self.quality.store().update(|q| *q = quality);
    }
}

impl NDFileWriter for JpegWriter {
    fn open_file(&mut self, path: &Path, mode: NDFileOpenMode, array: &NDArray) -> ADResult<()> {
        self.open = None;
        // NDFileJPEG.cpp:34-37
        mode.refuse_read_or_append("NDFileJPEG")?;
        // C's 8-bit check reads the type a compressed frame was compressed
        // from (NDFileJPEG.cpp:39-48), so it writes a compressed 8-bit
        // frame's bytes as its pixels and reads past them; not copied.
        if array.codec.is_some() {
            return Err(ADError::UnsupportedConversion(
                "JPEG cannot write a compressed frame".into(),
            ));
        }
        let dt = array.data().data_type();
        if dt != NDDataType::UInt8 && dt != NDDataType::Int8 {
            return Err(ADError::UnsupportedConversion(
                "JPEG only supports UInt8/Int8 data".into(),
            ));
        }
        let layout = JpegLayout::of(array)?;
        // Every refusal comes before the file is made, which C fopens first
        // (NDFileJPEG.cpp:87): a refused frame leaves no file and is not
        // handed on.
        jpeg_encode::check(
            array.data().as_u8_slice(),
            layout.width,
            layout.height,
            layout.color_mode,
        )?;
        // C reads NDFileJPEGQuality here (NDFileJPEG.cpp:98).
        self.quality.refresh();
        // C's line for a file fopen fails on (NDFileJPEG.cpp:87-91).
        let file = std::fs::File::create(path).map_err(|e| ADError::Reported {
            lines: vec![format!(
                "NDFileJPEG:openFile error opening file {}\n",
                path.display()
            )],
            message: e.to_string(),
            cause: Some(e.to_string()),
        })?;
        self.open = Some((file, layout));
        Ok(())
    }

    fn write_file(&mut self, array: &Arc<NDArray>) -> ADResult<()> {
        let Some((file, layout)) = &mut self.open else {
            return Err(ADError::UnsupportedConversion("no file open".into()));
        };
        let buf = jpeg_encode::encode(
            array.data().as_u8_slice(),
            layout.width,
            layout.height,
            layout.color_mode,
            *self.quality,
        )?;
        file.write_all(&buf)?;
        Ok(())
    }

    /// C `readFile` returns asynError (NDFileJPEG.cpp:194-198).
    fn read_file(&mut self, _pool: &NDArrayPool) -> ADResult<NDArray> {
        Err(ADError::UnsupportedConversion(
            "NDFileJPEG cannot read".into(),
        ))
    }

    fn close_file(&mut self) -> ADResult<()> {
        self.open = None;
        Ok(())
    }

    fn supports_multiple_arrays(&self) -> bool {
        false
    }
}

/// JPEG file processor wrapping `FilePluginController<JpegWriter>`.
pub struct JpegFileProcessor {
    ctrl: Mutex<FilePluginController<JpegWriter>>,
    quality: SettingsStore<u8>,
    jpeg_quality_idx: Option<usize>,
    /// The plugin's driver, for the posts a capture flush makes.
    attributes: Option<ad_core_rs::plugin::runtime::PluginAttributes>,
}

impl JpegFileProcessor {
    pub fn new(quality: u8) -> Self {
        let writer = JpegWriter::new(quality);
        Self {
            quality: writer.quality.store(),
            ctrl: Mutex::new(FilePluginController::new(writer)),
            jpeg_quality_idx: None,
            attributes: None,
        }
    }
}

impl Default for JpegFileProcessor {
    fn default() -> Self {
        Self::new(50)
    }
}

impl NDPluginProcess for JpegFileProcessor {
    const ASYN_FLAGS: asyn_rs::port::PortFlags = ad_core_rs::plugin::runtime::ASYN_CANBLOCK;
    // NDFileJPEG.cpp:303, the same mask for both.
    const INTERFACE_MASK: InterfaceMask = InterfaceMask::GENERIC_POINTER;
    const INTERRUPT_MASK: InterfaceMask = Self::INTERFACE_MASK;

    fn posts_before_write(&self, reason: usize, value: i32) -> bool {
        self.ctrl.lock().posts_before_write(reason, value)
    }

    fn processing_required(&self, array: &NDArray) -> bool {
        self.ctrl.lock().processing_required(array)
    }

    /// C NDPluginFile::writeInt32 (NDPluginFile.cpp:799-870). C reads
    /// NDFileJPEGQuality from the param library at open (NDFileJPEG.cpp:98),
    /// so the write stores it without waiting on a file write in progress.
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
        if Some(reason) == self.jpeg_quality_idx {
            let q = out.verdict.kept().clamp(1, 100) as u8;
            self.quality.update(|v| *v = q);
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
        "NDFileJPEG"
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
        let idx = base.create_param("JPEG_QUALITY", ParamType::Int32)?;
        // Seed the readback PV with the actual encoder default (C++ NDFileJPEG.cpp:327
        // sets NDFileJPEGQuality default to 50). Without this the PV reads 0 while the
        // encoder uses its constructed default, so PV and effective quality disagree.
        base.set_int32_param(idx, 0, i32::from(self.quality.get(|q| *q)))?;
        self.jpeg_quality_idx = Some(idx);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ad_core_rs::ndarray::{NDDataViewMut, NDDimension};
    use std::path::PathBuf;
    use std::sync::atomic::{AtomicU32, Ordering};

    static TEST_COUNTER: AtomicU32 = AtomicU32::new(0);

    fn temp_path(prefix: &str) -> PathBuf {
        let n = TEST_COUNTER.fetch_add(1, Ordering::Relaxed);
        std::env::temp_dir().join(format!(
            "adcore_test_{}_{}_{}.jpg",
            std::process::id(),
            prefix,
            n
        ))
    }

    /// C `openFile` refuses NDFileModeRead (NDFileJPEG.cpp:34), so ReadFile
    /// fails at the open.
    #[test]
    fn read_file_is_refused_at_the_open() {
        let path = temp_path("jpeg_read_refused");
        let mut writer = JpegWriter::new(90);
        let arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();
        let mut proc = JpegFileProcessor::new(90);
        let (out, _base) = crate::test_util::read_file(&mut proc, &path);
        assert_eq!(
            out.trace,
            crate::test_util::read_refused_lines(&path, &_base)
        );
        assert_eq!(out.publish, ad_core_rs::plugin::runtime::Published::Nothing);
        std::fs::remove_file(&path).ok();
    }

    /// NDPluginFile hands nothing on after a failed open
    /// (NDPluginFile.cpp:244-247), and C's openFile refuses a frame it has
    /// no layout for.
    #[test]
    fn a_frame_refused_at_the_open_is_not_handed_on() {
        use crate::test_util::{auto_save_to, publish, running, wait_saved};
        let (handle, mut rx, _jh) = running("JPEG_OPEN_REFUSED", JpegFileProcessor::new(50));
        let port = handle.port_runtime().port_handle();
        port.write_int32_blocking(handle.ndarray_params.array_callbacks, 0, 1)
            .unwrap();
        let path = temp_path("open_refused");
        auto_save_to(&handle, &path);
        let dims = |sizes: &[usize]| sizes.iter().map(|&n| NDDimension::new(n)).collect();
        // 3-D with no ColorMode attribute: C's colorMode stays Mono.
        let mut refused = NDArray::new(dims(&[3, 4, 4]), NDDataType::UInt8);
        refused.unique_id = 3;
        publish(&handle, &refused);
        let mut written = NDArray::new(dims(&[4, 4]), NDDataType::UInt8);
        written.unique_id = 4;
        publish(&handle, &written);
        wait_saved(&handle, 2);
        assert_eq!(rx.blocking_recv().unwrap().unique_id, 4);
        std::fs::remove_file(&path).ok();
    }

    /// A compressed frame's buffer is its codec stream, whatever type it was
    /// compressed from.
    #[test]
    fn a_compressed_frame_fails_the_open() {
        use ad_core_rs::codec::{Codec, CodecName};
        for original_data_type in [NDDataType::UInt16, NDDataType::UInt8] {
            let mut arr = NDArray::new(
                vec![NDDimension::new(64), NDDimension::new(64)],
                NDDataType::UInt8,
            );
            arr.codec = Some(Codec {
                name: CodecName::LZ4,
                level: Codec::UNSET,
                shuffle: Codec::UNSET,
                compressor: Codec::UNSET,
                original_data_type,
            });
            let path = temp_path("jpeg_compressed");
            let mut writer = JpegWriter::new(50);
            assert!(
                writer
                    .open_file(&path, NDFileOpenMode::WRITE, &arr)
                    .is_err(),
                "{original_data_type:?}"
            );
            assert!(!path.exists());
        }
    }

    /// libjpeg takes an image of 1 to 65500 pixels each way.
    #[test]
    fn an_image_libjpeg_cannot_take_fails_the_open() {
        let opens = |width: usize, height: usize| {
            let path = temp_path("jpeg_size");
            let arr = NDArray::new(
                vec![NDDimension::new(width), NDDimension::new(height)],
                NDDataType::UInt8,
            );
            let mut writer = JpegWriter::new(50);
            let opened = writer.open_file(&path, NDFileOpenMode::WRITE, &arr).is_ok();
            writer.close_file().unwrap();
            std::fs::remove_file(&path).ok();
            opened
        };
        assert!(opens(65500, 1) && opens(1, 65500));
        assert!(!opens(65501, 1) && !opens(1, 65501));
        assert!(!opens(0, 4) && !opens(4, 0));
    }

    /// C's fopen is in openFile (NDFileJPEG.cpp:87-91).
    #[test]
    fn a_path_that_cannot_be_created_fails_the_open() {
        let path = temp_path("no_dir").join("frame.jpg");
        let arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        let mut writer = JpegWriter::new(50);
        let opened = writer.open_file(&path, NDFileOpenMode::WRITE, &arr);
        let Err(ADError::Reported { lines, .. }) = opened else {
            panic!("{opened:?}");
        };
        assert_eq!(
            lines,
            [format!(
                "NDFileJPEG:openFile error opening file {}\n",
                path.display()
            )]
        );
    }

    #[test]
    fn a_frame_shorter_than_its_dimensions_fails_the_open() {
        use ad_core_rs::ndarray::NDDataBuffer;
        let dims = vec![NDDimension::new(4), NDDimension::new(4)];
        let arr = NDArray::with_data(dims, NDDataBuffer::from_vec(vec![0u8; 15]));
        let path = temp_path("jpeg_short");
        let opened = JpegWriter::new(50).open_file(&path, NDFileOpenMode::WRITE, &arr);
        assert!(
            matches!(&opened, Err(ADError::InvalidDimensions(m)) if m.contains("holds 15 bytes")),
            "{opened:?}"
        );
        assert!(!path.exists());
    }

    /// R8-75, JPEG writer: same defect as the cited TIFF site. C defaults
    /// `colorMode` to Mono (NDFileJPEG.cpp:29), overwrites it only from the
    /// attribute (:52-53), and each 3-D branch requires the attribute (:61, :67,
    /// :73) — so a 3-D array without ColorMode returns asynError (:79-84). The
    /// port inferred RGB1 from the dims. A 1-D array is an error here too: C has
    /// no ndims == 1 branch in this writer.
    #[test]
    fn test_r8_75_3d_without_colormode_attribute_is_an_error() {
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        use ad_core_rs::color::NDColorMode;

        let rgb1_dims = || {
            vec![
                NDDimension::new(3),
                NDDimension::new(4),
                NDDimension::new(4),
            ]
        };

        let arr = NDArray::new(rgb1_dims(), NDDataType::UInt8);
        let path = temp_path("jpeg_3d_no_colormode");
        let mut writer = JpegWriter::new(90);
        let err = writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap_err();
        assert!(
            matches!(err, ADError::InvalidDimensions(_)),
            "3-D without ColorMode must be rejected, got {err:?}"
        );
        // C rejects in `openFile` (NDFileJPEG.cpp:79-84), before its fopen.
        assert!(
            !path.exists(),
            "a rejected array must leave no file: {}",
            path.display()
        );
        std::fs::remove_file(&path).ok();

        // C has no ndims == 1 branch (unlike NDFileTIFF.cpp:180).
        let arr = NDArray::new(vec![NDDimension::new(16)], NDDataType::UInt8);
        let path = temp_path("jpeg_1d");
        let mut writer = JpegWriter::new(90);
        assert!(matches!(
            writer
                .open_file(&path, NDFileOpenMode::WRITE, &arr)
                .unwrap_err(),
            ADError::InvalidDimensions(_)
        ));
        std::fs::remove_file(&path).ok();

        // Positive control: WITH ColorMode=RGB1 the same array writes.
        let mut arr = NDArray::new(rgb1_dims(), NDDataType::UInt8);
        arr.attributes.add(NDAttribute::new_static(
            "ColorMode",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(NDColorMode::RGB1 as i32),
        ));
        let path = temp_path("jpeg_3d_rgb1");
        let mut writer = JpegWriter::new(90);
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .expect("open");
        writer
            .write_file(&Arc::new(arr))
            .expect("3-D WITH ColorMode=RGB1 must still write");
        assert!(path.exists());
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_write_u8() {
        let path = temp_path("jpeg");
        let mut writer = JpegWriter::new(90);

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
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let data = std::fs::read(&path).unwrap();
        // Check JPEG SOI marker
        assert_eq!(&data[0..2], &[0xFF, 0xD8]);
        // Check JPEG EOI marker at end
        assert_eq!(&data[data.len() - 2..], &[0xFF, 0xD9]);

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_rejects_non_u8() {
        let path = temp_path("jpeg_u16");
        let mut writer = JpegWriter::new(90);

        let arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt16,
        );

        let result = writer.open_file(&path, NDFileOpenMode::WRITE, &arr);
        assert!(result.is_err());
    }

    #[test]
    fn test_quality_affects_size() {
        let path_high = temp_path("jpeg_hi");
        let path_low = temp_path("jpeg_lo");

        let mut arr = NDArray::new(
            vec![NDDimension::new(32), NDDimension::new(32)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for i in 0..v.len() {
                v[i] = (i % 256) as u8;
            }
        }

        let mut writer_high = JpegWriter::new(95);
        writer_high
            .open_file(&path_high, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer_high.write_file(&Arc::new(arr.clone())).unwrap();
        writer_high.close_file().unwrap();

        let mut writer_low = JpegWriter::new(10);
        writer_low
            .open_file(&path_low, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer_low.write_file(&Arc::new(arr)).unwrap();
        writer_low.close_file().unwrap();

        let size_high = std::fs::metadata(&path_high).unwrap().len();
        let size_low = std::fs::metadata(&path_low).unwrap().len();
        assert!(
            size_high > size_low,
            "high quality ({}) should be larger than low quality ({})",
            size_high,
            size_low
        );

        std::fs::remove_file(&path_high).ok();
        std::fs::remove_file(&path_low).ok();
    }

    #[test]
    fn test_default_quality_is_50() {
        // C++ NDFileJPEG.cpp:327 default quality is 50.
        assert_eq!(JpegFileProcessor::default().quality.get(|q| *q), 50);
        assert_eq!(*JpegWriter::new(50).quality, 50);
    }

    #[test]
    fn test_register_params_seeds_quality_pv() {
        use asyn_rs::port::InterfaceMask;
        use asyn_rs::port::{PortDriverBase, PortFlags};
        let mut base = PortDriverBase::new(
            "jpeg_param_test",
            1,
            PortFlags::default(),
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        );
        let mut proc = JpegFileProcessor::new(50);
        proc.register_params(&mut base).unwrap();
        let idx = proc.jpeg_quality_idx.unwrap();
        // Readback PV must equal the encoder's effective quality, not 0.
        assert_eq!(base.get_int32_param(idx, 0).unwrap(), 50);
    }

    /// C reads NDFileJPEGQuality at open (NDFileJPEG.cpp:98), so a quality
    /// write during a file write returns at once and the next open takes it.
    #[test]
    fn a_quality_write_during_a_busy_write_returns_at_once() {
        use ad_core_rs::plugin::runtime::WriteVerdict;
        use asyn_rs::port::InterfaceMask;
        use asyn_rs::port::{PortDriverBase, PortFlags};
        let mut base = PortDriverBase::new(
            "jpeg_quality_write",
            1,
            PortFlags::default(),
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        );
        let mut proc = JpegFileProcessor::new(50);
        proc.register_params(&mut base).unwrap();
        let idx = proc.jpeg_quality_idx.unwrap();
        let writer = Arc::clone(&proc.ctrl.lock().writer);
        assert!(
            crate::test_util::returns_while_busy(&writer, || {
                proc.validate_int32(
                    idx,
                    0,
                    80,
                    WriteVerdict::Accept(80),
                    &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
                );
            }),
            "the quality write waited for the file write"
        );
        let mut w = writer.lock();
        assert_eq!(*w.quality, 50, "not read before the next open");
        w.quality.refresh();
        assert_eq!(*w.quality, 80);
    }

    #[test]
    fn test_roundtrip_luma() {
        let path = temp_path("jpeg_rt");
        let mut writer = JpegWriter::new(100);

        let mut arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            // Use uniform value so JPEG compression is lossless at quality 100
            for i in 0..64 {
                v[i] = 128;
            }
        }

        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let (dims, pixels) = decode(&path);
        assert_eq!(dims, [1, 8, 8]);
        // With uniform input at max quality, decoded values should be close
        for &px in pixels.iter() {
            assert!(
                (px as i16 - 128).unsigned_abs() < 5,
                "pixel {} too far from 128",
                px
            );
        }
        std::fs::remove_file(&path).ok();
    }

    /// The file as an independent decoder reads it: `[components, width,
    /// height]` and the pixels, gray for a 1-component image.
    fn decode(path: &Path) -> (Vec<usize>, Vec<u8>) {
        use zune_jpeg::zune_core::bytestream::ZCursor;
        use zune_jpeg::zune_core::colorspace::ColorSpace;

        let bytes = std::fs::read(path).unwrap();
        let mut decoder = zune_jpeg::JpegDecoder::new(ZCursor::new(&bytes[..]));
        decoder.decode_headers().unwrap();
        let info = decoder.info().unwrap();
        if info.components == 1 {
            decoder.set_options(decoder.options().jpeg_set_out_colorspace(ColorSpace::Luma));
        }
        let pixels = decoder.decode().unwrap();
        let dims = vec![
            info.components as usize,
            info.width as usize,
            info.height as usize,
        ];
        (dims, pixels)
    }

    /// Write an RGB-mode array to JPEG and return the decoded
    /// `[components, width, height]`.
    fn jpeg_roundtrip_dims(prefix: &str, mode: NDColorMode, dims: Vec<usize>) -> Vec<usize> {
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        let path = temp_path(prefix);
        let mut writer = JpegWriter::new(95);

        let mut arr = NDArray::new(
            dims.iter().map(|&d| NDDimension::new(d)).collect(),
            NDDataType::UInt8,
        );
        arr.attributes.add(NDAttribute::new_static(
            "ColorMode",
            "Color mode",
            NDAttrSource::Driver,
            NDAttrValue::Int32(mode as i32),
        ));
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i % 256) as u8;
            }
        }

        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();
        let (dims, _) = decode(&path);
        std::fs::remove_file(&path).ok();
        dims
    }

    /// An RGB1 frame of `width` x `height` from `pixel(x, y)`.
    fn rgb1(width: usize, height: usize, pixel: impl Fn(usize, usize) -> [u8; 3]) -> NDArray {
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        let mut arr = NDArray::new(
            vec![
                NDDimension::new(3),
                NDDimension::new(width),
                NDDimension::new(height),
            ],
            NDDataType::UInt8,
        );
        arr.attributes.add(NDAttribute::new_static(
            "ColorMode",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(NDColorMode::RGB1 as i32),
        ));
        let data = arr.data_mut().as_u8_slice_mut();
        for y in 0..height {
            for x in 0..width {
                data[(y * width + x) * 3..][..3].copy_from_slice(&pixel(x, y));
            }
        }
        arr
    }

    fn write_jpeg(prefix: &str, quality: u8, arr: &Arc<NDArray>) -> PathBuf {
        let path = temp_path(prefix);
        let mut writer = JpegWriter::new(quality);
        writer.open_file(&path, NDFileOpenMode::WRITE, arr).unwrap();
        writer.write_file(arr).unwrap();
        writer.close_file().unwrap();
        path
    }

    /// libjpeg halves the chroma each way at every quality, and its DCT
    /// scaling averages each 2x2 block's colour: alternate red and blue
    /// columns come out purple, not the colour of one column.
    #[test]
    fn rgb_chroma_is_halved_as_libjpeg_halves_it() {
        let stripes = Arc::new(rgb1(32, 32, |x, _| {
            if x % 2 == 0 { [255, 0, 0] } else { [0, 0, 255] }
        }));
        for quality in [50, 75, 95] {
            let path = write_jpeg("jpeg_stripes", quality, &stripes);
            let bytes = std::fs::read(&path).unwrap();
            let (dims, pixels) = decode(&path);
            std::fs::remove_file(&path).ok();
            // SOF0's first component (Y): its sampling factors byte.
            let sof = bytes.windows(2).position(|m| m == [0xFF, 0xC0]).unwrap();
            assert_eq!(bytes[sof + 11], 0x22, "quality {quality}: Y not 2x2");
            assert_eq!(dims, [3, 32, 32]);
            // Red and blue alike, on average, down each kind of column.
            for parity in [0, 1] {
                let mean = |c: usize| {
                    let mut sum = 0;
                    for y in 8..24 {
                        for x in (8 + parity..24).step_by(2) {
                            sum += i32::from(pixels[(y * 32 + x) * 3 + c]);
                        }
                    }
                    sum / 128
                };
                let (r, b) = (mean(0), mean(2));
                assert!(
                    (r - b).abs() < 10,
                    "quality {quality}, columns {parity}: R {r} B {b} is not purple"
                );
            }
        }
    }

    /// C's writeFile takes its RGB2 and RGB3 row buffer from malloc
    /// (NDFileJPEG.cpp:130, :137), not from the frame's pool.
    #[test]
    fn an_rgb2_write_takes_nothing_from_the_frame_s_pool() {
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        let mut arr = NDArray::new(
            vec![
                NDDimension::new(5),
                NDDimension::new(3),
                NDDimension::new(4),
            ],
            NDDataType::UInt8,
        );
        arr.attributes.add(NDAttribute::new_static(
            "ColorMode",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(NDColorMode::RGB2 as i32),
        ));
        // A pool the frame fills.
        let pool = ad_core_rs::ndarray_pool::DriverPool::standalone(60);
        let frame = pool.alloc_copy(&arr).unwrap().share();
        let path = write_jpeg("jpeg_rgb2_pool", 75, frame.array());
        assert_eq!(decode(&path).0, [3, 5, 4]);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_adp12_rgb2_jpeg_written_as_rgb_not_grayscale() {
        // RGB2 [x=5, c=3, y=4]: C writes width=5, height=4, 3 JCS_RGB
        // components (NDFileJPEG.cpp:67-78). The Rust converts to RGB1 first;
        // before the fix the stale ColorMode=RGB2 attribute made info() read
        // the RGB1 dims as width=3, color=5 -> a 3x4 grayscale JPEG. The
        // file must be RGB24 5x4, not grayscale 3x4.
        let dims = jpeg_roundtrip_dims("jpeg_rgb2", NDColorMode::RGB2, vec![5, 3, 4]);
        assert_eq!(dims, vec![3, 5, 4]);
    }

    #[test]
    fn test_adp12_rgb3_jpeg_written_as_rgb_not_grayscale() {
        // RGB3 [x=5, y=4, c=3]: C writes width=5, height=4, 3 components
        // (NDFileJPEG.cpp:72-78). The file must be RGB24 5x4.
        let dims = jpeg_roundtrip_dims("jpeg_rgb3", NDColorMode::RGB3, vec![5, 4, 3]);
        assert_eq!(dims, vec![3, 5, 4]);
    }
}
