use asyn_rs::port::InterfaceMask;
use std::collections::BTreeMap;
use std::io::{Read, Write};
use std::ops::Range;
use std::path::Path;
use std::sync::Arc;

use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute, NDAttributeList};
use ad_core_rs::color::NDColorMode;
use ad_core_rs::error::{ADError, ADResult};
use ad_core_rs::memory::checked_product;
use ad_core_rs::ndarray::{NDArray, NDDataType, NDDimension};
use ad_core_rs::ndarray_pool::NDArrayPool;
use ad_core_rs::plugin::file_base::{NDFileOpenMode, NDFileWriter};
use ad_core_rs::plugin::file_controller::{FileControl, FileEnd, FilePluginController};
use ad_core_rs::plugin::runtime::{NDPluginProcess, PluginAttributes, PluginPool, ProcessResult};
use epics_libcom_rs::cfmt::CFloat;
use parking_lot::Mutex;

// TIFF tag numbers. 256-339 are the baseline tags C sets through TIFFSetField
// (NDFileTIFF.cpp:231-238, :244-267); 65000-65003 and 65010+ are the custom
// EPICS tags (:38-42). The rest are only read, as TIFFReadDirectory reads them.
const TAG_IMAGE_WIDTH: u16 = 256;
const TAG_IMAGE_LENGTH: u16 = 257;
const TAG_BITS_PER_SAMPLE: u16 = 258;
const TAG_COMPRESSION: u16 = 259;
const TAG_PHOTOMETRIC: u16 = 262;
const TAG_FILL_ORDER: u16 = 266;
const TAG_IMAGE_DESCRIPTION: u16 = 270;
const TAG_MAKE: u16 = 271;
const TAG_MODEL: u16 = 272;
const TAG_STRIP_OFFSETS: u16 = 273;
const TAG_SAMPLES_PER_PIXEL: u16 = 277;
const TAG_ROWS_PER_STRIP: u16 = 278;
const TAG_STRIP_BYTE_COUNTS: u16 = 279;
const TAG_MIN_SAMPLE_VALUE: u16 = 280;
const TAG_MAX_SAMPLE_VALUE: u16 = 281;
const TAG_PLANAR_CONFIG: u16 = 284;
const TAG_SOFTWARE: u16 = 305;
const TAG_COLOR_MAP: u16 = 320;
const TAG_TILE_WIDTH: u16 = 322;
const TAG_TILE_LENGTH: u16 = 323;
const TAG_TILE_OFFSETS: u16 = 324;
const TAG_TILE_BYTE_COUNTS: u16 = 325;
const TAG_EXTRA_SAMPLES: u16 = 338;
const TAG_SAMPLE_FORMAT: u16 = 339;
const TAG_SMIN_SAMPLE_VALUE: u16 = 340;
const TAG_SMAX_SAMPLE_VALUE: u16 = 341;
const TAG_DATA_TYPE: u16 = 32996;
const TAG_IMAGE_DEPTH: u16 = 32997;
const TAG_TILE_DEPTH: u16 = 32998;
const TIFFTAG_NDTIMESTAMP: u16 = 65000;
const TIFFTAG_UNIQUEID: u16 = 65001;
const TIFFTAG_EPICSTSSEC: u16 = 65002;
const TIFFTAG_EPICSTSNSEC: u16 = 65003;
const TIFFTAG_FIRST_ATTRIBUTE: u16 = 65010;

// TIFF field types.
const TYPE_BYTE: u16 = 1;
const TYPE_ASCII: u16 = 2;
const TYPE_SHORT: u16 = 3;
const TYPE_LONG: u16 = 4;
const TYPE_RATIONAL: u16 = 5;
const TYPE_SBYTE: u16 = 6;
const TYPE_UNDEFINED: u16 = 7;
const TYPE_SSHORT: u16 = 8;
const TYPE_SLONG: u16 = 9;
const TYPE_SRATIONAL: u16 = 10;
const TYPE_FLOAT: u16 = 11;
const TYPE_DOUBLE: u16 = 12;
const TYPE_LONG8: u16 = 16;
const TYPE_SLONG8: u16 = 17;

// libtiff constants, as passed by C.
const COMPRESSION_NONE: u16 = 1;
const PHOTOMETRIC_MINISBLACK: u16 = 1;
const PHOTOMETRIC_RGB: u16 = 2;
const PHOTOMETRIC_PALETTE: u16 = 3;
const PLANARCONFIG_CONTIG: u16 = 1;
const PLANARCONFIG_SEPARATE: u16 = 2;
const SAMPLEFORMAT_UINT: u16 = 1;
const SAMPLEFORMAT_INT: u16 = 2;
const SAMPLEFORMAT_IEEEFP: u16 = 3;
const SAMPLEFORMAT_VOID: u16 = 4;
const SAMPLEFORMAT_COMPLEXIEEEFP: u16 = 6;

/// The image geometry C derives in `NDFileTIFF::openFile` (NDFileTIFF.cpp:
/// 180-224) together with the strip layout its `writeFile` (:383-406) writes.
///
/// The two are one decision: RGB2 and RGB3 are stored as three *separate* colour
/// planes (`PLANARCONFIG_SEPARATE`), and RGB2 additionally uses one row per strip
/// because its source rows interleave the planes. Deriving both from a single
/// struct is what keeps the tag values and the strip bytes from disagreeing.
struct TiffLayout {
    width: usize,
    height: usize,
    samples_per_pixel: u16,
    photometric: u16,
    planar_config: u16,
    rows_per_strip: usize,
    color_mode: NDColorMode,
}

/// One IFD entry, ready to be laid out.
struct IfdEntry {
    tag: u16,
    field_type: u16,
    count: u32,
    /// Encoded value bytes; inlined into the entry when ≤ 4 bytes, otherwise
    /// written to the value area and referenced by offset.
    data: Vec<u8>,
}

impl IfdEntry {
    fn ascii(tag: u16, value: &str) -> Self {
        let mut data = value.as_bytes().to_vec();
        data.push(0); // TIFF ASCII values are NUL-terminated, and the NUL counts.
        Self {
            tag,
            field_type: TYPE_ASCII,
            count: data.len() as u32,
            data,
        }
    }

    fn short(tag: u16, values: &[u16]) -> Self {
        Self {
            tag,
            field_type: TYPE_SHORT,
            count: values.len() as u32,
            data: values.iter().flat_map(|v| v.to_le_bytes()).collect(),
        }
    }

    fn long(tag: u16, values: &[u32]) -> Self {
        Self {
            tag,
            field_type: TYPE_LONG,
            count: values.len() as u32,
            data: values.iter().flat_map(|v| v.to_le_bytes()).collect(),
        }
    }

    /// libtiff writes the size tags (ImageWidth, ImageLength, RowsPerStrip) as
    /// SHORT when the value fits and LONG otherwise (`TIFFWriteDirectoryTag
    /// ShortLong`), so a C-written file uses whichever the value calls for.
    fn short_or_long(tag: u16, value: usize) -> ADResult<Self> {
        let value = u32::try_from(value)
            .map_err(|_| ADError::InvalidDimensions("TIFF dimension exceeds 2^32".into()))?;
        Ok(if value <= u32::from(u16::MAX) {
            Self::short(tag, &[value as u16])
        } else {
            Self::long(tag, &[value])
        })
    }

    fn double(tag: u16, value: f64) -> Self {
        Self {
            tag,
            field_type: TYPE_DOUBLE,
            count: 1,
            data: value.to_le_bytes().to_vec(),
        }
    }
}

/// Format an NDAttribute value as the C++ `epicsSnprintf` "name:value" tag
/// string (NDFileTIFF.cpp:303-327). Numeric values keep their type, not a
/// generic stringification: signed `%lld`, unsigned `%llu`, float `%f`.
/// An undefined attribute has no tag, and takes no tag number (:330-346).
fn attribute_tag_string(attr: &NDAttribute) -> Option<String> {
    let value = match &attr.value {
        NDAttrValue::Int8(v) => format!("{}", v),
        NDAttrValue::Int16(v) => format!("{}", v),
        NDAttrValue::Int32(v) => format!("{}", v),
        NDAttrValue::Int64(v) => format!("{}", v),
        NDAttrValue::UInt8(v) => format!("{}", v),
        NDAttrValue::UInt16(v) => format!("{}", v),
        NDAttrValue::UInt32(v) => format!("{}", v),
        NDAttrValue::UInt64(v) => format!("{}", v),
        // C++ uses "%f" which is 6 fractional digits.
        NDAttrValue::Float32(v) => format!("{:.6}", CFloat(f64::from(*v))),
        NDAttrValue::Float64(v) => format!("{:.6}", CFloat(*v)),
        NDAttrValue::String(s) => s.clone(),
        NDAttrValue::Undefined => return None,
    };
    Some(format!("{}:{}", attr.name, value))
}

/// C `NDAttributeList::add(name, description, type, value)`
/// (NDAttributeList.cpp:60-77): an attribute already on the list under
/// `name` keeps its description, source and type and takes only the value.
fn add_value(list: &mut NDAttributeList, name: &str, description: &str, value: NDAttrValue) {
    use NDAttrValue as V;
    let Some(existing) = list.get(name) else {
        list.add(NDAttribute::new_static(
            name,
            description,
            NDAttrSource::Driver,
            value,
        ));
        return;
    };
    // C's setValue reads the value's bytes as the attribute's type
    // (NDAttribute.cpp:182-234), text as a number among them; here the text
    // is read as a number of that type, and text that is not one leaves the
    // value as it was, as an undefined attribute's does in C.
    let text = value.as_string();
    let value = match existing.value {
        V::Int8(_) => text.parse().ok().map(V::Int8),
        V::UInt8(_) => text.parse().ok().map(V::UInt8),
        V::Int16(_) => text.parse().ok().map(V::Int16),
        V::UInt16(_) => text.parse().ok().map(V::UInt16),
        V::Int32(_) => text.parse().ok().map(V::Int32),
        V::UInt32(_) => text.parse().ok().map(V::UInt32),
        V::Int64(_) => text.parse().ok().map(V::Int64),
        V::UInt64(_) => text.parse().ok().map(V::UInt64),
        V::Float32(_) => text.parse().ok().map(V::Float32),
        V::Float64(_) => text.parse().ok().map(V::Float64),
        V::String(_) => Some(V::String(text)),
        V::Undefined => None,
    };
    if let Some(value) = value {
        let mut attr = existing.clone();
        attr.value = value;
        list.add(attr);
    }
}

/// TIFF file writer and reader, as C `NDFileTIFF`.
pub struct TiffWriter {
    open: Option<OpenTiff>,
    /// The plugin's own set, C `getAttributes` in `openFile` and `readFile`.
    plugin_attributes: NDAttributeList,
}

/// What C's `openFile` leaves in `this->tiff` for `writeFile` or `readFile`.
enum OpenTiff {
    /// The file created, with the layout and tags `TIFFSetField` fixed from
    /// the frame it was opened with (NDFileTIFF.cpp:115-355).
    Write { file: std::fs::File, tiff: TiffFile },
    /// The file and the first directory `TIFFOpen` read from it (:103).
    Read {
        bytes: Vec<u8>,
        directory: TiffDirectory,
    },
}

impl TiffWriter {
    pub fn new() -> Self {
        Self {
            open: None,
            plugin_attributes: NDAttributeList::new(),
        }
    }

    /// C's `openFile` structure switch (NDFileTIFF.cpp:180-224). Note the two
    /// RGB planar layouts: RGB2 gets `rowsPerStrip = 1` because its rows
    /// interleave the three planes, RGB3 keeps `rowsPerStrip = sizeY` because
    /// each plane is already contiguous. Both are `PLANARCONFIG_SEPARATE`.
    fn layout(array: &NDArray) -> ADResult<TiffLayout> {
        // The ColorMode *attribute* is the only source of truth, defaulting to
        // Mono when it is absent — C `int colorMode = NDColorModeMono;` (:81)
        // overwritten only by the attribute (:135-136). `info().color_mode` is
        // that rule's single owner. Inferring a colour layout from the dimensions
        // instead made a 3-D array with no ColorMode attribute look like RGB1 and
        // write a file, where C matches none of its 3-D branches (each requires
        // the attribute, :196/:204/:212), falls through to the else, and returns
        // asynError (:220-224).
        let color_mode = array.info().color_mode;
        let mono = |width: usize, height: usize| TiffLayout {
            width,
            height,
            samples_per_pixel: 1,
            photometric: PHOTOMETRIC_MINISBLACK,
            planar_config: PLANARCONFIG_CONTIG,
            rows_per_strip: height,
            color_mode: NDColorMode::Mono,
        };

        Ok(match array.dims.as_slice() {
            [x] => mono(x.size, 1),
            [x, y] => mono(x.size, y.size),
            [c, x, y] if c.size == 3 && color_mode == NDColorMode::RGB1 => TiffLayout {
                width: x.size,
                height: y.size,
                samples_per_pixel: 3,
                photometric: PHOTOMETRIC_RGB,
                planar_config: PLANARCONFIG_CONTIG,
                rows_per_strip: y.size,
                color_mode: NDColorMode::RGB1,
            },
            [x, c, y] if c.size == 3 && color_mode == NDColorMode::RGB2 => TiffLayout {
                width: x.size,
                height: y.size,
                samples_per_pixel: 3,
                photometric: PHOTOMETRIC_RGB,
                planar_config: PLANARCONFIG_SEPARATE,
                rows_per_strip: 1,
                color_mode: NDColorMode::RGB2,
            },
            [x, y, c] if c.size == 3 && color_mode == NDColorMode::RGB3 => TiffLayout {
                width: x.size,
                height: y.size,
                samples_per_pixel: 3,
                photometric: PHOTOMETRIC_RGB,
                planar_config: PLANARCONFIG_SEPARATE,
                rows_per_strip: y.size,
                color_mode: NDColorMode::RGB3,
            },
            _ => {
                return Err(ADError::InvalidDimensions(
                    "unsupported array structure".into(),
                ));
            }
        })
    }

    /// C `sampleFormat`/`bitsPerSample` (NDFileTIFF.cpp:139-179).
    fn sample_format_and_bits(data_type: NDDataType) -> (u16, u16) {
        match data_type {
            NDDataType::Int8 => (SAMPLEFORMAT_INT, 8),
            NDDataType::UInt8 => (SAMPLEFORMAT_UINT, 8),
            NDDataType::Int16 => (SAMPLEFORMAT_INT, 16),
            NDDataType::UInt16 => (SAMPLEFORMAT_UINT, 16),
            NDDataType::Int32 => (SAMPLEFORMAT_INT, 32),
            NDDataType::UInt32 => (SAMPLEFORMAT_UINT, 32),
            NDDataType::Int64 => (SAMPLEFORMAT_INT, 64),
            NDDataType::UInt64 => (SAMPLEFORMAT_UINT, 64),
            NDDataType::Float32 => (SAMPLEFORMAT_IEEEFP, 32),
            NDDataType::Float64 => (SAMPLEFORMAT_IEEEFP, 64),
        }
    }

    /// The strips C's `writeFile` emits, as `(strip index, source byte range)`
    /// **in the order C writes them** (NDFileTIFF.cpp:383-406).
    ///
    /// For RGB2 that order is not the strip order: C walks rows and writes red
    /// row *s* as strip `s`, green as strip `sizeY + s`, blue as strip
    /// `2*sizeY + s`, so the file's byte stream stays row-interleaved while the
    /// StripOffsets table de-interleaves it into three planes. A reader walking
    /// strips in index order therefore sees plane R, plane G, plane B — which is
    /// exactly how C's own `readFile` recovers the image (:497-505, as RGB3).
    fn strip_writes(layout: &TiffLayout, bytes_per_sample: usize) -> Vec<(usize, Range<usize>)> {
        let TiffLayout { width, height, .. } = *layout;
        match layout.color_mode {
            NDColorMode::RGB2 => {
                let strip = width * bytes_per_sample; // one row of one plane
                let mut writes = Vec::with_capacity(3 * height);
                for row in 0..height {
                    let red = 3 * row * strip;
                    writes.push((row, red..red + strip));
                    writes.push((height + row, red + strip..red + 2 * strip));
                    writes.push((2 * height + row, red + 2 * strip..red + 3 * strip));
                }
                writes
            }
            NDColorMode::RGB3 => {
                let plane = width * height * bytes_per_sample;
                (0..3).map(|p| (p, p * plane..(p + 1) * plane)).collect()
            }
            // Mono and RGB1 are chunky: a single strip holding the whole image.
            _ => {
                let total =
                    width * height * usize::from(layout.samples_per_pixel) * bytes_per_sample;
                vec![(0, 0..total)]
            }
        }
    }

    /// The tags C's `openFile` sets from the frame it opens with and from
    /// `attributes`, its `pFileAttributes` (NDFileTIFF.cpp:226-355): every tag
    /// of the file but the strip tables `writeFile` fills.
    fn tags(
        array: &NDArray,
        attributes: &NDAttributeList,
        layout: &TiffLayout,
    ) -> ADResult<Vec<IfdEntry>> {
        let (sample_format, bits_per_sample) =
            Self::sample_format_and_bits(array.data().data_type());
        let samples = usize::from(layout.samples_per_pixel);
        let mut entries = vec![
            IfdEntry::short_or_long(TAG_IMAGE_WIDTH, layout.width)?,
            IfdEntry::short_or_long(TAG_IMAGE_LENGTH, layout.height)?,
            IfdEntry::short(TAG_BITS_PER_SAMPLE, &vec![bits_per_sample; samples]),
            IfdEntry::short(TAG_COMPRESSION, &[COMPRESSION_NONE]),
            IfdEntry::short(TAG_PHOTOMETRIC, &[layout.photometric]),
            IfdEntry::short(TAG_SAMPLES_PER_PIXEL, &[layout.samples_per_pixel]),
            IfdEntry::short_or_long(TAG_ROWS_PER_STRIP, layout.rows_per_strip)?,
            IfdEntry::short(TAG_PLANAR_CONFIG, &[layout.planar_config]),
            IfdEntry::short(TAG_SAMPLE_FORMAT, &vec![sample_format; samples]),
        ];

        // Standard tags derived from well-known attributes (NDFileTIFF.cpp:244-267).
        let model = attributes
            .get("Model")
            .map(|a| a.value.as_string())
            .unwrap_or_else(|| "Unknown".to_string());
        let make = attributes
            .get("Manufacturer")
            .map(|a| a.value.as_string())
            .unwrap_or_else(|| "Unknown".to_string());
        entries.push(IfdEntry::ascii(TAG_MODEL, &model));
        entries.push(IfdEntry::ascii(TAG_MAKE, &make));
        entries.push(IfdEntry::ascii(TAG_SOFTWARE, "EPICS areaDetector"));
        if let Some(desc) = attributes.get("TIFFImageDescription") {
            entries.push(IfdEntry::ascii(
                TAG_IMAGE_DESCRIPTION,
                &desc.value.as_string(),
            ));
        }

        // EPICS metadata tags 65000-65003 — types per C's tiffFieldInfo (:47-51).
        entries.push(IfdEntry::double(TIFFTAG_NDTIMESTAMP, array.time_stamp));
        entries.push(IfdEntry::long(TIFFTAG_UNIQUEID, &[array.unique_id as u32]));
        entries.push(IfdEntry::long(TIFFTAG_EPICSTSSEC, &[array.timestamp.sec]));
        entries.push(IfdEntry::long(TIFFTAG_EPICSTSNSEC, &[array.timestamp.nsec]));

        // NDArray attributes as ASCII tags from 65010 up to C's
        // TIFFTAG_LAST_ATTRIBUTE, 65535 (:277-355).
        let tags = TIFFTAG_FIRST_ATTRIBUTE..=u16::MAX;
        for (tag, text) in tags.zip(attributes.iter().filter_map(attribute_tag_string)) {
            entries.push(IfdEntry::ascii(tag, &text));
        }
        Ok(entries)
    }

    fn attach_color_mode(array: &mut NDArray, color_mode: NDColorMode) {
        add_value(
            &mut array.attributes,
            "ColorMode",
            "Color Mode",
            NDAttrValue::Int32(color_mode as i32),
        );
    }
}

/// A classic little-endian TIFF laid out from the frame C's `openFile` set
/// it up with: header, strip data, then the IFD and its value area. All but
/// the strips' samples is fixed at open, so the file's size is known before
/// it is created.
///
/// Written by hand rather than through the `tiff` crate because that crate
/// cannot express `PLANARCONFIG_SEPARATE` (its ImageEncoder assumes chunky
/// strips of `width * samples` each) and unconditionally emits XResolution /
/// YResolution / ResolutionUnit, which C never sets. The tag set is exactly
/// C's `TIFFSetField` calls, [`TiffWriter::tags`], plus the baseline
/// structural tags libtiff itself writes (StripOffsets, StripByteCounts).
struct TiffFile {
    /// Each strip's source byte range, in the order C writes them.
    strips: Vec<Range<usize>>,
    /// The bytes the strips take from the frame.
    needs: usize,
    color_mode: NDColorMode,
    ifd_offset: usize,
    /// The IFD and its value area.
    directory: Vec<u8>,
}

impl TiffFile {
    fn new(layout: &TiffLayout, bytes_per_sample: usize, tags: &[IfdEntry]) -> ADResult<Self> {
        // libtiff's TIFFWriteEncodedStrip writes no strip of an image with
        // no columns or rows.
        if layout.width == 0 || layout.height == 0 {
            return Err(ADError::InvalidDimensions(format!(
                "TIFF: a {}x{} image is empty",
                layout.width, layout.height
            )));
        }
        let writes = TiffWriter::strip_writes(layout, bytes_per_sample);
        let mut strip_offsets = vec![0u32; writes.len()];
        let mut strip_byte_counts = vec![0u32; writes.len()];
        let mut end = 8;
        for (index, range) in &writes {
            strip_offsets[*index] = end as u32;
            strip_byte_counts[*index] = range.len() as u32;
            end += range.len();
        }
        // IFDs must begin on a word boundary.
        let ifd_offset = end + end % 2;

        let strips = [
            IfdEntry::long(TAG_STRIP_OFFSETS, &strip_offsets),
            IfdEntry::long(TAG_STRIP_BYTE_COUNTS, &strip_byte_counts),
        ];
        let mut entries: Vec<&IfdEntry> = tags.iter().chain(&strips).collect();
        entries.sort_by_key(|e| e.tag); // TIFF requires ascending tag order

        let ifd_size = 2 + 12 * entries.len() + 4;
        let mut values_offset = ifd_offset + ifd_size;
        let mut directory: Vec<u8> = Vec::with_capacity(ifd_size);
        let mut values: Vec<u8> = Vec::new();

        directory.extend_from_slice(&(entries.len() as u16).to_le_bytes());
        for entry in &entries {
            directory.extend_from_slice(&entry.tag.to_le_bytes());
            directory.extend_from_slice(&entry.field_type.to_le_bytes());
            directory.extend_from_slice(&entry.count.to_le_bytes());
            if entry.data.len() <= 4 {
                let mut inline = entry.data.clone();
                inline.resize(4, 0);
                directory.extend_from_slice(&inline);
            } else {
                directory.extend_from_slice(&(values_offset as u32).to_le_bytes());
                values.extend_from_slice(&entry.data);
                if values.len() % 2 != 0 {
                    values.push(0);
                }
                values_offset = ifd_offset + ifd_size + values.len();
            }
        }
        directory.extend_from_slice(&0u32.to_le_bytes()); // no next IFD
        directory.extend_from_slice(&values);
        // A classic TIFF's offsets are 32 bits: libtiff refuses the strip
        // that ends past them (tif_write.c:734) and the directory that does
        // (tif_dirwrite.c:793, :2327), and the directory ends the file.
        if u32::try_from(ifd_offset + directory.len()).is_err() {
            return Err(ADError::InvalidDimensions(
                "TIFF: the file passes 4 GiB, a classic TIFF's limit".into(),
            ));
        }
        Ok(Self {
            strips: writes.into_iter().map(|(_, range)| range).collect(),
            needs: end - 8,
            color_mode: layout.color_mode,
            ifd_offset,
            directory,
        })
    }

    fn check(&self, raw: &[u8]) -> ADResult<()> {
        if raw.len() < self.needs {
            return Err(ADError::InvalidDimensions(format!(
                "TIFF: array holds {} bytes, the {:?} layout needs {}",
                raw.len(),
                self.color_mode,
                self.needs
            )));
        }
        Ok(())
    }

    /// The file, with `raw`'s samples in its strips.
    fn encode(&self, raw: &[u8]) -> ADResult<Vec<u8>> {
        self.check(raw)?;
        let mut out = Vec::with_capacity(self.ifd_offset + self.directory.len());
        out.extend_from_slice(b"II"); // little-endian
        out.extend_from_slice(&42u16.to_le_bytes());
        out.extend_from_slice(&(self.ifd_offset as u32).to_le_bytes());
        for range in &self.strips {
            out.extend_from_slice(&raw[range.clone()]);
        }
        out.resize(self.ifd_offset, 0);
        out.extend_from_slice(&self.directory);
        Ok(out)
    }
}

impl NDFileWriter for TiffWriter {
    fn open_file(&mut self, path: &Path, mode: NDFileOpenMode, array: &NDArray) -> ADResult<()> {
        self.open = None;
        // C reads but does not append (NDFileTIFF.cpp:102).
        if mode.contains(NDFileOpenMode::APPEND) {
            return Err(ADError::UnsupportedConversion(
                "NDFileTIFF cannot append".into(),
            ));
        }
        if mode.contains(NDFileOpenMode::READ) {
            let bytes = read_tiff(path).map_err(|e| open_failed(path, e))?;
            let directory = TiffDirectory::parse(&bytes).map_err(|e| open_failed(path, e))?;
            self.open = Some(OpenTiff::Read { bytes, directory });
            return Ok(());
        }
        // C lays the file out from the type a compressed frame was compressed
        // from (NDFileTIFF.cpp:138-179) and writes its codec bytes as pixels,
        // reading past them; not copied.
        if array.codec.is_some() {
            return Err(ADError::UnsupportedConversion(
                "TIFF cannot write a compressed frame".into(),
            ));
        }
        // Every refusal comes before the file is made. C's TIFFOpen creates it
        // ahead of the structure check (NDFileTIFF.cpp:120 vs :180-224), and an
        // empty image or a file past 4 GiB fails C's TIFFWriteEncodedStrip at
        // write (:383-418), after which Single mode still hands the frame on
        // (NDPluginFile.cpp:244-252); either way C leaves a header-only file.
        // Here no file is made and a refused frame is not handed on. A frame
        // shorter than its dimensions C reads past; refused.
        let layout = Self::layout(array)?;
        // The plugin's set, then the frame's on top (:240-242).
        let mut attributes = self.plugin_attributes.clone();
        attributes.copy_from(&array.attributes);
        let tags = Self::tags(array, &attributes, &layout)?;
        let tiff = TiffFile::new(&layout, array.data().data_type().element_size(), &tags)?;
        tiff.check(array.data().as_u8_slice())?;
        let file = std::fs::File::create(path).map_err(|e| open_failed(path, e))?;
        self.open = Some(OpenTiff::Write { file, tiff });
        Ok(())
    }

    fn write_file(&mut self, array: &Arc<NDArray>) -> ADResult<()> {
        let Some(OpenTiff::Write { file, tiff }) = &mut self.open else {
            return Err(ADError::UnsupportedConversion("no file open".into()));
        };
        file.write_all(&tiff.encode(array.data().as_u8_slice())?)?;
        Ok(())
    }

    fn read_file(&mut self, pool: &NDArrayPool) -> ADResult<NDArray> {
        let Some(OpenTiff::Read { bytes, directory }) = &self.open else {
            return Err(ADError::UnsupportedConversion("no file open".into()));
        };
        directory.read_image(bytes, self.plugin_attributes.clone(), pool)
    }

    fn close_file(&mut self) -> ADResult<()> {
        self.open = None;
        Ok(())
    }

    fn supports_multiple_arrays(&self) -> bool {
        false
    }

    fn set_plugin_attributes(&mut self, attributes: &NDAttributeList) {
        self.plugin_attributes.clone_from(attributes);
    }
}

/// The size of one value of `kind`, for the integer types every
/// TIFFReadDirEntry* reader takes.
fn integer_size(kind: u16) -> Option<usize> {
    match kind {
        TYPE_BYTE | TYPE_SBYTE => Some(1),
        TYPE_SHORT | TYPE_SSHORT => Some(2),
        TYPE_LONG | TYPE_SLONG => Some(4),
        TYPE_LONG8 | TYPE_SLONG8 => Some(8),
        _ => None,
    }
}

/// [`integer_size`], plus the float and rational types
/// TIFFReadDirEntryDoubleArray also takes.
fn double_size(kind: u16) -> Option<usize> {
    match kind {
        TYPE_FLOAT => Some(4),
        TYPE_RATIONAL | TYPE_SRATIONAL | TYPE_DOUBLE => Some(8),
        _ => integer_size(kind),
    }
}

/// C's line for a file `TIFFOpen` fails on (NDFileTIFF.cpp:107-111,
/// :120-124).
fn open_failed(path: &Path, cause: impl std::fmt::Display) -> ADError {
    ADError::Reported {
        lines: vec![format!(
            "NDFileTIFF:openFile error opening file {}\n",
            path.display()
        )],
        message: cause.to_string(),
        cause: Some(cause.to_string()),
    }
}

fn tiff_error(m: &str) -> ADError {
    ADError::UnsupportedConversion(format!("TIFF decode error: {m}"))
}

/// The file's bytes, the rest of them only behind a TIFF header, which is all
/// TIFFOpen reads of another file.
fn read_tiff(path: &Path) -> ADResult<Vec<u8>> {
    let mut file = crate::named_file::open(path)?;
    let mut bytes = Vec::new();
    Read::by_ref(&mut file).take(8).read_to_end(&mut bytes)?;
    tiff_format(&bytes)?;
    file.read_to_end(&mut bytes)?;
    Ok(bytes)
}

fn u16_at(bytes: &[u8], big_endian: bool, off: usize) -> ADResult<u16> {
    bytes
        .get(off..)
        .and_then(|b| b.first_chunk())
        .map(|&b| {
            if big_endian {
                u16::from_be_bytes(b)
            } else {
                u16::from_le_bytes(b)
            }
        })
        .ok_or_else(|| tiff_error("truncated"))
}

/// Whether the file with these first 8 bytes is big-endian, and a BigTIFF.
fn tiff_format(bytes: &[u8]) -> ADResult<(bool, bool)> {
    // libtiff reads either byte order: the header and IFD in the file's,
    // the samples swabbed to the host's (tif_postdecode).
    let big_endian = match bytes.get(0..2) {
        Some(b"II") => false,
        Some(b"MM") => true,
        _ => return Err(tiff_error("not a TIFF")),
    };
    let word = |off| u16_at(bytes, big_endian, off);
    // A BigTIFF widens the IFD offset, the entry count, and each entry's
    // count and value field to 8 bytes.
    let big = match word(2)? {
        42 => false,
        43 if word(4)? == 8 && word(6)? == 0 => true,
        _ => {
            return Err(tiff_error(
                "not a TIFF version 42, or 43 with 8-byte offsets",
            ));
        }
    };
    Ok((big_endian, big))
}

/// TIFFFetchStripThing cuts or zero-fills a table to the strip count; a
/// strip past the file's entries reads 0 here without that table, which C
/// allocates whole and crashes on for a 2^32-strip header.
fn at(table: &[u64], strip: usize) -> u64 {
    table.get(strip).copied().unwrap_or(0)
}

/// The first directory of a classic TIFF or BigTIFF as `TIFFOpen` reads it
/// (tif_dirread.c TIFFReadDirectory): a file it refuses fails C's `openFile`
/// (NDFileTIFF.cpp:103-108), and `readFile` reads the image from what it set.
struct TiffDirectory {
    big_endian: bool,
    width: usize,
    height: usize,
    samples_per_pixel: u64,
    bits: u64,
    compression: u64,
    photometric: u64,
    planar_config: u64,
    sample_format: u64,
    tiled: bool,
    rows_per_strip: usize,
    strips_per_plane: usize,
    planes: usize,
    /// TIFFScanlineSize: one row of one plane.
    scanline: u64,
    offsets: Vec<u64>,
    /// `None` where TIFFReadDirectory estimates them from the geometry.
    counts: Option<Vec<u64>>,
    reverse_bits: bool,
    /// The frame tags, where they read.
    time_stamp: Option<f64>,
    unique_id: Option<u32>,
    epics_sec: Option<u32>,
    epics_nsec: Option<u32>,
    /// The attribute tags' text, in tag order.
    attribute_tags: Vec<String>,
}

impl TiffDirectory {
    fn parse(bytes: &[u8]) -> ADResult<Self> {
        let err = tiff_error;

        let (big_endian, big) = tiff_format(bytes)?;
        // An offset read from a BigTIFF can be anywhere up to u64::MAX.
        let read_u16 = |off: usize| u16_at(bytes, big_endian, off);
        let read_u32 = |off: usize| -> ADResult<u32> {
            bytes
                .get(off..)
                .and_then(|b| b.first_chunk())
                .map(|&b| {
                    if big_endian {
                        u32::from_be_bytes(b)
                    } else {
                        u32::from_le_bytes(b)
                    }
                })
                .ok_or_else(|| err("truncated"))
        };
        let read_u64 = |off: usize| -> ADResult<u64> {
            bytes
                .get(off..)
                .and_then(|b| b.first_chunk())
                .map(|&b| {
                    if big_endian {
                        u64::from_be_bytes(b)
                    } else {
                        u64::from_le_bytes(b)
                    }
                })
                .ok_or_else(|| err("truncated"))
        };

        let field = if big { 8 } else { 4 };
        let word = |off: usize| -> ADResult<usize> {
            let v = if big {
                read_u64(off)?
            } else {
                u64::from(read_u32(off)?)
            };
            usize::try_from(v).map_err(|_| err("truncated"))
        };

        // The entry of each tag; a repeated tag keeps its first, as
        // TIFFReadDirectory ignores the later ones.
        let ifd = word(if big { 8 } else { 4 })?;
        let (entry_count, first) = if big {
            (word(ifd)?, ifd + 8)
        } else {
            (usize::from(read_u16(ifd)?), ifd + 2)
        };
        // TIFFFetchDirectory takes 1 to 4096 entries, all inside the file.
        let entry_size = 4 + 2 * field;
        if !(1..=4096).contains(&entry_count) || first + entry_size * entry_count > bytes.len() {
            return Err(err("bad directory"));
        }
        let mut entries: BTreeMap<u16, usize> = BTreeMap::new();
        for i in 0..entry_count {
            let entry = first + entry_size * i;
            entries.entry(read_u16(entry)?).or_insert(entry);
        }
        // An entry's type, value size and values' bytes, for a type its reader
        // takes (`size`); another type, or values past the end of the file, fail
        // the open.
        let entry_bytes =
            |tag: u16, size: fn(u16) -> Option<usize>| -> ADResult<Option<(u16, usize, &[u8])>> {
                let Some(&entry) = entries.get(&tag) else {
                    return Ok(None);
                };
                let kind = read_u16(entry + 2)?;
                let size = size(kind).ok_or_else(|| err(&format!("tag {tag} has type {kind}")))?;
                let len = word(entry + 4)?
                    .checked_mul(size)
                    .ok_or_else(|| err("truncated"))?;
                let at = if len <= field {
                    entry + 4 + field
                } else {
                    word(entry + 4 + field)?
                };
                let raw = bytes
                    .get(at..)
                    .and_then(|b| b.get(..len))
                    .ok_or_else(|| err("truncated"))?;
                Ok(Some((kind, size, raw)))
            };
        // One value of up to 8 bytes, in the file's byte order.
        let unsigned = |v: &[u8]| {
            let mut b = [0; 8];
            if big_endian {
                b[8 - v.len()..].copy_from_slice(v);
                u64::from_be_bytes(b)
            } else {
                b[..v.len()].copy_from_slice(v);
                u64::from_le_bytes(b)
            }
        };
        // TIFFReadDirEntry*: every integer type reads, as long as no value is
        // negative; any other type fails the open.
        let values = |tag: u16| -> ADResult<Option<Vec<u64>>> {
            let Some((kind, size, raw)) = entry_bytes(tag, integer_size)? else {
                return Ok(None);
            };
            let signed = matches!(kind, TYPE_SBYTE | TYPE_SSHORT | TYPE_SLONG | TYPE_SLONG8);
            raw.chunks_exact(size)
                .map(|v| {
                    let value = unsigned(v);
                    if signed && value >> (8 * size - 1) != 0 {
                        return Err(err(&format!("tag {tag} has a negative value")));
                    }
                    Ok(value)
                })
                .collect::<ADResult<Vec<_>>>()
                .map(Some)
        };
        // TIFFReadDirEntryShort/Long: one value, no greater than `max`.
        let one = |tag: u16, max: u64| -> ADResult<Option<u64>> {
            match values(tag)?.as_deref() {
                None => Ok(None),
                Some(&[v]) if v <= max => Ok(Some(v)),
                Some(_) => Err(err(&format!("tag {tag} is not one value up to {max}"))),
            }
        };
        let short = u64::from(u16::MAX);
        let long = u64::from(u32::MAX);

        let width = one(TAG_IMAGE_WIDTH, long)?.ok_or_else(|| err("no ImageWidth"))? as usize;
        let height = one(TAG_IMAGE_LENGTH, long)?.ok_or_else(|| err("no ImageLength"))? as usize;
        let samples_per_pixel = match one(TAG_SAMPLES_PER_PIXEL, short)? {
            Some(0) => return Err(err("bad value 0 for SamplesPerPixel")),
            Some(n) => n,
            None => 1,
        };
        // One value, or one per sample all alike (TIFFReadDirEntryPersampleShort).
        let per_sample = |tag: u16| -> ADResult<Option<u64>> {
            let Some(v) = values(tag)? else {
                return Ok(None);
            };
            let samples = samples_per_pixel as usize;
            match v[..] {
                [one] if one <= short => Ok(Some(one)),
                _ if v.len() >= samples
                    && v.iter().all(|&s| s <= short)
                    && v[..samples].iter().all(|&s| s == v[0]) =>
                {
                    Ok(Some(v[0]))
                }
                _ => Err(err(&format!("tag {tag} is not one value per sample"))),
            }
        };
        let compression = per_sample(TAG_COMPRESSION)?.unwrap_or(u64::from(COMPRESSION_NONE));
        let bits = per_sample(TAG_BITS_PER_SAMPLE)?.ok_or_else(|| err("no BitsPerSample"))?;
        // Without a Photometric that reads, C's photoMetric is left uninitialized
        // (TIFFReadDirectory reads the tag with recover); refused here.
        let photometric =
            one(TAG_PHOTOMETRIC, short)?.ok_or_else(|| err("no PhotometricInterpretation"))?;
        // TIFFReadDirectory reads a Palette file without a ColorMap as RGB with 3
        // samples, else MinIsBlack, from 8 bits up, and fails it below 8. A
        // ColorMap sets only after BitsPerSample, with 3 << bits values that read.
        let colormap = || {
            entries.get(&TAG_BITS_PER_SAMPLE) < entries.get(&TAG_COLOR_MAP)
                && values(TAG_COLOR_MAP).ok().flatten().is_some_and(|v| {
                    Some(v.len() as u64)
                        == 1u64.checked_shl(bits as u32).and_then(|n| n.checked_mul(3))
                        && v.iter().all(|&c| c <= short)
                })
        };
        let photometric = if photometric == u64::from(PHOTOMETRIC_PALETTE) && !colormap() {
            if bits < 8 {
                return Err(err("no ColorMap for a Palette image"));
            }
            u64::from(if samples_per_pixel == 3 {
                PHOTOMETRIC_RGB
            } else {
                PHOTOMETRIC_MINISBLACK
            })
        } else {
            photometric
        };
        let planar_config =
            one(TAG_PLANAR_CONFIG, short)?.unwrap_or(u64::from(PLANARCONFIG_CONTIG));
        // _TIFFVSetField fails the open on a SampleFormat outside 1..=6, and sets
        // the sample format from DataType VOID..=IEEEFP as well; the later entry
        // of the two wins. Without either, C's sampleFormat is left
        // uninitialized; UINT here, as its 0 branch (:457-463) intends.
        let sample_format = match per_sample(TAG_SAMPLE_FORMAT)? {
            Some(v) if !(SAMPLEFORMAT_UINT..=SAMPLEFORMAT_COMPLEXIEEEFP).contains(&(v as u16)) => {
                return Err(err(&format!("bad value {v} for SampleFormat")));
            }
            v => v,
        };
        let data_type_format = match per_sample(TAG_DATA_TYPE)? {
            None => None,
            Some(0) => Some(SAMPLEFORMAT_VOID),
            Some(1) => Some(SAMPLEFORMAT_INT),
            Some(2) => Some(SAMPLEFORMAT_UINT),
            Some(3) => Some(SAMPLEFORMAT_IEEEFP),
            Some(v) => return Err(err(&format!("bad value {v} for DataType"))),
        };
        let sample_format = if entries.get(&TAG_DATA_TYPE) > entries.get(&TAG_SAMPLE_FORMAT) {
            data_type_format.map(u64::from)
        } else {
            sample_format
        }
        .unwrap_or(u64::from(SAMPLEFORMAT_UINT));
        // TIFFReadDirectory reads these too, and fails the open where an entry
        // does not read or its value does not set; readFile never looks at them.
        one(TAG_IMAGE_DEPTH, long)?;
        // A TileWidth or TileLength makes the file tiled.
        let mut tiled = false;
        for tag in [TAG_TILE_WIDTH, TAG_TILE_LENGTH] {
            tiled |= one(tag, long)?.is_some();
        }
        if one(TAG_TILE_DEPTH, long)? == Some(0) {
            return Err(err("bad value 0 for TileDepth"));
        }
        for tag in [TAG_MIN_SAMPLE_VALUE, TAG_MAX_SAMPLE_VALUE] {
            per_sample(tag)?;
        }
        // setExtraSamples: no more than one per sample, each a known kind or
        // Corel's 999.
        if let Some(v) = values(TAG_EXTRA_SAMPLES)?
            && (v.len() > samples_per_pixel as usize || v.iter().any(|&s| s > 2 && s != 999))
        {
            return Err(err(&format!("bad ExtraSamples {v:?}")));
        }
        for tag in [TAG_SMIN_SAMPLE_VALUE, TAG_SMAX_SAMPLE_VALUE] {
            if let Some((_, size, raw)) = entry_bytes(tag, double_size)?
                && raw.len() / size != samples_per_pixel as usize
            {
                return Err(err(&format!("tag {tag} is not one value per sample")));
            }
        }

        // libtiff refuses these at TIFFOpen (tif_dirread.c:3561, :3621, :4053).
        if width == 0 || height == 0 {
            return Err(err("no image"));
        }
        let rows_per_strip = match one(TAG_ROWS_PER_STRIP, long)? {
            Some(0) => return Err(err("bad value 0 for RowsPerStrip")),
            Some(rows) => rows,
            None => long,
        };
        let separate = planar_config == u64::from(PLANARCONFIG_SEPARATE);
        let planes = if separate { samples_per_pixel } else { 1 };
        // TIFFNumberOfStrips: howmany_32 gives 0 where height + RowsPerStrip
        // passes a u32, _TIFFMultiply32 gives 0 where the planes do, and
        // TIFFReadDirectory fails on 0 strips (tif_strip.c:61-72,
        // tif_dirread.c:3620).
        let strips_per_plane = if rows_per_strip == long {
            1
        } else if (height as u64) < long - (rows_per_strip - 1) {
            (height as u64).div_ceil(rows_per_strip)
        } else {
            0
        };
        if strips_per_plane == 0 || strips_per_plane * planes > long {
            return Err(err("zero number of strips"));
        }
        let (rows_per_strip, planes) = ((rows_per_strip as usize).min(height), planes as usize);
        let strips_per_plane = strips_per_plane as usize;
        let num_strips = strips_per_plane * planes;
        // TileOffsets and TileByteCounts fill the same tables as StripOffsets
        // and StripByteCounts; the later entry in the directory wins.
        let table = |strip: u16, tile: u16| -> ADResult<Option<Vec<u64>>> {
            let (strip_values, tile_values) = (values(strip)?, values(tile)?);
            Ok(if entries.get(&tile) > entries.get(&strip) {
                tile_values
            } else {
                strip_values
            })
        };
        let offsets =
            table(TAG_STRIP_OFFSETS, TAG_TILE_OFFSETS)?.ok_or_else(|| err("no StripOffsets"))?;
        let samples_in_scanline = if separate { 1 } else { samples_per_pixel };
        let scanline = width as u64 * (bits / 8) * samples_in_scanline;
        let file_size = bytes.len() as u64;
        // TIFFReadDirectory estimates the counts from the geometry (`None`) when
        // they are missing, when a single one is 0, past the file or short of the
        // image, or when the first two of more than two contiguous strips differ
        // (tif_dirread.c:3901-3976).
        let counts = match table(TAG_STRIP_BYTE_COUNTS, TAG_TILE_BYTE_COUNTS)? {
            None if num_strips != planes => return Err(err("no StripByteCounts")),
            Some(c)
                if num_strips == 1
                    && at(&offsets, 0) != 0
                    && (at(&c, 0) == 0
                        || at(&c, 0) > file_size.wrapping_sub(at(&offsets, 0))
                        || at(&c, 0) < scanline.saturating_mul(height as u64)) =>
            {
                None
            }
            Some(c)
                if !separate
                    && num_strips > 2
                    && at(&c, 0) != at(&c, 1)
                    && at(&c, 0) != 0
                    && at(&c, 1) != 0 =>
            {
                None
            }
            counts => counts,
        };
        // TIFFFillStrip reverses the bits of each raw strip byte where FillOrder
        // is LSB2MSB (tif_read.c:619-621). A FillOrder that does not read or set
        // leaves MSB2LSB: TIFFReadDirectory ignores that failure (:3804).
        let reverse_bits = one(TAG_FILL_ORDER, short).ok().flatten() == Some(2);

        // C's tag extender registers the frame tags and the attribute tags
        // (NDFileTIFF.cpp:47-51, :87-91); TIFFReadDirectory skips one that
        // does not read as its type (TIFFFetchNormalTag with recover).
        // TIFFReadDirEntryDouble: one value of any number type.
        let number = |tag: u16| -> Option<f64> {
            let (kind, size, raw) = entry_bytes(tag, double_size).ok().flatten()?;
            if raw.len() != size {
                return None;
            }
            let signed = |v: u64| ((v << (64 - 8 * size)) as i64 >> (64 - 8 * size)) as f64;
            Some(match kind {
                TYPE_SBYTE | TYPE_SSHORT | TYPE_SLONG | TYPE_SLONG8 => signed(unsigned(raw)),
                TYPE_FLOAT => f64::from(f32::from_bits(unsigned(raw) as u32)),
                TYPE_DOUBLE => f64::from_bits(unsigned(raw)),
                TYPE_RATIONAL | TYPE_SRATIONAL => {
                    let (numerator, denominator) =
                        (unsigned(&raw[..4]) as u32, unsigned(&raw[4..]));
                    match (kind, numerator) {
                        (_, 0) => 0.0,
                        (TYPE_RATIONAL, n) => f64::from(n) / denominator as f64,
                        // libtiff divides by the denominator taken unsigned.
                        (_, n) => f64::from(n as i32) / denominator as f64,
                    }
                }
                _ => unsigned(raw) as f64,
            })
        };
        // TIFFReadDirEntryByteArray, which takes ASCII, UNDEFINED, and each
        // integer type whose values fit a byte.
        let text = |tag: u16| -> Option<String> {
            let kind = read_u16(*entries.get(&tag)? + 2).ok()?;
            let raw = if matches!(kind, TYPE_ASCII | TYPE_UNDEFINED) {
                entry_bytes(tag, |_| Some(1)).ok().flatten()?.2.to_vec()
            } else {
                values(tag)
                    .ok()
                    .flatten()?
                    .into_iter()
                    .map(|v| u8::try_from(v).ok())
                    .collect::<Option<Vec<u8>>>()?
            };
            // readFile's C string ends at the first NUL.
            let end = raw.iter().position(|&b| b == 0).unwrap_or(raw.len());
            Some(String::from_utf8_lossy(&raw[..end]).into_owned())
        };
        let frame_tag = |tag: u16| one(tag, long).ok().flatten().map(|v| v as u32);

        Ok(Self {
            big_endian,
            width,
            height,
            samples_per_pixel,
            bits,
            compression,
            photometric,
            planar_config,
            sample_format,
            tiled,
            rows_per_strip,
            strips_per_plane,
            planes,
            scanline,
            offsets,
            counts,
            reverse_bits,
            time_stamp: number(TIFFTAG_NDTIMESTAMP),
            unique_id: frame_tag(TIFFTAG_UNIQUEID),
            epics_sec: frame_tag(TIFFTAG_EPICSTSSEC),
            epics_nsec: frame_tag(TIFFTAG_EPICSTSNSEC),
            attribute_tags: (TIFFTAG_FIRST_ATTRIBUTE..=u16::MAX)
                .filter_map(text)
                .collect(),
        })
    }

    /// C `readFile` (NDFileTIFF.cpp:426-569) on the open file `bytes`.
    ///
    /// C classifies the image from (photometric, planarConfig, samplesPerPixel):
    /// MINISBLACK/CONTIG/1 → Mono `[x, y]`, RGB/CONTIG/3 → RGB1 `[3, x, y]`, and
    /// RGB/SEPARATE/3 → RGB3 `[x, y, 3]` — a planar file always comes back as RGB3,
    /// even when written from an RGB2 array, because the strips are read in index
    /// order and that order is plane R, plane G, plane B. Anything else is an error.
    /// The image is allocated from `pool` and its strips are read into it in
    /// index order (:515-533); C dereferences a refused alloc, here the read
    /// fails. The image starts from `attributes`, the plugin's set C `readFile`
    /// gets ahead of ColorMode (NDFileTIFF.cpp:540-543).
    fn read_image(
        &self,
        bytes: &[u8],
        attributes: NDAttributeList,
        pool: &NDArrayPool,
    ) -> ADResult<NDArray> {
        let err = tiff_error;
        let Self {
            big_endian,
            width,
            height,
            samples_per_pixel,
            bits,
            compression,
            photometric,
            planar_config,
            sample_format,
            tiled,
            rows_per_strip,
            strips_per_plane,
            planes,
            scanline,
            ref offsets,
            ref counts,
            reverse_bits,
            ..
        } = *self;
        let data_type = match (bits, sample_format as u16) {
            (8, SAMPLEFORMAT_INT) => NDDataType::Int8,
            (8, SAMPLEFORMAT_UINT) => NDDataType::UInt8,
            (16, SAMPLEFORMAT_INT) => NDDataType::Int16,
            (16, SAMPLEFORMAT_UINT) => NDDataType::UInt16,
            (32, SAMPLEFORMAT_INT) => NDDataType::Int32,
            (32, SAMPLEFORMAT_UINT) => NDDataType::UInt32,
            (64, SAMPLEFORMAT_INT) => NDDataType::Int64,
            (64, SAMPLEFORMAT_UINT) => NDDataType::UInt64,
            (32, SAMPLEFORMAT_IEEEFP) => NDDataType::Float32,
            (64, SAMPLEFORMAT_IEEEFP) => NDDataType::Float64,
            _ => {
                return Err(err(&format!(
                    "unsupported bitsPerSample={bits} sampleFormat={sample_format}"
                )));
            }
        };

        let (dims, color_mode) = match (photometric as u16, planar_config as u16, samples_per_pixel)
        {
            (PHOTOMETRIC_MINISBLACK, PLANARCONFIG_CONTIG, 1) => (
                vec![NDDimension::new(width), NDDimension::new(height)],
                NDColorMode::Mono,
            ),
            (PHOTOMETRIC_RGB, PLANARCONFIG_CONTIG, 3) => (
                vec![
                    NDDimension::new(3),
                    NDDimension::new(width),
                    NDDimension::new(height),
                ],
                NDColorMode::RGB1,
            ),
            (PHOTOMETRIC_RGB, PLANARCONFIG_SEPARATE, 3) => (
                vec![
                    NDDimension::new(width),
                    NDDimension::new(height),
                    NDDimension::new(3),
                ],
                NDColorMode::RGB3,
            ),
            _ => {
                return Err(err(&format!(
                    "unsupported photoMetric={photometric}, planarConfig={planar_config}, \
                 samplesPerPixel={samples_per_pixel}"
                )));
            }
        };

        // C decodes through libtiff's codecs; with none here, a compressed strip
        // would come back as its raw bytes.
        if compression != u64::from(COMPRESSION_NONE) {
            return Err(err(&format!("unsupported Compression={compression}")));
        }
        // readFile's TIFFReadEncodedStrip fails on a tiled file.
        if tiled {
            return Err(err("a tiled TIFF is not read"));
        }
        // Checked first: no row or strip of the image is larger.
        let sizes = dims.iter().map(|d| d.size);
        let size = checked_product(sizes.chain([data_type.element_size()]))?;
        let num_strips = strips_per_plane * planes;
        let scanline = scanline as usize;
        let file_size = bytes.len() as u64;
        let estimate = (scanline * (height / strips_per_plane)) as u64;
        // TIFFReadEncodedStrip: the strip's rows from the geometry, capped at
        // what the image has `left`; the count only has to cover them.
        let strip_bytes = |strip: usize, left: usize| {
            let rows = (height - strip % strips_per_plane * rows_per_strip).min(rows_per_strip);
            let len = (rows * scanline).min(left);
            let offset = at(offsets, strip);
            let count = counts.as_deref().map_or(estimate, |c| at(c, strip));
            if count > file_size || offset > file_size - count {
                return Err(err(&format!("strip {strip} runs past the end of the file")));
            }
            if count < len as u64 {
                return Err(err(&format!(
                    "strip {strip} has {count} bytes, its rows {len}"
                )));
            }
            let start = offset as usize;
            Ok(&bytes[start..start + len])
        };
        // A header claims no memory its strips do not fill.
        (0..num_strips).try_fold(size, |left, strip| {
            strip_bytes(strip, left).map(|b| left - b.len())
        })?;
        let mut array = pool.alloc(dims, data_type)?;
        let image = array.data_mut().as_u8_slice_mut();
        let mut total = 0;
        for strip in 0..num_strips {
            let from = strip_bytes(strip, size - total)?;
            let to = &mut image[total..total + from.len()];
            to.copy_from_slice(from);
            if reverse_bits {
                to.iter_mut().for_each(|b| *b = b.reverse_bits());
            }
            total += from.len();
        }
        if big_endian != cfg!(target_endian = "big") {
            image
                .chunks_exact_mut(data_type.element_size())
                .for_each(<[u8]>::reverse);
        }
        array.attributes = attributes;
        TiffWriter::attach_color_mode(&mut array, color_mode);
        // NDFileTIFF.cpp:546-566.
        if let Some(time_stamp) = self.time_stamp {
            array.time_stamp = time_stamp;
        }
        if let Some(unique_id) = self.unique_id {
            array.unique_id = unique_id as i32;
        }
        if let Some(sec) = self.epics_sec {
            array.timestamp.sec = sec;
        }
        if let Some(nsec) = self.epics_nsec {
            array.timestamp.nsec = nsec;
        }
        for text in &self.attribute_tags {
            let (name, value) = text.split_once(':').unwrap_or((text, text));
            if name != "ColorMode" {
                add_value(
                    &mut array.attributes,
                    name,
                    name,
                    NDAttrValue::String(value.to_owned()),
                );
            }
        }
        Ok(array)
    }
}

/// TIFF file processor wrapping `FilePluginController<TiffWriter>`.
pub struct TiffFileProcessor {
    pub ctrl: Mutex<FilePluginController<TiffWriter>>,
    attributes: Option<PluginAttributes>,
}

impl TiffFileProcessor {
    pub fn new() -> Self {
        Self {
            ctrl: Mutex::new(FilePluginController::new(TiffWriter::new())),
            attributes: None,
        }
    }
}

impl Default for TiffFileProcessor {
    fn default() -> Self {
        Self::new()
    }
}

impl NDPluginProcess for TiffFileProcessor {
    const ASYN_FLAGS: asyn_rs::port::PortFlags = ad_core_rs::plugin::runtime::ASYN_CANBLOCK;
    // NDFileTIFF.cpp:614, the same mask for both.
    const INTERFACE_MASK: InterfaceMask = InterfaceMask::GENERIC_POINTER;
    const INTERRUPT_MASK: InterfaceMask = Self::INTERFACE_MASK;

    fn posts_before_write(&self, reason: usize, value: i32) -> bool {
        self.ctrl.lock().posts_before_write(reason, value)
    }

    fn processing_required(&self, array: &NDArray) -> bool {
        self.ctrl.lock().processing_required(array)
    }

    /// C NDPluginFile::writeInt32 (NDPluginFile.cpp:799-870).
    fn validate_int32(
        &self,
        reason: usize,
        _addr: i32,
        value: i32,
        verdict: ad_core_rs::plugin::runtime::WriteVerdict<i32>,
        params: &mut ad_core_rs::plugin::runtime::WritePort<'_>,
    ) -> ad_core_rs::plugin::runtime::WriteOutcome<i32> {
        let mut ctrl = self.ctrl.lock();
        ctrl.write_int32(reason, value, verdict, params)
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
        let mut ctrl = self.ctrl.lock();
        ctrl.process_array(array, &mut post)
    }

    fn file_end(&self) -> Option<&dyn FileEnd> {
        Some(&self.ctrl)
    }

    fn bind_attributes(&mut self, attributes: PluginAttributes) {
        self.attributes = Some(attributes);
    }

    fn bind_pool(&mut self, pool: PluginPool) {
        self.ctrl.get_mut().bind_pool(pool);
    }

    fn plugin_type(&self) -> &str {
        "NDFileTIFF"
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
        self.ctrl.lock().register_params(base)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// NDPluginDriver's FilePath refusal fails the write under this
    /// plugin's errorMessage.
    #[test]
    fn a_refused_file_path_write_fails() {
        let (message, function, value) =
            crate::test_util::refused_file_path_write("TIFF_PATH", TiffFileProcessor::new());
        assert_eq!(
            message,
            format!(
                "NDPluginDriver::writeOctet: status=3, function={function}, paramName=FILE_PATH, value={value}"
            )
        );
    }
    use ad_core_rs::ndarray::{NDDataBuffer, NDDataView, NDDataViewMut};
    use ad_core_rs::plugin::file_base::NDFileMode;
    // The tests verify the bytes this module writes with an INDEPENDENT TIFF
    // decoder (the `tiff` crate), not with our own reader.
    use ad_core_rs::params::ndarray_driver::NDArrayDriverParams;
    use ad_core_rs::plugin::runtime::WriteVerdict;
    use asyn_rs::port::InterfaceMask;
    use asyn_rs::port::{PortDriverBase, PortFlags};
    use std::sync::atomic::{AtomicU32, Ordering};
    use tiff::decoder::Decoder;

    /// C++'s `%f` spells a NaN `nan`, and `-nan` when its sign bit is set.
    #[test]
    fn a_float_attribute_tag_prints_a_nan_as_c_does() {
        let tag = |value| {
            attribute_tag_string(&NDAttribute::new_static(
                "A",
                "",
                NDAttrSource::Driver,
                value,
            ))
        };
        assert_eq!(tag(NDAttrValue::Float64(f64::NAN)).unwrap(), "A:nan");
        assert_eq!(tag(NDAttrValue::Float64(-f64::NAN)).unwrap(), "A:-nan");
        assert_eq!(tag(NDAttrValue::Float32(f32::NAN)).unwrap(), "A:nan");
        assert_eq!(tag(NDAttrValue::Float32(-f32::NAN)).unwrap(), "A:-nan");
    }

    /// The attribute after an undefined one takes the tag the undefined one
    /// would have, as C numbers only the tags it sets.
    #[test]
    fn an_undefined_attribute_takes_no_tag() {
        let mut arr = mono_array(2, 2);
        for (name, value) in [
            ("A", NDAttrValue::Int32(1)),
            ("B", NDAttrValue::Undefined),
            ("C", NDAttrValue::Int32(3)),
        ] {
            arr.attributes.add(NDAttribute::new_static(
                name,
                "",
                NDAttrSource::Driver,
                value,
            ));
        }
        let path = write_tiff("tiff_undef_attr", &arr);
        let mut decoder = Decoder::new(std::fs::File::open(&path).unwrap()).unwrap();
        let tags: Vec<Option<String>> = (65010..=65012)
            .map(|t| {
                decoder
                    .find_tag(Tag::Unknown(t))
                    .unwrap()
                    .map(|v| v.into_string().unwrap())
            })
            .collect();
        std::fs::remove_file(&path).ok();
        assert_eq!(tags, [Some("A:1".into()), Some("C:3".into()), None]);
    }
    use std::path::PathBuf;
    use tiff::tags::Tag;

    /// C's TIFFOpen for reading, then its readFile.
    fn decode(bytes: &[u8], attributes: NDAttributeList, pool: &NDArrayPool) -> ADResult<NDArray> {
        TiffDirectory::parse(bytes)?.read_image(bytes, attributes, pool)
    }

    static TEST_COUNTER: AtomicU32 = AtomicU32::new(0);

    fn temp_path(prefix: &str) -> PathBuf {
        let n = TEST_COUNTER.fetch_add(1, Ordering::Relaxed);
        std::env::temp_dir().join(format!(
            "adcore_test_{}_{}_{}.tif",
            std::process::id(),
            prefix,
            n
        ))
    }

    /// C `openFile` reads Model, Manufacturer and the 65010 tags from
    /// `pFileAttributes`: the plugin's own set with the frame's on top
    /// (NDFileTIFF.cpp:240-242).
    /// A frame for another plugin returns before beginProcessCallbacks
    /// (NDPluginFile.cpp:724-725), so none of its fields is set.
    #[test]
    fn a_frame_for_another_plugin_sets_no_begin_field() {
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        let (handle, _rx, _jh) = crate::test_util::running("TIFF_DEST", TiffFileProcessor::new());
        let port = handle.port_runtime().port_handle();
        let p = &handle.ndarray_params;
        let before = [p.unique_id, p.n_dimensions, p.array_counter]
            .map(|r| port.read_int32_blocking(r, 0).ok());
        let mut array = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
        array.unique_id = 7;
        array.attributes.add(NDAttribute::new_static(
            "FilePluginDestination",
            "",
            NDAttrSource::Driver,
            NDAttrValue::String("OTHER".into()),
        ));
        crate::test_util::publish(&handle, &array);
        assert!(handle.wait_params_applied(std::time::Duration::from_secs(10)));
        let after = [p.unique_id, p.n_dimensions, p.array_counter]
            .map(|r| port.read_int32_blocking(r, 0).ok());
        assert_eq!(after, before);
    }

    /// A frame addressed to this plugin's own port name is processed
    /// (NDPluginFile.cpp:646), whatever the case.
    #[test]
    fn a_frame_for_this_port_is_processed() {
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        let (handle, _rx, _jh) = crate::test_util::running("TIFF_MINE", TiffFileProcessor::new());
        let mut array = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
        array.unique_id = 7;
        array.attributes.add(NDAttribute::new_static(
            "FilePluginDestination",
            "",
            NDAttrSource::Driver,
            NDAttrValue::String("tiff_mine".into()),
        ));
        crate::test_util::publish(&handle, &array);
        assert!(handle.wait_params_applied(std::time::Duration::from_secs(10)));
        let port = handle.port_runtime().port_handle();
        assert_eq!(
            port.read_int32_blocking(handle.ndarray_params.unique_id, 0)
                .ok(),
            Some(7)
        );
    }

    #[test]
    fn the_file_carries_the_plugin_attributes_under_the_frame() {
        use crate::test_util::{auto_save_to, publish, wait_saved, with_attributes_file};
        let xml = r#"<Attributes>
            <Attribute name="Model" type="CONST" source="PluginModel"/>
            <Attribute name="Manufacturer" type="CONST" source="PluginMake"/>
            <Attribute name="ColorMode" type="CONST" source="5" datatype="INT"/>
        </Attributes>"#;
        let (handle, mut rx, _jh) =
            with_attributes_file("TIFF_ATTRS", TiffFileProcessor::new(), xml);
        let path = temp_path("plugin_attrs");
        auto_save_to(&handle, &path);
        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        arr.attributes.add(NDAttribute::new_static(
            "Manufacturer",
            "",
            NDAttrSource::Driver,
            NDAttrValue::String("FrameMake".into()),
        ));
        publish(&handle, &arr);
        wait_saved(&handle, 1);
        let mut decoder = Decoder::new(std::fs::File::open(&path).unwrap()).unwrap();
        let tag = |d: &mut Decoder<std::fs::File>, t| d.get_tag(t).unwrap().into_string().unwrap();
        assert_eq!(tag(&mut decoder, Tag::Model), "PluginModel");
        assert_eq!(tag(&mut decoder, Tag::Make), "FrameMake");

        // C `readFile` gets the set onto the image, then adds ColorMode
        // (NDFileTIFF.cpp:540-543); `readFileBase`'s `endProcessCallbacks`
        // gets the set again, over it (NDPluginFile.cpp:193).
        let port = handle.port_runtime().port_handle();
        port.write_int32_blocking(handle.ndarray_params.array_callbacks, 0, 1)
            .unwrap();
        let reason = port
            .drv_user_create_blocking(&asyn_rs::port::DrvUserRequest::new("READ_FILE", 0))
            .unwrap()
            .reason;
        port.write_int32_blocking(reason, 0, 1).unwrap();
        let image = rx.blocking_recv().unwrap();
        let value = |name: &str| image.attributes.get(name).map(|a| a.value.clone());
        assert_eq!(
            value("Model"),
            Some(NDAttrValue::String("PluginModel".into()))
        );
        assert_eq!(value("ColorMode"), Some(NDAttrValue::String("5".into())));
        std::fs::remove_file(&path).ok();
    }

    /// C hands a saved frame on and counts it (NDPluginFile.cpp:252, :749);
    /// WriteFile hands the same frame on again without counting it, since
    /// writeFileBase runs no beginProcessCallbacks (:801-820).
    #[test]
    fn a_written_frame_goes_downstream() {
        use crate::test_util::{auto_save_to, publish, running, wait_saved};
        let (handle, mut rx, _jh) = running("TIFF_ON", TiffFileProcessor::new());
        let port = handle.port_runtime().port_handle();
        let p = &handle.ndarray_params;
        port.write_int32_blocking(p.array_callbacks, 0, 1).unwrap();
        let path = temp_path("handed_on");
        auto_save_to(&handle, &path);
        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        arr.unique_id = 3;
        publish(&handle, &arr);
        wait_saved(&handle, 1);
        assert_eq!(rx.blocking_recv().unwrap().unique_id, 3);
        port.write_int32_blocking(p.write_file, 0, 1).unwrap();
        assert_eq!(rx.blocking_recv().unwrap().unique_id, 3);
        assert!(handle.wait_params_applied(std::time::Duration::from_secs(10)));
        assert_eq!(port.read_int32_blocking(p.array_counter, 0).unwrap(), 1);
        std::fs::remove_file(&path).ok();
    }

    /// C's openFile refuses a frame it has no layout for, and NDPluginFile
    /// hands nothing on after a failed open (NDPluginFile.cpp:244-247).
    #[test]
    fn a_frame_refused_at_the_open_is_not_handed_on() {
        use crate::test_util::{auto_save_to, publish, running, wait_saved};
        let (handle, mut rx, _jh) = running("TIFF_OPEN_REFUSED", TiffFileProcessor::new());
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

    /// TIFFOpen reads the header and first directory, so a missing file or
    /// one that is not a TIFF fails C's openFile, not its readFile.
    #[test]
    fn a_file_that_is_not_a_tiff_fails_the_read_open() {
        let foreign = temp_path("tiff_foreign");
        std::fs::write(&foreign, b"not a TIFF file").unwrap();
        let missing = temp_path("tiff_missing");
        for path in [&foreign, &missing] {
            let mut proc = TiffFileProcessor::new();
            let (out, base) = crate::test_util::read_file(&mut proc, path);
            let mut lines = vec![(
                asyn_rs::trace::TraceMask::ERROR,
                format!(
                    "NDFileTIFF:openFile error opening file {}\n",
                    path.display()
                ),
            )];
            lines.extend(crate::test_util::read_refused_lines(path, &base));
            assert_eq!(out.trace, lines);
        }
        std::fs::remove_file(&foreign).ok();
    }

    #[cfg(unix)]
    fn read_open_error(path: &Path) -> String {
        let array = NDArray::new(vec![NDDimension::new(1)], NDDataType::UInt8);
        let error = TiffWriter::new()
            .open_file(path, NDFileOpenMode::READ, &array)
            .unwrap_err();
        error.to_string()
    }

    /// 4 TiB of a file with another header are not read.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_read_open_reads_a_tiff_header_first() {
        let mut other = tempfile::NamedTempFile::new().unwrap();
        for header in [&b"\x89HDF\r\n\x1a\n"[..], b"II+\0\x04\0\0\0", b""] {
            other.as_file().set_len(0).unwrap();
            std::io::Seek::rewind(&mut other).unwrap();
            other.write_all(header).unwrap();
            other.as_file().set_len(4 << 40).unwrap();
            let error = read_open_error(other.path());
            assert!(error.contains("not a TIFF"), "{header:?}: {error}");
        }
    }

    #[cfg(unix)]
    #[test]
    fn a_read_opens_regular_files_alone() {
        crate::test_util::with_irregular_files(b"II", |path| {
            let error = read_open_error(path);
            assert!(error.contains("not a regular file"), "{path:?}: {error}");
        });
    }

    /// C's FilePath and FileName are byte strings from the octet write to
    /// the open (asynNDArrayDriver.cpp:524-538, NDPluginFile.cpp:43-65), so a
    /// directory and file whose names are not UTF-8 are written as named.
    #[cfg(unix)]
    #[test]
    fn a_frame_is_saved_under_a_non_utf8_path() {
        use crate::test_util::{auto_save_to, holds_non_utf8_names, publish, running, wait_saved};
        use std::os::unix::ffi::OsStrExt;
        let root = tempfile::tempdir().unwrap();
        if !holds_non_utf8_names(root.path()) {
            return;
        }
        let dir = root.path().join(std::ffi::OsStr::from_bytes(b"d\xff"));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join(std::ffi::OsStr::from_bytes(b"f\xfe.tif"));
        let (handle, _rx, _jh) = running("TIFF_RAW", TiffFileProcessor::new());
        auto_save_to(&handle, &path);
        let port = handle.port_runtime().port_handle();
        let p = &handle.ndarray_params;
        assert_eq!(port.read_int32_blocking(p.file_path_exists, 0).unwrap(), 1);
        publish(
            &handle,
            &NDArray::new(
                vec![NDDimension::new(4), NDDimension::new(4)],
                NDDataType::UInt8,
            ),
        );
        wait_saved(&handle, 1);
        assert!(path.is_file());
    }

    /// What a monitor on NumCaptured and a blocking downstream plugin see,
    /// in the one order they see it.
    #[derive(Debug, PartialEq)]
    enum Seen {
        NumCaptured(i32),
        Frame(i32),
    }

    /// Logs each frame it is handed, standing in for a downstream plugin.
    struct Downstream(Arc<parking_lot::Mutex<Vec<Seen>>>);

    impl NDPluginProcess for Downstream {
        const ASYN_FLAGS: PortFlags = ad_core_rs::plugin::runtime::ASYN_CANBLOCK;
        const INTERFACE_MASK: InterfaceMask = InterfaceMask::NONE;
        const INTERRUPT_MASK: InterfaceMask = InterfaceMask::NONE;
        fn process_array(&self, array: &Arc<NDArray>, _pool: &NDArrayPool) -> ProcessResult {
            self.0.lock().push(Seen::Frame(array.unique_id));
            ProcessResult::sink(vec![])
        }
        fn plugin_type(&self) -> &str {
            "Downstream"
        }
    }

    /// The frames of a [`capture_flush_log`].
    const CAPTURED: i32 = 4;

    /// A capture into a TIFF plugin whose output feeds a BlockingCallbacks
    /// downstream, flushed by AutoSave or by WriteFile: what a NumCaptured
    /// monitor and the downstream saw, in one sequence. `hold`, a count and a
    /// frame, keeps the port's actor in the callback for the one, once the
    /// buffer is full, until the downstream has the other, as a loaded box can.
    fn capture_flush_log(port: &str, write_file: bool, hold: Option<(i32, i32)>) -> Vec<Seen> {
        use crate::test_util::{auto_save_to, publish, registered, running, wait_saved};
        use std::time::Duration;
        let log = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let down_name = format!("{port}_DS");
        let (down, _down_rx, _down_jh) = running(&down_name, Downstream(log.clone()));
        let down_port = down.port_runtime().port_handle();
        down_port
            .write_int32_blocking(down.plugin_params.blocking_callbacks, 0, 1)
            .unwrap();
        assert!(down.wait_params_applied(Duration::from_secs(10)));

        let (handle, _rx, _jh) = registered(port, TiffFileProcessor::new());
        ad_core_rs::plugin::runtime::wire_downstream(&handle, down.array_sender().clone());
        let up = handle.port_runtime().port_handle();
        let p = &handle.ndarray_params;
        up.write_int32_blocking(p.array_callbacks, 0, 1).unwrap();
        let path = temp_path(port);
        auto_save_to(&handle, &path);
        // doCapture needs an array's dimensions first (NDPluginFile.cpp:464).
        publish(
            &handle,
            &NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8),
        );
        wait_saved(&handle, 1);
        up.write_int32_blocking(p.auto_save, 0, i32::from(!write_file))
            .unwrap();
        up.write_int32_blocking(p.file_write_mode, 0, NDFileMode::Capture as i32)
            .unwrap();
        up.write_int32_blocking(p.num_capture, 0, CAPTURED).unwrap();
        up.write_int32_blocking(p.capture, 0, 1).unwrap();
        assert!(handle.wait_params_applied(Duration::from_secs(10)));

        let posts = log.clone();
        let _monitor = up
            .interrupts()
            .register_sync_callback(
                asyn_rs::interrupt::InterruptFilter {
                    reason: Some(p.num_captured),
                    ..Default::default()
                },
                move |iv| {
                    if let asyn_rs::param::ParamValue::Int32(v) = iv.value {
                        let full =
                            v == CAPTURED || posts.lock().contains(&Seen::NumCaptured(CAPTURED));
                        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(
                            Duration::from_secs(10),
                        );
                        while hold.is_some_and(|(count, frame)| {
                            full && v == count && !posts.lock().contains(&Seen::Frame(frame))
                        }) && std::time::Instant::now() < deadline
                        {
                            std::thread::yield_now();
                        }
                        posts.lock().push(Seen::NumCaptured(v));
                    }
                },
            )
            .unwrap();
        for id in 1..=CAPTURED {
            let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
            arr.unique_id = id;
            publish(&handle, &arr);
            wait_saved(&handle, id + 1);
        }
        if write_file {
            up.write_int32_blocking(p.write_file, 0, 1).unwrap();
        }
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(10));
        while !log.lock().ends_with(&[Seen::NumCaptured(0)]) {
            assert!(std::time::Instant::now() < deadline, "{:?}", log.lock());
            std::thread::yield_now();
        }
        std::fs::remove_file(&path).ok();
        std::mem::take(&mut *log.lock())
    }

    /// Whether the flush after the last buffered frame handed every frame on
    /// in order, each before the NumCaptured posted for it. The count's order
    /// against the next frame is not asserted: in C a record only gets a
    /// scanIoRequest from the callback (devAsynInt32.c:575), so a PV has none.
    /// That includes the full count the last buffered frame posts, so it only
    /// marks where the flush's counts start, not where its frames do.
    fn hands_on_before_each_post(log: &[Seen]) -> bool {
        let Some(start) = log.iter().position(|s| *s == Seen::NumCaptured(CAPTURED)) else {
            return false;
        };
        let counts = || {
            let flush = log.iter().enumerate().skip(start + 1);
            flush.filter_map(|(at, s)| match s {
                Seen::NumCaptured(n) => Some((at, *n)),
                Seen::Frame(_) => None,
            })
        };
        let frames = || {
            log.iter().enumerate().filter_map(|(at, s)| match s {
                Seen::Frame(id) if *id > 0 => Some((at, *id)),
                _ => None,
            })
        };
        frames().map(|(_, id)| id).eq(1..=CAPTURED)
            && counts().map(|(_, n)| n).eq((0..CAPTURED).rev())
            && std::iter::zip(frames(), counts()).all(|((frame, _), (count, _))| frame < count)
    }

    /// C's capture loop writes frame N, hands it to endProcessCallbacks,
    /// then posts NumCaptured for it (NDPluginFile.cpp:296-321): a blocking
    /// downstream has frame N before a monitor sees N's count.
    #[test]
    fn an_autosave_flush_hands_each_frame_on_before_its_post() {
        let log = capture_flush_log("TIFF_FLUSH_ORDER", false, None);
        assert!(hands_on_before_each_post(&log), "{log:?}");
    }

    /// The flush's frame 1 can reach the downstream before the monitor sees
    /// the count posted ahead of it: the frame callback's posts queue on the
    /// port's actor while the frames are handed on from the callback's thread.
    #[test]
    fn a_late_count_before_the_flush_keeps_the_order() {
        let log = capture_flush_log("TIFF_FLUSH_LATE", false, Some((CAPTURED, 1)));
        let full = log.iter().position(|s| *s == Seen::NumCaptured(CAPTURED));
        let one = log.iter().position(|s| *s == Seen::Frame(1));
        assert!(one < full, "not held: {log:?}");
        assert!(hands_on_before_each_post(&log), "{log:?}");
    }

    /// WriteFile runs the same loop, so a blocking downstream makes the write
    /// wait for it as C's port thread does, and the write still returns
    /// (NDPluginFile.cpp:296-321, :801-820).
    #[test]
    fn a_write_file_flush_waits_on_a_blocking_downstream_in_order() {
        let log = capture_flush_log("TIFF_WRITE_ORDER", true, None);
        assert!(hands_on_before_each_post(&log), "{log:?}");
    }

    /// The write goes on beside a port that is behind with its posts; every
    /// count reaches the monitor all the same, as C's callParamCallbacks per
    /// frame gives it (NDPluginFile.cpp:315-321).
    #[test]
    fn a_write_file_flush_posts_each_count_to_a_port_behind_it() {
        let hold = (CAPTURED - 1, CAPTURED);
        let log = capture_flush_log("TIFF_WRITE_LATE", true, Some(hold));
        let count = log.iter().rposition(|s| *s == Seen::NumCaptured(hold.0));
        let frame = log.iter().position(|s| *s == Seen::Frame(hold.1));
        assert!(frame < count, "not held: {log:?}");
        assert!(hands_on_before_each_post(&log), "{log:?}");
    }

    /// C evaluates an AutoSave frame's attributes on the frame's thread
    /// (NDPluginFile.cpp:252), so a WriteFile arriving while the frame is
    /// written waits for it and returns. `path` is a FIFO, which holds each
    /// write until it is read.
    // The hold is a POSIX FIFO; Windows has no blocking open to stand in for
    // it, and the locking under test does not depend on the OS.
    #[cfg(unix)]
    #[test]
    fn a_write_file_during_a_single_mode_write_returns() {
        use crate::test_util::{frame, gated, publish, wait_saved, wait_taken, write_file_returns};
        use std::os::unix::fs::OpenOptionsExt;
        use std::time::Duration;
        let path = temp_path("single_write_file");
        let made = std::process::Command::new("mkfifo")
            .arg(&path)
            .status()
            .unwrap();
        assert!(made.success());
        let (keep, handle, _gate, entered) =
            gated("TIFF_SINGLE_WF", TiffFileProcessor::new(), &path);
        let reader = || {
            let mut open = std::fs::OpenOptions::new();
            open.read(true).custom_flags(libc::O_NONBLOCK);
            open.open(&path).unwrap()
        };
        let first = reader();
        publish(&handle, &frame(1));
        wait_saved(&handle, 1);
        assert_eq!(entered.recv_timeout(Duration::from_secs(10)), Ok(1));
        drop(first);

        // Frame 2's write waits for a reader with the writer held.
        publish(&handle, &frame(2));
        wait_taken(&handle, 2);
        let mut both = None;
        let returned = write_file_returns(&handle, || {
            std::thread::sleep(Duration::from_millis(300));
            both = Some(reader());
        });
        if !returned {
            // The port is deadlocked; its threads cannot be joined.
            std::mem::forget((keep, handle));
            std::fs::remove_file(&path).ok();
            panic!("WriteFile during a Single-mode write never returned");
        }
        wait_saved(&handle, 2);
        assert_eq!(entered.recv_timeout(Duration::from_secs(10)), Ok(2));
        assert_eq!(entered.recv_timeout(Duration::from_secs(10)), Ok(2));
        drop(both);
        std::fs::remove_file(&path).ok();
    }

    /// C's flush counts ArrayCounter up after each frame it hands on
    /// (NDPluginFile.cpp:301-319), and the next frame's `getAttributes`
    /// reads the count posted before it.
    #[test]
    fn a_flushed_frame_reads_the_counter_posted_before_it() {
        use crate::test_util::{auto_save_to, frame, publish, wait_saved, with_attributes_file};
        use ad_core_rs::attributes::NDAttrValue;
        let xml = r#"<Attributes>
            <Attribute name="Counter" type="PARAM" source="ARRAY_COUNTER" datatype="INT"/>
        </Attributes>"#;
        let (handle, mut rx, _jh) =
            with_attributes_file("TIFF_FLUSH_COUNTER", TiffFileProcessor::new(), xml);
        let path = temp_path("flush_counter");
        auto_save_to(&handle, &path);
        let port = handle.port_runtime().port_handle();
        let p = &handle.ndarray_params;
        port.write_int32_blocking(p.array_callbacks, 0, 1).unwrap();
        publish(&handle, &frame(0));
        wait_saved(&handle, 1);
        port.write_int32_blocking(p.file_write_mode, 0, NDFileMode::Capture as i32)
            .unwrap();
        port.write_int32_blocking(p.num_capture, 0, 2).unwrap();
        port.write_int32_blocking(p.capture, 0, 1).unwrap();
        assert!(handle.wait_params_applied(std::time::Duration::from_secs(10)));
        publish(&handle, &frame(1));
        publish(&handle, &frame(2));
        let counters: Vec<_> = (0..3)
            .map(|_| {
                let a = rx.blocking_recv().unwrap();
                let counter = a.attributes.get("Counter").map(|c| c.value.clone());
                (a.unique_id, counter)
            })
            .collect();
        std::fs::remove_file(&path).ok();
        assert_eq!(
            counters,
            vec![
                (0, Some(NDAttrValue::Int32(1))),
                (1, Some(NDAttrValue::Int32(3))),
                (2, Some(NDAttrValue::Int32(4))),
            ]
        );
    }

    /// C `openFile`'s `getAttributes` runs after `createFileName` set
    /// FullFileName and moved FileNumber past it (NDPluginFile.cpp:43-52).
    #[test]
    fn the_file_attributes_read_the_name_being_written() {
        use crate::test_util::{auto_save_to, publish, wait_saved, with_attributes_file};
        let xml = r#"<Attributes>
            <Attribute name="Model" type="PARAM" source="FULL_FILE_NAME" datatype="STRING"/>
            <Attribute name="Number" type="PARAM" source="FILE_NUMBER" datatype="INT"/>
        </Attributes>"#;
        let (handle, _rx, _jh) = with_attributes_file("TIFF_NAME", TiffFileProcessor::new(), xml);
        let path = temp_path("name_being_written");
        auto_save_to(&handle, &path);
        let port = handle.port_runtime().port_handle();
        let p = &handle.ndarray_params;
        port.submit_blocking(
            asyn_rs::request::RequestOp::OctetWrite {
                data: b"%s%s_%d".to_vec(),
            },
            asyn_rs::user::AsynUser::new(p.file_template),
        )
        .unwrap();
        port.write_int32_blocking(p.file_number, 0, 3).unwrap();
        port.write_int32_blocking(p.auto_increment, 0, 1).unwrap();
        assert!(handle.wait_params_applied(std::time::Duration::from_secs(10)));
        publish(
            &handle,
            &NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8),
        );
        wait_saved(&handle, 1);
        let written = format!("{}_3", path.display());
        let mut decoder = Decoder::new(std::fs::File::open(&written).unwrap()).unwrap();
        let model = decoder.get_tag(Tag::Model).unwrap().into_string().unwrap();
        let number = (65010..65020)
            .filter_map(|t| decoder.get_tag(Tag::Unknown(t)).ok())
            .filter_map(|v| v.into_string().ok())
            .find(|v| v.starts_with("Number:"));
        std::fs::remove_file(&written).ok();
        assert_eq!(model, written);
        assert_eq!(number.as_deref(), Some("Number:4"));
    }

    /// C hands the written frame on at NDPluginFile.cpp:252, after
    /// openFileBase set FullFileName (:52) and createFileName moved
    /// FileNumber, so its getAttributes (NDPluginDriver.cpp:290) reads them.
    #[test]
    fn a_handed_on_frame_reads_the_name_just_written() {
        use crate::test_util::{auto_save_to, publish, wait_saved, with_attributes_file};
        use ad_core_rs::attributes::NDAttrValue;
        let xml = r#"<Attributes>
            <Attribute name="Name" type="PARAM" source="FULL_FILE_NAME" datatype="STRING"/>
            <Attribute name="Number" type="PARAM" source="FILE_NUMBER" datatype="INT"/>
        </Attributes>"#;
        let (handle, mut rx, _jh) =
            with_attributes_file("TIFF_HANDED_NAME", TiffFileProcessor::new(), xml);
        let path = temp_path("handed_name");
        auto_save_to(&handle, &path);
        let port = handle.port_runtime().port_handle();
        let p = &handle.ndarray_params;
        port.submit_blocking(
            asyn_rs::request::RequestOp::OctetWrite {
                data: b"%s%s_%d".to_vec(),
            },
            asyn_rs::user::AsynUser::new(p.file_template),
        )
        .unwrap();
        port.write_int32_blocking(p.file_number, 0, 3).unwrap();
        port.write_int32_blocking(p.auto_increment, 0, 1).unwrap();
        port.write_int32_blocking(p.array_callbacks, 0, 1).unwrap();
        assert!(handle.wait_params_applied(std::time::Duration::from_secs(10)));
        publish(
            &handle,
            &NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8),
        );
        wait_saved(&handle, 1);
        let a = rx.blocking_recv().unwrap();
        let written = format!("{}_3", path.display());
        std::fs::remove_file(&written).ok();
        let name = a.attributes.get("Name").map(|c| c.value.clone());
        let number = a.attributes.get("Number").map(|c| c.value.clone());
        assert_eq!(
            (name, number),
            (
                Some(NDAttrValue::String(written)),
                Some(NDAttrValue::Int32(4))
            )
        );
    }

    /// The capture flush opens each TIFF (NDPluginFile.cpp:292),
    /// setting FullFileName, before handing it on (:301).
    #[test]
    fn a_flushed_frame_reads_its_own_file_name() {
        use crate::test_util::{auto_save_to, frame, publish, with_attributes_file};
        use ad_core_rs::attributes::NDAttrValue;
        let xml = r#"<Attributes>
            <Attribute name="Name" type="PARAM" source="FULL_FILE_NAME" datatype="STRING"/>
            <Attribute name="Number" type="PARAM" source="FILE_NUMBER" datatype="INT"/>
        </Attributes>"#;
        let (handle, mut rx, _jh) =
            with_attributes_file("TIFF_FLUSHED_NAME", TiffFileProcessor::new(), xml);
        let path = temp_path("flushed_name");
        auto_save_to(&handle, &path);
        let port = handle.port_runtime().port_handle();
        let p = &handle.ndarray_params;
        port.submit_blocking(
            asyn_rs::request::RequestOp::OctetWrite {
                data: b"%s%s_%d".to_vec(),
            },
            asyn_rs::user::AsynUser::new(p.file_template),
        )
        .unwrap();
        port.write_int32_blocking(p.file_number, 0, 3).unwrap();
        port.write_int32_blocking(p.auto_increment, 0, 1).unwrap();
        port.write_int32_blocking(p.array_callbacks, 0, 1).unwrap();
        port.write_int32_blocking(p.auto_save, 0, 0).unwrap();
        assert!(handle.wait_params_applied(std::time::Duration::from_secs(10)));
        // The frame capture registers; it must be done before Capture is set.
        publish(&handle, &frame(7));
        let deadline =
            epics_libcom_rs::runtime::time::deadline_from_now(std::time::Duration::from_secs(10));
        while port.read_int32_blocking(p.unique_id, 0).ok() != Some(7) {
            assert!(
                std::time::Instant::now() < deadline,
                "frame 7 not processed"
            );
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        port.write_int32_blocking(p.auto_save, 0, 1).unwrap();
        port.write_int32_blocking(p.file_write_mode, 0, NDFileMode::Capture as i32)
            .unwrap();
        port.write_int32_blocking(p.num_capture, 0, 2).unwrap();
        port.write_int32_blocking(p.capture, 0, 1).unwrap();
        assert!(handle.wait_params_applied(std::time::Duration::from_secs(10)));
        publish(&handle, &frame(1));
        publish(&handle, &frame(2));
        let got: Vec<_> = (0..2)
            .map(|_| {
                let a = rx.blocking_recv().unwrap();
                (
                    a.unique_id,
                    a.attributes.get("Name").map(|c| c.value.clone()),
                    a.attributes.get("Number").map(|c| c.value.clone()),
                )
            })
            .collect();
        for n in 3..5 {
            std::fs::remove_file(format!("{}_{n}", path.display())).ok();
        }
        let name = |n| Some(NDAttrValue::String(format!("{}_{n}", path.display())));
        assert_eq!(
            got,
            vec![
                (1, name(3), Some(NDAttrValue::Int32(4))),
                (2, name(4), Some(NDAttrValue::Int32(5))),
            ]
        );
    }

    /// C sets NumCaptured to 1 before a Single open (NDPluginFile.cpp:244),
    /// so the file's and the handed-on frame's attributes read it, and the
    /// write posts it (:265).
    #[test]
    fn a_single_write_reads_and_posts_one_captured() {
        use crate::test_util::{auto_save_to, publish, wait_saved, with_attributes_file};
        use ad_core_rs::attributes::NDAttrValue;
        let xml = r#"<Attributes>
            <Attribute name="Captured" type="PARAM" source="NUM_CAPTURED" datatype="INT"/>
        </Attributes>"#;
        let (handle, mut rx, _jh) =
            with_attributes_file("TIFF_SINGLE_CAPTURED", TiffFileProcessor::new(), xml);
        let path = temp_path("single_captured");
        auto_save_to(&handle, &path);
        let port = handle.port_runtime().port_handle();
        let p = &handle.ndarray_params;
        port.submit_blocking(
            asyn_rs::request::RequestOp::OctetWrite {
                data: b"%s%s_%d".to_vec(),
            },
            asyn_rs::user::AsynUser::new(p.file_template),
        )
        .unwrap();
        port.write_int32_blocking(p.file_number, 0, 3).unwrap();
        port.write_int32_blocking(p.array_callbacks, 0, 1).unwrap();
        assert!(handle.wait_params_applied(std::time::Duration::from_secs(10)));
        publish(
            &handle,
            &NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8),
        );
        wait_saved(&handle, 1);
        let handed_on = rx.blocking_recv().unwrap();
        let written = format!("{}_3", path.display());
        let mut decoder = Decoder::new(std::fs::File::open(&written).unwrap()).unwrap();
        let tag = (65010..65020)
            .filter_map(|t| decoder.get_tag(Tag::Unknown(t)).ok())
            .filter_map(|v| v.into_string().ok())
            .find(|v| v.starts_with("Captured:"));
        std::fs::remove_file(&written).ok();
        assert_eq!(
            (
                tag.as_deref(),
                handed_on
                    .attributes
                    .get("Captured")
                    .map(|c| c.value.clone()),
                port.read_int32_blocking(p.num_captured, 0).ok(),
            ),
            (Some("Captured:1"), Some(NDAttrValue::Int32(1)), Some(1))
        );
    }

    /// C `readFileBase` counts the image it read and gets the set onto it
    /// after that (NDPluginFile.cpp:187-193).
    #[test]
    fn a_read_image_gets_the_set_after_it_is_counted() {
        use crate::test_util::{auto_save_to, publish, wait_saved, with_attributes_file};
        let xml = r#"<Attributes>
            <Attribute name="Counter" type="PARAM" source="ARRAY_COUNTER" datatype="INT"/>
        </Attributes>"#;
        let (handle, mut rx, _jh) =
            with_attributes_file("TIFF_READ_COUNT", TiffFileProcessor::new(), xml);
        let path = temp_path("read_count");
        auto_save_to(&handle, &path);
        publish(
            &handle,
            &NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8),
        );
        wait_saved(&handle, 1);
        let port = handle.port_runtime().port_handle();
        port.write_int32_blocking(handle.ndarray_params.array_callbacks, 0, 1)
            .unwrap();
        let reason = port
            .drv_user_create_blocking(&asyn_rs::port::DrvUserRequest::new("READ_FILE", 0))
            .unwrap()
            .reason;
        port.write_int32_blocking(reason, 0, 1).unwrap();
        let image = rx.blocking_recv().unwrap();
        std::fs::remove_file(&path).ok();
        assert_eq!(
            image.attributes.get("Counter").map(|a| a.value.clone()),
            Some(NDAttrValue::Int32(2))
        );
    }

    /// A setting write while a file write holds the writer returns at once:
    /// staging the plugin's attribute set must not take the writer lock.
    #[test]
    fn a_setting_write_during_a_busy_write_returns_at_once() {
        let mut base = PortDriverBase::new(
            "TIFFBUSY",
            1,
            PortFlags::default(),
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        );
        let _nd_params = NDArrayDriverParams::create(&mut base).unwrap();
        let mut proc = TiffFileProcessor::new();
        proc.register_params(&mut base).unwrap();
        let auto_increment = base.find_param("AUTO_INCREMENT").unwrap();
        let writer = Arc::clone(&proc.ctrl.lock().writer);
        assert!(
            crate::test_util::returns_while_busy(&writer, || {
                proc.validate_int32(
                    auto_increment,
                    0,
                    1,
                    WriteVerdict::Accept(1),
                    &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
                );
            }),
            "the setting write waited for the file write"
        );
    }

    /// R8-75: a 3-D array whose ColorMode attribute is absent is an error in C.
    ///
    /// C defaults `colorMode` to Mono (NDFileTIFF.cpp:81) and overwrites it only
    /// from the attribute (:135-136). Each of the three 3-D branches requires the
    /// attribute to name the layout (:196, :204, :212), so a 3-D array without it
    /// matches none of them, falls to the else, and returns asynError (:220-224).
    /// The port inferred RGB1 from `dims[0] == 3` and wrote a file.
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

        // No ColorMode attribute → C's colorMode stays Mono → asynError,
        // from `openFile` (NDFileTIFF.cpp:220-224).
        let arr = NDArray::new(rgb1_dims(), NDDataType::UInt8);
        let path = temp_path("tiff_3d_no_colormode");
        let mut writer = TiffWriter::new();
        let err = writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap_err();
        assert!(
            matches!(err, ADError::InvalidDimensions(_)),
            "3-D without ColorMode must be rejected, got {err:?}"
        );
        assert!(
            !path.exists(),
            "a rejected array must leave no file: {}",
            path.display()
        );
        std::fs::remove_file(&path).ok();

        // Positive control: the same dims WITH ColorMode=RGB1 write normally, so
        // the rejection is keyed on the attribute, not on the shape.
        let mut arr = NDArray::new(rgb1_dims(), NDDataType::UInt8);
        arr.attributes.add(NDAttribute::new_static(
            "ColorMode",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(NDColorMode::RGB1 as i32),
        ));
        let path = temp_path("tiff_3d_rgb1");
        let mut writer = TiffWriter::new();
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .expect("open");
        writer
            .write_file(&Arc::new(arr))
            .expect("3-D WITH ColorMode=RGB1 must still write");
        writer.close_file().ok();
        assert!(path.exists());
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
            let path = temp_path("tiff_compressed");
            let mut writer = TiffWriter::new();
            assert!(
                writer
                    .open_file(&path, NDFileOpenMode::WRITE, &arr)
                    .is_err(),
                "{original_data_type:?}"
            );
            assert!(!path.exists());
        }
    }

    /// A classic TIFF's offsets are 32 bits, so the file, header to the
    /// directory's end, ends by 2^32 (tif_write.c:734, tif_dirwrite.c:793).
    #[test]
    fn a_tiff_past_4_gib_fails_the_open() {
        let file = |strip_bytes: usize| {
            let layout = TiffLayout {
                width: 1,
                height: strip_bytes,
                samples_per_pixel: 1,
                photometric: PHOTOMETRIC_MINISBLACK,
                planar_config: PLANARCONFIG_CONTIG,
                rows_per_strip: strip_bytes,
                color_mode: NDColorMode::Mono,
            };
            TiffFile::new(&layout, 1, &[])
        };
        // The 8-byte header, the strip, a pad to an even offset, and a
        // directory of two entries, 30 bytes.
        let last = u32::MAX as usize - 8 - 30;
        assert!(file(last - 1).is_ok());
        assert!(matches!(
            file(last),
            Err(ADError::InvalidDimensions(m)) if m.contains("4 GiB")
        ));

        let dims = vec![NDDimension::new(65536), NDDimension::new(65536)];
        let arr = NDArray::with_data(dims, NDDataBuffer::from_vec(Vec::<u8>::new()));
        let path = temp_path("tiff_4gib");
        let opened = TiffWriter::new().open_file(&path, NDFileOpenMode::WRITE, &arr);
        assert!(matches!(opened, Err(ADError::InvalidDimensions(m)) if m.contains("4 GiB")));
        assert!(!path.exists());
    }

    #[test]
    fn an_empty_image_fails_the_open() {
        for sizes in [&[0, 4][..], &[4, 0], &[0]] {
            let dims = sizes.iter().map(|&n| NDDimension::new(n)).collect();
            let arr = NDArray::with_data(dims, NDDataBuffer::from_vec(Vec::<u8>::new()));
            let path = temp_path("tiff_empty");
            let opened = TiffWriter::new().open_file(&path, NDFileOpenMode::WRITE, &arr);
            assert!(
                matches!(&opened, Err(ADError::InvalidDimensions(m)) if m.contains("is empty")),
                "{sizes:?}: {opened:?}"
            );
            assert!(!path.exists(), "{sizes:?}");
        }
    }

    #[test]
    fn a_frame_shorter_than_its_dimensions_fails_the_open() {
        let dims = vec![NDDimension::new(4), NDDimension::new(4)];
        let arr = NDArray::with_data(dims, NDDataBuffer::from_vec(vec![0u8; 15]));
        let path = temp_path("tiff_short");
        let opened = TiffWriter::new().open_file(&path, NDFileOpenMode::WRITE, &arr);
        assert!(
            matches!(&opened, Err(ADError::InvalidDimensions(m)) if m.contains("holds 15 bytes")),
            "{opened:?}"
        );
        assert!(!path.exists());
    }

    /// TIFFOpen creates the file in openFile (NDFileTIFF.cpp:120-124).
    #[test]
    fn a_path_that_cannot_be_created_fails_the_open() {
        let path = temp_path("no_dir").join("frame.tif");
        let arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        let opened = TiffWriter::new().open_file(&path, NDFileOpenMode::WRITE, &arr);
        let Err(ADError::Reported { lines, .. }) = opened else {
            panic!("{opened:?}");
        };
        assert_eq!(
            lines,
            [format!(
                "NDFileTIFF:openFile error opening file {}\n",
                path.display()
            )]
        );
    }

    #[test]
    fn test_write_u8_mono() {
        let path = temp_path("tiff_u8");
        let mut writer = TiffWriter::new();

        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for i in 0..16 {
                v[i] = i as u8;
            }
        }

        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let data = std::fs::read(&path).unwrap();
        assert!(data.len() > 16);
        assert!(
            &data[0..2] == &[0x49, 0x49] || &data[0..2] == &[0x4D, 0x4D],
            "Expected TIFF magic bytes"
        );

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_write_u16() {
        let path = temp_path("tiff_u16");
        let mut writer = TiffWriter::new();

        let arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt16,
        );

        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let data = std::fs::read(&path).unwrap();
        assert!(data.len() > 32);

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_roundtrip_u8() {
        let path = temp_path("tiff_rt_u8");
        let mut writer = TiffWriter::new();

        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for i in 0..16 {
                v[i] = (i * 10) as u8;
            }
        }

        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr.clone())).unwrap();
        writer.close_file().unwrap();

        let read_back = read_tiff(&path);
        if let (NDDataView::U8(orig), NDDataView::U8(read)) =
            (arr.data().view(), read_back.data().view())
        {
            assert_eq!(orig, read);
        } else {
            panic!("data type mismatch on roundtrip");
        }
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_roundtrip_u16() {
        let path = temp_path("tiff_rt_u16");
        let mut writer = TiffWriter::new();

        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for i in 0..16 {
                v[i] = (i * 1000) as u16;
            }
        }

        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr.clone())).unwrap();
        writer.close_file().unwrap();

        let read_back = read_tiff(&path);
        if let (NDDataView::U16(orig), NDDataView::U16(read)) =
            (arr.data().view(), read_back.data().view())
        {
            assert_eq!(orig, read);
        } else {
            panic!("data type mismatch on roundtrip");
        }
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn a_read_file_write_publishes_the_array_and_resets_busy() {
        let path = temp_path("tiff_read_param");
        let mut writer = TiffWriter::new();

        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(3)],
            NDDataType::UInt8,
        );
        arr.unique_id = 77;
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for (i, item) in v.iter_mut().enumerate() {
                *item = i as u8;
            }
        }

        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let mut base = PortDriverBase::new(
            "TIFFTEST",
            1,
            PortFlags::default(),
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        );
        let _nd_params = NDArrayDriverParams::create(&mut base).unwrap();

        let mut proc = TiffFileProcessor::new();
        proc.register_params(&mut base).unwrap();

        let reason_path = base.find_param("FILE_PATH").unwrap();
        let reason_name = base.find_param("FILE_NAME").unwrap();
        let reason_template = base.find_param("FILE_TEMPLATE").unwrap();
        let reason_read = base.find_param("READ_FILE").unwrap();

        let octet = |reason, v: String| {
            proc.validate_octet(
                reason,
                0,
                v.as_bytes(),
                WriteVerdict::Accept(v.clone().into_bytes()),
                &base,
            );
        };
        // As the port's FilePath write leaves it: with checkPath's separator.
        octet(
            reason_path,
            format!("{}/", path.parent().unwrap().to_str().unwrap()),
        );
        octet(
            reason_name,
            path.file_name().unwrap().to_str().unwrap().to_string(),
        );
        octet(reason_template, "%s%s".into());

        let out = proc.validate_int32(
            reason_read,
            0,
            1,
            WriteVerdict::Accept(1),
            &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
        );

        assert_eq!(out.verdict, WriteVerdict::Accept(0));
        let ad_core_rs::plugin::runtime::Published::Read(read) = &out.publish else {
            panic!("ReadFile publishes its array: {:?}", out.publish);
        };
        match read.data().view() {
            NDDataView::U8(v) => assert_eq!(v.len(), 12),
            other => panic!("unexpected data buffer: {other:?}"),
        }

        std::fs::remove_file(&path).ok();
    }

    /// C readFile takes the image from the plugin's `pNDArrayPool`
    /// (NDFileTIFF.cpp:515), so the read frame is charged to that pool.
    #[test]
    fn a_read_file_allocates_the_image_from_the_plugin_pool() {
        let path = write_tiff("tiff_read_pool", &mono_array(4, 3));
        let pool = ad_core_rs::ndarray_pool::DriverPool::standalone(0);
        let mut proc = TiffFileProcessor::new();
        proc.bind_pool(ad_core_rs::plugin::runtime::PluginPool::new(pool.clone()));

        let (out, _base) = crate::test_util::read_file(&mut proc, &path);

        let ad_core_rs::plugin::runtime::Published::Read(read) = &out.publish else {
            panic!("ReadFile publishes its array: {:?}", out.publish);
        };
        assert_eq!(read.pool_id(), pool.id());
        assert_eq!(pool.allocated_bytes(), 12);
        assert_eq!(
            read.data().as_u8_slice(),
            mono_array(4, 3).data().as_u8_slice()
        );
        std::fs::remove_file(&path).ok();
    }

    /// A pool over its maxMemory refuses the image. C goes on to dereference
    /// the NULL (NDFileTIFF.cpp:517); here readFile fails and readFileBase
    /// reports it, with nothing published.
    /// C readFile sets the frame's timeStamp, uniqueId and EPICS time from
    /// tags 65000-65003 and adds each attribute tag but ColorMode as a
    /// String attribute (NDFileTIFF.cpp:546-566), on the frame ReadFile
    /// passes on.
    #[test]
    fn a_read_file_restores_the_frame_tags_and_attributes() {
        let mut arr = mono_array(4, 3);
        arr.unique_id = 77;
        arr.time_stamp = 1234.5;
        arr.timestamp.sec = 1_000_000;
        arr.timestamp.nsec = 500;
        for (name, value) in [
            ("Temp", NDAttrValue::Float64(1.5)),
            ("ColorMode", NDAttrValue::Int32(0)),
        ] {
            arr.attributes.add(NDAttribute::new_static(
                name,
                "",
                NDAttrSource::Driver,
                value,
            ));
        }
        let path = write_tiff("tiff_read_meta", &arr);
        let mut proc = TiffFileProcessor::new();
        let (out, _base) = crate::test_util::read_file(&mut proc, &path);
        std::fs::remove_file(&path).ok();
        let ad_core_rs::plugin::runtime::Published::Read(read) = &out.publish else {
            panic!("nothing read: {:?}", out.trace);
        };
        let frame = (
            read.unique_id,
            read.time_stamp,
            read.timestamp.sec,
            read.timestamp.nsec,
        );
        assert_eq!(frame, (77, 1234.5, 1_000_000, 500));
        let value = |name| read.attributes.get(name).map(|a| &a.value);
        assert_eq!(value("Temp"), Some(&NDAttrValue::String("1.500000".into())));
        assert_eq!(value("ColorMode"), Some(&NDAttrValue::Int32(0)));
        let color_mode = read.attributes.get("ColorMode").unwrap();
        assert_eq!(color_mode.description, "Color Mode");
    }

    /// C `readFile` puts the ColorMode and each attribute tag on the list
    /// with `add(name, ...)` (NDFileTIFF.cpp:543, :564), which sets only the
    /// value of an attribute the plugin's set already has under that name.
    #[test]
    fn a_read_file_sets_the_value_of_the_plugins_attribute_of_that_name() {
        use NDAttrValue as V;
        let mut arr = mono_array(4, 3);
        for (name, value) in [
            ("Gain", V::Float64(2.5)),
            ("Label", V::String("y".into())),
            ("Count", V::String("abc".into())),
            ("Missing", V::Int32(3)),
            ("Fresh", V::Int32(4)),
        ] {
            arr.attributes.add(NDAttribute::new_static(
                name,
                "",
                NDAttrSource::Driver,
                value,
            ));
        }
        let path = write_tiff("tiff_read_collision", &arr);
        let bytes = std::fs::read(&path).unwrap();
        std::fs::remove_file(&path).ok();
        let mut plugin = NDAttributeList::new();
        for (name, value) in [
            ("ColorMode", V::Float64(9.0)),
            ("Gain", V::Float64(1.0)),
            ("Label", V::String("x".into())),
            ("Count", V::Int32(5)),
            ("Missing", V::Undefined),
        ] {
            plugin.add(NDAttribute::new_static(
                name,
                format!("{name} of the plugin"),
                NDAttrSource::Constant("xml".into()),
                value,
            ));
        }
        let read = decode(&bytes, plugin, &NDArrayPool::new(0)).unwrap();
        let attr = |name| {
            let a = read.attributes.get(name).unwrap();
            (a.description.as_str(), a.source.clone(), a.value.clone())
        };
        let plugins = |name: &str, value| {
            (
                format!("{name} of the plugin"),
                NDAttrSource::Constant("xml".into()),
                value,
            )
        };
        for (name, value) in [
            ("ColorMode", V::Float64(0.0)),
            ("Gain", V::Float64(2.5)),
            ("Label", V::String("y".into())),
            ("Count", V::Int32(5)),
            ("Missing", V::Undefined),
        ] {
            let (description, source, read) = attr(name);
            assert_eq!(
                (description.to_owned(), source, read),
                plugins(name, value),
                "{name}"
            );
        }
        assert_eq!(
            attr("Fresh"),
            ("Fresh", NDAttrSource::Driver, V::String("4".into()))
        );
    }

    #[test]
    fn a_read_file_the_pool_refuses_publishes_nothing() {
        let path = write_tiff("tiff_read_refused", &mono_array(4, 3));
        let pool = ad_core_rs::ndarray_pool::DriverPool::standalone(11);
        let mut proc = TiffFileProcessor::new();
        proc.bind_pool(ad_core_rs::plugin::runtime::PluginPool::new(pool.clone()));

        let (out, _base) = crate::test_util::read_file(&mut proc, &path);

        assert!(
            matches!(out.publish, ad_core_rs::plugin::runtime::Published::Nothing),
            "a refused read publishes nothing: {:?}",
            out.publish
        );
        let line = format!("NDPluginFile::readFileBase Error  file {}", path.display());
        assert!(
            out.trace.iter().any(|(_, l)| l.starts_with(&line)),
            "{:?}",
            out.trace
        );
        assert_eq!(pool.allocated_bytes(), 0);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_metadata_tags_match_cpp_numbers_and_types() {
        let path = temp_path("tiff_meta_tags");
        let mut writer = TiffWriter::new();

        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        arr.unique_id = 4242;
        arr.time_stamp = 1234.5;
        arr.timestamp.sec = 1_000_000;
        arr.timestamp.nsec = 500;

        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let mut decoder = Decoder::new(std::fs::File::open(&path).unwrap()).unwrap();
        // 65000 = NDTimeStamp (TIFF_DOUBLE).
        assert_eq!(decoder.get_tag_f64(Tag::Unknown(65000)).unwrap(), 1234.5);
        // 65001 = NDUniqueId (TIFF_LONG).
        assert_eq!(decoder.get_tag_u32(Tag::Unknown(65001)).unwrap(), 4242);
        // 65002 = EPICSTSSec, 65003 = EPICSTSNsec.
        assert_eq!(decoder.get_tag_u32(Tag::Unknown(65002)).unwrap(), 1_000_000);
        assert_eq!(decoder.get_tag_u32(Tag::Unknown(65003)).unwrap(), 500);
        // Standard Software tag.
        assert_eq!(
            decoder
                .get_tag(Tag::Software)
                .unwrap()
                .into_string()
                .unwrap(),
            "EPICS areaDetector"
        );

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_standard_tags_from_attributes() {
        let path = temp_path("tiff_std_tags");
        let mut writer = TiffWriter::new();

        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        arr.attributes.add(NDAttribute::new_static(
            "Model",
            "",
            NDAttrSource::Driver,
            NDAttrValue::String("SimDetector".into()),
        ));
        arr.attributes.add(NDAttribute::new_static(
            "Manufacturer",
            "",
            NDAttrSource::Driver,
            NDAttrValue::String("EPICS".into()),
        ));
        arr.attributes.add(NDAttribute::new_static(
            "TIFFImageDescription",
            "",
            NDAttrSource::Driver,
            NDAttrValue::String("test frame".into()),
        ));

        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let mut decoder = Decoder::new(std::fs::File::open(&path).unwrap()).unwrap();
        assert_eq!(
            decoder.get_tag(Tag::Model).unwrap().into_string().unwrap(),
            "SimDetector"
        );
        assert_eq!(
            decoder.get_tag(Tag::Make).unwrap().into_string().unwrap(),
            "EPICS"
        );
        assert_eq!(
            decoder
                .get_tag(Tag::ImageDescription)
                .unwrap()
                .into_string()
                .unwrap(),
            "test frame"
        );

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_attribute_tag_format_uses_colon_and_type() {
        // C++ uses "name:value" with typed numeric formatting.
        let mut a = NDArray::new(
            vec![NDDimension::new(2), NDDimension::new(2)],
            NDDataType::UInt8,
        );
        a.attributes.add(NDAttribute::new_static(
            "Gain",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(-7),
        ));

        let path = temp_path("tiff_attr_fmt");
        let mut writer = TiffWriter::new();
        writer.open_file(&path, NDFileOpenMode::WRITE, &a).unwrap();
        writer.write_file(&Arc::new(a)).unwrap();
        writer.close_file().unwrap();

        let mut decoder = Decoder::new(std::fs::File::open(&path).unwrap()).unwrap();
        // First attribute tag is 65010.
        let s = decoder
            .get_tag(Tag::Unknown(65010))
            .unwrap()
            .into_string()
            .unwrap();
        assert_eq!(s, "Gain:-7");

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_signed_rgb_writes_instead_of_erroring() {
        let path = temp_path("tiff_signed_rgb");
        let mut writer = TiffWriter::new();

        let mut arr = NDArray::new(
            vec![
                NDDimension::new(3),
                NDDimension::new(2),
                NDDimension::new(2),
            ],
            NDDataType::Int16,
        );
        TiffWriter::attach_color_mode(&mut arr, NDColorMode::RGB1);
        if let NDDataViewMut::I16(v) = arr.data_mut().view_mut() {
            for (i, item) in v.iter_mut().enumerate() {
                *item = (i as i16) - 6;
            }
        }

        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        // Previously a hard error; must now succeed.
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let mut decoder = Decoder::new(std::fs::File::open(&path).unwrap()).unwrap();
        let sf = decoder.get_tag_u16_vec(Tag::SampleFormat).unwrap();
        // SampleFormat 2 = SAMPLEFORMAT_INT.
        assert!(sf.iter().all(|&s| s == 2), "expected signed sample format");

        std::fs::remove_file(&path).ok();
    }

    // ---- R8-67: PlanarConfiguration, separate RGB2/RGB3 planes, RowsPerStrip ----

    /// An RGB image in one of the three AD layouts; `pixel(x, y, c)` is
    /// deterministic so every layout holds the same pixels, ordered differently.
    fn rgb_array(mode: NDColorMode, w: usize, h: usize) -> NDArray {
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
        TiffWriter::attach_color_mode(&mut arr, mode);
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

    fn pixel(x: usize, y: usize, c: usize) -> u8 {
        ((x * 7 + y * 13 + c * 61) % 256) as u8
    }

    fn mono_array(w: usize, h: usize) -> NDArray {
        let mut arr = NDArray::new(
            vec![NDDimension::new(w), NDDimension::new(h)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            v.iter_mut().enumerate().for_each(|(i, x)| *x = i as u8);
        }
        arr
    }

    /// The image bytes as a reader gets them: every strip, in **strip index**
    /// order (not file order), concatenated — exactly what C's readFile does with
    /// TIFFReadEncodedStrip (NDFileTIFF.cpp:513-524). Offsets and counts come
    /// from an independent TIFF decoder.
    fn strips_in_index_order(path: &Path) -> Vec<u8> {
        let bytes = std::fs::read(path).unwrap();
        let mut decoder = Decoder::new(std::fs::File::open(path).unwrap()).unwrap();
        let offsets = decoder.get_tag_u32_vec(Tag::StripOffsets).unwrap();
        let counts = decoder.get_tag_u32_vec(Tag::StripByteCounts).unwrap();
        assert_eq!(offsets.len(), counts.len());
        let mut out = Vec::new();
        for (off, count) in offsets.iter().zip(&counts) {
            out.extend_from_slice(&bytes[*off as usize..(*off + *count) as usize]);
        }
        out
    }

    /// C's openFile for reading, readFile and closeFile on `path`.
    fn read_tiff(path: &Path) -> NDArray {
        let mut reader = TiffWriter::new();
        let layout = NDArray::new(vec![NDDimension::new(1)], NDDataType::UInt8);
        reader
            .open_file(path, NDFileOpenMode::READ, &layout)
            .unwrap();
        let image = reader.read_file(&NDArrayPool::new(0)).unwrap();
        reader.close_file().unwrap();
        image
    }

    fn write_tiff(prefix: &str, array: &NDArray) -> PathBuf {
        let path = temp_path(prefix);
        let mut writer = TiffWriter::new();
        writer
            .open_file(&path, NDFileOpenMode::WRITE, array)
            .unwrap();
        writer.write_file(&Arc::new(array.clone())).unwrap();
        writer.close_file().unwrap();
        path
    }

    #[test]
    fn test_r8_67_every_image_carries_planarconfiguration() {
        // C sets TIFFTAG_PLANARCONFIG on every image (NDFileTIFF.cpp:229):
        // CONTIG(1) for mono and RGB1, SEPARATE(2) for RGB2 and RGB3. The port
        // emitted tag 284 on no image at all.
        for (name, array, expected) in [
            ("planar_mono", mono_array(4, 3), PLANARCONFIG_CONTIG),
            (
                "planar_rgb1",
                rgb_array(NDColorMode::RGB1, 4, 3),
                PLANARCONFIG_CONTIG,
            ),
            (
                "planar_rgb2",
                rgb_array(NDColorMode::RGB2, 4, 3),
                PLANARCONFIG_SEPARATE,
            ),
            (
                "planar_rgb3",
                rgb_array(NDColorMode::RGB3, 4, 3),
                PLANARCONFIG_SEPARATE,
            ),
        ] {
            let path = write_tiff(name, &array);
            let mut decoder = Decoder::new(std::fs::File::open(&path).unwrap()).unwrap();
            assert_eq!(
                decoder.get_tag_u32(Tag::PlanarConfiguration).unwrap() as u16,
                expected,
                "{name}: PlanarConfiguration (tag 284) must be on disk with C's value"
            );
            std::fs::remove_file(&path).ok();
        }
    }

    #[test]
    fn test_r8_67_rgb2_and_rgb3_are_written_as_three_separate_planes() {
        // C writes RGB2/RGB3 as three separate colour planes (:389-405): reading
        // the strips in index order yields plane R, then G, then B. The port
        // converted both to RGB1 and wrote chunky RGBRGB… bytes instead.
        let (w, h) = (4usize, 3usize);
        let mut expected_planes: Vec<u8> = Vec::new();
        for c in 0..3 {
            for y in 0..h {
                for x in 0..w {
                    expected_planes.push(pixel(x, y, c));
                }
            }
        }

        for (name, mode) in [
            ("sep_rgb2", NDColorMode::RGB2),
            ("sep_rgb3", NDColorMode::RGB3),
        ] {
            let path = write_tiff(name, &rgb_array(mode, w, h));
            assert_eq!(
                strips_in_index_order(&path),
                expected_planes,
                "{mode:?}: on-disk strips must be the R, G and B planes in order"
            );
            std::fs::remove_file(&path).ok();
        }

        // RGB1 stays chunky: the single strip holds pixel-interleaved RGB.
        let mut expected_chunky: Vec<u8> = Vec::new();
        for y in 0..h {
            for x in 0..w {
                for c in 0..3 {
                    expected_chunky.push(pixel(x, y, c));
                }
            }
        }
        let path = write_tiff("sep_rgb1", &rgb_array(NDColorMode::RGB1, w, h));
        assert_eq!(strips_in_index_order(&path), expected_chunky);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_r8_67_rows_per_strip_matches_c() {
        // C: rowsPerStrip = sizeY for mono/RGB1/RGB3, but 1 for RGB2 because its
        // rows interleave the planes (:190-219). The `tiff` crate instead chose a
        // ~1 MB strip height, so the tag value (and the strip count) diverged on
        // every image.
        let (w, h) = (4usize, 3usize);
        for (name, array, rows, strips) in [
            ("rps_mono", mono_array(w, h), h as u32, 1),
            ("rps_rgb1", rgb_array(NDColorMode::RGB1, w, h), h as u32, 1),
            ("rps_rgb2", rgb_array(NDColorMode::RGB2, w, h), 1, 3 * h),
            ("rps_rgb3", rgb_array(NDColorMode::RGB3, w, h), h as u32, 3),
        ] {
            let path = write_tiff(name, &array);
            let mut decoder = Decoder::new(std::fs::File::open(&path).unwrap()).unwrap();
            assert_eq!(
                decoder.get_tag_u32(Tag::RowsPerStrip).unwrap(),
                rows,
                "{name}: RowsPerStrip"
            );
            assert_eq!(
                decoder.get_tag_u32_vec(Tag::StripOffsets).unwrap().len(),
                strips,
                "{name}: strip count"
            );
            std::fs::remove_file(&path).ok();
        }
    }

    #[test]
    fn test_r8_67_no_resolution_tags() {
        // C never calls TIFFSetField for XResolution/YResolution/ResolutionUnit,
        // so a C-written file carries none of them; the `tiff` crate emitted all
        // three (1/1, 1/1, unit None) on every image.
        let path = write_tiff("no_resolution", &rgb_array(NDColorMode::RGB1, 4, 3));
        let mut decoder = Decoder::new(std::fs::File::open(&path).unwrap()).unwrap();
        for tag in [Tag::XResolution, Tag::YResolution, Tag::ResolutionUnit] {
            assert!(
                decoder.get_tag(tag).is_err(),
                "{tag:?} must not be written — C sets no resolution tags"
            );
        }
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_r8_67_planar_file_reads_back_as_rgb3() {
        // C's readFile maps RGB/SEPARATE/3 to RGB3 dims [x, y, 3] (:497-505), so
        // an RGB2 frame round-trips as RGB3 holding the same pixels. Our reader
        // must do the same — the `tiff` crate's decoder reads only the first band
        // of a planar image, which is why read_file is hand-written too.
        let (w, h) = (4usize, 3usize);
        let path = write_tiff("planar_read", &rgb_array(NDColorMode::RGB2, w, h));
        let read_back = read_tiff(&path);

        assert_eq!(
            read_back.dims.iter().map(|d| d.size).collect::<Vec<_>>(),
            vec![w, h, 3]
        );
        assert_eq!(
            read_back
                .attributes
                .get("ColorMode")
                .unwrap()
                .value
                .as_i64(),
            Some(NDColorMode::RGB3 as i64)
        );
        assert_eq!(
            read_back.data().as_u8_slice(),
            rgb_array(NDColorMode::RGB3, w, h).data().as_u8_slice(),
            "the RGB2 pixels must come back as the same image in RGB3 layout"
        );
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_single_mode_requires_auto_save_for_automatic_write() {
        let path = temp_path("tiff_autosave_single");
        let full_name = path.to_string_lossy().to_string();
        let file_path = path.parent().unwrap().to_str().unwrap().to_string();
        let file_name = path.file_name().unwrap().to_str().unwrap().to_string();

        let proc = TiffFileProcessor::new();
        proc.ctrl.lock().file_base.file_path = (file_path.clone() + "/").into();
        proc.ctrl.lock().file_base.file_name = file_name.into();
        proc.ctrl.lock().file_base.file_template = "%s%s".into();
        proc.ctrl.lock().file_base.set_mode(NDFileMode::Single);

        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for (i, item) in v.iter_mut().enumerate() {
                *item = i as u8;
            }
        }

        proc.ctrl.lock().auto_save = false;
        let arr = Arc::new(arr);
        let _ = proc.process_array(&arr, &NDArrayPool::new(1024));
        assert!(!std::path::Path::new(&full_name).exists());

        proc.ctrl.lock().auto_save = true;
        let _ = proc.process_array(&arr, &NDArrayPool::new(1024));
        assert!(std::path::Path::new(&full_name).exists());

        std::fs::remove_file(&path).ok();
    }

    /// How a [`StripFile`] writes StripByteCounts.
    #[derive(Clone, Copy)]
    enum Counts {
        /// Each strip's geometry length.
        Geometry,
        Given(&'static [u32]),
        /// No StripByteCounts tag.
        Missing,
    }

    /// A file of the C comparison set, laid out as reviewer6's generator
    /// lays it out so that C's reads of those files pin this reader: the
    /// strips from offset 8, `pad` 0xee bytes, the out-of-line tag arrays,
    /// then the IFD. Sample `i` is `i*7+1`, `i*257+3` or `i*16843009+5`.
    #[derive(Clone, Copy)]
    struct StripFile {
        width: u32,
        height: u32,
        rows: u32,
        counts: Counts,
        pad: usize,
        samples: u16,
        separate: bool,
        bits: u16,
        big_endian: bool,
        /// Cuts StripOffsets to this length, or extends it.
        offsets_len: Option<usize>,
        offsets: Option<&'static [u32]>,
        /// Replaces a tag's written value.
        overrides: &'static [(u16, u32)],
        omit: &'static [u16],
    }

    impl Default for StripFile {
        fn default() -> Self {
            Self {
                width: 4,
                height: 3,
                rows: 3,
                counts: Counts::Geometry,
                pad: 16,
                samples: 1,
                separate: false,
                bits: 8,
                big_endian: false,
                offsets_len: None,
                offsets: None,
                overrides: &[],
                omit: &[],
            }
        }
    }

    impl StripFile {
        fn short(&self, value: u16) -> [u8; 2] {
            if self.big_endian {
                value.to_be_bytes()
            } else {
                value.to_le_bytes()
            }
        }

        fn long(&self, value: u32) -> [u8; 4] {
            if self.big_endian {
                value.to_be_bytes()
            } else {
                value.to_le_bytes()
            }
        }

        fn file(&self) -> Vec<u8> {
            let rows = match self.rows {
                0 => self.height,
                rows => rows.min(self.height).max(1),
            };
            let samples = u32::from(self.samples);
            let (planes, row_samples) = if self.separate {
                (samples, self.width)
            } else {
                (1, self.width * samples)
            };
            let mut data = Vec::new();
            let (mut offsets, mut geometry) = (Vec::new(), Vec::new());
            for plane in 0..planes {
                for first in (0..self.height).step_by(rows as usize) {
                    offsets.push(8 + data.len() as u32);
                    let start = data.len();
                    for row in first..(first + rows).min(self.height) {
                        for x in 0..row_samples {
                            let i = if self.separate {
                                (row * self.width + x) * samples + plane
                            } else {
                                row * row_samples + x
                            };
                            match self.bits {
                                8 => data.push((i * 7 + 1) as u8),
                                16 => data.extend(self.short((i * 257 + 3) as u16)),
                                _ => data.extend(self.long(i * 16843009 + 5)),
                            }
                        }
                    }
                    geometry.push((data.len() - start) as u32);
                }
            }
            data.extend(std::iter::repeat_n(0xee, self.pad));
            let mut offsets = self.offsets.map_or(offsets, <[u32]>::to_vec);
            if let Some(len) = self.offsets_len {
                let next = offsets[offsets.len() - 1] + 4;
                offsets.resize(len, next);
            }
            let counts = match self.counts {
                Counts::Geometry => Some(geometry),
                Counts::Given(counts) => Some(counts.to_vec()),
                Counts::Missing => None,
            };
            let arrays_at = 8 + data.len() as u32;
            let mut arrays = Vec::new();
            let mut put = |values: &[u32], kind: u16| match values {
                [one] => *one,
                _ => {
                    let at = arrays_at + arrays.len() as u32;
                    for &value in values {
                        if kind == TYPE_SHORT {
                            arrays.extend(self.short(value as u16));
                        } else {
                            arrays.extend(self.long(value));
                        }
                    }
                    at
                }
            };
            let offsets_at = put(&offsets, TYPE_LONG);
            let counts_at = counts.as_deref().map(|c| put(c, TYPE_LONG));
            let bits = put(
                &vec![u32::from(self.bits); usize::from(self.samples)],
                TYPE_SHORT,
            );
            if arrays.len() % 2 == 1 {
                arrays.push(0);
            }
            let ifd = arrays_at + arrays.len() as u32;
            let photometric = if self.samples == 3 {
                PHOTOMETRIC_RGB
            } else {
                PHOTOMETRIC_MINISBLACK
            };
            let planar = if self.separate {
                PLANARCONFIG_SEPARATE
            } else {
                PLANARCONFIG_CONTIG
            };
            let mut entries = vec![
                (TAG_IMAGE_WIDTH, TYPE_LONG, 1, self.width),
                (TAG_IMAGE_LENGTH, TYPE_LONG, 1, self.height),
                (TAG_BITS_PER_SAMPLE, TYPE_SHORT, samples, bits),
                (TAG_COMPRESSION, TYPE_SHORT, 1, 1),
                (TAG_PHOTOMETRIC, TYPE_SHORT, 1, u32::from(photometric)),
                (
                    TAG_STRIP_OFFSETS,
                    TYPE_LONG,
                    offsets.len() as u32,
                    offsets_at,
                ),
                (TAG_SAMPLES_PER_PIXEL, TYPE_SHORT, 1, samples),
                (TAG_ROWS_PER_STRIP, TYPE_LONG, 1, self.rows),
            ];
            if let (Some(counts), Some(at)) = (&counts, counts_at) {
                entries.push((TAG_STRIP_BYTE_COUNTS, TYPE_LONG, counts.len() as u32, at));
            }
            entries.push((TAG_PLANAR_CONFIG, TYPE_SHORT, 1, u32::from(planar)));
            entries.push((TAG_SAMPLE_FORMAT, TYPE_SHORT, 1, 1));
            entries.retain(|(tag, ..)| !self.omit.contains(tag));
            let mut file = if self.big_endian { b"MM" } else { b"II" }.to_vec();
            file.extend(self.short(42));
            file.extend(self.long(ifd));
            file.extend(data);
            file.extend(arrays);
            file.extend(self.short(entries.len() as u16));
            for (tag, kind, n, value) in entries {
                let value = self
                    .overrides
                    .iter()
                    .find(|(t, _)| *t == tag)
                    .map_or(value, |(_, v)| *v);
                file.extend(self.short(tag));
                file.extend(self.short(kind));
                file.extend(self.long(n));
                // A lone SHORT sits in the first half of the value field.
                if kind == TYPE_SHORT && n == 1 {
                    file.extend(self.short(value as u16));
                    file.extend([0, 0]);
                } else {
                    file.extend(self.long(value));
                }
            }
            file.extend(self.long(0));
            file
        }
    }

    /// The buffer as C's comparison reader prints it: hex, each sample
    /// little-endian.
    fn sample_hex(array: &NDArray) -> String {
        let bytes: Vec<u8> = match array.data().view() {
            NDDataView::U8(v) => v.to_vec(),
            NDDataView::U16(v) => v.iter().flat_map(|s| s.to_le_bytes()).collect(),
            NDDataView::U32(v) => v.iter().flat_map(|s| s.to_le_bytes()).collect(),
            other => panic!("{other:?}"),
        };
        bytes.iter().map(|b| format!("{b:02x}")).collect()
    }

    /// C reads a compressed file through libtiff's codec; this reader has
    /// none, so it refuses one even when its strips fill the image.
    #[test]
    fn a_compressed_file_is_refused() {
        let none = StripFile::default();
        let lzw = StripFile {
            overrides: &[(TAG_COMPRESSION, 5)],
            ..none
        };
        let read = decode(&lzw.file(), NDAttributeList::new(), &NDArrayPool::new(0));
        assert!(read.is_err(), "{:?}", read.map(|a| sample_hex(&a)));
        assert!(decode(&none.file(), NDAttributeList::new(), &NDArrayPool::new(0)).is_ok());
    }

    /// Each file of the C comparison set reads as C `readFile` reads it with
    /// ADSupport's libtiff 4.0.6: `None` where C fails the read or the open,
    /// else C's buffer. libtiff 4.5.1 reads the same but for `huge_last_pad`,
    /// whose count of over 1 MiB it trims to what the strip needs.
    #[test]
    fn a_strip_table_reads_as_libtiff_reads_it() {
        use Counts::{Given, Missing};
        const GRAY: &str = "01080f161d242b323940474e";
        const GRAY_H5: &str = "01080f161d242b323940474e555c636a71787f86";
        const GRAY_H4: &str = "01080f161d242b323940474e555c636a";
        const GRAY16: &str = "03000401050206030704080509060a070b080c090d0a0e0b";
        const GRAY32: &str = "05000000060101010702020208030303090404040a0505050b0606060c0707070d0808080e0909090f0a0a0a100b0b0b";
        const RGB1: &str =
            "01080f161d242b323940474e555c636a71787f868d949ba2a9b0b7bec5ccd3dae1e8eff6";
        const RGB3: &str =
            "01162b40556a7f94a9bed3e8081d32475c71869bb0c5daef0f24394e63788da2b7cce1f6";
        const RGB1_16: &str = "03000401050206030704080509060a070b080c090d0a0e0b0f0c100d110e120f13101411151216131714181519161a171b181c191d1a1e1b1f1c201d211e221f2320242125222623";
        const RGB3_16: &str = "0300060309060c090f0c120f151218151b181e1b211e2421040107040a070d0a100d1310161319161c191f1c221f2522050208050b080e0b110e141117141a171d1a201d23202623";
        let s = StripFile::default();
        let one = StripFile { rows: 1, ..s };
        let h5 = StripFile {
            height: 5,
            rows: 2,
            ..s
        };
        let h4 = StripFile { height: 4, ..s };
        let rgb = StripFile { samples: 3, ..s };
        let be = StripFile {
            big_endian: true,
            ..s
        };
        let planes = StripFile {
            separate: true,
            ..rgb
        };
        #[rustfmt::skip]
        let cases = [
            ("ok1", StripFile { counts: Given(&[12]), ..s }, Some(GRAY)),
            ("ok3", StripFile { counts: Given(&[4, 4, 4]), ..one }, Some(GRAY)),
            ("over1", StripFile { counts: Given(&[16]), ..s }, Some(GRAY)),
            ("over3_last", StripFile { counts: Given(&[4, 4, 6]), ..one }, Some(GRAY)),
            ("short3_last", StripFile { counts: Given(&[4, 4, 2]), ..one }, None),
            ("rps2", StripFile { rows: 2, counts: Given(&[8, 4]), ..s }, Some(GRAY)),
            ("rps2_short", StripFile { rows: 2, counts: Given(&[8, 2]), ..s }, None),
            ("rps10", StripFile { rows: 10, counts: Given(&[12]), ..s }, Some(GRAY)),
            ("rps_absent", StripFile { omit: &[TAG_ROWS_PER_STRIP], ..s }, Some(GRAY)),
            ("h4r3_ok", h4, Some(GRAY_H4)),
            ("h4r3_last_short", StripFile { counts: Given(&[12, 3]), ..h4 }, None),
            ("h5r2_ok", h5, Some(GRAY_H5)),
            ("h5r2_same_last_over", StripFile { counts: Given(&[8, 8, 9]), ..h5 }, Some(GRAY_H5)),
            ("h5r2_same_last_short", StripFile { counts: Given(&[8, 8, 3]), ..h5 }, None),
            // "Bogus": one strip whose count is 0, short of the image or
            // past the file is estimated from the geometry.
            ("short1", StripFile { counts: Given(&[8]), ..s }, Some(GRAY)),
            ("short1_nobytes", StripFile { counts: Given(&[8]), pad: 0, ..s }, Some(GRAY)),
            ("over1_pasteof", StripFile { counts: Given(&[1000]), ..s }, Some(GRAY)),
            ("c0_single", StripFile { counts: Given(&[0]), ..s }, Some(GRAY)),
            ("single_off_past", StripFile { offsets: Some(&[100000]), ..s }, None),
            // "Wrong": more than two contiguous strips, the first two
            // counts differ and neither is 0. The estimate is the image's
            // rows over the strip count, rounded down, for every strip.
            ("short3_mid", StripFile { counts: Given(&[4, 2, 4]), ..one }, Some(GRAY)),
            ("over3_first_short_mid", StripFile { counts: Given(&[6, 2, 4]), ..one }, Some(GRAY)),
            ("h5r2_wrong", StripFile { counts: Given(&[8, 4, 4]), ..h5 }, None),
            ("c0_first_multi", StripFile { counts: Given(&[0, 4, 4]), ..one }, None),
            // The strip tables are cut or zero-filled to the strip count; a
            // zero offset reads the header.
            ("offs_short", StripFile { offsets_len: Some(2), ..one }, Some("01080f161d242b3249492a00")),
            ("offs_long", StripFile { offsets_len: Some(5), ..one }, Some(GRAY)),
            ("counts_short", StripFile { counts: Given(&[4, 4]), ..one }, None),
            ("counts_long", StripFile { counts: Given(&[4, 4, 4, 99]), ..one }, Some(GRAY)),
            ("counts_short_wrong", StripFile { counts: Given(&[6, 4]), ..one }, Some(GRAY)),
            // The end-of-file check takes the count, not the rows' length.
            ("huge_last_pad", StripFile { counts: Given(&[4, 4, 2000000]), pad: 5000, ..one }, None),
            ("huge_last_nopad", StripFile { counts: Given(&[4, 4, 2000000]), ..one }, None),
            // No StripByteCounts: estimated for one strip per plane, else
            // the open fails.
            ("nocounts1", StripFile { counts: Missing, ..s }, Some(GRAY)),
            ("nocounts3", StripFile { counts: Missing, ..one }, None),
            ("h5r2_nocounts", StripFile { counts: Missing, ..h5 }, None),
            ("no_offsets", StripFile { omit: &[TAG_STRIP_OFFSETS], ..s }, None),
            ("rps0", StripFile { rows: 0, counts: Given(&[12]), ..s }, None),
            ("w0", StripFile { overrides: &[(TAG_IMAGE_WIDTH, 0)], ..s }, None),
            ("h0", StripFile { overrides: &[(TAG_IMAGE_LENGTH, 0)], ..s }, None),
            ("u16_ok", StripFile { bits: 16, ..one }, Some(GRAY16)),
            ("u16_wrong", StripFile { bits: 16, counts: Given(&[8, 4, 8]), ..one }, Some(GRAY16)),
            ("u16_short1", StripFile { bits: 16, counts: Given(&[20]), ..s }, Some(GRAY16)),
            ("le_u32", StripFile { bits: 32, ..one }, Some(GRAY32)),
            // A big-endian file's samples come back in the host's order.
            ("be_ok", be, Some(GRAY)),
            ("be_u16", StripFile { rows: 1, bits: 16, ..be }, Some(GRAY16)),
            ("be_u16_short1", StripFile { bits: 16, counts: Given(&[20]), ..be }, Some(GRAY16)),
            ("be_u32", StripFile { rows: 1, bits: 32, ..be }, Some(GRAY32)),
            ("be_rgb1_u16", StripFile { samples: 3, rows: 2, bits: 16, ..be }, Some(RGB1_16)),
            ("be_rgb3_u16", StripFile { samples: 3, separate: true, bits: 16, ..be }, Some(RGB3_16)),
            ("rgb1_ok", StripFile { rows: 1, ..rgb }, Some(RGB1)),
            ("rgb1_wrong", StripFile { rows: 1, counts: Given(&[12, 6, 12]), ..rgb }, Some(RGB1)),
            ("rgb1_short1", StripFile { counts: Given(&[30]), ..rgb }, Some(RGB1)),
            ("rgb3_ok", planes, Some(RGB3)),
            // Separate planes: one strip per plane is estimated with the
            // plane's rows, and there is no "Wrong" re-estimate.
            ("rgb3_nocounts", StripFile { counts: Missing, ..planes }, Some(RGB3)),
            ("rgb3_mid_short", StripFile { counts: Given(&[12, 8, 12]), ..planes }, None),
            ("rgb3_mid_over", StripFile { counts: Given(&[16, 8, 12]), ..planes }, None),
            ("rgb3_r1_nocounts", StripFile { rows: 1, counts: Missing, ..planes }, None),
            (
                "rgb3_r1_diff",
                StripFile { rows: 1, counts: Given(&[4, 2, 4, 4, 4, 4, 4, 4, 4]), ..planes },
                None,
            ),
        ];
        let wrong: Vec<_> = cases
            .iter()
            .filter_map(|(name, file, c)| {
                let read = decode(&file.file(), NDAttributeList::new(), &NDArrayPool::new(0));
                let rs = read.as_ref().ok().map(sample_hex);
                (rs.as_deref() != *c).then(|| format!("{name}: {:?}", read.map(|a| sample_hex(&a))))
            })
            .collect();
        assert!(wrong.is_empty(), "{wrong:#?}");
    }

    /// A file of reviewer6's tag-type set, written as their generator
    /// writes it so that C's reads of those files pin this reader: a 4-wide
    /// image whose sample bytes run `(j+1)*7` from offset 8, 16 0xee bytes,
    /// the out-of-line tag values, then the IFD. `types` rewrites a tag's
    /// entry type and `values` its values, `omit` leaves tags out; `lead`
    /// entries go ahead of the rest and `extra` entries after them. `big`
    /// writes a BigTIFF, its data from offset 16, and `big_endian` an "MM"
    /// file; `patch` then overwrites single bytes and `cut` drops the last
    /// bytes.
    #[derive(Clone, Copy)]
    struct TagFile {
        height: u32,
        rows: u32,
        samples: u16,
        separate: bool,
        bits: u16,
        format: u16,
        types: &'static [(u16, u16)],
        values: &'static [(u16, &'static [i64])],
        omit: &'static [u16],
        lead: &'static [(u16, u16, &'static [i64])],
        extra: &'static [(u16, u16, &'static [i64])],
        big: bool,
        big_endian: bool,
        patch: &'static [(usize, u8)],
        cut: usize,
    }

    impl Default for TagFile {
        fn default() -> Self {
            Self {
                height: 3,
                rows: 1,
                samples: 1,
                separate: false,
                bits: 8,
                format: 1,
                types: &[],
                values: &[],
                omit: &[],
                lead: &[],
                extra: &[],
                big: false,
                big_endian: false,
                patch: &[],
                cut: 0,
            }
        }
    }

    impl TagFile {
        fn file(&self) -> Vec<u8> {
            let width = 4;
            let (header, field) = if self.big { (16, 8) } else { (8, 4) };
            let put = |v: u64, size: usize| {
                if self.big_endian {
                    v.to_be_bytes()[8 - size..].to_vec()
                } else {
                    v.to_le_bytes()[..size].to_vec()
                }
            };
            let word = |v: usize| put(v as u64, field);
            let samples = u32::from(self.samples);
            let bytes = u32::from(self.bits / 8);
            let rows = self.rows.min(self.height).max(1);
            let (planes, row_samples) = if self.separate {
                (samples, width)
            } else {
                (1, width * samples)
            };
            let mut data = Vec::new();
            let (mut offsets, mut counts) = (Vec::new(), Vec::new());
            for plane in 0..planes {
                for first in (0..self.height).step_by(rows as usize) {
                    offsets.push((header + data.len()) as i64);
                    let start = data.len();
                    for row in first..(first + rows).min(self.height) {
                        for x in 0..row_samples {
                            let i = if self.separate {
                                (row * width + x) * samples + plane
                            } else {
                                row * row_samples + x
                            };
                            data.extend((0..bytes).map(|k| ((i * bytes + k + 1) * 7) as u8));
                        }
                    }
                    counts.push((data.len() - start) as i64);
                }
            }
            data.extend([0xee; 16]);
            let photometric = if self.samples == 3 {
                PHOTOMETRIC_RGB
            } else {
                PHOTOMETRIC_MINISBLACK
            };
            let planar = if self.separate {
                PLANARCONFIG_SEPARATE
            } else {
                PLANARCONFIG_CONTIG
            };
            let bits = vec![i64::from(self.bits); usize::from(self.samples)];
            let mut tags = vec![
                (TAG_IMAGE_WIDTH, TYPE_LONG, vec![i64::from(width)]),
                (TAG_IMAGE_LENGTH, TYPE_LONG, vec![i64::from(self.height)]),
                (TAG_BITS_PER_SAMPLE, TYPE_SHORT, bits),
                (TAG_COMPRESSION, TYPE_SHORT, vec![1]),
                (TAG_PHOTOMETRIC, TYPE_SHORT, vec![i64::from(photometric)]),
                (TAG_STRIP_OFFSETS, TYPE_LONG, offsets),
                (
                    TAG_SAMPLES_PER_PIXEL,
                    TYPE_SHORT,
                    vec![i64::from(self.samples)],
                ),
                (TAG_ROWS_PER_STRIP, TYPE_LONG, vec![i64::from(self.rows)]),
                (TAG_STRIP_BYTE_COUNTS, TYPE_LONG, counts),
                (TAG_PLANAR_CONFIG, TYPE_SHORT, vec![i64::from(planar)]),
                (TAG_SAMPLE_FORMAT, TYPE_SHORT, vec![i64::from(self.format)]),
            ];
            for (tag, kind, values) in &mut tags {
                if let Some(&(_, k)) = self.types.iter().find(|(t, _)| t == tag) {
                    *kind = k;
                }
                if let Some(&(_, v)) = self.values.iter().find(|(t, _)| t == tag) {
                    *values = v.to_vec();
                }
            }
            tags.retain(|(tag, _, _)| !self.omit.contains(tag));
            let entry = |&(t, k, v): &(u16, u16, &[i64])| (t, k, v.to_vec());
            let tags: Vec<_> = self
                .lead
                .iter()
                .map(entry)
                .chain(tags)
                .chain(self.extra.iter().map(entry))
                .collect();
            let arrays_at = header + data.len();
            let mut arrays = Vec::new();
            let mut ifd = if self.big {
                word(tags.len())
            } else {
                put(tags.len() as u64, 2)
            };
            for (tag, kind, values) in tags {
                let size = match kind {
                    TYPE_BYTE | TYPE_SBYTE | TYPE_ASCII | TYPE_UNDEFINED => 1,
                    TYPE_SHORT | TYPE_SSHORT => 2,
                    TYPE_LONG | TYPE_SLONG | TYPE_FLOAT => 4,
                    _ => 8,
                };
                let raw: Vec<u8> = values.iter().flat_map(|&v| put(v as u64, size)).collect();
                ifd.extend(put(tag.into(), 2));
                ifd.extend(put(kind.into(), 2));
                ifd.extend(word(values.len()));
                if raw.len() <= field {
                    ifd.extend(&raw);
                    ifd.extend(std::iter::repeat_n(0, field - raw.len()));
                } else {
                    ifd.extend(word(arrays_at + arrays.len()));
                    arrays.extend(raw);
                    if arrays.len() % 2 == 1 {
                        arrays.push(0);
                    }
                }
            }
            ifd.extend(word(0));
            let mut file = if self.big_endian { b"MM" } else { b"II" }.to_vec();
            if self.big {
                file.extend([put(43, 2), put(8, 2), put(0, 2)].concat());
            } else {
                file.extend(put(42, 2));
            }
            file.extend(word(arrays_at + arrays.len()));
            file.extend(data);
            file.extend(arrays);
            file.extend(ifd);
            for &(at, byte) in self.patch {
                file[at] = byte;
            }
            file.truncate(file.len() - self.cut);
            file
        }
    }

    /// A read as C's comparison reader prints it: the type, the dims, then
    /// each sample's bytes little-endian.
    fn c_read(array: &NDArray) -> String {
        let bytes: Vec<u8> = match array.data().view() {
            NDDataView::U8(v) => v.to_vec(),
            NDDataView::U16(v) => v.iter().flat_map(|s| s.to_le_bytes()).collect(),
            NDDataView::I16(v) => v.iter().flat_map(|s| s.to_le_bytes()).collect(),
            other => panic!("{other:?}"),
        };
        let dims: Vec<_> = array.dims.iter().map(|d| d.size.to_string()).collect();
        let hex: String = bytes.iter().map(|b| format!("{b:02x}")).collect();
        format!("{:?} {} {hex}", array.data().data_type(), dims.join(","))
    }

    /// The frame tags and attribute tags read as C `readFile` gets them
    /// through ADSupport's libtiff 4.0.6 with NDFileTIFF's tag registration:
    /// the timestamp's bits, the uniqueId as C's `epicsInt32`, `-` for a tag
    /// TIFFGetField does not give, and each attribute tag but ColorMode
    /// split at its first colon.
    #[test]
    fn frame_and_attribute_tags_read_as_libtiff_reads_them() {
        fn bytes(text: &[u8]) -> &'static [i64] {
            text.iter()
                .map(|&b| i64::from(b))
                .collect::<Vec<_>>()
                .leak()
        }
        fn tags(extra: Vec<(u16, u16, &'static [i64])>) -> TagFile {
            TagFile {
                extra: extra.leak(),
                ..TagFile::default()
            }
        }
        let rational = |n: u32, d: u32| (u64::from(n) | u64::from(d) << 32) as i64;
        let double = |v: f64| v.to_bits() as i64;
        let cases = [
            (
                "meta_native",
                tags(vec![
                    (65000, TYPE_DOUBLE, vec![double(1234.5)].leak()),
                    (65001, TYPE_LONG, &[4242]),
                    (65002, TYPE_LONG, &[1_000_000]),
                    (65003, TYPE_LONG, &[500]),
                    (65010, TYPE_ASCII, bytes(b"Temp:1.5\0")),
                    (65011, TYPE_ASCII, bytes(b"NoColon\0")),
                    (65012, TYPE_ASCII, bytes(b"ColorMode:9\0")),
                    (65013, TYPE_ASCII, bytes(b"Label:abc:def\0")),
                ]),
                "ts=40934a0000000000 uid=4242 sec=1000000 nsec=500 attrs=[Temp=1.5|NoColon=NoColon|Label=abc:def|]",
            ),
            (
                "meta_types",
                tags(vec![
                    (65000, TYPE_FLOAT, vec![i64::from(0.25f32.to_bits())].leak()),
                    (65001, TYPE_SHORT, &[7]),
                    (65002, TYPE_SLONG, &[-1]),
                    (65003, TYPE_LONG8, &[5]),
                    (65010, TYPE_BYTE, bytes(b"A:1")),
                    (65011, TYPE_SHORT, &[66, 58, 300]),
                    (65012, TYPE_SSHORT, &[67, 58, 50]),
                    (65013, TYPE_SBYTE, &[68, 58, -1]),
                ]),
                "ts=3fd0000000000000 uid=7 sec=- nsec=5 attrs=[A=1|C=2|]",
            ),
            (
                "meta_rational",
                tags(vec![
                    (65000, TYPE_RATIONAL, vec![rational(3, 2)].leak()),
                    (65001, TYPE_LONG, &[1, 2]),
                    (65002, TYPE_SLONG8, &[7]),
                    (65010, TYPE_ASCII, &[]),
                    (65011, TYPE_ASCII, bytes(b"In\0side:x\0")),
                    (65012, TYPE_UNDEFINED, bytes(b"U:1")),
                ]),
                "ts=3ff8000000000000 uid=- sec=7 nsec=- attrs=[=|In=In|U=1|]",
            ),
            (
                "meta_srational",
                tags(vec![
                    (
                        65000,
                        TYPE_SRATIONAL,
                        vec![rational(-3i32 as u32, 2)].leak(),
                    ),
                    (65001, TYPE_LONG, &[u32::MAX as i64]),
                    (65002, TYPE_SSHORT, &[-5]),
                    (65003, TYPE_DOUBLE, vec![double(9.0)].leak()),
                ]),
                "ts=bff8000000000000 uid=-1 sec=- nsec=- attrs=[]",
            ),
            (
                "meta_zero",
                tags(vec![
                    (65000, TYPE_RATIONAL, vec![rational(0, 0)].leak()),
                    (65001, TYPE_SBYTE, &[5]),
                    (65002, TYPE_BYTE, &[6]),
                    (65003, TYPE_SSHORT, &[8]),
                ]),
                "ts=0000000000000000 uid=5 sec=6 nsec=8 attrs=[]",
            ),
            (
                "meta_two",
                tags(vec![
                    (65000, TYPE_DOUBLE, vec![double(1.0), double(2.0)].leak()),
                    (65001, TYPE_SRATIONAL, vec![rational(1, 1)].leak()),
                    (65535, TYPE_ASCII, bytes(b"Last:65535\0")),
                ]),
                "ts=- uid=- sec=- nsec=- attrs=[Last=65535|]",
            ),
            (
                "meta_big_mm",
                TagFile {
                    big: true,
                    big_endian: true,
                    ..tags(vec![
                        (65000, TYPE_DOUBLE, vec![double(2.5)].leak()),
                        (65001, TYPE_LONG, &[9]),
                        (65002, TYPE_SHORT, &[3]),
                        (65003, TYPE_SRATIONAL, vec![rational(1, 1)].leak()),
                        (65010, TYPE_ASCII, bytes(b"Big:yes\0")),
                    ])
                },
                "ts=4004000000000000 uid=9 sec=3 nsec=- attrs=[Big=yes|]",
            ),
        ];
        let field = |v: Option<String>| v.unwrap_or_else(|| "-".into());
        for (name, file, c) in cases {
            let d = TiffDirectory::parse(&file.file()).unwrap();
            let attrs: String = d
                .attribute_tags
                .iter()
                .map(|t| t.split_once(':').unwrap_or((t, t)))
                .filter(|(n, _)| *n != "ColorMode")
                .map(|(n, v)| format!("{n}={v}|"))
                .collect();
            let got = format!(
                "ts={} uid={} sec={} nsec={} attrs=[{attrs}]",
                field(d.time_stamp.map(|t| format!("{:016x}", t.to_bits()))),
                field(d.unique_id.map(|v| (v as i32).to_string())),
                field(d.epics_sec.map(|v| v.to_string())),
                field(d.epics_nsec.map(|v| v.to_string())),
            );
            assert_eq!(got, c, "{name}");
        }
    }

    /// Each file reads as C `readFile` reads it with ADSupport's libtiff
    /// 4.0.6: `None` where the open or a strip read fails, else C's type, dims
    /// and buffer. The `le_tt_*` files are reviewer6's; the rest cover the
    /// readers' other types, ranges and counts.
    #[test]
    fn tag_entries_read_as_libtiff_reads_them() {
        const GRAY: &str = "UInt8 4,3 070e151c232a31383f464d54";
        const GRAY_H4: &str = "UInt8 4,4 070e151c232a31383f464d545b626970";
        const GRAY16_H4: &str =
            "UInt16 4,4 070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0";
        const GRAY16: &str = "UInt16 4,3 070e151c232a31383f464d545b626970777e858c939aa1a8";
        const BE_GRAY16: &str = "UInt16 4,3 0e071c152a233831463f544d625b70697e778c859a93a8a1";
        // FillOrder 2: each byte of GRAY, GRAY16, BE_GRAY16 and RGB3
        // bit-reversed.
        const LSB_GRAY: &str = "UInt8 4,3 e070a838c4548c1cfc62b22a";
        const LSB_GRAY16: &str = "UInt16 4,3 e070a838c4548c1cfc62b22ada46960eee7ea131c9598515";
        const LSB_BE_GRAY16: &str = "UInt16 4,3 70e038a854c41c8c62fc2ab246da0e967eee31a159c91585";
        const LSB_RGB3: &str =
            "UInt8 4,3,3 e0388c62da0ea159f5239b7770c41cb246ee31856dd307afa854fc2a967ec915bd4be73f";
        const RGB1_16: &str = "UInt16 3,4,3 070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc030a11181f262d343b424950575e656c737a81888f969da4abb2b9c0c7ced5dce3eaf1f8";
        const RGB1: &str =
            "UInt8 3,4,3 070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc";
        const RGB3: &str =
            "UInt8 4,3,3 071c31465b70859aafc4d9ee0e23384d62778ca1b6cbe0f5152a3f54697e93a8bdd2e7fc";
        const INT16: &str = "Int16 4,3 070e151c232a31383f464d545b626970777e858c939aa1a8";
        const RGB1_I16: &str = "Int16 3,4,3 070e151c232a31383f464d545b626970777e858c939aa1a8afb6bdc4cbd2d9e0e7eef5fc030a11181f262d343b424950575e656c737a81888f969da4abb2b9c0c7ced5dce3eaf1f8";
        const TYPE_IFD8: u16 = 18;
        // An unknown tag, repeated to fill a directory past the 11 base tags.
        const UNKNOWN: (u16, u16, &[i64]) = (65000, TYPE_SHORT, &[0]);
        static TO_4096: [(u16, u16, &[i64]); 4085] = [UNKNOWN; 4085];
        static TO_4097: [(u16, u16, &[i64]); 4086] = [UNKNOWN; 4086];
        let s = TagFile::default();
        let rgb = TagFile { samples: 3, ..s };
        #[rustfmt::skip]
        let cases = [
            ("le_tt_w_short", TagFile { types: &[(TAG_IMAGE_WIDTH, TYPE_SHORT)], ..s }, Some(GRAY)),
            ("le_tt_h_short", TagFile { types: &[(TAG_IMAGE_LENGTH, TYPE_SHORT)], ..s }, Some(GRAY)),
            ("le_tt_rps_short", TagFile { types: &[(TAG_ROWS_PER_STRIP, TYPE_SHORT)], ..s }, Some(GRAY)),
            ("le_tt_offs_short3", TagFile { types: &[(TAG_STRIP_OFFSETS, TYPE_SHORT)], ..s }, Some(GRAY)),
            ("le_tt_counts_short3", TagFile { types: &[(TAG_STRIP_BYTE_COUNTS, TYPE_SHORT)], ..s }, Some(GRAY)),
            ("le_tt_both_short2", TagFile { height: 4, rows: 2, types: &[(TAG_STRIP_OFFSETS, TYPE_SHORT), (TAG_STRIP_BYTE_COUNTS, TYPE_SHORT)], ..s }, Some(GRAY_H4)),
            ("le_tt_both_short2_u16", TagFile { height: 4, rows: 2, bits: 16, types: &[(TAG_STRIP_OFFSETS, TYPE_SHORT), (TAG_STRIP_BYTE_COUNTS, TYPE_SHORT)], ..s }, Some(GRAY16_H4)),
            ("le_tt_counts_short1", TagFile { rows: 3, types: &[(TAG_STRIP_BYTE_COUNTS, TYPE_SHORT)], ..s }, Some(GRAY)),
            ("le_tt_offs_short1", TagFile { rows: 3, types: &[(TAG_STRIP_OFFSETS, TYPE_SHORT)], ..s }, Some(GRAY)),
            ("le_tt_bps_long", TagFile { bits: 16, types: &[(TAG_BITS_PER_SAMPLE, TYPE_LONG)], ..s }, Some(GRAY16)),
            ("le_tt_bps_long_rgb", TagFile { bits: 16, rows: 2, types: &[(TAG_BITS_PER_SAMPLE, TYPE_LONG)], ..rgb }, Some(RGB1_16)),
            ("le_tt_spp_long", TagFile { types: &[(TAG_SAMPLES_PER_PIXEL, TYPE_LONG)], ..rgb }, Some(RGB1)),
            ("le_tt_pm_long", TagFile { types: &[(TAG_PHOTOMETRIC, TYPE_LONG)], ..s }, Some(GRAY)),
            ("le_tt_pc_long", TagFile { separate: true, types: &[(TAG_PLANAR_CONFIG, TYPE_LONG)], ..rgb }, Some(RGB3)),
            ("le_tt_sf_long", TagFile { bits: 16, format: 2, types: &[(TAG_SAMPLE_FORMAT, TYPE_LONG)], ..s }, Some(INT16)),
            ("le_tt_comp_long", TagFile { types: &[(TAG_COMPRESSION, TYPE_LONG)], ..s }, Some(GRAY)),
            ("le_tt_pm_byte", TagFile { types: &[(TAG_PHOTOMETRIC, TYPE_BYTE)], ..s }, Some(GRAY)),
            ("le_tt_sf_sshort", TagFile { bits: 16, format: 2, types: &[(TAG_SAMPLE_FORMAT, TYPE_SSHORT)], ..s }, Some(INT16)),
            ("le_tt_w_slong", TagFile { types: &[(TAG_IMAGE_WIDTH, TYPE_SLONG)], ..s }, Some(GRAY)),
            ("le_tt_rps_byte", TagFile { types: &[(TAG_ROWS_PER_STRIP, TYPE_BYTE)], ..s }, Some(GRAY)),
            ("le_tt_bps_byte", TagFile { bits: 16, types: &[(TAG_BITS_PER_SAMPLE, TYPE_BYTE)], ..s }, Some(GRAY16)),
            ("w_sbyte", TagFile { types: &[(TAG_IMAGE_WIDTH, TYPE_SBYTE)], ..s }, Some(GRAY)),
            ("w_slong8", TagFile { types: &[(TAG_IMAGE_WIDTH, TYPE_SLONG8)], ..s }, Some(GRAY)),
            ("h_sshort", TagFile { types: &[(TAG_IMAGE_LENGTH, TYPE_SSHORT)], ..s }, Some(GRAY)),
            ("h_long8", TagFile { types: &[(TAG_IMAGE_LENGTH, TYPE_LONG8)], ..s }, Some(GRAY)),
            ("spp_sshort", TagFile { types: &[(TAG_SAMPLES_PER_PIXEL, TYPE_SSHORT)], ..rgb }, Some(RGB1)),
            ("pc_byte", TagFile { separate: true, types: &[(TAG_PLANAR_CONFIG, TYPE_BYTE)], ..rgb }, Some(RGB3)),
            ("offs_byte", TagFile { types: &[(TAG_STRIP_OFFSETS, TYPE_BYTE)], ..s }, Some(GRAY)),
            ("offs_long8", TagFile { types: &[(TAG_STRIP_OFFSETS, TYPE_LONG8)], ..s }, Some(GRAY)),
            ("offs_long8_max", TagFile { types: &[(TAG_STRIP_OFFSETS, TYPE_LONG8)], values: &[(TAG_STRIP_OFFSETS, &[8, 12, -1])], ..s }, None),
            ("counts_long8_max", TagFile { types: &[(TAG_STRIP_BYTE_COUNTS, TYPE_LONG8)], values: &[(TAG_STRIP_BYTE_COUNTS, &[4, 4, -1])], ..s }, None),
            ("counts_sbyte", TagFile { types: &[(TAG_STRIP_BYTE_COUNTS, TYPE_SBYTE)], ..s }, Some(GRAY)),
            ("counts_slong8", TagFile { types: &[(TAG_STRIP_BYTE_COUNTS, TYPE_SLONG8)], ..s }, Some(GRAY)),
            ("bps_sbyte_rgb", TagFile { types: &[(TAG_BITS_PER_SAMPLE, TYPE_SBYTE)], ..rgb }, Some(RGB1)),
            ("w_ascii", TagFile { types: &[(TAG_IMAGE_WIDTH, TYPE_ASCII)], ..s }, None),
            ("h_rational", TagFile { types: &[(TAG_IMAGE_LENGTH, TYPE_RATIONAL)], ..s }, None),
            ("bps_double", TagFile { types: &[(TAG_BITS_PER_SAMPLE, TYPE_DOUBLE)], ..s }, None),
            ("sf_float", TagFile { bits: 16, format: 2, types: &[(TAG_SAMPLE_FORMAT, TYPE_FLOAT)], ..s }, None),
            ("w_negative", TagFile { types: &[(TAG_IMAGE_WIDTH, TYPE_SLONG)], values: &[(TAG_IMAGE_WIDTH, &[-4])], ..s }, None),
            ("sf_negative", TagFile { bits: 16, types: &[(TAG_SAMPLE_FORMAT, TYPE_SSHORT)], values: &[(TAG_SAMPLE_FORMAT, &[-2])], ..s }, None),
            ("offs_negative", TagFile { types: &[(TAG_STRIP_OFFSETS, TYPE_SLONG)], values: &[(TAG_STRIP_OFFSETS, &[8, -12, 16])], ..s }, None),
            ("bps_over_short", TagFile { types: &[(TAG_BITS_PER_SAMPLE, TYPE_LONG)], values: &[(TAG_BITS_PER_SAMPLE, &[65544])], ..s }, None),
            ("pc_over_short", TagFile { types: &[(TAG_PLANAR_CONFIG, TYPE_LONG)], values: &[(TAG_PLANAR_CONFIG, &[65537])], ..s }, None),
            ("w_two", TagFile { values: &[(TAG_IMAGE_WIDTH, &[4, 4])], ..s }, None),
            ("spp_two", TagFile { values: &[(TAG_SAMPLES_PER_PIXEL, &[1, 1])], ..s }, None),
            ("spp0", TagFile { values: &[(TAG_SAMPLES_PER_PIXEL, &[0])], ..s }, None),
            ("bps_one_rgb", TagFile { values: &[(TAG_BITS_PER_SAMPLE, &[8])], ..rgb }, Some(RGB1)),
            ("bps_two_rgb", TagFile { values: &[(TAG_BITS_PER_SAMPLE, &[8, 8])], ..rgb }, None),
            ("bps_four_rgb", TagFile { values: &[(TAG_BITS_PER_SAMPLE, &[8, 8, 8, 16])], ..rgb }, Some(RGB1)),
            ("bps_mixed_rgb", TagFile { values: &[(TAG_BITS_PER_SAMPLE, &[8, 8, 16])], ..rgb }, None),
            ("sf_mixed_rgb", TagFile { values: &[(TAG_SAMPLE_FORMAT, &[1, 1, 2])], ..rgb }, None),
            ("sf_three_rgb", TagFile { values: &[(TAG_SAMPLE_FORMAT, &[1, 1, 1])], ..rgb }, Some(RGB1)),
            ("dup_pm", TagFile { extra: &[(TAG_PHOTOMETRIC, TYPE_SHORT, &[2])], ..s }, Some(GRAY)),
            ("dup_w", TagFile { extra: &[(TAG_IMAGE_WIDTH, TYPE_LONG, &[5])], ..s }, Some(GRAY)),
            ("dup_sf", TagFile { bits: 16, extra: &[(TAG_SAMPLE_FORMAT, TYPE_SHORT, &[2])], ..s }, Some(GRAY16)),
            ("comp_lzw", TagFile { values: &[(TAG_COMPRESSION, &[5])], ..s }, None),
            ("comp_packbits", TagFile { values: &[(TAG_COMPRESSION, &[32773])], ..s }, None),
            ("comp_unknown", TagFile { values: &[(TAG_COMPRESSION, &[12345])], ..s }, None),
            ("comp_byte", TagFile { types: &[(TAG_COMPRESSION, TYPE_BYTE)], ..s }, Some(GRAY)),
            ("comp_ascii", TagFile { types: &[(TAG_COMPRESSION, TYPE_ASCII)], ..s }, None),
            ("comp_negative", TagFile { types: &[(TAG_COMPRESSION, TYPE_SSHORT)], values: &[(TAG_COMPRESSION, &[-1])], ..s }, None),
            ("comp_two", TagFile { values: &[(TAG_COMPRESSION, &[1, 1])], ..s }, Some(GRAY)),
            ("comp_three_rgb", TagFile { values: &[(TAG_COMPRESSION, &[1, 1, 1])], ..rgb }, Some(RGB1)),
            ("comp_two_rgb", TagFile { values: &[(TAG_COMPRESSION, &[1, 1])], ..rgb }, None),
            ("comp_mixed_rgb", TagFile { values: &[(TAG_COMPRESSION, &[1, 1, 5])], ..rgb }, None),
            ("comp_lzw_rgb", TagFile { values: &[(TAG_COMPRESSION, &[5, 5, 5])], ..rgb }, None),
            ("sf0", TagFile { format: 0, ..s }, None),
            ("sf0_rgb", TagFile { values: &[(TAG_SAMPLE_FORMAT, &[0, 0, 0])], ..rgb }, None),
            ("sf4", TagFile { format: 4, ..s }, None),
            ("sf6", TagFile { format: 6, ..s }, None),
            ("sf7", TagFile { format: 7, ..s }, None),
            ("pc0", TagFile { values: &[(TAG_PLANAR_CONFIG, &[0])], ..s }, None),
            ("pc3", TagFile { values: &[(TAG_PLANAR_CONFIG, &[3])], ..s }, None),
            ("pc3_rgb", TagFile { values: &[(TAG_PLANAR_CONFIG, &[3])], ..rgb }, None),
            ("rps0", TagFile { values: &[(TAG_ROWS_PER_STRIP, &[0])], ..s }, None),
            ("rps_ascii", TagFile { types: &[(TAG_ROWS_PER_STRIP, TYPE_ASCII)], ..s }, None),
            ("rps_two", TagFile { values: &[(TAG_ROWS_PER_STRIP, &[1, 1])], ..s }, None),
            ("rps_over_long", TagFile { types: &[(TAG_ROWS_PER_STRIP, TYPE_LONG8)], values: &[(TAG_ROWS_PER_STRIP, &[1 << 32])], ..s }, None),
            ("rps_wrap_edge", TagFile { rows: 3, values: &[(TAG_ROWS_PER_STRIP, &[0xffff_fffc])], ..s }, Some(GRAY)),
            ("rps_wraps", TagFile { rows: 3, values: &[(TAG_ROWS_PER_STRIP, &[0xffff_fffd])], ..s }, None),
            ("rps_max", TagFile { rows: 3, values: &[(TAG_ROWS_PER_STRIP, &[0xffff_ffff])], ..s }, Some(GRAY)),
            ("height_wraps", TagFile { values: &[(TAG_IMAGE_LENGTH, &[0xffff_ffff])], ..s }, None),
            ("planes_wrap", TagFile { values: &[(TAG_IMAGE_LENGTH, &[0x5555_5556])], separate: true, ..rgb }, None),
            ("depth_one", TagFile { extra: &[(TAG_IMAGE_DEPTH, TYPE_LONG, &[1])], ..s }, Some(GRAY)),
            ("depth_ascii", TagFile { extra: &[(TAG_IMAGE_DEPTH, TYPE_ASCII, &[1])], ..s }, None),
            ("depth_two", TagFile { extra: &[(TAG_IMAGE_DEPTH, TYPE_LONG, &[1, 1])], ..s }, None),
            ("tdepth0", TagFile { extra: &[(TAG_TILE_DEPTH, TYPE_LONG, &[0])], ..s }, None),
            ("tdepth_one", TagFile { extra: &[(TAG_TILE_DEPTH, TYPE_LONG, &[1])], ..s }, Some(GRAY)),
            ("tdepth_ascii", TagFile { extra: &[(TAG_TILE_DEPTH, TYPE_ASCII, &[1])], ..s }, None),
            ("tw_ascii", TagFile { extra: &[(TAG_TILE_WIDTH, TYPE_ASCII, &[16])], ..s }, None),
            ("tw_negative", TagFile { extra: &[(TAG_TILE_WIDTH, TYPE_SLONG, &[-16])], ..s }, None),
            ("tl_two", TagFile { extra: &[(TAG_TILE_LENGTH, TYPE_LONG, &[16, 16])], ..s }, None),
            ("min_one", TagFile { extra: &[(TAG_MIN_SAMPLE_VALUE, TYPE_SHORT, &[0])], ..s }, Some(GRAY)),
            ("min_ascii", TagFile { extra: &[(TAG_MIN_SAMPLE_VALUE, TYPE_ASCII, &[0])], ..s }, None),
            ("max_over_short", TagFile { extra: &[(TAG_MAX_SAMPLE_VALUE, TYPE_LONG, &[65536])], ..s }, None),
            ("max_three_rgb", TagFile { extra: &[(TAG_MAX_SAMPLE_VALUE, TYPE_SHORT, &[255, 255, 255])], ..rgb }, Some(RGB1)),
            ("max_mixed_rgb", TagFile { extra: &[(TAG_MAX_SAMPLE_VALUE, TYPE_SHORT, &[255, 255, 0])], ..rgb }, None),
            ("dt_uint", TagFile { extra: &[(TAG_DATA_TYPE, TYPE_SHORT, &[2])], ..s }, Some(GRAY)),
            ("dt4", TagFile { extra: &[(TAG_DATA_TYPE, TYPE_SHORT, &[4])], ..s }, None),
            ("dt_ascii", TagFile { extra: &[(TAG_DATA_TYPE, TYPE_ASCII, &[2])], ..s }, None),
            ("dt_mixed_rgb", TagFile { extra: &[(TAG_DATA_TYPE, TYPE_SHORT, &[2, 2, 1])], ..rgb }, None),
            ("smin_double", TagFile { extra: &[(TAG_SMIN_SAMPLE_VALUE, TYPE_DOUBLE, &[0])], ..s }, Some(GRAY)),
            ("smin_rational", TagFile { extra: &[(TAG_SMIN_SAMPLE_VALUE, TYPE_RATIONAL, &[1])], ..s }, Some(GRAY)),
            ("smin_negative", TagFile { extra: &[(TAG_SMIN_SAMPLE_VALUE, TYPE_SSHORT, &[-1])], ..s }, Some(GRAY)),
            ("smin_two", TagFile { extra: &[(TAG_SMIN_SAMPLE_VALUE, TYPE_DOUBLE, &[0, 0])], ..s }, None),
            ("smin_ascii", TagFile { extra: &[(TAG_SMIN_SAMPLE_VALUE, TYPE_ASCII, &[0])], ..s }, None),
            ("smax_one_rgb", TagFile { extra: &[(TAG_SMAX_SAMPLE_VALUE, TYPE_SHORT, &[255])], ..rgb }, None),
            ("smax_three_rgb", TagFile { extra: &[(TAG_SMAX_SAMPLE_VALUE, TYPE_FLOAT, &[0, 0, 0])], ..rgb }, Some(RGB1)),
            ("extra_empty", TagFile { extra: &[(TAG_EXTRA_SAMPLES, TYPE_SHORT, &[])], ..s }, Some(GRAY)),
            ("extra_one", TagFile { extra: &[(TAG_EXTRA_SAMPLES, TYPE_SHORT, &[0])], ..s }, Some(GRAY)),
            ("extra_two", TagFile { extra: &[(TAG_EXTRA_SAMPLES, TYPE_SHORT, &[0, 0])], ..s }, None),
            ("extra3", TagFile { extra: &[(TAG_EXTRA_SAMPLES, TYPE_SHORT, &[3])], ..s }, None),
            ("extra999", TagFile { extra: &[(TAG_EXTRA_SAMPLES, TYPE_SHORT, &[999])], ..s }, Some(GRAY)),
            ("extra_ascii", TagFile { extra: &[(TAG_EXTRA_SAMPLES, TYPE_ASCII, &[0])], ..s }, None),
            ("extra_one_rgb", TagFile { extra: &[(TAG_EXTRA_SAMPLES, TYPE_SHORT, &[2])], ..rgb }, Some(RGB1)),
            ("toffs_ascii", TagFile { extra: &[(TAG_TILE_OFFSETS, TYPE_ASCII, &[8])], ..s }, None),
            ("tcounts_negative", TagFile { extra: &[(TAG_TILE_BYTE_COUNTS, TYPE_SSHORT, &[-1])], ..s }, None),
            ("tiled_w", TagFile { extra: &[(TAG_TILE_WIDTH, TYPE_LONG, &[16])], ..s }, None),
            ("tiled_l", TagFile { extra: &[(TAG_TILE_LENGTH, TYPE_LONG, &[16])], ..s }, None),
            ("tiled_wl", TagFile { extra: &[(TAG_TILE_WIDTH, TYPE_LONG, &[16]), (TAG_TILE_LENGTH, TYPE_LONG, &[16])], ..s }, None),
            ("tiled_w5", TagFile { extra: &[(TAG_TILE_WIDTH, TYPE_LONG, &[5])], ..s }, None),
            ("toffs_shift", TagFile { extra: &[(TAG_TILE_OFFSETS, TYPE_LONG, &[9, 13, 17])], ..s }, Some("UInt8 4,3 0e151c232a31383f464d54ee")),
            ("toffs_one", TagFile { rows: 3, extra: &[(TAG_TILE_OFFSETS, TYPE_LONG, &[10])], ..s }, Some("UInt8 4,3 151c232a31383f464d54eeee")),
            ("toffs_only", TagFile { omit: &[TAG_STRIP_OFFSETS], extra: &[(TAG_TILE_OFFSETS, TYPE_LONG, &[8, 12, 16])], ..s }, Some(GRAY)),
            ("toffs_first", TagFile { lead: &[(TAG_TILE_OFFSETS, TYPE_LONG, &[9, 13, 17])], ..s }, Some(GRAY)),
            ("tcounts_fix", TagFile { values: &[(TAG_STRIP_BYTE_COUNTS, &[4, 4, 2])], extra: &[(TAG_TILE_BYTE_COUNTS, TYPE_LONG, &[4, 4, 4])], ..s }, Some(GRAY)),
            ("palette", TagFile { values: &[(TAG_PHOTOMETRIC, &[3])], ..s }, Some(GRAY)),
            ("palette_rgb", TagFile { values: &[(TAG_PHOTOMETRIC, &[3])], ..rgb }, Some(RGB1)),
            ("palette_u16", TagFile { bits: 16, values: &[(TAG_PHOTOMETRIC, &[3])], ..s }, Some(GRAY16)),
            ("palette_rgb3", TagFile { separate: true, values: &[(TAG_PHOTOMETRIC, &[3])], ..rgb }, Some(RGB3)),
            ("palette_bits4", TagFile { bits: 4, values: &[(TAG_PHOTOMETRIC, &[3])], ..s }, None),
            ("palette_cmap", TagFile { values: &[(TAG_PHOTOMETRIC, &[3])], extra: &[(TAG_COLOR_MAP, TYPE_SHORT, &[0; 768])], ..s }, None),
            ("palette_cmap_short", TagFile { values: &[(TAG_PHOTOMETRIC, &[3])], extra: &[(TAG_COLOR_MAP, TYPE_SHORT, &[0; 3])], ..s }, Some(GRAY)),
            ("palette_cmap_ascii", TagFile { values: &[(TAG_PHOTOMETRIC, &[3])], extra: &[(TAG_COLOR_MAP, TYPE_ASCII, &[0; 768])], ..s }, Some(GRAY)),
            ("palette_cmap_over", TagFile { values: &[(TAG_PHOTOMETRIC, &[3])], extra: &[(TAG_COLOR_MAP, TYPE_LONG, &[65536; 768])], ..s }, Some(GRAY)),
            ("palette_cmap_first", TagFile { values: &[(TAG_PHOTOMETRIC, &[3])], lead: &[(TAG_COLOR_MAP, TYPE_SHORT, &[0; 768])], ..s }, Some(GRAY)),
            ("dt_int16", TagFile { bits: 16, extra: &[(TAG_DATA_TYPE, TYPE_SHORT, &[1])], ..s }, Some(INT16)),
            ("dt_void", TagFile { extra: &[(TAG_DATA_TYPE, TYPE_SHORT, &[0])], ..s }, None),
            ("dt_uint_over_int", TagFile { bits: 16, format: 2, extra: &[(TAG_DATA_TYPE, TYPE_SHORT, &[2])], ..s }, Some(GRAY16)),
            ("dt_int_rgb", TagFile { bits: 16, rows: 2, extra: &[(TAG_DATA_TYPE, TYPE_SHORT, &[1, 1, 1])], ..rgb }, Some(RGB1_I16)),
            ("dt_first", TagFile { bits: 16, lead: &[(TAG_DATA_TYPE, TYPE_SHORT, &[1])], ..s }, Some(GRAY16)),
            ("tcounts_only", TagFile { omit: &[TAG_STRIP_BYTE_COUNTS], extra: &[(TAG_TILE_BYTE_COUNTS, TYPE_LONG, &[4, 4, 4])], ..s }, Some(GRAY)),
            ("big_gray", TagFile { big: true, ..s }, Some(GRAY)),
            ("big_rgb", TagFile { big: true, ..rgb }, Some(RGB1)),
            ("big_rgb3", TagFile { big: true, separate: true, ..rgb }, Some(RGB3)),
            ("big_u16", TagFile { big: true, bits: 16, ..s }, Some(GRAY16)),
            ("big_int16", TagFile { big: true, bits: 16, format: 2, ..s }, Some(INT16)),
            ("big_rows2", TagFile { big: true, height: 4, rows: 2, ..s }, Some(GRAY_H4)),
            ("big_offs_short3", TagFile { big: true, types: &[(TAG_STRIP_OFFSETS, TYPE_SHORT)], ..s }, Some(GRAY)),
            ("big_offs_long8", TagFile { big: true, types: &[(TAG_STRIP_OFFSETS, TYPE_LONG8), (TAG_STRIP_BYTE_COUNTS, TYPE_LONG8)], ..s }, Some(GRAY)),
            ("big_one_strip_long8", TagFile { big: true, rows: 3, types: &[(TAG_STRIP_OFFSETS, TYPE_LONG8), (TAG_STRIP_BYTE_COUNTS, TYPE_LONG8)], ..s }, Some(GRAY)),
            ("big_offs_ifd8", TagFile { big: true, types: &[(TAG_STRIP_OFFSETS, TYPE_IFD8)], ..s }, None),
            ("be_big_gray", TagFile { big: true, big_endian: true, ..s }, Some(GRAY)),
            ("be_big_u16", TagFile { big: true, big_endian: true, bits: 16, ..s }, Some(BE_GRAY16)),
            ("be_big_rows2", TagFile { big: true, big_endian: true, height: 4, rows: 2, ..s }, Some(GRAY_H4)),
            ("be_big_offs_long8", TagFile { big: true, big_endian: true, types: &[(TAG_STRIP_OFFSETS, TYPE_LONG8), (TAG_STRIP_BYTE_COUNTS, TYPE_LONG8)], ..s }, Some(GRAY)),
            ("be_big_offs_short3", TagFile { big: true, big_endian: true, types: &[(TAG_STRIP_OFFSETS, TYPE_SHORT)], ..s }, Some(GRAY)),
            ("be_big_ifd_hi", TagFile { big: true, big_endian: true, patch: &[(8, 1)], ..s }, None),
            ("be_u16", TagFile { big_endian: true, bits: 16, ..s }, Some(BE_GRAY16)),
            ("fill_lsb", TagFile { extra: &[(TAG_FILL_ORDER, TYPE_SHORT, &[2])], ..s }, Some(LSB_GRAY)),
            ("fill_lsb_u16", TagFile { bits: 16, extra: &[(TAG_FILL_ORDER, TYPE_SHORT, &[2])], ..s }, Some(LSB_GRAY16)),
            ("be_fill_lsb_u16", TagFile { big_endian: true, bits: 16, extra: &[(TAG_FILL_ORDER, TYPE_SHORT, &[2])], ..s }, Some(LSB_BE_GRAY16)),
            ("big_fill_lsb", TagFile { big: true, extra: &[(TAG_FILL_ORDER, TYPE_SHORT, &[2])], ..s }, Some(LSB_GRAY)),
            ("fill_lsb_rgb3", TagFile { separate: true, extra: &[(TAG_FILL_ORDER, TYPE_SHORT, &[2])], ..rgb }, Some(LSB_RGB3)),
            ("fill_lsb_byte", TagFile { extra: &[(TAG_FILL_ORDER, TYPE_BYTE, &[2])], ..s }, Some(LSB_GRAY)),
            ("fill_lsb_long8", TagFile { extra: &[(TAG_FILL_ORDER, TYPE_LONG8, &[2])], ..s }, Some(LSB_GRAY)),
            ("fill_msb", TagFile { extra: &[(TAG_FILL_ORDER, TYPE_SHORT, &[1])], ..s }, Some(GRAY)),
            ("fill_3", TagFile { extra: &[(TAG_FILL_ORDER, TYPE_SHORT, &[3])], ..s }, Some(GRAY)),
            ("fill_two", TagFile { extra: &[(TAG_FILL_ORDER, TYPE_SHORT, &[2, 2])], ..s }, Some(GRAY)),
            ("fill_ascii", TagFile { extra: &[(TAG_FILL_ORDER, TYPE_ASCII, &[2])], ..s }, Some(GRAY)),
            ("fill_negative", TagFile { extra: &[(TAG_FILL_ORDER, TYPE_SSHORT, &[-2])], ..s }, Some(GRAY)),
            ("fill_over_short", TagFile { extra: &[(TAG_FILL_ORDER, TYPE_LONG, &[65538])], ..s }, Some(GRAY)),
            ("big_smin_double", TagFile { big: true, extra: &[(TAG_SMIN_SAMPLE_VALUE, TYPE_DOUBLE, &[0])], ..s }, Some(GRAY)),
            ("big_version44", TagFile { big: true, patch: &[(2, 44)], ..s }, None),
            ("big_offsize4", TagFile { big: true, patch: &[(4, 4)], ..s }, None),
            ("big_unused", TagFile { big: true, patch: &[(6, 1)], ..s }, None),
            // big_gray's IFD is at 68, its entry n at 76 + 20n.
            ("big_ifd_hi", TagFile { big: true, patch: &[(12, 1)], ..s }, None),
            ("big_w_count_hi", TagFile { big: true, patch: &[(84, 1)], ..s }, None),
            ("big_offs_hi", TagFile { big: true, patch: &[(192, 1)], ..s }, None),
            ("dir_no_next", TagFile { cut: 4, ..s }, Some(GRAY)),
            ("dir_cut", TagFile { extra: &[UNKNOWN], cut: 5, ..s }, None),
            ("dir_4096", TagFile { extra: &TO_4096, ..s }, Some(GRAY)),
            ("dir_4097", TagFile { extra: &TO_4097, ..s }, None),
            ("big_dir_no_next", TagFile { big: true, cut: 8, ..s }, Some(GRAY)),
            ("big_dir_cut", TagFile { big: true, extra: &[UNKNOWN], cut: 9, ..s }, None),
            ("big_dir_4096", TagFile { big: true, extra: &TO_4096, ..s }, Some(GRAY)),
            ("big_dir_4097", TagFile { big: true, extra: &TO_4097, ..s }, None),
        ];
        let wrong: Vec<_> = cases
            .iter()
            .filter_map(|(name, file, c): &(_, _, Option<&str>)| {
                let read = decode(&file.file(), NDAttributeList::new(), &NDArrayPool::new(0))
                    .map(|a| c_read(&a));
                (read.as_deref().ok() != *c).then(|| format!("{name}: {read:?}"))
            })
            .collect();
        assert!(wrong.is_empty(), "{wrong:#?}");
    }

    /// C sizes its strip tables to the strip count before it reads a strip,
    /// and crashes on a header of 2^32 - 2 one-row strips; the tables here
    /// hold the file's entries, and no pixel is allocated for a strip the
    /// file does not have, in a pool with no limit of its own.
    #[test]
    fn a_header_allocates_nothing_its_strips_do_not_fill() {
        let s = TagFile::default();
        let file = |values, bits| TagFile { values, bits, ..s }.file();
        let pool = NDArrayPool::new(0);
        for (name, file) in [
            (
                "one-row strips",
                file(&[(TAG_IMAGE_LENGTH, &[0xffff_fffe])], 8),
            ),
            (
                "one strip",
                file(
                    &[
                        (TAG_IMAGE_LENGTH, &[0x7fff_ffff]),
                        (TAG_ROWS_PER_STRIP, &[0x7fff_ffff]),
                    ],
                    8,
                ),
            ),
            // 2^31 x 2^30 x 8 bytes, which wrap to none.
            (
                "2^64 bytes",
                file(
                    &[
                        (TAG_IMAGE_WIDTH, &[1 << 31]),
                        (TAG_IMAGE_LENGTH, &[1 << 30]),
                        (TAG_ROWS_PER_STRIP, &[1 << 30]),
                    ],
                    64,
                ),
            ),
        ] {
            assert!(
                decode(&file, NDAttributeList::new(), &pool).is_err(),
                "{name}"
            );
            assert_eq!(
                (pool.num_alloc_buffers(), pool.allocated_bytes()),
                (0, 0),
                "{name}"
            );
        }
        let read = decode(&file(&[], 8), NDAttributeList::new(), &pool).unwrap();
        assert_eq!(read.data().len(), 12);
    }
}
