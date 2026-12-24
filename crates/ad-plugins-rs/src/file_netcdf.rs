use asyn_rs::port::InterfaceMask;
use std::borrow::Cow;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttributeList};
use ad_core_rs::error::{ADError, ADResult};
use ad_core_rs::ndarray::{NDArray, NDDataBuffer, NDDataType};
use ad_core_rs::ndarray_pool::NDArrayPool;
use ad_core_rs::plugin::file_base::{FileAttributes, NDFileOpenMode, NDFileWriter};
use ad_core_rs::plugin::file_controller::{FileControl, FileEnd, FilePluginController};
use ad_core_rs::plugin::runtime::{NDPluginProcess, PluginAttributes, PluginPool, ProcessResult};

use parking_lot::Mutex;
use rust_hdf5::format::messages::datatype::DatatypeMessage;
use rust_hdf5::{H5Dataset, H5File};

const VAR_NAME: &str = "array_data";
/// The frame axis. netCDF-3 named this dimension `numArrays` and made it
/// NC_UNLIMITED for a multi-array file; here it is the leading axis of every
/// dataset and the name of its dimension scale.
const DIM_UNLIMITED: &str = "numArrays";
/// File-format version written as the NDNetCDFFileVersion global attribute so
/// readers can gate on format changes (C NDFileNetCDF.h:19 `#define
/// NDNetCDFFileVersion 3.1`).
const ND_NETCDF_FILE_VERSION: f64 = 3.1;
/// Provenance, in the `version=2,<library>=<version>` form libnetcdf writes.
/// netCDF-4 is an HDF5 container, and this attribute is how a reader learns
/// which library produced the file.
///
/// Both versions are derived — ours from cargo, the HDF5 half from the
/// manifest pin by `build.rs` — because a literal here drifts silently: it
/// still said `0.6` once the pin moved to 0.7.2, so every file named a
/// library that had not written it.
const NC_PROPERTIES: &str = concat!(
    "version=2,ad-plugins-rs=",
    env!("CARGO_PKG_VERSION"),
    ",rust-hdf5=",
    env!("RUST_HDF5_PIN")
);
/// The `NAME` a dimension scale carries when it is a dimension only and not a
/// coordinate variable. netcdf-c writes this exact text, the length
/// right-aligned in ten columns (nc4hdf5.c `dimscale_wo_var`), and reads it
/// back to tell a pure dimension from a coordinate variable.
const DIM_WITHOUT_VARIABLE: &str = "This is a netCDF dimension but not a netCDF variable.";
/// C `MAX_ATTRIBUTE_STRING_SIZE`, the length of the `attrStringSize`
/// dimension every string attribute's variable has after `numArrays`.
const ATTR_STRING_SIZE: usize = 256;
/// C's global attribute holding the `NDDataType` ordinal (NDFileNetCDF.cpp:92).
const DTYPE_ATTR: &str = "dataType";

/// netCDF-4's NC_CHAR element: a one-byte null-terminated ASCII string, as
/// netcdf-c writes a `char` variable.
#[derive(Clone, Copy)]
#[repr(transparent)]
struct NcChar(u8);

// SAFETY: one byte, initialized, any value valid.
unsafe impl rust_hdf5::types::H5Type for NcChar {
    fn hdf5_type() -> DatatypeMessage {
        DatatypeMessage::fixed_string(1)
    }

    fn element_size() -> usize {
        1
    }
}

/// The text attributes C writes per NDAttribute, `Attr_<name>_<suffix>`
/// (NDFileNetCDF.cpp:263-280).
const ATTR_TEXT_SUFFIXES: [&str; 4] = ["DataType", "Description", "Source", "SourceType"];

/// C's ERR line for what libnetcdf refuses while C defines the file
/// (NDFileNetCDF.cpp:26-29).
fn define_refused(error: &str, what: &str) -> ADError {
    ADError::Reported {
        lines: vec![format!("NDFileNetCDF:openFile error={error}\n")],
        message: format!("{error}: {what}"),
        cause: None,
    }
}

/// C defines each frame axis as a dimension (:123-127), and netcdf-c takes a
/// size of 0 as NC_UNLIMITED, which a classic file holds once and first: a
/// second fails `nc_def_dim`, and a lone one behind numArrays the
/// `array_data` define (:202-204). Here that is before the file is made.
fn check_dims(array: &NDArray, multiple: bool) -> ADResult<()> {
    let empty = array.dims.iter().filter(|d| d.size == 0).count();
    let error = match (empty, multiple) {
        (0, _) => return Ok(()),
        (1, false) => "NetCDF: NC_UNLIMITED in the wrong index",
        _ => "NetCDF: NC_UNLIMITED size already in use",
    };
    Err(define_refused(error, "a frame axis of size 0"))
}

/// netcdf-c's NC_check_name (dstring.c:167-220): the error text of a name
/// `nc_put_att_text` or `nc_def_var` refuses, if it does.
fn nc_name_error(name: &[u8]) -> Option<&'static str> {
    const BAD: &str = "NetCDF: Name contains illegal characters";
    const NC_MAX_NAME: usize = 256;
    let Ok(name) = std::str::from_utf8(name) else {
        return Some(BAD);
    };
    let mut chars = name.char_indices();
    let Some((_, first)) = chars.next() else {
        return Some(BAD);
    };
    if name.contains('/') || first.is_ascii() && !(first.is_ascii_alphanumeric() || first == '_') {
        return Some(BAD);
    }
    for (at, c) in chars {
        if c.is_ascii_control() {
            return Some(BAD);
        }
        if at + c.len_utf8() > NC_MAX_NAME {
            return Some("NetCDF: NC_MAX_NAME exceeded");
        }
    }
    name.ends_with(' ').then_some(BAD)
}

/// C fails its open on the first name libnetcdf refuses, in its order: per
/// attribute, its text attributes, then its variable (:212-326), each cut to
/// 255 bytes in its buffer (:55), so C never meets NC_MAX_NAME. Here that is
/// before the file is made, where C leaves a partial file. The cut, which
/// makes two names that agree that far collide, is not copied: a whole name
/// libnetcdf would refuse is refused after C's checks.
fn check_attr_names(attrs: &FileAttributes) -> ADResult<()> {
    let names: Vec<String> = attrs
        .iter()
        .flat_map(|attr| {
            ATTR_TEXT_SUFFIXES
                .iter()
                .map(move |suffix| format!("Attr_{}_{suffix}", attr.name))
                .chain([format!("Attr_{}", attr.name)])
        })
        .collect();
    let as_c_forms = names.iter().map(|name| {
        (
            name,
            &name.as_bytes()[..name.len().min(ATTR_STRING_SIZE - 1)],
        )
    });
    let whole = names.iter().map(|name| (name, name.as_bytes()));
    for (name, bytes) in as_c_forms.chain(whole) {
        if let Some(error) = nc_name_error(bytes) {
            return Err(define_refused(error, name));
        }
    }
    Ok(())
}

/// C `nc_put_att_text` of a global attribute: netcdf-c writes a scalar
/// fixed-length string as long as the text.
fn put_att_text(file: &H5File, name: &str, text: &str) -> ADResult<()> {
    // netcdf-c gives empty text the NULL dataspace, length 0; rust-hdf5
    // writes no NULL-dataspace attribute, so here it is one NUL, length 1.
    let bytes = if text.is_empty() {
        vec![0]
    } else {
        text.as_bytes().to_vec()
    };
    file.set_attr_typed(
        name,
        DatatypeMessage::fixed_string(bytes.len() as u32),
        bytes,
    )
    .map_err(map_h5)
}

/// Map an `NDAttrSource` to the C++ `sourceTypeString_` label
/// (NDAttribute.cpp:48-67), written by `getSourceInfo()`.
fn attr_source_type_string(src: &NDAttrSource) -> &'static str {
    match src {
        NDAttrSource::Driver => "NDAttrSourceDriver",
        NDAttrSource::EpicsPV(_) => "NDAttrSourceEPICSPV",
        NDAttrSource::Param { .. } => "NDAttrSourceParam",
        NDAttrSource::Function(_) => "NDAttrSourceFunct",
        NDAttrSource::Constant(_) => "NDAttrSourceConst",
        NDAttrSource::Undefined => "Undefined",
    }
}

/// C++ `dataTypeString` for an NDAttribute value (NDFileNetCDF.cpp:213-258).
fn attr_data_type_string(value: &NDAttrValue) -> &'static str {
    match value {
        NDAttrValue::Int8(_) => "Int8",
        NDAttrValue::UInt8(_) => "UInt8",
        NDAttrValue::Int16(_) => "Int16",
        NDAttrValue::UInt16(_) => "UInt16",
        NDAttrValue::Int32(_) => "Int32",
        NDAttrValue::UInt32(_) => "UInt32",
        NDAttrValue::Int64(_) => "Int64",
        NDAttrValue::UInt64(_) => "UInt64",
        NDAttrValue::Float32(_) => "Float32",
        NDAttrValue::Float64(_) => "Float64",
        NDAttrValue::String(_) => "String",
        NDAttrValue::Undefined => "Undefined",
    }
}

/// netCDF-4 file writer.
///
/// netCDF-4 is an HDF5 container, so the file is written through `rust-hdf5`
/// rather than a netCDF library: `array_data` and the per-array metadata are
/// HDF5 datasets, the netCDF global attributes are root-group attributes, and
/// each dimension gets an HDF5 dimension scale.
///
/// The file follows C's define/write split: `open_file` creates the file, its
/// global attributes, dimensions and variables (NDFileNetCDF.cpp:58-327), and
/// each `write_file` appends one record along `numArrays` (:335-487), so a
/// frame is on disk when `write_file` returns and no frame is held.
pub struct NetcdfWriter {
    current_path: Option<PathBuf>,
    open: Option<OpenFile>,
    /// C `pFileAttributes` (NDFileNetCDF.cpp:72, :362): the writer's own
    /// attribute list, sticky for the life of the file.
    file_attributes: FileAttributes,
    /// The plugin's own set, C `getAttributes` in `openFile`/`writeFile`.
    plugin_attributes: NDAttributeList,
}

/// The variables C defines in `openFile`, held from open to close.
struct OpenFile {
    file: H5File,
    frame_scale: H5Dataset,
    array_data: H5Dataset,
    /// The element type and array dimensions `array_data` was defined with;
    /// a frame that differs cannot be a record of this variable.
    data_type: NDDataType,
    frame_dims: Vec<usize>,
    /// uniqueId, timeStamp, epicsTSSec, epicsTSNsec (C :183-199).
    unique_id: H5Dataset,
    time_stamp: H5Dataset,
    epics_ts_sec: H5Dataset,
    epics_ts_nsec: H5Dataset,
    /// One `Attr_<name>` variable per entry of `pFileAttributes` at open, in
    /// list order, typed by the value it had then. Record `n` is written from
    /// the first `attrs.len()` entries of the sticky list, which only grows
    /// and never re-orders (C's comment at :418 requires the set not change).
    attrs: Vec<(H5Dataset, NDAttrValue)>,
    records: u64,
    refused: RefusedRecord,
}

impl NetcdfWriter {
    pub fn new() -> Self {
        Self {
            current_path: None,
            open: None,
            file_attributes: FileAttributes::default(),
            plugin_attributes: NDAttributeList::new(),
        }
    }

    /// Close a file nobody closed.
    fn abandon_file(&mut self) {
        if let Err(e) = self.close_file() {
            epics_base_rs::stderr_println!("NDFileNetCDF: closing the file failed: {e}");
        }
    }
}

impl Drop for NetcdfWriter {
    fn drop(&mut self) {
        self.abandon_file();
    }
}

fn map_h5(e: rust_hdf5::Hdf5Error) -> ADError {
    ADError::UnsupportedConversion(format!("netCDF-4 write error: {e}"))
}

/// The `NAME` netcdf-c gives the scale of a dimension of length `len`.
fn dim_scale_name(len: u64) -> String {
    format!("{DIM_WITHOUT_VARIABLE}{len:10}")
}

/// Create one fixed dimension scale: a rank-1 dataset of `len` whose values
/// are never written, which is what a netCDF dimension with no coordinate
/// variable is. `set_scale` writes the `CLASS`/`NAME` pair in the fixed-length
/// form `H5DSis_scale` requires, and the returned handle is what the data
/// variables attach to.
fn create_dim_scale(file: &H5File, name: &str, len: u64) -> ADResult<H5Dataset> {
    let ds = file
        .new_dataset::<f32>()
        .shape(&[len][..])
        .create(name)
        .map_err(map_h5)?;
    ds.set_scale(Some(&dim_scale_name(len))).map_err(map_h5)?;
    Ok(ds)
}

/// Create a variable whose leading axis is `numArrays`, empty until the first
/// record. That axis is chunked one record deep, the chunk [`write_record`]
/// writes; it is unlimited for a multi-array file and fixed at 1 otherwise
/// (C :117-119), the netCDF-4 spelling of NC_UNLIMITED being an HDF5 axis
/// with no maximum.
fn create_record_var<T: rust_hdf5::types::H5Type>(
    file: &H5File,
    name: &str,
    record_dims: &[u64],
    multiple: bool,
) -> ADResult<H5Dataset> {
    let mut shape = vec![0];
    shape.extend_from_slice(record_dims);
    let mut chunk = vec![1];
    chunk.extend(record_dims.iter().map(|&d| d.max(1)));
    let mut max_shape = vec![if multiple { None } else { Some(1) }];
    max_shape.extend(record_dims.iter().map(|&d| Some(d)));
    file.new_dataset::<T>()
        .shape(&shape[..])
        .chunk(&chunk[..])
        .max_shape(&max_shape[..])
        .create(name)
        .map_err(map_h5)
}

/// Create the `Attr_<name>` variable for an attribute, typed as its value is
/// (C NDFileNetCDF.cpp:312-321); text is a `char` variable over
/// `attrStringSize`.
fn create_attr_var(
    file: &H5File,
    name: &str,
    value: &NDAttrValue,
    multiple: bool,
) -> ADResult<H5Dataset> {
    let create = match value {
        NDAttrValue::Int8(_) => create_record_var::<i8>,
        NDAttrValue::UInt8(_) => create_record_var::<u8>,
        NDAttrValue::Int16(_) => create_record_var::<i16>,
        NDAttrValue::UInt16(_) => create_record_var::<u16>,
        NDAttrValue::Int32(_) => create_record_var::<i32>,
        NDAttrValue::UInt32(_) => create_record_var::<u32>,
        NDAttrValue::Int64(_) => create_record_var::<i64>,
        NDAttrValue::UInt64(_) => create_record_var::<u64>,
        NDAttrValue::Float32(_) => create_record_var::<f32>,
        NDAttrValue::Float64(_) => create_record_var::<f64>,
        NDAttrValue::String(_) => {
            return create_record_var::<NcChar>(file, name, &[ATTR_STRING_SIZE as u64], multiple);
        }
        // C defines an undefined attribute as NC_BYTE (:305-306).
        NDAttrValue::Undefined => create_record_var::<i8>,
    };
    create(file, name, &[], multiple)
}

/// Write a variable's record `record` from its little-endian elements. They
/// are in the file on return, not in a chunk cache whose write fails a later
/// frame, and writing the same record again replaces them.
fn write_record(ds: &H5Dataset, record: u64, stored: &[u8]) -> rust_hdf5::Result<()> {
    let mut extent = ds.shape()?;
    let mut chunk = vec![0; extent.len()];
    chunk[0] = record;
    ds.write_chunk_at(&chunk, stored)?;
    // Only an unlimited axis grows with the chunk.
    extent[0] = record + 1;
    ds.extend(&extent)
}

/// The variable whose record a full disk refused last, and a dataset that
/// size. `rust-hdf5` gives a chunk whose write is refused new room at every
/// try, so each frame of a run would add its record to the file. A contiguous
/// dataset keeps its room: the run is tried there, and the first write that
/// succeeds frees that room for the chunk.
#[derive(Default)]
struct RefusedRecord(Option<(String, H5Dataset)>);

impl RefusedRecord {
    const NAME: &str = "refused";

    /// [`write_record`], at the cost of one record's room for a run of
    /// refused ones.
    fn write_record(
        &mut self,
        file: &H5File,
        ds: &H5Dataset,
        record: u64,
        stored: &[u8],
    ) -> ADResult<()> {
        if let Some((_, room)) = self.0.as_ref().filter(|(of, _)| of == ds.name()) {
            room.write_raw_bytes(stored).map_err(map_h5)?;
            self.release(file)?;
        }
        let written = write_record(ds, record, stored);
        // With room held for another variable, this one was written before
        // that one was refused: its chunk has its place.
        if matches!(written, Err(rust_hdf5::Hdf5Error::Io(_))) && self.0.is_none() {
            let room = file.new_dataset::<u8>().shape([stored.len() as u64]);
            let room = room.create(Self::NAME).ok();
            self.0 = room.map(|room| (ds.name().to_string(), room));
        }
        written.map_err(map_h5)
    }

    fn release(&mut self, file: &H5File) -> ADResult<()> {
        match self.0.take() {
            Some(_) => file.delete_dataset(Self::NAME).map_err(map_h5),
            None => Ok(()),
        }
    }
}

/// A frame's elements in the little-endian order its variable declares.
fn stored_elements(data: &NDDataBuffer, little_endian_host: bool) -> Cow<'_, [u8]> {
    let bytes = data.as_u8_slice();
    let width = data.data_type().element_size();
    if little_endian_host || width == 1 {
        return Cow::Borrowed(bytes);
    }
    let elements = bytes.chunks_exact(width);
    elements.flat_map(|e| e.iter().rev().copied()).collect()
}

/// One record of an `Attr_<name>` variable, in the variable's type.
enum AttrRecord {
    I8(i8),
    U8(u8),
    I16(i16),
    U16(u16),
    I32(i32),
    U32(u32),
    I64(i64),
    U64(u64),
    F32(f32),
    F64(f64),
    Text(String),
}

impl AttrRecord {
    /// The record a frame's `value` makes in a variable defined as `defined`.
    /// C writes the value as the frame's own type (NDFileNetCDF.cpp:419-483)
    /// and netCDF converts it to the variable's, refusing a number for text
    /// or text for a number (NC_ECHAR) and a value out of the variable's
    /// range (NC_ERANGE); either fails the frame.
    fn of(defined: &NDAttrValue, value: &NDAttrValue) -> Option<Self> {
        use NDAttrValue as V;
        #[derive(Clone, Copy)]
        enum Number {
            Int(i128),
            F32(f32),
            F64(f64),
        }
        // C puts UInt8/16/32 through the signed call of their width
        // (:425-441), so a signed integer variable gets their bits as a
        // signed value. A float variable takes the value itself, where C's
        // signed put stores it negative; not copied.
        let signed = matches!(
            defined,
            V::Int8(_) | V::Int16(_) | V::Int32(_) | V::Int64(_) | V::Undefined
        );
        let number = match value {
            // C writes a 0 byte (:470-473), its comment holding that netCDF
            // cannot store NaN. A float variable can, and NaN there reads as
            // no value where 0 reads as a measured 0. A char variable, which
            // netCDF refuses a byte, takes empty text.
            V::Undefined => {
                return match defined {
                    V::Float32(_) => Some(Self::F32(f32::NAN)),
                    V::Float64(_) => Some(Self::F64(f64::NAN)),
                    V::String(_) => Some(Self::Text(String::new())),
                    _ => Self::of(defined, &V::Int8(0)),
                };
            }
            V::String(text) => {
                return matches!(defined, V::String(_)).then(|| Self::Text(text.clone()));
            }
            V::UInt8(v) if signed => Number::Int(v.cast_signed().into()),
            V::UInt16(v) if signed => Number::Int(v.cast_signed().into()),
            V::UInt32(v) if signed => Number::Int(v.cast_signed().into()),
            V::Float32(v) => Number::F32(*v),
            V::Float64(v) => Number::F64(*v),
            V::UInt64(v) => Number::Int(i128::from(*v)),
            other => Number::Int(i128::from(other.as_i64()?)),
        };
        // netCDF compares a float with the range before C truncates it, and
        // hands NaN to an undefined C cast (nc4_convert_type); refused here.
        let int = |min: i128, max: i128| {
            let v = match number {
                Number::Int(v) => return (min..=max).contains(&v).then_some(v),
                Number::F32(v) => f64::from(v),
                Number::F64(v) => v,
            };
            (v >= min as f64 && v <= max as f64).then_some(v as i128)
        };
        Some(match defined {
            // C defines an undefined attribute as NC_BYTE (:305-306).
            V::Int8(_) | V::Undefined => Self::I8(int(i8::MIN.into(), i8::MAX.into())? as i8),
            // C defines each unsigned attribute as a signed type (:282-300),
            // which stores a later negative value. Here it is netCDF-4's
            // unsigned type, and the value is refused as libnetcdf refuses it.
            V::UInt8(_) => Self::U8(int(0, u8::MAX.into())? as u8),
            V::Int16(_) => Self::I16(int(i16::MIN.into(), i16::MAX.into())? as i16),
            V::UInt16(_) => Self::U16(int(0, u16::MAX.into())? as u16),
            V::Int32(_) => Self::I32(int(i32::MIN.into(), i32::MAX.into())? as i32),
            V::UInt32(_) => Self::U32(int(0, u32::MAX.into())? as u32),
            V::Int64(_) => Self::I64(int(i64::MIN.into(), i64::MAX.into())? as i64),
            V::UInt64(_) => Self::U64(int(0, u64::MAX.into())? as u64),
            V::Float32(_) => Self::F32(match number {
                Number::Int(v) => v as f32,
                // C's put_float (:443-446) is not range-checked; ±inf stays.
                Number::F32(v) => v,
                Number::F64(v) if v > f64::from(f32::MAX) || v < f64::from(f32::MIN) => {
                    return None;
                }
                Number::F64(v) => v as f32,
            }),
            V::Float64(_) => Self::F64(match number {
                Number::Int(v) => v as f64,
                Number::F32(v) => v.into(),
                Number::F64(v) => v,
            }),
            V::String(_) => return None,
        })
    }

    fn write(&self, write: impl FnOnce(&[u8]) -> ADResult<()>) -> ADResult<()> {
        match self {
            Self::I8(v) => write(&v.to_le_bytes()),
            Self::U8(v) => write(&v.to_le_bytes()),
            Self::I16(v) => write(&v.to_le_bytes()),
            Self::U16(v) => write(&v.to_le_bytes()),
            Self::I32(v) => write(&v.to_le_bytes()),
            Self::U32(v) => write(&v.to_le_bytes()),
            Self::I64(v) => write(&v.to_le_bytes()),
            Self::U64(v) => write(&v.to_le_bytes()),
            Self::F32(v) => write(&v.to_le_bytes()),
            Self::F64(v) => write(&v.to_le_bytes()),
            Self::Text(text) => {
                // Cut to 255 bytes and a NUL. C strncpy's 256 (NDAttribute.cpp:355),
                // so longer text has no NUL for its strlen (NDFileNetCDF.cpp:466);
                // not copied. The rest of the row is the NUL fill C leaves.
                let mut row = [0; ATTR_STRING_SIZE];
                let len = text.len().min(ATTR_STRING_SIZE - 1);
                row[..len].copy_from_slice(&text.as_bytes()[..len]);
                write(&row)
            }
        }
    }
}

impl OpenFile {
    /// C `openFile` (NDFileNetCDF.cpp:58-327): everything but the records.
    fn define(
        path: &Path,
        multiple: bool,
        array: &NDArray,
        attrs: &FileAttributes,
    ) -> ADResult<Self> {
        // C defines array_data from the type a compressed frame was
        // compressed from (NDFileNetCDF.cpp:154-180) and writes its codec
        // bytes as that type's values, reading past them; not copied.
        if array.codec.is_some() {
            return Err(ADError::UnsupportedConversion(
                "netCDF cannot write a compressed frame".into(),
            ));
        }
        let dims = &array.dims;
        let ndims = dims.len();
        let data_type = array.data().data_type();
        check_dims(array, multiple)?;
        check_attr_names(attrs)?;
        // netcdf-c numbers dimensions, variables and attributes in creation
        // order, and opens for write only a file that records it.
        let file = H5File::options()
            .track_order(true)
            .create(path)
            .map_err(map_h5)?;

        // --- Global attributes (C :92-101, :108-110, :140-151) --------------
        // The same set and values C writes, as root-group attributes: that is
        // where a netCDF-4 file keeps its global attributes. `_NCProperties`
        // is the one addition the container asks for.
        put_att_text(&file, "_NCProperties", NC_PROPERTIES)?;
        file.set_attr_numeric(DTYPE_ATTR, &(data_type as i32))
            .map_err(map_h5)?;
        file.set_attr_numeric("NDNetCDFFileVersion", &ND_NETCDF_FILE_VERSION)
            .map_err(map_h5)?;
        file.set_attr_numeric("numArrayDims", &(ndims as i32))
            .map_err(map_h5)?;
        // C reads dims[i] here — natural order, *not* the reversed order the
        // dimensions themselves are declared in (:125-131).
        let dim_size: Vec<i32> = dims.iter().map(|d| d.size as i32).collect();
        let dim_offset: Vec<i32> = dims.iter().map(|d| d.offset as i32).collect();
        let dim_binning: Vec<i32> = dims.iter().map(|d| d.binning as i32).collect();
        let dim_reverse: Vec<i32> = dims.iter().map(|d| i32::from(d.reverse)).collect();
        for (name, values) in [
            ("dimSize", &dim_size),
            ("dimOffset", &dim_offset),
            ("dimBinning", &dim_binning),
            ("dimReverse", &dim_reverse),
        ] {
            file.set_attr_array_numeric(name, &values[..])
                .map_err(map_h5)?;
        }
        // The four text attributes C writes per NDAttribute (:208-310).
        for attr in attrs.iter() {
            let values = [
                attr_data_type_string(&attr.typed_value()),
                attr.description.as_str(),
                // C writes `NDAttribute::getSource()` verbatim; never
                // synthesize it.
                attr.source.source_string(),
                attr_source_type_string(&attr.source),
            ];
            for (suffix, value) in ATTR_TEXT_SUFFIXES.iter().zip(values) {
                put_att_text(&file, &format!("Attr_{}_{suffix}", attr.name), value)?;
            }
        }

        // --- Dimensions (C :117-137) ----------------------------------------
        // numArrays first, then the array dimensions reversed: netCDF's first
        // dimension varies slowest, the opposite of the NDArray convention
        // (:123-132).
        let record_dims: Vec<u64> = dims.iter().rev().map(|d| d.size as u64).collect();
        let frame_scale = create_record_var::<f32>(&file, DIM_UNLIMITED, &[], multiple)?;
        frame_scale
            .set_scale(Some(&dim_scale_name(0)))
            .map_err(map_h5)?;
        let mut dim_scales = Vec::with_capacity(ndims);
        for (i, &len) in record_dims.iter().enumerate() {
            dim_scales.push(create_dim_scale(&file, &format!("dim{i}"), len)?);
        }
        // Defined whether or not a string attribute uses it (C :134-137).
        let string_scale = create_dim_scale(&file, "attrStringSize", ATTR_STRING_SIZE as u64)?;

        // --- Variables (C :183-204, :312-321) -------------------------------
        // Every variable's leading axis is the frame dimension, and
        // `array_data` carries the array dimensions after it: a netCDF
        // variable's dimensions are the dimension scales attached to its axes,
        // and an unattached axis is read as an anonymous `phony_dim_N` instead
        // of as `numArrays`.
        let unique_id = create_record_var::<i32>(&file, "uniqueId", &[], multiple)?;
        let time_stamp = create_record_var::<f64>(&file, "timeStamp", &[], multiple)?;
        let epics_ts_sec = create_record_var::<i32>(&file, "epicsTSSec", &[], multiple)?;
        let epics_ts_nsec = create_record_var::<i32>(&file, "epicsTSNsec", &[], multiple)?;
        for ds in [&unique_id, &time_stamp, &epics_ts_sec, &epics_ts_nsec] {
            ds.attach_scale(0, &frame_scale).map_err(map_h5)?;
        }

        // netCDF-4 has the full signed/unsigned integer set, so every NDArray
        // type is stored as itself. netCDF-3 had neither unsigned nor 64-bit
        // integers, which is why C reinterprets UInt8 as NC_BYTE and casts
        // Int64/UInt64 to NC_DOUBLE (NDFileNetCDF.cpp:154-180); none of that
        // is needed here, and the 64-bit integer frames are no longer rounded
        // through a double.
        let create = match data_type {
            NDDataType::Int8 => create_record_var::<i8>,
            NDDataType::UInt8 => create_record_var::<u8>,
            NDDataType::Int16 => create_record_var::<i16>,
            NDDataType::UInt16 => create_record_var::<u16>,
            NDDataType::Int32 => create_record_var::<i32>,
            NDDataType::UInt32 => create_record_var::<u32>,
            NDDataType::Int64 => create_record_var::<i64>,
            NDDataType::UInt64 => create_record_var::<u64>,
            NDDataType::Float32 => create_record_var::<f32>,
            NDDataType::Float64 => create_record_var::<f64>,
        };
        let array_data = create(&file, VAR_NAME, &record_dims, multiple)?;
        array_data.attach_scale(0, &frame_scale).map_err(map_h5)?;
        for (axis, scale) in dim_scales.iter().enumerate() {
            array_data.attach_scale(axis + 1, scale).map_err(map_h5)?;
        }

        let mut attr_vars = Vec::with_capacity(attrs.len());
        for attr in attrs.iter() {
            let defined = attr.typed_value().into_owned();
            let ds = create_attr_var(&file, &format!("Attr_{}", attr.name), &defined, multiple)?;
            ds.attach_scale(0, &frame_scale).map_err(map_h5)?;
            if let NDAttrValue::String(_) = defined {
                ds.attach_scale(1, &string_scale).map_err(map_h5)?;
            }
            attr_vars.push((ds, defined));
        }

        Ok(Self {
            file,
            frame_scale,
            array_data,
            data_type,
            frame_dims: dims.iter().map(|d| d.size).collect(),
            unique_id,
            time_stamp,
            epics_ts_sec,
            epics_ts_nsec,
            attrs: attr_vars,
            records: 0,
            refused: RefusedRecord::default(),
        })
    }

    /// C `writeFile` (NDFileNetCDF.cpp:335-487): one record per frame.
    fn append(&mut self, array: &NDArray, attrs: &FileAttributes) -> ADResult<()> {
        // The base passes a frame whose x and y size and element width match
        // (NDPluginFile.cpp:665-705). C then writes it as a hyperslab of its
        // own extent (NDFileNetCDF.cpp:364-369): a smaller frame leaves fill
        // values in its record, one of another rank sets count[] for its own
        // rank, not the variable's, and one of another type the same width
        // (UInt16 after Int16) goes through the same nc_put_vara_short
        // (:391-395). Here the frame is refused instead.
        if array.data().data_type() != self.data_type
            || !array
                .dims
                .iter()
                .map(|d| d.size)
                .eq(self.frame_dims.iter().copied())
        {
            return Err(ADError::UnsupportedConversion(format!(
                "frame {} does not match the array_data variable defined at open",
                array.unique_id
            )));
        }
        // C writes every attribute variable out of the sticky list
        // (:419-483), so an attribute that drops out of a later frame goes on
        // record at its most recent value. Every record is made before any is
        // written, so a refused frame leaves none. C has put uniqueId through
        // array_data and the attributes before the refused one into the
        // record by then; the next frame overwrites it, and after the last
        // frame it stays in C's file as a partial record.
        let records = self
            .attrs
            .iter()
            .zip(attrs.iter())
            .map(|((_, defined), attr)| {
                AttrRecord::of(defined, &attr.value).ok_or_else(|| {
                    ADError::UnsupportedConversion(format!(
                        "frame {}: attribute {} value {:?} does not fit its {} variable",
                        array.unique_id,
                        attr.name,
                        attr.value,
                        attr_data_type_string(defined)
                    ))
                })
            })
            .collect::<ADResult<Vec<_>>>()?;
        // C writes them all at `nextRecord` and raises it after the last
        // (:365, :485), so the frame after a refused one takes its record.
        let n = self.records;
        let (file, refused) = (&self.file, &mut self.refused);
        let mut write = |ds: &H5Dataset, stored: &[u8]| refused.write_record(file, ds, n, stored);
        write(&self.unique_id, &array.unique_id.to_le_bytes())?;
        write(&self.time_stamp, &array.time_stamp.to_le_bytes())?;
        let (sec, nsec) = (array.timestamp.sec, array.timestamp.nsec);
        write(&self.epics_ts_sec, &sec.to_le_bytes())?;
        write(&self.epics_ts_nsec, &nsec.to_le_bytes())?;
        let mut elements = stored_elements(array.data(), cfg!(target_endian = "little"));
        // C writes one element of a frame without dimensions, for which
        // `NDArray::new` holds none.
        if array.dims.is_empty() {
            elements.to_mut().resize(self.data_type.element_size(), 0);
        }
        write(&self.array_data, &elements)?;
        for ((ds, _), record) in self.attrs.iter().zip(&records) {
            record.write(|stored| write(ds, stored))?;
        }
        self.frame_scale.extend(&[n + 1]).map_err(map_h5)?;
        self.records = n + 1;
        Ok(())
    }

    /// Cut off what a refused last frame wrote.
    fn cut_to_records(&self) -> ADResult<()> {
        let fixed = [
            &self.frame_scale,
            &self.unique_id,
            &self.time_stamp,
            &self.epics_ts_sec,
            &self.epics_ts_nsec,
            &self.array_data,
        ];
        let mut all = Ok(());
        for ds in fixed.into_iter().chain(self.attrs.iter().map(|(ds, _)| ds)) {
            let cut = ds.shape().and_then(|mut extent| {
                extent[0] = self.records;
                ds.set_extent(&extent)
            });
            all = all.and(cut.map_err(map_h5));
        }
        all
    }
}

impl NDFileWriter for NetcdfWriter {
    fn open_file(&mut self, path: &Path, mode: NDFileOpenMode, array: &NDArray) -> ADResult<()> {
        // NDFileNetCDF.cpp:64-67
        mode.refuse_read_or_append("NDFileNetCDF")?;
        self.abandon_file();
        self.current_path = Some(path.to_path_buf());
        // C `openFile` clears `pFileAttributes`, gets the plugin's set and
        // copies this frame's list on top (NDFileNetCDF.cpp:72-77).
        self.file_attributes.open(&self.plugin_attributes, array);
        // The Multiple bit alone makes numArrays unlimited
        // (NDFileNetCDF.cpp:117-119) however many frames the file ends with.
        let multiple = mode.contains(NDFileOpenMode::MULTIPLE);
        self.open = Some(OpenFile::define(
            path,
            multiple,
            array,
            &self.file_attributes,
        )?);
        Ok(())
    }

    fn write_file(&mut self, array: &Arc<NDArray>) -> ADResult<()> {
        let open = self
            .open
            .as_mut()
            .ok_or_else(|| ADError::UnsupportedConversion("no file open".into()))?;
        // C `writeFile` merges the plugin's set and this frame into
        // `pFileAttributes` first (NDFileNetCDF.cpp:359-362).
        self.file_attributes.frame(&self.plugin_attributes, array);
        open.append(array, &self.file_attributes)
    }

    /// The open file is taken before anything fallible, so a failed close
    /// still releases it.
    fn close_file(&mut self) -> ADResult<()> {
        self.current_path = None;
        let Some(mut open) = self.open.take() else {
            return Ok(());
        };
        let released = open.refused.release(&open.file);
        let cut = open.cut_to_records();
        // netcdf-c records a dimension's length in its scale's `NAME`.
        let named = open
            .frame_scale
            .set_scale(Some(&dim_scale_name(open.records)))
            .map_err(map_h5);
        // Not left to `Drop`, whatever failed before: closing writes the
        // superblock and the root header, and that failure has to be reported.
        let closed = open.file.close().map_err(map_h5);
        released.and(cut).and(named).and(closed)
    }

    /// C `readFile` returns asynError (NDFileNetCDF.cpp:491-496).
    fn read_file(&mut self, _pool: &NDArrayPool) -> ADResult<NDArray> {
        Err(ADError::UnsupportedConversion(
            "NDFileNetCDF cannot read".into(),
        ))
    }

    fn set_plugin_attributes(&mut self, attributes: &NDAttributeList) {
        self.plugin_attributes.clone_from(attributes);
    }

    fn supports_multiple_arrays(&self) -> bool {
        true
    }
}

/// NetCDF file processor wrapping NDPluginFileBase + NetcdfWriter.
pub struct NetcdfFileProcessor {
    ctrl: Mutex<FilePluginController<NetcdfWriter>>,
    attributes: Option<PluginAttributes>,
}

impl NetcdfFileProcessor {
    pub fn new() -> Self {
        Self {
            ctrl: Mutex::new(FilePluginController::new(NetcdfWriter::new())),
            attributes: None,
        }
    }
}

impl Default for NetcdfFileProcessor {
    fn default() -> Self {
        Self::new()
    }
}

impl NDPluginProcess for NetcdfFileProcessor {
    const ASYN_FLAGS: asyn_rs::port::PortFlags = ad_core_rs::plugin::runtime::ASYN_CANBLOCK;
    // NDFileNetCDF.cpp:526, the same mask for both.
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
        "NDFileNetCDF"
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
    use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
    use ad_core_rs::ndarray::{NDDataView, NDDataViewMut, NDDimension};
    use ad_core_rs::plugin::file_base::{NDFileMode, NDPluginFileBase};
    use std::sync::atomic::{AtomicU32, Ordering};

    static TEST_COUNTER: AtomicU32 = AtomicU32::new(0);

    fn temp_path(prefix: &str) -> PathBuf {
        let n = TEST_COUNTER.fetch_add(1, Ordering::Relaxed);
        std::env::temp_dir().join(format!(
            "adcore_test_{}_{}_{}.nc",
            std::process::id(),
            prefix,
            n
        ))
    }

    /// C `openFile` refuses NDFileModeRead (NDFileNetCDF.cpp:64), so ReadFile
    /// fails at the open.
    #[test]
    fn read_file_is_refused_at_the_open() {
        let path = temp_path("nc_read_refused");
        let mut writer = NetcdfWriter::new();
        let arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();
        let mut proc = NetcdfFileProcessor::new();
        let (out, _base) = crate::test_util::read_file(&mut proc, &path);
        assert_eq!(
            out.trace,
            crate::test_util::read_refused_lines(&path, &_base)
        );
        assert_eq!(out.publish, ad_core_rs::plugin::runtime::Published::Nothing);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn an_attribute_name_netcdf_refuses_fails_the_open_with_no_file() {
        let open = |name: &str| -> ADResult<()> {
            let mut arr = make_u8(&[4], |_| 0);
            arr.attributes.add(NDAttribute::new_static(
                name,
                "",
                NDAttrSource::Driver,
                NDAttrValue::Int32(1),
            ));
            let path = temp_path("nc_name");
            let opened = NetcdfWriter::new().open_file(&path, NDFileOpenMode::WRITE, &arr);
            assert_eq!(path.exists(), opened.is_ok(), "{name}");
            std::fs::remove_file(&path).ok();
            opened
        };
        let lines = |name: &str| match open(name) {
            Err(ADError::Reported { lines, .. }) => lines,
            other => panic!("{name}: {other:?}"),
        };
        let bad = ["NDFileNetCDF:openFile error=NetCDF: Name contains illegal characters\n"];
        assert_eq!(lines("a/b"), bad);
        // Every name of the attribute is refused; C's first is the DataType.
        assert!(matches!(
            open("tab\tin"),
            Err(ADError::Reported { lines, message, .. })
                if lines == bad && message.ends_with(": Attr_tab\tin_DataType")
        ));
        // Only the variable, `Attr_<name>`, ends in the space.
        assert_eq!(lines("trailing "), bad);
        // `Attr_<name>_Description` is 17 bytes longer than the name.
        assert!(open(&"x".repeat(239)).is_ok());
        assert_eq!(
            lines(&"x".repeat(240)),
            ["NDFileNetCDF:openFile error=NetCDF: NC_MAX_NAME exceeded\n"]
        );
        // C passes each text name cut to 255 bytes, then refuses the
        // variable `Attr_<name>`, 246 bytes ending in the space.
        assert_eq!(lines(&format!("{} ", "x".repeat(240))), bad);
        // The cut splits the trailing character.
        assert_eq!(lines(&format!("{}\u{e9}", "x".repeat(249))), bad);
        assert!(open("caf\u{e9} \u{e9}").is_ok());

        // C fails on `Attr_a ` before it reaches the second attribute.
        let mut arr = make_u8(&[4], |_| 0);
        for name in ["a ".to_owned(), "x".repeat(240)] {
            arr.attributes.add(NDAttribute::new_static(
                name,
                "",
                NDAttrSource::Driver,
                NDAttrValue::Int32(1),
            ));
        }
        let path = temp_path("nc_name_order");
        let opened = NetcdfWriter::new().open_file(&path, NDFileOpenMode::WRITE, &arr);
        assert!(!path.exists());
        let Err(ADError::Reported { lines, .. }) = opened else {
            panic!("{opened:?}");
        };
        assert_eq!(lines, bad);
    }

    /// netcdf-c takes a dimension of size 0 as NC_UNLIMITED.
    #[test]
    fn a_frame_axis_of_size_0_fails_the_open_with_no_file() {
        let open = |sizes: &[usize], mode: NDFileOpenMode, attr: Option<&str>| {
            let mut arr = make_u8(sizes, |_| 0);
            if let Some(name) = attr {
                arr.attributes.add(NDAttribute::new_static(
                    name,
                    "",
                    NDAttrSource::Driver,
                    NDAttrValue::Int32(1),
                ));
            }
            let path = temp_path("nc_axis0");
            let opened = NetcdfWriter::new().open_file(&path, mode, &arr);
            assert!(!path.exists(), "{sizes:?}");
            match opened {
                Err(ADError::Reported { lines, .. }) => lines,
                other => panic!("{sizes:?}: {other:?}"),
            }
        };
        let line = |error: &str| [format!("NDFileNetCDF:openFile error=NetCDF: {error}\n")];
        let (single, multiple) = (
            NDFileOpenMode::WRITE,
            NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
        );
        let wrong_index = line("NC_UNLIMITED in the wrong index");
        let in_use = line("NC_UNLIMITED size already in use");
        for sizes in [&[0, 4][..], &[4, 0], &[0]] {
            assert_eq!(open(sizes, single, None), wrong_index, "{sizes:?}");
            assert_eq!(open(sizes, multiple, None), in_use, "{sizes:?}");
        }
        assert_eq!(open(&[0, 0], single, None), in_use);
        // C defines the dimensions before any attribute.
        assert_eq!(open(&[0, 4], single, Some("a/b")), wrong_index);
    }

    fn make_u8(dims: &[usize], fill: impl Fn(usize) -> u8) -> NDArray {
        let n: usize = dims.iter().product();
        let mut arr = NDArray::new(
            dims.iter().map(|&d| NDDimension::new(d)).collect(),
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for i in 0..n {
                v[i] = fill(i);
            }
        }
        arr
    }

    /// Write one file in the given mode and return its path.
    fn write_frames(prefix: &str, mode: NDFileMode, frames: &[NDArray]) -> PathBuf {
        let path = temp_path(prefix);
        let mut writer = NetcdfWriter::new();
        writer
            .open_file(&path, crate::test_util::opened(mode), &frames[0])
            .unwrap();
        for f in frames {
            writer.write_file(&Arc::new(f.clone())).unwrap();
        }
        writer.close_file().unwrap();
        path
    }

    /// Record 0 of `array_data` (`[frames, dim[n-1], … dim[0]]`), in NDArray
    /// dimension order.
    fn read_back(path: &Path) -> NDArray {
        let file = H5File::open(path).unwrap();
        let ds = file.dataset(VAR_NAME).unwrap();
        let dims = ds.shape().unwrap()[1..]
            .iter()
            .rev()
            .map(|&s| NDDimension::new(s as usize))
            .collect();
        let data = crate::test_util::read_native(&ds, Some(1));
        NDArray::with_data(dims, data)
    }

    /// C creates the file in `openFile` (NDFileNetCDF.cpp:84-85), so a path
    /// that cannot be created fails the open, and no file is left open for a
    /// record to land in.
    #[test]
    fn an_open_that_cannot_create_the_file_fails_and_leaves_none_open() {
        // A parent that does NOT exist, under a root this test owns.
        let root = tempfile::tempdir().expect("fixture root");
        let path = root.path().join("no-such-dir").join("frames.nc");
        let mut writer = NetcdfWriter::new();

        let arr = make_u8(&[4, 4], |_| 0);
        assert!(
            writer
                .open_file(&path, NDFileOpenMode::WRITE, &arr)
                .is_err()
        );
        assert!(writer.open.is_none());
        assert!(writer.write_file(&Arc::new(arr)).is_err());
    }

    /// A compressed frame's buffer is its codec stream, whatever type it was
    /// compressed from.
    #[test]
    fn a_compressed_frame_fails_the_open() {
        use ad_core_rs::codec::{Codec, CodecName};
        for original_data_type in [NDDataType::UInt16, NDDataType::UInt8] {
            let mut arr = make_u8(&[64, 64], |_| 0);
            arr.codec = Some(Codec {
                name: CodecName::LZ4,
                level: Codec::UNSET,
                shuffle: Codec::UNSET,
                compressor: Codec::UNSET,
                original_data_type,
            });
            let path = temp_path("nc_compressed");
            let mut writer = NetcdfWriter::new();
            assert!(
                writer
                    .open_file(&path, NDFileOpenMode::WRITE, &arr)
                    .is_err(),
                "{original_data_type:?}"
            );
            assert!(!path.exists());
        }
    }

    /// Each record is written by `write_file`, so the writer keeps no
    /// reference to the frame.
    #[test]
    fn write_file_does_not_hold_the_frame() {
        let path = temp_path("nc_arc");
        let mut writer = NetcdfWriter::new();
        let arr = Arc::new(make_u8(&[4, 4], |_| 0));
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            )
            .unwrap();
        writer.write_file(&arr).unwrap();
        assert_eq!(Arc::strong_count(&arr), 1);
        assert_eq!(writer.open.as_ref().unwrap().records, 1);
        writer.close_file().unwrap();
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_write_u8_mono() {
        let arr = make_u8(&[4, 4], |i| (i * 10) as u8);
        let path = write_frames("nc_u8", NDFileMode::Single, std::slice::from_ref(&arr));
        let back = read_back(&path);
        let (NDDataView::U8(want), NDDataView::U8(got)) = (arr.data().view(), back.data().view())
        else {
            panic!("expected UInt8 on both sides");
        };
        assert_eq!(want, got);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_write_u16() {
        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for i in 0..16 {
                v[i] = (i * 1000) as u16;
            }
        }
        let path = write_frames("nc_u16", NDFileMode::Single, std::slice::from_ref(&arr));
        let back = read_back(&path);
        let (NDDataView::U16(want), NDDataView::U16(got)) = (arr.data().view(), back.data().view())
        else {
            panic!("expected UInt16 on both sides");
        };
        assert_eq!(want, got);
        std::fs::remove_file(&path).ok();
    }

    /// One case per element type: the frame that goes in is the frame that
    /// comes back, with its type intact. netCDF-3 could store neither the
    /// unsigned nor the 64-bit integer types, so C reinterpreted UInt8/16/32 as
    /// signed and rounded Int64/UInt64 through a double
    /// (NDFileNetCDF.cpp:154-180); netCDF-4 has all ten, and the two 64-bit
    /// cases here are values no double can hold exactly.
    #[test]
    fn every_element_type_round_trips_losslessly() {
        macro_rules! case {
            ($prefix:literal, $t:ty, $variant:ident, $dt:expr, $values:expr) => {{
                let values: Vec<$t> = $values;
                let arr = NDArray::with_data(
                    vec![NDDimension::new(values.len())],
                    NDDataBuffer::from_slice(&values),
                );
                let path = write_frames($prefix, NDFileMode::Single, &[arr]);
                let back = read_back(&path);
                let NDDataView::$variant(got) = back.data().view() else {
                    panic!("{} came back as {:?}", $prefix, back.data().data_type());
                };
                assert_eq!(got, &values, "{}", $prefix);
                assert_eq!(back.data().data_type(), $dt);
                std::fs::remove_file(&path).ok();
            }};
        }

        case!("nc_t_i8", i8, I8, NDDataType::Int8, vec![-128, -1, 0, 127]);
        case!("nc_t_u8", u8, U8, NDDataType::UInt8, vec![0, 1, 200, 255]);
        case!(
            "nc_t_i16",
            i16,
            I16,
            NDDataType::Int16,
            vec![-32768, 0, 32767]
        );
        case!(
            "nc_t_u16",
            u16,
            U16,
            NDDataType::UInt16,
            vec![0, 1000, 65535]
        );
        case!(
            "nc_t_i32",
            i32,
            I32,
            NDDataType::Int32,
            vec![i32::MIN, 0, 7]
        );
        case!("nc_t_u32", u32, U32, NDDataType::UInt32, vec![0, u32::MAX]);
        // 2^53+1 and 2^64-1: not representable in an f64.
        case!(
            "nc_t_i64",
            i64,
            I64,
            NDDataType::Int64,
            vec![9_007_199_254_740_993, i64::MIN]
        );
        case!("nc_t_u64", u64, U64, NDDataType::UInt64, vec![u64::MAX, 0]);
        case!("nc_t_f32", f32, F32, NDDataType::Float32, vec![1.5, -0.25]);
        case!("nc_t_f64", f64, F64, NDDataType::Float64, vec![1.5, -0.25]);
    }

    #[test]
    fn test_multiple_frames() {
        let frames: Vec<NDArray> = (0u8..3)
            .map(|k| make_u8(&[4, 4], move |i| (i as u8).wrapping_add(k * 100)))
            .collect();
        let path = write_frames("nc_multi", NDFileMode::Stream, &frames);

        // read_file returns the first frame, as the netCDF-3 reader returned
        // record 0.
        let back = read_back(&path);
        let NDDataView::U8(v) = back.data().view() else {
            panic!("expected U8 data");
        };
        assert_eq!(v.len(), 16);
        for i in 0..16 {
            assert_eq!(v[i], i as u8, "mismatch at index {i}");
        }

        // Every frame is in the file, each on its own row of the frame axis.
        let file = H5File::open(&path).unwrap();
        let ds = file.dataset(VAR_NAME).unwrap();
        assert_eq!(ds.shape().unwrap(), vec![3, 4, 4]);
        for (k, frame) in frames.iter().enumerate() {
            let got = ds.read_slice::<u8>(&[k as u64, 0, 0], &[1, 4, 4]).unwrap();
            let NDDataView::U8(want) = frame.data().view() else {
                unreachable!()
            };
            assert_eq!(&got, want, "frame {k}");
        }
        drop(file);
        std::fs::remove_file(&path).ok();
    }

    /// R8-73. C picks the numArrays dimension from the open mode alone —
    /// `if (openMode & NDFileModeMultiple) dim0 = NC_UNLIMITED`
    /// (NDFileNetCDF.cpp:117-119) — and NDPluginFile passes that bit for
    /// Capture and Stream but not Single (NDPluginFile.cpp:245, :281, :335).
    /// A Capture/Stream file that ends up holding exactly ONE frame therefore
    /// still has an unlimited frame axis; deriving it from `frames.len() > 1`
    /// made it a fixed axis of 1. In netCDF-4 an unlimited dimension is an
    /// HDF5 dataspace with no maximum on that axis.
    #[test]
    fn the_frame_axis_is_extensible_for_capture_and_stream_not_single() {
        let frame_axis_max = |path: &Path| -> Option<u64> {
            let file = H5File::open(path).unwrap();
            let ds = file.dataset(VAR_NAME).unwrap();
            ds.max_shape().unwrap()[0]
        };

        for (prefix, mode) in [
            ("nc_mode_capture_one", NDFileMode::Capture),
            ("nc_mode_stream_one", NDFileMode::Stream),
        ] {
            let path = write_frames(prefix, mode, &[make_u8(&[4], |_| 0)]);
            assert_eq!(
                frame_axis_max(&path),
                None,
                "{prefix} with 1 frame must still be unlimited"
            );
            std::fs::remove_file(&path).ok();
        }

        let path = write_frames(
            "nc_mode_single_one",
            NDFileMode::Single,
            &[make_u8(&[4], |_| 0)],
        );
        assert_eq!(
            frame_axis_max(&path),
            Some(1),
            "Single must be a fixed frame axis"
        );
        std::fs::remove_file(&path).ok();
    }

    /// C evaluates a flushed frame's attributes on the flushing thread
    /// (NDPluginFile.cpp:301), so its hand-on never waits on the port: a
    /// Single-mode WriteFile arriving mid-flush waits for the capture file
    /// to close, then writes its own.
    #[test]
    fn a_single_write_file_during_a_capture_flush_returns() {
        use crate::test_util::{frame, gated, publish, wait_saved, write_file_returns};
        use std::time::Duration;
        let path = temp_path("flush_write_file");
        let (keep, handle, gate, entered) = gated("NC_FLUSH_WF", NetcdfFileProcessor::new(), &path);
        let up = handle.port_runtime().port_handle();
        let p = &handle.ndarray_params;
        up.submit_blocking(
            asyn_rs::request::RequestOp::OctetWrite {
                data: b"%s%s_%d".to_vec(),
            },
            asyn_rs::user::AsynUser::new(p.file_template),
        )
        .unwrap();
        up.write_int32_blocking(p.auto_increment, 0, 1).unwrap();
        publish(&handle, &frame(0));
        wait_saved(&handle, 1);
        assert_eq!(entered.recv_timeout(Duration::from_secs(10)), Ok(0));
        up.write_int32_blocking(p.file_write_mode, 0, NDFileMode::Capture as i32)
            .unwrap();
        up.write_int32_blocking(p.num_capture, 0, 2).unwrap();
        up.write_int32_blocking(p.capture, 0, 1).unwrap();
        assert!(handle.wait_params_applied(Duration::from_secs(10)));

        let held = gate.lock();
        publish(&handle, &frame(1));
        publish(&handle, &frame(2));
        assert_eq!(entered.recv_timeout(Duration::from_secs(10)), Ok(1));
        up.write_int32_blocking(p.file_write_mode, 0, NDFileMode::Single as i32)
            .unwrap();
        let returned = write_file_returns(&handle, || {
            std::thread::sleep(Duration::from_millis(300));
            drop(held);
        });
        if !returned {
            // The port is deadlocked; its threads cannot be joined.
            std::mem::forget((keep, handle));
            panic!("WriteFile during a capture flush never returned");
        }
        let ids = |n: i32| -> Vec<i32> {
            let name = format!("{}_{n}", path.display());
            let ids = H5File::open(&name)
                .unwrap()
                .dataset("uniqueId")
                .unwrap()
                .read_raw()
                .unwrap();
            std::fs::remove_file(&name).ok();
            ids
        };
        assert_eq!(ids(0), vec![0]);
        assert_eq!(ids(1), vec![1, 2], "the capture file keeps both frames");
        assert_eq!(ids(2), vec![2], "WriteFile wrote after the flush closed");
    }

    #[test]
    fn a_capture_put_during_a_stream_starts_the_next_file() {
        crate::test_util::capture_again_while_streaming(
            "NC_AGAIN",
            NetcdfFileProcessor::new,
            |f| {
                let ids: Vec<i32> = H5File::open(f)
                    .unwrap()
                    .dataset("uniqueId")
                    .unwrap()
                    .read_raw()
                    .unwrap();
                ids.len()
            },
        );
    }

    /// C `openFile`/`writeFile` fill `pFileAttributes` from `getAttributes`
    /// with the frame's list copied on top (NDFileNetCDF.cpp:72-77,
    /// :359-362), so the plugin's own set gets `Attr_` variables.
    #[test]
    fn the_plugin_attributes_get_variables_under_the_frame() {
        use crate::test_util::{auto_save_to, publish, wait_saved, with_attributes_file};
        let xml = r#"<Attributes>
            <Attribute name="plugin_only" type="PARAM" source="AUTO_SAVE" datatype="INT"/>
            <Attribute name="gain" type="CONST" source="99"/>
        </Attributes>"#;
        let (handle, _rx, _jh) =
            with_attributes_file("NETCDF_ATTRS", NetcdfFileProcessor::new(), xml);
        let path = temp_path("plugin_attrs");
        auto_save_to(&handle, &path);
        let mut arr = make_u8(&[4], |_| 0);
        arr.attributes.add(NDAttribute::new_static(
            "gain",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(42),
        ));
        publish(&handle, &arr);
        wait_saved(&handle, 1);
        let file = H5File::open(&path).unwrap();
        let values = |name: &str| -> Vec<i32> { file.dataset(name).unwrap().read_raw().unwrap() };
        assert_eq!(values("Attr_plugin_only"), vec![1]);
        assert_eq!(values("Attr_gain"), vec![42]);
        drop(file);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn attributes_are_per_frame_datasets_with_their_text_metadata() {
        let mut arr = make_u8(&[4], |_| 0);
        arr.attributes.add(NDAttribute::new_static(
            "exposure",
            "Exposure time",
            NDAttrSource::Driver,
            NDAttrValue::Float64(0.5),
        ));
        arr.attributes.add(NDAttribute::new_static(
            "gain",
            "Detector gain",
            NDAttrSource::Driver,
            NDAttrValue::Int32(42),
        ));
        let path = write_frames("nc_attrs", NDFileMode::Single, &[arr]);

        let file = H5File::open(&path).unwrap();
        // The per-frame value is recoverable from the dataset, typed as the
        // attribute is.
        assert_eq!(
            file.dataset("Attr_exposure")
                .unwrap()
                .read_raw::<f64>()
                .unwrap(),
            vec![0.5]
        );
        assert_eq!(
            file.dataset("Attr_gain")
                .unwrap()
                .read_raw::<i32>()
                .unwrap(),
            vec![42]
        );
        // Four descriptive text attributes per NDAttribute, on the root group
        // where a netCDF-4 file keeps its global attributes.
        for (name, want) in [
            ("Attr_exposure_DataType", "Float64"),
            ("Attr_gain_DataType", "Int32"),
            ("Attr_exposure_Description", "Exposure time"),
            ("Attr_gain_SourceType", "NDAttrSourceDriver"),
        ] {
            assert_eq!(file.attr_string(name).unwrap(), want, "{name}");
        }
        drop(file);
        std::fs::remove_file(&path).ok();
    }

    /// ADP-102. C merges each frame into the sticky `pFileAttributes`
    /// (NDFileNetCDF.cpp:362) and writes every attribute variable out of that
    /// list (`:419-483`), so a dropped attribute records its most recent value.
    /// The port read each frame's own list and fell back to the *first*
    /// frame's value, which is the same only until the attribute changes.
    #[test]
    fn attribute_that_drops_out_records_its_last_value() {
        let mk = |exposure: Option<f64>| {
            let mut arr = make_u8(&[4], |_| 0);
            if let Some(v) = exposure {
                arr.attributes.add(NDAttribute::new_static(
                    "exposure",
                    "",
                    NDAttrSource::Driver,
                    NDAttrValue::Float64(v),
                ));
            }
            arr
        };
        let path = write_frames(
            "nc_attr_sticky",
            NDFileMode::Stream,
            &[mk(Some(0.5)), mk(Some(0.75)), mk(None)],
        );

        let file = H5File::open(&path).unwrap();
        assert_eq!(
            file.dataset("Attr_exposure")
                .unwrap()
                .read_raw::<f64>()
                .unwrap(),
            vec![0.5, 0.75, 0.75]
        );
        drop(file);
        std::fs::remove_file(&path).ok();
    }

    /// A record whose frame carries the attribute without a value is NaN in a
    /// float variable and 0 in an integer one, which has no NaN.
    #[test]
    fn a_frame_without_a_value_is_nan_in_a_float_variable() {
        let mk = |exposure: NDAttrValue, gain: NDAttrValue| {
            let mut arr = make_u8(&[4], |_| 0);
            for (name, value) in [("exposure", exposure), ("gain", gain)] {
                arr.attributes.add(NDAttribute::new_static(
                    name,
                    "",
                    NDAttrSource::Driver,
                    value,
                ));
            }
            arr
        };
        let path = write_frames(
            "nc_attr_undefined_frame",
            NDFileMode::Stream,
            &[
                mk(NDAttrValue::Float64(0.5), NDAttrValue::Int32(42)),
                mk(NDAttrValue::Undefined, NDAttrValue::Undefined),
                mk(NDAttrValue::Float64(0.75), NDAttrValue::Int32(43)),
            ],
        );

        let file = H5File::open(&path).unwrap();
        let exposure: Vec<f64> = file.dataset("Attr_exposure").unwrap().read_raw().unwrap();
        assert_eq!(exposure.len(), 3);
        assert_eq!(exposure[0], 0.5);
        assert!(exposure[1].is_nan(), "record 1 is {}", exposure[1]);
        assert_eq!(exposure[2], 0.75);
        assert_eq!(
            file.dataset("Attr_gain")
                .unwrap()
                .read_raw::<i32>()
                .unwrap(),
            vec![42, 0, 43]
        );
        drop(file);
        std::fs::remove_file(&path).ok();
    }

    /// A frame of another shape or type than the open one is refused, where
    /// C writes it as a hyperslab of its own extent.
    #[test]
    fn a_frame_unlike_the_open_one_is_refused() {
        let path = temp_path("nc_reshaped");
        let mut writer = NetcdfWriter::new();
        let first = Arc::new(make_u8(&[2, 2, 2], |i| i as u8));
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &first,
            )
            .unwrap();
        writer.write_file(&first).unwrap();
        let int8 = NDArray::new(
            (0..3).map(|_| NDDimension::new(2)).collect(),
            NDDataType::Int8,
        );
        for refused in [make_u8(&[2, 2, 1], |_| 9), make_u8(&[2, 2], |_| 9), int8] {
            assert!(writer.write_file(&Arc::new(refused)).is_err());
        }
        writer.close_file().unwrap();
        let file = H5File::open(&path).unwrap();
        assert_eq!(
            file.dataset(VAR_NAME).unwrap().shape().unwrap(),
            [1, 2, 2, 2]
        );
        drop(file);
        std::fs::remove_file(&path).ok();
    }

    /// An attribute with no value at the open is a byte variable
    /// (NDFileNetCDF.cpp:305-306), and C writes each later frame's value as
    /// that frame's type for netCDF to convert (:419-483).
    #[test]
    fn an_attribute_undefined_at_the_open_records_its_later_values() {
        let mk = |shutter: NDAttrValue, temp: NDAttrValue| {
            let mut arr = make_u8(&[2], |_| 0);
            for (name, value) in [("shutter", shutter), ("temp", temp)] {
                arr.attributes.add(NDAttribute::new_static(
                    name,
                    "",
                    NDAttrSource::Driver,
                    value,
                ));
            }
            arr
        };
        let path = write_frames(
            "nc_attr_undefined_at_open",
            NDFileMode::Stream,
            &[
                mk(NDAttrValue::Undefined, NDAttrValue::Undefined),
                mk(NDAttrValue::Int32(1), NDAttrValue::Float64(23.5)),
                mk(NDAttrValue::Int32(0), NDAttrValue::Float64(-5.0)),
            ],
        );
        let file = H5File::open(&path).unwrap();
        let read = |name: &str| file.dataset(name).unwrap().read_raw::<i8>().unwrap();
        // libnetcdf's records for the same frames.
        assert_eq!(read("Attr_shutter"), [0, 1, 0]);
        assert_eq!(read("Attr_temp"), [0, 23, -5]);
        drop(file);
        std::fs::remove_file(&path).ok();
    }

    /// netCDF refuses a value its variable cannot hold (NC_ERANGE) and text
    /// for a number or a number for text (NC_ECHAR), and C's writeFile fails
    /// the frame; no part of it is recorded.
    #[test]
    fn a_value_its_variable_cannot_hold_fails_the_frame() {
        let mk = |unique_id: i32, gain: NDAttrValue, model: NDAttrValue| {
            let mut arr = make_u8(&[2], |_| 0);
            arr.unique_id = unique_id;
            for (name, value) in [("gain", gain), ("model", model)] {
                arr.attributes.add(NDAttribute::new_static(
                    name,
                    "",
                    NDAttrSource::Driver,
                    value,
                ));
            }
            Arc::new(arr)
        };
        let text = |t: &str| NDAttrValue::String(t.into());
        let path = temp_path("nc_attr_refused");
        let mut writer = NetcdfWriter::new();
        let first = mk(1, NDAttrValue::Int16(7), text("a"));
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &first,
            )
            .unwrap();
        writer.write_file(&first).unwrap();
        for refused in [
            mk(2, NDAttrValue::Int32(40000), text("b")),
            mk(3, NDAttrValue::Float64(32767.5), text("b")),
            mk(4, text("8"), text("b")),
            mk(5, NDAttrValue::Int16(8), NDAttrValue::Int32(8)),
        ] {
            assert!(
                writer.write_file(&refused).is_err(),
                "frame {}",
                refused.unique_id
            );
        }
        writer
            .write_file(&mk(6, NDAttrValue::Float64(-32768.0), text("c")))
            .unwrap();
        writer.close_file().unwrap();

        let file = H5File::open(&path).unwrap();
        assert_eq!(
            file.dataset("uniqueId").unwrap().read_raw::<i32>().unwrap(),
            [1, 6]
        );
        assert_eq!(
            file.dataset("Attr_gain")
                .unwrap()
                .read_raw::<i16>()
                .unwrap(),
            [7, -32768]
        );
        assert_eq!(
            file.dataset("Attr_model").unwrap().shape().unwrap(),
            [2, ATTR_STRING_SIZE as u64]
        );
        assert_eq!(file.dataset(VAR_NAME).unwrap().shape().unwrap(), [2, 2]);
        drop(file);
        std::fs::remove_file(&path).ok();
    }

    /// C puts an unsigned value through the signed call of its width
    /// (NDFileNetCDF.cpp:425-441); these are libnetcdf's records for those
    /// calls.
    #[test]
    fn an_unsigned_value_in_a_signed_variable_is_recorded_as_c_puts_it() {
        use NDAttrValue as V;
        let mk = |values: [V; 4]| {
            let mut arr = make_u8(&[2], |_| 0);
            for (name, value) in ["byte", "short", "int", "unsigned"].into_iter().zip(values) {
                arr.attributes.add(NDAttribute::new_static(
                    name,
                    "",
                    NDAttrSource::Driver,
                    value,
                ));
            }
            arr
        };
        let path = write_frames(
            "nc_attr_unsigned_in_signed",
            NDFileMode::Stream,
            &[
                mk([V::Undefined, V::Int16(1), V::Int32(1), V::UInt16(1)]),
                mk([
                    V::UInt8(200),
                    V::UInt16(40000),
                    V::UInt32(3_000_000_000),
                    V::UInt16(40000),
                ]),
                mk([V::UInt16(65535), V::UInt8(200), V::Int32(2), V::UInt8(200)]),
            ],
        );
        let file = H5File::open(&path).unwrap();
        let ds = |name: &str| file.dataset(name).unwrap();
        assert_eq!(ds("Attr_byte").read_raw::<i8>().unwrap(), [0, -56, -1]);
        assert_eq!(
            ds("Attr_short").read_raw::<i16>().unwrap(),
            [1, -25536, -56]
        );
        assert_eq!(
            ds("Attr_int").read_raw::<i32>().unwrap(),
            [1, -1_294_967_296, 2]
        );
        // An unsigned variable takes the value itself.
        assert_eq!(
            ds("Attr_unsigned").read_raw::<u16>().unwrap(),
            [1, 40000, 200]
        );
        drop(file);
        std::fs::remove_file(&path).ok();
    }

    /// C's put_float (NDFileNetCDF.cpp:443-446) stores ±inf in a float
    /// variable; libnetcdf range-checks only a double put into one.
    #[test]
    fn a_float32_infinity_is_recorded_in_its_float32_variable() {
        let mk = |unique_id: i32, ratio: NDAttrValue| {
            let mut arr = make_u8(&[2], |_| 0);
            arr.unique_id = unique_id;
            arr.attributes.add(NDAttribute::new_static(
                "ratio",
                "",
                NDAttrSource::Driver,
                ratio,
            ));
            Arc::new(arr)
        };
        let path = temp_path("nc_attr_f32_inf");
        let mut writer = NetcdfWriter::new();
        let first = mk(1, NDAttrValue::Float32(1.0));
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &first,
            )
            .unwrap();
        writer.write_file(&first).unwrap();
        writer
            .write_file(&mk(2, NDAttrValue::Float32(f32::INFINITY)))
            .unwrap();
        writer
            .write_file(&mk(3, NDAttrValue::Float32(f32::NEG_INFINITY)))
            .unwrap();
        assert!(
            writer
                .write_file(&mk(4, NDAttrValue::Float64(f64::INFINITY)))
                .is_err()
        );
        writer.close_file().unwrap();
        let file = H5File::open(&path).unwrap();
        assert_eq!(
            file.dataset("Attr_ratio")
                .unwrap()
                .read_raw::<f32>()
                .unwrap(),
            [1.0, f32::INFINITY, f32::NEG_INFINITY]
        );
        drop(file);
        std::fs::remove_file(&path).ok();
    }

    /// C++ always defines array_data with rank ndims+1 (NDFileNetCDF.cpp:202-204),
    /// reversing the NDArray dimensions because the first netCDF dimension
    /// varies slowest (:123-132). A 2-D single-frame file is therefore a 3-D
    /// dataset, and the reader has to undo both to get the NDArray back.
    #[test]
    fn single_frame_array_data_keeps_the_leading_frame_axis() {
        let path = write_frames("nc_rank", NDFileMode::Single, &[make_u8(&[4, 3], |_| 0)]);

        let file = H5File::open(&path).unwrap();
        assert_eq!(
            file.dataset(VAR_NAME).unwrap().shape().unwrap(),
            vec![1, 3, 4]
        );
        drop(file);

        let back = read_back(&path);
        assert_eq!(
            back.dims.iter().map(|d| d.size).collect::<Vec<_>>(),
            vec![4, 3],
            "read_file must undo the reversal"
        );
        std::fs::remove_file(&path).ok();
    }

    /// C puts `dataType` on the file only (NDFileNetCDF.cpp:92), not on
    /// `array_data`.
    #[test]
    fn array_data_carries_no_data_type_attribute() {
        let path = write_frames(
            "nc_no_dtype",
            NDFileMode::Single,
            &[make_u8(&[4, 3], |_| 0)],
        );
        let file = H5File::open(&path).unwrap();
        let names = file.dataset(VAR_NAME).unwrap().attr_names().unwrap();
        assert!(!names.iter().any(|n| n == "dataType"), "{names:?}");
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn global_attrs_match_the_c_set_plus_the_container_provenance() {
        // C (NDFileNetCDF.cpp:92-151) writes dataType, the
        // NDNetCDFFileVersion=3.1 double and the five dim* attributes as
        // global attributes. uniqueId is a per-frame variable (:183) and
        // numArrays is a dimension (:119) — neither may appear as a global
        // attribute. `_NCProperties` is the netCDF-4 container's own
        // provenance.
        let path = write_frames("nc_globals", NDFileMode::Single, &[make_u8(&[4, 3], |_| 0)]);

        let file = H5File::open(&path).unwrap();
        let mut names = file.attr_names().unwrap();
        names.sort();
        let mut want = vec![
            "_NCProperties",
            "dataType",
            "NDNetCDFFileVersion",
            "numArrayDims",
            "dimSize",
            "dimOffset",
            "dimBinning",
            "dimReverse",
        ];
        want.sort();
        assert_eq!(names, want);
        assert!(
            file.attr_string("_NCProperties")
                .unwrap()
                .starts_with("version=2,")
        );
        // uniqueId is a dataset, not a global attribute.
        assert!(file.dataset("uniqueId").is_ok());
        drop(file);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn the_four_metadata_datasets_carry_the_frame_identity() {
        let mut arr = make_u8(&[4], |_| 0);
        arr.unique_id = 99;
        arr.time_stamp = 12.5;
        arr.timestamp.sec = 555;
        arr.timestamp.nsec = 777;
        let path = write_frames("nc_meta", NDFileMode::Single, &[arr]);

        let file = H5File::open(&path).unwrap();
        assert_eq!(
            file.dataset("uniqueId").unwrap().read_raw::<i32>().unwrap(),
            vec![99]
        );
        assert_eq!(
            file.dataset("timeStamp")
                .unwrap()
                .read_raw::<f64>()
                .unwrap(),
            vec![12.5]
        );
        assert_eq!(
            file.dataset("epicsTSSec")
                .unwrap()
                .read_raw::<i32>()
                .unwrap(),
            vec![555]
        );
        assert_eq!(
            file.dataset("epicsTSNsec")
                .unwrap()
                .read_raw::<i32>()
                .unwrap(),
            vec![777]
        );
        drop(file);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_nddatatype_ordinals_match_c() {
        // The `dataType` attribute stores `NDDataType as i32`, which the
        // reader uses to recover the original type. The discriminants must
        // match the C `NDDataType_t` enum (NDInt8=0 .. NDFloat64=9).
        assert_eq!(NDDataType::Int8 as i32, 0);
        assert_eq!(NDDataType::UInt8 as i32, 1);
        assert_eq!(NDDataType::Int16 as i32, 2);
        assert_eq!(NDDataType::UInt16 as i32, 3);
        assert_eq!(NDDataType::Int32 as i32, 4);
        assert_eq!(NDDataType::UInt32 as i32, 5);
        assert_eq!(NDDataType::Int64 as i32, 6);
        assert_eq!(NDDataType::UInt64 as i32, 7);
        assert_eq!(NDDataType::Float32 as i32, 8);
        assert_eq!(NDDataType::Float64 as i32, 9);
    }

    /// An attribute dataset's element is the attribute's own type.
    #[test]
    fn attr_datasets_are_typed_like_the_attribute() {
        let mut arr = make_u8(&[2, 2], |_| 0);
        for (name, value) in [
            ("Str", NDAttrValue::String("hello".into())),
            ("I8", NDAttrValue::Int8(-3)),
            ("I16", NDAttrValue::Int16(-3)),
            ("I32", NDAttrValue::Int32(-3)),
            ("I64", NDAttrValue::Int64(-3)),
            ("F32", NDAttrValue::Float32(-3.0)),
            ("Undef", NDAttrValue::Undefined),
        ] {
            arr.attributes.add(NDAttribute::new_static(
                name,
                "",
                NDAttrSource::Driver,
                value,
            ));
        }
        let path = write_frames("nc_attr_types", NDFileMode::Single, &[arr]);

        let file = H5File::open(&path).unwrap();
        for (name, width) in [
            ("Attr_I8", 1),
            ("Attr_I16", 2),
            ("Attr_I32", 4),
            // netCDF-3 had to cast a 64-bit integer to a double (:299-301);
            // netCDF-4 stores it as itself.
            ("Attr_I64", 8),
            ("Attr_F32", 4),
            // C defines an undefined attribute as NC_BYTE and writes 0
            // (NDFileNetCDF.cpp:305-306, :470-473).
            ("Attr_Undef", 1),
        ] {
            let ds = file.dataset(name).unwrap();
            assert_eq!(ds.element_size(), width, "{name} element width");
            assert_eq!(ds.shape().unwrap(), vec![1], "{name} shape");
        }
        assert_eq!(
            file.dataset("Attr_I64").unwrap().read_raw::<i64>().unwrap(),
            vec![-3]
        );
        assert_eq!(
            file.dataset("Attr_Undef")
                .unwrap()
                .read_raw::<i8>()
                .unwrap(),
            vec![0]
        );
        drop(file);
        std::fs::remove_file(&path).ok();
    }

    /// Text is netCDF character data, as C writes it: each global text
    /// attribute with `nc_put_att_text` (NDFileNetCDF.cpp:264-280) and a
    /// string attribute's variable as `char Attr_x(numArrays,
    /// attrStringSize)` (:134-137, :316-318). netcdf-c writes NC_CHAR as
    /// fixed-length strings, and reads a variable-length one as `string`,
    /// which its text calls refuse.
    #[test]
    fn text_is_netcdf_character_data() {
        let mut arr = make_u8(&[2, 2], |_| 0);
        arr.attributes.add(NDAttribute::new_static(
            "model",
            "Camera model",
            NDAttrSource::Driver,
            NDAttrValue::String("Zyla 5.5".into()),
        ));
        let path = write_frames("nc_text", NDFileMode::Single, &[arr]);

        let file = H5File::open(&path).unwrap();
        for (name, text) in [
            ("Attr_model_DataType", "String"),
            ("Attr_model_Description", "Camera model"),
            ("_NCProperties", NC_PROPERTIES),
        ] {
            let attr = file.attr(name).unwrap();
            assert_eq!(
                attr.datatype().unwrap(),
                DatatypeMessage::fixed_string(text.len() as u32),
                "{name}"
            );
            assert_eq!(attr.read_string().unwrap(), text, "{name}");
        }
        let model = file.dataset("Attr_model").unwrap();
        assert_eq!(model.datatype().unwrap(), DatatypeMessage::fixed_string(1));
        assert_eq!(model.shape().unwrap(), vec![1, ATTR_STRING_SIZE as u64]);
        let row = model.read_raw_bytes().unwrap();
        assert_eq!(&row[..9], b"Zyla 5.5\0");
        assert!(row[9..].iter().all(|&b| b == 0));
        let scale = file.dataset("attrStringSize").unwrap();
        assert_eq!(scale.shape().unwrap(), vec![ATTR_STRING_SIZE as u64]);
        assert_eq!(
            scale.attr("NAME").unwrap().read_string().unwrap(),
            dim_scale_name(ATTR_STRING_SIZE as u64)
        );
        assert!(
            model
                .attr_names()
                .unwrap()
                .contains(&"DIMENSION_LIST".to_string())
        );
        drop(file);
        std::fs::remove_file(&path).ok();
    }

    /// netcdf-c lists dimensions, variables and global attributes in
    /// creation order, which is C's define order (NDFileNetCDF.cpp:92-321).
    #[test]
    fn the_file_keeps_c_s_define_order() {
        let mut arr = make_u8(&[4, 2], |_| 0);
        for name in ["zeta", "alpha"] {
            arr.attributes.add(NDAttribute::new_static(
                name,
                "",
                NDAttrSource::Driver,
                NDAttrValue::Int32(1),
            ));
        }
        let path = write_frames("nc_order", NDFileMode::Single, &[arr]);
        let file = H5File::open(&path).unwrap();
        let root = file.root_group();
        assert!(root.link_creation_order().unwrap().is_tracked());
        assert!(root.attr_creation_order().unwrap().is_tracked());
        assert_eq!(
            root.link_names().unwrap(),
            [
                "numArrays",
                "dim0",
                "dim1",
                "attrStringSize",
                "uniqueId",
                "timeStamp",
                "epicsTSSec",
                "epicsTSNsec",
                "array_data",
                "Attr_zeta",
                "Attr_alpha",
            ]
        );
        let globals = file.attr_names().unwrap();
        assert_eq!(
            globals[..8],
            [
                "_NCProperties",
                "dataType",
                "NDNetCDFFileVersion",
                "numArrayDims",
                "dimSize",
                "dimOffset",
                "dimBinning",
                "dimReverse",
            ]
        );
        assert_eq!(globals[8], "Attr_zeta_DataType");
        assert_eq!(globals[12], "Attr_alpha_DataType");
        drop(file);
        std::fs::remove_file(&path).ok();
    }

    /// Every netCDF dimension is an HDF5 dimension scale: `numArrays` and one
    /// per array dimension, reversed as the dataspace is. The scales are
    /// dimensions without coordinate variables, which is what the `NAME` text
    /// records.
    ///
    /// `CLASS` and `NAME` are fixed-length null-terminated strings, and the
    /// widths are not free: `H5DSis_scale` reports "not a dimension scale" for
    /// a `CLASS` that is variable-length or not exactly 16 bytes on every
    /// libhdf5 before 2.2.0 (hl/src/H5DS.c:2285-2300).
    #[test]
    fn every_dimension_gets_a_named_scale() {
        let path = write_frames("nc_dims", NDFileMode::Single, &[make_u8(&[4, 2], |_| 0)]);

        let file = H5File::open(&path).unwrap();
        let mut names = file.dataset_names().unwrap();
        names.sort();
        assert_eq!(
            names,
            vec![
                "array_data",
                "attrStringSize",
                "dim0",
                "dim1",
                "epicsTSNsec",
                "epicsTSSec",
                "numArrays",
                "timeStamp",
                "uniqueId",
            ]
        );
        // Every variable names its dimensions through DIMENSION_LIST: without
        // the attachment a netCDF reader invents an anonymous `phony_dim_N` for
        // the axis instead of reading `numArrays`.
        for name in [
            "array_data",
            "uniqueId",
            "timeStamp",
            "epicsTSSec",
            "epicsTSNsec",
        ] {
            assert!(
                file.dataset(name)
                    .unwrap()
                    .attr_names()
                    .unwrap()
                    .contains(&"DIMENSION_LIST".to_string()),
                "{name} DIMENSION_LIST"
            );
        }
        for (name, len) in [("numArrays", 1), ("dim0", 2), ("dim1", 4)] {
            let ds = file.dataset(name).unwrap();
            assert_eq!(ds.shape().unwrap(), vec![len], "{name} length");
            let class = ds.attr("CLASS").unwrap();
            assert_eq!(
                class.read_string().unwrap(),
                "DIMENSION_SCALE",
                "{name} CLASS"
            );
            assert_eq!(
                class.datatype().unwrap(),
                DatatypeMessage::fixed_string(16),
                "{name} CLASS datatype"
            );
            let label = ds.attr("NAME").unwrap();
            let text = format!("{DIM_WITHOUT_VARIABLE}{len:10}");
            assert_eq!(label.read_string().unwrap(), text, "{name} NAME");
            assert_eq!(
                label.datatype().unwrap(),
                DatatypeMessage::fixed_string(text.len() as u32 + 1),
                "{name} NAME datatype"
            );
            // The scale is on the receiving end of an attachment, so it carries
            // the reciprocal REFERENCE_LIST.
            assert!(
                ds.attr_names()
                    .unwrap()
                    .contains(&"REFERENCE_LIST".to_string()),
                "{name} REFERENCE_LIST"
            );
        }
        drop(file);
        std::fs::remove_file(&path).ok();
    }

    /// F4: with `FileWriteMode=Stream` and `NumCapture=0` the controller never
    /// reaches a close. C appends one record per `writeFile`
    /// (NDFileNetCDF.cpp:335-487), so every frame `NumCaptured_RBV` counts is
    /// already a record of the open file, and none is held in RAM.
    #[test]
    fn stream_mode_appends_one_record_per_frame() {
        let root = tempfile::tempdir().expect("fixture root");
        let mut fb = NDPluginFileBase::new();
        fb.file_path = format!("{}/", root.path().display()).into();
        fb.file_name = "nc_stream_".into();
        fb.file_template = "%s%s%4.4d".into();
        fb.set_mode(NDFileMode::Stream);
        fb.set_num_capture(0);

        let mut writer = NetcdfWriter::new();
        let frames: Vec<Arc<NDArray>> = (0u8..3)
            .map(|k| Arc::new(make_u8(&[4], move |i| i as u8 + k * 10)))
            .collect();
        for (n, frame) in frames.iter().enumerate() {
            fb.process_array(Arc::clone(frame), &mut writer).unwrap();
            assert!(fb.is_open());
            assert_eq!(fb.num_captured(), n + 1);
            assert_eq!(writer.open.as_ref().unwrap().records, n as u64 + 1);
        }
        assert!(
            frames.iter().all(|f| Arc::strong_count(f) == 1),
            "no frame may be held"
        );

        let path = PathBuf::from(std::str::from_utf8(fb.full_file_name()).unwrap());
        fb.close_stream(&mut writer).unwrap();
        let file = H5File::open(&path).unwrap();
        let ds = file.dataset(VAR_NAME).unwrap();
        assert_eq!(ds.max_shape().unwrap()[0], None);
        for (k, frame) in frames.iter().enumerate() {
            let NDDataView::U8(want) = frame.data().view() else {
                unreachable!()
            };
            assert_eq!(&ds.read_slice::<u8>(&[k as u64, 0], &[1, 4]).unwrap(), want);
        }
        assert_eq!(
            file.dataset(DIM_UNLIMITED)
                .unwrap()
                .attr("NAME")
                .unwrap()
                .read_string()
                .unwrap(),
            dim_scale_name(3)
        );
    }

    /// `array_data` is chunked one frame deep, so a frame larger than a chunk
    /// cache or an HDF5 I/O block is the case that crosses whatever buffering
    /// sits under the write. Both modes: a single frame, and two frames whose
    /// rows have to land in the right chunk.
    #[test]
    fn frames_larger_than_one_megabyte_round_trip() {
        let n = (1 << 20) + 12_345;
        let mk = |seed: u8| make_u8(&[n], move |i| (i as u8).wrapping_add(seed));

        let path = write_frames("nc_big_single", NDFileMode::Single, &[mk(0)]);
        let back = read_back(&path);
        let sent = mk(0);
        let (NDDataView::U8(want), NDDataView::U8(got)) = (sent.data().view(), back.data().view())
        else {
            panic!("expected UInt8 on both sides");
        };
        assert_eq!(want, got);
        std::fs::remove_file(&path).ok();

        let path = write_frames("nc_big_capture", NDFileMode::Capture, &[mk(0), mk(77)]);
        let file = H5File::open(&path).unwrap();
        let ds = file.dataset(VAR_NAME).unwrap();
        for (record, seed) in [(0u64, 0u8), (1, 77)] {
            let got = ds.read_slice::<u8>(&[record, 0], &[1, n as u64]).unwrap();
            let sent = mk(seed);
            let NDDataView::U8(want) = sent.data().view() else {
                unreachable!()
            };
            assert_eq!(&got, want, "record {record}");
        }
        drop(file);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn an_exit_closes_a_stream_file() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("t.nc");
        let _plugin = crate::test_util::exit_while_streaming(
            "NETCDF_EXIT",
            NetcdfFileProcessor::new(),
            &file,
            &[],
        );
        let data = H5File::open(&file).unwrap().dataset(VAR_NAME).unwrap();
        assert_eq!(data.shape().unwrap(), [3, 4, 4]);
    }

    #[test]
    fn a_frame_without_dimensions_is_a_record_of_one_element() {
        let empty = NDArray::new(Vec::new(), NDDataType::UInt16);
        let one = NDArray::with_data(Vec::new(), NDDataBuffer::from_slice(&[7u16]));
        let path = write_frames("nc_no_dims", NDFileMode::Stream, &[empty, one]);
        let file = H5File::open(&path).unwrap();
        let image = file.dataset(VAR_NAME).unwrap();
        assert_eq!(image.read_raw::<u16>().unwrap(), [0, 7]);
        drop(file);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn a_big_endian_host_stores_little_endian_elements() {
        let buf = NDDataBuffer::from_slice(&[1i32, -2]);
        let of = |little_endian_host| stored_elements(&buf, little_endian_host).into_owned();
        let little = [1, 0, 0, 0, 0xfe, 0xff, 0xff, 0xff];
        assert_eq!(of(cfg!(target_endian = "little")), little);
        let swapped = [0, 0, 0, 1, 0xff, 0xff, 0xff, 0xfe];
        assert_eq!(of(!cfg!(target_endian = "little")), swapped);
    }

    /// Frame `k`, every variable's record of which tells `k`.
    fn numbered(k: i32) -> Arc<NDArray> {
        let mut arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(4)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            v.fill(k as u16);
        }
        arr.unique_id = k;
        arr.time_stamp = k.into();
        arr.timestamp.sec = k as u32;
        arr.timestamp.nsec = k as u32;
        for (name, value) in [
            ("count", NDAttrValue::Int64(k.into())),
            ("label", NDAttrValue::String(k.to_string())),
            ("gain", NDAttrValue::Float32(k as f32)),
        ] {
            arr.attributes.add(NDAttribute::new_static(
                name,
                "",
                NDAttrSource::Driver,
                value,
            ));
        }
        Arc::new(arr)
    }

    /// The frames of a file of [`numbered`] ones, by what every variable
    /// tells of each record.
    fn numbers_in(path: &Path) -> Vec<Vec<i32>> {
        let file = H5File::open(path).unwrap();
        let ds = |name: &str| file.dataset(name).unwrap();
        let scale = ds(DIM_UNLIMITED);
        let records = scale.shape().unwrap()[0];
        assert_eq!(
            scale.attr("NAME").unwrap().read_string().unwrap(),
            dim_scale_name(records)
        );
        let image = ds(VAR_NAME).read_raw::<u16>().unwrap();
        let image: Vec<_> = image
            .as_chunks::<32>()
            .0
            .iter()
            .map(|frame| {
                assert!(frame.iter().all(|v| *v == frame[0]), "a torn image");
                i32::from(frame[0])
            })
            .collect();
        let label = ds("Attr_label").read_raw::<NcChar>().unwrap();
        let label = label
            .as_chunks::<ATTR_STRING_SIZE>()
            .0
            .iter()
            .map(|row| {
                let text: String = (row.iter().map(|c| char::from(c.0)))
                    .take_while(|c| *c != '\0')
                    .collect();
                text.parse().unwrap_or(-1)
            })
            .collect();
        let of_f64 = |v: Vec<f64>| v.into_iter().map(|v| v as i32).collect();
        let of_i64 = |v: Vec<i64>| v.into_iter().map(|v| v as i32).collect();
        let of_f32 = |v: Vec<f32>| v.into_iter().map(|v| v as i32).collect();
        let all = vec![
            ds("uniqueId").read_raw::<i32>().unwrap(),
            of_f64(ds("timeStamp").read_raw::<f64>().unwrap()),
            ds("epicsTSSec").read_raw::<i32>().unwrap(),
            ds("epicsTSNsec").read_raw::<i32>().unwrap(),
            image,
            of_i64(ds("Attr_count").read_raw::<i64>().unwrap()),
            label,
            of_f32(ds("Attr_gain").read_raw::<f32>().unwrap()),
        ];
        assert_eq!(all[0].len() as u64, records);
        all
    }

    /// Makes a write past `bytes` of a file fail, as a full disk fails it,
    /// until the next call; `None` gives the space back.
    #[cfg(unix)]
    fn limit_file_size(bytes: Option<u64>) {
        own_process::assert_alone("a file size limit");
        // SAFETY: plain calls; `limit` outlives both that take it.
        unsafe {
            libc::signal(libc::SIGXFSZ, libc::SIG_IGN);
            let mut limit: libc::rlimit = std::mem::zeroed();
            assert_eq!(libc::getrlimit(libc::RLIMIT_FSIZE, &mut limit), 0);
            limit.rlim_cur = bytes.map_or(limit.rlim_max, |b| b as libc::rlim_t);
            assert_eq!(libc::setrlimit(libc::RLIMIT_FSIZE, &limit), 0);
        }
    }

    /// C writes every variable at one `nextRecord` and raises it after the
    /// last (NDFileNetCDF.cpp:365, :485), so the frame after a refused one
    /// takes its record. The disk is full at each byte a frame adds in turn,
    /// for 20 frames, and then has space again.
    #[cfg(unix)]
    #[test]
    fn a_frame_a_full_disk_refuses_leaves_no_variable_a_record_ahead() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let root = tempfile::tempdir().expect("fixture root");
        let single = NDFileOpenMode::WRITE;
        let multiple = single | NDFileOpenMode::MULTIPLE;
        // How many variables had a refused record.
        let mut refused_after = std::collections::BTreeSet::new();
        // Records 0 and 4 also add blocks of the chunk index.
        for (mode, before, after, step) in [
            (multiple, 3, 2, 4),
            (multiple, 3, 0, 16),
            (multiple, 0, 2, 32),
            (multiple, 4, 2, 32),
            (single, 0, 1, 16),
            (single, 0, 0, 16),
        ] {
            let path = root.path().join("full.nc");
            let open = || {
                let mut writer = NetcdfWriter::new();
                writer.open_file(&path, mode, &numbered(0)).unwrap();
                for k in 1..=before {
                    writer.write_file(&numbered(k)).unwrap();
                }
                writer
            };
            let size = || std::fs::metadata(&path).unwrap().len();
            let mut writer = open();
            let start = size();
            writer.write_file(&numbered(before + 1)).unwrap();
            let end = size();
            drop(writer);

            for limit in (start..end).step_by(step) {
                let mut writer = open();
                let mut ok: Vec<i32> = (1..=before).collect();
                let mut write = |writer: &mut NetcdfWriter, k| {
                    if writer.write_file(&numbered(k)).is_ok() {
                        ok.push(k);
                    }
                };
                limit_file_size(Some(limit));
                write(&mut writer, 101);
                let o = writer.open.as_ref().unwrap();
                let vars = [
                    &o.unique_id,
                    &o.time_stamp,
                    &o.epics_ts_sec,
                    &o.epics_ts_nsec,
                    &o.array_data,
                ];
                let ahead = (vars.into_iter().chain(o.attrs.iter().map(|(ds, _)| ds)))
                    .filter(|ds| ds.shape().unwrap()[0] > o.records)
                    .count();
                refused_after.insert(ahead);
                for k in 102..=120 {
                    write(&mut writer, k);
                }
                limit_file_size(None);
                for k in 201..201 + after {
                    write(&mut writer, k);
                }
                writer.close_file().unwrap();
                assert_eq!(
                    numbers_in(&path),
                    vec![ok; 8],
                    "{before} frames before, {after} after, full at {limit} of {start}..{end}"
                );
            }
        }
        assert_eq!(refused_after, (0..8).collect(), "not every variable");
    }

    /// The disk is full at the first byte of each variable's record in turn,
    /// for 1000 frames, and has space again for one more frame or only for
    /// the close.
    #[cfg(unix)]
    #[test]
    fn a_run_of_refused_frames_costs_the_file_no_more_than_one() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let root = tempfile::tempdir().expect("fixture root");
        let path = root.path().join("full.nc");
        let size = || std::fs::metadata(&path).unwrap().len();
        let names = || H5File::open(&path).unwrap().dataset_names().unwrap();
        let open = || {
            let mut writer = NetcdfWriter::new();
            let mode = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
            writer.open_file(&path, mode, &numbered(0)).unwrap();
            for k in 1..=3 {
                writer.write_file(&numbered(k)).unwrap();
            }
            writer
        };
        let mut writer = open();
        let start = size();
        writer.write_file(&numbered(4)).unwrap();
        let end = size();
        writer.close_file().unwrap();
        let variables = names();

        let mut limit = start;
        for (variable, record) in [
            ("/uniqueId", 4),
            ("/timeStamp", 8),
            ("/epicsTSSec", 4),
            ("/epicsTSNsec", 4),
            ("/array_data", 64),
            ("/Attr_count", 8),
            ("/Attr_label", 256),
            ("/Attr_gain", 4),
        ] {
            for frame_after in [true, false] {
                let mut writer = open();
                let mut ok = vec![1, 2, 3];
                for k in 101..=1100 {
                    // Every other frame is refused at its first variable,
                    // whose record the frames before it have written.
                    limit_file_size(Some(if k % 2 == 1 { limit } else { start }));
                    writer.write_file(&numbered(k)).unwrap_err();
                }
                limit_file_size(None);
                let refused = writer.open.as_ref().unwrap().refused.0.as_ref();
                assert_eq!(refused.unwrap().0, variable);
                if frame_after {
                    writer.write_file(&numbered(2000)).unwrap();
                    ok.push(2000);
                }
                assert!(
                    size() <= end + (end - start),
                    "{variable}: {start} bytes, {end} with a frame, now {}",
                    size()
                );
                writer.close_file().unwrap();
                assert_eq!(numbers_in(&path), vec![ok; 8], "{variable}");
                assert_eq!(names(), variables);
            }
            limit += record;
        }
        assert_eq!(limit, end, "a variable is missing here");
    }

    /// A writer dropped with its file open, or opening the next one, closes
    /// it as `close_file` does.
    #[cfg(unix)]
    #[test]
    fn a_file_left_open_at_a_refused_frame_holds_the_frames_before_it() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let root = tempfile::tempdir().expect("fixture root");
        let path = root.path().join("left.nc");
        let mode = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
        let ends: [fn(NetcdfWriter, &Path); 3] = [
            |mut writer, _| writer.close_file().unwrap(),
            |writer, _| drop(writer),
            |mut writer, next| {
                let mode = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
                writer.open_file(next, mode, &numbered(0)).unwrap();
            },
        ];
        let [closed, dropped, reopened] = ends.map(|end| {
            let mut writer = NetcdfWriter::new();
            writer.open_file(&path, mode, &numbered(0)).unwrap();
            writer.write_file(&numbered(1)).unwrap();
            // Room for the record of `uniqueId`, none for `timeStamp`'s.
            limit_file_size(Some(std::fs::metadata(&path).unwrap().len() + 4));
            writer.write_file(&numbered(2)).unwrap_err();
            limit_file_size(None);
            end(writer, &root.path().join("next.nc"));
            let names = H5File::open(&path).unwrap().dataset_names().unwrap();
            (numbers_in(&path), names)
        });
        assert_eq!(closed.0, vec![vec![1]; 8]);
        assert_eq!(dropped, closed);
        assert_eq!(reopened, closed);
    }

    #[test]
    fn a_frame_with_a_short_buffer_is_the_only_one_refused() {
        let root = tempfile::tempdir().expect("fixture root");
        let path = root.path().join("short.nc");
        let mut writer = NetcdfWriter::new();
        let mode = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
        writer.open_file(&path, mode, &numbered(0)).unwrap();
        writer.write_file(&numbered(1)).unwrap();
        let mut short = NDArray::clone(&numbered(2));
        short.data_mut().resize(31);
        writer.write_file(&Arc::new(short)).unwrap_err();
        for k in 3..=4 {
            writer.write_file(&numbered(k)).unwrap();
        }
        writer.close_file().unwrap();
        assert_eq!(numbers_in(&path), vec![vec![1, 3, 4]; 8]);
    }
}
