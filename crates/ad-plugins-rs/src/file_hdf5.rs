use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

use ad_core_rs::attributes::{
    NDAttrDataType, NDAttrSource, NDAttrValue, NDAttribute, NDAttributeList,
};
use ad_core_rs::codec::{Codec, CodecName};
use ad_core_rs::color::NDColorMode;
use ad_core_rs::error::{ADError, ADResult};
use ad_core_rs::finalize::Finalize;
use ad_core_rs::memory::{checked_product, try_reserve, try_with_capacity, try_zeroed};
use ad_core_rs::ndarray::{NDArray, NDDataBuffer, NDDataType, NDDataView};
use ad_core_rs::ndarray_pool::NDArrayPool;
use ad_core_rs::plugin::file_base::held_files::{self, HeldFile};
use ad_core_rs::plugin::file_base::{FileAttributes, NDFileOpenMode, NDFileWriter, closing_file};
use ad_core_rs::plugin::file_controller::{
    FileControl, FileEnd, FilePluginController, SettingsStore, WriterSettings,
};
use ad_core_rs::plugin::runtime::{
    NDPluginProcess, OffPort, ParamChangeResult, ParamChangeValue, ParamPost, ParamUpdate,
    PluginAttributes, PluginParamSnapshot, PluginPool, PortPost, ProcessResult, SettledWrite,
    WriteOutcome, WritePort, WriteVerdict,
};
use asyn_rs::port::InterfaceMask;
use asyn_rs::port::PortDriverBase;
use asyn_rs::request::{AsOf, ParamWrites};
use asyn_rs::trace::TraceMask;
use epics_libcom_rs::runtime::task::{MandatoryThread, StackSizeClass, ThreadPriority};
use parking_lot::Mutex;

use rust_hdf5::H5File;
use rust_hdf5::format::messages::datatype::DatatypeMessage;
use rust_hdf5::format::messages::filter::{
    BloscCompressor, FILTER_BLOSC, FILTER_BSHUF, FILTER_JPEG, FILTER_SZIP, FLAG_OPTIONAL, Filter,
    FilterPipeline,
};
use rust_hdf5::swmr::SwmrFileWriter;
use rust_hdf5::types::H5Type;

use crate::codec::blosc_forced_blocksize;
use crate::hdf5_layout::{Hdf5Layout, LayoutWhen, NdAttrElementAttr};

/// C ADCore compression type enum values (matching NDFileHDF5.h).
const COMPRESS_NONE: i32 = 0;
const COMPRESS_NBIT: i32 = 1;
const COMPRESS_SZIP: i32 = 2;
const COMPRESS_ZLIB: i32 = 3;
const COMPRESS_BLOSC: i32 = 4;
const COMPRESS_BSHUF: i32 = 5;
const COMPRESS_LZ4: i32 = 6;
const COMPRESS_JPEG: i32 = 7;
/// C's enum has LZ4HDF5 = 7 and JPEG = 8 (NDFileHDF5.cpp:36-44), but the
/// Compression menu writes 7 for "JPEG" (NDFileHDF5.template:604-605), so in C
/// that menu entry selects LZ4HDF5. This port keeps the menu's meaning; lz4hdf5
/// is reached only through a frame's codec (`Hdf5Settings::codec_override`),
/// and the 8 it posts to Compression_RBV has no menu state, as C's JPEG = 8.
const COMPRESS_LZ4HDF5: i32 = 8;
/// Past C's list, which refuses 9 and 10, so no C setting changes meaning:
/// zstd (filter 32015) and bitshuffle+zstd (filter 32008, compression 3),
/// both at `HDF5_zstdLevel`.
const COMPRESS_ZSTD: i32 = 9;
const COMPRESS_BSZSTD: i32 = 10;

/// zstd's `ZSTD_CLEVEL_DEFAULT`.
const ZSTD_DEFAULT_LEVEL: i32 = 3;

/// SZIP nearest-neighbor coding option mask (`H5_SZIP_NN_OPTION_MASK`,
/// H5Zpublic.h); C passes this to `H5Pset_szip` (NDFileHDF5.cpp:3372).
const SZIP_NN_OPTION_MASK: u32 = 32;

/// Maximum number of extra dimensions (C `MAXEXTRADIMS`).
const MAX_EXTRA_DIMS: usize = 10;

/// Frame dimensions with a chunk-size param (C `MAX_CHUNK_DIMS`).
const MAX_CHUNK_DIMS: usize = 10;

/// Built-in NeXus layout used when no user layout XML is configured, mirroring
/// C `LayoutXML::DEFAULT_LAYOUT` (NDFileHDF5LayoutXML.cpp:43-70) which C loads
/// via `layout.load_xml()` for an empty `HDF5_layoutFilename` (NDFileHDF5.cpp:
/// 3896-3906). It places the detector image at `/entry/instrument/detector/data`
/// inside a full NXentry/NXinstrument/NXdetector/NXcollection/NXdata tree, with
/// an `/entry/data/data` hardlink to the detector dataset.
const DEFAULT_LAYOUT_XML: &str = r#"
<hdf5_layout>
<group name="entry">
  <attribute name="NX_class" source="constant" value="NXentry" type="string"></attribute>
  <group name="instrument">
    <attribute name="NX_class" source="constant" value="NXinstrument" type="string"></attribute>
    <group name="detector">
      <attribute name="NX_class" source="constant" value="NXdetector" type="string"></attribute>
      <dataset name="data" source="detector" det_default="true">
        <attribute name="signal" source="constant" value="1" type="int"></attribute>
      </dataset>
      <group name="NDAttributes">
        <attribute name="NX_class" source="constant" value="NXcollection" type="string"></attribute>
        <dataset name="ColorMode" source="ndattribute" ndattribute="ColorMode"></dataset>
      </group>
    </group>
    <group name="NDAttributes" ndattr_default="true">
      <attribute name="NX_class" source="constant" value="NXcollection" type="string"></attribute>
    </group>
    <group name="performance">
      <dataset name="timestamp"></dataset>
    </group>
  </group>
  <group name="data">
    <attribute name="NX_class" source="constant" value="NXdata" type="string"></attribute>
    <hardlink name="data" target="/entry/instrument/detector/data"></hardlink>
  </group>
</group>
</hdf5_layout>
"#;

/// User-controlled chunk geometry (C `HDF5_*Chunks` params).
#[derive(Clone)]
struct ChunkConfig {
    /// `HDF5_chunkSizeAuto` — when true, ignore the explicit per-dimension
    /// values and chunk each frame dimension whole.
    auto: bool,
    /// C `user_chunking`, indexed by NDArray dimension: `HDF5_nColChunks`,
    /// `HDF5_nRowChunks`, then `HDF5_chunkSize2..9`.
    sizes: [usize; MAX_CHUNK_DIMS],
    n_frames_chunks: usize,
    /// `HDF5_NDAttributeChunk` — chunk depth for NDAttribute datasets.
    /// `0` means auto (C param default), resolved by `attribute_chunking`.
    ndattr_chunk: usize,
}

impl Default for ChunkConfig {
    fn default() -> Self {
        Self {
            auto: true,
            sizes: [0; MAX_CHUNK_DIMS],
            n_frames_chunks: 1,
            ndattr_chunk: 0,
        }
    }
}

/// One extra-dimension entry (C `HDF5_extraDimSizeN` / `HDF5_extraDimNameN` /
/// `HDF5_extraDimChunkN`).
#[derive(Clone, Default)]
struct ExtraDim {
    size: usize,
    name: String,
    /// As written: C's `verifyChunking` reads it unclamped.
    chunk: i32,
}

/// The extra dimensions a file opened with, fixed until it closes (C
/// `configureDims`, NDFileHDF5.cpp:3166-3215). Unlike C, which reads
/// nExtraDims and posRunning again for each frame (:1398-1399), a write
/// while the file is open does not move frames off the dataset's axes.
struct OpenExtraDims {
    /// C `virtualdims_`: each extra axis's size, outermost first, the
    /// frames-per-point axis last; a frame carries one position per axis.
    sizes: Vec<u64>,
    /// C `virtualchunkdims_`: each axis's extraDimChunk as written, in the
    /// same order.
    chunks: Vec<i32>,
    /// HDF5_posRunning: frames go where their positions say.
    positioned: bool,
}

impl OpenExtraDims {
    /// A Single file opens with nExtraDims 0 (C `openFile`,
    /// NDFileHDF5.cpp:225-230).
    fn of(s: &Hdf5Settings, multi_frame: bool) -> Self {
        let n = if multi_frame { s.n_extra_dims } else { 0 };
        let axes = s.extra_dims[..=n].iter().rev();
        Self {
            sizes: axes.clone().map(|d| d.size.max(1) as u64).collect(),
            chunks: axes.map(|d| d.chunk).collect(),
            positioned: s.pos_running,
        }
    }

    /// The fixed leading extra-dimension axes, outermost-first, for the
    /// standard (non-SWMR) write path; `None` when `HDF5_nExtraDims == 0`.
    ///
    /// `HDF5_nExtraDims = N` produces `N+1` leading axes: the `N` virtual scan
    /// dimensions plus the innermost frames-per-point axis. C builds them in
    /// reverse param order (NDFileHDF5.cpp:3182-3215, doc order
    /// `{Nth virtual, …, Y, X, frames-per-point, frame Y, frame X}`): axis `i`
    /// uses `extraDimSize[N - i]`, so outermost is `extraDimSize[N]` and the
    /// innermost leading axis is `extraDimSize[0]` ("N", frames per point).
    fn axes(&self) -> Option<Vec<u64>> {
        (self.sizes.len() > 1).then(|| self.sizes.clone())
    }

    /// C `NDFileHDF5Dataset::extendDataSet(extradims, offsets)`
    /// (NDFileHDF5Dataset.cpp:161-185): an offset past its extra dimension
    /// fails the frame, with a line for each such axis.
    fn check_positions(&self, offsets: &[u64], dataset: &str) -> ADResult<()> {
        let lines: Vec<String> = offsets
            .iter()
            .zip(&self.sizes)
            .filter(|&(o, v)| o >= v)
            .map(|_| {
                format!("NDFileHDF5Dataset::extendDataSet ERROR extending the dataset [{dataset}] failed\n")
            })
            .collect();
        if lines.is_empty() {
            return Ok(());
        }
        Err(ADError::Reported {
            lines,
            message: format!("extending the dataset [{dataset}] failed"),
            cause: None,
        })
    }
}

/// What C's `configureDims` fixes for the life of the file
/// (NDFileHDF5.cpp:3110-3274), with the attribute chunking and codec it fixes
/// beside it; built once per open by [`Hdf5Writer::shape_at_open`].
struct OpenShape {
    extra_dims: OpenExtraDims,
    /// Rows per chunk of the attribute and `timestamp` datasets: C's
    /// `calculateAttributeChunking` at open.
    attr_chunk: u64,
    /// The detector dataset's element type: a pre-compressed first frame's
    /// original one.
    data_type: NDDataType,
    /// Bytes per element on disk: an nbit datatype HDF5 widened is larger
    /// than `data_type` (see [`widen_le`]).
    elem_size: usize,
    /// Spatial (per-frame) dimensions, fastest-varying last.
    frame_dims: Vec<u64>,
    /// Chunk geometry of the detector dataset(s), leading axes first.
    chunk: Vec<u64>,
    /// C `NDFileHDF5Dataset::codec`: the codec of the file's scheme, which
    /// `verifyChunking` requires of a frame to direct-chunk-write it.
    codec: Option<Codec>,
}

/// State for a single open attribute time-series dataset (one per NDAttribute).
/// Mirrors C++ `NDFileHDF5AttributeDataset`: a 1-D extensible dataset holding
/// one numeric (or string) value per frame.
struct AttributeDataset {
    name: String,
    /// The three remaining self-describing strings C writes as HDF5 attributes
    /// on each attribute dataset (NDFileHDF5.cpp:2715, 2785-2788): description,
    /// source, and the source-type string. Captured at create time because the
    /// source NDArray is gone by flush.
    description: String,
    source: String,
    source_type: String,
    data_type: NDAttrDataType,
    /// C `NDFileHDF5AttributeDataset::isUndefined_`
    /// (`typeAsHdf`'s `default:` arm, NDFileHDF5AttributeDataset.cpp:366-370).
    /// Fixed for the dataset's whole life: an attribute carrying no value when
    /// the file opens gets a float32 dataset whose `epicsNAN` fill no frame
    /// ever overwrites, because every element write is gated on
    /// `!isUndefined_` (`:160`).
    undefined: bool,
    /// Parent group (no leading `/`; empty is the file root) and dataset
    /// name.
    group: String,
    dset_name: String,
    /// C `whenToSave_`: the layout dataset's `when`, else `OnFrame`.
    when: LayoutWhen,
    shape: AttrShape,
    /// The frame offsets, outermost first, a positioned write puts this
    /// dataset's element at (C `writeAttributeDataset(…, offsets, …, indexed)`,
    /// NDFileHDF5AttributeDataset.cpp:176-189): one for an index dataset,
    /// every axis of a dimAttDatasets grid, none for a scalar or a plain
    /// series.
    offset_axes: Vec<usize>,
    /// C `dims_`: 1 on each axis until an element lands further out.
    extent: Vec<u64>,
    sink: AttrSink,
    /// Elements written through `sink` (C `nextRecord_`).
    count: usize,
}

/// C `NDFileHDF5AttributeDataset` geometry: `configureDims` or, under
/// `HDF5_dimAttDatasets`, `configureDimsFromDataset`
/// (NDFileHDF5AttributeDataset.cpp:231-311).
#[derive(Clone, Debug, PartialEq)]
enum AttrShape {
    /// One element per write along an unlimited axis, `chunk` deep.
    Series { chunk: u64 },
    /// The extra-dimension grid `dims` (outermost first), unlimited on every
    /// axis, filled in the detector dataset's odometer order.
    Grid { dims: Vec<u64>, chunk: Vec<u64> },
    /// A Single file's rank-0 dataset: the frame has no frame axis.
    Scalar,
}

/// Where an attribute dataset's per-frame elements go. Both files make their
/// datasets at the open, as C does (NDFileHDF5.cpp:297-326).
enum AttrSink {
    /// The open has not made the dataset.
    Unmade,
    /// An [`AttrShape::Series`] of a standard file, and its rows.
    Rows {
        ds: rust_hdf5::H5Dataset,
        rows: RowTail,
    },
    /// An [`AttrShape::Grid`] of a standard file, as [`Self::SwmrGrid`].
    Grid {
        ds: rust_hdf5::H5Dataset,
        cells: Vec<u8>,
        dirty: std::collections::BTreeSet<Vec<u64>>,
    },
    /// An [`AttrShape::Scalar`] of a standard file, as [`Self::SwmrScalar`].
    Scalar(rust_hdf5::H5Dataset),
    /// SWMR path: the writer's streaming dataset, appended frame by frame.
    Swmr(usize),
    /// SWMR path of an [`AttrShape::Grid`]: the writer's grid dataset, the
    /// grid up to its last cell written (fill where nothing landed), and the
    /// chunks changed since [`AttributeDataset::write_held`] last wrote them.
    SwmrGrid {
        index: usize,
        cells: Vec<u8>,
        dirty: std::collections::BTreeSet<Vec<u64>>,
    },
    /// SWMR path of an [`AttrShape::Scalar`]: C's contiguous rank-0 dataset,
    /// rewritten whole by each element.
    SwmrScalar(usize),
}

/// The index in a row-major grid of `dims` of the cell at `coords`; `None`
/// past the grid's edge, and past any index there is.
fn grid_index(coords: impl IntoIterator<Item = u64>, dims: &[u64]) -> Option<usize> {
    let mut at = coords.into_iter().zip(dims);
    let lin = at.try_fold(0u64, |lin, (x, &d)| {
        (x < d).then(|| lin.checked_mul(d)?.checked_add(x))?
    })?;
    usize::try_from(lin).ok()
}

/// A dataset of either file, written by whole chunks.
enum ChunkTarget<'a> {
    File(&'a rust_hdf5::H5Dataset),
    Swmr(SwmrDataset<'a>),
}

impl ChunkTarget<'_> {
    fn write_chunk_at(&mut self, coords: &[u64], chunk: &[u8]) -> ADResult<()> {
        match (self, coords) {
            // `write_chunk_at` grows the extent over the chunk's padding, and
            // cutting it back reads the chunk into memory.
            (Self::File(ds), &[at]) => ds.write_chunk(at, chunk),
            (Self::File(ds), _) => ds.write_chunk_at(coords, chunk),
            (Self::Swmr(SwmrDataset(writer, index)), _) => {
                writer.write_chunk_at(*index, coords, chunk)
            }
        }
        .map_err(|e| ADError::UnsupportedConversion(format!("HDF5 chunk write error: {e}")))
    }

    fn set_extent(&mut self, dims: &[u64]) -> ADResult<()> {
        match self {
            Self::File(ds) => ds.set_extent(dims),
            Self::Swmr(SwmrDataset(writer, index)) => writer.set_extent(*index, dims),
        }
        .map_err(|e| ADError::UnsupportedConversion(format!("HDF5 extent error: {e}")))
    }
}

/// The rows of a dataset that grows along its first axis: those not in the
/// file yet, in a standard file less than a chunk unless a write was refused,
/// in a SWMR file all that it keeps.
struct RowTail {
    /// Rows to a chunk, and a row's elements, one axis or none.
    chunk: u64,
    row: Option<u64>,
    row_bytes: usize,
    /// Chunks in the file.
    written: u64,
    held: Vec<u8>,
}

impl RowTail {
    fn new(chunk: u64, row: Option<u64>, element: usize) -> Self {
        Self {
            chunk,
            row,
            row_bytes: row.unwrap_or(1) as usize * element,
            written: 0,
            held: Vec::new(),
        }
    }

    fn hold(&mut self, row: &[u8]) -> ADResult<()> {
        try_reserve(&mut self.held, row.len())?;
        self.held.extend_from_slice(row);
        Ok(())
    }

    /// Past `usize`, a chunk no memory holds and no rows make whole.
    fn chunk_bytes(&self) -> usize {
        (self.chunk as usize).saturating_mul(self.row_bytes)
    }

    /// Write each whole chunk held; from one that fails on they stay held.
    fn write_whole(&mut self, target: &mut ChunkTarget) -> ADResult<()> {
        let chunk = self.chunk_bytes();
        let first = self.written;
        let mut whole = 0;
        let written = self.held.chunks_exact(chunk).try_for_each(|rows| {
            let at = first + whole;
            target.write_chunk_at(&self.at(at, 0), rows)?;
            // A SWMR chunk is past the extent until this.
            target.set_extent(&self.at((at + 1) * self.chunk, self.row.unwrap_or(0)))?;
            whole += 1;
            Ok(())
        });
        self.held.drain(..whole as usize * chunk);
        self.written = first + whole;
        written
    }

    /// Write every row held, the last chunk zero-padded, and end the extent
    /// after the last row.
    fn write_all(&mut self, target: &mut ChunkTarget) -> ADResult<()> {
        self.write_whole(target)?;
        let held = self.held.len();
        if held > 0 {
            // Zeroed pages take memory only where the rows are copied in.
            let mut last = try_zeroed(self.chunk_bytes())?;
            last[..held].copy_from_slice(&self.held);
            target.write_chunk_at(&self.at(self.written, 0), &last)?;
        }
        let rows = self.written * self.chunk + (held / self.row_bytes) as u64;
        target.set_extent(&self.at(rows, self.row.unwrap_or(0)))
    }

    /// `first` on the growing axis, and `rest` on a row's own.
    fn at(&self, first: u64, rest: u64) -> Vec<u64> {
        std::iter::once(first)
            .chain(self.row.map(|_| rest))
            .collect()
    }
}

/// The cell of the grid `dims` after `count` others, in C's order
/// (`extendDataSet`, NDFileHDF5Dataset.cpp:137-157). C goes round to the
/// first cell again; past the last there is none to write without losing
/// another's data.
fn next_cell(count: usize, dims: &[u64]) -> ADResult<Vec<u64>> {
    let total = dims.iter().fold(1u64, |n, &d| n.saturating_mul(d));
    if count as u64 >= total {
        return Err(ADError::UnsupportedConversion(format!(
            "HDF5 extra-dimension capacity exceeded: frame {count} >= {total}"
        )));
    }
    Ok(Hdf5Writer::unravel(count as u64, dims))
}

/// The element `cell` of `cells`, which grows by `fill` to hold it.
fn cell_mut<'a>(cells: &'a mut Vec<u8>, cell: usize, fill: &[u8]) -> ADResult<&'a mut [u8]> {
    let end = checked_product([cell.saturating_add(1), fill.len()])?;
    try_reserve(cells, end.saturating_sub(cells.len()))?;
    while cells.len() < end {
        cells.extend_from_slice(fill);
    }
    Ok(&mut cells[end - fill.len()..end])
}

/// The chunk at `coords` of the grid `cells`, `fill` past its last cell and
/// past the grid's edge.
fn grid_tile(
    cells: &[u8],
    dims: &[u64],
    chunk: &[u64],
    coords: &[u64],
    fill: &[u8],
) -> ADResult<Vec<u8>> {
    let n = checked_product(chunk.iter().map(|&c| c as usize))?;
    let mut tile = try_with_capacity(checked_product([n, fill.len()])?)?;
    for i in 0..n as u64 {
        let within = Hdf5Writer::unravel(i, chunk);
        let at = within.iter().zip(coords.iter().zip(chunk));
        let cell = grid_index(at.map(|(&p, (&c, &ch))| c * ch + p), dims);
        let held = cell.and_then(|cell| cells.chunks_exact(fill.len()).nth(cell));
        tile.extend_from_slice(held.unwrap_or(fill));
    }
    Ok(tile)
}

/// The one way the SWMR writer flushes: the grid chunks changed since the
/// last flush are written first, so a reader never sees a grid lag its data.
/// A failure carries the line C prints for each of `detectors`, the datasets
/// it was asked to flush (`NDFileHDF5Dataset::flushDataset`,
/// NDFileHDF5Dataset.cpp:395-400).
fn flush_swmr_writer<'a>(
    attr_datasets: &mut [AttributeDataset],
    writer: &mut SwmrFileWriter,
    detectors: impl Iterator<Item = &'a str>,
) -> ADResult<()> {
    let grids = write_held_attributes(attr_datasets, Some(writer));
    let flushed = writer
        .flush()
        .map_err(|e| ADError::UnsupportedConversion(format!("SWMR flush error: {e}")));
    grids.and(flushed).map_err(|e| ADError::Reported {
        lines: detectors
            .map(|name| {
                format!(
                    "NDFileHDF5Dataset::flushDataset ERROR Unable to flush the dataset [{name}]\n"
                )
            })
            .collect(),
        message: e.to_string(),
        cause: Some(e.to_string()),
    })
}

/// [`AttributeDataset::write_held`] on each dataset, whatever another's came
/// to; the first failure is returned. A close needs no flush after it:
/// finalizing the file writes every changed chunk index, syncing only by the
/// close rule.
fn write_held_attributes(
    attr_datasets: &mut [AttributeDataset],
    mut swmr: Option<&mut SwmrFileWriter>,
) -> ADResult<()> {
    attr_datasets
        .iter_mut()
        .map(|ad| ad.write_held(swmr.as_deref_mut()))
        .fold(Ok(()), keep_first)
}

/// C `writeAttributeDataset(whenToSave, positionMode, offsets)`
/// (NDFileHDF5.cpp:2927-2995): every dataset saved at `when` takes one
/// element, read out of the sticky file list (`pFileAttributes->find`, :2957);
/// a miss is skipped as C's `continue`. With the frame's `offsets` the element
/// goes to its position, else to the next odometer slot. `swmr` is the writer
/// that owns every `AttrSink::Swmr` dataset. A dataset that refuses its
/// element costs none of the others theirs; the first failure is returned.
fn write_attribute_datasets(
    attr_datasets: &mut [AttributeDataset],
    file_attributes: &FileAttributes,
    when: LayoutWhen,
    offsets: Option<&[u64]>,
    mut swmr: Option<&mut SwmrFileWriter>,
) -> ADResult<()> {
    attr_datasets
        .iter_mut()
        .filter(|ad| ad.when == when)
        .filter_map(|ad| {
            let element = ad.element(&file_attributes.get(&ad.name)?.value);
            let at = offsets.and_then(|o| ad.position(o));
            Some(ad.put(&element, at, swmr.as_deref_mut()))
        })
        .fold(Ok(()), keep_first)
}

/// C's attribute dataset starts at extent 1 and its first write fills that
/// slot (NDFileHDF5AttributeDataset.cpp:255), so one never written closes
/// holding a single fill element.
fn pad_unwritten_attribute_datasets(
    attr_datasets: &mut [AttributeDataset],
    mut swmr: Option<&mut SwmrFileWriter>,
) -> ADResult<()> {
    attr_datasets
        .iter_mut()
        .filter(|ad| ad.count == 0)
        .map(|ad| ad.put(&ad.fill(), None, swmr.as_deref_mut()))
        .fold(Ok(()), keep_first)
}

/// C `NDAttribute` source-type string (NDAttribute.cpp:49-62), recorded as the
/// `NDAttrSourceType` HDF5 attribute on each NDAttribute dataset.
fn nd_attr_source_type_string(source: &NDAttrSource) -> &'static str {
    match source {
        NDAttrSource::Driver => "NDAttrSourceDriver",
        NDAttrSource::Param { .. } => "NDAttrSourceParam",
        NDAttrSource::EpicsPV(_) => "NDAttrSourceEPICSPV",
        NDAttrSource::Function(_) => "NDAttrSourceFunct",
        NDAttrSource::Constant(_) => "NDAttrSourceConst",
        NDAttrSource::Undefined => "Undefined",
    }
}

impl AttributeDataset {
    fn new(
        attr: &NDAttribute,
        group: String,
        dset_name: String,
        when: LayoutWhen,
        shape: AttrShape,
        offset_axes: Vec<usize>,
    ) -> Self {
        // C decides the HDF5 datatype and the fill value ONCE, from the
        // attribute's type at file-open: `createDataset` calls `typeAsHdf`
        // (NDFileHDF5AttributeDataset.cpp:73-97) and the type came from
        // `ndAttr->getDataType()` when the node was constructed
        // (NDFileHDF5.cpp:2797, :2830). Nothing re-runs it, so a concrete
        // value arriving in a later frame cannot change either. An attribute
        // with no type takes the `default:` arm — `H5T_NATIVE_FLOAT` with an
        // `epicsNAN` fill (`:366-370`) — not the type of whichever value
        // happens to arrive first.
        let value = attr.typed_value();
        let undefined = matches!(*value, NDAttrValue::Undefined);
        Self {
            name: attr.name.clone(),
            description: attr.description.clone(),
            source: attr.source.source_string().to_string(),
            source_type: nd_attr_source_type_string(&attr.source).to_string(),
            data_type: if undefined {
                NDAttrDataType::Float32
            } else {
                value.data_type()
            },
            undefined,
            group,
            dset_name,
            when,
            extent: match &shape {
                AttrShape::Series { .. } => vec![1],
                AttrShape::Grid { dims, .. } => vec![1; dims.len()],
                AttrShape::Scalar => Vec::new(),
            },
            shape,
            offset_axes,
            sink: AttrSink::Unmade,
            count: 0,
        }
    }

    /// This dataset's element position for a frame at `offsets`, or `None`
    /// when the frame does not place it.
    fn position(&self, offsets: &[u64]) -> Option<Vec<u64>> {
        if self.offset_axes.is_empty() {
            return None;
        }
        self.offset_axes
            .iter()
            .map(|&i| offsets.get(i).copied())
            .collect()
    }

    /// Write `element` at `at`, or at the next odometer slot (C
    /// `extendDataSet()`, NDFileHDF5AttributeDataset.cpp:376-412).
    fn put(
        &mut self,
        element: &[u8],
        at: Option<Vec<u64>>,
        swmr: Option<&mut SwmrFileWriter>,
    ) -> ADResult<()> {
        let coords = match (at, &self.shape) {
            (Some(at), _) => at,
            (None, AttrShape::Series { .. }) => vec![self.count as u64],
            (None, AttrShape::Grid { dims, .. }) => next_cell(self.count, dims)?,
            (None, AttrShape::Scalar) => Vec::new(),
        };
        let fill = match self.shape {
            AttrShape::Grid { .. } => self.fill(),
            _ => Vec::new(),
        };
        match (&mut self.sink, swmr) {
            (AttrSink::Rows { ds, rows }, _) => {
                rows.hold(element)?;
                // C drops the write's status (NDFileHDF5.cpp:2968-2990). A
                // refused chunk stays held, and the close reports it.
                let _ = rows.write_whole(&mut ChunkTarget::File(ds));
            }
            // A stream only appends; PositionMode is fixed at open, so a
            // positioned series is a grid.
            (AttrSink::Swmr(index), Some(writer)) => {
                writer.append_frame(*index, element).map_err(|e| {
                    ADError::UnsupportedConversion(format!("SWMR attribute append error: {e}"))
                })?
            }
            // Its chunk is written by the next `write_held`.
            (AttrSink::Grid { cells, dirty, .. } | AttrSink::SwmrGrid { cells, dirty, .. }, _) => {
                let AttrShape::Grid { dims, chunk } = &self.shape else {
                    unreachable!("a grid sink holds a Grid shape");
                };
                if coords.iter().zip(dims).any(|(c, d)| c >= d) {
                    return Err(ADError::UnsupportedConversion(format!(
                        "attribute {} position {coords:?} is past its grid {dims:?}",
                        self.name
                    )));
                }
                let cell = grid_index(coords.iter().copied(), dims).unwrap_or(usize::MAX);
                cell_mut(cells, cell, &fill)?.copy_from_slice(element);
                dirty.insert(coords.iter().zip(chunk).map(|(p, c)| p / c).collect());
            }
            (AttrSink::Scalar(ds), _) => ds.write_raw_bytes(element).map_err(|e| {
                ADError::UnsupportedConversion(format!("HDF5 attribute write error: {e}"))
            })?,
            (AttrSink::SwmrScalar(index), Some(writer)) => {
                writer.write_dataset_raw(*index, element).map_err(|e| {
                    ADError::UnsupportedConversion(format!("SWMR attribute write error: {e}"))
                })?
            }
            (AttrSink::Swmr(_) | AttrSink::SwmrScalar(_) | AttrSink::Unmade, _) => {
                return Err(ADError::UnsupportedConversion(
                    "attribute dataset written without its file".into(),
                ));
            }
        }
        for (e, c) in self.extent.iter_mut().zip(&coords) {
            *e = (*e).max(c + 1);
        }
        self.count += 1;
        Ok(())
    }

    /// Write what the file does not have yet: a standard series' rows short
    /// of a chunk, a grid's chunks changed since the last write, and the
    /// extent. A chunk that fails stays held, for the next flush or the
    /// close, and stops none of the others; the first failure is returned.
    fn write_held(&mut self, swmr: Option<&mut SwmrFileWriter>) -> ADResult<()> {
        let fill = self.fill();
        let (mut target, cells, dirty) = match (&mut self.sink, swmr) {
            (AttrSink::Rows { ds, rows }, _) => {
                return rows.write_all(&mut ChunkTarget::File(ds));
            }
            (AttrSink::Grid { ds, cells, dirty }, _) => (ChunkTarget::File(ds), cells, dirty),
            (
                AttrSink::SwmrGrid {
                    index,
                    cells,
                    dirty,
                },
                Some(writer),
            ) => (ChunkTarget::Swmr(SwmrDataset(writer, *index)), cells, dirty),
            _ => return Ok(()),
        };
        let AttrShape::Grid { dims, chunk } = &self.shape else {
            unreachable!("a grid sink holds a Grid shape");
        };
        let mut failure = None;
        let mut store = |coords: &[u64]| -> ADResult<()> {
            let tile = grid_tile(cells, dims, chunk, coords, &fill)?;
            target.write_chunk_at(coords, &tile)
        };
        dirty.retain(|coords| match store(coords) {
            Ok(()) => false,
            Err(e) => {
                failure.get_or_insert(e);
                true
            }
        });
        if let Err(e) = target.set_extent(&self.extent) {
            failure.get_or_insert(e);
        }
        failure.map_or(Ok(()), Err)
    }

    /// The dataset in `group` of a standard file.
    fn create(&self, group: &rust_hdf5::H5Group) -> ADResult<rust_hdf5::H5Dataset> {
        let new = group
            .new_dataset::<u8>()
            .datatype(self.datatype())
            .fill_value_bytes(&self.fill());
        match &self.shape {
            AttrShape::Series { chunk } => new.shape([1]).chunk(&[*chunk]).max_shape(&[None]),
            AttrShape::Grid { dims, chunk } => new
                .shape(vec![1; dims.len()])
                .chunk(chunk)
                .max_shape(&vec![None; dims.len()]),
            AttrShape::Scalar => new.scalar(),
        }
        .create(&self.dset_name)
        .map_err(|e| ADError::UnsupportedConversion(format!("HDF5 attribute dataset error: {e}")))
    }

    /// Dataset path, without the leading `/`.
    fn path(&self) -> String {
        if self.group.is_empty() {
            self.dset_name.clone()
        } else {
            format!("{}/{}", self.group, self.dset_name)
        }
    }

    /// Element byte width for this attribute's numeric type. Strings are
    /// stored as a fixed-width field (matching C++ `MAX_ATTRIBUTE_STRING_SIZE`).
    fn element_size(&self) -> usize {
        match self.data_type {
            NDAttrDataType::Int8 | NDAttrDataType::UInt8 => 1,
            NDAttrDataType::Int16 | NDAttrDataType::UInt16 => 2,
            NDAttrDataType::Int32 | NDAttrDataType::UInt32 | NDAttrDataType::Float32 => 4,
            NDAttrDataType::Int64 | NDAttrDataType::UInt64 | NDAttrDataType::Float64 => 8,
            NDAttrDataType::String => MAX_ATTRIBUTE_STRING_SIZE,
        }
    }

    /// The HDF5 datatype C's `typeAsHdf` picks (NDFileHDF5AttributeDataset.cpp:
    /// 313-372).
    fn datatype(&self) -> rust_hdf5::format::messages::datatype::DatatypeMessage {
        use rust_hdf5::types::H5Type;
        match self.data_type {
            NDAttrDataType::Int8 => i8::hdf5_type(),
            NDAttrDataType::UInt8 => u8::hdf5_type(),
            NDAttrDataType::Int16 => i16::hdf5_type(),
            NDAttrDataType::UInt16 => u16::hdf5_type(),
            NDAttrDataType::Int32 => i32::hdf5_type(),
            NDAttrDataType::UInt32 => u32::hdf5_type(),
            NDAttrDataType::Int64 => i64::hdf5_type(),
            NDAttrDataType::UInt64 => u64::hdf5_type(),
            NDAttrDataType::Float32 => f32::hdf5_type(),
            NDAttrDataType::Float64 => f64::hdf5_type(),
            NDAttrDataType::String => FixedStr256::hdf5_type(),
        }
    }

    /// The fill `typeAsHdf` installs: 0, or `epicsNAN` for an undefined
    /// attribute.
    fn fill(&self) -> Vec<u8> {
        if self.undefined {
            f32::NAN.to_le_bytes().to_vec()
        } else {
            vec![0u8; self.element_size()]
        }
    }

    /// One frame's value, encoded to the dataset's native type.
    fn element(&self, value: &NDAttrValue) -> Vec<u8> {
        if self.undefined {
            // C never writes an element into an undefined dataset, so the
            // `epicsNAN` fill installed by `H5Pset_fill_value`
            // (NDFileHDF5AttributeDataset.cpp:106) stands for every frame.
            // The port emits the fill explicitly; on disk and to a reader the
            // two are the same bytes.
            return self.fill();
        }
        let es = self.element_size();
        let mut bytes = vec![0u8; es];
        // A frame without a value is NaN in a float dataset, where C writes
        // the 0 its `memset` leaves (NDFileHDF5AttributeDataset.cpp:149-151).
        let float = match value {
            NDAttrValue::Undefined => f64::NAN,
            value => value.as_f64().unwrap_or(0.0),
        };
        match self.data_type {
            NDAttrDataType::Int8 => bytes[0] = value.as_i64().unwrap_or(0) as i8 as u8,
            NDAttrDataType::UInt8 => bytes[0] = value.as_i64().unwrap_or(0) as u8,
            NDAttrDataType::Int16 => {
                bytes.copy_from_slice(&(value.as_i64().unwrap_or(0) as i16).to_le_bytes())
            }
            NDAttrDataType::UInt16 => {
                bytes.copy_from_slice(&(value.as_i64().unwrap_or(0) as u16).to_le_bytes())
            }
            NDAttrDataType::Int32 => {
                bytes.copy_from_slice(&(value.as_i64().unwrap_or(0) as i32).to_le_bytes())
            }
            NDAttrDataType::UInt32 => {
                bytes.copy_from_slice(&(value.as_i64().unwrap_or(0) as u32).to_le_bytes())
            }
            NDAttrDataType::Int64 => {
                bytes.copy_from_slice(&(value.as_i64().unwrap_or(0)).to_le_bytes())
            }
            NDAttrDataType::UInt64 => {
                bytes.copy_from_slice(&(value.as_i64().unwrap_or(0) as u64).to_le_bytes())
            }
            NDAttrDataType::Float32 => bytes.copy_from_slice(&(float as f32).to_le_bytes()),
            NDAttrDataType::Float64 => bytes.copy_from_slice(&float.to_le_bytes()),
            NDAttrDataType::String => {
                let s = value.as_string();
                let src = s.as_bytes();
                let n = src.len().min(es - 1);
                bytes[..n].copy_from_slice(&src[..n]);
            }
        }
        bytes
    }
}

/// Fixed string field width for string-typed attribute datasets
/// (C++ `MAX_ATTRIBUTE_STRING_SIZE`).
const MAX_ATTRIBUTE_STRING_SIZE: usize = 256;

/// Element marker for a 256-byte fixed-length HDF5 string attribute dataset.
///
/// C `NDFileHDF5AttributeDataset.cpp:321-323` stores a string-valued
/// NDAttribute as a rank-1 dataset whose element datatype is `H5T_C_S1` sized
/// to `MAX_ATTRIBUTE_STRING_SIZE` bytes (null-terminated, ASCII). Implementing
/// `H5Type` so `hdf5_type()` returns that fixed-length string datatype lets the
/// high-level dataset builder emit `H5T_STR_NULLTERM` strings rather than a 2-D
/// `H5T_STD_U8LE` byte array. The element is byte-identical to the raw 256-byte
/// field already accumulated per frame, so the existing byte-oriented write
/// path is reused unchanged.
#[derive(Clone, Copy)]
#[repr(transparent)]
struct FixedStr256([u8; MAX_ATTRIBUTE_STRING_SIZE]);

// SAFETY: a byte array, every byte of it initialized and any bytes valid.
unsafe impl rust_hdf5::types::H5Type for FixedStr256 {
    fn hdf5_type() -> rust_hdf5::format::messages::datatype::DatatypeMessage {
        rust_hdf5::format::messages::datatype::DatatypeMessage::fixed_string(
            MAX_ATTRIBUTE_STRING_SIZE as u32,
        )
    }

    fn element_size() -> usize {
        MAX_ATTRIBUTE_STRING_SIZE
    }
}

/// Write state for one detector-source dataset (C `NDFileHDF5Dataset` held in
/// `detDataMap`). Each `<dataset source="detector">` node gets its own live
/// dataset handle, leading-axis frame counter, and partial chunk band so
/// `detector_data_destination` routing can send frames to different datasets,
/// each extending independently. The on-disk datatype/dataspace/frame shape are
/// shared (set from the first frame) and live on `Hdf5Writer`.
struct DetectorDataset<D> {
    /// The dataset: a standard file's live handle, retained across frames so
    /// the leading dimension can be extended (`H5File::dataset` cannot
    /// re-open a dataset in write mode), or a SWMR writer's dataset index.
    ds: D,
    /// The leaf name C's messages give it (`name_`).
    name: String,
    /// Frames routed to THIS dataset — its leading-axis index and final extent.
    frame_count: usize,
    /// Frames buffered for THIS dataset until a `nFramesChunks`-deep chunk
    /// band fills. With one frame per chunk this holds at most one frame.
    frame_band: FrameBand,
    /// The extent of the leading axes this port places frames on, C `dims_`:
    /// 1 each until a frame lands further out. A SWMR stream has none; its
    /// writer extends the frame axis.
    extent: Vec<u64>,
}

/// The file's detector datasets, C `detDataMap`: a frame reaches its own by
/// the index [`Detectors::destination`] gives, and keys are looked up only
/// there and at open and close.
struct Detectors<D> {
    datasets: Vec<DetectorDataset<D>>,
    index: std::collections::HashMap<String, usize>,
    /// `defDsetName`'s.
    default: usize,
}

impl<D> Detectors<D> {
    /// The datasets `created` made, by full name in creation order, each
    /// placing frames on `lead_axes` leading axes; `default` indexes
    /// `defDsetName`.
    fn new(created: Vec<(String, D)>, default: usize, shape: &OpenShape, lead_axes: usize) -> Self {
        let mut index = std::collections::HashMap::with_capacity(created.len());
        let datasets = created
            .into_iter()
            .enumerate()
            .map(|(i, (key, ds))| {
                let name = key.rsplit('/').next().unwrap_or_default().to_owned();
                index.insert(key, i);
                DetectorDataset {
                    ds,
                    name,
                    frame_count: 0,
                    frame_band: FrameBand::new(shape),
                    extent: vec![1; lead_axes],
                }
            })
            .collect();
        Self {
            datasets,
            index,
            default,
        }
    }

    /// C `writeFile`'s destination: the dataset `named` names, else
    /// `defDsetName` (NDFileHDF5.cpp:1450-1464).
    fn destination(&self, named: Option<&str>) -> Destination {
        let index = named
            .and_then(|key| self.index.get(key).copied())
            .unwrap_or(self.default);
        Destination {
            index,
            elsewhere: index != self.default,
        }
    }

    fn get(&self, key: &str) -> Option<&DetectorDataset<D>> {
        self.index.get(key).map(|&i| &self.datasets[i])
    }
}

/// The frames of one chunk band of a dataset, as the little-endian words of
/// the stored width the dataset holds. A band of one frame whose bytes
/// already are those words is the array's own bytes; a deeper band, a
/// widened element or a big-endian host stages its frames back to back in a
/// buffer `clear` keeps, so a steady stream stages without a buffer per frame.
struct FrameBand {
    bytes: Vec<u8>,
    frames: usize,
    /// Elements of the open-time frame, and bytes of each on disk.
    elements: usize,
    stored: usize,
}

impl FrameBand {
    fn new(shape: &OpenShape) -> Self {
        Self {
            bytes: Vec::new(),
            frames: 0,
            elements: shape.frame_dims.iter().product::<u64>() as usize,
            stored: shape.elem_size,
        }
    }

    /// Add the open-time frame from the front of `data` to a band of `depth`
    /// frames, and give the band's bytes once it holds `depth`. The frame is
    /// read as C's `H5Dwrite` of the open-time memspace reads it: isFrameValid
    /// checks only element width and X/Y size (NDPluginFile.cpp:665-703), so a
    /// frame larger in another dimension gets here. A shorter one, which
    /// `H5Dwrite` would read past, is refused.
    /// A full band is handed out once: it is no longer staged, so a band
    /// whose write fails is lost rather than written again at the close.
    fn add<'a>(&'a mut self, data: &'a NDDataBuffer, depth: usize) -> ADResult<Option<&'a [u8]>> {
        if depth == 1 {
            return self.one(data).map(Some);
        }
        self.check(data)?;
        if self.frames == 0 {
            self.bytes.clear();
        }
        try_reserve(&mut self.bytes, self.elements * self.stored)?;
        extend_le(data, self.elements, self.stored, &mut self.bytes);
        self.frames += 1;
        if self.frames < depth {
            return Ok(None);
        }
        self.frames = 0;
        Ok(Some(&self.bytes))
    }

    /// The frames of a partial band, handed out once as a full one is.
    fn rest(&mut self) -> Option<&[u8]> {
        if self.frames == 0 {
            return None;
        }
        self.frames = 0;
        Some(&self.bytes)
    }

    /// A band of the one frame at the front of `data`, which leaves no frame
    /// pending.
    fn one<'a>(&'a mut self, data: &'a NDDataBuffer) -> ADResult<&'a [u8]> {
        self.check(data)?;
        let len = self.elements * self.stored;
        if stored_as_is(data.data_type().element_size(), self.stored, LITTLE_ENDIAN) {
            return Ok(&data.as_u8_slice()[..len]);
        }
        self.bytes.clear();
        extend_le(data, self.elements, self.stored, &mut self.bytes);
        Ok(&self.bytes)
    }

    fn check(&self, data: &NDDataBuffer) -> ADResult<()> {
        if data.len() < self.elements {
            return Err(ADError::UnsupportedConversion(format!(
                "HDF5 frame of {} elements is shorter than the open-time frame of {}",
                data.len(),
                self.elements
            )));
        }
        Ok(())
    }
}

/// One more of the steps that all run whatever the others gave, as a file's
/// end or one flush of its attribute datasets: the first failure is theirs,
/// and a later one goes to stderr, where C's HDF5 prints each call that fails.
fn keep_first(so_far: ADResult<()>, step: ADResult<()>) -> ADResult<()> {
    match (so_far, step) {
        (Ok(()), step) => step,
        (Err(first), Err(later)) => {
            epics_base_rs::stderr_println!("NDFileHDF5: {later}");
            Err(first)
        }
        (so_far, Ok(())) => so_far,
    }
}

/// A writer's file, standard or SWMR. However it is let go, by `close` or
/// dropped on a failed open, close or write, it is finalized by the one
/// `AD_HDF5_FSYNC_ON_CLOSE` rule: rust-hdf5's own drop would always sync.
struct OpenFile<F: Closes> {
    /// The file and the hold its create took, until the finalizer.
    file: Option<(F, HeldFile)>,
    fsync: bool,
}

/// rust-hdf5's two closes of a writer, with and without the final syncs.
trait Closes {
    fn close_by(self, fsync: bool) -> rust_hdf5::Result<()>;
}

impl Closes for H5File {
    fn close_by(self, fsync: bool) -> rust_hdf5::Result<()> {
        if fsync {
            self.close()
        } else {
            self.close_no_sync()
        }
    }
}

impl Closes for Box<SwmrFileWriter> {
    fn close_by(self, fsync: bool) -> rust_hdf5::Result<()> {
        if fsync {
            self.close()
        } else {
            self.close_no_sync()
        }
    }
}

impl<F: Closes> OpenFile<F> {
    fn new(file: F, fsync: bool, held: HeldFile) -> Self {
        Self {
            file: Some((file, held)),
            fsync,
        }
    }

    fn close(mut self) -> rust_hdf5::Result<()> {
        self.finalize()
    }

    fn finalize(&mut self) -> rust_hdf5::Result<()> {
        // `_held`, not `_`: the hold outlives the close.
        let Some((file, _held)) = self.file.take() else {
            return Ok(());
        };
        file.close_by(self.fsync)
    }
}

impl<F: Closes> std::ops::Deref for OpenFile<F> {
    type Target = F;

    fn deref(&self) -> &F {
        &self.file.as_ref().expect("only finalize takes the file").0
    }
}

impl<F: Closes> std::ops::DerefMut for OpenFile<F> {
    fn deref_mut(&mut self) -> &mut F {
        &mut self.file.as_mut().expect("only finalize takes the file").0
    }
}

impl<F: Closes> Drop for OpenFile<F> {
    fn drop(&mut self) {
        if let Err(e) = self.finalize() {
            epics_base_rs::stderr_println!("NDFileHDF5: finalizing the HDF5 file failed: {e}");
        }
    }
}

/// C's `this->file != 0`, against which `writeInt32` refuses the settings
/// that shape a file (NDFileHDF5.cpp:1764-2076). The port reads it without
/// the writer's lock; only a [`FileClaim`] holds it.
#[derive(Clone, Default)]
struct FileOpen(Arc<AtomicUsize>);

impl FileOpen {
    fn is_held(&self) -> bool {
        self.0.load(Ordering::SeqCst) > 0
    }

    /// A count, not a flag: a file opened over an open one must not be
    /// released by the old file's claim.
    fn claim(&self) -> FileClaim {
        self.0.fetch_add(1, Ordering::SeqCst);
        FileClaim(self.clone())
    }
}

/// The writer's hold on [`FileOpen`], taken where an open reads its settings
/// and carried by the [`Hdf5Handle`] it builds, so a failed open, the end of
/// a close and an abort all release it by dropping the file.
struct FileClaim(FileOpen);

/// How a file ends: closed (C `closeFile`), or aborted after a frame's
/// dataset step failed (`writeFile`, NDFileHDF5.cpp:1519-1557).
#[derive(Clone, Copy, PartialEq)]
enum Ending {
    Closed,
    Aborted,
}

impl Drop for FileClaim {
    fn drop(&mut self) {
        self.0.0.fetch_sub(1, Ordering::SeqCst);
    }
}

/// Internal handle: either a standard H5File or a SWMR streaming writer.
enum Hdf5Handle {
    Standard {
        _claim: FileClaim,
        file: OpenFile<H5File>,
        /// Detector image datasets keyed by C full name (leading slash) — the
        /// C `detDataMap`. Created at open; one entry for the
        /// common single-`<dataset source="detector">` layout.
        detectors: Detectors<rust_hdf5::H5Dataset>,
        /// The fixed leading axes the datasets were created with, outermost
        /// first, or `None` when the one frame axis extends: C's
        /// `virtualdims`, fixed from open until close.
        leading: Option<Vec<u64>>,
        /// The performance `timestamp` dataset and its rows, when
        /// StorePerform was set at open.
        perf: Option<(rust_hdf5::H5Dataset, RowTail)>,
        shape: OpenShape,
    },
    Swmr {
        _claim: FileClaim,
        // Boxed: `SwmrFileWriter` is much larger than the `Standard` variant.
        writer: OpenFile<Box<SwmrFileWriter>>,
        /// The writer's detector datasets, as the standard file's.
        detectors: Detectors<usize>,
        /// True only when a compression type was requested but no filter
        /// pipeline could be built for it; false when compression is applied.
        compression_dropped: bool,
        /// `Some` when the detector datasets are fixed multi-extra-dimension
        /// grids (`HDF5_nExtraDims >= 1`): frames are placed at
        /// odometer positions via `write_chunks_at`. `None` for the common
        /// single frame-axis case, which streams via `append_frame`.
        grid: Option<SwmrGridLayout>,
        /// The performance dataset, as the standard file's.
        perf: Option<(usize, RowTail)>,
        shape: OpenShape,
    },
}

impl Hdf5Handle {
    fn performance(&mut self) -> Option<(&mut RowTail, ChunkTarget<'_>)> {
        match self {
            Self::Standard { perf, .. } => {
                let (ds, rows) = perf.as_mut()?;
                Some((rows, ChunkTarget::File(ds)))
            }
            Self::Swmr { perf, writer, .. } => {
                let (index, rows) = perf.as_mut()?;
                Some((rows, ChunkTarget::Swmr(SwmrDataset(writer, *index))))
            }
        }
    }

    fn destination(&self, named: Option<&str>) -> Destination {
        match self {
            Self::Standard { detectors, .. } => detectors.destination(named),
            Self::Swmr { detectors, .. } => detectors.destination(named),
        }
    }
}

/// Where a frame goes: C `writeFile`'s `destination`, as the index of its
/// detector dataset, and whether that is not `defDsetName`.
#[derive(Clone, Copy)]
struct Destination {
    index: usize,
    elsewhere: bool,
}

/// What an open decides from its settings and first frame, all before the
/// file exists.
struct OpenPlan {
    shape: OpenShape,
    /// The detector dataspace at open, its fixed leading axes and maxdims, as
    /// [`Hdf5Writer::standard_layout`] and
    /// [`Hdf5Writer::detector_max_shape`] give them.
    dims: Vec<u64>,
    leading: Option<Vec<u64>>,
    max_shape: Vec<Option<u64>>,
    /// The detector datasets' full names (C `detDataMap`), and which is
    /// `defDsetName`.
    detector_keys: Vec<String>,
    default_detector: usize,
    /// The detector datasets' stored type and filters.
    datatype: DatatypeMessage,
    pipeline: Option<FilterPipeline>,
}

/// The SWMR detector dataset as `open_swmr` creates it: a grid over fixed
/// leading axes (`Some`), with its dims at open, or one extensible frame
/// axis (`None`).
///
/// The standard path's dataspace (C's, compressed or not): a Single file's
/// frame alone, or with `HDF5_nExtraDims >= 1` a fixed grid of shape
/// `[eds[N], …, eds[0], Y, X]` filled at odometer positions via
/// `write_chunk_at`, otherwise one extensible frame axis.
/// C defect, not copied: C's SWMR Single file closes with its frame
/// unwritten, so `data` reads all fill (C oracle: storage 0). The frame is
/// written here as in a standard Single file.
fn swmr_grid(
    shape: &OpenShape,
    dims: &[u64],
    mut leading: Option<Vec<u64>>,
) -> (Option<Vec<u64>>, Vec<u64>) {
    // rust-hdf5 appends to a SWMR frame axis in order only; positioned
    // frames are placed in a grid over their positions.
    if leading.is_none() && shape.extra_dims.positioned {
        leading = Some(shape.extra_dims.sizes.clone());
    }
    // C `dims_` starts at 1 on each leading axis.
    let lead_rank = dims.len() - shape.frame_dims.len();
    let grid_dims = std::iter::repeat_n(1, lead_rank)
        .chain(shape.frame_dims.iter().copied())
        .collect();
    (leading, grid_dims)
}

/// The dims and maxdims (`u64::MAX` unlimited) the detector dataset's create
/// hands rust-hdf5's `construct_chunked_dataset` on each path.
fn chunked_extent(
    swmr: bool,
    shape: &OpenShape,
    dims: &[u64],
    leading: Option<&Vec<u64>>,
    max_shape: &[Option<u64>],
) -> (Vec<u64>, Vec<u64>) {
    let max = |m: &Option<u64>| m.unwrap_or(u64::MAX);
    if !swmr {
        return (dims.to_vec(), max_shape.iter().map(max).collect());
    }
    match swmr_grid(shape, dims, leading.cloned()) {
        (Some(_), grid_dims) => (grid_dims, max_shape.iter().map(max).collect()),
        // `create_streaming_dataset_with_max_frames`, no frame yet.
        (None, _) => {
            let frame = shape.frame_dims.iter().copied();
            (
                std::iter::once(0).chain(frame.clone()).collect(),
                std::iter::once(max(&max_shape[0])).chain(frame).collect(),
            )
        }
    }
}

/// rust-hdf5 0.8.4's refusals of a chunked dataset of `elem_size`-byte
/// elements that its filters play no part in: the chunk's byte count
/// `construct_chunked_dataset` takes, `check_dataset_extent`,
/// `validate_chunk_geometry` and a fixed-array index's chunk grid. None of
/// them is public. A chunk past its fixed maxdim is left to `plan_open`,
/// which refuses it on both paths as C does.
fn chunk_refusal(dims: &[u64], max: &[u64], chunk: &[u64], elem_size: u64) -> Result<(), String> {
    if chunk
        .iter()
        .try_fold(elem_size, |b, &c| b.checked_mul(c))
        .is_none()
    {
        return Err(format!(
            "a chunk of {chunk:?} elements of {elem_size} bytes overflows u64"
        ));
    }
    if let Some(d) = dims.iter().position(|&d| d >= 1 << 63) {
        return Err(format!(
            "dimension {d} of its extent is {}, 2^63 or more",
            dims[d]
        ));
    }
    if chunk.is_empty() {
        return Err("chunk dimensionality must be positive".into());
    }
    let mut elements = 1u64;
    // This writer's chunk dimensions are at least 1.
    for (d, &c) in chunk.iter().enumerate() {
        if c > u64::from(u32::MAX) {
            return Err(format!(
                "chunk dimension {d} is {c}: all chunk dimensions must be less than 2^32"
            ));
        }
        elements *= c;
        if elements > u64::from(u32::MAX) {
            return Err(format!(
                "chunk dimension {d} takes the chunk to {elements} elements: number of \
                 elements in chunk must be < 4GB"
            ));
        }
    }
    if elements * elem_size > u64::from(u32::MAX) {
        return Err(format!(
            "a chunk of {} bytes: chunk size must be < 4GB",
            elements * elem_size
        ));
    }
    // A fixed maximum other than one chunk is indexed by a fixed array.
    if !max.contains(&u64::MAX) && !(chunk == dims && max == dims) {
        let grid: Vec<u64> = max.iter().zip(chunk).map(|(m, c)| m.div_ceil(*c)).collect();
        if !grid.contains(&0)
            && grid
                .iter()
                .try_fold(1u64, |n, &g| n.checked_mul(g))
                .is_none()
        {
            return Err(format!("chunk grid {grid:?} overflows u64"));
        }
    }
    Ok(())
}

/// The refusals of SZIP's `set_local` (rust-hdf5 `szip::set_local`,
/// H5Zszip.c:113-237), the only one of the schemes' filters that refuses a
/// chunk [`chunk_refusal`] passes: a block past a chunk both narrower and
/// smaller than it, and a scanline past 32 bits.
fn szip_refusal(pipeline: Option<&FilterPipeline>, chunk: &[u64]) -> Result<(), String> {
    use rust_hdf5::format::szip::{MAX_PIXELS_PER_BLOCK, MAX_PIXELS_PER_SCANLINE};
    let Some(szip) = pipeline.and_then(|p| p.filters.iter().find(|f| f.id == FILTER_SZIP)) else {
        return Ok(());
    };
    let ppb = u64::from(szip.cd_values.get(1).copied().unwrap_or(0));
    let blocks = ppb * u64::from(MAX_PIXELS_PER_SCANLINE / MAX_PIXELS_PER_BLOCK);
    let last = chunk.last().copied().unwrap_or(0);
    let scanline = if last < ppb {
        let npoints: u64 = chunk.iter().product();
        if npoints < ppb {
            return Err(
                "SZIP: pixels per block greater than total number of elements in the chunk".into(),
            );
        }
        blocks.min(npoints)
    } else if last <= u64::from(MAX_PIXELS_PER_SCANLINE) {
        blocks.min(last)
    } else {
        blocks
    };
    if scanline > u64::from(u32::MAX) {
        return Err(format!("SZIP: {scanline} does not fit a parameter"));
    }
    Ok(())
}

/// The links a file holds, by canonical path (`true` for a group), and
/// rust-hdf5's verdict on a create's name: its path rules (`path.rs`
/// `require_name`, `link`, `canonical`) and its create gate's
/// (`Hdf5Writer::begin_create` and `create_group`: a parent group that
/// exists, a name nothing holds).
#[derive(Default)]
struct Links(std::collections::HashMap<String, bool>);

impl Links {
    fn create(&mut self, name: &str, group: bool) -> Result<(), String> {
        if name.is_empty() {
            return Err("name parameter cannot be an empty string".into());
        }
        let trimmed = name.trim_end_matches('/');
        let (dir, leaf) = trimmed.rsplit_once('/').unwrap_or(("", trimmed));
        if matches!(leaf, "" | ".") {
            return Err(format!("'{name}' names no link to create"));
        }
        let dir = dir
            .split('/')
            .filter(|c| !matches!(*c, "" | "."))
            .collect::<Vec<_>>()
            .join("/");
        if !dir.is_empty() && self.0.get(&dir) != Some(&true) {
            return Err(format!("group '/{dir}' does not exist"));
        }
        let full = if dir.is_empty() {
            leaf.to_owned()
        } else {
            format!("{dir}/{leaf}")
        };
        if self.0.contains_key(&full) {
            return Err(format!("'{full}' already exists"));
        }
        self.0.insert(full, group);
        Ok(())
    }
}

#[cfg(test)]
thread_local! {
    /// Leaves rust-hdf5's refusals to rust-hdf5, for a test to compare.
    static RUST_HDF5_DECIDES: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// Whether `plan_open` decides the refusals rust-hdf5 would make after the
/// create.
#[cfg(not(test))]
fn decides_rust_hdf5_refusals() -> bool {
    true
}

#[cfg(test)]
fn decides_rust_hdf5_refusals() -> bool {
    !RUST_HDF5_DECIDES.get()
}

/// The layout's groups as both opens create them: by path, parents first
/// (shorter paths sort first), each path once.
fn layout_group_nodes(layout: &Hdf5Layout) -> Vec<(String, &crate::hdf5_layout::LayoutGroup)> {
    fn collect<'a>(
        g: &'a crate::hdf5_layout::LayoutGroup,
        prefix: &str,
        out: &mut Vec<(String, &'a crate::hdf5_layout::LayoutGroup)>,
    ) {
        let here = if prefix.is_empty() {
            g.name.clone()
        } else {
            format!("{}/{}", prefix, g.name)
        };
        out.push((here.clone(), g));
        for sub in &g.groups {
            collect(sub, &here, out);
        }
    }
    let mut nodes = Vec::new();
    for g in &layout.groups {
        collect(g, "", &mut nodes);
    }
    nodes.sort_by_key(|(p, _)| p.matches('/').count());
    let mut created = std::collections::HashSet::new();
    nodes.retain(|(p, _)| created.insert(p.clone()));
    nodes
}

/// Fixed multi-extra-dimension grid layout for the SWMR write path. Each
/// detector dataset is a `create_grid_dataset` of full shape
/// `[eds[N], …, eds[0], Y, X]`; each frame is written at its odometer chunk
/// position with `SwmrFileWriter::write_chunks_at`, mirroring the standard
/// path's [`Hdf5Writer::flush_band`].
struct SwmrGridLayout {
    /// Fixed leading axes, outermost-first (`OpenExtraDims::axes`).
    leading: Vec<u64>,
    /// HDF5-order frame dims `[Y, X]` (fastest-varying last).
    frame_dims: Vec<u64>,
    /// Full per-chunk shape `[leading chunk…, rc, cc]` (same rank as the
    /// dataset).
    chunk: Vec<u64>,
    /// Element size in bytes.
    elem_size: usize,
}

/// The HDF5 settings as C keeps them in the param library: the port's write
/// stores here without waiting on a file write in progress, and the writer
/// reads them once per open and, for what C reads again per frame, at each
/// frame.
#[derive(Clone)]
pub struct Hdf5Settings {
    compression_type: i32,
    z_compress_level: i32,
    szip_num_pixels: u32,
    nbit_precision: u32,
    nbit_offset: u32,
    jpeg_quality: u32,
    blosc_shuffle_type: i32,
    blosc_compressor: i32,
    blosc_compress_level: i32,
    zstd_level: i32,
    chunk: ChunkConfig,
    n_extra_dims: usize,
    extra_dims: [ExtraDim; MAX_EXTRA_DIMS],
    fill_value: f64,
    dim_att_datasets: bool,
    /// C `HDF5_posRunning`: each frame goes where its `HDF5_posNameDim*`
    /// NDAttributes say (NDFileHDF5.cpp:1480-1517).
    pos_running: bool,
    pos_names: [String; MAX_EXTRA_DIMS],
    pos_index_names: [String; MAX_EXTRA_DIMS],
    swmr_mode: bool,
    flush_nth_frame: usize,
    store_attributes: bool,
    store_performance: bool,
    /// XMLFileName as written: a path, inline `<?xml`, or empty.
    layout_spec: String,
}

impl Default for Hdf5Settings {
    fn default() -> Self {
        Self {
            compression_type: 0,
            z_compress_level: 6,
            szip_num_pixels: 16,
            // C default precision=8 bit, offset=0 (NDFileHDF5.cpp:2342-2343):
            // a default-config N-bit request packs to 8 significant bits.
            nbit_precision: 8,
            nbit_offset: 0,
            jpeg_quality: 90,
            // C default bloscShuffleType=1 (byte shuffle), NDFileHDF5.cpp:2346.
            blosc_shuffle_type: 1,
            blosc_compressor: 0,
            blosc_compress_level: 5,
            zstd_level: ZSTD_DEFAULT_LEVEL,
            chunk: ChunkConfig::default(),
            n_extra_dims: 0,
            extra_dims: Default::default(),
            fill_value: 0.0,
            dim_att_datasets: false,
            pos_running: false,
            pos_names: Default::default(),
            pos_index_names: Default::default(),
            swmr_mode: false,
            flush_nth_frame: 0,
            store_attributes: true,
            store_performance: false,
            layout_spec: String::new(),
        }
    }
}

/// The settings C reads again for each frame and takes while a file is
/// open: flushNthFrame and the position names (NDFileHDF5.cpp:1392-1408).
struct FrameSettings(WriterSettings<Hdf5Settings>);

impl FrameSettings {
    fn flush_nth_frame(&self) -> usize {
        self.0.flush_nth_frame
    }

    fn pos_name(&self, axis: usize) -> &str {
        &self.0.pos_names[axis]
    }
}

impl Hdf5Settings {
    /// Build a FilterPipeline from the current compression settings, each
    /// filter with the values C's `H5Pset_*` call passes: rust-hdf5 fills in
    /// the rest from the datatype and chunk when the dataset is created, as
    /// libhdf5's `set_local` callbacks do.
    fn build_pipeline(
        &self,
        frame: &NDArray,
        chunk: &[u64],
        elem_size: usize,
    ) -> Option<FilterPipeline> {
        let filter = |id, flags, cd_values| FilterPipeline {
            filters: vec![Filter {
                id,
                flags,
                cd_values,
                name: None,
            }],
        };
        match self.compression_type {
            COMPRESS_NONE => None,
            // H5Pset_deflate refuses a level past 9, -1 included as unsigned
            // (H5Pocpl.c:1229), and C sets no filter but keeps the zlib codec.
            COMPRESS_ZLIB => u32::try_from(self.z_compress_level)
                .ok()
                .filter(|&level| level <= 9)
                .map(FilterPipeline::deflate),
            // C calls H5Pset_szip(cparms, H5_SZIP_NN_OPTION_MASK, szipNumPixels)
            // (NDFileHDF5.cpp:3372): nearest-neighbor coding (mask 32), not
            // entropy coding (mask 4), and optional, so a chunk szip cannot
            // shrink is stored raw.
            COMPRESS_SZIP => Some(filter(
                FILTER_SZIP,
                FLAG_OPTIONAL,
                vec![SZIP_NN_OPTION_MASK, self.szip_num_pixels],
            )),
            // C sets FILTER_LZ4 for both (NDFileHDF5.cpp:3422-3438).
            COMPRESS_LZ4 | COMPRESS_LZ4HDF5 => Some(FilterPipeline::lz4()),
            // Automatic block size, LZ4 (NDFileHDF5.cpp:3412-3414).
            COMPRESS_BSHUF => Some(filter(FILTER_BSHUF, 0, vec![0, 2])),
            // C passes level, shuffle and compressor through as unsigned
            // (NDFileHDF5.cpp:3395-3397), so a -1 is 0xFFFFFFFF, into a
            // mandatory filter; `FilterPipeline::blosc_with_blocksize` would
            // refuse the one and make the other optional, so its slot 7, the
            // forced block size, is set here.
            COMPRESS_BLOSC => {
                let level = self.blosc_compress_level as u32;
                let mut cds = vec![
                    0,
                    0,
                    0,
                    0,
                    level,
                    self.blosc_shuffle_type as u32,
                    self.blosc_compressor as u32,
                ];
                let chunk_bytes = chunk.iter().product::<u64>() as usize * elem_size;
                let forced = blosc_compressor(self.blosc_compressor).map_or(0, |c| {
                    blosc_forced_blocksize(c, level, elem_size, chunk_bytes)
                });
                if forced != 0 {
                    cds.push(forced as u32);
                }
                Some(filter(FILTER_BLOSC, 0, cds))
            }
            COMPRESS_ZSTD => self.zstd_filter_level(frame).map(FilterPipeline::zstd),
            COMPRESS_BSZSTD => self
                .zstd_filter_level(frame)
                .and_then(FilterPipeline::bshuf_zstd),
            // The nbit filter travels with its narrowed datatype
            // (NDFileHDF5.cpp:3362-3364), so `nbit_packing` builds both.
            COMPRESS_NBIT => None,
            // C's filter is mandatory (NDFileHDF5.cpp:3459), but rust-hdf5
            // refuses to create a dataset whose mandatory filter it cannot
            // encode, and it has no JPEG encoder: frames reach the dataset
            // already compressed (`direct_chunk`).
            COMPRESS_JPEG => {
                let [ncols, nrows, rgb] = Self::jpeg_geometry(frame)?;
                Some(filter(
                    FILTER_JPEG,
                    FLAG_OPTIONAL,
                    vec![self.jpeg_quality, ncols, nrows, rgb],
                ))
            }
            _ => None,
        }
    }

    /// The zstd level the dataset `frame` opens takes: a zstd frame's own,
    /// which `codec_override` does not store as ZstdLevel, else ZstdLevel.
    fn zstd_level(&self, frame: &NDArray) -> i32 {
        match &frame.codec {
            Some(c) if matches!(c.name, CodecName::Zstd | CodecName::BSZstd) => c.level,
            _ => self.zstd_level,
        }
    }

    /// The level the zstd filter records: the default for an unset one, as a
    /// handed-on frame's is (`Codec::copied`); `None` past 22, as for a zlib
    /// level `H5Pset_deflate` refuses: no filter, the codec kept.
    fn zstd_filter_level(&self, frame: &NDArray) -> Option<u32> {
        match self.zstd_level(frame) {
            Codec::UNSET => Some(ZSTD_DEFAULT_LEVEL as u32),
            level => u32::try_from(level).ok().filter(|&l| l <= 22),
        }
    }

    /// C's JPEG `cds[1..4]`, `[ncols, nrows, rgb]`, for the frame
    /// `configureCompression` is handed (NDFileHDF5.cpp:3439-3457): only a 2-D
    /// Mono or 3-D RGB1 frame has them, and C sets no filter and no codec for
    /// any other.
    fn jpeg_geometry(frame: &NDArray) -> Option<[u32; 3]> {
        // C `getValue(NDAttrInt32, &colorMode)`, Mono when absent or a string.
        let mode = frame
            .attributes
            .get("ColorMode")
            .and_then(|a| a.value.as_i64())
            .map_or(NDColorMode::Mono as i32, |v| v as i32);
        let size = |i: usize| frame.dims[i].size as u32;
        match frame.dims.len() {
            2 if mode == NDColorMode::Mono as i32 => Some([size(0), size(1), 0]),
            3 if mode == NDColorMode::RGB1 as i32 => Some([size(1), size(2), 1]),
            _ => None,
        }
    }

    /// N-bit packing for the standard write path: the on-disk datatype
    /// override and the matching nbit filter, derived together.
    ///
    /// C narrows `this->datatype` via `H5Tset_precision`/`H5Tset_offset` and
    /// then registers a parameterless `H5Pset_nbit` (NDFileHDF5.cpp:3362-3364)
    /// whatever the setters refused; libhdf5's `set_local` callback reads the
    /// datatype to build the filter `cd_values`. Here `DatasetBuilder::datatype`
    /// supplies [`nbit_datatype`](Self::nbit_datatype), and rust-hdf5 builds
    /// the filter's parameters from it when the dataset is created.
    ///
    /// Returns `None` unless the scheme is `COMPRESS_NBIT`.
    fn nbit_packing(&self, data_type: NDDataType) -> Option<(DatatypeMessage, FilterPipeline)> {
        let dt = self.nbit_datatype(data_type)?;
        Some((dt, FilterPipeline::nbit()))
    }

    /// The datatype C's `H5Tset_precision` then `H5Tset_offset` leave on a
    /// copy of the native one (NDFileHDF5.cpp:3362-3363, :3887). HDF5 refuses
    /// precision 0 and a float precision that cuts its sign bit, leaving the
    /// native precision; a precision past the element drops the offset and
    /// grows the size (H5Tprecis.c `H5T_set_precision`). The offset always
    /// holds, growing the size if it must (H5Toffset.c `H5T_set_offset`).
    fn nbit_datatype(&self, data_type: NDDataType) -> Option<DatatypeMessage> {
        if self.compression_type != COMPRESS_NBIT {
            return None;
        }
        let mut dt = native_datatype(data_type);
        let float = matches!(data_type, NDDataType::Float32 | NDDataType::Float64);
        let (DatatypeMessage::FixedPoint {
            size,
            bit_offset,
            bit_precision,
            ..
        }
        | DatatypeMessage::FloatingPoint {
            size,
            bit_offset,
            bit_precision,
            ..
        }) = &mut dt
        else {
            unreachable!("native numeric types are atomic")
        };
        let p = self.nbit_precision;
        if p != 0 && !(float && p < *size * 8) {
            if p > *size * 8 {
                *size = p.div_ceil(8);
            }
            *bit_precision = p as u16;
        }
        let offset = self.nbit_offset;
        if offset + u32::from(*bit_precision) > *size * 8 {
            *size = (offset + u32::from(*bit_precision)).div_ceil(8);
        }
        *bit_offset = offset as u16;
        Some(dt)
    }

    /// The params C `configureCompression` sets from a pre-compressed frame
    /// whose codec it names (NDFileHDF5.cpp:3316-3337), before it reads them
    /// back to build the dataset. zstd is not in C: its frame sets the scheme
    /// only, and its level stays the frame's (`zstd_level`).
    fn codec_override(codec: Option<&Codec>) -> Vec<(CompressionParam, i32)> {
        use CompressionParam::*;
        let Some(c) = codec else {
            return Vec::new();
        };
        match c.name {
            CodecName::Blosc => vec![
                (Type, COMPRESS_BLOSC),
                (BloscLevel, c.level),
                (BloscShuffle, c.shuffle),
                (BloscCompressor, c.compressor),
            ],
            CodecName::Zlib => vec![(Type, COMPRESS_ZLIB), (ZLevel, c.level)],
            CodecName::BSLZ4 => vec![(Type, COMPRESS_BSHUF)],
            CodecName::LZ4 => vec![(Type, COMPRESS_LZ4)],
            CodecName::LZ4HDF5 => vec![(Type, COMPRESS_LZ4HDF5)],
            CodecName::JPEG => vec![(Type, COMPRESS_JPEG)],
            CodecName::Zstd => vec![(Type, COMPRESS_ZSTD)],
            CodecName::BSZstd => vec![(Type, COMPRESS_BSZSTD)],
            CodecName::None | CodecName::Other(_) => Vec::new(),
        }
    }

    fn overridden(&self, params: &[(CompressionParam, i32)]) -> Self {
        let mut s = self.clone();
        s.apply(params);
        s
    }

    /// The nbit offset and precision C reads back after setting them
    /// (NDFileHDF5.cpp:3366-3371).
    fn nbit_readback(&self, data_type: NDDataType) -> Vec<(CompressionParam, i32)> {
        let Some(
            DatatypeMessage::FixedPoint {
                bit_offset,
                bit_precision,
                ..
            }
            | DatatypeMessage::FloatingPoint {
                bit_offset,
                bit_precision,
                ..
            },
        ) = self.nbit_datatype(data_type)
        else {
            return Vec::new();
        };
        vec![
            (CompressionParam::NbitOffset, i32::from(bit_offset)),
            (CompressionParam::NbitPrecision, i32::from(bit_precision)),
        ]
    }

    fn apply(&mut self, params: &[(CompressionParam, i32)]) {
        for &(param, v) in params {
            match param {
                CompressionParam::Type => self.compression_type = v,
                CompressionParam::ZLevel => self.z_compress_level = v,
                CompressionParam::BloscLevel => self.blosc_compress_level = v,
                CompressionParam::BloscShuffle => self.blosc_shuffle_type = v,
                CompressionParam::BloscCompressor => self.blosc_compressor = v,
                CompressionParam::NbitOffset => self.nbit_offset = v as u32,
                CompressionParam::NbitPrecision => self.nbit_precision = v as u32,
            }
        }
    }

    /// C `this->codec` for this scheme (NDFileHDF5.cpp:3352-3469): what
    /// `verifyChunking` holds every frame to.
    fn dataset_codec(&self, data_type: NDDataType, frame: &NDArray) -> Option<Codec> {
        let unset = Codec::UNSET;
        let (name, level, shuffle, compressor) = match self.compression_type {
            COMPRESS_NBIT => (CodecName::from_name("nbit"), unset, unset, unset),
            COMPRESS_SZIP => (CodecName::from_name("szip"), unset, unset, unset),
            COMPRESS_ZLIB => (CodecName::Zlib, self.z_compress_level, unset, unset),
            COMPRESS_BLOSC => (
                CodecName::Blosc,
                self.blosc_compress_level,
                self.blosc_shuffle_type,
                self.blosc_compressor,
            ),
            COMPRESS_BSHUF => (CodecName::BSLZ4, unset, unset, unset),
            COMPRESS_LZ4 => (CodecName::LZ4, unset, unset, unset),
            COMPRESS_LZ4HDF5 => (CodecName::LZ4HDF5, unset, unset, unset),
            COMPRESS_ZSTD => (CodecName::Zstd, self.zstd_level(frame), unset, unset),
            COMPRESS_BSZSTD => (CodecName::BSZstd, self.zstd_level(frame), unset, unset),
            COMPRESS_JPEG => {
                Self::jpeg_geometry(frame)?;
                (CodecName::JPEG, unset, unset, unset)
            }
            _ => return None,
        };
        Some(Codec {
            name,
            level,
            shuffle,
            compressor,
            original_data_type: data_type,
        })
    }

    pub fn set_compression_type(&mut self, v: i32) {
        self.compression_type = v;
    }

    pub fn set_z_compress_level(&mut self, v: i32) {
        self.z_compress_level = v;
    }

    pub fn set_szip_num_pixels(&mut self, v: u32) {
        self.szip_num_pixels = v;
    }

    pub fn set_blosc_shuffle_type(&mut self, v: i32) {
        self.blosc_shuffle_type = v;
    }

    pub fn set_blosc_compressor(&mut self, v: i32) {
        self.blosc_compressor = v;
    }

    pub fn set_blosc_compress_level(&mut self, v: i32) {
        self.blosc_compress_level = v;
    }

    pub fn set_zstd_level(&mut self, v: i32) {
        self.zstd_level = v;
    }

    pub fn set_nbit_precision(&mut self, v: u32) {
        self.nbit_precision = v;
    }

    pub fn set_nbit_offset(&mut self, v: u32) {
        self.nbit_offset = v;
    }

    pub fn set_jpeg_quality(&mut self, v: u32) {
        self.jpeg_quality = v;
    }

    pub fn set_store_attributes(&mut self, v: bool) {
        self.store_attributes = v;
    }

    pub fn set_store_performance(&mut self, v: bool) {
        self.store_performance = v;
    }

    pub fn set_swmr_mode(&mut self, v: bool) {
        self.swmr_mode = v;
    }

    pub fn set_flush_nth_frame(&mut self, v: usize) {
        self.flush_nth_frame = v;
    }

    pub fn set_chunk_size_auto(&mut self, v: bool) {
        self.chunk.auto = v;
    }

    pub fn set_n_row_chunks(&mut self, v: usize) {
        self.set_chunk_size(1, v);
    }

    pub fn set_n_col_chunks(&mut self, v: usize) {
        self.set_chunk_size(0, v);
    }

    /// The chunk size of NDArray dimension `dim` (C `HDF5_chunkSize[dim]`).
    fn set_chunk_size(&mut self, dim: usize, v: usize) {
        self.chunk.sizes[dim] = v;
    }

    pub fn set_n_frames_chunks(&mut self, v: usize) {
        self.chunk.n_frames_chunks = v;
    }

    pub fn set_ndattr_chunk(&mut self, v: usize) {
        // `0` is the auto sentinel (C `HDF5_NDAttributeChunk` default); preserve
        // it rather than clamping to 1, so `attribute_chunking` can resolve it.
        self.chunk.ndattr_chunk = v;
    }

    pub fn set_n_extra_dims(&mut self, v: usize) {
        // C `NDFileHDF5::writeInt32` rejects `HDF5_nExtraDims > MAXEXTRADIMS-1`
        // (NDFileHDF5.cpp:1789). The dataset gains `nExtraDims+1` leading axes
        // (the virtual scan dims plus the innermost frames-per-point axis), so
        // axis i reads `extra_dims[nExtraDims - i]`; the highest index used is
        // `nExtraDims`, which must stay within `extra_dims[0..MAX_EXTRA_DIMS]`.
        self.n_extra_dims = v.min(MAX_EXTRA_DIMS - 1);
    }

    pub fn set_extra_dim_size(&mut self, idx: usize, size: usize) {
        if idx < MAX_EXTRA_DIMS {
            self.extra_dims[idx].size = size;
        }
    }

    pub fn set_extra_dim_name(&mut self, idx: usize, name: &str) {
        if idx < MAX_EXTRA_DIMS {
            self.extra_dims[idx].name = name.to_string();
        }
    }

    pub fn set_extra_dim_chunk(&mut self, idx: usize, chunk: i32) {
        if idx < MAX_EXTRA_DIMS {
            self.extra_dims[idx].chunk = chunk;
        }
    }

    pub fn set_fill_value(&mut self, v: f64) {
        self.fill_value = v;
    }

    pub fn set_dim_att_datasets(&mut self, v: bool) {
        self.dim_att_datasets = v;
    }

    pub fn set_pos_running(&mut self, v: bool) {
        self.pos_running = v;
    }

    pub fn set_pos_name(&mut self, idx: usize, name: &str) {
        if idx < MAX_EXTRA_DIMS {
            self.pos_names[idx] = name.to_string();
        }
    }

    pub fn set_pos_index_name(&mut self, idx: usize, name: &str) {
        if idx < MAX_EXTRA_DIMS {
            self.pos_index_names[idx] = name.to_string();
        }
    }

    /// Store XMLFileName; `load_layout` reads it at the next open, as C
    /// re-reads the param there.
    pub fn set_layout_filename(&mut self, spec: &str) {
        self.layout_spec = spec.to_owned();
    }
}

/// HDF5 file writer using the rust-hdf5 crate.
pub struct Hdf5Writer {
    current_path: Option<PathBuf>,
    handle: Option<Hdf5Handle>,
    /// Total frames written to the file this open (C `nextRecord` across all
    /// detector datasets): drives the create-on-first-frame gate, the
    /// `frame_count()` accessor and the attribute-dataset row count. Per-dataset
    /// leading-axis placement uses each [`DetectorDataset`]'s own `frame_count`.
    frame_count: usize,
    dataset_name: String,
    /// What `configure_compression` left for the port to post and print;
    /// shared so the port drains it without the writer's lock.
    open_posts: Arc<Mutex<OpenPosts>>,
    file_open: FileOpen,
    /// The settings the open file was opened with, read once by
    /// [`Self::claim`] and used by its open, frames and close: C reads each
    /// group once at open and refuses a write to it while the file is open.
    cfg: Hdf5Settings,
    frame_cfg: FrameSettings,
    /// C `multiFrameFile`, the open's Multiple bit (NDFileHDF5.cpp:224-231),
    /// and the configured capture target (C `NDFileNumCapture`, pushed by the
    /// controller before `open_file`). Both feed `attribute_chunking`: C reads
    /// NDFileWriteMode there, which is Single exactly when this writer, one
    /// that supports multiple arrays, is opened without Multiple.
    multi_frame: bool,
    num_capture: i32,
    /// C `numPerformancePoints` (NDFileHDF5.cpp:2569-2589): the performance
    /// rows a SWMR file keeps at most, those of the largest capture so far.
    performance_rows: usize,
    pub swmr_cb_counter: u32,
    /// Whether a file syncs when it is finalized: the rule each [`OpenFile`]
    /// is created with. Off, as C's `H5Fclose` over libhdf5's sec2 driver
    /// never syncs (NDFileHDF5.cpp:1545, :1607); `AD_HDF5_FSYNC_ON_CLOSE`
    /// opts in.
    fsync_on_close: bool,
    /// The open file's times.
    times: Option<FileTimes>,
    /// Open NDAttribute time-series datasets, keyed by attribute name.
    attr_datasets: Vec<AttributeDataset>,
    /// C `pFileAttributes` (NDFileHDF5.cpp:243, :1437): the writer's own
    /// attribute list, sticky for the life of the file.
    file_attributes: FileAttributes,
    /// The plugin's own set, C `getAttributes` in `openFile`/`writeFile`.
    plugin_attributes: NDAttributeList,
    /// The layout `layout_spec` gave at the last open.
    layout: Option<Hdf5Layout>,
    /// Full path of the primary image dataset for the currently-open file.
    /// `"data"` (flat root) when no valid layout is loaded; the layout's
    /// `det_default` dataset path (e.g. `entry/instrument/detector/data`)
    /// otherwise. Leading slash stripped — keyed as `rust-hdf5` keys datasets.
    resolved_dataset_path: String,
    /// Group (no leading/trailing slash; empty is the file root) of the
    /// NDAttribute datasets the layout does not place, `Hdf5Layout::ndattr_home`;
    /// `None` stores none.
    resolved_ndattr_group: Option<String>,
    /// Group of the performance dataset, `Hdf5Layout::performance_group`;
    /// `None` stores none.
    resolved_perf_group: Option<String>,
    /// C's `gethostname` at construction (NDFileHDF5.cpp:2413-2414), empty
    /// when it failed.
    hostname: String,
    /// Attribute names created in the open file.
    created_attrs: CreatedAttrs,
    /// The open's values of the NDAttributes layout
    /// `<attribute source="ndattribute">` element-attrs name (ADP-79), for C
    /// `storeOnOpenAttributes` → OnFileOpen/OnFrame. Empty for the default
    /// layout, which declares no such element-attrs.
    ndattr_first_values: std::collections::HashMap<String, NDAttrValue>,
}

impl Hdf5Writer {
    pub fn new() -> Self {
        Self {
            current_path: None,
            handle: None,
            frame_count: 0,
            dataset_name: "data".to_string(),
            open_posts: Arc::default(),
            file_open: FileOpen::default(),
            cfg: Hdf5Settings::default(),
            frame_cfg: FrameSettings(WriterSettings::new(Hdf5Settings::default())),
            multi_frame: false,
            num_capture: 1,
            performance_rows: 0,
            swmr_cb_counter: 0,
            fsync_on_close: Self::env_fsync_on_close(),
            times: None,
            attr_datasets: Vec::new(),
            file_attributes: FileAttributes::default(),
            plugin_attributes: NDAttributeList::new(),
            // No user layout XML by default → C's built-in NeXus DEFAULT_LAYOUT.
            layout: Some(Self::default_layout()),
            resolved_dataset_path: "data".to_string(),
            resolved_ndattr_group: None,
            resolved_perf_group: None,
            hostname: epics_base_rs::runtime::env::hostname()
                .map(|h| String::from_utf8_lossy(&h).into_owned())
                .unwrap_or_default(),
            created_attrs: CreatedAttrs::default(),
            ndattr_first_values: std::collections::HashMap::new(),
        }
    }

    /// Read `AD_HDF5_FSYNC_ON_CLOSE` to decide the close-time fsync policy.
    fn env_fsync_on_close() -> bool {
        Self::parse_fsync_on_close_env(std::env::var("AD_HDF5_FSYNC_ON_CLOSE").ok().as_deref())
    }

    /// Pure parse of the `AD_HDF5_FSYNC_ON_CLOSE` value: `1` / `true` / `yes` /
    /// `on` (trimmed, case-insensitive) syncs at close; unset or anything else,
    /// `0` / `false` / `no` / `off` included, does not.
    fn parse_fsync_on_close_env(v: Option<&str>) -> bool {
        v.is_some_and(|s| {
            matches!(
                s.trim().to_ascii_lowercase().as_str(),
                "1" | "true" | "yes" | "on"
            )
        })
    }

    /// The store this writer reads; the port writes settings through it.
    pub fn settings(&self) -> SettingsStore<Hdf5Settings> {
        self.frame_cfg.0.store()
    }

    /// Hold [`FileOpen`], then read the settings the file opens with, so a
    /// write the port checks after the claim cannot land between the read
    /// and the close. The date is the read's.
    fn claim(&mut self) -> (FileClaim, AsOf) {
        let claim = self.file_open.claim();
        let queued = self.open_posts.lock();
        self.cfg = self.settings().get(Hdf5Settings::clone);
        (claim, queued.writes.as_of())
    }

    /// The params C `configureCompression` sets, which `openFile` runs for
    /// every file, SWMR included (NDFileHDF5.cpp:279, :3890): a frame's codec
    /// overrides the scheme, the settings read after it are the result, and
    /// an nbit scheme posts the datatype HDF5 reads back.
    fn configure_compression(&mut self, array: &NDArray) {
        let mut posts = Hdf5Settings::codec_override(array.codec.as_ref());
        let data_type = array
            .codec
            .as_ref()
            .map_or(array.data().data_type(), |c| c.original_data_type);
        posts.extend(self.cfg.overridden(&posts).nbit_readback(data_type));
        let mut configured = self.open_posts.lock();
        if !posts.is_empty() {
            self.cfg.apply(&posts);
            self.settings().update(|s| s.apply(&posts));
        }
        configured.push(posts.into_iter().map(|(p, v)| OpenPost::Compression(p, v)));
        if self.cfg.compression_type == COMPRESS_JPEG
            && Hdf5Settings::jpeg_geometry(array).is_none()
        {
            configured.lines.push((
                TraceMask::ERROR,
                "JPEG compression only supports 2-D mono and 3-D RGB1 modes\n".to_owned(),
            ));
        }
    }

    fn open_posts(&self) -> Arc<Mutex<OpenPosts>> {
        Arc::clone(&self.open_posts)
    }

    /// C `configureDims` (NDFileHDF5.cpp:3248-3283) sets the chunk size each
    /// frame dimension resolves to back into its param, which the next open
    /// then reads; a multi-frame file takes at least one frame per chunk,
    /// and flushNthFrame is raised to nFramesChunks.
    fn configure_chunking(&mut self, array: &NDArray) {
        let frame_dims: Vec<u64> = array.dims.iter().rev().map(|d| d.size as u64).collect();
        let sizes: Vec<u64> = self
            .frame_chunk_dims(&frame_dims)
            .into_iter()
            .rev()
            .take(MAX_CHUNK_DIMS)
            .collect();
        let mut posts: Vec<OpenPost> = sizes
            .iter()
            .enumerate()
            .map(|(dim, &v)| OpenPost::ChunkSize(dim, v as i32))
            .collect();
        let mut frames_chunks = self.cfg.chunk.n_frames_chunks;
        if self.multi_frame {
            frames_chunks = frames_chunks.max(1);
            posts.push(OpenPost::NFramesChunks(frames_chunks as i32));
        }
        let set = |s: &mut Hdf5Settings| {
            for (dim, &v) in sizes.iter().enumerate() {
                s.set_chunk_size(dim, v as usize);
            }
            if self.multi_frame {
                s.set_n_frames_chunks(frames_chunks);
            }
        };
        set(&mut self.cfg);
        // flushNthFrame is taken while the file is open, so the raise is
        // decided against the store, as C reads, compares and sets it under
        // one lock (NDFileHDF5.cpp:3278-3284).
        let mut raised = None;
        let mut configured = self.open_posts.lock();
        self.settings().update(|s| {
            set(s);
            let least = s.chunk.n_frames_chunks;
            if s.flush_nth_frame < least {
                s.set_flush_nth_frame(least);
                raised = Some(least);
            }
            self.cfg.flush_nth_frame = s.flush_nth_frame;
        });
        posts.extend(raised.map(|v| OpenPost::FlushNthFrame(v as i32)));
        configured.push(posts);
    }

    /// The date of the writer's lock section running now.
    fn as_of(&self) -> AsOf {
        self.open_posts.lock().writes.as_of()
    }

    pub fn set_dataset_name(&mut self, name: &str) {
        self.dataset_name = name.to_string();
    }

    pub fn set_compression_type(&mut self, v: i32) {
        self.settings().update(|s| s.set_compression_type(v));
    }

    pub fn set_z_compress_level(&mut self, v: i32) {
        self.settings().update(|s| s.set_z_compress_level(v));
    }

    pub fn set_szip_num_pixels(&mut self, v: u32) {
        self.settings().update(|s| s.set_szip_num_pixels(v));
    }

    pub fn set_blosc_shuffle_type(&mut self, v: i32) {
        self.settings().update(|s| s.set_blosc_shuffle_type(v));
    }

    pub fn set_blosc_compressor(&mut self, v: i32) {
        self.settings().update(|s| s.set_blosc_compressor(v));
    }

    pub fn set_blosc_compress_level(&mut self, v: i32) {
        self.settings().update(|s| s.set_blosc_compress_level(v));
    }

    pub fn set_zstd_level(&mut self, v: i32) {
        self.settings().update(|s| s.set_zstd_level(v));
    }

    pub fn set_nbit_precision(&mut self, v: u32) {
        self.settings().update(|s| s.set_nbit_precision(v));
    }

    pub fn set_nbit_offset(&mut self, v: u32) {
        self.settings().update(|s| s.set_nbit_offset(v));
    }

    pub fn set_jpeg_quality(&mut self, v: u32) {
        self.settings().update(|s| s.set_jpeg_quality(v));
    }

    pub fn set_store_attributes(&mut self, v: bool) {
        self.settings().update(|s| s.set_store_attributes(v));
    }

    pub fn set_store_performance(&mut self, v: bool) {
        self.settings().update(|s| s.set_store_performance(v));
    }

    pub fn set_swmr_mode(&mut self, v: bool) {
        self.settings().update(|s| s.set_swmr_mode(v));
    }

    pub fn set_flush_nth_frame(&mut self, v: usize) {
        self.settings().update(|s| s.set_flush_nth_frame(v));
    }

    pub fn set_chunk_size_auto(&mut self, v: bool) {
        self.settings().update(|s| s.set_chunk_size_auto(v));
    }

    pub fn set_n_row_chunks(&mut self, v: usize) {
        self.settings().update(|s| s.set_n_row_chunks(v));
    }

    pub fn set_n_col_chunks(&mut self, v: usize) {
        self.settings().update(|s| s.set_n_col_chunks(v));
    }

    pub fn set_n_frames_chunks(&mut self, v: usize) {
        self.settings().update(|s| s.set_n_frames_chunks(v));
    }

    pub fn set_ndattr_chunk(&mut self, v: usize) {
        self.settings().update(|s| s.set_ndattr_chunk(v));
    }

    pub fn set_n_extra_dims(&mut self, v: usize) {
        self.settings().update(|s| s.set_n_extra_dims(v));
    }

    pub fn set_extra_dim_size(&mut self, idx: usize, size: usize) {
        self.settings().update(|s| s.set_extra_dim_size(idx, size));
    }

    pub fn set_extra_dim_name(&mut self, idx: usize, name: &str) {
        self.settings().update(|s| s.set_extra_dim_name(idx, name));
    }

    pub fn set_extra_dim_chunk(&mut self, idx: usize, chunk: i32) {
        self.settings()
            .update(|s| s.set_extra_dim_chunk(idx, chunk));
    }

    pub fn set_fill_value(&mut self, v: f64) {
        self.settings().update(|s| s.set_fill_value(v));
    }

    pub fn set_dim_att_datasets(&mut self, v: bool) {
        self.settings().update(|s| s.set_dim_att_datasets(v));
    }

    pub fn set_pos_running(&mut self, v: bool) {
        self.settings().update(|s| s.set_pos_running(v));
    }

    pub fn set_pos_name(&mut self, idx: usize, name: &str) {
        self.settings().update(|s| s.set_pos_name(idx, name));
    }

    pub fn set_pos_index_name(&mut self, idx: usize, name: &str) {
        self.settings().update(|s| s.set_pos_index_name(idx, name));
    }

    /// Parse the built-in [`DEFAULT_LAYOUT_XML`] into an `Hdf5Layout`. The
    /// constant is known-good (covered by a unit test), so a parse failure is a
    /// build bug, not a runtime condition.
    fn default_layout() -> Hdf5Layout {
        Hdf5Layout::parse(DEFAULT_LAYOUT_XML).expect("built-in default layout must parse")
    }

    pub fn set_layout_filename(&mut self, spec: &str) {
        self.settings().update(|s| s.set_layout_filename(spec));
    }

    /// C `createFileLayout` (NDFileHDF5.cpp:3898-3939): the default layout
    /// for an empty XMLFileName, inline XML or an existing file parsed, and
    /// the open fails on a parse error or a missing file.
    fn load_layout(&mut self) -> ADResult<()> {
        let spec = self.cfg.layout_spec.as_str();
        // A parse error prints only under HDF5_LOGGING (NDFileHDF5LayoutXML.h:34-41).
        let mut lines = Vec::new();
        let loaded = if spec.is_empty() {
            Ok(Self::default_layout())
        } else if Hdf5Layout::is_inline(spec) || Path::new(spec).exists() {
            Hdf5Layout::load(spec).map_err(|e| layout_failed(lines, &e.0, Some(&e.0)))
        } else {
            lines.push(
                "NDFileHDF5createFileLayout Warning: specified XML file does not exist\n"
                    .to_owned(),
            );
            Err(layout_failed(
                lines,
                "specified XML file does not exist",
                None,
            ))
        };
        match loaded {
            Ok(layout) => {
                self.layout = Some(layout);
                Ok(())
            }
            Err(e) => {
                self.layout = None;
                Err(e)
            }
        }
    }

    /// The default NDAttribute group C `createAttributeDataset` names the
    /// host on, ignoring a failure (NDFileHDF5.cpp:2768-2769): after the
    /// layout is accepted, so a refused file has none.
    fn hostname_group(&self) -> Option<&str> {
        self.resolved_ndattr_group
            .as_deref()
            .filter(|p| !p.is_empty() && self.cfg.store_attributes && !self.hostname.is_empty())
    }

    /// The layout's detector datasets (C `detDataMap`), or C
    /// `createXMLFileLayout`'s refusal of a layout without one
    /// (NDFileHDF5.cpp:471-491), made after `createTree` built the rest (:463).
    /// A root detector dataset counts for none: C takes it as the default but
    /// never creates it, and its first `writeFile` dereferences the missing
    /// `detDataMap` entry (:1501, a C defect not copied). With them, the index
    /// of `defDsetName`, the one [`Hdf5Layout::detector_dataset_path`] names.
    fn layout_detector_paths(layout: &Hdf5Layout) -> ADResult<(Vec<String>, usize)> {
        let paths = layout.detector_dataset_paths();
        if paths.is_empty() {
            return Err(layout_failed(
                vec![
                    "NDFileHDF5::createXMLFileLayout No detector datasets found, cannot continue\n"
                        .to_owned(),
                ],
                "No detector datasets found",
                None,
            ));
        }
        let default = layout
            .detector_dataset_path()
            .and_then(|d| paths.iter().position(|p| *p == d))
            .unwrap_or(0);
        Ok((paths, default))
    }

    /// C `createNewFile`'s failure (NDFileHDF5.cpp:3846-3851) as `openFile`
    /// reports it (:271-275).
    fn create_failed(path: &Path, e: impl std::fmt::Display) -> ADError {
        ADError::Reported {
            lines: vec![
                format!(
                    "NDFileHDF5::createNewFile Unable to create HDF5 file: {}\n",
                    path.display()
                ),
                "NDFileHDF5::openFile ERROR Failed to create a new output file\n".to_owned(),
            ],
            message: format!("HDF5 create error: {e}"),
            cause: Some(format!("HDF5 create error: {e}")),
        }
    }

    pub fn frame_count(&self) -> usize {
        self.frame_count
    }

    /// Trigger a SWMR flush of every dataset. No-op if not in SWMR mode.
    pub fn flush_swmr(&mut self) -> ADResult<()> {
        if let Some(Hdf5Handle::Swmr {
            ref mut writer,
            ref detectors,
            ..
        }) = self.handle
        {
            let names = detectors.datasets.iter().map(|d| d.name.as_str());
            flush_swmr_writer(&mut self.attr_datasets, writer, names)?;
            self.swmr_cb_counter += 1;
        }
        Ok(())
    }

    /// Returns true if SWMR is currently active.
    pub fn is_swmr_active(&self) -> bool {
        matches!(self.handle, Some(Hdf5Handle::Swmr { .. }))
    }

    /// Whether a requested SWMR compression type had no buildable pipeline.
    pub fn swmr_compression_dropped(&self) -> bool {
        matches!(
            self.handle,
            Some(Hdf5Handle::Swmr {
                compression_dropped: true,
                ..
            })
        )
    }

    /// Chunk dims for the frame axes only, outermost first: each NDArray
    /// dimension's `HDF5_chunkSize` param, clamped as C `configureDims`
    /// does (NDFileHDF5.cpp:3248-3263).
    fn frame_chunk_dims(&self, frame_dims: &[u64]) -> Vec<u64> {
        let rank = frame_dims.len();
        frame_dims
            .iter()
            .enumerate()
            .map(|(axis, &d)| {
                let requested = self.cfg.chunk.sizes.get(rank - 1 - axis).copied();
                Self::clamp_chunk(requested.unwrap_or(0) as u64, d.max(1), self.cfg.chunk.auto)
            })
            .collect()
    }

    /// C's chunk on each extra axis, outermost first: `extraDimChunk`
    /// clamped to `1..=size` (NDFileHDF5.cpp:3184-3200), the innermost then
    /// replaced by nFramesChunks (:3266-3274).
    fn extra_dim_chunks(&self, extra: &OpenExtraDims) -> Vec<u64> {
        let OpenExtraDims { sizes, chunks, .. } = extra;
        let innermost = sizes.len() - 1;
        sizes
            .iter()
            .zip(chunks)
            .enumerate()
            .map(|(i, (&size, &chunk))| match i {
                _ if i == innermost => self.cfg.chunk.n_frames_chunks as u64,
                _ => (chunk.max(1) as u64).min(size),
            })
            .collect()
    }

    /// C `writeFile`'s positional placement (NDFileHDF5.cpp:1480-1494,
    /// `findPositionIndex` :3974-3987): the frame's offset on each extra
    /// dimension, outermost first, read as Int32 from the NDAttribute its
    /// `HDF5_posNameDim*` names. A missing attribute or a negative value fails
    /// the frame.
    fn frame_positions(
        &self,
        extra: &OpenExtraDims,
        array: &NDArray,
    ) -> ADResult<Option<Vec<u64>>> {
        if !extra.positioned {
            return Ok(None);
        }
        let n = extra.sizes.len() - 1;
        let mut offsets = vec![0; n + 1];
        for index in 0..=n {
            let name = self.frame_cfg.pos_name(index);
            let Some(attr) = array.attributes.get(name) else {
                return Err(ADError::Reported {
                    lines: vec![format!(
                        "NDFileHDF5::findPositionIndex ERROR: could not find position \
                         attribute {name} in list. Aborting\n"
                    )],
                    message: format!("could not find position attribute {name}"),
                    cause: None,
                });
            };
            // C `getValue(NDAttrInt32)` leaves the -1 for a string.
            let pos = attr.value.as_i64().map_or(-1, |v| v as i32);
            offsets[n - index] = u64::try_from(pos).map_err(|_| ADError::Reported {
                lines: Vec::new(),
                message: format!("position attribute {name} is {pos}"),
                cause: Some(format!("position attribute {name} is {pos}")),
            })?;
        }
        Ok(Some(offsets))
    }

    /// Standard (non-SWMR) dataset shape and chunk geometry for the primary
    /// image dataset, faithful to C `NDFileHDF5::configureDims`.
    ///
    /// Layout, fastest-varying last. A Single file is the frame alone, `[Y, X]`
    /// (C `multiFrameFile` is false, so `extradims = 0`). With no extra dims it
    /// is `[frame, Y, X]` and the single leading axis is extensible. With
    /// `HDF5_nExtraDims = N`
    /// it is `[eds[N], …, eds[1], eds[0], Y, X]` — `N+1` fixed leading axes
    /// created at full configured size, chunked as `extra_dim_chunks` (the
    /// frame data is row-major identical to the collapsed form, only the
    /// dataspace rank differs). `close_file` calls `set_extent` to the extent C's
    /// `extendDataSet` reaches for the frames written.
    ///
    /// Returns `(shape, chunk, leading)` where `leading` is `Some([eds…])`
    /// (the fixed leading axes, outermost-first; none in a Single file) when
    /// they are fixed up front, or `None` when the single leading frame axis
    /// is extended per write.
    fn standard_layout(
        &self,
        extra: &OpenExtraDims,
        frame_dims: &[u64],
    ) -> (Vec<u64>, Vec<u64>, Option<Vec<u64>>) {
        let frame_chunk = self.frame_chunk_dims(frame_dims);
        if !self.multi_frame {
            return (frame_dims.to_vec(), frame_chunk, Some(vec![]));
        }
        match extra.axes() {
            Some(leading) => {
                let mut shape = leading.clone();
                shape.extend_from_slice(frame_dims);
                let mut chunk = self.extra_dim_chunks(extra);
                chunk.extend_from_slice(&frame_chunk);
                (shape, chunk, Some(leading))
            }
            None => {
                let mut shape = vec![1];
                shape.extend_from_slice(frame_dims);
                let mut chunk = vec![self.cfg.chunk.n_frames_chunks as u64];
                chunk.extend_from_slice(&frame_chunk);
                (shape, chunk, None)
            }
        }
    }

    /// The file's [`OpenShape`] from its first frame, after
    /// `configure_compression` has let the frame's codec override the scheme,
    /// with the detector dataset's dims and fixed leading axes as
    /// `standard_layout` gives them.
    fn shape_at_open(
        &mut self,
        array: &NDArray,
        extra_dims: OpenExtraDims,
        attr_chunk: u64,
    ) -> (OpenShape, Vec<u64>, Option<Vec<u64>>) {
        // A pre-compressed first frame gives the dataset its ORIGINAL element
        // type. The chunk is the user's as for any frame (NDFileHDF5.cpp:
        // 3234-3271), so a compressed frame that is not exactly one chunk is
        // refused in `write_frame` as `verifyChunking` refuses it. The filter is
        // the scheme's, after the frame's codec has overridden it in the params.
        self.configure_compression(array);
        let frame_dims: Vec<u64> = array.dims.iter().rev().map(|d| d.size as u64).collect();
        let data_type = array
            .codec
            .as_ref()
            .map_or(array.data().data_type(), |c| c.original_data_type);
        let (dims, chunk, leading) = self.standard_layout(&extra_dims, &frame_dims);
        let elem_size = self
            .cfg
            .nbit_datatype(data_type)
            .map_or(data_type.element_size(), |dt| dt.element_size() as usize);
        let codec = self.cfg.dataset_codec(data_type, array);
        let shape = OpenShape {
            extra_dims,
            attr_chunk,
            data_type,
            elem_size,
            frame_dims,
            chunk,
            codec,
        };
        (shape, dims, leading)
    }

    /// C maxdims (NDFileHDF5.cpp:3196-3218) of the `standard_layout` shape:
    /// a single frame axis is NumCapture, unlimited when that is 0; every
    /// other axis is its size.
    fn detector_max_shape(&self, shape: &[u64], frame_axis: bool) -> Vec<Option<u64>> {
        shape
            .iter()
            .enumerate()
            .map(|(i, &s)| {
                if frame_axis && i == 0 {
                    (self.num_capture > 0).then_some(self.num_capture as u64)
                } else {
                    Some(s)
                }
            })
            .collect()
    }

    /// Row-major unravel of a flat frame index into per-axis coordinates over
    /// `dims` (outermost first; the innermost axis varies fastest). This is C's
    /// extra-dimension odometer — `NDFileHDF5Dataset::extendDataSet`
    /// (NDFileHDF5Dataset.cpp:137-157) increments the innermost axis first and
    /// carries outward.
    fn unravel(mut idx: u64, dims: &[u64]) -> Vec<u64> {
        let mut coords = vec![0; dims.len()];
        for d in (0..dims.len()).rev() {
            let s = dims[d].max(1);
            coords[d] = idx % s;
            idx /= s;
        }
        coords
    }

    /// C++ `NDFileHDF5` chunk-size rule: 0, auto, or a value larger than the
    /// dimension means "chunk the whole dimension"; otherwise the user value.
    fn clamp_chunk(requested: u64, dim: u64, auto: bool) -> u64 {
        if auto || requested == 0 || requested > dim {
            dim
        } else {
            requested
        }
    }

    /// Write one chunk band of `fc` consecutive frames into the primary
    /// dataset at the given `leading_coords` (the chunk-grid coordinates of the
    /// leading axes, outermost-first).
    ///
    /// For the extensible single-axis layout `leading_coords` is `[band_idx]`
    /// and up to `fc = chunk[0]` frames stack along that axis. Otherwise
    /// `leading_coords` is the frame's full position and every leading chunk
    /// is 1, so one frame is written per call; a Single file has none.
    ///
    /// The frame is split into chunk tiles at `leading_coords ++ tile_coords`,
    /// written by one `write_chunks_at`, which compresses them in parallel.
    /// Edge tiles and a partial final band (fewer than `fc` frames) are
    /// zero-padded; the frame axes' maximum is the frame size, so an edge tile
    /// does not extend them.
    fn flush_band(
        ds: &rust_hdf5::H5Dataset,
        leading_coords: &[u64],
        frames: &[u8],
        frame_dims: &[u64],
        chunk: &[u64],
        elem_size: usize,
    ) -> ADResult<()> {
        let writes = Self::band_chunk_writes(leading_coords, frames, frame_dims, chunk, elem_size)?;
        let chunks: Vec<(&[u64], &[u8])> = writes.iter().map(|(c, b)| (&c[..], &b[..])).collect();
        ds.write_chunks_at(&chunks).map_err(|e| {
            ADError::UnsupportedConversion(format!("HDF5 write_chunks_at error: {}", e))
        })
    }

    /// Write one frame at its leading `coords` by read-modify-write of the
    /// chunks it shares. The LE frame words go in as the values the stored
    /// datatype gives them, which a typed write converts back into the same
    /// bits, so the frame is stored as the band path's `write_chunk_at`
    /// stores it.
    fn write_frame_slice(
        ds: &rust_hdf5::H5Dataset,
        coords: &[u64],
        frame_dims: &[u64],
        frame_le: &[u8],
        elem_size: usize,
        data_type: NDDataType,
    ) -> ADResult<()> {
        let starts: Vec<u64> = coords
            .iter()
            .copied()
            .chain(frame_dims.iter().map(|_| 0))
            .collect();
        let counts: Vec<u64> = coords
            .iter()
            .map(|_| 1)
            .chain(frame_dims.iter().copied())
            .collect();
        let err = |e| ADError::UnsupportedConversion(format!("HDF5 write_slice error: {e}"));
        let stored = ds.datatype().map_err(err)?;
        let words = frame_le.chunks_exact(elem_size);
        macro_rules! slice {
            ($t:ty, $value:expr) => {{
                let values: Vec<$t> = words.map($value).collect();
                ds.write_slice(&starts, &counts, &values)
            }};
        }
        let written = match stored {
            DatatypeMessage::FixedPoint {
                signed,
                bit_offset,
                bit_precision,
                ..
            } => {
                // An nbit datatype's value is the `bit_precision` bits from
                // `bit_offset`, the bits its filter keeps, of the element as
                // the band path widens it; plan_open keeps it within 8 bytes.
                let unused = 64 - u32::from(bit_precision);
                let value = |b: &[u8]| {
                    let mut word = [0u8; 8];
                    word[..b.len()].copy_from_slice(b);
                    let bits = u64::from_le_bytes(word) >> bit_offset;
                    if signed {
                        ((bits << unused) as i64 >> unused) as u64
                    } else {
                        bits << unused >> unused
                    }
                };
                if signed {
                    slice!(i64, |b| value(b) as i64)
                } else {
                    slice!(u64, value)
                }
            }
            // A float's fields stay where the native type has them, an nbit
            // offset only widening the element (H5Toffset.c), so its value is
            // the native float the element starts with.
            DatatypeMessage::FloatingPoint { .. } => match data_type {
                NDDataType::Float32 => slice!(f32, |b| f32::from_le_bytes(
                    b[..4].try_into().expect("a float32 element")
                )),
                _ => slice!(f64, |b| f64::from_le_bytes(
                    b[..8].try_into().expect("a float64 element")
                )),
            },
            stored => Err(rust_hdf5::Hdf5Error::TypeMismatch(format!(
                "no positioned write of {elem_size}-byte {stored}"
            ))),
        };
        written.map_err(err)
    }

    /// Frames one chunk holds: the innermost leading axis's chunk, or one
    /// frame when the dataset is the frame alone (a Single file).
    fn frames_per_chunk(chunk: &[u64], lead: usize) -> usize {
        lead.checked_sub(1).map_or(1, |i| chunk[i] as usize)
    }

    /// Compute the `(chunk_coords, chunk_bytes)` writes for one band of `frames`
    /// at `leading_coords`. The single source of tile math shared by the
    /// standard path's [`flush_band`](Self::flush_band) (via
    /// `H5Dataset::write_chunks_at`) and the SWMR grid path
    /// ([`write_swmr`](Self::write_swmr), via `SwmrFileWriter::write_chunks_at`).
    ///
    /// `chunk` is the full per-chunk shape `[leading_chunk…, frame_chunk…]`;
    /// `fc`, the innermost leading chunk, frames stack along that axis (one
    /// frame when there is no leading axis). The frame is split into tiles of
    /// the frame chunk, `ceil(dim/chunk)` along each frame axis; edge tiles and
    /// a partial final band (fewer than `fc` frames) are zero-padded. Coords
    /// are in chunk units, row-major: `leading_coords ++ tile_coords`. When the
    /// tile is the whole frame, a full band already is the chunk and is
    /// written from its own buffer.
    fn band_chunk_writes<'a>(
        leading_coords: &[u64],
        frames: &'a [u8],
        frame_dims: &[u64],
        chunk: &[u64],
        elem_size: usize,
    ) -> ADResult<Vec<(Vec<u64>, std::borrow::Cow<'a, [u8]>)>> {
        let lead = leading_coords.len();
        let fc = Self::frames_per_chunk(chunk, lead);
        let tile = &chunk[lead..];
        let frame_len = frame_dims.iter().product::<u64>() as usize * elem_size;
        if tile == frame_dims && frames.len() == fc * frame_len {
            let mut coords = leading_coords.to_vec();
            coords.resize(chunk.len(), 0);
            return Ok(vec![(coords, std::borrow::Cow::Borrowed(frames))]);
        }
        let grid: Vec<u64> = frame_dims
            .iter()
            .zip(tile)
            .map(|(&d, &c)| d.div_ceil(c))
            .collect();
        // A tile is `tile_rows` runs of `run` elements along the innermost axis.
        let (run, row_chunk) = tile
            .split_last()
            .map_or((1, &[][..]), |(&r, rest)| (r, rest));
        let (inner, row_dims) = frame_dims
            .split_last()
            .map_or((1, &[][..]), |(&x, rest)| (x, rest));
        let tile_rows: u64 = row_chunk.iter().product();
        let bytes = |elements: u64| elements as usize * elem_size;
        let tile_len = bytes(tile_rows * run);
        let chunk_len = checked_product([fc, tile_len])?;
        (0..grid.iter().product::<u64>())
            .map(|t| {
                let at = Self::unravel(t, &grid);
                let col = at.last().map_or(0, |&c| c * run);
                let width = bytes(run.min(inner - col));
                let mut buf = try_zeroed(chunk_len)?;
                for r in 0..tile_rows {
                    let within = Self::unravel(r, row_chunk);
                    let mut src_row = 0;
                    let mut inside = true;
                    for (a, (&c, &d)) in row_chunk.iter().zip(row_dims).enumerate() {
                        let y = at[a] * c + within[a];
                        inside &= y < d;
                        src_row = src_row * d + y;
                    }
                    if !inside {
                        continue;
                    }
                    let src = bytes(src_row * inner + col);
                    // A partial band leaves its trailing frames zero.
                    for (f, frame) in frames.chunks_exact(frame_len).take(fc).enumerate() {
                        let dst = f * tile_len + bytes(r * run);
                        buf[dst..dst + width].copy_from_slice(&frame[src..src + width]);
                    }
                }
                let mut coords = leading_coords.to_vec();
                coords.extend(at);
                Ok((coords, std::borrow::Cow::Owned(buf)))
            })
            .collect()
    }

    /// Flush each detector dataset's partial frame band and trim its logical
    /// extent to its own frame count. Called from `close_file`. Every dataset in
    /// `detDataMap` is finalised independently, each at the count of frames the
    /// `detector_data_destination` routing sent it (C closes every
    /// `NDFileHDF5Dataset` it created, not just the default).
    fn finalize_standard_datasets(&mut self) -> ADResult<()> {
        let Some(Hdf5Handle::Standard {
            detectors,
            leading,
            shape,
            ..
        }) = self.handle.as_mut()
        else {
            return Ok(());
        };
        let (frame_dims, chunk, elem_size) = (&shape.frame_dims, &shape.chunk, shape.elem_size);
        let fc = Self::frames_per_chunk(chunk, chunk.len() - frame_dims.len());
        let mut ended = Ok(());
        for det in &mut detectors.datasets {
            let last = det.frame_count.saturating_sub(1);
            // A partial band only survives the extensible single-axis layout
            // (the fixed multi-dim layout writes one frame per call, `fc == 1`).
            if let Some(band) = det.frame_band.rest() {
                let leading_coords = match &leading {
                    Some(lead) => Self::unravel(last as u64, lead),
                    None => vec![(last / fc) as u64],
                };
                let flushed =
                    Self::flush_band(&det.ds, &leading_coords, band, frame_dims, chunk, elem_size);
                ended = keep_first(ended, flushed);
            }
            // The extent C's `dims_` reached: write_chunk_at rounds the frame
            // axis up to the chunk, and a fixed-maximum index does not grow at
            // all.
            let mut dims = det.extent.clone();
            dims.extend_from_slice(frame_dims);
            let extended = det.ds.set_extent(&dims).map_err(|e| {
                ADError::UnsupportedConversion(format!("HDF5 set_extent error: {}", e))
            });
            ended = keep_first(ended, extended);
        }
        ended
    }

    /// The open's [`OpenPlan`], or its refusal: a file another writer of
    /// this process holds, where C's create fails (NDFileHDF5.cpp:271-275),
    /// a layout that does not load or has no detector dataset (C
    /// `createXMLFileLayout`, NDFileHDF5.cpp:471-491), a chunk deeper than
    /// its fixed axis, which H5Dcreate refuses and rust-hdf5's SWMR writer
    /// takes, or an nbit element widened past 8 bytes, which no reader
    /// converts to a native type and C overreads. The refusals rust-hdf5
    /// makes of the creates that follow are decided here too
    /// ([`chunk_refusal`], [`szip_refusal`], [`Self::link_refusal`]), so a
    /// refused open makes no file; past the create only I/O fails, and that
    /// leaves the file as C does.
    fn plan_open(
        &mut self,
        path: &Path,
        array: &NDArray,
        extra_dims: OpenExtraDims,
        attr_chunk: u64,
    ) -> ADResult<OpenPlan> {
        // C creates the file (NDFileHDF5.cpp:271) before it loads the layout
        // (:279).
        if held_files::is_held(path) {
            return Err(Self::create_failed(path, held_files::REFUSAL));
        }
        self.load_layout()?;
        // Resolve where image/attribute/performance datasets land for this
        // file: the loaded layout XML tree, or the flat root default.
        self.resolve_layout_paths();
        // Seed the open-time NDAttribute values for any layout
        // `<attribute source="ndattribute">` element-attrs (ADP-79).
        self.seed_ndattr_element_values();
        let (shape, dims, leading) = self.shape_at_open(array, extra_dims, attr_chunk);
        let (detector_keys, default_detector) = match self.layout.as_ref() {
            Some(l) => Self::layout_detector_paths(l)?,
            None => (vec![format!("/{}", self.resolved_dataset_path)], 0),
        };
        let max_shape = self.detector_max_shape(&dims, leading.is_none());
        let deeper = shape
            .chunk
            .iter()
            .zip(&max_shape)
            .enumerate()
            .find_map(|(d, (&c, &m))| m.filter(|&m| c > m).map(|m| (d, c, m)));
        if let Some((d, c, m)) = deeper {
            return Err(ADError::UnsupportedConversion(format!(
                "HDF5 dataset error: chunk dimension {d} is {c} but the maximum dimension size is {m}"
            )));
        }
        if shape.elem_size > 8 {
            return Err(ADError::UnsupportedConversion(format!(
                "HDF5 nbit error: NumDataBits {} and DataBitsOffset {} make a {}-byte element, \
                 wider than the 8 bytes a reader converts",
                self.cfg.nbit_precision, self.cfg.nbit_offset, shape.elem_size
            )));
        }
        let swmr = self.cfg.swmr_mode;
        let dataset_failed = |why: String| {
            ADError::UnsupportedConversion(if swmr {
                format!("SWMR create dataset error: {why}")
            } else {
                format!("HDF5 dataset error: {why}")
            })
        };
        let decides = decides_rust_hdf5_refusals();
        let (ext_dims, ext_max) = chunked_extent(swmr, &shape, &dims, leading.as_ref(), &max_shape);
        // Before the pipeline: BLOSC's block size takes the chunk's bytes.
        if decides {
            chunk_refusal(&ext_dims, &ext_max, &shape.chunk, shape.elem_size as u64)
                .map_err(dataset_failed)?;
        }
        let (datatype, pipeline) = match self.cfg.nbit_packing(shape.data_type) {
            Some((dt, pl)) => (dt, Some(pl)),
            None => (
                native_datatype(shape.data_type),
                self.cfg
                    .build_pipeline(array, &shape.chunk, shape.elem_size),
            ),
        };
        if decides {
            szip_refusal(pipeline.as_ref(), &shape.chunk).map_err(dataset_failed)?;
            self.link_refusal(swmr, &detector_keys)?;
        }
        Ok(OpenPlan {
            shape,
            dims,
            leading,
            max_shape,
            detector_keys,
            default_detector,
            datatype,
            pipeline,
        })
    }

    /// rust-hdf5's verdict on the names an open creates before its detector
    /// datasets are made, theirs included, as [`Links`] resolves them: the
    /// layout's groups and their constant datasets, in the order and by the
    /// calls each path makes. A constant dataset rust-hdf5 refuses is left
    /// out (`left_out`), but one it makes takes its name.
    fn link_refusal(&self, swmr: bool, detector_keys: &[String]) -> ADResult<()> {
        let Some(layout) = self.layout.as_ref() else {
            return Ok(());
        };
        let empty = || "name parameter cannot be an empty string".to_owned();
        let mut links = Links::default();
        for (path, node) in layout_group_nodes(layout) {
            // Both paths create the part of the path after its last '/'.
            let made = if path.ends_with('/') {
                Err(empty())
            } else {
                links.create(&path, true)
            };
            made.map_err(|why| {
                ADError::UnsupportedConversion(if swmr {
                    format!("SWMR layout group '{path}': {why}")
                } else {
                    format!("HDF5 layout group '{path}': {why}")
                })
            })?;
            for d in node
                .datasets
                .iter()
                .filter(|d| d.source == crate::hdf5_layout::LayoutSource::Constant)
            {
                // The standard path names one from its group, where an
                // absolute name starts at the root.
                let _ = match (swmr, d.name.as_str()) {
                    (false, name) if name.starts_with('/') => links.create(name, false),
                    (_, name) => links.create(&format!("{path}/{name}"), false),
                };
            }
        }
        // The standard path makes each in the group its key names before the
        // last '/'; the SWMR writer takes the whole key.
        let made = detector_keys.iter().try_for_each(|key| {
            let key = key.trim_start_matches('/');
            if !swmr && key.ends_with('/') {
                Err(empty())
            } else {
                links.create(key, false)
            }
        });
        made.map_err(|why| {
            ADError::UnsupportedConversion(if swmr {
                format!("SWMR create dataset error: {why}")
            } else {
                format!("HDF5 dataset error: {why}")
            })
        })
    }

    fn open_standard(
        &mut self,
        claim: FileClaim,
        path: &Path,
        array: &NDArray,
        plan: OpenPlan,
    ) -> ADResult<()> {
        let (h5file, held) =
            held_files::create(path, |p| H5File::create(p).map_err(|e| e.to_string()))
                .map_err(|e| Self::create_failed(path, e))?;
        let file = OpenFile::new(h5file, self.fsync_on_close, held);
        // C `createFileLayout` from the open array (NDFileHDF5.cpp:278); a
        // failure drops `file`, which finalizes it.
        let detectors = self.create_detector_datasets(&file, &plan, array)?;
        // C `createAttributeDataset`, `writeAttributeDataset(OnFileOpen)`,
        // `storeOnOpenAttributes` and `createPerformanceDataset`
        // (NDFileHDF5.cpp:297-316).
        self.create_attribute_datasets(&file, &plan.shape);
        write_attribute_datasets(
            &mut self.attr_datasets,
            &self.file_attributes,
            LayoutWhen::OnFileOpen,
            None,
            None,
        )?;
        self.flush_ndattr_element_attrs(&file, &detectors, false);
        let perf = self.create_performance_dataset(&file, plan.shape.attr_chunk);
        self.handle = Some(Hdf5Handle::Standard {
            _claim: claim,
            file,
            detectors,
            leading: plan.leading,
            perf,
            shape: plan.shape,
        });
        Ok(())
    }

    /// Open file in SWMR streaming mode.
    ///
    /// Ordering mirrors C `NDFileHDF5::openFile` (`NDFileHDF5.cpp:173`-`337`):
    /// the file layout tree and datasets are created, then `createHardLinks`
    /// (`NDFileHDF5.cpp:319`-`320`) runs, and only then `startSWMR`
    /// (`NDFileHDF5.cpp:323`-`325`). `SwmrFileWriter` exposes `create_group` /
    /// `create_hard_link` callable before `start_swmr()`; a group or link
    /// created before `start_swmr()` is visible to SWMR readers for the whole
    /// streaming window. So here each detector dataset is placed at its
    /// layout path and the layout `<hardlink>` elements are materialised
    /// before SWMR mode is entered — not on the close path.
    ///
    /// The layout groups are built first because a dataset carries its full
    /// nested path as its name, and rust-hdf5 resolves that path against the
    /// groups that already exist (libhdf5's rule: the default link creation
    /// property list has `H5Pset_create_intermediate_group` off). The parent
    /// group the path names is therefore also the dataset's single placement
    /// owner — nothing re-parents it afterwards.
    fn open_swmr(
        &mut self,
        claim: FileClaim,
        path: &Path,
        array: &NDArray,
        plan: OpenPlan,
    ) -> ADResult<()> {
        let OpenPlan {
            shape,
            dims,
            leading,
            max_shape,
            detector_keys,
            default_detector,
            datatype,
            pipeline,
        } = plan;
        let (swmr, held) = held_files::create(path, |p| {
            SwmrFileWriter::create(p).map_err(|e| e.to_string())
        })
        .map_err(|e| Self::create_failed(path, e))?;
        let mut swmr = OpenFile::new(Box::new(swmr), self.fsync_on_close, held);
        self.build_swmr_layout_groups(&mut swmr)?;
        if let Some(path) = self.hostname_group() {
            let group_path = format!("/{path}");
            let _ = self
                .created_attrs
                .on(path, SwmrGroup(&mut swmr, &group_path))
                .string("hostname", &self.hostname);
        }

        // Full chunk geometry, `[fc, rc, cc]`: HDF5_nFramesChunks deep and
        // the row/column tile sizes. rust-hdf5 0.2.15
        // `create_streaming_dataset_chunked` band-buffers whole frames and
        // zero-pads the final partial band at close, keeping the logical
        // frame count exact.
        let (grid_leading, grid_dims) = swmr_grid(&shape, &dims, leading);
        let use_grid = grid_leading.is_some();
        // C's SWMR datasets share the dcpl H5Pset_fill_value set
        // (NDFileHDF5.cpp:3895).
        let fill = detector_fill(self.cfg.fill_value, shape.data_type, shape.elem_size);

        // Every detector dataset (C `detDataMap`), each created with its full
        // nested layout path as the dataset name (default flat `data`
        // without a layout). The `SwmrFileWriter` links it into the group
        // that path names — built just above — under just the leaf, while
        // keeping the full name addressable so a layout
        // `<hardlink target="/entry/.../data">` resolves against it.
        let mut created = Vec::with_capacity(detector_keys.len());
        for key in detector_keys {
            let name = key.trim_start_matches('/');
            let made = if use_grid {
                swmr.create_grid_dataset_with_max(
                    name,
                    datatype.clone(),
                    &grid_dims,
                    &max_shape,
                    &shape.chunk,
                    pipeline.clone(),
                )
            } else {
                swmr.create_streaming_dataset_with_max_frames(
                    name,
                    datatype.clone(),
                    &shape.frame_dims,
                    &shape.chunk,
                    max_shape[0],
                    pipeline.clone(),
                )
            };
            let ds_index = made.map_err(|e| {
                ADError::UnsupportedConversion(format!("SWMR create dataset error: {}", e))
            })?;
            let filled = match &fill {
                DetectorFill::Image(bytes) => swmr.set_dataset_fill_value_bytes(ds_index, bytes),
                DetectorFill::F32(v) => swmr.set_dataset_fill_value(ds_index, v),
                DetectorFill::F64(v) => swmr.set_dataset_fill_value(ds_index, v),
            };
            filled.map_err(|e| {
                ADError::UnsupportedConversion(format!("SWMR fill value error: {}", e))
            })?;
            self.write_detector_attrs(&key, SwmrDataset(&mut swmr, ds_index), array);
            created.push((key, ds_index));
        }
        let lead_axes = grid_leading.as_ref().map_or(0, Vec::len);
        let detectors = Detectors::new(created, default_detector, &shape, lead_axes);
        // The attribute datasets and the layout `<hardlink>` elements, all
        // BEFORE `start_swmr()` so SWMR readers see the nested paths and
        // aliases for the whole streaming window.
        // C `NDFileHDF5.cpp:319`-`325`: `createHardLinks` then `startSWMR`.
        self.create_swmr_attribute_datasets(&mut swmr, &shape);
        write_attribute_datasets(
            &mut self.attr_datasets,
            &self.file_attributes,
            LayoutWhen::OnFileOpen,
            None,
            Some(&mut swmr),
        )?;
        // C `storeOnOpenAttributes` (NDFileHDF5.cpp:303), before the
        // performance dataset and the hardlinks (:314, :321).
        self.write_swmr_ndattr_element_attrs(&mut swmr, false);
        let perf = self.create_swmr_performance_dataset(&mut swmr, shape.attr_chunk);
        self.build_swmr_layout_hardlinks(&mut swmr);

        swmr.start_swmr()
            .map_err(|e| ADError::UnsupportedConversion(format!("SWMR start error: {}", e)))?;

        // Compression is applied to SWMR datasets via the filter pipeline
        // above. `compression_dropped` is only set when a compression type was
        // requested but no pipeline could be built for it (an unsupported
        // compressor) — never a silent drop.
        let compression_dropped = self.cfg.compression_type != COMPRESS_NONE && pipeline.is_none();
        if compression_dropped {
            epics_base_rs::stderr_println!(
                "NDFileHDF5: WARNING — SWMR mode requested compression type {} \
                 but no filter pipeline could be built for it; the SWMR file \
                 will be written UNCOMPRESSED.",
                self.cfg.compression_type
            );
        }

        let grid = grid_leading.map(|leading| SwmrGridLayout {
            leading,
            frame_dims: shape.frame_dims.clone(),
            chunk: shape.chunk.clone(),
            elem_size: shape.elem_size,
        });
        self.handle = Some(Hdf5Handle::Swmr {
            _claim: claim,
            writer: swmr,
            detectors,
            compression_dropped,
            grid,
            perf,
            shape,
        });
        self.open_posts.lock().push([OpenPost::SwmrRunning(true)]);
        Ok(())
    }

    /// Build every group node declared in the loaded layout XML against a
    /// `SwmrFileWriter`, the SWMR counterpart of `build_layout_groups`.
    ///
    /// Paths are created parent-first (shortest path-depth first) via the
    /// rust-hdf5 0.2.17 `SwmrFileWriter::create_group` API, which takes the
    /// parent group path and a leaf name. Called from `open_swmr` before
    /// `start_swmr()` so the groups are visible to SWMR readers for the whole
    /// streaming window. No-op when no layout is loaded.
    fn build_swmr_layout_groups(&self, swmr: &mut SwmrFileWriter) -> ADResult<()> {
        let layout = match self.layout.as_ref() {
            Some(l) => l,
            None => return Ok(()),
        };
        post_unknown_types(
            &self.open_posts,
            layout.tree_attributes(self.cfg.store_attributes),
        );
        for (path, node) in &layout_group_nodes(layout) {
            let (parent, leaf) = match path.rsplit_once('/') {
                Some((p, l)) => (format!("/{}", p), l),
                None => ("/".to_string(), path.as_str()),
            };
            swmr.create_group(&parent, leaf).map_err(|e| {
                ADError::UnsupportedConversion(format!("SWMR layout group '{}': {}", path, e))
            })?;
            for d in &node.datasets {
                if d.source == crate::hdf5_layout::LayoutSource::Constant {
                    let made = write_swmr_const_dataset(
                        swmr,
                        &format!("{}/{}", path, d.name),
                        d,
                        &self.created_attrs,
                    );
                    left_out(&self.open_posts, made, |line| {
                        [line, constant_dataset_left_out(&d.name)]
                    });
                }
            }
            // C attaches the group's constant <attribute> nodes (NX_class) via
            // writeHdfAttributes, under StoreAttr (NDFileHDF5.cpp:690-696); the
            // absolute group path is `/<path>`.
            if self.cfg.store_attributes {
                let group_path = format!("/{}", path);
                let mut target = self.created_attrs.on(path, SwmrGroup(swmr, &group_path));
                write_group_constant_attrs(&mut target, &node.attributes);
            }
        }
        Ok(())
    }

    /// Materialise every `<hardlink>` declared in the loaded layout XML against
    /// a `SwmrFileWriter`, the SWMR counterpart of `build_layout_hardlinks`.
    ///
    /// Uses the rust-hdf5 0.2.17 `SwmrFileWriter::create_hard_link` API. Called
    /// from `open_swmr` after the layout groups and image dataset exist and
    /// before `start_swmr()` — matching C `NDFileHDF5.cpp:319`-`320`
    /// `createHardLinks`, which runs before `startSWMR`. A link created before
    /// `start_swmr()` is visible to SWMR readers for the whole streaming
    /// window. No-op when no layout is loaded.
    fn build_swmr_layout_hardlinks(&self, swmr: &mut SwmrFileWriter) {
        let Some(layout) = self.layout.as_ref() else {
            return;
        };
        fn collect<'a>(
            g: &'a crate::hdf5_layout::LayoutGroup,
            prefix: &str,
            out: &mut Vec<(String, &'a crate::hdf5_layout::LayoutHardlink)>,
        ) {
            let here = if prefix.is_empty() {
                g.name.clone()
            } else {
                format!("{}/{}", prefix, g.name)
            };
            for hl in &g.hardlinks {
                out.push((here.clone(), hl));
            }
            for sub in &g.groups {
                collect(sub, &here, out);
            }
        }
        let mut links = Vec::new();
        for g in &layout.groups {
            collect(g, "", &mut links);
        }
        for (parent_path, hl) in &links {
            let parent = format!("/{}", parent_path);
            let made = swmr.create_hard_link(&parent, &hl.name, &hl.target);
            left_out(&self.open_posts, made, |_| {
                [hardlink_left_out(parent_path, hl)]
            });
        }
    }

    /// The `<attribute>` nodes the layout attaches to the dataset whose full
    /// name is `full` (leading slash optional).
    fn layout_dataset_attrs(&self, full: &str) -> Vec<crate::hdf5_layout::LayoutAttribute> {
        let full = full.trim_start_matches('/');
        let mut attrs = Vec::new();
        if let Some(layout) = self.layout.as_ref() {
            layout.for_each_dataset(|path, d| {
                if format!("{}/{}", path, d.name).trim_start_matches('/') == full {
                    attrs.extend(d.attributes.iter().cloned());
                }
            });
        }
        attrs
    }

    /// The detector dataset `key`'s attributes as both opens write them: the
    /// layout XML's `constant` ones (e.g. the NeXus `signal=1` marker), then
    /// the NDArray geometry. `ndattribute`-sourced nodes carry per-frame
    /// values and are written with the element attributes.
    fn write_detector_attrs(&self, key: &str, target: impl AttrTarget, array: &NDArray) {
        let layout_attrs = self.layout_dataset_attrs(key);
        let mut target = self.created_attrs.on(key, target);
        for a in layout_attrs
            .iter()
            .filter(|a| a.source == crate::hdf5_layout::LayoutSource::Constant)
        {
            let _ = target.layout_constant(a);
        }
        for (name, vals) in ndarray_default_attrs(array, &layout_attrs) {
            let _ = target.numbers(name, &vals);
        }
    }

    /// Resolve the on-disk dataset/group paths from the loaded layout XML.
    ///
    /// With a valid layout this places the image dataset at the layout's
    /// `det_default` dataset path and the NDAttribute and performance datasets
    /// in C's groups (`Hdf5Layout::ndattr_home`, `performance_group`).
    ///
    /// All returned paths have the leading `/` stripped, since `rust-hdf5`
    /// keys datasets/groups without a leading slash.
    fn resolve_layout_paths(&mut self) {
        let strip = |s: String| s.trim_start_matches('/').to_string();
        match self.layout.as_ref() {
            Some(layout) => {
                self.resolved_dataset_path = layout
                    .detector_dataset_path()
                    .map(strip)
                    .unwrap_or_else(|| self.dataset_name.clone());
                self.resolved_ndattr_group = layout.ndattr_home().map(strip);
                self.resolved_perf_group = layout.performance_group().map(strip);
            }
            None => {
                self.resolved_dataset_path = self.dataset_name.clone();
                self.resolved_ndattr_group = None;
                self.resolved_perf_group = None;
            }
        }
    }

    /// Build every group node declared in the loaded layout XML so that empty
    /// NeXus-style groups (e.g. an `NXdata` placeholder) also exist on disk,
    /// not just the groups implied by the dataset placement. No-op when no
    /// layout is loaded.
    ///
    /// `rust-hdf5` 0.2.15's `create_group` errors on a duplicate path, so each
    /// distinct group path is created exactly once via a created-set; paths
    /// are processed shortest-first so a parent always exists before a child.
    fn build_layout_groups(&self, file: &H5File) -> ADResult<()> {
        let layout = match self.layout.as_ref() {
            Some(l) => l,
            None => return Ok(()),
        };
        post_unknown_types(
            &self.open_posts,
            layout.tree_attributes(self.cfg.store_attributes),
        );
        for (path, node) in &layout_group_nodes(layout) {
            let (parent, leaf) = match path.rsplit_once('/') {
                Some((p, l)) => (p, l),
                None => ("", path.as_str()),
            };
            // The parent path was created earlier (shorter, sorted first).
            let parent_group = if parent.is_empty() {
                None
            } else {
                Some(Self::open_write_group(file, parent)?)
            };
            let group = match parent_group.as_ref() {
                Some(g) => g.create_group(leaf),
                None => file.create_group(leaf),
            }
            .map_err(|e| {
                ADError::UnsupportedConversion(format!("HDF5 layout group '{}': {}", path, e))
            })?;
            for d in &node.datasets {
                if d.source == crate::hdf5_layout::LayoutSource::Constant {
                    let made = write_const_dataset(&group, d, &self.created_attrs);
                    left_out(&self.open_posts, made, |line| {
                        [line, constant_dataset_left_out(&d.name)]
                    });
                }
            }
            // C attaches the group's constant <attribute> nodes (e.g. the NeXus
            // NX_class markers) via writeHdfAttributes, under StoreAttr
            // (NDFileHDF5.cpp:690-696).
            if self.cfg.store_attributes {
                let mut target = self.created_attrs.on(path, &group);
                write_group_constant_attrs(&mut target, &node.attributes);
            }
        }
        Ok(())
    }

    /// Materialise every `<hardlink>` declared in the loaded layout XML.
    ///
    /// A layout `<hardlink name="..." target="..."/>` inside a `<group>`
    /// declares an HDF5 hard link: an additional name (`name`, a leaf within
    /// the enclosing group) for the object already living at `target` (an
    /// absolute object path). C++ `NDFileHDF5::createHardLinks` walks the
    /// layout after the groups/datasets exist and calls `H5Lcreate_hard`.
    ///
    /// Called from `close_file` for the standard (non-SWMR) close path so that
    /// both the primary image dataset and the per-frame NDAttribute datasets —
    /// any of which a hardlink may target — already exist on disk. No-op when
    /// no layout is loaded.
    ///
    /// `file` is the live `Standard` write-mode HDF5 handle. The SWMR path has
    /// its own counterpart, `build_swmr_layout_hardlinks`, which runs before
    /// `start_swmr()` (C++ `NDFileHDF5.cpp:319`-`325`: `createHardLinks` then
    /// `startSWMR`) so SWMR readers see the links during streaming.
    fn build_layout_hardlinks(&self, file: &H5File) {
        let Some(layout) = self.layout.as_ref() else {
            return;
        };
        // Collect (parent_group_path, hardlink) for every group in the tree.
        fn collect<'a>(
            g: &'a crate::hdf5_layout::LayoutGroup,
            prefix: &str,
            out: &mut Vec<(String, &'a crate::hdf5_layout::LayoutHardlink)>,
        ) {
            let here = if prefix.is_empty() {
                g.name.clone()
            } else {
                format!("{}/{}", prefix, g.name)
            };
            for hl in &g.hardlinks {
                out.push((here.clone(), hl));
            }
            for sub in &g.groups {
                collect(sub, &here, out);
            }
        }
        let mut links = Vec::new();
        for g in &layout.groups {
            collect(g, "", &mut links);
        }
        for (parent_path, hl) in &links {
            // C resolves the target from the file (`H5Lcreate_hard(this->file,
            // target, …)`, NDFileHDF5.cpp:738); `H5Group::link` resolves a
            // relative one from the group.
            let target = match hl.target.as_str() {
                t if t.is_empty() || t.starts_with('/') => t.to_owned(),
                t => format!("/{t}"),
            };
            let made = Self::open_write_group(file, parent_path).and_then(|parent| {
                parent
                    .link(&hl.name, &target)
                    .map_err(|e| ADError::UnsupportedConversion(e.to_string()))
            });
            left_out(&self.open_posts, made, |_| {
                [hardlink_left_out(parent_path, hl)]
            });
        }
    }

    /// Re-open an already-created group by full path in write mode. In write
    /// mode `H5Group::group` returns a handle without verification, so this is
    /// a pure handle constructor walking each path segment.
    fn open_write_group(file: &H5File, path: &str) -> ADResult<rust_hdf5::H5Group> {
        let mut current: Option<rust_hdf5::H5Group> = None;
        for seg in path.split('/').filter(|s| !s.is_empty()) {
            let next = match current.as_ref() {
                Some(g) => g.group(seg),
                None => file.root_group().group(seg),
            }
            .map_err(|e| {
                ADError::UnsupportedConversion(format!("HDF5 group reopen '{}': {}", seg, e))
            })?;
            current = Some(next);
        }
        // An empty path is the root group.
        Ok(current.unwrap_or_else(|| file.root_group()))
    }

    /// Create every detector-source dataset at open in standard mode. Each is
    /// an extensible `[nframes, .., Y, X]` array whose leading dimension later
    /// frames extend (C++ `NDFileHDF5Dataset`). C creates one
    /// `NDFileHDF5Dataset` per `<dataset source="detector">` node up front
    /// (`createDatasetDetector`, NDFileHDF5.cpp:1324-1357) and routes frames
    /// among them; the common single-dataset layout produces exactly one. All
    /// datasets share the datatype/dataspace/frame shape of the open array.
    fn create_detector_datasets(
        &self,
        h5file: &H5File,
        plan: &OpenPlan,
        array: &NDArray,
    ) -> ADResult<Detectors<rust_hdf5::H5Dataset>> {
        let OpenPlan {
            shape,
            dims,
            leading,
            max_shape,
            detector_keys,
            default_detector,
            datatype,
            pipeline,
        } = plan;
        let ds_data_type = shape.data_type;
        let stored_elem_size = shape.elem_size;

        // Build the layout group hierarchy (if a layout XML is loaded) before
        // placing the dataset. With no layout this is a no-op and the dataset
        // lands flat at the file root.
        self.build_layout_groups(h5file)?;

        let fill = detector_fill(self.cfg.fill_value, ds_data_type, stored_elem_size);

        macro_rules! create_ds {
            ($t:ty, $h5file:expr, $ds_group:expr, $ds_name:expr) => {{
                let mut builder = match $ds_group.as_ref() {
                    Some(g) => g.new_dataset::<$t>(),
                    None => $h5file.new_dataset::<$t>(),
                }
                .shape(dims)
                .chunk(&shape.chunk[..])
                .max_shape(max_shape);
                // C parity: NDFileHDF5 sets HDF5_fillValue on the dataset
                // creation property list (H5Pset_fill_value), so unwritten
                // chunks read back as `fill` rather than zero.
                builder = builder.datatype(datatype.clone());
                builder = match &fill {
                    DetectorFill::Image(bytes) => builder.fill_value_bytes(bytes),
                    DetectorFill::F32(v) => builder.fill_value(*v as $t),
                    DetectorFill::F64(v) => builder.fill_value(*v as $t),
                };
                if let Some(pl) = pipeline {
                    builder = builder.filter_pipeline(pl.clone());
                }
                builder.create($ds_name.as_str()).map_err(|e| {
                    ADError::UnsupportedConversion(format!("HDF5 dataset error: {}", e))
                })?
            }};
        }

        if let Some(path) = self.hostname_group()
            && let Ok(group) = Self::open_write_group(h5file, path)
        {
            let _ = self
                .created_attrs
                .on(path, &group)
                .string("hostname", &self.hostname);
        }

        // Every detector-source dataset (C `detDataMap`). Keys are
        // leading-slash full names so the `detector_data_destination` routing
        // value matches C `detDataMap`.
        let mut created = Vec::with_capacity(detector_keys.len());
        for key in detector_keys {
            // Resolve each dataset's parent group and leaf name. A key is e.g.
            // `/entry/instrument/detector/data` with a layout, or `/data` flat.
            let stripped = key.trim_start_matches('/');
            let (ds_group, ds_name): (Option<rust_hdf5::H5Group>, String) =
                match stripped.rsplit_once('/') {
                    Some((group_path, leaf)) => (
                        Some(Self::open_write_group(h5file, group_path)?),
                        leaf.to_string(),
                    ),
                    None => (None, stripped.to_string()),
                };
            // Dispatch the dataset element type on `ds_data_type`: the original
            // (uncompressed) type for a pre-compressed array — whose `array.data`
            // is the collapsed `U8` byte buffer — and the buffer's own type
            // otherwise.
            let ds = match ds_data_type {
                NDDataType::Int8 => create_ds!(i8, h5file, ds_group, ds_name),
                NDDataType::UInt8 => create_ds!(u8, h5file, ds_group, ds_name),
                NDDataType::Int16 => create_ds!(i16, h5file, ds_group, ds_name),
                NDDataType::UInt16 => create_ds!(u16, h5file, ds_group, ds_name),
                NDDataType::Int32 => create_ds!(i32, h5file, ds_group, ds_name),
                NDDataType::UInt32 => create_ds!(u32, h5file, ds_group, ds_name),
                NDDataType::Int64 => create_ds!(i64, h5file, ds_group, ds_name),
                NDDataType::UInt64 => create_ds!(u64, h5file, ds_group, ds_name),
                NDDataType::Float32 => create_ds!(f32, h5file, ds_group, ds_name),
                NDDataType::Float64 => create_ds!(f64, h5file, ds_group, ds_name),
            };
            self.write_detector_attrs(key, &ds, array);
            created.push((key.clone(), ds));
        }
        Ok(Detectors::new(
            created,
            *default_detector,
            shape,
            leading.as_ref().map_or(1, Vec::len),
        ))
    }

    /// Resolve which detector dataset a frame is written to (C
    /// `NDFileHDF5::writeFile`, NDFileHDF5.cpp:1449-1474), standard or SWMR.
    /// The default is `defDsetName`, the open's default detector dataset. When
    /// the layout's `<global name="detector_data_destination" ndattribute="X"/>`
    /// names an NDAttribute that the frame carries as a *string* whose value is
    /// an existing detector-dataset key, that key is the destination; an
    /// unknown value falls back to the default. A present-but-non-string
    /// attribute is an error, matching C (`getValue(NDAttrString,…)` →
    /// `ND_ERROR`, which aborts the write).
    fn resolve_destination_key(&self, array: &NDArray) -> ADResult<Destination> {
        let attr_name = self
            .layout
            .as_ref()
            .and_then(|l| l.detector_data_destination.as_deref())
            .filter(|s| !s.is_empty());
        // C 1451-1452: a missing destination attribute keeps the default with
        // no error (only a present-but-unreadable one aborts).
        let named = match attr_name.map(|n| (n, array.attributes.get(n))) {
            Some((attr_name, Some(attr))) => {
                Some(attr.value.as_string_typed().ok_or_else(|| {
                    ADError::UnsupportedConversion(format!(
                        "HDF5 detector_data_destination attribute '{}' is not a string",
                        attr_name
                    ))
                })?)
            }
            _ => None,
        };
        match &self.handle {
            Some(handle) => Ok(handle.destination(named)),
            None => Err(ADError::UnsupportedConversion(
                "dataset not initialised".into(),
            )),
        }
    }

    /// Write a frame in standard (non-SWMR) mode, routing it to its detector
    /// dataset (C `detector_data_destination`) and extending that dataset's
    /// leading dimension. Each detector dataset keeps its own frame counter and
    /// band; the file-wide `frame_count` is the total across all of them.
    fn write_standard(&mut self, array: &NDArray, dest: Destination) -> Result<(), FrameError> {
        let Some(Hdf5Handle::Standard {
            shape, detectors, ..
        }) = &self.handle
        else {
            return Err(ADError::UnsupportedConversion("dataset not initialised".into()).into());
        };
        let Destination { index, elsewhere } = dest;
        // Every frame needs its positions; only the default dataset's go
        // there (NDFileHDF5.cpp:1480-1517).
        let offsets = self
            .frame_positions(&shape.extra_dims, array)
            .map_err(FrameError::Dataset)?;
        let positions = offsets.clone().filter(|_| self.multi_frame && !elsewhere);
        if let Some(offsets) = &positions {
            shape
                .extra_dims
                .check_positions(offsets, &detectors.datasets[index].name)
                .map_err(FrameError::Dataset)?;
        }
        let chunk_bytes = self.direct_chunk(shape, array)?;

        let elem_size = shape.elem_size;

        {
            let Some(Hdf5Handle::Standard {
                detectors,
                leading,
                shape,
                ..
            }) = self.handle.as_mut()
            else {
                return Err(ADError::UnsupportedConversion(
                    "HDF5 detector datasets not initialised".into(),
                )
                .into());
            };
            let (frame_dims, chunk) = (&shape.frame_dims, &shape.chunk);
            let fc = Self::frames_per_chunk(chunk, chunk.len() - frame_dims.len());
            let det = &mut detectors.datasets[index];

            // The frame's leading-axis coordinates: its positions, or the
            // per-dataset odometer.
            let frame_idx = det.frame_count as u64;
            // Frames in order along the one extensible axis go out a whole
            // `fc`-deep chunk at a time.
            let banded = leading.is_none() && positions.is_none();
            let coords = match (positions, &leading) {
                (Some(offsets), _) => offsets,
                (None, Some(lead)) => {
                    next_cell(det.frame_count, lead).map_err(FrameError::Dataset)?
                }
                (None, None) => vec![frame_idx],
            };
            // The extent takes the frame once it is written or staged.
            let extent: Vec<u64> = det
                .extent
                .iter()
                .zip(&coords)
                .map(|(&e, &c)| e.max(c + 1))
                .collect();

            if let Some(cb) = &chunk_bytes {
                // Direct chunk write. The frame passed the one-frame chunk check
                // above, so each frame is exactly one chunk at its coordinates.
                // filter_mask = 0: the codec already applied the full pipeline.
                let mut at = coords.clone();
                at.resize(chunk.len(), 0);
                det.ds.write_chunk_raw_at(&at, cb, 0).map_err(|e| {
                    FrameError::Dataset(ADError::UnsupportedConversion(format!(
                        "HDF5 direct chunk write error: {}",
                        e
                    )))
                })?;
            } else if !banded
                && chunk[..chunk.len() - frame_dims.len()]
                    .iter()
                    .any(|&c| c > 1)
            {
                // The frame shares its chunk with frames that come in any
                // order, so it is patched in, as C's hyperslab write does.
                let frame = det
                    .frame_band
                    .one(array.data())
                    .map_err(FrameError::Dataset)?;
                let mut dims = extent.clone();
                dims.extend_from_slice(frame_dims);
                det.ds.set_extent(&dims).map_err(|e| {
                    FrameError::Dataset(ADError::UnsupportedConversion(format!(
                        "HDF5 set_extent error: {}",
                        e
                    )))
                })?;
                Self::write_frame_slice(
                    &det.ds,
                    &coords,
                    frame_dims,
                    frame,
                    elem_size,
                    shape.data_type,
                )
                .map_err(FrameError::Dataset)?;
            } else {
                // Uncompressed: frames accumulate in this dataset's band and a
                // full `fc`-deep band is flushed as a grid of write_chunks_at
                // tiles; close_file flushes the partial final band. Unbanded,
                // every leading chunk is 1, so `fc == 1` and each frame is
                // placed at its coordinates.
                let band = det
                    .frame_band
                    .add(array.data(), fc)
                    .map_err(FrameError::Dataset)?;
                if let Some(band) = band {
                    let leading_coords = if banded {
                        vec![frame_idx / fc as u64]
                    } else {
                        coords
                    };
                    Self::flush_band(&det.ds, &leading_coords, band, frame_dims, chunk, elem_size)
                        .map_err(FrameError::Dataset)?;
                }
            }
            det.extent = extent;
            det.frame_count += 1;
        }

        // C `writeAttributeDataset(OnFrame)` follows the frame; a dataset that
        // follows the default dataset's dimensions skips a frame sent elsewhere
        // (NDFileHDF5.cpp:1560-1570).
        if self.cfg.store_attributes && !(self.cfg.dim_att_datasets && elsewhere) {
            write_attribute_datasets(
                &mut self.attr_datasets,
                &self.file_attributes,
                LayoutWhen::OnFrame,
                offsets.as_deref(),
                None,
            )
            .map_err(FrameError::Dataset)?;
        }
        Ok(())
    }

    /// One attribute time-series dataset per NDAttribute, preserving the
    /// NDAttrValue numeric type. Mirrors C++ `createAttributeDataset`.
    fn attribute_datasets(&self, open: &OpenShape) -> Vec<AttributeDataset> {
        if !self.cfg.store_attributes {
            return Vec::new();
        }
        let layout = self.layout.as_ref();
        let home = self.resolved_ndattr_group.as_deref();
        let shape = self.attribute_shape(open);
        let mut declared = Vec::new();
        // A dimAttDatasets dataset takes the frame's offsets on its axes.
        let axes: Vec<usize> = match &shape {
            _ if !self.cfg.dim_att_datasets => Vec::new(),
            AttrShape::Series { .. } => vec![0],
            AttrShape::Grid { dims, .. } => (0..dims.len()).collect(),
            AttrShape::Scalar => Vec::new(),
        };
        let mut datasets: Vec<AttributeDataset> = self
            .file_attributes
            .iter()
            .filter_map(|attr| {
                // C `find_dset_ndattr` places a declared dataset; any other goes
                // to the default group, or nowhere without one
                // (NDFileHDF5.cpp:2792-2857).
                let (group, dset_name, when) =
                    match layout.and_then(|l| l.ndattribute_dataset(&attr.name)) {
                        Some((g, d)) => {
                            declared.extend(&d.attributes);
                            (
                                g.trim_start_matches('/').to_string(),
                                d.name.clone(),
                                d.when,
                            )
                        }
                        None => (home?.to_string(), attr.name.clone(), LayoutWhen::OnFrame),
                    };
                // C `createAttributeDataset`: in PositionMode an attribute a
                // `HDF5_posIndexDim*` names is a plain series of that axis's
                // values (NDFileHDF5.cpp:2803-2809).
                let (shape, axes) = match self.attribute_index(&open.extra_dims, &attr.name) {
                    Some(i) if self.cfg.dim_att_datasets && open.extra_dims.positioned => (
                        AttrShape::Series {
                            chunk: open.attr_chunk,
                        },
                        vec![i],
                    ),
                    _ => (shape.clone(), axes.clone()),
                };
                // Rows only append, so a positioned series is a grid. It has no
                // edge of its own (C `extendIndexDataSet`): `check_positions`
                // bounds the frames of a file with a frame axis, and a Single
                // file's go to any position.
                let shape = match shape {
                    AttrShape::Series { chunk }
                        if open.extra_dims.positioned && !axes.is_empty() =>
                    {
                        AttrShape::Grid {
                            dims: vec![u64::MAX],
                            chunk: vec![chunk],
                        }
                    }
                    shape => shape,
                };
                Some(AttributeDataset::new(
                    attr, group, dset_name, when, shape, axes,
                ))
            })
            .collect();
        // writeHdfAttributes on each declared dataset (:2816).
        post_unknown_types(&self.open_posts, declared);
        // C writes and flushes NDArrayUniqueId after every other attribute
        // (NDFileHDF5.cpp:355-390, :2955-2992), so a SWMR reader that sees a
        // frame's id sees the rest of it. Writes follow this list, and so does
        // rust-hdf5's flush, which publishes datasets in creation order.
        datasets.sort_by_key(|ad| ad.name == "NDArrayUniqueId");
        datasets
    }

    /// C `isAttributeIndex` (NDFileHDF5.cpp:3956-3971): the extra dimension,
    /// outermost first, whose `HDF5_posIndexDim*` names `name`. The last match
    /// wins; one past `nExtraDims` is none, where C goes on to read
    /// `offsets[-k]`.
    fn attribute_index(&self, extra: &OpenExtraDims, name: &str) -> Option<usize> {
        let i = self.cfg.pos_index_names.iter().rposition(|n| n == name)?;
        (extra.sizes.len() - 1).checked_sub(i)
    }

    /// Effective chunk depth for the NDAttribute datasets and the performance
    /// dataset's leading dimension, mirroring C `calculateAttributeChunking`
    /// (NDFileHDF5.cpp:2869-2920). The `HDF5_NDAttributeChunk` param (0 = auto):
    /// when auto, Single mode chunks at 1; otherwise at the capture target
    /// (`NDFileNumCapture`), or `16*1024` when that is unlimited (≤ 0).
    fn attribute_chunking(&self) -> u64 {
        if self.cfg.chunk.ndattr_chunk != 0 {
            return self.cfg.chunk.ndattr_chunk as u64;
        }
        if !self.multi_frame {
            return 1;
        }
        if self.num_capture > 0 {
            self.num_capture as u64
        } else {
            16 * 1024
        }
    }

    /// C `createAttributeDataset`'s geometry (NDFileHDF5.cpp:2803-2813):
    /// `createDataset(chunking)`, or under `HDF5_dimAttDatasets` the frame's
    /// extra dimensions, chunked by `calculateAttributeChunking`'s
    /// per-dimension values (:2885-2915).
    fn attribute_shape(&self, open: &OpenShape) -> AttrShape {
        if !self.cfg.dim_att_datasets {
            return AttrShape::Series {
                chunk: open.attr_chunk,
            };
        }
        if !self.multi_frame {
            return AttrShape::Scalar;
        }
        // C `mdim_chunking[k]`; an extra-dimension size here is at least 1.
        let chunk = |size: u64| match (self.cfg.chunk.ndattr_chunk, self.num_capture) {
            (0, 0) => 32,
            (0, _) => size,
            (c, _) => c as u64,
        };
        match open.extra_dims.axes() {
            // C's rank-1 dataset grows as a series (NDFileHDF5AttributeDataset.cpp:385-389).
            None => AttrShape::Series {
                chunk: chunk(open.extra_dims.sizes[0]),
            },
            Some(dims) => AttrShape::Grid {
                chunk: dims.iter().map(|&d| chunk(d)).collect(),
                dims,
            },
        }
    }

    /// Reset and seed [`Self::ndattr_first_values`] (ADP-79) from the
    /// open's `pFileAttributes`. No-op unless the layout declares
    /// `<attribute source="ndattribute">` on a group or dataset (the default
    /// NeXus layout declares none).
    ///
    /// C stores these only when StoreAttr is 1 (NDFileHDF5.cpp:297-309); with
    /// it 0 the cache stays empty, so no element-attr has a value to write.
    fn seed_ndattr_element_values(&mut self) {
        self.ndattr_first_values.clear();
        let Some(layout) = self.layout.as_ref().filter(|_| self.cfg.store_attributes) else {
            return;
        };
        for e in layout.ndattribute_element_attrs() {
            if let Some(attr) = self.file_attributes.get(&e.ndattribute) {
                self.ndattr_first_values
                    .insert(e.ndattribute, attr.value.clone());
            }
        }
    }

    /// Materialise the layout `<attribute source="ndattribute">` nodes as HDF5
    /// attributes on their groups/datasets (C `storeOnOpenCloseAttribute`), in
    /// C's two phases: the `OnFileOpen`/`OnFrame` ones with the open's values,
    /// at the open; at the close the `OnFileClose` ones with the last frame's.
    /// The HDF5 attribute datatype follows the live NDAttribute value (C `typeNd2Hdf` on
    /// the runtime type); an undefined/absent value is skipped.
    ///
    /// Group attributes are written through the file handle. Dataset attributes
    /// need a live dataset handle: a detector dataset retains its create-time
    /// handle in `detectors`, and the others are reopened by full path through
    /// `H5File::dataset_writer` (rust-hdf5 0.2.22), so dataset element-attrs are
    /// honoured for every dataset.
    fn flush_ndattr_element_attrs(
        &self,
        file: &H5File,
        detectors: &Detectors<rust_hdf5::H5Dataset>,
        at_close: bool,
    ) {
        let Some(layout) = self.layout.as_ref() else {
            return;
        };
        for e in layout.ndattribute_element_attrs() {
            if (e.when == LayoutWhen::OnFileClose) != at_close {
                continue;
            }
            let path = e.element_path.trim_start_matches('/');
            let Some(value) = self.ndattr_element_value(&e) else {
                continue;
            };
            if e.is_dataset {
                if let Some(det) = detectors.get(&e.element_path) {
                    let _ = write_ndattr_value(
                        &mut self.created_attrs.on(path, &det.ds),
                        &e.attr_name,
                        value,
                    );
                } else if let Ok(ds) = file.dataset_writer(path) {
                    let _ = write_ndattr_value(
                        &mut self.created_attrs.on(path, &ds),
                        &e.attr_name,
                        value,
                    );
                }
            } else if let Ok(group) = Self::open_write_group(file, path) {
                let _ = write_ndattr_value(
                    &mut self.created_attrs.on(path, &group),
                    &e.attr_name,
                    value,
                );
            }
        }
    }

    /// The value a layout `<attribute source="ndattribute">` is written with:
    /// `OnFileOpen`/`OnFrame` the open's, `OnFileClose` what `pFileAttributes`
    /// holds at the close, as the OnFileClose datasets read it
    /// (NDFileHDF5.cpp:1661-1663), under StoreAttr.
    fn ndattr_element_value(&self, e: &NdAttrElementAttr) -> Option<&NDAttrValue> {
        match e.when {
            LayoutWhen::OnFileOpen | LayoutWhen::OnFrame => {
                self.ndattr_first_values.get(&e.ndattribute)
            }
            LayoutWhen::OnFileClose => self
                .file_attributes
                .get(&e.ndattribute)
                .filter(|_| self.cfg.store_attributes)
                .map(|a| &a.value),
        }
    }

    /// SWMR counterpart of [`Hdf5Writer::flush_ndattr_element_attrs`], in C's
    /// two phases: before `start_swmr()` the `OnFileOpen`/`OnFrame` nodes
    /// (`storeOnOpenAttributes`), at close the `OnFileClose` ones
    /// (`storeOnCloseAttributes`). Group attrs address the group by path;
    /// dataset attrs address any dataset the open has created (the
    /// detector's and the layout constants) by its path.
    fn write_swmr_ndattr_element_attrs(&self, swmr: &mut SwmrFileWriter, at_close: bool) {
        let Some(layout) = self.layout.as_ref() else {
            return;
        };
        for e in layout.ndattribute_element_attrs() {
            if (e.when == LayoutWhen::OnFileClose) != at_close {
                continue;
            }
            let Some(value) = self.ndattr_element_value(&e) else {
                continue;
            };
            // storeOnOpenCloseAttribute only warns on a failed attribute.
            let path = e.element_path.trim_start_matches('/');
            if e.is_dataset {
                if let Ok(Some(index)) = swmr.dataset_index(path) {
                    let mut target = self.created_attrs.on(path, SwmrDataset(swmr, index));
                    let _ = write_ndattr_value(&mut target, &e.attr_name, value);
                }
            } else {
                let mut target = self
                    .created_attrs
                    .on(path, SwmrGroup(swmr, &e.element_path));
                let _ = write_ndattr_value(&mut target, &e.attr_name, value);
            }
        }
    }

    /// The group the performance dataset goes in, under StorePerform; with
    /// none, C's warning (NDFileHDF5.cpp:2624-2632).
    fn performance_group(&self) -> Option<&str> {
        if !self.cfg.store_performance {
            return None;
        }
        let group = self.resolved_perf_group.as_deref();
        if group.is_none() {
            self.open_posts.lock().lines.push((
                TraceMask::WARNING,
                "NDFileHDF5::writePerformanceDataset No default attribute group defined.\n"
                    .to_owned(),
            ));
        }
        group
    }

    /// C `createPerformanceDataset` (NDFileHDF5.cpp:2596-2671) on a
    /// `SwmrFileWriter`, before `start_swmr()`. `None` where C only warns and
    /// keeps no performance dataset (NDFileHDF5.cpp:313-316), as when an
    /// NDAttribute holds `timestamp`.
    fn create_swmr_performance_dataset(
        &self,
        swmr: &mut SwmrFileWriter,
        attr_chunk: u64,
    ) -> Option<(usize, RowTail)> {
        let group = self.performance_group()?;
        let path = if group.is_empty() {
            "timestamp".to_owned()
        } else {
            format!("{group}/timestamp")
        };
        let made = swmr.create_grid_dataset_with_max(
            &path,
            f64::hdf5_type(),
            &[1, 5],
            &[None, None],
            &[attr_chunk, 5],
            None,
        );
        let index = left_out(&self.open_posts, made, |_| [performance_dataset_left_out()])?;
        Some((index, RowTail::new(attr_chunk, Some(5), 8)))
    }

    /// C `createAttributeDataset` (NDFileHDF5.cpp:2707-2867) on a
    /// `SwmrFileWriter`, before `start_swmr()`: one dataset per NDAttribute
    /// with C's datatype, fill and chunk, its layout constants and
    /// descriptors. `write_swmr` writes the values.
    fn create_swmr_attribute_datasets(&mut self, swmr: &mut SwmrFileWriter, open: &OpenShape) {
        let mut made = Vec::new();
        for mut ad in self.attribute_datasets(open) {
            let path = ad.path();
            let fill = ad.fill();
            let created = match &ad.shape {
                // C `dims_` 1 and `maxdims_` unlimited on every axis
                // (NDFileHDF5AttributeDataset.cpp:251-255, :298-304).
                AttrShape::Grid { dims, chunk } => swmr
                    .create_grid_dataset_with_max(
                        &path,
                        ad.datatype(),
                        &vec![1; dims.len()],
                        &vec![None; dims.len()],
                        chunk,
                        None,
                    )
                    .map(|index| AttrSink::SwmrGrid {
                        index,
                        cells: Vec::new(),
                        dirty: Default::default(),
                    }),
                AttrShape::Series { chunk } => swmr
                    .create_streaming_dataset_with_max_frames(
                        &path,
                        ad.datatype(),
                        &[],
                        &[*chunk],
                        None,
                        None,
                    )
                    .map(AttrSink::Swmr),
                // C's rank-0 `H5Pset_chunk` fails, leaving it contiguous.
                AttrShape::Scalar => swmr
                    .create_dataset_typed(&path, ad.datatype(), &[])
                    .map(AttrSink::SwmrScalar),
            }
            .and_then(|sink| {
                let (AttrSink::Swmr(index)
                | AttrSink::SwmrGrid { index, .. }
                | AttrSink::SwmrScalar(index)) = sink
                else {
                    unreachable!("every SWMR attribute dataset has a writer sink");
                };
                swmr.set_dataset_fill_value_bytes(index, &fill)?;
                Ok((index, sink))
            });
            let Some((index, sink)) = left_out(&self.open_posts, created, |e| {
                [attribute_dataset_left_out(&path, e)]
            }) else {
                continue;
            };
            ad.sink = sink;
            self.describe_attribute_dataset(&ad, SwmrDataset(swmr, index));
            made.push(ad);
        }
        self.attr_datasets = made;
    }

    /// The `<attribute>` nodes of the layout dataset declared for the
    /// NDAttribute `name` (C `find_dset_ndattr`, NDFileHDF5.cpp:2792).
    fn ndattr_dataset_layout_attrs(&self, name: &str) -> &[crate::hdf5_layout::LayoutAttribute] {
        self.layout
            .as_ref()
            .and_then(|l| l.ndattribute_dataset(name))
            .map_or(&[], |(_, d)| d.attributes.as_slice())
    }

    /// The standard file's counterpart of
    /// [`Self::create_swmr_attribute_datasets`].
    fn create_attribute_datasets(&mut self, file: &H5File, open: &OpenShape) {
        let mut made = Vec::new();
        for mut ad in self.attribute_datasets(open) {
            let created = Self::open_write_group(file, &ad.group).and_then(|g| ad.create(&g));
            let Some(ds) = left_out(&self.open_posts, created, |e| {
                [attribute_dataset_left_out(&ad.path(), e)]
            }) else {
                continue;
            };
            self.describe_attribute_dataset(&ad, &ds);
            ad.sink = match &ad.shape {
                AttrShape::Series { chunk } => AttrSink::Rows {
                    ds,
                    rows: RowTail::new(*chunk, None, ad.element_size()),
                },
                AttrShape::Grid { .. } => AttrSink::Grid {
                    ds,
                    cells: Vec::new(),
                    dirty: Default::default(),
                },
                AttrShape::Scalar => AttrSink::Scalar(ds),
            };
            made.push(ad);
        }
        self.attr_datasets = made;
    }

    /// C writes the layout dataset's constant `<attribute>` nodes
    /// (NDFileHDF5.cpp:2816), then up to four self-describing strings
    /// (:2817-2822).
    fn describe_attribute_dataset(&self, ad: &AttributeDataset, target: impl AttrTarget) {
        let mut target = self.created_attrs.on(&ad.path(), target);
        for a in self
            .ndattr_dataset_layout_attrs(&ad.name)
            .iter()
            .filter(|a| a.source == crate::hdf5_layout::LayoutSource::Constant)
        {
            let _ = target.layout_constant(a);
        }
        write_ndattr_descriptors(&mut target, ad);
    }

    /// C `createPerformanceDataset` (NDFileHDF5.cpp:2596-2671) in a standard
    /// file: `[1, 5]` doubles, unwritten. `None` where C only warns and keeps
    /// none (:313-316, :2661-2668), as when an NDAttribute holds `timestamp`.
    fn create_performance_dataset(
        &self,
        file: &H5File,
        attr_chunk: u64,
    ) -> Option<(rust_hdf5::H5Dataset, RowTail)> {
        let perf_group = self.performance_group()?;
        let made = Self::open_write_group(file, perf_group).and_then(|group| {
            group
                .new_dataset::<f64>()
                .shape([1, 5])
                .chunk(&[attr_chunk, 5])
                // C `maxdims = {H5S_UNLIMITED, H5S_UNLIMITED}` (NDFileHDF5.cpp:2600).
                .max_shape(&[None, None])
                .create("timestamp")
                .map_err(|e| ADError::UnsupportedConversion(e.to_string()))
        });
        let ds = left_out(&self.open_posts, made, |_| [performance_dataset_left_out()])?;
        Some((ds, RowTail::new(attr_chunk, Some(5), 8)))
    }

    /// C `verifyChunking` (NDFileHDF5Dataset.cpp:191-230) and the chunk C's
    /// `H5Dwrite_chunk` stores (:291-329): a compressed frame is
    /// direct-chunk-written only when its codec equals the dataset's, one
    /// chunk is exactly one open-time frame, the frame has the open-time dims
    /// on its own axes (:211-216) and no extraDimChunk param is over 1, even
    /// one its axis clamps to 1 (:224-229); any other compressed frame is
    /// refused (:343-348). `None` for an uncompressed frame, which goes
    /// through the dataset's filter as C's H5Dwrite does.
    ///
    /// C wants only the chunk after the frame's last axis to be 1 (:204-209),
    /// so it also takes a frame that drops trailing open-time axes; each one
    /// dropped here must be 1, or the frame is not the whole chunk.
    fn direct_chunk(
        &self,
        shape: &OpenShape,
        array: &NDArray,
    ) -> Result<Option<Vec<u8>>, FrameError> {
        let Some(codec) = array.codec.as_ref() else {
            // The JPEG filter is optional (`build_pipeline`), so rust-hdf5,
            // which cannot encode it, would store this frame unfiltered.
            if shape
                .codec
                .as_ref()
                .is_some_and(|c| c.name == CodecName::JPEG)
            {
                return Err(FrameError::Dataset(ADError::UnsupportedConversion(
                    "HDF5 JPEG filter: no encoder for an uncompressed frame".into(),
                )));
            }
            return Ok(None);
        };
        let (chunk, frame_dims) = (&shape.chunk, &shape.frame_dims);
        let lead_n = chunk.len() - frame_dims.len();
        let one_frame = chunk[..lead_n].iter().all(|&c| c == 1)
            && chunk[lead_n..]
                .iter()
                .zip(frame_dims)
                .all(|(&c, &d)| c == d.max(1))
            && array.dims.len() <= frame_dims.len()
            && frame_dims
                .iter()
                .rev()
                .enumerate()
                .all(|(i, &d)| array.dims.get(i).map_or(d == 1, |a| a.size as u64 == d))
            && !(self.multi_frame && shape.extra_dims.chunks.iter().any(|&c| c > 1));
        if !(one_frame && codecs_match(shape.codec.as_ref(), Some(codec))) {
            return Err(FrameError::Dataset(ADError::Reported {
                lines: vec![
                    "NDFileHDF5Dataset::writeFile ERROR Unable to write pre-compressed \
                     data - mismatched chunk definition\n"
                        .to_owned(),
                ],
                message: "Unable to write pre-compressed data - mismatched chunk definition"
                    .to_owned(),
                cause: None,
            }));
        }
        let total_bytes =
            frame_dims.iter().product::<u64>() as usize * codec.original_data_type.element_size();
        Ok(Some(codec_chunk_bytes(
            codec,
            total_bytes,
            array.data().as_u8_slice(),
        )))
    }

    /// Write a frame in SWMR mode to its destination's dataset, as
    /// [`Self::write_standard`] routes it.
    fn write_swmr(&mut self, array: &NDArray, dest: Destination) -> Result<(), FrameError> {
        let Some(Hdf5Handle::Swmr {
            shape, detectors, ..
        }) = &self.handle
        else {
            return Err(FrameError::Before(ADError::UnsupportedConversion(
                "no SWMR writer open".into(),
            )));
        };
        // Every frame needs its positions; only the default dataset's go
        // there (NDFileHDF5.cpp:1480-1517).
        let offsets = self
            .frame_positions(&shape.extra_dims, array)
            .map_err(FrameError::Dataset)?;
        let positions = offsets
            .as_deref()
            .filter(|_| self.multi_frame && !dest.elsewhere);
        if let Some(offsets) = positions {
            shape
                .extra_dims
                .check_positions(offsets, &detectors.datasets[dest.index].name)
                .map_err(FrameError::Dataset)?;
        }
        let chunk_bytes = self.direct_chunk(shape, array)?;

        let Some(Hdf5Handle::Swmr {
            ref mut writer,
            ref mut detectors,
            ref grid,
            ..
        }) = self.handle
        else {
            return Err(FrameError::Before(ADError::UnsupportedConversion(
                "no SWMR writer open".into(),
            )));
        };
        let det = &mut detectors.datasets[dest.index];
        let ds_index = det.ds;

        // A grid frame's leading coordinates: its positions, or this
        // dataset's odometer (C `nextRecord_`).
        let leading_coords = match (grid, positions) {
            (None, _) => None,
            (Some(_), Some(p)) => Some(std::borrow::Cow::Borrowed(p)),
            (Some(g), None) => Some(std::borrow::Cow::Owned(
                next_cell(det.frame_count, &g.leading).map_err(FrameError::Dataset)?,
            )),
        };
        let staged = match chunk_bytes {
            Some(_) => None,
            None => Some(
                det.frame_band
                    .one(array.data())
                    .map_err(FrameError::Dataset)?,
            ),
        };
        // The grid's dims with this frame in, C `dims_` then the frame; the
        // frame is staged, so checked, before the dataset grows for it.
        let grown: Option<Vec<u64>> = grid.as_ref().zip(leading_coords.as_deref()).map(|(g, c)| {
            det.extent
                .iter()
                .zip(c)
                .map(|(&e, &c)| e.max(c + 1))
                .chain(g.frame_dims.iter().copied())
                .collect()
        });
        if let Some(dims) = &grown {
            writer.set_extent(ds_index, dims).map_err(|e| {
                FrameError::Dataset(ADError::UnsupportedConversion(format!(
                    "SWMR set_extent error: {}",
                    e
                )))
            })?;
        }

        // A pre-compressed frame is one chunk, stored verbatim; filter_mask 0
        // because the codec applied the whole pipeline.
        if let Some(cb) = chunk_bytes {
            let stored = match (grid.as_ref(), leading_coords) {
                (Some(g), Some(coords)) => {
                    let mut at = coords.into_owned();
                    at.resize(g.chunk.len(), 0);
                    writer.write_chunk_raw_at(ds_index, &at, &cb, 0)
                }
                _ => writer.append_frame_raw(ds_index, &cb, 0),
            };
            stored.map_err(|e| {
                FrameError::Dataset(ADError::UnsupportedConversion(format!(
                    "SWMR direct chunk write error: {}",
                    e
                )))
            })?;
        } else if let Some(frame) = staged {
            // The SWMR streaming dataset declares a little-endian element type and
            // both `append_frame` and `write_chunks_at` copy the supplied `&[u8]`
            // verbatim, so they take the frame as the band gives it.
            match (grid.as_ref(), leading_coords) {
                // A chunk shared with other frames is patched, as on the
                // standard path.
                (Some(g), Some(leading_coords))
                    if g.chunk[..g.leading.len()].iter().any(|&c| c > 1) =>
                {
                    let starts: Vec<u64> = leading_coords
                        .iter()
                        .copied()
                        .chain(g.frame_dims.iter().map(|_| 0))
                        .collect();
                    let counts: Vec<u64> = leading_coords
                        .iter()
                        .map(|_| 1)
                        .chain(g.frame_dims.iter().copied())
                        .collect();
                    writer
                        .write_slice(ds_index, &starts, &counts, frame)
                        .map_err(|e| {
                            FrameError::Dataset(ADError::UnsupportedConversion(format!(
                                "SWMR write_slice error: {}",
                                e
                            )))
                        })?;
                }
                // Otherwise each frame is its own chunk(s), placed as the
                // standard path's `flush_band` places them.
                (Some(g), Some(leading_coords)) => {
                    let writes = Self::band_chunk_writes(
                        &leading_coords,
                        frame,
                        &g.frame_dims,
                        &g.chunk,
                        g.elem_size,
                    )
                    .map_err(FrameError::Dataset)?;
                    let chunks: Vec<(&[u64], &[u8])> =
                        writes.iter().map(|(c, b)| (&c[..], &b[..])).collect();
                    writer.write_chunks_at(ds_index, &chunks).map_err(|e| {
                        FrameError::Dataset(ADError::UnsupportedConversion(format!(
                            "SWMR write_chunks_at error: {}",
                            e
                        )))
                    })?;
                }
                _ => {
                    writer.append_frame(ds_index, frame).map_err(|e| {
                        FrameError::Dataset(ADError::UnsupportedConversion(format!(
                            "SWMR append error: {}",
                            e
                        )))
                    })?;
                }
            }
        }
        if let Some(dims) = grown {
            let lead = det.extent.len();
            det.extent.copy_from_slice(&dims[..lead]);
        }
        det.frame_count += 1;

        // C `writeAttributeDataset(OnFrame)` follows the frame; a dataset that
        // follows the default dataset's dimensions skips a frame sent elsewhere
        // (NDFileHDF5.cpp:1560-1570).
        if self.cfg.store_attributes && !(self.cfg.dim_att_datasets && dest.elsewhere) {
            write_attribute_datasets(
                &mut self.attr_datasets,
                &self.file_attributes,
                LayoutWhen::OnFrame,
                offsets.as_deref(),
                Some(writer.as_mut()),
            )
            .map_err(FrameError::Dataset)?;
        }

        // Periodic flush
        let count = self.frame_count + 1; // will be incremented after return
        let flush = self.frame_cfg.flush_nth_frame();
        if flush > 0 && count % flush == 0 {
            // C flushes the destination's dataset (NDFileHDF5.cpp:1597-1600).
            let name = std::iter::once(det.name.as_str());
            flush_swmr_writer(&mut self.attr_datasets, writer, name).map_err(FrameError::Flush)?;
        }
        Ok(())
    }

    /// C `writeFile`'s abort (NDFileHDF5.cpp:1519-1557): every later write to
    /// the dataset would fail as well, so the file is closed and the failure
    /// becomes [`ADError::Aborted`]. C has written each earlier frame and its
    /// OnFrame attributes already, so the bands and attribute values this port
    /// holds are written before the close; what C writes only in `closeFile`
    /// (performance rows, OnFileClose values) is not.
    fn abort(&mut self, failure: ADError) -> ADError {
        let mut lines = failure.lines().to_vec();
        lines.push("NDFileHDF5::writeFile ERROR: could not write to dataset. Aborting\n".into());
        self.close_failed(lines, &failure)
    }

    /// The close C makes after a frame's dataset step or its SWMR flush
    /// failed (NDFileHDF5.cpp:1543-1552, :1603-1613): `lines`, then one more
    /// if the file did not close cleanly, and the capture dropped.
    fn close_failed(&mut self, mut lines: Vec<String>, failure: &ADError) -> ADError {
        let _closing = self.current_path.as_deref().map(closing_file);
        if self.end_file(Ending::Aborted).is_err() {
            lines.push("NDFileHDF5::writeFile ERROR: File did not close cleanly.\n".into());
        }
        ADError::Aborted(Box::new(ADError::Reported {
            lines,
            message: failure.to_string(),
            cause: failure.unstated(),
        }))
    }

    /// Write what the file holds at its end and release it, for a close and
    /// an abort alike: the frame bands, every attribute dataset with what its
    /// frames wrote (one never written holding the one fill element C creates
    /// it with, NDFileHDF5AttributeDataset.cpp:251-255), the objects the open
    /// made; a close adds what C writes only in `closeFile` (:1660-1666), the
    /// OnFileClose values and the performance rows.
    ///
    /// Every step below is fallible and each one runs against the open handle,
    /// so the release is owned by a finalizer rather than by the tail of the
    /// function: dropping `handle` closes the H5 file id and its dataset ids on
    /// every exit path, and HDF5 finalises the file on that drop. Without it a
    /// failing flush leaked one file id per attempt and left the file
    /// unfinalised under its `.tmp` name.
    fn end_file(&mut self, ending: Ending) -> ADResult<()> {
        let closed = ending == Ending::Closed;
        let was_open = self.handle.is_some();
        let mut ending = Finalize::new(self, move |w: &mut Self| {
            w.handle = None;
            w.attr_datasets.clear();
            w.current_path = None;
            if was_open {
                let times = w.times.take().filter(|_| closed);
                let totals = times.map(|t| t.totals(w.frame_count));
                let posts = [Some(OpenPost::SwmrRunning(false)), totals];
                w.open_posts.lock().push(posts.into_iter().flatten());
            }
        });
        ending.run(|w| {
            // Every step runs whatever an earlier one returned; the first
            // failure is the end's.
            let mut ended = Ok(());
            // C `writePerformanceDataset` (NDFileHDF5.cpp:1666), which fails
            // silently (:2689-2696); an abort does not call it (:1522-1557).
            if closed
                && let Some((rows, mut target)) =
                    w.handle.as_mut().and_then(Hdf5Handle::performance)
            {
                let _ = rows.write_all(&mut target);
            }
            match w.handle {
                Some(Hdf5Handle::Standard { .. }) => {
                    // Flush each detector dataset's partial frame band and trim its
                    // extent, then what the attribute datasets hold.
                    ended = keep_first(ended, w.finalize_standard_datasets());
                    // C `writeAttributeDataset(OnFileClose)` (NDFileHDF5.cpp:1661-1662).
                    if closed && w.cfg.store_attributes {
                        ended = keep_first(
                            ended,
                            write_attribute_datasets(
                                &mut w.attr_datasets,
                                &w.file_attributes,
                                LayoutWhen::OnFileClose,
                                None,
                                None,
                            ),
                        );
                    }
                    ended = keep_first(
                        ended,
                        pad_unwritten_attribute_datasets(&mut w.attr_datasets, None),
                    );
                    ended = keep_first(ended, write_held_attributes(&mut w.attr_datasets, None));
                    // Materialise layout `<hardlink>` elements last, once every
                    // dataset a link may target exists on disk.
                    if let Some(Hdf5Handle::Standard {
                        ref file,
                        ref detectors,
                        ..
                    }) = w.handle
                    {
                        w.build_layout_hardlinks(file);
                        if closed {
                            // C `storeOnCloseAttributes` (NDFileHDF5.cpp:1663).
                            w.flush_ndattr_element_attrs(file, detectors, true);
                        }
                    }
                    // Detector dataset handles are released only after the file
                    // is finalized, preserving the prior file-before-datasets
                    // drop order.
                    if let Some(Hdf5Handle::Standard {
                        file, detectors, ..
                    }) = w.handle.take()
                    {
                        ended = keep_first(
                            ended,
                            file.close().map_err(|e| {
                                ADError::UnsupportedConversion(format!("HDF5 close error: {e}"))
                            }),
                        );
                        drop(detectors);
                    }
                }
                Some(Hdf5Handle::Swmr { .. }) => {
                    // The layout group tree, the nested dataset placement and the
                    // layout `<hardlink>` elements were all materialised in
                    // `open_swmr` before `start_swmr()` (C `NDFileHDF5.cpp:319`-
                    // `325`: `createHardLinks` then `startSWMR`), so SWMR readers
                    // see them for the whole streaming window.
                    if let Some(Hdf5Handle::Swmr {
                        mut writer,
                        detectors,
                        grid,
                        shape,
                        ..
                    }) = w.handle.take()
                    {
                        if closed && w.cfg.store_attributes {
                            ended = keep_first(
                                ended,
                                write_attribute_datasets(
                                    &mut w.attr_datasets,
                                    &w.file_attributes,
                                    LayoutWhen::OnFileClose,
                                    None,
                                    Some(writer.as_mut()),
                                ),
                            );
                        }
                        ended = keep_first(
                            ended,
                            pad_unwritten_attribute_datasets(
                                &mut w.attr_datasets,
                                Some(writer.as_mut()),
                            ),
                        );
                        if closed {
                            // C `storeOnCloseAttributes` (NDFileHDF5.cpp:1663).
                            w.write_swmr_ndattr_element_attrs(&mut writer, true);
                        }
                        // C's detector dataset starts at extent 1 too
                        // (NDFileHDF5Dataset.cpp:89).
                        if grid.is_none() {
                            let data_type = shape.data_type;
                            let fill = widen_le(
                                ad_core_rs::convert::c_cast_f64_le(w.cfg.fill_value, data_type),
                                data_type,
                                shape.elem_size,
                            );
                            let elements = shape.frame_dims.iter().product::<u64>() as usize;
                            for det in detectors.datasets.iter().filter(|d| d.frame_count == 0) {
                                let appended = writer
                                    .append_frame(det.ds, &fill.repeat(elements))
                                    .map_err(|e| {
                                        ADError::UnsupportedConversion(format!(
                                            "SWMR append error: {e}"
                                        ))
                                    });
                                ended = keep_first(ended, appended);
                            }
                        }
                        ended = keep_first(
                            ended,
                            write_held_attributes(&mut w.attr_datasets, Some(writer.as_mut())),
                        );
                        ended = keep_first(
                            ended,
                            writer.close().map_err(|e| {
                                ADError::UnsupportedConversion(format!("SWMR close error: {}", e))
                            }),
                        );
                    }
                }
                None => {}
            }
            ended
        })
    }
}

/// What C times a file by, for the rows of `timestamp` and the totals the
/// close posts. The callers count the frames in the file: C's NumCaptured is
/// one behind in a Stream mode row, and 0 at the close of a Capture mode file.
struct FileTimes {
    /// C `opents` (NDFileHDF5.cpp:232-233).
    opened: std::time::Instant,
    /// C `firstFrame` (:1411), the start of the first frame's write.
    first: Option<std::time::Instant>,
    /// C `prevts`, the end of the last frame's write, the open before one.
    prev: std::time::Instant,
    /// C `frameSize` (:236): the open's frame, uncompressed, in Mbit.
    frame_mbit: f64,
}

impl FileTimes {
    fn open(array: &NDArray) -> Self {
        let now = std::time::Instant::now();
        Self {
            opened: now,
            first: None,
            prev: now,
            frame_mbit: 8.0 * array.info().total_bytes as f64 / (1024.0 * 1024.0),
        }
    }

    /// `frames` of the file in `secs`, in Mbit/s.
    fn speed(&self, frames: usize, secs: f64) -> f64 {
        if secs > 0.0 {
            frames as f64 * self.frame_mbit / secs
        } else {
            0.0
        }
    }

    /// The row of the file's frame `n`, counted from 1, whose write began at
    /// `start` and ends now (NDFileHDF5.cpp:1579-1593): write time, period,
    /// run time, and the speed over each of the last two.
    fn row(&mut self, n: usize, start: std::time::Instant) -> [f64; 5] {
        let now = std::time::Instant::now();
        let since = |then| now.duration_since(then).as_secs_f64();
        let period = since(std::mem::replace(&mut self.prev, now));
        let runtime = since(*self.first.get_or_insert(start));
        [
            since(start),
            period,
            runtime,
            self.speed(1, period),
            self.speed(n, runtime),
        ]
    }

    /// The numbers `closeFile` posts over a file of `frames` (:1744-1751).
    fn totals(&self, frames: usize) -> OpenPost {
        let runtime = self.opened.elapsed().as_secs_f64();
        OpenPost::Totals {
            runtime,
            io_speed: self.speed(frames, runtime),
        }
    }
}

/// A compression param C `configureCompression` sets from a frame's codec.
#[derive(Clone, Copy, Debug, PartialEq)]
enum CompressionParam {
    Type,
    ZLevel,
    BloscLevel,
    BloscShuffle,
    BloscCompressor,
    NbitOffset,
    NbitPrecision,
}

/// How a frame write failed: `Dataset` is C's dataset step
/// (`extendDataSet` or the dataset's `writeFile`), which aborts the file;
/// `Flush` is the SWMR flush after the frame, which closes the file without
/// the abort's line; `Before` is anything that returns ahead of them.
enum FrameError {
    Before(ADError),
    Dataset(ADError),
    Flush(ADError),
}

impl From<ADError> for FrameError {
    fn from(e: ADError) -> Self {
        Self::Before(e)
    }
}

/// Whether a frame's codec is the dataset's, for C
/// `NDFileHDF5Dataset::verifyChunking` (NDFileHDF5Dataset.cpp:194-200), which
/// compares `pArray->codec != this->codec`: name, level, shuffle and
/// compressor (NDCodec.h:55-67). The original type's element size is compared
/// too, as C's `isFrameValid` holds a frame to the first frame's
/// (NDPluginFile.cpp:688-693), so no chunk of another width is stored as the
/// dataset's. Two absent codecs (an uncompressed file) also match.
fn codecs_match(a: Option<&Codec>, b: Option<&Codec>) -> bool {
    match (a, b) {
        (None, None) => true,
        (Some(x), Some(y)) => {
            x.name == y.name
                && x.level == y.level
                && x.shuffle == y.shuffle
                && x.compressor == y.compressor
                && x.original_data_type.element_size() == y.original_data_type.element_size()
        }
        _ => false,
    }
}

/// Build the on-disk HDF5 chunk byte stream for one pre-compressed frame,
/// matching C `NDFileHDF5Dataset::writeFile` (NDFileHDF5Dataset.cpp:291-329).
/// `payload` is the codec's compressed output (this port stores it in the
/// array's collapsed `U8` buffer); `uncompressed_total_bytes` is the size of one
/// uncompressed frame (C `NDArrayInfo::totalBytes`).
///
/// - **LZ4**: this port's `compress_lz4` emits a raw LZ4 block with no header
///   (C `pArray->pData` likewise), so prepend the 16-byte big-endian header the
///   HDF5 LZ4 filter expects — uncompressed size (u64), block size = uncompressed
///   size (u32; frames assumed < 1 GiB, as C does), compressed size (u32) — then
///   the block.
/// - **BSLZ4**: this port's `compress_bslz4` emits the headerless canonical
///   bitshuffle+LZ4 stream (C `pArray->pData` likewise — the per-block
///   `[u32 nbytes_BE]` headers are part of the stream, but the chunk-level header
///   is not), so prepend the 12-byte big-endian header the HDF5 bitshuffle filter
///   expects — uncompressed size (u64) and the bitshuffle block size **in bytes**
///   (u32 = `block_elems * elem_size`; C hardcodes its 8192 default,
///   NDFileHDF5Dataset.cpp:316-328) — then the stream. A BSZstd frame, the
///   same stream with zstd blocks, takes the same header.
/// - **BLOSC / JPEG / zstd**: this port's codecs already emit the exact on-disk
///   filter format (blosc and jpeg streams are self-describing, a zstd frame is
///   the whole chunk), so the payload is written verbatim — the same bytes C
///   produces after its per-codec header step.
fn codec_chunk_bytes(codec: &Codec, uncompressed_total_bytes: usize, payload: &[u8]) -> Vec<u8> {
    match codec.name {
        CodecName::LZ4 => {
            let mut out = Vec::with_capacity(16 + payload.len());
            out.extend_from_slice(&(uncompressed_total_bytes as u64).to_be_bytes());
            out.extend_from_slice(&(uncompressed_total_bytes as u32).to_be_bytes());
            out.extend_from_slice(&(payload.len() as u32).to_be_bytes());
            out.extend_from_slice(payload);
            out
        }
        CodecName::BSLZ4 | CodecName::BSZstd => {
            let elem_size = codec.original_data_type.element_size();
            let block_bytes = crate::codec::bshuf_default_block_size(elem_size) * elem_size;
            let mut out = Vec::with_capacity(12 + payload.len());
            out.extend_from_slice(&(uncompressed_total_bytes as u64).to_be_bytes());
            out.extend_from_slice(&(block_bytes as u32).to_be_bytes());
            out.extend_from_slice(payload);
            out
        }
        _ => payload.to_vec(),
    }
}

/// The compressor c-blosc's code `code` names, or `None` for a code it
/// does not know.
fn blosc_compressor(code: i32) -> Option<BloscCompressor> {
    Some(match code {
        0 => BloscCompressor::BloscLz,
        1 => BloscCompressor::Lz4,
        2 => BloscCompressor::Lz4Hc,
        3 => BloscCompressor::Snappy,
        4 => BloscCompressor::Zlib,
        5 => BloscCompressor::Zstd,
        _ => return None,
    })
}

const LITTLE_ENDIAN: bool = cfg!(target_endian = "little");

/// Whether a host's `native`-byte elements already are the little-endian
/// words of `stored` bytes the dataset holds.
fn stored_as_is(native: usize, stored: usize, little_endian_host: bool) -> bool {
    native == stored && little_endian_host
}

/// Append `buf`'s first `elements` elements to `out` as the little-endian
/// words of `stored` bytes the dataset holds, each widened as [`widen_le`]
/// widens.
///
/// `rust-hdf5` records every numeric datatype as little-endian and copies the
/// `&[u8]` it is given verbatim (`write_chunk_at`, SWMR `append_frame`), while
/// `NDDataBuffer::as_u8_slice` is in host order, so on a big-endian host each
/// element is swapped here.
fn extend_le(buf: &NDDataBuffer, elements: usize, stored: usize, out: &mut Vec<u8>) {
    let data_type = buf.data_type();
    let native = data_type.element_size();
    if stored_as_is(native, stored, LITTLE_ENDIAN) {
        out.extend_from_slice(&buf.as_u8_slice()[..elements * native]);
        return;
    }
    let signed = matches!(
        data_type,
        NDDataType::Int8 | NDDataType::Int16 | NDDataType::Int32 | NDDataType::Int64
    );
    out.reserve(elements * stored);
    macro_rules! put {
        ($v:expr) => {
            for &x in &$v[..elements] {
                let le = x.to_le_bytes();
                out.extend_from_slice(&le);
                let pad = if signed && le[native - 1] & 0x80 != 0 {
                    0xFF
                } else {
                    0
                };
                out.resize(out.len() + stored - native, pad);
            }
        };
    }
    match buf.view() {
        NDDataView::I8(v) => put!(v),
        NDDataView::U8(v) => put!(v),
        NDDataView::I16(v) => put!(v),
        NDDataView::U16(v) => put!(v),
        NDDataView::I32(v) => put!(v),
        NDDataView::U32(v) => put!(v),
        NDDataView::I64(v) => put!(v),
        NDDataView::U64(v) => put!(v),
        NDDataView::F32(v) => put!(v),
        NDDataView::F64(v) => put!(v),
    }
}

/// The HDF5 datatype of an `NDDataType` element.
fn native_datatype(data_type: NDDataType) -> DatatypeMessage {
    use rust_hdf5::types::H5Type;
    match data_type {
        NDDataType::Int8 => i8::hdf5_type(),
        NDDataType::UInt8 => u8::hdf5_type(),
        NDDataType::Int16 => i16::hdf5_type(),
        NDDataType::UInt16 => u16::hdf5_type(),
        NDDataType::Int32 => i32::hdf5_type(),
        NDDataType::UInt32 => u32::hdf5_type(),
        NDDataType::Int64 => i64::hdf5_type(),
        NDDataType::UInt64 => u64::hdf5_type(),
        NDDataType::Float32 => f32::hdf5_type(),
        NDDataType::Float64 => f64::hdf5_type(),
    }
}

/// `le` (elements of `data_type`) with each element extended to `stored`
/// bytes: sign-extended for a signed integer, zero-filled otherwise.
///
/// C defect, not copied: for an nbit datatype HDF5 widened, C hands that
/// datatype to H5Dwrite and H5Pset_fill_value as the memory type
/// (NDFileHDF5.cpp:1520, :3895) and reads past each native element. Here the
/// value is widened, and the nbit filter keeps bits [offset, offset+precision)
/// of it as it does of the raw element when nothing widens.
fn widen_le(le: Vec<u8>, data_type: NDDataType, stored: usize) -> Vec<u8> {
    let native = data_type.element_size();
    if stored == native {
        return le;
    }
    let signed = matches!(
        data_type,
        NDDataType::Int8 | NDDataType::Int16 | NDDataType::Int32 | NDDataType::Int64
    );
    let mut out = Vec::with_capacity(le.len() / native * stored);
    for e in le.chunks_exact(native) {
        out.extend_from_slice(e);
        let pad = if signed && e[native - 1] & 0x80 != 0 {
            0xFF
        } else {
            0
        };
        out.resize(out.len() + stored - native, pad);
    }
    out
}

/// How a detector dataset's fill reaches rust-hdf5. An integer's is its
/// stored image, widened as its data is ([`stored_fill`]). A float's is its
/// value, which rust-hdf5 converts into the stored layout: it has no raw
/// route into the wider float an nbit offset makes, and the conversion
/// zeroes the bits under the offset, as the nbit filter does to the data.
enum DetectorFill {
    Image(Vec<u8>),
    F32(f32),
    F64(f64),
}

fn detector_fill(fill: f64, data_type: NDDataType, stored: usize) -> DetectorFill {
    match data_type {
        NDDataType::Float32 => DetectorFill::F32(fill as f32),
        NDDataType::Float64 => DetectorFill::F64(fill),
        _ => DetectorFill::Image(stored_fill(fill, data_type, stored)),
    }
}

/// C's `HDF5_fillValue` cast to the element type (`typeNd2Hdf`,
/// NDFileHDF5.cpp:3491-3538), widened to `stored` bytes, in host order as
/// `fill_value_bytes` takes it.
fn stored_fill(fill: f64, data_type: NDDataType, stored: usize) -> Vec<u8> {
    let le = ad_core_rs::convert::c_cast_f64_le(fill, data_type);
    let mut bytes = widen_le(le, data_type, stored);
    if cfg!(target_endian = "big") {
        bytes.reverse();
    }
    bytes
}

/// Attach the four self-describing string HDF5 attributes C writes on each
/// NDAttribute dataset — `NDAttrName`, `NDAttrDescription`, `NDAttrSourceType`,
/// `NDAttrSource` (NDFileHDF5.cpp:2715, 2817-2822) — each only when non-empty
/// (C `if (strlen <= 0) continue`).
fn write_ndattr_descriptors(target: &mut impl AttrTarget, ad: &AttributeDataset) {
    for (aname, avalue) in [
        ("NDAttrName", ad.name.as_str()),
        ("NDAttrDescription", ad.description.as_str()),
        ("NDAttrSourceType", ad.source_type.as_str()),
        ("NDAttrSource", ad.source.as_str()),
    ] {
        if avalue.is_empty() {
            continue;
        }
        let _ = target.string(aname, avalue);
    }
}

/// storeOnOpenCloseAttribute (NDFileHDF5.cpp:587-618): a live NDAttribute
/// value as an attribute of its own type (C `typeNd2Hdf`); an undefined one
/// is skipped.
pub(crate) fn write_ndattr_value(
    target: &mut impl AttrTarget,
    name: &str,
    value: &NDAttrValue,
) -> rust_hdf5::Result<()> {
    match value {
        NDAttrValue::Int8(v) => target.scalar(name, v),
        NDAttrValue::UInt8(v) => target.scalar(name, v),
        NDAttrValue::Int16(v) => target.scalar(name, v),
        NDAttrValue::UInt16(v) => target.scalar(name, v),
        NDAttrValue::Int32(v) => target.scalar(name, v),
        NDAttrValue::UInt32(v) => target.scalar(name, v),
        NDAttrValue::Int64(v) => target.scalar(name, v),
        NDAttrValue::UInt64(v) => target.scalar(name, v),
        NDAttrValue::Float32(v) => target.scalar(name, v),
        NDAttrValue::Float64(v) => target.scalar(name, v),
        NDAttrValue::String(s) => target.string(name, s),
        NDAttrValue::Undefined => Ok(()),
    }
}

/// An object NDFileHDF5 hangs attributes on: a group or a dataset, in a
/// standard or a SWMR file.
pub(crate) trait AttrTarget {
    fn scalar<T: H5Type>(&mut self, name: &str, value: &T) -> rust_hdf5::Result<()>;
    fn array<T: H5Type>(&mut self, name: &str, values: &[T]) -> rust_hdf5::Result<()>;
    /// A scalar attribute of `datatype` holding `bytes`.
    fn typed(
        &mut self,
        name: &str,
        datatype: DatatypeMessage,
        bytes: Vec<u8>,
    ) -> rust_hdf5::Result<()>;

    fn string(&mut self, name: &str, value: &str) -> rust_hdf5::Result<()> {
        let (datatype, bytes) = c_string(value);
        self.typed(name, datatype, bytes)
    }

    /// writeH5attrInt32 / writeH5attrFloat64 (NDFileHDF5.cpp:1117-1285): one
    /// value is a scalar, any other count a 1-D array.
    fn numbers<T: H5Type>(&mut self, name: &str, values: &[T]) -> rust_hdf5::Result<()> {
        match values {
            [one] => self.scalar(name, one),
            _ => self.array(name, values),
        }
    }

    /// A layout `constant` attribute as writeHdfAttributes
    /// (NDFileHDF5.cpp:764-797) types it.
    fn layout_constant(
        &mut self,
        a: &crate::hdf5_layout::LayoutAttribute,
    ) -> rust_hdf5::Result<()> {
        match LayoutConst::new(a.data_type, &a.value) {
            LayoutConst::Int(v) => self.numbers(&a.name, &v),
            LayoutConst::Float(v) => self.numbers(&a.name, &v),
            LayoutConst::Str(s) => self.string(&a.name, s),
        }
    }
}

/// The attribute names created on each object of the open file, keyed by the
/// object's full name. `H5Acreate2` refuses a name its object already has, so
/// C keeps the first value written under it.
#[derive(Default)]
struct CreatedAttrs(Mutex<std::collections::HashSet<(String, String)>>);

impl CreatedAttrs {
    /// `target`, the object named `object`, creating attributes as
    /// `H5Acreate2` does.
    fn on<T: AttrTarget>(&self, object: &str, target: T) -> Gated<'_, T> {
        Gated {
            created: self,
            object: object.trim_start_matches('/').to_owned(),
            target,
        }
    }
}

/// An [`AttrTarget`] whose attribute creates go through [`CreatedAttrs`].
struct Gated<'a, T> {
    created: &'a CreatedAttrs,
    object: String,
    target: T,
}

impl<T: AttrTarget> Gated<'_, T> {
    fn create(
        &mut self,
        name: &str,
        write: impl FnOnce(&mut T) -> rust_hdf5::Result<()>,
    ) -> rust_hdf5::Result<()> {
        let key = (self.object.clone(), name.to_owned());
        if self.created.0.lock().contains(&key) {
            return Err(rust_hdf5::Hdf5Error::InvalidState(format!(
                "unable to create attribute: {name}"
            )));
        }
        write(&mut self.target)?;
        self.created.0.lock().insert(key);
        Ok(())
    }
}

impl<T: AttrTarget> AttrTarget for Gated<'_, T> {
    fn scalar<V: H5Type>(&mut self, name: &str, value: &V) -> rust_hdf5::Result<()> {
        self.create(name, |t| t.scalar(name, value))
    }
    fn array<V: H5Type>(&mut self, name: &str, values: &[V]) -> rust_hdf5::Result<()> {
        self.create(name, |t| t.array(name, values))
    }
    fn typed(
        &mut self,
        name: &str,
        datatype: DatatypeMessage,
        bytes: Vec<u8>,
    ) -> rust_hdf5::Result<()> {
        self.create(name, |t| t.typed(name, datatype, bytes))
    }
}

/// A layout `constant` value as C types it: an int32 or double list read by
/// stream extraction (NDFileHDF5.cpp:857-1035, :1117-1285), or the text.
enum LayoutConst<'a> {
    Int(Vec<i32>),
    Float(Vec<f64>),
    Str(&'a str),
}

impl<'a> LayoutConst<'a> {
    fn new(data_type: crate::hdf5_layout::LayoutDataType, value: &'a str) -> Self {
        use crate::hdf5_layout::LayoutDataType;
        match data_type {
            LayoutDataType::Int => Self::Int(stream_numbers(value, read_int)),
            LayoutDataType::Float => Self::Float(stream_numbers(value, read_double)),
            LayoutDataType::String => Self::Str(value),
        }
    }
}

/// writeH5dsetInt32 / writeH5dsetFloat64 store one value in a scalar
/// dataspace and any other count in a 1-D one.
fn const_list_dims(n: usize) -> Vec<u64> {
    if n == 1 { Vec::new() } else { vec![n as u64] }
}

/// writeDefaultDatasetAttributes (NDFileHDF5.cpp:3697-3753): the NDArray
/// geometry a detector dataset carries, native dimension order, one int32 per
/// dimension. C adds each to the dataset's layout element, which keeps an
/// attribute of that name the layout already gave it (Element::add_attribute).
fn ndarray_default_attrs(
    array: &NDArray,
    layout_attrs: &[crate::hdf5_layout::LayoutAttribute],
) -> Vec<(&'static str, Vec<i32>)> {
    let dims = &array.dims;
    [
        ("NDArrayNumDims", vec![dims.len() as i32]),
        (
            "NDArrayDimOffset",
            dims.iter().map(|d| d.offset as i32).collect(),
        ),
        (
            "NDArrayDimBinning",
            dims.iter().map(|d| d.binning as i32).collect(),
        ),
        (
            "NDArrayDimReverse",
            dims.iter().map(|d| d.reverse as i32).collect(),
        ),
    ]
    .into_iter()
    .filter(|(name, _)| !layout_attrs.iter().any(|a| a.name == *name))
    .collect()
}

/// `H5Tcopy(H5T_C_S1)` with `H5Tset_size(size)` and
/// `H5Tset_strpad(H5T_STR_NULLTERM)`.
pub(crate) fn c_s1_nullterm(size: usize) -> DatatypeMessage {
    DatatypeMessage::FixedString {
        size: size as u32,
        padding: 0,
        charset: 0,
    }
}

/// A C string as NDFileHDF5 stores it (writeStringAttribute, writeH5attrStr,
/// writeH5dsetStr): the text and its terminator under [`c_s1_nullterm`].
fn c_string(value: &str) -> (DatatypeMessage, Vec<u8>) {
    let bytes = [value.as_bytes(), b"\0"].concat();
    (c_s1_nullterm(bytes.len()), bytes)
}

/// writeHdfConstDataset (NDFileHDF5.cpp:799-822): a `<dataset
/// source="constant">` in a standard file, contiguous as `H5Dcreate2` with
/// the default property lists makes it, then its constant `<attribute>`
/// nodes as createTree writes them (:686-687).
fn write_const_dataset(
    group: &rust_hdf5::H5Group,
    d: &crate::hdf5_layout::LayoutDataset,
    created: &CreatedAttrs,
) -> Result<rust_hdf5::H5Dataset, (TraceMask, String)> {
    fn list<T: H5Type>(
        group: &rust_hdf5::H5Group,
        name: &str,
        values: &[T],
    ) -> Result<rust_hdf5::H5Dataset, ConstStage> {
        let ds = group
            .new_dataset::<T>()
            .shape(const_list_dims(values.len()))
            .create(name)
            .map_err(|_| ConstStage::Create)?;
        ds.write_raw(values).map_err(|_| ConstStage::Write)?;
        Ok(ds)
    }
    let made = match LayoutConst::new(d.data_type, &d.value) {
        LayoutConst::Int(v) => list(group, &d.name, &v),
        LayoutConst::Float(v) => list(group, &d.name, &v),
        LayoutConst::Str(s) => {
            // writeH5dsetStr: in a 1-D space of one.
            let (datatype, bytes) = c_string(s);
            group
                .new_dataset::<u8>()
                .datatype(datatype)
                .shape([1])
                .create(&d.name)
                .map_err(|_| ConstStage::Create)
                .and_then(|ds| {
                    ds.write_raw_bytes(&bytes).map_err(|_| ConstStage::Write)?;
                    Ok(ds)
                })
        }
    };
    let ds = made.map_err(|stage| const_dataset_failed(d, stage))?;
    let mut target = created.on(&format!("{}/{}", group.name(), d.name), &ds);
    for a in d.constant_attributes() {
        let _ = target.layout_constant(a);
    }
    Ok(ds)
}

/// [`write_const_dataset`] against a `SwmrFileWriter`, `path` being the
/// dataset's full name; returns its index.
fn write_swmr_const_dataset(
    swmr: &mut SwmrFileWriter,
    path: &str,
    d: &crate::hdf5_layout::LayoutDataset,
    created: &CreatedAttrs,
) -> Result<usize, (TraceMask, String)> {
    // rust-hdf5 creates and writes it in one call.
    let made = match LayoutConst::new(d.data_type, &d.value) {
        LayoutConst::Int(v) => swmr.write_dataset(path, &const_list_dims(v.len()), &v),
        LayoutConst::Float(v) => swmr.write_dataset(path, &const_list_dims(v.len()), &v),
        LayoutConst::Str(s) => {
            let (datatype, bytes) = c_string(s);
            swmr.write_dataset_typed(path, datatype, &[1], &bytes)
        }
    };
    let index = made.map_err(|_| const_dataset_failed(d, ConstStage::Create))?;
    let mut target = created.on(path, SwmrDataset(swmr, index));
    for a in d.constant_attributes() {
        let _ = target.layout_constant(a);
    }
    Ok(index)
}

/// C `openFile`'s refusal of a layout `createFileLayout` failed, after the
/// lines that failure printed (NDFileHDF5.cpp:278-282).
fn layout_failed(mut lines: Vec<String>, why: &str, cause: Option<&str>) -> ADError {
    lines
        .push("NDFileHDF5::openFile ERROR Failed to create the specified file layout\n".to_owned());
    ADError::Reported {
        lines,
        message: format!("Failed to create the specified file layout: {why}"),
        cause: cause.map(str::to_owned),
    }
}

/// C `writeHdfAttributes`'s line for each attribute without a known source,
/// whose `int8` type no branch writes (NDFileHDF5.cpp:789-792).
fn post_unknown_types<'a>(
    posts: &Mutex<OpenPosts>,
    attrs: impl IntoIterator<Item = &'a crate::hdf5_layout::LayoutAttribute>,
) {
    posts.lock().lines.extend(
        attrs
            .into_iter()
            .filter(|a| a.source == crate::hdf5_layout::LayoutSource::Unset)
            .map(|a| {
                (
                    TraceMask::ERROR,
                    format!(
                        "NDFileHDF5::writeHdfAttributes unknown type: unable to create attribute: {}\n",
                        a.name
                    ),
                )
            }),
    );
}

impl AttrTarget for &rust_hdf5::H5Group {
    fn scalar<T: H5Type>(&mut self, name: &str, value: &T) -> rust_hdf5::Result<()> {
        self.set_attr_numeric(name, value)
    }
    fn array<T: H5Type>(&mut self, name: &str, values: &[T]) -> rust_hdf5::Result<()> {
        self.set_attr_array_numeric(name, values)
    }
    fn typed(
        &mut self,
        name: &str,
        datatype: DatatypeMessage,
        bytes: Vec<u8>,
    ) -> rust_hdf5::Result<()> {
        self.set_attr_typed(name, datatype, bytes)
    }
}

impl AttrTarget for &rust_hdf5::H5Dataset {
    fn scalar<T: H5Type>(&mut self, name: &str, value: &T) -> rust_hdf5::Result<()> {
        self.new_attr::<T>()
            .shape(())
            .create(name)?
            .write_numeric(value)
    }
    fn array<T: H5Type>(&mut self, name: &str, values: &[T]) -> rust_hdf5::Result<()> {
        self.new_attr::<T>()
            .shape([values.len() as u64])
            .create(name)?
            .write_array(values)
    }
    fn typed(
        &mut self,
        name: &str,
        datatype: DatatypeMessage,
        bytes: Vec<u8>,
    ) -> rust_hdf5::Result<()> {
        self.set_attr_typed(name, datatype, bytes)
    }
}

/// A SWMR dataset, addressed by its index.
struct SwmrDataset<'a>(&'a mut SwmrFileWriter, usize);

impl AttrTarget for SwmrDataset<'_> {
    fn scalar<T: H5Type>(&mut self, name: &str, value: &T) -> rust_hdf5::Result<()> {
        self.0.set_dataset_attr_numeric(self.1, name, value)
    }
    fn array<T: H5Type>(&mut self, name: &str, values: &[T]) -> rust_hdf5::Result<()> {
        self.0
            .set_dataset_attr_array(self.1, name, &[values.len() as u64], values)
    }
    fn typed(
        &mut self,
        name: &str,
        datatype: DatatypeMessage,
        bytes: Vec<u8>,
    ) -> rust_hdf5::Result<()> {
        self.0.set_dataset_attr_typed(self.1, name, datatype, bytes)
    }
}

/// A SWMR group, addressed by its absolute path.
struct SwmrGroup<'a>(&'a mut SwmrFileWriter, &'a str);

impl AttrTarget for SwmrGroup<'_> {
    fn scalar<T: H5Type>(&mut self, name: &str, value: &T) -> rust_hdf5::Result<()> {
        self.0.set_group_attr_numeric(self.1, name, value)
    }
    fn array<T: H5Type>(&mut self, name: &str, values: &[T]) -> rust_hdf5::Result<()> {
        self.0
            .set_group_attr_array(self.1, name, &[values.len() as u64], values)
    }
    fn typed(
        &mut self,
        name: &str,
        datatype: DatatypeMessage,
        bytes: Vec<u8>,
    ) -> rust_hdf5::Result<()> {
        self.0.set_group_attr_typed(self.1, name, datatype, bytes)
    }
}

/// C's `while (ss >> v) { vect.push_back(v); if (ss.peek() == ',') ss.ignore(); }`
/// over a layout constant (NDFileHDF5.cpp:1135-1142): each read skips
/// whitespace and takes the longest number, the first failed read ends it.
fn stream_numbers<T>(value: &str, read: fn(&str) -> Option<(T, usize)>) -> Vec<T> {
    let mut out = Vec::new();
    let mut rest = value;
    loop {
        rest = rest.trim_start_matches([' ', '\t', '\n', '\x0b', '\x0c', '\r']);
        let Some((v, len)) = read(rest) else {
            return out;
        };
        out.push(v);
        rest = &rest[len..];
        rest = rest.strip_prefix(',').unwrap_or(rest);
    }
}

fn ascii_digits(s: &[u8]) -> usize {
    s.iter().take_while(|c| c.is_ascii_digit()).count()
}

/// `ss >> int`: sign and digits; an out-of-range value fails the read.
fn read_int(s: &str) -> Option<(i32, usize)> {
    let b = s.as_bytes();
    let sign = usize::from(matches!(b.first(), Some(b'+' | b'-')));
    let len = sign + ascii_digits(&b[sign..]);
    s[..len].parse().ok().map(|v| (v, len))
}

/// `ss >> double`: libstdc++ takes the exponent once a mantissa digit is
/// seen, then fails the read unless strtod consumes all of it and the value
/// is finite.
pub(crate) fn read_double(s: &str) -> Option<(f64, usize)> {
    let b = s.as_bytes();
    let mut len = usize::from(matches!(b.first(), Some(b'+' | b'-')));
    let mut mantissa = ascii_digits(&b[len..]);
    len += mantissa;
    if b.get(len) == Some(&b'.') {
        let frac = ascii_digits(&b[len + 1..]);
        mantissa += frac;
        len += 1 + frac;
    }
    if mantissa > 0 && matches!(b.get(len), Some(b'e' | b'E')) {
        len += 1;
        len += usize::from(matches!(b.get(len), Some(b'+' | b'-')));
        len += ascii_digits(&b[len..]);
    }
    s[..len]
        .parse::<f64>()
        .ok()
        .filter(|v| v.is_finite())
        .map(|v| (v, len))
}

/// Write a layout group's `constant`-sourced `<attribute>` nodes (e.g. the
/// NeXus `NX_class` markers) to an open standard-mode group.
/// `ndattribute`-sourced group attributes carry per-frame values and are
/// written separately by [`write_ndattr_value`]. Errors are non-fatal.
fn write_group_constant_attrs(
    target: &mut impl AttrTarget,
    attrs: &[crate::hdf5_layout::LayoutAttribute],
) {
    use crate::hdf5_layout::LayoutSource;
    for a in attrs {
        if a.source == LayoutSource::Constant {
            let _ = target.layout_constant(a);
        }
    }
}

impl Default for Hdf5Writer {
    fn default() -> Self {
        Self::new()
    }
}

/// C `addDefaultAttributes` (NDFileHDF5.cpp:3663-3677).
fn default_attributes(array: &NDArray) -> NDAttributeList {
    let mut list = NDAttributeList::new();
    for (name, description, value) in [
        (
            "NDArrayUniqueId",
            "The unique ID of the NDArray",
            NDAttrValue::Int32(array.unique_id),
        ),
        (
            "NDArrayTimeStamp",
            "The timestamp of the NDArray as float64",
            NDAttrValue::Float64(array.time_stamp),
        ),
        (
            "NDArrayEpicsTSSec",
            "The NDArray EPICS timestamp seconds past epoch",
            NDAttrValue::UInt32(array.timestamp.sec),
        ),
        (
            "NDArrayEpicsTSnSec",
            "The NDArray EPICS timestamp nanoseconds",
            NDAttrValue::UInt32(array.timestamp.nsec),
        ),
    ] {
        list.add(NDAttribute::new_static(
            name,
            description,
            NDAttrSource::Driver,
            value,
        ));
    }
    list
}

impl NDFileWriter for Hdf5Writer {
    fn open_file(&mut self, path: &Path, mode: NDFileOpenMode, array: &NDArray) -> ADResult<()> {
        // C resets the flush counter and verifies the layout before it
        // returns for any refusal (:185-217); a refused layout creates no file.
        let (claim, at) = self.claim();
        self.swmr_cb_counter = 0;
        let layout = verify_layout(&self.cfg.layout_spec);
        self.open_posts
            .lock()
            .push_at(&at, [OpenPost::SwmrCbCounter(0), OpenPost::layout(&layout)]);
        // A negative capture count is refused ahead of the layout's own
        // line (:205-211).
        let mut lines: Vec<String> = (self.num_capture < 0)
            .then(|| {
                format!(
                    "NDFileHDF5::openFile Invalid number of frames to capture: {}. \
                     Please specify a number >= 0\n",
                    self.num_capture
                )
            })
            .into_iter()
            .collect();
        let refused = match layout {
            Ok(_) if lines.is_empty() => Ok(()),
            Ok(_) => Err(ADError::Reported {
                lines,
                message: "Invalid number of frames to capture".into(),
                cause: None,
            }),
            Err(fault) => {
                lines.push(fault.line().to_owned());
                Err(ADError::Reported {
                    lines,
                    message: fault.message().to_owned(),
                    cause: None,
                })
            }
        };
        // C drops the capture, NDFileCapture and NDWriteFile to 0, on a read
        // or an append (NDFileHDF5.cpp:192-203).
        if mode.contains(NDFileOpenMode::READ) || mode.contains(NDFileOpenMode::APPEND) {
            return Err(ADError::Aborted(Box::new(refused.err().unwrap_or_else(
                || ADError::UnsupportedConversion("NDFileHDF5 opens files only to write".into()),
            ))));
        }
        refused?;
        self.current_path = Some(path.to_path_buf());
        self.multi_frame = mode.contains(NDFileOpenMode::MULTIPLE);
        let extra_dims = OpenExtraDims::of(&self.cfg, self.multi_frame);
        self.frame_count = 0;
        self.times = Some(FileTimes::open(array));
        self.attr_datasets.clear();
        self.created_attrs = CreatedAttrs::default();
        // C `openFile` clears `pFileAttributes`, adds the default attributes,
        // the plugin's set and this frame's list (NDFileHDF5.cpp:243-252);
        // every attribute read for the rest of the file goes through it, not
        // through the frame.
        let mut set = default_attributes(array);
        set.copy_from(&self.plugin_attributes);
        self.file_attributes.open(&set, array);
        self.configure_chunking(array);
        if self.cfg.store_performance {
            let rows = match self.num_capture {
                0 => 1_000_000,
                n => n as usize,
            };
            self.performance_rows = self.performance_rows.max(rows);
        }
        let attr_chunk = self.attribute_chunking();
        let plan = self.plan_open(path, array, extra_dims, attr_chunk)?;
        if self.cfg.swmr_mode {
            self.open_swmr(claim, path, array, plan)?;
        } else {
            self.open_standard(claim, path, array, plan)?;
        }
        Ok(())
    }

    fn set_num_capture(&mut self, n: i32) {
        self.num_capture = n;
    }

    fn set_plugin_attributes(&mut self, attributes: &NDAttributeList) {
        self.plugin_attributes.clone_from(attributes);
    }

    fn write_file(&mut self, array: &Arc<NDArray>) -> ADResult<()> {
        self.frame_cfg.0.refresh();
        let start = std::time::Instant::now();

        // C `writeFile` merges the plugin's set, the default attributes and
        // this frame into `pFileAttributes` before it writes anything
        // (NDFileHDF5.cpp:1420-1437).
        let mut set = self.plugin_attributes.clone();
        set.copy_from(&default_attributes(array));
        self.file_attributes.frame(&set, array);

        // C resolves every frame's destination before it writes; one it
        // cannot read refuses the frame without the abort
        // (NDFileHDF5.cpp:1449-1474).
        let dest = self.resolve_destination_key(array)?;
        let written = match self.handle {
            Some(Hdf5Handle::Swmr { .. }) => self.write_swmr(array, dest),
            _ => self.write_standard(array, dest),
        };
        match written {
            Ok(()) => {}
            Err(FrameError::Before(e)) => return Err(e),
            Err(FrameError::Dataset(e)) => return Err(self.abort(e)),
            Err(FrameError::Flush(e)) => {
                return Err(self.close_failed(e.lines().to_vec(), &e));
            }
        }
        self.frame_count += 1;

        // C `writePerformanceDataset` fails silently (NDFileHDF5.cpp:2689-2696).
        if let Some(times) = self.times.as_mut()
            && let Some((rows, mut target)) = self.handle.as_mut().and_then(Hdf5Handle::performance)
        {
            let row = times.row(self.frame_count, start).map(f64::to_le_bytes);
            let row = row.as_flattened();
            match target {
                ChunkTarget::File(_) => {
                    let _ = rows.hold(row).and_then(|()| rows.write_whole(&mut target));
                }
                // These wait for the close, as C's do: the flush after a new
                // chunk writes the index of every chunk again.
                ChunkTarget::Swmr(_) if rows.held.len() / row.len() < self.performance_rows => {
                    let _ = rows.hold(row);
                }
                ChunkTarget::Swmr(_) => {}
            }
        }
        Ok(())
    }

    /// C `readFile` returns asynError (NDFileHDF5.cpp:1634-1638).
    fn read_file(&mut self, _pool: &NDArrayPool) -> ADResult<NDArray> {
        Err(ADError::UnsupportedConversion(
            "NDFileHDF5 cannot read".into(),
        ))
    }

    fn close_file(&mut self) -> ADResult<()> {
        self.end_file(Ending::Closed)
    }

    fn supports_multiple_arrays(&self) -> bool {
        true
    }
}

// ============================================================
// Processor
// ============================================================

/// Param indices for HDF5-specific params.
#[derive(Default)]
struct Hdf5ParamIndices {
    compression_type: Option<usize>,
    z_compress_level: Option<usize>,
    szip_num_pixels: Option<usize>,
    nbit_precision: Option<usize>,
    nbit_offset: Option<usize>,
    jpeg_quality: Option<usize>,
    blosc_shuffle_type: Option<usize>,
    blosc_compressor: Option<usize>,
    blosc_compress_level: Option<usize>,
    zstd_level: Option<usize>,
    store_attributes: Option<usize>,
    store_performance: Option<usize>,
    total_runtime: Option<usize>,
    total_io_speed: Option<usize>,
    swmr_mode: Option<usize>,
    swmr_flush_now: Option<usize>,
    swmr_running: Option<usize>,
    swmr_cb_counter: Option<usize>,
    swmr_supported: Option<usize>,
    flush_nth_frame: Option<usize>,
    chunk_size_auto: Option<usize>,
    chunk_size: [Option<usize>; MAX_CHUNK_DIMS],
    n_frames_chunks: Option<usize>,
    ndattr_chunk: Option<usize>,
    n_extra_dims: Option<usize>,
    pos_running: Option<usize>,
    pos_name: [Option<usize>; MAX_EXTRA_DIMS],
    pos_index_name: [Option<usize>; MAX_EXTRA_DIMS],
    extra_dim_size: [Option<usize>; MAX_EXTRA_DIMS],
    extra_dim_name: [Option<usize>; MAX_EXTRA_DIMS],
    extra_dim_chunk: [Option<usize>; MAX_EXTRA_DIMS],
    fill_value: Option<usize>,
    dim_att_datasets: Option<usize>,
    layout_filename: Option<usize>,
    layout_valid: Option<usize>,
    layout_error_msg: Option<usize>,
}

/// Why C `verifyLayoutXMLFile` (NDFileHDF5.cpp:2138-2181) refuses an
/// XMLFileName.
#[derive(Clone, Copy, Debug, PartialEq)]
enum LayoutFault {
    CannotOpen,
    ParserError,
}

impl LayoutFault {
    /// What C sets LayoutErrorMsg to.
    fn message(self) -> &'static str {
        match self {
            Self::CannotOpen => "XML description file cannot be opened",
            Self::ParserError => "XML description file parser error",
        }
    }

    /// The line C prints.
    fn line(self) -> &'static str {
        match self {
            Self::CannotOpen => {
                "NDFileHDF5::verifyLayoutXMLFile XML description file could not be opened.\n"
            }
            Self::ParserError => {
                "NDFileHDF5::verifyLayoutXMLFile XML description file parser error.\n"
            }
        }
    }
}

/// C `verifyLayoutXMLFile`: the LayoutErrorMsg of an XMLFileName it accepts,
/// or why it refuses one. `writeOctet` and `openFile` both run it.
fn verify_layout(spec: &str) -> Result<&'static str, LayoutFault> {
    if spec.is_empty() {
        return Ok("Default layout selected");
    }
    if !Hdf5Layout::is_inline(spec) && !Path::new(spec).exists() {
        return Err(LayoutFault::CannotOpen);
    }
    Hdf5Layout::verify(spec)
        .map(|_| "")
        .map_err(|_| LayoutFault::ParserError)
}

/// The lines the writer printed, as C's `asynPrint` at its mask.
type Lines = Vec<(TraceMask, String)>;

/// What C `openFile` sets and prints for one open, held for the port: the
/// params it posts and its `ASYN_TRACE_ERROR` lines.
#[derive(Debug, Default)]
struct OpenPosts {
    /// The controller's, so a put's sets and the file's have one order.
    writes: Arc<ParamWrites>,
    /// A setting is stored with this lock held, by the open that overrides it
    /// and by a put, so the param keeps what the setting does; what follows
    /// from a setting has the date of its read.
    posts: Vec<(AsOf, OpenPost)>,
    lines: Lines,
    /// While set, only the running put takes `posts`.
    put: bool,
}

impl OpenPosts {
    fn push(&mut self, posts: impl IntoIterator<Item = OpenPost>) {
        self.push_at(&self.writes.as_of(), posts);
    }

    fn push_at(&mut self, at: &AsOf, posts: impl IntoIterator<Item = OpenPost>) {
        self.posts
            .extend(posts.into_iter().map(|post| (at.clone(), post)));
    }
}

/// A running put's hold on [`OpenPosts`].
struct PutPosts<'a>(&'a Mutex<OpenPosts>);

impl<'a> PutPosts<'a> {
    fn begin(posts: &'a Mutex<OpenPosts>) -> Self {
        posts.lock().put = true;
        Self(posts)
    }

    fn end(self) -> (Vec<(AsOf, OpenPost)>, Lines) {
        let mut queued = self.0.lock();
        // With the posts, or a frame ending in between would leave its own.
        queued.put = false;
        (
            std::mem::take(&mut queued.posts),
            std::mem::take(&mut queued.lines),
        )
    }
}

impl Drop for PutPosts<'_> {
    fn drop(&mut self) {
        self.0.lock().put = false;
    }
}

/// `made`, or `None` once `line` has printed why: C's rule for what a file
/// can do without (an attribute dataset, the performance dataset, a constant
/// dataset, a hardlink). C prints what it could not make and goes on without
/// it (NDFileHDF5.cpp:678-685, :739-742, :2655-2656, :2799-2827), so the open
/// or close that makes it goes on too.
fn left_out<T, E, L: IntoIterator<Item = (TraceMask, String)>>(
    posts: &Mutex<OpenPosts>,
    made: Result<T, E>,
    lines: impl FnOnce(E) -> L,
) -> Option<T> {
    made.map_err(|e| {
        let lines = lines(e);
        posts.lock().lines.extend(lines)
    })
    .ok()
}

/// The line for an attribute dataset left out: C has none of its own, only
/// the HDF5 error stack (not copied), so it prints where a warning does.
fn attribute_dataset_left_out(path: &str, e: impl std::fmt::Display) -> (TraceMask, String) {
    (
        TraceMask::WARNING,
        format!("NDFileHDF5::createAttributeDataset unable to create dataset: /{path}: {e}\n"),
    )
}

/// Where C's writeH5dset* failed a constant dataset.
#[derive(Clone, Copy)]
enum ConstStage {
    Create,
    Write,
}

/// C writeH5dsetStr / writeH5dsetInt32 / writeH5dsetFloat64's line for a
/// constant dataset it could not create or write (NDFileHDF5.cpp:826-1035).
fn const_dataset_failed(
    d: &crate::hdf5_layout::LayoutDataset,
    stage: ConstStage,
) -> (TraceMask, String) {
    use crate::hdf5_layout::LayoutDataType;
    let (function, what) = match d.data_type {
        LayoutDataType::String => ("writeH5dsetStr", "constant dataset"),
        LayoutDataType::Int => ("writeH5dsetInt32", "dataset"),
        LayoutDataType::Float => ("writeH5dsetFloat64", "dataset"),
    };
    let stage = match stage {
        ConstStage::Create => "create",
        ConstStage::Write => "write",
    };
    (
        TraceMask::ERROR,
        format!(
            "NDFileHDF5::{function} unable to {stage} {what}: {}\n",
            d.name
        ),
    )
}

/// C `createTree`'s line for a constant dataset it could not make (:678-685).
fn constant_dataset_left_out(name: &str) -> (TraceMask, String) {
    (
        TraceMask::WARNING,
        format!("NDFileHDF5::createTree Failed to create dataset: {name}. Continuing to next.\n"),
    )
}

/// C `createHardLinks`'s line for a link it could not make (:739-742).
fn hardlink_left_out(parent: &str, hl: &crate::hdf5_layout::LayoutHardlink) -> (TraceMask, String) {
    (
        TraceMask::ERROR,
        format!(
            "NDFileHDF5::createHardLinks error creating hard link from: {} to /{parent}/{}\n",
            hl.target, hl.name
        ),
    )
}

/// C `createPerformanceDataset`'s line, unterminated as C prints it
/// (:2655-2656).
fn performance_dataset_left_out() -> (TraceMask, String) {
    (
        TraceMask::WARNING,
        "NDFileHDF5::writePerformanceDataset: unable to create 'timestamp' dataset.".to_owned(),
    )
}

/// A param C `openFile` sets.
#[derive(Clone, Copy, Debug, PartialEq)]
enum OpenPost {
    /// The flush counter, zeroed on every open (NDFileHDF5.cpp:185).
    SwmrCbCounter(i32),
    /// `verifyLayoutXMLFile`'s LayoutValid and LayoutErrorMsg (:213).
    Layout(bool, &'static str),
    Compression(CompressionParam, i32),
    /// `configureDims`'s chunk size of one NDArray dimension (:3262).
    ChunkSize(usize, i32),
    /// A multi-frame file's frames per chunk, at least 1 (:3266-3274).
    NFramesChunks(i32),
    /// flushNthFrame raised to nFramesChunks (:3277-3283).
    FlushNthFrame(i32),
    /// SWMRRunning, set once SWMR mode starts (:333) and cleared by the close
    /// (:1733). An abort clears it too; C's leaves it at 1 on the file it
    /// closed (:1549-1552 sets only Capture and WriteFile), a stale readback
    /// not copied.
    SwmrRunning(bool),
    /// RunTime and IOSpeed, in s and Mbit/s, set by a close whether or not
    /// StorePerform is on (:1744-1751), not by an abort.
    Totals {
        runtime: f64,
        io_speed: f64,
    },
}

impl OpenPost {
    fn layout(verified: &Result<&'static str, LayoutFault>) -> Self {
        match verified {
            Ok(msg) => Self::Layout(true, msg),
            Err(fault) => Self::Layout(false, fault.message()),
        }
    }
}

/// The file's flush count, which frames and the flush thread both post, and
/// the 0 of the request served.
fn flush_sets(w: &Hdf5Writer, counter: Option<usize>, request: Option<usize>) -> Vec<ParamUpdate> {
    let at = w.as_of().recorded();
    let count = w.swmr_cb_counter as i32;
    let sets = [(counter, count), (request, 0)]
        .into_iter()
        .filter_map(|(reason, v)| Some(ParamUpdate::int32(reason?, v)));
    std::iter::once(ParamUpdate::AsOf(at)).chain(sets).collect()
}

/// HDF5 file processor wrapping `FilePluginController<Hdf5Writer>`.
pub struct Hdf5FileProcessor {
    ctrl: Mutex<FilePluginController<Hdf5Writer>>,
    /// The writer's settings store, written without the writer's lock.
    settings: SettingsStore<Hdf5Settings>,
    /// The writer's `open_posts`, drained without the writer's lock.
    open_posts: Arc<Mutex<OpenPosts>>,
    /// The writer's [`FileOpen`], read without the writer's lock.
    file_open: FileOpen,
    /// The controller's writer, for the flush thread; the controller alone
    /// owns it, so it drops with the processor.
    writer: std::sync::Weak<Mutex<Hdf5Writer>>,
    /// Wakes the flush thread, started by the first SWMRFlushNow.
    flush_wake: std::sync::OnceLock<std::sync::mpsc::SyncSender<()>>,
    hdf5_params: Hdf5ParamIndices,
    attributes: Option<PluginAttributes>,
}

impl Hdf5FileProcessor {
    /// The params a post of the writer's sets, as C's `setIntegerParam` in
    /// `openFile` does.
    fn updates(&self, post: OpenPost) -> impl Iterator<Item = ParamUpdate> {
        let p = &self.hdf5_params;
        let int = |idx: Option<usize>, v: i32| idx.map(|i| ParamUpdate::int32(i, v));
        match post {
            OpenPost::SwmrCbCounter(v) => [int(p.swmr_cb_counter, v), None],
            OpenPost::Layout(valid, msg) => [
                int(p.layout_valid, valid as i32),
                p.layout_error_msg
                    .map(|i| ParamUpdate::octet(i, msg.to_owned())),
            ],
            OpenPost::Compression(param, v) => {
                let idx = match param {
                    CompressionParam::Type => p.compression_type,
                    CompressionParam::ZLevel => p.z_compress_level,
                    CompressionParam::BloscLevel => p.blosc_compress_level,
                    CompressionParam::BloscShuffle => p.blosc_shuffle_type,
                    CompressionParam::BloscCompressor => p.blosc_compressor,
                    CompressionParam::NbitOffset => p.nbit_offset,
                    CompressionParam::NbitPrecision => p.nbit_precision,
                };
                [int(idx, v), None]
            }
            OpenPost::ChunkSize(dim, v) => [int(p.chunk_size[dim], v), None],
            OpenPost::NFramesChunks(v) => [int(p.n_frames_chunks, v), None],
            OpenPost::FlushNthFrame(v) => [int(p.flush_nth_frame, v), None],
            OpenPost::SwmrRunning(on) => [int(p.swmr_running, on as i32), None],
            OpenPost::Totals { runtime, io_speed } => {
                [(p.total_runtime, runtime), (p.total_io_speed, io_speed)]
                    .map(|(idx, v)| idx.map(|i| ParamUpdate::float64(i, v)))
            }
        }
        .into_iter()
        .flatten()
    }

    /// What a frame prints for the writer, and posts unless a put runs.
    fn frame_posts(&self) -> (Vec<(AsOf, OpenPost)>, Lines) {
        let mut queued = self.open_posts.lock();
        let posts = if queued.put {
            Vec::new()
        } else {
            std::mem::take(&mut queued.posts)
        };
        (posts, std::mem::take(&mut queued.lines))
    }

    /// The sets of the writer's posts, for the port to store and record.
    fn file_sets(&self, posts: Vec<(AsOf, OpenPost)>) -> Vec<ParamUpdate> {
        let mut sets = Vec::new();
        for (at, post) in posts {
            sets.push(ParamUpdate::AsOf(at.recorded()));
            sets.extend(self.updates(post));
        }
        sets
    }

    /// The write's outcome with what the writer posted and printed until now,
    /// but for a post of a param set since. On the port's thread, which stores
    /// an outcome's sets as they are.
    fn end_put<T>(&self, put: PutPosts<'_>, out: WriteOutcome<T>) -> WriteOutcome<T> {
        let (posts, lines) = put.end();
        let sets = posts.into_iter().flat_map(|(at, post)| {
            let at = at.recorded();
            self.updates(post).filter(move |set| {
                let param = set.param();
                param.is_some_and(|(reason, addr)| at.stores(reason, addr))
            })
        });
        let mut out = out.set_updates(sets.collect());
        out.trace.splice(0..0, lines);
        out
    }

    pub fn new() -> Self {
        let writer = Hdf5Writer::new();
        let settings = writer.settings();
        let open_posts = writer.open_posts();
        let file_open = writer.file_open.clone();
        let ctrl = FilePluginController::new(writer);
        open_posts.lock().writes = ctrl.file_base.param_writes();
        Self {
            settings,
            open_posts,
            file_open,
            writer: Arc::downgrade(&ctrl.writer),
            flush_wake: std::sync::OnceLock::new(),
            ctrl: Mutex::new(ctrl),
            hdf5_params: Hdf5ParamIndices::default(),
            attributes: None,
        }
    }

    /// C `writeInt32` signals its flush thread and returns (NDFileHDF5.cpp:
    /// 2039-2045); the thread waits for the writer, flushes, and clears
    /// SWMRFlushNow (:344-399). A request made while another is queued is
    /// served by that one.
    fn request_flush(&self) {
        let wake = self.flush_wake.get_or_init(|| {
            let (wake, woken) = std::sync::mpsc::sync_channel::<()>(1);
            let writer = self.writer.clone();
            let attributes = self.attributes.clone();
            let p = &self.hdf5_params;
            let (counter, request) = (p.swmr_cb_counter, p.swmr_flush_now);
            MandatoryThread::new(
                "HDF5FlushTask",
                ThreadPriority::Medium,
                StackSizeClass::Medium,
            )
            .spawn(move || {
                while woken.recv().is_ok() {
                    let Some(writer) = writer.upgrade() else {
                        continue;
                    };
                    let (flushed, sets) = {
                        let mut w = writer.lock();
                        (w.flush_swmr(), flush_sets(&w, counter, request))
                    };
                    drop(writer);
                    let mut port = PortPost::of(attributes.as_ref());
                    if let Err(e) = flushed {
                        for line in e.lines() {
                            port.print(TraceMask::ERROR, line);
                        }
                        if let Some(reason) = e.unstated() {
                            epics_base_rs::stderr_println!("NDFileHDF5::flushTask: {reason}");
                        }
                    }
                    port.post(sets);
                }
            });
            wake
        });
        let _ = wake.try_send(());
    }

    pub fn set_dataset_name(&mut self, name: &str) {
        self.ctrl.lock().writer.lock().set_dataset_name(name);
    }

    /// The capture count `validate_int32` stored for the grid (C
    /// `calcNumFrames`, NDFileHDF5.cpp:2438-2459), mirrored into the writer.
    fn calc_num_frames(&self, ctrl: &mut FilePluginController<Hdf5Writer>) {
        let frames: i32 = self.settings.get(|s| {
            let n = s.n_extra_dims;
            if n == 0 {
                return 0;
            }
            s.extra_dims[..=n].iter().map(|d| d.size as i32).product()
        });
        if frames != 0 {
            ctrl.file_base.set_num_capture(frames);
        }
    }

    /// C `NDFileHDF5::writeInt32` (NDFileHDF5.cpp:1764-2076): settings that
    /// shape the file are refused while one is open, out-of-range values are
    /// refused, and a refusal restores the old value and prints C's error line.
    fn check_int32(
        &self,
        reason: usize,
        addr: i32,
        value: i32,
        params: &asyn_rs::port::PortDriverBase,
    ) -> Option<WriteOutcome<i32>> {
        // C hands every write it has no branch for to NDPluginFile::writeInt32
        // (NDFileHDF5.cpp:2059): `None`.
        let name = params.params.param_name(reason)?;
        let open = self.file_open.is_held();
        let int = |n: &str| {
            params
                .find_param(n)
                .and_then(|i| params.get_int32_param(i, 0).ok())
                .unwrap_or(0)
        };
        let old = params.get_int32_param(reason, addr).unwrap_or(0);
        let refuse = |keep: i32| {
            // C sets no errorMessage, so devAsyn's line ends in "error ".
            WriteOutcome::from(WriteVerdict::Refuse {
                keep,
                message: String::new(),
            })
            .settled()
            .print(
                TraceMask::ERROR,
                format!(
                    "NDFileHDF5:writeInt32: ERROR status=3, function={reason}, value={value} old={old}\n"
                ),
            )
        };
        let refused = match name {
            "HDF5_nExtraDims" => open || !(0..MAX_EXTRA_DIMS as i32).contains(&value),
            "NUM_CAPTURE" => {
                let n = int("HDF5_nExtraDims");
                if value < 0 {
                    true
                } else if value > 0 && n > 0 {
                    let frames = (0..=n as usize)
                        .map(|i| int(EXTRA_DIM_SIZE_PARAMS[i]))
                        .product::<i32>();
                    return Some(WriteVerdict::Accept(value.min(frames)).into());
                } else {
                    false
                }
            }
            "HDF5_nColChunks" | "HDF5_nRowChunks" | "HDF5_nFramesChunks" => open || value < 0,
            n if n.starts_with("HDF5_chunkSize") && n != "HDF5_chunkSizeAuto" => open || value < 0,
            "HDF5_flushNthFrame" => value < int("HDF5_nFramesChunks"),
            n if n.starts_with("HDF5_extraDimSize") => open || value <= 0,
            n if n.starts_with("HDF5_extraDimChunk") => open || value < 0,
            "HDF5_storeAttributes" | "HDF5_storePerformance" => open,
            // HDF5Compression_t (NDFileHDF5.cpp:36-44) ends at JPEG = 8;
            // 9 and 10 are this port's zstd choices.
            "HDF5_compressionType" => open || !(0..=COMPRESS_BSZSTD).contains(&value),
            "HDF5_nbitsPrecision" | "HDF5_nbitsOffset" => open || value < 0,
            "HDF5_szipNumPixels" => open || !(0..=32).contains(&value),
            "HDF5_zCompressLevel" => open || !(0..=9).contains(&value),
            "HDF5_zstdLevel" => open || !(0..=22).contains(&value),
            // Read-only: the write fails and the param shows the support.
            "HDF5_SWMRSupported" => return Some(refuse(1)),
            // :2042 stores 1; the flush clears it (:398).
            "HDF5_SWMRFlushNow" if open && value > 0 => {
                return Some(WriteVerdict::Accept(1).into());
            }
            "HDF5_SWMRFlushNow" => true,
            "HDF5_posRunning" => false,
            _ => return None,
        };
        if refused {
            return Some(refuse(old));
        }
        // calcNumFrames (NDFileHDF5.cpp:2438-2459) over the params as they
        // stand once this write is stored.
        let grid = |n: i32, size: Option<(usize, i32)>| {
            (0..=n.max(0) as usize)
                .map(|i| match size {
                    Some((k, v)) if k == i => v,
                    _ => int(EXTRA_DIM_SIZE_PARAMS[i]),
                })
                .product::<i32>()
        };
        let set = |out: WriteOutcome<i32>, n: &str, v: i32| match params.find_param(n) {
            Some(i) => out.set_int32(i, 0, v),
            None => out,
        };
        let out = WriteOutcome::from(WriteVerdict::Accept(value));
        let size = EXTRA_DIM_SIZE_PARAMS.iter().position(|p| *p == name);
        Some(match name {
            "HDF5_nExtraDims" if value > 0 => set(out, "NUM_CAPTURE", grid(value, None)),
            _ if size.is_some() && int("HDF5_nExtraDims") > 0 => set(
                out,
                "NUM_CAPTURE",
                grid(int("HDF5_nExtraDims"), size.map(|k| (k, value))),
            ),
            // An unbounded capture cannot use the fixed grid unless positions
            // place the frames (:1814, :1834).
            "NUM_CAPTURE" if value == 0 && int("HDF5_posRunning") == 0 => {
                set(out, "HDF5_nExtraDims", 0)
            }
            "HDF5_posRunning" if value == 0 && int("NUM_CAPTURE") == 0 => {
                set(out, "HDF5_nExtraDims", 0)
            }
            _ => out,
        })
    }

    /// C `NDFileHDF5::writeOctet` (NDFileHDF5.cpp:2086-2119) keeps an
    /// XMLFileName that `verifyLayoutXMLFile` (:2138-2181) rejects and fails
    /// the write, after the console line naming why; LayoutValid and
    /// LayoutErrorMsg are set inside the write either way.
    fn check_octet(
        &self,
        reason: usize,
        _addr: i32,
        raw: &[u8],
        verdict: WriteVerdict<Vec<u8>>,
        _params: &asyn_rs::port::PortDriverBase,
    ) -> (WriteOutcome<Vec<u8>>, Option<OpenPost>) {
        let text = String::from_utf8_lossy(raw);
        let value: &str = &text;
        let refused =
            || format!("NDFileHDF5:writeOctet: status=3, function={reason}, value={value}");
        if Some(reason) != self.hdf5_params.layout_filename {
            // NDPluginFile's failure carries the same errorMessage (:2111).
            let verdict = match verdict {
                WriteVerdict::Refuse { keep, .. } => WriteVerdict::Refuse {
                    keep,
                    message: refused(),
                },
                accepted => accepted,
            };
            return (verdict.into(), None);
        }
        let verified = verify_layout(value);
        let layout = OpenPost::layout(&verified);
        let out = match verified {
            Ok(_) => verdict.into(),
            Err(fault) => WriteOutcome::from(WriteVerdict::Refuse {
                keep: raw.to_vec(),
                message: refused(),
            })
            .print(TraceMask::ERROR, fault.line()),
        };
        (out, Some(layout))
    }

    /// The writer half of C `NDFileHDF5::writeInt32`/`writeFloat64`/
    /// `writeOctet`: the kept value reaches the writer inside the write, so
    /// a Capture or WriteFile written after it opens the file with it.
    /// `layout` is the verdict on a new XMLFileName.
    fn store(
        &self,
        ctrl: &mut FilePluginController<Hdf5Writer>,
        reason: usize,
        value: &ParamChangeValue,
        layout: Option<OpenPost>,
        params: &PortDriverBase,
    ) {
        let mut queued = self.open_posts.lock();
        self.store_setting(ctrl, reason, value, params);
        let at = queued.writes.as_of();
        at.record_write([(reason, 0)]);
        queued.push_at(&at, layout);
    }

    fn store_setting(
        &self,
        ctrl: &mut FilePluginController<Hdf5Writer>,
        reason: usize,
        value: &ParamChangeValue,
        params: &PortDriverBase,
    ) {
        // -- compression params --
        if Some(reason) == self.hdf5_params.compression_type {
            self.settings
                .update(|s| s.set_compression_type(value.as_i32()));
            return;
        }
        if Some(reason) == self.hdf5_params.z_compress_level {
            self.settings
                .update(|s| s.set_z_compress_level(value.as_i32()));
            return;
        }
        if Some(reason) == self.hdf5_params.szip_num_pixels {
            self.settings
                .update(|s| s.set_szip_num_pixels(value.as_i32() as u32));
            return;
        }
        if Some(reason) == self.hdf5_params.blosc_shuffle_type {
            self.settings
                .update(|s| s.set_blosc_shuffle_type(value.as_i32()));
            return;
        }
        if Some(reason) == self.hdf5_params.blosc_compressor {
            self.settings
                .update(|s| s.set_blosc_compressor(value.as_i32()));
            return;
        }
        if Some(reason) == self.hdf5_params.blosc_compress_level {
            self.settings
                .update(|s| s.set_blosc_compress_level(value.as_i32()));
            return;
        }
        if Some(reason) == self.hdf5_params.zstd_level {
            self.settings.update(|s| s.set_zstd_level(value.as_i32()));
            return;
        }
        if Some(reason) == self.hdf5_params.nbit_precision {
            self.settings
                .update(|s| s.set_nbit_precision(value.as_i32() as u32));
            return;
        }
        if Some(reason) == self.hdf5_params.nbit_offset {
            self.settings
                .update(|s| s.set_nbit_offset(value.as_i32() as u32));
            return;
        }
        if Some(reason) == self.hdf5_params.jpeg_quality {
            self.settings
                .update(|s| s.set_jpeg_quality(value.as_i32() as u32));
            return;
        }
        if Some(reason) == self.hdf5_params.store_attributes {
            self.settings
                .update(|s| s.set_store_attributes(value.as_i32() != 0));
            return;
        }
        if Some(reason) == self.hdf5_params.store_performance {
            self.settings
                .update(|s| s.set_store_performance(value.as_i32() != 0));
            return;
        }
        // -- chunking params --
        if Some(reason) == self.hdf5_params.chunk_size_auto {
            self.settings
                .update(|s| s.set_chunk_size_auto(value.as_i32() != 0));
            return;
        }
        if let Some(dim) = self
            .hdf5_params
            .chunk_size
            .iter()
            .position(|&p| p == Some(reason))
        {
            self.settings
                .update(|s| s.set_chunk_size(dim, value.as_i32().max(0) as usize));
            return;
        }
        if Some(reason) == self.hdf5_params.n_frames_chunks {
            self.settings
                .update(|s| s.set_n_frames_chunks(value.as_i32().max(0) as usize));
            return;
        }
        if Some(reason) == self.hdf5_params.ndattr_chunk {
            // `0` (auto) is valid; only negatives are coerced away.
            self.settings
                .update(|s| s.set_ndattr_chunk(value.as_i32().max(0) as usize));
            return;
        }
        // -- extra dimensions --
        if Some(reason) == self.hdf5_params.n_extra_dims {
            self.settings
                .update(|s| s.set_n_extra_dims(value.as_i32().max(0) as usize));
            self.calc_num_frames(ctrl);
            return;
        }
        for i in 0..MAX_EXTRA_DIMS {
            if Some(reason) == self.hdf5_params.extra_dim_size[i] {
                self.settings
                    .update(|s| s.set_extra_dim_size(i, value.as_i32().max(1) as usize));
                self.calc_num_frames(ctrl);
                return;
            }
            if Some(reason) == self.hdf5_params.extra_dim_name[i] {
                self.settings
                    .update(|s| s.set_extra_dim_name(i, value.as_string().unwrap_or("")));
                return;
            }
            if Some(reason) == self.hdf5_params.extra_dim_chunk[i] {
                self.settings
                    .update(|s| s.set_extra_dim_chunk(i, value.as_i32()));
                return;
            }
            if Some(reason) == self.hdf5_params.pos_name[i] {
                self.settings
                    .update(|s| s.set_pos_name(i, value.as_string().unwrap_or("")));
                return;
            }
            if Some(reason) == self.hdf5_params.pos_index_name[i] {
                self.settings
                    .update(|s| s.set_pos_index_name(i, value.as_string().unwrap_or("")));
                return;
            }
        }
        if Some(reason) == self.hdf5_params.fill_value {
            self.settings.update(|s| s.set_fill_value(value.as_f64()));
            return;
        }
        if Some(reason) == self.hdf5_params.dim_att_datasets {
            self.settings
                .update(|s| s.set_dim_att_datasets(value.as_i32() != 0));
            return;
        }
        // -- layout XML --
        if Some(reason) == self.hdf5_params.layout_filename {
            // The write set LayoutValid/LayoutErrorMsg; the next open loads it.
            let path = value.as_string().unwrap_or("").to_string();
            self.settings.update(|s| s.set_layout_filename(&path));
            return;
        }
        // -- SWMR params --
        if Some(reason) == self.hdf5_params.swmr_mode {
            self.settings
                .update(|s| s.set_swmr_mode(value.as_i32() != 0));
            return;
        }
        if Some(reason) == self.hdf5_params.flush_nth_frame {
            self.settings
                .update(|s| s.set_flush_nth_frame(value.as_i32().max(0) as usize));
            return;
        }
        if Some(reason) == self.hdf5_params.pos_running {
            let running = value.as_i32() != 0;
            self.settings.update(|s| s.set_pos_running(running));
            // NDFileHDF5.cpp:1823-1830
            if !running && ctrl.file_base.num_capture_target() == 0 {
                self.settings.update(|s| s.set_n_extra_dims(0));
            }
            return;
        }
        // NDFileHDF5.cpp:1804-1813: an unbounded capture cannot use the
        // fixed extra-dimension grid unless positions place the frames.
        let pos_running = self
            .hdf5_params
            .pos_running
            .and_then(|i| params.get_int32_param(i, 0).ok())
            .unwrap_or(0);
        if Some(reason) == ctrl.params.num_capture && value.as_i32() == 0 && pos_running == 0 {
            self.settings.update(|s| s.set_n_extra_dims(0));
        }
    }
}

/// Register all HDF5-specific params.
fn register_hdf5_params(
    base: &mut asyn_rs::port::PortDriverBase,
) -> asyn_rs::error::AsynResult<()> {
    use asyn_rs::param::ParamType;
    base.create_param("HDF5_SWMRFlushNow", ParamType::Int32)?;
    base.create_param("HDF5_chunkSizeAuto", ParamType::Int32)?;
    base.create_param("HDF5_nRowChunks", ParamType::Int32)?;
    base.create_param("HDF5_nColChunks", ParamType::Int32)?;
    base.create_param("HDF5_chunkSize2", ParamType::Int32)?;
    base.create_param("HDF5_chunkSize3", ParamType::Int32)?;
    base.create_param("HDF5_chunkSize4", ParamType::Int32)?;
    base.create_param("HDF5_chunkSize5", ParamType::Int32)?;
    base.create_param("HDF5_chunkSize6", ParamType::Int32)?;
    base.create_param("HDF5_chunkSize7", ParamType::Int32)?;
    base.create_param("HDF5_chunkSize8", ParamType::Int32)?;
    base.create_param("HDF5_chunkSize9", ParamType::Int32)?;
    base.create_param("HDF5_nFramesChunks", ParamType::Int32)?;
    base.create_param("HDF5_NDAttributeChunk", ParamType::Int32)?;
    base.create_param("HDF5_chunkBoundaryAlign", ParamType::Int32)?;
    base.create_param("HDF5_chunkBoundaryThreshold", ParamType::Int32)?;
    base.create_param("HDF5_nExtraDims", ParamType::Int32)?;
    base.create_param("HDF5_extraDimOffsetX", ParamType::Int32)?;
    base.create_param("HDF5_extraDimOffsetY", ParamType::Int32)?;
    base.create_param("HDF5_extraDimSizeN", ParamType::Int32)?;
    base.create_param("HDF5_extraDimNameN", ParamType::Octet)?;
    base.create_param("HDF5_extraDimSizeX", ParamType::Int32)?;
    base.create_param("HDF5_extraDimNameX", ParamType::Octet)?;
    base.create_param("HDF5_extraDimSizeY", ParamType::Int32)?;
    base.create_param("HDF5_extraDimNameY", ParamType::Octet)?;
    base.create_param("HDF5_extraDimSize3", ParamType::Int32)?;
    base.create_param("HDF5_extraDimName3", ParamType::Octet)?;
    base.create_param("HDF5_extraDimSize4", ParamType::Int32)?;
    base.create_param("HDF5_extraDimName4", ParamType::Octet)?;
    base.create_param("HDF5_extraDimSize5", ParamType::Int32)?;
    base.create_param("HDF5_extraDimName5", ParamType::Octet)?;
    base.create_param("HDF5_extraDimSize6", ParamType::Int32)?;
    base.create_param("HDF5_extraDimName6", ParamType::Octet)?;
    base.create_param("HDF5_extraDimSize7", ParamType::Int32)?;
    base.create_param("HDF5_extraDimName7", ParamType::Octet)?;
    base.create_param("HDF5_extraDimSize8", ParamType::Int32)?;
    base.create_param("HDF5_extraDimName8", ParamType::Octet)?;
    base.create_param("HDF5_extraDimSize9", ParamType::Int32)?;
    base.create_param("HDF5_extraDimName9", ParamType::Octet)?;
    base.create_param("HDF5_storeAttributes", ParamType::Int32)?;
    base.create_param("HDF5_storePerformance", ParamType::Int32)?;
    base.create_param("HDF5_totalRuntime", ParamType::Float64)?;
    base.create_param("HDF5_totalIoSpeed", ParamType::Float64)?;
    base.create_param("HDF5_flushNthFrame", ParamType::Int32)?;
    base.create_param("HDF5_compressionType", ParamType::Int32)?;
    base.create_param("HDF5_nbitsPrecision", ParamType::Int32)?;
    base.create_param("HDF5_nbitsOffset", ParamType::Int32)?;
    base.create_param("HDF5_szipNumPixels", ParamType::Int32)?;
    base.create_param("HDF5_zCompressLevel", ParamType::Int32)?;
    base.create_param("HDF5_bloscShuffleType", ParamType::Int32)?;
    base.create_param("HDF5_bloscCompressor", ParamType::Int32)?;
    base.create_param("HDF5_bloscCompressLevel", ParamType::Int32)?;
    base.create_param("HDF5_zstdLevel", ParamType::Int32)?;
    base.create_param("HDF5_jpegQuality", ParamType::Int32)?;
    base.create_param("HDF5_dimAttDatasets", ParamType::Int32)?;
    base.create_param("HDF5_layoutErrorMsg", ParamType::Octet)?;
    base.create_param("HDF5_layoutValid", ParamType::Int32)?;
    base.create_param("HDF5_layoutFilename", ParamType::Octet)?;
    base.create_param("HDF5_SWMRSupported", ParamType::Int32)?;
    base.create_param("HDF5_SWMRMode", ParamType::Int32)?;
    base.create_param("HDF5_SWMRRunning", ParamType::Int32)?;
    base.create_param("HDF5_SWMRCbCounter", ParamType::Int32)?;
    base.create_param("HDF5_posRunning", ParamType::Int32)?;
    base.create_param("HDF5_posNameDimN", ParamType::Octet)?;
    base.create_param("HDF5_posNameDimX", ParamType::Octet)?;
    base.create_param("HDF5_posNameDimY", ParamType::Octet)?;
    base.create_param("HDF5_posNameDim3", ParamType::Octet)?;
    base.create_param("HDF5_posNameDim4", ParamType::Octet)?;
    base.create_param("HDF5_posNameDim5", ParamType::Octet)?;
    base.create_param("HDF5_posNameDim6", ParamType::Octet)?;
    base.create_param("HDF5_posNameDim7", ParamType::Octet)?;
    base.create_param("HDF5_posNameDim8", ParamType::Octet)?;
    base.create_param("HDF5_posNameDim9", ParamType::Octet)?;
    base.create_param("HDF5_posIndexDimN", ParamType::Octet)?;
    base.create_param("HDF5_posIndexDimX", ParamType::Octet)?;
    base.create_param("HDF5_posIndexDimY", ParamType::Octet)?;
    base.create_param("HDF5_posIndexDim3", ParamType::Octet)?;
    base.create_param("HDF5_posIndexDim4", ParamType::Octet)?;
    base.create_param("HDF5_posIndexDim5", ParamType::Octet)?;
    base.create_param("HDF5_posIndexDim6", ParamType::Octet)?;
    base.create_param("HDF5_posIndexDim7", ParamType::Octet)?;
    base.create_param("HDF5_posIndexDim8", ParamType::Octet)?;
    base.create_param("HDF5_posIndexDim9", ParamType::Octet)?;
    base.create_param("HDF5_fillValue", ParamType::Float64)?;
    base.create_param("HDF5_extraDimChunkN", ParamType::Int32)?;
    base.create_param("HDF5_extraDimChunkX", ParamType::Int32)?;
    base.create_param("HDF5_extraDimChunkY", ParamType::Int32)?;
    base.create_param("HDF5_extraDimChunk3", ParamType::Int32)?;
    base.create_param("HDF5_extraDimChunk4", ParamType::Int32)?;
    base.create_param("HDF5_extraDimChunk5", ParamType::Int32)?;
    base.create_param("HDF5_extraDimChunk6", ParamType::Int32)?;
    base.create_param("HDF5_extraDimChunk7", ParamType::Int32)?;
    base.create_param("HDF5_extraDimChunk8", ParamType::Int32)?;
    base.create_param("HDF5_extraDimChunk9", ParamType::Int32)?;
    Ok(())
}

impl Default for Hdf5FileProcessor {
    fn default() -> Self {
        Self::new()
    }
}

/// Names of the `HDF5_extraDimSizeN..9` params in slot order.
const EXTRA_DIM_SIZE_PARAMS: [&str; MAX_EXTRA_DIMS] = [
    "HDF5_extraDimSizeN",
    "HDF5_extraDimSizeX",
    "HDF5_extraDimSizeY",
    "HDF5_extraDimSize3",
    "HDF5_extraDimSize4",
    "HDF5_extraDimSize5",
    "HDF5_extraDimSize6",
    "HDF5_extraDimSize7",
    "HDF5_extraDimSize8",
    "HDF5_extraDimSize9",
];

/// Names of the `HDF5_extraDimNameN..9` params in slot order.
const EXTRA_DIM_NAME_PARAMS: [&str; MAX_EXTRA_DIMS] = [
    "HDF5_extraDimNameN",
    "HDF5_extraDimNameX",
    "HDF5_extraDimNameY",
    "HDF5_extraDimName3",
    "HDF5_extraDimName4",
    "HDF5_extraDimName5",
    "HDF5_extraDimName6",
    "HDF5_extraDimName7",
    "HDF5_extraDimName8",
    "HDF5_extraDimName9",
];

/// C `str_NDFileHDF5_chunkSize`, by NDArray dimension (NDFileHDF5.cpp:81-92).
const CHUNK_SIZE_PARAMS: [&str; MAX_CHUNK_DIMS] = [
    "HDF5_nColChunks",
    "HDF5_nRowChunks",
    "HDF5_chunkSize2",
    "HDF5_chunkSize3",
    "HDF5_chunkSize4",
    "HDF5_chunkSize5",
    "HDF5_chunkSize6",
    "HDF5_chunkSize7",
    "HDF5_chunkSize8",
    "HDF5_chunkSize9",
];

/// C `str_NDFileHDF5_extraDimChunk`, N first.
const EXTRA_DIM_CHUNK_PARAMS: [&str; MAX_EXTRA_DIMS] = [
    "HDF5_extraDimChunkN",
    "HDF5_extraDimChunkX",
    "HDF5_extraDimChunkY",
    "HDF5_extraDimChunk3",
    "HDF5_extraDimChunk4",
    "HDF5_extraDimChunk5",
    "HDF5_extraDimChunk6",
    "HDF5_extraDimChunk7",
    "HDF5_extraDimChunk8",
    "HDF5_extraDimChunk9",
];

const POS_NAME_PARAMS: [&str; MAX_EXTRA_DIMS] = [
    "HDF5_posNameDimN",
    "HDF5_posNameDimX",
    "HDF5_posNameDimY",
    "HDF5_posNameDim3",
    "HDF5_posNameDim4",
    "HDF5_posNameDim5",
    "HDF5_posNameDim6",
    "HDF5_posNameDim7",
    "HDF5_posNameDim8",
    "HDF5_posNameDim9",
];

const POS_INDEX_PARAMS: [&str; MAX_EXTRA_DIMS] = [
    "HDF5_posIndexDimN",
    "HDF5_posIndexDimX",
    "HDF5_posIndexDimY",
    "HDF5_posIndexDim3",
    "HDF5_posIndexDim4",
    "HDF5_posIndexDim5",
    "HDF5_posIndexDim6",
    "HDF5_posIndexDim7",
    "HDF5_posIndexDim8",
    "HDF5_posIndexDim9",
];

impl FileEnd for Hdf5FileProcessor {
    fn end_file(&self, post: &mut dyn ParamPost) -> ProcessResult {
        let mut result = self.ctrl.end_file(post);
        let (posts, lines) = self.frame_posts();
        result.param_updates.extend(self.file_sets(posts));
        result.trace.splice(0..0, lines);
        result
    }
}

impl NDPluginProcess for Hdf5FileProcessor {
    const ASYN_FLAGS: asyn_rs::port::PortFlags = ad_core_rs::plugin::runtime::ASYN_CANBLOCK;
    // NDFileHDF5.cpp:2269, the same mask for both.
    const INTERFACE_MASK: InterfaceMask = InterfaceMask::GENERIC_POINTER;
    const INTERRUPT_MASK: InterfaceMask = Self::INTERFACE_MASK;
    fn process_array(&self, array: &Arc<NDArray>, _pool: &NDArrayPool) -> ProcessResult {
        // Made before the controller lock: its reads wait on the actor,
        // which takes that lock in its writes.
        let mut post = PortPost::of(self.attributes.as_ref());
        let mut ctrl = self.ctrl.lock();
        let mut result = ctrl.process_array(array, &mut post);
        let (posts, lines) = self.frame_posts();
        result.param_updates.extend(self.file_sets(posts));
        // Printed in openFile and closeFile, ahead of anything the write
        // reports.
        result.trace.splice(0..0, lines);

        // The port thread takes `ctrl`, so it is let go before a wait for a
        // put or a flush that has the writer.
        let writer = Arc::clone(&ctrl.writer);
        drop(ctrl);
        let flushed = {
            let w = writer.lock();
            w.is_swmr_active()
                .then(|| flush_sets(&w, self.hdf5_params.swmr_cb_counter, None))
        };
        result.param_updates.extend(flushed.into_iter().flatten());

        result
    }

    fn file_end(&self) -> Option<&dyn FileEnd> {
        Some(self)
    }

    fn bind_attributes(&mut self, attributes: PluginAttributes) {
        self.attributes = Some(attributes);
    }

    fn bind_pool(&mut self, pool: PluginPool) {
        self.ctrl.get_mut().bind_pool(pool);
    }

    /// C appends `H5get_libversion` (NDFileHDF5.cpp:2388-2392); rust-hdf5 has
    /// no such call, so the library named is its pin, as in `_NCProperties`.
    fn plugin_type(&self) -> &str {
        concat!("NDFileHDF5 ver", env!("RUST_HDF5_PIN"))
    }

    /// C `NDFileHDF5` passes `compressionAware = true` to the file driver
    /// (NDFileHDF5.cpp:2268): it accepts pre-compressed input arrays and writes
    /// their bytes verbatim through a matching HDF5 filter via direct chunk
    /// write, rather than having the framework decompress them first. The
    /// standard (non-SWMR) write path implements this; see `write_standard`.
    fn compression_aware(&self) -> bool {
        true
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
        register_hdf5_params(base)?;
        self.hdf5_params.compression_type = base.find_param("HDF5_compressionType");
        self.hdf5_params.z_compress_level = base.find_param("HDF5_zCompressLevel");
        self.hdf5_params.szip_num_pixels = base.find_param("HDF5_szipNumPixels");
        self.hdf5_params.nbit_precision = base.find_param("HDF5_nbitsPrecision");
        self.hdf5_params.nbit_offset = base.find_param("HDF5_nbitsOffset");
        self.hdf5_params.jpeg_quality = base.find_param("HDF5_jpegQuality");
        self.hdf5_params.blosc_shuffle_type = base.find_param("HDF5_bloscShuffleType");
        self.hdf5_params.blosc_compressor = base.find_param("HDF5_bloscCompressor");
        self.hdf5_params.blosc_compress_level = base.find_param("HDF5_bloscCompressLevel");
        self.hdf5_params.zstd_level = base.find_param("HDF5_zstdLevel");
        self.hdf5_params.store_attributes = base.find_param("HDF5_storeAttributes");
        self.hdf5_params.store_performance = base.find_param("HDF5_storePerformance");
        self.hdf5_params.total_runtime = base.find_param("HDF5_totalRuntime");
        self.hdf5_params.total_io_speed = base.find_param("HDF5_totalIoSpeed");
        self.hdf5_params.swmr_mode = base.find_param("HDF5_SWMRMode");
        self.hdf5_params.swmr_flush_now = base.find_param("HDF5_SWMRFlushNow");
        self.hdf5_params.swmr_running = base.find_param("HDF5_SWMRRunning");
        self.hdf5_params.swmr_cb_counter = base.find_param("HDF5_SWMRCbCounter");
        self.hdf5_params.swmr_supported = base.find_param("HDF5_SWMRSupported");
        self.hdf5_params.flush_nth_frame = base.find_param("HDF5_flushNthFrame");
        self.hdf5_params.chunk_size_auto = base.find_param("HDF5_chunkSizeAuto");
        for (idx, name) in self
            .hdf5_params
            .chunk_size
            .iter_mut()
            .zip(CHUNK_SIZE_PARAMS)
        {
            *idx = base.find_param(name);
        }
        self.hdf5_params.n_frames_chunks = base.find_param("HDF5_nFramesChunks");
        self.hdf5_params.ndattr_chunk = base.find_param("HDF5_NDAttributeChunk");
        self.hdf5_params.n_extra_dims = base.find_param("HDF5_nExtraDims");
        self.hdf5_params.pos_running = base.find_param("HDF5_posRunning");
        for i in 0..MAX_EXTRA_DIMS {
            self.hdf5_params.extra_dim_size[i] = base.find_param(EXTRA_DIM_SIZE_PARAMS[i]);
            self.hdf5_params.extra_dim_name[i] = base.find_param(EXTRA_DIM_NAME_PARAMS[i]);
            self.hdf5_params.extra_dim_chunk[i] = base.find_param(EXTRA_DIM_CHUNK_PARAMS[i]);
            self.hdf5_params.pos_name[i] = base.find_param(POS_NAME_PARAMS[i]);
            self.hdf5_params.pos_index_name[i] = base.find_param(POS_INDEX_PARAMS[i]);
        }
        self.hdf5_params.fill_value = base.find_param("HDF5_fillValue");
        self.hdf5_params.dim_att_datasets = base.find_param("HDF5_dimAttDatasets");
        self.hdf5_params.layout_filename = base.find_param("HDF5_layoutFilename");
        self.hdf5_params.layout_valid = base.find_param("HDF5_layoutValid");
        self.hdf5_params.layout_error_msg = base.find_param("HDF5_layoutErrorMsg");

        // C's constructor defaults (NDFileHDF5.cpp:2321-2383). The PINI
        // outputs read these back at init and write them again, so an unset
        // or zero param here is written as 0 at boot and refused
        // (extraDimSize must be > 0).
        let int32: [(&str, i32); 28] = [
            ("HDF5_chunkSizeAuto", 1),
            ("HDF5_extraDimOffsetX", 0),
            ("HDF5_extraDimOffsetY", 0),
            ("HDF5_nFramesChunks", 0),
            ("HDF5_NDAttributeChunk", 0),
            ("HDF5_chunkBoundaryAlign", 0),
            ("HDF5_chunkBoundaryThreshold", 65536),
            ("HDF5_nExtraDims", 0),
            ("HDF5_storeAttributes", 1),
            ("HDF5_storePerformance", 1),
            ("HDF5_flushNthFrame", 0),
            ("HDF5_compressionType", 0),
            ("HDF5_nbitsPrecision", 8),
            ("HDF5_nbitsOffset", 0),
            ("HDF5_szipNumPixels", 16),
            ("HDF5_zCompressLevel", 6),
            ("HDF5_bloscShuffleType", 1),
            ("HDF5_bloscCompressor", 0),
            ("HDF5_bloscCompressLevel", 5),
            ("HDF5_zstdLevel", 3),
            ("HDF5_dimAttDatasets", 0),
            ("HDF5_jpegQuality", 90),
            ("HDF5_layoutValid", 1),
            ("HDF5_posRunning", 0),
            ("HDF5_SWMRFlushNow", 0),
            ("HDF5_SWMRCbCounter", 0),
            ("HDF5_SWMRMode", 0),
            ("HDF5_SWMRRunning", 0),
        ];
        let chunk_sizes = CHUNK_SIZE_PARAMS.into_iter().map(|n| (n, 0));
        let extra_dims = EXTRA_DIM_SIZE_PARAMS
            .iter()
            .map(|&n| (n, 1))
            .chain(EXTRA_DIM_CHUNK_PARAMS.iter().map(|&n| (n, 0)));
        for (name, value) in int32.into_iter().chain(chunk_sizes).chain(extra_dims) {
            if let Some(idx) = base.find_param(name) {
                base.set_int32_param(idx, 0, value)?;
            }
        }
        for name in ["HDF5_totalRuntime", "HDF5_totalIoSpeed", "HDF5_fillValue"] {
            if let Some(idx) = base.find_param(name) {
                base.set_float64_param(idx, 0, 0.0)?;
            }
        }
        let empty = ["HDF5_layoutErrorMsg", "HDF5_layoutFilename"]
            .into_iter()
            .chain(POS_NAME_PARAMS)
            .chain(POS_INDEX_PARAMS)
            .map(|n| (n, String::new()));
        let dim_names = EXTRA_DIM_NAME_PARAMS
            .iter()
            .enumerate()
            .map(|(i, &n)| (n, format!("scan dimension {i}")));
        for (name, value) in empty.chain(dim_names) {
            if let Some(idx) = base.find_param(name) {
                base.set_string_param(idx, 0, value)?;
            }
        }

        // Report SWMR as always supported
        if let Some(idx) = self.hdf5_params.swmr_supported {
            base.set_int32_param(idx, 0, 1)?;
        }
        Ok(())
    }

    fn posts_before_write(&self, reason: usize, value: i32) -> bool {
        self.ctrl.lock().posts_before_write(reason, value)
    }

    fn processing_required(&self, array: &NDArray) -> bool {
        self.ctrl.lock().processing_required(array)
    }

    fn validate_int32(
        &self,
        reason: usize,
        addr: i32,
        value: i32,
        verdict: WriteVerdict<i32>,
        params: &mut WritePort<'_>,
    ) -> WriteOutcome<i32> {
        let put = PutPosts::begin(&self.open_posts);
        let checked = self.check_int32(reason, addr, value, params);
        // Held on to `store`, which dates the write anew: no frame's set may
        // come between.
        let mut ctrl = self.ctrl.lock();
        let mut out = match checked {
            Some(out) => out,
            None => ctrl.validate_int32(reason, value, verdict, params),
        };
        if !out.settled {
            let kept = out.verdict.kept();
            out = ctrl.store_int32(reason, out);
            let kept = ParamChangeValue::Int32(kept);
            self.store(&mut ctrl, reason, &kept, None, params);
        }
        self.end_put(put, out)
    }

    fn off_port_writes(&self) -> Vec<usize> {
        self.ctrl.lock().off_port_writes()
    }

    fn int32_off_port(
        &self,
        reason: usize,
        _addr: i32,
        value: i32,
        verdict: WriteVerdict<i32>,
        mut port: OffPort,
    ) -> SettledWrite {
        let put = PutPosts::begin(&self.open_posts);
        let mut ctrl = self.ctrl.lock();
        let mut out = ctrl.write_int32(reason, value, verdict, &mut port);
        let (posts, lines) = put.end();
        port.set(&mut self.file_sets(posts));
        out.trace.splice(0..0, lines);
        port.settle(out, Some(ctrl.file_base.param_writes().as_of()))
    }

    fn validate_float64(
        &self,
        reason: usize,
        _addr: i32,
        _value: f64,
        verdict: WriteVerdict<f64>,
        params: &PortDriverBase,
    ) -> WriteOutcome<f64> {
        let kept = ParamChangeValue::Float64(verdict.kept());
        self.store(&mut self.ctrl.lock(), reason, &kept, None, params);
        verdict.into()
    }

    fn validate_octet(
        &self,
        reason: usize,
        addr: i32,
        value: &[u8],
        verdict: WriteVerdict<Vec<u8>>,
        params: &PortDriverBase,
    ) -> WriteOutcome<Vec<u8>> {
        let put = PutPosts::begin(&self.open_posts);
        let (out, layout) = self.check_octet(reason, addr, value, verdict, params);
        if !out.settled {
            let kept = out.verdict.kept();
            let mut ctrl = self.ctrl.lock();
            ctrl.store_octet(reason, &kept);
            let text = String::from_utf8_lossy(&kept).into_owned();
            let text = ParamChangeValue::Octet(text);
            self.store(&mut ctrl, reason, &text, layout, params);
        }
        self.end_put(put, out)
    }

    fn on_param_change(&self, reason: usize, params: &PluginParamSnapshot) -> ParamChangeResult {
        if Some(reason) == self.hdf5_params.swmr_flush_now && params.value.as_i32() != 0 {
            self.request_flush();
        }
        ParamChangeResult::empty()
    }
}

#[cfg(test)]
mod b41_gzip_layout;

#[cfg(test)]
mod tests {
    use super::*;
    use ad_core_rs::plugin::runtime::SideParam;

    /// Each element's little-endian bytes, one at a time: the oracle
    /// `extend_le` is checked against.
    fn nd_buffer_to_le_bytes(buf: &NDDataBuffer) -> Vec<u8> {
        match buf.view() {
            NDDataView::I8(v) => v.iter().map(|&x| x as u8).collect(),
            NDDataView::U8(v) => v.to_vec(),
            NDDataView::I16(v) => v.iter().flat_map(|&x| x.to_le_bytes()).collect(),
            NDDataView::U16(v) => v.iter().flat_map(|&x| x.to_le_bytes()).collect(),
            NDDataView::I32(v) => v.iter().flat_map(|&x| x.to_le_bytes()).collect(),
            NDDataView::U32(v) => v.iter().flat_map(|&x| x.to_le_bytes()).collect(),
            NDDataView::I64(v) => v.iter().flat_map(|&x| x.to_le_bytes()).collect(),
            NDDataView::U64(v) => v.iter().flat_map(|&x| x.to_le_bytes()).collect(),
            NDDataView::F32(v) => v.iter().flat_map(|&x| x.to_le_bytes()).collect(),
            NDDataView::F64(v) => v.iter().flat_map(|&x| x.to_le_bytes()).collect(),
        }
    }

    /// A one-frame band whose array bytes are the stored words gives the
    /// array's own bytes; a deeper band, a widened element and a big-endian
    /// host stage the frame.
    #[test]
    fn a_band_stages_only_a_frame_not_stored_as_is() {
        let data = NDDataBuffer::from_vec::<u16>((0..16).collect());
        let own = data.as_u8_slice().as_ptr();
        let band = |stored| FrameBand {
            bytes: Vec::new(),
            frames: 0,
            elements: 16,
            stored,
        };

        let mut whole = band(2);
        assert_eq!(whole.one(&data).unwrap().as_ptr(), own);
        assert_eq!(whole.add(&data, 1).unwrap().unwrap().as_ptr(), own);
        assert_eq!(whole.bytes.capacity(), 0, "nothing staged");

        let mut deep = band(2);
        assert!(deep.add(&data, 2).unwrap().is_none());
        let both = deep.add(&data, 2).unwrap().unwrap();
        assert_eq!(both.len(), 64);
        assert_ne!(both.as_ptr(), own);
        assert!(deep.rest().is_none(), "a full band is handed out once");
        assert!(deep.add(&data, 2).unwrap().is_none());
        assert_eq!(deep.rest().unwrap().len(), 32, "the next band starts empty");
        assert!(deep.rest().is_none());

        let mut wide = band(4);
        let widened = wide.one(&data).unwrap();
        assert_eq!(
            widened,
            widen_le(nd_buffer_to_le_bytes(&data), NDDataType::UInt16, 4)
        );
        assert!(
            wide.rest().is_none(),
            "a one-frame band leaves nothing pending"
        );

        assert!(stored_as_is(2, 2, true));
        assert!(!stored_as_is(2, 2, false), "a big-endian host swaps");
        assert!(!stored_as_is(2, 4, true));
    }

    #[test]
    fn test_extend_le_appends_the_widened_le_words() {
        let buffers = [
            NDDataBuffer::from_vec::<i8>(vec![-1, 0, i8::MIN, i8::MAX]),
            NDDataBuffer::from_vec::<u8>(vec![0xFF, 0, 0x80, 1]),
            NDDataBuffer::from_vec::<i16>(vec![-3, 1, i16::MIN, i16::MAX]),
            NDDataBuffer::from_vec::<u16>(vec![0xFFFF, 1, 0x8000, 0]),
            NDDataBuffer::from_vec::<i32>(vec![-3, 1, i32::MIN, i32::MAX]),
            NDDataBuffer::from_vec::<u32>(vec![u32::MAX, 1, 0x8000_0000, 0]),
            NDDataBuffer::from_vec::<i64>(vec![-3, 1, i64::MIN, i64::MAX]),
            NDDataBuffer::from_vec::<u64>(vec![u64::MAX, 1, 1 << 63, 0]),
            NDDataBuffer::from_vec::<f32>(vec![-1.5, 0.0, f32::MIN, f32::NAN]),
            NDDataBuffer::from_vec::<f64>(vec![-1.5, 0.0, f64::MAX, f64::INFINITY]),
        ];
        for buf in &buffers {
            let data_type = buf.data_type();
            for stored in data_type.element_size()..=8 {
                let mut out = vec![0xAA];
                extend_le(buf, buf.len(), stored, &mut out);
                let mut want = vec![0xAA];
                want.extend(widen_le(nd_buffer_to_le_bytes(buf), data_type, stored));
                assert_eq!(out, want, "{data_type:?} stored in {stored}");
            }
        }
    }

    /// NDPluginDriver's FilePath refusal fails the write under this
    /// plugin's errorMessage.
    #[test]
    fn a_refused_file_path_write_fails() {
        let (message, function, value) =
            crate::test_util::refused_file_path_write("HDF5_PATH", Hdf5FileProcessor::new());
        assert_eq!(
            message,
            format!("NDFileHDF5:writeOctet: status=3, function={function}, value={value}")
        );
    }
    use crate::test_util::opened;
    use ad_core_rs::ndarray::{NDDataViewMut, NDDimension};
    use ad_core_rs::plugin::file_base::NDFileMode;

    /// C names the HDF5 library it links (NDFileHDF5.cpp:2388-2392,
    /// `"NDFileHDF5 ver%d.%d.%d"` from `H5get_libversion`); here that library
    /// is rust-hdf5, at the version the workspace lock resolves.
    #[test]
    fn plugin_type_names_the_linked_hdf5_library() {
        let lock =
            std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../Cargo.lock"))
                .expect("workspace Cargo.lock");
        let linked = lock
            .split("[[package]]")
            .find(|p| p.contains("name = \"rust-hdf5\""))
            .and_then(|p| p.lines().find_map(|l| l.strip_prefix("version = \"")))
            .and_then(|v| v.strip_suffix('"'))
            .expect("rust-hdf5 in Cargo.lock");
        assert_eq!(
            Hdf5FileProcessor::new().plugin_type(),
            format!("NDFileHDF5 ver{linked}")
        );
    }
    use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
    use rust_hdf5::format::messages::filter::FILTER_LZ4;
    use std::sync::atomic::{AtomicU32, Ordering};

    static TEST_COUNTER: AtomicU32 = AtomicU32::new(0);

    #[test]
    fn test_register_params_seeds_the_c_constructor_values() {
        // Every value NDFileHDF5.cpp:2321-2384 sets, written out from the C.
        use asyn_rs::port::InterfaceMask;
        use asyn_rs::port::{PortDriverBase, PortFlags};
        let mut base = PortDriverBase::new(
            "H5INIT",
            1,
            PortFlags::default(),
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        );
        let _nd = ad_core_rs::params::ndarray_driver::NDArrayDriverParams::create(&mut base);
        let mut proc = Hdf5FileProcessor::new();
        proc.register_params(&mut base).unwrap();
        let idx = |name: &str| base.find_param(name).unwrap();
        let int = |name: &str| base.get_int32_param(idx(name), 0).unwrap();
        let float = |name: &str| base.get_float64_param(idx(name), 0).unwrap();
        let string = |name: &str| {
            String::from_utf8(base.get_string_param(idx(name), 0).unwrap().to_vec()).unwrap()
        };
        let ints = [
            ("HDF5_chunkSizeAuto", 1),
            ("HDF5_nRowChunks", 0),
            ("HDF5_nColChunks", 0),
            ("HDF5_chunkSize2", 0),
            ("HDF5_chunkSize3", 0),
            ("HDF5_chunkSize4", 0),
            ("HDF5_chunkSize5", 0),
            ("HDF5_chunkSize6", 0),
            ("HDF5_chunkSize7", 0),
            ("HDF5_chunkSize8", 0),
            ("HDF5_chunkSize9", 0),
            ("HDF5_nFramesChunks", 0),
            ("HDF5_NDAttributeChunk", 0),
            ("HDF5_chunkBoundaryAlign", 0),
            ("HDF5_chunkBoundaryThreshold", 65536),
            ("HDF5_nExtraDims", 0),
            ("HDF5_extraDimOffsetX", 0),
            ("HDF5_extraDimOffsetY", 0),
            ("HDF5_storeAttributes", 1),
            ("HDF5_storePerformance", 1),
            ("HDF5_flushNthFrame", 0),
            ("HDF5_compressionType", 0),
            ("HDF5_nbitsPrecision", 8),
            ("HDF5_nbitsOffset", 0),
            ("HDF5_szipNumPixels", 16),
            ("HDF5_zCompressLevel", 6),
            ("HDF5_bloscShuffleType", 1),
            ("HDF5_bloscCompressor", 0),
            ("HDF5_bloscCompressLevel", 5),
            ("HDF5_zstdLevel", 3),
            ("HDF5_dimAttDatasets", 0),
            ("HDF5_jpegQuality", 90),
            ("HDF5_layoutValid", 1),
            ("HDF5_posRunning", 0),
            ("HDF5_SWMRFlushNow", 0),
            ("HDF5_SWMRCbCounter", 0),
            ("HDF5_SWMRMode", 0),
            ("HDF5_SWMRRunning", 0),
            ("HDF5_SWMRSupported", 1),
        ];
        for (name, v) in ints {
            assert_eq!(int(name), v, "{name}");
        }
        for name in ["HDF5_totalRuntime", "HDF5_totalIoSpeed", "HDF5_fillValue"] {
            assert_eq!(float(name), 0.0, "{name}");
        }
        assert_eq!(string("HDF5_layoutErrorMsg"), "");
        assert_eq!(string("HDF5_layoutFilename"), "");
        let dims = ["N", "X", "Y", "3", "4", "5", "6", "7", "8", "9"];
        for (i, d) in dims.iter().enumerate() {
            assert_eq!(int(&format!("HDF5_extraDimSize{d}")), 1, "size {d}");
            assert_eq!(int(&format!("HDF5_extraDimChunk{d}")), 0, "chunk {d}");
            assert_eq!(
                string(&format!("HDF5_extraDimName{d}")),
                format!("scan dimension {i}")
            );
            assert_eq!(string(&format!("HDF5_posNameDim{d}")), "");
            assert_eq!(string(&format!("HDF5_posIndexDim{d}")), "");
        }
    }

    fn temp_path(prefix: &str) -> PathBuf {
        let n = TEST_COUNTER.fetch_add(1, Ordering::Relaxed);
        std::env::temp_dir().join(format!(
            "adcore_test_{}_{}_{}.h5",
            std::process::id(),
            prefix,
            n
        ))
    }

    /// C `openFile` refuses NDFileModeRead (NDFileHDF5.cpp:192), so ReadFile
    /// fails at the open.
    #[test]
    fn read_file_is_refused_at_the_open() {
        let path = temp_path("hdf5_read_refused");
        let mut writer = Hdf5Writer::new();
        let arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();
        let mut proc = Hdf5FileProcessor::new();
        let (out, _base) = crate::test_util::read_file(&mut proc, &path);
        assert_eq!(
            out.trace,
            crate::test_util::read_refused_lines(&path, &_base)
        );
        assert_eq!(out.publish, ad_core_rs::plugin::runtime::Published::Nothing);
        // C also drops Capture and WriteFile (NDFileHDF5.cpp:192-196).
        let posted = |name: &str| {
            let reason = _base.find_param(name).unwrap();
            out.side.iter().rev().find_map(|s| match s {
                ad_core_rs::plugin::runtime::SideParam::Int32 {
                    reason: r, value, ..
                } if *r == reason => Some(*value),
                _ => None,
            })
        };
        assert_eq!(
            (posted("CAPTURE"), posted("WRITE_FILE")),
            (Some(0), Some(0))
        );
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_write_single_frame() {
        let path = temp_path("hdf5_single");
        let mut writer = Hdf5Writer::new();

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

        // A Single file is the frame alone.
        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(ds.shape().unwrap(), vec![4, 4]);
        let data: Vec<u8> = ds.read_raw().unwrap();
        assert_eq!(data[0], 0);
        assert_eq!(data[15], 15);
        drop(h5);
        std::fs::remove_file(&path).ok();
    }

    fn hdf5_port() -> (Hdf5FileProcessor, asyn_rs::port::PortDriverBase) {
        let mut proc = Hdf5FileProcessor::new();
        let mut base = asyn_rs::port::PortDriverBase::new(
            "HDF5V",
            1,
            Default::default(),
            asyn_rs::port::InterfaceMask::NONE,
            asyn_rs::port::InterfaceMask::NONE,
        );
        ad_core_rs::params::ndarray_driver::NDArrayDriverParams::create(&mut base).unwrap();
        proc.register_params(&mut base).unwrap();
        (proc, base)
    }

    fn idx(base: &asyn_rs::port::PortDriverBase, name: &str) -> usize {
        base.find_param(name).unwrap()
    }

    fn posted(w: &Hdf5Writer) -> Vec<OpenPost> {
        let queued = w.open_posts.lock();
        queued.posts.iter().map(|(_, post)| *post).collect()
    }

    /// `load_layout` over the settings an open reads.
    fn load_layout_at_open(w: &mut Hdf5Writer) -> ADResult<()> {
        let _claim = w.claim();
        w.load_layout()
    }

    /// The template's PINI outputs read their param back at init and write
    /// it again, so every seeded default they carry must pass its own write
    /// rule (C seeds extraDimSize = 1; a 0 here is refused at boot).
    #[test]
    fn every_pini_output_accepts_its_seeded_default() {
        let (proc, mut base) = hdf5_port();
        let template = include_str!("../../ad-core-rs/db/NDFileHDF5.template");
        let mut refused = Vec::new();
        for record in template.split("\nrecord(").skip(1) {
            let is_output = ["bo,", "mbbo,", "longout,"]
                .iter()
                .any(|t| record.starts_with(t));
            if !is_output || !record.contains(r#"field(PINI, "YES")"#) {
                continue;
            }
            let Some(name) = record
                .lines()
                .find(|l| l.contains("field(OUT"))
                .and_then(|l| l.rsplit(')').nth(1))
                .map(|n| n.trim_end_matches('"'))
            else {
                continue;
            };
            let idx = idx(&base, name);
            let value = base.get_int32_param(idx, 0).unwrap();
            let verdict = proc
                .validate_int32(
                    idx,
                    0,
                    value,
                    WriteVerdict::Accept(value),
                    &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
                )
                .verdict;
            if verdict != WriteVerdict::Accept(value) {
                refused.push(format!("{name}={value}"));
            }
        }
        assert!(refused.is_empty(), "refused: {refused:?}");
    }

    #[test]
    fn writes_are_refused_and_reverted_as_c_write_int32_does() {
        let (proc, mut base) = hdf5_port();
        let (zlevel, chunks) = (
            idx(&base, "HDF5_zCompressLevel"),
            idx(&base, "HDF5_nFramesChunks"),
        );
        base.set_int32_param(zlevel, 0, 6).unwrap();
        base.set_int32_param(chunks, 0, 4).unwrap();
        let mut v = |name: &str, value| {
            let mut port = ad_core_rs::plugin::runtime::WritePort::new(&mut base);
            let r = idx(&port, name);
            proc.validate_int32(r, 0, value, WriteVerdict::Accept(value), &mut port)
                .verdict
        };
        let refused = |keep| WriteVerdict::Refuse {
            keep,
            message: String::new(),
        };

        assert_eq!(v("HDF5_zCompressLevel", 9), WriteVerdict::Accept(9));
        assert_eq!(v("HDF5_zCompressLevel", 10), refused(6));
        assert_eq!(v("HDF5_szipNumPixels", 33), refused(16));
        assert_eq!(v("HDF5_nExtraDims", 9), WriteVerdict::Accept(9));
        assert_eq!(v("HDF5_nExtraDims", 10), refused(0));
        assert_eq!(v("HDF5_compressionType", 10), WriteVerdict::Accept(10));
        assert_eq!(v("HDF5_compressionType", 11), refused(0));
        assert_eq!(v("HDF5_zstdLevel", 22), WriteVerdict::Accept(22));
        assert_eq!(v("HDF5_zstdLevel", 23), refused(3));
        assert_eq!(v("HDF5_zstdLevel", -1), refused(3));
        assert_eq!(v("HDF5_flushNthFrame", 3), refused(0));
        assert_eq!(v("HDF5_flushNthFrame", 4), WriteVerdict::Accept(4));
        assert_eq!(v("HDF5_extraDimSizeX", 0), refused(1));
        assert_eq!(v("HDF5_chunkSize3", -1), refused(0));
        assert_eq!(v("NUM_CAPTURE", -1), refused(0));
        assert_eq!(v("HDF5_SWMRSupported", 0), refused(1));
        assert_eq!(v("HDF5_SWMRFlushNow", 1), refused(0));

        // An open file freezes the layout settings.
        let path = temp_path("hdf5_open_freezes");
        {
            let mut c = proc.ctrl.lock();
            let c = &mut *c;
            c.file_base.file_path = format!("{}/", path.parent().unwrap().display()).into();
            c.file_base.file_name = path.file_name().unwrap().as_encoded_bytes().to_vec();
            c.file_base.file_template = "%s%s".into();
            c.file_base.set_mode(NDFileMode::Stream);
            let arr = NDArray::new(
                vec![NDDimension::new(4), NDDimension::new(4)],
                NDDataType::UInt8,
            );
            c.file_base
                .open_stream(&mut *c.writer.lock(), &arr)
                .unwrap();
        }
        assert_eq!(v("HDF5_zCompressLevel", 3), refused(6));
        assert_eq!(v("HDF5_zstdLevel", 5), refused(3));
        assert_eq!(v("HDF5_nFramesChunks", 8), refused(4));
        assert_eq!(v("HDF5_storeAttributes", 0), refused(1));
        assert_eq!(v("HDF5_SWMRFlushNow", 1), WriteVerdict::Accept(1));
        assert_eq!(v("HDF5_flushNthFrame", 4), WriteVerdict::Accept(4));
        {
            let mut c = proc.ctrl.lock();
            let c = &mut *c;
            let arr = NDArray::new(
                vec![NDDimension::new(4), NDDimension::new(4)],
                NDDataType::UInt8,
            );
            c.file_base
                .process_array(Arc::new(arr), &mut *c.writer.lock())
                .unwrap();
            c.file_base.close_stream(&mut *c.writer.lock()).unwrap();
        }
        std::fs::remove_file(&path).ok();
    }

    /// C `configureCompression` writes the codec it takes from a
    /// pre-compressed frame into the params (NDFileHDF5.cpp:3319-3337), so
    /// the readbacks show it and the next file is built with it.
    #[test]
    fn a_frame_codec_override_is_posted_and_kept() {
        let (proc, mut base) = hdf5_port();
        let dir = std::env::temp_dir().join(format!("h5override_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let octet = |name: &str, v: &str| {
            proc.validate_octet(
                idx(&base, name),
                0,
                v.as_bytes(),
                WriteVerdict::Accept(v.into()),
                &base,
            )
        };
        octet("FILE_PATH", &format!("{}/", dir.display()));
        octet("FILE_NAME", "o");
        octet("FILE_TEMPLATE", "%s%s_%d.h5");
        let names = [
            "HDF5_compressionType",
            "HDF5_zCompressLevel",
            "HDF5_bloscCompressLevel",
            "HDF5_bloscShuffleType",
            "HDF5_bloscCompressor",
        ]
        .map(|n| (n, idx(&base, n)));
        let mut int = |name: &str, v: i32| {
            let mut port = ad_core_rs::plugin::runtime::WritePort::new(&mut base);
            let reason = idx(&port, name);
            proc.validate_int32(reason, 0, v, WriteVerdict::Accept(v), &mut port)
        };
        int("WRITE_MODE", 0);
        int("AUTO_SAVE", 1);
        int("AUTO_INCREMENT", 1);
        let r = |name: &str| names.iter().find(|(n, _)| *n == name).unwrap().1;
        let posted = |updates: &[ParamUpdate], name| {
            updates.iter().rev().find_map(|u| match u {
                ParamUpdate::Int32 { reason, value, .. } if *reason == r(name) => Some(*value),
                _ => None,
            })
        };

        let zlib = crate::codec::compress_zlib(&ramp_u16(4, 5), 4).unwrap();
        let out = proc.process_array(&Arc::new(zlib), &NDArrayPool::new(0));
        assert_eq!(posted(&out.param_updates, "HDF5_compressionType"), Some(3));
        assert_eq!(posted(&out.param_updates, "HDF5_zCompressLevel"), Some(4));
        assert_eq!(
            proc.settings
                .get(|s| (s.compression_type, s.z_compress_level)),
            (3, 4),
            "the next file is built with the frame's codec"
        );

        let cfg = crate::codec::BloscConfig {
            compressor: 1,
            clevel: 7,
            shuffle: 2,
            num_threads: 1,
        };
        let blosc = crate::codec::compress_blosc(&ramp_u16(4, 5), &cfg).unwrap();
        proc.ctrl.lock().latest_array = Some(Arc::new(blosc));
        let out = int("WRITE_FILE", 1);
        let side = |name| {
            out.side.iter().rev().find_map(|p| match p {
                ad_core_rs::plugin::runtime::SideParam::Int32 { reason, value, .. }
                    if *reason == r(name) =>
                {
                    Some(*value)
                }
                _ => None,
            })
        };
        assert_eq!(side("HDF5_compressionType"), Some(4));
        assert_eq!(side("HDF5_bloscCompressLevel"), Some(7));
        assert_eq!(side("HDF5_bloscShuffleType"), Some(2));
        assert_eq!(side("HDF5_bloscCompressor"), Some(1));

        // C prints the JPEG gate line in openFile, before the refusal.
        let src = NDArray::with_data(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataBuffer::from_vec::<u8>(vec![7; 64]),
        );
        let jpeg = crate::codec::compress_jpeg(&src, 90).unwrap();
        let jpeg = with_color_mode(jpeg, NDColorMode::RGB1);
        let out = proc.process_array(&Arc::new(jpeg), &NDArrayPool::new(0));
        assert_eq!(
            out.trace.first().map(|(_, l)| l.as_str()),
            Some("JPEG compression only supports 2-D mono and 3-D RGB1 modes\n")
        );
        std::fs::remove_dir_all(&dir).ok();
    }

    /// C `openFile` zeroes SWMRCbCounter before it refuses anything
    /// (NDFileHDF5.cpp:185), so after a SWMR run both a plain file and a
    /// ReadFile read 0; the C oracle reads 8, then 0.
    #[test]
    fn every_open_posts_the_swmr_counter_reset() {
        let (proc, mut base) = hdf5_port();
        let dir = std::env::temp_dir().join(format!("h5cbreset_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        for (name, v) in [
            ("FILE_PATH", format!("{}/", dir.display())),
            ("FILE_NAME", "o".to_owned()),
            ("FILE_TEMPLATE", "%s%s.h5".to_owned()),
        ] {
            proc.validate_octet(
                idx(&base, name),
                0,
                v.as_bytes(),
                WriteVerdict::Accept(v.clone().into_bytes()),
                &base,
            );
        }
        let counter = idx(&base, "HDF5_SWMRCbCounter");
        let mut int = |name: &str, v: i32| {
            let mut port = ad_core_rs::plugin::runtime::WritePort::new(&mut base);
            let reason = idx(&port, name);
            proc.validate_int32(reason, 0, v, WriteVerdict::Accept(v), &mut port)
        };
        int("WRITE_MODE", 0);
        int("AUTO_SAVE", 1);
        proc.ctrl.lock().writer.lock().swmr_cb_counter = 8;
        let out = proc.process_array(&Arc::new(ramp_u16(4, 5)), &NDArrayPool::new(0));
        let posted = out.param_updates.iter().rev().find_map(|u| match u {
            ParamUpdate::Int32 { reason, value, .. } if *reason == counter => Some(*value),
            _ => None,
        });
        assert_eq!(posted, Some(0), "plain file");

        proc.ctrl.lock().writer.lock().swmr_cb_counter = 8;
        let out = int("READ_FILE", 1);
        let posted = out.side.iter().rev().find_map(|s| match s {
            ad_core_rs::plugin::runtime::SideParam::Int32 { reason, value, .. }
                if *reason == counter =>
            {
                Some(*value)
            }
            _ => None,
        });
        assert_eq!(posted, Some(0), "ReadFile");
        assert_eq!(proc.ctrl.lock().writer.lock().swmr_cb_counter, 0);
        std::fs::remove_dir_all(&dir).ok();
    }

    /// C `openFile` runs `verifyLayoutXMLFile` on every open, a read
    /// included, before it returns (NDFileHDF5.cpp:213-217): the C oracle
    /// posts LayoutValid and LayoutErrorMsg and prints the verify line ahead
    /// of the base step's, and a refused layout leaves no file.
    #[test]
    fn every_open_verifies_the_layout_first() {
        const LAYOUT: &str = r#"<?xml version="1.0"?><hdf5_layout><group name="e"><dataset name="d" source="detector" det_default="true"/></group></hdf5_layout>"#;
        const OPEN: &str =
            "NDFileHDF5::verifyLayoutXMLFile XML description file could not be opened.\n";
        const PARSE: &str = "NDFileHDF5::verifyLayoutXMLFile XML description file parser error.\n";
        let (proc, mut base) = hdf5_port();
        let dir = std::env::temp_dir().join(format!("h5verify_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let lay = dir.join("lay.xml");
        std::fs::write(&lay, LAYOUT).unwrap();
        let (valid, msg) = (
            idx(&base, "HDF5_layoutValid"),
            idx(&base, "HDF5_layoutErrorMsg"),
        );
        let sides = |side: &[ad_core_rs::plugin::runtime::SideParam]| {
            use ad_core_rs::plugin::runtime::SideParam;
            let v = side.iter().rev().find_map(|s| match s {
                SideParam::Int32 { reason, value, .. } if *reason == valid => Some(*value),
                _ => None,
            });
            let m = side.iter().rev().find_map(|s| match s {
                SideParam::Octet { reason, value, .. } if *reason == msg => {
                    Some(String::from_utf8(value.clone()).unwrap())
                }
                _ => None,
            });
            (v, m)
        };
        let updates = |u: &[ParamUpdate]| {
            let v = u.iter().rev().find_map(|p| match p {
                ParamUpdate::Int32 { reason, value, .. } if *reason == valid => Some(*value),
                _ => None,
            });
            let m = u.iter().rev().find_map(|p| match p {
                ParamUpdate::Octet { reason, value, .. } if *reason == msg => {
                    Some(String::from_utf8(value.clone()).unwrap())
                }
                _ => None,
            });
            (v, m)
        };
        let octet = |base: &asyn_rs::port::PortDriverBase, name: &str, v: &str| {
            proc.validate_octet(
                idx(base, name),
                0,
                v.as_bytes(),
                WriteVerdict::Accept(v.into()),
                base,
            )
        };
        octet(&base, "FILE_PATH", &format!("{}/", dir.display()));
        octet(&base, "FILE_TEMPLATE", "%s%s.h5");
        let out = octet(&base, "HDF5_layoutFilename", lay.to_str().unwrap());
        assert_eq!(sides(&out.side), (Some(1), Some(String::new())), "C0");
        let int = |base: &mut asyn_rs::port::PortDriverBase, name: &str, v: i32| {
            let mut port = ad_core_rs::plugin::runtime::WritePort::new(base);
            let reason = idx(&port, name);
            proc.validate_int32(reason, 0, v, WriteVerdict::Accept(v), &mut port)
        };
        int(&mut base, "WRITE_MODE", 0);
        int(&mut base, "AUTO_SAVE", 1);
        let read_line = |n: &str| {
            format!(
                "NDPluginFile::readFileBase Error opening file {}, status=3\n",
                dir.join(n).display()
            )
        };
        let open_line = |n: &str| {
            format!(
                "NDPluginFile::openFileBase Error opening file {}, status=3\n",
                dir.join(n).display()
            )
        };
        let lines =
            |t: &[(TraceMask, String)]| t.iter().map(|(_, l)| l.clone()).collect::<Vec<_>>();
        // NDPluginFile.cpp:867, for the status a failed ReadFile leaves.
        let refused = format!(
            "NDPluginFile::writeInt32 error, status=3 function={}, value=1\n",
            idx(&base, "READ_FILE")
        );
        let name = |base: &asyn_rs::port::PortDriverBase, n: &str| {
            octet(base, "FILE_NAME", n);
        };

        name(&base, "r");
        std::fs::remove_file(&lay).unwrap();
        let out = int(&mut base, "READ_FILE", 1);
        assert_eq!(
            lines(&out.trace),
            [OPEN.to_owned(), read_line("r.h5"), refused.clone()],
            "C1"
        );
        let cannot = Some("XML description file cannot be opened".to_owned());
        assert_eq!(sides(&out.side), (Some(0), cannot.clone()), "C1");

        std::fs::write(&lay, LAYOUT).unwrap();
        let out = int(&mut base, "READ_FILE", 1);
        assert_eq!(
            lines(&out.trace),
            [read_line("r.h5"), refused.clone()],
            "C2"
        );
        assert_eq!(sides(&out.side), (Some(1), Some(String::new())), "C2");

        std::fs::remove_file(&lay).unwrap();
        name(&base, "nolay");
        let out = proc.process_array(&Arc::new(ramp_u16(4, 5)), &NDArrayPool::new(0));
        assert_eq!(
            lines(&out.trace),
            [OPEN.to_owned(), open_line("nolay.h5")],
            "C3"
        );
        assert_eq!(updates(&out.param_updates), (Some(0), cannot), "C3");
        assert!(!dir.join("nolay.h5").exists(), "C3 leaves no file");

        std::fs::write(&lay, "<hdf5_layout><group").unwrap();
        let out = int(&mut base, "READ_FILE", 1);
        assert_eq!(
            lines(&out.trace),
            [PARSE.to_owned(), read_line("nolay.h5"), refused.clone()],
            "C4"
        );
        let parser = Some("XML description file parser error".to_owned());
        assert_eq!(sides(&out.side), (Some(0), parser.clone()), "C4");

        name(&base, "badlay");
        let out = proc.process_array(&Arc::new(ramp_u16(4, 5)), &NDArrayPool::new(0));
        assert_eq!(
            lines(&out.trace),
            [PARSE.to_owned(), open_line("badlay.h5")],
            "C5"
        );
        assert_eq!(updates(&out.param_updates), (Some(0), parser), "C5");
        assert!(!dir.join("badlay.h5").exists(), "C5 leaves no file");

        octet(&base, "HDF5_layoutFilename", "");
        let out = int(&mut base, "READ_FILE", 1);
        assert_eq!(lines(&out.trace), [read_line("badlay.h5"), refused], "C8");
        let default = Some("Default layout selected".to_owned());
        assert_eq!(sides(&out.side), (Some(1), default), "C8");
        std::fs::remove_dir_all(&dir).ok();
    }

    /// C `createAttributeDataset` writes the host's name on the default
    /// NDAttribute group, under StoreAttr only (NDFileHDF5.cpp:2768-2772,
    /// :296); the C oracle file carries `@hostname` there.
    #[test]
    fn the_default_ndattr_group_carries_the_hostname() {
        let host = epics_base_rs::runtime::env::hostname().unwrap();
        let host = String::from_utf8(host).unwrap();
        for (swmr, store) in [(false, true), (true, true), (false, false), (true, false)] {
            let path = temp_path("hdf5_hostname");
            let mut writer = Hdf5Writer::new();
            writer.set_swmr_mode(swmr);
            writer.set_store_attributes(store);
            writer.set_num_capture(0);
            let arr = Arc::new(ramp_u16(4, 5));
            writer
                .open_file(&path, opened(NDFileMode::Stream), &arr)
                .unwrap();
            writer.write_file(&arr).unwrap();
            writer.close_file().unwrap();
            let h5 = H5File::open(&path).unwrap();
            let group = h5
                .root_group()
                .group("entry")
                .and_then(|g| g.group("instrument"))
                .and_then(|g| g.group("NDAttributes"))
                .unwrap();
            let got = group.attr_string("hostname").ok();
            assert_eq!(
                got,
                store.then(|| host.clone()),
                "swmr {swmr} store {store}"
            );
            std::fs::remove_file(&path).ok();
        }
    }

    /// H5Acreate2 refuses a name its object already has, so C keeps the first
    /// value written: a layout @hostname over gethostname's (createTree runs
    /// before createAttributeDataset), gethostname's over a layout ndattribute
    /// one (storeOnOpenAttributes runs after), a layout @NDAttrName over the
    /// descriptor and the descriptor @NDAttrSource over a layout ndattribute
    /// one (NDFileHDF5.cpp:2768-2823). The C oracle files carry each first
    /// value.
    #[test]
    fn an_attribute_keeps_the_first_value_created_under_its_name() {
        let host = String::from_utf8(epics_base_rs::runtime::env::hostname().unwrap()).unwrap();
        for swmr in [false, true] {
            for (hostname_attr, want) in [
                (
                    r#"source="constant" value="LAYOUT" type="string""#,
                    "LAYOUT",
                ),
                (
                    r#"source="ndattribute" ndattribute="AcqT" when="OnFileOpen""#,
                    host.as_str(),
                ),
            ] {
                let path = temp_path("hdf5_first_create");
                let mut writer = Hdf5Writer::new();
                writer.set_swmr_mode(swmr);
                writer.set_layout_filename(&format!(
                    r#"<?xml version="1.0"?><hdf5_layout><group name="entry">
                      <dataset name="data" source="detector" det_default="true"/>
                      <dataset name="acq" source="ndattribute" ndattribute="AcqT">
                        <attribute name="NDAttrName" source="constant" value="mine" type="string"/>
                        <attribute name="NDAttrSource" source="ndattribute" ndattribute="AcqT" when="OnFileOpen"/>
                      </dataset>
                      <group name="NDAttributes" ndattr_default="true">
                        <attribute name="hostname" {hostname_attr}/>
                      </group>
                    </group></hdf5_layout>"#
                ));
                let mut arr = NDArray::new(
                    vec![NDDimension::new(4), NDDimension::new(4)],
                    NDDataType::UInt8,
                );
                arr.attributes.add(NDAttribute::new_static(
                    "AcqT",
                    "Acquire time",
                    NDAttrSource::Param {
                        port_name: "SIM1".into(),
                        param_name: "ACQ_TIME".into(),
                    },
                    NDAttrValue::Float64(0.25),
                ));
                writer
                    .open_file(&path, NDFileOpenMode::WRITE, &arr)
                    .unwrap();
                writer.write_file(&Arc::new(arr)).unwrap();
                writer.close_file().unwrap();

                let h5 = H5File::open(&path).unwrap();
                let ndattrs = h5
                    .root_group()
                    .group("entry")
                    .and_then(|g| g.group("NDAttributes"))
                    .unwrap();
                let got = ndattrs.attr_string("hostname");
                assert_eq!(got.ok().as_deref(), Some(want), "swmr={swmr}");
                if !swmr {
                    let acq = h5.dataset("entry/acq").unwrap();
                    let s = |n: &str| acq.attr(n).and_then(|a| a.read_string()).ok();
                    assert_eq!(s("NDAttrName").as_deref(), Some("mine"));
                    assert_eq!(s("NDAttrSource").as_deref(), Some("ACQ_TIME"));
                }
                std::fs::remove_file(&path).ok();
            }
        }
    }

    /// Every attribute message named `name` in the file at `path`, decoded
    /// from the raw bytes: rust-hdf5 reads a group attribute's value but not
    /// its datatype.
    fn attr_messages(
        path: &Path,
        name: &str,
    ) -> Vec<rust_hdf5::format::messages::attribute::AttributeMessage> {
        use rust_hdf5::format::FormatContext;
        use rust_hdf5::format::messages::attribute::AttributeMessage;
        let bytes = std::fs::read(path).unwrap();
        let key = [name.as_bytes(), b"\0"].concat();
        let ctx = FormatContext::default_v3();
        let mut out = Vec::new();
        for (at, _) in bytes
            .windows(key.len())
            .enumerate()
            .filter(|(_, w)| *w == key)
        {
            // The name follows an 8-byte (version 1/2) or 9-byte (version 3) header.
            let found = [8, 9].into_iter().find_map(|header| {
                let (m, _) =
                    AttributeMessage::decode(&bytes[at.checked_sub(header)?..], &ctx).ok()?;
                (m.name == name).then_some(m)
            });
            out.extend(found);
        }
        out
    }

    /// C writes every string attribute as `H5T_C_S1` sized strlen+1,
    /// NULLTERM, ASCII — writeStringAttribute (NDFileHDF5.cpp:3021-3043) for
    /// the hostname and NDAttr* descriptors, writeH5attrStr (:1074-1100) for
    /// layout constants and string NDAttributes, an empty one included. The C
    /// oracle file carries each as `S<len+1> pad=0 cset=0`.
    #[test]
    fn string_attributes_are_c_s1_nullterm_ascii() {
        let host = String::from_utf8(epics_base_rs::runtime::env::hostname().unwrap()).unwrap();
        let want = |text: &str| {
            (
                c_s1_nullterm(text.len() + 1),
                [text.as_bytes(), b"\0"].concat(),
            )
        };
        for swmr in [false, true] {
            let path = temp_path("hdf5_c_s1_attrs");
            let mut writer = Hdf5Writer::new();
            writer.set_swmr_mode(swmr);
            writer.set_layout_filename(
                r#"<?xml version="1.0"?><hdf5_layout><group name="entry">
                  <attribute name="sgrp" source="constant" value="NXentry" type="string"/>
                  <attribute name="sempty" source="constant" value="" type="string"/>
                  <dataset name="data" source="detector" det_default="true">
                    <attribute name="sdet" source="constant" value="counts" type="string"/>
                    <attribute name="sdyn" source="ndattribute" ndattribute="Man" when="OnFileOpen"/>
                  </dataset>
                  <group name="NDAttributes" ndattr_default="true">
                    <attribute name="sgnd" source="ndattribute" ndattribute="Man" when="OnFileOpen"/>
                  </group>
                </group></hdf5_layout>"#,
            );
            let mut arr = NDArray::new(
                vec![NDDimension::new(4), NDDimension::new(4)],
                NDDataType::UInt8,
            );
            arr.attributes.add(NDAttribute::new_static(
                "Man",
                "Maker",
                NDAttrSource::Param {
                    port_name: "SIM1".into(),
                    param_name: "MANUFACTURER".into(),
                },
                NDAttrValue::String("Simulated detector".into()),
            ));
            writer
                .open_file(&path, NDFileOpenMode::WRITE, &arr)
                .unwrap();
            writer.write_file(&Arc::new(arr)).unwrap();
            writer.close_file().unwrap();

            let mut names = vec![
                ("sgrp", "NXentry"),
                ("sempty", ""),
                ("sdet", "counts"),
                ("sdyn", "Simulated detector"),
                ("sgnd", "Simulated detector"),
                ("hostname", host.as_str()),
            ];
            if !swmr {
                names.extend([
                    ("NDAttrDescription", "Maker"),
                    ("NDAttrSource", "MANUFACTURER"),
                ]);
            }
            for (name, text) in names {
                let got: Vec<_> = attr_messages(&path, name)
                    .into_iter()
                    .map(|m| (m.datatype, m.data))
                    .collect();
                assert!(got.contains(&want(text)), "swmr={swmr} @{name}: {got:?}");
                for (datatype, bytes) in &got {
                    let size = bytes.len();
                    assert_eq!(*datatype, c_s1_nullterm(size), "swmr={swmr} @{name}");
                }
            }
            std::fs::remove_file(&path).ok();
        }
    }

    /// C `openFile` starts SWMR whatever the write mode (NDFileHDF5.cpp:323).
    #[test]
    fn swmr_mode_opens_swmr_in_every_write_mode() {
        for mode in [NDFileMode::Single, NDFileMode::Capture, NDFileMode::Stream] {
            let path = temp_path("hdf5_swmr_every_mode");
            let mut writer = Hdf5Writer::new();
            writer.set_swmr_mode(true);
            writer.set_num_capture(0);
            let arr = Arc::new(ramp_u16(4, 5));
            writer.open_file(&path, opened(mode), &arr).unwrap();
            assert!(writer.is_swmr_active(), "{mode:?}");
            writer.write_file(&arr).unwrap();
            writer.close_file().unwrap();
            let h5 = H5File::open(&path).unwrap();
            let ds = h5.dataset("entry/instrument/detector/data").unwrap();
            let want = if mode == NDFileMode::Single {
                vec![5, 4]
            } else {
                vec![1, 5, 4]
            };
            assert_eq!(ds.shape().unwrap(), want, "{mode:?}");
            assert_eq!(ds.read_raw::<u16>().unwrap(), u16_pixels(&arr), "{mode:?}");
            std::fs::remove_file(&path).ok();
        }
    }

    /// C closes the file and drops the capture when the SWMR flush after a
    /// frame fails (NDFileHDF5.cpp:1596-1616), printing `flushDataset`'s line
    /// and not the dataset write's Aborting one.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_failed_swmr_flush_closes_the_file() {
        use std::os::fd::AsRawFd;
        let path = temp_path("hdf5_swmr_flush_fails");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(true);
        writer.set_num_capture(0);
        writer.set_n_frames_chunks(2);
        writer.set_flush_nth_frame(3);
        let arr = Arc::new(ramp_u16(4, 5));
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            )
            .unwrap();
        writer.write_file(&arr).unwrap();
        writer.write_file(&arr).unwrap();
        // From here every write to the file fails, as on a full disk; the
        // third frame starts a band rust-hdf5 holds until the flush.
        let full = std::fs::OpenOptions::new()
            .write(true)
            .open("/dev/full")
            .unwrap();
        let file = std::fs::canonicalize(&path).unwrap();
        let fds: Vec<i32> = std::fs::read_dir("/proc/self/fd")
            .unwrap()
            .filter_map(|e| {
                let e = e.ok()?;
                (std::fs::read_link(e.path()).ok()? == file)
                    .then(|| e.file_name().to_str()?.parse().ok())?
            })
            .collect();
        assert!(!fds.is_empty(), "the writer holds the file open");
        for fd in fds {
            // SAFETY: both are open descriptors of this process; `fd` stays
            // owned by the writer, now naming /dev/full.
            assert_eq!(unsafe { libc::dup2(full.as_raw_fd(), fd) }, fd);
        }

        let err = writer.write_file(&arr).unwrap_err();
        assert!(err.is_aborted(), "{err:?}");
        assert_eq!(
            err.lines(),
            [
                "NDFileHDF5Dataset::flushDataset ERROR Unable to flush the dataset [data]\n",
                "NDFileHDF5::writeFile ERROR: File did not close cleanly.\n",
            ]
        );
        assert!(writer.handle.is_none());
        assert!(writer.current_path.is_none());
        std::fs::remove_file(&path).ok();
    }

    /// Fails every write past `len` bytes of a file, `None` ends that.
    #[cfg(target_os = "linux")]
    fn limit_files_to(len: Option<u64>) {
        own_process::assert_alone("a file size limit");
        let limit = libc::rlimit {
            rlim_cur: len.unwrap_or(libc::RLIM_INFINITY),
            rlim_max: libc::RLIM_INFINITY,
        };
        // SAFETY: `limit` is live across the call; ignoring SIGXFSZ turns
        // the refused write into EFBIG.
        unsafe {
            libc::signal(libc::SIGXFSZ, libc::SIG_IGN);
            assert_eq!(libc::setrlimit(libc::RLIMIT_FSIZE, &limit), 0);
        }
    }

    /// A SWMR file of `HDF5_dimAttDatasets` grids of 3 x 2, `tile` frames of
    /// the N axis to a chunk, holding frames 1 to 4 with nothing flushed
    /// since the open.
    #[cfg(target_os = "linux")]
    fn unflushed_grids(w: &mut Hdf5Writer, path: &Path, tile: usize) {
        w.set_swmr_mode(true);
        w.set_store_attributes(true);
        w.set_dim_att_datasets(true);
        w.set_n_extra_dims(1);
        w.set_extra_dim_size(0, 2);
        w.set_extra_dim_size(1, 3);
        w.set_flush_nth_frame(100);
        w.set_ndattr_chunk(tile);
        w.set_num_capture(6);
        let frame = |i: i32| {
            let mut arr = attr_frame(i);
            arr.time_stamp = f64::from(i);
            arr.timestamp.sec = i as u32;
            arr.timestamp.nsec = i as u32;
            arr
        };
        let multi = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
        w.open_file(path, multi, &frame(9)).unwrap();
        for i in 1..=4 {
            w.write_file(&Arc::new(frame(i))).unwrap();
        }
    }

    /// An attribute grid chunk whose write is refused is written by the next
    /// flush, or by the close when none comes, whichever of the grids and of
    /// its chunks it is; the refused flush says so and counts no flush.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_refused_attribute_grid_chunk_is_written_by_the_next_flush_or_the_close() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let dir = tempfile::tempdir().unwrap();
        for tile in [0, 1] {
            // The chunks that still fit: none, one, some of the first grid's.
            for room in [0, 8, 20] {
                for flush_again in [true, false] {
                    let what = format!("tile={tile} room={room} flush_again={flush_again}");
                    let path = dir.path().join(format!("{tile}_{room}_{flush_again}.h5"));
                    let mut w = Hdf5Writer::new();
                    unflushed_grids(&mut w, &path, tile);
                    let counted = w.swmr_cb_counter;
                    limit_files_to(Some(std::fs::metadata(&path).unwrap().len() + room));
                    let refused = w.flush_swmr();
                    limit_files_to(None);
                    assert_eq!(
                        refused.expect_err(&what).lines(),
                        ["NDFileHDF5Dataset::flushDataset ERROR Unable to flush the \
                             dataset [data]\n"],
                        "{what}"
                    );
                    assert_eq!(w.swmr_cb_counter, counted, "{what}");
                    if flush_again {
                        w.flush_swmr().unwrap();
                        assert_eq!(w.swmr_cb_counter, counted + 1, "{what}");
                        let mut r = rust_hdf5::swmr::SwmrFileReader::open(&path).unwrap();
                        let ids: Vec<i32> = r
                            .read_dataset("entry/instrument/NDAttributes/NDArrayUniqueId")
                            .unwrap();
                        assert_eq!(ids, [1, 2, 3, 4], "{what}");
                    }
                    w.close_file().unwrap();
                    let h5 = H5File::open(&path).unwrap();
                    let read = |name: &str| {
                        h5.dataset(&format!("entry/instrument/NDAttributes/{name}"))
                            .unwrap()
                    };
                    let stamps = read("NDArrayTimeStamp").read_raw::<f64>().unwrap();
                    assert_eq!(stamps, [1.0, 2.0, 3.0, 4.0], "{what}");
                    for name in ["NDArrayEpicsTSSec", "NDArrayEpicsTSnSec"] {
                        let ts = read(name).read_raw::<u32>().unwrap();
                        assert_eq!(ts, [1, 2, 3, 4], "{what} {name}");
                    }
                    for name in ["A", "NDArrayUniqueId"] {
                        let ids = read(name).read_raw::<i32>().unwrap();
                        assert_eq!(ids, [1, 2, 3, 4], "{what} {name}");
                    }
                }
            }
        }
    }

    /// The rows of `timestamp` and the values of `NDArrayTimeStamp` in a
    /// closed file.
    fn rows_and_stamps(path: &Path) -> (Vec<Vec<f64>>, Vec<f64>) {
        let h5 = H5File::open(path).unwrap();
        let read = |name: &str| h5.dataset(name).unwrap().read_raw::<f64>().unwrap();
        let rows = read("entry/instrument/performance/timestamp");
        let stamps = read("entry/instrument/NDAttributes/NDArrayTimeStamp");
        (rows.chunks(5).map(<[f64]>::to_vec).collect(), stamps)
    }

    fn stamped_frame(i: i32) -> Arc<NDArray> {
        let mut arr = attr_frame(i);
        arr.time_stamp = 1e6 + f64::from(i);
        Arc::new(arr)
    }

    /// Chunk `at` of the timestamps in the open standard file, `None` before it
    /// is written; Windows lets only the writer's own handle read the file.
    fn chunk_of_stamps(w: &Hdf5Writer, at: usize) -> Option<Vec<f64>> {
        let mut sets = w.attr_datasets.iter();
        let stamps = sets.find(|d| d.name == "NDArrayTimeStamp").unwrap();
        let AttrSink::Rows { ds, .. } = &stamps.sink else {
            panic!("not a standard file's rows");
        };
        let (bytes, _) = ds.read_chunk_raw_at(&[at as u64]).ok()?;
        let values = bytes.as_chunks().0.iter();
        Some(values.map(|&v| f64::from_le_bytes(v)).collect())
    }

    /// Each whole chunk of attribute values and of performance rows is in a
    /// standard file while it is open, and none of a SWMR file's performance
    /// rows; the close adds the rest, and no frame of any count loses its row.
    #[test]
    fn rows_go_into_the_open_file_by_whole_chunks() {
        let dir = tempfile::tempdir().unwrap();
        for swmr in [false, true] {
            for (chunk, frames) in [(1, 4), (2, 1), (2, 2), (2, 5), (3, 6)] {
                let what = format!("swmr={swmr} chunk={chunk} frames={frames}");
                let path = dir.path().join(format!("{swmr}_{chunk}_{frames}.h5"));
                let mut w = Hdf5Writer::new();
                w.set_swmr_mode(swmr);
                w.set_store_attributes(true);
                w.set_store_performance(true);
                w.set_ndattr_chunk(chunk);
                w.set_num_capture(0);
                let multi = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
                w.open_file(&path, multi, &stamped_frame(0)).unwrap();
                for i in 1..=frames {
                    w.write_file(&stamped_frame(i)).unwrap();
                }
                let whole = (frames as usize / chunk) * chunk;
                let stamps: Vec<f64> = (1..=frames).map(|i| 1e6 + f64::from(i)).collect();
                if swmr {
                    w.flush_swmr().unwrap();
                    let mut r = rust_hdf5::swmr::SwmrFileReader::open(&path).unwrap();
                    let mut read = |name: &str| r.read_dataset::<f64>(name).unwrap();
                    let seen = read("entry/instrument/NDAttributes/NDArrayTimeStamp");
                    assert_eq!(seen, stamps, "{what}");
                    // C's dataset is made as one unwritten row (:2605-2606).
                    let seen = read("entry/instrument/performance/timestamp");
                    assert_eq!(seen, [0.0; 5], "{what}");
                } else {
                    for (i, rows) in stamps.chunks(chunk).enumerate() {
                        let rows = (i < whole / chunk).then_some(rows);
                        assert_eq!(
                            chunk_of_stamps(&w, i),
                            rows.map(<[f64]>::to_vec),
                            "{what} chunk {i}"
                        );
                    }
                }
                w.close_file().unwrap();
                let (rows, stored) = rows_and_stamps(&path);
                assert_eq!(stored, stamps, "{what}");
                assert_eq!(rows.len(), frames as usize, "{what}");
                assert!(rows.iter().flatten().all(|&v| v > 0.0), "{what} {rows:?}");
                assert!(rows.is_sorted_by(|a, b| a[2] < b[2]), "{what} {rows:?}");
            }
        }
    }

    /// No frame does work that grows with the frames before it: the writes of
    /// the costliest of 9000 are no more than those of the first 1000's.
    #[cfg(target_os = "linux")]
    #[test]
    fn no_frame_writes_more_for_the_frames_before_it() {
        /// This thread's writes so far.
        fn writes() -> usize {
            let io = std::fs::read_to_string("/proc/thread-self/io").unwrap();
            let count = io.lines().find_map(|l| l.strip_prefix("syscw: "));
            count.unwrap().parse().unwrap()
        }
        let dir = tempfile::tempdir().unwrap();
        std::thread::scope(|threads| {
            for case in 0..8 {
                let (swmr, table) = (case & 1 != 0, case & 2 != 0);
                let chunk = if case & 4 != 0 { 16 } else { 1 };
                let path = dir.path().join(format!("{case}.h5"));
                threads.spawn(move || {
                    let mut w = Hdf5Writer::new();
                    w.set_swmr_mode(swmr);
                    w.set_store_attributes(true);
                    w.set_store_performance(table);
                    w.set_ndattr_chunk(chunk);
                    w.set_flush_nth_frame(1);
                    w.set_num_capture(0);
                    let frame = stamped_frame(1);
                    let multi = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
                    w.open_file(&path, multi, &frame).unwrap();
                    let mut most = |frames: usize| {
                        let costs = (0..frames).map(|_| {
                            let before = writes();
                            w.write_file(&frame).unwrap();
                            writes() - before
                        });
                        costs.max().unwrap()
                    };
                    let (first, rest) = (most(1000), most(8000));
                    let what = format!("swmr={swmr} table={table} chunk={chunk}");
                    assert!(rest <= first, "{what}: {first}, then {rest} writes");
                    w.close_file().unwrap();
                });
            }
        });
    }

    /// A SWMR file keeps C's count of performance rows, that of the largest
    /// capture its plugin has opened; a standard file a row for each frame.
    #[test]
    fn a_swmr_file_keeps_as_many_performance_rows_as_c() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("a.h5");
        let multi = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
        // The planned frames, those written, and the file's rows.
        let planned = [(4, 3, 3), (4, 4, 4), (4, 5, 4), (6, 7, 6), (4, 7, 6)];
        const MOST: i32 = 1_000_000;
        let endless = [-1, 0, 1].map(|past| (0, MOST + past, MOST + past.min(0)));
        for swmr in [false, true] {
            let mut w = Hdf5Writer::new();
            w.set_swmr_mode(swmr);
            w.set_store_performance(true);
            w.set_ndattr_chunk(MOST as usize / 10);
            for (num_capture, frames, kept) in planned.into_iter().chain(endless) {
                w.set_num_capture(num_capture);
                w.open_file(&path, multi, &stamped_frame(0)).unwrap();
                // Rows of the frames before the last three.
                let before = (frames - 3) as usize;
                let (rows, _) = w.handle.as_mut().unwrap().performance().unwrap();
                rows.hold(&[1f64.to_le_bytes(); 5].as_flattened().repeat(before))
                    .unwrap();
                for i in 1..=3 {
                    // C takes the count at the open.
                    w.set_num_capture(MOST);
                    w.write_file(&stamped_frame(i)).unwrap();
                }
                w.close_file().unwrap();
                let h5 = H5File::open(&path).unwrap();
                let ds = h5
                    .dataset("entry/instrument/performance/timestamp")
                    .unwrap();
                let kept = if swmr { kept } else { frames } as u64;
                let what = format!("swmr={swmr} planned={num_capture} frames={frames}");
                assert_eq!(ds.shape().unwrap(), [kept, 5], "{what}");
                let rows = ds.read_raw::<f64>().unwrap();
                assert!(rows.iter().all(|&v| v > 0.0), "{what}");
            }
        }
    }

    /// A close refused the memory of an attribute's last chunk says so, and
    /// writes every other's rows.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_close_without_memory_for_a_last_chunk_is_an_error() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("a.h5");
        let mut w = Hdf5Writer::new();
        w.set_store_attributes(true);
        w.set_num_capture(1_000_000);
        let mut frame = attr_frame(1);
        let text = NDAttrValue::String("a text".into());
        let attr = NDAttribute::new_static("S", "", NDAttrSource::Driver, text);
        frame.attributes.add(attr);
        let multi = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
        w.open_file(&path, multi, &frame).unwrap();
        w.write_file(&Arc::new(frame)).unwrap();
        // A string's chunk is 256 MB, another attribute's at most 8 MB.
        let pages = std::fs::read_to_string("/proc/self/statm").unwrap();
        let pages: u64 = pages.split(' ').next().unwrap().parse().unwrap();
        // SAFETY: plain calls; the limit is a live value.
        unsafe {
            let most = pages * libc::sysconf(libc::_SC_PAGESIZE) as u64 + 200_000_000;
            let limit = libc::rlimit {
                rlim_cur: most,
                rlim_max: libc::RLIM_INFINITY,
            };
            assert_eq!(libc::setrlimit(libc::RLIMIT_AS, &limit), 0);
        }
        let refused = w.close_file().unwrap_err().to_string();
        assert!(
            refused.contains("no memory for 256000000 x 1 bytes"),
            "{refused}"
        );
        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/NDAttributes/A").unwrap();
        assert_eq!(ds.read_raw::<i32>().unwrap(), [1]);
    }

    /// A chunk of rows the file refuses fails no frame, as in C, and is
    /// written with the next row or by the close.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_refused_chunk_of_rows_is_written_by_the_next_row_or_the_close() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let dir = tempfile::tempdir().unwrap();
        for frames in [2, 3] {
            let path = dir.path().join(format!("{frames}.h5"));
            let mut w = unwritten_band(&path);
            w.write_file(&stamped_frame(1)).unwrap();
            limit_files_to(Some(std::fs::metadata(&path).unwrap().len()));
            w.write_file(&stamped_frame(2)).unwrap();
            limit_files_to(None);
            if frames > 2 {
                w.write_file(&stamped_frame(3)).unwrap();
                assert_eq!(chunk_of_stamps(&w, 0), Some(vec![1e6 + 1.0, 1e6 + 2.0]));
            }
            w.close_file().unwrap();
            let (rows, stamps) = rows_and_stamps(&path);
            assert_eq!(rows.len(), frames as usize);
            assert!(rows.iter().flatten().all(|&v| v > 0.0), "{rows:?}");
            assert!(
                stamps
                    .iter()
                    .copied()
                    .eq((1..=frames).map(|i| 1e6 + f64::from(i)))
            );
        }
    }

    /// The close of a capture stopped after a few frames takes memory for its
    /// rows, not for the planned chunk an attribute's dataset is padded to.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_stopped_capture_closes_without_memory_for_its_planned_frames() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let peak = || {
            let status = std::fs::read_to_string("/proc/self/status").unwrap();
            let peak = status.lines().find_map(|l| l.strip_prefix("VmHWM:"));
            let kib = peak.unwrap().trim().strip_suffix(" kB").unwrap();
            kib.parse::<usize>().unwrap() * 1024
        };
        let planned = 200_000;
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("stopped.h5");
        let mut w = Hdf5Writer::new();
        w.set_store_attributes(true);
        w.set_num_capture(planned);
        let mut frame = attr_frame(1);
        let text = NDAttrValue::String("a text".into());
        let attr = NDAttribute::new_static("S", "", NDAttrSource::Driver, text);
        frame.attributes.add(attr);
        let multi = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
        w.open_file(&path, multi, &frame).unwrap();
        w.write_file(&Arc::new(frame)).unwrap();
        let before = peak();
        w.close_file().unwrap();
        let chunk = planned as usize * 256;
        assert!(std::fs::metadata(&path).unwrap().len() > chunk as u64);
        // The kernel's figure is approximate and may fall.
        let grown = peak().saturating_sub(before);
        assert!(grown < chunk / 4, "{grown} bytes for one frame");
        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/NDAttributes/S").unwrap();
        assert_eq!(ds.shape().unwrap(), [1]);
    }

    /// A close that cannot write an attribute's rows says so, and writes
    /// every other's.
    #[cfg(all(target_os = "linux", target_arch = "x86_64"))]
    #[test]
    fn a_close_reports_the_rows_it_cannot_write() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("refused.h5");
        let mut w = unwritten_band(&path);
        // Two NDArrayTimeStamp values; no other dataset writes 16 bytes.
        fail_writes_of(16);
        for i in 1..=2 {
            w.write_file(&stamped_frame(i)).unwrap();
        }
        assert!(w.close_file().is_err());
        let h5 = H5File::open(&path).unwrap();
        for name in ["A", "NDArrayUniqueId", "NDArrayEpicsTSSec"] {
            let ds = h5.dataset(&format!("entry/instrument/NDAttributes/{name}"));
            assert_eq!(ds.unwrap().shape().unwrap(), [2], "{name}");
        }
        let ids = h5.dataset("entry/instrument/NDAttributes/A").unwrap();
        assert_eq!(ids.read_raw::<i32>().unwrap(), [1, 2]);
    }

    /// A frame past the last cell of the extra dimensions is refused, and
    /// writes over none of the frames or attribute values before it.
    #[test]
    fn a_frame_past_the_extra_dimensions_is_refused() {
        let dir = tempfile::tempdir().unwrap();
        for (swmr, dim_att) in [(false, false), (false, true), (true, false), (true, true)] {
            let what = format!("swmr={swmr} dim_att={dim_att}");
            let path = dir.path().join(format!("{swmr}_{dim_att}.h5"));
            let mut w = Hdf5Writer::new();
            w.set_swmr_mode(swmr);
            w.set_store_attributes(true);
            w.set_dim_att_datasets(dim_att);
            w.set_n_extra_dims(1);
            w.set_extra_dim_size(0, 2);
            w.set_extra_dim_size(1, 3);
            w.set_num_capture(6);
            let multi = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
            w.open_file(&path, multi, &stamped_frame(0)).unwrap();
            // A client's put of 0 while the file is open: the capture goes on.
            w.set_num_capture(0);
            for i in 1..=6 {
                w.write_file(&stamped_frame(i)).unwrap();
            }
            let past = w.write_file(&stamped_frame(7));
            assert!(matches!(past, Err(ADError::Aborted(_))), "{what} {past:?}");
            let h5 = H5File::open(&path).unwrap();
            let data = h5.dataset("entry/instrument/detector/data").unwrap();
            assert_eq!(data.shape().unwrap()[..2], [3, 2], "{what}");
            let ids = h5.dataset("entry/instrument/NDAttributes/A").unwrap();
            assert_eq!(ids.read_raw::<i32>().unwrap(), [1, 2, 3, 4, 5, 6], "{what}");
            let stamps = h5
                .dataset("entry/instrument/NDAttributes/NDArrayTimeStamp")
                .unwrap();
            let want: Vec<f64> = (1..=6).map(|i| 1e6 + f64::from(i)).collect();
            assert_eq!(stamps.read_raw::<f64>().unwrap(), want, "{what}");
        }
    }

    /// The cells of a grid in order, the last included, and none after it.
    #[test]
    fn an_attribute_grid_takes_an_element_a_cell() {
        let attr = NDAttribute::new_static("A", "", NDAttrSource::Driver, NDAttrValue::Int32(0));
        let shape = AttrShape::Grid {
            dims: vec![2, 3],
            chunk: vec![2, 3],
        };
        let mut ds = AttributeDataset::new(
            &attr,
            String::new(),
            "A".into(),
            LayoutWhen::OnFrame,
            shape,
            Vec::new(),
        );
        ds.sink = AttrSink::SwmrGrid {
            index: 0,
            cells: Vec::new(),
            dirty: Default::default(),
        };
        for i in 0..6i32 {
            ds.put(&i.to_le_bytes(), None, None).unwrap();
        }
        assert!(ds.put(&6i32.to_le_bytes(), None, None).is_err());
        let AttrSink::SwmrGrid { cells, .. } = &ds.sink else {
            unreachable!()
        };
        let want: Vec<u8> = (0..6i32).flat_map(i32::to_le_bytes).collect();
        assert_eq!((cells, ds.count), (&want, 6));
    }

    /// An open file whose frames wait in their band, so that only the rows,
    /// two to a chunk, are written.
    #[cfg(target_os = "linux")]
    fn unwritten_band(path: &Path) -> Hdf5Writer {
        let mut w = Hdf5Writer::new();
        w.set_store_attributes(true);
        w.set_store_performance(true);
        w.set_ndattr_chunk(2);
        w.set_n_frames_chunks(8);
        w.set_num_capture(8);
        let multi = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
        w.open_file(path, multi, &stamped_frame(0)).unwrap();
        w
    }

    /// C's flush thread prints `flushDataset`'s line (NDFileHDF5.cpp:357-361)
    /// and ends the request whatever the flush came to.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_refused_swmr_flush_now_prints_c_s_line() {
        use crate::test_util::running;
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("flush_now.h5");
        let proc = Hdf5FileProcessor::new();
        let writer = Arc::clone(&proc.ctrl.lock().writer);
        let (handle, _rx, _jh) = running("HDF5_FLUSH_REFUSED", proc);
        let port = handle.port_runtime().port_handle();
        let reason = |name: &str| {
            port.drv_user_create_blocking(&asyn_rs::port::DrvUserRequest::new(name, 0))
                .unwrap()
                .reason
        };
        let log = dir.path().join("trace.log");
        port.trace().set_trace_file(
            Some("HDF5_FLUSH_REFUSED"),
            asyn_rs::trace::TraceFile::File(Arc::new(std::sync::Mutex::new(
                std::fs::File::create(&log).unwrap(),
            ))),
        );
        let flush_now = reason("HDF5_SWMRFlushNow");
        unflushed_grids(&mut writer.lock(), &path, 0);
        limit_files_to(Some(std::fs::metadata(&path).unwrap().len()));
        port.write_int32_blocking(flush_now, 0, 1).unwrap();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while port.read_int32_blocking(flush_now, 0).unwrap() != 0 {
            assert!(std::time::Instant::now() < deadline, "never cleared");
            std::thread::yield_now();
        }
        limit_files_to(None);
        let printed = std::fs::read_to_string(&log).unwrap();
        assert!(
            printed.contains(
                "NDFileHDF5Dataset::flushDataset ERROR Unable to flush the dataset [data]\n"
            ),
            "{printed:?}"
        );
        writer.lock().close_file().unwrap();
    }

    /// C `openFile` runs `configureCompression` for a SWMR file as well
    /// (NDFileHDF5.cpp:279, :3890), so the frame's codec reaches the params.
    #[test]
    fn a_swmr_open_takes_the_frame_codec_override() {
        let path = temp_path("hdf5_swmr_override");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(true);
        let zlib = crate::codec::compress_zlib(&ramp_u16(4, 5), 4).unwrap();
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &zlib,
            )
            .unwrap();
        assert_eq!(
            posted(&writer),
            [
                OpenPost::SwmrCbCounter(0),
                OpenPost::Layout(true, "Default layout selected"),
                OpenPost::ChunkSize(0, 4),
                OpenPost::ChunkSize(1, 5),
                OpenPost::NFramesChunks(1),
                OpenPost::FlushNthFrame(1),
                OpenPost::Compression(CompressionParam::Type, 3),
                OpenPost::Compression(CompressionParam::ZLevel, 4),
                OpenPost::SwmrRunning(true)
            ]
        );
        assert_eq!(
            writer
                .settings()
                .get(|s| (s.compression_type, s.z_compress_level)),
            (3, 4)
        );
        writer.close_file().unwrap();
        std::fs::remove_file(&path).ok();
    }

    /// An abort clears SWMRRunning as a close does: the file is closed. C
    /// leaves it at 1 (NDFileHDF5.cpp:1519-1556 clears it nowhere). RunTime
    /// and IOSpeed are a close's alone, as C's.
    #[test]
    fn an_abort_clears_swmr_running() {
        let path = temp_path("hdf5_swmr_running_abort");
        let mut w = Hdf5Writer::new();
        w.set_swmr_mode(true);
        w.set_n_extra_dims(1);
        w.set_extra_dim_size(0, 2);
        w.set_extra_dim_size(1, 3);
        w.set_num_capture(6);
        w.set_pos_running(true);
        w.set_pos_name(0, "PosN");
        w.set_pos_name(1, "PosX");
        let at = |n: i32| {
            attrs_frame(&[
                ("PosN", NDAttrValue::Int32(n)),
                ("PosX", NDAttrValue::Int32(0)),
            ])
        };
        w.open_file(
            &path,
            NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
            &at(0),
        )
        .unwrap();
        let last = |w: &Hdf5Writer| posted(w).last().copied();
        assert_eq!(last(&w), Some(OpenPost::SwmrRunning(true)));
        assert!(w.write_file(&Arc::new(at(5))).unwrap_err().is_aborted());
        assert_eq!(last(&w), Some(OpenPost::SwmrRunning(false)));
        std::fs::remove_file(&path).ok();
    }

    /// C posts the nbit datatype HDF5 reads back (NDFileHDF5.cpp:3362-3371):
    /// H5Tset_precision refuses 0 and a float narrower than its type
    /// (H5Tprecis.c), leaving the native precision; the offset always holds.
    #[test]
    fn an_nbit_scheme_posts_the_hdf5_readback() {
        let cases = [
            (NDDataType::UInt16, 10, 3, (3, 10)),
            (NDDataType::UInt16, 0, 0, (0, 16)),
            (NDDataType::Float32, 10, 0, (0, 32)),
        ];
        for (dt, precision, offset, want) in cases {
            let path = temp_path("hdf5_nbit_readback");
            let mut writer = Hdf5Writer::new();
            writer.set_compression_type(COMPRESS_NBIT);
            writer.set_nbit_precision(precision);
            writer.set_nbit_offset(offset);
            let arr = NDArray::new(vec![NDDimension::new(4), NDDimension::new(4)], dt);
            writer
                .open_file(&path, NDFileOpenMode::WRITE, &arr)
                .unwrap();
            assert_eq!(
                posted(&writer),
                [
                    OpenPost::SwmrCbCounter(0),
                    OpenPost::Layout(true, "Default layout selected"),
                    OpenPost::ChunkSize(0, 4),
                    OpenPost::ChunkSize(1, 4),
                    OpenPost::FlushNthFrame(1),
                    OpenPost::Compression(CompressionParam::NbitOffset, want.0),
                    OpenPost::Compression(CompressionParam::NbitPrecision, want.1)
                ],
                "{dt:?} precision {precision} offset {offset}"
            );
            writer.write_file(&Arc::new(arr)).unwrap();
            writer.close_file().unwrap();
            std::fs::remove_file(&path).ok();
        }
    }

    /// C stores a writer setting inside the write, so a Capture written
    /// right after it opens the file with it.
    #[test]
    fn a_writer_setting_reaches_the_writer_inside_the_write() {
        let (proc, mut base) = hdf5_port();
        let compression = idx(&base, "HDF5_compressionType");
        let extra = idx(&base, "HDF5_nExtraDims");
        proc.validate_int32(
            compression,
            0,
            3,
            WriteVerdict::Accept(3),
            &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
        );
        proc.validate_int32(
            extra,
            0,
            2,
            WriteVerdict::Accept(2),
            &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
        );
        assert_eq!(proc.settings.get(|s| s.compression_type), 3);
        assert_eq!(proc.settings.get(|s| s.n_extra_dims), 2);

        // :1804-1813: an unbounded capture drops the grid unless positions
        // place the frames.
        let num_capture = idx(&base, "NUM_CAPTURE");
        base.set_int32_param(idx(&base, "HDF5_posRunning"), 0, 1)
            .unwrap();
        proc.validate_int32(
            num_capture,
            0,
            0,
            WriteVerdict::Accept(0),
            &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
        );
        assert_eq!(proc.settings.get(|s| s.n_extra_dims), 2);
        base.set_int32_param(idx(&base, "HDF5_posRunning"), 0, 0)
            .unwrap();
        proc.validate_int32(
            num_capture,
            0,
            0,
            WriteVerdict::Accept(0),
            &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
        );
        assert_eq!(proc.settings.get(|s| s.n_extra_dims), 0);
    }

    /// C stores an HDF5 setting in the param library and reads it at the next
    /// open, so a setting write while a file write holds the writer returns at
    /// once instead of waiting for the write.
    #[test]
    fn a_setting_write_during_a_busy_write_returns_at_once() {
        let (proc, mut base) = hdf5_port();
        let compression = idx(&base, "HDF5_compressionType");
        let writer = Arc::clone(&proc.ctrl.lock().writer);
        assert!(
            crate::test_util::returns_while_busy(&writer, || {
                proc.validate_int32(
                    compression,
                    0,
                    3,
                    WriteVerdict::Accept(3),
                    &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
                );
            }),
            "the setting write waited for the file write"
        );
        let mut w = writer.lock();
        assert_eq!(w.cfg.compression_type, 0, "not read before the next open");
        drop(w.claim());
        assert_eq!(w.cfg.compression_type, 3);
    }

    /// C loads an XMLFileName containing `<?xml` from memory
    /// (NDFileHDF5LayoutXML.cpp:129-130), a path from disk, and the default
    /// layout for an empty one (NDFileHDF5.cpp:2154-2163).
    #[test]
    fn a_layout_write_loads_inline_xml_a_file_or_the_default() {
        let (proc, base) = hdf5_port();
        let layout = idx(&base, "HDF5_layoutFilename");
        let valid = idx(&base, "HDF5_layoutValid");
        let write = |v: &str| {
            proc.validate_octet(
                layout,
                0,
                v.as_bytes(),
                WriteVerdict::Accept(v.into()),
                &base,
            )
        };
        let side_valid = |out: &WriteOutcome<Vec<u8>>| {
            out.side.iter().rev().find_map(|p| match p {
                ad_core_rs::plugin::runtime::SideParam::Int32 { reason, value, .. }
                    if *reason == valid =>
                {
                    Some(*value)
                }
                _ => None,
            })
        };
        let xml = r#"<?xml version="1.0"?><hdf5_layout><group name="inline"><dataset name="data" source="detector" det_default="true"/></group></hdf5_layout>"#;

        let out = write(xml);
        assert_eq!(out.verdict, WriteVerdict::Accept(xml.into()));
        assert_eq!(side_valid(&out), Some(1));
        {
            let c = proc.ctrl.lock();
            load_layout_at_open(&mut c.writer.lock()).unwrap();
            assert_eq!(
                c.writer.lock().layout.as_ref().unwrap().groups[0].name,
                "inline"
            );
        }

        let file = temp_path("layout_file").with_extension("xml");
        std::fs::write(&file, xml.replace("inline", "fromfile")).unwrap();
        let out = write(file.to_str().unwrap());
        assert_eq!(side_valid(&out), Some(1));
        {
            let c = proc.ctrl.lock();
            load_layout_at_open(&mut c.writer.lock()).unwrap();
            assert_eq!(
                c.writer.lock().layout.as_ref().unwrap().groups[0].name,
                "fromfile"
            );
        }
        std::fs::remove_file(&file).ok();

        let out = write("");
        assert_eq!(side_valid(&out), Some(1));
        let c = proc.ctrl.lock();
        load_layout_at_open(&mut c.writer.lock()).unwrap();
        assert!(
            c.writer.lock().layout.is_some(),
            "the default layout is loaded"
        );
    }

    /// C re-reads XMLFileName at open and fails it (NDFileHDF5.cpp:213-217):
    /// a refused layout write still leaves the name, and the Stream capture
    /// that follows fails in `verifyLayoutXMLFile`, before the file exists.
    #[test]
    fn a_stream_capture_with_a_malformed_layout_fails_to_open() {
        let (proc, mut base) = hdf5_port();
        let dir = std::env::temp_dir().join(format!("hdf5-badlayout-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let bad = dir.join("bad.xml");
        std::fs::write(&bad, "<hdf5_layout><group").unwrap();
        let octet = |name: &str, v: &str| {
            proc.validate_octet(
                idx(&base, name),
                0,
                v.as_bytes(),
                WriteVerdict::Accept(v.into()),
                &base,
            )
        };
        octet("FILE_PATH", &format!("{}/", dir.display()));
        octet("FILE_NAME", "s");
        octet("FILE_TEMPLATE", "%s%s_%d.h5");
        let out = octet("HDF5_layoutFilename", bad.to_str().unwrap());
        assert!(matches!(out.verdict, WriteVerdict::Refuse { .. }));
        let mut int = |name: &str, v: i32| {
            proc.validate_int32(
                idx(&base, name),
                0,
                v,
                WriteVerdict::Accept(v),
                &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
            )
        };
        int("WRITE_MODE", 2);
        proc.ctrl.lock().latest_array = Some(Arc::new(NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        )));
        let out = int("CAPTURE", 1);
        assert_eq!(
            out.verdict,
            WriteVerdict::Refuse {
                keep: 0,
                message: String::new()
            }
        );
        let status = idx(&base, "WRITE_STATUS");
        assert!(out.side.iter().any(|p| matches!(p,
            ad_core_rs::plugin::runtime::SideParam::Int32 { reason, value: 1, .. } if *reason == status)));
        assert!(!proc.ctrl.lock().file_base.is_open());
        assert_eq!(
            out.trace.first().map(|(_, l)| l.as_str()),
            Some(LayoutFault::ParserError.line())
        );
        assert!(!dir.join("s_0.h5").exists());
        std::fs::remove_dir_all(&dir).ok();
    }

    /// SWMRFlushNow only wakes the flush thread (NDFileHDF5.cpp:2039-2045):
    /// the request returns while a frame write holds the writer, and the
    /// flush runs once the writer is free.
    #[test]
    fn a_flush_request_does_not_wait_for_the_writer() {
        let (proc, mut base) = hdf5_port();
        int_write(&proc, &mut base, "HDF5_SWMRMode", 1);
        let dir = tempfile::tempdir().unwrap();
        open_capture_file(&proc, &dir.path().join("flush.h5"), 0);
        capture_write(&proc, 0..1);
        let flush = idx(&base, "HDF5_SWMRFlushNow");
        let writer = Arc::clone(&proc.ctrl.lock().writer);
        assert!(
            crate::test_util::returns_while_busy(&writer, || {
                proc.on_param_change(
                    flush,
                    &PluginParamSnapshot {
                        enable_callbacks: true,
                        reason: flush,
                        addr: 0,
                        value: ParamChangeValue::Int32(1),
                    },
                );
            }),
            "the flush request waited for the frame write"
        );
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while writer.lock().swmr_cb_counter == 0 {
            assert!(std::time::Instant::now() < deadline, "never flushed");
            std::thread::yield_now();
        }
        capture_close(&proc);
    }

    /// The flush thread holds the writer only while it flushes, so dropping
    /// the processor drops the writer, and finalizes its open file, before
    /// the drop returns.
    #[test]
    fn dropping_the_processor_after_a_flush_drops_the_writer() {
        let proc = Hdf5FileProcessor::new();
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("drop.h5");
        {
            let c = proc.ctrl.lock();
            let mut w = c.writer.lock();
            w.set_swmr_mode(true);
            w.set_num_capture(0);
            w.open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &attr_frame(0),
            )
            .unwrap();
            w.write_file(&Arc::new(attr_frame(0))).unwrap();
        }
        proc.request_flush();
        let writer = proc.writer.clone();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        loop {
            let flushed = writer
                .upgrade()
                .is_some_and(|w| w.lock().swmr_cb_counter > 0);
            if flushed && writer.strong_count() == 1 {
                break;
            }
            assert!(
                std::time::Instant::now() < deadline,
                "the flush thread kept the writer"
            );
            std::thread::yield_now();
        }
        drop(proc);
        assert_eq!(writer.strong_count(), 0);
        let h5 = H5File::open(&path).unwrap();
        assert_eq!(
            h5.dataset("entry/instrument/detector/data")
                .unwrap()
                .shape()
                .unwrap(),
            [1, 4, 4]
        );
    }

    #[test]
    fn a_capture_put_during_a_stream_starts_the_next_file() {
        crate::test_util::capture_again_while_streaming(
            "HDF5_AGAIN",
            Hdf5FileProcessor::new,
            |f| {
                let h5 = H5File::open(f).unwrap();
                h5.dataset("entry/instrument/detector/data")
                    .unwrap()
                    .shape()
                    .unwrap()[0] as usize
            },
        );
    }

    /// C's openFile sets SWMRRunning once SWMR mode starts (NDFileHDF5.cpp:
    /// 333) and closeFile clears it (:1733): a Stream capture shows it from
    /// the Capture that opens it, before any frame.
    #[test]
    fn swmr_running_is_set_by_the_open_and_cleared_by_the_close() {
        use crate::test_util::{auto_save_to, publish, running, wait_saved};
        let (handle, _rx, _jh) = running("HDF5_SWMR_RUNNING", Hdf5FileProcessor::new());
        let port = handle.port_runtime().port_handle();
        let reason = |name: &str| {
            port.drv_user_create_blocking(&asyn_rs::port::DrvUserRequest::new(name, 0))
                .unwrap()
                .reason
        };
        let read = |name: &str| port.read_int32_blocking(reason(name), 0).unwrap();
        let path = temp_path("hdf5_swmr_running");
        auto_save_to(&handle, &path);
        // A Single save leaves the frame a Stream capture opens on.
        publish(&handle, &attr_frame(0));
        wait_saved(&handle, 1);
        for (name, value) in [
            ("HDF5_SWMRMode", 1),
            ("WRITE_MODE", 2),
            ("NUM_CAPTURE", 0),
            ("CAPTURE", 1),
        ] {
            port.write_int32_blocking(reason(name), 0, value).unwrap();
        }
        assert!(handle.wait_params_applied(fact_budget::FACT_BUDGET));
        assert_eq!(read("HDF5_SWMRRunning"), 1);
        port.write_int32_blocking(reason("CAPTURE"), 0, 0).unwrap();
        assert!(handle.wait_params_applied(fact_budget::FACT_BUDGET));
        assert_eq!(read("HDF5_SWMRRunning"), 0);
        port.write_int32_blocking(reason("CAPTURE"), 0, 1).unwrap();
        assert_eq!(read("HDF5_SWMRRunning"), 1);
        port.write_int32_blocking(reason("WRITE_MODE"), 0, 0)
            .unwrap();
        assert_eq!(read("HDF5_SWMRRunning"), 0, "closed by the mode put");
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn a_frame_beside_a_put_prints_the_writers_lines() {
        let (proc, _) = hdf5_port();
        let put = PutPosts::begin(&proc.open_posts);
        {
            let mut queued = proc.open_posts.lock();
            queued.push([OpenPost::SwmrRunning(true)]);
            queued.lines.push((TraceMask::ERROR, "open".into()));
        }
        let frame = proc.process_array(&Arc::new(attr_frame(0)), &NDArrayPool::new(0));
        assert_eq!(frame.trace.first().map(|(_, line)| &line[..]), Some("open"));
        let (posts, lines) = put.end();
        assert_eq!((posts.len(), lines.len()), (1, 0));
    }

    /// A put and a frame meet while one of them is in the new file's open,
    /// held there in the read of its layout. The port applies the frame's
    /// result after the put, and SWMRRunning must then say what the writer
    /// does.
    #[test]
    fn a_frame_beside_a_put_leaves_swmr_running_to_it() {
        let xml = r#"<hdf5_layout><group name="entry"><dataset name="data" source="detector" det_default="true"/></group></hdf5_layout>"#;
        // Capture=1 restarts a stream and a frame passes by during its open;
        // or Capture=0 comes while a frame opens the lazy stream's file.
        for restart in [true, false] {
            let dir = tempfile::tempdir().unwrap();
            let (proc, mut base) = hdf5_port();
            let running = idx(&base, "HDF5_SWMRRunning");
            let put = |base: &mut asyn_rs::port::PortDriverBase, name: &str, value| {
                proc.validate_int32(
                    idx(base, name),
                    0,
                    value,
                    WriteVerdict::Accept(value),
                    &mut WritePort::new(base),
                )
            };
            let frame = |id| proc.process_array(&Arc::new(attr_frame(id)), &NDArrayPool::new(0));
            let spec = dir.path().join("layout.xml");
            std::fs::write(&spec, xml).unwrap();
            {
                let mut c = proc.ctrl.lock();
                c.file_base.file_path = format!("{}/", dir.path().display()).into();
                c.file_base.file_name = "swmr".into();
                c.file_base.file_template = "%s%s_%d.h5".into();
                c.file_base.auto_increment = true;
                c.file_base.lazy_open = !restart;
                c.lazy_open = !restart;
                let mut w = c.writer.lock();
                w.set_layout_filename(spec.to_str().unwrap());
            }
            frame(0);
            put(&mut base, "HDF5_SWMRMode", 1);
            put(&mut base, "WRITE_MODE", 2);
            put(&mut base, "NUM_CAPTURE", 0);
            put(&mut base, "CAPTURE", 1);

            let beside = std::sync::Barrier::new(2);
            let (put, frame) = std::thread::scope(|scope| {
                let (held, release) = crate::test_util::hold_open(&spec);
                let puts = scope.spawn(|| {
                    if !restart {
                        beside.wait();
                    }
                    put(&mut base, "CAPTURE", restart as i32)
                });
                let frames = scope.spawn(|| {
                    if restart {
                        beside.wait();
                    }
                    frame(1)
                });
                held.recv().unwrap();
                beside.wait();
                // The other one decides its step beside the open.
                let decided = || {
                    let c = proc.ctrl.lock();
                    let latest = c.latest_array.as_ref().map(|a| a.unique_id);
                    if restart {
                        latest == Some(1)
                    } else {
                        !c.capture_active
                    }
                };
                let deadline =
                    epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
                while !decided() {
                    assert!(std::time::Instant::now() < deadline, "restart {restart}");
                    std::thread::yield_now();
                }
                drop(release);
                (puts.join().unwrap(), frames.join().unwrap())
            });
            let puts = put.side.iter().rev().find_map(|p| match p {
                ad_core_rs::plugin::runtime::SideParam::Int32 { reason, value, .. }
                    if *reason == running =>
                {
                    Some(*value)
                }
                _ => None,
            });
            let last = int_stored(&frame.param_updates, running).or(puts);
            assert_eq!(last, Some(restart as i32), "restart {restart}");
            assert_eq!(
                proc.ctrl.lock().writer.lock().is_swmr_active(),
                restart,
                "restart {restart}"
            );
        }
    }

    /// The last of `updates` for `reason` that the port stores, reaching it
    /// after every put made so far.
    fn last_stored(updates: &[ParamUpdate], reason: usize) -> Option<&ParamUpdate> {
        let mut date: Option<&AsOf> = None;
        let mut stored = None;
        for update in updates {
            if let ParamUpdate::AsOf(at) = update {
                date = Some(at);
            } else if update.param().is_some_and(|(r, addr)| {
                r == reason && date.is_none_or(|at| at.stands(reason, addr))
            }) {
                stored = Some(update);
            }
        }
        stored
    }

    fn int_stored(updates: &[ParamUpdate], reason: usize) -> Option<i32> {
        match last_stored(updates, reason)? {
            ParamUpdate::Int32 { value, .. } => Some(*value),
            _ => None,
        }
    }

    /// `updates` reach the port.
    fn reach_port(updates: &[ParamUpdate]) {
        let mut date: Option<&AsOf> = None;
        for update in updates {
            if let ParamUpdate::AsOf(at) = update {
                date = Some(at);
            } else if let (Some(at), Some((reason, addr))) = (date, update.param()) {
                at.stores(reason, addr);
            }
        }
    }

    /// An HDF5 port whose files go to a folder of its own, one frame behind it.
    struct FilePort {
        proc: Hdf5FileProcessor,
        base: asyn_rs::port::PortDriverBase,
        _dir: tempfile::TempDir,
    }

    impl FilePort {
        fn new(settings: &[(&str, i32)]) -> Self {
            let (proc, base) = hdf5_port();
            let _dir = tempfile::tempdir().unwrap();
            let mut port = Self { proc, base, _dir };
            let folder = format!("{}/", port._dir.path().display());
            port.put_text("FILE_PATH", &folder);
            port.put_text("FILE_NAME", "f");
            port.put_text("FILE_TEMPLATE", "%s%s_%d.h5");
            port.put("AUTO_INCREMENT", 1);
            port.frame(&attr_frame(0));
            for (name, value) in settings {
                port.put(name, *value);
            }
            port
        }

        fn write(&mut self, name: &str, value: i32) -> WriteOutcome<i32> {
            let reason = idx(&self.base, name);
            let verdict = WriteVerdict::Accept(value);
            let mut port = WritePort::new(&mut self.base);
            self.proc
                .validate_int32(reason, 0, value, verdict, &mut port)
        }

        fn put(&mut self, name: &str, value: i32) -> Option<i32> {
            let out = self.write(name, value);
            matches!(out.verdict, WriteVerdict::Accept(_)).then(|| out.verdict.kept())
        }

        fn put_text(&mut self, name: &str, value: &str) {
            let (reason, raw) = (idx(&self.base, name), value.as_bytes());
            let verdict = WriteVerdict::Accept(raw.to_vec());
            self.proc
                .validate_octet(reason, 0, raw, verdict, &self.base);
        }

        fn frame(&self, array: &NDArray) -> Vec<ParamUpdate> {
            self.proc
                .process_array(&Arc::new(array.clone()), &NDArrayPool::new(0))
                .param_updates
        }
    }

    /// C sets SWMRRunning in openFile and closeFile, so a Capture put that
    /// opens or closes the file after a frame did has the last word
    /// (NDFileHDF5.cpp:333, :1733).
    #[test]
    fn a_frames_swmr_running_yields_to_a_later_capture_put() {
        // (LazyOpen, NumCapture, what the frame's file does, the put after it)
        for (lazy, count, frames, capture) in [(0, 1, 0, 1), (1, 0, 1, 0)] {
            let mut port = FilePort::new(&[
                ("HDF5_SWMRMode", 1),
                ("FILE_LAZY_OPEN", lazy),
                ("WRITE_MODE", 2),
                ("NUM_CAPTURE", count),
                ("CAPTURE", 1),
            ]);
            let running = idx(&port.base, "HDF5_SWMRRunning");
            let frame = port.frame(&attr_frame(1));
            assert_eq!(int_stored(&frame, running), Some(frames), "lazy {lazy}");
            port.put("CAPTURE", capture);
            assert_eq!(int_stored(&frame, running), None, "lazy {lazy}");
        }
    }

    /// The writer's posts carry their own date, whatever the batch they join
    /// holds before them.
    #[test]
    fn the_writers_posts_are_dated_without_the_controllers_sets() {
        let mut port = FilePort::new(&[]);
        let running = idx(&port.base, "HDF5_SWMRRunning");
        port.proc
            .open_posts
            .lock()
            .push([OpenPost::SwmrRunning(false)]);
        let sets = port.proc.file_sets(port.proc.frame_posts().0);
        assert_eq!(int_stored(&sets, running), Some(0));
        port.put("HDF5_SWMRMode", 1);
        port.put("WRITE_MODE", 2);
        assert_eq!(int_stored(&sets, running), Some(0), "puts of other params");
        port.put("CAPTURE", 1);
        assert_eq!(int_stored(&sets, running), None);
    }

    /// An open's override of a setting and a put of it: the later one is what
    /// the param reads. A refused put sets nothing.
    #[test]
    fn a_put_outranks_the_override_of_an_earlier_open() {
        let zlib = crate::codec::compress_zlib(&ramp_u16(4, 5), 4).unwrap();
        // (param, put before the open, the open's, refused, put after it)
        for (name, before, open, refused, after) in [
            ("HDF5_compressionType", 0, 3, 99, 1),
            ("HDF5_zCompressLevel", 1, 4, 10, 7),
            ("HDF5_nColChunks", 2, 4, -1, 3),
            ("HDF5_nRowChunks", 2, 5, -1, 3),
            ("HDF5_nFramesChunks", 0, 1, -1, 3),
            ("HDF5_flushNthFrame", 0, 1, -1, 6),
        ] {
            let mut port = FilePort::new(&[
                ("FILE_LAZY_OPEN", 1),
                ("WRITE_MODE", 2),
                ("NUM_CAPTURE", 1),
                (name, before),
                ("CAPTURE", 1),
            ]);
            let reason = idx(&port.base, name);
            let frame = port.frame(&zlib);
            assert_eq!(port.put(name, refused), None, "{name}");
            assert_eq!(int_stored(&frame, reason), Some(open), "{name}");
            assert_eq!(port.put(name, after), Some(after), "{name}");
            assert_eq!(int_stored(&frame, reason), None, "{name}");
        }
    }

    /// LayoutValid tells of the last layout verified, by an open
    /// (NDFileHDF5.cpp:213) or an XMLFileName put (:2106).
    #[test]
    fn an_opens_layout_verdict_yields_to_a_later_xml_file_name() {
        let mut port = FilePort::new(&[("AUTO_SAVE", 1)]);
        let valid = idx(&port.base, "HDF5_layoutValid");
        let frame = port.frame(&attr_frame(1));
        assert_eq!(int_stored(&frame, valid), Some(1));
        port.put_text("HDF5_layoutFilename", "/no/such/layout.xml");
        assert_eq!(int_stored(&frame, valid), None);
    }

    /// The totals are the close's, whatever the date of the open's posts
    /// before them.
    #[test]
    fn a_closes_totals_stand_over_a_put_made_during_its_open() {
        let port = FilePort::new(&[("WRITE_MODE", 2), ("NUM_CAPTURE", 1), ("CAPTURE", 1)]);
        let runtime = idx(&port.base, "HDF5_totalRuntime");
        let opened = [OpenPost::SwmrCbCounter(0)];
        port.proc.open_posts.lock().push(opened);
        let verdict = WriteVerdict::Accept(-1.0);
        port.proc
            .validate_float64(runtime, 0, -1.0, verdict, &port.base);
        let frame = port.frame(&attr_frame(1));
        assert!(matches!(
            last_stored(&frame, runtime),
            Some(ParamUpdate::Float64 { value, .. }) if *value > 0.0
        ));
    }

    /// `closeFile` posts RunTime, the time from the open to the close, and
    /// IOSpeed, the Mbit of the file's frames over it, with StorePerform or
    /// without (NDFileHDF5.cpp:1744-1751); a frame that leaves the file open
    /// posts neither.
    #[test]
    fn every_close_posts_the_files_run_time_and_speed() {
        type Settings<'a> = &'a [(&'a str, i32)];
        // (what closes, its settings, the frames of the file, the put after them)
        let closes: [(&str, Settings, usize, Option<(&str, i32)>); 5] = [
            ("AutoSave", &[("WRITE_MODE", 0), ("AUTO_SAVE", 1)], 1, None),
            (
                "NumCapture",
                &[("WRITE_MODE", 2), ("NUM_CAPTURE", 3), ("CAPTURE", 1)],
                3,
                None,
            ),
            (
                "Capture 0",
                &[("WRITE_MODE", 2), ("NUM_CAPTURE", 0), ("CAPTURE", 1)],
                2,
                Some(("CAPTURE", 0)),
            ),
            (
                "Capture 0 of a SWMR file",
                &[
                    ("HDF5_SWMRMode", 1),
                    ("WRITE_MODE", 2),
                    ("NUM_CAPTURE", 0),
                    ("CAPTURE", 1),
                ],
                2,
                Some(("CAPTURE", 0)),
            ),
            (
                "WriteFile",
                &[("WRITE_MODE", 1), ("NUM_CAPTURE", 2), ("CAPTURE", 1)],
                2,
                Some(("WRITE_FILE", 1)),
            ),
        ];
        for perform in [0, 1] {
            for (what, settings, frames, put) in closes {
                let mut port = FilePort::new(&[("HDF5_storePerformance", perform)]);
                for (name, value) in settings {
                    port.put(name, *value);
                }
                let names = ["HDF5_totalRuntime", "HDF5_totalIoSpeed"];
                let totals = names.map(|name| idx(&port.base, name));
                let posted = |sets: &[SideParam]| {
                    totals.map(|total| {
                        sets.iter().rev().find_map(|set| match set {
                            SideParam::Float64 { reason, value, .. } if *reason == total => {
                                Some(*value)
                            }
                            _ => None,
                        })
                    })
                };
                let mut steps = Vec::new();
                for i in 0..frames {
                    let sets = port.frame(&attr_frame(i as i32));
                    let sets: Vec<_> = sets.into_iter().filter_map(SideParam::of).collect();
                    steps.push(posted(&sets));
                }
                if let Some((name, value)) = put {
                    steps.push(posted(&port.write(name, value).side));
                }
                let closed = steps.pop().unwrap();
                assert!(steps.iter().all(|step| *step == [None; 2]), "{what}");
                let [Some(runtime), Some(speed)] = closed else {
                    panic!("StorePerform {perform}, {what}: {closed:?}");
                };
                let mbit = frames as f64 * 8.0 * 32.0 / (1024.0 * 1024.0);
                assert!(
                    runtime > 0.0 && (speed * runtime / mbit - 1.0).abs() < 1e-9,
                    "StorePerform {perform}, {what}: {runtime} s, {speed} Mbit/s"
                );
            }
        }
    }

    /// The columns of `timestamp` (NDFileHDF5.cpp:1579-1593): write time,
    /// period since the frame before or the open, run time since the first
    /// frame's start, and the speed over each of the two in Mbit/s of the
    /// uncompressed frame.
    #[test]
    fn the_performance_columns_hold_c_s_units() {
        let raw = ramp_u16(4, 5);
        let zlib = crate::codec::compress_zlib(&raw, 4).unwrap();
        for (swmr, frame) in [(false, &raw), (true, &raw), (false, &zlib), (true, &zlib)] {
            let what = format!("swmr={swmr} codec={}", frame.codec.is_some());
            let dir = tempfile::tempdir().unwrap();
            let path = dir.path().join("columns.h5");
            let mut w = Hdf5Writer::new();
            w.set_swmr_mode(swmr);
            w.set_num_capture(0);
            w.set_store_performance(true);
            let multi = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
            w.open_file(&path, multi, frame).unwrap();
            for _ in 0..3 {
                w.write_file(&Arc::new(frame.clone())).unwrap();
            }
            w.close_file().unwrap();
            let rows: Vec<f64> = H5File::open(&path)
                .unwrap()
                .dataset("entry/instrument/performance/timestamp")
                .unwrap()
                .read_raw()
                .unwrap();
            let close = |a: f64, b: f64| (a - b).abs() < 1e-9;
            let mbit = 8.0 * 40.0 / (1024.0 * 1024.0);
            assert_eq!(rows.len(), 15, "{what}");
            let mut run_before = None;
            for (i, row) in rows.chunks(5).enumerate() {
                let &[write, period, run, speed, mean] = row else {
                    unreachable!()
                };
                assert!(write > 0.0 && period > write, "{what} {i}: {row:?}");
                let run_wanted = run_before.map_or(write, |before| before + period);
                assert!(close(run, run_wanted), "{what} {i}: {row:?}");
                assert!(close(speed * period, mbit), "{what} {i}: {row:?}");
                let sum = (i + 1) as f64 * mbit;
                assert!(close(mean * run, sum), "{what} {i}: {row:?}");
                run_before = Some(run);
            }
        }
    }

    /// A frame is held in the check of the layout file it opens with; the name
    /// put meanwhile decides LayoutValid (:2104).
    #[test]
    fn a_layout_put_beside_an_open_has_the_last_verdict() {
        let xml = r#"<hdf5_layout><group name="entry"><dataset name="data" source="detector" det_default="true"/></group></hdf5_layout>"#;
        let mut port = FilePort::new(&[("AUTO_SAVE", 1)]);
        let valid = idx(&port.base, "HDF5_layoutValid");
        let spec = port._dir.path().join("layout.xml");
        std::fs::write(&spec, xml).unwrap();
        port.put_text("HDF5_layoutFilename", spec.to_str().unwrap());
        let frame = port.frame(&attr_frame(1));
        assert_eq!(int_stored(&frame, valid), Some(1), "with no put beside it");

        let FilePort { proc, base, .. } = &port;
        let frame = std::thread::scope(|scope| {
            let (held, release) = crate::test_util::hold_open(&spec);
            let frame =
                scope.spawn(|| proc.process_array(&Arc::new(attr_frame(2)), &NDArrayPool::new(0)));
            held.recv().unwrap();
            let missing = b"/no/such/layout.xml";
            let verdict = WriteVerdict::Accept(missing.to_vec());
            let reason = idx(base, "HDF5_layoutFilename");
            proc.validate_octet(reason, 0, missing, verdict, base);
            drop(release);
            frame.join().unwrap()
        });
        assert_eq!(int_stored(&frame.param_updates, valid), None);
    }

    /// A put's sets reach the port with no date, so what an open decided
    /// before an earlier put of the param is not among them.
    #[test]
    fn a_put_hands_on_no_post_older_than_a_put_of_its_param() {
        use ad_core_rs::plugin::runtime::SideParam;
        for put_since in [false, true] {
            let mut port = FilePort::new(&[]);
            let valid = idx(&port.base, "HDF5_layoutValid");
            let open = port.proc.open_posts.lock().writes.as_of();
            if put_since {
                port.put_text("HDF5_layoutFilename", "/no/such/layout.xml");
            }
            let verified = [OpenPost::Layout(true, "")];
            port.proc.open_posts.lock().push_at(&open, verified);

            let reason = idx(&port.base, "HDF5_storePerformance");
            let mut base = WritePort::new(&mut port.base);
            let verdict = WriteVerdict::Accept(1);
            let out = port.proc.validate_int32(reason, 0, 1, verdict, &mut base);
            let handed_on = out.side.iter().any(|set| match set {
                SideParam::Int32 { reason, .. } => *reason == valid,
                _ => false,
            });
            assert_eq!(handed_on, !put_since, "put since: {put_since}");
        }
    }

    /// What a frame queues while a put ends is taken by one of the two.
    #[test]
    fn a_frame_beside_an_ending_put_leaves_nothing_queued() {
        use std::sync::atomic::{AtomicUsize, Ordering};
        const ROUNDS: usize = 20_000;
        let (proc, _) = hdf5_port();
        let (started, framed) = (AtomicUsize::new(0), AtomicUsize::new(0));
        let reached = |count: &AtomicUsize, round| {
            while count.load(Ordering::Acquire) < round {
                std::thread::yield_now();
            }
        };
        let left = std::thread::scope(|scope| {
            scope.spawn(|| {
                for round in 1..=ROUNDS {
                    reached(&started, round);
                    proc.open_posts.lock().push([OpenPost::SwmrRunning(false)]);
                    proc.frame_posts();
                    framed.store(round, Ordering::Release);
                }
            });
            let mut left = 0;
            for round in 1..=ROUNDS {
                let put = PutPosts::begin(&proc.open_posts);
                started.store(round, Ordering::Release);
                put.end();
                reached(&framed, round);
                left += std::mem::take(&mut proc.open_posts.lock().posts).len();
            }
            left
        });
        assert_eq!(left, 0);
    }

    /// The flush thread and a frame both post the file's flush count, an open
    /// its 0; the 0 that ends a flush request must not end a later one.
    #[test]
    fn a_flush_count_yields_to_a_later_one_and_to_the_next_open() {
        let mut port = FilePort::new(&[
            ("HDF5_SWMRMode", 1),
            ("WRITE_MODE", 2),
            ("NUM_CAPTURE", 0),
            ("CAPTURE", 1),
        ]);
        let counter = idx(&port.base, "HDF5_SWMRCbCounter");
        let request = idx(&port.base, "HDF5_SWMRFlushNow");
        let frame = port.frame(&attr_frame(1));
        let writer = Arc::clone(&port.proc.ctrl.lock().writer);
        let flushed = || {
            let mut w = writer.lock();
            w.flush_swmr().unwrap();
            flush_sets(&w, Some(counter), Some(request))
        };

        assert_eq!(int_stored(&frame, counter), Some(0));
        let first = flushed();
        assert_eq!(int_stored(&frame, counter), Some(0), "each is posted");
        assert_eq!(int_stored(&first, counter), Some(1));
        reach_port(&first);
        assert_eq!(int_stored(&frame, counter), None, "the thread counted on");
        assert_eq!(int_stored(&first, request), Some(0));
        assert_eq!(port.put("HDF5_SWMRFlushNow", 1), Some(1));
        assert_eq!(int_stored(&first, request), None, "a later request");

        let second = flushed();
        assert_eq!(int_stored(&second, counter), Some(2));
        reach_port(&second);
        assert_eq!(int_stored(&first, counter), None);
        port.put("CAPTURE", 1);
        assert_eq!(int_stored(&second, counter), None, "the next file");
    }

    /// C stores the written 1 before it sets a refused start or flush back to
    /// 0 (NDPluginFile.cpp:803, :853; NDFileHDF5.cpp:1780, :2047): the busy
    /// record's put ends on that 0, though the param held 0 all along.
    #[test]
    fn a_refused_capture_or_flush_posts_the_zero_its_busy_record_waits_for() {
        use crate::test_util::{auto_save_to, publish, registered, wait_saved};
        let missing = temp_path("hdf5_refused_busy_missing").join("none/");
        for blocking in [0, 1] {
            let (handle, _rx, _jh) = registered(
                &format!("HDF5_REFUSED_BUSY_{blocking}"),
                Hdf5FileProcessor::new(),
            );
            let port = handle.port_runtime().port_handle();
            let p = &handle.ndarray_params;
            let flush = port
                .drv_user_create_blocking(&asyn_rs::port::DrvUserRequest::new(
                    "HDF5_SWMRFlushNow",
                    0,
                ))
                .unwrap()
                .reason;
            port.write_int32_blocking(handle.plugin_params.blocking_callbacks, 0, blocking)
                .unwrap();
            let posts = Arc::new(parking_lot::Mutex::new(Vec::new()));
            let _monitors = [p.capture, flush].map(|reason| {
                let log = Arc::clone(&posts);
                port.interrupts()
                    .register_sync_callback(
                        asyn_rs::interrupt::InterruptFilter {
                            reason: Some(reason),
                            ..Default::default()
                        },
                        move |iv| {
                            if let asyn_rs::param::ParamValue::Int32(v) = iv.value {
                                log.lock().push(v);
                            }
                        },
                    )
                    .unwrap()
            });
            let put = |reason, value| {
                let ok = port.write_int32_blocking(reason, 0, value).is_ok();
                assert!(handle.wait_params_applied(fact_budget::FACT_BUDGET));
                (ok, std::mem::take(&mut *posts.lock()))
            };
            let mode = |mode: NDFileMode| {
                port.write_int32_blocking(p.file_write_mode, 0, mode as i32)
                    .unwrap()
            };

            for m in [NDFileMode::Stream, NDFileMode::Capture, NDFileMode::Single] {
                mode(m);
                assert_eq!(put(p.capture, 1), (false, vec![0]), "no array, {m:?}");
            }
            assert_eq!(put(flush, 1), (false, vec![0]), "no open file");

            let path = temp_path(&format!("hdf5_refused_busy_{blocking}"));
            auto_save_to(&handle, &path);
            publish(&handle, &attr_frame(0));
            wait_saved(&handle, 1);
            assert_eq!(put(p.capture, 1), (false, vec![0]), "Single mode");

            mode(NDFileMode::Stream);
            assert_eq!(put(p.capture, 1), (true, vec![1]));
            assert_eq!(put(p.capture, 0), (true, vec![0]));
            port.submit_blocking(
                asyn_rs::request::RequestOp::OctetWrite {
                    data: missing.to_str().unwrap().into(),
                },
                asyn_rs::user::AsynUser::new(p.file_path),
            )
            .unwrap_err();
            assert_eq!(put(p.capture, 1), (false, vec![0]), "no such directory");
            std::fs::remove_file(&path).ok();
        }
    }

    /// C's flush thread clears SWMRFlushNow once it has flushed (:398); the
    /// port's later writes and the plugin's param changes go on meanwhile.
    #[test]
    fn the_flush_thread_clears_swmr_flush_now_after_the_flush() {
        use crate::test_util::{auto_save_to, publish, running, wait_saved};
        let proc = Hdf5FileProcessor::new();
        let writer = Arc::clone(&proc.ctrl.lock().writer);
        let (handle, _rx, _jh) = running("HDF5_FLUSH_THREAD", proc);
        let port = handle.port_runtime().port_handle();
        let reason = |name: &str| {
            port.drv_user_create_blocking(&asyn_rs::port::DrvUserRequest::new(name, 0))
                .unwrap()
                .reason
        };
        let read = |name: &str| port.read_int32_blocking(reason(name), 0).unwrap();
        let path = temp_path("hdf5_flush_thread");
        auto_save_to(&handle, &path);
        // A Single save leaves the frame a Stream capture opens on.
        publish(&handle, &attr_frame(0));
        wait_saved(&handle, 1);
        for (name, value) in [
            ("HDF5_SWMRMode", 1),
            ("WRITE_MODE", 2),
            ("NUM_CAPTURE", 0),
            ("CAPTURE", 1),
        ] {
            port.write_int32_blocking(reason(name), 0, value).unwrap();
        }
        publish(&handle, &attr_frame(1));
        wait_saved(&handle, 2);
        assert_eq!(read("HDF5_SWMRRunning"), 1);
        let counted = read("HDF5_SWMRCbCounter");

        let busy = writer.lock();
        port.write_int32_blocking(reason("HDF5_SWMRFlushNow"), 0, 1)
            .unwrap();
        assert!(
            handle.wait_params_applied(fact_budget::FACT_BUDGET),
            "the param change waited for the writer"
        );
        assert_eq!(read("HDF5_SWMRFlushNow"), 1, "cleared before the flush");
        drop(busy);
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while read("HDF5_SWMRFlushNow") != 0 {
            assert!(std::time::Instant::now() < deadline, "never cleared");
            std::thread::yield_now();
        }
        assert_eq!(read("HDF5_SWMRCbCounter"), counted + 1);
        port.write_int32_blocking(reason("CAPTURE"), 0, 0).unwrap();
        std::fs::remove_file(&path).ok();
    }

    /// A 4x4 UInt16 frame with uniqueId `i` and the NDAttribute `A` = `i`.
    fn attr_frame(i: i32) -> NDArray {
        let mut arr = NDArray::with_data(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataBuffer::from_vec::<u16>(vec![i as u16; 16]),
        );
        arr.unique_id = i;
        arr.attributes.add(NDAttribute::new_static(
            "A",
            "frame index",
            NDAttrSource::Driver,
            NDAttrValue::Int32(i),
        ));
        arr
    }

    fn int_write(
        proc: &Hdf5FileProcessor,
        base: &mut asyn_rs::port::PortDriverBase,
        name: &str,
        v: i32,
    ) -> WriteVerdict<i32> {
        proc.validate_int32(
            idx(base, name),
            0,
            v,
            WriteVerdict::Accept(v),
            &mut ad_core_rs::plugin::runtime::WritePort::new(base),
        )
        .verdict
    }

    fn refused(v: WriteVerdict<i32>) -> bool {
        matches!(v, WriteVerdict::Refuse { .. })
    }

    /// The processor's writer, opened as a Capture flush or a Single write
    /// opens it: the file base holds no Stream and the port lock is free.
    fn open_capture_file(proc: &Hdf5FileProcessor, path: &Path, num_capture: i32) {
        let writer = Arc::clone(&proc.ctrl.lock().writer);
        let mut w = writer.lock();
        w.set_num_capture(num_capture);
        w.open_file(
            path,
            NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
            &attr_frame(0),
        )
        .unwrap();
        assert!(!proc.ctrl.lock().file_base.is_open());
    }

    fn capture_write(proc: &Hdf5FileProcessor, frames: std::ops::Range<i32>) {
        let writer = Arc::clone(&proc.ctrl.lock().writer);
        for i in frames {
            writer.lock().write_file(&Arc::new(attr_frame(i))).unwrap();
        }
    }

    fn capture_close(proc: &Hdf5FileProcessor) {
        let writer = Arc::clone(&proc.ctrl.lock().writer);
        writer.lock().close_file().unwrap();
    }

    /// C refuses StoreAttr while `this->file != 0` (NDFileHDF5.cpp:1909-1914),
    /// which holds for a Capture flush's file: every frame keeps its row.
    #[test]
    fn store_attributes_is_refused_while_a_capture_file_is_open() {
        let (proc, mut base) = hdf5_port();
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("store_attr.h5");
        open_capture_file(&proc, &path, 6);
        capture_write(&proc, 0..2);
        assert!(refused(int_write(
            &proc,
            &mut base,
            "HDF5_storeAttributes",
            0
        )));
        capture_write(&proc, 2..4);
        assert!(refused(int_write(
            &proc,
            &mut base,
            "HDF5_storeAttributes",
            1
        )));
        capture_write(&proc, 4..6);
        capture_close(&proc);
        let h5 = H5File::open(&path).unwrap();
        let rows = |name: &str| -> Vec<i32> {
            h5.dataset(&format!("entry/instrument/NDAttributes/{name}"))
                .unwrap()
                .read_raw()
                .unwrap()
        };
        assert_eq!(rows("A"), [0, 1, 2, 3, 4, 5]);
        assert_eq!(rows("NDArrayUniqueId"), [0, 1, 2, 3, 4, 5]);
    }

    /// StorePerform cleared while a Capture file is written: C refuses it
    /// and writes every timing row at close (NDFileHDF5.cpp:1666).
    #[test]
    fn store_performance_is_refused_while_a_capture_file_is_open() {
        let (proc, mut base) = hdf5_port();
        assert_eq!(
            int_write(&proc, &mut base, "HDF5_storePerformance", 1),
            WriteVerdict::Accept(1)
        );
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("store_perf.h5");
        open_capture_file(&proc, &path, 4);
        capture_write(&proc, 0..3);
        assert!(refused(int_write(
            &proc,
            &mut base,
            "HDF5_storePerformance",
            0
        )));
        capture_write(&proc, 3..4);
        capture_close(&proc);
        let h5 = H5File::open(&path).unwrap();
        let ts = h5
            .dataset("entry/instrument/performance/timestamp")
            .unwrap();
        assert_eq!(ts.shape().unwrap(), [4, 5]);
    }

    /// C takes SWMRFlushNow for any open file (`this->file != 0`,
    /// NDFileHDF5.cpp:2039-2045), a Capture-mode SWMR file included.
    #[test]
    fn swmr_flush_now_is_taken_while_a_capture_swmr_file_is_open() {
        let (proc, mut base) = hdf5_port();
        int_write(&proc, &mut base, "HDF5_SWMRMode", 1);
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("swmr_flush.h5");
        open_capture_file(&proc, &path, 4);
        capture_write(&proc, 0..1);
        assert_eq!(
            int_write(&proc, &mut base, "HDF5_SWMRFlushNow", 1),
            WriteVerdict::Accept(1)
        );
        capture_close(&proc);
        assert!(refused(int_write(&proc, &mut base, "HDF5_SWMRFlushNow", 1)));
    }

    /// Every other setting C refuses on `this->file != 0` (NDFileHDF5.cpp:
    /// 1764-2076), refused while a Capture file is open and taken once the
    /// writer has closed it.
    #[test]
    fn every_file_shaping_write_waits_for_the_capture_file_to_close() {
        let (proc, mut base) = hdf5_port();
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("shaping.h5");
        let writes = [
            ("HDF5_nExtraDims", 1),
            ("HDF5_nColChunks", 2),
            ("HDF5_nRowChunks", 2),
            ("HDF5_nFramesChunks", 2),
            ("HDF5_chunkSize2", 2),
            ("HDF5_extraDimSizeN", 2),
            ("HDF5_extraDimChunkN", 2),
            ("HDF5_compressionType", COMPRESS_ZLIB),
            ("HDF5_nbitsPrecision", 4),
            ("HDF5_nbitsOffset", 2),
            ("HDF5_szipNumPixels", 8),
            ("HDF5_zCompressLevel", 3),
            ("HDF5_zstdLevel", 5),
        ];
        open_capture_file(&proc, &path, 2);
        capture_write(&proc, 0..1);
        for (name, v) in writes {
            assert!(refused(int_write(&proc, &mut base, name, v)), "{name}");
        }
        capture_close(&proc);
        for (name, v) in writes {
            assert_eq!(
                int_write(&proc, &mut base, name, v),
                WriteVerdict::Accept(v),
                "{name}"
            );
        }
    }

    /// A Stream's close clears the file base's open state before the writer
    /// closes (file_base.rs `close_stream_io`); the writer's file is open, and
    /// the write refused, until that close has finished.
    #[test]
    fn a_stream_refuses_until_the_writer_has_closed_its_file() {
        let (proc, mut base) = hdf5_port();
        let dir = tempfile::tempdir().unwrap();
        let file_path = [dir.path().as_os_str().as_encoded_bytes(), b"/"].concat();
        for (name, value) in [
            ("FILE_PATH", &file_path[..]),
            ("FILE_NAME", b"stream"),
            ("FILE_TEMPLATE", b"%s%s.h5"),
        ] {
            proc.validate_octet(
                idx(&base, name),
                0,
                value,
                WriteVerdict::Accept(value.to_vec()),
                &base,
            );
            base.set_string_param(idx(&base, name), 0, value).unwrap();
        }
        int_write(&proc, &mut base, "WRITE_MODE", 2);
        int_write(&proc, &mut base, "NUM_CAPTURE", 2);
        proc.ctrl.lock().latest_array = Some(Arc::new(attr_frame(0)));
        assert_eq!(
            int_write(&proc, &mut base, "CAPTURE", 1),
            WriteVerdict::Accept(1)
        );
        assert!(proc.ctrl.lock().file_base.is_open());
        // Where `close_stream_io` leaves the base while the writer's close runs.
        proc.ctrl.lock().file_base.writer_aborted();
        assert!(refused(int_write(
            &proc,
            &mut base,
            "HDF5_storeAttributes",
            0
        )));
        capture_close(&proc);
        assert_eq!(
            int_write(&proc, &mut base, "HDF5_storeAttributes", 0),
            WriteVerdict::Accept(0)
        );
    }

    /// The writer's open state ends with the file however the file ends: a
    /// refused open, a close that fails partway, and an abort on a frame.
    #[test]
    fn a_failed_open_a_failed_close_and_an_abort_end_the_open_state() {
        let dir = tempfile::tempdir().unwrap();
        let multi = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;

        let mut w = Hdf5Writer::new();
        let open = w.file_open.clone();
        w.set_layout_filename(dir.path().join("missing.xml").to_str().unwrap());
        assert!(
            w.open_file(&dir.path().join("refused.h5"), multi, &attr_frame(0))
                .is_err()
        );
        assert!(!open.is_held(), "refused open");

        let (mut w, layout) = writer_whose_close_fails(&dir.path().join("close.h5"));
        let open = w.file_open.clone();
        assert!(open.is_held());
        assert!(w.close_file().is_err());
        assert!(!open.is_held(), "failed close");
        std::fs::remove_file(&layout).ok();

        let mut w = Hdf5Writer::new();
        let open = w.file_open.clone();
        w.set_pos_running(true);
        w.open_file(&dir.path().join("abort.h5"), multi, &attr_frame(0))
            .unwrap();
        assert!(open.is_held());
        let aborted = w.write_file(&Arc::new(attr_frame(1)));
        assert!(matches!(aborted, Err(ADError::Aborted(_))), "{aborted:?}");
        assert!(!open.is_held(), "abort");
    }

    /// The settings store as a write the open did not see leaves it: what a
    /// Stream close or a port write racing the claim would hand the writer.
    fn store_write(w: &Hdf5Writer, f: impl FnOnce(&mut Hdf5Settings)) {
        w.settings().update(f);
    }

    /// A SWMR file closed with no frame reads the fill its dataset was
    /// created with; C uses FillValue only at open (NDFileHDF5.cpp:3491-3495).
    #[test]
    fn a_frameless_swmr_file_pads_with_the_fill_it_opened_with() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("fill.h5");
        let mut w = Hdf5Writer::new();
        w.set_swmr_mode(true);
        w.set_fill_value(5.0);
        w.set_num_capture(0);
        w.open_file(
            &path,
            NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
            &attr_frame(0),
        )
        .unwrap();
        store_write(&w, |s| s.set_fill_value(9.0));
        w.close_file().unwrap();
        let h5 = H5File::open(&path).unwrap();
        let data: Vec<u16> = h5
            .dataset("entry/instrument/detector/data")
            .unwrap()
            .read_raw()
            .unwrap();
        assert_eq!(data, [5; 16]);
    }

    /// StoreAttr and StorePerform are the open's: a frame and the close use
    /// them, not a value written since.
    #[test]
    fn frames_and_the_close_store_what_the_open_read() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("open_settings.h5");
        let mut w = Hdf5Writer::new();
        w.set_store_attributes(true);
        w.set_store_performance(true);
        w.set_num_capture(4);
        w.open_file(
            &path,
            NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
            &attr_frame(0),
        )
        .unwrap();
        for i in 0..2 {
            w.write_file(&Arc::new(attr_frame(i))).unwrap();
        }
        store_write(&w, |s| {
            s.set_store_attributes(false);
            s.set_store_performance(false);
        });
        for i in 2..4 {
            w.write_file(&Arc::new(attr_frame(i))).unwrap();
        }
        w.close_file().unwrap();
        let h5 = H5File::open(&path).unwrap();
        let a: Vec<i32> = h5
            .dataset("entry/instrument/NDAttributes/A")
            .unwrap()
            .read_raw()
            .unwrap();
        assert_eq!(a, [0, 1, 2, 3]);
        let ts = h5
            .dataset("entry/instrument/performance/timestamp")
            .unwrap();
        assert_eq!(ts.shape().unwrap(), [4, 5]);
    }

    /// HDF5_dimAttDatasets is fixed at open, as nExtraDims and posRunning
    /// are: the attribute rows follow the detector dataset the open chose.
    /// C reads it again per frame (NDFileHDF5.cpp:1393) and misaligns rows;
    /// not copied.
    #[test]
    fn dim_att_datasets_is_fixed_at_open() {
        let dir = tempfile::tempdir().unwrap();
        let xml = dir.path().join("dest.xml");
        std::fs::write(
            &xml,
            r#"<hdf5_layout>
              <global name="detector_data_destination" ndattribute="dest"/>
              <group name="entry">
                <dataset name="data1" source="detector" det_default="true"/>
                <dataset name="data2" source="detector"/>
                <group name="NDAttributes" ndattr_default="true"/>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();
        let mk = |v: f64, dest: &str| {
            let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
            for (name, value) in [
                ("AcqT", NDAttrValue::Float64(v)),
                ("dest", NDAttrValue::String(dest.into())),
            ] {
                arr.attributes.add(NDAttribute::new_static(
                    name,
                    "",
                    NDAttrSource::Driver,
                    value,
                ));
            }
            arr
        };
        for (at_open, want) in [(true, vec![1.0, 3.0]), (false, vec![1.0, 2.0, 3.0])] {
            let path = dir.path().join(format!("dimatt_{at_open}.h5"));
            let mut w = Hdf5Writer::new();
            w.set_num_capture(3);
            w.set_dim_att_datasets(at_open);
            w.set_layout_filename(xml.to_str().unwrap());
            w.open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &mk(0.5, ""),
            )
            .unwrap();
            w.write_file(&Arc::new(mk(1.0, ""))).unwrap();
            store_write(&w, |s| s.set_dim_att_datasets(!at_open));
            w.write_file(&Arc::new(mk(2.0, "/entry/data2"))).unwrap();
            w.write_file(&Arc::new(mk(3.0, ""))).unwrap();
            w.close_file().unwrap();
            let h5 = H5File::open(&path).unwrap();
            let acq: Vec<f64> = h5
                .dataset("entry/NDAttributes/AcqT")
                .unwrap()
                .read_raw()
                .unwrap();
            assert_eq!(acq, want, "dimAttDatasets {at_open} at open");
        }
    }

    /// A multi-frame file takes at least one frame per chunk, as C's
    /// configureDims clamps nFramesChunks (NDFileHDF5.cpp:3266-3274).
    #[test]
    fn n_frames_chunks_zero_chunks_one_frame() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("chunk0.h5");
        let mut w = Hdf5Writer::new();
        w.set_n_frames_chunks(0);
        w.set_num_capture(2);
        w.open_file(
            &path,
            NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
            &attr_frame(0),
        )
        .unwrap();
        w.write_file(&Arc::new(attr_frame(0))).unwrap();
        w.close_file().unwrap();
        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(ds.chunk_dims(), Some(vec![1, 4, 4]));
    }

    /// A setting written while an open runs does not reach that file: C
    /// reads the chunk and compression groups once each (NDFileHDF5.cpp:
    /// 3246-3283, :3316-3346). The write lands inside `load_layout`, ahead of
    /// the NBIT readback in `configure_compression`; read there, nFramesChunks
    /// 0 made a 0 chunk rust-hdf5 refuses, and the open failed.
    #[test]
    fn a_setting_written_during_the_open_does_not_reach_its_file() {
        let dir = tempfile::tempdir().unwrap();
        let spec = dir.path().join("layout.xml");
        let xml = r#"<hdf5_layout><group name="entry"><dataset name="data" source="detector" det_default="true"/></group></hdf5_layout>"#;
        std::fs::write(&spec, xml).unwrap();
        let mut w = Hdf5Writer::new();
        w.set_layout_filename(spec.to_str().unwrap());
        w.set_compression_type(COMPRESS_NBIT);
        w.set_nbit_precision(12);
        w.set_n_frames_chunks(2);
        w.set_num_capture(4);
        let store = w.settings();
        // verify_layout reads the file twice, load_layout once.
        crate::test_util::at_open(&spec, 2, move || store.update(|s| s.set_n_frames_chunks(0)));
        let path = dir.path().join("mid_open.h5");
        let opened = w.open_file(
            &path,
            NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
            &attr_frame(0),
        );
        assert_eq!(w.settings().get(|s| s.chunk.n_frames_chunks), 0);
        opened.unwrap();
        w.write_file(&Arc::new(attr_frame(0))).unwrap();
        w.close_file().unwrap();
        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/data").unwrap();
        assert_eq!(ds.chunk_dims(), Some(vec![2, 4, 4]));
    }

    /// C's configureDims reads flushNthFrame and raises it to nFramesChunks
    /// under the port lock (NDFileHDF5.cpp:3278-3284), so a FlushNthFrame
    /// written during the open stands. The write lands after the claim's
    /// copy, in verify_layout's second read of the layout.
    #[test]
    fn flush_nth_frame_written_during_the_open_is_kept() {
        let dir = tempfile::tempdir().unwrap();
        let spec = dir.path().join("layout.xml");
        let xml = r#"<hdf5_layout><group name="entry"><dataset name="data" source="detector" det_default="true"/></group></hdf5_layout>"#;
        std::fs::write(&spec, xml).unwrap();
        let mut w = Hdf5Writer::new();
        w.set_layout_filename(spec.to_str().unwrap());
        w.set_n_frames_chunks(2);
        w.set_flush_nth_frame(0);
        w.set_num_capture(4);
        let store = w.settings();
        crate::test_util::at_open(&spec, 1, move || {
            store.update(|s| s.set_flush_nth_frame(10))
        });
        let path = dir.path().join("flush_mid_open.h5");
        let opened = w.open_file(
            &path,
            NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
            &attr_frame(0),
        );
        opened.unwrap();
        assert_eq!(w.settings().get(|s| s.flush_nth_frame), 10);
        assert!(
            !posted(&w)
                .iter()
                .any(|p| matches!(p, OpenPost::FlushNthFrame(_)))
        );
        w.close_file().unwrap();
    }

    /// A four-element UInt8 frame carrying `attrs`.
    fn attrs_frame(attrs: &[(&str, NDAttrValue)]) -> NDArray {
        let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
        for (n, v) in attrs {
            arr.attributes.add(NDAttribute::new_static(
                *n,
                "",
                NDAttrSource::Driver,
                v.clone(),
            ));
        }
        arr
    }

    /// The lines the writer printed since the last call.
    fn printed(w: &Hdf5Writer) -> Vec<(TraceMask, String)> {
        std::mem::take(&mut w.open_posts.lock().lines)
    }

    /// Opens a capture file on `layout` (none: the default) with `frame`,
    /// writes it twice and closes, each step succeeding.
    fn capture_twice(path: &Path, layout: Option<&Path>, swmr: bool, frame: NDArray) -> Hdf5Writer {
        let mut w = Hdf5Writer::new();
        w.set_num_capture(0);
        w.set_swmr_mode(swmr);
        w.set_store_attributes(true);
        w.set_store_performance(true);
        if let Some(layout) = layout {
            w.set_layout_filename(layout.to_str().unwrap());
        }
        w.open_file(
            path,
            NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
            &frame,
        )
        .unwrap();
        let frame = Arc::new(frame);
        w.write_file(&frame).unwrap();
        w.write_file(&frame).unwrap();
        w.close_file().unwrap();
        w
    }

    /// C's createHardLinks prints a link it cannot make and goes on
    /// (NDFileHDF5.cpp:739-742): the open and the close keep every other
    /// object, the element attributes included.
    #[test]
    fn a_hardlink_to_a_missing_object_is_printed_and_left_out() {
        let dir = tempfile::tempdir().unwrap();
        let xml = dir.path().join("layout.xml");
        std::fs::write(
            &xml,
            r#"<hdf5_layout>
              <group name="entry">
                <attribute name="GainAtOpen" source="ndattribute" ndattribute="Gain" when="OnFileOpen"/>
                <attribute name="GainAtClose" source="ndattribute" ndattribute="Gain" when="OnFileClose"/>
                <group name="data">
                  <dataset name="data" source="detector" det_default="true"/>
                  <hardlink name="I0" target="/entry/NDAttributes/I0"/>
                </group>
                <group name="NDAttributes" ndattr_default="true"/>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();
        for swmr in [false, true] {
            let path = dir.path().join(format!("link_{swmr}.h5"));
            let frame = attrs_frame(&[("Gain", NDAttrValue::Int32(7))]);
            let w = capture_twice(&path, Some(&xml), swmr, frame);
            assert_eq!(
                printed(&w),
                [(
                    TraceMask::ERROR,
                    "NDFileHDF5::createHardLinks error creating hard link from: \
                     /entry/NDAttributes/I0 to /entry/data/I0\n"
                        .to_owned()
                )],
                "swmr={swmr}"
            );
            let h5 = H5File::open(&path).unwrap();
            assert_eq!(
                h5.dataset("entry/data/data").unwrap().shape().unwrap(),
                [2, 4],
                "swmr={swmr}"
            );
            assert!(h5.dataset("entry/data/I0").is_err(), "swmr={swmr}");
            let mut attrs = h5
                .root_group()
                .group("entry")
                .unwrap()
                .attr_names()
                .unwrap();
            attrs.sort();
            assert_eq!(attrs, ["GainAtClose", "GainAtOpen"], "swmr={swmr}");
        }
    }

    /// A constant dataset C cannot make prints writeH5dset*'s ERROR line,
    /// then createTree's WARNING, and the open goes on to the next
    /// (NDFileHDF5.cpp:826-1000, :678-685).
    #[test]
    fn a_constant_dataset_that_cannot_be_made_is_printed_and_left_out() {
        let dir = tempfile::tempdir().unwrap();
        let xml = dir.path().join("layout.xml");
        std::fs::write(
            &xml,
            r#"<hdf5_layout>
              <group name="entry">
                <dataset name="data" source="detector" det_default="true"/>
                <dataset name="no/group" source="constant" value="1" type="int"/>
                <dataset name="no/float" source="constant" value="1.5" type="float"/>
                <dataset name="no/text" source="constant" value="a" type="string"/>
                <dataset name="kept" source="constant" value="2" type="int"/>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();
        let left_out = |function: &str, what: &str, name: &str| {
            [
                (
                    TraceMask::ERROR,
                    format!("NDFileHDF5::{function} unable to create {what}: {name}\n"),
                ),
                (
                    TraceMask::WARNING,
                    format!(
                        "NDFileHDF5::createTree Failed to create dataset: {name}. Continuing to next.\n"
                    ),
                ),
            ]
        };
        for swmr in [false, true] {
            let path = dir.path().join(format!("const_{swmr}.h5"));
            let w = capture_twice(&path, Some(&xml), swmr, attrs_frame(&[]));
            let mut want: Vec<_> = left_out("writeH5dsetFloat64", "dataset", "no/float").into();
            want.extend(left_out("writeH5dsetInt32", "dataset", "no/group"));
            want.extend(left_out("writeH5dsetStr", "constant dataset", "no/text"));
            assert_eq!(printed(&w), want, "swmr={swmr}");
            let h5 = H5File::open(&path).unwrap();
            let kept: Vec<i32> = h5.dataset("entry/kept").unwrap().read_raw().unwrap();
            assert_eq!(kept, [2], "swmr={swmr}");
            assert!(h5.dataset("entry/no/group").is_err(), "swmr={swmr}");
        }
    }

    /// With no default attribute group C warns and makes no performance
    /// dataset (NDFileHDF5.cpp:2624-2632).
    #[test]
    fn no_default_attribute_group_warns_and_makes_no_performance_dataset() {
        let dir = tempfile::tempdir().unwrap();
        let xml = dir.path().join("layout.xml");
        std::fs::write(
            &xml,
            r#"<hdf5_layout auto_ndattr_default="false"><group name="entry">
              <dataset name="data" source="detector" det_default="true"/>
            </group></hdf5_layout>"#,
        )
        .unwrap();
        for swmr in [false, true] {
            let path = dir.path().join(format!("noperf_{swmr}.h5"));
            let w = capture_twice(&path, Some(&xml), swmr, attrs_frame(&[]));
            assert_eq!(
                printed(&w),
                [(
                    TraceMask::WARNING,
                    "NDFileHDF5::writePerformanceDataset No default attribute group defined.\n"
                        .to_owned()
                )],
                "swmr={swmr}"
            );
            let h5 = H5File::open(&path).unwrap();
            let names = h5.dataset_names().unwrap();
            assert!(
                !names.iter().any(|n| n.ends_with("timestamp")),
                "swmr={swmr} {names:?}"
            );
        }
    }

    /// An abort keeps what C's file holds at that point: the element
    /// attributes C writes at open (NDFileHDF5.cpp:303), on a group and on an
    /// attribute dataset, and the one fill element of an attribute dataset
    /// never written (NDFileHDF5AttributeDataset.cpp:251-255).
    #[test]
    fn an_aborted_file_keeps_what_the_open_wrote() {
        let dir = tempfile::tempdir().unwrap();
        let xml = dir.path().join("layout.xml");
        std::fs::write(
            &xml,
            r#"<hdf5_layout>
              <group name="entry">
                <attribute name="GainAtOpen" source="ndattribute" ndattribute="Gain" when="OnFileOpen"/>
                <attribute name="GainAtClose" source="ndattribute" ndattribute="Gain" when="OnFileClose"/>
                <dataset name="data" source="detector" det_default="true"/>
                <group name="NDAttributes" ndattr_default="true">
                  <dataset name="GainEnd" source="ndattribute" ndattribute="GainE" when="OnFileClose">
                    <attribute name="AtOpen" source="ndattribute" ndattribute="Gain" when="OnFileOpen"/>
                  </dataset>
                </group>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();
        for swmr in [false, true] {
            let path = dir.path().join(format!("abort_{swmr}.h5"));
            let mut w = Hdf5Writer::new();
            w.set_swmr_mode(swmr);
            w.set_store_attributes(true);
            w.set_layout_filename(xml.to_str().unwrap());
            w.set_n_extra_dims(1);
            w.set_extra_dim_size(0, 2);
            w.set_extra_dim_size(1, 3);
            w.set_num_capture(6);
            w.set_pos_running(true);
            w.set_pos_name(0, "PosN");
            w.set_pos_name(1, "PosX");
            let at = |n: i32| {
                attrs_frame(&[
                    ("Gain", NDAttrValue::Int32(7)),
                    ("GainE", NDAttrValue::Int32(8)),
                    ("PosN", NDAttrValue::Int32(n)),
                    ("PosX", NDAttrValue::Int32(0)),
                ])
            };
            w.open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &at(0),
            )
            .unwrap();
            w.write_file(&Arc::new(at(0))).unwrap();
            let e = w.write_file(&Arc::new(at(5))).unwrap_err();
            assert!(e.is_aborted(), "swmr={swmr}");
            let h5 = H5File::open(&path).unwrap();
            let entry = h5.root_group().group("entry").unwrap();
            assert_eq!(entry.attr_names().unwrap(), ["GainAtOpen"], "swmr={swmr}");
            let end = h5.dataset("entry/NDAttributes/GainEnd").unwrap();
            assert_eq!(end.read_raw::<i32>().unwrap(), [0], "swmr={swmr}");
            assert_eq!(
                end.attr("AtOpen").unwrap().read_numeric::<i32>().unwrap(),
                7,
                "swmr={swmr}"
            );
        }
    }

    /// A frame refused before its write (a non-string destination, C
    /// NDFileHDF5.cpp:1467-1473) has merged its values into `pFileAttributes`
    /// already (:1437); C's OnFileClose element attribute and OnFileClose
    /// dataset both read them at the close (:1661-1663).
    fn assert_on_file_close_agrees_after_a_refused_frame(swmr: bool) {
        let dir = tempfile::tempdir().unwrap();
        let xml = dir.path().join("layout.xml");
        std::fs::write(
            &xml,
            r#"<hdf5_layout>
              <global name="detector_data_destination" ndattribute="dest"/>
              <group name="entry">
                <attribute name="GainAtClose" source="ndattribute" ndattribute="Gain" when="OnFileClose"/>
                <dataset name="data" source="detector" det_default="true"/>
                <group name="NDAttributes" ndattr_default="true">
                  <dataset name="GainEnd" source="ndattribute" ndattribute="Gain" when="OnFileClose"/>
                </group>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();
        let path = dir.path().join(format!("refused_{swmr}.h5"));
        let mut w = Hdf5Writer::new();
        w.set_num_capture(0);
        w.set_swmr_mode(swmr);
        w.set_store_attributes(true);
        w.set_layout_filename(xml.to_str().unwrap());
        let ok = attrs_frame(&[("Gain", NDAttrValue::Int32(1))]);
        let bad = attrs_frame(&[
            ("Gain", NDAttrValue::Int32(2)),
            ("dest", NDAttrValue::Int32(0)),
        ]);
        w.open_file(&path, NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE, &ok)
            .unwrap();
        w.write_file(&Arc::new(ok)).unwrap();
        assert!(w.write_file(&Arc::new(bad)).is_err(), "swmr={swmr}");
        w.close_file().unwrap();
        let h5 = H5File::open(&path).unwrap();
        assert_eq!(
            h5.dataset("entry/data").unwrap().shape().unwrap(),
            [1, 4],
            "swmr={swmr}"
        );
        let entry = h5.root_group().group("entry").unwrap();
        let attr = entry
            .attr("GainAtClose")
            .unwrap()
            .read_numeric::<i32>()
            .unwrap();
        let ds: Vec<i32> = h5
            .dataset("entry/NDAttributes/GainEnd")
            .unwrap()
            .read_raw()
            .unwrap();
        assert_eq!((attr, ds), (2, vec![2]), "swmr={swmr}");
    }

    #[test]
    fn on_file_close_attributes_agree_after_a_refused_frame() {
        assert_on_file_close_agrees_after_a_refused_frame(false);
    }

    /// C checks every frame's destination, SWMR or not (NDFileHDF5.cpp:
    /// 1449-1474).
    #[test]
    fn swmr_refuses_a_frame_whose_destination_is_not_a_string() {
        assert_on_file_close_agrees_after_a_refused_frame(true);
    }

    /// An attribute dataset C's H5Dcreate2 refuses leaves only itself out
    /// (NDFileHDF5.cpp:2799-2827): a name taken by another NDAttribute's
    /// dataset, and a name no group holds.
    #[test]
    fn an_attribute_dataset_that_cannot_be_made_is_printed_and_left_out() {
        let dir = tempfile::tempdir().unwrap();
        let xml = dir.path().join("layout.xml");
        std::fs::write(
            &xml,
            r#"<hdf5_layout>
              <group name="entry">
                <dataset name="data" source="detector" det_default="true"/>
                <group name="NDAttributes" ndattr_default="true">
                  <dataset name="Temp" source="ndattribute" ndattribute="TempPV"/>
                </group>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();
        let cases = [
            (
                "collision",
                Some(&xml),
                "entry/NDAttributes",
                vec![
                    ("Temp", NDAttrValue::Float64(1.5)),
                    ("TempPV", NDAttrValue::Float64(2.5)),
                    ("Zzz", NDAttrValue::Float64(9.0)),
                ],
                "entry/NDAttributes/Temp",
            ),
            (
                "slash",
                None,
                "entry/instrument/NDAttributes",
                vec![
                    ("a/b", NDAttrValue::Float64(1.5)),
                    ("Zzz", NDAttrValue::Float64(9.0)),
                ],
                "entry/instrument/NDAttributes/a/b",
            ),
        ];
        for (case, layout, group, attrs, refused) in cases {
            for swmr in [false, true] {
                let path = dir.path().join(format!("{case}_{swmr}.h5"));
                let w = capture_twice(
                    &path,
                    layout.map(|p| p.as_path()),
                    swmr,
                    attrs_frame(&attrs),
                );
                let lines = printed(&w);
                assert_eq!(lines.len(), 1, "{case} swmr={swmr}: {lines:?}");
                assert_eq!(lines[0].0, TraceMask::WARNING, "{case} swmr={swmr}");
                assert!(
                    lines[0].1.starts_with(&format!(
                        "NDFileHDF5::createAttributeDataset unable to create dataset: /{refused}"
                    )),
                    "{case} swmr={swmr}: {lines:?}"
                );
                let h5 = H5File::open(&path).unwrap();
                let read = |name: &str| -> Vec<f64> {
                    h5.dataset(&format!("{group}/{name}"))
                        .unwrap_or_else(|e| panic!("{case} swmr={swmr} {name}: {e}"))
                        .read_raw()
                        .unwrap()
                };
                assert_eq!(read("Zzz"), [9.0, 9.0], "{case} swmr={swmr}");
                if case == "collision" {
                    assert_eq!(read("Temp"), [1.5, 1.5], "{case} swmr={swmr}");
                }
                let ids: Vec<i32> = h5
                    .dataset(&format!("{group}/NDArrayUniqueId"))
                    .unwrap()
                    .read_raw()
                    .unwrap();
                assert_eq!(ids.len(), 2, "{case} swmr={swmr}");
                assert!(
                    h5.dataset_names()
                        .unwrap()
                        .iter()
                        .any(|n| n.ends_with("timestamp")),
                    "{case} swmr={swmr}"
                );
            }
        }
    }

    #[test]
    fn a_bad_layout_file_is_kept_and_refused_as_c_write_octet_does() {
        let (proc, base) = hdf5_port();
        let xml = idx(&base, "HDF5_layoutFilename");
        let dir = tempfile::tempdir().unwrap();
        let junk = dir.path().join("junk.xml");
        std::fs::write(&junk, "<hdf5_layout><group").unwrap();
        let v = |value: &str| {
            proc.validate_octet(
                xml,
                0,
                value.as_bytes(),
                WriteVerdict::Accept(value.into()),
                &base,
            )
            .verdict
        };
        let refused = |value: &str| WriteVerdict::Refuse {
            keep: value.as_bytes().to_vec(),
            message: format!("NDFileHDF5:writeOctet: status=3, function={xml}, value={value}"),
        };

        assert_eq!(v(""), WriteVerdict::Accept(Vec::new()));
        assert_eq!(v("/nonexistent.xml"), refused("/nonexistent.xml"));
        let junk = junk.to_str().unwrap();
        assert_eq!(v(junk), refused(junk));
        assert_eq!(
            v("<?xml version=\"1.0\"?><bad"),
            refused("<?xml version=\"1.0\"?><bad")
        );

        // verifyLayoutXMLFile (:2145-2174) sets both params inside the write.
        let side = |value: &str| {
            proc.validate_octet(
                xml,
                0,
                value.as_bytes(),
                WriteVerdict::Accept(value.into()),
                &base,
            )
            .side
        };
        let set = |valid, msg: &str| {
            vec![
                ad_core_rs::plugin::runtime::SideParam::Int32 {
                    reason: idx(&base, "HDF5_layoutValid"),
                    addr: 0,
                    value: valid,
                },
                ad_core_rs::plugin::runtime::SideParam::Octet {
                    reason: idx(&base, "HDF5_layoutErrorMsg"),
                    addr: 0,
                    value: msg.into(),
                },
            ]
        };
        assert_eq!(side(""), set(1, "Default layout selected"));
        assert_eq!(
            side("/nonexistent.xml"),
            set(0, "XML description file cannot be opened")
        );
        assert_eq!(side(junk), set(0, "XML description file parser error"));
        let good = dir.path().join("good.xml");
        std::fs::write(&good, DEFAULT_LAYOUT_XML).unwrap();
        assert_eq!(side(good.to_str().unwrap()), set(1, ""));
    }

    /// C verifyLayoutXMLFile asks libxml only whether the document is well
    /// formed (NDFileHDF5.cpp:2163-2174): `<foo/>` passes, and the open then
    /// fails in createFileLayout, which finds no `<hdf5_layout>` (:279-284).
    #[test]
    fn a_well_formed_non_layout_passes_verify_and_fails_the_open() {
        assert_eq!(verify_layout("<?xml version=\"1.0\"?><foo/>"), Ok(""));
        let dir = tempfile::tempdir().unwrap();
        let foo = dir.path().join("foo.xml");
        std::fs::write(&foo, "<foo/>").unwrap();
        assert_eq!(verify_layout(foo.to_str().unwrap()), Ok(""));

        let mut writer = Hdf5Writer::new();
        writer.set_layout_filename(foo.to_str().unwrap());
        let arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
        let err = writer
            .open_file(&dir.path().join("f.h5"), NDFileOpenMode::WRITE, &arr)
            .unwrap_err();
        assert_eq!(
            err.lines(),
            ["NDFileHDF5::openFile ERROR Failed to create the specified file layout\n"]
        );
    }

    /// XMLValid and LayoutErrorMsg for each layout file, as C's libxml2
    /// 2.9.4 `verifyLayoutXMLFile` set them.
    #[test]
    fn layout_xml_validity_matches_c_libxml() {
        let corpus: &[(&str, &[u8], bool)] = &[
            ("01_foo", b"<foo/>", true),
            ("02_unterm", b"<hdf5_layout><group", false),
            ("03_empty", b"", false),
            ("04_ws", b"   \n", false),
            ("05_mismatch", b"<a></b>", false),
            ("06_cross", b"<a><b></a></b>", false),
            ("07_tworoots", b"<a/><b/>", false),
            ("08_textbefore", b"text<a/>", false),
            ("09_textafter", b"<a/>text", false),
            ("10_text", b"<a>text</a>", true),
            ("11_decl", b"<?xml version=\"1.0\"?><a/>", true),
            ("12_comments", b"<!-- c --><a/><!-- d -->", true),
            ("13_dupattr", b"<a x=\"1\" x=\"2\"/>", false),
            ("14_unquoted", b"<a x=1/>", false),
            ("15_lt_in_attr", b"<a x=\"<\"/>", false),
            ("16_amp_attr", b"<a x=\"&amp;\"/>", true),
            ("17_undef_entity", b"<a>&foo;</a>", false),
            ("18_charref", b"<a>&#65;</a>", true),
            ("19_lt_ent", b"<a>&lt;</a>", true),
            ("20_cdata", b"<a><![CDATA[<x>]]></a>", true),
            ("21_unclosed", b"<a>", false),
            ("22_close_only", b"</a>", false),
            ("23_badname", b"<1a/>", false),
            ("24_attr_novalue", b"<a b/>", false),
            ("25_bare_amp", b"<a>x & y</a>", false),
            ("26_gt_text", b"<a>x > y</a>", true),
            ("27_decl_only", b"<?xml version=\"1.0\"?>", false),
            ("28_decl_late", b" <?xml version=\"1.0\"?><a/>", false),
            ("29_dashdash", b"<a><!-- -- --></a>", false),
            ("30_doctype", b"<!DOCTYPE a><a/>", true),
            ("31_ns", b"<a xmlns:p=\"u\"><p:b/></a>", true),
            ("32_unbound", b"<p:b/>", true),
            ("33_squote", b"<a x='1'/>", true),
            ("34_cdata_end", b"<a>]]></a>", false),
            ("35_bom", b"\xef\xbb\xbf<a/>", true),
            ("36_nl_in_tag", b"<a\n/>", true),
            ("37_noattrws", b"<a x=\"1\"y=\"2\"/>", false),
            ("38_space_before_name", b"< a/>", false),
            ("39_slash_space", b"<a/ >", false),
            ("40_pi", b"<?pi data?><a/>", true),
            ("41_xml_pi_inside", b"<a><?xml version=\"1.0\"?></a>", false),
            ("42_internal_subset", b"<!DOCTYPE a [<!ENTITY e \"x\">]><a>&e;</a>", true),
            ("43_close_space", b"<a></a >", true),
            ("44_hexref", b"<a>&#x41;</a>", true),
            ("45_badref", b"<a>&#xZZ;</a>", false),
            ("46_attr_amp_bare", b"<a x=\"a&b\"/>", false),
            ("47_layout", b"<?xml version=\"1.0\"?><hdf5_layout><group name=\"e\"><dataset name=\"d\" source=\"detector\" det_default=\"true\"/></group></hdf5_layout>", true),
            ("48_group_noname", b"<hdf5_layout><group><dataset name=\"d\" source=\"detector\"/></group></hdf5_layout>", true),
            ("49_unknown_elem", b"<hdf5_layout><group name=\"e\"><bogus/></group></hdf5_layout>", true),
            ("50_comment_unterm", b"<a><!-- x</a>", false),
            ("51_text_only", b"hello", false),
            ("52_nul_ref", b"<a>&#0;</a>", false),
            ("53_attr_tab_ws", b"<a\tx=\"1\"\t/>", true),
            ("54_quote_mix", b"<a x=\"1'/>", false),
            ("55_dup_ns_attr", b"<a xmlns:p=\"u\" xmlns:q=\"u\" p:x=\"1\" q:x=\"2\"/>", true),
            ("56_decl_bad", b"<?xml version=\"2.0\"?><a/>", false),
            ("57_decl_enc", b"<?xml version=\"1.0\" encoding=\"UTF-8\"?><a/>", true),
            ("58_ws_after_root", b"<a/>\n\n", true),
            ("59_utf8", b"<a>\xc3\xa9</a>", true),
            ("60_latin1_bytes", b"<a>\xe9</a>", false),
        ];
        let dir = tempfile::tempdir().unwrap();
        for &(name, doc, valid) in corpus {
            let path = dir.path().join(name);
            std::fs::write(&path, doc).unwrap();
            let want = if valid {
                Ok("")
            } else {
                Err(LayoutFault::ParserError)
            };
            assert_eq!(verify_layout(path.to_str().unwrap()), want, "{name}");
        }
    }

    #[test]
    fn extra_dims_set_num_capture_as_c_calc_num_frames_does() {
        let (proc, mut base) = hdf5_port();
        let (num_capture, extra, size_n, size_x, pos) = (
            idx(&base, "NUM_CAPTURE"),
            idx(&base, "HDF5_nExtraDims"),
            idx(&base, "HDF5_extraDimSizeN"),
            idx(&base, "HDF5_extraDimSizeX"),
            idx(&base, "HDF5_posRunning"),
        );
        let write = |base: &mut asyn_rs::port::PortDriverBase, reason, value| {
            proc.validate_int32(
                reason,
                0,
                value,
                WriteVerdict::Accept(value),
                &mut ad_core_rs::plugin::runtime::WritePort::new(base),
            )
        };
        let side = |out: WriteOutcome<i32>, target| {
            out.side.iter().find_map(|p| match p {
                ad_core_rs::plugin::runtime::SideParam::Int32 { reason, value, .. }
                    if *reason == target =>
                {
                    Some(*value)
                }
                _ => None,
            })
        };
        base.set_int32_param(size_n, 0, 3).unwrap();
        base.set_int32_param(size_x, 0, 4).unwrap();
        // :1797 "if (value > 0) this->calcNumFrames();"
        assert_eq!(side(write(&mut base, extra, 1), num_capture), Some(12));
        // calcNumFrames :2448 "if (numExtraDims == 0) return;"
        assert_eq!(side(write(&mut base, size_x, 5), num_capture), None);
        base.set_int32_param(extra, 0, 1).unwrap();
        // :1888 "this->calcNumFrames();" reads the size just written.
        assert_eq!(side(write(&mut base, size_x, 5), num_capture), Some(15));

        // :1822-1825: NumCapture above the grid keeps the grid; below it keeps the write.
        assert_eq!(
            write(&mut base, num_capture, 20).verdict,
            WriteVerdict::Accept(12)
        );
        assert_eq!(
            write(&mut base, num_capture, 5).verdict,
            WriteVerdict::Accept(5)
        );

        // :1814 and :1834: an unbounded capture drops the grid
        // unless positions place the frames.
        base.set_int32_param(pos, 0, 1).unwrap();
        assert_eq!(side(write(&mut base, num_capture, 0), extra), None);
        base.set_int32_param(num_capture, 0, 0).unwrap();
        assert_eq!(side(write(&mut base, pos, 0), extra), Some(0));
        base.set_int32_param(pos, 0, 0).unwrap();
        assert_eq!(side(write(&mut base, num_capture, 0), extra), Some(0));
    }

    #[test]
    fn test_parse_fsync_on_close_env() {
        assert!(!Hdf5Writer::parse_fsync_on_close_env(None), "unset");
        for v in ["1", "true", "yes", "on", "TRUE", "On", "  yes  "] {
            assert!(Hdf5Writer::parse_fsync_on_close_env(Some(v)), "{v:?}");
        }
        for v in ["0", "false", "no", "off", "FALSE", "", "durable"] {
            assert!(!Hdf5Writer::parse_fsync_on_close_env(Some(v)), "{v:?}");
        }
    }

    /// A SWMR file closes without a sync unless `AD_HDF5_FSYNC_ON_CLOSE`
    /// opted in: with every sync failing, only the opted-in close fails, and
    /// the default's file is complete.
    #[cfg(all(target_os = "linux", target_arch = "x86_64"))]
    #[test]
    fn a_swmr_close_syncs_only_when_opted_in() {
        for opt_in in [None, Some("1")] {
            if own_process::rerun_with_env(&[("AD_HDF5_FSYNC_ON_CLOSE", opt_in)]) {
                continue;
            }
            let path = temp_path("hdf5_swmr_close_sync");
            let mut writer = Hdf5Writer::new();
            writer.set_swmr_mode(true);
            let arr = NDArray::new(
                vec![NDDimension::new(4), NDDimension::new(4)],
                NDDataType::UInt16,
            );
            writer
                .open_file(
                    &path,
                    NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                    &arr,
                )
                .unwrap();
            writer.write_file(&Arc::new(arr)).unwrap();
            let synced = writer.fsync_on_close;
            fail_every_sync();
            match (synced, writer.close_file()) {
                (false, Ok(())) => {
                    let h5 = H5File::open(&path).expect("the closed file is complete");
                    let ds = h5.dataset("entry/data/data").unwrap();
                    assert_eq!(ds.shape().unwrap(), vec![1, 4, 4]);
                }
                (true, Err(e)) => assert!(e.to_string().contains("os error 5"), "{e}"),
                (synced, closed) => panic!("synced {synced}: {closed:?}"),
            }
            std::fs::remove_file(&path).ok();
            return;
        }
    }

    /// A writer closes without fsync unless the environment it starts in
    /// opts in.
    #[test]
    fn close_fsync_is_off_unless_the_environment_opts_in() {
        for (value, want) in [(None, "false"), (Some("1"), "true"), (Some("off"), "false")] {
            let vars = [
                ("AD_HDF5_FSYNC_ON_CLOSE", value),
                ("AD_HDF5_FSYNC_WANT", Some(want)),
            ];
            if own_process::rerun_with_env(&vars) {
                continue;
            }
            assert_eq!(
                Hdf5Writer::new().fsync_on_close.to_string(),
                std::env::var("AD_HDF5_FSYNC_WANT").unwrap()
            );
            return;
        }
    }

    #[test]
    fn test_no_fsync_close_writes_valid_file() {
        // Either close finalizes a complete, readable file: the default
        // `close_no_sync` skips only the durability fsync, not the
        // header/superblock writes.
        for fsync in [false, true] {
            close_writes_valid_file(fsync);
        }
    }

    fn close_writes_valid_file(fsync: bool) {
        let path = temp_path(&format!("hdf5_fsync_{fsync}"));
        let mut writer = Hdf5Writer::new();
        writer.fsync_on_close = fsync;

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

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(ds.shape().unwrap(), vec![4, 4]);
        let data: Vec<u8> = ds.read_raw().unwrap();
        assert_eq!(data[0], 0);
        assert_eq!(data[15], 15);
        drop(h5);

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_write_multiple_frames() {
        let path = temp_path("hdf5_multi");
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);

        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        // Mark each frame distinctly so we can verify per-frame placement.
        for f in 0..3u8 {
            if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
                for x in v.iter_mut() {
                    *x = f;
                }
            }
            if f == 0 {
                writer
                    .open_file(
                        &path,
                        NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                        &arr,
                    )
                    .unwrap();
            }
            writer.write_file(&Arc::new(arr.clone())).unwrap();
        }
        writer.close_file().unwrap();

        assert!(writer.supports_multiple_arrays());
        assert_eq!(writer.frame_count(), 3);

        let data = std::fs::read(&path).unwrap();
        assert_eq!(&data[0..8], b"\x89HDF\r\n\x1a\n");

        // Single extensible dataset [3, 4, 4] — NOT one dataset per frame.
        let h5 = H5File::open(&path).unwrap();
        let names = h5.dataset_names().unwrap();
        // The file listing names each object once, by its first path.
        let detector = h5.root_group().group("entry/instrument/detector").unwrap();
        assert_eq!(detector.dataset_names().unwrap(), ["data"]);
        assert!(
            !names.contains(&"data_1".to_string()),
            "must not write per-frame datasets"
        );
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(
            ds.shape().unwrap(),
            vec![3, 4, 4],
            "rank/shape must be [nframes,Y,X]"
        );
        let raw: Vec<u8> = ds.read_raw().unwrap();
        assert_eq!(raw.len(), 3 * 4 * 4);
        // Frame 0 all zeros, frame 1 all ones, frame 2 all twos.
        assert_eq!(raw[0], 0);
        assert_eq!(raw[16], 1);
        assert_eq!(raw[32], 2);

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_sub_frame_chunking() {
        // nRowChunks/nColChunks that divide the frame produce a sub-frame
        // chunk grid written via write_chunk_at tiles; the dataset shape
        // stays exactly [N, Y, X] (no padding) and the data round-trips.
        let path = temp_path("hdf5_subchunk");
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);
        writer.set_chunk_size_auto(false); // honor explicit chunk sizes
        writer.set_n_row_chunks(4); // Y = 8 → 2 row tiles
        writer.set_n_col_chunks(4); // X = 8 → 2 col tiles

        let mut arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::UInt16,
        );
        for f in 0..3u16 {
            if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
                for (i, x) in v.iter_mut().enumerate() {
                    *x = f * 1000 + i as u16;
                }
            }
            if f == 0 {
                writer
                    .open_file(
                        &path,
                        NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                        &arr,
                    )
                    .unwrap();
            }
            writer.write_file(&Arc::new(arr.clone())).unwrap();
        }
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(
            ds.shape().unwrap(),
            vec![3, 8, 8],
            "shape must not be chunk-padded"
        );
        assert_eq!(
            ds.chunk_dims(),
            Some(vec![1, 4, 4]),
            "chunk grid must be the sub-frame tile size"
        );
        let raw: Vec<u16> = ds.read_raw().unwrap();
        assert_eq!(raw.len(), 3 * 64);
        for f in 0..3u16 {
            for i in 0..64usize {
                assert_eq!(
                    raw[f as usize * 64 + i],
                    f * 1000 + i as u16,
                    "frame {} elem {}",
                    f,
                    i
                );
            }
        }

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_sub_frame_chunking_with_compression() {
        // Sub-frame chunk tiles must round-trip through a filter pipeline:
        // each write_chunk_at tile is compressed independently.
        let path = temp_path("hdf5_subchunk_zlib");
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);
        writer.set_chunk_size_auto(false);
        writer.set_n_row_chunks(4);
        writer.set_n_col_chunks(4);
        writer.set_compression_type(COMPRESS_ZLIB);

        let mut arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::UInt16,
        );
        for f in 0..2u16 {
            if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
                for (i, x) in v.iter_mut().enumerate() {
                    *x = f * 100 + i as u16;
                }
            }
            if f == 0 {
                writer
                    .open_file(
                        &path,
                        NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                        &arr,
                    )
                    .unwrap();
            }
            writer.write_file(&Arc::new(arr.clone())).unwrap();
        }
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(ds.shape().unwrap(), vec![2, 8, 8]);
        assert_eq!(ds.chunk_dims(), Some(vec![1, 4, 4]));
        let raw: Vec<u16> = ds.read_raw().unwrap();
        for f in 0..2u16 {
            for i in 0..64usize {
                assert_eq!(raw[f as usize * 64 + i], f * 100 + i as u16);
            }
        }

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_non_dividing_chunk_is_honored_and_extent_trimmed() {
        // A chunk size that does not divide the frame is honored as-is;
        // write_chunk_at rounds the extent up, and close_file's set_extent
        // trims the dataset shape back to the exact [N, Y, X].
        let path = temp_path("hdf5_subchunk_nd");
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);
        writer.set_chunk_size_auto(false); // honor explicit chunk sizes
        writer.set_n_row_chunks(3); // Y = 8, 8 % 3 != 0 → honored
        writer.set_n_col_chunks(4); // X = 8 → honored

        let mut arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = i as u16;
            }
        }
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            )
            .unwrap();
        writer.write_file(&Arc::new(arr.clone())).unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(
            ds.shape().unwrap(),
            vec![2, 8, 8],
            "extent trimmed, not padded"
        );
        assert_eq!(ds.chunk_dims(), Some(vec![1, 3, 4]));
        let raw: Vec<u16> = ds.read_raw().unwrap();
        assert_eq!(raw.len(), 2 * 64);
        for i in 0..64usize {
            assert_eq!(raw[i], i as u16);
            assert_eq!(raw[64 + i], i as u16);
        }

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_n_frames_chunks_band() {
        // HDF5_nFramesChunks groups frames into a multi-frame chunk band; the
        // logical frame count stays exact even when the last band is partial.
        let path = temp_path("hdf5_framechunks");
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);
        writer.set_chunk_size_auto(false);
        writer.set_n_frames_chunks(2); // 2 frames per chunk band

        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt16,
        );
        // 5 frames → bands [0,1], [2,3], [4] (partial).
        for f in 0..5u16 {
            if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
                for (i, x) in v.iter_mut().enumerate() {
                    *x = f * 1000 + i as u16;
                }
            }
            if f == 0 {
                writer
                    .open_file(
                        &path,
                        NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                        &arr,
                    )
                    .unwrap();
            }
            writer.write_file(&Arc::new(arr.clone())).unwrap();
        }
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(
            ds.shape().unwrap(),
            vec![5, 4, 4],
            "exact frame count, no padding"
        );
        assert_eq!(ds.chunk_dims(), Some(vec![2, 4, 4]));
        let raw: Vec<u16> = ds.read_raw().unwrap();
        for f in 0..5u16 {
            for i in 0..16usize {
                assert_eq!(raw[f as usize * 16 + i], f * 1000 + i as u16);
            }
        }

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_frames_chunks_with_sub_frame_tiles() {
        // Full chunk geometry: nFramesChunks AND sub-frame row/col tiling at
        // once — exercises the complete flush_band [fc, rc, cc] tile grid
        // with a partial final band.
        let path = temp_path("hdf5_full_chunk");
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);
        writer.set_chunk_size_auto(false);
        writer.set_n_frames_chunks(2); // 2 frames per band
        writer.set_n_row_chunks(4); // Y = 8 → 2 row tiles
        writer.set_n_col_chunks(4); // X = 8 → 2 col tiles

        let mut arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::UInt16,
        );
        // 3 frames → band [0,1] full, band [2] partial; 2x2 tiles each.
        for f in 0..3u16 {
            if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
                for (i, x) in v.iter_mut().enumerate() {
                    *x = f * 1000 + i as u16;
                }
            }
            if f == 0 {
                writer
                    .open_file(
                        &path,
                        NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                        &arr,
                    )
                    .unwrap();
            }
            writer.write_file(&Arc::new(arr.clone())).unwrap();
        }
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(ds.shape().unwrap(), vec![3, 8, 8], "exact frame count");
        assert_eq!(ds.chunk_dims(), Some(vec![2, 4, 4]));
        let raw: Vec<u16> = ds.read_raw().unwrap();
        assert_eq!(raw.len(), 3 * 64);
        for f in 0..3u16 {
            for i in 0..64usize {
                assert_eq!(
                    raw[f as usize * 64 + i],
                    f * 1000 + i as u16,
                    "frame {} elem {}",
                    f,
                    i
                );
            }
        }

        std::fs::remove_file(&path).ok();
    }

    /// C `configureDims` chunks each NDArray dimension by its own
    /// `HDF5_chunkSize` param, clamped to the dimension, and sets the clamped
    /// value back into the param (NDFileHDF5.cpp:81-92, :3248-3263).
    fn assert_every_frame_dimension_takes_its_chunk_size(swmr: bool) {
        use crate::test_util::{auto_save_to, publish, running, wait_saved};
        let (handle, _rx, _jh) =
            running(&format!("HDF5_CHUNK_ND_{swmr}"), Hdf5FileProcessor::new());
        let port = handle.port_runtime().port_handle();
        let reason = |name: &str| {
            port.drv_user_create_blocking(&asyn_rs::port::DrvUserRequest::new(name, 0))
                .unwrap()
                .reason
        };
        for (name, value) in [
            ("HDF5_SWMRMode", swmr as i32),
            ("HDF5_chunkSizeAuto", 0),
            ("HDF5_nColChunks", 4),
            ("HDF5_nRowChunks", 100),
            ("HDF5_chunkSize2", 2),
        ] {
            port.write_int32_blocking(reason(name), 0, value).unwrap();
        }
        let path = temp_path(&format!("hdf5_chunk_nd_{swmr}"));
        auto_save_to(&handle, &path);
        let mut arr = NDArray::new(
            vec![
                NDDimension::new(6),
                NDDimension::new(3),
                NDDimension::new(5),
            ],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = i as u16;
            }
        }
        publish(&handle, &arr);
        wait_saved(&handle, 1);

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(ds.shape().unwrap(), vec![5, 3, 6], "swmr={swmr}");
        assert_eq!(ds.chunk_dims(), Some(vec![2, 3, 4]), "swmr={swmr}");
        let raw: Vec<u16> = ds.read_raw().unwrap();
        assert_eq!(raw, (0..90).collect::<Vec<u16>>(), "swmr={swmr}");
        let posted: Vec<i32> = ["HDF5_nColChunks", "HDF5_nRowChunks", "HDF5_chunkSize2"]
            .into_iter()
            .map(|name| port.read_int32_blocking(reason(name), 0).unwrap())
            .collect();
        assert_eq!(posted, [4, 3, 2], "swmr={swmr}");
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn every_frame_dimension_takes_its_chunk_size() {
        assert_every_frame_dimension_takes_its_chunk_size(false);
    }

    #[test]
    fn swmr_every_frame_dimension_takes_its_chunk_size() {
        assert_every_frame_dimension_takes_its_chunk_size(true);
    }

    /// C `configureDims` gives a multi-frame file at least one frame per
    /// chunk and raises flushNthFrame to nFramesChunks, posting both, SWMR
    /// or not (NDFileHDF5.cpp:3264-3283); a Single file keeps nFramesChunks.
    #[test]
    fn an_open_posts_frames_per_chunk_and_raises_the_flush_to_it() {
        use crate::test_util::{auto_save_to, publish, running, wait_saved};
        // (WRITE_MODE, SWMR, nFramesChunks, flushNthFrame) -> readbacks.
        let cases = [
            ((2, false, 0, 0), (1, 1)),
            ((2, true, 0, 0), (1, 1)),
            ((2, false, 3, 0), (3, 3)),
            ((2, true, 3, 5), (3, 5)),
            ((0, false, 0, 0), (0, 0)),
            ((0, false, 2, 0), (2, 2)),
        ];
        for (n, ((mode, swmr, frames_chunks, flush), want)) in cases.into_iter().enumerate() {
            let (handle, _rx, _jh) =
                running(&format!("HDF5_FRAMES_CHUNKS_{n}"), Hdf5FileProcessor::new());
            let port = handle.port_runtime().port_handle();
            let reason = |name: &str| {
                port.drv_user_create_blocking(&asyn_rs::port::DrvUserRequest::new(name, 0))
                    .unwrap()
                    .reason
            };
            let path = temp_path(&format!("hdf5_frames_chunks_{n}"));
            auto_save_to(&handle, &path);
            // A Single save leaves the frame a Stream capture opens on (C
            // `doCapture` refuses with none).
            publish(&handle, &ramp_u16(4, 5));
            wait_saved(&handle, 1);
            for (name, value) in [
                ("HDF5_SWMRMode", swmr as i32),
                // Before nFramesChunks, which a lower flush write must not pass.
                ("HDF5_flushNthFrame", flush),
                ("HDF5_nFramesChunks", frames_chunks),
                ("WRITE_MODE", mode),
                // Unbounded: a frame axis of NumCapture would refuse a deeper chunk.
                ("NUM_CAPTURE", 0),
            ] {
                port.write_int32_blocking(reason(name), 0, value).unwrap();
            }
            if mode != 0 {
                port.write_int32_blocking(reason("CAPTURE"), 0, 1).unwrap();
            }
            publish(&handle, &ramp_u16(4, 5));
            wait_saved(&handle, 2);
            if mode != 0 {
                port.write_int32_blocking(reason("CAPTURE"), 0, 0).unwrap();
            }
            assert!(path.exists(), "case {n}");
            let posted = ["HDF5_nFramesChunks", "HDF5_flushNthFrame"]
                .map(|name| port.read_int32_blocking(reason(name), 0).unwrap());
            assert_eq!(posted, [want.0, want.1], "case {n}");
            std::fs::remove_file(&path).ok();
        }
    }

    /// C reads nFramesChunks for a Single file only to raise flushNthFrame
    /// (NDFileHDF5.cpp:3264-3283), so one written during the open stands.
    #[test]
    fn a_single_files_open_keeps_the_frames_per_chunk_written_during_it() {
        let mut w = Hdf5Writer::new();
        w.set_n_frames_chunks(1);
        drop(w.claim());
        w.set_n_frames_chunks(10);
        w.configure_chunking(&attr_frame(0));
        let kept = w
            .settings()
            .get(|s| (s.chunk.n_frames_chunks, s.flush_nth_frame));
        assert_eq!(kept, (10, 10));
    }

    /// C writes a stream through the chunk dims `configureDims` fixed at
    /// open (NDFileHDF5.cpp:3248-3273); HDF5_chunkSizeAuto, which writeInt32
    /// still takes while the file is open, does not reach that file.
    #[test]
    fn a_stream_closes_in_the_chunk_layout_it_opened_with() {
        use crate::test_util::{auto_save_to, publish, running, wait_saved};
        let (handle, _rx, _jh) = running("HDF5_OPEN_LAYOUT", Hdf5FileProcessor::new());
        let port = handle.port_runtime().port_handle();
        let reason = |name: &str| {
            port.drv_user_create_blocking(&asyn_rs::port::DrvUserRequest::new(name, 0))
                .unwrap()
                .reason
        };
        let frame = |f: u16| {
            NDArray::with_data(
                vec![NDDimension::new(4), NDDimension::new(5)],
                NDDataBuffer::from_vec::<u16>((0..20).map(|i| f * 100 + i).collect()),
            )
        };
        let path = temp_path("hdf5_open_layout");
        auto_save_to(&handle, &path);
        // A Single save leaves the frame a Stream capture opens on.
        publish(&handle, &frame(9));
        wait_saved(&handle, 1);
        for (name, value) in [
            ("HDF5_chunkSizeAuto", 0),
            ("HDF5_nColChunks", 2),
            ("HDF5_nRowChunks", 2),
            ("HDF5_nFramesChunks", 3),
            ("WRITE_MODE", 2),
            ("NUM_CAPTURE", 0),
            ("CAPTURE", 1),
        ] {
            port.write_int32_blocking(reason(name), 0, value).unwrap();
        }
        // Two frames leave a partial three-frame band for the close.
        for f in 0..2 {
            publish(&handle, &frame(f));
            wait_saved(&handle, 2 + i32::from(f));
        }
        port.write_int32_blocking(reason("HDF5_chunkSizeAuto"), 0, 1)
            .unwrap();
        port.write_int32_blocking(reason("CAPTURE"), 0, 0).unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(ds.shape().unwrap(), vec![2, 5, 4]);
        assert_eq!(ds.chunk_dims(), Some(vec![3, 2, 2]));
        let want: Vec<u16> = [frame(0), frame(1)].iter().flat_map(u16_pixels).collect();
        assert_eq!(ds.read_raw::<u16>().unwrap(), want);
        std::fs::remove_file(&path).ok();
    }

    /// C `openFile`/`writeFile` fill `pFileAttributes` from `getAttributes`
    /// with the frame's list copied on top (NDFileHDF5.cpp:250-252,
    /// :1421-1438), so the plugin's own set gets attribute datasets.
    #[test]
    fn the_plugin_attributes_get_datasets_under_the_frame() {
        use crate::test_util::{auto_save_to, publish, wait_saved, with_attributes_file};
        let xml = r#"<Attributes>
            <Attribute name="plugin_only" type="PARAM" source="AUTO_SAVE" datatype="INT"/>
            <Attribute name="count" type="CONST" source="99"/>
        </Attributes>"#;
        let (handle, _rx, _jh) = with_attributes_file("HDF5_ATTRS", Hdf5FileProcessor::new(), xml);
        let path = temp_path("plugin_attrs");
        auto_save_to(&handle, &path);
        let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
        arr.attributes.add(NDAttribute::new_static(
            "count",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(10),
        ));
        publish(&handle, &arr);
        wait_saved(&handle, 1);
        let h5 = H5File::open(&path).unwrap();
        let values = |name: &str| -> Vec<i32> {
            h5.dataset(&format!("entry/instrument/NDAttributes/{name}"))
                .unwrap()
                .read_raw()
                .unwrap()
        };
        assert_eq!(values("plugin_only"), vec![1]);
        assert_eq!(values("count"), vec![10]);
        std::fs::remove_file(&path).ok();
    }

    /// C `addDefaultAttributes` puts the array's id and timestamps into
    /// `pFileAttributes` (NDFileHDF5.cpp:3663-3677), so every file carries
    /// them as attribute datasets.
    #[test]
    fn the_default_attributes_get_datasets() {
        let path = temp_path("hdf5_default_attrs");
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);
        let mk = |id: i32, sec: u32| {
            let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
            arr.unique_id = id;
            arr.time_stamp = f64::from(sec) + 0.5;
            arr.timestamp.sec = sec;
            arr.timestamp.nsec = 7;
            arr
        };
        let a0 = mk(3, 100);
        writer
            .open_file(&path, NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE, &a0)
            .unwrap();
        writer.write_file(&Arc::new(a0)).unwrap();
        writer.write_file(&Arc::new(mk(4, 101))).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = |name: &str| {
            h5.dataset(&format!("entry/instrument/NDAttributes/{name}"))
                .unwrap()
        };
        assert_eq!(ds("NDArrayUniqueId").read_raw::<i32>().unwrap(), vec![3, 4]);
        assert_eq!(
            ds("NDArrayTimeStamp").read_raw::<f64>().unwrap(),
            vec![100.5, 101.5]
        );
        assert_eq!(
            ds("NDArrayEpicsTSSec").read_raw::<u32>().unwrap(),
            vec![100, 101]
        );
        assert_eq!(
            ds("NDArrayEpicsTSnSec").read_raw::<u32>().unwrap(),
            vec![7, 7]
        );
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_attribute_datasets() {
        assert_attribute_datasets(false);
    }

    /// createAttributeDataset runs before startSWMR (NDFileHDF5.cpp:297-326),
    /// so a SWMR file carries the same datasets; each test below runs both.
    #[test]
    fn swmr_attribute_datasets() {
        assert_attribute_datasets(true);
    }

    fn assert_attribute_datasets(swmr: bool) {
        let path = temp_path("hdf5_attr_ds");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(swmr);
        writer.set_num_capture(0);

        let mk = |exposure: f64, count: i32| {
            let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
            arr.attributes.add(NDAttribute::new_static(
                "exposure",
                "",
                NDAttrSource::Driver,
                NDAttrValue::Float64(exposure),
            ));
            arr.attributes.add(NDAttribute::new_static(
                "count",
                "",
                NDAttrSource::Driver,
                NDAttrValue::Int32(count),
            ));
            arr
        };

        let a0 = mk(0.5, 10);
        writer
            .open_file(&path, NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE, &a0)
            .unwrap();
        writer.write_file(&Arc::new(a0)).unwrap();
        writer.write_file(&Arc::new(mk(0.75, 20))).unwrap();
        writer.write_file(&Arc::new(mk(1.25, 30))).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        // One HDF5 dataset per NDAttribute, under NDAttributes/, [nframes].
        let exp = h5
            .dataset("entry/instrument/NDAttributes/exposure")
            .unwrap();
        assert_eq!(exp.shape().unwrap(), vec![3]);
        let exp_vals: Vec<f64> = exp.read_raw().unwrap();
        assert_eq!(exp_vals, vec![0.5, 0.75, 1.25]);
        assert_eq!(
            exp.attr("NDAttrSourceType").unwrap().read_string().unwrap(),
            "NDAttrSourceDriver"
        );

        let cnt = h5.dataset("entry/instrument/NDAttributes/count").unwrap();
        assert_eq!(cnt.shape().unwrap(), vec![3]);
        // Numeric type preserved: i32, not stringified.
        let cnt_vals: Vec<i32> = cnt.read_raw().unwrap();
        assert_eq!(cnt_vals, vec![10, 20, 30]);

        std::fs::remove_file(&path).ok();
    }

    /// C writes an NDAttribute dataset only at its layout `when`
    /// (NDFileHDF5AttributeDataset.cpp:143): `OnFileOpen` once from the
    /// open-time list (NDFileHDF5.cpp:299), `OnFileClose` once from the last
    /// frame's (:1662), the default every frame.
    fn assert_attribute_datasets_follow_layout_when(swmr: bool) {
        let layout = std::env::temp_dir().join(format!(
            "adcore_layout_attr_ds_when_{}_{swmr}.xml",
            std::process::id()
        ));
        std::fs::write(
            &layout,
            r#"<hdf5_layout>
              <group name="entry">
                <dataset name="data" source="detector" det_default="true"/>
                <dataset name="at_open" source="ndattribute" ndattribute="A" when="OnFileOpen"/>
                <dataset name="at_close" source="ndattribute" ndattribute="B" when="OnFileClose"/>
                <dataset name="per_frame" source="ndattribute" ndattribute="C"/>
                <group name="NDAttributes" ndattr_default="true"/>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();
        let path = temp_path("hdf5_attr_ds_when");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(swmr);
        writer.set_num_capture(0);
        writer.set_layout_filename(layout.to_str().unwrap());
        let mk = |v: i32| {
            let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
            for name in ["A", "B", "C"] {
                arr.attributes.add(NDAttribute::new_static(
                    name,
                    "",
                    NDAttrSource::Driver,
                    NDAttrValue::Int32(v),
                ));
            }
            arr
        };
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &mk(1),
            )
            .unwrap();
        writer.write_file(&Arc::new(mk(2))).unwrap();
        writer.write_file(&Arc::new(mk(3))).unwrap();
        writer.close_file().unwrap();
        std::fs::remove_file(&layout).ok();

        let h5 = H5File::open(&path).unwrap();
        let read = |name: &str| -> Vec<i32> {
            h5.dataset(&format!("entry/{name}"))
                .unwrap()
                .read_raw()
                .unwrap()
        };
        assert_eq!(read("at_open"), [1], "swmr={swmr}");
        assert_eq!(read("at_close"), [3], "swmr={swmr}");
        assert_eq!(read("per_frame"), [2, 3], "swmr={swmr}");
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn attribute_datasets_follow_layout_when() {
        assert_attribute_datasets_follow_layout_when(false);
    }

    #[test]
    fn swmr_attribute_datasets_follow_layout_when() {
        assert_attribute_datasets_follow_layout_when(true);
    }

    /// Write two frames carrying `exposure` through `layout` with StorePerform
    /// on; returns the file.
    fn write_through_layout(swmr: bool, tag: &str, layout: &str) -> PathBuf {
        write_frames_through_layout(swmr, tag, layout, 2)
    }

    fn write_frames_through_layout(swmr: bool, tag: &str, layout: &str, frames: usize) -> PathBuf {
        let xml = std::env::temp_dir().join(format!(
            "adcore_layout_{tag}_{}_{swmr}.xml",
            std::process::id()
        ));
        std::fs::write(&xml, layout).unwrap();
        let path = temp_path(&format!("hdf5_{tag}_{swmr}"));
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(swmr);
        writer.set_num_capture(0);
        writer.set_store_performance(true);
        writer.set_layout_filename(xml.to_str().unwrap());
        let mk = || {
            let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
            arr.attributes.add(NDAttribute::new_static(
                "exposure",
                "",
                NDAttrSource::Driver,
                NDAttrValue::Float64(0.5),
            ));
            arr
        };
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &mk(),
            )
            .unwrap();
        for _ in 0..frames {
            writer.write_file(&Arc::new(mk())).unwrap();
        }
        writer.close_file().unwrap();
        std::fs::remove_file(&xml).ok();
        path
    }

    /// An attribute with no known source is notset, whose `int8` type C
    /// `writeHdfAttributes` cannot write: it prints a line wherever it would
    /// write one, `createTree` depth first, then `createAttributeDataset`
    /// (NDFileHDF5.cpp:638-708, :789-792, :2816).
    #[test]
    fn a_notset_attribute_prints_c_unknown_type_line_where_c_writes_it() {
        let dir = tempfile::tempdir().unwrap();
        let xml = dir.path().join("notset.xml");
        std::fs::write(
            &xml,
            r#"<hdf5_layout><group name="entry">
              <attribute name="nosrc" value="x"/>
              <attribute name="bogus" source="bogus" value="y"/>
              <attribute name="kind" source="constant" value="7" type="int"/>
              <dataset name="data" source="detector" det_default="true">
                <attribute name="dnosrc"/></dataset>
              <dataset name="cnos" value="3" type="int"><attribute name="never"/></dataset>
              <dataset name="exp" source="ndattribute" ndattribute="exposure">
                <attribute name="xnosrc"/></dataset>
              <group name="b"><attribute name="bnull"/></group>
              <group name="a"><attribute name="anull"/>
                <group name="deep"><attribute name="dnull"/></group></group>
              <group name="NDAttributes" ndattr_default="true"/>
            </group></hdf5_layout>"#,
        )
        .unwrap();
        for swmr in [false, true] {
            for store in [true, false] {
                let path = dir.path().join(format!("notset_{swmr}_{store}.h5"));
                let mut writer = Hdf5Writer::new();
                writer.set_swmr_mode(swmr);
                writer.set_store_attributes(store);
                writer.set_layout_filename(xml.to_str().unwrap());
                let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
                arr.attributes.add(NDAttribute::new_static(
                    "exposure",
                    "",
                    NDAttrSource::Driver,
                    NDAttrValue::Float64(0.5),
                ));
                writer
                    .open_file(&path, NDFileOpenMode::WRITE, &arr)
                    .unwrap();
                let expected: &[&str] = if store {
                    &[
                        "dnosrc", "bogus", "nosrc", "anull", "dnull", "bnull", "xnosrc",
                    ]
                } else {
                    &["dnosrc"]
                };
                let expected: Vec<_> = expected
                    .iter()
                    .map(|n| {
                        (
                            TraceMask::ERROR,
                            format!(
                                "NDFileHDF5::writeHdfAttributes unknown type: \
                                 unable to create attribute: {n}\n"
                            ),
                        )
                    })
                    .collect();
                assert_eq!(
                    writer.open_posts.lock().lines,
                    expected,
                    "swmr={swmr} store={store}"
                );
                writer.close_file().unwrap();
            }
        }
    }

    /// A detector dataset under a group C refuses lands on that group's
    /// parent, and frames go there (C oracle).
    #[test]
    fn a_detector_dataset_under_a_refused_group_takes_the_frames() {
        for swmr in [false, true] {
            let file = write_frames_through_layout(
                swmr,
                "refused_parent",
                r#"<hdf5_layout><group name="entry">
                  <group ndattr_default="true"><dataset name="data" source="detector"/></group>
                </group></hdf5_layout>"#,
                2,
            );
            let h5 = H5File::open(&file).unwrap();
            assert_eq!(
                h5.dataset("entry/data").unwrap().shape().unwrap(),
                vec![2, 4],
                "swmr={swmr}"
            );
            assert!(h5.dataset("exposure").is_ok(), "swmr={swmr}");
            std::fs::remove_file(&file).ok();
        }
    }

    /// C refuses a layout without a detector dataset (NDFileHDF5.cpp:471-491)
    /// once `createTree` has built the rest into the file it keeps; rs refuses
    /// it before the file exists. A root detector dataset counts for none.
    #[test]
    fn a_layout_without_a_detector_dataset_refuses_the_open_before_the_file() {
        let dir = tempfile::tempdir().unwrap();
        let layouts = [
            r#"<hdf5_layout><group name="entry">
              <attribute name="NX_class" source="constant" value="NXentry" type="string"/>
              <attribute name="nosrc"/>
              <dataset name="c" source="constant" value="2" type="int"/>
              <dataset name="exp" source="ndattribute" ndattribute="exposure"/>
              <group name="NDAttributes" ndattr_default="true"/>
            </group></hdf5_layout>"#,
            r#"<hdf5_layout><group name="entry">
              <dataset name="c" source="constant" value="2" type="int"/></group>
              <dataset name="data" source="detector" det_default="true"/>
            </hdf5_layout>"#,
        ];
        let refusal = [
            "NDFileHDF5::createXMLFileLayout No detector datasets found, cannot continue\n",
            "NDFileHDF5::openFile ERROR Failed to create the specified file layout\n",
        ];
        for (i, layout) in layouts.into_iter().enumerate() {
            let xml = dir.path().join(format!("nodet{i}.xml"));
            std::fs::write(&xml, layout).unwrap();
            for swmr in [false, true] {
                let path = dir.path().join(format!("nodet{i}_{swmr}.h5"));
                let mut writer = Hdf5Writer::new();
                writer.set_swmr_mode(swmr);
                writer.set_store_attributes(true);
                writer.set_layout_filename(xml.to_str().unwrap());
                writer.hostname = "testhost".into();
                let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
                arr.attributes.add(NDAttribute::new_static(
                    "exposure",
                    "",
                    NDAttrSource::Driver,
                    NDAttrValue::Float64(0.5),
                ));
                let err = writer
                    .open_file(&path, NDFileOpenMode::WRITE, &arr)
                    .unwrap_err();
                assert_eq!(err.lines(), refusal, "layout {i} swmr={swmr}");
                assert!(
                    writer.open_posts.lock().lines.is_empty(),
                    "layout {i} swmr={swmr}"
                );
                assert!(writer.handle.is_none(), "layout {i} swmr={swmr}");
                assert!(!path.exists(), "layout {i} swmr={swmr}");
            }
        }
    }

    /// An open refused by rs's plan (a frame chunk deeper than NumCapture),
    /// by its layout (well formed, so verified, but no layout), or for what
    /// rust-hdf5 refuses after the file exists (the chunk's geometry, its
    /// index's grid, the extent, SZIP's parameters, a layout's names) leaves
    /// no file and says why. C keeps the file, and the next capture crashes.
    fn assert_a_refused_open_leaves_no_file(swmr: bool) {
        type Configure<'a> = &'a dyn Fn(&mut Hdf5Writer);
        let dir = tempfile::tempdir().unwrap();
        let frames = |n: usize| {
            move |w: &mut Hdf5Writer| {
                w.set_num_capture(0);
                w.set_n_frames_chunks(n);
            }
        };
        let extra = |size: usize| {
            move |w: &mut Hdf5Writer| {
                w.set_n_extra_dims(1);
                for i in 0..2 {
                    w.set_extra_dim_size(i, size);
                    w.set_extra_dim_chunk(i, 1);
                }
            }
        };
        let layout = |xml: &'static str| move |w: &mut Hdf5Writer| w.set_layout_filename(xml);
        let square = (vec![4, 4], NDDataType::UInt16);
        let cases: [(&str, Configure, (Vec<usize>, NDDataType), [&str; 2]); 14] = [
            (
                "chunk",
                &|w| {
                    w.set_num_capture(1);
                    w.set_n_frames_chunks(2);
                },
                square.clone(),
                ["chunk dimension 0 is 2 but the maximum dimension size is 1"; 2],
            ),
            (
                "layout",
                &layout(r#"<?xml version="1.0"?><notalayout/>"#),
                square.clone(),
                [""; 2],
            ),
            (
                "szip",
                &|w| {
                    w.set_compression_type(COMPRESS_SZIP);
                    w.set_szip_num_pixels(8);
                    w.set_n_extra_dims(1);
                    w.set_extra_dim_size(0, 2);
                    w.set_extra_dim_size(1, 2);
                    w.set_chunk_size_auto(false);
                    w.set_n_row_chunks(1);
                    w.set_n_col_chunks(4);
                },
                square.clone(),
                ["pixels per block"; 2],
            ),
            (
                "szip scanline",
                &|w| {
                    w.set_compression_type(COMPRESS_SZIP);
                    w.set_szip_num_pixels(1 << 25);
                },
                (vec![1 << 25], NDDataType::UInt8),
                ["4294967296 does not fit a parameter"; 2],
            ),
            (
                "chunk dimension",
                &frames((1 << 32) + 1),
                square.clone(),
                ["all chunk dimensions must be less than 2^32"; 2],
            ),
            (
                "chunk elements",
                &frames(1 << 28),
                square.clone(),
                ["number of elements in chunk must be < 4GB"; 2],
            ),
            (
                "chunk bytes",
                &frames(1 << 27),
                square.clone(),
                ["chunk size must be < 4GB"; 2],
            ),
            (
                "chunk byte count",
                &frames(usize::MAX),
                square.clone(),
                ["bytes overflows u64"; 2],
            ),
            (
                "blosc chunk byte count",
                &|w| {
                    frames(usize::MAX)(w);
                    w.set_compression_type(COMPRESS_BLOSC);
                },
                square.clone(),
                ["bytes overflows u64"; 2],
            ),
            (
                "chunk grid",
                &extra(1 << 62),
                square.clone(),
                ["chunk grid"; 2],
            ),
            (
                "extent",
                &extra(1 << 63),
                square.clone(),
                ["2^63 or more", "chunk grid"],
            ),
            (
                "group name",
                &layout(
                    r#"<?xml version="1.0"?><hdf5_layout><group name="a/b"><dataset name="data" source="detector"/></group></hdf5_layout>"#,
                ),
                square.clone(),
                ["group '/a' does not exist"; 2],
            ),
            (
                "dataset name",
                &layout(
                    r#"<?xml version="1.0"?><hdf5_layout><group name="entry"><dataset name="." source="detector"/></group></hdf5_layout>"#,
                ),
                square.clone(),
                ["names no link"; 2],
            ),
            (
                "constant's name",
                &layout(
                    r#"<?xml version="1.0"?><hdf5_layout><group name="entry"><dataset name="x" source="constant" value="1" type="int"/><dataset name="data" source="detector"/></group><group name="entry/x"/></hdf5_layout>"#,
                ),
                square,
                ["'entry/x' already exists"; 2],
            ),
        ];
        for (name, configure, (dims, data_type), why) in cases {
            let path = dir.path().join(format!("{name}.h5"));
            let mut w = Hdf5Writer::new();
            w.set_swmr_mode(swmr);
            configure(&mut w);
            let err = w
                .open_file(
                    &path,
                    NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                    &NDArray::new(dims.into_iter().map(NDDimension::new).collect(), data_type),
                )
                .unwrap_err();
            let why = why[usize::from(swmr)];
            assert!(err.to_string().contains(why), "{name} swmr={swmr}: {err}");
            assert!(w.handle.is_none(), "{name} swmr={swmr}");
            assert!(!path.exists(), "{name} swmr={swmr}");
        }
    }

    /// `plan_open` refuses what rust-hdf5 would refuse after the create, and
    /// nothing else: run with those refusals left to rust-hdf5, an open is
    /// refused exactly when it is refused before the create, which leaves no
    /// file. The settings reach each of them on either path: a chunk past
    /// each geometry limit, a fixed index's grid past 64 bits, an extent of
    /// 2^63, SZIP's block and scanline, and odd names in each place either
    /// path creates one, a constant dataset's included.
    #[test]
    fn plan_open_refuses_what_rust_hdf5_refuses() {
        type Configure = Box<dyn Fn(&mut Hdf5Writer)>;
        let square = || vec![4, 4];
        let mut cases: Vec<(String, Configure, Vec<usize>, NDDataType)> = Vec::new();
        let mut single = Vec::new();
        let schemes: [(&str, fn(&mut Hdf5Writer)); 3] = [
            ("none", |_| {}),
            ("szip", |w| {
                w.set_compression_type(COMPRESS_SZIP);
                w.set_szip_num_pixels(8);
            }),
            ("nbit", |w| {
                w.set_compression_type(COMPRESS_NBIT);
                w.set_nbit_precision(12);
                w.set_nbit_offset(2);
            }),
        ];
        for (scheme, set) in schemes {
            let mut geometry: Vec<(String, Configure)> = Vec::new();
            for f in [
                0,
                1,
                2,
                1 << 27,
                1 << 28,
                (1 << 32) - 1,
                (1 << 32) + 1,
                usize::MAX,
            ] {
                for capture in [0, 3] {
                    geometry.push((
                        format!("frames {f} capture {capture}"),
                        Box::new(move |w| {
                            w.set_num_capture(capture);
                            w.set_n_frames_chunks(f);
                        }),
                    ));
                }
            }
            for n in [1, 9] {
                for size in [0, 1, 2, 1 << 31, 1 << 32, 1 << 62, 1 << 63, usize::MAX] {
                    for chunk in [0, 1, 1000] {
                        for positioned in [false, true] {
                            geometry.push((
                                format!("extra {n} size {size} chunk {chunk} pos {positioned}"),
                                Box::new(move |w| {
                                    w.set_n_extra_dims(n);
                                    w.set_pos_running(positioned);
                                    for i in 0..=n {
                                        w.set_extra_dim_size(i, size);
                                        w.set_extra_dim_chunk(i, chunk);
                                    }
                                }),
                            ));
                        }
                    }
                }
            }
            // Uneven extents at the extent limit and the grid's.
            for (a, b) in [((1 << 63) - 1, 1), (1 << 62, 2)] {
                for positioned in [false, true] {
                    geometry.push((
                        format!("extra {a}x{b} chunk 1 pos {positioned}"),
                        Box::new(move |w| {
                            w.set_n_extra_dims(1);
                            w.set_pos_running(positioned);
                            for (i, size) in [a, b].into_iter().enumerate() {
                                w.set_extra_dim_size(i, size);
                                w.set_extra_dim_chunk(i, 1);
                            }
                        }),
                    ));
                }
            }
            for (what, configure) in geometry {
                cases.push((
                    format!("{scheme} {what}"),
                    Box::new(move |w| {
                        set(w);
                        configure(w);
                    }),
                    square(),
                    NDDataType::UInt16,
                ));
            }
        }
        for pixels in [0, 2, 8, 32, 1 << 25, u32::MAX] {
            for dims in [
                vec![4, 4],
                vec![1, 1],
                vec![3, 5],
                vec![5000, 1],
                vec![1, 5000],
            ] {
                cases.push((
                    format!("szip {pixels} {dims:?}"),
                    Box::new(move |w| {
                        w.set_compression_type(COMPRESS_SZIP);
                        w.set_szip_num_pixels(pixels);
                    }),
                    dims,
                    NDDataType::UInt16,
                ));
            }
        }
        for dims in [vec![], vec![4, 4], vec![5000, 1]] {
            for pixels in [0, 8, 16, 32] {
                single.push((
                    format!("single szip {pixels} {dims:?}"),
                    Box::new(move |w: &mut Hdf5Writer| {
                        w.set_compression_type(COMPRESS_SZIP);
                        w.set_szip_num_pixels(pixels);
                    }) as Configure,
                    dims.clone(),
                    NDDataType::UInt16,
                ));
            }
        }
        for dims in [vec![0, 4], vec![4, 0], vec![0]] {
            cases.push((
                format!("empty {dims:?}"),
                Box::new(|_| {}),
                dims,
                NDDataType::UInt16,
            ));
        }
        // A block of exactly the chunk's elements, which SZIP takes.
        for (pixels, frames) in [(16, 1), (32, 2)] {
            cases.push((
                format!("szip {pixels} on {frames} 4x4 frames"),
                Box::new(move |w| {
                    w.set_compression_type(COMPRESS_SZIP);
                    w.set_szip_num_pixels(pixels);
                    w.set_num_capture(0);
                    w.set_n_frames_chunks(frames);
                }),
                square(),
                NDDataType::UInt16,
            ));
        }
        // A chunk dimension either side of 2^32, its chunk's elements and
        // bytes the same. The SWMR close pads its one frame to the whole
        // 4 GiB chunk, so these take the standard path alone.
        let mut standard = Vec::new();
        for frames in [(1 << 32) - 1, 1 << 32] {
            standard.push((
                format!("frames {frames} of 1x1"),
                Box::new(move |w: &mut Hdf5Writer| {
                    w.set_num_capture(0);
                    w.set_n_frames_chunks(frames);
                }) as Configure,
                vec![1, 1],
                NDDataType::UInt8,
            ));
        }
        cases.push((
            "szip scanline".into(),
            Box::new(|w| {
                w.set_compression_type(COMPRESS_SZIP);
                w.set_szip_num_pixels(1 << 25);
            }),
            vec![1 << 25],
            NDDataType::UInt8,
        ));
        for data_type in [
            NDDataType::UInt16,
            NDDataType::Int32,
            NDDataType::Float32,
            NDDataType::Float64,
        ] {
            for precision in [0, 8, 12, 16, 33, 64] {
                for offset in [0, 4, 32] {
                    cases.push((
                        format!("nbit {precision} {offset} fill -1.5"),
                        Box::new(move |w| {
                            w.set_compression_type(COMPRESS_NBIT);
                            w.set_nbit_precision(precision);
                            w.set_nbit_offset(offset);
                            w.set_fill_value(-1.5);
                        }),
                        square(),
                        data_type,
                    ));
                }
            }
        }
        for scheme in [
            COMPRESS_ZLIB,
            COMPRESS_BLOSC,
            COMPRESS_BSHUF,
            COMPRESS_LZ4,
            COMPRESS_ZSTD,
            COMPRESS_JPEG,
        ] {
            cases.push((
                format!("scheme {scheme}"),
                Box::new(move |w| w.set_compression_type(scheme)),
                square(),
                NDDataType::UInt8,
            ));
        }
        let layout = |body: String| -> Configure {
            let xml = format!(r#"<?xml version="1.0"?><hdf5_layout>{body}</hdf5_layout>"#);
            Box::new(move |w| w.set_layout_filename(&xml))
        };
        let det = r#"<dataset name="data" source="detector"/>"#;
        let constant =
            |n: &str| format!(r#"<dataset name="{n}" source="constant" value="1" type="int"/>"#);
        for n in [
            "", ".", "..", "a/b", "/x", "a/", "/", "./x", "x/.", "entry", "é",
        ] {
            let bodies = [
                format!(r#"<group name="{n}">{det}</group>"#),
                format!(r#"<group name="entry"><group name="{n}">{det}</group></group>"#),
                format!(r#"<group name="entry"><dataset name="{n}" source="detector"/></group>"#),
                format!(
                    r#"<group name="entry">{det}<dataset name="{n}" source="detector"/></group>"#
                ),
                format!(
                    r#"<group name="entry">{}{det}<group name="a"/></group>"#,
                    constant(n)
                ),
                format!(
                    r#"<group name="entry">{}{det}</group><group name="x"/>"#,
                    constant(n)
                ),
            ];
            for body in bodies {
                cases.push((
                    format!("layout {body}"),
                    layout(body),
                    square(),
                    NDDataType::UInt16,
                ));
            }
        }
        for body in [
            format!(
                r#"<group name="entry">{}{det}</group><group name="entry/x"/>"#,
                constant("x")
            ),
            format!(
                r#"<group name="entry">{}<group name="a/b">{det}</group></group>"#,
                constant("a")
            ),
            format!(
                r#"<group name="entry"><group name="a"/><group name="a/b">{det}</group></group>"#
            ),
        ] {
            cases.push((
                format!("layout {body}"),
                layout(body),
                square(),
                NDDataType::UInt16,
            ));
        }

        // The refusals `plan_open` makes on C's account, whatever decides
        // rust-hdf5's.
        let checked_by_both = ["but the maximum dimension size is", "HDF5 nbit error: "];
        let dir = tempfile::tempdir().unwrap();
        let open =
            |n: usize, configure: &Configure, dims: &[usize], data_type, mode, swmr, theirs| {
                let path = dir.path().join(format!("{n}.h5"));
                let mut w = Hdf5Writer::new();
                w.set_swmr_mode(swmr);
                configure(&mut w);
                RUST_HDF5_DECIDES.set(theirs);
                let opened = w.open_file(
                    &path,
                    mode,
                    &NDArray::new(
                        dims.iter().copied().map(NDDimension::new).collect(),
                        data_type,
                    ),
                );
                RUST_HDF5_DECIDES.set(false);
                let made = path.exists();
                if opened.is_ok() {
                    let _ = w.close_file();
                }
                std::fs::remove_file(&path).ok();
                (opened.map_err(|e| e.to_string()), made)
            };
        let multiple = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
        let cases = cases
            .into_iter()
            .map(|case| (case, multiple, true))
            .chain(
                single
                    .into_iter()
                    .map(|case| (case, NDFileOpenMode::WRITE, true)),
            )
            .chain(standard.into_iter().map(|case| (case, multiple, false)))
            .collect::<Vec<_>>();
        let mut n = 0;
        for swmr in [false, true] {
            for ((what, configure, dims, data_type), mode, on_swmr) in &cases {
                if swmr && !on_swmr {
                    continue;
                }
                n += 2;
                let (ours, made) = open(n, configure, dims, *data_type, *mode, swmr, false);
                let (theirs, theirs_made) =
                    open(n + 1, configure, dims, *data_type, *mode, swmr, true);
                assert_eq!(
                    ours.is_err(),
                    theirs.is_err(),
                    "{what} swmr={swmr}: plan_open {ours:?}, rust-hdf5 {theirs:?}"
                );
                assert!(
                    !(ours.is_err() && made),
                    "{what} swmr={swmr}: {ours:?} made the file"
                );
                // rust-hdf5 refuses only after its create, so a refusal that
                // made no file there either is one both runs check.
                if let Err(why) = &ours
                    && !theirs_made
                {
                    assert!(
                        theirs.as_ref().err() == Some(why)
                            && checked_by_both.iter().any(|rule| why.contains(rule)),
                        "{what} swmr={swmr}: {why} never reached rust-hdf5"
                    );
                }
            }
        }
    }

    /// An open refused through a symlink (SZIP blocks larger than a chunk,
    /// which rust-hdf5 refused after its create had followed the link) leaves
    /// the link and what it points at as they were, a missing target missing.
    #[cfg(unix)]
    #[test]
    fn a_refused_open_through_a_symlink_leaves_the_link_and_its_target() {
        let dir = tempfile::tempdir().unwrap();
        for swmr in [false, true] {
            for existing in [false, true] {
                let target = dir.path().join(format!("real-{swmr}-{existing}.h5"));
                let link = dir.path().join(format!("link-{swmr}-{existing}.h5"));
                if existing {
                    std::fs::write(&target, b"kept").unwrap();
                }
                std::os::unix::fs::symlink(&target, &link).unwrap();
                let mut w = Hdf5Writer::new();
                w.set_swmr_mode(swmr);
                w.set_compression_type(COMPRESS_SZIP);
                w.set_szip_num_pixels(32);
                let err = w
                    .open_file(
                        &link,
                        NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                        &NDArray::new(
                            vec![NDDimension::new(4), NDDimension::new(4)],
                            NDDataType::UInt16,
                        ),
                    )
                    .unwrap_err();
                let case = format!("swmr={swmr} existing={existing}");
                assert!(
                    err.to_string().contains("pixels per block"),
                    "{case}: {err}"
                );
                assert_eq!(std::fs::read_link(&link).unwrap(), target, "{case}");
                if existing {
                    assert_eq!(std::fs::read(&target).unwrap(), b"kept", "{case}");
                } else {
                    assert!(!target.exists(), "{case}");
                }
            }
        }
    }

    #[test]
    fn a_refused_open_leaves_no_file() {
        assert_a_refused_open_leaves_no_file(false);
    }

    #[test]
    fn swmr_a_refused_open_leaves_no_file() {
        assert_a_refused_open_leaves_no_file(true);
    }

    fn uniform_frame(v: u16) -> NDArray {
        NDArray::with_data(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataBuffer::from_vec::<u16>(vec![v; 16]),
        )
    }

    fn detector_data(path: &Path) -> Vec<u16> {
        H5File::open(path)
            .unwrap()
            .dataset("entry/instrument/detector/data")
            .unwrap()
            .read_raw::<u16>()
            .unwrap()
    }

    /// C's create refuses a file the process holds open (H5Fint.c:1254-1269),
    /// standard or SWMR, whose lock rust-hdf5 gives up at `start_swmr`: an
    /// open of a held file truncates nothing and, refused, removes nothing,
    /// and its refusal comes before the layout's, which C loads after the
    /// create. The file is free again once its writer closes it.
    #[test]
    fn an_open_of_a_file_another_writer_holds_is_refused() {
        let multi = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
        let szip = |w: &mut Hdf5Writer| {
            w.set_compression_type(COMPRESS_SZIP);
            w.set_szip_num_pixels(8);
            w.set_n_extra_dims(1);
            w.set_extra_dim_size(0, 2);
            w.set_extra_dim_size(1, 2);
            w.set_chunk_size_auto(false);
            w.set_n_row_chunks(1);
            w.set_n_col_chunks(4);
        };
        let layout =
            |w: &mut Hdf5Writer| w.set_layout_filename(r#"<?xml version="1.0"?><notalayout/>"#);
        let cases: [(&str, &dyn Fn(&mut Hdf5Writer)); 3] =
            [("plain", &|_| {}), ("szip", &szip), ("layout", &layout)];
        for held_swmr in [false, true] {
            for &(name, configure) in &cases {
                let what = format!("held swmr={held_swmr} {name}");
                let dir = tempfile::tempdir().unwrap();
                let path = dir.path().join("x_001.h5");
                let mut held = Hdf5Writer::new();
                held.set_swmr_mode(held_swmr);
                held.set_num_capture(0);
                held.open_file(&path, multi, &uniform_frame(0)).unwrap();
                for i in 1..=3 {
                    held.write_file(&Arc::new(uniform_frame(i))).unwrap();
                }
                let mut other = Hdf5Writer::new();
                configure(&mut other);
                let err = other
                    .open_file(&path, multi, &uniform_frame(9))
                    .unwrap_err();
                assert_eq!(
                    err.to_string(),
                    "HDF5 create error: unable to truncate a file which is already open",
                    "{what}"
                );
                assert_eq!(
                    err.lines(),
                    [
                        format!(
                            "NDFileHDF5::createNewFile Unable to create HDF5 file: {}\n",
                            path.display()
                        ),
                        "NDFileHDF5::openFile ERROR Failed to create a new output file\n".into(),
                    ],
                    "{what}"
                );
                held.close_file().unwrap();
                let want: Vec<u16> = (1..=3).flat_map(|i| [i; 16]).collect();
                assert_eq!(detector_data(&path), want, "{what}");
                let mut next = Hdf5Writer::new();
                next.open_file(&path, multi, &uniform_frame(5)).unwrap();
                next.close_file().unwrap();
            }
        }
    }

    /// C's shared-file list knows a file by device and inode
    /// (H5FD__sec2_cmp), so a held file is refused under any name that
    /// reaches it, and before the refusals an open decides after its create
    /// (here a chunk deeper than its fixed axis).
    #[cfg(unix)]
    #[test]
    fn a_held_file_is_refused_through_a_hard_link_or_a_symlink() {
        let multi = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
        for held_swmr in [false, true] {
            let dir = tempfile::tempdir().unwrap();
            let path = dir.path().join("x_001.h5");
            let mut held = Hdf5Writer::new();
            held.set_swmr_mode(held_swmr);
            held.set_num_capture(0);
            held.open_file(&path, multi, &uniform_frame(0)).unwrap();
            held.write_file(&Arc::new(uniform_frame(1))).unwrap();
            let hard = dir.path().join("hard.h5");
            std::fs::hard_link(&path, &hard).unwrap();
            let sym = dir.path().join("sym.h5");
            std::os::unix::fs::symlink(&path, &sym).unwrap();
            let spelled = dir.path().join(".").join("x_001.h5");
            for alias in [&hard, &sym, &spelled] {
                for swmr in [false, true] {
                    let what = format!("held swmr={held_swmr} {} swmr={swmr}", alias.display());
                    let mut other = Hdf5Writer::new();
                    other.set_swmr_mode(swmr);
                    other.set_num_capture(1);
                    other.set_n_frames_chunks(2);
                    let err = other
                        .open_file(alias, multi, &uniform_frame(9))
                        .unwrap_err();
                    assert_eq!(
                        err.to_string(),
                        "HDF5 create error: unable to truncate a file which is already open",
                        "{what}"
                    );
                }
            }
            held.close_file().unwrap();
            assert_eq!(detector_data(&path), [1; 16], "held swmr={held_swmr}");
            let mut next = Hdf5Writer::new();
            next.open_file(&hard, multi, &uniform_frame(5)).unwrap();
            next.close_file().unwrap();
        }
    }

    /// Each refusal an open decides comes before its create, so an earlier
    /// capture's file of the same name stays whole.
    #[test]
    fn a_refusal_before_the_create_keeps_a_same_name_file() {
        let multi = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
        let cases: [(&str, &dyn Fn(&mut Hdf5Writer)); 3] = [
            ("chunk", &|w| {
                w.set_num_capture(1);
                w.set_n_frames_chunks(2);
            }),
            ("layout", &|w| {
                w.set_layout_filename(r#"<?xml version="1.0"?><notalayout/>"#)
            }),
            ("no detector", &|w| {
                w.set_layout_filename(
                    r#"<?xml version="1.0"?><hdf5_layout><group name="entry">
                      <dataset name="c" source="constant" value="2" type="int"/>
                    </group></hdf5_layout>"#,
                )
            }),
        ];
        for swmr in [false, true] {
            for &(name, configure) in &cases {
                let dir = tempfile::tempdir().unwrap();
                let path = dir.path().join("x.h5");
                let mut earlier = Hdf5Writer::new();
                earlier.set_num_capture(1);
                earlier.open_file(&path, multi, &uniform_frame(7)).unwrap();
                earlier.write_file(&Arc::new(uniform_frame(7))).unwrap();
                earlier.close_file().unwrap();
                let mut w = Hdf5Writer::new();
                w.set_swmr_mode(swmr);
                configure(&mut w);
                w.open_file(&path, multi, &uniform_frame(9)).unwrap_err();
                assert_eq!(detector_data(&path), [7; 16], "{name} swmr={swmr}");
            }
        }
    }

    /// What NDPluginFile prints on stderr beside an open's refusal: nothing
    /// where C's own line says why, the library's reason where C's library
    /// prints its own.
    #[test]
    fn a_refused_open_leaves_unstated_only_what_its_lines_lack() {
        let dir = tempfile::tempdir().unwrap();
        let arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt16,
        );
        let cases: [(&str, &dyn Fn(&mut Hdf5Writer), PathBuf, Option<&str>); 5] = [
            (
                "num capture",
                &|w| w.set_num_capture(-1),
                dir.path().join("a.h5"),
                None,
            ),
            (
                "layout fault",
                &|w| w.set_layout_filename("/nonexistent/layout.xml"),
                dir.path().join("b.h5"),
                None,
            ),
            (
                "layout load",
                &|w| w.set_layout_filename(r#"<?xml version="1.0"?><notalayout/>"#),
                dir.path().join("c.h5"),
                Some("Unable to create the Root tree!"),
            ),
            (
                "chunk",
                &|w| {
                    w.set_num_capture(1);
                    w.set_n_frames_chunks(2);
                },
                dir.path().join("d.h5"),
                Some("unsupported conversion: HDF5 dataset error: chunk dimension 0"),
            ),
            (
                "create",
                &|_| {},
                dir.path().join("missing").join("e.h5"),
                Some("HDF5 create error: "),
            ),
        ];
        for (name, configure, path, unstated) in cases {
            let mut w = Hdf5Writer::new();
            configure(&mut w);
            let err = w
                .open_file(
                    &path,
                    NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                    &arr,
                )
                .unwrap_err();
            match unstated {
                None => {
                    assert_eq!(err.unstated(), None, "{name}");
                    assert!(!err.lines().is_empty(), "{name}");
                }
                Some(why) => assert!(
                    err.unstated().is_some_and(|u| u.starts_with(why)),
                    "{name}: {:?}",
                    err.unstated()
                ),
            }
        }
    }

    /// A lazy Stream capture opens on each frame; an open refused every time
    /// (stress replay: NumCapture 1, NumFramesChunks 2) left one empty file
    /// per frame. Now it leaves none, standard or SWMR, refused by rs's plan
    /// or for SZIP blocks larger than a chunk, which rust-hdf5 refuses after
    /// the create; FileNumber still advances per open as C's does.
    #[test]
    fn a_lazy_stream_whose_open_is_refused_leaves_no_files() {
        let mut port = 0;
        for swmr in [0, 1] {
            for refusal in [
                [("NUM_CAPTURE", 1), ("HDF5_nFramesChunks", 2)],
                [
                    ("HDF5_compressionType", COMPRESS_SZIP),
                    ("HDF5_szipNumPixels", 32),
                ],
            ] {
                port += 1;
                assert_a_lazy_stream_is_refused(port, swmr, refusal);
            }
        }
    }

    fn assert_a_lazy_stream_is_refused(port: usize, swmr: i32, refusal: [(&str, i32); 2]) {
        use crate::test_util::{publish, running, wait_saved};
        let (handle, _rx, _jh) = running(
            &format!("HDF5_REFUSED_LAZY{port}"),
            Hdf5FileProcessor::new(),
        );
        let port = handle.port_runtime().port_handle();
        let reason = |name: &str| {
            port.drv_user_create_blocking(&asyn_rs::port::DrvUserRequest::new(name, 0))
                .unwrap()
                .reason
        };
        let dir = tempfile::tempdir().unwrap();
        let params = &handle.ndarray_params;
        let path = [dir.path().as_os_str().as_encoded_bytes(), b"/"].concat();
        for (param, value) in [
            (params.file_path, &path[..]),
            (params.file_name, b"lazy"),
            (params.file_template, b"%s%s_%d.h5"),
        ] {
            port.submit_blocking(
                asyn_rs::request::RequestOp::OctetWrite {
                    data: value.to_vec(),
                },
                asyn_rs::user::AsynUser::new(param),
            )
            .unwrap();
        }
        for (name, value) in [
            ("AUTO_INCREMENT", 1),
            ("FILE_NUMBER", 0),
            ("WRITE_MODE", 2),
            ("FILE_LAZY_OPEN", 1),
            ("NUM_CAPTURE", 1),
            ("HDF5_SWMRMode", swmr),
        ]
        .into_iter()
        .chain(refusal)
        .chain([("CAPTURE", 1)])
        {
            port.write_int32_blocking(reason(name), 0, value).unwrap();
        }
        for n in 1..=3 {
            publish(&handle, &ramp_u16(4, 5));
            wait_saved(&handle, n);
        }
        assert_eq!(
            port.read_int32_blocking(reason("FILE_NUMBER"), 0).unwrap(),
            3,
            "swmr={swmr} {refusal:?}"
        );
        assert_eq!(
            std::fs::read_dir(dir.path()).unwrap().count(),
            0,
            "swmr={swmr} {refusal:?}"
        );
        port.write_int32_blocking(reason("CAPTURE"), 0, 0).unwrap();
    }

    /// C `openFile` creates the layout tree and the detector datasets
    /// (NDFileHDF5.cpp:270-278), so a file closed before any frame holds them.
    fn assert_zero_frame_file_holds_the_layout(swmr: bool) {
        let file = write_frames_through_layout(
            swmr,
            "zero_frames",
            r#"<hdf5_layout><group name="entry">
              <attribute name="kind" source="constant" value="7" type="int"/>
              <dataset name="data" source="detector" det_default="true"/>
              <group name="NDAttributes" ndattr_default="true"/>
            </group></hdf5_layout>"#,
            0,
        );
        let h5 = H5File::open(&file).unwrap();
        assert!(h5.dataset("entry/data").is_ok(), "swmr={swmr}");
        assert!(!attr_messages(&file, "kind").is_empty(), "swmr={swmr}");
        std::fs::remove_file(&file).ok();
    }

    /// C's frame axis starts at extent 1 and the first write fills that slot
    /// (NDFileHDF5AttributeDataset.cpp:255, NDFileHDF5Dataset.cpp:89), so a file
    /// closed before any frame holds one fill element per dataset.
    fn assert_zero_frame_datasets_hold_one_fill_element(swmr: bool) {
        let file = write_frames_through_layout(
            swmr,
            "zero_extent",
            r#"<hdf5_layout><group name="entry">
              <dataset name="data" source="detector" det_default="true"/>
              <group name="NDAttributes" ndattr_default="true"/>
            </group></hdf5_layout>"#,
            0,
        );
        let h5 = H5File::open(&file).unwrap();
        assert_eq!(
            h5.dataset("entry/data").unwrap().shape().unwrap(),
            vec![1, 4],
            "swmr={swmr}"
        );
        let exposure = h5.dataset("entry/NDAttributes/exposure").unwrap();
        assert_eq!(exposure.shape().unwrap(), vec![1], "swmr={swmr}");
        assert_eq!(
            exposure.read_raw::<f64>().unwrap(),
            vec![0.0],
            "swmr={swmr}"
        );
        std::fs::remove_file(&file).ok();
    }

    #[test]
    fn zero_frame_datasets_hold_one_fill_element() {
        assert_zero_frame_datasets_hold_one_fill_element(false);
    }

    #[test]
    fn swmr_zero_frame_datasets_hold_one_fill_element() {
        assert_zero_frame_datasets_hold_one_fill_element(true);
    }

    /// C creates `timestamp` at open and sets its extent to the captured
    /// rows at close (NDFileHDF5.cpp:2596-2700), so a file closed before any
    /// frame holds it with zero rows.
    fn assert_zero_frame_file_holds_an_empty_timestamp(swmr: bool) {
        let file = write_frames_through_layout(
            swmr,
            "zero_perf",
            r#"<hdf5_layout><group name="entry">
              <dataset name="data" source="detector" det_default="true"/>
              <group name="NDAttributes" ndattr_default="true"/>
            </group></hdf5_layout>"#,
            0,
        );
        let h5 = H5File::open(&file).unwrap();
        assert_eq!(
            h5.dataset("entry/NDAttributes/timestamp")
                .unwrap()
                .shape()
                .unwrap(),
            vec![0, 5],
            "swmr={swmr}"
        );
        std::fs::remove_file(&file).ok();
    }

    #[test]
    fn zero_frame_file_holds_an_empty_timestamp() {
        assert_zero_frame_file_holds_an_empty_timestamp(false);
    }

    #[test]
    fn swmr_zero_frame_file_holds_an_empty_timestamp() {
        assert_zero_frame_file_holds_an_empty_timestamp(true);
    }

    /// An NDAttribute named `timestamp` takes that name in the performance
    /// group first, so C's `createPerformanceDataset` fails, only warns and
    /// drops the performance rows (NDFileHDF5.cpp:313-316, :2661-2668); the
    /// rest of the file — hardlinks, OnFileClose attributes — is written.
    fn assert_timestamp_ndattribute_drops_only_the_perf_rows(swmr: bool) {
        let xml = std::env::temp_dir().join(format!(
            "adcore_layout_perf_clash_{}_{swmr}.xml",
            std::process::id()
        ));
        std::fs::write(
            &xml,
            r#"<hdf5_layout><group name="entry">
              <attribute name="AtClose" source="ndattribute" ndattribute="timestamp" when="OnFileClose"/>
              <dataset name="data" source="detector" det_default="true"/>
              <group name="NDAttributes" ndattr_default="true"/>
              <hardlink name="link" target="/entry/data"/>
            </group></hdf5_layout>"#,
        )
        .unwrap();
        let path = temp_path(&format!("hdf5_perf_clash_{swmr}"));
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(swmr);
        writer.set_num_capture(0);
        writer.set_store_attributes(true);
        writer.set_store_performance(true);
        writer.set_layout_filename(xml.to_str().unwrap());
        let mk = |t: f64| {
            let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
            arr.attributes.add(NDAttribute::new_static(
                "timestamp",
                "",
                NDAttrSource::Driver,
                NDAttrValue::Float64(t),
            ));
            arr
        };
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &mk(0.5),
            )
            .unwrap();
        writer.write_file(&Arc::new(mk(1.5))).unwrap();
        writer.write_file(&Arc::new(mk(2.5))).unwrap();
        writer.close_file().unwrap();
        std::fs::remove_file(&xml).ok();
        assert_eq!(
            printed(&writer),
            [(
                TraceMask::WARNING,
                "NDFileHDF5::writePerformanceDataset: unable to create 'timestamp' dataset."
                    .to_owned()
            )],
            "swmr={swmr}"
        );

        let h5 = H5File::open(&path).unwrap();
        let ts = h5.dataset("entry/NDAttributes/timestamp").unwrap();
        assert_eq!(ts.read_raw::<f64>().unwrap(), [1.5, 2.5], "swmr={swmr}");
        assert_eq!(
            h5.dataset("entry/link").unwrap().shape().unwrap(),
            vec![2, 4]
        );
        let entry = h5.root_group().group("entry").unwrap();
        assert!(entry.attr_names().unwrap().contains(&"AtClose".to_owned()));
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn timestamp_ndattribute_drops_only_the_perf_rows() {
        assert_timestamp_ndattribute_drops_only_the_perf_rows(false);
    }

    #[test]
    fn swmr_timestamp_ndattribute_drops_only_the_perf_rows() {
        assert_timestamp_ndattribute_drops_only_the_perf_rows(true);
    }

    /// Writes `frames` 4x4 frames carrying `AcqT` = 1.0, 2.0, … through a
    /// writer with `HDF5_dimAttDatasets` set, opened on a frame with `AcqT`
    /// 0.5; returns the file.
    fn write_dim_att_file(
        name: &str,
        configure: impl FnOnce(&mut Hdf5Writer),
        mode: NDFileOpenMode,
        frames: usize,
    ) -> std::path::PathBuf {
        let xml =
            std::env::temp_dir().join(format!("adcore_layout_{name}_{}.xml", std::process::id()));
        std::fs::write(
            &xml,
            r#"<hdf5_layout><group name="entry">
              <dataset name="data" source="detector" det_default="true"/>
              <group name="NDAttributes" ndattr_default="true"/>
            </group></hdf5_layout>"#,
        )
        .unwrap();
        let path = temp_path(name);
        let mut writer = Hdf5Writer::new();
        writer.set_store_attributes(true);
        writer.set_dim_att_datasets(true);
        writer.set_layout_filename(xml.to_str().unwrap());
        configure(&mut writer);
        let mk = |v: f64| {
            let mut arr = NDArray::new(
                vec![NDDimension::new(4), NDDimension::new(4)],
                NDDataType::UInt8,
            );
            arr.attributes.add(NDAttribute::new_static(
                "AcqT",
                "",
                NDAttrSource::Driver,
                NDAttrValue::Float64(v),
            ));
            arr
        };
        writer.open_file(&path, mode, &mk(0.5)).unwrap();
        for f in 1..=frames {
            writer.write_file(&Arc::new(mk(f as f64))).unwrap();
        }
        writer.close_file().unwrap();
        std::fs::remove_file(&xml).ok();
        path
    }

    /// `HDF5_dimAttDatasets` gives each NDAttribute dataset the extra-dimension
    /// grid, filled in the detector's odometer order and chunked by the
    /// extra-dimension sizes (NDFileHDF5.cpp:2803-2813, :2869-2920). C oracle:
    /// five frames on X=3, N=2 read `[[1,2],[3,4],[5,0]]`, chunk `[3,2]`.
    fn assert_dim_att_datasets_follow_the_extra_dimension_grid(swmr: bool) {
        let path = write_dim_att_file(
            &format!("hdf5_dimatt_grid_{swmr}"),
            |w| {
                w.set_swmr_mode(swmr);
                // Each frame's flush rewrites the grid's one chunk in place.
                w.set_flush_nth_frame(1);
                w.set_n_extra_dims(1);
                w.set_extra_dim_size(0, 2);
                w.set_extra_dim_size(1, 3);
                w.set_num_capture(6);
            },
            NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
            5,
        );
        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/NDAttributes/AcqT").unwrap();
        assert_eq!(ds.shape().unwrap(), vec![3, 2], "swmr={swmr}");
        assert_eq!(ds.chunk_dims(), Some(vec![3, 2]), "swmr={swmr}");
        assert_eq!(
            ds.read_raw::<f64>().unwrap(),
            [1.0, 2.0, 3.0, 4.0, 5.0, 0.0],
            "swmr={swmr}"
        );
        assert_eq!(ds.max_shape().unwrap(), vec![None, None], "swmr={swmr}");
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn dim_att_datasets_follow_the_extra_dimension_grid() {
        assert_dim_att_datasets_follow_the_extra_dimension_grid(false);
    }

    #[test]
    fn swmr_dim_att_datasets_follow_the_extra_dimension_grid() {
        assert_dim_att_datasets_follow_the_extra_dimension_grid(true);
    }

    /// With no extra dimension a `HDF5_dimAttDatasets` dataset stays 1-D but
    /// chunks by `HDF5_extraDimSizeN`, or 32 for an unlimited capture
    /// (NDFileHDF5.cpp:2885-2909). C oracle: N=2 → `[2]`, NumCapture 0 → `[32]`.
    fn assert_dim_att_series_chunks_by_the_n_dimension(swmr: bool) {
        for (num_capture, chunk) in [(3, 2), (0, 32)] {
            let path = write_dim_att_file(
                &format!("hdf5_dimatt_n_{swmr}_{num_capture}"),
                |w| {
                    w.set_swmr_mode(swmr);
                    w.set_extra_dim_size(0, 2);
                    w.set_num_capture(num_capture);
                },
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                3,
            );
            let h5 = H5File::open(&path).unwrap();
            let ds = h5.dataset("entry/NDAttributes/AcqT").unwrap();
            assert_eq!(ds.read_raw::<f64>().unwrap(), [1.0, 2.0, 3.0]);
            assert_eq!(
                ds.chunk_dims(),
                Some(vec![chunk]),
                "swmr={swmr} num_capture={num_capture}"
            );
            std::fs::remove_file(&path).ok();
        }
    }

    #[test]
    fn dim_att_series_chunks_by_the_n_dimension() {
        assert_dim_att_series_chunks_by_the_n_dimension(false);
    }

    #[test]
    fn swmr_dim_att_series_chunks_by_the_n_dimension() {
        assert_dim_att_series_chunks_by_the_n_dimension(true);
    }

    /// In a Single file `HDF5_dimAttDatasets` gives C's rank-0 dataset, as the
    /// frame carries no frame axis (`configureDimsFromDataset` with
    /// `multiframe` false; C oracle: `AcqT` shape `()`).
    fn assert_dim_att_datasets_in_a_single_file_are_scalar(swmr: bool) {
        let path = write_dim_att_file(
            &format!("hdf5_dimatt_single_{swmr}"),
            |w| w.set_swmr_mode(swmr),
            NDFileOpenMode::WRITE,
            1,
        );
        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/NDAttributes/AcqT").unwrap();
        assert_eq!(ds.shape().unwrap(), Vec::<u64>::new(), "swmr={swmr}");
        assert_eq!(ds.read_raw::<f64>().unwrap(), [1.0], "swmr={swmr}");
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn dim_att_datasets_in_a_single_file_are_scalar() {
        assert_dim_att_datasets_in_a_single_file_are_scalar(false);
    }

    #[test]
    fn swmr_dim_att_datasets_in_a_single_file_are_scalar() {
        assert_dim_att_datasets_in_a_single_file_are_scalar(true);
    }

    /// C writes and flushes NDArrayUniqueId after every other attribute
    /// dataset (NDFileHDF5.cpp:355-390, :2955-2992); rust-hdf5 publishes SWMR
    /// datasets in creation order, so its dataset is created last.
    fn assert_the_unique_id_attribute_dataset_comes_last(swmr: bool) {
        let path = temp_path(&format!("hdf5_uid_last_{swmr}"));
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(swmr);
        writer.set_store_attributes(true);
        let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
        arr.attributes.add(NDAttribute::new_static(
            "AcqT",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Float64(0.1),
        ));
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            )
            .unwrap();
        let names: Vec<&str> = writer
            .attr_datasets
            .iter()
            .map(|ad| ad.name.as_str())
            .collect();
        assert_eq!(
            names.last(),
            Some(&"NDArrayUniqueId"),
            "swmr={swmr} {names:?}"
        );
        if swmr {
            let created: Vec<usize> = writer
                .attr_datasets
                .iter()
                .map(|ad| match ad.sink {
                    AttrSink::Swmr(i)
                    | AttrSink::SwmrGrid { index: i, .. }
                    | AttrSink::SwmrScalar(i) => i,
                    _ => unreachable!("a SWMR file's dataset has its index"),
                })
                .collect();
            assert!(created.is_sorted(), "{created:?}");
        }
        writer.close_file().unwrap();
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn the_unique_id_attribute_dataset_comes_last() {
        assert_the_unique_id_attribute_dataset_comes_last(false);
    }

    #[test]
    fn swmr_the_unique_id_attribute_dataset_comes_last() {
        assert_the_unique_id_attribute_dataset_comes_last(true);
    }

    /// C refuses a negative capture count, then still verifies the layout,
    /// and creates no file (NDFileHDF5.cpp:205-217).
    #[test]
    fn open_refuses_a_negative_num_capture() {
        let path = temp_path("hdf5_negative_num_capture");
        let arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
        let invalid = "NDFileHDF5::openFile Invalid number of frames to capture: -1. \
                       Please specify a number >= 0\n";
        let bad_layout =
            "NDFileHDF5::verifyLayoutXMLFile XML description file could not be opened.\n";
        for (layout, want) in [
            ("", vec![invalid]),
            ("/nonexistent/l.xml", vec![invalid, bad_layout]),
        ] {
            let mut writer = Hdf5Writer::new();
            writer.set_num_capture(-1);
            writer.set_layout_filename(layout);
            let r = writer.open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            );
            let Err(ADError::Reported { lines, .. }) = r else {
                panic!("layout {layout:?}: {r:?}");
            };
            assert_eq!(lines, want, "layout {layout:?}");
            assert!(!path.exists(), "layout {layout:?}");
        }
    }

    /// Under `HDF5_dimAttDatasets` a frame `detector_data_destination` sends
    /// to another dataset writes no OnFrame element (NDFileHDF5.cpp:1561-1567),
    /// so each attribute dataset is as long as the default dataset.
    fn assert_dim_att_datasets_skip_a_frame_sent_elsewhere(swmr: bool) {
        let xml = std::env::temp_dir().join(format!(
            "adcore_layout_dimatt_dest_{swmr}_{}.xml",
            std::process::id()
        ));
        std::fs::write(
            &xml,
            r#"<hdf5_layout>
              <global name="detector_data_destination" ndattribute="dest"/>
              <group name="entry">
                <dataset name="data1" source="detector" det_default="true"/>
                <dataset name="data2" source="detector"/>
                <group name="NDAttributes" ndattr_default="true"/>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();
        for (dim_att, want) in [(true, vec![1.0, 3.0]), (false, vec![1.0, 2.0, 3.0])] {
            let path = temp_path(&format!("hdf5_dimatt_dest_{swmr}_{dim_att}"));
            let mut writer = Hdf5Writer::new();
            writer.set_swmr_mode(swmr);
            writer.set_num_capture(3);
            writer.set_store_attributes(true);
            writer.set_dim_att_datasets(dim_att);
            writer.set_layout_filename(xml.to_str().unwrap());
            let mk = |v: f64, dest: &str| {
                let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
                arr.attributes.add(NDAttribute::new_static(
                    "AcqT",
                    "",
                    NDAttrSource::Driver,
                    NDAttrValue::Float64(v),
                ));
                arr.attributes.add(NDAttribute::new_static(
                    "dest",
                    "",
                    NDAttrSource::Driver,
                    NDAttrValue::String(dest.into()),
                ));
                arr
            };
            writer
                .open_file(
                    &path,
                    NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                    &mk(0.5, ""),
                )
                .unwrap();
            for (v, dest) in [(1.0, ""), (2.0, "/entry/data2"), (3.0, "")] {
                writer.write_file(&Arc::new(mk(v, dest))).unwrap();
            }
            writer.close_file().unwrap();
            let h5 = H5File::open(&path).unwrap();
            let ds = h5.dataset("entry/NDAttributes/AcqT").unwrap();
            let what = format!("swmr={swmr} dim_att={dim_att}");
            assert_eq!(ds.read_raw::<f64>().unwrap(), want, "{what}");
            let frames = |name: &str| h5.dataset(name).unwrap().shape().unwrap()[0];
            assert_eq!(
                (frames("entry/data1"), frames("entry/data2")),
                (2, 1),
                "{what}"
            );
            std::fs::remove_file(&path).ok();
        }
        std::fs::remove_file(&xml).ok();
    }

    #[test]
    fn dim_att_datasets_skip_a_frame_sent_elsewhere() {
        assert_dim_att_datasets_skip_a_frame_sent_elsewhere(false);
    }

    #[test]
    fn swmr_dim_att_datasets_skip_a_frame_sent_elsewhere() {
        assert_dim_att_datasets_skip_a_frame_sent_elsewhere(true);
    }

    /// Write UInt8 4x4 frames `1, 2, …` carrying `PosX`/`PosN` Int32
    /// NDAttributes, in PositionMode; each write's result is returned.
    fn write_positioned(
        name: &str,
        swmr: bool,
        configure: impl FnOnce(&mut Hdf5Writer),
        positions: &[(i32, i32)],
    ) -> (std::path::PathBuf, Vec<ADResult<()>>) {
        write_positioned_changing(name, swmr, configure, |_| {}, positions)
    }

    /// `write_positioned`, with `after_first` changing the settings once
    /// the first frame is written.
    fn write_positioned_changing(
        name: &str,
        swmr: bool,
        configure: impl FnOnce(&mut Hdf5Writer),
        after_first: impl FnOnce(&mut Hdf5Writer),
        positions: &[(i32, i32)],
    ) -> (std::path::PathBuf, Vec<ADResult<()>>) {
        let xml =
            std::env::temp_dir().join(format!("adcore_layout_{name}_{}.xml", std::process::id()));
        std::fs::write(
            &xml,
            r#"<hdf5_layout><group name="entry">
              <dataset name="data" source="detector" det_default="true"/>
              <group name="NDAttributes" ndattr_default="true"/>
            </group></hdf5_layout>"#,
        )
        .unwrap();
        let path = temp_path(name);
        let mut writer = Hdf5Writer::new();
        writer.set_layout_filename(xml.to_str().unwrap());
        writer.set_swmr_mode(swmr);
        writer.set_pos_running(true);
        writer.set_pos_name(0, "PosN");
        writer.set_pos_name(1, "PosX");
        configure(&mut writer);
        let mk = |v: u8, (x, n): (i32, i32)| {
            let mut arr = NDArray::with_data(
                vec![NDDimension::new(4), NDDimension::new(4)],
                NDDataBuffer::from_vec::<u8>(vec![v; 16]),
            );
            for (name, pos) in [("PosX", x), ("PosN", n)] {
                arr.attributes.add(NDAttribute::new_static(
                    name,
                    "",
                    NDAttrSource::Driver,
                    NDAttrValue::Int32(pos),
                ));
            }
            arr
        };
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &mk(0, (0, 0)),
            )
            .unwrap();
        let mut results = Vec::new();
        let mut after_first = Some(after_first);
        for (i, &pos) in positions.iter().enumerate() {
            let r = writer.write_file(&Arc::new(mk(i as u8 + 1, pos)));
            let aborted = r.as_ref().is_err_and(|e| e.is_aborted());
            results.push(r);
            if aborted {
                break;
            }
            if let Some(change) = after_first.take() {
                change(&mut writer);
            }
        }
        if !results.last().is_some_and(|r| r.is_err()) {
            writer.close_file().unwrap();
        }
        std::fs::remove_file(&xml).ok();
        (path, results)
    }

    /// The data's shape and each frame cell's pixel value, row-major.
    fn positioned_cells(path: &std::path::Path) -> (Vec<u64>, Vec<u8>) {
        let h5 = H5File::open(path).unwrap();
        let ds = h5.dataset("entry/data").unwrap();
        let cells = ds
            .read_raw::<u8>()
            .unwrap()
            .chunks(16)
            .map(|c| c[0])
            .collect();
        (ds.shape().unwrap(), cells)
    }

    /// PositionMode places each frame where its `PosNameDim*` NDAttributes
    /// say and grows each extra dimension to the furthest position
    /// (NDFileHDF5.cpp:1480-1517, NDFileHDF5Dataset.cpp:161-185). C oracle:
    /// (x, n) = (2,1) (0,0) (1,1) (0,1) on X=3, N=2 give shape (3,2,4,4).
    fn assert_positions_place_frames_on_the_extra_dimensions(swmr: bool) {
        let (path, results) = write_positioned(
            &format!("hdf5_pos_grid_{swmr}"),
            swmr,
            |w| {
                w.set_n_extra_dims(1);
                w.set_extra_dim_size(0, 2);
                w.set_extra_dim_size(1, 3);
                w.set_num_capture(6);
            },
            &[(2, 1), (0, 0), (1, 1), (0, 1)],
        );
        assert!(results.iter().all(Result::is_ok), "swmr={swmr}");
        assert_eq!(
            positioned_cells(&path),
            (vec![3, 2, 4, 4], vec![2, 4, 0, 3, 0, 1]),
            "swmr={swmr}"
        );
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn positions_place_frames_on_the_extra_dimensions() {
        assert_positions_place_frames_on_the_extra_dimensions(false);
    }

    #[test]
    fn swmr_positions_place_frames_on_the_extra_dimensions() {
        assert_positions_place_frames_on_the_extra_dimensions(true);
    }

    /// A Single file has no extra dimensions: C sets nExtraDims to 0 as it
    /// opens one (NDFileHDF5.cpp:225-230), so a positioned frame needs only
    /// its first position and the file is the one nExtraDims 0 writes. That
    /// position may lie past extraDimSizeN, which bounds no axis of the file:
    /// the attribute `HDF5_posIndexDimN` names is a series up to it (C
    /// `extendIndexDataSet`).
    fn assert_single_files_have_no_extra_dimensions(swmr: bool) {
        let xml = std::env::temp_dir().join(format!(
            "adcore_layout_hdf5_single_extra_{swmr}_{}.xml",
            std::process::id()
        ));
        std::fs::write(
            &xml,
            r#"<hdf5_layout><group name="entry">
              <dataset name="data" source="detector" det_default="true"/>
              <group name="NDAttributes" ndattr_default="true"/>
            </group></hdf5_layout>"#,
        )
        .unwrap();
        let write = |n_extra: usize, attrs: &[(&str, i32)]| {
            let path = temp_path(&format!(
                "hdf5_single_extra_{swmr}_{n_extra}_{}",
                attrs.len()
            ));
            let mut w = Hdf5Writer::new();
            w.set_layout_filename(xml.to_str().unwrap());
            w.set_swmr_mode(swmr);
            w.set_n_extra_dims(n_extra);
            w.set_extra_dim_size(0, 2);
            w.set_extra_dim_size(1, 3);
            w.set_pos_running(true);
            w.set_dim_att_datasets(true);
            for (i, name) in ["PosN", "PosX"].into_iter().enumerate() {
                w.set_pos_name(i, name);
                w.set_pos_index_name(i, name);
            }
            let mut arr = NDArray::with_data(
                vec![NDDimension::new(4), NDDimension::new(4)],
                NDDataBuffer::from_vec::<u8>(vec![7; 16]),
            );
            for &(name, pos) in attrs {
                arr.attributes.add(NDAttribute::new_static(
                    name,
                    "",
                    NDAttrSource::Driver,
                    NDAttrValue::Int32(pos),
                ));
            }
            w.open_file(&path, NDFileOpenMode::WRITE, &arr).unwrap();
            let written = w.write_file(&Arc::new(arr));
            assert!(
                written.is_ok(),
                "swmr={swmr} nExtraDims={n_extra} {attrs:?}: {written:?}"
            );
            w.close_file().unwrap();
            let h5 = H5File::open(&path).unwrap();
            let data = h5.dataset("entry/data").unwrap();
            let file = (
                data.shape().unwrap(),
                data.read_raw::<u8>().unwrap(),
                ["PosN", "PosX"].map(|n| {
                    h5.dataset(&format!("entry/NDAttributes/{n}"))
                        .ok()
                        .map(|d| (d.shape().unwrap(), d.read_raw::<i32>().unwrap()))
                }),
            );
            std::fs::remove_file(&path).ok();
            file
        };
        for attrs in [&[("PosN", 1)][..], &[("PosN", 1), ("PosX", 2)]] {
            assert_eq!(write(1, attrs), write(0, attrs), "swmr={swmr} {attrs:?}");
        }
        for pos in [1, 2, 5] {
            let (.., [index, _]) = write(0, &[("PosN", pos)]);
            let mut series = vec![0; pos as usize];
            series.push(pos);
            assert_eq!(
                index,
                Some((vec![series.len() as u64], series)),
                "swmr={swmr}"
            );
        }
        std::fs::remove_file(&xml).ok();
    }

    #[test]
    fn single_files_have_no_extra_dimensions() {
        assert_single_files_have_no_extra_dimensions(false);
    }

    #[test]
    fn swmr_single_files_have_no_extra_dimensions() {
        assert_single_files_have_no_extra_dimensions(true);
    }

    /// A positioned file keeps the extra axes it opened with. posRunning off
    /// with NumCapture 0 resets nExtraDims while the file is open; C reads
    /// both again for each frame, so its frames then carry one position for
    /// two axes.
    #[test]
    fn a_positioned_file_places_frames_on_the_axes_it_opened_with() {
        let n_reset = |w: &mut Hdf5Writer| {
            w.set_pos_running(false);
            w.set_n_extra_dims(0);
            w.set_pos_running(true);
        };
        let pos_off = |w: &mut Hdf5Writer| w.set_pos_running(false);
        let changes: [(&str, &dyn Fn(&mut Hdf5Writer)); 2] =
            [("n_reset", &n_reset), ("pos_off", &pos_off)];
        for swmr in [false, true] {
            for (change, after_first) in changes {
                let (path, results) = write_positioned_changing(
                    &format!("hdf5_pos_open_axes_{change}_{swmr}"),
                    swmr,
                    |w| {
                        w.set_n_extra_dims(1);
                        w.set_extra_dim_size(0, 2);
                        w.set_extra_dim_size(1, 3);
                        w.set_num_capture(6);
                    },
                    after_first,
                    &[(2, 1), (0, 0), (1, 1), (0, 1)],
                );
                assert!(
                    results.iter().all(Result::is_ok),
                    "{change} swmr={swmr}: {results:?}"
                );
                assert_eq!(
                    positioned_cells(&path),
                    (vec![3, 2, 4, 4], vec![2, 4, 0, 3, 0, 1]),
                    "{change} swmr={swmr}"
                );
                std::fs::remove_file(&path).ok();
            }
        }
    }

    /// A file opened without PositionMode keeps appending frames in order
    /// when posRunning turns on while it is open.
    #[test]
    fn a_file_opened_unpositioned_appends_after_posrunning_turns_on() {
        for swmr in [false, true] {
            let (path, results) = write_positioned_changing(
                &format!("hdf5_pos_turned_on_{swmr}"),
                swmr,
                |w| {
                    w.set_pos_running(false);
                    w.set_num_capture(4);
                },
                |w| w.set_pos_running(true),
                &[(0, 0), (0, 3), (0, 1), (0, 2)],
            );
            assert!(
                results.iter().all(Result::is_ok),
                "swmr={swmr}: {results:?}"
            );
            assert_eq!(
                positioned_cells(&path),
                (vec![4, 4, 4], vec![1, 2, 3, 4]),
                "swmr={swmr}"
            );
            std::fs::remove_file(&path).ok();
        }
    }

    /// Each extra axis chunks at its `extraDimChunk` clamped to its size, the
    /// innermost at nFramesChunks (NDFileHDF5.cpp:3184-3274), and frames
    /// sharing a chunk land in any order. C oracle: X chunk 2 on X=3 gives
    /// (2,1,4,4); Y chunk 2, X chunk 5, nFramesChunks 2 on (2,3,2) give
    /// (2,3,2,4,4).
    fn assert_extra_dim_chunks_follow_c(swmr: bool) {
        let x_chunk = |w: &mut Hdf5Writer| {
            w.set_n_extra_dims(1);
            w.set_extra_dim_size(0, 2);
            w.set_extra_dim_size(1, 3);
            w.set_extra_dim_chunk(1, 2);
            w.set_num_capture(6);
        };
        let cases: [(
            &str,
            Box<dyn FnOnce(&mut Hdf5Writer)>,
            &[(i32, i32)],
            &[u64],
            &[u8],
        ); 3] = [
            (
                "seq",
                Box::new(move |w: &mut Hdf5Writer| {
                    x_chunk(w);
                    w.set_pos_running(false);
                }),
                &[(0, 0); 6],
                &[2, 1, 4, 4],
                &[1, 2, 3, 4, 5, 6],
            ),
            (
                "pos",
                Box::new(move |w: &mut Hdf5Writer| {
                    x_chunk(w);
                    w.set_n_frames_chunks(2);
                }),
                &[(2, 1), (0, 0), (1, 1), (0, 1)],
                &[2, 2, 4, 4],
                &[2, 4, 0, 3, 0, 1],
            ),
            (
                "yx",
                Box::new(|w: &mut Hdf5Writer| {
                    w.set_pos_running(false);
                    w.set_n_extra_dims(2);
                    w.set_extra_dim_size(0, 2);
                    w.set_extra_dim_size(1, 3);
                    w.set_extra_dim_size(2, 2);
                    w.set_extra_dim_chunk(1, 5);
                    w.set_extra_dim_chunk(2, 2);
                    w.set_n_frames_chunks(2);
                    w.set_num_capture(12);
                }),
                &[(0, 0); 7],
                &[2, 3, 2, 4, 4],
                &[1, 2, 3, 4, 5, 6, 7, 0, 0, 0, 0, 0],
            ),
        ];
        for (name, configure, positions, chunk, cells) in cases {
            let (path, results) = write_positioned(
                &format!("hdf5_ed_chunk_{name}_{swmr}"),
                swmr,
                configure,
                positions,
            );
            assert!(results.iter().all(Result::is_ok), "{name} swmr={swmr}");
            let h5 = H5File::open(&path).unwrap();
            let ds = h5.dataset("entry/data").unwrap();
            assert_eq!(ds.chunk_dims().unwrap(), chunk, "{name} swmr={swmr}");
            assert_eq!(positioned_cells(&path).1, cells, "{name} swmr={swmr}");
            std::fs::remove_file(&path).ok();
        }
    }

    #[test]
    fn extra_dim_chunks_follow_c() {
        assert_extra_dim_chunks_follow_c(false);
    }

    #[test]
    fn swmr_extra_dim_chunks_follow_c() {
        assert_extra_dim_chunks_follow_c(true);
    }

    /// With no extra dimensions the position is the frame index, bounded by
    /// `extraDimSizeN`, and frames sharing an `nFramesChunks`-deep chunk land
    /// in any order (C oracle: N = 2, 0, 1 on N=3 give (3,4,4)). The frame
    /// axis is NumCapture deep, unlimited when that is 0, and chunked at
    /// nFramesChunks on both paths (C oracle: (2,4,4) in a SWMR file).
    fn assert_positions_place_frames_on_the_frame_axis(swmr: bool, frames_chunks: usize) {
        for (num_capture, max) in [(3, Some(3)), (0, None)] {
            for (positions, want) in [
                (&[2, 0, 1][..], (vec![3, 4, 4], vec![2, 3, 1])),
                (&[1][..], (vec![2, 4, 4], vec![0, 1])),
            ] {
                let positions: Vec<(i32, i32)> = positions.iter().map(|&n| (0, n)).collect();
                let (path, results) = write_positioned(
                    &format!(
                        "hdf5_pos_series_{swmr}_{frames_chunks}_{num_capture}_{}",
                        positions.len()
                    ),
                    swmr,
                    |w| {
                        w.set_extra_dim_size(0, 3);
                        w.set_num_capture(num_capture);
                        w.set_n_frames_chunks(frames_chunks);
                    },
                    &positions,
                );
                let at = format!("swmr={swmr} nc={num_capture} {positions:?}");
                assert!(results.iter().all(Result::is_ok), "{at}");
                assert_eq!(positioned_cells(&path), want, "{at}");
                let h5 = H5File::open(&path).unwrap();
                let ds = h5.dataset("entry/data").unwrap();
                assert_eq!(ds.max_shape().unwrap(), [max, Some(4), Some(4)], "{at}");
                assert_eq!(
                    ds.chunk_dims().unwrap(),
                    [frames_chunks as u64, 4, 4],
                    "{at}"
                );
                std::fs::remove_file(&path).ok();
            }
        }
    }

    #[test]
    fn positions_place_frames_on_the_frame_axis() {
        assert_positions_place_frames_on_the_frame_axis(false, 1);
        assert_positions_place_frames_on_the_frame_axis(false, 2);
    }

    #[test]
    fn swmr_positions_place_frames_on_the_frame_axis() {
        assert_positions_place_frames_on_the_frame_axis(true, 1);
        assert_positions_place_frames_on_the_frame_axis(true, 2);
    }

    /// A position past its extra dimension, or a missing position attribute,
    /// aborts the file with C's lines; the frames before it stay (C oracle:
    /// (1,0) then (3,0) on X=3 leave (2,1,4,4); a missing one leaves the
    /// initial (1,1,4,4)).
    #[test]
    fn a_bad_position_aborts_the_file() {
        let abort = "NDFileHDF5::writeFile ERROR: could not write to dataset. Aborting\n";
        for (name, pos_n, positions, line, want) in [
            (
                "past",
                "PosN",
                &[(1, 0), (3, 0)][..],
                "NDFileHDF5Dataset::extendDataSet ERROR extending the dataset [data] failed\n",
                (vec![2, 1, 4, 4], vec![0, 1]),
            ),
            (
                "missing",
                "Nope",
                &[(1, 0)][..],
                "NDFileHDF5::findPositionIndex ERROR: could not find position attribute \
                 Nope in list. Aborting\n",
                (vec![1, 1, 4, 4], vec![0]),
            ),
        ] {
            let (path, results) = write_positioned(
                &format!("hdf5_pos_bad_{name}"),
                false,
                |w| {
                    w.set_n_extra_dims(1);
                    w.set_extra_dim_size(0, 2);
                    w.set_extra_dim_size(1, 3);
                    w.set_num_capture(6);
                    w.set_pos_name(0, pos_n);
                },
                positions,
            );
            let err = results.last().unwrap().as_ref().unwrap_err();
            assert!(err.is_aborted(), "{name}");
            assert_eq!(err.lines(), [line, abort], "{name}");
            assert_eq!(positioned_cells(&path), want, "{name}");
            std::fs::remove_file(&path).ok();
        }
    }

    /// C creates `timestamp` at open and its abort closes without
    /// `writePerformanceDataset`, so the aborted file holds it unwritten (C
    /// oracle: (1,5), maxshape (None,None), chunk (6,5), fill 0).
    #[test]
    fn an_aborted_file_keeps_the_unwritten_performance_dataset() {
        for swmr in [false, true] {
            let (path, results) = write_positioned(
                &format!("hdf5_pos_abort_perf_{swmr}"),
                swmr,
                |w| {
                    w.set_store_performance(true);
                    w.set_n_extra_dims(1);
                    w.set_extra_dim_size(0, 2);
                    w.set_extra_dim_size(1, 3);
                    w.set_num_capture(6);
                },
                &[(1, 0), (3, 0)],
            );
            let err = results.last().unwrap().as_ref().unwrap_err();
            assert!(err.is_aborted(), "swmr={swmr}");
            let h5 = H5File::open(&path).unwrap();
            let ds = h5.dataset("entry/NDAttributes/timestamp").unwrap();
            assert_eq!(ds.shape().unwrap(), [1, 5], "swmr={swmr}");
            assert_eq!(ds.max_shape().unwrap(), [None, None], "swmr={swmr}");
            assert_eq!(ds.chunk_dims().unwrap(), [6, 5], "swmr={swmr}");
            assert_eq!(ds.read_raw::<f64>().unwrap(), [0.0; 5], "swmr={swmr}");
            std::fs::remove_file(&path).ok();
        }
    }

    /// Under HDF5_dimAttDatasets an attribute goes where its frame goes, and
    /// the one `HDF5_posIndexDimX` names is a series of the X offsets (C
    /// oracle). With no extra dimensions the series axis is N. Every axis is
    /// unlimited and an index series chunks by `calculateAttributeChunking`
    /// (NDFileHDF5AttributeDataset.cpp:301, NDFileHDF5.cpp:2845).
    fn assert_positions_place_attributes(swmr: bool) {
        let attrs = |w: &mut Hdf5Writer| {
            w.set_store_attributes(true);
            w.set_dim_att_datasets(true);
            w.set_pos_index_name(1, "PosX");
        };
        let (path, results) = write_positioned(
            &format!("hdf5_pos_attrs_{swmr}"),
            swmr,
            |w| {
                attrs(w);
                w.set_n_extra_dims(1);
                w.set_extra_dim_size(0, 2);
                w.set_extra_dim_size(1, 3);
                w.set_num_capture(6);
            },
            &[(2, 1), (0, 0), (1, 1), (0, 1)],
        );
        assert!(results.iter().all(Result::is_ok), "swmr={swmr}");
        let read = |path: &std::path::Path, name: &str| {
            let h5 = H5File::open(path).unwrap();
            let ds = h5.dataset(&format!("entry/NDAttributes/{name}")).unwrap();
            let max = ds.max_shape().unwrap();
            assert!(
                max.iter().all(Option::is_none),
                "swmr={swmr} {name} {max:?}"
            );
            (
                ds.shape().unwrap(),
                ds.chunk_dims().unwrap(),
                ds.read_raw::<i32>().unwrap(),
            )
        };
        assert_eq!(
            read(&path, "PosN"),
            (vec![3, 2], vec![3, 2], vec![0, 1, 0, 1, 0, 1]),
            "swmr={swmr}"
        );
        assert_eq!(
            read(&path, "PosX"),
            (vec![3], vec![6], vec![0, 1, 2]),
            "swmr={swmr}"
        );
        std::fs::remove_file(&path).ok();

        let (path, results) = write_positioned(
            &format!("hdf5_pos_attrs_n_{swmr}"),
            swmr,
            |w| {
                attrs(w);
                w.set_extra_dim_size(0, 3);
                w.set_num_capture(3);
            },
            &[(0, 2), (0, 0), (0, 1)],
        );
        assert!(results.iter().all(Result::is_ok), "swmr={swmr}");
        assert_eq!(
            read(&path, "PosN"),
            (vec![3], vec![3], vec![0, 1, 2]),
            "swmr={swmr}"
        );
        std::fs::remove_file(&path).ok();
    }

    /// The grid's sizes are PVs, so a position in it can lie past all memory:
    /// that element fails, and the dataset takes the next one as before.
    #[test]
    fn a_position_with_no_memory_before_it_leaves_the_grid_as_it_was() {
        const MOST: u64 = i32::MAX as u64;
        let attr = NDAttribute::new_static("PosX", "", NDAttrSource::Driver, NDAttrValue::Int32(0));
        let dir = tempfile::tempdir().unwrap();
        for swmr in [false, true] {
            // 2^62 bytes, and more than a `usize` counts.
            for dims in [vec![1 << 30, 1 << 30], vec![MOST, MOST, MOST]] {
                let last: Vec<u64> = dims.iter().map(|d| d - 1).collect();
                let zero = vec![0; dims.len()];
                let chunk = vec![1; dims.len()];
                let shape = AttrShape::Grid { dims, chunk };
                let name = ("entry".to_string(), "PosX".to_string());
                let mut ds = AttributeDataset::new(
                    &attr,
                    name.0,
                    name.1,
                    LayoutWhen::OnFrame,
                    shape,
                    (0..zero.len()).collect(),
                );
                let file = H5File::create(dir.path().join("grid.h5")).unwrap();
                let (cells, dirty) = Default::default();
                ds.sink = if swmr {
                    let index = 0;
                    AttrSink::SwmrGrid {
                        index,
                        cells,
                        dirty,
                    }
                } else {
                    let ds = ds.create(&file.root_group()).unwrap();
                    AttrSink::Grid { ds, cells, dirty }
                };
                for (at, taken) in [(&zero, true), (&last, false), (&zero, true)] {
                    let put = ds.put(&7i32.to_le_bytes(), Some(at.clone()), None);
                    if !taken {
                        assert!(matches!(put, Err(ADError::OutOfMemory(_))), "{put:?}");
                    } else {
                        put.unwrap();
                    }
                }
                let (AttrSink::Grid { cells, dirty, .. } | AttrSink::SwmrGrid { cells, dirty, .. }) =
                    &ds.sink
                else {
                    unreachable!()
                };
                assert_eq!((&cells[..], dirty.len()), (&7i32.to_le_bytes()[..], 1));
                assert_eq!((ds.count, ds.extent), (2, vec![1; zero.len()]));
            }
        }
    }

    #[test]
    fn positions_place_attributes() {
        assert_positions_place_attributes(false);
    }

    #[test]
    fn swmr_positions_place_attributes() {
        assert_positions_place_attributes(true);
    }

    /// PositionMode, PosNameDim* and PosIndexDim* reach the writer.
    #[test]
    fn position_params_reach_the_settings() {
        let (proc, mut base) = hdf5_port();
        for (name, v) in [("HDF5_posNameDimX", "PosX"), ("HDF5_posIndexDimY", "PosY")] {
            proc.validate_octet(
                idx(&base, name),
                0,
                v.as_bytes(),
                WriteVerdict::Accept(v.into()),
                &base,
            );
        }
        proc.validate_int32(
            idx(&base, "HDF5_posRunning"),
            0,
            1,
            WriteVerdict::Accept(1),
            &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
        );
        assert!(proc.settings.get(|s| s.pos_running));
        assert_eq!(proc.settings.get(|s| s.pos_names[1].clone()), "PosX");
        assert_eq!(proc.settings.get(|s| s.pos_index_names[2].clone()), "PosY");
    }

    #[test]
    fn extra_dim_chunk_reaches_the_settings() {
        let (proc, mut base) = hdf5_port();
        proc.validate_int32(
            idx(&base, "HDF5_extraDimChunkX"),
            0,
            2,
            WriteVerdict::Accept(2),
            &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
        );
        assert_eq!(proc.settings.get(|s| s.extra_dims[1].chunk), 2);
    }

    /// An extra-dimension grid starts at C's `dims_`, 1 on each leading
    /// axis, so a file closed before any frame holds (1,1,4,4) (C oracle: a
    /// file aborted on its first frame).
    fn assert_empty_extra_dim_grid_has_the_initial_extent(swmr: bool) {
        let path = temp_path(&format!("hdf5_empty_grid_{swmr}"));
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(swmr);
        writer.set_n_extra_dims(1);
        writer.set_extra_dim_size(0, 2);
        writer.set_extra_dim_size(1, 3);
        let arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            )
            .unwrap();
        writer.close_file().unwrap();
        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(ds.shape().unwrap(), vec![1, 1, 4, 4], "swmr={swmr}");
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn empty_extra_dim_grid_has_the_initial_extent() {
        assert_empty_extra_dim_grid_has_the_initial_extent(false);
    }

    #[test]
    fn swmr_empty_extra_dim_grid_has_the_initial_extent() {
        assert_empty_extra_dim_grid_has_the_initial_extent(true);
    }

    #[test]
    fn zero_frame_file_holds_the_layout() {
        assert_zero_frame_file_holds_the_layout(false);
    }

    #[test]
    fn swmr_zero_frame_file_holds_the_layout() {
        assert_zero_frame_file_holds_the_layout(true);
    }

    /// C's default NDAttribute group is the `ndattr_default` group, else the
    /// file root, else none under `auto_ndattr_default="false"`
    /// (NDFileHDF5.cpp:2766-2782, :2829); `timestamp` goes there too unless
    /// the layout puts it in a group named `performance` (:2603-2632).
    fn assert_default_groups_follow_c(swmr: bool) {
        let has = |path: &Path, ds: &str| H5File::open(path).unwrap().dataset(ds).is_ok();
        let root = write_through_layout(
            swmr,
            "root_home",
            r#"<hdf5_layout><group name="entry">
              <dataset name="data" source="detector" det_default="true"/>
            </group></hdf5_layout>"#,
        );
        assert!(has(&root, "exposure"), "swmr={swmr}");
        assert!(!has(&root, "NDAttributes/exposure"), "swmr={swmr}");
        assert!(has(&root, "timestamp"), "swmr={swmr}");
        assert!(!has(&root, "performance/timestamp"), "swmr={swmr}");
        std::fs::remove_file(&root).ok();

        let none = write_through_layout(
            swmr,
            "no_home",
            r#"<hdf5_layout auto_ndattr_default="false"><group name="entry">
              <dataset name="data" source="detector" det_default="true"/>
            </group></hdf5_layout>"#,
        );
        assert!(has(&none, "entry/data"), "swmr={swmr}");
        for ds in [
            "exposure",
            "NDAttributes/exposure",
            "timestamp",
            "performance/timestamp",
        ] {
            assert!(!has(&none, ds), "swmr={swmr} {ds}");
        }
        std::fs::remove_file(&none).ok();

        for (group, want) in [
            ("perf", "entry/NDAttributes/timestamp"),
            ("performance", "entry/performance/timestamp"),
        ] {
            let file = write_through_layout(
                swmr,
                group,
                &format!(
                    r#"<hdf5_layout><group name="entry">
                      <dataset name="data" source="detector" det_default="true"/>
                      <group name="NDAttributes" ndattr_default="true"/>
                      <group name="{group}"><dataset name="timestamp"/></group>
                    </group></hdf5_layout>"#
                ),
            );
            assert!(has(&file, "entry/NDAttributes/exposure"), "swmr={swmr}");
            assert!(has(&file, want), "swmr={swmr} {want}");
            assert!(!has(&file, "entry/perf/timestamp"), "swmr={swmr} {group}");
            std::fs::remove_file(&file).ok();
        }
    }

    /// C's layout tree keeps each group's children in `std::map`s, so every
    /// first-match lookup (`find_dset_ndattr`, `find_detector_default_dset`,
    /// `find_ndattr_default_group`; NDFileHDF5Layout.cpp:430-520) takes them in
    /// name order, not document order.
    fn assert_layout_lookups_take_name_order(swmr: bool) {
        let file = write_through_layout(
            swmr,
            "name_order",
            r#"<hdf5_layout><group name="entry">
              <group name="zeta"><dataset name="acq" source="ndattribute" ndattribute="exposure"/></group>
              <group name="alpha"><dataset name="acq" source="ndattribute" ndattribute="exposure"/></group>
              <dataset name="zdata" source="detector" det_default="true"/>
              <dataset name="adata" source="detector" det_default="true"/>
              <group name="zz" ndattr_default="true"/>
              <group name="aa" ndattr_default="true"/>
            </group></hdf5_layout>"#,
        );
        let h5 = H5File::open(&file).unwrap();
        assert!(h5.dataset("entry/alpha/acq").is_ok(), "swmr={swmr}");
        assert!(h5.dataset("entry/zeta/acq").is_err(), "swmr={swmr}");
        assert!(h5.dataset("entry/aa/timestamp").is_ok(), "swmr={swmr}");
        assert!(h5.dataset("entry/zz/timestamp").is_err(), "swmr={swmr}");
        assert_eq!(
            h5.dataset("entry/adata").unwrap().shape().unwrap()[0],
            2,
            "swmr={swmr}"
        );
        std::fs::remove_file(&file).ok();
    }

    /// C refuses a group or dataset whose name its group already holds
    /// (`Group::name_exist`, NDFileHDF5Layout.cpp:329-383, :615-625): the
    /// first wins and the file is written.
    fn assert_layout_duplicate_names_keep_first(swmr: bool) {
        let file = write_through_layout(
            swmr,
            "dup_names",
            r#"<hdf5_layout><group name="entry">
              <dataset name="data" source="detector" det_default="true"/>
              <group name="g"><dataset name="first" source="constant" value="1" type="int"/></group>
              <group name="g"><dataset name="second" source="constant" value="2" type="int"/></group>
              <group name="data"><attribute name="x" source="constant" value="1" type="int"/></group>
              <group name="NDAttributes" ndattr_default="true"/>
            </group></hdf5_layout>"#,
        );
        let h5 = H5File::open(&file).unwrap();
        assert_eq!(
            h5.dataset("entry/data").unwrap().shape().unwrap(),
            vec![2, 4],
            "swmr={swmr}"
        );
        assert!(h5.dataset("entry/g/first").is_ok(), "swmr={swmr}");
        assert!(h5.dataset("entry/g/second").is_err(), "swmr={swmr}");
        assert!(
            h5.dataset("entry/NDAttributes/timestamp").is_ok(),
            "swmr={swmr}"
        );
        std::fs::remove_file(&file).ok();
    }

    #[test]
    fn layout_duplicate_names_keep_first() {
        assert_layout_duplicate_names_keep_first(false);
    }

    #[test]
    fn swmr_layout_duplicate_names_keep_first() {
        assert_layout_duplicate_names_keep_first(true);
    }

    #[test]
    fn layout_lookups_take_name_order() {
        assert_layout_lookups_take_name_order(false);
    }

    #[test]
    fn swmr_layout_lookups_take_name_order() {
        assert_layout_lookups_take_name_order(true);
    }

    #[test]
    fn default_groups_follow_c() {
        assert_default_groups_follow_c(false);
    }

    #[test]
    fn swmr_default_groups_follow_c() {
        assert_default_groups_follow_c(true);
    }

    /// ADP-102. C's per-frame attribute record comes out of `pFileAttributes`,
    /// which `openFile` clears (NDFileHDF5.cpp:243) and every `writeFile`
    /// merges into (`:1437`) through `NDAttributeList::copy`
    /// (NDAttributeList.cpp:185-205) — a copy that adds and overwrites but
    /// never removes. An attribute that stops arriving therefore keeps its last
    /// value for the rest of the file, and C re-writes that value each frame.
    /// Reading the frame's own list instead turned a drop-out into a 0.
    #[test]
    fn attribute_that_drops_out_keeps_its_last_value() {
        let path = temp_path("hdf5_attr_sticky");
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);

        let mk = |exposure: Option<f64>| {
            let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
            arr.attributes.add(NDAttribute::new_static(
                "count",
                "",
                NDAttrSource::Driver,
                NDAttrValue::Int32(7),
            ));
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

        let a0 = mk(Some(0.5));
        writer
            .open_file(&path, NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE, &a0)
            .unwrap();
        writer.write_file(&Arc::new(a0)).unwrap();
        // Present and changed: the new value wins.
        writer.write_file(&Arc::new(mk(Some(0.75)))).unwrap();
        // Absent: the previous value stands, it does not become 0.
        writer.write_file(&Arc::new(mk(None))).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let exp = h5
            .dataset("entry/instrument/NDAttributes/exposure")
            .unwrap();
        assert_eq!(exp.shape().unwrap(), vec![3]);
        let exp_vals: Vec<f64> = exp.read_raw().unwrap();
        assert_eq!(exp_vals, vec![0.5, 0.75, 0.75]);

        std::fs::remove_file(&path).ok();
    }

    /// ADP-102, the other side: an attribute first seen after open joins the
    /// sticky list but has no dataset, because C builds `attrList` once from
    /// `pFileAttributes` at open (`createAttributeDataset`,
    /// NDFileHDF5.cpp:2782-2857) and never revisits it.
    #[test]
    fn attribute_appearing_after_open_creates_no_dataset() {
        let path = temp_path("hdf5_attr_late");
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);

        let mut a0 = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
        a0.attributes.add(NDAttribute::new_static(
            "count",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(7),
        ));
        let mut a1 = a0.clone();
        a1.attributes.add(NDAttribute::new_static(
            "late",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(1),
        ));

        writer
            .open_file(&path, NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE, &a0)
            .unwrap();
        writer.write_file(&Arc::new(a0)).unwrap();
        writer.write_file(&Arc::new(a1)).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        assert_eq!(
            h5.dataset("entry/instrument/NDAttributes/count")
                .unwrap()
                .shape()
                .unwrap(),
            vec![2]
        );
        assert!(
            h5.dataset("entry/instrument/NDAttributes/late").is_err(),
            "an attribute absent at open gets no dataset"
        );

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_adp78_undefined_attribute_dataset_is_float32_nan() {
        assert_undefined_attribute_dataset_is_float32_nan(false);
    }

    #[test]
    fn swmr_undefined_attribute_dataset_is_float32_nan() {
        assert_undefined_attribute_dataset_is_float32_nan(true);
    }

    fn assert_undefined_attribute_dataset_is_float32_nan(swmr: bool) {
        // ADP-78. C fixes an attribute dataset's HDF5 datatype and fill value
        // once, at file-open, from `ndAttr->getDataType()` (NDFileHDF5.cpp:2797,
        // :2830 → `typeAsHdf`, NDFileHDF5AttributeDataset.cpp:73-97). An
        // attribute with no value takes the `default:` arm — `H5T_NATIVE_FLOAT`
        // with an `epicsNAN` fill (`:366-370`) — and every element write is
        // gated on `!isUndefined_` (`:160`), so the NaN fill stands for every
        // frame even after a concrete value shows up. The port used to take
        // `NDAttrValue::Undefined.data_type()`, which is `Int32`, and wrote a
        // measured-looking 0 for the frames that carried nothing.
        let path = temp_path("hdf5_attr_undef");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(swmr);
        writer.set_num_capture(0);

        let mk = |undef_value: NDAttrValue| {
            let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
            arr.attributes.add(NDAttribute::new_static(
                "novalue",
                "",
                NDAttrSource::Driver,
                undef_value,
            ));
            arr
        };

        // The frame that opens the file carries no value for the attribute.
        let a0 = mk(NDAttrValue::Undefined);
        writer
            .open_file(&path, NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE, &a0)
            .unwrap();
        writer.write_file(&Arc::new(a0)).unwrap();
        // A concrete value arriving later must not retype the dataset, and must
        // not land in it: C never re-runs `typeAsHdf` and never lifts the gate.
        writer
            .write_file(&Arc::new(mk(NDAttrValue::Int32(7))))
            .unwrap();
        writer
            .write_file(&Arc::new(mk(NDAttrValue::Int32(9))))
            .unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/NDAttributes/novalue").unwrap();
        assert_eq!(ds.shape().unwrap(), vec![3]);
        // Float32, not the Int32 the first concrete value would imply.
        let vals: Vec<f32> = ds.read_raw().unwrap();
        assert_eq!(vals.len(), 3);
        for (i, v) in vals.iter().enumerate() {
            assert!(
                v.is_nan(),
                "element {} is {} — a reader cannot tell it from a measured value; C leaves epicsNAN",
                i,
                v
            );
        }

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn a_frame_without_a_value_is_nan_in_a_float_attribute_dataset() {
        assert_frame_without_a_value_is_nan_in_a_float_dataset(false);
    }

    #[test]
    fn swmr_frame_without_a_value_is_nan_in_a_float_attribute_dataset() {
        assert_frame_without_a_value_is_nan_in_a_float_dataset(true);
    }

    /// A frame that carries a defined attribute without a value is NaN in a
    /// float dataset and 0 in an integer one, which has no NaN.
    fn assert_frame_without_a_value_is_nan_in_a_float_dataset(swmr: bool) {
        let path = temp_path("hdf5_attr_undefined_frame");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(swmr);
        writer.set_num_capture(0);

        let mk = |f64v: NDAttrValue, f32v: NDAttrValue, i32v: NDAttrValue| {
            let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
            for (name, value) in [("f64", f64v), ("f32", f32v), ("i32", i32v)] {
                arr.attributes.add(NDAttribute::new_static(
                    name,
                    "",
                    NDAttrSource::Driver,
                    value,
                ));
            }
            arr
        };
        let defined = || {
            mk(
                NDAttrValue::Float64(1.5),
                NDAttrValue::Float32(2.5),
                NDAttrValue::Int32(7),
            )
        };

        let a0 = defined();
        writer
            .open_file(&path, NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE, &a0)
            .unwrap();
        writer.write_file(&Arc::new(a0)).unwrap();
        writer
            .write_file(&Arc::new(mk(
                NDAttrValue::Undefined,
                NDAttrValue::Undefined,
                NDAttrValue::Undefined,
            )))
            .unwrap();
        writer.write_file(&Arc::new(defined())).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let read = |name: &str| {
            h5.dataset(&format!("entry/instrument/NDAttributes/{name}"))
                .unwrap()
        };
        let f64s: Vec<f64> = read("f64").read_raw().unwrap();
        assert_eq!(f64s.len(), 3);
        assert_eq!((f64s[0], f64s[2]), (1.5, 1.5));
        assert!(f64s[1].is_nan(), "f64 element 1 is {}", f64s[1]);
        let f32s: Vec<f32> = read("f32").read_raw().unwrap();
        assert_eq!(f32s.len(), 3);
        assert_eq!((f32s[0], f32s[2]), (2.5, 2.5));
        assert!(f32s[1].is_nan(), "f32 element 1 is {}", f32s[1]);
        assert_eq!(read("i32").read_raw::<i32>().unwrap(), vec![7, 0, 7]);

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_attribute_dataset_chunk_matches_capture_target() {
        assert_attribute_dataset_chunk_matches_capture_target(false);
    }

    #[test]
    fn swmr_attribute_dataset_chunk_matches_capture_target() {
        assert_attribute_dataset_chunk_matches_capture_target(true);
    }

    fn assert_attribute_dataset_chunk_matches_capture_target(swmr: bool) {
        // C `calculateAttributeChunking` (NDFileHDF5.cpp:2869-2920): with the
        // default auto chunk param (0) in a non-Single mode, the attribute
        // dataset chunks at NDFileNumCapture, NOT the actual frame count — the
        // dataset is extensible so the chunk may exceed the current extent.
        // Capture target 10, only 3 frames written: chunk dim 0 must be 10,
        // extent 3; values still round-trip through the single padded chunk.
        let path = temp_path("hdf5_attr_chunk_cap");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(swmr);
        writer.set_num_capture(10);

        let mk = |c: i32| {
            let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
            arr.attributes.add(NDAttribute::new_static(
                "count",
                "",
                NDAttrSource::Driver,
                NDAttrValue::Int32(c),
            ));
            arr
        };

        let a0 = mk(1);
        writer
            .open_file(&path, NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE, &a0)
            .unwrap();
        writer.write_file(&Arc::new(a0)).unwrap();
        writer.write_file(&Arc::new(mk(2))).unwrap();
        writer.write_file(&Arc::new(mk(3))).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/NDAttributes/count").unwrap();
        assert_eq!(ds.shape().unwrap(), vec![3]);
        assert_eq!(ds.chunk_dims(), Some(vec![10]));
        let vals: Vec<i32> = ds.read_raw().unwrap();
        assert_eq!(vals, vec![1, 2, 3]);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_attribute_dataset_chunk_single_mode_is_one() {
        // Auto chunk param (0) in Single mode resolves to 1
        // (`calculateAttributeChunking`: fileWriteMode == NDFileModeSingle → 1),
        // regardless of the capture target.
        let path = temp_path("hdf5_attr_chunk_single");
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(64);

        let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
        arr.attributes.add(NDAttribute::new_static(
            "count",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(7),
        ));
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/NDAttributes/count").unwrap();
        assert_eq!(ds.chunk_dims(), Some(vec![1]));
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_string_attribute_dataset_is_rank1_fixed_string() {
        assert_string_attribute_dataset_is_rank1_fixed_string(false);
    }

    #[test]
    fn swmr_string_attribute_dataset_is_rank1_fixed_string() {
        assert_string_attribute_dataset_is_rank1_fixed_string(true);
    }

    fn assert_string_attribute_dataset_is_rank1_fixed_string(swmr: bool) {
        // C stores a string-valued NDAttribute as a rank-1 `[n]` dataset of a
        // fixed 256-byte H5T_C_S1 string (NDFileHDF5AttributeDataset.cpp:321-323,
        // rank_=1), NOT a 2-D `[n,256]` uint8 array. Verify rank 1, a 256-byte
        // string element, and that the null-terminated bytes round-trip.
        let path = temp_path("hdf5_attr_str");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(swmr);
        writer.set_num_capture(0);

        let mk = |mode_name: &str| {
            let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
            arr.attributes.add(NDAttribute::new_static(
                "ColorMode",
                "",
                NDAttrSource::Driver,
                NDAttrValue::String(mode_name.to_string()),
            ));
            arr
        };

        let a0 = mk("Mono");
        writer
            .open_file(&path, NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE, &a0)
            .unwrap();
        writer.write_file(&Arc::new(a0)).unwrap();
        writer.write_file(&Arc::new(mk("RGB1"))).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        // The default layout declares ColorMode as a `<dataset source="ndattribute">`
        // in the detector subgroup, so it is routed there, not the default group.
        let ds = h5
            .dataset("entry/instrument/detector/NDAttributes/ColorMode")
            .unwrap();
        // Rank-1 [2] of a 256-byte fixed-length string element, not [2,256] u8.
        assert_eq!(ds.shape().unwrap(), vec![2]);
        assert_eq!(ds.element_size(), MAX_ATTRIBUTE_STRING_SIZE);

        let frames: Vec<FixedStr256> = ds.read_raw().unwrap();
        assert_eq!(frames.len(), 2);
        let decode = |f: &FixedStr256| -> String {
            f.0.iter()
                .take_while(|&&b| b != 0)
                .map(|&b| b as char)
                .collect()
        };
        assert_eq!(decode(&frames[0]), "Mono");
        assert_eq!(decode(&frames[1]), "RGB1");
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_ndattribute_dataset_routed_to_declared_group() {
        // C `find_dset_ndattr` (NDFileHDF5.cpp:2792) places an NDAttribute that
        // matches a `<dataset source="ndattribute">` declaration into that
        // dataset's parent group; the default layout declares ColorMode in the
        // detector subgroup. An NDAttribute with no declaration falls back to
        // the `ndattr_default` group. Verify both in a single file.
        let path = temp_path("hdf5_attr_route");
        let mut writer = Hdf5Writer::new();

        let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
        arr.attributes.add(NDAttribute::new_static(
            "ColorMode",
            "",
            NDAttrSource::Driver,
            NDAttrValue::String("Mono".to_string()),
        ));
        arr.attributes.add(NDAttribute::new_static(
            "count",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(7),
        ));

        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            )
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        // Declared → routed into the detector subgroup.
        assert!(
            h5.dataset("entry/instrument/detector/NDAttributes/ColorMode")
                .is_ok()
        );
        // Undeclared → default ndattr group.
        assert!(h5.dataset("entry/instrument/NDAttributes/count").is_ok());
        // ColorMode must NOT also appear in the default group.
        assert!(
            h5.dataset("entry/instrument/NDAttributes/ColorMode")
                .is_err()
        );
        std::fs::remove_file(&path).ok();
    }

    /// C `storeOnOpenCloseAttribute` (NDFileHDF5.cpp:553-632) writes a
    /// layout `<attribute source="ndattribute">` as an HDF5 attribute on its
    /// group/dataset: `when="OnFileOpen"` (and the default `OnFrame`) take
    /// the first-frame value, `when="OnFileClose"` the last. Cover a group
    /// string attribute and a dataset numeric attribute, both phases; under
    /// SWMR the close ones are written after `start_swmr`, as C's
    /// `storeOnCloseAttributes`.
    fn assert_ndattribute_element_attr_open_close_values(swmr: bool) {
        let dir = std::env::temp_dir();
        let layout = dir.join(format!(
            "adcore_layout_elem_attr_{swmr}_{}.xml",
            std::process::id()
        ));
        std::fs::write(
            &layout,
            r#"<hdf5_layout>
              <group name="entry">
                <group name="instrument">
                  <group name="detector">
                    <attribute name="FirstColorMode" source="ndattribute" ndattribute="ColorMode" when="OnFileOpen"/>
                    <attribute name="LastColorMode" source="ndattribute" ndattribute="ColorMode" when="OnFileClose"/>
                    <attribute name="DefaultColorMode" source="ndattribute" ndattribute="ColorMode"/>
                    <dataset name="data" source="detector" det_default="true">
                      <attribute name="GainAtOpen" source="ndattribute" ndattribute="Gain" when="OnFileOpen"/>
                      <attribute name="GainAtClose" source="ndattribute" ndattribute="Gain" when="OnFileClose"/>
                    </dataset>
                  </group>
                  <group name="NDAttributes" ndattr_default="true"/>
                </group>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();

        let path = temp_path(&format!("hdf5_elem_attr_{swmr}"));
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);
        writer.set_swmr_mode(swmr);
        writer.set_layout_filename(layout.to_str().unwrap());

        let mk = |mode: &str, gain: i32| {
            let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
            arr.attributes.add(NDAttribute::new_static(
                "ColorMode",
                "",
                NDAttrSource::Driver,
                NDAttrValue::String(mode.to_string()),
            ));
            arr.attributes.add(NDAttribute::new_static(
                "Gain",
                "",
                NDAttrSource::Driver,
                NDAttrValue::Int32(gain),
            ));
            arr
        };

        let a0 = mk("Mono", 10);
        writer
            .open_file(&path, NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE, &a0)
            .unwrap();
        writer.write_file(&Arc::new(a0)).unwrap();
        writer.write_file(&Arc::new(mk("RGB1", 20))).unwrap();
        writer.write_file(&Arc::new(mk("Bayer", 30))).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();

        // Group string element-attributes on /entry/instrument/detector.
        let mut grp = h5.root_group();
        for seg in ["entry", "instrument", "detector"] {
            grp = grp.group(seg).unwrap();
        }
        // OnFileOpen and the default (OnFrame, open wins) take the first value.
        assert_eq!(grp.attr_string("FirstColorMode").unwrap(), "Mono");
        assert_eq!(grp.attr_string("DefaultColorMode").unwrap(), "Mono");
        // OnFileClose takes the last value.
        assert_eq!(
            grp.attr_string("LastColorMode").unwrap(),
            "Bayer",
            "swmr={swmr}"
        );

        // Dataset numeric element-attributes on the detector dataset.
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(
            ds.attr("GainAtOpen")
                .unwrap()
                .read_numeric::<i32>()
                .unwrap(),
            10
        );
        assert_eq!(
            ds.attr("GainAtClose")
                .unwrap()
                .read_numeric::<i32>()
                .unwrap(),
            30
        );

        std::fs::remove_file(&path).ok();
        std::fs::remove_file(&layout).ok();
    }

    #[test]
    fn test_ndattribute_element_attr_open_close_values() {
        assert_ndattribute_element_attr_open_close_values(false);
    }

    #[test]
    fn swmr_ndattribute_element_attr_open_close_values() {
        assert_ndattribute_element_attr_open_close_values(true);
    }

    #[test]
    fn test_ndattr_element_attr_on_lazily_created_dataset() {
        // C storeOnOpenCloseAttribute attaches a layout `<attribute
        // source="ndattribute">` to ANY element the layout names, not just the
        // detector dataset. A lazily-created NDAttribute dataset has no retained
        // create-time handle, so its element-attrs are attached by reopening the
        // dataset by name in write mode (rust-hdf5 0.2.22 dataset_writer). Here
        // a `GainTrace` NDAttribute dataset (sourced from Gain) carries two
        // element-attrs sourced from ColorMode (open=first, close=last value).
        let dir = std::env::temp_dir();
        let layout = dir.join(format!(
            "adcore_layout_lazy_ds_attr_{}.xml",
            std::process::id()
        ));
        std::fs::write(
            &layout,
            r#"<hdf5_layout>
              <group name="entry">
                <group name="instrument">
                  <group name="detector">
                    <dataset name="data" source="detector" det_default="true"/>
                    <dataset name="GainTrace" source="ndattribute" ndattribute="Gain">
                      <attribute name="ModeAtOpen" source="ndattribute" ndattribute="ColorMode" when="OnFileOpen"/>
                      <attribute name="ModeAtClose" source="ndattribute" ndattribute="ColorMode" when="OnFileClose"/>
                    </dataset>
                  </group>
                  <group name="NDAttributes" ndattr_default="true"/>
                </group>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();

        let path = temp_path("hdf5_lazy_ds_attr");
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);
        writer.set_layout_filename(layout.to_str().unwrap());

        let mk = |mode: &str, gain: i32| {
            let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
            arr.attributes.add(NDAttribute::new_static(
                "ColorMode",
                "",
                NDAttrSource::Driver,
                NDAttrValue::String(mode.to_string()),
            ));
            arr.attributes.add(NDAttribute::new_static(
                "Gain",
                "",
                NDAttrSource::Driver,
                NDAttrValue::Int32(gain),
            ));
            arr
        };

        let a0 = mk("Mono", 10);
        writer
            .open_file(&path, NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE, &a0)
            .unwrap();
        writer.write_file(&Arc::new(a0)).unwrap();
        writer.write_file(&Arc::new(mk("RGB1", 20))).unwrap();
        writer.write_file(&Arc::new(mk("Bayer", 30))).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        // The element-attrs are attached to the lazily-created NDAttribute
        // dataset (not a detector dataset, so reopened by name at close).
        let ds = h5.dataset("entry/instrument/detector/GainTrace").unwrap();
        assert_eq!(
            ds.attr("ModeAtOpen").unwrap().read_string().unwrap(),
            "Mono"
        );
        assert_eq!(
            ds.attr("ModeAtClose").unwrap().read_string().unwrap(),
            "Bayer"
        );
        std::fs::remove_file(&path).ok();
        std::fs::remove_file(&layout).ok();
    }

    #[test]
    fn a_string_ndattribute_dataset_takes_the_layout_dataset_name() {
        let layout = std::env::temp_dir().join(format!(
            "adcore_layout_string_ds_name_{}.xml",
            std::process::id()
        ));
        std::fs::write(
            &layout,
            r#"<hdf5_layout>
              <group name="entry">
                <group name="detector">
                  <dataset name="data" source="detector" det_default="true"/>
                  <dataset name="ModeTrace" source="ndattribute" ndattribute="ColorMode"/>
                </group>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();

        let path = temp_path("hdf5_string_ds_name");
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);
        writer.set_layout_filename(layout.to_str().unwrap());
        let mk = |mode: &str| {
            let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
            arr.attributes.add(NDAttribute::new_static(
                "ColorMode",
                "",
                NDAttrSource::Driver,
                NDAttrValue::String(mode.to_string()),
            ));
            arr
        };
        let a0 = mk("Mono");
        writer
            .open_file(&path, NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE, &a0)
            .unwrap();
        writer.write_file(&Arc::new(a0)).unwrap();
        writer.write_file(&Arc::new(mk("RGB1"))).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/detector/ModeTrace").unwrap();
        assert_eq!(ds.shape().unwrap(), vec![2]);
        assert!(h5.dataset("entry/detector/ColorMode").is_err());
        std::fs::remove_file(&path).ok();
        std::fs::remove_file(&layout).ok();
    }

    #[test]
    fn test_swmr_ndattr_element_attr_on_streaming_dataset() {
        // In SWMR mode an open-time `<attribute source="ndattribute">` on the
        // streaming dataset is attached before the SWMR lock via
        // set_dataset_attr_* (rust-hdf5 0.2.22 addresses SWMR dataset attributes
        // by index).
        let dir = std::env::temp_dir();
        let layout = dir.join(format!(
            "adcore_layout_swmr_ds_attr_{}.xml",
            std::process::id()
        ));
        std::fs::write(
            &layout,
            r#"<hdf5_layout>
              <group name="entry">
                <group name="instrument">
                  <group name="detector">
                    <dataset name="data" source="detector" det_default="true">
                      <attribute name="ModeAtOpen" source="ndattribute" ndattribute="ColorMode" when="OnFileOpen"/>
                    </dataset>
                  </group>
                  <group name="NDAttributes" ndattr_default="true"/>
                </group>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();

        let path = temp_path("hdf5_swmr_ds_attr");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(true);
        writer.set_num_capture(0);
        writer.set_layout_filename(layout.to_str().unwrap());

        let mk = |mode: &str| {
            let mut arr = NDArray::new(
                vec![NDDimension::new(4), NDDimension::new(4)],
                NDDataType::UInt16,
            );
            arr.attributes.add(NDAttribute::new_static(
                "ColorMode",
                "",
                NDAttrSource::Driver,
                NDAttrValue::String(mode.to_string()),
            ));
            arr
        };

        let a0 = mk("Mono");
        writer
            .open_file(&path, NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE, &a0)
            .unwrap();
        writer.write_file(&Arc::new(a0)).unwrap();
        writer.write_file(&Arc::new(mk("RGB1"))).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(
            ds.attr("ModeAtOpen").unwrap().read_string().unwrap(),
            "Mono"
        );
        std::fs::remove_file(&path).ok();
        std::fs::remove_file(&layout).ok();
    }

    #[test]
    fn test_swmr_ndarray_default_attrs_on_streaming_dataset() {
        // C writeDefaultDatasetAttributes (NDFileHDF5.cpp:3695-3719) attaches
        // NDArrayNumDims plus the per-dimension NDArrayDimOffset/Binning/Reverse
        // to every detector dataset. In SWMR mode they are written on the single
        // streaming dataset before start_swmr() locks the file, addressed by
        // dataset index (rust-hdf5 0.2.22). writeH5attrInt32
        // (NDFileHDF5.cpp:1142-1191): 1-D array => scalar int32, multi-dim => a
        // 1-D int32 array of length ndims, native dim order.

        // 1-D streaming array: all four attributes present and scalar.
        let path = temp_path("hdf5_swmr_dimattr_1d");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(true);
        writer.set_num_capture(0);
        let mut d = NDDimension::new(8);
        d.offset = 3;
        d.binning = 2;
        d.reverse = true;
        let arr = NDArray::new(vec![d], NDDataType::UInt16);
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            )
            .unwrap();
        writer.write_file(&Arc::new(arr.clone())).unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();
        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        let geti = |n: &str| -> i32 { ds.attr(n).unwrap().read_numeric().unwrap() };
        assert_eq!(geti("NDArrayNumDims"), 1);
        assert_eq!(geti("NDArrayDimOffset"), 3);
        assert_eq!(geti("NDArrayDimBinning"), 2);
        assert_eq!(geti("NDArrayDimReverse"), 1);
        std::fs::remove_file(&path).ok();

        // 2-D streaming array: NDArrayNumDims=2; the Dim* attributes are 1-D
        // int32 arrays of length 2 in native dim order (dims[0] then dims[1]).
        let path = temp_path("hdf5_swmr_dimattr_2d");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(true);
        writer.set_num_capture(0);
        let mut d0 = NDDimension::new(4);
        d0.offset = 3;
        d0.binning = 2;
        d0.reverse = true;
        let mut d1 = NDDimension::new(8);
        d1.offset = 5;
        d1.binning = 4;
        d1.reverse = false;
        let arr = NDArray::new(vec![d0, d1], NDDataType::UInt16);
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            )
            .unwrap();
        writer.write_file(&Arc::new(arr.clone())).unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();
        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        let numdims: i32 = ds.attr("NDArrayNumDims").unwrap().read_numeric().unwrap();
        assert_eq!(numdims, 2);
        let read_i32_arr = |n: &str| -> Vec<i32> {
            let raw = ds.attr(n).unwrap().read_raw().unwrap();
            assert_eq!(raw.len(), 2 * 4, "{n} must be a 2-element int32 array");
            raw.as_chunks::<4>()
                .0
                .iter()
                .map(|b| i32::from_le_bytes([b[0], b[1], b[2], b[3]]))
                .collect()
        };
        assert_eq!(read_i32_arr("NDArrayDimOffset"), vec![3, 5]);
        assert_eq!(read_i32_arr("NDArrayDimBinning"), vec![2, 4]);
        assert_eq!(read_i32_arr("NDArrayDimReverse"), vec![1, 0]);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_ndattr_descriptor_attributes_written() {
        // C attaches NDAttrName/NDAttrDescription/NDAttrSourceType/NDAttrSource
        // string HDF5 attributes (non-empty only) to every NDAttribute dataset
        // (NDFileHDF5.cpp:2715, 2817-2822).
        let path = temp_path("hdf5_attr_desc");
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);

        let mk = |v: f64| {
            let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
            arr.attributes.add(NDAttribute::new_static(
                "AcquireTime",
                "exposure time",
                NDAttrSource::EpicsPV("13SIM1:cam1:AcquireTime_RBV".to_string()),
                NDAttrValue::Float64(v),
            ));
            arr
        };

        let a0 = mk(0.1);
        writer
            .open_file(&path, NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE, &a0)
            .unwrap();
        writer.write_file(&Arc::new(a0)).unwrap();
        writer.write_file(&Arc::new(mk(0.2))).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5
            .dataset("entry/instrument/NDAttributes/AcquireTime")
            .unwrap();
        let read = |n: &str| ds.attr(n).unwrap().read_string().unwrap();
        assert_eq!(read("NDAttrName"), "AcquireTime");
        assert_eq!(read("NDAttrDescription"), "exposure time");
        assert_eq!(read("NDAttrSourceType"), "NDAttrSourceEPICSPV");
        assert_eq!(read("NDAttrSource"), "13SIM1:cam1:AcquireTime_RBV");
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_detector_dataset_ndarray_dim_attributes() {
        // C writeDefaultDatasetAttributes (NDFileHDF5.cpp:3695-3719) attaches
        // NDArrayNumDims (scalar) and the per-dimension NDArrayDimOffset/Binning/
        // Reverse. writeH5attrInt32 (NDFileHDF5.cpp:1142-1191) emits a single
        // dimension as a scalar int32 and multiple dimensions as a 1-D int32
        // array of length ndims, in native dim order.

        // 1-D array: all four attributes present and scalar, in native order.
        let path = temp_path("hdf5_dimattr_1d");
        let mut writer = Hdf5Writer::new();
        let mut d = NDDimension::new(8);
        d.offset = 3;
        d.binning = 2;
        d.reverse = true;
        let arr = NDArray::new(vec![d], NDDataType::UInt16);
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();
        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        let geti = |n: &str| -> i32 { ds.attr(n).unwrap().read_numeric().unwrap() };
        assert_eq!(geti("NDArrayNumDims"), 1);
        assert_eq!(geti("NDArrayDimOffset"), 3);
        assert_eq!(geti("NDArrayDimBinning"), 2);
        assert_eq!(geti("NDArrayDimReverse"), 1);
        std::fs::remove_file(&path).ok();

        // 2-D array: NDArrayNumDims present (=2); the Dim* attributes are 1-D
        // int32 arrays of length 2, in native dim order. Distinct per-dim values
        // verify the order is dims[0] then dims[1] (not reversed HDF5 axes).
        let path = temp_path("hdf5_dimattr_2d");
        let mut writer = Hdf5Writer::new();
        let mut d0 = NDDimension::new(4);
        d0.offset = 3;
        d0.binning = 2;
        d0.reverse = true;
        let mut d1 = NDDimension::new(8);
        d1.offset = 5;
        d1.binning = 4;
        d1.reverse = false;
        let arr = NDArray::new(vec![d0, d1], NDDataType::UInt16);
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();
        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        let numdims: i32 = ds.attr("NDArrayNumDims").unwrap().read_numeric().unwrap();
        assert_eq!(numdims, 2);
        // The array attribute is a 1-D simple dataspace of length ndims: read the
        // raw int32 LE bytes back (4 bytes/elem => 8 bytes proves an array, not a
        // scalar). h5py/libhdf5 reads the same shape and values.
        let read_i32_arr = |n: &str| -> Vec<i32> {
            let raw = ds.attr(n).unwrap().read_raw().unwrap();
            assert_eq!(raw.len(), 2 * 4, "{n} must be a 2-element int32 array");
            raw.as_chunks::<4>()
                .0
                .iter()
                .map(|b| i32::from_le_bytes([b[0], b[1], b[2], b[3]]))
                .collect()
        };
        assert_eq!(read_i32_arr("NDArrayDimOffset"), vec![3, 5]);
        assert_eq!(read_i32_arr("NDArrayDimBinning"), vec![2, 4]);
        assert_eq!(read_i32_arr("NDArrayDimReverse"), vec![1, 0]);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_fill_value_recorded_on_dataset() {
        // The configured HDF5_fillValue reaches the DCPL, cast to the element
        // type as C does, and an unwritten region of a fill-valued dataset
        // reads back as `fill`.
        let path = temp_path("hdf5_fill");
        let mut writer = Hdf5Writer::new();
        writer.set_fill_value(7.5);

        let arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt16,
        );
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(
            ds.fill_value().unwrap(),
            rust_hdf5::FillValue::UserDefined(7u16.to_le_bytes().to_vec())
        );
        std::fs::remove_file(&path).ok();

        // Direct DCPL check: a fixed-shape dataset created with fill_value and
        // never written reads back the fill value, not zero.
        let path2 = temp_path("hdf5_fill_dcpl");
        {
            let f = H5File::create(&path2).unwrap();
            let _ = f
                .new_dataset::<i32>()
                .shape(&[8][..])
                .fill_value(42i32)
                .create("unwritten")
                .unwrap();
        }
        let h5b = H5File::open(&path2).unwrap();
        let vals: Vec<i32> = h5b.dataset("unwritten").unwrap().read_raw().unwrap();
        assert_eq!(vals, vec![42i32; 8]);
        std::fs::remove_file(&path2).ok();
    }

    #[test]
    fn test_performance_dataset() {
        let path = temp_path("hdf5_perf");
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);
        writer.set_store_performance(true);

        let arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::UInt16,
        );
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            )
            .unwrap();
        writer.write_file(&Arc::new(arr.clone())).unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ts = h5
            .dataset("entry/instrument/performance/timestamp")
            .unwrap();
        assert_eq!(ts.shape().unwrap(), vec![2, 5]);
        let vals: Vec<f64> = ts.read_raw().unwrap();
        assert_eq!(vals.len(), 10);

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_performance_dataset_chunk_matches_capture_target() {
        assert_performance_dataset_chunk_matches_capture_target(false);
    }

    /// createPerformanceDataset runs before startSWMR (NDFileHDF5.cpp:312-326).
    #[test]
    fn swmr_performance_dataset_chunk_matches_capture_target() {
        assert_performance_dataset_chunk_matches_capture_target(true);
    }

    fn assert_performance_dataset_chunk_matches_capture_target(swmr: bool) {
        // C `writePerformanceDataset` chunks the timestamp dataset `[chunking,5]`
        // (NDFileHDF5.cpp:2645-2647) where `chunking` is the same
        // `calculateAttributeChunking` value (the capture target in non-Single
        // mode), not one row per chunk. Capture target 8, 2 frames written: the
        // chunk's leading dim must be 8, extent 2; doubles still round-trip.
        let path = temp_path("hdf5_perf_chunk");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(swmr);
        writer.set_store_performance(true);
        writer.set_num_capture(8);

        let arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::UInt16,
        );
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            )
            .unwrap();
        writer.write_file(&Arc::new(arr.clone())).unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ts = h5
            .dataset("entry/instrument/performance/timestamp")
            .unwrap();
        assert_eq!(ts.shape().unwrap(), vec![2, 5], "swmr={swmr}");
        assert_eq!(ts.chunk_dims(), Some(vec![8, 5]), "swmr={swmr}");
        let vals: Vec<f64> = ts.read_raw().unwrap();
        assert_eq!(vals.len(), 10);
        // Column 0 is the write time, positive on every row written.
        assert!(vals[0] > 0.0 && vals[5] > 0.0, "swmr={swmr} {vals:?}");

        std::fs::remove_file(&path).ok();
    }

    /// C `createPerformanceDataset` makes `timestamp` unlimited in both
    /// dims (`maxdims = {H5S_UNLIMITED, H5S_UNLIMITED}`, NDFileHDF5.cpp:2600);
    /// three rows over chunks of two span two chunks and trim to three.
    #[test]
    fn the_performance_dataset_is_unlimited_in_both_dims() {
        assert_performance_dataset_is_unlimited_in_both_dims(false);
    }

    /// SWMR too: C creates it before `startSWMR` and writes it at close.
    #[test]
    fn swmr_performance_dataset_is_unlimited_in_both_dims() {
        assert_performance_dataset_is_unlimited_in_both_dims(true);
    }

    fn assert_performance_dataset_is_unlimited_in_both_dims(swmr: bool) {
        let path = temp_path("hdf5_perf_maxdims");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(swmr);
        writer.set_store_performance(true);
        writer.set_num_capture(4);
        let arr = Arc::new(NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::UInt16,
        ));
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            )
            .unwrap();
        for _ in 0..3 {
            writer.write_file(&arr).unwrap();
        }
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ts = h5
            .dataset("entry/instrument/performance/timestamp")
            .unwrap();
        assert_eq!(ts.max_shape().unwrap(), vec![None, None], "swmr={swmr}");
        assert_eq!(ts.chunk_dims(), Some(vec![4, 5]), "swmr={swmr}");
        assert_eq!(ts.shape().unwrap(), vec![3, 5], "swmr={swmr}");
        let vals: Vec<f64> = ts.read_raw().unwrap();
        assert_eq!(vals.len(), 15);
        assert!(vals[10..].iter().any(|&v| v != 0.0), "swmr={swmr} {vals:?}");
        std::fs::remove_file(&path).ok();
    }

    /// C sizes `timestamp`'s chunk at open (NDFileHDF5.cpp:2645-2647) and
    /// writes it at close by hyperslab, so an `HDF5_NDAttributeChunk` taken
    /// mid-capture reaches neither.
    #[test]
    fn the_performance_dataset_closes_in_the_chunk_it_opened_with() {
        assert_performance_dataset_closes_in_the_chunk_it_opened_with(false);
    }

    #[test]
    fn swmr_performance_dataset_closes_in_the_chunk_it_opened_with() {
        assert_performance_dataset_closes_in_the_chunk_it_opened_with(true);
    }

    fn assert_performance_dataset_closes_in_the_chunk_it_opened_with(swmr: bool) {
        let path = temp_path("hdf5_perf_open_chunk");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(swmr);
        writer.set_store_performance(true);
        writer.set_num_capture(0);
        writer.set_ndattr_chunk(4);
        let arr = Arc::new(NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::UInt16,
        ));
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            )
            .unwrap();
        for _ in 0..3 {
            writer.write_file(&arr).unwrap();
        }
        writer.set_ndattr_chunk(2);
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ts = h5
            .dataset("entry/instrument/performance/timestamp")
            .unwrap();
        assert_eq!(ts.chunk_dims(), Some(vec![4, 5]), "swmr={swmr}");
        assert_eq!(ts.shape().unwrap(), vec![3, 5], "swmr={swmr}");
        let vals: Vec<f64> = ts.read_raw().unwrap();
        // Column 0 is the write time, positive on every row written.
        assert!(
            vals.chunks(5).all(|row| row[0] > 0.0),
            "swmr={swmr} {vals:?}"
        );
        std::fs::remove_file(&path).ok();
    }

    /// C gives the detector dataset the layout's attributes (`signal` in the
    /// default layout) and writeDefaultDatasetAttributes' four, nothing else
    /// (NDFileHDF5.cpp:687, :3695-3719).
    #[test]
    fn the_detector_dataset_carries_only_c_attributes() {
        let path = temp_path("hdf5_c_attrs");
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);
        writer.set_n_extra_dims(1);
        writer.set_extra_dim_size(0, 2);
        writer.set_extra_dim_size(1, 2);
        writer.set_extra_dim_name(0, "n");
        let arr = Arc::new(ramp_u16(4, 5));
        let mode = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
        writer.open_file(&path, mode, &arr).unwrap();
        writer.write_file(&arr).unwrap();
        writer.close_file().unwrap();
        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        let mut names = ds.attr_names().unwrap();
        names.sort();
        assert_eq!(
            names,
            [
                "NDArrayDimBinning",
                "NDArrayDimOffset",
                "NDArrayDimReverse",
                "NDArrayNumDims",
                "signal"
            ]
        );
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn the_detector_dataset_takes_c_dims_and_maxdims() {
        // (mode, NumCapture, nExtraDims sizes, frames) -> (shape, max, data),
        // the same in a SWMR file.
        fn layout(
            name: &str,
            mode: NDFileMode,
            num_capture: i32,
            extra: &[usize],
            frames: u16,
        ) -> (Vec<u64>, Vec<Option<u64>>, Vec<u16>) {
            let std = layout_swmr(name, mode, num_capture, extra, frames, false);
            let swmr = layout_swmr(
                &format!("{name}_swmr"),
                mode,
                num_capture,
                extra,
                frames,
                true,
            );
            assert_eq!(swmr, std, "{name}");
            std
        }
        fn layout_swmr(
            name: &str,
            mode: NDFileMode,
            num_capture: i32,
            extra: &[usize],
            frames: u16,
            swmr: bool,
        ) -> (Vec<u64>, Vec<Option<u64>>, Vec<u16>) {
            let path = temp_path(name);
            let mut writer = Hdf5Writer::new();
            writer.set_swmr_mode(swmr);
            writer.set_num_capture(num_capture);
            writer.set_n_row_chunks(3);
            writer.set_n_extra_dims(extra.len().saturating_sub(1));
            for (i, &n) in extra.iter().enumerate() {
                writer.set_extra_dim_size(i, n);
            }
            let mut arr = NDArray::new(
                vec![NDDimension::new(8), NDDimension::new(8)],
                NDDataType::UInt16,
            );
            for f in 0..frames {
                if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
                    for (i, x) in v.iter_mut().enumerate() {
                        *x = f * 100 + i as u16;
                    }
                }
                if f == 0 {
                    writer.open_file(&path, opened(mode), &arr).unwrap();
                }
                writer.write_file(&Arc::new(arr.clone())).unwrap();
            }
            writer.close_file().unwrap();
            let h5 = H5File::open(&path).unwrap();
            let ds = h5.dataset("entry/instrument/detector/data").unwrap();
            let out = (
                ds.shape().unwrap(),
                ds.max_shape().unwrap(),
                ds.read_raw().unwrap(),
            );
            std::fs::remove_file(&path).ok();
            out
        }
        let pixels = |frames: u16| -> Vec<u16> {
            (0..frames)
                .flat_map(|f| (0..64).map(move |i| f * 100 + i))
                .collect()
        };
        let m = |v: &[u64]| v.iter().map(|&d| Some(d)).collect::<Vec<_>>();

        // Single: C `multiFrameFile` is false, so the frame alone.
        let (shape, max, data) = layout("hdf5_c_dims_single", NDFileMode::Single, 1, &[], 1);
        assert_eq!((shape, max), (vec![8, 8], m(&[8, 8])));
        assert_eq!(data, pixels(1));
        // One frame axis, NumCapture deep or unlimited.
        let (shape, max, data) = layout("hdf5_c_dims_nc5", NDFileMode::Stream, 5, &[], 3);
        assert_eq!((shape, max), (vec![3, 8, 8], m(&[5, 8, 8])));
        assert_eq!(data, pixels(3));
        let (shape, max, _) = layout("hdf5_c_dims_nc0", NDFileMode::Stream, 0, &[], 3);
        assert_eq!((shape, max), (vec![3, 8, 8], vec![None, Some(8), Some(8)]));
        // Extra dims: C extendDataSet grows N first, then X once N wraps.
        let (shape, max, data) = layout("hdf5_c_dims_grid", NDFileMode::Stream, 0, &[2, 3], 3);
        assert_eq!((shape, max), (vec![2, 2, 8, 8], m(&[3, 2, 8, 8])));
        let mut want = pixels(3);
        want.resize(4 * 64, 0);
        assert_eq!(data, want);
    }

    #[test]
    fn test_roundtrip_all_types() {
        macro_rules! roundtrip {
            ($name:expr, $dt:expr, $variant:ident, $ty:ty, $vals:expr) => {{
                let path = temp_path($name);
                let mut writer = Hdf5Writer::new();
                let mut arr = NDArray::new(vec![NDDimension::new(4)], $dt);
                if let NDDataViewMut::$variant(v) = arr.data_mut().view_mut() {
                    let src: Vec<$ty> = $vals;
                    v.copy_from_slice(&src);
                }
                writer
                    .open_file(&path, NDFileOpenMode::WRITE, &arr)
                    .unwrap();
                writer.write_file(&Arc::new(arr)).unwrap();
                writer.close_file().unwrap();

                let h5 = H5File::open(&path).unwrap();
                let ds = h5.dataset("entry/instrument/detector/data").unwrap();
                let r = crate::test_util::read_native(&ds, None);
                assert_eq!(r.data_type(), $dt, "type for {}", $name);
                if let NDDataView::$variant(v) = r.view() {
                    let src: Vec<$ty> = $vals;
                    assert_eq!(v, &src, "values for {}", $name);
                } else {
                    panic!("wrong buffer variant for {}", $name);
                }
                std::fs::remove_file(&path).ok();
            }};
        }

        roundtrip!("rt_i8", NDDataType::Int8, I8, i8, vec![-1, 0, 1, 127]);
        roundtrip!("rt_u8", NDDataType::UInt8, U8, u8, vec![0, 1, 200, 255]);
        roundtrip!(
            "rt_i16",
            NDDataType::Int16,
            I16,
            i16,
            vec![-32768, -1, 1, 32767]
        );
        roundtrip!(
            "rt_u16",
            NDDataType::UInt16,
            U16,
            u16,
            vec![0, 1, 40000, 65535]
        );
        roundtrip!(
            "rt_i32",
            NDDataType::Int32,
            I32,
            i32,
            vec![i32::MIN, -1, 1, i32::MAX]
        );
        roundtrip!(
            "rt_u32",
            NDDataType::UInt32,
            U32,
            u32,
            vec![0, 1, 3_000_000_000, u32::MAX]
        );
        roundtrip!(
            "rt_i64",
            NDDataType::Int64,
            I64,
            i64,
            vec![i64::MIN, -1, 1, i64::MAX]
        );
        roundtrip!(
            "rt_u64",
            NDDataType::UInt64,
            U64,
            u64,
            vec![0, 1, 9_000_000_000, u64::MAX]
        );
        roundtrip!(
            "rt_f32",
            NDDataType::Float32,
            F32,
            f32,
            vec![-1.5, 0.0, 2.25, 3.75]
        );
        roundtrip!(
            "rt_f64",
            NDDataType::Float64,
            F64,
            f64,
            vec![-1.5, 0.0, 2.25, 3.75]
        );
    }

    #[test]
    fn test_deflate_compressed_write() {
        let path = temp_path("hdf5_deflate");
        let mut writer = Hdf5Writer::new();
        writer.set_compression_type(COMPRESS_ZLIB);
        writer.set_z_compress_level(6);

        let mut arr = NDArray::new(
            vec![NDDimension::new(64), NDDimension::new(64)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for i in 0..v.len() {
                v[i] = (i % 256) as u16;
            }
        }

        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr.clone())).unwrap();
        writer.close_file().unwrap();

        // Assert compression by COMPARING against an uncompressed baseline of
        // the same frame, not against a fixed byte threshold. Since rust-hdf5
        // 0.2.25 the NeXus group string attributes (NX_class, …) are stored as
        // variable-length UTF-8 in the global heap, so the file's constant
        // metadata overhead now dwarfs this 8 KiB frame — an absolute
        // "< 8192" check no longer reflects whether the data chunk was
        // compressed (h5dump confirms the chunk itself is ~412 B, ~20:1).
        // Writing the identical array uncompressed cancels that shared
        // overhead, isolating the deflate saving on the data chunk.
        let raw_path = temp_path("hdf5_deflate_raw");
        {
            let mut raw_writer = Hdf5Writer::new();
            raw_writer.set_compression_type(COMPRESS_NONE);
            raw_writer
                .open_file(&raw_path, NDFileOpenMode::WRITE, &arr)
                .unwrap();
            raw_writer.write_file(&Arc::new(arr)).unwrap();
            raw_writer.close_file().unwrap();
        }
        let compressed_size = std::fs::metadata(&path).unwrap().len();
        let raw_size = std::fs::metadata(&raw_path).unwrap().len();
        assert!(
            compressed_size + 4096 < raw_size,
            "deflate must shrink the data chunk: compressed={compressed_size} raw={raw_size}"
        );

        let h5file = H5File::open(&path).unwrap();
        let ds = h5file.dataset("entry/instrument/detector/data").unwrap();
        let data: Vec<u16> = ds.read_raw().unwrap();
        assert_eq!(data.len(), 64 * 64);
        assert_eq!(data[0], 0);
        assert_eq!(data[255], 255);
        assert_eq!(data[256], 0);

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_lz4_compressed_write() {
        let path = temp_path("hdf5_lz4");
        let mut writer = Hdf5Writer::new();
        writer.set_compression_type(COMPRESS_LZ4);

        let mut arr = NDArray::new(
            vec![NDDimension::new(32), NDDimension::new(32)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for i in 0..v.len() {
                v[i] = (i % 4) as u8;
            }
        }

        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let h5file = H5File::open(&path).unwrap();
        let ds = h5file.dataset("entry/instrument/detector/data").unwrap();
        let data: Vec<u8> = ds.read_raw().unwrap();
        assert_eq!(data.len(), 32 * 32);
        assert_eq!(data[0], 0);
        assert_eq!(data[3], 3);

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_bitshuffle_compressed_write() {
        let path = temp_path("hdf5_bshuf");
        let mut writer = Hdf5Writer::new();
        writer.set_compression_type(COMPRESS_BSHUF);

        let mut arr = NDArray::new(
            vec![NDDimension::new(64), NDDimension::new(64)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for i in 0..v.len() {
                v[i] = (i % 8) as u16;
            }
        }

        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let h5file = H5File::open(&path).unwrap();
        let ds = h5file.dataset("entry/instrument/detector/data").unwrap();
        let data: Vec<u16> = ds.read_raw().unwrap();
        assert_eq!(data.len(), 64 * 64);
        assert_eq!(data[0], 0);
        assert_eq!(data[9], 1);

        std::fs::remove_file(&path).ok();
    }

    /// A dataset's values as h5py reads them with hdf5plugin's decoders,
    /// as little-endian bytes. `None`, and the decode skipped, when the
    /// interpreter (`H5PY_PYTHON`, else `python3`) lacks either.
    fn h5py_read(path: &Path, dataset: &str) -> Option<Vec<u8>> {
        const READ: &str = r#"
import sys, h5py, hdf5plugin
with h5py.File(sys.argv[1], "r") as f:
    a = f[sys.argv[2]][()]
sys.stdout.buffer.write(a.astype(a.dtype.newbyteorder("<")).tobytes())
"#;
        let python = std::env::var_os("H5PY_PYTHON").unwrap_or_else(|| "python3".into());
        let probe = std::process::Command::new(&python)
            .args(["-c", "import h5py, hdf5plugin"])
            .output();
        if !probe.is_ok_and(|o| o.status.success()) {
            epics_base_rs::stderr_println!(
                "h5py decode skipped: {python:?} lacks h5py or hdf5plugin"
            );
            return None;
        }
        let out = std::process::Command::new(&python)
            .arg("-c")
            .arg(READ)
            .arg(path)
            .arg(dataset)
            .output()
            .unwrap();
        assert!(
            out.status.success(),
            "h5py could not read {dataset}: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        Some(out.stdout)
    }

    /// Both zstd choices store chunks rust-hdf5 and h5py with hdf5plugin
    /// decode, under the filter values hdf5plugin itself writes.
    /// A blosc zstd chunk is compressed with c-blosc 1.12's block size,
    /// which ADSupport links, and an lz4 chunk with c-blosc's own choice, as
    /// NDPluginCodec's lz4 frame of the same bytes is: read from each chunk's
    /// blosc header, whose bytes 8..12 hold the block size.
    #[test]
    fn hdf5_blosc_zstd_chunks_carry_c_blosc_1_12s_block_size() {
        let arr = Arc::new(NDArray::with_data(
            vec![NDDimension::new(512), NDDimension::new(512)],
            NDDataBuffer::from_vec::<u16>((0..1 << 18).map(|i| (i % 4093) as u16).collect()),
        ));
        let block_size = |chunk: &[u8]| u32::from_le_bytes(chunk[8..12].try_into().unwrap());
        let config = crate::codec::BloscConfig {
            compressor: 1,
            shuffle: 1,
            ..Default::default()
        };
        let lz4 = block_size(
            crate::codec::compress_blosc(&arr, &config)
                .unwrap()
                .data()
                .as_u8_slice(),
        );
        for swmr in [false, true] {
            for (compressor, want) in [(5, 65536), (1, lz4)] {
                let path = temp_path("hdf5_blosc_block_size");
                let mut writer = Hdf5Writer::new();
                writer.set_swmr_mode(swmr);
                writer.set_compression_type(COMPRESS_BLOSC);
                writer.set_blosc_compressor(compressor);
                writer.set_blosc_compress_level(5);
                writer.set_blosc_shuffle_type(1);
                writer
                    .open_file(&path, NDFileOpenMode::WRITE, &arr)
                    .unwrap();
                writer.write_file(&arr).unwrap();
                writer.close_file().unwrap();

                let name = if swmr {
                    "entry/data/data"
                } else {
                    "entry/instrument/detector/data"
                };
                let file = H5File::open(&path).unwrap();
                let ds = file.dataset(name).unwrap();
                let rank = ds.shape().unwrap().len();
                let (chunk, mask) = ds.read_chunk_raw_at(&vec![0; rank]).unwrap();
                let case = format!("swmr {swmr} compressor {compressor}");
                assert_eq!(mask, 0, "{case}: the filter ran");
                assert_eq!(block_size(&chunk), want, "{case}");
                drop(file);
                if let Some(read) = h5py_read(&path, name) {
                    assert_eq!(read, arr.data().as_u8_slice(), "{case}");
                }
                std::fs::remove_file(&path).ok();
            }
        }
        assert_ne!(lz4, 65536, "lz4's own choice differs");
    }

    #[test]
    fn zstd_choices_write_chunks_h5py_decodes() {
        use rust_hdf5::format::messages::filter::FILTER_ZSTD;
        let mut arr = NDArray::new(
            vec![NDDimension::new(48), NDDimension::new(64)],
            NDDataType::UInt16,
        );
        let NDDataViewMut::U16(v) = arr.data_mut().view_mut() else {
            unreachable!()
        };
        for (i, x) in v.iter_mut().enumerate() {
            *x = ((i * i) % 4093) as u16;
        }
        let values = v.to_vec();
        let le: Vec<u8> = values.iter().flat_map(|x| x.to_le_bytes()).collect();
        let arr = Arc::new(arr);
        for (scheme, level, id, cd_tail) in [
            (COMPRESS_ZSTD, 19, FILTER_ZSTD, vec![19]),
            (COMPRESS_BSZSTD, 3, FILTER_BSHUF, vec![2, 0, 3, 3]),
        ] {
            let path = temp_path("hdf5_zstd");
            let mut writer = Hdf5Writer::new();
            writer.set_compression_type(scheme);
            writer.set_zstd_level(level);
            writer
                .open_file(&path, NDFileOpenMode::WRITE, &arr)
                .unwrap();
            writer.write_file(&arr).unwrap();
            writer.close_file().unwrap();

            let file = H5File::open(&path).unwrap();
            let ds = file.dataset("entry/instrument/detector/data").unwrap();
            let filter = &ds.filters().unwrap()[0];
            assert_eq!(filter.id, id, "{scheme}");
            assert!(filter.cd_values.ends_with(&cd_tail), "{scheme}: {filter:?}");
            let rank = ds.shape().unwrap().len();
            let (stored, mask) = ds.read_chunk_raw_at(&vec![0; rank]).unwrap();
            assert_eq!(mask, 0, "{scheme}: the filter ran");
            assert!(stored.len() < le.len(), "{scheme}: {} bytes", stored.len());
            assert_eq!(ds.read_raw::<u16>().unwrap(), values, "{scheme}");
            if let Some(read) = h5py_read(&path, "entry/instrument/detector/data") {
                assert_eq!(read, le, "{scheme}");
            }
            std::fs::remove_file(&path).ok();
        }
    }

    /// Frames chunked smaller than themselves are stored, on the standard
    /// path and the SWMR grid path, as zstd chunks rust-hdf5 and h5py with
    /// hdf5plugin read back; edge chunks are padded.
    #[test]
    fn sub_frame_zstd_chunks_h5py_decodes() {
        const DATA: &str = "entry/instrument/detector/data";
        // A 64x48 frame in 24x20 chunks: a 3x3 grid with short edges.
        let (rows, cols, frames) = (64, 48, 3u16);
        let mut arr = NDArray::new(
            vec![NDDimension::new(cols), NDDimension::new(rows)],
            NDDataType::UInt16,
        );
        let mut values = Vec::new();
        let mut stream = Vec::new();
        for f in 0..frames {
            let NDDataViewMut::U16(v) = arr.data_mut().view_mut() else {
                unreachable!()
            };
            for (i, x) in v.iter_mut().enumerate() {
                *x = f * 1000 + (i % 97) as u16;
            }
            values.extend_from_slice(v);
            stream.push(Arc::new(arr.clone()));
        }
        let le: Vec<u8> = values.iter().flat_map(|x| x.to_le_bytes()).collect();
        for swmr in [false, true] {
            for scheme in [COMPRESS_ZSTD, COMPRESS_BSZSTD] {
                let path = temp_path("hdf5_zstd_tiles");
                let mut writer = Hdf5Writer::new();
                writer.set_compression_type(scheme);
                writer.set_chunk_size_auto(false);
                writer.set_n_row_chunks(24);
                writer.set_n_col_chunks(20);
                writer.set_num_capture(frames.into());
                writer.set_swmr_mode(swmr);
                if swmr {
                    // The tile loop is the grid's: frames at [0, f].
                    writer.set_n_extra_dims(1);
                    writer.set_extra_dim_size(0, frames.into());
                    writer.set_extra_dim_size(1, 1);
                }
                let mode = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
                writer.open_file(&path, mode, &stream[0]).unwrap();
                for frame in &stream {
                    writer.write_file(frame).unwrap();
                }
                writer.close_file().unwrap();

                let file = H5File::open(&path).unwrap();
                let ds = file.dataset(DATA).unwrap();
                let chunk = ds.chunk_dims().unwrap();
                let lead = chunk.len() - 2;
                assert_eq!(chunk[lead..], [24, 20], "{swmr} {scheme}");
                for t in 0..9 {
                    let mut at = vec![0; lead];
                    at.extend([t / 3, t % 3]);
                    let (_, mask) = ds.read_chunk_raw_at(&at).unwrap();
                    assert_eq!(mask, 0, "{swmr} {scheme} tile {at:?}");
                }
                assert_eq!(ds.read_raw::<u16>().unwrap(), values, "{swmr} {scheme}");
                if let Some(read) = h5py_read(&path, DATA) {
                    assert_eq!(read, le, "{swmr} {scheme}");
                }
                std::fs::remove_file(&path).ok();
            }
        }
    }

    #[test]
    fn test_szip_uses_nearest_neighbor_mask() {
        // C uses H5_SZIP_NN_OPTION_MASK (32); the SZIP filter's cd_values[0]
        // must declare NN coding, and the data must round-trip.
        let mut writer = Hdf5Writer::new();
        writer.set_compression_type(COMPRESS_SZIP);
        drop(writer.claim()); // as open_file reads them
        let pipeline = writer
            .cfg
            .build_pipeline(&mono_frame(), &[4, 5], 2)
            .expect("szip pipeline");
        assert_eq!(pipeline.filters[0].cd_values[0], SZIP_NN_OPTION_MASK);

        let path = temp_path("hdf5_szip_nn");
        let mut arr = NDArray::new(
            vec![NDDimension::new(64), NDDimension::new(64)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for (i, e) in v.iter_mut().enumerate() {
                *e = (i % 13) as u8;
            }
        }
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let h5file = H5File::open(&path).unwrap();
        let ds = h5file.dataset("entry/instrument/detector/data").unwrap();
        let data: Vec<u8> = ds.read_raw().unwrap();
        assert_eq!(data.len(), 64 * 64);
        assert_eq!(data[20], (20 % 13) as u8);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_blosc_default_shuffle_is_byte_shuffle() {
        // C default bloscShuffleType=1 (byte shuffle), NDFileHDF5.cpp:2346;
        // BLOSC cd_values[5] carries the shuffle type.
        let mut writer = Hdf5Writer::new();
        writer.set_compression_type(COMPRESS_BLOSC);
        drop(writer.claim()); // as open_file reads them
        let pipeline = writer
            .cfg
            .build_pipeline(&mono_frame(), &[4, 5], 2)
            .expect("blosc pipeline");
        assert_eq!(pipeline.filters[0].cd_values[5], 1);
    }

    #[test]
    fn test_nbit_packs_to_reduced_precision_datatype() {
        // C's N-bit codec (NDFileHDF5.cpp:3355-3357) narrows the dataset
        // datatype (H5Tset_precision/H5Tset_offset) and registers a
        // parameterless H5Pset_nbit filter. The standard write path reproduces
        // that with rust-hdf5 0.2.22: `DatasetBuilder::datatype` stores a
        // reduced-precision `FixedPoint` and `FilterPipeline::nbit` packs to it,
        // so the file is byte-readable by h5py/libhdf5. `build_pipeline` still
        // returns None for N-bit because the SWMR streaming builder cannot
        // override the datatype — packing is applied out of band by the standard
        // path only.
        let mut writer = Hdf5Writer::new();
        writer.set_compression_type(COMPRESS_NBIT);
        writer.set_nbit_precision(10);
        writer.set_nbit_offset(0);
        drop(writer.claim()); // as open_file reads them
        assert!(
            writer
                .cfg
                .build_pipeline(&mono_frame(), &[4, 5], 2)
                .is_none(),
            "N-bit packing is applied via a datatype override, not build_pipeline"
        );

        let path = temp_path("hdf5_nbit_packed");
        let mut arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i as u16 * 7) & 0x3FF; // within the 10-bit range
            }
            v[0] = 0xFFFF; // above 10 bits: must pack to the low 10 bits (0x3FF)
        }
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let h5file = H5File::open(&path).unwrap();
        let ds = h5file.dataset("entry/instrument/detector/data").unwrap();

        // The on-disk datatype carries the reduced precision (C-observable
        // narrower datatype) within the unchanged 2-byte footprint.
        match ds.datatype().unwrap() {
            DatatypeMessage::FixedPoint {
                size,
                bit_precision,
                bit_offset,
                signed,
                ..
            } => {
                assert_eq!(size, 2, "byte footprint unchanged");
                assert_eq!(bit_precision, 10, "precision narrowed to 10 bits");
                assert_eq!(bit_offset, 0);
                assert!(!signed, "u16 is unsigned");
            }
            other => panic!("expected reduced-precision FixedPoint, got {other:?}"),
        }

        let data: Vec<u16> = ds.read_raw().unwrap();
        assert_eq!(data.len(), 8 * 8);
        // Real bit-packing: the over-range first element truncates to 10 bits.
        assert_eq!(data[0], 0x3FF, "0xFFFF must pack to the low 10 bits");
        for i in 1..data.len() {
            assert_eq!(
                data[i],
                (i as u16 * 7) & 0x3FF,
                "in-range value {i} round-trips"
            );
        }
        std::fs::remove_file(&path).ok();
    }

    /// A precision or offset past the element widens the nbit datatype
    /// (H5Tprecis.c, H5Toffset.c); the frame is stored in that width, each
    /// value extended, and the fill with it (see `widen_le`).
    #[test]
    fn a_widened_nbit_datatype_stores_the_extended_values() {
        use rust_hdf5::format::messages::filter::FILTER_NBIT;
        let cases = [
            (
                NDDataType::UInt16,
                20,
                0,
                NDDataBuffer::from_vec::<u16>(vec![0xFFFF, 1, 0x8000, 0]),
                513.0,
                [1, 2, 0],
            ),
            (
                NDDataType::Int16,
                16,
                4,
                NDDataBuffer::from_vec::<i16>(vec![-3, 1, i16::MIN, 0]),
                -2.0,
                [0xFE, 0xFF, 0xFF],
            ),
        ];
        for (data_type, precision, offset, data, fill, fill_bytes) in cases {
            let what = format!("{data_type:?} precision {precision} offset {offset}");
            let path = temp_path("hdf5_nbit_widened");
            let mut writer = Hdf5Writer::new();
            writer.set_compression_type(COMPRESS_NBIT);
            writer.set_nbit_precision(precision);
            writer.set_nbit_offset(offset);
            writer.set_fill_value(fill);
            let arr =
                NDArray::with_data(vec![NDDimension::new(2), NDDimension::new(2)], data.clone());
            writer
                .open_file(&path, NDFileOpenMode::WRITE, &arr)
                .unwrap();
            writer.write_file(&Arc::new(arr)).unwrap();
            writer.close_file().unwrap();

            let h5file = H5File::open(&path).unwrap();
            let ds = h5file.dataset("entry/instrument/detector/data").unwrap();
            assert_eq!(ds.datatype().unwrap().element_size(), 3, "{what}");
            assert_eq!(
                ds.filters()
                    .unwrap()
                    .iter()
                    .map(|f| f.id)
                    .collect::<Vec<_>>(),
                [FILTER_NBIT],
                "{what}"
            );
            // The filter stores bits [offset, offset+precision) of each
            // widened element; the chunk is decoded here because a read
            // converts the field to its value.
            let keep = ((1u32 << precision) - 1) << offset;
            let (chunk, _) = ds.read_chunk_raw_at(&[0, 0]).unwrap();
            let cd_values = &ds.filters().unwrap()[0].cd_values;
            let decoded =
                rust_hdf5::format::nbit_scaleoffset::apply_nbit(&chunk, cd_values, false).unwrap();
            let widened = widen_le(nd_buffer_to_le_bytes(&data), data_type, 3);
            let want: Vec<u8> = widened
                .as_chunks::<3>()
                .0
                .iter()
                .flat_map(|&[a, b, c]| {
                    let v = u32::from_le_bytes([a, b, c, 0]) & keep;
                    v.to_le_bytes()[..3].to_vec()
                })
                .collect();
            assert_eq!(decoded, want, "{what}");
            assert_eq!(
                ds.fill_value().unwrap(),
                rust_hdf5::FillValue::UserDefined(fill_bytes.to_vec()),
                "{what}"
            );
            std::fs::remove_file(&path).ok();
        }
    }

    /// C casts HDF5_fillValue to the element type, `(epicsUInt16)-1.0` is
    /// 0xFFFF, where Rust's `as` saturates to 0 (NDFileHDF5.cpp:3500-3537).
    #[test]
    fn the_fill_value_takes_the_c_cast() {
        for swmr in [false, true] {
            for (data_type, fill, want) in [
                (NDDataType::UInt16, -1.0, vec![0xFF, 0xFF]),
                (NDDataType::UInt8, 300.0, vec![44]),
                (NDDataType::Int8, 200.0, vec![0xC8]),
                (NDDataType::UInt16, 70000.5, vec![0x70, 0x11]),
            ] {
                let what = format!("swmr {swmr} {data_type:?} fill {fill}");
                let path = temp_path("hdf5_fill_cast");
                let mut writer = Hdf5Writer::new();
                writer.set_swmr_mode(swmr);
                writer.set_fill_value(fill);
                let arr = NDArray::new(vec![NDDimension::new(2), NDDimension::new(2)], data_type);
                let mode = if swmr {
                    NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE
                } else {
                    NDFileOpenMode::WRITE
                };
                writer.open_file(&path, mode, &arr).unwrap();
                writer.write_file(&Arc::new(arr)).unwrap();
                writer.close_file().unwrap();
                let h5file = H5File::open(&path).unwrap();
                let ds = h5file.dataset("entry/instrument/detector/data").unwrap();
                assert_eq!(
                    ds.fill_value().unwrap(),
                    rust_hdf5::FillValue::UserDefined(want),
                    "{what}"
                );
                std::fs::remove_file(&path).ok();
            }
        }
    }

    /// C's SWMR dataset takes the fill value from the dcpl every dataset
    /// shares (NDFileHDF5.cpp:3895), in the stored width.
    #[test]
    fn a_swmr_dataset_carries_the_fill_value() {
        for (compression, precision, fill) in [
            (COMPRESS_NONE, 0, vec![7, 0]),
            (COMPRESS_NBIT, 20, vec![7, 0, 0]),
        ] {
            let path = temp_path("hdf5_swmr_fill");
            let mut writer = Hdf5Writer::new();
            writer.set_swmr_mode(true);
            writer.set_compression_type(compression);
            writer.set_nbit_precision(precision);
            writer.set_fill_value(7.0);
            let arr = NDArray::new(
                vec![NDDimension::new(2), NDDimension::new(2)],
                NDDataType::UInt16,
            );
            writer
                .open_file(
                    &path,
                    NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                    &arr,
                )
                .unwrap();
            writer.write_file(&Arc::new(arr)).unwrap();
            writer.close_file().unwrap();
            let h5file = H5File::open(&path).unwrap();
            let ds = h5file.dataset("entry/instrument/detector/data").unwrap();
            assert_eq!(
                ds.fill_value().unwrap(),
                rust_hdf5::FillValue::UserDefined(fill),
                "compression {compression}"
            );
            std::fs::remove_file(&path).ok();
        }
    }

    /// A SWMR file stores the nbit datatype under its filter as a standard
    /// one does (NDFileHDF5.cpp:3362-3364), narrowed or widened.
    #[test]
    fn a_swmr_file_stores_the_nbit_datatype_under_its_filter() {
        use rust_hdf5::format::messages::filter::FILTER_NBIT;
        let data = NDDataBuffer::from_vec::<u16>(vec![0xFFFF, 1, 0x8008, 0x3FF]);
        for (precision, offset, size) in [(10, 3, 2), (20, 0, 3)] {
            let what = format!("precision {precision} offset {offset}");
            let path = temp_path("hdf5_swmr_nbit");
            let mut writer = Hdf5Writer::new();
            writer.set_swmr_mode(true);
            writer.set_compression_type(COMPRESS_NBIT);
            writer.set_nbit_precision(precision);
            writer.set_nbit_offset(offset);
            let arr =
                NDArray::with_data(vec![NDDimension::new(2), NDDimension::new(2)], data.clone());
            writer
                .open_file(
                    &path,
                    NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                    &arr,
                )
                .unwrap();
            writer.write_file(&Arc::new(arr)).unwrap();
            writer.close_file().unwrap();

            let h5file = H5File::open(&path).unwrap();
            let ds = h5file.dataset("entry/instrument/detector/data").unwrap();
            assert_eq!(ds.datatype().unwrap().element_size(), size, "{what}");
            let filters = ds.filters().unwrap();
            assert_eq!(
                filters.iter().map(|f| f.id).collect::<Vec<_>>(),
                [FILTER_NBIT],
                "{what}"
            );
            let (chunk, _) = ds.read_chunk_raw_at(&[0, 0, 0]).unwrap();
            let decoded = rust_hdf5::format::nbit_scaleoffset::apply_nbit(
                &chunk,
                &filters[0].cd_values,
                false,
            )
            .unwrap();
            let keep = ((1u64 << precision) - 1) << offset;
            let want: Vec<u8> = widen_le(
                nd_buffer_to_le_bytes(&data),
                NDDataType::UInt16,
                size as usize,
            )
            .chunks(size as usize)
            .flat_map(|e| {
                let mut b = [0u8; 8];
                b[..e.len()].copy_from_slice(e);
                (u64::from_le_bytes(b) & keep).to_le_bytes()[..e.len()].to_vec()
            })
            .collect();
            assert_eq!(decoded, want, "{what}");
            std::fs::remove_file(&path).ok();
        }
    }

    /// C registers `H5Pset_nbit` whatever `H5Tset_precision` refused
    /// (NDFileHDF5.cpp:3362-3364): precision 0, or a float narrower than its
    /// type, leaves the native datatype under a full-width nbit filter.
    #[test]
    fn a_refused_nbit_precision_keeps_the_filter_at_full_width() {
        use rust_hdf5::format::messages::filter::FILTER_NBIT;
        let cases = [
            (NDDataType::UInt16, 0),
            (NDDataType::Float32, 0),
            (NDDataType::Float32, 16),
            (NDDataType::Float64, 40),
        ];
        for (data_type, precision) in cases {
            let path = temp_path("hdf5_nbit_full_width");
            let mut writer = Hdf5Writer::new();
            writer.set_compression_type(COMPRESS_NBIT);
            writer.set_nbit_precision(precision);
            writer.set_nbit_offset(0);
            let mut arr = NDArray::new(vec![NDDimension::new(4), NDDimension::new(4)], data_type);
            let want: Vec<f64> = (0..16).map(|i| -1.5e3 + i as f64 * 777.25).collect();
            match arr.data_mut().view_mut() {
                NDDataViewMut::U16(v) => {
                    v.iter_mut().zip(0u16..).for_each(|(x, i)| *x = 0xFFFF - i)
                }
                NDDataViewMut::F32(v) => v.iter_mut().zip(&want).for_each(|(x, w)| *x = *w as f32),
                NDDataViewMut::F64(v) => v.copy_from_slice(&want),
                _ => unreachable!(),
            }
            let written = arr.data().clone();
            writer
                .open_file(&path, NDFileOpenMode::WRITE, &arr)
                .unwrap();
            writer.write_file(&Arc::new(arr)).unwrap();
            writer.close_file().unwrap();

            let what = format!("{data_type:?} precision {precision}");
            let h5file = H5File::open(&path).unwrap();
            let ds = h5file.dataset("entry/instrument/detector/data").unwrap();
            let native = match data_type {
                NDDataType::UInt16 => <u16 as rust_hdf5::types::H5Type>::hdf5_type(),
                NDDataType::Float32 => <f32 as rust_hdf5::types::H5Type>::hdf5_type(),
                _ => <f64 as rust_hdf5::types::H5Type>::hdf5_type(),
            };
            assert_eq!(ds.datatype().unwrap(), native, "{what}");
            let filters = ds.filters().unwrap();
            assert_eq!(
                filters.iter().map(|f| f.id).collect::<Vec<_>>(),
                [FILTER_NBIT],
                "{what}"
            );
            assert_eq!(filters[0].cd_values[1], 1, "{what}: need_not_compress");
            let back = match written.view() {
                NDDataView::U16(v) => ds.read_raw::<u16>().unwrap() == v,
                NDDataView::F32(v) => ds.read_raw::<f32>().unwrap() == v,
                NDDataView::F64(v) => ds.read_raw::<f64>().unwrap() == v,
                _ => unreachable!(),
            };
            assert!(back, "{what}: values round-trip");
            std::fs::remove_file(&path).ok();
        }
    }

    #[test]
    fn test_chunk_geometry_recorded() {
        // The requested frame/row/col chunk geometry is the on-disk chunk.
        let path = temp_path("hdf5_chunkgeom");
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);
        writer.set_chunk_size_auto(false);
        writer.set_n_row_chunks(4);
        writer.set_n_col_chunks(2);
        writer.set_n_frames_chunks(3);

        let mut arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for i in 0..v.len() {
                v[i] = i as u16;
            }
        }

        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            )
            .unwrap();
        writer.write_file(&Arc::new(arr.clone())).unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(ds.shape().unwrap(), vec![2, 8, 8]);
        // Data still round-trips correctly through the per-frame chunks.
        let data: Vec<u16> = ds.read_raw().unwrap();
        assert_eq!(data.len(), 2 * 64);
        for i in 0..64usize {
            assert_eq!(data[i], i as u16, "frame0 element {}", i);
            assert_eq!(data[64 + i], i as u16, "frame1 element {}", i);
        }
        assert_eq!(ds.chunk_dims(), Some(vec![3, 4, 2]));

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_extra_dimensions_layout() {
        // HDF5_nExtraDims=2 builds 2+1 fixed leading axes. With the param sizes
        // extraDimSizeN(=eds[0])=2, extraDimSizeX(=eds[1])=3, extraDimSizeY(=
        // eds[2])=4 the dataspace is rank-5 `{Y, X, N, frameY, frameX}` =
        // [4,3,2,4,4] — C `NDFileHDF5::configureDims` order
        // (NDFileHDF5.cpp:3121-3230; docs/ADCore/NDFileHDF5.rst:379-380). The
        // frame data is row-major identical to the collapsed [24,4,4] form
        // (the innermost leading axis "N" varies fastest), so frame `f` lands
        // at flat leading index `f`.
        let path = temp_path("hdf5_extradims");
        let mut writer = Hdf5Writer::new();
        writer.set_n_extra_dims(2);
        writer.set_extra_dim_size(0, 2); // N: frames per point
        writer.set_extra_dim_size(1, 3); // X
        writer.set_extra_dim_size(2, 4); // Y
        writer.set_extra_dim_name(0, "n");
        writer.set_extra_dim_name(1, "scanX");
        writer.set_extra_dim_name(2, "scanY");

        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt16,
        );
        for f in 0..24u16 {
            if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
                for x in v.iter_mut() {
                    *x = f;
                }
            }
            if f == 0 {
                writer
                    .open_file(
                        &path,
                        NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                        &arr,
                    )
                    .unwrap();
            }
            writer.write_file(&Arc::new(arr.clone())).unwrap();
        }
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        // Rank-5 multi-extra-dimension dataspace: [Y, X, N, frameY, frameX].
        assert_eq!(ds.shape().unwrap(), vec![4, 3, 2, 4, 4]);
        let data: Vec<u16> = ds.read_raw().unwrap();
        assert_eq!(data.len(), 24 * 16);
        for f in 0..24usize {
            for i in 0..16usize {
                assert_eq!(data[f * 16 + i], f as u16, "frame {} elem {}", f, i);
            }
        }
        std::fs::remove_file(&path).ok();
    }

    /// An nbit element widened past 8 bytes, which no reader converts to a
    /// native type and C overreads, is refused before the file exists, on the
    /// band, shared-chunk and SWMR paths alike.
    #[test]
    fn an_nbit_element_past_8_bytes_is_refused_before_the_file() {
        let dir = tempfile::tempdir().unwrap();
        for (data_type, precision, offset, size) in [
            (NDDataType::Int16, 64, 30, 12),
            (NDDataType::Float64, 64, 8, 9),
        ] {
            for kind in ["band", "shared", "swmr"] {
                let what = format!("{data_type:?} {precision}/{offset} {kind}");
                let path = dir.path().join(format!("{kind}_{precision}_{offset}.h5"));
                let mut w = Hdf5Writer::new();
                w.set_compression_type(COMPRESS_NBIT);
                w.set_nbit_precision(precision);
                w.set_nbit_offset(offset);
                match kind {
                    "shared" => {
                        w.set_n_extra_dims(1);
                        w.set_extra_dim_size(0, 2);
                        w.set_extra_dim_size(1, 2);
                        w.set_extra_dim_chunk(1, 1);
                        w.set_n_frames_chunks(2);
                    }
                    "swmr" => w.set_swmr_mode(true),
                    _ => {}
                }
                let err = w
                    .open_file(
                        &path,
                        NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                        &NDArray::new(vec![NDDimension::new(4), NDDimension::new(2)], data_type),
                    )
                    .unwrap_err();
                assert!(
                    err.to_string().contains(&format!("a {size}-byte element")),
                    "{what}: {err}"
                );
                assert!(w.handle.is_none(), "{what}");
                assert!(!path.exists(), "{what}");
            }
        }
    }

    /// An nbit offset widens a float (H5Toffset.c); the SWMR file opens on it
    /// and stores what the standard file stores, the fill too.
    #[test]
    fn a_widened_nbit_float_stores_on_swmr_what_the_standard_path_stores() {
        let write = |swmr: bool| {
            let path = temp_path(&format!("hdf5_widened_float_{swmr}"));
            let mut writer = Hdf5Writer::new();
            writer.set_swmr_mode(swmr);
            writer.set_num_capture(2);
            writer.set_compression_type(COMPRESS_NBIT);
            writer.set_nbit_precision(32);
            writer.set_nbit_offset(8);
            writer.set_fill_value(0.1);
            let frame = |f: f32| {
                NDArray::with_data(
                    vec![NDDimension::new(2), NDDimension::new(2)],
                    NDDataBuffer::from_vec::<f32>(
                        (0..4u8).map(|i| f + f32::from(i) / 3.0).collect(),
                    ),
                )
            };
            writer
                .open_file(
                    &path,
                    NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                    &frame(1.0),
                )
                .unwrap();
            for f in [1.0, -2.5] {
                writer.write_file(&Arc::new(frame(f))).unwrap();
            }
            writer.close_file().unwrap();
            let h5 = H5File::open(&path).unwrap();
            let ds = h5.dataset("entry/instrument/detector/data").unwrap();
            let out = (
                ds.datatype().unwrap().element_size(),
                ds.read_raw_bytes().unwrap(),
                ds.fill_value().unwrap(),
            );
            std::fs::remove_file(&path).ok();
            out
        };
        let standard = write(false);
        assert_eq!(standard.0, 5);
        assert_eq!(
            standard.2,
            rust_hdf5::FillValue::UserDefined(vec![0, 0xCC, 0xCC, 0x3D, 0])
        );
        assert_eq!(write(true), standard);
    }

    /// A frame sharing its chunk is patched in by a typed write, which
    /// converts into the stored type; it must store what the band path's raw
    /// chunk write stores, signed, float and nbit alike, an nbit datatype
    /// widened past the element too (C reads past each element there).
    #[test]
    fn a_frame_patched_into_a_shared_chunk_stores_what_a_band_stores() {
        let write =
            |name: &str, data_type: NDDataType, nbit: Option<(u32, u32)>, frames_chunks: usize| {
                let path = temp_path(name);
                let mut writer = Hdf5Writer::new();
                writer.set_n_extra_dims(1);
                writer.set_extra_dim_size(0, 2);
                writer.set_extra_dim_size(1, 2);
                writer.set_extra_dim_chunk(1, 1);
                writer.set_n_frames_chunks(frames_chunks);
                if let Some((precision, offset)) = nbit {
                    writer.set_compression_type(COMPRESS_NBIT);
                    writer.set_nbit_precision(precision);
                    writer.set_nbit_offset(offset);
                }
                let mut arr =
                    NDArray::new(vec![NDDimension::new(4), NDDimension::new(2)], data_type);
                for f in 0..4i16 {
                    match arr.data_mut().view_mut() {
                        NDDataViewMut::I16(v) => v
                            .iter_mut()
                            .zip(0i16..)
                            .for_each(|(x, i)| *x = -1000 * f - 37 * i - 1),
                        NDDataViewMut::F32(v) => v
                            .iter_mut()
                            .zip(0i16..)
                            .for_each(|(x, i)| *x = -1.25 * f32::from(f) - 0.5 * f32::from(i)),
                        _ => unreachable!(),
                    }
                    if f == 0 {
                        writer
                            .open_file(
                                &path,
                                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                                &arr,
                            )
                            .unwrap();
                    }
                    writer.write_file(&Arc::new(arr.clone())).unwrap();
                }
                writer.close_file().unwrap();
                let h5 = H5File::open(&path).unwrap();
                let ds = h5.dataset("entry/instrument/detector/data").unwrap();
                let out = (ds.chunk_dims().unwrap(), ds.read_raw_bytes().unwrap());
                std::fs::remove_file(&path).ok();
                out
            };
        for (what, data_type, nbit) in [
            ("i16", NDDataType::Int16, None),
            ("f32", NDDataType::Float32, None),
            ("nbit", NDDataType::Int16, Some((10, 3))),
            ("widened", NDDataType::Int16, Some((32, 1))),
            ("widened f32", NDDataType::Float32, Some((32, 8))),
        ] {
            let (band_chunk, band) = write(&format!("hdf5_band_{what}"), data_type, nbit, 1);
            let (slice_chunk, slice) = write(&format!("hdf5_slice_{what}"), data_type, nbit, 2);
            assert_eq!(band_chunk[..2], [1, 1], "{what}: band path");
            assert_eq!(slice_chunk[..2], [1, 2], "{what}: shared-chunk path");
            assert_eq!(slice, band, "{what}");
        }
    }

    #[test]
    fn test_extra_dimensions_one_virtual() {
        // HDF5_nExtraDims=1 builds 1+1 fixed leading axes:
        // {X, N, frameY, frameX}. With eds[0]=N=2, eds[1]=X=3 the dataspace is
        // rank-4 [3,2,Y,X] (NDFileHDF5.rst:377-378). 6 frames, value==frame.
        let path = temp_path("hdf5_extradims_1");
        let mut writer = Hdf5Writer::new();
        writer.set_n_extra_dims(1);
        writer.set_extra_dim_size(0, 2); // N: frames per point
        writer.set_extra_dim_size(1, 3); // X

        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt16,
        );
        for f in 0..6u16 {
            if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
                for x in v.iter_mut() {
                    *x = f;
                }
            }
            if f == 0 {
                writer
                    .open_file(
                        &path,
                        NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                        &arr,
                    )
                    .unwrap();
            }
            writer.write_file(&Arc::new(arr.clone())).unwrap();
        }
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(ds.shape().unwrap(), vec![3, 2, 4, 4]);
        let data: Vec<u16> = ds.read_raw().unwrap();
        assert_eq!(data.len(), 6 * 16);
        for f in 0..6usize {
            for i in 0..16usize {
                assert_eq!(data[f * 16 + i], f as u16, "frame {} elem {}", f, i);
            }
        }

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_swmr_extra_dimensions_grid_layout() {
        // SWMR mirror of `test_extra_dimensions_layout`: HDF5_nExtraDims=2 with
        // eds[0]=2,eds[1]=3,eds[2]=4 must build the same rank-5 fixed grid
        // [Y,X,N,frameY,frameX] = [4,3,2,4,4] as the standard path (C
        // configureDims), not the old collapsed single leading axis. Each frame
        // is placed at its odometer chunk position via write_chunk_at; frame `f`
        // lands at flat leading index `f` (innermost "N" varies fastest).
        let path = temp_path("hdf5_swmr_extradims");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(true);
        writer.set_n_extra_dims(2);
        writer.set_extra_dim_size(0, 2); // N: frames per point
        writer.set_extra_dim_size(1, 3); // X
        writer.set_extra_dim_size(2, 4); // Y

        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt16,
        );
        for f in 0..24u16 {
            if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
                for x in v.iter_mut() {
                    *x = f;
                }
            }
            if f == 0 {
                writer
                    .open_file(
                        &path,
                        NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                        &arr,
                    )
                    .unwrap();
            }
            writer.write_file(&Arc::new(arr.clone())).unwrap();
        }
        writer.close_file().unwrap();

        let mut reader = rust_hdf5::swmr::SwmrFileReader::open(&path).unwrap();
        assert_eq!(
            reader
                .dataset_shape("entry/instrument/detector/data")
                .unwrap(),
            vec![4, 3, 2, 4, 4]
        );
        let data: Vec<u16> = reader
            .read_dataset("entry/instrument/detector/data")
            .unwrap();
        assert_eq!(data.len(), 24 * 16);
        for f in 0..24usize {
            for i in 0..16usize {
                assert_eq!(data[f * 16 + i], f as u16, "frame {} elem {}", f, i);
            }
        }
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_swmr_extra_dimensions_grid_subtiled() {
        // SWMR grid with frame sub-tiling: HDF5_nExtraDims=1 (rank-4 [3,2,4,4])
        // and HDF5_nRowChunks=2 splits each 4-row frame into two row tiles, so
        // the grid write path emits two write_chunk_at tiles per frame. The
        // reassembled pixels must still be row-major-correct. 6 frames fill the
        // 3x2 grid exactly; value==frame.
        let path = temp_path("hdf5_swmr_extradims_tiled");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(true);
        writer.set_n_extra_dims(1);
        writer.set_extra_dim_size(0, 2); // N
        writer.set_extra_dim_size(1, 3); // X
        writer.set_n_row_chunks(2); // split the 4-row frame into 2 tiles

        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt16,
        );
        for f in 0..6u16 {
            if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
                // Distinct per-element values prove tile reassembly, not just a
                // constant: value = frame*100 + (row*4 + col).
                for (i, x) in v.iter_mut().enumerate() {
                    *x = f * 100 + i as u16;
                }
            }
            if f == 0 {
                writer
                    .open_file(
                        &path,
                        NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                        &arr,
                    )
                    .unwrap();
            }
            writer.write_file(&Arc::new(arr.clone())).unwrap();
        }
        writer.close_file().unwrap();

        let mut reader = rust_hdf5::swmr::SwmrFileReader::open(&path).unwrap();
        assert_eq!(
            reader
                .dataset_shape("entry/instrument/detector/data")
                .unwrap(),
            vec![3, 2, 4, 4]
        );
        let data: Vec<u16> = reader
            .read_dataset("entry/instrument/detector/data")
            .unwrap();
        assert_eq!(data.len(), 6 * 16);
        for f in 0..6usize {
            for i in 0..16usize {
                assert_eq!(
                    data[f * 16 + i],
                    f as u16 * 100 + i as u16,
                    "frame {} elem {}",
                    f,
                    i
                );
            }
        }
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_swmr_extra_dimensions_grid_partial_fill() {
        // SWMR grid written with fewer frames than the grid capacity: the
        // extent grows as C's `dims_` does, to [2,2,4,4] (C oracle), and the
        // frames sit at their odometer positions.
        let path = temp_path("hdf5_swmr_extradims_partial");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(true);
        writer.set_n_extra_dims(1);
        writer.set_extra_dim_size(0, 2); // N
        writer.set_extra_dim_size(1, 3); // X

        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt16,
        );
        for f in 0..4u16 {
            if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
                for x in v.iter_mut() {
                    *x = f + 1; // non-zero so fill (0) is distinguishable
                }
            }
            if f == 0 {
                writer
                    .open_file(
                        &path,
                        NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                        &arr,
                    )
                    .unwrap();
            }
            writer.write_file(&Arc::new(arr.clone())).unwrap();
        }
        writer.close_file().unwrap();

        let mut reader = rust_hdf5::swmr::SwmrFileReader::open(&path).unwrap();
        assert_eq!(
            reader
                .dataset_shape("entry/instrument/detector/data")
                .unwrap(),
            vec![2, 2, 4, 4]
        );
        let data: Vec<u16> = reader
            .read_dataset("entry/instrument/detector/data")
            .unwrap();
        assert_eq!(data.len(), 4 * 16);
        for f in 0..4usize {
            for i in 0..16usize {
                assert_eq!(data[f * 16 + i], f as u16 + 1, "frame {} elem {}", f, i);
            }
        }
        std::fs::remove_file(&path).ok();
    }

    /// A [W, H] frame, or one with a third axis, as C's X/Y check
    /// (NDPluginFile.cpp:665-703) passes either into a file opened on [W, H].
    fn seeded_u16(dims: &[usize], seed: u16) -> Arc<NDArray> {
        let n: usize = dims.iter().product();
        Arc::new(NDArray::with_data(
            dims.iter().map(|&d| NDDimension::new(d)).collect(),
            NDDataBuffer::from_vec((0..n).map(|i| seed * 1000 + i as u16).collect::<Vec<_>>()),
        ))
    }

    fn swmr_grid_2x2(tile_rows: usize) -> Hdf5Writer {
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(true);
        writer.set_n_extra_dims(1);
        writer.set_extra_dim_size(0, 2);
        writer.set_extra_dim_size(1, 2);
        writer.set_n_row_chunks(tile_rows);
        writer
    }

    #[test]
    fn test_swmr_grid_stores_the_open_time_prefix_of_a_larger_frame() {
        // C's H5Dwrite reads the open-time frame from the larger frame's
        // buffer: its leading 8*6 elements. Whole-frame tile and row tiles.
        for tile_rows in [6, 2] {
            let path = temp_path(&format!("hdf5_swmr_grid_larger_{tile_rows}"));
            let mut writer = swmr_grid_2x2(tile_rows);
            let first = seeded_u16(&[8, 6], 1);
            let larger = seeded_u16(&[8, 6, 3], 2);
            let mode = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
            writer.open_file(&path, mode, &first).unwrap();
            writer.write_file(&first).unwrap();
            writer.write_file(&larger).unwrap();
            writer.close_file().unwrap();

            let mut reader = rust_hdf5::swmr::SwmrFileReader::open(&path).unwrap();
            let ds = "entry/instrument/detector/data";
            assert_eq!(reader.dataset_shape(ds).unwrap(), vec![1, 2, 6, 8]);
            let data: Vec<u16> = reader.read_dataset(ds).unwrap();
            let want: Vec<u16> = (0..48)
                .map(|i| 1000 + i)
                .chain((0..48).map(|i| 2000 + i))
                .collect();
            assert_eq!(data, want, "row tile {tile_rows}");
            std::fs::remove_file(&path).ok();
        }
    }

    /// A refused frame is refused before the grid grows for it.
    #[test]
    fn test_swmr_grid_refuses_a_smaller_frame_before_extending() {
        for tile_rows in [6, 2] {
            let path = temp_path(&format!("hdf5_swmr_grid_smaller_{tile_rows}"));
            let mut writer = swmr_grid_2x2(tile_rows);
            let first = seeded_u16(&[8, 6, 3], 1);
            let mode = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
            writer.open_file(&path, mode, &first).unwrap();
            writer.write_file(&first).unwrap();
            let err = writer.write_file(&seeded_u16(&[8, 6], 2)).unwrap_err();
            assert!(
                err.to_string().contains("shorter than the open-time frame"),
                "{err}"
            );
            writer.close_file().ok();
            let mut reader = rust_hdf5::swmr::SwmrFileReader::open(&path).unwrap();
            let ds = "entry/instrument/detector/data";
            assert_eq!(
                reader.dataset_shape(ds).unwrap(),
                vec![1, 1, 3, 6, 8],
                "row tile {tile_rows}"
            );
            std::fs::remove_file(&path).ok();
        }
    }

    #[test]
    fn test_swmr_append_stores_the_open_time_prefix_of_a_larger_frame() {
        let path = temp_path("hdf5_swmr_append_larger");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(true);
        writer.set_num_capture(2);
        let first = seeded_u16(&[8, 6], 1);
        let mode = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
        writer.open_file(&path, mode, &first).unwrap();
        writer.write_file(&first).unwrap();
        writer.write_file(&seeded_u16(&[8, 6, 3], 2)).unwrap();
        writer.close_file().unwrap();

        let mut reader = rust_hdf5::swmr::SwmrFileReader::open(&path).unwrap();
        let ds = "entry/instrument/detector/data";
        assert_eq!(reader.dataset_shape(ds).unwrap(), vec![2, 6, 8]);
        let data: Vec<u16> = reader.read_dataset(ds).unwrap();
        let want: Vec<u16> = (0..48)
            .map(|i| 1000 + i)
            .chain((0..48).map(|i| 2000 + i))
            .collect();
        assert_eq!(data, want);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_swmr_append_refuses_a_smaller_frame() {
        let path = temp_path("hdf5_swmr_append_smaller");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(true);
        writer.set_num_capture(2);
        let first = seeded_u16(&[8, 6, 3], 1);
        let mode = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
        writer.open_file(&path, mode, &first).unwrap();
        writer.write_file(&first).unwrap();
        let err = writer.write_file(&seeded_u16(&[8, 6], 2)).unwrap_err();
        assert!(
            err.to_string().contains("shorter than the open-time frame"),
            "{err}"
        );
        writer.close_file().ok();
        std::fs::remove_file(&path).ok();
    }

    /// A standard writer whose frames go out one per chunk, two deep in a
    /// band, or patched into a chunk the extra-dim grid shares.
    fn standard_writer(case: &str) -> Hdf5Writer {
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(4);
        match case {
            "band" => writer.set_n_frames_chunks(2),
            "shared" => {
                writer.set_pos_running(false);
                writer.set_n_extra_dims(1);
                writer.set_extra_dim_size(0, 2);
                writer.set_extra_dim_size(1, 2);
                writer.set_extra_dim_chunk(1, 2);
            }
            _ => {}
        }
        writer
    }

    #[test]
    fn test_standard_stores_the_open_time_prefix_of_a_larger_frame() {
        for case in ["frame", "band", "shared"] {
            let path = temp_path(&format!("hdf5_std_larger_{case}"));
            let mut writer = standard_writer(case);
            let first = seeded_u16(&[8, 6], 1);
            let mode = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
            writer.open_file(&path, mode, &first).unwrap();
            writer.write_file(&first).unwrap();
            writer.write_file(&seeded_u16(&[8, 6, 3], 2)).unwrap();
            writer.close_file().unwrap();

            let h5 = H5File::open(&path).unwrap();
            let ds = h5.dataset("entry/instrument/detector/data").unwrap();
            assert!(
                ds.shape().unwrap().ends_with(&[2, 6, 8]),
                "{case}: {:?}",
                ds.shape().unwrap()
            );
            let data = ds.read_raw::<u16>().unwrap();
            let want: Vec<u16> = (0..48)
                .map(|i| 1000 + i)
                .chain((0..48).map(|i| 2000 + i))
                .collect();
            assert_eq!(data[..96], want[..], "{case}");
            std::fs::remove_file(&path).ok();
        }
    }

    /// A refused frame is refused before the dataset grows for it: the
    /// aborted file holds the one frame written (the stress run's RGB1 to Mono
    /// switch left an extra all-zero frame).
    #[test]
    fn test_standard_refuses_a_smaller_frame_before_extending() {
        for case in ["frame", "band", "shared"] {
            let path = temp_path(&format!("hdf5_std_smaller_{case}"));
            let mut writer = standard_writer(case);
            let first = seeded_u16(&[8, 6, 3], 1);
            let mode = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
            writer.open_file(&path, mode, &first).unwrap();
            writer.write_file(&first).unwrap();
            let err = writer.write_file(&seeded_u16(&[8, 6], 2)).unwrap_err();
            assert!(err.is_aborted(), "{case}: {err}");
            assert!(
                err.to_string().contains("shorter than the open-time frame"),
                "{case}: {err}"
            );
            writer.close_file().ok();
            let h5 = H5File::open(&path).unwrap();
            let ds = h5.dataset("entry/instrument/detector/data").unwrap();
            let leading: &[u64] = if case == "shared" { &[1, 1] } else { &[1] };
            assert_eq!(
                ds.shape().unwrap(),
                [leading, &[3, 6, 8]].concat(),
                "{case}"
            );
            std::fs::remove_file(&path).ok();
        }
    }

    #[test]
    fn test_swmr_streaming() {
        let path = temp_path("hdf5_swmr");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(true);
        writer.set_num_capture(0);
        writer.set_flush_nth_frame(2);

        let arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::Float32,
        );

        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            )
            .unwrap();
        writer.write_file(&Arc::new(arr.clone())).unwrap();
        writer.write_file(&Arc::new(arr.clone())).unwrap(); // should trigger flush
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        assert_eq!(writer.frame_count(), 3);

        // Read back via SwmrFileReader
        let mut reader = rust_hdf5::swmr::SwmrFileReader::open(&path).unwrap();
        let shape = reader
            .dataset_shape("entry/instrument/detector/data")
            .unwrap();
        assert_eq!(shape[0], 3); // 3 frames
        assert_eq!(shape[1], 8);
        assert_eq!(shape[2], 8);

        let data: Vec<f32> = reader
            .read_dataset("entry/instrument/detector/data")
            .unwrap();
        assert_eq!(data.len(), 3 * 8 * 8);

        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_swmr_compression_is_applied() {
        // rust-hdf5 0.2.15 exposes a filtered SWMR dataset constructor, so
        // SWMR + compression produces a genuinely compressed file — the
        // compression is NOT dropped, and the data round-trips.
        let path = temp_path("hdf5_swmr_comp");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(true);
        writer.set_num_capture(0);
        writer.set_compression_type(COMPRESS_ZLIB);

        let arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::UInt16,
        );
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            )
            .unwrap();
        assert!(
            !writer.swmr_compression_dropped(),
            "SWMR+ZLIB must apply compression, not drop it"
        );
        writer.write_file(&Arc::new(arr.clone())).unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        // The compressed SWMR dataset round-trips.
        let mut reader = rust_hdf5::swmr::SwmrFileReader::open(&path).unwrap();
        let shape = reader
            .dataset_shape("entry/instrument/detector/data")
            .unwrap();
        assert_eq!(shape, vec![2, 8, 8]);
        let data: Vec<u16> = reader
            .read_dataset("entry/instrument/detector/data")
            .unwrap();
        assert_eq!(data.len(), 2 * 8 * 8);

        std::fs::remove_file(&path).ok();
    }

    /// C's dataspace does not depend on compression, so a compressed SWMR
    /// file with extra dims is the same fixed grid, filtered.
    #[test]
    fn a_compressed_swmr_file_keeps_the_extra_dimension_grid() {
        let path = temp_path("hdf5_swmr_comp_grid");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(true);
        writer.set_compression_type(COMPRESS_ZLIB);
        writer.set_n_extra_dims(1);
        writer.set_extra_dim_size(0, 2);
        writer.set_extra_dim_size(1, 3);
        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt16,
        );
        for f in 0..6u16 {
            if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
                v.fill(f);
            }
            if f == 0 {
                writer
                    .open_file(
                        &path,
                        NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                        &arr,
                    )
                    .unwrap();
            }
            writer.write_file(&Arc::new(arr.clone())).unwrap();
        }
        writer.close_file().unwrap();

        let h5file = H5File::open(&path).unwrap();
        let ds = h5file.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(ds.shape().unwrap(), vec![3, 2, 4, 4]);
        assert_eq!(
            ds.filters()
                .unwrap()
                .iter()
                .map(|f| f.id)
                .collect::<Vec<_>>(),
            [rust_hdf5::format::messages::filter::FILTER_DEFLATE]
        );
        let data = ds.read_raw::<u16>().unwrap();
        for f in 0..6usize {
            assert!(
                data[f * 16..][..16].iter().all(|&v| v == f as u16),
                "frame {f}"
            );
        }
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_layout_xml_param() {
        // C createFileLayout (NDFileHDF5.cpp:3898-3939) loads at open: a
        // good file, inline XML and an empty spec load; a bad or missing
        // file fails the open.
        let mut writer = Hdf5Writer::new();
        let dir = std::env::temp_dir();
        let good = dir.join(format!("adcore_layout_good_{}.xml", std::process::id()));
        std::fs::write(
            &good,
            r#"<hdf5_layout><group name="entry"><dataset name="data" source="detector" det_default="true"/></group></hdf5_layout>"#,
        )
        .unwrap();
        writer.set_layout_filename(good.to_str().unwrap());
        load_layout_at_open(&mut writer).unwrap();
        assert_eq!(writer.layout.as_ref().unwrap().groups[0].name, "entry");

        writer.set_layout_filename("");
        load_layout_at_open(&mut writer).unwrap();
        assert!(writer.layout.is_some(), "the default layout");

        let bad = dir.join(format!("adcore_layout_bad_{}.xml", std::process::id()));
        std::fs::write(&bad, r#"<not_a_layout/>"#).unwrap();
        writer.set_layout_filename(bad.to_str().unwrap());
        assert!(load_layout_at_open(&mut writer).is_err());
        assert!(writer.layout.is_none());

        writer.set_layout_filename(dir.join("adcore_layout_missing.xml").to_str().unwrap());
        assert!(load_layout_at_open(&mut writer).is_err());

        std::fs::remove_file(&good).ok();
        std::fs::remove_file(&bad).ok();
    }

    #[test]
    fn test_layout_xml_places_dataset_in_nested_tree() {
        // A valid layout XML must place the image dataset at the layout's
        // det_default path (C ADCore /entry/instrument/detector/data),
        // NDAttributes under the ndattr_default group, and the performance
        // dataset under the group holding the `timestamp` dataset — NOT flat
        // at the file root.
        let dir = std::env::temp_dir();
        let layout = dir.join(format!("adcore_layout_nested_{}.xml", std::process::id()));
        std::fs::write(
            &layout,
            r#"<hdf5_layout>
              <group name="entry">
                <group name="instrument">
                  <group name="detector">
                    <dataset name="data" source="detector" det_default="true">
                      <attribute name="signal" source="constant" value="1" type="int"/>
                    </dataset>
                  </group>
                  <group name="NDAttributes" ndattr_default="true"/>
                  <group name="performance">
                    <dataset name="timestamp"/>
                  </group>
                </group>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();

        let path = temp_path("hdf5_layout_nested");
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);
        writer.set_store_performance(true);
        writer.set_layout_filename(layout.to_str().unwrap());

        let mk = |fill: f64| {
            let mut arr = NDArray::new(
                vec![NDDimension::new(4), NDDimension::new(4)],
                NDDataType::UInt16,
            );
            arr.attributes.add(NDAttribute::new_static(
                "exposure",
                "",
                NDAttrSource::Driver,
                NDAttrValue::Float64(fill),
            ));
            arr
        };

        let a0 = mk(0.5);
        writer
            .open_file(&path, NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE, &a0)
            .unwrap();
        writer.write_file(&Arc::new(a0)).unwrap();
        writer.write_file(&Arc::new(mk(0.75))).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let names = h5.dataset_names().unwrap();
        // Image dataset at the nested layout path, NOT flat `data`.
        assert!(
            names.contains(&"entry/instrument/detector/data".to_string()),
            "image dataset must be at the nested layout path; got {:?}",
            names
        );
        assert!(
            !names.contains(&"data".to_string()),
            "must not also write a flat-root `data` dataset"
        );
        let img = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(img.shape().unwrap(), vec![2, 4, 4]);
        // Layout constant attribute materialised.
        assert_eq!(
            img.attr("signal").unwrap().read_numeric::<i32>().unwrap(),
            1
        );
        // NDAttribute dataset under the ndattr_default group.
        assert!(
            names.contains(&"entry/instrument/NDAttributes/exposure".to_string()),
            "NDAttribute dataset must be under the layout ndattr group; got {:?}",
            names
        );
        // Performance dataset under the layout's performance group.
        assert!(
            names.contains(&"entry/instrument/performance/timestamp".to_string()),
            "performance dataset must be under the layout group; got {:?}",
            names
        );

        drop(h5);
        std::fs::remove_file(&path).ok();
        std::fs::remove_file(&layout).ok();
    }

    /// Layout XML declaring two `<dataset source="detector">` nodes plus a
    /// `<global name="detector_data_destination">`. C `NDFileHDF5` creates
    /// every detector dataset up front (`detDataMap`) and routes each frame to
    /// the one named by the destination NDAttribute, defaulting to the
    /// `det_default` dataset for an absent or unknown value
    /// (NDFileHDF5.cpp:1449-1519). Frames must land in the right dataset and
    /// each dataset must extend to exactly the count it received.
    #[test]
    fn test_detector_data_destination_routes_by_attribute() {
        let dir = std::env::temp_dir();
        let layout = dir.join(format!("adcore_layout_multidet_{}.xml", std::process::id()));
        std::fs::write(
            &layout,
            r#"<hdf5_layout>
              <global name="detector_data_destination" ndattribute="dest"/>
              <group name="entry">
                <dataset name="data1" source="detector" det_default="true"/>
                <dataset name="data2" source="detector"/>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();

        let path = temp_path("hdf5_multidet_route");
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);
        // Focus the test on image routing; no attribute time-series datasets.
        writer.set_store_attributes(false);
        writer.set_layout_filename(layout.to_str().unwrap());

        // Each frame is a uniform 2x2 UInt16 whose value identifies it, with an
        // optional `dest` string attribute selecting the destination dataset.
        let mk = |val: u16, dest: Option<&str>| {
            let mut arr = NDArray::new(
                vec![NDDimension::new(2), NDDimension::new(2)],
                NDDataType::UInt16,
            );
            if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
                for p in v.iter_mut() {
                    *p = val;
                }
            }
            if let Some(d) = dest {
                arr.attributes.add(NDAttribute::new_static(
                    "dest",
                    "",
                    NDAttrSource::Driver,
                    NDAttrValue::String(d.to_string()),
                ));
            }
            arr
        };

        // f0: no dest        -> default data1
        // f1: /entry/data2   -> data2
        // f2: /entry/data2   -> data2
        // f3: /nonexistent   -> unknown, falls back to default data1
        // f4: /entry/data1   -> explicit default data1
        let f0 = mk(10, None);
        writer
            .open_file(&path, NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE, &f0)
            .unwrap();
        writer.write_file(&Arc::new(f0)).unwrap();
        writer
            .write_file(&Arc::new(mk(11, Some("/entry/data2"))))
            .unwrap();
        writer
            .write_file(&Arc::new(mk(12, Some("/entry/data2"))))
            .unwrap();
        writer
            .write_file(&Arc::new(mk(13, Some("/nonexistent"))))
            .unwrap();
        writer
            .write_file(&Arc::new(mk(14, Some("/entry/data1"))))
            .unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let names = h5.dataset_names().unwrap();
        assert!(
            names.contains(&"entry/data1".to_string())
                && names.contains(&"entry/data2".to_string()),
            "both detector datasets must exist; got {:?}",
            names
        );

        // data1 received f0, f3, f4 (in write order); data2 received f1, f2.
        let d1 = h5.dataset("entry/data1").unwrap();
        assert_eq!(d1.shape().unwrap(), vec![3, 2, 2], "default dataset extent");
        let v1: Vec<u16> = d1.read_raw().unwrap();
        assert_eq!(
            v1,
            vec![10, 10, 10, 10, 13, 13, 13, 13, 14, 14, 14, 14],
            "default dataset must hold the default-routed frames in order"
        );

        let d2 = h5.dataset("entry/data2").unwrap();
        assert_eq!(d2.shape().unwrap(), vec![2, 2, 2], "routed dataset extent");
        let v2: Vec<u16> = d2.read_raw().unwrap();
        assert_eq!(
            v2,
            vec![11, 11, 11, 11, 12, 12, 12, 12],
            "routed dataset must hold only the frames addressed to it"
        );

        drop(h5);
        std::fs::remove_file(&path).ok();
        std::fs::remove_file(&layout).ok();
    }

    /// A present-but-non-string `detector_data_destination` attribute aborts the
    /// write, matching C `getValue(NDAttrString,…)` returning `ND_ERROR` →
    /// `asynError` (NDFileHDF5.cpp:1465-1471).
    #[test]
    fn test_detector_data_destination_non_string_attribute_errors() {
        let dir = std::env::temp_dir();
        let layout = dir.join(format!(
            "adcore_layout_multidet_err_{}.xml",
            std::process::id()
        ));
        std::fs::write(
            &layout,
            r#"<hdf5_layout>
              <global name="detector_data_destination" ndattribute="dest"/>
              <group name="entry">
                <dataset name="data1" source="detector" det_default="true"/>
                <dataset name="data2" source="detector"/>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();

        let path = temp_path("hdf5_multidet_err");
        let mut writer = Hdf5Writer::new();
        writer.set_store_attributes(false);
        writer.set_layout_filename(layout.to_str().unwrap());

        let mut arr = NDArray::new(
            vec![NDDimension::new(2), NDDimension::new(2)],
            NDDataType::UInt16,
        );
        arr.attributes.add(NDAttribute::new_static(
            "dest",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Float64(2.0),
        ));

        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            )
            .unwrap();
        assert!(
            writer.write_file(&Arc::new(arr)).is_err(),
            "a non-string destination attribute must abort the write"
        );
        writer.close_file().ok();

        std::fs::remove_file(&path).ok();
        std::fs::remove_file(&layout).ok();
    }

    /// APS tomoscan's layout: projections, flats and darks in three detector
    /// datasets, a frame sent by its `SaveDest` NDAttribute.
    const TOMO_LAYOUT: &str = r#"<?xml version="1.0"?><hdf5_layout>
      <global name="detector_data_destination" ndattribute="SaveDest"/>
      <group name="exchange">
        <dataset name="data" source="detector" det_default="true"/>
        <dataset name="data_white" source="detector"/>
        <dataset name="data_dark" source="detector"/>
        <hardlink name="dark" target="/exchange/data_dark"/>
      </group>
    </hdf5_layout>"#;

    fn tomo_frame(v: u16, dest: Option<&str>) -> Arc<NDArray> {
        let mut arr = NDArray::with_data(
            vec![NDDimension::new(2), NDDimension::new(2)],
            NDDataBuffer::from_vec(vec![v; 4]),
        );
        if let Some(dest) = dest {
            arr.attributes.add(NDAttribute::new_static(
                "SaveDest",
                "",
                NDAttrSource::Driver,
                NDAttrValue::String(dest.into()),
            ));
        }
        Arc::new(arr)
    }

    /// Write `frames` through [`TOMO_LAYOUT`] with fill value 7 and give
    /// each detector dataset's shape and values, and the hardlink's values.
    fn write_tomo(
        swmr: bool,
        configure: impl FnOnce(&mut Hdf5Writer),
        frames: &[(u16, Option<&str>)],
    ) -> Vec<(Vec<u64>, Vec<u16>)> {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("tomo.h5");
        let mut w = Hdf5Writer::new();
        w.set_swmr_mode(swmr);
        w.set_store_attributes(false);
        w.set_fill_value(7.0);
        w.set_layout_filename(TOMO_LAYOUT);
        configure(&mut w);
        let multi = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
        w.open_file(&path, multi, &tomo_frame(0, None)).unwrap();
        for &(v, dest) in frames {
            w.write_file(&tomo_frame(v, dest)).unwrap();
        }
        w.close_file().unwrap();
        let h5 = H5File::open(&path).unwrap();
        ["data", "data_white", "data_dark", "dark"]
            .iter()
            .map(|name| {
                let ds = h5.dataset(&format!("exchange/{name}")).unwrap();
                (ds.shape().unwrap(), ds.read_raw::<u16>().unwrap())
            })
            .collect()
    }

    /// C routes each frame to `detDataMap[destination]`, SWMR or not
    /// (NDFileHDF5.cpp:1449-1520): every dataset extends by the frames it
    /// receives, an unknown destination takes the default (:1460-1464), a
    /// dataset no frame reaches keeps the one fill frame its `dims_` start
    /// at, and a hardlink names a non-default dataset.
    fn assert_frames_go_to_their_destination(swmr: bool) {
        let dark = Some("/exchange/data_dark");
        let got = write_tomo(
            swmr,
            |w| w.set_num_capture(0),
            &[
                (4, None),
                (1, dark),
                (5, Some("/exchange/data")),
                (2, dark),
                (6, Some("/exchange/nonexistent")),
            ],
        );
        let frames = |vs: &[u16]| vs.iter().flat_map(|&v| [v; 4]).collect::<Vec<_>>();
        let want = [
            (vec![3, 2, 2], frames(&[4, 5, 6])),
            (vec![1, 2, 2], frames(&[7])),
            (vec![2, 2, 2], frames(&[1, 2])),
            (vec![2, 2, 2], frames(&[1, 2])),
        ];
        assert_eq!(got, want, "swmr={swmr}");
    }

    #[test]
    fn frames_go_to_their_destination() {
        assert_frames_go_to_their_destination(false);
    }

    #[test]
    fn swmr_frames_go_to_their_destination() {
        assert_frames_go_to_their_destination(true);
    }

    /// With extra dimensions each destination fills its own grid in C's
    /// odometer order, from its own frame count (`nextRecord_`,
    /// NDFileHDF5Dataset.cpp:118-157); `dims_` starts at 1 on each axis.
    fn assert_routed_frames_fill_their_own_grid(swmr: bool) {
        let white = Some("/exchange/data_white");
        let got = write_tomo(
            swmr,
            |w| {
                w.set_n_extra_dims(1);
                w.set_extra_dim_size(0, 2);
                w.set_extra_dim_size(1, 2);
            },
            &[(1, None), (9, white), (2, None), (3, None)],
        );
        let frames = |vs: &[u16]| vs.iter().flat_map(|&v| [v; 4]).collect::<Vec<_>>();
        let want = [
            (vec![2, 2, 2, 2], frames(&[1, 2, 3, 7])),
            (vec![1, 1, 2, 2], frames(&[9])),
            (vec![1, 1, 2, 2], frames(&[7])),
            (vec![1, 1, 2, 2], frames(&[7])),
        ];
        assert_eq!(got, want, "swmr={swmr}");
    }

    #[test]
    fn routed_frames_fill_their_own_grid() {
        assert_routed_frames_fill_their_own_grid(false);
    }

    #[test]
    fn swmr_routed_frames_fill_their_own_grid() {
        assert_routed_frames_fill_their_own_grid(true);
    }

    #[test]
    fn test_layout_hardlink_is_materialised() {
        // Regression for BUG 2: a `<hardlink>` declared in the layout XML must
        // produce a real HDF5 hard link in the written file. C ADCore
        // `NDFileHDF5::createHardLinks` walks the layout and calls
        // `H5Lcreate_hard`; without that, files written from a layout with a
        // `<hardlink>` silently lack the link. C resolves the target from the
        // file (NDFileHDF5.cpp:738), so a relative one names the same object.
        for (case, target) in [("abs", "/entry/data/data"), ("rel", "entry/data/data")] {
            let dir = std::env::temp_dir();
            let layout = dir.join(format!(
                "adcore_layout_hardlink_{case}_{}.xml",
                std::process::id()
            ));
            std::fs::write(
                &layout,
                format!(
                    r#"<hdf5_layout>
                  <group name="entry">
                    <group name="data">
                      <dataset name="data" source="detector" det_default="true"/>
                      <hardlink name="data_alias" target="{target}"/>
                    </group>
                  </group>
                </hdf5_layout>"#
                ),
            )
            .unwrap();

            let path = temp_path(&format!("hdf5_layout_hardlink_{case}"));
            let mut writer = Hdf5Writer::new();
            writer.set_layout_filename(layout.to_str().unwrap());

            let arr = NDArray::new(
                vec![NDDimension::new(4), NDDimension::new(4)],
                NDDataType::UInt16,
            );
            writer
                .open_file(
                    &path,
                    NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                    &arr,
                )
                .unwrap();
            writer.write_file(&Arc::new(arr)).unwrap();
            writer.close_file().unwrap();

            let h5 = H5File::open(&path).unwrap();
            let names = h5.dataset_names().unwrap();
            // The primary dataset at its layout path.
            assert!(
                names.contains(&"entry/data/data".to_string()),
                "{case}: image dataset must exist at the layout path; got {:?}",
                names
            );
            // The hard link is an additional name resolving to the same object.
            let group = h5.root_group().group("entry/data").unwrap();
            assert_eq!(
                group.link_class("data_alias").unwrap(),
                rust_hdf5::LinkClass::Hard,
                "{case}: layout <hardlink> must be materialised as a hard link"
            );
            // The link shares the target object: same shape, readable as a dataset.
            let alias = h5.dataset("entry/data/data_alias").unwrap();
            let orig = h5.dataset("entry/data/data").unwrap();
            assert_eq!(alias.shape().unwrap(), orig.shape().unwrap(), "{case}");

            drop(h5);
            std::fs::remove_file(&path).ok();
            std::fs::remove_file(&layout).ok();
        }
    }

    /// A writer with one frame written whose close fails partway; and the
    /// layout's path. A detector extent of the wrong rank stands in for an
    /// ENOSPC failure: it fails the `set_extent` of
    /// `finalize_standard_datasets`, a step the close runs before it releases
    /// the handle.
    fn writer_whose_close_fails(path: &Path) -> (Hdf5Writer, PathBuf) {
        let layout = std::env::temp_dir().join(format!(
            "adcore_layout_broken_hardlink_{}.xml",
            std::process::id()
        ));
        std::fs::write(
            &layout,
            r#"<hdf5_layout>
              <group name="entry">
                <group name="data">
                  <dataset name="data" source="detector" det_default="true"/>
                </group>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();

        let mut writer = Hdf5Writer::new();
        writer.set_layout_filename(layout.to_str().unwrap());
        let arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt16,
        );
        writer
            .open_file(path, NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        let Some(Hdf5Handle::Standard { detectors, .. }) = writer.handle.as_mut() else {
            unreachable!("a standard file is open");
        };
        for det in &mut detectors.datasets {
            det.extent.push(1);
        }
        (writer, layout)
    }

    const GAIN_LAYOUT: &str = r#"<?xml version="1.0"?><hdf5_layout>
      <group name="entry">
        <attribute name="GainAtOpen" source="ndattribute" ndattribute="Gain" when="OnFileOpen"/>
        <group name="data">
          <dataset name="data" source="detector" det_default="true"/>
          <hardlink name="alias" target="/entry/data/data"/>
        </group>
        <group name="NDAttributes" ndattr_default="true"/>
      </group>
    </hdf5_layout>"#;

    fn gain_frame(data: Vec<u16>) -> NDArray {
        let mut arr = NDArray::with_data(
            vec![NDDimension::new(64), NDDimension::new(64)],
            NDDataBuffer::from_vec::<u16>(data),
        );
        arr.attributes.add(NDAttribute::new_static(
            "Gain",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(7),
        ));
        arr
    }

    /// C writes the OnFileOpen element attributes at the open
    /// (NDFileHDF5.cpp:303), so a close that fails keeps them.
    #[test]
    fn a_failed_close_keeps_the_on_file_open_element_attributes() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("gain.h5");
        let mut w = Hdf5Writer::new();
        w.set_num_capture(0);
        w.set_store_attributes(true);
        w.set_layout_filename(GAIN_LAYOUT);
        let frame = gain_frame(vec![5; 64 * 64]);
        w.open_file(
            &path,
            NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
            &frame,
        )
        .unwrap();
        w.write_file(&Arc::new(frame)).unwrap();
        let Some(Hdf5Handle::Standard { detectors, .. }) = w.handle.as_mut() else {
            unreachable!("a standard file is open");
        };
        for det in &mut detectors.datasets {
            det.extent.push(1);
        }
        assert!(w.close_file().is_err());
        let h5 = H5File::open(&path).unwrap();
        let entry = h5.root_group().group("entry").unwrap();
        assert_eq!(
            entry
                .attr("GainAtOpen")
                .unwrap()
                .read_numeric::<i32>()
                .unwrap(),
            7
        );
    }

    /// end_file and finalize_standard_datasets run every step whatever an
    /// earlier one returned: a close whose detector extent fails, and one
    /// whose partial band fails, still end the file with its hardlink,
    /// attribute and performance datasets, and return the failure.
    #[test]
    fn a_close_runs_every_step_after_a_failed_one() {
        for band_fails in [false, true] {
            let what = if band_fails { "band" } else { "extent" };
            let dir = tempfile::tempdir().unwrap();
            let path = dir.path().join("steps.h5");
            let mut w = Hdf5Writer::new();
            w.set_store_attributes(true);
            w.set_store_performance(true);
            w.set_layout_filename(GAIN_LAYOUT);
            let frames = if band_fails {
                // A fixed frame axis of 4 in bands of 2: the third frame is
                // pending at the close.
                w.set_num_capture(4);
                w.set_n_frames_chunks(2);
                3
            } else {
                w.set_num_capture(0);
                2
            };
            let frame = || gain_frame(vec![5; 64 * 64]);
            w.open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &frame(),
            )
            .unwrap();
            for _ in 0..frames {
                w.write_file(&Arc::new(frame())).unwrap();
            }
            let Some(Hdf5Handle::Standard { detectors, .. }) = w.handle.as_mut() else {
                unreachable!("a standard file is open");
            };
            for det in &mut detectors.datasets {
                if band_fails {
                    // The pending band's place falls past the fixed axis.
                    det.frame_count = 99;
                } else {
                    det.extent.push(1);
                }
            }
            assert!(w.close_file().is_err(), "{what}");
            let h5 = H5File::open(&path).unwrap();
            let shape = |name: &str| {
                h5.dataset(name)
                    .and_then(|d| d.shape())
                    .map_err(|e| e.to_string())
            };
            assert!(
                h5.dataset("entry/data/alias").is_ok(),
                "{what}: the hardlink"
            );
            assert_eq!(
                shape("entry/NDAttributes/NDArrayUniqueId"),
                Ok(vec![frames]),
                "{what}"
            );
            assert_eq!(
                shape("entry/NDAttributes/timestamp"),
                Ok(vec![frames, 5]),
                "{what}"
            );
            if band_fails {
                assert_eq!(
                    shape("entry/data/data"),
                    Ok(vec![3, 64, 64]),
                    "the extent after the failed band"
                );
            }
        }
    }

    /// C writes the open's element attributes before it makes the
    /// performance dataset (NDFileHDF5.cpp:303, :314), so one the layout puts
    /// on `performance/timestamp` is never written.
    #[test]
    fn the_open_element_attributes_never_reach_the_performance_dataset() {
        let layout = r#"<?xml version="1.0"?><hdf5_layout>
          <group name="entry">
            <attribute name="GainAtOpen" source="ndattribute" ndattribute="Gain" when="OnFileOpen"/>
            <dataset name="data" source="detector" det_default="true"/>
            <group name="performance">
              <dataset name="timestamp">
                <attribute name="GainAtOpen" source="ndattribute" ndattribute="Gain" when="OnFileOpen"/>
              </dataset>
            </group>
            <group name="NDAttributes" ndattr_default="true"/>
          </group>
        </hdf5_layout>"#;
        let dir = tempfile::tempdir().unwrap();
        for swmr in [false, true] {
            let path = dir.path().join(format!("perf_{swmr}.h5"));
            let mut w = Hdf5Writer::new();
            w.set_num_capture(0);
            w.set_swmr_mode(swmr);
            w.set_store_attributes(true);
            w.set_store_performance(true);
            w.set_layout_filename(layout);
            let frame = gain_frame(vec![5; 64 * 64]);
            w.open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &frame,
            )
            .unwrap();
            w.write_file(&Arc::new(frame)).unwrap();
            w.close_file().unwrap();
            let h5 = H5File::open(&path).unwrap();
            let timestamp = h5.dataset("entry/performance/timestamp").unwrap();
            assert_eq!(
                timestamp.attr_names().unwrap(),
                Vec::<String>::new(),
                "swmr={swmr}"
            );
            let entry = h5.root_group().group("entry").unwrap();
            assert_eq!(entry.attr_names().unwrap(), ["GainAtOpen"], "swmr={swmr}");
        }
    }

    /// A frame band whose chunk write fails is lost: the abort writes it no
    /// more, and ends the file with every step after it, so the frames
    /// written before, the attribute datasets, the hardlinks and the open's
    /// timestamp dataset, unwritten as C leaves it, are all in the closed
    /// file (NDFileHDF5.cpp:1519-1556). From the second band on, a write of
    /// a band's size fails, as a full disk fails it.
    #[cfg(all(target_os = "linux", target_arch = "x86_64"))]
    #[test]
    fn an_abort_after_a_failed_band_write_ends_the_file() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("band.h5");
        let mut w = Hdf5Writer::new();
        w.set_num_capture(0);
        w.set_store_attributes(true);
        w.set_store_performance(true);
        w.set_layout_filename(GAIN_LAYOUT);
        w.set_n_frames_chunks(3);
        let flat = || gain_frame(vec![5; 64 * 64]);
        let multi = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
        w.open_file(&path, multi, &flat()).unwrap();
        for _ in 0..3 {
            w.write_file(&Arc::new(flat())).unwrap();
        }
        fail_writes_of(3 * 64 * 64 * 2);
        let mut aborted = None;
        for _ in 0..3 {
            if let Err(e) = w.write_file(&Arc::new(flat())) {
                aborted = Some(e);
                break;
            }
        }
        let aborted = aborted.expect("the second band fails");
        assert!(aborted.is_aborted());
        assert_eq!(
            aborted.lines(),
            ["NDFileHDF5::writeFile ERROR: could not write to dataset. Aborting\n"],
            "the lost band is not written again, so the file closes cleanly"
        );
        assert!(w.handle.is_none());
        let h5 = H5File::open(&path).unwrap();
        let read = |path: &str| h5.dataset(path).ok();
        let kept = [
            (
                "the frames written before",
                read("entry/data/data")
                    .and_then(|d| d.read_raw::<u16>().ok())
                    .is_some_and(|v| {
                        v.len() >= 3 * 64 * 64 && v[..3 * 64 * 64] == [5; 3 * 64 * 64]
                    }),
            ),
            ("the hardlink", read("entry/data/alias").is_some()),
            (
                "the attribute datasets",
                read("entry/NDAttributes/NDArrayUniqueId")
                    .and_then(|d| d.shape().ok())
                    .is_some_and(|s| s[0] >= 3),
            ),
            (
                "the unwritten timestamp",
                read("entry/NDAttributes/timestamp")
                    .and_then(|d| d.read_raw::<f64>().ok())
                    .is_some_and(|v| v == [0.0; 5]),
            ),
            (
                "the open's element attribute",
                h5.root_group()
                    .group("entry")
                    .and_then(|g| g.attr("GainAtOpen"))
                    .and_then(|a| a.read_numeric::<i32>())
                    .is_ok_and(|v| v == 7),
            ),
        ];
        let lost: Vec<_> = kept.iter().filter(|(_, k)| !k).map(|(n, _)| n).collect();
        assert!(lost.is_empty(), "lost {lost:?}");
    }

    /// D2: a close whose finalisation fails partway must still release the H5
    /// file id and its dataset ids, and finalize the file it releases.
    #[test]
    fn close_file_releases_the_handle_when_finalisation_fails() {
        let path = temp_path("hdf5_close_fail_releases_handle");
        let (mut writer, layout) = writer_whose_close_fails(&path);

        assert!(writer.close_file().is_err(), "the close must fail");
        assert!(
            writer.handle.is_none(),
            "a failed close must still release the H5 file id and its dataset ids"
        );
        assert!(writer.current_path.is_none());
        let h5 = H5File::open(&path).expect("the released file is finalized");
        assert_eq!(
            h5.dataset("entry/data/data").unwrap().shape().unwrap(),
            vec![1, 4, 4]
        );
        drop(h5);
        // The writer is reusable: a second close is a no-op rather than another
        // run at the same failing finalisation.
        writer.close_file().unwrap();

        std::fs::remove_file(&path).ok();
        std::fs::remove_file(&layout).ok();
    }

    /// Makes every pwrite of `len` bytes fail with ENOSPC on this thread and
    /// any it starts.
    #[cfg(all(target_os = "linux", target_arch = "x86_64"))]
    fn fail_writes_of(len: u32) {
        own_process::assert_alone("a write fault");
        const LD_W_ABS: u16 = 0x20;
        const JEQ_K: u16 = 0x15;
        const RET_K: u16 = 0x06;
        const AUDIT_ARCH_X86_64: u32 = 0xc000_003e;
        let op = |code, jt, jf, k| libc::sock_filter { code, jt, jf, k };
        let prog = [
            op(LD_W_ABS, 0, 0, 4), // seccomp_data.arch
            op(JEQ_K, 0, 7, AUDIT_ARCH_X86_64),
            op(LD_W_ABS, 0, 0, 0), // .nr
            op(JEQ_K, 0, 5, libc::SYS_pwrite64 as u32),
            op(LD_W_ABS, 0, 0, 36), // .args[2], high word
            op(JEQ_K, 0, 3, 0),
            op(LD_W_ABS, 0, 0, 32), // .args[2], low word
            op(JEQ_K, 0, 1, len),
            op(RET_K, 0, 0, libc::SECCOMP_RET_ERRNO | libc::ENOSPC as u32),
            op(RET_K, 0, 0, libc::SECCOMP_RET_ALLOW),
        ];
        let fprog = libc::sock_fprog {
            len: prog.len() as u16,
            filter: prog.as_ptr() as *mut _,
        };
        // SAFETY: `fprog` points at `prog`, live across both calls.
        unsafe {
            assert_eq!(libc::prctl(libc::PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0), 0);
            assert_eq!(
                libc::prctl(libc::PR_SET_SECCOMP, libc::SECCOMP_MODE_FILTER, &fprog),
                0
            );
        }
    }

    /// Makes fsync and fdatasync fail with EIO on this thread and any it
    /// starts.
    #[cfg(all(target_os = "linux", target_arch = "x86_64"))]
    fn fail_every_sync() {
        const LD_W_ABS: u16 = 0x20;
        const JEQ_K: u16 = 0x15;
        const RET_K: u16 = 0x06;
        const AUDIT_ARCH_X86_64: u32 = 0xc000_003e;
        let op = |code, jt, jf, k| libc::sock_filter { code, jt, jf, k };
        let prog = [
            op(LD_W_ABS, 0, 0, 4), // seccomp_data.arch
            op(JEQ_K, 0, 4, AUDIT_ARCH_X86_64),
            op(LD_W_ABS, 0, 0, 0), // .nr
            op(JEQ_K, 1, 0, libc::SYS_fsync as u32),
            op(JEQ_K, 0, 1, libc::SYS_fdatasync as u32),
            op(RET_K, 0, 0, libc::SECCOMP_RET_ERRNO | libc::EIO as u32),
            op(RET_K, 0, 0, libc::SECCOMP_RET_ALLOW),
        ];
        let fprog = libc::sock_fprog {
            len: prog.len() as u16,
            filter: prog.as_ptr() as *mut _,
        };
        // SAFETY: `fprog` points at `prog`, live across both calls.
        unsafe {
            assert_eq!(libc::prctl(libc::PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0), 0);
            assert_eq!(
                libc::prctl(libc::PR_SET_SECCOMP, libc::SECCOMP_MODE_FILTER, &fprog),
                0
            );
        }
    }

    /// The file a failed close releases is finalized by the same rule as a
    /// closed one: with every sync failing, only the release
    /// `AD_HDF5_FSYNC_ON_CLOSE` opted into reports the failed sync, and the
    /// default's file is complete.
    #[cfg(all(target_os = "linux", target_arch = "x86_64"))]
    #[test]
    fn a_failed_close_syncs_only_when_opted_in() {
        for opt_in in [None, Some("1")] {
            if own_process::rerun_with_env(&[("AD_HDF5_FSYNC_ON_CLOSE", opt_in)]) {
                continue;
            }
            let path = temp_path("hdf5_failed_close_sync");
            let (mut writer, layout) = writer_whose_close_fails(&path);
            let synced = writer.fsync_on_close;
            fail_every_sync();
            let stderr = own_process::FdCapture::new(2);
            assert!(writer.close_file().is_err());
            let printed = stderr.finish();
            assert_eq!(printed.contains("os error 5"), synced, "{printed}");
            if !synced {
                H5File::open(&path).expect("the released file is finalized");
            }
            std::fs::remove_file(&path).ok();
            std::fs::remove_file(&layout).ok();
            return;
        }
    }

    #[test]
    fn test_swmr_layout_hardlink_is_materialised() {
        // A `<hardlink>` declared in the layout XML must also be materialised
        // for SWMR-mode files. C ADCore `NDFileHDF5.cpp:319`-`325` calls
        // `createHardLinks` before `startSWMR()`, so the link is committed by
        // `start_swmr()` and visible to SWMR readers for the whole streaming
        // window. The rust-hdf5 0.2.17 `SwmrFileWriter::create_hard_link` API
        // is called from `open_swmr` before `start_swmr()` — no close-path
        // re-open pass.
        //
        // SWMR mode now places the image dataset at the layout's nested
        // `det_default` path (`/entry/data/data`), exactly like standard mode;
        // the layout hardlink targets that nested path.
        let dir = std::env::temp_dir();
        let layout = dir.join(format!(
            "adcore_swmr_layout_hardlink_{}.xml",
            std::process::id()
        ));
        std::fs::write(
            &layout,
            r#"<hdf5_layout>
              <group name="entry">
                <group name="data">
                  <dataset name="data" source="detector" det_default="true"/>
                  <hardlink name="data_alias" target="/entry/data/data"/>
                </group>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();

        let path = temp_path("hdf5_swmr_layout_hardlink");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(true);
        writer.set_num_capture(0);
        writer.set_layout_filename(layout.to_str().unwrap());

        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = i as u16;
            }
        }
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            )
            .unwrap();
        assert!(
            writer.is_swmr_active(),
            "writer must be in SWMR mode for this test"
        );
        writer.write_file(&Arc::new(arr.clone())).unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let names = h5.dataset_names().unwrap();
        // The primary SWMR dataset at its nested layout path.
        assert!(
            names.contains(&"entry/data/data".to_string()),
            "SWMR image dataset must exist at the nested layout path; got {:?}",
            names
        );
        // The hard link materialised under the layout group.
        let group = h5.root_group().group("entry/data").unwrap();
        assert_eq!(
            group.link_class("data_alias").unwrap(),
            rust_hdf5::LinkClass::Hard,
            "SWMR layout <hardlink> must be materialised as a hard link"
        );
        // The link shares the target object: same shape, readable as a dataset.
        let alias = h5.dataset("entry/data/data_alias").unwrap();
        let orig = h5.dataset("entry/data/data").unwrap();
        assert_eq!(alias.shape().unwrap(), orig.shape().unwrap());
        assert_eq!(orig.shape().unwrap(), vec![2, 4, 4]);

        drop(h5);
        std::fs::remove_file(&path).ok();
        std::fs::remove_file(&layout).ok();
    }

    #[test]
    fn test_swmr_layout_nested_dataset_placement() {
        // SWMR mode must place the image dataset at the layout's nested
        // `det_default` path — mirroring C `NDFileHDF5` createTree
        // (`NDFileHDF5.cpp:638`) which builds the group tree and creates the
        // detector dataset inside it. The nested dataset, the layout
        // `<hardlink>`, and a constant dataset attribute must all be visible
        // to a `SwmrFileReader` reading the file back.
        let dir = std::env::temp_dir();
        let layout = dir.join(format!(
            "adcore_swmr_layout_nested_{}.xml",
            std::process::id()
        ));
        std::fs::write(
            &layout,
            r#"<hdf5_layout>
              <group name="entry">
                <group name="instrument">
                  <group name="detector">
                    <dataset name="data" source="detector" det_default="true">
                      <attribute name="signal" source="constant" value="1" type="int"/>
                    </dataset>
                    <hardlink name="data_alias" target="/entry/instrument/detector/data"/>
                  </group>
                </group>
                <group name="empty_placeholder"/>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();

        let path = temp_path("hdf5_swmr_layout_nested");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(true);
        writer.set_num_capture(0);
        writer.set_layout_filename(layout.to_str().unwrap());

        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = (i * 3) as u16;
            }
        }
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            )
            .unwrap();
        assert!(
            writer.is_swmr_active(),
            "writer must be in SWMR mode for this test"
        );
        writer.write_file(&Arc::new(arr.clone())).unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        // Read back via the SWMR reader — these are the exact paths a live
        // reader attaching during the streaming window would resolve.
        let mut reader = rust_hdf5::swmr::SwmrFileReader::open(&path).unwrap();
        let names = reader.dataset_names().unwrap();
        // Image dataset at the nested layout path, NOT flat `data`.
        assert!(
            names.contains(&"entry/instrument/detector/data".to_string()),
            "SWMR image dataset must live at the nested layout path; got {:?}",
            names
        );
        assert!(
            !names.contains(&"data".to_string()),
            "SWMR image dataset must NOT remain at the flat root; got {:?}",
            names
        );
        // The empty placeholder group exists.
        assert!(
            reader.has_group("entry/empty_placeholder").unwrap(),
            "empty layout group must be materialised; groups {:?}",
            reader.group_paths().unwrap()
        );
        // The layout `<hardlink>` resolves to the nested dataset.
        let detector = H5File::open(&path)
            .unwrap()
            .root_group()
            .group("entry/instrument/detector")
            .unwrap();
        assert_eq!(
            detector.link_class("data_alias").unwrap(),
            rust_hdf5::LinkClass::Hard,
            "SWMR layout <hardlink> must be a hard link"
        );
        let nested = reader
            .dataset_shape("entry/instrument/detector/data")
            .unwrap();
        let alias = reader
            .dataset_shape("entry/instrument/detector/data_alias")
            .unwrap();
        assert_eq!(nested, vec![2, 4, 4]);
        assert_eq!(alias, nested, "hardlink alias must share the target shape");
        // The data round-trips through both names.
        let via_nested: Vec<u16> = reader
            .read_dataset("entry/instrument/detector/data")
            .unwrap();
        let via_alias: Vec<u16> = reader
            .read_dataset("entry/instrument/detector/data_alias")
            .unwrap();
        assert_eq!(via_nested, via_alias);
        assert_eq!(via_nested.len(), 2 * 4 * 4);
        // The constant layout dataset attribute and the C-parity NDArray default
        // attributes (writeDefaultDatasetAttributes, NDFileHDF5.cpp:3695-3719) all
        // materialised before start_swmr().
        let attr_names = reader
            .dataset_attr_names("entry/instrument/detector/data")
            .unwrap();
        for expected in [
            "signal",
            "NDArrayNumDims",
            "NDArrayDimOffset",
            "NDArrayDimBinning",
            "NDArrayDimReverse",
        ] {
            assert!(
                attr_names.iter().any(|n| n == expected),
                "streaming dataset must carry the {expected} attribute; got {attr_names:?}",
            );
        }

        drop(reader);
        std::fs::remove_file(&path).ok();
        std::fs::remove_file(&layout).ok();
    }

    #[test]
    fn test_default_layout_parses_and_resolves_nexus_paths() {
        // Guards DEFAULT_LAYOUT_XML + the `default_layout()` expect(): the
        // built-in layout must parse and resolve C's NeXus placements
        // (NDFileHDF5LayoutXML.cpp:43-70).
        let layout = Hdf5Writer::default_layout();
        assert_eq!(
            layout.detector_dataset_path().as_deref(),
            Some("/entry/instrument/detector/data")
        );
        assert_eq!(
            layout.ndattr_default_group().as_deref(),
            Some("/entry/instrument/NDAttributes")
        );
        assert_eq!(
            layout.dataset_group_path("timestamp").as_deref(),
            Some("/entry/instrument/performance")
        );
    }

    #[test]
    fn test_no_layout_uses_default_nexus_layout() {
        // With no layout file the writer loads C's built-in DEFAULT_LAYOUT
        // (NDFileHDF5LayoutXML.cpp:43-70): the detector image lands at
        // /entry/instrument/detector/data inside the NeXus tree, with an
        // /entry/data/data hardlink to it — not a flat-root `data`.
        let path = temp_path("hdf5_default_layout");
        let mut writer = Hdf5Writer::new();
        let arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        // Detector dataset at the NeXus path, not flat root.
        let det = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(det.shape().unwrap(), vec![4, 4]);
        assert!(
            !h5.dataset_names().unwrap().contains(&"data".to_string()),
            "must not write a flat-root `data`; got {:?}",
            h5.dataset_names().unwrap()
        );
        // The NXdata hardlink /entry/data/data resolves to the same image.
        let linked = h5.dataset("entry/data/data").unwrap();
        assert_eq!(linked.shape().unwrap(), vec![4, 4]);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_default_layout_group_nx_class_attributes() {
        // C attaches NX_class markers to the default-layout NeXus groups via
        // writeHdfAttributes (NDFileHDF5.cpp:693-695): NXentry/NXinstrument/
        // NXdetector/NXcollection/NXdata.
        let path = temp_path("hdf5_nxclass");
        let mut writer = Hdf5Writer::new();
        let arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let nx = |g: &str| {
            let mut grp = h5.root_group();
            for seg in g.split('/') {
                grp = grp.group(seg).unwrap();
            }
            grp.attr_string("NX_class").unwrap()
        };
        assert_eq!(nx("entry"), "NXentry");
        assert_eq!(nx("entry/instrument"), "NXinstrument");
        assert_eq!(nx("entry/instrument/detector"), "NXdetector");
        assert_eq!(nx("entry/instrument/NDAttributes"), "NXcollection");
        assert_eq!(nx("entry/instrument/detector/NDAttributes"), "NXcollection");
        assert_eq!(nx("entry/data"), "NXdata");
        std::fs::remove_file(&path).ok();
    }

    /// Each `openFile` creates a new file (NDFileHDF5.cpp:271), so the
    /// attribute names created in the last file do not carry over.
    fn assert_second_file_gets_every_attribute(swmr: bool) {
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(swmr);
        let arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        let mut names = Vec::new();
        for n in 0..2 {
            let path = temp_path(&format!("hdf5_two_files_{swmr}_{n}"));
            writer
                .open_file(
                    &path,
                    NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                    &arr,
                )
                .unwrap();
            writer.write_file(&Arc::new(arr.clone())).unwrap();
            writer.close_file().unwrap();
            let h5 = H5File::open(&path).unwrap();
            let group = |g: &str| {
                let mut grp = h5.root_group();
                for seg in g.split('/') {
                    grp = grp.group(seg).unwrap();
                }
                grp.attr_names().unwrap()
            };
            names.push([
                group("entry"),
                group("entry/instrument/NDAttributes"),
                group("entry/data"),
                h5.dataset("entry/instrument/detector/data")
                    .unwrap()
                    .attr_names()
                    .unwrap(),
            ]);
            std::fs::remove_file(&path).ok();
        }
        assert!(names[0].iter().all(|n| !n.is_empty()), "{swmr}");
        assert_eq!(names[1], names[0], "{swmr}");
    }

    #[test]
    fn a_second_file_gets_every_attribute() {
        assert_second_file_gets_every_attribute(false);
    }

    #[test]
    fn a_second_swmr_file_gets_every_attribute() {
        assert_second_file_gets_every_attribute(true);
    }

    #[test]
    fn test_swmr_default_layout_group_nx_class_attributes() {
        // The SWMR path materialises the same NX_class group markers
        // (build_swmr_layout_groups → write_group_constant_attrs).
        let path = temp_path("hdf5_swmr_nxclass");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(true);
        let arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::Float32,
        );
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            )
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let nx = |g: &str| {
            let mut grp = h5.root_group();
            for seg in g.split('/') {
                grp = grp.group(seg).unwrap();
            }
            grp.attr_string("NX_class").unwrap()
        };
        assert_eq!(nx("entry"), "NXentry");
        assert_eq!(nx("entry/instrument/detector"), "NXdetector");
        assert_eq!(nx("entry/data"), "NXdata");
        std::fs::remove_file(&path).ok();
    }

    /// writeH5attrInt32 / writeH5attrFloat64 (NDFileHDF5.cpp:1117-1285) store a
    /// layout constant as NATIVE_INT32 / NATIVE_DOUBLE, read as a comma list.
    fn assert_layout_constants_typed_as_c(swmr: bool) {
        let dir = std::env::temp_dir();
        let layout = dir.join(format!(
            "adcore_layout_consts_{}_{swmr}.xml",
            std::process::id()
        ));
        std::fs::write(
            &layout,
            r#"<hdf5_layout>
              <group name="entry">
                <attribute name="gi3" source="constant" value="1,2, 3" type="int"/>
                <attribute name="gf2" source="constant" value="1.5,-2e1" type="float"/>
                <dataset name="data" source="detector" det_default="true">
                  <attribute name="i1" source="constant" value="7" type="int"/>
                  <attribute name="i3" source="constant" value="1,2, 3" type="int"/>
                  <attribute name="f1" source="constant" value="2.5" type="float"/>
                  <attribute name="f2" source="constant" value="1.5,-2e1" type="float"/>
                </dataset>
                <group name="NDAttributes" ndattr_default="true"/>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();
        let path = temp_path("hdf5_layout_consts");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(swmr);
        writer.set_layout_filename(layout.to_str().unwrap());
        let arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            )
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/data").unwrap();
        let int = |name: &str| {
            let a = ds.attr(name).unwrap();
            (a.datatype().unwrap(), a.read_numeric_as::<i64>().unwrap())
        };
        let float = |name: &str| {
            let a = ds.attr(name).unwrap();
            (a.datatype().unwrap(), a.read_numeric_as::<f64>().unwrap())
        };
        let (i32t, f64t) = (
            <i32 as rust_hdf5::types::H5Type>::hdf5_type(),
            <f64 as rust_hdf5::types::H5Type>::hdf5_type(),
        );
        assert_eq!(int("i1"), (i32t.clone(), vec![7]), "swmr={swmr}");
        assert_eq!(int("i3"), (i32t, vec![1, 2, 3]), "swmr={swmr}");
        assert_eq!(float("f1"), (f64t.clone(), vec![2.5]), "swmr={swmr}");
        assert_eq!(float("f2"), (f64t, vec![1.5, -20.0]), "swmr={swmr}");
        // rust-hdf5 reads no numeric group attribute; h5py has the values.
        let entry = h5.root_group().group("entry").unwrap();
        let names = entry.attr_names().unwrap();
        for name in ["gi3", "gf2"] {
            assert!(names.iter().any(|n| n == name), "swmr={swmr} {name}");
        }
        std::fs::remove_file(&path).ok();
        std::fs::remove_file(&layout).ok();
    }

    #[test]
    fn layout_constants_read_as_cpp_stream_extraction() {
        let ints = |s: &str| stream_numbers(s, read_int);
        let doubles = |s: &str| stream_numbers(s, read_double);
        assert_eq!(ints("1,2, 3"), [1, 2, 3]);
        assert_eq!(ints(" 1 2\t3"), [1, 2, 3]);
        assert_eq!(ints("1 ,2"), [1]);
        assert_eq!(ints("5 V"), [5]);
        assert_eq!(ints("1.5"), [1]);
        assert_eq!(ints("+4,-4"), [4, -4]);
        assert_eq!(ints("2147483648"), Vec::<i32>::new());
        assert_eq!(ints(""), Vec::<i32>::new());
        assert_eq!(ints("-"), Vec::<i32>::new());
        assert_eq!(doubles(".5,-2e1,1.e2,3."), [0.5, -20.0, 100.0, 3.0]);
        assert_eq!(doubles("1e"), Vec::<f64>::new());
        assert_eq!(doubles("1e999"), Vec::<f64>::new());
        assert_eq!(doubles("."), Vec::<f64>::new());
        assert_eq!(doubles("2,x"), [2.0]);
    }

    #[test]
    fn layout_constant_attributes_are_int32_and_double_lists() {
        assert_layout_constants_typed_as_c(false);
    }

    #[test]
    fn swmr_layout_constant_attributes_are_int32_and_double_lists() {
        assert_layout_constants_typed_as_c(true);
    }

    /// Element::add_attribute keeps an element's first `<attribute>` of a name,
    /// and writeDefaultDatasetAttributes adds the NDArray geometry through it
    /// after the layout's own (NDFileHDF5Layout.cpp:251-259,
    /// NDFileHDF5.cpp:3740-3750): the C oracle file holds `first`, `sig=1`,
    /// the layout's NDArrayNumDims and the NDAttribute under NDArrayDimOffset.
    #[test]
    fn a_layout_element_keeps_its_first_attribute_of_a_name() {
        for swmr in [false, true] {
            let path = temp_path("hdf5_first_attr");
            let mut writer = Hdf5Writer::new();
            writer.set_swmr_mode(swmr);
            writer.set_layout_filename(
                r#"<?xml version="1.0"?><hdf5_layout><group name="entry">
                  <attribute name="dup" source="constant" value="first" type="string"/>
                  <attribute name="dup" source="constant" value="2" type="int"/>
                  <dataset name="data" source="detector" det_default="true">
                    <attribute name="sig" source="constant" value="1" type="int"/>
                    <attribute name="sig" source="constant" value="second" type="string"/>
                    <attribute name="NDArrayNumDims" source="constant" value="9" type="int"/>
                    <attribute name="NDArrayDimOffset" source="ndattribute" ndattribute="AcqT" when="OnFileOpen"/>
                  </dataset>
                  <group name="NDAttributes" ndattr_default="true"/>
                </group></hdf5_layout>"#,
            );
            let mut arr = NDArray::new(
                vec![NDDimension::new(4), NDDimension::new(4)],
                NDDataType::UInt8,
            );
            arr.attributes.add(NDAttribute::new_static(
                "AcqT",
                "",
                NDAttrSource::Driver,
                NDAttrValue::Float64(0.25),
            ));
            writer
                .open_file(&path, NDFileOpenMode::WRITE, &arr)
                .unwrap();
            writer.write_file(&Arc::new(arr)).unwrap();
            writer.close_file().unwrap();

            let h5 = H5File::open(&path).unwrap();
            let entry = h5.root_group().group("entry").unwrap();
            assert_eq!(entry.attr_string("dup").unwrap(), "first", "swmr={swmr}");
            let ds = h5.dataset("entry/data").unwrap();
            let int = |name: &str| ds.attr(name).unwrap().read_numeric_as::<i64>().unwrap();
            assert_eq!(int("sig"), [1], "swmr={swmr}");
            assert_eq!(int("NDArrayNumDims"), [9], "swmr={swmr}");
            let offset = ds.attr("NDArrayDimOffset").unwrap();
            assert_eq!(
                offset.read_numeric_as::<f64>().unwrap(),
                [0.25],
                "swmr={swmr}"
            );
            std::fs::remove_file(&path).ok();
        }
    }

    /// Write a file through a layout holding `<dataset source="constant">`
    /// nodes in `entry`, returning its path.
    fn write_with_constant_datasets(swmr: bool) -> PathBuf {
        let layout = std::env::temp_dir().join(format!(
            "adcore_layout_const_dsets_{}_{swmr}.xml",
            std::process::id()
        ));
        std::fs::write(
            &layout,
            r#"<hdf5_layout>
              <group name="entry">
                <dataset name="data" source="detector" det_default="true"/>
                <dataset name="name" source="constant" value="MyBeamline" type="string"/>
                <dataset name="untyped" source="constant" value="dropped"/>
                <dataset name="empty" source="constant" value="" type="int"/>
                <dataset name="i1" source="constant" value="7" type="int"/>
                <dataset name="i3" source="constant" value="1,2,3" type="int"/>
                <dataset name="f1" source="constant" value="2.5" type="float"/>
                <dataset name="f2" source="constant" value="1.5,-2" type="float"/>
                <group name="NDAttributes" ndattr_default="true"/>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();
        let path = temp_path("hdf5_const_dsets");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(swmr);
        writer.set_layout_filename(layout.to_str().unwrap());
        let arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &arr,
            )
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();
        std::fs::remove_file(&layout).ok();
        path
    }

    /// writeH5dsetInt32 / writeH5dsetFloat64 (NDFileHDF5.cpp:857-1035): a
    /// contiguous int32 or double, scalar for one value and 1-D otherwise,
    /// so a value that reads no number is a 1-D dataset of length 0.
    fn assert_numeric_constant_datasets(h5: &H5File) {
        use rust_hdf5::StorageLayout;
        let check = |name: &str, dt: DatatypeMessage, shape: Vec<u64>| {
            let ds = h5.dataset(&format!("entry/{name}")).unwrap();
            assert_eq!(ds.datatype().unwrap(), dt, "{name}");
            assert_eq!(ds.shape().unwrap(), shape, "{name}");
            assert_eq!(
                ds.storage_layout().unwrap(),
                StorageLayout::Contiguous,
                "{name}"
            );
            ds
        };
        let i32t = <i32 as rust_hdf5::types::H5Type>::hdf5_type();
        let f64t = <f64 as rust_hdf5::types::H5Type>::hdf5_type();
        assert_eq!(
            check("i1", i32t.clone(), vec![]).read_raw::<i32>().unwrap(),
            [7]
        );
        assert_eq!(
            check("i3", i32t.clone(), vec![3])
                .read_raw::<i32>()
                .unwrap(),
            [1, 2, 3]
        );
        assert!(
            check("empty", i32t, vec![0])
                .read_raw::<i32>()
                .unwrap()
                .is_empty()
        );
        assert_eq!(
            check("f1", f64t.clone(), vec![]).read_raw::<f64>().unwrap(),
            [2.5]
        );
        assert_eq!(
            check("f2", f64t, vec![2]).read_raw::<f64>().unwrap(),
            [1.5, -2.0]
        );
    }

    /// writeH5dsetStr (NDFileHDF5.cpp:826-855): a 1-D length-1 C_S1 of
    /// `len + 1` NULLTERM bytes. A constant dataset without `type` keeps no
    /// value (NDFileHDF5LayoutXML.cpp:583-592), so it is the empty string.
    fn assert_layout_constant_datasets_are_written_as_c(swmr: bool) {
        let path = write_with_constant_datasets(swmr);
        let h5 = H5File::open(&path).unwrap();
        assert_numeric_constant_datasets(&h5);
        for (name, text) in [("name", "MyBeamline"), ("untyped", "")] {
            let ds = h5.dataset(&format!("entry/{name}")).unwrap();
            let mut bytes = text.as_bytes().to_vec();
            bytes.push(0);
            assert_eq!(
                ds.datatype().unwrap(),
                DatatypeMessage::FixedString {
                    size: bytes.len() as u32,
                    padding: 0,
                    charset: 0
                },
                "{name} swmr={swmr}"
            );
            assert_eq!(ds.shape().unwrap(), vec![1], "{name}");
            assert_eq!(ds.read_raw_bytes().unwrap(), bytes, "{name}");
        }
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn layout_constant_datasets_are_written_as_c() {
        assert_layout_constant_datasets_are_written_as_c(false);
    }

    #[test]
    fn swmr_layout_constant_datasets_are_written_as_c() {
        assert_layout_constant_datasets_are_written_as_c(true);
    }

    /// Write a frame through a layout with constant and ndattribute
    /// `<attribute>` nodes on groups and on the detector dataset.
    fn write_with_store_attr(swmr: bool, store: bool) -> PathBuf {
        let layout = std::env::temp_dir().join(format!(
            "adcore_layout_store_attr_{}_{swmr}_{store}.xml",
            std::process::id()
        ));
        std::fs::write(
            &layout,
            r#"<hdf5_layout>
              <group name="entry">
                <attribute name="NX_class" source="constant" value="NXentry" type="string"/>
                <attribute name="GainAtOpen" source="ndattribute" ndattribute="Gain" when="OnFileOpen"/>
                <dataset name="data" source="detector" det_default="true">
                  <attribute name="units" source="constant" value="counts" type="string"/>
                  <attribute name="GainAtOpen" source="ndattribute" ndattribute="Gain" when="OnFileOpen"/>
                </dataset>
                <group name="NDAttributes" ndattr_default="true">
                  <attribute name="NX_class" source="constant" value="NXcollection" type="string"/>
                </group>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();
        let path = temp_path("hdf5_store_attr");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(swmr);
        writer.set_store_attributes(store);
        writer.set_layout_filename(layout.to_str().unwrap());
        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        arr.attributes.add(NDAttribute::new_static(
            "Gain",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(10),
        ));
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();
        std::fs::remove_file(&layout).ok();
        path
    }

    /// createTree writes a group's `<attribute>` nodes only when StoreAttr is
    /// 1 (NDFileHDF5.cpp:690-696), and the ndattribute ones on any element
    /// are stored only then (:297-309, :1661-1664); a dataset's constant
    /// `<attribute>` is written either way (:686).
    fn assert_store_attr_gates_element_attrs(swmr: bool) {
        for store in [false, true] {
            let path = write_with_store_attr(swmr, store);
            let h5 = H5File::open(&path).unwrap();
            let sorted = |mut v: Vec<String>| {
                v.sort();
                v
            };
            let entry = h5.root_group().group("entry").unwrap();
            let ndattrs = entry.group("NDAttributes").unwrap();
            let data = h5.dataset("entry/data").unwrap();
            let data_attrs = data.attr_names().unwrap();
            assert!(data_attrs.contains(&"units".to_owned()), "{swmr} {store}");
            if store {
                assert_eq!(
                    sorted(entry.attr_names().unwrap()),
                    ["GainAtOpen", "NX_class"],
                    "{swmr}"
                );
                assert_eq!(
                    sorted(ndattrs.attr_names().unwrap()),
                    ["NX_class", "hostname"],
                    "{swmr}"
                );
                assert!(data_attrs.contains(&"GainAtOpen".to_owned()), "{swmr}");
            } else {
                assert!(entry.attr_names().unwrap().is_empty(), "{swmr}");
                assert!(ndattrs.attr_names().unwrap().is_empty(), "{swmr}");
                assert!(!data_attrs.contains(&"GainAtOpen".to_owned()), "{swmr}");
            }
            std::fs::remove_file(&path).ok();
        }
    }

    #[test]
    fn store_attr_gates_group_and_ndattribute_element_attrs() {
        assert_store_attr_gates_element_attrs(false);
    }

    #[test]
    fn swmr_store_attr_gates_group_and_ndattribute_element_attrs() {
        assert_store_attr_gates_element_attrs(true);
    }

    /// C's layout reader knows only `OnFileOpen` and `OnFileClose`; any other
    /// `when`, `OnFileWrite` included, is `OnFrame` (NDFileHDF5LayoutXML.cpp:
    /// 395-405), which storeOnOpenCloseAttribute writes at open.
    fn assert_on_file_write_element_attrs_are_on_frame(swmr: bool) {
        let layout = std::env::temp_dir().join(format!(
            "adcore_layout_on_file_write_{}_{swmr}.xml",
            std::process::id()
        ));
        std::fs::write(
            &layout,
            r#"<hdf5_layout>
              <group name="entry">
                <attribute name="AW" source="ndattribute" ndattribute="Gain" when="OnFileWrite"/>
                <dataset name="data" source="detector" det_default="true">
                  <attribute name="DW" source="ndattribute" ndattribute="Gain" when="OnFileWrite"/>
                </dataset>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();
        let path = temp_path("hdf5_on_file_write");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(swmr);
        writer.set_layout_filename(layout.to_str().unwrap());
        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        arr.attributes.add(NDAttribute::new_static(
            "Gain",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(10),
        ));
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();
        std::fs::remove_file(&layout).ok();

        let aw: Vec<Vec<u8>> = attr_messages(&path, "AW")
            .into_iter()
            .map(|m| m.data)
            .collect();
        assert_eq!(aw, [10i32.to_le_bytes()], "swmr={swmr}");
        let h5 = H5File::open(&path).unwrap();
        let data = h5.dataset("entry/data").unwrap();
        assert_eq!(numeric_attr::<i64>(&data, "DW"), [10], "swmr={swmr}");
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn on_file_write_element_attrs_are_on_frame() {
        assert_on_file_write_element_attrs_are_on_frame(false);
    }

    #[test]
    fn swmr_on_file_write_element_attrs_are_on_frame() {
        assert_on_file_write_element_attrs_are_on_frame(true);
    }

    /// Write a frame through a layout whose constant and NDAttribute datasets
    /// carry constant and ndattribute `<attribute>` nodes.
    fn write_with_dataset_element_attrs(swmr: bool) -> PathBuf {
        let layout = std::env::temp_dir().join(format!(
            "adcore_layout_dset_attrs_{}_{swmr}.xml",
            std::process::id()
        ));
        std::fs::write(
            &layout,
            r#"<hdf5_layout>
              <group name="entry">
                <dataset name="data" source="detector" det_default="true"/>
                <dataset name="name" source="constant" value="MyBeamline" type="string">
                  <attribute name="units" source="constant" value="mm" type="string"/>
                  <attribute name="ai" source="constant" value="3,4" type="int"/>
                  <attribute name="GainAtOpen" source="ndattribute" ndattribute="Gain" when="OnFileOpen"/>
                </dataset>
                <dataset name="i1" source="constant" value="7" type="int">
                  <attribute name="af" source="constant" value="0.5" type="float"/>
                  <attribute name="GainAtOpen" source="ndattribute" ndattribute="Gain" when="OnFileOpen"/>
                </dataset>
                <dataset name="gain" source="ndattribute" ndattribute="Gain">
                  <attribute name="units" source="constant" value="dB" type="string"/>
                  <attribute name="af" source="constant" value="0.5" type="float"/>
                  <attribute name="GainAtOpen" source="ndattribute" ndattribute="Gain" when="OnFileOpen"/>
                </dataset>
                <group name="NDAttributes" ndattr_default="true"/>
              </group>
            </hdf5_layout>"#,
        )
        .unwrap();
        let path = temp_path("hdf5_dset_attrs");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(swmr);
        writer.set_layout_filename(layout.to_str().unwrap());
        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        arr.attributes.add(NDAttribute::new_static(
            "Gain",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(10),
        ));
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        writer.write_file(&Arc::new(arr)).unwrap();
        writer.close_file().unwrap();
        std::fs::remove_file(&layout).ok();
        path
    }

    fn numeric_attr<T: rust_hdf5::dataset::ReadNumeric>(
        ds: &rust_hdf5::H5Dataset,
        name: &str,
    ) -> Vec<T> {
        ds.attr(name).unwrap().read_numeric_as::<T>().unwrap()
    }

    /// createTree writes a constant dataset's `<attribute>` nodes as it does
    /// any other dataset's (NDFileHDF5.cpp:686-687), and createAttributeDataset
    /// an NDAttribute dataset's (:2816).
    fn assert_layout_attributes_reach_constant_and_ndattribute_datasets(swmr: bool) {
        let path = write_with_dataset_element_attrs(swmr);
        let h5 = H5File::open(&path).unwrap();
        let name = h5.dataset("entry/name").unwrap();
        assert_eq!(name.attr("units").unwrap().read_string().unwrap(), "mm");
        assert_eq!(numeric_attr::<i64>(&name, "ai"), [3, 4]);
        assert_eq!(numeric_attr::<i64>(&name, "GainAtOpen"), [10]);
        let i1 = h5.dataset("entry/i1").unwrap();
        assert_eq!(numeric_attr::<f64>(&i1, "af"), [0.5]);
        assert_eq!(numeric_attr::<i64>(&i1, "GainAtOpen"), [10]);
        let gain = h5.dataset("entry/gain").unwrap();
        assert_eq!(gain.read_raw::<i32>().unwrap(), [10]);
        assert_eq!(gain.attr("units").unwrap().read_string().unwrap(), "dB");
        assert_eq!(numeric_attr::<f64>(&gain, "af"), [0.5]);
        assert_eq!(numeric_attr::<i64>(&gain, "GainAtOpen"), [10]);
        assert_eq!(
            gain.attr("NDAttrName").unwrap().read_string().unwrap(),
            "Gain"
        );
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn layout_attributes_reach_constant_and_ndattribute_datasets() {
        assert_layout_attributes_reach_constant_and_ndattribute_datasets(false);
    }

    #[test]
    fn swmr_layout_attributes_reach_constant_and_ndattribute_datasets() {
        assert_layout_attributes_reach_constant_and_ndattribute_datasets(true);
    }

    // ---- ADP-99: direct chunk write of pre-compressed NDArrays -----------

    /// An uncompressed UInt16 frame with a deterministic ramp, ready to feed a
    /// codec. `dims = [y, x]` (HDF5 fastest axis last).
    fn ramp_u16(y: usize, x: usize) -> NDArray {
        let data: Vec<u16> = (0..(y * x) as u16).collect();
        NDArray::with_data(
            vec![NDDimension::new(y), NDDimension::new(x)],
            NDDataBuffer::from_vec::<u16>(data),
        )
    }

    fn u16_pixels(arr: &NDArray) -> Vec<u16> {
        match arr.data().view() {
            NDDataView::U16(v) => v.to_vec(),
            _ => unreachable!("expected U16 buffer"),
        }
    }

    #[test]
    fn test_codec_chunk_bytes_lz4_prepends_hdf5_header() {
        // C NDFileHDF5Dataset::writeFile (NDFileHDF5Dataset.cpp:299-314): a raw
        // LZ4 block gets a 16-byte big-endian header — uncompressed size (u64),
        // block size = uncompressed size (u32), compressed size (u32) — then the
        // block bytes.
        let codec = Codec {
            name: CodecName::LZ4,
            level: 0,
            shuffle: 0,
            compressor: 0,
            original_data_type: NDDataType::UInt16,
        };
        let payload = [0xAAu8, 0xBB, 0xCC, 0xDD];
        let out = codec_chunk_bytes(&codec, 32, &payload);
        let mut expect = Vec::new();
        expect.extend_from_slice(&32u64.to_be_bytes()); // uncompressed size
        expect.extend_from_slice(&32u32.to_be_bytes()); // block size
        expect.extend_from_slice(&4u32.to_be_bytes()); // compressed size
        expect.extend_from_slice(&payload);
        assert_eq!(out, expect);
    }

    #[test]
    fn test_codec_chunk_bytes_verbatim_for_self_describing() {
        // BLOSC and JPEG emit self-describing streams, so the chunk is written
        // verbatim — no extra header. (LZ4 and BSLZ4 get a chunk header; see
        // test_direct_chunk_write_lz4_roundtrips / test_codec_chunk_bytes_bslz4_header.)
        for name in [CodecName::Blosc, CodecName::JPEG] {
            let codec = Codec {
                name,
                level: 0,
                shuffle: 0,
                compressor: 0,
                original_data_type: NDDataType::UInt8,
            };
            let payload = [1u8, 2, 3];
            assert_eq!(codec_chunk_bytes(&codec, 99, &payload), payload.to_vec());
        }
    }

    #[test]
    fn test_codecs_match() {
        let a = Codec {
            name: CodecName::LZ4,
            level: 0,
            shuffle: 0,
            compressor: 0,
            original_data_type: NDDataType::UInt8,
        };
        assert!(codecs_match(None, None));
        assert!(!codecs_match(Some(&a), None));
        assert!(!codecs_match(None, Some(&a)));
        assert!(codecs_match(Some(&a), Some(&a.clone())));
        let mut diff = a.clone();
        diff.compressor = 1;
        assert!(!codecs_match(Some(&a), Some(&diff)));
        let mut signed = a.clone();
        signed.original_data_type = NDDataType::Int8;
        assert!(codecs_match(Some(&a), Some(&signed)));
        let mut wide = a.clone();
        wide.original_data_type = NDDataType::UInt16;
        assert!(!codecs_match(Some(&a), Some(&wide)));
    }

    /// C `isFrameValid` holds a frame to the first frame's `getInfo`, which
    /// for a compressed frame is its original type's (NDPluginFile.cpp:
    /// 688-693): an uncompressed frame of that type follows a compressed
    /// one, and a compressed frame of a wider type is refused.
    #[test]
    fn a_compressed_frame_is_valid_by_its_original_type() {
        let frame = ramp_u16(16, 16);
        let mut base = ad_core_rs::plugin::file_base::NDPluginFileBase::new();
        base.register_init_frame(Some(&crate::codec::compress_lz4(&frame).unwrap()));
        assert_eq!(base.frame_valid(&frame), Ok(()));
        let wide = NDArray::new(
            vec![NDDimension::new(16), NDDimension::new(16)],
            NDDataType::UInt32,
        );
        assert_eq!(
            base.frame_valid(&crate::codec::compress_lz4(&wide).unwrap()),
            Err(vec![
                "NDPluginFile::isFrameValid: WARNING: Datatype bit-width has changed. \
                 Was: 2bytes now: 4bytes\n"
                    .to_owned()
            ])
        );
    }

    /// A compressed frame whose original type is not as wide as the dataset's
    /// is not stored as one of its chunks; one of the same width is, as C
    /// stores it.
    #[test]
    fn a_compressed_frame_of_another_width_is_not_direct_written() {
        let path = temp_path("hdf5_dcw_other_type");
        let first = Arc::new(crate::codec::compress_lz4(&ramp_u16(16, 16)).unwrap());
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &first,
            )
            .unwrap();
        writer.write_file(&first).unwrap();
        let compressed = |data_type| {
            let frame = NDArray::new(vec![NDDimension::new(16), NDDimension::new(16)], data_type);
            Arc::new(crate::codec::compress_lz4(&frame).unwrap())
        };
        writer.write_file(&compressed(NDDataType::Int16)).unwrap();
        let err = writer
            .write_file(&compressed(NDDataType::UInt32))
            .unwrap_err();
        assert!(err.is_aborted(), "{err:?}");
        assert_eq!(
            err.lines()[0],
            "NDFileHDF5Dataset::writeFile ERROR Unable to write pre-compressed data - \
             mismatched chunk definition\n"
        );
        std::fs::remove_file(&path).ok();
    }

    /// An override's -1 blosc params reach the filter as C's unsigned cds.
    #[test]
    fn blosc_cds_take_the_params_as_unsigned() {
        let mut s = Hdf5Settings::default();
        s.set_compression_type(COMPRESS_BLOSC);
        s.set_blosc_compress_level(-1);
        s.set_blosc_shuffle_type(-1);
        s.set_blosc_compressor(-1);
        let p = s.build_pipeline(&mono_frame(), &[4, 5], 2).unwrap();
        assert_eq!(p.filters[0].cd_values[4..], [u32::MAX; 3]);
    }

    /// C's zlib out of range: `H5Pset_deflate` fails, so the dataset has no
    /// filter while its codec is still zlib at that level (NDFileHDF5.cpp:
    /// 3378-3384).
    #[test]
    fn a_zlib_level_hdf5_refuses_sets_no_filter() {
        let mut s = Hdf5Settings::default();
        s.set_compression_type(COMPRESS_ZLIB);
        for level in [-1, 10] {
            s.set_z_compress_level(level);
            assert!(
                s.build_pipeline(&mono_frame(), &[4, 5], 2).is_none(),
                "{level}"
            );
            let c = s.dataset_codec(NDDataType::UInt16, &mono_frame()).unwrap();
            assert_eq!((c.name, c.level), (CodecName::Zlib, level));
        }
        for level in [0, 9] {
            s.set_z_compress_level(level);
            let p = s.build_pipeline(&mono_frame(), &[4, 5], 2).unwrap();
            assert_eq!(p.filters[0].cd_values, [level as u32], "{level}");
        }
    }

    /// A 2-D frame with no ColorMode, which C's JPEG takes as Mono.
    fn mono_frame() -> NDArray {
        NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(5)],
            NDDataType::UInt16,
        )
    }

    #[test]
    fn test_frame_codec_overrides_the_scheme() {
        // C configureCompression's override (NDFileHDF5.cpp:3316-3337), the
        // filter each scheme sets and the codec it records (:3352-3469).
        use rust_hdf5::format::messages::filter::FILTER_DEFLATE;
        let s = Hdf5Settings::default();
        let mk = |name| Codec {
            name,
            level: 5,
            shuffle: 1,
            compressor: 2,
            original_data_type: NDDataType::UInt16,
        };
        let over = |name| {
            let mut o = s.clone();
            o.apply(&Hdf5Settings::codec_override(Some(&mk(name))));
            o
        };
        let id = |name| {
            over(name)
                .build_pipeline(&mono_frame(), &[4, 5], 2)
                .map(|p| p.filters[0].id)
        };
        assert_eq!(id(CodecName::LZ4), Some(FILTER_LZ4));
        assert_eq!(id(CodecName::LZ4HDF5), Some(FILTER_LZ4));
        assert_eq!(id(CodecName::BSLZ4), Some(FILTER_BSHUF));
        assert_eq!(id(CodecName::JPEG), Some(FILTER_JPEG));
        assert_eq!(id(CodecName::Zlib), Some(FILTER_DEFLATE));
        // No override for a name C does not list: the scheme (None) stays.
        assert_eq!(id(CodecName::from_name("szip")), None);
        let blosc = over(CodecName::Blosc);
        assert_eq!(
            blosc
                .build_pipeline(&mono_frame(), &[4, 5], 2)
                .unwrap()
                .filters[0]
                .cd_values[4..],
            [5, 1, 2]
        );
        let codec = |s: Hdf5Settings| {
            let c = s.dataset_codec(NDDataType::UInt16, &mono_frame()).unwrap();
            (c.name, c.level, c.shuffle, c.compressor)
        };
        assert_eq!(codec(blosc), (CodecName::Blosc, 5, 1, 2));
        let zlib = over(CodecName::Zlib);
        assert_eq!(codec(zlib), (CodecName::Zlib, 5, -1, -1));
        let lz4 = over(CodecName::LZ4);
        assert_eq!(codec(lz4), (CodecName::LZ4, -1, -1, -1));
        assert!(s.dataset_codec(NDDataType::UInt16, &mono_frame()).is_none());
    }

    #[test]
    fn test_compression_aware_true() {
        // C NDFileHDF5.cpp:2268 passes compressionAware=true.
        assert!(Hdf5FileProcessor::new().compression_aware());
    }

    #[test]
    fn test_direct_chunk_write_lz4_roundtrips() {
        let path = temp_path("hdf5_dcw_lz4");
        let mut writer = Hdf5Writer::new();
        let orig = ramp_u16(4, 5);
        let expect = u16_pixels(&orig);
        let comp = crate::codec::compress_lz4(&orig).unwrap();
        assert!(comp.codec.is_some());
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &comp)
            .unwrap();
        writer.write_file(&Arc::new(comp)).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        // HDF5 axes are the NDArray dims reversed (fastest-varying last), so a
        // [4, 5] frame is stored as [5, 4]; the flat pixel buffer order is
        // unchanged and round-trips through the reversed filter intact.
        assert_eq!(ds.shape().unwrap(), vec![5, 4]);
        assert!(ds.is_chunked());
        let read = ds.read_raw::<u16>().unwrap();
        assert_eq!(
            read, expect,
            "LZ4 direct-chunk-write must reverse to the original pixels"
        );
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_direct_chunk_write_blosc_roundtrips() {
        let path = temp_path("hdf5_dcw_blosc");
        let mut writer = Hdf5Writer::new();
        let orig = ramp_u16(4, 5);
        let expect = u16_pixels(&orig);
        let comp =
            crate::codec::compress_blosc(&orig, &crate::codec::BloscConfig::default()).unwrap();
        assert_eq!(comp.codec.as_ref().unwrap().name, CodecName::Blosc);
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &comp)
            .unwrap();
        writer.write_file(&Arc::new(comp)).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(ds.shape().unwrap(), vec![5, 4]);
        let read = ds.read_raw::<u16>().unwrap();
        assert_eq!(read, expect, "BLOSC direct-chunk-write must round-trip");
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_direct_chunk_write_bslz4_roundtrips() {
        // `compress_bslz4` emits the canonical bitshuffle+LZ4 on-disk format
        // (byte-for-byte the libhdf5/h5py/C-areaDetector bytes — locked by
        // codec::tests::test_bitshuffle_matches_c_reference_vector), stored
        // verbatim with the 12-byte chunk header (test_codec_chunk_bytes_bslz4_header).
        // rust-hdf5 0.2.21's bitshuffle reverse filter is canonical (LSB-first),
        // so it reads those bytes back to the original pixels. Use a whole-block
        // frame: u16 blocks are 4096 elems, so 128*128 = 16384 = 4 full blocks
        // with no partial tail.
        let path = temp_path("hdf5_dcw_bslz4");
        let mut writer = Hdf5Writer::new();
        let orig = ramp_u16(128, 128);
        let expect = u16_pixels(&orig);
        let comp = crate::codec::compress_bslz4(&orig).unwrap();
        assert_eq!(comp.codec.as_ref().unwrap().name, CodecName::BSLZ4);
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &comp)
            .unwrap();
        writer.write_file(&Arc::new(comp)).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(ds.shape().unwrap(), vec![128, 128]);
        assert!(ds.is_chunked());
        assert_eq!(ds.element_size(), 2, "dataset keeps the original u16 type");
        let read = ds.read_raw::<u16>().unwrap();
        assert_eq!(read, expect, "BSLZ4 direct-chunk-write must round-trip");
        std::fs::remove_file(&path).ok();
    }

    /// A frame the codec compressed as zstd or bitshuffle+zstd sets the
    /// scheme, its level is the dataset's but not ZstdLevel, and its chunk is
    /// stored as the filter stores the frame.
    #[test]
    fn a_zstd_codec_frame_is_stored_as_the_filter_stores_it() {
        const DATA: &str = "entry/instrument/detector/data";
        // Whole bitshuffle blocks: 4096 u16 elements each.
        let orig = Arc::new(ramp_u16(128, 128));
        let le: Vec<u8> = u16_pixels(&orig)
            .iter()
            .flat_map(|x| x.to_le_bytes())
            .collect();
        type Compress = fn(&NDArray, i32) -> Result<NDArray, crate::codec::CodecFailure>;
        for (scheme, name, compress) in [
            (
                COMPRESS_ZSTD,
                "zstd",
                crate::codec::compress_zstd as Compress,
            ),
            (COMPRESS_BSZSTD, "bszstd", crate::codec::compress_bszstd),
        ] {
            let filtered = temp_path("hdf5_zstd_filtered");
            let mut w = Hdf5Writer::new();
            w.set_compression_type(scheme);
            w.set_zstd_level(7);
            w.open_file(&filtered, NDFileOpenMode::WRITE, &orig)
                .unwrap();
            w.write_file(&orig).unwrap();
            w.close_file().unwrap();
            let want = H5File::open(&filtered).unwrap().dataset(DATA).unwrap();
            let origin = vec![0; want.shape().unwrap().len()];
            let (chunk, mask) = want.read_chunk_raw_at(&origin).unwrap();
            assert_eq!(mask, 0, "{name}");

            let comp = Arc::new(compress(&orig, 7).unwrap());
            assert_eq!(comp.codec.as_ref().unwrap().name.as_str(), name);
            let path = temp_path("hdf5_dcw_zstd");
            let mut writer = Hdf5Writer::new();
            writer
                .open_file(&path, NDFileOpenMode::WRITE, &comp)
                .unwrap();
            writer.write_file(&comp).unwrap();
            writer.close_file().unwrap();
            assert_eq!(
                writer
                    .settings()
                    .get(|s| (s.compression_type, s.zstd_level)),
                (scheme, ZSTD_DEFAULT_LEVEL),
                "{name}"
            );

            let h5 = H5File::open(&path).unwrap();
            let ds = h5.dataset(DATA).unwrap();
            assert_eq!(ds.filters().unwrap(), want.filters().unwrap(), "{name}");
            assert_eq!(ds.read_chunk_raw_at(&origin).unwrap(), (chunk, 0), "{name}");
            assert_eq!(ds.read_raw::<u16>().unwrap(), u16_pixels(&orig), "{name}");
            if let Some(read) = h5py_read(&path, DATA) {
                assert_eq!(read, le, "{name}");
            }
            std::fs::remove_file(&filtered).ok();
            std::fs::remove_file(&path).ok();
        }
    }

    /// CODEC1 -> PVA1 -> HDF5: PVA1 hands its input on as a pool copy, whose
    /// codec level is unset, so the zstd filter takes the default level and
    /// the frame's chunk is stored as it is; the plugin's ZstdLevel stays its
    /// own.
    #[cfg(feature = "pva")]
    #[test]
    fn a_zstd_frame_handed_on_by_pva_is_stored_at_the_default_level() {
        use ad_core_rs::plugin::channel::NDArrayOutput;
        use ad_core_rs::plugin::runtime::{
            DEFAULT_PLUGIN_THREADS, create_plugin_runtime_with_output,
        };
        const DATA: &str = "entry/instrument/detector/data";
        let orig = Arc::new(ramp_u16(128, 128));
        let le: Vec<u8> = u16_pixels(&orig)
            .iter()
            .flat_map(|x| x.to_le_bytes())
            .collect();
        for (scheme, compressor) in [(COMPRESS_ZSTD, 7), (COMPRESS_BSZSTD, 8)] {
            let (pva, mut rx, _pva) = crate::test_util::running(
                &format!("HDF5_PVA_ZSTD{compressor}"),
                crate::pva::PvaProcessor::new(format!("TEST:Hdf5PvaZstd{compressor}:Image")),
            );
            // The HDF5 plugin takes compressed frames.
            rx.admission().set_compression_aware(true);
            let mut to_pva = NDArrayOutput::new();
            to_pva.add(pva.array_sender().clone());
            let (codec, _codec) = create_plugin_runtime_with_output(
                &asyn_rs::asyn_record::claim_port(&format!("HDF5_CODEC_ZSTD{compressor}")).unwrap(),
                crate::codec::CodecProcessor::new(crate::codec::CodecMode::Compress {
                    codec: CodecName::None,
                    quality: 85,
                }),
                10_000_000,
                10,
                0,
                to_pva,
                "",
                Arc::new(ad_core_rs::plugin::wiring::WiringRegistry::new()),
                DEFAULT_PLUGIN_THREADS,
            );
            let port = codec.port_runtime().port_handle();
            let reason = |name| {
                port.drv_user_create_blocking(&asyn_rs::port::DrvUserRequest::new(name, 0))
                    .unwrap()
                    .reason
            };
            port.write_int32_blocking(codec.plugin_params.enable_callbacks, 0, 1)
                .unwrap();
            port.write_int32_blocking(reason("COMPRESSOR"), 0, compressor)
                .unwrap();
            port.write_int32_blocking(reason("ZSTD_CLEVEL"), 0, 7)
                .unwrap();
            assert!(codec.wait_params_applied(fact_budget::FACT_BUDGET));
            crate::test_util::publish(&codec, &orig);
            let frame = rx.blocking_recv().unwrap();
            assert_eq!(frame.codec.as_ref().unwrap().level, Codec::UNSET);

            let filtered = temp_path("hdf5_pva_zstd_filtered");
            let mut w = Hdf5Writer::new();
            w.set_compression_type(scheme);
            w.open_file(&filtered, NDFileOpenMode::WRITE, &orig)
                .unwrap();
            w.write_file(&orig).unwrap();
            w.close_file().unwrap();
            let want = H5File::open(&filtered).unwrap().dataset(DATA).unwrap();

            let path = temp_path("hdf5_pva_zstd");
            let mut writer = Hdf5Writer::new();
            writer.set_zstd_level(5);
            writer
                .open_file(&path, NDFileOpenMode::WRITE, &frame)
                .unwrap();
            writer.write_file(&frame).unwrap();
            writer.close_file().unwrap();
            assert_eq!(
                writer
                    .settings()
                    .get(|s| (s.compression_type, s.zstd_level)),
                (scheme, 5),
                "{scheme}"
            );
            let compression: Vec<OpenPost> = posted(&writer)
                .into_iter()
                .filter(|p| matches!(p, OpenPost::Compression(..)))
                .collect();
            assert_eq!(
                compression,
                [OpenPost::Compression(CompressionParam::Type, scheme)],
                "{scheme}"
            );

            let h5 = H5File::open(&path).unwrap();
            let ds = h5.dataset(DATA).unwrap();
            assert_eq!(ds.filters().unwrap(), want.filters().unwrap(), "{scheme}");
            assert_eq!(ds.read_raw::<u16>().unwrap(), u16_pixels(&orig), "{scheme}");
            if let Some(read) = h5py_read(&path, DATA) {
                assert_eq!(read, le, "{scheme}");
            }
            std::fs::remove_file(&filtered).ok();
            std::fs::remove_file(&path).ok();
        }
    }

    #[test]
    fn test_codec_chunk_bytes_bslz4_header() {
        // The HDF5 bitshuffle filter expects a 12-byte big-endian chunk header ahead of the
        // canonical stream: uncompressed total bytes (u64) and the block size in bytes (u32 =
        // block_elems * elem_size, C hardcodes the 8192 default), per
        // `NDFileHDF5Dataset::writeFile` (`NDFileHDF5Dataset.cpp:316-328`).
        let codec = Codec {
            name: CodecName::BSLZ4,
            level: 0,
            shuffle: 0,
            compressor: 0,
            original_data_type: NDDataType::UInt16,
        };
        let payload = [0xDEu8, 0xAD, 0xBE, 0xEF];
        let total = 128 * 128 * 2; // one u16 frame
        let out = codec_chunk_bytes(&codec, total, &payload);
        assert_eq!(&out[0..8], &(total as u64).to_be_bytes());
        // u16 default block is 4096 elems => 8192 bytes (matches C's 8192).
        assert_eq!(&out[8..12], &8192u32.to_be_bytes());
        assert_eq!(&out[12..], &payload, "canonical stream follows verbatim");
    }

    #[test]
    fn test_direct_chunk_write_lz4_multiframe_extends_leading_axis() {
        let path = temp_path("hdf5_dcw_lz4_multi");
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);
        let frames: Vec<NDArray> = (0..3u16)
            .map(|f| {
                let data: Vec<u16> = (0..20u16).map(|i| i + f * 100).collect();
                NDArray::with_data(
                    vec![NDDimension::new(4), NDDimension::new(5)],
                    NDDataBuffer::from_vec::<u16>(data),
                )
            })
            .collect();
        let comp: Vec<NDArray> = frames
            .iter()
            .map(|f| crate::codec::compress_lz4(f).unwrap())
            .collect();
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &comp[0],
            )
            .unwrap();
        for c in &comp {
            writer.write_file(&Arc::new(c.clone())).unwrap();
        }
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(
            ds.shape().unwrap(),
            vec![3, 5, 4],
            "three compressed frames stacked"
        );
        let read = ds.read_raw::<u16>().unwrap();
        let mut expect = Vec::new();
        for f in 0..3u16 {
            for i in 0..20u16 {
                expect.push(i + f * 100);
            }
        }
        assert_eq!(read, expect, "every frame's pixels recovered in order");
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_direct_chunk_write_jpeg_records_chunked_dataset() {
        // JPEG is lossy and the rust-hdf5 reader has no JPEG reverse filter, so
        // pixels cannot round-trip; verify the dataset is created with the right
        // original type/shape and chunked (one whole frame per chunk). The JPEG
        // filter id is covered by test_frame_codec_overrides_the_scheme.
        let path = temp_path("hdf5_dcw_jpeg");
        let mut writer = Hdf5Writer::new();
        let mono: Vec<u8> = (0..64u16).map(|i| (i * 3) as u8).collect();
        let src = NDArray::with_data(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataBuffer::from_vec::<u8>(mono),
        );
        let comp = crate::codec::compress_jpeg(&src, 90).expect("jpeg encode");
        assert_eq!(comp.codec.as_ref().unwrap().name, CodecName::JPEG);
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &comp)
            .unwrap();
        writer.write_file(&Arc::new(comp)).unwrap();
        writer.close_file().unwrap();

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(ds.shape().unwrap(), vec![8, 8]);
        assert!(ds.is_chunked());
        std::fs::remove_file(&path).ok();
    }

    fn with_color_mode(mut frame: NDArray, mode: NDColorMode) -> NDArray {
        frame.attributes.add(NDAttribute::new_static(
            "ColorMode",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(mode as i32),
        ));
        frame
    }

    /// C's JPEG filter (NDFileHDF5.cpp:3439-3465): `[quality, ncols, nrows,
    /// rgb]` for a 2-D Mono or 3-D RGB1 frame, and no filter or codec for any
    /// other.
    #[test]
    fn jpeg_takes_its_geometry_from_a_mono_or_rgb1_frame() {
        let mut s = Hdf5Settings::default();
        s.set_compression_type(COMPRESS_JPEG);
        let dims = |d: &[usize]| d.iter().map(|&n| NDDimension::new(n)).collect::<Vec<_>>();
        let frame = |d: &[usize]| NDArray::new(dims(d), NDDataType::UInt8);
        let cds = |f: &NDArray| {
            s.build_pipeline(f, &[4, 5], 1)
                .map(|p| p.filters[0].cd_values.clone())
        };
        let codec = |f: &NDArray| s.dataset_codec(NDDataType::UInt8, f).map(|c| c.name);

        let mono = frame(&[4, 5]);
        assert_eq!(cds(&mono), Some(vec![90, 4, 5, 0]));
        assert_eq!(codec(&mono), Some(CodecName::JPEG));
        let rgb1 = with_color_mode(frame(&[3, 4, 5]), NDColorMode::RGB1);
        assert_eq!(cds(&rgb1), Some(vec![90, 4, 5, 1]));
        assert_eq!(codec(&rgb1), Some(CodecName::JPEG));
        for other in [
            frame(&[3, 4, 5]),
            with_color_mode(frame(&[4, 5]), NDColorMode::RGB1),
            with_color_mode(frame(&[4, 3, 5]), NDColorMode::RGB2),
            frame(&[20]),
        ] {
            assert_eq!(cds(&other), None, "{:?}", other.dims);
            assert_eq!(codec(&other), None, "{:?}", other.dims);
        }
    }

    /// A pre-compressed JPEG frame outside the gate: C prints the line, sets
    /// no codec, and `verifyChunking` refuses the frame (NDFileHDF5.cpp:3455,
    /// NDFileHDF5Dataset.cpp:343-348).
    #[test]
    fn a_jpeg_frame_outside_the_color_mode_gate_is_refused() {
        let path = temp_path("hdf5_jpeg_gate");
        let mut writer = Hdf5Writer::new();
        let src = NDArray::with_data(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataBuffer::from_vec::<u8>(vec![7; 64]),
        );
        let comp = crate::codec::compress_jpeg(&src, 90).expect("jpeg encode");
        let comp = with_color_mode(comp, NDColorMode::RGB1);
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &comp)
            .unwrap();
        let err = writer.write_file(&Arc::new(comp)).unwrap_err();
        assert_eq!(
            writer.open_posts.lock().lines,
            [(
                TraceMask::ERROR,
                "JPEG compression only supports 2-D mono and 3-D RGB1 modes\n".to_owned()
            )]
        );
        assert_eq!(err.lines(), [MISMATCHED, ABORTING]);
        writer.close_file().ok();
        std::fs::remove_file(&path).ok();
    }

    /// rust-hdf5 has no JPEG encoder, so its optional JPEG filter would leave
    /// an uncompressed frame unfiltered in a dataset that names JPEG.
    #[test]
    fn an_uncompressed_frame_into_a_jpeg_dataset_is_refused() {
        let path = temp_path("hdf5_jpeg_raw_frame");
        let mut writer = Hdf5Writer::new();
        writer.set_compression_type(COMPRESS_JPEG);
        let arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::UInt8,
        );
        writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap();
        assert!(writer.write_file(&Arc::new(arr)).is_err());
        writer.close_file().ok();
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn test_codec_change_mid_stream_errors() {
        // C verifyChunking refuses a compressed frame whose codec differs from
        // the dataset's (NDFileHDF5Dataset.cpp:194-200, :343-348).
        let path = temp_path("hdf5_codec_change");
        let mut writer = Hdf5Writer::new();
        let f0 = crate::codec::compress_lz4(&ramp_u16(4, 5)).unwrap();
        let f1 = crate::codec::compress_bslz4(&ramp_u16(4, 5)).unwrap();
        writer
            .open_file(&path, NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE, &f0)
            .unwrap();
        writer.write_file(&Arc::new(f0)).unwrap();
        let err = writer.write_file(&Arc::new(f1)).unwrap_err();
        assert_eq!(err.lines(), [MISMATCHED, ABORTING]);
        writer.close_file().ok();
        std::fs::remove_file(&path).ok();
    }

    /// C's `writeFile` direct-chunk-writes a pre-compressed frame whatever
    /// the file's SWMR mode (NDFileHDF5Dataset.cpp:291-331), on one frame
    /// axis or an extra-dimension grid.
    #[test]
    fn a_swmr_file_direct_chunk_writes_a_compressed_frame() {
        let frames = [
            crate::codec::compress_lz4(&ramp_u16(4, 5)).unwrap(),
            crate::codec::compress_bslz4(&ramp_u16(4, 5)).unwrap(),
            crate::codec::compress_zlib(&ramp_u16(4, 5), 4).unwrap(),
        ];
        for (comp, extra_dims) in frames.iter().flat_map(|c| [(c.clone(), 0), (c.clone(), 1)]) {
            let what = format!(
                "{:?} extra dims {extra_dims}",
                comp.codec.as_ref().unwrap().name
            );
            let path = temp_path("hdf5_swmr_direct_chunk");
            let mut writer = Hdf5Writer::new();
            writer.set_swmr_mode(true);
            writer.set_num_capture(0);
            writer.set_n_extra_dims(extra_dims);
            writer.set_extra_dim_size(0, 3);
            writer
                .open_file(
                    &path,
                    NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                    &comp,
                )
                .unwrap();
            for _ in 0..3 {
                writer.write_file(&Arc::new(comp.clone())).unwrap();
            }
            writer.close_file().unwrap();
            let h5 = H5File::open(&path).unwrap();
            let ds = h5.dataset("entry/instrument/detector/data").unwrap();
            let leading: &[u64] = if extra_dims == 0 { &[3] } else { &[1, 3] };
            assert_eq!(ds.shape().unwrap(), [leading, &[5, 4]].concat(), "{what}");
            assert_eq!(
                ds.read_raw::<u16>().unwrap(),
                u16_pixels(&ramp_u16(4, 5)).repeat(3),
                "{what}"
            );
            std::fs::remove_file(&path).ok();
        }
    }

    /// `verifyChunking` holds a SWMR file too (NDFileHDF5Dataset.cpp:343-348).
    #[test]
    fn a_swmr_file_refuses_a_compressed_frame_that_is_not_one_chunk() {
        let path = temp_path("hdf5_swmr_comp_mismatch");
        let mut writer = Hdf5Writer::new();
        writer.set_swmr_mode(true);
        writer.set_chunk_size_auto(false);
        writer.set_n_row_chunks(2);
        let comp = crate::codec::compress_lz4(&ramp_u16(4, 5)).unwrap();
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &comp,
            )
            .unwrap();
        let err = writer.write_file(&Arc::new(comp)).unwrap_err();
        assert_eq!(err.lines(), [MISMATCHED, ABORTING]);
        writer.close_file().ok();
        std::fs::remove_file(&path).ok();
    }

    /// `verifyChunking` refuses on the extraDimChunk params as written, so on
    /// N's, which nFramesChunks replaces, and on one an axis of size 1 clamps
    /// to 1 (C oracle: ExtraDimChunkX 2 on X=1 refuses the first LZ4 frame).
    #[test]
    fn a_compressed_frame_is_refused_on_any_extra_dim_chunk_over_one() {
        for swmr in [false, true] {
            for (extra_dims, axis) in [(0, 0), (1, 1)] {
                let path = temp_path(&format!("hdf5_comp_ed_chunk_{swmr}_{axis}"));
                let mut writer = Hdf5Writer::new();
                writer.set_swmr_mode(swmr);
                writer.set_n_extra_dims(extra_dims);
                writer.set_extra_dim_size(0, 2);
                writer.set_extra_dim_chunk(axis, 2);
                writer.set_num_capture(2);
                let comp = crate::codec::compress_lz4(&ramp_u16(4, 5)).unwrap();
                writer
                    .open_file(
                        &path,
                        NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                        &comp,
                    )
                    .unwrap();
                let err = writer.write_file(&Arc::new(comp)).unwrap_err();
                assert_eq!(
                    err.lines(),
                    [MISMATCHED, ABORTING],
                    "swmr={swmr} axis={axis}"
                );
                writer.close_file().ok();
                std::fs::remove_file(&path).ok();
            }
        }
    }

    /// `verifyChunking` reads the extraDimChunk params the dataset was
    /// configured with, so an nExtraDims reset while the file is open does
    /// not let a compressed frame through.
    #[test]
    fn a_compressed_frame_is_refused_on_the_extra_dim_chunks_the_file_opened_with() {
        for swmr in [false, true] {
            let path = temp_path(&format!("hdf5_comp_ed_chunk_open_{swmr}"));
            let mut writer = Hdf5Writer::new();
            writer.set_swmr_mode(swmr);
            writer.set_n_extra_dims(1);
            writer.set_extra_dim_size(0, 2);
            writer.set_extra_dim_chunk(1, 2);
            writer.set_num_capture(2);
            let comp = crate::codec::compress_lz4(&ramp_u16(4, 5)).unwrap();
            writer
                .open_file(
                    &path,
                    NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                    &comp,
                )
                .unwrap();
            writer.set_n_extra_dims(0);
            let err = writer.write_file(&Arc::new(comp)).unwrap_err();
            assert_eq!(err.lines(), [MISMATCHED, ABORTING], "swmr={swmr}");
            writer.close_file().ok();
            std::fs::remove_file(&path).ok();
        }
    }

    /// C's line for a compressed frame `verifyChunking` refuses
    /// (NDFileHDF5Dataset.cpp:343-348).
    const MISMATCHED: &str = "NDFileHDF5Dataset::writeFile ERROR Unable to write \
                              pre-compressed data - mismatched chunk definition\n";

    /// C `writeFile`'s line when the dataset refuses a frame
    /// (NDFileHDF5.cpp:1521-1523).
    const ABORTING: &str = "NDFileHDF5::writeFile ERROR: could not write to dataset. Aborting\n";

    #[test]
    fn a_refused_frame_aborts_and_closes_with_the_earlier_frames_on_disk() {
        // C writes each frame as it comes, so the file the abort closes
        // (NDFileHDF5.cpp:1519-1557) holds every frame before the refused one.
        let path = temp_path("hdf5_abort");
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);
        writer.set_chunk_size_auto(false);
        writer.set_n_row_chunks(8);
        writer.set_n_col_chunks(8);
        writer.set_n_frames_chunks(4);
        let plain = ramp_u16(8, 8);
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &plain,
            )
            .unwrap();
        writer.write_file(&Arc::new(plain.clone())).unwrap();
        writer.write_file(&Arc::new(plain.clone())).unwrap();
        let comp = crate::codec::compress_lz4(&plain).unwrap();
        let err = writer.write_file(&Arc::new(comp)).unwrap_err();
        assert!(err.is_aborted());
        assert_eq!(err.lines(), [MISMATCHED, ABORTING]);
        assert!(writer.handle.is_none() && writer.current_path.is_none());

        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(ds.shape().unwrap(), vec![2, 8, 8]);
        let one = u16_pixels(&plain);
        assert_eq!(ds.read_raw::<u16>().unwrap(), [one.clone(), one].concat());
        std::fs::remove_file(&path).ok();
    }

    /// C keeps the user's chunk params for a pre-compressed first frame
    /// (NDFileHDF5.cpp:3234-3271), so `verifyChunking` refuses a frame that is
    /// not exactly one chunk (NDFileHDF5Dataset.cpp:204-222, :343-348); a
    /// Single file has no frame-axis chunk to refuse on.
    #[test]
    fn a_compressed_first_frame_keeps_the_user_chunking() {
        let path = temp_path("hdf5_comp_chunking");
        let comp = crate::codec::compress_lz4(&ramp_u16(8, 8)).unwrap();
        let write = |mode, set: &dyn Fn(&mut Hdf5Writer)| {
            let mut writer = Hdf5Writer::new();
            writer.set_num_capture(0);
            set(&mut writer);
            writer.open_file(&path, opened(mode), &comp).unwrap();
            let r = writer.write_file(&Arc::new(comp.clone()));
            writer.close_file().ok();
            std::fs::remove_file(&path).ok();
            r.map_err(|e| e.lines().to_vec())
        };
        let refused = Err(vec![MISMATCHED.to_owned(), ABORTING.to_owned()]);
        assert_eq!(
            write(NDFileMode::Stream, &|w| w.set_n_frames_chunks(2)),
            refused
        );
        assert_eq!(
            write(NDFileMode::Stream, &|w| {
                w.set_chunk_size_auto(false);
                w.set_n_row_chunks(4);
            }),
            refused
        );
        assert_eq!(
            write(NDFileMode::Single, &|w| w.set_n_frames_chunks(4)),
            Ok(())
        );
        assert_eq!(write(NDFileMode::Stream, &|_| {}), Ok(()));
    }

    /// `verifyChunking` compares the frame's dims with the chunk's and wants
    /// the frame-axis chunk after them to be 1 (NDFileHDF5Dataset.cpp:204-216),
    /// so a compressed frame that gains an axis is refused, even one whose
    /// dims are a whole multi-frame chunk, or with more axes than the chunk.
    #[test]
    fn a_compressed_frame_that_gains_an_axis_is_refused() {
        let lz4 =
            |dims: &[usize]| Arc::new(crate::codec::compress_lz4(&seeded_u16(dims, 1)).unwrap());
        for swmr in [false, true] {
            for (frames_chunk, dims) in [(1, &[8, 6, 1][..]), (1, &[8, 6, 3, 2]), (3, &[8, 6, 3])] {
                let path = temp_path(&format!("hdf5_comp_axis_{swmr}_{}", dims.len()));
                let mut writer = Hdf5Writer::new();
                writer.set_swmr_mode(swmr);
                writer.set_num_capture(4);
                writer.set_n_frames_chunks(frames_chunk);
                let first = lz4(&[8, 6]);
                let mode = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
                writer.open_file(&path, mode, &first).unwrap();
                let err = writer.write_file(&lz4(dims)).unwrap_err();
                assert_eq!(
                    err.lines(),
                    [MISMATCHED, ABORTING],
                    "swmr={swmr} dims={dims:?}"
                );
                writer.close_file().ok();
                std::fs::remove_file(&path).ok();
            }
        }
    }

    /// `verifyChunking` takes a frame that drops the open-time axes after
    /// its own (NDFileHDF5Dataset.cpp:204-216); one whose dropped axes are 1
    /// is the whole chunk and is stored, any other is refused.
    #[test]
    fn a_compressed_frame_that_drops_a_unit_axis_is_stored() {
        let lz4 = |dims: &[usize], seed| {
            Arc::new(crate::codec::compress_lz4(&seeded_u16(dims, seed)).unwrap())
        };
        let mode = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
        for swmr in [false, true] {
            let path = temp_path(&format!("hdf5_comp_drop_{swmr}"));
            let mut writer = Hdf5Writer::new();
            writer.set_swmr_mode(swmr);
            writer.set_num_capture(4);
            let first = lz4(&[8, 6, 1], 1);
            writer.open_file(&path, mode, &first).unwrap();
            writer.write_file(&first).unwrap();
            writer.write_file(&lz4(&[8, 6], 2)).unwrap();
            writer.close_file().unwrap();
            let h5 = H5File::open(&path).unwrap();
            let ds = h5.dataset("entry/instrument/detector/data").unwrap();
            assert_eq!(ds.shape().unwrap(), [2, 1, 6, 8], "swmr={swmr}");
            let want: Vec<u16> = (0..48).map(|i| 1000 + i).chain(2000..2048).collect();
            assert_eq!(ds.read_raw::<u16>().unwrap(), want, "swmr={swmr}");
            std::fs::remove_file(&path).ok();

            for open in [&[8, 6, 3][..], &[8, 6, 1, 2]] {
                let mut writer = Hdf5Writer::new();
                writer.set_swmr_mode(swmr);
                writer.set_num_capture(4);
                writer.open_file(&path, mode, &lz4(open, 1)).unwrap();
                let err = writer.write_file(&lz4(&[8, 6], 2)).unwrap_err();
                assert_eq!(
                    err.lines(),
                    [MISMATCHED, ABORTING],
                    "swmr={swmr} open={open:?}"
                );
                writer.close_file().ok();
                std::fs::remove_file(&path).ok();
            }
        }
    }

    fn renamed(mut a: NDArray, name: &str) -> NDArray {
        a.codec.as_mut().unwrap().name = CodecName::from_name(name);
        a
    }

    #[test]
    fn zlib_and_lz4hdf5_frames_override_the_scheme() {
        // C configureCompression switches the scheme to the frame's codec
        // (NDFileHDF5.cpp:3326-3334), so the frame matches and is written.
        let frames = [
            crate::codec::compress_zlib(&ramp_u16(4, 5), 4).unwrap(),
            crate::codec::compress_lz4hdf5(&ramp_u16(4, 5), 0).unwrap(),
        ];
        for comp in frames {
            let name = comp.codec.as_ref().unwrap().name.as_str().to_owned();
            let path = temp_path(&format!("hdf5_override_{name}"));
            let mut writer = Hdf5Writer::new();
            writer
                .open_file(&path, NDFileOpenMode::WRITE, &comp)
                .unwrap();
            writer.write_file(&Arc::new(comp)).unwrap();
            writer.close_file().unwrap();
            let h5 = H5File::open(&path).unwrap();
            let ds = h5.dataset("entry/instrument/detector/data").unwrap();
            let read = ds.read_raw::<u16>().unwrap();
            assert_eq!(read, u16_pixels(&ramp_u16(4, 5)), "{name}");
            std::fs::remove_file(&path).ok();
        }
    }

    #[test]
    fn szip_and_nbit_frames_direct_chunk_write_when_the_codec_matches() {
        // C's szip and nbit schemes leave the dataset codec at the bare name
        // (NDFileHDF5.cpp:3365, :3380); an equal frame is written verbatim.
        for (scheme, name) in [(2, "szip"), (1, "nbit")] {
            let path = temp_path(&format!("hdf5_dcw_{name}"));
            let mut writer = Hdf5Writer::new();
            writer.set_compression_type(scheme);
            let frame = renamed(crate::codec::compress_lz4(&ramp_u16(4, 5)).unwrap(), name);
            let mut off = frame.clone();
            off.codec.as_mut().unwrap().level = 1;
            writer
                .open_file(
                    &path,
                    NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                    &frame,
                )
                .unwrap();
            writer.write_file(&Arc::new(frame)).unwrap();
            let err = writer.write_file(&Arc::new(off)).unwrap_err();
            assert_eq!(err.lines(), [MISMATCHED, ABORTING], "{name}");
            writer.close_file().unwrap();
            std::fs::remove_file(&path).ok();
        }
    }

    #[test]
    fn an_unknown_codec_opens_and_the_frame_gets_the_mismatched_line() {
        let path = temp_path("hdf5_dcw_unknown");
        let mut writer = Hdf5Writer::new();
        let frame = renamed(crate::codec::compress_lz4(&ramp_u16(4, 5)).unwrap(), "foo");
        writer
            .open_file(
                &path,
                NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                &frame,
            )
            .unwrap();
        let err = writer.write_file(&Arc::new(frame)).unwrap_err();
        assert_eq!(err.lines(), [MISMATCHED, ABORTING]);
        writer.close_file().unwrap();
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn an_uncompressed_frame_goes_through_the_dataset_filter() {
        // verifyChunking fails on the codec and an uncompressed frame takes
        // H5Dwrite through the dataset's filter (NDFileHDF5Dataset.cpp:350).
        let path = temp_path("hdf5_codec_then_plain");
        let mut writer = Hdf5Writer::new();
        writer.set_num_capture(0);
        let f0 = crate::codec::compress_lz4(&ramp_u16(4, 5)).unwrap();
        writer
            .open_file(&path, NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE, &f0)
            .unwrap();
        writer.write_file(&Arc::new(f0)).unwrap();
        writer.write_file(&Arc::new(ramp_u16(4, 5))).unwrap();
        writer.close_file().unwrap();
        let h5 = H5File::open(&path).unwrap();
        let ds = h5.dataset("entry/instrument/detector/data").unwrap();
        assert_eq!(ds.shape().unwrap(), vec![2, 5, 4]);
        let one = u16_pixels(&ramp_u16(4, 5));
        assert_eq!(ds.read_raw::<u16>().unwrap(), [one.clone(), one].concat());
        std::fs::remove_file(&path).ok();
    }

    /// C's `openFile` lines for a missing layout file and a layout that does
    /// not parse, both from `verifyLayoutXMLFile` ahead of the file
    /// (NDFileHDF5.cpp:2155-2172, :213-217), and a file it cannot create
    /// (:3846-3851, :271-275).
    #[test]
    fn a_failed_open_carries_c_open_file_lines() {
        let arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);

        let mut writer = Hdf5Writer::new();
        writer.set_layout_filename("/nonexistent/layout.xml");
        let path = temp_path("hdf5_no_layout");
        let err = writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap_err();
        assert_eq!(err.lines(), [LayoutFault::CannotOpen.line()]);
        assert!(!path.exists());

        let mut writer = Hdf5Writer::new();
        writer.set_layout_filename("<?xml version=\"1.0\"?><hdf5_layout>");
        let path = temp_path("hdf5_bad_layout");
        let err = writer
            .open_file(&path, NDFileOpenMode::WRITE, &arr)
            .unwrap_err();
        assert_eq!(err.lines(), [LayoutFault::ParserError.line()]);
        assert!(!path.exists());

        let path = Path::new("/nonexistent/dir/f.h5");
        for mode in [NDFileMode::Single, NDFileMode::Stream] {
            let mut writer = Hdf5Writer::new();
            writer.set_swmr_mode(mode == NDFileMode::Stream);
            let err = writer.open_file(path, opened(mode), &arr).unwrap_err();
            assert_eq!(
                err.lines(),
                [
                    "NDFileHDF5::createNewFile Unable to create HDF5 file: /nonexistent/dir/f.h5\n",
                    "NDFileHDF5::openFile ERROR Failed to create a new output file\n",
                ]
            );
        }
    }
}

#[cfg(test)]
mod c_parity_asserts {
    use super::*;
    use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
    use ad_core_rs::ndarray::NDDimension;
    use std::sync::atomic::{AtomicU32, Ordering};

    static N: AtomicU32 = AtomicU32::new(0);

    fn tmp(tag: &str, ext: &str) -> PathBuf {
        let n = N.fetch_add(1, Ordering::Relaxed);
        std::env::temp_dir().join(format!("cpa_{}_{tag}_{n}.{ext}", std::process::id()))
    }

    fn layout_file(tag: &str, xml: &str) -> PathBuf {
        let p = tmp(tag, "xml");
        std::fs::write(&p, xml).unwrap();
        p
    }

    fn frame(attrs: &[(&str, NDAttrValue)]) -> NDArray {
        let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
        for (n, v) in attrs {
            arr.attributes.add(NDAttribute::new_static(
                *n,
                "",
                NDAttrSource::Driver,
                v.clone(),
            ));
        }
        arr
    }

    fn multi() -> NDFileOpenMode {
        NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE
    }

    fn lines(w: &Hdf5Writer) -> Vec<(TraceMask, String)> {
        std::mem::take(&mut w.open_posts.lock().lines)
    }

    /// Finding 1a: C createHardLinks logs and goes on (NDFileHDF5.cpp:739-742).
    #[test]
    fn hardlink_to_absent_ndattr_dataset() {
        let xml = layout_file(
            "hl",
            r#"<hdf5_layout>
              <group name="entry">
                <attribute name="GainAtOpen" source="ndattribute" ndattribute="Gain" when="OnFileOpen"/>
                <attribute name="GainAtClose" source="ndattribute" ndattribute="Gain" when="OnFileClose"/>
                <group name="data">
                  <dataset name="data" source="detector" det_default="true"/>
                  <hardlink name="I0" target="/entry/NDAttributes/I0"/>
                </group>
                <group name="NDAttributes" ndattr_default="true"/>
              </group>
            </hdf5_layout>"#,
        );
        for swmr in [false, true] {
            let path = tmp(&format!("hl_{swmr}"), "h5");
            let mut w = Hdf5Writer::new();
            w.set_num_capture(0);
            w.set_swmr_mode(swmr);
            w.set_store_attributes(true);
            w.set_store_performance(true);
            w.set_layout_filename(xml.to_str().unwrap());
            let a = frame(&[("Gain", NDAttrValue::Int32(7))]);
            w.open_file(&path, multi(), &a).unwrap();
            w.write_file(&Arc::new(a)).unwrap();
            w.close_file().unwrap();
            let printed = lines(&w);
            assert_eq!(printed.len(), 1, "swmr={swmr} {printed:?}");
            assert_eq!(printed[0].0, TraceMask::ERROR);
            assert!(printed[0].1.contains("createHardLinks error creating hard link from: /entry/NDAttributes/I0 to /entry/data/I0"));
            let h5 = H5File::open(&path).unwrap();
            let names = h5.dataset_names().unwrap();
            assert!(
                names
                    .iter()
                    .any(|n| n.ends_with("NDAttributes/NDArrayUniqueId")),
                "swmr={swmr} {names:?}"
            );
            assert!(
                names.iter().any(|n| n.ends_with("NDAttributes/timestamp")),
                "swmr={swmr} {names:?}"
            );
            assert_eq!(
                h5.dataset("entry/data/data").unwrap().shape().unwrap(),
                vec![1, 4]
            );
            let g = h5.root_group().group("entry").unwrap();
            let mut attrs = g.attr_names().unwrap();
            attrs.sort();
            assert_eq!(attrs, ["GainAtClose", "GainAtOpen"], "swmr={swmr}");
            assert_eq!(
                g.attr("GainAtOpen").unwrap().read_numeric::<i32>().unwrap(),
                7
            );
            std::fs::remove_file(&path).ok();
        }
        std::fs::remove_file(&xml).ok();
    }

    /// Finding 1b: C's sorted pFileAttributes creates the undeclared Temp
    /// first; TempPV's layout dataset `Temp` fails H5Dcreate2 alone.
    #[test]
    fn attribute_dataset_name_collision() {
        let xml = layout_file(
            "coll",
            r#"<hdf5_layout>
              <group name="entry">
                <dataset name="data" source="detector" det_default="true"/>
                <group name="NDAttributes" ndattr_default="true">
                  <dataset name="Temp" source="ndattribute" ndattribute="TempPV"/>
                </group>
              </group>
            </hdf5_layout>"#,
        );
        for swmr in [false, true] {
            let path = tmp(&format!("coll_{swmr}"), "h5");
            let mut w = Hdf5Writer::new();
            w.set_num_capture(0);
            w.set_swmr_mode(swmr);
            w.set_store_attributes(true);
            w.set_store_performance(true);
            w.set_layout_filename(xml.to_str().unwrap());
            let a = frame(&[
                ("Temp", NDAttrValue::Float64(1.5)),
                ("TempPV", NDAttrValue::Float64(2.5)),
                ("Zzz", NDAttrValue::Int32(9)),
            ]);
            w.open_file(&path, multi(), &a).unwrap();
            w.write_file(&Arc::new(a)).unwrap();
            w.close_file().unwrap();
            assert_eq!(lines(&w).len(), 1, "swmr={swmr}");
            let h5 = H5File::open(&path).unwrap();
            let temp: Vec<f64> = h5
                .dataset("entry/NDAttributes/Temp")
                .unwrap()
                .read_raw()
                .unwrap();
            let zzz: Vec<i32> = h5
                .dataset("entry/NDAttributes/Zzz")
                .unwrap()
                .read_raw()
                .unwrap();
            assert_eq!((temp, zzz), (vec![1.5], vec![9]), "swmr={swmr}");
            let ts = h5
                .dataset("entry/NDAttributes/timestamp")
                .unwrap()
                .shape()
                .unwrap();
            assert_eq!(ts, vec![1, 5], "swmr={swmr}");
            std::fs::remove_file(&path).ok();
        }
        std::fs::remove_file(&xml).ok();
    }

    /// Finding 1c.
    #[test]
    fn attribute_name_with_slash() {
        for swmr in [false, true] {
            let path = tmp(&format!("slash_{swmr}"), "h5");
            let mut w = Hdf5Writer::new();
            w.set_num_capture(0);
            w.set_swmr_mode(swmr);
            w.set_store_attributes(true);
            let a = frame(&[
                ("a/b", NDAttrValue::Float64(1.5)),
                ("Zzz", NDAttrValue::Int32(9)),
            ]);
            w.open_file(&path, multi(), &a).unwrap();
            w.write_file(&Arc::new(a)).unwrap();
            w.close_file().unwrap();
            let h5 = H5File::open(&path).unwrap();
            let zzz: Vec<i32> = h5
                .dataset("entry/instrument/NDAttributes/Zzz")
                .unwrap()
                .read_raw()
                .unwrap();
            assert_eq!(zzz, vec![9], "swmr={swmr}");
            std::fs::remove_file(&path).ok();
        }
    }

    /// Findings 3 and 4: an aborted file holds C's open-time element
    /// attribute and the one fill element of each unwritten dataset.
    #[test]
    fn aborted_file() {
        let xml = layout_file(
            "abort",
            r#"<hdf5_layout>
              <group name="entry">
                <attribute name="GainAtOpen" source="ndattribute" ndattribute="Gain" when="OnFileOpen"/>
                <attribute name="GainAtClose" source="ndattribute" ndattribute="Gain" when="OnFileClose"/>
                <dataset name="data" source="detector" det_default="true"/>
                <group name="NDAttributes" ndattr_default="true">
                  <dataset name="GainEnd" source="ndattribute" ndattribute="GainE" when="OnFileClose"/>
                </group>
              </group>
            </hdf5_layout>"#,
        );
        for swmr in [false, true] {
            for first_frame_aborts in [false, true] {
                let path = tmp(&format!("abort_{swmr}_{first_frame_aborts}"), "h5");
                let mut w = Hdf5Writer::new();
                w.set_swmr_mode(swmr);
                w.set_store_attributes(true);
                w.set_layout_filename(xml.to_str().unwrap());
                w.set_n_extra_dims(1);
                w.set_extra_dim_size(0, 2);
                w.set_extra_dim_size(1, 3);
                w.set_num_capture(6);
                w.set_pos_running(true);
                w.set_pos_name(0, "PosN");
                w.set_pos_name(1, "PosX");
                let mk = |n: i32| {
                    frame(&[
                        ("Gain", NDAttrValue::Int32(7)),
                        ("GainE", NDAttrValue::Int32(8)),
                        ("AcqT", NDAttrValue::Float64(1.0)),
                        ("PosN", NDAttrValue::Int32(n)),
                        ("PosX", NDAttrValue::Int32(0)),
                    ])
                };
                w.open_file(&path, multi(), &mk(0)).unwrap();
                if !first_frame_aborts {
                    w.write_file(&Arc::new(mk(0))).unwrap();
                }
                let e = w.write_file(&Arc::new(mk(5))).unwrap_err();
                assert!(e.is_aborted());
                let tag = format!("swmr={swmr} first={first_frame_aborts}");
                let h5 = H5File::open(&path).unwrap();
                let g = h5.root_group().group("entry").unwrap();
                assert_eq!(g.attr_names().unwrap(), ["GainAtOpen"], "{tag}");
                let end = h5.dataset("entry/NDAttributes/GainEnd").unwrap();
                assert_eq!(end.read_raw::<i32>().unwrap(), [0], "{tag}");
                let acq = h5.dataset("entry/NDAttributes/AcqT").unwrap();
                let acq_n: u64 = acq.shape().unwrap().iter().product();
                assert!(acq_n >= 1, "{tag} AcqT shape {:?}", acq.shape());
                std::fs::remove_file(&path).ok();
            }
        }
        std::fs::remove_file(&xml).ok();
    }

    /// Finding 5 and the SWMR destination note.
    #[test]
    fn on_close_after_a_refused_frame() {
        let xml = layout_file(
            "refused",
            r#"<hdf5_layout>
              <global name="detector_data_destination" ndattribute="dest"/>
              <group name="entry">
                <attribute name="GainAtClose" source="ndattribute" ndattribute="Gain" when="OnFileClose"/>
                <dataset name="data" source="detector" det_default="true"/>
                <group name="NDAttributes" ndattr_default="true">
                  <dataset name="GainEnd" source="ndattribute" ndattribute="Gain" when="OnFileClose"/>
                </group>
              </group>
            </hdf5_layout>"#,
        );
        for swmr in [false, true] {
            let ok = frame(&[("Gain", NDAttrValue::Int32(1))]);
            let bad = frame(&[
                ("Gain", NDAttrValue::Int32(2)),
                ("dest", NDAttrValue::Int32(0)),
            ]);
            for trailing in [false, true] {
                let path = tmp(&format!("refused_{swmr}_{trailing}"), "h5");
                let mut w = Hdf5Writer::new();
                w.set_num_capture(0);
                w.set_swmr_mode(swmr);
                w.set_store_attributes(true);
                w.set_layout_filename(xml.to_str().unwrap());
                w.open_file(&path, multi(), &ok).unwrap();
                w.write_file(&Arc::new(ok.clone())).unwrap();
                let e = w.write_file(&Arc::new(bad.clone())).unwrap_err();
                assert!(!e.is_aborted(), "swmr={swmr}");
                if trailing {
                    w.write_file(&Arc::new(ok.clone())).unwrap();
                }
                w.close_file().unwrap();
                let h5 = H5File::open(&path).unwrap();
                let n = if trailing { 2 } else { 1 };
                assert_eq!(
                    h5.dataset("entry/data").unwrap().shape().unwrap(),
                    vec![n, 4],
                    "swmr={swmr}"
                );
                let g = h5.root_group().group("entry").unwrap();
                let attr = g
                    .attr("GainAtClose")
                    .unwrap()
                    .read_numeric::<i32>()
                    .unwrap();
                let ds: Vec<i32> = h5
                    .dataset("entry/NDAttributes/GainEnd")
                    .unwrap()
                    .read_raw()
                    .unwrap();
                let v = if trailing { 1 } else { 2 };
                assert_eq!((attr, ds), (v, vec![v]), "swmr={swmr} trailing={trailing}");
                std::fs::remove_file(&path).ok();
            }
        }
        std::fs::remove_file(&xml).ok();
    }

    /// Finding 2 (other area, already in the base): StoreAttr toggled on
    /// the writer between frames no longer changes the open file.
    #[test]
    fn store_attr_off_mid_file() {
        let path = tmp("storeattr", "h5");
        let mut w = Hdf5Writer::new();
        w.set_num_capture(3);
        w.set_store_attributes(true);
        let mk = |v: f64| frame(&[("AcqT", NDAttrValue::Float64(v))]);
        w.open_file(&path, multi(), &mk(1.0)).unwrap();
        w.write_file(&Arc::new(mk(1.0))).unwrap();
        w.set_store_attributes(false);
        w.write_file(&Arc::new(mk(2.0))).unwrap();
        w.write_file(&Arc::new(mk(3.0))).unwrap();
        w.close_file().unwrap();
        let h5 = H5File::open(&path).unwrap();
        let got: Vec<f64> = h5
            .dataset("entry/instrument/NDAttributes/AcqT")
            .unwrap()
            .read_raw()
            .unwrap();
        assert_eq!(got, vec![1.0, 2.0, 3.0]);
        std::fs::remove_file(&path).ok();
    }

    fn a_stream_ended_by_the_exit_holds_every_frame(port: &str, swmr: i32) {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("t.h5");
        let _plugin = crate::test_util::exit_while_streaming(
            port,
            Hdf5FileProcessor::new(),
            &file,
            &[("HDF5_SWMRMode", swmr)],
        );
        let data = H5File::open(&file)
            .unwrap()
            .dataset("entry/instrument/detector/data")
            .unwrap();
        assert_eq!(data.shape().unwrap(), [3, 4, 4]);
        // The superblock's consistency flags: no writer has the file open.
        assert_eq!(std::fs::read(&file).unwrap()[11], 0);
    }

    #[test]
    fn an_exit_closes_a_stream_file() {
        a_stream_ended_by_the_exit_holds_every_frame("HDF5_EXIT", 0);
    }

    #[test]
    fn an_exit_closes_a_swmr_stream_file() {
        a_stream_ended_by_the_exit_holds_every_frame("HDF5_EXIT_SWMR", 1);
    }
}
