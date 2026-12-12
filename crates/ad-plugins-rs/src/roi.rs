use std::sync::Arc;

use ad_core_rs::ndarray::{NDArray, NDDataBuffer, NDDataType, NDDataViewMut, NDDimension};
use ad_core_rs::ndarray_pool::NDArrayPool;
use ad_core_rs::plugin::runtime::{
    ArraySource, NDPluginProcess, ParamUpdate, PluginParamSnapshot, ProcessResult,
};
use asyn_rs::param::ParamType;
use asyn_rs::port::InterfaceMask;
use asyn_rs::port::PortDriverBase;
use parking_lot::Mutex;

use crate::stats::StatsElem;

/// Per-dimension ROI configuration.
#[derive(Debug, Clone)]
pub struct ROIDimConfig {
    pub min: usize,
    pub size: usize,
    pub bin: usize,
    pub reverse: bool,
    pub enable: bool,
    /// If true, size is computed as src_dim - min.
    pub auto_size: bool,
}

impl Default for ROIDimConfig {
    fn default() -> Self {
        Self {
            min: 0,
            size: 0,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        }
    }
}

/// Auto-centering mode for ROI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AutoCenter {
    None,
    CenterOfMass,
    PeakPosition,
}

/// ROI plugin configuration.
#[derive(Debug, Clone)]
pub struct ROIConfig {
    pub dims: [ROIDimConfig; 3],
    pub data_type: Option<NDDataType>,
    pub enable_scale: bool,
    pub scale: f64,
    pub collapse_dims: bool,
    pub autocenter: AutoCenter,
}

impl Default for ROIConfig {
    fn default() -> Self {
        Self {
            dims: [
                ROIDimConfig::default(),
                ROIDimConfig::default(),
                ROIDimConfig::default(),
            ],
            data_type: None,
            enable_scale: false,
            scale: 1.0,
            collapse_dims: false,
            autocenter: AutoCenter::None,
        }
    }
}

/// Compute the centroid (center of mass) of a 2D image.
///
/// Each row goes through [`StatsElem::project_row`], the kernel the stats
/// plugin's projections run: below a threshold of `-inf` every value passes,
/// so the row's threshold moment is its Σvalue·ix, and the row's plain sum
/// still carries a NaN through to the total, which then falls back to the
/// frame center as the element loop did.
fn find_centroid_2d(data: &NDDataBuffer, x_size: usize, y_size: usize) -> (usize, usize) {
    let mut cx = 0.0f64;
    let mut cy = 0.0f64;
    let mut total = 0.0f64;
    ad_core_rs::with_buffer!(data, |v| {
        let v = &v[..(x_size * y_size).min(v.len())];
        let mut col_sum = vec![0.0f64; x_size];
        let mut col_thr = vec![0.0f64; x_size];
        for (iy, row) in v.chunks(x_size).enumerate() {
            let [sum, _, m10] =
                StatsElem::project_row(row, f64::NEG_INFINITY, &mut col_sum, &mut col_thr);
            total += sum;
            cx += m10;
            cy += sum * iy as f64;
        }
    });
    if total > 0.0 {
        ((cx / total) as usize, (cy / total) as usize)
    } else {
        (x_size / 2, y_size / 2)
    }
}

/// Find the position of the maximum value in a 2D image: the first
/// occurrence, in row-major order, of the largest value, with a NaN never
/// counted as larger than anything.
///
/// A row's maximum comes from [`StatsElem::range`], and only a row whose
/// maximum beats the running one is searched for the position. That kernel
/// seeds from the row's first element, so a row that starts with a NaN
/// reports NaN and is scanned element by element instead.
fn find_peak_2d(data: &NDDataBuffer, x_size: usize, y_size: usize) -> (usize, usize) {
    let mut max_val = f64::NEG_INFINITY;
    let mut max_x = 0;
    let mut max_y = 0;
    ad_core_rs::with_buffer!(data, |v| {
        let v = &v[..(x_size * y_size).min(v.len())];
        for (iy, row) in v.chunks(x_size).enumerate() {
            let row_max = StatsElem::to_f64(StatsElem::range(row, row[0]).max);
            if row_max.is_nan() {
                for (ix, &e) in row.iter().enumerate() {
                    let val = StatsElem::to_f64(e);
                    if val > max_val {
                        max_val = val;
                        max_x = ix;
                        max_y = iy;
                    }
                }
            } else if row_max > max_val {
                max_val = row_max;
                max_x = row
                    .iter()
                    .position(|&e| StatsElem::to_f64(e) == row_max)
                    .expect("the row's maximum is in the row");
                max_y = iy;
            }
        }
    });
    (max_x, max_y)
}

/// One frame's ROI geometry, worked out once: the readbacks post it and the
/// extraction cuts it.
pub struct RoiGeometry {
    /// The array dimension each ROI axis (Dim0/1/2) controls, `None` past the
    /// frame's rank.
    pub slots: [Option<usize>; 3],
    /// Per ROI axis, the controlled dimension's size and the resolved
    /// `(offset, size, binning)` C posts for an enabled axis.
    pub axes: [(usize, (usize, usize, usize)); 3],
    /// The slice C's `convert()` takes, one entry per array dimension
    /// (NDPluginROI.cpp:150-175), before [`extract_roi_with`] centres it.
    pub dims_out: Vec<NDDimension>,
}

impl RoiGeometry {
    /// C's per-axis loop (NDPluginROI.cpp:84-103) over `userDims = {xDim,
    /// yDim, colorDim}` (:80-82), for every layout: 1-D, mono, RGB and
    /// non-RGB 3-D alike. Past 3-D getInfo has no colour axis and leaves
    /// colorDim 0, so C sizes Dim2 from X while cutting dimension 2 with it;
    /// Dim2 controls dimension 2 there (C bug not copied). Dimensions no ROI
    /// axis controls pass through whole.
    pub fn new(src: &NDArray, config: &ROIConfig) -> Self {
        let ndims = src.dims.len();
        let user_dims = src.info().user_dims();
        let slots: [Option<usize>; 3] = std::array::from_fn(|k| {
            (k < ndims).then_some(if ndims > 3 { k } else { user_dims[k] })
        });
        let mut axes = [(0, (0, 0, 1)); 3];
        let mut dims_out: Vec<NDDimension> =
            src.dims.iter().map(|d| NDDimension::new(d.size)).collect();
        for (k, slot) in slots.iter().enumerate() {
            let Some(slot) = *slot else { continue };
            let dim_size = src.dims[slot].size;
            let (offset, size, bin) = resolve_axis(&config.dims[k], dim_size);
            axes[k] = (dim_size, (offset, size, bin));
            dims_out[slot] = NDDimension {
                size,
                offset,
                binning: bin,
                reverse: config.dims[k].reverse,
            };
        }
        Self {
            slots,
            axes,
            dims_out,
        }
    }
}

fn is_rgb(src: &NDArray) -> bool {
    use ad_core_rs::color::NDColorMode;
    src.dims.len() == 3
        && matches!(
            src.info().color_mode,
            NDColorMode::RGB1 | NDColorMode::RGB2 | NDColorMode::RGB3
        )
}

/// Extract an ROI from an NDArray: [`RoiGeometry::new`], then
/// [`extract_roi_with`].
pub fn extract_roi(pool: &NDArrayPool, src: &NDArray, config: &ROIConfig) -> Option<NDArray> {
    extract_roi_with(pool, src, &RoiGeometry::new(src, config), config)
}

/// Resolve one ROI axis to C's clamped `(offset, size, binning)` — C++
/// `NDPluginROI` (`NDPluginROI.cpp:85-103`).
///
/// C decides all THREE values in one branch, keyed on that axis's Enable flag:
///
/// * enabled (`:87-97`):
///   `offset = MAX(offset, 0); offset = MIN(offset, dimSize-1);`
///   `size = autoSize ? dimSize : size;`
///   `size = MAX(size, 1); size = MIN(size, dimSize - offset);`
///   `binning = MAX(binning, 1); binning = MIN(binning, size);`
/// * disabled (`:98-102`): `offset = 0; size = dimSize; binning = 1;`
///
/// The binning belongs to that same decision, so it is resolved here and nowhere
/// else. Deriving it separately in the callers is what let a *disabled* axis keep
/// a stale `DimNBin > 1` and emit a shrunken axis of bin-sums where C outputs the
/// full-resolution axis (R9-66).
fn resolve_axis(cfg: &ROIDimConfig, dim_size: usize) -> (usize, usize, usize) {
    if !cfg.enable || dim_size == 0 {
        return (0, dim_size, 1);
    }
    let offset = cfg.min.min(dim_size - 1);
    let size = if cfg.auto_size { dim_size } else { cfg.size };
    let size = size.max(1).min(dim_size - offset);
    // C++: binning = MAX(binning, 1); binning = MIN(binning, size). A bin larger
    // than the ROI is clamped to the ROI size, yielding a 1-pixel output rather
    // than collapsing to an empty (sink) result.
    let binning = cfg.bin.max(1).min(size);
    (offset, size, binning)
}

/// Run C's ROI extraction: `pNDArrayPool->convert()` with the ROI's
/// offset/size/binning/reverse per dimension (`NDPluginROI.cpp:166-175`).
///
/// The pixel math is NOT open-coded here — it is
/// [`ad_core_rs::convert::convert_dims_into`], the single owner of C's
/// `convertDim` semantics (bin sums accumulate in the OUTPUT type and wrap
/// modulo its width; casts are C casts, never clamped/saturated).
///
/// C picks between two paths, and the choice is observable:
/// * `enableScale && scale != 0 && scale != 1` (`:160`): convert to Float64
///   *first* (so the bin sum is exact), divide by scale, then cast to the
///   output type. This is the only path that avoids the modulo wrap.
/// * otherwise (`:174`): convert straight to the output type — the bin sum
///   accumulates in that type and wraps (UInt8 3x3 bin of 100s -> 900 % 256
///   == 132).
fn convert_roi(
    pool: &NDArrayPool,
    src: &NDArray,
    dims_out: &[NDDimension],
    config: &ROIConfig,
) -> Option<NDArray> {
    let target_type = config.data_type.unwrap_or(src.data().data_type());
    let scaled = config.enable_scale && config.scale != 0.0 && config.scale != 1.0;

    // Both the scratch and the output come from the pool, as C's
    // `pNDArrayPool->convert(pArray, &pScratch, ...)` / `(pScratch, &pOutput,
    // ...)` do, so a frame later hands both buffers back for the next one.
    let result = if scaled {
        pool.convert(src, dims_out, NDDataType::Float64)
            .and_then(|mut scratch| {
                if let NDDataViewMut::F64(v) = scratch.data_mut().view_mut() {
                    for x in v.iter_mut() {
                        *x /= config.scale;
                    }
                }
                pool.convert_type(&scratch, target_type)
            })
    } else {
        pool.convert(src, dims_out, target_type)
    };

    match result {
        Ok(arr) => Some(arr),
        Err(e) => {
            // A conversion failure must NOT publish an all-zero buffer as if
            // it were valid ROI output. Drop the frame; the caller treats
            // `None` as "no output this frame".
            tracing::warn!(
                error = %e,
                from = ?src.data().data_type(),
                to = ?target_type,
                "ROI extraction failed; dropping frame"
            );
            None
        }
    }
}

/// Cut `geometry` out of `src` (NDPluginROI.cpp:150-215).
///
/// A single colour selected from an RGB frame is Mono: C forces collapseDims
/// and sets the ColorMode attribute (:177-200). When the colour axis is 1 the
/// extracted buffer is already in [x, y] order for every RGB layout, so
/// dropping the size-1 axes needs no reordering.
pub fn extract_roi_with(
    pool: &NDArrayPool,
    src: &NDArray,
    geometry: &RoiGeometry,
    config: &ROIConfig,
) -> Option<NDArray> {
    if geometry
        .dims_out
        .iter()
        .any(|d| d.size / d.binning.max(1) == 0)
    {
        return None;
    }
    // The autocenter scan reads the whole frame, so it runs here, where the
    // plugin no longer holds its config lock.
    let centred;
    let dims_out = if config.autocenter != AutoCenter::None && src.dims.len() >= 2 && !is_rgb(src) {
        let (src_x, src_y) = (src.dims[0].size, src.dims[1].size);
        let (px, py) = match config.autocenter {
            AutoCenter::CenterOfMass => find_centroid_2d(src.data(), src_x, src_y),
            _ => find_peak_2d(src.data(), src_x, src_y),
        };
        let mut dims_out = geometry.dims_out.clone();
        for (d, (p, n)) in dims_out[..2].iter_mut().zip([(px, src_x), (py, src_y)]) {
            d.offset = p.saturating_sub(d.size / 2).min(n.saturating_sub(d.size));
        }
        centred = dims_out;
        &centred
    } else {
        &geometry.dims_out
    };
    let mut arr = convert_roi(pool, src, dims_out, config)?;

    let single_color = is_rgb(src) && geometry.slots[2].is_some_and(|c| arr.dims[c].size == 1);
    if single_color || config.collapse_dims {
        // C's loop (NDPluginROI.cpp:203-214) drops size-1 dimensions while
        // more than one is left, so an all-1 output keeps its last
        // dimension, offset and binning included.
        let mut i = 0;
        while i < arr.dims.len() && arr.dims.len() > 1 {
            if arr.dims[i].size == 1 {
                arr.dims.remove(i);
            } else {
                i += 1;
            }
        }
    }
    if single_color {
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        arr.attributes.add(NDAttribute::new_static(
            "ColorMode",
            "Color mode",
            NDAttrSource::Driver,
            NDAttrValue::Int32(ad_core_rs::color::NDColorMode::Mono as i32),
        ));
    }
    Some(arr)
}

/// Per-dimension param reasons.
#[derive(Default, Clone, Copy)]
pub struct ROIDimParams {
    pub min: usize,
    pub size: usize,
    pub bin: usize,
    pub reverse: usize,
    pub enable: usize,
    pub auto_size: usize,
    pub max_size: usize,
}

/// Param reasons for all ROI params.
#[derive(Default)]
pub struct ROIParams {
    pub dims: [ROIDimParams; 3],
    pub enable_scale: usize,
    pub scale: usize,
    pub data_type: usize,
    pub collapse_dims: usize,
    pub name: usize,
    /// The base `NDArraySizeX/Y/Z`, which ROI sets from its output.
    pub array_size: [usize; 3],
}

/// Pure ROI processing logic.
pub struct ROIProcessor {
    config: Mutex<ROIConfig>,
    params: ROIParams,
}

impl ROIProcessor {
    pub fn new(config: ROIConfig) -> Self {
        Self {
            config: Mutex::new(config),
            params: ROIParams::default(),
        }
    }

    /// Access the registered ROI param reasons.
    pub fn params(&self) -> &ROIParams {
        &self.params
    }

    /// NDPluginROI.cpp:219-224: zero all three, then each axis the output
    /// has. C indexes the output by the input's `userDims` even after
    /// collapseDims dropped axes, reading the wrong axis or past `ndims`
    /// (RGB1 single color: X gets Y's size, Y reads `dims[2]` of a 2-D
    /// array). A collapsed output is read in order instead.
    fn push_array_sizes(
        &self,
        updates: &mut Vec<ParamUpdate>,
        output: &NDArray,
        input_ndims: usize,
        slots: [Option<usize>; 3],
    ) {
        let ndims = output.dims.len();
        for (i, reason) in self.params.array_size.into_iter().enumerate() {
            let axis = if ndims == input_ndims {
                slots[i]
            } else {
                Some(i)
            };
            let size = match axis.and_then(|a| output.dims.get(a)) {
                Some(d) if i < ndims => d.size,
                _ => 0,
            };
            updates.push(ParamUpdate::int32(reason, size as i32));
        }
    }
}

impl NDPluginProcess for ROIProcessor {
    const ASYN_FLAGS: asyn_rs::port::PortFlags = asyn_rs::port::PortFlags {
        destructible: true,
        ..ad_core_rs::plugin::runtime::ASYN_MULTIDEVICE
    };
    // NDPluginROI.cpp:313-314, the same mask for both.
    const INTERFACE_MASK: InterfaceMask = InterfaceMask::INT32_ARRAY
        .or(InterfaceMask::FLOAT64_ARRAY)
        .or(InterfaceMask::GENERIC_POINTER);
    const INTERRUPT_MASK: InterfaceMask = Self::INTERFACE_MASK;

    /// C `NDPluginROI::writeInt32` keeps the base class status and adds its
    /// own line (`"%s:%s: function=%d %s, value=%d\n"`, NDPluginROI.cpp:271-273).
    fn validate_int32(
        &self,
        reason: usize,
        _addr: i32,
        value: i32,
        verdict: ad_core_rs::plugin::runtime::WriteVerdict<i32>,
        params: &mut ad_core_rs::plugin::runtime::WritePort<'_>,
    ) -> ad_core_rs::plugin::runtime::WriteOutcome<i32> {
        let refused = matches!(
            verdict,
            ad_core_rs::plugin::runtime::WriteVerdict::Refuse { .. }
        );
        let outcome = ad_core_rs::plugin::runtime::WriteOutcome::from(verdict);
        if !refused {
            return outcome;
        }
        let name = params.params.param_name(reason).unwrap_or("");
        outcome.print(
            asyn_rs::trace::TraceMask::ERROR,
            format!("NDPluginROI:writeInt32: function={reason} {name}, value={value}\n"),
        )
    }

    fn process_array(&self, array: &Arc<NDArray>, pool: &NDArrayPool) -> ProcessResult {
        let mut updates = Vec::new();
        // C reads the ROI geometry under the port lock and releases it before
        // extracting (NDPluginROI.cpp:140), so the extraction runs on a clone.
        let mut guard = self.config.lock();
        let geometry = RoiGeometry::new(array, &guard);
        // NDPluginROI.cpp:105-131: MaxSize is the size of the dimension the
        // axis controls, 0 past the frame's rank; an enabled axis posts its
        // clamped geometry. Min and Size keep the request (C
        // requestedOffset_/requestedSize_); Bin has none, C reads the clamped
        // param back next frame.
        for (k, dim_params) in self.params.dims.iter().enumerate() {
            let (dim_size, (offset, size, bin)) = geometry.axes[k];
            updates.push(ParamUpdate::int32(dim_params.max_size, dim_size as i32));
            if geometry.slots[k].is_some() && guard.dims[k].enable {
                guard.dims[k].bin = bin;
                updates.push(ParamUpdate::int32(dim_params.min, offset as i32));
                updates.push(ParamUpdate::int32(dim_params.size, size as i32));
                updates.push(ParamUpdate::int32(dim_params.bin, bin as i32));
            }
        }
        let config = guard.clone();
        drop(guard);
        match extract_roi_with(pool, array, &geometry, &config) {
            Some(roi_arr) => {
                self.push_array_sizes(&mut updates, &roi_arr, array.dims.len(), geometry.slots);
                ProcessResult {
                    output_arrays: [Arc::new(roi_arr)].into(),
                    param_updates: updates,
                    scatter: false,
                    addressed: vec![],
                    trace: vec![],
                    counted: true,
                }
            }
            None => ProcessResult::sink(updates),
        }
    }

    fn plugin_type(&self) -> &str {
        "NDPluginROI"
    }

    fn register_params(
        &mut self,
        base: &mut PortDriverBase,
    ) -> Result<(), asyn_rs::error::AsynError> {
        // NDPluginROI.cpp's constructor sets only PluginType; the geometry
        // and scaling params are left to their PINI records.
        let dim_names = ["DIM0", "DIM1", "DIM2"];
        for (i, prefix) in dim_names.iter().enumerate() {
            self.params.dims[i].min =
                base.create_param(&format!("{prefix}_MIN"), ParamType::Int32)?;
            self.params.dims[i].size =
                base.create_param(&format!("{prefix}_SIZE"), ParamType::Int32)?;
            self.params.dims[i].bin =
                base.create_param(&format!("{prefix}_BIN"), ParamType::Int32)?;
            self.params.dims[i].reverse =
                base.create_param(&format!("{prefix}_REVERSE"), ParamType::Int32)?;
            self.params.dims[i].enable =
                base.create_param(&format!("{prefix}_ENABLE"), ParamType::Int32)?;
            self.params.dims[i].auto_size =
                base.create_param(&format!("{prefix}_AUTO_SIZE"), ParamType::Int32)?;
            self.params.dims[i].max_size =
                base.create_param(&format!("{prefix}_MAX_SIZE"), ParamType::Int32)?;
        }
        self.params.enable_scale = base.create_param("ENABLE_SCALE", ParamType::Int32)?;
        self.params.scale = base.create_param("SCALE_VALUE", ParamType::Float64)?;
        self.params.data_type = base.create_param("ROI_DATA_TYPE", ParamType::Int32)?;
        self.params.collapse_dims = base.create_param("COLLAPSE_DIMS", ParamType::Int32)?;
        self.params.name = base.create_param("NAME", ParamType::Octet)?;
        self.params.array_size =
            ad_core_rs::params::ndarray_driver::NDArrayDriverParams::array_size_reasons(base)?;

        Ok(())
    }

    fn on_param_change(
        &self,
        reason: usize,
        snapshot: &PluginParamSnapshot,
    ) -> ad_core_rs::plugin::runtime::ParamChangeResult {
        let p = &self.params;
        let mut config = self.config.lock();
        for i in 0..3 {
            // C copies Min and Size into a size_t (NDPluginROI.cpp:87-95), so
            // its MAX(.., 0) is a no-op: -1 becomes the last pixel or the rest
            // of the frame. They clamp to 0 here (C bug not copied).
            if reason == p.dims[i].min {
                config.dims[i].min = snapshot.value.as_i32().max(0) as usize;
                return ad_core_rs::plugin::runtime::ParamChangeResult::empty();
            }
            if reason == p.dims[i].size {
                config.dims[i].size = snapshot.value.as_i32().max(0) as usize;
                return ad_core_rs::plugin::runtime::ParamChangeResult::empty();
            }
            if reason == p.dims[i].bin {
                config.dims[i].bin = snapshot.value.as_i32().max(1) as usize;
                return ad_core_rs::plugin::runtime::ParamChangeResult::empty();
            }
            if reason == p.dims[i].reverse {
                config.dims[i].reverse = snapshot.value.as_i32() != 0;
                return ad_core_rs::plugin::runtime::ParamChangeResult::empty();
            }
            if reason == p.dims[i].enable {
                config.dims[i].enable = snapshot.value.as_i32() != 0;
                return ad_core_rs::plugin::runtime::ParamChangeResult::empty();
            }
            if reason == p.dims[i].auto_size {
                config.dims[i].auto_size = snapshot.value.as_i32() != 0;
                return ad_core_rs::plugin::runtime::ParamChangeResult::empty();
            }
        }
        if reason == p.enable_scale {
            config.enable_scale = snapshot.value.as_i32() != 0;
        } else if reason == p.scale {
            config.scale = snapshot.value.as_f64();
        } else if reason == p.data_type {
            let v = snapshot.value.as_i32();
            config.data_type = if v < 0 {
                None
            } else {
                NDDataType::from_ordinal(v as u8)
            };
        } else if reason == p.collapse_dims {
            config.collapse_dims = snapshot.value.as_i32() != 0;
        }
        ad_core_rs::plugin::runtime::ParamChangeResult::empty()
    }
}

/// Create an ROI plugin runtime, returning the handle and param reasons.
pub fn create_roi_runtime(
    claim: &asyn_rs::registry::PortClaim,
    max_memory: usize,
    queue_size: i32,
    blocking_callbacks: i32,
    source: impl Into<ArraySource>,
    wiring: Arc<ad_core_rs::plugin::wiring::WiringRegistry>,
    threads: ad_core_rs::plugin::runtime::PluginThreads,
) -> (
    ad_core_rs::plugin::runtime::PluginRuntimeHandle,
    ROIParams,
    std::thread::JoinHandle<()>,
) {
    let processor = ROIProcessor::new(ROIConfig::default());
    let (handle, jh) = ad_core_rs::plugin::runtime::create_plugin_runtime(
        claim,
        processor,
        max_memory,
        queue_size,
        blocking_callbacks,
        source,
        wiring,
        threads,
    );
    // Recreate param layout on a scratch PortDriverBase to get matching reasons.
    let params = {
        let mut base = asyn_rs::port::PortDriverBase::new(
            "_scratch_",
            1,
            asyn_rs::port::PortFlags::default(),
            asyn_rs::port::InterfaceMask::NONE,
            asyn_rs::port::InterfaceMask::NONE,
        );
        let _ = ad_core_rs::params::ndarray_driver::NDArrayDriverParams::create(&mut base);
        let _ = ad_core_rs::plugin::params::PluginBaseParams::create(&mut base);
        let mut p = ROIParams::default();
        let dim_names = ["DIM0", "DIM1", "DIM2"];
        for (i, prefix) in dim_names.iter().enumerate() {
            p.dims[i].min = base
                .create_param(&format!("{prefix}_MIN"), asyn_rs::param::ParamType::Int32)
                .unwrap();
            p.dims[i].size = base
                .create_param(&format!("{prefix}_SIZE"), asyn_rs::param::ParamType::Int32)
                .unwrap();
            p.dims[i].bin = base
                .create_param(&format!("{prefix}_BIN"), asyn_rs::param::ParamType::Int32)
                .unwrap();
            p.dims[i].reverse = base
                .create_param(
                    &format!("{prefix}_REVERSE"),
                    asyn_rs::param::ParamType::Int32,
                )
                .unwrap();
            p.dims[i].enable = base
                .create_param(
                    &format!("{prefix}_ENABLE"),
                    asyn_rs::param::ParamType::Int32,
                )
                .unwrap();
            p.dims[i].auto_size = base
                .create_param(
                    &format!("{prefix}_AUTO_SIZE"),
                    asyn_rs::param::ParamType::Int32,
                )
                .unwrap();
            p.dims[i].max_size = base
                .create_param(
                    &format!("{prefix}_MAX_SIZE"),
                    asyn_rs::param::ParamType::Int32,
                )
                .unwrap();
        }
        p.enable_scale = base
            .create_param("ENABLE_SCALE", asyn_rs::param::ParamType::Int32)
            .unwrap();
        p.scale = base
            .create_param("SCALE_VALUE", asyn_rs::param::ParamType::Float64)
            .unwrap();
        p.data_type = base
            .create_param("ROI_DATA_TYPE", asyn_rs::param::ParamType::Int32)
            .unwrap();
        p.collapse_dims = base
            .create_param("COLLAPSE_DIMS", asyn_rs::param::ParamType::Int32)
            .unwrap();
        p.name = base
            .create_param("NAME", asyn_rs::param::ParamType::Octet)
            .unwrap();
        p
    };
    (handle, params, jh)
}

#[cfg(test)]
mod tests {
    use super::*;
    use ad_core_rs::ndarray::NDDataView;

    /// `"%s:%s: function=%d %s, value=%d\n"` (NDPluginROI.cpp:271-273).
    #[test]
    fn a_refused_base_write_stays_refused_with_c_line() {
        use ad_core_rs::plugin::runtime::WriteVerdict;
        let proc = ROIProcessor::new(ROIConfig::default());
        let mut base = asyn_rs::port::PortDriverBase::new(
            "T",
            1,
            Default::default(),
            asyn_rs::port::InterfaceMask::NONE,
            asyn_rs::port::InterfaceMask::NONE,
        );
        let threads = base
            .create_param("NUM_THREADS", asyn_rs::param::ParamType::Int32)
            .unwrap();
        let clamp = WriteVerdict::Refuse {
            keep: 1,
            message: String::new(),
        };
        let out = proc.validate_int32(
            threads,
            0,
            98,
            clamp.clone(),
            &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
        );
        assert_eq!(out.verdict, clamp);
        assert_eq!(
            out.trace,
            vec![(
                asyn_rs::trace::TraceMask::ERROR,
                format!("NDPluginROI:writeInt32: function={threads} NUM_THREADS, value=98\n")
            )]
        );
        let out = proc.validate_int32(
            threads,
            0,
            1,
            WriteVerdict::Accept(1),
            &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
        );
        assert!(out.trace.is_empty());
    }

    #[test]
    fn test_runtime_leaves_the_roi_controls_to_the_database() {
        // NDPluginROI.cpp's constructor sets only PluginType.
        let (handle, p, _jh) = create_roi_runtime(
            &asyn_rs::asyn_record::claim_port("ROI_INIT").unwrap(),
            1_000_000,
            1,
            0,
            "",
            Arc::new(ad_core_rs::plugin::wiring::WiringRegistry::new()),
            ad_core_rs::plugin::runtime::DEFAULT_PLUGIN_THREADS,
        );
        let port = handle.port_runtime().port_handle();
        for d in &p.dims {
            for reason in [d.min, d.size, d.bin, d.reverse, d.enable, d.auto_size] {
                assert!(port.read_int32_blocking(reason, 0).is_err());
            }
        }
        for reason in [p.enable_scale, p.data_type, p.collapse_dims] {
            assert!(port.read_int32_blocking(reason, 0).is_err());
        }
        assert!(port.read_float64_blocking(p.scale, 0).is_err());
    }

    /// NDPluginDriver.cpp:225-231 posts the input's begin fields, not the
    /// ROI output's.
    #[test]
    fn the_rbvs_describe_the_input_not_the_roi() {
        let mut input = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(6)],
            NDDataType::UInt16,
        );
        input.unique_id = 41;
        let mut config = ROIConfig::default();
        config.dims[0].size = 1;
        config.dims[1].size = 6;
        config.data_type = Some(NDDataType::Float32);
        config.collapse_dims = true;
        let got = crate::test_util::begin_params("ROI_BEGIN", ROIProcessor::new(config), &input);
        assert_eq!(got.n_dimensions, 2);
        assert_eq!(got.data_type, NDDataType::UInt16 as i32);
        assert_eq!(got.unique_id, 41);
    }

    /// NDPluginROI.cpp:219-224 sets X/Y/Z from the output and never the
    /// total ArraySize. A single RGB1 color collapses to a 2-D output, read
    /// in order rather than by the input's userDims.
    #[test]
    fn the_array_sizes_describe_the_roi() {
        let mut rgb1 = NDArray::new(
            vec![
                NDDimension::new(3),
                NDDimension::new(8),
                NDDimension::new(6),
            ],
            NDDataType::UInt8,
        );
        rgb1.attributes
            .add(ad_core_rs::attributes::NDAttribute::new_static(
                "ColorMode",
                "Color mode",
                ad_core_rs::attributes::NDAttrSource::Driver,
                ad_core_rs::attributes::NDAttrValue::Int32(
                    ad_core_rs::color::NDColorMode::RGB1 as i32,
                ),
            ));
        let mut config = ROIConfig::default();
        config.dims[0].enable = true;
        config.dims[0].size = 5;
        config.dims[1].enable = false;
        config.dims[2].enable = false;
        let mut single = config.clone();
        single.dims[2].enable = true;
        single.dims[2].size = 1;
        assert_eq!(
            crate::test_util::array_sizes("ROI_SIZES", ROIProcessor::new(config), &[rgb1.clone()]),
            [[5, 6, 3, 0]]
        );
        assert_eq!(
            crate::test_util::array_sizes("ROI_SIZES_1", ROIProcessor::new(single), &[rgb1]),
            [[5, 6, 0, 0]]
        );
    }

    fn pool() -> std::sync::Arc<NDArrayPool> {
        NDArrayPool::new(0)
    }

    /// The ROI output is a pool array, and the next frame reuses its buffer
    /// once the first one is dropped.
    #[test]
    fn roi_output_comes_from_the_pool_and_is_reused() {
        let pool = pool();
        let mut arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for (i, x) in v.iter_mut().enumerate() {
                *x = i as u8;
            }
        }
        let mut config = ROIConfig::default();
        config.dims[0].enable = true;
        config.dims[0].min = 2;
        config.dims[0].size = 4;
        config.dims[1].enable = true;
        config.dims[1].min = 2;
        config.dims[1].size = 4;

        let first = extract_roi(&pool, &arr, &config).unwrap();
        assert_eq!(first.pool_id(), pool.id());
        assert_eq!(pool.num_alloc_buffers(), 1);
        let ptr = first.data().as_u8_slice().as_ptr();
        drop(first);

        let second = extract_roi(&pool, &arr, &config).unwrap();
        assert_eq!(second.data().as_u8_slice().as_ptr(), ptr);
        assert_eq!(pool.num_alloc_buffers(), 1);
        assert_eq!(second.data().as_u8_slice()[0], 2 + 2 * 8);
    }

    fn make_4x4_u8() -> NDArray {
        let mut arr = NDArray::new(
            vec![NDDimension::new(4), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for i in 0..16 {
                v[i] = i as u8;
            }
        }
        arr
    }

    #[test]
    fn test_r9_66_disabled_dimension_is_not_binned() {
        // R9-66. C's per-axis loop decides offset/size/binning together from the
        // Enable flag, and the DISABLED branch forces all three
        // (NDPluginROI.cpp:98-102): offset = 0, size = the full axis, binning = 1.
        // A leftover DimNBin > 1 on a disabled axis is therefore ignored by C. The
        // port resolved offset/size through resolve_axis but re-derived the binning
        // outside it, straight from the config, so a disabled axis was still binned:
        // a shrunken axis of bin-sums instead of the full-resolution axis.
        let arr = make_4x4_u8();
        let mut config = ROIConfig::default();
        // Dim0 disabled, but with stale min/size/bin left over from an earlier ROI.
        config.dims[0] = ROIDimConfig {
            min: 2,
            size: 1,
            bin: 2,
            reverse: false,
            enable: false,
            auto_size: false,
        };
        config.dims[1] = ROIDimConfig {
            min: 0,
            size: 4,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };

        let roi = extract_roi(&pool(), &arr, &config).unwrap();
        // Disabled → the whole 4-wide axis at full resolution, NOT 4/2 == 2 bins,
        // and the stale min = 2 is ignored.
        assert_eq!(roi.dims[0].size, 4, "disabled axis keeps its full size");
        assert_eq!(roi.dims[1].size, 4);
        if let NDDataView::U8(v) = roi.data().view() {
            // Row 0 of the source, unbinned and unoffset: 0,1,2,3.
            assert_eq!(&v[0..4], &[0, 1, 2, 3], "disabled axis must not bin-sum");
        } else {
            panic!("expected U8");
        }

        // Boundary: the SAME stale bin on an ENABLED axis must still bin (C :96-97),
        // so the fix is keyed on Enable and has not simply dropped binning.
        config.dims[0].enable = true;
        config.dims[0].min = 0;
        config.dims[0].auto_size = true; // size = full axis, bin = 2
        let roi = extract_roi(&pool(), &arr, &config).unwrap();
        assert_eq!(
            roi.dims[0].size, 2,
            "enabled axis with bin=2 halves the axis"
        );
        if let NDDataView::U8(v) = roi.data().view() {
            // Row 0 binned by 2: 0+1 = 1, 2+3 = 5.
            assert_eq!(&v[0..2], &[1, 5], "enabled axis bin-sums");
        } else {
            panic!("expected U8");
        }
    }

    #[test]
    fn test_r9_66_disabled_color_axis_is_not_binned() {
        // The 3-D path took the binning from the config too (roi.rs:216-218).
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        use ad_core_rs::color::NDColorMode;

        // RGB1: dims are [color, x, y].
        let mut arr = NDArray::new(
            vec![
                NDDimension::new(3),
                NDDimension::new(4),
                NDDimension::new(2),
            ],
            NDDataType::UInt8,
        );
        arr.attributes.add(NDAttribute::new_static(
            "ColorMode",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(NDColorMode::RGB1 as i32),
        ));
        let mut config = ROIConfig::default();
        // Dim2 is the COLOR axis (userDims[2] = colorDim): disabled, stale bin = 3.
        config.dims[2] = ROIDimConfig {
            min: 0,
            size: 3,
            bin: 3,
            reverse: false,
            enable: false,
            auto_size: false,
        };
        for i in 0..2 {
            config.dims[i] = ROIDimConfig {
                min: 0,
                size: 0,
                bin: 1,
                reverse: false,
                enable: true,
                auto_size: true,
            };
        }

        let roi = extract_roi(&pool(), &arr, &config).unwrap();
        // Disabled colour axis: all 3 planes survive, unbinned. With the stale
        // bin = 3 applied it would have collapsed to a single summed plane.
        assert_eq!(
            roi.dims[0].size, 3,
            "disabled colour axis keeps all 3 planes"
        );
        assert_eq!(roi.dims[1].size, 4);
        assert_eq!(roi.dims[2].size, 2);
    }

    #[test]
    fn test_extract_sub_region() {
        let arr = make_4x4_u8();
        let mut config = ROIConfig::default();
        config.dims[0] = ROIDimConfig {
            min: 1,
            size: 2,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        config.dims[1] = ROIDimConfig {
            min: 1,
            size: 2,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };

        let roi = extract_roi(&pool(), &arr, &config).unwrap();
        assert_eq!(roi.dims[0].size, 2);
        assert_eq!(roi.dims[1].size, 2);
        if let NDDataView::U8(v) = roi.data().view() {
            // row 1, cols 1-2: [5,6], row 2, cols 1-2: [9,10]
            assert_eq!(v[0], 5);
            assert_eq!(v[1], 6);
            assert_eq!(v[2], 9);
            assert_eq!(v[3], 10);
        }
    }

    #[test]
    fn test_binning_2x2() {
        let arr = make_4x4_u8();
        let mut config = ROIConfig::default();
        config.dims[0] = ROIDimConfig {
            min: 0,
            size: 4,
            bin: 2,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        config.dims[1] = ROIDimConfig {
            min: 0,
            size: 4,
            bin: 2,
            reverse: false,
            enable: true,
            auto_size: false,
        };

        let roi = extract_roi(&pool(), &arr, &config).unwrap();
        assert_eq!(roi.dims[0].size, 2);
        assert_eq!(roi.dims[1].size, 2);
        if let NDDataView::U8(v) = roi.data().view() {
            // top-left 2x2: sum = 0+1+4+5 = 10 (C++ sums, not averages)
            assert_eq!(v[0], 10);
        }
    }

    #[test]
    fn test_reverse() {
        let arr = make_4x4_u8();
        let mut config = ROIConfig::default();
        config.dims[0] = ROIDimConfig {
            min: 0,
            size: 4,
            bin: 1,
            reverse: true,
            enable: true,
            auto_size: false,
        };
        config.dims[1] = ROIDimConfig {
            min: 0,
            size: 1,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };

        let roi = extract_roi(&pool(), &arr, &config).unwrap();
        if let NDDataView::U8(v) = roi.data().view() {
            assert_eq!(v[0], 3);
            assert_eq!(v[1], 2);
            assert_eq!(v[2], 1);
            assert_eq!(v[3], 0);
        }
    }

    #[test]
    fn test_collapse_dims() {
        let arr = make_4x4_u8();
        let mut config = ROIConfig::default();
        config.dims[0] = ROIDimConfig {
            min: 0,
            size: 4,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        config.dims[1] = ROIDimConfig {
            min: 0,
            size: 1,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        config.collapse_dims = true;

        let roi = extract_roi(&pool(), &arr, &config).unwrap();
        assert_eq!(roi.dims.len(), 1);
        assert_eq!(roi.dims[0].size, 4);
    }

    #[test]
    fn test_scale() {
        let arr = make_4x4_u8();
        let mut config = ROIConfig::default();
        config.dims[0] = ROIDimConfig {
            min: 0,
            size: 2,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        config.dims[1] = ROIDimConfig {
            min: 0,
            size: 1,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        config.enable_scale = true;
        config.scale = 2.0;

        let roi = extract_roi(&pool(), &arr, &config).unwrap();
        if let NDDataView::U8(v) = roi.data().view() {
            // C++: scale is a divisor
            assert_eq!(v[0], 0); // 0 / 2 = 0
            assert_eq!(v[1], 0); // 1 / 2 = 0.5 → 0
        }
    }

    #[test]
    fn test_type_convert() {
        let arr = make_4x4_u8();
        let mut config = ROIConfig::default();
        config.dims[0] = ROIDimConfig {
            min: 0,
            size: 2,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        config.dims[1] = ROIDimConfig {
            min: 0,
            size: 1,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        config.data_type = Some(NDDataType::UInt16);

        let roi = extract_roi(&pool(), &arr, &config).unwrap();
        assert_eq!(roi.data().data_type(), NDDataType::UInt16);
    }

    // --- New ROIProcessor tests ---

    #[test]
    fn test_roi_processor() {
        let mut config = ROIConfig::default();
        config.dims[0] = ROIDimConfig {
            min: 1,
            size: 2,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        config.dims[1] = ROIDimConfig {
            min: 1,
            size: 2,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };

        let proc = ROIProcessor::new(config);
        let pool = NDArrayPool::new(1_000_000);

        let arr = make_4x4_u8();
        let result = proc.process_array(&Arc::new(arr), &pool);
        assert_eq!(result.output_arrays.len(), 1);
        assert_eq!(result.output_arrays[0].dims[0].size, 2);
        assert_eq!(result.output_arrays[0].dims[1].size, 2);
    }

    #[test]
    fn test_r9_67_max_size_uses_the_user_dims_mapping() {
        // R9-67. C reports DimNMaxSize as `pArray->dims[userDims[N]].size` with
        // `userDims = {xDim, yDim, colorDim}` (NDPluginROI.cpp:80-82, :111/:120/:129),
        // i.e. the LOGICAL axis ROI dim N controls. The port indexed the physical
        // dims slot N, so on an RGB1 array (`[color, x, y]`) Dim0MaxSize reported
        // the colour axis (3) instead of the image width, and every DimNMaxSize
        // was rotated one slot — the operator's ROI limits described the wrong axes.
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        use ad_core_rs::color::NDColorMode;
        use asyn_rs::port::InterfaceMask;
        use asyn_rs::port::{PortDriverBase, PortFlags};

        // RGB1: dims = [color=3, x=8, y=5]; xDim=1, yDim=2, colorDim=0.
        let mut arr = NDArray::new(
            vec![
                NDDimension::new(3),
                NDDimension::new(8),
                NDDimension::new(5),
            ],
            NDDataType::UInt8,
        );
        arr.attributes.add(NDAttribute::new_static(
            "ColorMode",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(NDColorMode::RGB1 as i32),
        ));

        let mut proc = ROIProcessor::new(ROIConfig::default());
        let mut base = PortDriverBase::new(
            "R9_67",
            1,
            PortFlags::default(),
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        );
        ad_core_rs::params::ndarray_driver::NDArrayDriverParams::create(&mut base).unwrap();
        proc.register_params(&mut base).unwrap();
        let reasons = [
            proc.params().dims[0].max_size,
            proc.params().dims[1].max_size,
            proc.params().dims[2].max_size,
        ];

        let pool = NDArrayPool::new(1_000_000);
        let result = proc.process_array(&Arc::new(arr), &pool);
        let max_size = |reason: usize| {
            result
                .param_updates
                .iter()
                .find_map(|u| match u {
                    ParamUpdate::Int32 {
                        reason: r, value, ..
                    } if *r == reason => Some(*value),
                    _ => None,
                })
                .expect("MaxSize update")
        };

        assert_eq!(
            max_size(reasons[0]),
            8,
            "Dim0MaxSize is the X axis (dims[1])"
        );
        assert_eq!(
            max_size(reasons[1]),
            5,
            "Dim1MaxSize is the Y axis (dims[2])"
        );
        assert_eq!(
            max_size(reasons[2]),
            3,
            "Dim2MaxSize is the colour axis (dims[0])"
        );

        // Control: on a mono 2-D array userDims = {0, 1, 0} and the logical and
        // physical indices coincide, so the readback is unchanged — and Dim2, past
        // ndims, stays 0 (C zeroes all three at :106-108 and only overrides within
        // ndims).
        let arr2d = NDArray::new(
            vec![NDDimension::new(6), NDDimension::new(4)],
            NDDataType::UInt8,
        );
        let result = proc.process_array(&Arc::new(arr2d), &pool);
        let max_size = |reason: usize| {
            result
                .param_updates
                .iter()
                .find_map(|u| match u {
                    ParamUpdate::Int32 {
                        reason: r, value, ..
                    } if *r == reason => Some(*value),
                    _ => None,
                })
                .expect("MaxSize update")
        };
        assert_eq!(max_size(reasons[0]), 6);
        assert_eq!(max_size(reasons[1]), 4);
        assert_eq!(max_size(reasons[2]), 0);
    }

    /// NDPluginROI.cpp:113-115 `setIntegerParam(NDPluginROIDim0Min,
    /// (int)pDim->offset); ... Size ... Bin` — enabled axes only.
    #[test]
    fn process_posts_the_clamped_geometry_as_c_process_callbacks_does() {
        use asyn_rs::port::InterfaceMask;
        use asyn_rs::port::{PortDriverBase, PortFlags};
        let mut config = ROIConfig::default();
        config.dims[0] = ROIDimConfig {
            min: 10,
            size: 100,
            bin: 5,
            ..Default::default()
        };
        config.dims[1] = ROIDimConfig {
            min: 1,
            size: 2,
            bin: 5,
            ..Default::default()
        };
        config.dims[2].enable = false;
        let mut proc = ROIProcessor::new(config);
        let mut base = PortDriverBase::new(
            "ROI",
            1,
            PortFlags::default(),
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        );
        ad_core_rs::params::ndarray_driver::NDArrayDriverParams::create(&mut base).unwrap();
        proc.register_params(&mut base).unwrap();
        let pool = NDArrayPool::new(1_000_000);
        let posted = |result: &ProcessResult, reason: usize| {
            result.param_updates.iter().find_map(|u| match u {
                ParamUpdate::Int32 {
                    reason: r, value, ..
                } if *r == reason => Some(*value),
                _ => None,
            })
        };
        let frame = || {
            Arc::new(NDArray::new(
                vec![NDDimension::new(8), NDDimension::new(6)],
                NDDataType::UInt8,
            ))
        };
        let r = proc.process_array(&frame(), &pool);
        let d = proc.params().dims;
        // offset MIN(10, 8-1) = 7, size MIN(100, 8-7) = 1, bin MIN(5, 1) = 1.
        assert_eq!(
            [d[0].min, d[0].size, d[0].bin].map(|i| posted(&r, i)),
            [Some(7), Some(1), Some(1)]
        );
        assert_eq!(
            [d[1].min, d[1].size, d[1].bin].map(|i| posted(&r, i)),
            [Some(1), Some(2), Some(2)]
        );
        // :127 `if (pArray->ndims > 2)` and :130 `if (enableDim[2])`.
        assert_eq!(posted(&r, d[2].min), None);

        // The clamped bin is what the next frame reads; the offset keeps the
        // request, so a wider frame gets it back.
        let wide = Arc::new(NDArray::new(
            vec![NDDimension::new(20), NDDimension::new(6)],
            NDDataType::UInt8,
        ));
        let r = proc.process_array(&wide, &pool);
        assert_eq!(
            [d[0].min, d[0].size, d[0].bin].map(|i| posted(&r, i)),
            [Some(10), Some(10), Some(1)]
        );
    }

    #[test]
    fn a_frame_with_no_dimensions_is_dropped() {
        let pool = NDArrayPool::new(1_000_000);
        let arr = NDArray::new(vec![], NDDataType::UInt8);
        assert!(extract_roi(&pool, &arr, &ROIConfig::default()).is_none());
        let r = ROIProcessor::new(ROIConfig::default()).process_array(&Arc::new(arr), &pool);
        assert!(r.output_arrays.is_empty());
    }

    /// C runs one per-axis loop over `userDims` for every rank
    /// (NDPluginROI.cpp:80-103, 174): a 1-D frame gets its Dim0 cut, and a
    /// non-RGB 3-D frame its Dim2 cut, with the readbacks and ArraySize
    /// describing the output.
    #[test]
    fn one_geometry_cuts_1d_and_3d_mono_frames() {
        use asyn_rs::port::{InterfaceMask, PortDriverBase, PortFlags};
        let mut config = ROIConfig::default();
        config.dims[0] = ROIDimConfig {
            min: 2,
            size: 4,
            ..Default::default()
        };
        config.dims[1].size = 1000;
        config.dims[2] = ROIDimConfig {
            min: 1,
            size: 2,
            ..Default::default()
        };
        let mut proc = ROIProcessor::new(config);
        let mut base = PortDriverBase::new(
            "ROI_RANKS",
            1,
            PortFlags::default(),
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        );
        ad_core_rs::params::ndarray_driver::NDArrayDriverParams::create(&mut base).unwrap();
        proc.register_params(&mut base).unwrap();
        let pool = NDArrayPool::new(1_000_000);
        let posted = |result: &ProcessResult, reason: usize| {
            result.param_updates.iter().find_map(|u| match u {
                ParamUpdate::Int32 {
                    reason: r, value, ..
                } if *r == reason => Some(*value),
                _ => None,
            })
        };
        let sizes = proc.params().array_size;

        let mut line = NDArray::new(vec![NDDimension::new(8)], NDDataType::UInt8);
        if let NDDataViewMut::U8(v) = line.data_mut().view_mut() {
            v.iter_mut().enumerate().for_each(|(i, x)| *x = i as u8);
        }
        let r = proc.process_array(&Arc::new(line), &pool);
        assert_eq!(r.output_arrays.len(), 1, "1-D frame passed on");
        let out = &r.output_arrays[0];
        assert_eq!(out.dims.iter().map(|d| d.size).collect::<Vec<_>>(), [4]);
        assert_eq!(out.data().as_u8_slice(), &[2, 3, 4, 5]);
        assert_eq!(sizes.map(|s| posted(&r, s)), [Some(4), Some(0), Some(0)]);

        let mut cube = NDArray::new(
            vec![
                NDDimension::new(4),
                NDDimension::new(3),
                NDDimension::new(5),
            ],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = cube.data_mut().view_mut() {
            v.iter_mut()
                .enumerate()
                .for_each(|(i, x)| *x = (i / 12) as u8);
        }
        let r = proc.process_array(&Arc::new(cube), &pool);
        let out = &r.output_arrays[0];
        assert_eq!(
            out.dims.iter().map(|d| d.size).collect::<Vec<_>>(),
            [2, 3, 2]
        );
        assert_eq!(out.data().as_u8_slice()[0], 1, "starts at z = 1");
        let d2 = proc.params().dims[2];
        assert_eq!(
            [d2.min, d2.size, d2.max_size].map(|i| posted(&r, i)),
            [Some(1), Some(2), Some(5)]
        );
        assert_eq!(sizes.map(|s| posted(&r, s)), [Some(2), Some(3), Some(2)]);
    }

    /// C collapses while more than one dimension is left
    /// (NDPluginROI.cpp:203-214): a 1x1 output keeps its last dimension with
    /// the ROI offset, not a fresh one.
    #[test]
    fn collapse_of_an_all_one_output_keeps_the_last_dimension() {
        let mut config = ROIConfig::default();
        config.dims[0] = ROIDimConfig {
            min: 2,
            size: 1,
            ..Default::default()
        };
        config.dims[1] = ROIDimConfig {
            min: 3,
            size: 1,
            ..Default::default()
        };
        config.collapse_dims = true;
        let roi = extract_roi(&pool(), &make_4x4_u8(), &config).unwrap();
        let dims: Vec<_> = (roi.dims.iter())
            .map(|d| (d.size, d.offset, d.binning, d.reverse))
            .collect();
        assert_eq!(dims, [(1, 3, 1, false)]);
    }

    // --- Auto-size / dim-disable / autocenter tests ---

    #[test]
    fn test_auto_size() {
        // 4x4 image, min_x=1 with auto_size => size_x = 4-1 = 3
        let arr = make_4x4_u8();
        let mut config = ROIConfig::default();
        config.dims[0] = ROIDimConfig {
            min: 1,
            size: 0,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: true,
        };
        config.dims[1] = ROIDimConfig {
            min: 0,
            size: 0,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: true,
        };

        let roi = extract_roi(&pool(), &arr, &config).unwrap();
        // C++: autoSize sets size = dimSize, then size = MIN(size, dimSize -
        // offset). With offset_x = 1 the X size clamps to 4 - 1 = 3; the Y
        // dimension with offset 0 stays at the full 4.
        assert_eq!(roi.dims[0].size, 3);
        assert_eq!(roi.dims[1].size, 4);
    }

    #[test]
    fn test_dim_disable() {
        // Disabled dim uses full range: min=0, size=src_dim
        let arr = make_4x4_u8();
        let mut config = ROIConfig::default();
        config.dims[0] = ROIDimConfig {
            min: 2,
            size: 1,
            bin: 1,
            reverse: false,
            enable: false,
            auto_size: false,
        };
        config.dims[1] = ROIDimConfig {
            min: 0,
            size: 4,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };

        let roi = extract_roi(&pool(), &arr, &config).unwrap();
        // X dim disabled, so full range: size=4
        assert_eq!(roi.dims[0].size, 4);
        assert_eq!(roi.dims[1].size, 4);
    }

    #[test]
    fn test_autocenter_peak() {
        // Create 8x8 image with a peak at (6, 5)
        let mut arr = NDArray::new(
            vec![NDDimension::new(8), NDDimension::new(8)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for i in 0..64 {
                v[i] = 1;
            }
            // Place peak at x=6, y=5
            v[5 * 8 + 6] = 255;
        }

        let mut config = ROIConfig::default();
        config.dims[0] = ROIDimConfig {
            min: 0,
            size: 4,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        config.dims[1] = ROIDimConfig {
            min: 0,
            size: 4,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        config.autocenter = AutoCenter::PeakPosition;

        let roi = extract_roi(&pool(), &arr, &config).unwrap();
        assert_eq!(roi.dims[0].size, 4);
        assert_eq!(roi.dims[1].size, 4);

        // ROI should be centered on peak (6,5) with size 4x4
        // min_x = 6 - 4/2 = 4, clamped to min(4, 8-4)=4
        // min_y = 5 - 4/2 = 3, clamped to min(3, 8-4)=3
        // So ROI covers x=[4..8), y=[3..7) and the peak at (6,5) should be inside
        // In the ROI, the peak is at local (6-4, 5-3) = (2, 2)
        if let NDDataView::U8(v) = roi.data().view() {
            assert_eq!(v[2 * 4 + 2], 255); // peak at local (2,2)
        }
    }

    /// Both searches against the element loops they replaced, on every
    /// element type, with the rows that show the seeding rule: a NaN in a
    /// row's first slot, a NaN mid-row, a tie across rows, and a frame that
    /// sums to nothing.
    #[test]
    fn centroid_and_peak_match_the_element_loops() {
        fn reference(v: &[f64], x: usize, y: usize) -> ((usize, usize), (usize, usize)) {
            let (mut cx, mut cy, mut total) = (0.0f64, 0.0f64, 0.0f64);
            let (mut max_val, mut max_x, mut max_y) = (f64::NEG_INFINITY, 0, 0);
            for (iy, row) in v[..(x * y).min(v.len())].chunks(x).enumerate() {
                let mut row_total = 0.0;
                for (ix, &val) in row.iter().enumerate() {
                    row_total += val;
                    cx += val * ix as f64;
                    if val > max_val {
                        max_val = val;
                        max_x = ix;
                        max_y = iy;
                    }
                }
                total += row_total;
                cy += row_total * iy as f64;
            }
            let centroid = if total > 0.0 {
                ((cx / total) as usize, (cy / total) as usize)
            } else {
                (x / 2, y / 2)
            };
            (centroid, (max_x, max_y))
        }
        let (x, y) = (37usize, 5usize);
        let base: Vec<f64> = (0..x * y)
            .map(|i| ((i as u32).wrapping_mul(2_654_435_761) >> 25) as f64)
            .collect();
        let mut frames = vec![("plain", base.clone())];
        let mut tie = base.clone();
        tie[1 * x + 3] = 200.0;
        tie[3 * x + 9] = 200.0;
        tie[3 * x + 30] = 200.0;
        frames.push(("tie", tie));
        let mut nan_first = base.clone();
        nan_first[2 * x] = f64::NAN;
        nan_first[2 * x + 5] = 300.0;
        frames.push(("nan first", nan_first));
        let mut nan_mid = base.clone();
        nan_mid[2 * x + 17] = f64::NAN;
        frames.push(("nan mid", nan_mid));
        frames.push(("zero", vec![0.0; x * y]));
        frames.push(("short", base[..x * 3 + 11].to_vec()));
        for (name, f) in &frames {
            let want = reference(f, x, y);
            let cast = |b: NDDataBuffer| {
                let got = (find_centroid_2d(&b, x, y), find_peak_2d(&b, x, y));
                (b.data_type(), got)
            };
            let ints = !f.iter().any(|v| v.is_nan());
            let mut cases = vec![
                cast(NDDataBuffer::from_vec::<f64>(f.clone())),
                cast(NDDataBuffer::from_vec::<f32>(
                    f.iter().map(|&v| v as f32).collect(),
                )),
            ];
            if ints {
                cases.push(cast(NDDataBuffer::from_vec::<u8>(
                    f.iter().map(|&v| v as u8).collect(),
                )));
                cases.push(cast(NDDataBuffer::from_vec::<i16>(
                    f.iter().map(|&v| v as i16).collect(),
                )));
                cases.push(cast(NDDataBuffer::from_vec::<u32>(
                    f.iter().map(|&v| v as u32).collect(),
                )));
                cases.push(cast(NDDataBuffer::from_vec::<i64>(
                    f.iter().map(|&v| v as i64).collect(),
                )));
                cases.push(cast(NDDataBuffer::from_vec::<u64>(
                    f.iter().map(|&v| v as u64).collect(),
                )));
            }
            for (t, got) in cases {
                assert_eq!(got, want, "{name} as {t:?}");
            }
        }
    }

    #[test]
    fn test_offset_clamp_to_last_column() {
        // Regression: an offset equal to the dim size must clamp to dimSize-1
        // and still produce a 1-pixel ROI (C++ MIN(offset, dimSize-1)),
        // instead of collapsing to an empty sink.
        let arr = make_4x4_u8();
        let mut config = ROIConfig::default();
        // min == src_x (4): one past the last valid index.
        config.dims[0] = ROIDimConfig {
            min: 4,
            size: 10,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        config.dims[1] = ROIDimConfig {
            min: 0,
            size: 1,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        let roi = extract_roi(&pool(), &arr, &config).unwrap();
        // offset clamps to 3, size clamps to 4-3 = 1.
        assert_eq!(roi.dims[0].size, 1);
        if let NDDataView::U8(v) = roi.data().view() {
            assert_eq!(v[0], 3); // last column of row 0
        }
    }

    #[test]
    fn test_bin_larger_than_roi_clamps() {
        // Regression: a bin larger than the ROI is clamped to the ROI size
        // (C++ MIN(binning, size)), yielding a 1-pixel output instead of a
        // None sink.
        let arr = make_4x4_u8();
        let mut config = ROIConfig::default();
        config.dims[0] = ROIDimConfig {
            min: 0,
            size: 2,
            bin: 99, // far larger than the ROI
            reverse: false,
            enable: true,
            auto_size: false,
        };
        config.dims[1] = ROIDimConfig {
            min: 0,
            size: 1,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        let roi = extract_roi(&pool(), &arr, &config).unwrap();
        // bin clamps to size 2 => out_x = 2/2 = 1.
        assert_eq!(roi.dims[0].size, 1);
        if let NDDataView::U8(v) = roi.data().view() {
            // sum of the 2-pixel bin: 0 + 1 = 1
            assert_eq!(v[0], 1);
        }
    }

    /// 2x2 RGB1 image: index = y*6 + x*3 + c, value = 100*y + 10*x + c.
    fn make_rgb1_2x2() -> NDArray {
        use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        let mut arr = NDArray::new(
            vec![
                NDDimension::new(3),
                NDDimension::new(2),
                NDDimension::new(2),
            ],
            NDDataType::UInt8,
        );
        arr.attributes.add(NDAttribute::new_static(
            "ColorMode",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(ad_core_rs::color::NDColorMode::RGB1 as i32),
        ));
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            for y in 0..2 {
                for x in 0..2 {
                    for c in 0..3 {
                        v[y * 6 + x * 3 + c] = (100 * y + 10 * x + c) as u8;
                    }
                }
            }
        }
        arr
    }

    #[test]
    fn test_roi_3d_rgb1_x_subregion() {
        // ROI on an RGB1 image: Dim0 selects X, the color axis is preserved.
        let arr = make_rgb1_2x2();
        let mut config = ROIConfig::default();
        // X: take only column 1.
        config.dims[0] = ROIDimConfig {
            min: 1,
            size: 1,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        config.dims[1] = ROIDimConfig {
            min: 0,
            size: 2,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        config.dims[2] = ROIDimConfig {
            min: 0,
            size: 3,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        let roi = extract_roi(&pool(), &arr, &config).unwrap();
        // RGB1 layout: dims = [color=3, x=1, y=2].
        assert_eq!(roi.dims[0].size, 3);
        assert_eq!(roi.dims[1].size, 1);
        assert_eq!(roi.dims[2].size, 2);
        if let NDDataView::U8(v) = roi.data().view() {
            // pixel (x=1,y=0) channels => 10,11,12
            assert_eq!(&v[0..3], &[10, 11, 12]);
            // pixel (x=1,y=1) channels => 110,111,112
            assert_eq!(&v[3..6], &[110, 111, 112]);
        } else {
            panic!("not u8");
        }
    }

    #[test]
    fn test_adp18_3d_rgb_honors_output_data_type() {
        // A 3-D RGB ROI with ROI_DATA_TYPE set must convert the output, like
        // the 2-D path (C NDPluginROI.cpp:144,166-174). The old 3-D path kept
        // the source type regardless of config.data_type.
        let arr = make_rgb1_2x2();
        let mut config = ROIConfig::default();
        config.dims[0] = ROIDimConfig {
            min: 0,
            size: 2,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        config.dims[1] = ROIDimConfig {
            min: 0,
            size: 2,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        config.dims[2] = ROIDimConfig {
            min: 0,
            size: 3,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        config.data_type = Some(NDDataType::UInt16);

        let roi = extract_roi(&pool(), &arr, &config).unwrap();
        assert_eq!(roi.data().data_type(), NDDataType::UInt16);
        // RGB1 dims preserved: [color=3, x=2, y=2].
        assert_eq!(roi.dims[0].size, 3);
        assert_eq!(roi.dims[1].size, 2);
        assert_eq!(roi.dims[2].size, 2);
        // Values preserved through the widening conversion: pixel (0,0) = 0,1,2.
        if let NDDataView::U16(v) = roi.data().view() {
            assert_eq!(&v[0..3], &[0, 1, 2]);
        } else {
            panic!("not u16");
        }
    }

    #[test]
    fn test_adp19_single_color_collapses_to_2d_mono() {
        use ad_core_rs::color::NDColorMode;
        // Select a single color plane (channel 1) of an RGB1 image. C forces
        // collapseDims and sets ColorMode=Mono (NDPluginROI.cpp:177-215), so
        // the output is a 2-D mono [x,y] array, not a 3-D RGB1 with a size-1
        // color axis.
        let arr = make_rgb1_2x2();
        let mut config = ROIConfig::default();
        config.dims[0] = ROIDimConfig {
            min: 0,
            size: 2,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        config.dims[1] = ROIDimConfig {
            min: 0,
            size: 2,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        config.dims[2] = ROIDimConfig {
            min: 1,
            size: 1,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };

        let roi = extract_roi(&pool(), &arr, &config).unwrap();
        // Collapsed to 2-D [x=2, y=2].
        assert_eq!(roi.dims.len(), 2);
        assert_eq!(roi.dims[0].size, 2);
        assert_eq!(roi.dims[1].size, 2);
        // ColorMode forced to Mono.
        let cm = roi
            .attributes
            .get("ColorMode")
            .and_then(|a| a.value.as_i64())
            .unwrap();
        assert_eq!(cm, NDColorMode::Mono as i64);
        // Channel-1 value of pixel (x,y) = 100*y + 10*x + 1, in [x,y] order.
        if let NDDataView::U8(v) = roi.data().view() {
            assert_eq!(v, &[1, 11, 101, 111]);
        } else {
            panic!("not u8");
        }
    }
    // ---- R7-62: C truncating casts, not Rust saturating `as` ----

    /// C `NDPluginROI.cpp:174` (no scaling) calls
    /// `pNDArrayPool->convert(pArray, &pOutput, dataType, dims)`, whose
    /// `convertDim` kernel accumulates the bin sum **in the output type**
    /// (`*pDOut += (dataTypeOut)*pDIn`, NDArrayPool.cpp:465). A UInt8 image of
    /// 100s binned 3x3 sums to 900, which wraps: 900 % 256 == 132. The port
    /// must not saturate to 255.
    #[test]
    fn test_bin_sum_wraps_modulo_output_type() {
        let mut arr = NDArray::new(
            vec![NDDimension::new(3), NDDimension::new(3)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            v.iter_mut().for_each(|p| *p = 100);
        }

        let mut config = ROIConfig {
            enable_scale: false,
            ..Default::default()
        };
        for d in 0..2 {
            config.dims[d] = ROIDimConfig {
                min: 0,
                size: 3,
                bin: 3,
                reverse: false,
                enable: true,
                auto_size: false,
            };
        }

        let roi = extract_roi(&pool(), &arr, &config).unwrap();
        if let NDDataView::U8(v) = roi.data().view() {
            assert_eq!(v[0], 132, "900 % 256 == 132 (C wraps), not 255");
        } else {
            panic!("not u8");
        }
    }

    /// The EnableScale path (C `NDPluginROI.cpp:160-171`) is the *only* one
    /// that escapes the wrap: it converts to Float64 first, so the 3x3 bin of
    /// 100s sums exactly to 900, and 900/9 == 100 lands in UInt8 unwrapped.
    #[test]
    fn test_bin_sum_with_scale_uses_float64_intermediate() {
        let mut arr = NDArray::new(
            vec![NDDimension::new(3), NDDimension::new(3)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            v.iter_mut().for_each(|p| *p = 100);
        }

        let mut config = ROIConfig {
            enable_scale: true,
            scale: 9.0,
            ..Default::default()
        };
        for d in 0..2 {
            config.dims[d] = ROIDimConfig {
                min: 0,
                size: 3,
                bin: 3,
                reverse: false,
                enable: true,
                auto_size: false,
            };
        }

        let roi = extract_roi(&pool(), &arr, &config).unwrap();
        if let NDDataView::U8(v) = roi.data().view() {
            assert_eq!(v[0], 100, "900/9 via the Float64 path");
        } else {
            panic!("not u8");
        }
    }

    /// A non-scale ROI with a narrowing output type converts through the same
    /// C cast: UInt16 300 -> UInt8 is 300 % 256 == 44, not a clamp to 255.
    #[test]
    fn test_narrowing_output_type_wraps() {
        let mut arr = NDArray::new(
            vec![NDDimension::new(2), NDDimension::new(1)],
            NDDataType::UInt16,
        );
        if let NDDataViewMut::U16(v) = arr.data_mut().view_mut() {
            v[0] = 300;
            v[1] = 70;
        }

        let mut config = ROIConfig {
            data_type: Some(NDDataType::UInt8),
            ..Default::default()
        };
        config.dims[0] = ROIDimConfig {
            min: 0,
            size: 2,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };
        config.dims[1] = ROIDimConfig {
            min: 0,
            size: 1,
            bin: 1,
            reverse: false,
            enable: true,
            auto_size: false,
        };

        let roi = extract_roi(&pool(), &arr, &config).unwrap();
        assert_eq!(roi.data().data_type(), NDDataType::UInt8);
        if let NDDataView::U8(v) = roi.data().view() {
            assert_eq!(v[0], 44, "(epicsUInt8)300 == 44");
            assert_eq!(v[1], 70);
        } else {
            panic!("not u8");
        }
    }

    /// C `NDPluginROI.cpp:174` binning into a WIDER output type accumulates in
    /// that wider type: UInt8 100s, 3x3 bin, ROIDataType=UInt16 -> 900 (no
    /// wrap). The port must not sum in the source type and then widen.
    #[test]
    fn test_bin_sum_accumulates_in_the_output_type() {
        let mut arr = NDArray::new(
            vec![NDDimension::new(3), NDDimension::new(3)],
            NDDataType::UInt8,
        );
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            v.iter_mut().for_each(|p| *p = 100);
        }

        let mut config = ROIConfig {
            data_type: Some(NDDataType::UInt16),
            ..Default::default()
        };
        for d in 0..2 {
            config.dims[d] = ROIDimConfig {
                min: 0,
                size: 3,
                bin: 3,
                reverse: false,
                enable: true,
                auto_size: false,
            };
        }

        let roi = extract_roi(&pool(), &arr, &config).unwrap();
        if let NDDataView::U16(v) = roi.data().view() {
            assert_eq!(v[0], 900, "the bin sum accumulates in UInt16");
        } else {
            panic!("not u16");
        }
    }
}
