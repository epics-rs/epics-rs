use asyn_rs::port::InterfaceMask;
use std::sync::Arc;

use crate::par_util;
use ad_core_rs::error::ADResult;
use ad_core_rs::ndarray::{NDArray, NDDataType};
use ad_core_rs::ndarray_pool::NDArrayPool;
use ad_core_rs::plugin::runtime::{NDPluginProcess, ProcessResult};
use parking_lot::Mutex;

/// Recursive filter configuration matching C++ NDPluginProcess.
///
/// The C++ filter uses a single filter buffer and numFiltered-dependent coefficients:
///
/// Reset:
///
/// ```text
/// filter[i] = rOffset + rc1*filter[i] + rc2*data[i]
/// ```
///
/// Normal operation (after numFiltered is incremented):
///
/// ```text
/// O1 = oScale * (oc1 + oc2/numFiltered)
/// O2 = oScale * (oc3 + oc4/numFiltered)
/// F1 = fScale * (fc1 + fc2/numFiltered)
/// F2 = fScale * (fc3 + fc4/numFiltered)
/// data[i]   = oOffset + O1*filter[i] + O2*data[i]
/// filter[i] = fOffset + F1*filter[i] + F2*data[i]
/// ```
#[derive(Debug, Clone)]
pub struct FilterConfig {
    /// Number of frames to average before auto-reset (if enabled).
    pub num_filter: usize,
    /// Automatically reset the filter when num_filtered reaches num_filter.
    pub auto_reset: bool,
    /// Output every N frames (0 = every frame).
    pub filter_callbacks: usize,
    /// Output coefficients [OC1, OC2, OC3, OC4].
    pub oc: [f64; 4],
    /// Filter coefficients [FC1, FC2, FC3, FC4].
    pub fc: [f64; 4],
    /// Reset coefficients [RC1, RC2].
    pub rc: [f64; 2],
    /// Reset offset (C++ rOffset).
    pub r_offset: f64,
    /// Output offset.
    pub o_offset: f64,
    /// Output scale.
    pub o_scale: f64,
    /// Filter offset.
    pub f_offset: f64,
    /// Filter scale.
    pub f_scale: f64,
}

impl Default for FilterConfig {
    fn default() -> Self {
        Self {
            num_filter: 1,
            auto_reset: false,
            filter_callbacks: 0,
            oc: [1.0, 0.0, 0.0, 0.0], // simple passthrough
            fc: [1.0, 0.0, 0.0, 0.0],
            rc: [1.0, 0.0],
            r_offset: 0.0,
            o_offset: 0.0,
            o_scale: 1.0,
            f_offset: 0.0,
            f_scale: 1.0,
        }
    }
}

/// Process plugin operations applied sequentially to an NDArray.
#[derive(Debug, Clone)]
pub struct ProcessConfig {
    pub enable_background: bool,
    pub enable_flat_field: bool,
    pub enable_offset_scale: bool,
    pub offset: f64,
    pub scale: f64,
    pub enable_low_clip: bool,
    pub low_clip_thresh: f64,
    pub low_clip_value: f64,
    pub enable_high_clip: bool,
    pub high_clip_thresh: f64,
    pub high_clip_value: f64,
    pub scale_flat_field: f64,
    pub enable_filter: bool,
    pub filter: FilterConfig,
    pub output_type: Option<NDDataType>,
    /// One-shot flag: compute offset/scale automatically from the next input
    /// array (C++ `NDPluginProcessAutoOffsetScale`). Cleared after it runs.
    pub auto_offset_scale_pending: bool,
    /// Read-only status: whether a valid background is loaded.
    pub valid_background: bool,
    /// Read-only status: whether a valid flat field is loaded.
    pub valid_flat_field: bool,
}

impl Default for ProcessConfig {
    fn default() -> Self {
        Self {
            enable_background: false,
            enable_flat_field: false,
            enable_offset_scale: false,
            offset: 0.0,
            scale: 1.0,
            enable_low_clip: false,
            low_clip_thresh: 0.0,
            low_clip_value: 0.0,
            enable_high_clip: false,
            high_clip_thresh: 100.0,
            high_clip_value: 100.0,
            scale_flat_field: 255.0,
            enable_filter: false,
            filter: FilterConfig::default(),
            output_type: None,
            auto_offset_scale_pending: false,
            valid_background: false,
            valid_flat_field: false,
        }
    }
}

/// C++ `pNDArrayPool->convert(pArray, &pOut, NDFloat64)` reduced to what the
/// background / flat-field buffers actually need: the elements as f64.
fn elements_as_f64(array: &NDArray) -> Vec<f64> {
    array.data().to_f64_vec()
}

/// The values auto offset/scale arms; C sets them with LowClipThresh 0 and
/// the three Enable flags 1 (NDPluginProcess.cpp:243-249).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AutoArmed {
    pub scale: f64,
    pub offset: f64,
    pub high_clip_thresh: f64,
}

/// State for the process plugin (holds background, flat field, and filter state).
///
/// Matches the C++ NDPluginProcess which uses a single `pFilter` array.
pub struct ProcessState {
    pub config: ProcessConfig,
    /// C's `pBackground`. Behind an `Arc` so a frame can carry it out of the
    /// state lock for the price of a refcount bump: it is a frame-sized
    /// `f64` buffer (2 MB at 512x512), so cloning it per frame to escape the
    /// lock would cost more than the lock did.
    pub background: Option<Arc<Vec<f64>>>,
    /// C's `pFlatField`; `Arc` for the same reason as [`ProcessState::background`].
    pub flat_field: Option<Arc<Vec<f64>>>,
    /// Single filter buffer (equivalent to C++ `pFilter`).
    ///
    /// Invariant (NDPluginProcess.cpp:182-187): this buffer is dropped **only**
    /// when its element count no longer matches the incoming frame. No
    /// parameter write may free it — a requested reset re-seeds the contents in
    /// place via the RC coefficients, it does not discard them.
    pub filter_state: Option<Vec<f64>>,
    /// Number of frames filtered since last reset.
    pub num_filtered: usize,
    /// Pending `ResetFilter` request (C++ local `resetFilter`, read from the
    /// parameter at NDPluginProcess.cpp:73 and cleared at :91-93). Consumed by
    /// [`ProcessState::process`], which is the only owner allowed to act on it.
    reset_filter_pending: bool,
    /// C++ `this->pArrays[0]`: the plugin's most recent **output** array, cached
    /// by `NDPluginDriver::endProcessCallbacks` (NDPluginDriver.cpp:262-277) —
    /// fully processed and already in the output data type, NOT the raw input.
    ///
    /// This is what SaveBackground/SaveFlatField copy
    /// (NDPluginProcess.cpp:292, :301), so it must exist as real state; there is
    /// no way to answer "save the current array" from an input frame.
    ///
    /// Invariant: written only by [`ProcessState::process`], and only on the path
    /// that actually emits an array — a filter-suppressed frame leaves C's
    /// `doCallbacks = 0`, so `endProcessCallbacks` never runs and `pArrays[0]`
    /// keeps the previous output.
    last_output: Option<Arc<NDArray>>,
}

/// C's recursive-filter term: `if (coef) acc += coef * term`
/// (NDPluginProcess.cpp:206-207 and :221-225 — all six terms of the filter are
/// written this way).
///
/// The guard is not an optimisation, it is semantics: `0.0 * NaN` and
/// `0.0 * inf` are NaN in IEEE-754, so multiplying an unused term by a zero
/// coefficient does NOT drop it — it poisons the sum. C's `if` drops it. That
/// matters most for `filter[]`, which feeds the next frame: one non-finite
/// sample (a Float64/Float32 input carrying NaN, or an inf produced by a large
/// coefficient) makes every later output NaN for as long as the filter lives,
/// even with the filter coefficients set to zero to disable that term.
///
/// `coef != 0.0` is exactly C's truth test on a double: false for `+0.0` and
/// `-0.0`, true for everything else including NaN.
#[inline]
fn accumulate(acc: f64, coef: f64, term: f64) -> f64 {
    if coef != 0.0 { acc + coef * term } else { acc }
}

impl ProcessState {
    pub fn new(config: ProcessConfig) -> Self {
        Self {
            config,
            background: None,
            flat_field: None,
            filter_state: None,
            num_filtered: 0,
            reset_filter_pending: false,
            last_output: None,
        }
    }

    /// The plugin's last output array — C++ `this->pArrays[0]`. `None` until the
    /// first frame is emitted.
    pub fn last_output(&self) -> Option<&NDArray> {
        self.last_output.as_deref()
    }

    /// C++ `NDPluginProcess::writeInt32(NDPluginProcessSaveBackground)`
    /// (NDPluginProcess.cpp:287-298), performed **synchronously on the parameter
    /// write**, not deferred to the next frame:
    ///
    /// ```text
    /// setIntegerParam(SaveBackground, 0);
    /// if (pBackground) pBackground->release();
    /// pBackground = NULL;
    /// setIntegerParam(ValidBackground, 0);
    /// if (pArrays[0]) {
    ///     convert(pArrays[0], &pBackground, NDFloat64);
    ///     nBackgroundElements = arrayInfo.nElements;
    ///     setIntegerParam(ValidBackground, 1);
    /// }
    /// ```
    ///
    /// So the old buffer is dropped and ValidBackground cleared even when there
    /// is no array to save from, and the source is the last OUTPUT array — the
    /// one this plugin already emitted, in the output data type.
    pub fn save_background(&mut self) {
        let saved = self
            .last_output
            .as_ref()
            .map(|a| Arc::new(elements_as_f64(a)));
        self.config.valid_background = saved.is_some();
        self.background = saved;
    }

    /// C++ `NDPluginProcess::writeInt32(NDPluginProcessSaveFlatField)`
    /// (NDPluginProcess.cpp:299-310) — the SaveBackground sequence above, on the
    /// flat-field buffer.
    pub fn save_flat_field(&mut self) {
        let saved = self
            .last_output
            .as_ref()
            .map(|a| Arc::new(elements_as_f64(a)));
        self.config.valid_flat_field = saved.is_some();
        self.flat_field = saved;
    }

    /// Auto-calculate offset and scale from `array`, the frame's input, for
    /// an output of `out_type` (NDPluginProcess.cpp:238-249): scale =
    /// maxScale / (maxValue - minValue), offset = -minValue, with maxScale
    /// from the output array's element width; offset/scale and both clips are
    /// switched on. Returns what it armed, for the frame to post as C does.
    pub fn auto_offset_scale(
        &mut self,
        array: &NDArray,
        out_type: NDDataType,
    ) -> Option<AutoArmed> {
        // An empty frame arms from C's 0 and 1 (NDPluginProcess.cpp:157-163).
        let (mut min_val, mut max_val) = if array.data().is_empty() {
            (0.0, 1.0)
        } else {
            (f64::MAX, f64::MIN)
        };
        ad_core_rs::with_buffer!(array.data(), |v| {
            for &e in v.iter() {
                let v = ad_core_rs::pixel_cast::PixelCast::to_f64(e);
                if v < min_val {
                    min_val = v;
                }
                if v > max_val {
                    max_val = v;
                }
            }
        });
        let range = max_val - min_val;
        // A constant frame makes C divide by zero and arm scale = inf
        // (NDPluginProcess.cpp:241); it arms nothing here (C bug not copied).
        if range > 0.0 {
            let max_scale = 2.0f64.powi(out_type.element_size() as i32 * 8) - 1.0;
            self.config.scale = max_scale / range;
            self.config.offset = -min_val;
            self.config.enable_offset_scale = true;
            self.config.enable_low_clip = true;
            self.config.low_clip_thresh = 0.0;
            self.config.enable_high_clip = true;
            self.config.high_clip_thresh = max_scale;
            Some(AutoArmed {
                scale: self.config.scale,
                offset: self.config.offset,
                high_clip_thresh: max_scale,
            })
        } else {
            None
        }
    }

    /// Request a filter reset on the next processed frame.
    ///
    /// This is the `ResetFilter` parameter write. C only clears the PV
    /// (NDPluginProcess.cpp:90-92) and lets `processCallbacks` act on the local
    /// flag; `pFilter` keeps its contents, so the reset formula at :204-209
    /// (`newFilter = rOffset + rc1*filter[i] + rc2*data[i]`) evaluates against
    /// the **previous** filter buffer. Freeing the buffer here would make
    /// `filter[i] == data[i]` on the next frame and change the reinitialized
    /// value whenever `RC1 != 0`.
    pub fn reset_filter(&mut self) {
        self.reset_filter_pending = true;
    }

    /// Open a frame: consume the one-shot parameter requests, recompute the
    /// buffer validity flags and snapshot everything the element-wise pass
    /// reads.
    ///
    /// This is the only part of a frame that must run under the state lock. C
    /// does the same reads under the port lock and then releases at
    /// NDPluginProcess.cpp:139 -- "now that we are only doing things that
    /// don't involve memory other threads cannot access".
    fn begin_frame(&mut self, n: usize) -> ProcessFrame {
        // C reads the ResetFilter parameter once per frame and clears the PV
        // immediately (NDPluginProcess.cpp:73, :91-93) -- before the EnableFilter
        // block, so a reset requested while filtering is disabled is consumed
        // and lost. Take the flag here for the same reason.
        let reset_requested = self.reset_filter_pending;
        self.reset_filter_pending = false;

        // Auto offset/scale (one-shot): C MEASURES this frame's min/max and
        // ARMS scale/offset + clipping for the NEXT frame -- the trigger frame
        // itself is emitted with the pre-existing config, NOT the derived scale
        // (NDPluginProcess.cpp:164-178 only updates min/max; 238-250 arms the
        // params after the output array is built). The request stays set
        // until `finish_auto_offset_scale` clears it, as C's param does.
        let auto_offset_scale_now = self.config.auto_offset_scale_pending;

        // Recompute valid background / flat field each frame from the element
        // count (C NDPluginProcess.cpp:120-125): a saved buffer is usable only
        // when its length matches the current frame. A size mismatch
        // invalidates it -- the buffer is dropped entirely, never applied to a
        // matching prefix.
        self.config.valid_background = self.background.as_ref().is_some_and(|b| b.len() == n);
        self.config.valid_flat_field = self.flat_field.as_ref().is_some_and(|f| f.len() == n);

        ProcessFrame {
            config: self.config.clone(),
            background: self.background.clone(),
            flat_field: self.flat_field.clone(),
            reset_requested,
            auto_offset_scale_now,
        }
    }

    /// Stage 5, the recursive filter. The one stage that cannot run released:
    /// `filter_state` and `num_filtered` are shared state that every frame
    /// advances in order, so two frames running it concurrently would
    /// interleave into a filter buffer that is neither frame's.
    ///
    /// C does run this released -- it unlocks at NDPluginProcess.cpp:139 and
    /// touches `this->pFilter` and `this->numFiltered` at :181-229 with the
    /// lock down, which races its own filter state whenever `maxThreads > 1`.
    /// We keep the lock rather than reproduce that.
    ///
    /// Returns `false` when the frame is suppressed by `filter_callbacks`.
    fn run_filter(&mut self, frame: &ProcessFrame, values: &mut [f64]) -> bool {
        let n = values.len();
        // 5. Recursive filter (matching C++ NDPluginProcess algorithm)
        if frame.config.enable_filter {
            let fc = &frame.config.filter;

            // C++ NDPluginProcess.cpp:181-201. The filter buffer is released
            // ONLY on an element-count mismatch (:184); a fresh buffer is then
            // seeded from the current frame and forces a reset (:198).
            if let Some(ref f) = self.filter_state {
                if f.len() != n {
                    self.filter_state = None;
                }
            }

            let mut reset_filter = frame.reset_requested;
            if self.filter_state.is_none() {
                // No current filter array: seed it from this frame, reset (:188-199).
                self.filter_state = Some(values.to_vec());
                reset_filter = true;
            }
            if self.num_filtered >= fc.num_filter && fc.auto_reset {
                reset_filter = true;
            }

            let filter = self.filter_state.as_mut().unwrap();

            if reset_filter {
                // C++ NDPluginProcess.cpp:204-209:
                //   newFilter = rOffset;
                //   if (rc1) newFilter += rc1*filter[i];
                //   if (rc2) newFilter += rc2*data[i];
                let reset = FilterTerm {
                    offset: fc.r_offset,
                    c1: fc.rc[0],
                    c2: fc.rc[1],
                };
                reset.reset(filter, values);
                self.num_filtered = 0;
            }

            // Increment filtered count (C++: if (numFiltered < numFilter) numFiltered++)
            if self.num_filtered < fc.num_filter {
                self.num_filtered += 1;
            }

            // Compute effective coefficients (depend on numFiltered)
            let nf = self.num_filtered as f64;
            let out = FilterTerm {
                offset: fc.o_offset,
                c1: fc.o_scale * (fc.oc[0] + fc.oc[1] / nf),
                c2: fc.o_scale * (fc.oc[2] + fc.oc[3] / nf),
            };
            let next = FilterTerm {
                offset: fc.f_offset,
                c1: fc.f_scale * (fc.fc[0] + fc.fc[1] / nf),
                c2: fc.f_scale * (fc.fc[2] + fc.fc[3] / nf),
            };

            // C++ NDPluginProcess.cpp:219-227 doProcess:
            //   newData   = oOffset;
            //   if (O1) newData += O1 * filter[i];
            //   if (O2) newData += O2 * data[i];
            //   newFilter = fOffset;
            //   if (F1) newFilter += F1 * filter[i];
            //   if (F2) newFilter += F2 * data[i];
            //   data[i]   = newData;
            //   filter[i] = newFilter;
            // Both newData AND newFilter are computed from the ORIGINAL
            // data[i]; data[i] = newData is assigned only afterward. So the
            // filter-state update must use the original input, not new_data.
            FilterTerm::step(&out, &next, values, filter);

            // Suppress output if filterCallbacks is set and we haven't reached
            // numFilter. C++ sets doCallbacks = 0 and does NOT call
            // endProcessCallbacks — the frame is dropped, nothing goes
            // downstream (the unprocessed input is NOT forwarded).
            if fc.filter_callbacks > 0 && self.num_filtered != fc.num_filter {
                return false;
            }
        }

        true
    }

    /// Close a frame: arm auto offset/scale from it and cache the emitted
    /// array as C's `pArrays[0]`. Runs under the lock, on the emitting path
    /// only. Returns what auto offset/scale armed.
    fn end_frame(
        &mut self,
        frame: &ProcessFrame,
        src: &NDArray,
        arr: &Arc<NDArray>,
    ) -> Option<AutoArmed> {
        // Arm auto offset/scale from THIS frame's data for the NEXT frame
        // (C NDPluginProcess.cpp:238-250 runs after the output array is built).
        // Only on the emitted-output path: a suppressed frame produces no output
        // array, so C (pArrayOut == NULL) does not arm either.
        let armed = frame
            .auto_offset_scale_now
            .then(|| self.auto_offset_scale(src, arr.data().data_type()))
            .flatten();

        // C `endProcessCallbacks` caches the emitted array in pArrays[0]
        // (NDPluginDriver.cpp:262-277). It runs only on this path — a
        // filter-suppressed frame returned above and leaves the previous output
        // in place. This is the ONLY writer of `last_output`. The emitted
        // array is shared, not copied: it is immutable once built, and C
        // likewise keeps a reference (`pArray->reserve()`), not a copy.
        self.last_output = Some(Arc::clone(arr));
        armed
    }

    /// C clears AutoOffsetScale after a frame that read it once an output
    /// array exists (NDPluginProcess.cpp:263-265); until then every frame
    /// reads it again. Returns whether it was cleared.
    fn finish_auto_offset_scale(&mut self, frame: &ProcessFrame) -> bool {
        let done = frame.auto_offset_scale_now && self.last_output.is_some();
        if done {
            self.config.auto_offset_scale_pending = false;
        }
        done
    }

    /// Process an array through the configured pipeline.
    ///
    /// Returns `Some(output)` for a normal frame, or `None` when the frame is
    /// suppressed by the recursive-filter `filter_callbacks` setting (C++ sets
    /// `doCallbacks = 0` and the frame is dropped -- nothing goes downstream).
    /// Fails only when `pool` cannot supply the output buffer.
    ///
    /// This is the single-threaded composition. `process_array` drives the
    /// same steps itself so it can hold the state lock for `begin_frame`,
    /// `run_filter` and `end_frame` only.
    pub fn process(&mut self, pool: &NDArrayPool, src: &NDArray) -> ADResult<Option<Arc<NDArray>>> {
        let frame = self.begin_frame(src.data().len());
        if !frame.any_process() {
            // C still runs `endProcessCallbacks` on this path (it reaches
            // `doCallbacks` with `doCallbacks` still 1), so the output is
            // cached as pArrays[0] like any other frame. The arming half of
            // `end_frame` cannot fire here: `auto_offset_scale_now` is part of
            // `any_process`.
            let arr = Arc::new(frame.pass_through(pool, src)?);
            self.end_frame(&frame, src, &arr);
            return Ok(Some(arr));
        }
        let mut values = elements_as_f64(src);
        frame.apply_element_ops(&mut values);
        if !self.run_filter(&frame, &mut values) {
            self.finish_auto_offset_scale(&frame);
            return Ok(None);
        }
        let arr = Arc::new(frame.build_output(pool, src, &values)?);
        self.end_frame(&frame, src, &arr);
        self.finish_auto_offset_scale(&frame);
        Ok(Some(arr))
    }
}

/// Elements per chunk of the pooled element-wise pass.
const PAR_CHUNK: usize = 1 << 16;

/// Stages 1-4 of one frame with every switch resolved: each stage is present
/// or absent, and the two correction buffers are the slices the stage reads
/// at the same index as the value it corrects. One such set describes the
/// frame; `slice` cuts it down to a chunk of it.
struct ElementOps<'a> {
    /// Stage 1: background subtraction, `value -= bg[i]`.
    bg: Option<&'a [f64]>,
    /// Stage 2: flat-field normalization, `value *= scale / ff[i]` wherever
    /// `ff[i] != 0`: C's order (NDPluginProcess.cpp:172), which rounds
    /// differently from `value * scale / ff[i]`.
    ff: Option<(&'a [f64], f64)>,
    /// Stage 3: `value = (value + offset) * scale`.
    offset_scale: Option<(f64, f64)>,
    /// Stage 4, first half: `value > threshold` becomes the clip value.
    high_clip: Option<(f64, f64)>,
    /// Stage 4, second half: `value < threshold` becomes the clip value.
    /// C applies high-clip THEN low-clip (NDPluginProcess.cpp:175-176); when
    /// the two thresholds cross (high < low) the order changes the result.
    low_clip: Option<(f64, f64)>,
}

impl ElementOps<'_> {
    /// The same stages over `len` elements from `start`.
    fn slice(&self, start: usize, len: usize) -> ElementOps<'_> {
        ElementOps {
            bg: self.bg.map(|bg| &bg[start..start + len]),
            ff: self.ff.map(|(ff, scale)| (&ff[start..start + len], scale)),
            ..*self
        }
    }

    /// The stages over `values`, on vectors where the `simd` feature
    /// provides them.
    fn apply(&self, values: &mut [f64]) {
        #[cfg(feature = "simd")]
        fearless_simd::dispatch!(ad_core_rs::simd::level(), s => simd_kernels::element_ops(s, self, values));
        #[cfg(not(feature = "simd"))]
        self.apply_scalar(values);
    }

    /// The stages element by element: the scalar form, and the tail the
    /// vector kernel leaves.
    fn apply_scalar(&self, values: &mut [f64]) {
        for (i, v) in values.iter_mut().enumerate() {
            if let Some(bg) = self.bg {
                *v -= bg[i];
            }
            if let Some((ff, scale)) = self.ff {
                if ff[i] != 0.0 {
                    *v *= scale / ff[i];
                }
            }
            if let Some((offset, scale)) = self.offset_scale {
                *v = (*v + offset) * scale;
            }
            if let Some((thresh, clip)) = self.high_clip {
                if *v > thresh {
                    *v = clip;
                }
            }
            if let Some((thresh, clip)) = self.low_clip {
                if *v < thresh {
                    *v = clip;
                }
            }
        }
    }
}

/// One output of the recursive filter, `offset + c1 * filter[i] + c2 *
/// data[i]`, with C's guards: a zero coefficient contributes nothing at all
/// (NDPluginProcess.cpp:204-209, 219-227 test each coefficient before the
/// multiply), so a NaN or infinity in the buffer it would have multiplied
/// does not leak through as `0 * NaN`. The coefficients are the same for
/// every element of a frame, so the guards resolve once per frame here
/// rather than once per element.
#[derive(Clone, Copy)]
struct FilterTerm {
    offset: f64,
    c1: f64,
    c2: f64,
}

impl FilterTerm {
    /// The term for one element.
    #[inline(always)]
    fn at(&self, filter: f64, data: f64) -> f64 {
        accumulate(accumulate(self.offset, self.c1, filter), self.c2, data)
    }

    /// The reset, `filter[i] = term(filter[i], data[i])` for every element.
    fn reset(&self, filter: &mut [f64], values: &[f64]) {
        #[cfg(feature = "simd")]
        fearless_simd::dispatch!(ad_core_rs::simd::level(), s => simd_kernels::filter_reset(s, self, filter, values));
        #[cfg(not(feature = "simd"))]
        self.reset_scalar(filter, values);
    }

    fn reset_scalar(&self, filter: &mut [f64], values: &[f64]) {
        for (f, &d) in filter.iter_mut().zip(values) {
            *f = self.at(*f, d);
        }
    }

    /// The filter step: `data[i]` becomes `out`'s term and `filter[i]`
    /// `next`'s, both from the ORIGINAL `data[i]` and `filter[i]`.
    fn step(out: &Self, next: &Self, values: &mut [f64], filter: &mut [f64]) {
        #[cfg(feature = "simd")]
        fearless_simd::dispatch!(ad_core_rs::simd::level(), s => simd_kernels::filter_step(s, out, next, values, filter));
        #[cfg(not(feature = "simd"))]
        Self::step_scalar(out, next, values, filter);
    }

    fn step_scalar(out: &Self, next: &Self, values: &mut [f64], filter: &mut [f64]) {
        for (d, f) in values.iter_mut().zip(filter) {
            let new_data = out.at(*f, *d);
            let new_filter = next.at(*f, *d);
            *d = new_data;
            *f = new_filter;
        }
    }
}

/// [`ElementOps::apply_scalar`] and the two [`FilterTerm`] loops on explicit
/// vectors, one level per CPU the binary may run on. Every stage keeps the
/// scalar expression, operation for operation, so a frame comes out bit for
/// bit the same on either path: the flat-field guard is a lane select on
/// `ff == 0`, the clips are lane selects on the strict compares (a NaN
/// compares false and passes through, as in the scalar `if`), and the
/// filter's multiply and add stay separate rather than fused.
#[cfg(feature = "simd")]
mod simd_kernels {
    use super::{ElementOps, FilterTerm};
    use fearless_simd::{Simd, prelude::*};
    use fearless_simd_macros::simd;

    #[simd]
    pub(super) fn element_ops<S: Simd>(simd: S, ops: &ElementOps<'_>, values: &mut [f64]) {
        let n = S::f64s::LEN;
        let zero = S::f64s::splat(simd, 0.0);
        let ff_scale = S::f64s::splat(simd, ops.ff.map_or(0.0, |(_, s)| s));
        let (offset, scale) = ops.offset_scale.unwrap_or((0.0, 0.0));
        let (offset, scale) = (S::f64s::splat(simd, offset), S::f64s::splat(simd, scale));
        let (hi_thresh, hi_clip) = ops.high_clip.unwrap_or((0.0, 0.0));
        let (hi_thresh, hi_clip) = (
            S::f64s::splat(simd, hi_thresh),
            S::f64s::splat(simd, hi_clip),
        );
        let (lo_thresh, lo_clip) = ops.low_clip.unwrap_or((0.0, 0.0));
        let (lo_thresh, lo_clip) = (
            S::f64s::splat(simd, lo_thresh),
            S::f64s::splat(simd, lo_clip),
        );
        let len = values.len();
        let mut chunks = values.chunks_exact_mut(n);
        let mut base = 0;
        for c in &mut chunks {
            let mut v = S::f64s::from_slice(simd, c);
            if let Some(bg) = ops.bg {
                v -= S::f64s::from_slice(simd, &bg[base..base + n]);
            }
            if let Some((ff, _)) = ops.ff {
                let f = S::f64s::from_slice(simd, &ff[base..base + n]);
                v = f.simd_eq(zero).select(v, v * (ff_scale / f));
            }
            if ops.offset_scale.is_some() {
                v = (v + offset) * scale;
            }
            if ops.high_clip.is_some() {
                v = v.simd_gt(hi_thresh).select(hi_clip, v);
            }
            if ops.low_clip.is_some() {
                v = v.simd_lt(lo_thresh).select(lo_clip, v);
            }
            v.store_slice(c);
            base += n;
        }
        ops.slice(base, len - base)
            .apply_scalar(chunks.into_remainder());
    }

    /// `offset + c1 * filter + c2 * data` on vectors, a zero coefficient
    /// skipped as [`super::accumulate`] skips it.
    #[inline(always)]
    fn term<S: Simd>(simd: S, t: &FilterTerm, filter: S::f64s, data: S::f64s) -> S::f64s {
        let mut acc = S::f64s::splat(simd, t.offset);
        if t.c1 != 0.0 {
            acc += S::f64s::splat(simd, t.c1) * filter;
        }
        if t.c2 != 0.0 {
            acc += S::f64s::splat(simd, t.c2) * data;
        }
        acc
    }

    #[simd]
    pub(super) fn filter_reset<S: Simd>(
        simd: S,
        t: &FilterTerm,
        filter: &mut [f64],
        values: &[f64],
    ) {
        let n = S::f64s::LEN;
        let mut fs = filter.chunks_exact_mut(n);
        let mut ds = values.chunks_exact(n);
        for (f, d) in (&mut fs).zip(&mut ds) {
            let out = term(
                simd,
                t,
                S::f64s::from_slice(simd, f),
                S::f64s::from_slice(simd, d),
            );
            out.store_slice(f);
        }
        t.reset_scalar(fs.into_remainder(), ds.remainder());
    }

    #[simd]
    pub(super) fn filter_step<S: Simd>(
        simd: S,
        out: &FilterTerm,
        next: &FilterTerm,
        values: &mut [f64],
        filter: &mut [f64],
    ) {
        let n = S::f64s::LEN;
        let mut ds = values.chunks_exact_mut(n);
        let mut fs = filter.chunks_exact_mut(n);
        for (d, f) in (&mut ds).zip(&mut fs) {
            let data = S::f64s::from_slice(simd, d);
            let filt = S::f64s::from_slice(simd, f);
            term(simd, out, filt, data).store_slice(d);
            term(simd, next, filt, data).store_slice(f);
        }
        FilterTerm::step_scalar(out, next, ds.into_remainder(), fs.into_remainder());
    }
}

/// Everything one frame reads and nothing it writes: the tuning config, the
/// two correction buffers and the two one-shot requests it consumed.
///
/// C assembles exactly this set under the port lock -- the enable flags, the
/// `background`/`flatField` pointers and the two validity results -- and then
/// releases at NDPluginProcess.cpp:139 before touching a pixel. The buffers
/// ride in an `Arc` so carrying them out of the lock costs a refcount bump
/// rather than a copy of a frame-sized `f64` array.
struct ProcessFrame {
    config: ProcessConfig,
    background: Option<Arc<Vec<f64>>>,
    flat_field: Option<Arc<Vec<f64>>>,
    reset_requested: bool,
    auto_offset_scale_now: bool,
}

impl ProcessFrame {
    /// C's `anyProcess` (NDPluginProcess.cpp:132-138): does any stage actually
    /// touch a value this frame? A correction buffer counts only when it is
    /// both enabled AND valid for this frame, and `auto_offset_scale_now`
    /// counts because the trigger frame still has to be measured.
    ///
    /// When this is false the frame's output is the input converted to the
    /// output data type -- no f64 round-trip, no element pass, no filter.
    fn any_process(&self) -> bool {
        (self.config.enable_background && self.config.valid_background)
            || (self.config.enable_flat_field && self.config.valid_flat_field)
            || self.config.enable_offset_scale
            || self.auto_offset_scale_now
            || self.config.enable_high_clip
            || self.config.enable_low_clip
            || self.config.enable_filter
    }

    /// The `!anyProcess` output (NDPluginProcess.cpp:140-144): C converts the
    /// INPUT array -- not an f64 scratch copy -- straight to the output data
    /// type and jumps to the callbacks. Same-type output is then a buffer copy
    /// of the input, which is what `convert_type` does through `alloc_copy`.
    fn pass_through(&self, pool: &NDArrayPool, src: &NDArray) -> ADResult<NDArray> {
        let out_type = self.config.output_type.unwrap_or(src.data().data_type());
        pool.convert_type(src, out_type)
    }

    /// Stages 1-4, the element-wise pass. Reads only this snapshot, so it runs
    /// with the state lock released -- which is the whole point of taking the
    /// snapshot, since this is the frame-sized loop.
    fn apply_element_ops(&self, values: &mut [f64]) {
        // Stages 1-4: element-wise operations (background, flat field, offset+scale, clipping)
        // These can be combined into a single pass.
        let needs_element_ops = self.config.enable_background
            || self.config.enable_flat_field
            || self.config.enable_offset_scale
            || self.config.enable_low_clip
            || self.config.enable_high_clip;

        if needs_element_ops {
            // C only takes the background/flat-field pointer when the buffer is
            // BOTH enabled AND valid for this frame (NDPluginProcess.cpp:127-130).
            // bg.len() == n is guaranteed by the validity gate, and the stages
            // below index it directly (C subtracts background[i]
            // unconditionally for every element).
            let bg = if self.config.enable_background && self.config.valid_background {
                self.background.as_deref().map(Vec::as_slice)
            } else {
                None
            };
            let ff = if self.config.enable_flat_field && self.config.valid_flat_field {
                // C++: value *= scaleFlatField / flatField[i]
                // (NDPluginProcess.cpp:172). scaleFlatField is used directly
                // — there is no mean substitution when it is <= 0.
                self.flat_field
                    .as_deref()
                    .map(|ff| (ff.as_slice(), self.config.scale_flat_field))
            } else {
                None
            };
            let ops = ElementOps {
                bg,
                ff,
                offset_scale: self
                    .config
                    .enable_offset_scale
                    .then_some((self.config.offset, self.config.scale)),
                high_clip: self
                    .config
                    .enable_high_clip
                    .then_some((self.config.high_clip_thresh, self.config.high_clip_value)),
                low_clip: self
                    .config
                    .enable_low_clip
                    .then_some((self.config.low_clip_thresh, self.config.low_clip_value)),
            };

            // 330 ps per element serially from cache; the split measured
            // faster from 1300 us (f64 2048x2048 0.88x serial, u16 1.00x;
            // u16 1024x1024 1.10x), as the next pass reads back what other
            // cores wrote.
            let split = par_util::Split::new(values.len(), 1, PAR_CHUNK);
            if par_util::pool_wins(values.len(), 330, 1300, split.chunks()) {
                par_util::for_each_chunk_mut(values, split, |at, chunk| {
                    ops.slice(at, chunk.len()).apply(chunk)
                });
            } else {
                ops.apply(values);
            }
        }
    }

    /// Build the output array. Pure given the snapshot, so it also runs
    /// released; C likewise converts to the output data type with the lock
    /// down and only re-takes it at NDPluginProcess.cpp:254.
    ///
    /// The output comes from `pool` through C's cast, as C's
    /// `pNDArrayPool->convert(pScratch, &pArrayOut, dataType)`
    /// (NDPluginProcess.cpp:235) and as the pass-through path converts.
    fn build_output(&self, pool: &NDArrayPool, src: &NDArray, values: &[f64]) -> ADResult<NDArray> {
        let out_type = self.config.output_type.unwrap_or(src.data().data_type());
        pool.convert_f64(src, values, out_type)
    }
}

// --- ProcessProcessor (NDPluginProcess-based) ---

/// Param indices for the process plugin.
#[derive(Default)]
struct ProcParamIndices {
    data_type: Option<usize>,
    save_background: Option<usize>,
    enable_background: Option<usize>,
    valid_background: Option<usize>,
    save_flat_field: Option<usize>,
    enable_flat_field: Option<usize>,
    valid_flat_field: Option<usize>,
    scale_flat_field: Option<usize>,
    enable_offset_scale: Option<usize>,
    auto_offset_scale: Option<usize>,
    offset: Option<usize>,
    scale: Option<usize>,
    enable_low_clip: Option<usize>,
    low_clip_thresh: Option<usize>,
    low_clip_value: Option<usize>,
    enable_high_clip: Option<usize>,
    high_clip_thresh: Option<usize>,
    high_clip_value: Option<usize>,
    enable_filter: Option<usize>,
    reset_filter: Option<usize>,
    auto_reset_filter: Option<usize>,
    filter_callbacks: Option<usize>,
    num_filter: Option<usize>,
    num_filtered: Option<usize>,
    o_offset: Option<usize>,
    o_scale: Option<usize>,
    oc: [Option<usize>; 4],
    f_offset: Option<usize>,
    f_scale: Option<usize>,
    fc: [Option<usize>; 4],
    r_offset: Option<usize>,
    rc: [Option<usize>; 2],
}

/// ProcessProcessor wraps existing ProcessState.
pub struct ProcessProcessor {
    state: Mutex<ProcessState>,
    /// Free f64 working copies. A frame takes one for itself and gives it
    /// back, as C converts each frame into its own pool-recycled NDFloat64
    /// array (NDPluginProcess.cpp:147): one shared copy would serialise the
    /// NumThreads workers, and a fresh frame-sized Vec per frame spends more
    /// on faulting its pages in than on the conversion.
    scratch: Mutex<Vec<Vec<f64>>>,
    params: ProcParamIndices,
}

impl ProcessProcessor {
    pub fn new(config: ProcessConfig) -> Self {
        Self {
            state: Mutex::new(ProcessState::new(config)),
            scratch: Mutex::new(Vec::new()),
            params: ProcParamIndices::default(),
        }
    }

    /// Run `f` against the processor's state under its lock.
    pub fn with_state<R>(&self, f: impl FnOnce(&mut ProcessState) -> R) -> R {
        f(&mut self.state.lock())
    }
}

impl NDPluginProcess for ProcessProcessor {
    const ASYN_FLAGS: asyn_rs::port::PortFlags = ad_core_rs::plugin::runtime::ASYN_MULTIDEVICE;
    // NDPluginProcess.cpp:359-360, the same mask for both.
    const INTERFACE_MASK: InterfaceMask = InterfaceMask::INT32_ARRAY
        .or(InterfaceMask::FLOAT64_ARRAY)
        .or(InterfaceMask::GENERIC_POINTER);
    const INTERRUPT_MASK: InterfaceMask = Self::INTERFACE_MASK;

    /// C `NDPluginProcess::writeInt32` drops the base refusal (NDPluginProcess.cpp:318); not copied.
    /// A kept refusal carries the errorMessage C's `if (status)` sets (:320-323).
    ///
    /// SaveBackground/SaveFlatField save and clear themselves inside the
    /// write (:287-310); AutoOffsetScale is only stored, and the frame that
    /// uses it clears it (:263-265).
    fn validate_int32(
        &self,
        reason: usize,
        _addr: i32,
        value: i32,
        verdict: ad_core_rs::plugin::runtime::WriteVerdict<i32>,
        _params: &mut ad_core_rs::plugin::runtime::WritePort<'_>,
    ) -> ad_core_rs::plugin::runtime::WriteOutcome<i32> {
        use ad_core_rs::plugin::runtime::{WriteOutcome, WriteVerdict};
        let p = &self.params;
        let saved = |valid: Option<usize>, ok: bool| {
            let out = WriteOutcome::from(WriteVerdict::Accept(0));
            match valid {
                Some(i) => out.set_int32(i, 0, ok as i32),
                None => out,
            }
            .settled()
        };
        if Some(reason) == p.save_background {
            let mut s = self.state.lock();
            s.save_background();
            saved(p.valid_background, s.config.valid_background)
        } else if Some(reason) == p.save_flat_field {
            let mut s = self.state.lock();
            s.save_flat_field();
            saved(p.valid_flat_field, s.config.valid_flat_field)
        } else if Some(reason) == p.auto_offset_scale {
            self.state.lock().config.auto_offset_scale_pending = value != 0;
            WriteOutcome::from(WriteVerdict::Accept(value)).settled()
        } else {
            match verdict {
                WriteVerdict::Refuse { keep, .. } => WriteVerdict::Refuse {
                    keep,
                    message: format!(
                        "NDPluginProcess:writeInt32: status=3, function={reason}, value={value}"
                    ),
                },
                accepted => accepted,
            }
            .into()
        }
    }
    fn process_array(&self, array: &Arc<NDArray>, pool: &NDArrayPool) -> ProcessResult {
        use ad_core_rs::plugin::runtime::ParamUpdate;

        // C holds the port lock only for the parameter reads and the validity
        // flags, releases at NDPluginProcess.cpp:139, and re-takes it at :254
        // to post the readbacks. Drive `ProcessState`'s steps here rather than
        // calling `process`, so the two frame-sized loops -- the element-wise
        // pass and the output conversion -- run with the lock down.
        let frame = self.state.lock().begin_frame(array.data().len());

        // No stage is on: convert the INPUT to the output type and emit, as C
        // does at NDPluginProcess.cpp:140-144. The f64 round-trip below is the
        // whole cost of a pass-through frame, and none of it is observable.
        let mut armed = None;
        // A failed output allocation drops only the array: C still posts
        // every readback below (NDPluginProcess.cpp:252-266).
        let (out, num_filtered) = if !frame.any_process() {
            let built = frame.pass_through(pool, array);
            let mut state = self.state.lock();
            let out = match built {
                Ok(arr) => {
                    let arr = Arc::new(arr);
                    armed = state.end_frame(&frame, array, &arr);
                    Some(arr)
                }
                Err(e) => {
                    tracing::warn!(error = %e, "process output allocation failed; dropping frame");
                    None
                }
            };
            (out, state.num_filtered)
        } else {
            let mut values = self.scratch.lock().pop().unwrap_or_default();
            array.data().copy_to_f64(&mut values);
            frame.apply_element_ops(&mut values);

            let (emitted, num_filtered) = {
                let mut state = self.state.lock();
                let emitted = state.run_filter(&frame, &mut values);
                (emitted, state.num_filtered)
            };

            let built = emitted.then(|| frame.build_output(pool, array, &values));
            self.scratch.lock().push(values);
            let out = match built {
                Some(Ok(arr)) => {
                    let arr = Arc::new(arr);
                    armed = self.state.lock().end_frame(&frame, array, &arr);
                    Some(arr)
                }
                Some(Err(e)) => {
                    tracing::warn!(error = %e, "process output allocation failed; dropping frame");
                    None
                }
                None => None,
            };
            (out, num_filtered)
        };

        // A suppressed frame (filter_callbacks) or a failed allocation
        // produces no output array but still publishes readback params.
        let mut result = match out {
            Some(arr) => ProcessResult::arrays(vec![arr]),
            None => ProcessResult::sink(vec![]),
        };

        // Push readback params. The two validity flags are the frame's own —
        // `begin_frame` computed them and a param write landing since must not
        // retro-label this frame.
        if let Some(idx) = self.params.valid_background {
            result.param_updates.push(ParamUpdate::int32(
                idx,
                if frame.config.valid_background { 1 } else { 0 },
            ));
        }
        if let Some(idx) = self.params.valid_flat_field {
            result.param_updates.push(ParamUpdate::int32(
                idx,
                if frame.config.valid_flat_field { 1 } else { 0 },
            ));
        }
        if let Some(idx) = self.params.num_filtered {
            result
                .param_updates
                .push(ParamUpdate::int32(idx, num_filtered as i32));
        }
        // SaveBackground/SaveFlatField are NOT touched here: C clears those PVs in
        // writeInt32 (:288, :300), where the save itself happens. processCallbacks
        // never writes them.
        //
        // C clears the ResetFilter PV inside processCallbacks (:91-93), not on
        // the parameter write.
        if let Some(idx) = self.params.reset_filter {
            result.param_updates.push(ParamUpdate::int32(idx, 0));
        }
        // NDPluginProcess.cpp:243-249: the params auto offset/scale armed.
        if let Some(a) = armed {
            let p = &self.params;
            for (idx, value) in [
                (p.scale, a.scale),
                (p.offset, a.offset),
                (p.low_clip_thresh, 0.0),
                (p.high_clip_thresh, a.high_clip_thresh),
            ] {
                if let Some(idx) = idx {
                    result.param_updates.push(ParamUpdate::float64(idx, value));
                }
            }
            for idx in [p.enable_offset_scale, p.enable_low_clip, p.enable_high_clip]
                .into_iter()
                .flatten()
            {
                result.param_updates.push(ParamUpdate::int32(idx, 1));
            }
        }
        if frame.auto_offset_scale_now && self.state.lock().finish_auto_offset_scale(&frame) {
            if let Some(idx) = self.params.auto_offset_scale {
                result.param_updates.push(ParamUpdate::int32(idx, 0));
            }
        }

        result
    }

    fn plugin_type(&self) -> &str {
        "NDPluginProcess"
    }

    /// NDPluginProcess.cpp:429
    fn array_callbacks_seed(&self) -> Option<bool> {
        Some(true)
    }

    fn register_params(
        &mut self,
        base: &mut asyn_rs::port::PortDriverBase,
    ) -> asyn_rs::error::AsynResult<()> {
        use asyn_rs::param::ParamType;
        base.create_param("PROCESS_DATA_TYPE", ParamType::Int32)?;
        base.create_param("SAVE_BACKGROUND", ParamType::Int32)?;
        base.create_param("ENABLE_BACKGROUND", ParamType::Int32)?;
        let valid_background = base.create_param("VALID_BACKGROUND", ParamType::Int32)?;
        base.create_param("SAVE_FLAT_FIELD", ParamType::Int32)?;
        base.create_param("ENABLE_FLAT_FIELD", ParamType::Int32)?;
        let valid_flat_field = base.create_param("VALID_FLAT_FIELD", ParamType::Int32)?;
        base.create_param("SCALE_FLAT_FIELD", ParamType::Float64)?;
        base.create_param("ENABLE_OFFSET_SCALE", ParamType::Int32)?;
        let auto_offset_scale = base.create_param("AUTO_OFFSET_SCALE", ParamType::Int32)?;
        base.create_param("OFFSET", ParamType::Float64)?;
        base.create_param("SCALE", ParamType::Float64)?;
        base.create_param("ENABLE_LOW_CLIP", ParamType::Int32)?;
        base.create_param("LOW_CLIP_THRESH", ParamType::Float64)?;
        base.create_param("LOW_CLIP_VALUE", ParamType::Float64)?;
        base.create_param("ENABLE_HIGH_CLIP", ParamType::Int32)?;
        base.create_param("HIGH_CLIP_THRESH", ParamType::Float64)?;
        base.create_param("HIGH_CLIP_VALUE", ParamType::Float64)?;
        base.create_param("ENABLE_FILTER", ParamType::Int32)?;
        base.create_param("RESET_FILTER", ParamType::Int32)?;
        base.create_param("AUTO_RESET_FILTER", ParamType::Int32)?;
        base.create_param("FILTER_CALLBACKS", ParamType::Int32)?;
        base.create_param("NUM_FILTER", ParamType::Int32)?;
        base.create_param("NUM_FILTERED", ParamType::Int32)?;
        base.create_param("FILTER_OOFFSET", ParamType::Float64)?;
        base.create_param("FILTER_OSCALE", ParamType::Float64)?;
        base.create_param("FILTER_OC1", ParamType::Float64)?;
        base.create_param("FILTER_OC2", ParamType::Float64)?;
        base.create_param("FILTER_OC3", ParamType::Float64)?;
        base.create_param("FILTER_OC4", ParamType::Float64)?;
        base.create_param("FILTER_FOFFSET", ParamType::Float64)?;
        base.create_param("FILTER_FSCALE", ParamType::Float64)?;
        base.create_param("FILTER_FC1", ParamType::Float64)?;
        base.create_param("FILTER_FC2", ParamType::Float64)?;
        base.create_param("FILTER_FC3", ParamType::Float64)?;
        base.create_param("FILTER_FC4", ParamType::Float64)?;
        base.create_param("FILTER_ROFFSET", ParamType::Float64)?;
        base.create_param("FILTER_RC1", ParamType::Float64)?;
        base.create_param("FILTER_RC2", ParamType::Float64)?;

        // NDPluginProcess.cpp's constructor seeds only these three.
        for reason in [valid_background, valid_flat_field, auto_offset_scale] {
            base.set_int32_param(reason, 0, 0)?;
        }

        // Look up param indices
        self.params.data_type = base.find_param("PROCESS_DATA_TYPE");
        self.params.save_background = base.find_param("SAVE_BACKGROUND");
        self.params.enable_background = base.find_param("ENABLE_BACKGROUND");
        self.params.valid_background = Some(valid_background);
        self.params.save_flat_field = base.find_param("SAVE_FLAT_FIELD");
        self.params.enable_flat_field = base.find_param("ENABLE_FLAT_FIELD");
        self.params.valid_flat_field = Some(valid_flat_field);
        self.params.scale_flat_field = base.find_param("SCALE_FLAT_FIELD");
        self.params.enable_offset_scale = base.find_param("ENABLE_OFFSET_SCALE");
        self.params.auto_offset_scale = Some(auto_offset_scale);
        self.params.offset = base.find_param("OFFSET");
        self.params.scale = base.find_param("SCALE");
        self.params.enable_low_clip = base.find_param("ENABLE_LOW_CLIP");
        self.params.low_clip_thresh = base.find_param("LOW_CLIP_THRESH");
        self.params.low_clip_value = base.find_param("LOW_CLIP_VALUE");
        self.params.enable_high_clip = base.find_param("ENABLE_HIGH_CLIP");
        self.params.high_clip_thresh = base.find_param("HIGH_CLIP_THRESH");
        self.params.high_clip_value = base.find_param("HIGH_CLIP_VALUE");
        self.params.enable_filter = base.find_param("ENABLE_FILTER");
        self.params.reset_filter = base.find_param("RESET_FILTER");
        self.params.auto_reset_filter = base.find_param("AUTO_RESET_FILTER");
        self.params.filter_callbacks = base.find_param("FILTER_CALLBACKS");
        self.params.num_filter = base.find_param("NUM_FILTER");
        self.params.num_filtered = base.find_param("NUM_FILTERED");
        self.params.o_offset = base.find_param("FILTER_OOFFSET");
        self.params.o_scale = base.find_param("FILTER_OSCALE");
        self.params.oc[0] = base.find_param("FILTER_OC1");
        self.params.oc[1] = base.find_param("FILTER_OC2");
        self.params.oc[2] = base.find_param("FILTER_OC3");
        self.params.oc[3] = base.find_param("FILTER_OC4");
        self.params.f_offset = base.find_param("FILTER_FOFFSET");
        self.params.f_scale = base.find_param("FILTER_FSCALE");
        self.params.fc[0] = base.find_param("FILTER_FC1");
        self.params.fc[1] = base.find_param("FILTER_FC2");
        self.params.fc[2] = base.find_param("FILTER_FC3");
        self.params.fc[3] = base.find_param("FILTER_FC4");
        self.params.r_offset = base.find_param("FILTER_ROFFSET");
        self.params.rc[0] = base.find_param("FILTER_RC1");
        self.params.rc[1] = base.find_param("FILTER_RC2");
        Ok(())
    }

    fn on_param_change(
        &self,
        reason: usize,
        params: &ad_core_rs::plugin::runtime::PluginParamSnapshot,
    ) -> ad_core_rs::plugin::runtime::ParamChangeResult {
        use ad_core_rs::plugin::runtime::ParamChangeResult;

        let mut state = self.state.lock();
        let s = &mut *state;
        let p = &self.params;

        if Some(reason) == p.data_type {
            let v = params.value.as_i32();
            s.config.output_type = if v < 0 {
                None // Automatic
            } else {
                NDDataType::from_ordinal(v as u8)
            };
        } else if Some(reason) == p.enable_background {
            s.config.enable_background = params.value.as_i32() != 0;
        } else if Some(reason) == p.enable_flat_field {
            s.config.enable_flat_field = params.value.as_i32() != 0;
        } else if Some(reason) == p.scale_flat_field {
            s.config.scale_flat_field = params.value.as_f64();
        } else if Some(reason) == p.enable_offset_scale {
            s.config.enable_offset_scale = params.value.as_i32() != 0;
        } else if Some(reason) == p.offset {
            s.config.offset = params.value.as_f64();
        } else if Some(reason) == p.scale {
            s.config.scale = params.value.as_f64();
        } else if Some(reason) == p.enable_low_clip {
            s.config.enable_low_clip = params.value.as_i32() != 0;
        } else if Some(reason) == p.low_clip_thresh {
            s.config.low_clip_thresh = params.value.as_f64();
        } else if Some(reason) == p.low_clip_value {
            s.config.low_clip_value = params.value.as_f64();
        } else if Some(reason) == p.enable_high_clip {
            s.config.enable_high_clip = params.value.as_i32() != 0;
        } else if Some(reason) == p.high_clip_thresh {
            s.config.high_clip_thresh = params.value.as_f64();
        } else if Some(reason) == p.high_clip_value {
            s.config.high_clip_value = params.value.as_f64();
        } else if Some(reason) == p.enable_filter {
            s.config.enable_filter = params.value.as_i32() != 0;
        } else if Some(reason) == p.reset_filter {
            if params.value.as_i32() != 0 {
                // Arm the reset; the next processed frame consumes it, clears
                // the PV and zeroes NumFiltered (NDPluginProcess.cpp:90-92,
                // :204-210). C does neither at parameter-write time.
                s.reset_filter();
            }
        } else if Some(reason) == p.auto_reset_filter {
            s.config.filter.auto_reset = params.value.as_i32() != 0;
        } else if Some(reason) == p.filter_callbacks {
            s.config.filter.filter_callbacks = params.value.as_i32().max(0) as usize;
        } else if Some(reason) == p.num_filter {
            // C divides the filter coefficients by numFiltered, which stays 0
            // when NumFilter <= 0 (NDPluginProcess.cpp:212-218), and outputs
            // NaN or inf; NumFilter counts as 1 here (C bug not copied).
            s.config.filter.num_filter = params.value.as_i32().max(1) as usize;
        } else if Some(reason) == p.o_offset {
            s.config.filter.o_offset = params.value.as_f64();
        } else if Some(reason) == p.o_scale {
            s.config.filter.o_scale = params.value.as_f64();
        } else if Some(reason) == p.f_offset {
            s.config.filter.f_offset = params.value.as_f64();
        } else if Some(reason) == p.f_scale {
            s.config.filter.f_scale = params.value.as_f64();
        } else if Some(reason) == p.r_offset {
            s.config.filter.r_offset = params.value.as_f64();
        } else {
            // Check individual OC/FC/RC params
            for i in 0..4 {
                if Some(reason) == p.oc[i] {
                    s.config.filter.oc[i] = params.value.as_f64();
                    return ParamChangeResult::updates(vec![]);
                }
                if Some(reason) == p.fc[i] {
                    s.config.filter.fc[i] = params.value.as_f64();
                    return ParamChangeResult::updates(vec![]);
                }
            }
            for i in 0..2 {
                if Some(reason) == p.rc[i] {
                    s.config.filter.rc[i] = params.value.as_f64();
                    return ParamChangeResult::updates(vec![]);
                }
            }
        }

        ParamChangeResult::empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// NDPluginProcess.cpp:318 drops the base refusal; a Process port returns it.
    #[test]
    fn a_refused_base_write_fails() {
        let (message, function, value) = crate::test_util::refused_base_write(
            "PROCESS_REFUSED",
            ProcessProcessor::new(ProcessConfig::default()),
        );
        assert_eq!(
            message,
            format!("NDPluginProcess:writeInt32: status=3, function={function}, value={value}")
        );
    }
    use ad_core_rs::ndarray::{NDDataView, NDDataViewMut, NDDimension};

    #[test]
    fn test_register_params_seeds_the_c_constructor_values() {
        // NDPluginProcess.cpp:420-422; the controls stay undefined.
        use asyn_rs::port::InterfaceMask;
        use asyn_rs::port::{PortDriverBase, PortFlags};
        let mut base = PortDriverBase::new(
            "PROC_INIT",
            1,
            PortFlags::default(),
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        );
        let mut proc = ProcessProcessor::new(ProcessConfig::default());
        proc.register_params(&mut base).unwrap();
        let int = |name: &str| base.get_int32_param(base.find_param(name).unwrap(), 0);
        for name in ["VALID_BACKGROUND", "VALID_FLAT_FIELD", "AUTO_OFFSET_SCALE"] {
            assert_eq!(int(name).unwrap(), 0, "{name}");
        }
        for name in ["ENABLE_BACKGROUND", "ENABLE_FILTER", "NUM_FILTER"] {
            assert!(int(name).is_err(), "{name}");
        }
    }

    fn pool() -> Arc<NDArrayPool> {
        NDArrayPool::new(0)
    }

    /// C's output is the pool array its dims size (NDPluginProcess.cpp:235):
    /// a source buffer longer than its dims does not stretch it.
    #[test]
    fn the_output_holds_what_its_dims_size() {
        let src = NDArray::with_data(
            vec![NDDimension::new(4)],
            ad_core_rs::ndarray::NDDataBuffer::from_vec::<u8>((1..=10).collect()),
        );
        let mut state = ProcessState::new(ProcessConfig {
            enable_offset_scale: true,
            ..Default::default()
        });
        let out = state.process(&pool(), &src).unwrap().unwrap();
        assert_eq!(out.data().as_slice::<u8>(), Some(&[1, 2, 3, 4][..]));
        assert_eq!(out.data().total_bytes(), out.data_size());
    }

    /// Both halves of the timestamp pair travel to `build_output`'s result.
    ///
    /// C reaches its output through `NDArrayPool::convert`, which copies the
    /// pair together (NDArrayPool.cpp:658-659). The two are independent in C,
    /// so the source carries values that cannot be derived from each other.
    #[test]
    fn the_output_carries_the_whole_timestamp_pair() {
        let mut src = make_array(&[1, 2, 3, 4]);
        src.timestamp = ad_core_rs::timestamp::EpicsTimestamp { sec: 7, nsec: 11 };
        src.time_stamp = 123.5;

        let mut state = ProcessState::new(ProcessConfig {
            enable_background: true,
            ..Default::default()
        });
        seed_background(&mut state, &make_array(&[1, 1, 1, 1]));
        let out = state
            .process(&pool(), &src)
            .unwrap()
            .expect("background subtraction is an element op, so it builds an output");

        assert_eq!(out.timestamp, src.timestamp, "epicsTS was dropped");
        assert_eq!(
            out.time_stamp, src.time_stamp,
            "the derived double was dropped"
        );
    }

    fn make_array(vals: &[u8]) -> NDArray {
        let mut arr = NDArray::new(vec![NDDimension::new(vals.len())], NDDataType::UInt8);
        if let NDDataViewMut::U8(v) = arr.data_mut().view_mut() {
            v.copy_from_slice(vals);
        }
        arr
    }

    /// Put `arr` in C's `pArrays[0]` and write SaveBackground — the only route by
    /// which C ever fills pBackground (NDPluginProcess.cpp:293-297).
    fn seed_background(state: &mut ProcessState, arr: &NDArray) {
        state.last_output = Some(Arc::new(arr.clone()));
        state.save_background();
    }

    /// Same for the flat field (NDPluginProcess.cpp:304-308).
    fn seed_flat_field(state: &mut ProcessState, arr: &NDArray) {
        state.last_output = Some(Arc::new(arr.clone()));
        state.save_flat_field();
    }

    fn make_f64_array(vals: &[f64]) -> NDArray {
        let mut arr = NDArray::new(vec![NDDimension::new(vals.len())], NDDataType::Float64);
        if let NDDataViewMut::F64(v) = arr.data_mut().view_mut() {
            v.copy_from_slice(vals);
        }
        arr
    }

    #[test]
    fn test_background_subtraction() {
        let bg_arr = make_array(&[10, 20, 30]);
        let input = make_array(&[15, 25, 35]);

        let mut state = ProcessState::new(ProcessConfig {
            enable_background: true,
            ..Default::default()
        });
        seed_background(&mut state, &bg_arr);

        let result = state.process(&pool(), &input).unwrap().unwrap();
        if let NDDataView::U8(v) = result.data().view() {
            assert_eq!(v[0], 5);
            assert_eq!(v[1], 5);
            assert_eq!(v[2], 5);
        }
    }

    #[test]
    fn test_adp7_size_mismatched_background_invalidated_not_partial() {
        // C recomputes validBackground each frame as (pBackground && nElements ==
        // nBackgroundElements) (NDPluginProcess.cpp:121). A size mismatch
        // invalidates the whole buffer — it is NOT applied to the matching
        // prefix.
        let bg_arr = make_array(&[10, 20]); // 2 elements
        let input = make_array(&[15, 25, 35]); // 3 elements
        let mut state = ProcessState::new(ProcessConfig {
            enable_background: true,
            ..Default::default()
        });
        seed_background(&mut state, &bg_arr);
        assert!(state.config.valid_background); // set at save time (C writeInt32)

        let result = state.process(&pool(), &input).unwrap().unwrap();
        // Size mismatch → background ignored → output unchanged; valid recomputed
        // false at process time.
        assert!(!state.config.valid_background);
        if let NDDataView::U8(v) = result.data().view() {
            assert_eq!(v, &[15, 25, 35]);
        } else {
            panic!("expected U8 output");
        }
    }

    #[test]
    fn test_flat_field() {
        // C++: value *= scaleFlatField / flatField[i] (NDPluginProcess.cpp:172).
        // scaleFlatField is used directly (no mean substitution).
        let ff_arr = make_array(&[100, 200, 50]);
        let input = make_array(&[100, 100, 100]);

        let mut state = ProcessState::new(ProcessConfig {
            enable_flat_field: true,
            scale_flat_field: 100.0,
            ..Default::default()
        });
        seed_flat_field(&mut state, &ff_arr);

        let result = state.process(&pool(), &input).unwrap().unwrap();
        if let NDDataView::U8(v) = result.data().view() {
            assert_eq!(v[0], 100); // 100*100/100
            assert_eq!(v[1], 50); //  100*100/200
            assert_eq!(v[2], 200); // 100*100/50
        } else {
            panic!("expected U8 output");
        }
    }

    #[test]
    fn test_adp24_scale_flat_field_zero_zeroes_output() {
        // C uses scaleFlatField directly: value *= scaleFlatField/flatField[i].
        // With scaleFlatField == 0 every pixel (whose flatField != 0) becomes 0
        // — there is NO mean substitution (NDPluginProcess.cpp:171-172).
        let ff_arr = make_array(&[100, 200, 50]);
        let input = make_array(&[100, 100, 100]);
        let mut state = ProcessState::new(ProcessConfig {
            enable_flat_field: true,
            scale_flat_field: 0.0,
            ..Default::default()
        });
        seed_flat_field(&mut state, &ff_arr);
        let result = state.process(&pool(), &input).unwrap().unwrap();
        if let NDDataView::U8(v) = result.data().view() {
            assert_eq!(v, &[0, 0, 0]);
        } else {
            panic!("expected U8 output");
        }
    }

    #[test]
    fn test_offset_scale() {
        let input = make_array(&[10, 20, 30]);
        let mut state = ProcessState::new(ProcessConfig {
            enable_offset_scale: true,
            scale: 2.0,
            offset: 5.0,
            ..Default::default()
        });

        let result = state.process(&pool(), &input).unwrap().unwrap();
        if let NDDataView::U8(v) = result.data().view() {
            // C++: value = (value + offset) * scale
            assert_eq!(v[0], 30); // (10+5)*2
            assert_eq!(v[1], 50); // (20+5)*2
            assert_eq!(v[2], 70); // (30+5)*2
        }
    }

    #[test]
    fn test_clipping() {
        let input = make_array(&[5, 50, 200]);
        let mut state = ProcessState::new(ProcessConfig {
            enable_low_clip: true,
            low_clip_thresh: 10.0,
            low_clip_value: 10.0,
            enable_high_clip: true,
            high_clip_thresh: 100.0,
            high_clip_value: 100.0,
            ..Default::default()
        });

        let result = state.process(&pool(), &input).unwrap().unwrap();
        if let NDDataView::U8(v) = result.data().view() {
            assert_eq!(v[0], 10); // clipped up
            assert_eq!(v[1], 50); // unchanged
            assert_eq!(v[2], 100); // clipped down
        }
    }

    /// Stages 1-4 over a frame of several pool chunks: each chunk takes the
    /// background and flat-field values at its own offset in the frame.
    #[test]
    fn element_ops_over_pool_chunks_match_the_scalar_stages() {
        let n = 2 * PAR_CHUNK + 5;
        let at = |i: usize, m: usize| ((i * 7919) % m) as f64;
        let bg: Vec<f64> = (0..n).map(|i| at(i, 13)).collect();
        // 3 / 5 is inexact, so C's `v * (scale / ff)` and `v * scale / ff`
        // part on some elements.
        let ff: Vec<f64> = (0..n).map(|i| at(i, 7)).collect();
        let input: Vec<f64> = (0..n).map(|i| 50.0 + at(i, 211)).collect();
        let mut state = ProcessState::new(ProcessConfig {
            enable_background: true,
            enable_flat_field: true,
            scale_flat_field: 3.0,
            enable_offset_scale: true,
            offset: 2.0,
            scale: 1.5,
            enable_high_clip: true,
            high_clip_thresh: 300.0,
            high_clip_value: 300.0,
            enable_low_clip: true,
            low_clip_thresh: 60.0,
            low_clip_value: -1.0,
            ..Default::default()
        });
        seed_background(&mut state, &make_f64_array(&bg));
        seed_flat_field(&mut state, &make_f64_array(&ff));
        let result = (state.process(&pool(), &make_f64_array(&input)))
            .unwrap()
            .unwrap();
        let NDDataView::F64(got) = result.data().view() else {
            panic!("expected F64 output");
        };
        for i in 0..n {
            let mut v = input[i] - bg[i];
            if ff[i] != 0.0 {
                v *= 3.0 / ff[i];
            }
            v = (v + 2.0) * 1.5;
            v = if v > 300.0 { 300.0 } else { v };
            v = if v < 60.0 { -1.0 } else { v };
            assert_eq!(got[i], v, "element {i}");
        }
    }

    #[test]
    fn test_adp5_clip_order_high_before_low() {
        // C applies high-clip THEN low-clip (NDPluginProcess.cpp:175-176). With
        // crossing thresholds (high < low) the order is observable:
        //   v=200 → high(>100 ⇒ 10) → low(<50 ⇒ 999) ⇒ 999
        // Low-then-high would instead give 200 → (not <50) → high(>100 ⇒ 10) ⇒ 10.
        let input = make_f64_array(&[200.0]);
        let mut state = ProcessState::new(ProcessConfig {
            enable_high_clip: true,
            high_clip_thresh: 100.0,
            high_clip_value: 10.0,
            enable_low_clip: true,
            low_clip_thresh: 50.0,
            low_clip_value: 999.0,
            ..Default::default()
        });
        let result = state.process(&pool(), &input).unwrap().unwrap();
        if let NDDataView::F64(v) = result.data().view() {
            assert_eq!(v[0], 999.0);
        } else {
            panic!("expected F64 output");
        }
    }

    #[test]
    fn test_recursive_filter() {
        // Test a simple recursive filter: filter = 0.5*filter + 0.5*data, output = filter
        // Using C++ coefficient scheme:
        //   F1 = fScale*(fc1+fc2/N), F2 = fScale*(fc3+fc4/N)
        //   For constant F1=0.5, F2=0.5 regardless of N:
        //   fc1=0.5, fc2=0, fc3=0.5, fc4=0
        let input1 = make_array(&[100, 100, 100]);
        let input2 = make_array(&[0, 0, 0]);

        let mut state = ProcessState::new(ProcessConfig {
            enable_filter: true,
            filter: FilterConfig {
                num_filter: 10,
                fc: [0.5, 0.0, 0.5, 0.0], // F1=0.5, F2=0.5
                oc: [1.0, 0.0, 0.0, 0.0], // O1=1, O2=0
                rc: [0.0, 1.0],           // reset: filter = data
                ..Default::default()
            },
            ..Default::default()
        });

        // C++ NDPluginProcess.cpp:220-227 doProcess recurrence:
        //   newData   = oOffset + O1*filter[i] + O2*data[i];
        //   newFilter = fOffset + F1*filter[i] + F2*data[i];  // ORIGINAL data[i]
        //   data[i]   = newData;
        //   filter[i] = newFilter;
        //
        // Frame 0: reset: filter = 0 + 0*100 + 1*100 = 100
        // N=1: F1=0.5, F2=0.5, O1=1, O2=0
        // data   = 0 + 1*100 + 0*100 = 100
        // filter = 0 + 0.5*100 + 0.5*100(orig data) = 100
        let _ = state.process(&pool(), &input1).unwrap();

        // Frame 1: data=0, filter=100
        // N=2: F1=0.5, F2=0.5, O1=1, O2=0
        // data   = 0 + 1*100 + 0*0 = 100
        // filter = 0 + 0.5*100 + 0.5*0(orig data) = 50
        let result = state.process(&pool(), &input2).unwrap().unwrap();
        if let NDDataView::U8(v) = result.data().view() {
            // Output is data = O1*filter = 1*100 = 100
            assert_eq!(v[0], 100);
            assert_eq!(v[1], 100);
        }
    }

    #[test]
    fn test_output_type_conversion() {
        let input = make_array(&[10, 20, 30]);
        let mut state = ProcessState::new(ProcessConfig {
            output_type: Some(NDDataType::Float64),
            ..Default::default()
        });

        let result = state.process(&pool(), &input).unwrap().unwrap();
        assert_eq!(result.data().data_type(), NDDataType::Float64);
    }

    /// A processed frame converts to the output type by C's cast, as
    /// C's `convert(pScratch, &pArrayOut, dataType)` (NDPluginProcess.cpp:235)
    /// and the pass-through path do: it wraps, it does not saturate.
    #[test]
    fn processed_output_converts_by_c_cast() {
        let out_u16 = |config: ProcessConfig, src: &NDArray| {
            let mut state = ProcessState::new(ProcessConfig {
                output_type: Some(NDDataType::UInt16),
                ..config
            });
            seed_background(&mut state, &make_f64_array(&[105.0]));
            let out = state.process(&pool(), src).unwrap().unwrap();
            out.data().as_slice::<u16>().unwrap().to_vec()
        };
        let wide = make_f64_array(&[-5.0, 70000.0]);
        assert_eq!(out_u16(ProcessConfig::default(), &wide), [65531, 4464]);
        let identity = ProcessConfig {
            enable_offset_scale: true,
            ..ProcessConfig::default()
        };
        assert_eq!(out_u16(identity, &wide), [65531, 4464]);
        let dark = ProcessConfig {
            enable_background: true,
            ..ProcessConfig::default()
        };
        let mut pixel = NDArray::new(vec![NDDimension::new(1)], NDDataType::UInt16);
        pixel.data_mut().fill_from_f64(&[100.0]);
        assert_eq!(out_u16(dark, &pixel), [65531]);
    }

    /// C multiplies by `scaleFlatField / flatField[i]` (NDPluginProcess.cpp:
    /// 172): pixel = flat = 25 with scale 255 is 254.99999999999997 there,
    /// so a UInt8 output is 254.
    #[test]
    fn flat_field_divides_the_scale_first() {
        let mut state = ProcessState::new(ProcessConfig {
            enable_flat_field: true,
            scale_flat_field: 255.0,
            ..ProcessConfig::default()
        });
        seed_flat_field(&mut state, &make_f64_array(&[25.0; 20]));
        let out = state
            .process(&pool(), &make_array(&[25; 20]))
            .unwrap()
            .unwrap();
        assert_eq!(out.data().as_slice::<u8>().unwrap(), &[254; 20]);
    }

    /// An empty frame arms auto offset/scale from C's min 0 and max 1
    /// (NDPluginProcess.cpp:157-163, 238-249); a constant one, where C
    /// divides by zero, arms nothing.
    #[test]
    fn auto_offset_scale_of_an_empty_and_a_constant_frame() {
        let mut state = ProcessState::new(ProcessConfig::default());
        let empty = NDArray::new(vec![NDDimension::new(0)], NDDataType::UInt8);
        assert_eq!(
            state.auto_offset_scale(&empty, NDDataType::UInt8),
            Some(AutoArmed {
                scale: 255.0,
                offset: -0.0,
                high_clip_thresh: 255.0
            })
        );
        let mut state = ProcessState::new(ProcessConfig::default());
        assert_eq!(
            state.auto_offset_scale(&make_array(&[7, 7]), NDDataType::UInt8),
            None
        );
        assert!(!state.config.enable_offset_scale);
    }

    /// A frame whose output allocation fails still posts ValidBackground,
    /// ValidFlatField, NumFiltered, the ResetFilter clear and, with an
    /// earlier output cached, the AutoOffsetScale clear
    /// (NDPluginProcess.cpp:118-123, 90-92, 252-266), on both output paths.
    #[test]
    fn a_failed_output_allocation_still_posts_the_readbacks() {
        use ad_core_rs::plugin::runtime::{ParamUpdate, WriteVerdict};
        // Every stage off takes the pass-through branch; offset/scale on, or
        // AutoOffsetScale armed, the processed one.
        for (enable_offset_scale, arm_auto) in [(false, false), (false, true), (true, true)] {
            let mut proc = ProcessProcessor::new(ProcessConfig {
                enable_offset_scale,
                ..ProcessConfig::default()
            });
            let mut base = asyn_rs::port::PortDriverBase::new(
                "T",
                1,
                Default::default(),
                asyn_rs::port::InterfaceMask::NONE,
                asyn_rs::port::InterfaceMask::NONE,
            );
            proc.register_params(&mut base).unwrap();
            let frame = Arc::new(make_array(&[1, 2, 3, 4]));
            proc.process_array(&frame, &NDArrayPool::new(1_000_000));
            let p = &proc.params;
            if arm_auto {
                proc.validate_int32(
                    p.auto_offset_scale.unwrap(),
                    0,
                    1,
                    WriteVerdict::Accept(1),
                    &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
                );
            }
            let r = proc.process_array(&frame, &NDArrayPool::new(1));
            assert!(r.output_arrays.is_empty());
            let posted: Vec<usize> = r
                .param_updates
                .iter()
                .filter_map(|u| match u {
                    ParamUpdate::Int32 { reason, .. } => Some(*reason),
                    _ => None,
                })
                .collect();
            let auto = arm_auto.then_some(p.auto_offset_scale);
            for idx in [
                p.valid_background,
                p.valid_flat_field,
                p.num_filtered,
                p.reset_filter,
            ]
            .into_iter()
            .chain(auto)
            {
                assert!(
                    posted.contains(&idx.unwrap()),
                    "{enable_offset_scale} {arm_auto}"
                );
            }
        }
    }

    // --- ProcessProcessor tests ---

    #[test]
    fn test_process_processor() {
        let proc = ProcessProcessor::new(ProcessConfig {
            enable_offset_scale: true,
            scale: 2.0,
            offset: 1.0,
            ..Default::default()
        });
        let pool = NDArrayPool::new(1_000_000);

        let input = make_array(&[10, 20, 30]);
        let result = proc.process_array(&Arc::new(input), &pool);
        assert_eq!(result.output_arrays.len(), 1);
        if let NDDataView::U8(v) = result.output_arrays[0].data().view() {
            assert_eq!(v[0], 22); // (10+1)*2 = 22 (C++: offset first, then scale)
        }
    }

    // --- New Phase 2-1 tests ---

    #[test]
    fn test_filter_sum_preset() {
        // Sum preset: filter = filter + data, output = filter
        // fc=[1,0,1,0], oc=[1,0,0,0], rc=[0,1]
        let mut state = ProcessState::new(ProcessConfig {
            enable_filter: true,
            filter: FilterConfig {
                num_filter: 10,
                fc: [1.0, 0.0, 1.0, 0.0],
                oc: [1.0, 0.0, 0.0, 0.0],
                rc: [0.0, 1.0],
                ..Default::default()
            },
            output_type: Some(NDDataType::Float64),
            ..Default::default()
        });

        // C++ NDPluginProcess.cpp:220-227 doProcess (newFilter uses ORIGINAL data[i]):
        //   newData   = oOffset + O1*filter[i] + O2*data[i];
        //   newFilter = fOffset + F1*filter[i] + F2*data[i];
        //   data[i]   = newData; filter[i] = newFilter;
        //
        // Frame 0: reset first: filter = rOffset + rc1*filter + rc2*data
        //          = 0 + 0*100 + 1*100 = 100. Then N increments to 1, normal path:
        // F1=fScale*(fc1+fc2/N)=1*(1+0/1)=1, F2=fScale*(fc3+fc4/N)=1*(1+0/1)=1
        // O1=oScale*(oc1+oc2/N)=1*(1+0/1)=1, O2=oScale*(oc3+oc4/N)=1*(0+0/1)=0
        // data   = oOffset + O1*filter + O2*data = 0 + 1*100 + 0*100 = 100
        // filter = fOffset + F1*filter + F2*data(orig=100) = 0 + 1*100 + 1*100 = 200
        let r0 = state
            .process(&pool(), &make_f64_array(&[100.0]))
            .unwrap()
            .unwrap();
        let v0 = r0.data().get_as_f64(0).unwrap();
        assert!((v0 - 100.0).abs() < 1e-9, "frame 0: got {v0}");

        // Frame 1: data=100, filter=200 (from prev)
        // N increments to 2
        // F1=1*(1+0/2)=1, F2=1*(1+0/2)=1
        // O1=1*(1+0/2)=1, O2=0
        // data   = 0 + 1*200 + 0*100 = 200
        // filter = 0 + 1*200 + 1*data(orig=100) = 300
        let r1 = state
            .process(&pool(), &make_f64_array(&[100.0]))
            .unwrap()
            .unwrap();
        let v1 = r1.data().get_as_f64(0).unwrap();
        assert!((v1 - 200.0).abs() < 1e-9, "frame 1: got {v1}");
    }

    #[test]
    fn test_filter_average_preset() {
        // Average preset: accumulate in filter, output = filter/N
        // fc=[1,0,1,0], oc=[0,1,0,0], rc=[0,1]
        let mut state = ProcessState::new(ProcessConfig {
            enable_filter: true,
            filter: FilterConfig {
                num_filter: 10,
                fc: [1.0, 0.0, 1.0, 0.0],
                oc: [0.0, 1.0, 0.0, 0.0],
                rc: [0.0, 1.0],
                ..Default::default()
            },
            output_type: Some(NDDataType::Float64),
            ..Default::default()
        });

        // C++ NDPluginProcess.cpp:220-227 doProcess (newFilter uses ORIGINAL data[i]):
        //   newData   = oOffset + O1*filter[i] + O2*data[i];
        //   newFilter = fOffset + F1*filter[i] + F2*data[i];
        //   data[i]   = newData; filter[i] = newFilter;
        //
        // Frame 0 (reset): filter=100. N=1: O1=oScale*(0+1/1)=1, O2=0
        // data   = 0 + 1*100 + 0 = 100
        // filter = 0 + 1*100 + 1*100(orig data) = 200
        let r0 = state
            .process(&pool(), &make_f64_array(&[100.0]))
            .unwrap()
            .unwrap();
        let v0 = r0.data().get_as_f64(0).unwrap();
        assert!((v0 - 100.0).abs() < 1e-9, "frame 0: got {v0}");

        // Frame 1: data=200, filter=200
        // N=2: O1=oScale*(0+1/2)=0.5, O2=0
        // data   = 0 + 0.5*200 + 0 = 100
        // filter = 0 + 1*200 + 1*200(orig data) = 400
        let r1 = state
            .process(&pool(), &make_f64_array(&[200.0]))
            .unwrap()
            .unwrap();
        let v1 = r1.data().get_as_f64(0).unwrap();
        assert!((v1 - 100.0).abs() < 1e-9, "frame 1: got {v1}");

        // Frame 2: data=300, filter=400
        // N=3: O1=1/3, O2=0
        // data   = 0 + (1/3)*400 + 0 = 400/3
        // filter = 0 + 1*400 + 1*300(orig data) = 700
        let r2 = state
            .process(&pool(), &make_f64_array(&[300.0]))
            .unwrap()
            .unwrap();
        let v2 = r2.data().get_as_f64(0).unwrap();
        let expected = 400.0 / 3.0;
        assert!((v2 - expected).abs() < 1e-9, "frame 2: got {v2}");
    }

    #[test]
    fn test_filter_recursive_ave() {
        // RecursiveAve preset matching C++ behavior
        // fc=[1,-1,0,1], oc=[1,0,0,0], rc=[0,1]
        // F1=fScale*(1+(-1)/N)=(N-1)/N, F2=fScale*(0+1/N)=1/N
        // O1=oScale*(1+0/N)=1, O2=0
        let mut state = ProcessState::new(ProcessConfig {
            enable_filter: true,
            filter: FilterConfig {
                num_filter: 10,
                fc: [1.0, -1.0, 0.0, 1.0],
                oc: [1.0, 0.0, 0.0, 0.0],
                rc: [0.0, 1.0],
                ..Default::default()
            },
            output_type: Some(NDDataType::Float64),
            ..Default::default()
        });

        // C++ NDPluginProcess.cpp:220-227 doProcess (newFilter uses ORIGINAL data[i]):
        //   newData   = oOffset + O1*filter[i] + O2*data[i];
        //   newFilter = fOffset + F1*filter[i] + F2*data[i];
        //   data[i]   = newData; filter[i] = newFilter;
        // With O2=0, newData == O1*filter == filter, and the filter update
        // newFilter = F1*filter + F2*data(orig) tracks the original input.
        //
        // Frame 0: reset filter=100, N=1
        // F1=1*(1-1/1)=0, F2=1*(0+1/1)=1, O1=1*(1+0/1)=1
        // data   = 0 + 1*100 + 0*100 = 100
        // filter = 0 + 0*100 + 1*100(orig data) = 100
        let r0 = state
            .process(&pool(), &make_f64_array(&[100.0]))
            .unwrap()
            .unwrap();
        let v0 = r0.data().get_as_f64(0).unwrap();
        assert!((v0 - 100.0).abs() < 1e-9, "frame 0: got {v0}");

        // Frame 1: data=200, filter=100, N=2
        // F1=(2-1)/2=0.5, F2=1/2=0.5
        // data   = 0 + 1*100 + 0*200 = 100
        // filter = 0 + 0.5*100 + 0.5*200(orig data) = 150
        let r1 = state
            .process(&pool(), &make_f64_array(&[200.0]))
            .unwrap()
            .unwrap();
        let v1 = r1.data().get_as_f64(0).unwrap();
        assert!((v1 - 100.0).abs() < 1e-9, "frame 1: got {v1}");

        // Frame 2: data=300, filter=150, N=3
        // F1=2/3, F2=1/3, O1=1
        // data   = 0 + 1*150 + 0*300 = 150
        // filter = (2/3)*150 + (1/3)*300(orig data) = 100 + 100 = 200
        let r2 = state
            .process(&pool(), &make_f64_array(&[300.0]))
            .unwrap()
            .unwrap();
        let v2 = r2.data().get_as_f64(0).unwrap();
        assert!((v2 - 150.0).abs() < 1e-9, "frame 2: got {v2}");
    }

    #[test]
    fn test_r9_68_save_background_copies_the_last_output_synchronously() {
        // R9-68. C's writeInt32(SaveBackground) (NDPluginProcess.cpp:287-298) saves
        // `this->pArrays[0]` — the plugin's last OUTPUT array — on the spot and
        // latches ValidBackground=1 there. The port armed a one-shot flag and saved
        // the next frame's INPUT instead, so the background was a different array
        // (unprocessed, and one frame late).
        //
        // This test replaces test_save_background_one_shot, which pinned that
        // invented deferred-input behaviour.
        let mut state = ProcessState::new(ProcessConfig {
            enable_offset_scale: true,
            offset: 0.0,
            scale: 2.0,
            output_type: Some(NDDataType::Float64),
            ..Default::default()
        });

        // No frame yet: C's pArrays[0] is NULL, so the save leaves the background
        // empty and ValidBackground at 0 (:289-291 clear unconditionally, :292
        // guards the copy).
        state.save_background();
        assert!(state.background.is_none());
        assert!(!state.config.valid_background);

        // One frame through: input 10,20,30 → output (x + 0) * 2 = 20,40,60.
        let out = state
            .process(&pool(), &make_array(&[10, 20, 30]))
            .unwrap()
            .unwrap();
        assert_eq!(out.data().get_as_f64(0), Some(20.0));

        // SaveBackground now copies THAT OUTPUT (20,40,60), not the input and not
        // the next frame.
        state.save_background();
        assert!(
            state.config.valid_background,
            "ValidBackground latches at once"
        );
        let bg = state.background.as_ref().unwrap();
        assert_eq!(
            bg.as_slice(),
            &[20.0, 40.0, 60.0],
            "background is the OUTPUT array"
        );

        // The next frame must not overwrite the background — the old one-shot did.
        let _ = state.process(&pool(), &make_array(&[1, 2, 3])).unwrap();
        assert_eq!(
            state.background.as_ref().unwrap().as_slice(),
            &[20.0, 40.0, 60.0]
        );
    }

    #[test]
    fn test_r9_68_save_flat_field_copies_the_last_output_synchronously() {
        // Same contract on the flat-field buffer (NDPluginProcess.cpp:299-310).
        let mut state = ProcessState::new(ProcessConfig {
            enable_offset_scale: true,
            offset: 1.0,
            scale: 1.0,
            output_type: Some(NDDataType::Float64),
            ..Default::default()
        });

        state.save_flat_field();
        assert!(state.flat_field.is_none());
        assert!(!state.config.valid_flat_field);

        // Output = (input + 1) * 1 → 51, 101, 151.
        let _ = state
            .process(&pool(), &make_array(&[50, 100, 150]))
            .unwrap()
            .unwrap();
        state.save_flat_field();

        assert!(state.config.valid_flat_field);
        assert_eq!(
            state.flat_field.as_ref().unwrap().as_slice(),
            &[51.0, 101.0, 151.0],
            "flat field is the OUTPUT array, not the input"
        );

        let _ = state.process(&pool(), &make_array(&[7, 7, 7])).unwrap();
        assert_eq!(
            state.flat_field.as_ref().unwrap().as_slice(),
            &[51.0, 101.0, 151.0]
        );
    }

    #[test]
    fn test_r9_68_save_background_write_of_zero_still_saves() {
        // C's writeInt32 branches on the FUNCTION, never on the value
        // (NDPluginProcess.cpp:287): a caput of 0 to SaveBackground runs the same
        // release-and-resave sequence. The port gated on `value != 0`.
        use ad_core_rs::plugin::runtime::{SideParam, WriteVerdict};
        use asyn_rs::port::InterfaceMask;
        use asyn_rs::port::{PortDriverBase, PortFlags};

        let mut proc = ProcessProcessor::new(ProcessConfig {
            output_type: Some(NDDataType::Float64),
            ..Default::default()
        });

        let mut base = PortDriverBase::new(
            "R9_68",
            1,
            PortFlags::default(),
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        );
        proc.register_params(&mut base).unwrap();
        let pool = NDArrayPool::new(1_000_000);
        let _ = proc.process_array(&Arc::new(make_array(&[4, 5, 6])), &pool);

        let reason = proc.params.save_background.unwrap();
        let valid = proc.params.valid_background.unwrap();
        let out = proc.validate_int32(
            reason,
            0,
            0,
            WriteVerdict::Accept(0),
            &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
        );

        assert_eq!(
            proc.state.lock().background.as_ref().unwrap().as_slice(),
            &[4.0, 5.0, 6.0],
            "a 0 write saves the background too"
        );
        // The PV self-clears and ValidBackground is set inside the same write.
        assert_eq!(
            out.verdict,
            WriteVerdict::Accept(0),
            "SaveBackground keeps 0"
        );
        assert_eq!(
            out.side,
            [SideParam::Int32 {
                reason: valid,
                addr: 0,
                value: 1
            }]
        );
        assert!(out.settled);
    }

    /// AutoOffsetScale is stored as written (C has no writeInt32 branch for
    /// it) and the frame that reads it clears it (NDPluginProcess.cpp:263-265);
    /// a 0 written before that frame cancels it.
    #[test]
    fn auto_offset_scale_is_cleared_by_the_frame_as_c_process_callbacks_does() {
        use ad_core_rs::plugin::runtime::{ParamUpdate, WriteVerdict};
        let mut proc = ProcessProcessor::new(ProcessConfig::default());
        let mut base = asyn_rs::port::PortDriverBase::new(
            "T",
            1,
            Default::default(),
            asyn_rs::port::InterfaceMask::NONE,
            asyn_rs::port::InterfaceMask::NONE,
        );
        proc.register_params(&mut base).unwrap();
        let reason = proc.params.auto_offset_scale.unwrap();
        let pool = NDArrayPool::new(1_000_000);
        let cleared = |r: &ProcessResult| {
            r.param_updates.iter().any(
                |u| matches!(u, ParamUpdate::Int32 { reason: ur, value: 0, .. } if *ur == reason),
            )
        };

        let out = proc.validate_int32(
            reason,
            0,
            1,
            WriteVerdict::Accept(1),
            &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
        );
        assert_eq!(out.verdict, WriteVerdict::Accept(1));
        assert!(out.side.is_empty());
        proc.validate_int32(
            reason,
            0,
            0,
            WriteVerdict::Accept(0),
            &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
        );
        let r = proc.process_array(&Arc::new(make_array(&[1, 9])), &pool);
        assert!(!cleared(&r), "a written 0 cancels the request");
        assert!(!proc.state.lock().config.enable_offset_scale);

        proc.validate_int32(
            reason,
            0,
            1,
            WriteVerdict::Accept(1),
            &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
        );
        let r = proc.process_array(&Arc::new(make_array(&[1, 9])), &pool);
        assert!(cleared(&r));
        assert!(proc.state.lock().config.enable_offset_scale);
    }

    /// C sets and posts the seven params auto offset/scale arms, maxScale
    /// from the output array's width (NDPluginProcess.cpp:238-249, 266).
    #[test]
    fn auto_offset_scale_posts_what_it_arms() {
        use ad_core_rs::plugin::runtime::{ParamUpdate, WriteVerdict};
        let mut proc = ProcessProcessor::new(ProcessConfig {
            output_type: Some(NDDataType::UInt8),
            ..ProcessConfig::default()
        });
        let mut base = asyn_rs::port::PortDriverBase::new(
            "T",
            1,
            Default::default(),
            asyn_rs::port::InterfaceMask::NONE,
            asyn_rs::port::InterfaceMask::NONE,
        );
        proc.register_params(&mut base).unwrap();
        let p = &proc.params;
        proc.validate_int32(
            p.auto_offset_scale.unwrap(),
            0,
            1,
            WriteVerdict::Accept(1),
            &mut ad_core_rs::plugin::runtime::WritePort::new(&mut base),
        );
        let mut input = NDArray::new(vec![NDDimension::new(3)], NDDataType::UInt16);
        input.data_mut().fill_from_f64(&[10.0, 20.0, 30.0]);
        let r = proc.process_array(&Arc::new(input), &NDArrayPool::new(1_000_000));
        let f64_of = |idx: Option<usize>| {
            r.param_updates.iter().find_map(|u| match u {
                ParamUpdate::Float64 { reason, value, .. } if Some(*reason) == idx => Some(*value),
                _ => None,
            })
        };
        let i32_of = |idx: Option<usize>| {
            r.param_updates.iter().find_map(|u| match u {
                ParamUpdate::Int32 { reason, value, .. } if Some(*reason) == idx => Some(*value),
                _ => None,
            })
        };
        assert_eq!(
            [p.scale, p.offset, p.low_clip_thresh, p.high_clip_thresh].map(f64_of),
            [Some(12.75), Some(-10.0), Some(0.0), Some(255.0)]
        );
        assert_eq!(
            [p.enable_offset_scale, p.enable_low_clip, p.enable_high_clip].map(i32_of),
            [Some(1); 3]
        );
    }

    #[test]
    fn test_auto_reset_when_num_filter_reached() {
        // Sum filter with auto_reset after 3 frames
        let mut state = ProcessState::new(ProcessConfig {
            enable_filter: true,
            filter: FilterConfig {
                num_filter: 3,
                auto_reset: true,
                fc: [1.0, 0.0, 1.0, 0.0], // sum preset
                oc: [1.0, 0.0, 0.0, 0.0],
                rc: [0.0, 1.0],
                ..Default::default()
            },
            output_type: Some(NDDataType::Float64),
            ..Default::default()
        });

        // Frame 0 (reset): num_filtered becomes 1
        let _ = state.process(&pool(), &make_f64_array(&[100.0])).unwrap();
        assert_eq!(state.num_filtered, 1);

        // Frame 1: num_filtered becomes 2
        let _ = state.process(&pool(), &make_f64_array(&[100.0])).unwrap();
        assert_eq!(state.num_filtered, 2);

        // Frame 2: num_filtered becomes 3 = num_filter, triggers auto_reset on next
        let _ = state.process(&pool(), &make_f64_array(&[100.0])).unwrap();
        assert_eq!(state.num_filtered, 3);

        // Frame 3: auto_reset fires (num_filtered >= num_filter), filter is reset
        let _ = state.process(&pool(), &make_f64_array(&[200.0])).unwrap();
        // After reset + processing, num_filtered should be 1
        assert_eq!(state.num_filtered, 1, "fresh start after auto reset");
    }

    #[test]
    fn test_filter_with_offset_scale() {
        // Test that f_offset/f_scale and o_offset/o_scale are applied in C++ manner:
        // F1 = fScale * (fc1 + fc2/N), O1 = oScale * (oc1 + oc2/N)
        // CopyToFilter: fc=[0,0,1,0], oc=[1,0,0,0]
        let mut state = ProcessState::new(ProcessConfig {
            enable_filter: true,
            filter: FilterConfig {
                num_filter: 10,
                fc: [0.0, 0.0, 1.0, 0.0], // F1=0, F2=fScale*1
                oc: [1.0, 0.0, 0.0, 0.0], // O1=oScale*1, O2=0
                rc: [0.0, 1.0],
                f_offset: 10.0,
                f_scale: 2.0,
                o_offset: 5.0,
                o_scale: 3.0,
                ..Default::default()
            },
            output_type: Some(NDDataType::Float64),
            ..Default::default()
        });

        // C++ NDPluginProcess.cpp:220-227 doProcess (newFilter uses ORIGINAL data[i]):
        //   newData   = oOffset + O1*filter[i] + O2*data[i];
        //   newFilter = fOffset + F1*filter[i] + F2*data[i];
        //   data[i]   = newData; filter[i] = newFilter;
        //
        // Frame 0: reset: filter = 0 + 0*filter + 1*50 = 50
        // N=1: F1=2*(0+0/1)=0, F2=2*(1+0/1)=2, O1=3*(1+0/1)=3, O2=0
        // data   = 5 + 3*50 + 0 = 155
        // filter = 10 + 0*50 + 2*50(orig data) = 110
        let r0 = state
            .process(&pool(), &make_f64_array(&[50.0]))
            .unwrap()
            .unwrap();
        let v0 = r0.data().get_as_f64(0).unwrap();
        assert!((v0 - 155.0).abs() < 1e-9, "frame 0: got {v0}");

        // Frame 1: data=20, filter=110
        // N=2: F1=0, F2=2, O1=3, O2=0
        // data   = 5 + 3*110 + 0 = 335
        // filter = 10 + 0 + 2*20(orig data) = 50
        let r1 = state
            .process(&pool(), &make_f64_array(&[20.0]))
            .unwrap()
            .unwrap();
        let v1 = r1.data().get_as_f64(0).unwrap();
        assert!((v1 - 335.0).abs() < 1e-9, "frame 1: got {v1}");
    }

    #[test]
    fn test_reset_filter_manual() {
        let mut state = ProcessState::new(ProcessConfig {
            enable_filter: true,
            filter: FilterConfig {
                num_filter: 10,
                fc: [1.0, 0.0, 1.0, 0.0],
                oc: [1.0, 0.0, 0.0, 0.0],
                rc: [0.0, 1.0],
                ..Default::default()
            },
            output_type: Some(NDDataType::Float64),
            ..Default::default()
        });

        // Build up filter state
        let _ = state.process(&pool(), &make_f64_array(&[100.0])).unwrap();
        let _ = state.process(&pool(), &make_f64_array(&[100.0])).unwrap();
        assert!(state.filter_state.is_some());
        assert_eq!(state.num_filtered, 2);

        // Manual reset: C only clears the ResetFilter PV (NDPluginProcess.cpp:90-92).
        // The buffer stays, and NumFiltered is zeroed by the next frame's reset
        // loop (:210), not by the parameter write.
        state.reset_filter();
        assert!(
            state.filter_state.is_some(),
            "buffer must survive the reset"
        );
        assert_eq!(state.num_filtered, 2);

        // Next frame runs the reset formula, so num_filtered restarts at 1.
        let _ = state.process(&pool(), &make_f64_array(&[200.0])).unwrap();
        assert_eq!(state.num_filtered, 1);
    }

    #[test]
    fn test_r6_69_manual_reset_keeps_previous_filter_contents() {
        // R6-69 / NDPluginProcess.cpp:91,184,204-209 — ResetFilter does not free
        // pFilter; it is released only on an element-count mismatch. The reset
        // formula therefore reads the PREVIOUS filter contents:
        //   newFilter = rOffset + rc1*filter[i] + rc2*data[i]
        // With RC1 != 0 that differs from a filter re-seeded off the current frame.
        //
        // CopyToFilter (fc=[0,0,1,0], oc=[1,0,0,0]) makes filter[i] == the last
        // frame's input and data[i] == the pre-update filter, so the values below
        // are easy to follow.
        let cfg = || ProcessConfig {
            enable_filter: true,
            filter: FilterConfig {
                num_filter: 10,
                fc: [0.0, 0.0, 1.0, 0.0],
                oc: [1.0, 0.0, 0.0, 0.0],
                rc: [0.5, 2.0], // rc1 = 0.5 (reads the old filter), rc2 = 2.0
                r_offset: 1.0,
                ..Default::default()
            },
            output_type: Some(NDDataType::Float64),
            ..Default::default()
        };

        let mut state = ProcessState::new(cfg());
        // Frame 0 seeds the buffer from the frame itself (no prior filter):
        //   filter = 1.0 + 0.5*100 + 2.0*100 = 251, then CopyToFilter -> 100.
        let _ = state.process(&pool(), &make_f64_array(&[100.0])).unwrap();
        assert_eq!(state.filter_state.as_ref().unwrap()[0], 100.0);

        // Arm the manual reset, then send a frame of 10.
        state.reset_filter();
        let out = state
            .process(&pool(), &make_f64_array(&[10.0]))
            .unwrap()
            .unwrap();

        // Reset uses the PREVIOUS filter (100), not the current data (10):
        //   newFilter = 1.0 + 0.5*100 + 2.0*10 = 71
        // Output (O1 = 1) is that reinitialized filter value.
        assert_eq!(out.data().get_as_f64(0).unwrap(), 71.0);
        assert_eq!(state.num_filtered, 1);
        // A buffer re-seeded from the current frame would have given
        // 1.0 + 0.5*10 + 2.0*10 = 26 — the pre-fix behaviour.
    }

    #[test]
    fn test_r6_69_element_count_mismatch_frees_the_buffer() {
        // The one path that DOES release pFilter (NDPluginProcess.cpp:182-187):
        // a frame whose element count differs from the buffer's.
        let mut state = ProcessState::new(ProcessConfig {
            enable_filter: true,
            filter: FilterConfig {
                num_filter: 10,
                fc: [0.0, 0.0, 1.0, 0.0],
                oc: [1.0, 0.0, 0.0, 0.0],
                rc: [0.5, 2.0],
                r_offset: 1.0,
                ..Default::default()
            },
            output_type: Some(NDDataType::Float64),
            ..Default::default()
        });

        let _ = state.process(&pool(), &make_f64_array(&[100.0])).unwrap();
        assert_eq!(state.filter_state.as_ref().unwrap().len(), 1);

        // Two elements now: the old buffer is dropped and re-seeded from this
        // frame, so the reset reads filter[i] == data[i] == 10.
        //   newFilter = 1.0 + 0.5*10 + 2.0*10 = 26
        let out = state
            .process(&pool(), &make_f64_array(&[10.0, 10.0]))
            .unwrap()
            .unwrap();
        assert_eq!(state.filter_state.as_ref().unwrap().len(), 2);
        assert_eq!(out.data().get_as_f64(0).unwrap(), 26.0);
        assert_eq!(state.num_filtered, 1);
    }

    #[test]
    fn test_adp6_auto_offset_scale_arms_next_frame_not_trigger() {
        // C measures the trigger frame's min/max and ARMS scale/offset + clipping
        // for the NEXT frame; the trigger frame itself is emitted with the
        // pre-existing config (NDPluginProcess.cpp:164-178 measures only, 238-250
        // arms after the output array is built).
        let mut state = ProcessState::new(ProcessConfig {
            output_type: Some(NDDataType::UInt8),
            ..Default::default()
        });
        state.config.auto_offset_scale_pending = true;

        // Trigger frame: input range [10, 30]. Offset/scale were OFF going in, so
        // the frame is emitted UNSCALED — output == input converted to u8.
        let out1 = state
            .process(&pool(), &make_f64_array(&[10.0, 20.0, 30.0]))
            .unwrap()
            .unwrap();
        assert!(!state.config.auto_offset_scale_pending); // one-shot consumed
        if let NDDataView::U8(v) = out1.data().view() {
            assert_eq!(v, &[10, 20, 30]); // trigger frame NOT transformed
        } else {
            panic!("expected u8 output");
        }
        // Params armed from the trigger frame for subsequent frames:
        //   offset=-10, scale=255/20=12.75, offset/scale + clipping enabled.
        assert!(state.config.enable_offset_scale);
        assert!((state.config.offset - (-10.0)).abs() < 1e-9);
        assert!((state.config.scale - 255.0 / 20.0).abs() < 1e-9);

        // NEXT frame IS transformed with the armed params: (v-10)*12.75, clipped.
        let out2 = state
            .process(&pool(), &make_f64_array(&[10.0, 20.0, 30.0]))
            .unwrap()
            .unwrap();
        if let NDDataView::U8(v) = out2.data().view() {
            assert_eq!(v[0], 0); // (10-10)*12.75 = 0
            assert_eq!(v[2], 255); // (30-10)*12.75 = 255
        } else {
            panic!("expected u8 output");
        }
    }

    #[test]
    fn test_filter_callbacks_drops_suppressed_frame() {
        // Regression: with filter_callbacks set, a frame that has not yet
        // reached num_filter is dropped (process() returns None), not
        // forwarded as the raw input.
        let mut state = ProcessState::new(ProcessConfig {
            enable_filter: true,
            filter: FilterConfig {
                num_filter: 3,
                filter_callbacks: 1,
                fc: [1.0, 0.0, 1.0, 0.0],
                oc: [0.0, 1.0, 0.0, 0.0],
                rc: [0.0, 1.0],
                ..Default::default()
            },
            output_type: Some(NDDataType::Float64),
            ..Default::default()
        });

        // Frames 1 and 2 are below num_filter => suppressed (None).
        assert!(
            state
                .process(&pool(), &make_f64_array(&[100.0]))
                .unwrap()
                .is_none()
        );
        assert!(
            state
                .process(&pool(), &make_f64_array(&[100.0]))
                .unwrap()
                .is_none()
        );
        // Frame 3 reaches num_filter => output produced.
        assert!(
            state
                .process(&pool(), &make_f64_array(&[100.0]))
                .unwrap()
                .is_some()
        );
    }

    #[test]
    fn test_filter_recurrence_matches_cpp() {
        // Regression: the filter-state update must read the ORIGINAL input
        // data[i], not the just-updated newData. C++ computes both newData
        // and newFilter from data[i] before assigning data[i] = newData.
        //
        // C++ NDPluginProcess.cpp:220-227 doProcess:
        //   newData   = oOffset + O1*filter[i] + O2*data[i];
        //   newFilter = fOffset + F1*filter[i] + F2*data[i];  // ORIGINAL data[i]
        //   data[i]   = newData;
        //   filter[i] = newFilter;
        //
        // Average preset: fc=[1,0,1,0], oc=[0,1,0,0], rc=[0,1].
        // O1=1/N, O2=0, F1=1, F2=1, all offsets/scales default (0/1).
        // With O2=0 and oc default, the C++ recurrence is:
        //   data[k]   = filter / N
        //   filter'   = filter + input   (F2 multiplies the ORIGINAL input)
        //
        // Hand-computed reference (inputs 100, 200, 300, 400):
        //   reset: filter = 100, N = 1
        //   k0: N=1  data = 100/1   = 100      filter = 100 + 100 = 200
        //   k1: N=2  data = 200/2   = 100      filter = 200 + 200 = 400
        //   k2: N=3  data = 400/3   = 133.333  filter = 400 + 300 = 700
        //   k3: N=4  data = 700/4   = 175      filter = 700 + 400 = 1100
        //
        // The STALE/new-data variant (the 650038bb regression) computed
        //   filter' = filter + newData
        // giving filter = 100,200,300,400 and data = 100,100,100,100 —
        // diverging from C++ from frame 1 onward.
        let mut state = ProcessState::new(ProcessConfig {
            enable_filter: true,
            filter: FilterConfig {
                num_filter: 100,
                fc: [1.0, 0.0, 1.0, 0.0],
                oc: [0.0, 1.0, 0.0, 0.0],
                rc: [0.0, 1.0],
                ..Default::default()
            },
            output_type: Some(NDDataType::Float64),
            ..Default::default()
        });

        let inputs = [100.0, 200.0, 300.0, 400.0];
        let expected_data = [100.0, 100.0, 400.0 / 3.0, 175.0];
        let expected_filter = [200.0, 400.0, 700.0, 1100.0];

        for k in 0..inputs.len() {
            let r = state
                .process(&pool(), &make_f64_array(&[inputs[k]]))
                .unwrap()
                .unwrap();
            let v = r.data().get_as_f64(0).unwrap();
            assert!(
                (v - expected_data[k]).abs() < 1e-9,
                "frame {k}: data got {v}, expected {}",
                expected_data[k]
            );
            let fs = state.filter_state.as_ref().unwrap()[0];
            assert!(
                (fs - expected_filter[k]).abs() < 1e-9,
                "frame {k}: filter got {fs}, expected {}",
                expected_filter[k]
            );
        }
    }
    /// R12-63. C guards every filter term with `if (coef)`
    /// (NDPluginProcess.cpp:206-207, 221-225), so a ZERO coefficient DROPS its
    /// term. Multiplying instead is not equivalent: `0.0 * NaN` is NaN, so a
    /// single non-finite input sample poisons `filter[]` — permanently, because
    /// filter[] feeds the next frame — even though the coefficients say that
    /// term is unused.
    ///
    /// Setup: RC1=RC2=0 with ROFFSET=5, so C's reset writes `filter[i] = 5` and
    /// never touches the NaN it seeded the filter from. OC3=OC4=0 (O2=0) and
    /// FC3=FC4=0 (F2=0), so the NaN input data is dropped from both sums too.
    /// C output: `oOffset + O1*filter[i]` = 5 for EVERY element.
    #[test]
    fn r12_63_a_zero_coefficient_drops_its_term_instead_of_multiplying_it() {
        let input = make_f64_array(&[1.0, f64::NAN, 3.0]);

        let mut state = ProcessState::new(ProcessConfig {
            enable_filter: true,
            filter: FilterConfig {
                num_filter: 2,
                rc: [0.0, 0.0],
                r_offset: 5.0,
                oc: [1.0, 0.0, 0.0, 0.0],
                fc: [1.0, 0.0, 0.0, 0.0],
                ..Default::default()
            },
            ..Default::default()
        });

        let result = state.process(&pool(), &input).unwrap().unwrap();
        let NDDataView::F64(v) = result.data().view() else {
            panic!("expected an F64 output buffer, got {:?}", result.data());
        };
        assert_eq!(
            v,
            [5.0, 5.0, 5.0],
            "RC1=RC2=0 makes C's reset `filter[i] = rOffset`; O2=0 drops the NaN \
             data term. Every element is rOffset — 0.0 * NaN must not be summed in"
        );

        // And the poison must not be latent in the filter state either: a second,
        // fully finite frame still comes out clean.
        let clean = make_f64_array(&[7.0, 8.0, 9.0]);
        let result = state.process(&pool(), &clean).unwrap().unwrap();
        let NDDataView::F64(v) = result.data().view() else {
            panic!("expected an F64 output buffer");
        };
        assert!(
            v.iter().all(|x| x.is_finite()),
            "the NaN must not survive in filter[] across frames: {v:?}"
        );
    }

    #[test]
    fn process_output_comes_from_the_pool_and_is_reused() {
        let pool = pool();
        let mut state = ProcessState::new(ProcessConfig {
            output_type: Some(NDDataType::Float32),
            ..Default::default()
        });

        let first = state
            .process(&pool, &make_array(&[1, 2, 3]))
            .unwrap()
            .unwrap();
        assert_eq!(first.pool_id(), pool.id());
        let NDDataView::F32(v) = first.data().view() else {
            panic!("expected F32 output");
        };
        assert_eq!(v, &[1.0, 2.0, 3.0]);
        let ptr = v.as_ptr();
        // `last_output` holds C's pArrays[0]; release both references.
        drop(first);
        state.last_output = None;

        let second = state
            .process(&pool, &make_array(&[4, 5, 6]))
            .unwrap()
            .unwrap();
        let NDDataView::F32(v) = second.data().view() else {
            panic!("expected F32 output");
        };
        assert_eq!(v, &[4.0, 5.0, 6.0]);
        assert_eq!(v.as_ptr(), ptr, "the second frame reuses the freed buffer");
        assert_eq!(pool.num_alloc_buffers(), 1);
    }

    // --- Pass-through (C `anyProcess`) ---

    /// One case per term of C's `anyProcess` (NDPluginProcess.cpp:132-138),
    /// including both sides of the enabled-AND-valid boundary on the two
    /// correction buffers.
    #[test]
    fn any_process_is_false_only_when_every_stage_is_off() {
        let frame = |state: &mut ProcessState| state.begin_frame(3).any_process();

        let mut off = ProcessState::new(ProcessConfig::default());
        assert!(!frame(&mut off), "every stage off");

        // Background: enabled and valid, enabled with no buffer, enabled with
        // a buffer of the wrong length.
        let mut bg = ProcessState::new(ProcessConfig {
            enable_background: true,
            ..Default::default()
        });
        seed_background(&mut bg, &make_array(&[1, 2, 3]));
        assert!(frame(&mut bg), "background enabled and valid");

        let mut bg_none = ProcessState::new(ProcessConfig {
            enable_background: true,
            ..Default::default()
        });
        assert!(!frame(&mut bg_none), "background enabled, never saved");

        let mut bg_short = ProcessState::new(ProcessConfig {
            enable_background: true,
            ..Default::default()
        });
        seed_background(&mut bg_short, &make_array(&[1, 2]));
        assert!(!frame(&mut bg_short), "background enabled, wrong length");

        // Flat field: the same two sides.
        let mut ff = ProcessState::new(ProcessConfig {
            enable_flat_field: true,
            ..Default::default()
        });
        seed_flat_field(&mut ff, &make_array(&[1, 2, 3]));
        assert!(frame(&mut ff), "flat field enabled and valid");

        let mut ff_none = ProcessState::new(ProcessConfig {
            enable_flat_field: true,
            ..Default::default()
        });
        assert!(!frame(&mut ff_none), "flat field enabled, never saved");

        // The five remaining terms each stand alone.
        for (name, config) in [
            (
                "offset/scale",
                ProcessConfig {
                    enable_offset_scale: true,
                    ..Default::default()
                },
            ),
            (
                "auto offset/scale",
                ProcessConfig {
                    auto_offset_scale_pending: true,
                    ..Default::default()
                },
            ),
            (
                "low clip",
                ProcessConfig {
                    enable_low_clip: true,
                    ..Default::default()
                },
            ),
            (
                "high clip",
                ProcessConfig {
                    enable_high_clip: true,
                    ..Default::default()
                },
            ),
            (
                "filter",
                ProcessConfig {
                    enable_filter: true,
                    ..Default::default()
                },
            ),
        ] {
            let mut state = ProcessState::new(config);
            assert!(frame(&mut state), "{name} alone must process");
        }
    }

    /// The pass-through frame is the input, converted to the output type, with
    /// its identity intact -- C converts `pArray` itself
    /// (NDPluginProcess.cpp:142) and `NDArrayPool::convert` carries uniqueId
    /// and both stamps (NDArrayPool.cpp:658-660).
    #[test]
    fn pass_through_emits_the_input_unchanged() {
        let pool = NDArrayPool::new(1_000_000);
        let mut input = make_array(&[10, 20, 30]);
        input.unique_id = 42;
        input.time_stamp = 1.5;

        let proc = ProcessProcessor::new(ProcessConfig::default());
        let out = proc.process_array(&Arc::new(input), &pool);
        assert_eq!(out.output_arrays.len(), 1);
        let arr = &out.output_arrays[0];
        let NDDataView::U8(v) = arr.data().view() else {
            panic!("expected the input's UInt8 type");
        };
        assert_eq!(v, &[10, 20, 30]);
        assert_eq!(arr.unique_id, 42);
        assert_eq!(arr.time_stamp, 1.5);

        // With an output type set, the pass-through still converts.
        let proc = ProcessProcessor::new(ProcessConfig {
            output_type: Some(NDDataType::Float64),
            ..Default::default()
        });
        let out = proc.process_array(&Arc::new(make_array(&[10, 20, 30])), &pool);
        let NDDataView::F64(v) = out.output_arrays[0].data().view() else {
            panic!("expected Float64 output");
        };
        assert_eq!(v, &[10.0, 20.0, 30.0]);
    }

    /// C reaches `doCallbacks` with `doCallbacks` still 1 on the `!anyProcess`
    /// path, so the readbacks and `pArrays[0]` are published exactly as on a
    /// processed frame (NDPluginProcess.cpp:253-262).
    #[test]
    fn pass_through_still_posts_the_readbacks_and_caches_the_output() {
        use ad_core_rs::plugin::runtime::ParamUpdate;
        use asyn_rs::port::InterfaceMask;
        use asyn_rs::port::{PortDriverBase, PortFlags};

        let mut proc = ProcessProcessor::new(ProcessConfig {
            // Enabled but never saved: invalid, so the frame passes through and
            // ValidBackground must read back 0.
            enable_background: true,
            ..Default::default()
        });
        let mut base = PortDriverBase::new(
            "R132",
            1,
            PortFlags::default(),
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        );
        proc.register_params(&mut base).unwrap();

        let pool = NDArrayPool::new(1_000_000);
        proc.state.lock().reset_filter();
        let out = proc.process_array(&Arc::new(make_array(&[7, 8, 9])), &pool);

        let int_update = |r: usize| {
            out.param_updates.iter().find_map(|u| match u {
                ParamUpdate::Int32 {
                    reason: ur, value, ..
                } if *ur == r => Some(*value),
                _ => None,
            })
        };
        assert_eq!(int_update(proc.params.valid_background.unwrap()), Some(0));
        assert_eq!(int_update(proc.params.valid_flat_field.unwrap()), Some(0));
        assert_eq!(int_update(proc.params.num_filtered.unwrap()), Some(0));
        assert_eq!(int_update(proc.params.reset_filter.unwrap()), Some(0));
        assert!(
            !proc.state.lock().reset_filter_pending,
            "the one-shot reset is consumed on the pass-through path too"
        );

        // pArrays[0]: SaveBackground works off the emitted frame.
        proc.state.lock().save_background();
        assert_eq!(
            proc.state.lock().background.as_ref().unwrap().as_slice(),
            &[7.0, 8.0, 9.0]
        );
    }
}
