use rand::SeedableRng;
use rand::rngs::StdRng;

use asyn_rs::error::AsynResult;
use asyn_rs::port_handle::PortHandle;
use asyn_rs::trace::TraceMask;

use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
use ad_core_rs::color_layout::ColorLayout;
use ad_core_rs::driver::ColorMode;
use ad_core_rs::driver::acquire_task::{AcquireTask, Computed, FrameIo, FrameSource, FrameTiming};
use ad_core_rs::ndarray::NDDimension;
use ad_core_rs::ndarray_pool::{DriverArray, DriverPool, PublishedArray};
use ad_core_rs::runtime as rt;

use crate::compute::{self, SineState};
use crate::params::SimConfigSnapshot;

pub use ad_core_rs::driver::acquire_task::AcqCommand;

/// C's pRaw_, pBackground_, pRamp_ and pPeak_: pool arrays, charged from the
/// reset that allocates them to the next (simDetector.cpp:625-638).
struct SimBuffers {
    raw: DriverArray,
    background: DriverArray,
    ramp: DriverArray,
    peak: DriverArray,
}

struct TaskState {
    rng: StdRng,
    /// `None` until the next frame allocates them.
    bufs: Option<SimBuffers>,
    sine_state: SineState,
    use_background: bool,
    /// SimResetImage, taken with a config whose frame the pool refused; C
    /// clears it only once the image is converted (simDetector.cpp:713).
    reset_pending: bool,
}

impl TaskState {
    fn new() -> Self {
        Self {
            rng: StdRng::from_os_rng(),
            bufs: None,
            sine_state: SineState::new(),
            use_background: false,
            reset_pending: false,
        }
    }

    /// C computeImage: the image is computed into pRaw_ and converted into
    /// `pArrays[0]` (simDetector.cpp:694-699). A buffer the pool refused, after
    /// it printed its limit line, is computeImage's error (:640-643, :700-703).
    fn compute_frame(
        &mut self,
        pool: &DriverPool,
        config: &SimConfigSnapshot,
    ) -> Result<PublishedArray, &'static str> {
        let reset = config.reset_image || self.reset_pending;
        if reset {
            // C releases the previous buffers before allocating the new ones.
            self.bufs = None;
            self.reset_pending = true;
        }
        let layout = ColorLayout {
            color_mode: config.color_mode,
            size_x: config.max_size_x,
            size_y: config.max_size_y,
        };

        let b = match &mut self.bufs {
            Some(b) => b,
            None => {
                let alloc = || {
                    pool.alloc(layout.make_dims(), config.data_type)
                        .map_err(|_| "error allocating raw buffer")
                };
                self.bufs.insert(SimBuffers {
                    raw: alloc()?,
                    background: alloc()?,
                    ramp: alloc()?,
                    peak: alloc()?,
                })
            }
        };
        compute::compute_frame(
            b.raw.fill().data_mut().view_mut(),
            b.background.fill().data_mut().view_mut(),
            b.ramp.fill().data_mut().view_mut(),
            b.peak.fill().data_mut().view_mut(),
            &mut self.sine_state,
            &layout,
            config.sim_mode,
            &config.gains,
            &config.peak,
            &config.sine,
            config.offset,
            config.noise,
            &mut self.use_background,
            reset,
            &mut self.rng,
        );

        let (x_dim, y_dim) = match config.color_mode {
            ColorMode::RGB1 => (1, 2),
            ColorMode::RGB2 => (0, 2),
            _ => (0, 1),
        };
        let mut dims_out = b.raw.dims.clone();
        for (dim, axis) in [(x_dim, config.x), (y_dim, config.y)] {
            dims_out[dim] = NDDimension {
                size: axis.size,
                offset: axis.min,
                binning: axis.bin,
                reverse: axis.reverse,
            };
        }

        let Some(frame) = pool.owner().replace_array(0, || {
            let mut frame = pool
                .pool()
                .convert(&b.raw, &dims_out, config.data_type)
                .ok()?;
            // C computeImage labels every image (simDetector.cpp:171); the
            // attribute is what `NDArray::info` reads the layout from.
            frame.attributes.add(NDAttribute::new_static(
                "ColorMode",
                "Color mode",
                NDAttrSource::Driver,
                NDAttrValue::Int32(config.color_mode as i32),
            ));
            pool.adopt(frame)
        }) else {
            return Err("error allocating buffer in convert()");
        };
        self.reset_pending = false;
        Ok(frame)
    }
}

impl FrameSource for TaskState {
    type Config = SimConfigSnapshot;

    async fn read_config(&mut self, port_handle: &PortHandle) -> AsynResult<SimConfigSnapshot> {
        SimConfigSnapshot::read_via_handle(port_handle).await
    }

    fn timing(config: &SimConfigSnapshot) -> FrameTiming {
        FrameTiming {
            image_mode: config.image_mode,
            acquire_time: config.acquire_time,
            acquire_period: config.acquire_period,
        }
    }

    async fn compute(&mut self, config: &mut SimConfigSnapshot, io: &mut FrameIo<'_>) -> Computed {
        match self.compute_frame(io.pool, config) {
            Ok(frame) => Computed::Frame(frame),
            Err(error) => {
                let port = io.port_handle;
                port.trace().output(
                    port.port_name(),
                    TraceMask::ERROR,
                    &format!("simDetector:computeImage: {error}\n"),
                );
                Computed::Refused
            }
        }
    }
}

/// Start the acquisition task thread.
pub(crate) fn start_acquisition_task(task: AcquireTask) -> std::thread::JoinHandle<()> {
    rt::run_thread_named(
        "SimDetTask",
        rt::ThreadPriority::Medium,
        rt::StackSizeClass::Medium,
        move || task.run(TaskState::new()),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::driver::create_sim_detector;
    use ad_core_rs::driver::{ADStatus, ImageMode};
    use ad_core_rs::ndarray::NDDataType;
    use ad_core_rs::plugin::channel::NDArrayOutput;
    use std::sync::Arc;
    use std::time::Duration;

    #[test]
    fn test_single_mode_auto_stop() {
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM_TEST").unwrap(),
            32,
            32,
            NDDataType::UInt8 as i32,
            1_000_000,
            NDArrayOutput::new(),
        )
        .unwrap();
        let handle = rt.port_handle();

        handle
            .write_int32_blocking(rt.ad_params.image_mode, 0, ImageMode::Single as i32)
            .unwrap();
        handle
            .write_float64_blocking(rt.ad_params.acquire_time, 0, 0.001)
            .unwrap();
        handle
            .write_float64_blocking(rt.ad_params.acquire_period, 0, 0.001)
            .unwrap();

        // Start acquisition
        handle
            .write_int32_blocking(rt.ad_params.acquire, 0, 1)
            .unwrap();

        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while handle.read_int32_blocking(rt.ad_params.acquire, 0).unwrap() != 0 {
            assert!(
                std::time::Instant::now() < deadline,
                "acquire should be 0 after Single mode completes"
            );
            std::thread::sleep(Duration::from_millis(5));
        }
        let counter = handle
            .read_int32_blocking(rt.ad_params.base.array_counter, 0)
            .unwrap();
        assert!(counter >= 1, "should have produced at least 1 frame");
    }

    /// C `computeImage` puts the colour axis where the mode says
    /// (simDetector.cpp:599-623): RGB1 first, RGB2 between X and Y, RGB3 last.
    #[test]
    fn each_rgb_mode_puts_the_colour_axis_where_c_does() {
        use ad_core_rs::driver::ColorMode;
        let (acq_tx, _acq_rx) = rt::command_channel(1);
        let mut det = crate::driver::SimDetector::new(
            "SIM_RGB_DIMS",
            8,
            4,
            NDDataType::UInt8 as i32,
            1_000_000,
            acq_tx,
        )
        .unwrap();
        for (mode, dims) in [
            (ColorMode::Mono, vec![8, 4]),
            (ColorMode::RGB1, vec![3, 8, 4]),
            (ColorMode::RGB2, vec![8, 3, 4]),
            (ColorMode::RGB3, vec![8, 4, 3]),
        ] {
            det.ad
                .port_base
                .set_int32_param(det.ad.params.base.color_mode, 0, mode as i32)
                .unwrap();
            let config = SimConfigSnapshot::read_from(
                &mut det.ad.port_base,
                &det.ad.params,
                &det.sim_params,
            )
            .unwrap();
            let frame = TaskState::new()
                .compute_frame(&det.ad.pool, &config)
                .unwrap();
            let got: Vec<usize> = frame.dims.iter().map(|d| d.size).collect();
            assert_eq!(got, dims, "{mode:?}");
        }
    }

    /// C `computeImage` fixes the region to lie in the sensor and to whole
    /// bins, storing each fix back (simDetector.cpp:541-590), and converts it
    /// binned, offset and reversed (:684-699).
    #[test]
    fn the_frame_is_the_fitted_region_binned_and_reversed() {
        use ad_core_rs::color_layout::ColorLayout;
        let (acq_tx, _acq_rx) = rt::command_channel(1);
        let mut det = crate::driver::SimDetector::new(
            "SIM_REGION",
            8,
            4,
            NDDataType::UInt8 as i32,
            1_000_000,
            acq_tx,
        )
        .unwrap();
        let p = det.ad.params;
        let x_params = [p.min_x, p.size_x, p.bin_x, p.reverse_x];
        let y_params = [p.min_y, p.size_y, p.bin_y, p.reverse_y];
        // (MinX, SizeX, BinX, ReverseX) written, then as fitted; the same for Y.
        for (x, fit_x, y, fit_y) in [
            ([-3, 100, 3, 1], [0, 6, 3, 1], [1, 5, 0, 1], [1, 3, 1, 1]),
            ([9, 0, 7, 0], [7, 1, 1, 0], [2, 2, 5, 0], [2, 2, 2, 0]),
            ([1, 7, 2, 0], [1, 6, 2, 0], [0, 4, 1, 0], [0, 4, 1, 0]),
        ] {
            for mode in [
                ColorMode::Mono,
                ColorMode::RGB1,
                ColorMode::RGB2,
                ColorMode::RGB3,
            ] {
                let base = &mut det.ad.port_base;
                base.set_int32_param(p.base.color_mode, 0, mode as i32)
                    .unwrap();
                for (params, values) in [(x_params, x), (y_params, y)] {
                    for (reason, value) in params.into_iter().zip(values) {
                        base.set_int32_param(reason, 0, value).unwrap();
                    }
                }
                let config =
                    SimConfigSnapshot::read_from(base, &det.ad.params, &det.sim_params).unwrap();
                for (params, fit) in [(x_params, fit_x), (y_params, fit_y)] {
                    let stored = params.map(|r| det.ad.port_base.get_int32_param(r, 0).unwrap());
                    assert_eq!(stored, fit, "{mode:?}");
                }

                let mut state = TaskState::new();
                let frame = state.compute_frame(&det.ad.pool, &config).unwrap();
                let [min_x, size_x, bin_x, rev_x] = fit_x.map(|v| v as usize);
                let [min_y, size_y, bin_y, rev_y] = fit_y.map(|v| v as usize);
                let (nx, ny) = (size_x / bin_x, size_y / bin_y);
                let info = frame.info();
                for (dim, (size, offset, binning, reverse)) in [
                    (info.x_dim, (nx, min_x, bin_x, rev_x == 1)),
                    (info.y_dim, (ny, min_y, bin_y, rev_y == 1)),
                ] {
                    let d = &frame.dims[dim];
                    assert_eq!(
                        (d.size, d.offset, d.binning, d.reverse),
                        (size, offset, binning, reverse),
                        "{mode:?}"
                    );
                }

                let raw_layout = ColorLayout {
                    color_mode: mode,
                    size_x: 8,
                    size_y: 4,
                };
                let out_layout = ColorLayout {
                    color_mode: mode,
                    size_x: nx,
                    size_y: ny,
                };
                let raw = state.bufs.as_ref().unwrap().raw.data().as_u8_slice();
                let mut want = vec![0u8; out_layout.num_elements()];
                for oy in 0..ny {
                    for ox in 0..nx {
                        let sx = if rev_x == 1 { nx - 1 - ox } else { ox };
                        let sy = if rev_y == 1 { ny - 1 - oy } else { oy };
                        for c in 0..out_layout.num_colors() {
                            let mut sum = 0u8;
                            for dy in 0..bin_y {
                                for dx in 0..bin_x {
                                    let (rx, ry) =
                                        (min_x + sx * bin_x + dx, min_y + sy * bin_y + dy);
                                    sum = sum.wrapping_add(raw[raw_layout.index(rx, ry, c)]);
                                }
                            }
                            want[out_layout.index(ox, oy, c)] = sum;
                        }
                    }
                }
                assert_eq!(
                    frame.data().as_u8_slice(),
                    &want[..],
                    "{mode:?} {x:?} {y:?}"
                );
            }
        }
    }

    /// C `computeImage` converts into an array from the driver's own pool
    /// (simDetector.cpp:696), so `pArray->pDriver` is this driver and its
    /// queued count is the one a downstream queue counts on.
    #[test]
    fn a_frame_comes_from_the_driver_pool() {
        use ad_core_rs::plugin::channel::ndarray_channel;

        let (sender, mut receiver) = ndarray_channel("SIM_POOL_DOWN", 4);
        let mut output = NDArrayOutput::new();
        output.add(sender);
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM_POOL").unwrap(),
            8,
            8,
            NDDataType::UInt8 as i32,
            1_000_000,
            output,
        )
        .unwrap();
        let handle = rt.port_handle();
        // The ArrayCallbacks record's PINI; the driver leaves it unset as C does.
        handle
            .write_int32_blocking(rt.ad_params.base.array_callbacks, 0, 1)
            .unwrap();
        handle
            .write_int32_blocking(rt.ad_params.image_mode, 0, ImageMode::Single as i32)
            .unwrap();
        handle
            .write_float64_blocking(rt.ad_params.acquire_time, 0, 0.001)
            .unwrap();
        handle
            .write_int32_blocking(rt.ad_params.acquire, 0, 1)
            .unwrap();

        let frame = receiver.blocking_recv().unwrap();
        let owner = frame.owner().expect("frame from an owned pool");
        assert!(Arc::ptr_eq(&owner, rt.pool().owner()));
    }

    /// One image, then `PreAllocBuffers`: C keeps the image as `pArrays[0]`
    /// (simDetector.cpp:696) whether or not it calls back, so the pool copies
    /// it (asynNDArrayDriver.cpp:717-726).
    #[test]
    fn one_image_is_the_pre_alloc_template() {
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM_PREALLOC").unwrap(),
            8,
            8,
            NDDataType::UInt8 as i32,
            1_000_000,
            NDArrayOutput::new(),
        )
        .unwrap();
        let h = rt.port_handle();
        let p = rt.ad_params;
        h.write_int32_blocking(p.image_mode, 0, ImageMode::Single as i32)
            .unwrap();
        h.write_float64_blocking(p.acquire_time, 0, 0.001).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while h.read_int32_blocking(p.base.array_counter, 0).unwrap() < 1
            || h.read_int32_blocking(p.acquire, 0).unwrap() != 0
        {
            assert!(std::time::Instant::now() < deadline, "no image");
            std::thread::sleep(Duration::from_millis(5));
        }
        h.write_int32_blocking(p.base.pool_poll_stats, 0, 1)
            .unwrap();
        let before = h.read_int32_blocking(p.base.pool_alloc_buffers, 0).unwrap();
        h.write_int32_blocking(p.base.pool_num_pre_alloc_buffers, 0, 2)
            .unwrap();
        h.write_int32_blocking(p.base.pool_pre_alloc, 0, 1).unwrap();
        let after = h.read_int32_blocking(p.base.pool_alloc_buffers, 0).unwrap();
        assert_eq!(after - before, 2);
    }

    /// C fills pArrays[0] in computeImage before the exposure wait
    /// (simDetector.cpp:697), so PreAllocBuffers during an exposure copies
    /// the image being exposed.
    #[test]
    fn pre_alloc_during_an_exposure_copies_the_image() {
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM_PREALLOC_EXP").unwrap(),
            8,
            8,
            NDDataType::UInt8 as i32,
            1_000_000,
            NDArrayOutput::new(),
        )
        .unwrap();
        let h = rt.port_handle();
        let p = rt.ad_params;
        h.write_int32_blocking(p.image_mode, 0, ImageMode::Continuous as i32)
            .unwrap();
        h.write_float64_blocking(p.acquire_time, 0, 1.0).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while h.read_int32_blocking(p.base.array_counter, 0).unwrap() < 1 {
            assert!(std::time::Instant::now() < deadline, "no image");
            std::thread::sleep(Duration::from_millis(5));
        }
        std::thread::sleep(Duration::from_millis(200));
        h.write_int32_blocking(p.base.pool_poll_stats, 0, 1)
            .unwrap();
        let before = h.read_int32_blocking(p.base.pool_alloc_buffers, 0).unwrap();
        h.write_int32_blocking(p.base.pool_num_pre_alloc_buffers, 0, 2)
            .unwrap();
        h.write_int32_blocking(p.base.pool_pre_alloc, 0, 1).unwrap();
        let after = h.read_int32_blocking(p.base.pool_alloc_buffers, 0).unwrap();
        assert_eq!(h.read_int32_blocking(p.base.array_counter, 0).unwrap(), 1);
        h.write_int32_blocking(p.acquire, 0, 0).unwrap();
        assert_eq!(after - before, 2);
    }

    /// C releases pArrays[0] and converts the next image into it under the
    /// driver lock (simDetector.cpp:694-699), so free-running, a reader never
    /// finds the slot empty once the first image is there.
    #[test]
    fn a_free_running_acquisition_never_leaves_parrays0_empty() {
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM_SLOT_FREE").unwrap(),
            1024,
            1024,
            NDDataType::UInt16 as i32,
            64_000_000,
            NDArrayOutput::new(),
        )
        .unwrap();
        let h = rt.port_handle();
        let p = rt.ad_params;
        h.write_int32_blocking(p.image_mode, 0, ImageMode::Continuous as i32)
            .unwrap();
        h.write_float64_blocking(p.acquire_time, 0, 0.0).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        let owner = rt.pool().owner();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(60));
        while owner.array(0).is_none() {
            assert!(std::time::Instant::now() < deadline, "no image");
            std::thread::yield_now();
        }
        let first = h.read_int32_blocking(p.base.array_counter, 0).unwrap();
        let (mut samples, mut empty) = (0u32, 0u32);
        while h.read_int32_blocking(p.base.array_counter, 0).unwrap() < first + 3 {
            assert!(std::time::Instant::now() < deadline, "no third image");
            for _ in 0..100 {
                samples += 1;
                empty += u32::from(owner.array(0).is_none());
                std::thread::yield_now();
            }
        }
        h.write_int32_blocking(p.acquire, 0, 0).unwrap();
        assert_eq!(
            empty, 0,
            "{empty} of {samples} samples found pArrays[0] empty"
        );
    }

    /// C computes into pRaw_, pBackground_, pRamp_ and pPeak_ from the pool
    /// (simDetector.cpp:635-638) beside pArrays[0], so one image then
    /// PreAllocBuffers(3) leaves 8 buffers, 3 free, as the C IOC reports.
    #[test]
    fn the_compute_buffers_come_from_the_pool() {
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM_POOL_BUFS").unwrap(),
            8,
            8,
            NDDataType::UInt8 as i32,
            1_000_000,
            NDArrayOutput::new(),
        )
        .unwrap();
        let h = rt.port_handle();
        let p = rt.ad_params;
        h.write_int32_blocking(p.image_mode, 0, ImageMode::Single as i32)
            .unwrap();
        h.write_float64_blocking(p.acquire_time, 0, 0.001).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while h.read_int32_blocking(p.base.array_counter, 0).unwrap() < 1
            || h.read_int32_blocking(p.acquire, 0).unwrap() != 0
        {
            assert!(std::time::Instant::now() < deadline, "no image");
            std::thread::sleep(Duration::from_millis(5));
        }
        h.write_int32_blocking(p.base.pool_num_pre_alloc_buffers, 0, 3)
            .unwrap();
        h.write_int32_blocking(p.base.pool_pre_alloc, 0, 1).unwrap();
        h.write_int32_blocking(p.base.pool_poll_stats, 0, 1)
            .unwrap();
        let alloc = h.read_int32_blocking(p.base.pool_alloc_buffers, 0).unwrap();
        let free = h.read_int32_blocking(p.base.pool_free_buffers, 0).unwrap();
        assert_eq!((alloc, free), (8, 3));
    }

    /// C `simDetector::simTask` runs `getAttributes` on every image before
    /// its callback (simDetector.cpp:828), so the `NDAttributesFile` set and
    /// its `PARAM` values ride on each frame.
    #[test]
    fn a_frame_carries_the_attributes_file_set() {
        use ad_core_rs::attributes::NDAttrValue;
        use ad_core_rs::plugin::channel::ndarray_channel;

        let (sender, mut receiver) = ndarray_channel("SIM_ATTR_DOWN", 4);
        let mut output = NDArrayOutput::new();
        output.add(sender);
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM_ATTR").unwrap(),
            8,
            8,
            NDDataType::UInt8 as i32,
            1_000_000,
            output,
        )
        .unwrap();
        let handle = rt.port_handle();
        // The ArrayCallbacks record's PINI; the driver leaves it unset as C does.
        handle
            .write_int32_blocking(rt.ad_params.base.array_callbacks, 0, 1)
            .unwrap();
        let file = rt.ad_params.base.attributes_file;
        let xml = r#"<Attributes>
            <Attribute name="Counter" type="PARAM" source="ARRAY_COUNTER" datatype="INT"/>
        </Attributes>"#;
        handle
            .submit_blocking(
                asyn_rs::request::RequestOp::OctetWrite { data: xml.into() },
                asyn_rs::user::AsynUser::new(file),
            )
            .unwrap();
        handle
            .write_int32_blocking(rt.ad_params.image_mode, 0, ImageMode::Single as i32)
            .unwrap();
        handle
            .write_float64_blocking(rt.ad_params.acquire_time, 0, 0.001)
            .unwrap();
        handle
            .write_int32_blocking(rt.ad_params.acquire, 0, 1)
            .unwrap();

        let frame = receiver.blocking_recv().unwrap();
        assert_eq!(
            frame.attributes.get("Counter").map(|a| &a.value),
            Some(&NDAttrValue::Int32(frame.unique_id))
        );
    }

    #[test]
    fn test_continuous_mode_produces_frames() {
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM_CONT").unwrap(),
            16,
            16,
            NDDataType::UInt8 as i32,
            1_000_000,
            NDArrayOutput::new(),
        )
        .unwrap();
        let handle = rt.port_handle();

        handle
            .write_int32_blocking(rt.ad_params.image_mode, 0, ImageMode::Continuous as i32)
            .unwrap();
        handle
            .write_float64_blocking(rt.ad_params.acquire_time, 0, 0.001)
            .unwrap();
        handle
            .write_float64_blocking(rt.ad_params.acquire_period, 0, 0.002)
            .unwrap();

        // Start acquisition
        handle
            .write_int32_blocking(rt.ad_params.acquire, 0, 1)
            .unwrap();

        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while handle
            .read_int32_blocking(rt.ad_params.base.array_counter, 0)
            .unwrap()
            < 2
        {
            assert!(
                std::time::Instant::now() < deadline,
                "should have produced multiple frames"
            );
            std::thread::sleep(Duration::from_millis(5));
        }

        // Stop acquisition
        handle
            .write_int32_blocking(rt.ad_params.acquire, 0, 0)
            .unwrap();
    }

    #[test]
    fn test_stop_during_acquisition() {
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM_STOP").unwrap(),
            8,
            8,
            NDDataType::UInt8 as i32,
            1_000_000,
            NDArrayOutput::new(),
        )
        .unwrap();
        let handle = rt.port_handle();

        handle
            .write_int32_blocking(rt.ad_params.image_mode, 0, ImageMode::Continuous as i32)
            .unwrap();
        handle
            .write_float64_blocking(rt.ad_params.acquire_time, 0, 0.5)
            .unwrap();
        handle
            .write_float64_blocking(rt.ad_params.acquire_period, 0, 1.0)
            .unwrap();

        // Start acquisition
        handle
            .write_int32_blocking(rt.ad_params.acquire, 0, 1)
            .unwrap();

        std::thread::sleep(std::time::Duration::from_millis(50));

        // Stop during long exposure
        handle
            .write_int32_blocking(rt.ad_params.acquire, 0, 0)
            .unwrap();

        std::thread::sleep(std::time::Duration::from_millis(100));

        let acquire = handle.read_int32_blocking(rt.ad_params.acquire, 0).unwrap();
        assert_eq!(acquire, 0);
    }

    /// `caput AcquireTime inf` and `caput AcquirePeriod inf` are doubles the
    /// driver stores. The exposure and period waits panicked converting them,
    /// killing the task, so a stop never brought the detector back to Idle.
    /// Each now waits for the stop.
    #[test]
    fn an_infinite_exposure_or_period_waits_for_the_stop() {
        for (port, acquire_time, acquire_period) in [
            ("SIM_INF_EXPOSURE", f64::INFINITY, 0.0),
            ("SIM_INF_PERIOD", 0.001, f64::INFINITY),
        ] {
            let rt = create_sim_detector(
                &asyn_rs::registry::claim_port(port).unwrap(),
                8,
                8,
                NDDataType::UInt8 as i32,
                1_000_000,
                NDArrayOutput::new(),
            )
            .unwrap();
            let h = rt.port_handle();
            let p = rt.ad_params;
            h.write_int32_blocking(p.image_mode, 0, ImageMode::Continuous as i32)
                .unwrap();
            h.write_float64_blocking(p.acquire_time, 0, acquire_time)
                .unwrap();
            h.write_float64_blocking(p.acquire_period, 0, acquire_period)
                .unwrap();
            h.write_int32_blocking(p.acquire, 0, 1).unwrap();
            let deadline =
                epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            // Exposing until the stop, or waiting out the period after a
            // frame (simDetector.cpp:855-860).
            let (status, frames) = if acquire_time.is_finite() {
                (ADStatus::Waiting, 1)
            } else {
                (ADStatus::Acquire, 0)
            };
            let waiting = || {
                h.read_int32_blocking(p.status, 0).unwrap() == status as i32
                    && h.read_int32_blocking(p.base.array_counter, 0).unwrap() >= frames
            };
            while !waiting() {
                assert!(std::time::Instant::now() < deadline, "{port}: never waited");
                std::thread::sleep(Duration::from_millis(5));
            }
            h.write_int32_blocking(p.acquire, 0, 0).unwrap();
            while h.read_int32_blocking(p.status, 0).unwrap() != ADStatus::Idle as i32 {
                assert!(
                    std::time::Instant::now() < deadline,
                    "{port}: the stop did not end the wait"
                );
                std::thread::sleep(Duration::from_millis(5));
            }
        }
    }

    /// C reads ImageMode at the top of every frame (simDetector.cpp:762) and
    /// the geometry in computeImage (:524-529), so SizeX or ImageMode written
    /// while acquiring shapes the next frame.
    #[test]
    fn a_setting_written_while_acquiring_takes_effect_on_the_next_frame() {
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM_LIVE_SETTINGS").unwrap(),
            16,
            16,
            NDDataType::UInt8 as i32,
            1_000_000,
            NDArrayOutput::new(),
        )
        .unwrap();
        let h = rt.port_handle();
        let p = rt.ad_params;
        h.write_int32_blocking(p.image_mode, 0, ImageMode::Continuous as i32)
            .unwrap();
        h.write_float64_blocking(p.acquire_time, 0, 0.001).unwrap();
        h.write_float64_blocking(p.acquire_period, 0, 0.002)
            .unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        let wait_for = |what: &str, done: &dyn Fn() -> bool| {
            while !done() {
                assert!(std::time::Instant::now() < deadline, "{what}");
                std::thread::sleep(Duration::from_millis(5));
            }
        };
        wait_for("no first frame", &|| {
            h.read_int32_blocking(p.base.array_counter, 0).unwrap() >= 1
        });
        h.write_int32_blocking(p.size_x, 0, 8).unwrap();
        wait_for("SizeX 8 never reached a frame", &|| {
            h.read_int32_blocking(p.base.array_size_x, 0).unwrap() == 8
        });
        h.write_int32_blocking(p.image_mode, 0, ImageMode::Single as i32)
            .unwrap();
        wait_for("ImageMode Single never ended the run", &|| {
            h.read_int32_blocking(p.acquire, 0).unwrap() == 0
        });
    }

    /// simTask posts Acquire and Readout for each frame, and Waiting after one
    /// that took less than AcquirePeriod (simDetector.cpp:767-773, :807,
    /// :855-860), and ends a Multiple run Idle with "Waiting for acquisition"
    /// (:838-849); a stop during the exposure leaves a Single run Aborted and a
    /// Continuous one Idle (:792-800).
    #[test]
    fn each_frame_walks_simtask_s_states() {
        use asyn_rs::interrupt::InterruptFilter;
        use asyn_rs::param::ParamValue;
        let claim = asyn_rs::registry::claim_port("SIM_STATES").unwrap();
        let rt = create_sim_detector(
            &claim,
            8,
            8,
            NDDataType::UInt8 as i32,
            1_000_000,
            NDArrayOutput::new(),
        )
        .unwrap();
        let h = rt.port_handle();
        // An unpublished port's interruptAccept gate stays shut.
        claim
            .publish(h.clone(), &asyn_rs::registry::open_owner())
            .unwrap();
        let p = rt.ad_params;
        let log = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let posts = log.clone();
        let _status = h
            .interrupts()
            .register_sync_callback(
                InterruptFilter {
                    reason: Some(p.status),
                    ..Default::default()
                },
                move |iv| {
                    if let ParamValue::Int32(v) = iv.value {
                        let mut posts = posts.lock();
                        if posts.last() != Some(&v) {
                            posts.push(v);
                        }
                    }
                },
            )
            .unwrap();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        let wait_for = |what: &str, done: &dyn Fn() -> bool| {
            while !done() {
                assert!(std::time::Instant::now() < deadline, "{what}");
                std::thread::sleep(Duration::from_millis(5));
            }
        };
        let states = |states: &[ADStatus]| states.iter().map(|&s| s as i32).collect::<Vec<_>>();

        h.write_int32_blocking(p.image_mode, 0, ImageMode::Multiple as i32)
            .unwrap();
        h.write_int32_blocking(p.num_images, 0, 2).unwrap();
        h.write_float64_blocking(p.acquire_time, 0, 0.001).unwrap();
        let run = |period: f64| {
            h.write_float64_blocking(p.acquire_period, 0, period)
                .unwrap();
            log.lock().clear();
            h.write_int32_blocking(p.acquire, 0, 1).unwrap();
            wait_for("the Multiple run never ended", &|| {
                h.read_int32_blocking(p.acquire, 0).unwrap() == 0
            });
            log.lock().clone()
        };
        let no_wait = states(&[
            ADStatus::Acquire,
            ADStatus::Readout,
            ADStatus::Acquire,
            ADStatus::Readout,
            ADStatus::Idle,
        ]);
        assert_eq!(run(0.0), no_wait);
        // On a loaded machine a frame may outlast any given period.
        let mut period = 0.05;
        let mut walked = run(period);
        while walked == no_wait && period < fact_budget::FACT_BUDGET.as_secs_f64() {
            period *= 2.0;
            walked = run(period);
        }
        assert_eq!(
            walked,
            states(&[
                ADStatus::Acquire,
                ADStatus::Readout,
                ADStatus::Waiting,
                ADStatus::Acquire,
                ADStatus::Readout,
                ADStatus::Idle,
            ]),
            "AcquirePeriod {period}"
        );
        let message = h
            .get_string_param_blocking(p.status_message, 0, 64)
            .unwrap();
        assert_eq!(message, b"Waiting for acquisition");

        h.write_float64_blocking(p.acquire_time, 0, 10.0).unwrap();
        for (mode, stopped) in [
            (ImageMode::Single, ADStatus::Aborted),
            (ImageMode::Continuous, ADStatus::Idle),
        ] {
            h.write_int32_blocking(p.image_mode, 0, mode as i32)
                .unwrap();
            log.lock().clear();
            h.write_int32_blocking(p.acquire, 0, 1).unwrap();
            wait_for("no exposure", &|| {
                log.lock().last() == Some(&(ADStatus::Acquire as i32))
            });
            h.write_int32_blocking(p.acquire, 0, 0).unwrap();
            wait_for(
                &format!("{mode:?}: the stop never ended the exposure"),
                &|| log.lock().last() == Some(&(stopped as i32)),
            );
            assert_eq!(
                *log.lock(),
                states(&[ADStatus::Acquire, stopped]),
                "{mode:?}"
            );
        }
    }

    /// The shipped st.cmd's pool, 50 MB for 1024x1024 (scaled here to 32x32),
    /// refuses Int32 RGB1. simTask tries a refused frame again in Acquire
    /// (simDetector.cpp:776-777) after computeImage prints its error; the
    /// retry was a loop that never read the stop.
    #[test]
    fn a_refused_frame_is_retried_each_period_until_the_stop() {
        use ad_core_rs::driver::ColorMode;
        use asyn_rs::trace::TraceFile;
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM_REFUSED").unwrap(),
            32,
            32,
            NDDataType::UInt8 as i32,
            50_000_000 / 1024,
            NDArrayOutput::new(),
        )
        .unwrap();
        let h = rt.port_handle();
        let p = rt.ad_params;
        let log = tempfile::NamedTempFile::new().unwrap();
        h.trace().set_trace_file(
            Some(h.port_name()),
            TraceFile::File(Arc::new(std::sync::Mutex::new(log.reopen().unwrap()))),
        );
        h.write_int32_blocking(p.base.data_type, 0, NDDataType::Int32 as i32)
            .unwrap();
        h.write_int32_blocking(p.base.color_mode, 0, ColorMode::RGB1 as i32)
            .unwrap();
        h.write_int32_blocking(p.image_mode, 0, ImageMode::Single as i32)
            .unwrap();
        let period = 0.05;
        h.write_float64_blocking(p.acquire_period, 0, period)
            .unwrap();
        let started = std::time::Instant::now();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        let computes = || {
            std::fs::read_to_string(log.path())
                .unwrap()
                .matches("simDetector:computeImage: error allocating")
                .count()
        };
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        let mut seen = computes();
        while seen < 3 {
            assert!(
                std::time::Instant::now() < deadline,
                "{seen} computes: the refused frame was not retried"
            );
            std::thread::sleep(Duration::from_millis(5));
            seen = computes();
        }
        let elapsed = started.elapsed().as_secs_f64();
        assert!(
            seen as f64 <= elapsed / period + 2.0,
            "{seen} computes in {elapsed} s at a {period} s period"
        );
        assert_eq!(
            h.read_int32_blocking(p.status, 0).unwrap(),
            ADStatus::Acquire as i32
        );
        assert_eq!(h.read_int32_blocking(p.base.array_counter, 0).unwrap(), 0);

        h.write_int32_blocking(p.acquire, 0, 0).unwrap();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while h.read_int32_blocking(p.status, 0).unwrap() != ADStatus::Aborted as i32
            || h.read_int32_blocking(p.acquire_busy, 0).unwrap() != 0
        {
            assert!(
                std::time::Instant::now() < deadline,
                "the stop never ended the retries"
            );
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    /// simTask reads NDArrayCounter, ADNumImages and ADNumImagesCounter at
    /// each readout (simDetector.cpp:813-820), so a counter a client writes
    /// mid-run is the one the next frame counts on from.
    #[test]
    fn the_readout_counts_on_from_the_counters_in_the_params() {
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM_COUNTERS").unwrap(),
            8,
            8,
            NDDataType::UInt8 as i32,
            1_000_000,
            NDArrayOutput::new(),
        )
        .unwrap();
        let h = rt.port_handle();
        let p = rt.ad_params;
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        let wait_for = |what: &str, done: &dyn Fn() -> bool| {
            while !done() {
                assert!(std::time::Instant::now() < deadline, "{what}");
                std::thread::sleep(Duration::from_millis(5));
            }
        };
        h.write_float64_blocking(p.acquire_time, 0, 0.001).unwrap();
        h.write_float64_blocking(p.acquire_period, 0, 0.02).unwrap();

        h.write_int32_blocking(p.image_mode, 0, ImageMode::Continuous as i32)
            .unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("no first frame", &|| {
            h.read_int32_blocking(p.base.array_counter, 0).unwrap() >= 1
        });
        h.write_int32_blocking(p.base.array_counter, 0, 100)
            .unwrap();
        wait_for("ArrayCounter 100 was not counted on from", &|| {
            h.read_int32_blocking(p.base.array_counter, 0).unwrap() > 100
        });
        h.write_int32_blocking(p.acquire, 0, 0).unwrap();
        wait_for("the Continuous run never stopped", &|| {
            h.read_int32_blocking(p.status, 0).unwrap() == ADStatus::Idle as i32
        });

        h.write_int32_blocking(p.image_mode, 0, ImageMode::Multiple as i32)
            .unwrap();
        h.write_int32_blocking(p.num_images, 0, 1000).unwrap();
        let counted = h.read_int32_blocking(p.base.array_counter, 0).unwrap();
        h.write_int32_blocking(p.acquire, 0, 1).unwrap();
        wait_for("no first frame of the Multiple run", &|| {
            h.read_int32_blocking(p.base.array_counter, 0).unwrap() > counted
        });
        h.write_int32_blocking(p.num_images_counter, 0, 999)
            .unwrap();
        wait_for("NumImagesCounter 999 did not end the run", &|| {
            h.read_int32_blocking(p.acquire, 0).unwrap() == 0
        });
        assert_eq!(
            h.read_int32_blocking(p.num_images_counter, 0).unwrap(),
            1000
        );
    }
}
