use rand::SeedableRng;
use rand::rngs::StdRng;

use asyn_rs::error::AsynResult;
use asyn_rs::port_handle::PortHandle;

use ad_core_rs::driver::acquire_task::{AcquireTask, Computed, FrameIo, FrameSource, FrameTiming};
use ad_core_rs::ndarray::{NDDataType, NDDataViewMut, NDDimension};
use ad_core_rs::ndarray_pool::{DriverPool, PublishedArray};
use ad_core_rs::runtime as rt;

use crate::physics::{self, MovingDotImageConfig};

use super::params::MovingDotConfigSnapshot;

pub use ad_core_rs::driver::acquire_task::AcqCommand;

/// The image is computed into `raw`, C simDetector's pRaw_, with the slot's
/// lock free for a port write below FIRST_AD_PARAM, which reads `pArrays[0]`
/// under it; the last image is then released and the next copied into its
/// place (simDetector.cpp:694-699). `None` when the pool refused it, which
/// empties the slot as C's refused alloc does; it has printed the pool's
/// limit line.
fn compute_image(
    pool: &DriverPool,
    config: &MovingDotConfigSnapshot,
    rng: &mut StdRng,
    image_config: &MovingDotImageConfig,
    raw: &mut Vec<f64>,
) -> Option<PublishedArray> {
    let width = config.size_x;
    let height = config.size_y;
    raw.resize(width * height, 0.0);
    physics::moving_dot_image_with_config(
        raw,
        width,
        height,
        config.motor_x,
        config.motor_y,
        config.beam_current,
        config.acquire_time,
        config.shutter_open,
        rng,
        image_config,
    );
    // dims[0] is X, as ADSimDetector's mono xDim (simDetector.cpp:602, :632).
    let dims = vec![NDDimension::new(width), NDDimension::new(height)];
    pool.owner().replace_array(0, || {
        let mut frame = pool.alloc(dims, NDDataType::Float64).ok()?;
        let mut fill = frame.fill();
        let NDDataViewMut::F64(img) = fill.data_mut().view_mut() else {
            unreachable!("the frame was allocated as Float64")
        };
        img.copy_from_slice(raw);
        Some(frame)
    })
}

struct DotFrames {
    rng: StdRng,
    raw: Vec<f64>,
    image_config: MovingDotImageConfig,
}

impl FrameSource for DotFrames {
    type Config = MovingDotConfigSnapshot;

    async fn read_config(
        &mut self,
        port_handle: &PortHandle,
    ) -> AsynResult<MovingDotConfigSnapshot> {
        MovingDotConfigSnapshot::read_via_handle(port_handle).await
    }

    fn timing(config: &MovingDotConfigSnapshot) -> FrameTiming {
        FrameTiming {
            image_mode: config.image_mode,
            num_images: config.num_images,
            acquire_time: config.acquire_time,
            acquire_period: config.acquire_period,
            array_callbacks: config.array_callbacks,
        }
    }

    async fn compute(
        &mut self,
        config: &mut MovingDotConfigSnapshot,
        io: &mut FrameIo<'_>,
    ) -> Computed {
        match compute_image(
            io.pool,
            config,
            &mut self.rng,
            &self.image_config,
            &mut self.raw,
        ) {
            Some(frame) => Computed::Frame(frame),
            None => Computed::Refused,
        }
    }
}

/// Start the acquisition task thread.
pub(crate) fn start_acquisition_task(
    task: AcquireTask,
    image_config: MovingDotImageConfig,
) -> std::thread::JoinHandle<()> {
    let frames = DotFrames {
        rng: StdRng::from_os_rng(),
        raw: Vec::new(),
        image_config,
    };
    rt::run_thread_named(
        "MovingDotTask",
        rt::ThreadPriority::Medium,
        rt::StackSizeClass::Medium,
        move || task.run(frames),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use ad_core_rs::driver::{ADStatus, ImageMode};
    use ad_core_rs::ndarray::NDDataView;
    use std::time::Duration;

    fn config(size_x: usize, size_y: usize) -> MovingDotConfigSnapshot {
        MovingDotConfigSnapshot {
            motor_x: 1.0,
            motor_y: -1.0,
            beam_current: 500.0,
            shutter_open: true,
            acquire_time: 0.1,
            acquire_period: 0.1,
            image_mode: ImageMode::Single,
            num_images: 1,
            array_callbacks: true,
            wait_for_plugins: false,
            size_x,
            size_y,
        }
    }

    /// `dims[0]` is SizeX, as ADSimDetector's, so a 640x480 frame reports
    /// ArraySize0 640, and pixel (x, y) is the generator's row y, column x.
    #[test]
    fn a_frame_is_size_x_wide() {
        let (width, height) = (6, 4);
        let pool = DriverPool::standalone(0);
        let mut rng = StdRng::seed_from_u64(3);
        let frame = compute_image(
            &pool,
            &config(width, height),
            &mut rng,
            &MovingDotImageConfig::default(),
            &mut Vec::new(),
        )
        .unwrap();

        let sizes: Vec<_> = frame.dims.iter().map(|d| d.size).collect();
        assert_eq!(sizes, [width, height]);
        let info = frame.info();
        assert_eq!((info.x_size, info.y_size), (width, height));

        let want = physics::moving_dot_image(
            width,
            height,
            1.0,
            -1.0,
            500.0,
            0.1,
            true,
            &mut StdRng::seed_from_u64(3),
        );
        let NDDataView::F64(got) = frame.data().view() else {
            panic!("{:?}", frame.data().data_type());
        };
        for y in 0..height {
            for x in 0..width {
                assert_eq!(got[y * sizes[0] + x], want[y * width + x], "({x}, {y})");
            }
        }
    }

    /// The image is computed outside the slot's lock and copied into the
    /// buffer the released last image leaves in the pool, so every frame
    /// reuses one buffer, as C's convert into `pArrays[0]` does.
    #[test]
    fn each_image_reuses_the_released_buffer() {
        let pool = DriverPool::standalone(0);
        let mut rng = StdRng::seed_from_u64(3);
        let mut raw = Vec::new();
        let mut image = || {
            let frame = compute_image(
                &pool,
                &config(6, 4),
                &mut rng,
                &MovingDotImageConfig::default(),
                &mut raw,
            )
            .unwrap();
            frame.data().as_u8_slice().as_ptr()
        };
        let first = image();
        assert_eq!([image(), image()], [first; 2]);
    }

    /// `caput AcquireTime inf` and `caput AcquirePeriod inf` are doubles the
    /// driver stores. The exposure and period waits panicked converting them,
    /// killing the task, so a stop never brought the detector back to Idle.
    /// Each now waits for the stop.
    #[test]
    fn an_infinite_exposure_or_period_waits_for_the_stop() {
        use ad_core_rs::plugin::channel::NDArrayOutput;
        for (port, acquire_time, acquire_period) in [
            ("OPHYD_INF_EXPOSURE", f64::INFINITY, 0.0),
            ("OPHYD_INF_PERIOD", 0.001, f64::INFINITY),
        ] {
            let rt = crate::sim_detector::create_moving_dot(
                &asyn_rs::registry::claim_port(port).unwrap(),
                8,
                8,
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
                epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(5));
            // Exposing until the stop, or waiting out the period after a frame.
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
}
