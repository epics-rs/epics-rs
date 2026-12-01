use rand::SeedableRng;
use rand::rngs::StdRng;

use asyn_rs::error::AsynResult;
use asyn_rs::port_handle::PortHandle;

use ad_core_rs::driver::acquire_task::{AcquireTask, Computed, FrameIo, FrameSource, FrameTiming};
use ad_core_rs::ndarray::{NDDataType, NDDataViewMut, NDDimension};
use ad_core_rs::runtime as rt;

use crate::physics::{self, MovingDotImageConfig};

use super::params::MovingDotConfigSnapshot;

pub use ad_core_rs::driver::acquire_task::AcqCommand;

/// Sum `bx` x `by` pixel blocks of the `width`-wide `img` into `out`
/// (`out_w` wide), rounding photon counts to u16 (clamped to 0..65535).
/// Every element of `out` is written. Unbinned, a block is one pixel.
fn bin_into_u16(img: &[f64], width: usize, bx: usize, by: usize, out_w: usize, out: &mut [u16]) {
    for (i, o) in out.iter_mut().enumerate() {
        let (row, col) = (i / out_w, i % out_w);
        let mut sum = 0.0;
        for dy in 0..by {
            for dx in 0..bx {
                sum += img[(row * by + dy) * width + col * bx + dx];
            }
        }
        *o = sum.round().clamp(0.0, 65535.0) as u16;
    }
}

/// The moving dot's `computeImage`: the dot through the slit aperture,
/// binned into a UInt16 frame.
struct DotFrames {
    rng: StdRng,
    img_data: Vec<f64>,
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
        let (width, height) = (config.size_x, config.size_y);
        let img_data = &mut self.img_data;
        img_data.resize(width * height, 0.0);
        physics::moving_dot_image_with_config(
            img_data,
            width,
            height,
            config.motor_x,
            config.motor_y,
            config.beam_current,
            config.acquire_time,
            config.shutter_open,
            &mut self.rng,
            &self.image_config,
        );

        // Zero the pixels outside the slit aperture.
        let sl = config.slit_left.max(0.0) as usize;
        let sr = (config.slit_right as usize).min(width);
        let st = config.slit_top.max(0.0) as usize;
        let sb = (config.slit_bottom as usize).min(height);
        for row in 0..height {
            for col in 0..width {
                if row < st || row >= sb || col < sl || col >= sr {
                    img_data[row * width + col] = 0.0;
                }
            }
        }

        let (bx, by) = (config.bin_x, config.bin_y);
        let (out_w, out_h) = (width / bx, height / by);
        let dims = vec![NDDimension::new(out_w), NDDimension::new(out_h)];
        // As C simDetector, the last image is released and the next is
        // allocated in its place under one lock (simDetector.cpp:694-699);
        // it stays there through the exposure wait. A refused wrap has
        // printed the pool's limit line.
        let img_data = &self.img_data;
        match io.pool.owner().replace_array(0, || {
            let mut frame = io.pool.alloc(dims, NDDataType::UInt16).ok()?;
            let mut fill = frame.fill();
            let NDDataViewMut::U16(out) = fill.data_mut().view_mut() else {
                unreachable!("the frame was allocated as UInt16")
            };
            bin_into_u16(img_data, width, bx, by, out_w, out);
            Some(frame)
        }) {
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
        img_data: Vec::new(),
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
    use std::time::Duration;

    /// Against the per-frame `Vec` binning it replaced: a reused frame
    /// buffer comes back with the same counts, unbinned and binned.
    #[test]
    fn bin_into_u16_matches_the_old_binning() {
        let img: Vec<f64> = (0..15).map(|i| i as f64 * 10.25 - 20.0).collect();
        let mut clipped = img.clone();
        clipped[7] = 70000.0;
        for (src, bx, by, want) in [
            (
                &clipped,
                1,
                1,
                &[
                    0, 0, 1, 11, 21, 31, 42, 65535, 62, 72, 83, 93, 103, 113, 124,
                ][..],
            ),
            (&img, 2, 1, &[0, 11, 73, 114, 175, 216]),
            (&img, 2, 2, &[43, 125]),
            (&img, 3, 2, &[95]),
            (&img, 1, 3, &[94, 125, 155, 186, 217]),
        ] {
            let (out_w, out_h) = (5 / bx, 3 / by);
            let mut out = vec![u16::MAX; out_w * out_h];
            bin_into_u16(src, 5, bx, by, out_w, &mut out);
            assert_eq!(out, want, "{bx}x{by}");
        }
    }

    /// `caput AcquireTime inf` and `caput AcquirePeriod inf` are doubles the
    /// driver stores. The exposure and period waits panicked converting them,
    /// killing the task, so a stop never brought the detector back to Idle.
    /// Each now waits for the stop.
    #[test]
    fn an_infinite_exposure_or_period_waits_for_the_stop() {
        use ad_core_rs::plugin::channel::NDArrayOutput;
        for (port, acquire_time, acquire_period) in [
            ("MINI_INF_EXPOSURE", f64::INFINITY, 0.0),
            ("MINI_INF_PERIOD", 0.001, f64::INFINITY),
        ] {
            let rt = crate::moving_dot::create_moving_dot(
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
