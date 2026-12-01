use asyn_rs::error::AsynResult;
use asyn_rs::param::ParamValue;
use asyn_rs::port_handle::PortHandle;
use asyn_rs::request::ParamSetValue;

use ad_core_rs::driver::acquire_task::{AcquireTask, Computed, FrameIo, FrameSource, FrameTiming};
use ad_core_rs::ndarray::{NDDataType, NDDataViewMut, NDDimension};
use ad_core_rs::runtime as rt;

use crate::beamline_sim::{self, SimConfig};

use super::params::{XrtConfigSnapshot, XrtDetectorParams};

pub use ad_core_rs::driver::acquire_task::AcqCommand;

/// Convert accumulated intensity (`nx` columns of `nz`) to a u16 image
/// scaled to 65000 at its peak, transposed for AD. Every element of `out`
/// is written.
fn scale_into_u16(accum: &[f64], nx: usize, nz: usize, out: &mut [u16]) {
    let max_val = accum.iter().cloned().fold(0.0_f64, f64::max);
    let scale = if max_val > 0.0 {
        65000.0 / max_val
    } else {
        0.0
    };

    for ix in 0..nx {
        for iz in 0..nz {
            let v = accum[ix * nz + iz] * scale;
            out[iz * nx + ix] = v.round().clamp(0.0, 65535.0) as u16;
        }
    }
}

/// The frame's last ray trace and its sums, posted beside its counters.
#[derive(Default)]
struct Readbacks {
    source_energy: f64,
    dcm_energy: f64,
    efficiency: f64,
    flux: f64,
    centroid: [f64; 2],
    fwhm: [f64; 2],
    rms: [f64; 2],
    n_captured: usize,
}

/// Ray traces accumulated over AcquireTime into one frame.
struct RayFrames {
    xrt: XrtDetectorParams,
    sim_config: SimConfig,
    accum: Vec<f64>,
    readbacks: Readbacks,
}

impl FrameSource for RayFrames {
    type Config = XrtConfigSnapshot;

    async fn read_config(&mut self, port_handle: &PortHandle) -> AsynResult<XrtConfigSnapshot> {
        XrtConfigSnapshot::read_via_handle(port_handle).await
    }

    fn timing(config: &XrtConfigSnapshot) -> FrameTiming {
        FrameTiming {
            image_mode: config.image_mode,
            num_images: config.num_images,
            acquire_time: config.acquire_time,
            acquire_period: config.acquire_period,
            array_callbacks: config.array_callbacks,
        }
    }

    async fn compute(&mut self, config: &mut XrtConfigSnapshot, io: &mut FrameIo<'_>) -> Computed {
        self.accum.fill(0.0);
        let mut total_captured = 0usize;
        let mut total_efficiency = 0.0f64;
        let mut n_iterations = 0u32;
        let last = loop {
            if let Some(interrupt) = io.poll_stop() {
                return Computed::Interrupted(interrupt);
            }
            if let Ok(cfg) = XrtConfigSnapshot::read_via_handle(io.port_handle).await
                && cfg.motors != config.motors
            {
                config.motors = cfg.motors;
                self.accum.fill(0.0);
                total_captured = 0;
                n_iterations = 0;
            }

            let sim_result = beamline_sim::simulate(&self.sim_config, &config.motors);
            for (a, &v) in self
                .accum
                .iter_mut()
                .zip(sim_result.capture.intensity.iter())
            {
                *a += v;
            }
            total_captured += sim_result.capture.n_captured;
            total_efficiency += sim_result.beamline_output.efficiency();
            n_iterations += 1;

            if io.start.elapsed().as_secs_f64() >= config.acquire_time {
                break sim_result;
            }
        };
        self.readbacks = Readbacks {
            source_energy: last.source_energy,
            dcm_energy: last.dcm_energy,
            efficiency: total_efficiency / f64::from(n_iterations),
            flux: self.accum.iter().sum(),
            centroid: last.capture.centroid(),
            fwhm: [
                last.capture.fwhm_x().unwrap_or(0.0),
                last.capture.fwhm_z().unwrap_or(0.0),
            ],
            rms: last.capture.rms_size(),
            n_captured: total_captured,
        };

        let (nx, nz) = (self.sim_config.screen_nx, self.sim_config.screen_nz);
        let dims = vec![NDDimension::new(nx), NDDimension::new(nz)];
        // As C simDetector, the last image is released and the next is
        // allocated in its place under one lock (simDetector.cpp:694-699).
        // A refused wrap has printed the pool's limit line.
        let accum = &self.accum;
        match io.pool.owner().replace_array(0, || {
            let mut frame = io.pool.alloc(dims, NDDataType::UInt16).ok()?;
            let mut fill = frame.fill();
            let NDDataViewMut::U16(out) = fill.data_mut().view_mut() else {
                unreachable!("the frame was allocated as UInt16")
            };
            scale_into_u16(accum, nx, nz, out);
            Some(frame)
        }) {
            Some(frame) => Computed::Frame(frame),
            None => Computed::Refused,
        }
    }

    fn readout_params(&self, params: &mut Vec<ParamSetValue>) {
        let (xrt, r) = (&self.xrt, &self.readbacks);
        let float = |reason, value| ParamSetValue::new(reason, 0, ParamValue::Float64(value));
        params.extend([
            float(xrt.sim_source_energy, r.source_energy),
            float(xrt.sim_dcm_energy, r.dcm_energy),
            float(xrt.sim_efficiency, r.efficiency * 100.0),
            float(xrt.sim_flux, r.flux),
            float(xrt.sim_centroid_x, r.centroid[0]),
            float(xrt.sim_centroid_z, r.centroid[1]),
            float(xrt.sim_fwhm_x, r.fwhm[0]),
            float(xrt.sim_fwhm_z, r.fwhm[1]),
            float(xrt.sim_rms_x, r.rms[0]),
            float(xrt.sim_rms_z, r.rms[1]),
            ParamSetValue::new(xrt.sim_nrays, 0, ParamValue::Int32(r.n_captured as i32)),
        ]);
    }
}

pub(crate) fn start_acquisition_task(
    task: AcquireTask,
    xrt: XrtDetectorParams,
    sim_config: SimConfig,
) -> std::thread::JoinHandle<()> {
    let frames = RayFrames {
        xrt,
        accum: vec![0.0; sim_config.screen_nx * sim_config.screen_nz],
        sim_config,
        readbacks: Readbacks::default(),
    };
    rt::run_thread_named(
        "XrtSimTask",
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

    /// Against the per-frame `Vec` conversion it replaced, into a reused
    /// frame buffer: scaled to the peak, transposed, a dark frame zero.
    #[test]
    fn scale_into_u16_matches_the_old_conversion() {
        for (accum, nx, nz, want) in [
            (
                &[0.0, 1.0, 2.0, 3.0, -1.0, 0.5][..],
                3,
                2,
                &[0, 43333, 0, 21667, 65000, 10833][..],
            ),
            (&[0.0, -2.0, 0.0, -1.0], 2, 2, &[0, 0, 0, 0]),
        ] {
            let mut out = vec![u16::MAX; nx * nz];
            scale_into_u16(accum, nx, nz, &mut out);
            assert_eq!(out, want, "{accum:?}");
        }
    }

    /// `caput AcquirePeriod inf` is a double the driver stores. The period
    /// wait panicked converting it, killing the task, so a stop never brought
    /// the detector back to Idle. It now waits for the stop.
    #[test]
    fn an_infinite_exposure_or_period_waits_for_the_stop() {
        use ad_core_rs::plugin::channel::NDArrayOutput;
        for (port, acquire_time, acquire_period) in [("XRT_INF_PERIOD", 0.0, f64::INFINITY)] {
            let rt = crate::detector::create_xrt_detector(
                &asyn_rs::registry::claim_port(port).unwrap(),
                8,
                8,
                1_000_000,
                NDArrayOutput::new(),
                SimConfig {
                    nrays: 100,
                    screen_nx: 8,
                    screen_nz: 8,
                    ..SimConfig::default()
                },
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
            let waiting = || {
                h.read_int32_blocking(p.status, 0).unwrap() == ADStatus::Waiting as i32
                    && h.read_int32_blocking(p.base.array_counter, 0).unwrap() >= 1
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
