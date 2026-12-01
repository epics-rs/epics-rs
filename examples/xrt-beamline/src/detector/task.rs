use asyn_rs::param::ParamValue;
use std::sync::Arc;
use std::time::Duration;

use epics_libcom_rs::runtime::time::duration_from_secs;

use asyn_rs::port_handle::PortHandle;

use ad_core_rs::driver::{ADStatus, ImageMode};
use ad_core_rs::ndarray::{NDDataType, NDDataViewMut, NDDimension};
use ad_core_rs::ndarray_pool::DriverPool;
use ad_core_rs::params::ADBaseParams;
use ad_core_rs::plugin::channel::ArrayPublisher;
use ad_core_rs::runtime as rt;

use crate::beamline_sim::{self, SimConfig};

use super::params::{XrtConfigSnapshot, XrtDetectorParams};
use super::types::DirtyFlags;

/// Commands sent from the driver to the acquisition task.
pub enum AcqCommand {
    Start,
    Stop,
}

/// Bundled state for the acquisition task thread.
pub(crate) struct AcquisitionContext {
    pub acq_rx: rt::CommandReceiver<AcqCommand>,
    pub port_handle: PortHandle,
    pub publisher: ArrayPublisher,
    pub dirty: Arc<parking_lot::Mutex<DirtyFlags>>,
    pub ad: ADBaseParams,
    pub xrt: XrtDetectorParams,
    pub sim_config: SimConfig,
    pub pool: DriverPool,
}

impl AcquisitionContext {
    /// Transition to Idle. Storing ADAcquire=0 is what clears ADAcquireBusy,
    /// held while ADWaitForPlugins waits on the queued arrays
    /// (asynNDArrayDriver.cpp:636-663).
    async fn end_acquisition(&self) {
        if let Err(e) = self
            .port_handle
            .set_params_and_notify(
                0,
                vec![
                    asyn_rs::request::ParamSetValue::new(
                        self.ad.status,
                        0,
                        ParamValue::Int32(ADStatus::Idle as i32),
                    ),
                    asyn_rs::request::ParamSetValue::new(self.ad.acquire, 0, ParamValue::Int32(0)),
                ],
            )
            .await
        {
            epics_libcom_rs::stderr_println!("set_params_and_notify error (end_acquisition): {e}");
        }
    }
}

/// Outcome of waiting for a stop signal during an exposure/period delay.
enum WaitOutcome {
    /// `Stop` command received — the asyn port is still up, so finalize the
    /// detector to Idle before breaking out of the acquisition loop.
    Stop,
    /// The command channel closed (IOC shutdown) — the asyn port is being torn
    /// down, so break WITHOUT the idle writeback that would race the dead port
    /// and log a spurious "actor channel closed" error.
    Shutdown,
    /// Timeout elapsed, or a stale `Start` arrived — keep acquiring.
    Continue,
}

/// Wait up to `duration` for a stop signal, distinguishing an explicit `Stop`
/// (finalize) from command-channel closure (IOC shutdown — skip the writeback).
async fn wait_for_stop(
    acq_rx: &mut rt::CommandReceiver<AcqCommand>,
    duration: Duration,
) -> WaitOutcome {
    match rt::timeout(duration, acq_rx.recv()).await {
        Ok(Some(AcqCommand::Stop)) => WaitOutcome::Stop,
        Ok(Some(AcqCommand::Start)) => WaitOutcome::Continue,
        Ok(None) => WaitOutcome::Shutdown, // channel closed = IOC shutdown
        Err(_) => WaitOutcome::Continue,   // timeout
    }
}

pub(crate) fn start_acquisition_task(ctx: AcquisitionContext) -> std::thread::JoinHandle<()> {
    rt::run_thread_named(
        "XrtSimTask",
        rt::ThreadPriority::Medium,
        rt::StackSizeClass::Medium,
        move || acquisition_loop_async(ctx),
    )
}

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

async fn acquisition_loop_async(mut ctx: AcquisitionContext) {
    let nx = ctx.sim_config.screen_nx;
    let nz = ctx.sim_config.screen_nz;
    let mut accum = vec![0.0f64; nx * nz];

    loop {
        // Wait for Start command
        match ctx.acq_rx.recv().await {
            Some(AcqCommand::Start) => {}
            Some(AcqCommand::Stop) => continue,
            None => break,
        }

        // Initialize counters
        if let Err(e) = ctx
            .port_handle
            .set_params_and_notify(
                0,
                vec![
                    asyn_rs::request::ParamSetValue::new(
                        ctx.ad.num_images_counter,
                        0,
                        ParamValue::Int32(0),
                    ),
                    asyn_rs::request::ParamSetValue::new(
                        ctx.ad.status,
                        0,
                        ParamValue::Int32(ADStatus::Acquire as i32),
                    ),
                    asyn_rs::request::ParamSetValue::new(
                        ctx.ad.acquire_busy,
                        0,
                        ParamValue::Int32(1),
                    ),
                ],
            )
            .await
        {
            epics_libcom_rs::stderr_println!("set_params_and_notify error (acquire start): {e}");
        }

        let mut num_counter = 0;
        let mut array_counter = ctx
            .port_handle
            .read_int32(ctx.ad.base.array_counter, 0)
            .await
            .unwrap_or(0);

        // Read initial config
        let mut config = match XrtConfigSnapshot::read_via_handle(&ctx.port_handle).await {
            Ok(cfg) => cfg,
            Err(_) => continue,
        };

        loop {
            let start_time = std::time::Instant::now();

            // Take dirty flags
            let dirty_flags = ctx.dirty.lock().take();
            if dirty_flags.any {
                if let Ok(cfg) = XrtConfigSnapshot::read_via_handle(&ctx.port_handle).await {
                    config = cfg;
                }
            }

            // Accumulate ray tracing over acquire_time
            let mut stopped = false;
            accum.fill(0.0);
            let mut total_captured = 0usize;
            let mut total_efficiency = 0.0f64;
            let mut last_cx = 0.0f64;
            let mut last_cz = 0.0f64;
            let mut last_fwhm_x = 0.0f64;
            let mut last_fwhm_z = 0.0f64;
            let mut last_rms_x = 0.0f64;
            let mut last_rms_z = 0.0f64;
            let mut last_source_energy = 0.0f64;
            let mut last_dcm_energy = 0.0f64;
            let mut n_iterations = 0u32;

            loop {
                // Check for stop
                match ctx.acq_rx.try_recv() {
                    Ok(AcqCommand::Stop) => {
                        ctx.end_acquisition().await;
                        stopped = true;
                        break;
                    }
                    Ok(AcqCommand::Start) => {}
                    Err(rt::TryRecvError::Disconnected) => {
                        // Command channel closed = IOC shutdown; the asyn port is
                        // being torn down, so skip the idle writeback that would
                        // race the dead port and log "actor channel closed".
                        stopped = true;
                        break;
                    }
                    Err(rt::TryRecvError::Empty) => {}
                }

                // Check dirty flags for motor changes
                let dirty_flags = ctx.dirty.lock().take();
                if dirty_flags.any {
                    if let Ok(cfg) = XrtConfigSnapshot::read_via_handle(&ctx.port_handle).await {
                        config = cfg;
                    }
                    // Reset accumulator on motor change
                    accum.fill(0.0);
                    total_captured = 0;
                    n_iterations = 0;
                }

                // Run one simulation iteration
                let sim_result = beamline_sim::simulate(&ctx.sim_config, &config.motors);

                // Accumulate intensity
                for (a, &v) in accum.iter_mut().zip(sim_result.capture.intensity.iter()) {
                    *a += v;
                }
                total_captured += sim_result.capture.n_captured;
                total_efficiency += sim_result.beamline_output.efficiency();
                n_iterations += 1;

                // Update stats from latest run
                let [cx, cz] = sim_result.capture.centroid();
                let [rms_x, rms_z] = sim_result.capture.rms_size();
                last_cx = cx;
                last_cz = cz;
                last_fwhm_x = sim_result.capture.fwhm_x().unwrap_or(0.0);
                last_fwhm_z = sim_result.capture.fwhm_z().unwrap_or(0.0);
                last_rms_x = rms_x;
                last_rms_z = rms_z;
                last_source_energy = sim_result.source_energy;
                last_dcm_energy = sim_result.dcm_energy;

                // Check if acquire_time reached
                if start_time.elapsed().as_secs_f64() >= config.acquire_time {
                    break;
                }
            }

            if stopped {
                break;
            }

            let efficiency = if n_iterations > 0 {
                total_efficiency / n_iterations as f64
            } else {
                0.0
            };
            let flux = accum.iter().sum::<f64>();
            let n_captured = total_captured;
            let cx = last_cx;
            let cz = last_cz;
            let fwhm_x = last_fwhm_x;
            let fwhm_z = last_fwhm_z;
            let rms_x = last_rms_x;
            let rms_z = last_rms_z;

            let dims = vec![NDDimension::new(nx), NDDimension::new(nz)];
            // As C simDetector, the last image is released and the next is
            // allocated in its place under one lock (simDetector.cpp:694-699).
            // A refused wrap has printed the pool's limit line.
            let Some(frame) = ctx.pool.owner().replace_array(0, || {
                let mut frame = ctx.pool.alloc(dims, NDDataType::UInt16).ok()?;
                let mut fill = frame.fill();
                let NDDataViewMut::U16(out) = fill.data_mut().view_mut() else {
                    unreachable!("the frame was allocated as UInt16")
                };
                scale_into_u16(&accum, nx, nz, out);
                Some(frame)
            }) else {
                continue;
            };

            // Update counters
            num_counter += 1;
            array_counter += 1;

            // C updateTimeStamps (asynNDArrayDriver.cpp:832-836): the frame and
            // the callbacks after it carry the port's updated stamp.
            let stamp = ctx
                .port_handle
                .update_time_stamp()
                .await
                .unwrap_or_else(|_| std::time::SystemTime::now());
            // Stamped in place in pArrays[0] (simDetector.cpp:824-828).
            let Ok(frame) = ctx.pool.owner().refill(0, frame, |frame| {
                frame.set_unique_id(array_counter);
                frame.update_time_stamps(stamp.into());
            }) else {
                continue;
            };

            // Update simulation readback PVs + frame counters
            if let Err(e) = ctx
                .port_handle
                .set_params_and_notify(
                    0,
                    vec![
                        asyn_rs::request::ParamSetValue::new(
                            ctx.ad.base.array_counter,
                            0,
                            ParamValue::Int32(array_counter),
                        ),
                        asyn_rs::request::ParamSetValue::new(
                            ctx.ad.num_images_counter,
                            0,
                            ParamValue::Int32(num_counter),
                        ),
                        asyn_rs::request::ParamSetValue::new(
                            ctx.ad.base.array_size_x,
                            0,
                            ParamValue::Int32(nx as i32),
                        ),
                        asyn_rs::request::ParamSetValue::new(
                            ctx.ad.base.array_size_y,
                            0,
                            ParamValue::Int32(nz as i32),
                        ),
                        asyn_rs::request::ParamSetValue::new(
                            ctx.ad.base.array_size,
                            0,
                            ParamValue::Int32((nx * nz * 2) as i32),
                        ),
                        asyn_rs::request::ParamSetValue::new(
                            ctx.ad.base.timestamp_rbv,
                            0,
                            ParamValue::Float64(frame.timestamp.as_f64()),
                        ),
                        // Simulation readbacks
                        asyn_rs::request::ParamSetValue::new(
                            ctx.xrt.sim_source_energy,
                            0,
                            ParamValue::Float64(last_source_energy),
                        ),
                        asyn_rs::request::ParamSetValue::new(
                            ctx.xrt.sim_dcm_energy,
                            0,
                            ParamValue::Float64(last_dcm_energy),
                        ),
                        asyn_rs::request::ParamSetValue::new(
                            ctx.xrt.sim_efficiency,
                            0,
                            ParamValue::Float64(efficiency * 100.0),
                        ),
                        asyn_rs::request::ParamSetValue::new(
                            ctx.xrt.sim_flux,
                            0,
                            ParamValue::Float64(flux),
                        ),
                        asyn_rs::request::ParamSetValue::new(
                            ctx.xrt.sim_centroid_x,
                            0,
                            ParamValue::Float64(cx),
                        ),
                        asyn_rs::request::ParamSetValue::new(
                            ctx.xrt.sim_centroid_z,
                            0,
                            ParamValue::Float64(cz),
                        ),
                        asyn_rs::request::ParamSetValue::new(
                            ctx.xrt.sim_fwhm_x,
                            0,
                            ParamValue::Float64(fwhm_x),
                        ),
                        asyn_rs::request::ParamSetValue::new(
                            ctx.xrt.sim_fwhm_z,
                            0,
                            ParamValue::Float64(fwhm_z),
                        ),
                        asyn_rs::request::ParamSetValue::new(
                            ctx.xrt.sim_rms_x,
                            0,
                            ParamValue::Float64(rms_x),
                        ),
                        asyn_rs::request::ParamSetValue::new(
                            ctx.xrt.sim_rms_z,
                            0,
                            ParamValue::Float64(rms_z),
                        ),
                        asyn_rs::request::ParamSetValue::new(
                            ctx.xrt.sim_nrays,
                            0,
                            ParamValue::Int32(n_captured as i32),
                        ),
                    ],
                )
                .await
            {
                epics_libcom_rs::stderr_println!("set_params_and_notify error (frame update): {e}");
            }

            // Kept as pArrays[0], the PreAllocBuffers template, either way.
            if config.array_callbacks {
                ctx.publisher.publish(frame).await;
            }

            // Check stop conditions
            if config.image_mode == ImageMode::Single
                || (config.image_mode == ImageMode::Multiple && num_counter >= config.num_images)
            {
                ctx.end_acquisition().await;
                break;
            }

            // Period delay
            let total_elapsed = start_time.elapsed().as_secs_f64();
            let period_delay = config.acquire_period - total_elapsed;
            if period_delay > 0.0 {
                match wait_for_stop(&mut ctx.acq_rx, duration_from_secs(period_delay)).await {
                    WaitOutcome::Stop => {
                        ctx.end_acquisition().await;
                        break;
                    }
                    WaitOutcome::Shutdown => break, // asyn port torn down; skip writeback
                    WaitOutcome::Continue => {}
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
            let waiting = |n: i32| {
                h.read_int32_blocking(p.status, 0).unwrap() == ADStatus::Acquire as i32
                    && h.read_int32_blocking(p.base.array_counter, 0).unwrap() >= n
            };
            let want = i32::from(acquire_time.is_finite());
            while !waiting(want) {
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
