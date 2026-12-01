use std::sync::Arc;

use asyn_rs::error::AsynResult;
use asyn_rs::port::InterfaceMask;
use asyn_rs::port::{PortDriver, PortDriverBase};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::registry::PortClaim;
use asyn_rs::runtime::config::RuntimeConfig;
use asyn_rs::runtime::port::{PortRuntimeHandle, create_port_runtime};
use asyn_rs::user::AsynUser;

use ad_core_rs::driver::acquire_task::AcquireTask;
use ad_core_rs::driver::write_tail::{OwnList, WriteTail};
use ad_core_rs::driver::{ADDriver, ADDriverBase, ImageMode};
use ad_core_rs::ndarray_pool::DriverPool;
use ad_core_rs::params::ADBaseParams;
use ad_core_rs::plugin::channel::{ArrayPublisher, NDArrayOutput, NDArraySender};
use ad_core_rs::plugin::runtime::ASYN_NONE;
use ad_core_rs::runtime as rt;

use crate::params::SimDetectorParams;
use crate::task::{AcqCommand, start_acquisition_task};

pub struct SimDetector {
    pub ad: ADDriverBase,
    pub sim_params: SimDetectorParams,
    acq_tx: rt::CommandSender<AcqCommand>,
}

impl SimDetector {
    pub fn new(
        port_name: &str,
        max_size_x: i32,
        max_size_y: i32,
        data_type: i32,
        max_memory: usize,
        acq_tx: rt::CommandSender<AcqCommand>,
    ) -> AsynResult<Self> {
        // maxAddr 1, ASYN_CANBLOCK=0: simDetector.cpp:1031-1036.
        let mut ad = ADDriverBase::new(
            port_name,
            1,
            max_memory,
            ASYN_NONE,
            // "No interfaces beyond those set in ADDriver.cpp" (:1036).
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        )?;
        let sim_params = SimDetectorParams::create(&mut ad.port_base)?;

        // Set default values matching C++ constructor
        let base = &mut ad.port_base;
        base.set_string_param(ad.params.base.manufacturer, 0, "Simulated detector")?;
        base.set_string_param(ad.params.base.model, 0, "Basic simulator")?;
        // simDetector.cpp:1095-1098: DRIVER_VERSION.REVISION.MODIFICATION
        // (simDetector.h, ADSimDetector R2-11).
        base.set_string_param(ad.params.base.driver_version, 0, "2.11.0")?;
        base.set_string_param(ad.params.base.sdk_version, 0, "2.11.0")?;
        base.set_string_param(ad.params.base.serial_number, 0, "No serial number")?;
        base.set_string_param(ad.params.base.firmware_version, 0, "No firmware")?;
        // C `:1102-1103`, after ADDriver's seed of 1.
        base.set_int32_param(ad.params.max_size_x, 0, max_size_x)?;
        base.set_int32_param(ad.params.max_size_y, 0, max_size_y)?;

        // C `:1115` seeds the simDetectorConfig dataType argument.
        base.set_int32_param(ad.params.base.data_type, 0, data_type)?;
        base.set_int32_param(ad.params.min_x, 0, 0)?;
        base.set_int32_param(ad.params.min_y, 0, 0)?;
        base.set_int32_param(ad.params.bin_x, 0, 1)?;
        base.set_int32_param(ad.params.bin_y, 0, 1)?;
        base.set_int32_param(ad.params.reverse_x, 0, 0)?;
        base.set_int32_param(ad.params.reverse_y, 0, 0)?;
        // The read/write geometry parameters belong to the concrete driver:
        // `ADDriverBase` seeds only what C's ADDriver constructor seeds
        // (ADDriver.cpp:180-191), because SizeX/SizeY carry PINI="YES" in
        // ADBase.template and a driver-side seed would override the DB and
        // autosave.
        base.set_int32_param(ad.params.size_x, 0, max_size_x)?;
        base.set_int32_param(ad.params.size_y, 0, max_size_y)?;
        base.set_int32_param(ad.params.base.array_size_x, 0, max_size_x)?;
        base.set_int32_param(ad.params.base.array_size_y, 0, max_size_y)?;
        base.set_float64_param(ad.params.acquire_time, 0, 0.001)?;
        base.set_float64_param(ad.params.acquire_period, 0, 0.005)?;
        base.set_int32_param(ad.params.image_mode, 0, ImageMode::Continuous as i32)?;
        base.set_int32_param(ad.params.num_images, 0, 100)?;

        base.set_float64_param(sim_params.gain_x, 0, 1.0)?;
        base.set_float64_param(sim_params.gain_y, 0, 1.0)?;
        base.set_float64_param(sim_params.gain_red, 0, 1.0)?;
        base.set_float64_param(sim_params.gain_green, 0, 1.0)?;
        base.set_float64_param(sim_params.gain_blue, 0, 1.0)?;
        base.set_int32_param(sim_params.sim_mode, 0, 0)?;
        base.set_int32_param(sim_params.peak_start_x, 0, 1)?;
        base.set_int32_param(sim_params.peak_start_y, 0, 1)?;
        base.set_int32_param(sim_params.peak_width_x, 0, 10)?;
        base.set_int32_param(sim_params.peak_width_y, 0, 20)?;
        base.set_int32_param(sim_params.peak_num_x, 0, 1)?;
        base.set_int32_param(sim_params.peak_num_y, 0, 1)?;
        base.set_int32_param(sim_params.peak_step_x, 0, 1)?;
        base.set_int32_param(sim_params.peak_step_y, 0, 1)?;

        // Reset image flag - triggers initial buffer allocation
        base.set_int32_param(sim_params.reset_image, 0, 1)?;

        Ok(Self {
            ad,
            sim_params,
            acq_tx,
        })
    }
}

impl PortDriver for SimDetector {
    fn base(&self) -> &PortDriverBase {
        &self.ad.port_base
    }

    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.ad.port_base
    }

    fn write_int32(&mut self, user: &mut AsynUser, value: i32) -> AsynResult<()> {
        let reason = user.reason;
        let acquire_idx = self.ad.params.acquire;
        let status_msg_idx = self.ad.params.status_message;

        if reason == acquire_idx {
            let acquiring = self
                .ad
                .port_base
                .get_int32_param(acquire_idx, 0)
                .unwrap_or(0);
            if value != 0 && acquiring == 0 {
                self.ad
                    .port_base
                    .set_string_param(status_msg_idx, 0, "Acquiring data")?;
                self.ad.port_base.set_int32_param(acquire_idx, 0, value)?;
                let _ = self.acq_tx.try_send(AcqCommand::Start);
            } else if value == 0 && acquiring != 0 {
                self.ad
                    .port_base
                    .set_string_param(status_msg_idx, 0, "Acquisition stopped")?;
                self.ad.port_base.set_int32_param(acquire_idx, 0, value)?;
                let _ = self.acq_tx.try_send(AcqCommand::Stop);
            } else {
                self.ad.port_base.set_int32_param(acquire_idx, 0, value)?;
            }
        } else {
            self.ad
                .port_base
                .set_int32_param(reason, user.addr, value)?;
            let base = &self.ad.params.base;
            let sim = &self.sim_params;
            // simDetector.cpp:932-944: these recompute the base image; every
            // other base-class parameter goes on to ADDriver::writeInt32.
            if reason == base.data_type
                || reason == base.color_mode
                || reason == sim.sim_mode
                || (sim.peak_start_x..=sim.peak_step_y).contains(&reason)
            {
                self.ad.port_base.set_int32_param(sim.reset_image, 0, 1)?;
            } else if reason < sim.gain_x {
                let status = self.ad_write_int32(user, value);
                self.ad.port_base.call_param_callbacks(0)?;
                return status;
            }
        }

        self.ad.port_base.call_param_callbacks(0)?;
        Ok(())
    }

    fn write_float64(&mut self, user: &mut AsynUser, value: f64) -> AsynResult<()> {
        const TAIL: WriteTail = WriteTail {
            error: "simDetector:writeFloat64 error, ",
            done: "simDetector:writeFloat64: ",
            list: OwnList::Zero,
        };
        TAIL.write_float64(self, user, value, |det, user, _| {
            let reason = user.reason;
            if reason == det.ad.params.gain || reason >= det.sim_params.gain_x {
                det.ad
                    .port_base
                    .set_int32_param(det.sim_params.reset_image, 0, 1)
            } else {
                // ADDriver and asynNDArrayDriver leave writeFloat64 to
                // asynPortDriver.
                det.ad.port_base.write_float64_param(user, value)
            }
        })
    }
}

impl ADDriver for SimDetector {
    fn ad_base(&self) -> &ADDriverBase {
        &self.ad
    }

    fn ad_base_mut(&mut self) -> &mut ADDriverBase {
        &mut self.ad
    }
}

/// Handle to a running SimDetector runtime.
pub struct SimDetectorRuntime {
    pub runtime_handle: PortRuntimeHandle,
    pub ad_params: ADBaseParams,
    pub sim_params: SimDetectorParams,
    pool: DriverPool,
    array_output: Arc<parking_lot::Mutex<NDArrayOutput>>,
    #[allow(dead_code)]
    task_handle: Option<std::thread::JoinHandle<()>>,
}

impl SimDetectorRuntime {
    pub fn port_handle(&self) -> &PortHandle {
        self.runtime_handle.port_handle()
    }

    pub fn pool(&self) -> &DriverPool {
        &self.pool
    }

    /// The shared array output (for building a DriverContext).
    pub fn array_output(&self) -> &Arc<parking_lot::Mutex<NDArrayOutput>> {
        &self.array_output
    }

    /// Connect a downstream plugin's sender to this detector's output fan-out.
    pub fn connect_downstream(&self, sender: NDArraySender) {
        self.array_output.lock().add(sender);
    }
}

/// Create a SimDetector with actor-based runtime and acquisition task.
///
/// The `array_output` is wrapped in `Arc<Mutex>` and shared between the
/// acquisition task and the runtime, allowing downstream plugins to be
/// connected after creation via `connect_downstream()`.
pub fn create_sim_detector(
    claim: &PortClaim,
    max_size_x: i32,
    max_size_y: i32,
    data_type: i32,
    max_memory: usize,
    array_output: NDArrayOutput,
) -> AsynResult<SimDetectorRuntime> {
    let port_name = claim.name();
    let (acq_tx, acq_rx) = rt::command_channel(16);

    let det = SimDetector::new(
        port_name, max_size_x, max_size_y, data_type, max_memory, acq_tx,
    )?;

    // Capture param indices before driver is moved into PortActor
    let ad_params = det.ad.params;
    let sim_params = det.sim_params;
    let pool = det.ad.pool.clone();

    let (runtime_handle, _actor_jh) = create_port_runtime(claim, det, RuntimeConfig::default())?;

    let shared_output = Arc::new(parking_lot::Mutex::new(array_output));

    let task_handle = start_acquisition_task(AcquireTask {
        acq_rx,
        port_handle: runtime_handle.port_handle().clone(),
        publisher: ArrayPublisher::new(shared_output.clone()),
        ad: ad_params,
        pool: pool.clone(),
    });

    Ok(SimDetectorRuntime {
        runtime_handle,
        ad_params,
        sim_params,
        pool,
        array_output: shared_output,
        task_handle: Some(task_handle),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use ad_core_rs::ndarray::NDDataType;
    use ad_core_rs::plugin::channel::NDArrayOutput;
    use asyn_rs::interfaces::InterfaceType;
    use asyn_rs::port::DrvUserRequest;

    /// simDetector.cpp:1036 adds nothing, so the port carries exactly the
    /// ADDriver.cpp:131-132 and asynNDArrayDriver.cpp:866-867 masks.
    #[test]
    fn test_port_carries_the_c_interface_and_interrupt_masks() {
        let (acq_tx, _acq_rx) = rt::command_channel(1);
        let det = SimDetector::new(
            "SIM_MASKS",
            8,
            8,
            NDDataType::UInt8 as i32,
            1_000_000,
            acq_tx,
        )
        .unwrap();
        let interrupts = InterfaceMask::INT32
            | InterfaceMask::FLOAT64
            | InterfaceMask::OCTET
            | InterfaceMask::INT32_ARRAY
            | InterfaceMask::GENERIC_POINTER;
        assert_eq!(det.ad.port_base.interrupt_mask(), interrupts);
        assert_eq!(
            det.ad.port_base.interface_mask(),
            interrupts | InterfaceMask::DRV_USER | InterfaceMask::COMMON
        );
    }

    /// A base-class parameter reaches ADDriver::writeInt32
    /// (simDetector.cpp:943), whose pool branch clears the busy command
    /// (asynNDArrayDriver.cpp:686-688); left set, the PreAllocBuffers busy
    /// record never returns to Done.
    #[test]
    fn test_write_int32_hands_a_base_param_to_ad_driver() {
        let (acq_tx, _acq_rx) = rt::command_channel(1);
        let mut det = SimDetector::new(
            "SIM_PREALLOC",
            8,
            8,
            NDDataType::UInt8 as i32,
            1_000_000,
            acq_tx,
        )
        .unwrap();
        let pre_alloc = det.ad.params.base.pool_pre_alloc;
        det.write_int32(&mut AsynUser::new(pre_alloc), 1).unwrap();
        assert_eq!(det.ad.port_base.get_int32_param(pre_alloc, 0).unwrap(), 0);
    }

    /// A base-class Float64 parameter reaches ADDriver::writeFloat64
    /// (simDetector.cpp:977-981), which is asynPortDriver's; Gain and the
    /// sim parameters reset the image instead.
    #[test]
    fn test_write_float64_hands_a_base_param_to_ad_driver() {
        use asyn_rs::services::PortServices;
        use asyn_rs::trace::{TraceFile, TraceMask};
        use asyn_rs::user::UserTrace;

        let port = "SIM_FLOAT_BASE";
        let (acq_tx, _acq_rx) = rt::command_channel(1);
        let mut det =
            SimDetector::new(port, 8, 8, NDDataType::UInt8 as i32, 1_000_000, acq_tx).unwrap();
        let manager = PortServices::global().trace().clone();
        let log = tempfile::NamedTempFile::new().unwrap();
        manager.set_trace_file(
            Some(port),
            TraceFile::File(Arc::new(std::sync::Mutex::new(log.reopen().unwrap()))),
        );
        manager.set_trace_mask(Some(port), TraceMask::ERROR | TraceMask::IO_DRIVER);
        let (acquire_time, gain, reset) = (
            det.ad.params.acquire_time,
            det.ad.params.gain,
            det.sim_params.reset_image,
        );
        let mut user = AsynUser::new(acquire_time);
        user.trace = Some(UserTrace {
            manager,
            port: port.into(),
        });
        det.ad.port_base.set_int32_param(reset, 0, 0).unwrap();
        det.write_float64(&mut user, 0.25).unwrap();
        assert_eq!(det.ad.port_base.get_int32_param(reset, 0).unwrap(), 0);
        user.reason = gain;
        det.write_float64(&mut user, 2.0).unwrap();
        assert_eq!(det.ad.port_base.get_int32_param(reset, 0).unwrap(), 1);

        let text = std::fs::read_to_string(log.path()).unwrap();
        let base_line = |reason| format!("asynPortDriver:writeFloat64: function={reason},");
        assert!(text.contains(&base_line(acquire_time)), "{text}");
        assert!(!text.contains(&base_line(gain)), "{text}");
        for (reason, value) in [(acquire_time, "0.250000"), (gain, "2.000000")] {
            assert!(
                text.contains(&format!(
                    "simDetector:writeFloat64: function={reason}, value={value}\n"
                )),
                "{text}"
            );
        }
    }

    #[test]
    fn test_new_seeds_the_configured_data_type() {
        // simDetector.cpp:1115 seeds NDDataType from simDetectorConfig's dataType.
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM_DT").unwrap(),
            8,
            8,
            NDDataType::UInt16 as i32,
            1_000_000,
            NDArrayOutput::new(),
        )
        .unwrap();
        let port = rt.port_handle();
        assert_eq!(
            port.read_int32_blocking(rt.ad_params.base.data_type, 0)
                .unwrap(),
            NDDataType::UInt16 as i32
        );
    }

    #[test]
    fn test_new_default_values() {
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM1").unwrap(),
            256,
            256,
            NDDataType::UInt8 as i32,
            10_000_000,
            NDArrayOutput::new(),
        )
        .unwrap();
        let handle = rt.port_handle();
        assert_eq!(
            handle
                .read_int32_blocking(rt.ad_params.max_size_x, 0)
                .unwrap(),
            256
        );
        assert_eq!(
            handle
                .read_int32_blocking(rt.ad_params.max_size_y, 0)
                .unwrap(),
            256
        );
        assert_eq!(
            handle
                .read_float64_blocking(rt.sim_params.gain_x, 0)
                .unwrap(),
            1.0
        );
        assert_eq!(
            handle
                .read_float64_blocking(rt.sim_params.gain_y, 0)
                .unwrap(),
            1.0
        );
        assert_eq!(
            handle
                .read_int32_blocking(rt.sim_params.peak_width_x, 0)
                .unwrap(),
            10
        );
        assert_eq!(
            handle
                .read_int32_blocking(rt.sim_params.peak_width_y, 0)
                .unwrap(),
            20
        );
        assert!(
            (handle
                .read_float64_blocking(rt.ad_params.acquire_time, 0)
                .unwrap()
                - 0.001)
                .abs()
                < 1e-10
        );
    }

    /// simDetector.cpp:1095-1098: DriverVersion and SDKVersion both carry
    /// DRIVER_VERSION.DRIVER_REVISION.DRIVER_MODIFICATION (simDetector.h).
    #[test]
    fn test_new_publishes_the_simdetector_version() {
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM_VER").unwrap(),
            64,
            64,
            NDDataType::UInt8 as i32,
            1_000_000,
            NDArrayOutput::new(),
        )
        .unwrap();
        let h = rt.port_handle();
        for reason in [
            rt.ad_params.base.driver_version,
            rt.ad_params.base.sdk_version,
        ] {
            assert_eq!(
                h.get_string_param_blocking(reason, 0, 40).unwrap(),
                b"2.11.0"
            );
        }
    }

    #[test]
    fn test_new_leaves_unset_what_simdetector_cpp_leaves_unset() {
        // simDetector.cpp:1093-1134 seeds these and not the sine, noise,
        // offset or gain params, whose PINI records then keep their VAL.
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM_C").unwrap(),
            640,
            480,
            NDDataType::UInt8 as i32,
            1_000_000,
            NDArrayOutput::new(),
        )
        .unwrap();
        let h = rt.port_handle();
        for (reason, want) in [
            (rt.ad_params.bin_x, 1),
            (rt.ad_params.bin_y, 1),
            (rt.ad_params.reverse_x, 0),
            (rt.ad_params.reverse_y, 0),
            (rt.ad_params.base.array_size_x, 640),
            (rt.ad_params.base.array_size_y, 480),
        ] {
            assert_eq!(h.read_int32_blocking(reason, 0).unwrap(), want);
        }
        let p = &rt.sim_params;
        for reason in [
            rt.ad_params.gain,
            p.offset,
            p.noise,
            p.peak_height_variation,
            p.x_sine1_amplitude,
            p.y_sine2_phase,
        ] {
            assert!(h.read_float64_blocking(reason, 0).is_err());
        }
        for reason in [p.x_sine_operation, p.y_sine_operation] {
            assert!(h.read_int32_blocking(reason, 0).is_err());
        }
    }

    fn clear_reset_image(rt: &SimDetectorRuntime) {
        rt.port_handle()
            .write_int32_blocking(rt.sim_params.reset_image, 0, 0)
            .unwrap();
    }

    /// simDetector.cpp:935-939 and :977-980 set SimResetImage, which the next
    /// frame's computeImage reads (:536).
    fn assert_reset_image(rt: &SimDetectorRuntime) {
        assert_eq!(
            rt.port_handle()
                .read_int32_blocking(rt.sim_params.reset_image, 0)
                .unwrap(),
            1
        );
    }

    #[test]
    fn test_reset_image_on_data_type_change() {
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM2").unwrap(),
            64,
            64,
            NDDataType::UInt8 as i32,
            1_000_000,
            NDArrayOutput::new(),
        )
        .unwrap();
        let handle = rt.port_handle();
        clear_reset_image(&rt);
        handle
            .write_int32_blocking(rt.ad_params.base.data_type, 0, 3)
            .unwrap();
        assert_reset_image(&rt);
    }

    #[test]
    fn test_reset_image_on_gain_change() {
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM3").unwrap(),
            64,
            64,
            NDDataType::UInt8 as i32,
            1_000_000,
            NDArrayOutput::new(),
        )
        .unwrap();
        let handle = rt.port_handle();
        clear_reset_image(&rt);
        handle
            .write_float64_blocking(rt.ad_params.gain, 0, 2.0)
            .unwrap();
        assert!((handle.read_float64_blocking(rt.ad_params.gain, 0).unwrap() - 2.0).abs() < 1e-10);
        assert_reset_image(&rt);
    }

    /// `ADBase.template`'s `Gain` record binds `@asyn(PORT,ADDR,TIMEOUT)GAIN`,
    /// so the index that drvInfo resolves to is the only one the frame compute
    /// may read. A second gain parameter under any other name silently splits
    /// the record's writes from the compute's reads.
    #[test]
    fn gain_drv_info_resolves_to_the_only_gain_param() {
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM_GAIN").unwrap(),
            64,
            64,
            NDDataType::UInt8 as i32,
            1_000_000,
            NDArrayOutput::new(),
        )
        .unwrap();
        let handle = rt.port_handle();

        let bound = handle
            .drv_user_create_blocking(
                &DrvUserRequest::new("GAIN", 0).with_iface(InterfaceType::Float64),
            )
            .unwrap();
        assert_eq!(bound.reason, rt.ad_params.gain);

        // The value the record writes is the value the compute snapshot reads.
        handle
            .write_float64_blocking(rt.ad_params.gain, 0, 7.5)
            .unwrap();
        assert!((handle.read_float64_blocking(bound.reason, 0).unwrap() - 7.5).abs() < 1e-10);

        // No second gain parameter exists to read a stale value from.
        assert!(
            handle
                .drv_user_create_blocking(&DrvUserRequest::new("AD_GAIN", 0))
                .is_err(),
            "a second gain parameter would re-open the split between the Gain \
             record's writes and the frame compute's reads"
        );
    }

    #[test]
    fn test_reset_image_on_offset_change() {
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM4").unwrap(),
            64,
            64,
            NDDataType::UInt8 as i32,
            1_000_000,
            NDArrayOutput::new(),
        )
        .unwrap();
        let handle = rt.port_handle();
        clear_reset_image(&rt);
        handle
            .write_float64_blocking(rt.sim_params.offset, 0, 5.0)
            .unwrap();
        assert_reset_image(&rt);
        assert!(
            (handle
                .read_float64_blocking(rt.sim_params.offset, 0)
                .unwrap()
                - 5.0)
                .abs()
                < 1e-10
        );
    }

    #[test]
    fn test_reset_image_on_sine_param_change() {
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM5").unwrap(),
            64,
            64,
            NDDataType::UInt8 as i32,
            1_000_000,
            NDArrayOutput::new(),
        )
        .unwrap();
        let handle = rt.port_handle();
        clear_reset_image(&rt);
        handle
            .write_float64_blocking(rt.sim_params.x_sine1_amplitude, 0, 100.0)
            .unwrap();
        assert_reset_image(&rt);
        assert!(
            (handle
                .read_float64_blocking(rt.sim_params.x_sine1_amplitude, 0)
                .unwrap()
                - 100.0)
                .abs()
                < 1e-10
        );
    }

    #[test]
    fn test_reset_image_on_mode_change() {
        let rt = create_sim_detector(
            &asyn_rs::registry::claim_port("SIM6").unwrap(),
            64,
            64,
            NDDataType::UInt8 as i32,
            1_000_000,
            NDArrayOutput::new(),
        )
        .unwrap();
        let handle = rt.port_handle();
        clear_reset_image(&rt);
        handle
            .write_int32_blocking(rt.sim_params.sim_mode, 0, 2)
            .unwrap();
        assert_reset_image(&rt);
        assert_eq!(
            handle
                .read_int32_blocking(rt.sim_params.sim_mode, 0)
                .unwrap(),
            2
        );
    }
}
