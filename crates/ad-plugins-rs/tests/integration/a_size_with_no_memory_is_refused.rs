//! A number from a PV can ask for memory the system does not give. The write
//! fails, or the frame goes without that part, and the port takes the next.

#![cfg(target_os = "linux")]

use std::sync::Arc;

use ad_core_rs::ndarray::{NDArray, NDDataBuffer, NDDimension};
use ad_core_rs::ndarray_pool::DriverPool;
use ad_core_rs::plugin::runtime::{
    DEFAULT_PLUGIN_THREADS, NDPluginProcess, PluginRuntimeHandle, create_plugin_runtime,
};
use ad_core_rs::plugin::wiring::WiringRegistry;
use ad_plugins_rs::roi_stat::{ROIStatProcessor, ROIStatROI};
use ad_plugins_rs::stats::StatsProcessor;
use ad_plugins_rs::time_series_plugin::TimeSeriesProcessor;
use asyn_rs::port::DrvUserRequest;

struct Port(PluginRuntimeHandle);

impl Port {
    /// The port of `processor`, in a process that gets 1 GiB more than it
    /// has: `i32::MAX` doubles are 16.
    fn limited(processor: impl NDPluginProcess) -> Self {
        let (port, _data) = create_plugin_runtime(
            &asyn_rs::asyn_record::claim_port("NOMEM").unwrap(),
            processor,
            0,
            10,
            1,
            "",
            Arc::new(WiringRegistry::new()),
            DEFAULT_PLUGIN_THREADS,
        );
        let port = Self(port);
        port.put(port.0.plugin_params.enable_callbacks, 1).unwrap();

        assert!(own_process::is_child(), "the limit holds the process");
        let statm = std::fs::read_to_string("/proc/self/statm").unwrap();
        let pages: u64 = statm.split(' ').next().unwrap().parse().unwrap();
        // SAFETY: plain-old-data arguments.
        unsafe {
            let most = pages * libc::sysconf(libc::_SC_PAGESIZE) as u64 + (1 << 30);
            let limit = libc::rlimit {
                rlim_cur: most as _,
                rlim_max: most as _,
            };
            assert_eq!(libc::setrlimit(libc::RLIMIT_AS, &limit), 0);
        }
        port
    }

    fn put(&self, reason: usize, value: i32) -> Result<(), String> {
        let port = self.0.port_runtime().port_handle();
        let put = port.write_int32_blocking(reason, 0, value);
        assert!(self.0.wait_params_applied(fact_budget::FACT_BUDGET));
        put.map_err(|e| e.to_string())
    }

    fn reason(&self, name: &str) -> usize {
        let port = self.0.port_runtime().port_handle();
        port.drv_user_create_blocking(&DrvUserRequest::new(name, 0))
            .unwrap()
            .reason
    }

    /// `None` while nothing set the parameter.
    fn int(&self, name: &str) -> Option<i32> {
        let port = self.0.port_runtime().port_handle();
        port.read_int32_blocking(self.reason(name), 0).ok()
    }

    fn float(&self, name: &str) -> f64 {
        let port = self.0.port_runtime().port_handle();
        port.read_float64_blocking(self.reason(name), 0).unwrap()
    }

    /// One frame of a single element, 3.
    // RTEMS-EXEC-MODEL-ALLOW(1): checked, not waived — its three tests ran and
    // passed on the exec backend; the runtime only drives one publish.
    fn frame(&self) {
        let frame = DriverPool::standalone(0)
            .alloc_copy(&NDArray::with_data(
                vec![NDDimension::new(1)],
                NDDataBuffer::from_vec::<u8>(vec![3]),
            ))
            .unwrap();
        let sender = self.0.array_sender().clone();
        tokio::runtime::Builder::new_current_thread()
            .build()
            .unwrap()
            .block_on(sender.publish(frame));
        assert!(self.0.wait_params_applied(fact_budget::FACT_BUDGET));
    }
}

fn assert_refused(put: Result<(), String>, function: &str) {
    let e = put.unwrap_err();
    let refused = format!("{function}: no memory for ");
    assert!(e.contains(&refused), "{e}");
}

#[test]
fn time_series_num_points() {
    if own_process::rerun_on_loopback() {
        return;
    }
    let port = Port::limited(TimeSeriesProcessor::new(1));
    let num_points = port.reason("TS_NUM_POINTS");
    let acquire = port.reason("TS_ACQUIRE");
    port.put(acquire, 1).unwrap();
    // A refusal gives the buffer before it back to the pool, first the one of
    // the 2048 points a port starts with.
    let own = port.0.own_pool().pool();
    for (points, bytes) in [(i32::MAX, 2048 * 8), (5, 5 * 8), (i32::MAX, 5 * 8)] {
        let put = port.put(num_points, points);
        if points == i32::MAX {
            assert_refused(put, "NDPluginTimeSeries::writeInt32");
        } else {
            put.unwrap();
        }
        assert_eq!((own.num_alloc_buffers(), own.allocated_bytes()), (1, bytes));
    }
    port.frame();
    assert_eq!(port.int("TS_CURRENT_POINT"), Some(0));
    // A start without its buffer asks for it again; refused, it is none.
    port.put(acquire, 0).unwrap();
    assert_refused(port.put(acquire, 1), "NDPluginTimeSeries::writeInt32");
    assert_eq!(port.int("TS_ACQUIRE"), Some(0));

    port.put(num_points, 5).unwrap();
    port.put(acquire, 1).unwrap();
    port.frame();
    assert_eq!(port.int("TS_CURRENT_POINT"), Some(1));
}

#[test]
fn roi_stat_num_points() {
    if own_process::rerun_on_loopback() {
        return;
    }
    let roi = ROIStatROI {
        enabled: true,
        size: [1, 1],
        ..ROIStatROI::default()
    };
    let port = Port::limited(ROIStatProcessor::new(vec![roi], 4));
    let num_points = port.reason("ROISTAT_TS_NUM_POINTS");
    let control = port.reason("ROISTAT_TS_CONTROL");
    const ERASE_START: i32 = 0;
    const START: i32 = 1;
    port.put(control, ERASE_START).unwrap();

    assert_refused(
        port.put(num_points, i32::MAX),
        "NDPluginROIStat::writeInt32",
    );
    port.frame();
    assert_eq!(port.int("ROISTAT_TS_CURRENT_POINT"), Some(0));
    // An acquisition without its buffers asks for them again.
    for start in [ERASE_START, START] {
        assert_refused(port.put(control, start), "NDPluginROIStat::writeInt32");
    }

    port.put(num_points, 1).unwrap();
    port.put(control, ERASE_START).unwrap();
    port.frame();
    assert_eq!(port.int("ROISTAT_TS_CURRENT_POINT"), Some(1));
    assert_eq!(port.int("ROISTAT_TS_ACQUIRING"), Some(0));
}

#[test]
fn stats_hist_size() {
    if own_process::rerun_on_loopback() {
        return;
    }
    let port = Port::limited(StatsProcessor::new());
    let hist_size = port.reason("HIST_SIZE");
    for on in ["COMPUTE_STATISTICS", "COMPUTE_HISTOGRAM"] {
        port.put(port.reason(on), 1).unwrap();
    }

    assert_refused(port.put(hist_size, i32::MAX), "NDPluginStats::writeInt32");
    port.frame();
    assert_eq!(port.float("MEAN_VALUE"), 3.0);
    assert_eq!(port.int("HIST_ABOVE"), None);

    port.put(hist_size, 2).unwrap();
    port.frame();
    assert_eq!(port.int("HIST_ABOVE"), Some(0));
}
