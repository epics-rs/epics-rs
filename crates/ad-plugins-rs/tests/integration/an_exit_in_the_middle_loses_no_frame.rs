//! An IOC that ends while a slow ROI still has frames queued: the HDF5 and
//! TIFF plugins behind it hold every frame the driver could give.

use std::path::Path;
use std::sync::{Arc, Condvar, Mutex, mpsc};
use std::thread;

use ad_core_rs::ndarray::{NDArray, NDDataType, NDDimension};
use ad_core_rs::ndarray_pool::{DriverPool, NDArrayPool};
use ad_core_rs::plugin::channel::{NDArrayOutput, PublishOutcome};
use ad_core_rs::plugin::file_base::{NDFileOpenMode, NDFileWriter};
use ad_core_rs::plugin::runtime::{
    DEFAULT_PLUGIN_THREADS, NDPluginProcess, PluginRuntimeHandle, ProcessResult,
    create_plugin_runtime,
};
use ad_core_rs::plugin::wiring::WiringRegistry;
use ad_plugins_rs::file_hdf5::Hdf5FileProcessor;
use ad_plugins_rs::file_tiff::{TiffFileProcessor, TiffWriter};
use ad_plugins_rs::roi::{ROIConfig, ROIProcessor};
use asyn_rs::error::AsynResult;
use asyn_rs::port::{InterfaceMask, PortDriverBase, PortFlags};
use asyn_rs::request::RequestOp;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::test_block_on;
use epics_libcom_rs::runtime::exit::call_at_exits;
use fact_budget::FACT_BUDGET;
use rust_hdf5::H5File;

/// The frame the ROI is at work on when the IOC begins to end.
const HELD: i32 = 6;

/// An ROI whose frame `HELD` takes until it is let go.
struct SlowRoi {
    roi: ROIProcessor,
    gate: Arc<Gate>,
}

#[derive(Default)]
struct Gate {
    state: Mutex<(bool, bool)>,
    changed: Condvar,
}

impl Gate {
    fn hold(&self) {
        let mut state = self.state.lock().unwrap();
        state.0 = true;
        self.changed.notify_all();
        drop(self.changed.wait_while(state, |s| !s.1).unwrap());
    }

    fn wait_until_held(&self) {
        let state = self.state.lock().unwrap();
        let waited = self
            .changed
            .wait_timeout_while(state, FACT_BUDGET, |s| !s.0)
            .unwrap();
        assert!(!waited.1.timed_out(), "the ROI is not at frame {HELD}");
    }

    fn let_go(&self) {
        self.state.lock().unwrap().1 = true;
        self.changed.notify_all();
    }
}

impl NDPluginProcess for SlowRoi {
    const ASYN_FLAGS: PortFlags = ROIProcessor::ASYN_FLAGS;
    const INTERFACE_MASK: InterfaceMask = ROIProcessor::INTERFACE_MASK;
    const INTERRUPT_MASK: InterfaceMask = ROIProcessor::INTERRUPT_MASK;

    fn process_array(&self, array: &Arc<NDArray>, pool: &NDArrayPool) -> ProcessResult {
        if array.unique_id == HELD {
            self.gate.hold();
        }
        self.roi.process_array(array, pool)
    }

    fn plugin_type(&self) -> &str {
        self.roi.plugin_type()
    }

    fn register_params(&mut self, base: &mut PortDriverBase) -> AsynResult<()> {
        self.roi.register_params(base)
    }
}

fn put(plugin: &PluginRuntimeHandle, reason: usize, value: i32) {
    let port = plugin.port_runtime().port_handle();
    port.write_int32_blocking(reason, 0, value).unwrap();
    assert!(plugin.wait_params_applied(FACT_BUDGET));
}

fn give(plugin: &PluginRuntimeHandle, id: i32) -> PublishOutcome {
    let mut array = NDArray::new(
        vec![NDDimension::new(8), NDDimension::new(4)],
        NDDataType::UInt16,
    );
    array.unique_id = id;
    let array = DriverPool::standalone(0)
        .alloc_copy(&array)
        .unwrap()
        .share();
    test_block_on(plugin.array_sender().publish(array))
}

fn started<P: NDPluginProcess>(
    port: &str,
    processor: P,
    queue_size: i32,
    source: &str,
    wiring: &Arc<WiringRegistry>,
) -> PluginRuntimeHandle {
    let (plugin, _) = create_plugin_runtime(
        &asyn_rs::asyn_record::claim_port(port).unwrap(),
        processor,
        0,
        queue_size,
        0,
        source,
        Arc::clone(wiring),
        DEFAULT_PLUGIN_THREADS,
    );
    plugin.connect_to_array_port(wiring).unwrap();
    put(&plugin, plugin.plugin_params.enable_callbacks, 1);
    plugin
}

/// A file plugin behind the ROI, which writes to `dir` from the next frame on
/// once `begin` is called; it has seen one, for its dimensions.
fn file_plugin<P: NDPluginProcess>(
    port: &str,
    processor: P,
    dir: &Path,
    template: &str,
    wiring: &Arc<WiringRegistry>,
    begin: impl FnOnce(&PluginRuntimeHandle),
) -> PluginRuntimeHandle {
    let plugin = started(port, processor, 100, "EXIT_ROI", wiring);
    let params = plugin.ndarray_params;
    for (reason, value) in [
        (params.file_path, format!("{}/", dir.display())),
        (params.file_name, "f".to_string()),
        (params.file_template, template.to_string()),
    ] {
        plugin
            .port_runtime()
            .port_handle()
            .submit_blocking(
                RequestOp::OctetWrite {
                    data: value.into_bytes(),
                },
                AsynUser::new(reason),
            )
            .unwrap();
    }
    put(&plugin, params.auto_increment, 1);
    assert_eq!(give(&plugin, 0), PublishOutcome::Delivered);
    assert!(plugin.wait_params_applied(FACT_BUDGET));
    begin(&plugin);
    plugin
}

fn unique_id_of_the_tiff(path: &Path) -> i32 {
    let mut reader = TiffWriter::new();
    let layout = NDArray::new(vec![NDDimension::new(1)], NDDataType::UInt8);
    reader
        .open_file(path, NDFileOpenMode::READ, &layout)
        .unwrap();
    let id = reader.read_file(&NDArrayPool::new(0)).unwrap().unique_id;
    reader.close_file().unwrap();
    id
}

#[test]
fn both_files_behind_a_slow_roi_hold_every_frame_given() {
    // The exit's callbacks run once a process.
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let wiring = Arc::new(WiringRegistry::new());
    wiring.register_output(
        "EXIT_DRIVER",
        Arc::new(parking_lot::Mutex::new(NDArrayOutput::new())),
    );
    let gate = Arc::<Gate>::default();
    let mut whole_frame = ROIConfig::default();
    for dim in &mut whole_frame.dims {
        dim.auto_size = true;
    }
    let slow = SlowRoi {
        roi: ROIProcessor::new(whole_frame),
        gate: Arc::clone(&gate),
    };
    let roi = started("EXIT_ROI", slow, 20, "EXIT_DRIVER", &wiring);
    let _hdf5 = file_plugin(
        "EXIT_HDF5",
        Hdf5FileProcessor::new(),
        dir.path(),
        "%s%s_%d.h5",
        &wiring,
        |plugin| {
            put(plugin, plugin.ndarray_params.file_write_mode, 2);
            put(plugin, plugin.ndarray_params.num_capture, 0);
            put(plugin, plugin.ndarray_params.capture, 1);
        },
    );
    let tiffs = dir.path().join("tiffs");
    std::fs::create_dir(&tiffs).unwrap();
    let _tiff = file_plugin(
        "EXIT_TIFF",
        TiffFileProcessor::new(),
        &tiffs,
        "%s%s_%3.3d.tif",
        &wiring,
        |plugin| put(plugin, plugin.ndarray_params.auto_save, 1),
    );

    let mut given: Vec<i32> = (1..=HELD).collect();
    for &id in &given {
        assert_eq!(give(&roi, id), PublishOutcome::Delivered);
    }
    gate.wait_until_held();
    for id in HELD + 1..=HELD + 10 {
        assert_eq!(give(&roi, id), PublishOutcome::Delivered);
        given.push(id);
    }
    let (over, ended) = mpsc::channel();
    thread::spawn(move || {
        call_at_exits();
        over.send(()).unwrap();
    });
    // The driver goes on until the ROI takes no more.
    for id in HELD + 11.. {
        match give(&roi, id) {
            PublishOutcome::Delivered => given.push(id),
            PublishOutcome::DroppedQueueFull => {
                assert!(ended.try_recv().is_err(), "the exit left the ROI behind");
                thread::yield_now();
            }
            PublishOutcome::ChannelClosed => break,
            other => panic!("frame {id}: {other:?}"),
        }
    }
    gate.let_go();
    ended.recv_timeout(FACT_BUDGET).unwrap();

    let h5 = std::fs::read_dir(dir.path())
        .unwrap()
        .map(|entry| entry.unwrap().path())
        .find(|path| path.extension().is_some_and(|e| e == "h5"))
        .expect("the HDF5 file");
    let ids: Vec<i32> = H5File::open(&h5)
        .unwrap()
        .dataset("entry/instrument/NDAttributes/NDArrayUniqueId")
        .unwrap()
        .read_raw()
        .unwrap();
    assert_eq!(ids, given, "in {}", h5.display());

    let mut ids: Vec<i32> = std::fs::read_dir(&tiffs)
        .unwrap()
        .map(|entry| unique_id_of_the_tiff(&entry.unwrap().path()))
        .collect();
    ids.sort_unstable();
    assert_eq!(ids, given, "in the TIFF files");
}
