//! An HDF5 file that takes longer to close than the end of the IOC gives any
//! call is closed whole: nothing cuts a close that has begun.

use std::path::Path;
use std::sync::Arc;
use std::time::{Duration, Instant};

use ad_core_rs::error::ADResult;
use ad_core_rs::ndarray::{NDArray, NDDataType, NDDimension};
use ad_core_rs::ndarray_pool::{DriverPool, NDArrayPool};
use ad_core_rs::plugin::channel::{NDArrayOutput, PublishOutcome};
use ad_core_rs::plugin::file_base::{NDFileOpenMode, NDFileWriter};
use ad_core_rs::plugin::file_controller::{FileControl, FileEnd, FilePluginController};
use ad_core_rs::plugin::runtime::{
    ASYN_CANBLOCK, DEFAULT_PLUGIN_THREADS, NDPluginProcess, PluginAttributes, PluginPool, PortPost,
    ProcessResult, WriteOutcome, WritePort, WriteVerdict, create_plugin_runtime,
};
use ad_core_rs::plugin::wiring::WiringRegistry;
use ad_plugins_rs::file_hdf5::Hdf5Writer;
use asyn_rs::error::AsynResult;
use asyn_rs::port::{InterfaceMask, PortDriverBase, PortFlags};
use asyn_rs::request::RequestOp;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::test_block_on;
use epics_libcom_rs::runtime::exit::call_at_exits;
use fact_budget::FACT_BUDGET;
use parking_lot::Mutex;
use rust_hdf5::H5File;

/// The drain's ten seconds and the close's twenty, and two more.
const CLOSE_TAKES: Duration = Duration::from_secs(32);

struct SlowClose(Hdf5Writer);

impl NDFileWriter for SlowClose {
    fn open_file(&mut self, path: &Path, mode: NDFileOpenMode, array: &NDArray) -> ADResult<()> {
        self.0.open_file(path, mode, array)
    }

    fn write_file(&mut self, array: &Arc<NDArray>) -> ADResult<()> {
        self.0.write_file(array)
    }

    fn read_file(&mut self, pool: &NDArrayPool) -> ADResult<NDArray> {
        self.0.read_file(pool)
    }

    fn close_file(&mut self) -> ADResult<()> {
        // absence-window: the end must not come in it
        std::thread::sleep(CLOSE_TAKES);
        self.0.close_file()
    }

    fn set_num_capture(&mut self, n: i32) {
        self.0.set_num_capture(n);
    }
}

struct Plugin {
    ctrl: Mutex<FilePluginController<SlowClose>>,
    attributes: Option<PluginAttributes>,
}

impl NDPluginProcess for Plugin {
    const ASYN_FLAGS: PortFlags = ASYN_CANBLOCK;
    const INTERFACE_MASK: InterfaceMask = InterfaceMask::GENERIC_POINTER;
    const INTERRUPT_MASK: InterfaceMask = Self::INTERFACE_MASK;

    fn validate_int32(
        &self,
        reason: usize,
        _: i32,
        value: i32,
        verdict: WriteVerdict<i32>,
        params: &mut WritePort<'_>,
    ) -> WriteOutcome<i32> {
        (self.ctrl.lock()).write_int32(reason, value, verdict, params)
    }

    fn validate_octet(
        &self,
        reason: usize,
        _: i32,
        _: &[u8],
        verdict: WriteVerdict<Vec<u8>>,
        _: &PortDriverBase,
    ) -> WriteOutcome<Vec<u8>> {
        self.ctrl.lock().write_octet(reason, verdict)
    }

    fn process_array(&self, array: &Arc<NDArray>, _: &NDArrayPool) -> ProcessResult {
        let mut post = PortPost::of(self.attributes.as_ref());
        self.ctrl.lock().process_array(array, &mut post)
    }

    fn file_end(&self) -> Option<&dyn FileEnd> {
        Some(&self.ctrl)
    }

    fn bind_attributes(&mut self, attributes: PluginAttributes) {
        self.attributes = Some(attributes);
    }

    fn bind_pool(&mut self, pool: PluginPool) {
        self.ctrl.get_mut().bind_pool(pool);
    }

    fn plugin_type(&self) -> &str {
        "SlowClose"
    }

    fn register_params(&mut self, base: &mut PortDriverBase) -> AsynResult<()> {
        self.ctrl.lock().register_params(base)
    }
}

#[test]
fn the_file_is_whole() {
    // The exit's callbacks run once a process.
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let wiring = Arc::new(WiringRegistry::new());
    let driver = Arc::new(Mutex::new(NDArrayOutput::new()));
    wiring.register_output("LONG_DRIVER", driver);
    let (plugin, _) = create_plugin_runtime(
        &asyn_rs::asyn_record::claim_port("LONG_HDF5").unwrap(),
        Plugin {
            ctrl: Mutex::new(FilePluginController::new(SlowClose(Hdf5Writer::new()))),
            attributes: None,
        },
        0,
        20,
        0,
        "LONG_DRIVER",
        Arc::clone(&wiring),
        DEFAULT_PLUGIN_THREADS,
    );
    plugin.connect_to_array_port(&wiring).unwrap();
    let port = plugin.port_runtime().port_handle();
    let params = plugin.ndarray_params;
    let put = |reason, value| {
        port.write_int32_blocking(reason, 0, value).unwrap();
        assert!(plugin.wait_params_applied(FACT_BUDGET));
    };
    let give = |id| {
        let mut array = NDArray::new(vec![NDDimension::new(8)], NDDataType::UInt16);
        array.unique_id = id;
        let array = DriverPool::standalone(0).alloc_copy(&array).unwrap();
        let given = test_block_on(plugin.array_sender().publish(array.share()));
        assert_eq!(given, PublishOutcome::Delivered);
        assert!(plugin.wait_params_applied(FACT_BUDGET));
    };
    for (reason, value) in [
        (params.file_path, format!("{}/", dir.path().display())),
        (params.file_name, "f".to_string()),
        (params.file_template, "%s%s.h5".to_string()),
    ] {
        let data = value.into_bytes();
        port.submit_blocking(RequestOp::OctetWrite { data }, AsynUser::new(reason))
            .unwrap();
    }
    put(plugin.plugin_params.enable_callbacks, 1);
    give(0);
    put(params.file_write_mode, 2);
    put(params.num_capture, 0);
    put(params.capture, 1);
    for id in 1..=5 {
        give(id);
    }

    let begun = Instant::now();
    call_at_exits();
    assert!(begun.elapsed() >= CLOSE_TAKES);

    let ids: Vec<i32> = H5File::open(dir.path().join("f.h5"))
        .unwrap()
        .dataset("entry/instrument/NDAttributes/NDArrayUniqueId")
        .unwrap()
        .read_raw()
        .unwrap();
    assert_eq!(ids, [1, 2, 3, 4, 5]);
}
