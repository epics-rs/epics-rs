//! C holds the port lock from a frame's last set to its return
//! (NDPluginFile.cpp:731-789) and over a Capture put (:833-858), so once both
//! are done the readbacks tell the state of the later one. A frame's sets
//! reach the port here after the lock is let go, so the put can come first.

use std::path::Path;
use std::sync::{Arc, Barrier, OnceLock};
use std::time::Duration;

use ad_core_rs::error::{ADError, ADResult};
use ad_core_rs::ndarray::{NDArray, NDDataType, NDDimension};
use ad_core_rs::ndarray_pool::{DriverPool, NDArrayPool};
use ad_core_rs::plugin::channel::{ArrayPublisher, NDArrayOutput};
use ad_core_rs::plugin::file_base::{NDFileMode, NDFileOpenMode, NDFileWriter};
use ad_core_rs::plugin::file_controller::{FileControl, FilePluginController};
use ad_core_rs::plugin::runtime::{
    ASYN_CANBLOCK, DEFAULT_PLUGIN_THREADS, NDPluginProcess, OffPort, PluginAttributes,
    PluginRuntimeHandle, PortPost, ProcessResult, SettledWrite, WriteOutcome, WritePort,
    WriteVerdict, create_plugin_runtime,
};
use ad_core_rs::plugin::wiring::WiringRegistry;
use asyn_rs::port::{InterfaceMask, PortDriverBase};
use epics_libcom_rs::runtime::interrupt_accept::InterruptGate;
use epics_libcom_rs::runtime::task::test_block_on;
use parking_lot::Mutex;

/// Where one frame waits for the test: it meets it there, and again to go on.
#[derive(Default)]
pub(crate) struct Hold(Mutex<Option<Arc<Barrier>>>);

impl Hold {
    pub(crate) fn arm(&self) -> Arc<Barrier> {
        let barrier = Arc::new(Barrier::new(2));
        *self.0.lock() = Some(Arc::clone(&barrier));
        barrier
    }

    fn pass(&self) {
        let armed = self.0.lock().take();
        if let Some(barrier) = armed {
            barrier.wait();
            barrier.wait();
        }
    }
}

pub(crate) struct Writer {
    in_open: Arc<Hold>,
    in_write: Arc<Hold>,
    in_close: Arc<Hold>,
    opened: Arc<Mutex<Vec<i32>>>,
}

impl NDFileWriter for Writer {
    fn open_file(&mut self, p: &Path, _m: NDFileOpenMode, _a: &NDArray) -> ADResult<()> {
        let number = p
            .to_str()
            .and_then(|p| p.rsplit('_').next()?.parse::<i32>().ok());
        self.opened.lock().extend(number);
        self.in_open.pass();
        if p.to_string_lossy().contains("refused") {
            return Err(ADError::UnsupportedConversion("refused".into()));
        }
        Ok(())
    }
    fn write_file(&mut self, _array: &Arc<NDArray>) -> ADResult<()> {
        self.in_write.pass();
        Ok(())
    }
    fn read_file(&mut self, _pool: &NDArrayPool) -> ADResult<NDArray> {
        Err(ADError::UnsupportedConversion("write only".into()))
    }
    fn close_file(&mut self) -> ADResult<()> {
        self.in_close.pass();
        Ok(())
    }
    fn supports_multiple_arrays(&self) -> bool {
        true
    }
}

/// What a plugin's own work does with each frame, on its callback thread.
pub(crate) type InFrame = Box<dyn Fn(&NDArray) + Send + Sync>;

struct FilePlugin {
    ctrl: Arc<Mutex<FilePluginController<Writer>>>,
    in_frame: Arc<OnceLock<InFrame>>,
    /// Between the frame's last section of the port lock and its posts.
    unposted: Arc<Hold>,
    attributes: Option<PluginAttributes>,
}

impl NDPluginProcess for FilePlugin {
    const ASYN_FLAGS: asyn_rs::port::PortFlags = ASYN_CANBLOCK;
    const INTERFACE_MASK: InterfaceMask = InterfaceMask::GENERIC_POINTER;
    const INTERRUPT_MASK: InterfaceMask = Self::INTERFACE_MASK;

    fn validate_int32(
        &self,
        reason: usize,
        _addr: i32,
        value: i32,
        verdict: WriteVerdict<i32>,
        params: &mut WritePort<'_>,
    ) -> WriteOutcome<i32> {
        self.ctrl.lock().write_int32(reason, value, verdict, params)
    }

    fn off_port_writes(&self) -> Vec<usize> {
        self.ctrl.lock().off_port_writes()
    }

    fn int32_off_port(
        &self,
        reason: usize,
        _addr: i32,
        value: i32,
        verdict: WriteVerdict<i32>,
        port: OffPort,
    ) -> SettledWrite {
        self.ctrl
            .lock()
            .int32_off_port(reason, value, verdict, port)
    }

    fn validate_octet(
        &self,
        reason: usize,
        _addr: i32,
        _value: &[u8],
        verdict: WriteVerdict<Vec<u8>>,
        _params: &PortDriverBase,
    ) -> WriteOutcome<Vec<u8>> {
        self.ctrl.lock().write_octet(reason, verdict)
    }

    fn process_array(&self, array: &Arc<NDArray>, _pool: &NDArrayPool) -> ProcessResult {
        if let Some(work) = self.in_frame.get() {
            work(array);
        }
        let mut post = PortPost::of(self.attributes.as_ref());
        let result = self.ctrl.lock().process_array(array, &mut post);
        self.unposted.pass();
        result
    }

    fn bind_attributes(&mut self, attributes: PluginAttributes) {
        self.attributes = Some(attributes);
    }

    fn plugin_type(&self) -> &str {
        "Held"
    }

    fn register_params(&mut self, base: &mut PortDriverBase) -> asyn_rs::error::AsynResult<()> {
        self.ctrl.lock().register_params(base)
    }
}

/// When the put runs, against the frame that ends the running capture.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Put {
    /// While the frame writes, with the port lock let go.
    InTheWrite,
    /// After the frame's last section, before its posts reach the port.
    BeforeThePosts,
    AfterThePosts,
}

pub(crate) struct Port {
    pub(crate) plugin: PluginRuntimeHandle,
    publisher: Arc<ArrayPublisher>,
    pub(crate) ctrl: Arc<Mutex<FilePluginController<Writer>>>,
    pub(crate) in_frame: Arc<OnceLock<InFrame>>,
    pub(crate) in_open: Arc<Hold>,
    pub(crate) in_write: Arc<Hold>,
    pub(crate) in_close: Arc<Hold>,
    /// The number at the end of each file name.
    pub(crate) opened: Arc<Mutex<Vec<i32>>>,
    unposted: Arc<Hold>,
}

impl Port {
    pub(crate) fn new(name: &str, blocking: bool) -> Self {
        let [in_open, in_write, in_close, unposted] =
            std::array::from_fn(|_| Arc::<Hold>::default());
        let opened = Arc::<Mutex<Vec<i32>>>::default();
        let ctrl = Arc::new(Mutex::new(FilePluginController::new(Writer {
            in_open: Arc::clone(&in_open),
            in_write: Arc::clone(&in_write),
            in_close: Arc::clone(&in_close),
            opened: Arc::clone(&opened),
        })));
        let in_frame = Arc::<OnceLock<InFrame>>::default();
        let claim = asyn_rs::asyn_record::claim_port(name).unwrap();
        let (plugin, _jh) = create_plugin_runtime(
            &claim,
            FilePlugin {
                ctrl: Arc::clone(&ctrl),
                in_frame: Arc::clone(&in_frame),
                unposted: Arc::clone(&unposted),
                attributes: None,
            },
            0,
            4,
            blocking as i32,
            "",
            Arc::new(WiringRegistry::new()),
            DEFAULT_PLUGIN_THREADS,
        );
        let gate = InterruptGate::opened();
        claim
            .publish(plugin.port_runtime().port_handle().clone(), &gate)
            .unwrap();
        test_block_on(gate.jobs_settled());
        let mut output = NDArrayOutput::new();
        output.add(plugin.array_sender().clone());
        let publisher = Arc::new(ArrayPublisher::new(Arc::new(Mutex::new(output))));
        let port = Self {
            plugin,
            publisher,
            ctrl,
            in_frame,
            in_write,
            in_open,
            in_close,
            opened,
            unposted,
        };
        port.put(port.plugin.plugin_params.enable_callbacks, 1);
        port
    }

    pub(crate) fn put(&self, reason: usize, value: i32) {
        let port = self.plugin.port_runtime().port_handle();
        port.write_int32_blocking(reason, 0, value).unwrap();
    }

    pub(crate) fn put_octet(&self, reason: Option<usize>, value: &str) {
        let port = self.plugin.port_runtime().port_handle();
        test_block_on(port.write_octet(reason.unwrap(), 0, value.into())).unwrap();
    }

    pub(crate) fn int(&self, reason: Option<usize>) -> i32 {
        let port = self.plugin.port_runtime().port_handle();
        port.read_int32_blocking(reason.unwrap(), 0).unwrap()
    }

    /// Empty as long as nothing was written to it.
    pub(crate) fn octet(&self, reason: Option<usize>) -> Vec<u8> {
        let port = self.plugin.port_runtime().port_handle();
        let read = test_block_on(port.read_octet(reason.unwrap(), 0, 256));
        let (data, _) = read.into_parts();
        data.split(|&b| b == 0).next().unwrap().to_vec()
    }

    /// A frame on its way, from a thread of its own as a blocking publish
    /// ends with the frame's.
    pub(crate) fn frame(&self) -> std::thread::JoinHandle<()> {
        let publisher = Arc::clone(&self.publisher);
        std::thread::spawn(move || {
            let pool = DriverPool::standalone(0);
            let size = vec![NDDimension::new(4)];
            let frame = pool.alloc(size, NDDataType::UInt8).unwrap();
            test_block_on(publisher.publish(frame.share()));
        })
    }

    /// Wait until the port has applied all that `frame`, the last sent, made.
    pub(crate) fn settled(&self, frame: std::thread::JoinHandle<()>) {
        frame.join().unwrap();
        assert!(self.plugin.wait_params_applied(fact_budget::FACT_BUDGET));
    }

    /// Wait until a put has claimed the close of the running stream, behind a
    /// held write of its frame.
    fn put_claimed_the_close(&self) {
        wait_for("the put's close", || !self.ctrl.lock().file_base.is_open());
    }
}

pub(crate) fn wait_for(what: &str, came: impl Fn() -> bool) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !came() {
        assert!(std::time::Instant::now() < deadline, "no {what}");
        std::thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn the_readbacks_tell_the_later_of_a_capture_put_and_a_frame() {
    for mode in [NDFileMode::Stream, NDFileMode::Capture] {
        for blocking in [false, true] {
            for when in [Put::InTheWrite, Put::BeforeThePosts, Put::AfterThePosts] {
                let what = format!("{mode:?}, blocking {blocking}, {when:?}");
                let port = Port::new(&format!("CPF_{mode:?}_{blocking}_{when:?}"), blocking);
                let p = port.ctrl.lock().params;
                port.settled(port.frame());
                port.put_octet(p.file_path, env!("CARGO_TARGET_TMPDIR"));
                port.put_octet(p.file_name, "f");
                port.put_octet(p.file_template, "%s%s_%d");
                port.put(p.write_mode.unwrap(), mode as i32);
                port.put(p.auto_save.unwrap(), 1);
                port.put(p.auto_increment.unwrap(), 1);
                port.put(p.num_capture.unwrap(), 1);
                port.put(p.capture.unwrap(), 1);

                let hold = match when {
                    Put::InTheWrite => Some(port.in_write.arm()),
                    Put::BeforeThePosts => Some(port.unposted.arm()),
                    Put::AfterThePosts => None,
                };
                let frame = port.frame();
                if let Some(hold) = hold {
                    hold.wait();
                    // The put of a Stream closes the running file behind the
                    // held write, so it ends only once that goes on.
                    std::thread::scope(|s| {
                        let put = s.spawn(|| port.put(p.capture.unwrap(), 1));
                        if mode == NDFileMode::Capture || when == Put::BeforeThePosts {
                            put.join().unwrap();
                        } else {
                            port.put_claimed_the_close();
                        }
                        hold.wait();
                    });
                    port.settled(frame);
                } else {
                    port.settled(frame);
                    assert_eq!(port.int(p.capture), 0, "{what}");
                    port.put(p.capture.unwrap(), 1);
                }

                let c = port.ctrl.lock();
                let streaming = mode == NDFileMode::Stream;
                assert!(c.capture_active, "{what}");
                let (captured, number) = (c.file_base.num_captured(), c.file_base.file_number);
                let name = c.file_base.full_file_name().to_owned();
                drop(c);
                assert_eq!(port.int(p.capture), 1, "{what}");
                assert_eq!(port.int(p.write_file), streaming as i32, "{what}");
                assert_eq!(port.int(p.num_captured), captured as i32, "{what}");
                assert_eq!(port.int(p.file_number), number, "{what}");
                assert_eq!(port.octet(p.full_file_name), name, "{what}");
                assert_eq!(port.int(p.write_status), 0, "{what}");
            }
        }
    }
}
