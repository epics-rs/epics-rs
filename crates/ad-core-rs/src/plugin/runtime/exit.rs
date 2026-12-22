//! The end of the plugins that write files, as the IOC ends.
//!
//! C ADCore tells no file plugin of the exit (only an `ASYN_DESTRUCTIBLE`
//! port gets one, asynManager.c:2098-2100); its open HDF5 file is saved by
//! libhdf5's own `atexit` hook. Here one exit callback ends them all, under
//! one limit however many of them are stuck.

use std::sync::LazyLock;
use std::sync::mpsc::{Receiver, RecvTimeoutError, sync_channel};
use std::time::{Duration, Instant};

use epics_libcom_rs::runtime::exit::at_exit;
use tokio::sync::mpsc::{UnboundedSender, WeakUnboundedSender};
use tokio::sync::watch;

use super::PluginParamMsg;

/// How long a plugin may go on writing the frames queued before the end.
const DRAIN_LIMIT: Duration = Duration::from_secs(10);
/// How long past [`DRAIN_LIMIT`] the exit waits for the files to close.
const CLOSE_LIMIT: Duration = Duration::from_secs(20);

struct FilePlugin {
    port: String,
    /// Weak, so the registry keeps no plugin alive.
    data_loop: WeakUnboundedSender<PluginParamMsg>,
}

static FILE_PLUGINS: parking_lot::Mutex<Vec<FilePlugin>> = parking_lot::Mutex::new(Vec::new());

static BEGUN: LazyLock<watch::Sender<bool>> = LazyLock::new(|| watch::Sender::new(false));

/// Resolves once the exit has begun to end the plugins, for a wait of the
/// data loop that does not read the `End` sent to it.
pub(super) async fn begun() {
    let _ = BEGUN.subscribe().wait_for(|begun| *begun).await;
}

/// Have the exit end the plugin of `port`.
///
/// Every plugin registers the callback, and the first one run ends them all:
/// exit callbacks run last first, so that is before any plugin's port stops.
pub(super) fn register(port: &str, data_loop: &UnboundedSender<PluginParamMsg>) {
    {
        let mut plugins = FILE_PLUGINS.lock();
        plugins.retain(|p| p.data_loop.strong_count() > 0);
        plugins.push(FilePlugin {
            port: port.to_string(),
            data_loop: data_loop.downgrade(),
        });
    }
    at_exit("NDPluginFile files", || {
        end_file_plugins(DRAIN_LIMIT, CLOSE_LIMIT)
    });
}

fn end_file_plugins(drain: Duration, close: Duration) {
    BEGUN.send_replace(true);
    let plugins = std::mem::take(&mut *FILE_PLUGINS.lock());
    let drain_until = Instant::now() + drain;
    let give_up = drain_until + close;
    let ending: Vec<(String, Receiver<()>)> = plugins
        .into_iter()
        .filter_map(|plugin| {
            let (done, ended) = sync_channel(0);
            plugin
                .data_loop
                .upgrade()?
                .send(PluginParamMsg::End { drain_until, done })
                .ok()?;
            Some((plugin.port, ended))
        })
        .collect();
    for (port, ended) in ending {
        let left = give_up.saturating_duration_since(Instant::now());
        if ended.recv_timeout(left) == Err(RecvTimeoutError::Timeout) {
            epics_libcom_rs::stderr_println!(
                "{port}: still at work on its file {} s after the IOC began to end, \
                 the file may be incomplete",
                (drain + close).as_secs()
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use std::path::Path;
    use std::sync::{Arc, mpsc};
    use std::thread;

    use asyn_rs::interfaces::InterfaceMask;
    use asyn_rs::port::{PortDriverBase, PortFlags};
    use asyn_rs::request::RequestOp;
    use asyn_rs::user::AsynUser;
    use epics_libcom_rs::runtime::exit::call_at_exits;
    use epics_libcom_rs::runtime::time::deadline_from_now;
    use fact_budget::FACT_BUDGET;
    use parking_lot::{Condvar, Mutex};

    use super::super::*;
    use super::*;
    use crate::error::{ADError, ADResult};
    use crate::ndarray::{NDArray, NDDataType, NDDimension};
    use crate::ndarray_pool::DriverPool;
    use crate::plugin::channel::PublishOutcome;
    use crate::plugin::file_base::{NDFileOpenMode, NDFileWriter};
    use crate::plugin::file_controller::{FileControl, FilePluginController};

    const SINGLE: i32 = 0;
    const CAPTURE: i32 = 1;
    const STREAM: i32 = 2;

    /// What reaches the file, and a stop in front of each write.
    #[derive(Default)]
    struct Disk {
        state: Mutex<DiskState>,
        changed: Condvar,
    }

    #[derive(Default)]
    struct DiskState {
        done: Vec<String>,
        /// The write of a frame of this id or a later one waits.
        stuck_from: Option<i32>,
        waiting: bool,
    }

    impl Disk {
        fn stuck() -> Arc<Self> {
            let disk = Arc::<Self>::default();
            disk.stick_from(0);
            disk
        }

        fn log(&self, what: impl Into<String>) {
            self.state.lock().done.push(what.into());
            self.changed.notify_all();
        }

        fn done(&self) -> Vec<String> {
            self.state.lock().done.clone()
        }

        fn wait_until(&self, what: &str, holds: impl Fn(&DiskState) -> bool) {
            let deadline = deadline_from_now(FACT_BUDGET);
            let mut state = self.state.lock();
            while !holds(&state) {
                assert!(
                    !self.changed.wait_until(&mut state, deadline).timed_out(),
                    "not seen: {what}; {:?}",
                    state.done
                );
            }
        }

        fn wait_for_a_stuck_write(&self) {
            self.wait_until("a write that waits", |s| s.waiting);
        }

        fn stick_from(&self, id: i32) {
            self.state.lock().stuck_from = Some(id);
            self.changed.notify_all();
        }

        fn free(&self) {
            self.state.lock().stuck_from = None;
            self.changed.notify_all();
        }
    }

    struct DiskWriter {
        disk: Arc<Disk>,
        multi: bool,
    }

    impl NDFileWriter for DiskWriter {
        fn open_file(&mut self, _: &Path, _: NDFileOpenMode, _: &NDArray) -> ADResult<()> {
            self.disk.log("open");
            Ok(())
        }

        fn write_file(&mut self, array: &Arc<NDArray>) -> ADResult<()> {
            let mut state = self.disk.state.lock();
            state.waiting = true;
            self.disk.changed.notify_all();
            while state.stuck_from.is_some_and(|id| array.unique_id >= id) {
                self.disk.changed.wait(&mut state);
            }
            state.waiting = false;
            state.done.push(array.unique_id.to_string());
            Ok(())
        }

        fn read_file(&mut self, _: &NDArrayPool) -> ADResult<NDArray> {
            Err(ADError::UnsupportedConversion("not a reader".into()))
        }

        fn close_file(&mut self) -> ADResult<()> {
            self.disk.log("close");
            Ok(())
        }

        fn supports_multiple_arrays(&self) -> bool {
            self.multi
        }
    }

    struct FileProcessor {
        ctrl: Mutex<FilePluginController<DiskWriter>>,
        attributes: Option<PluginAttributes>,
    }

    impl NDPluginProcess for FileProcessor {
        const ASYN_FLAGS: PortFlags = ASYN_CANBLOCK;
        const INTERFACE_MASK: InterfaceMask = InterfaceMask::GENERIC_POINTER;
        const INTERRUPT_MASK: InterfaceMask = Self::INTERFACE_MASK;

        fn posts_before_write(&self, reason: usize, value: i32) -> bool {
            self.ctrl.lock().posts_before_write(reason, value)
        }

        fn processing_required(&self, array: &NDArray) -> bool {
            self.ctrl.lock().processing_required(array)
        }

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
            let mut post = PortPost::of(self.attributes.as_ref());
            self.ctrl.lock().process_array(array, &mut post)
        }

        fn file_end(&self) -> Option<&dyn FileEnd> {
            Some(&self.ctrl)
        }

        fn bind_attributes(&mut self, attributes: PluginAttributes) {
            self.attributes = Some(attributes);
        }

        fn plugin_type(&self) -> &str {
            "exit test"
        }

        fn register_params(&mut self, base: &mut PortDriverBase) -> asyn_rs::error::AsynResult<()> {
            self.ctrl.lock().register_params(base)
        }
    }

    struct Plugin {
        handle: PluginRuntimeHandle,
    }

    impl Plugin {
        /// Running with callbacks on and a queue of three, in `mode`.
        fn new(port: &str, disk: &Arc<Disk>, multi: bool, mode: i32) -> Self {
            let writer = DiskWriter {
                disk: Arc::clone(disk),
                multi,
            };
            let (handle, _) = create_plugin_runtime(
                &asyn_rs::asyn_record::claim_port(port).unwrap(),
                FileProcessor {
                    ctrl: Mutex::new(FilePluginController::new(writer)),
                    attributes: None,
                },
                0,
                3,
                0,
                "",
                Arc::new(WiringRegistry::new()),
                DEFAULT_PLUGIN_THREADS,
            );
            let plugin = Self { handle };
            let params = plugin.handle.ndarray_params;
            for (reason, value) in [
                (params.file_path, "/tmp/"),
                (params.file_name, "f"),
                (params.file_template, "%s%s"),
            ] {
                plugin
                    .handle
                    .port_runtime()
                    .port_handle()
                    .submit_blocking(
                        RequestOp::OctetWrite {
                            data: value.as_bytes().to_vec(),
                        },
                        AsynUser::new(reason),
                    )
                    .unwrap();
            }
            plugin
                .put(plugin.handle.plugin_params.enable_callbacks, 1)
                .unwrap();
            // A capture takes its dimensions from an earlier array.
            assert_eq!(plugin.publish(0), PublishOutcome::Delivered);
            plugin.put(params.file_write_mode, mode).unwrap();
            plugin.put(params.num_capture, 0).unwrap();
            plugin.settle();
            plugin
        }

        /// A stream capture whose first of four frames is stuck in its write,
        /// the other three filling the queue.
        fn stream_stuck_on_its_first_frame(port: &str, disk: &Arc<Disk>) -> Self {
            let plugin = Self::new(port, disk, true, STREAM);
            plugin.put(plugin.handle.ndarray_params.capture, 1).unwrap();
            plugin.settle();
            assert_eq!(plugin.publish(1), PublishOutcome::Delivered);
            disk.wait_for_a_stuck_write();
            for id in 2..=4 {
                assert_eq!(plugin.publish(id), PublishOutcome::Delivered);
            }
            plugin
        }

        fn put(&self, reason: usize, value: i32) -> asyn_rs::error::AsynResult<()> {
            self.handle
                .port_runtime()
                .port_handle()
                .write_int32_blocking(reason, 0, value)
        }

        fn get(&self, reason: usize) -> i32 {
            self.handle
                .port_runtime()
                .port_handle()
                .read_int32_blocking(reason, 0)
                .unwrap()
        }

        fn settle(&self) {
            assert!(self.handle.wait_params_applied(FACT_BUDGET));
        }

        fn publish(&self, id: i32) -> PublishOutcome {
            let mut array = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
            array.unique_id = id;
            let array = DriverPool::standalone(0)
                .alloc_copy(&array)
                .unwrap()
                .share();
            crate::runtime::block_on_for_thread(self.handle.array_sender().publish(array))
        }

        /// Until a full queue refuses an array as closed, not as full.
        fn wait_until_the_input_is_closed(&self) {
            wait_until("a closed input", || {
                self.publish(99) == PublishOutcome::ChannelClosed
            });
        }
    }

    fn wait_until(what: &str, holds: impl Fn() -> bool) {
        let deadline = deadline_from_now(FACT_BUDGET);
        while !holds() {
            assert!(Instant::now() < deadline, "not seen: {what}");
            thread::yield_now();
        }
    }

    /// `end` on a thread of its own, and what tells that it returned.
    fn spawn(end: impl FnOnce() + Send + 'static) -> mpsc::Receiver<()> {
        let (tx, rx) = mpsc::channel();
        thread::spawn(move || {
            end();
            let _ = tx.send(());
        });
        rx
    }

    /// The exit's callbacks run once a process, and end every plugin in it.
    fn in_the_parent() -> bool {
        own_process::rerun_with_env::<&str>(&[])
    }

    #[test]
    fn the_queued_frames_of_a_stream_are_in_its_file_before_the_exit_returns() {
        if in_the_parent() {
            return;
        }
        let disk = Disk::stuck();
        let plugin = Plugin::stream_stuck_on_its_first_frame("END_QUEUE", &disk);
        let ended = spawn(call_at_exits);
        plugin.wait_until_the_input_is_closed();
        assert!(ended.try_recv().is_err(), "a frame is still being written");
        disk.free();
        ended.recv_timeout(FACT_BUDGET).unwrap();
        assert_eq!(disk.done(), ["open", "1", "2", "3", "4", "close"]);
    }

    #[test]
    fn a_file_per_frame_is_written_for_each_queued_frame() {
        if in_the_parent() {
            return;
        }
        let disk = Disk::stuck();
        let plugin = Plugin::new("END_SINGLE", &disk, false, SINGLE);
        plugin
            .put(plugin.handle.ndarray_params.auto_save, 1)
            .unwrap();
        plugin.settle();
        plugin.publish(1);
        disk.wait_for_a_stuck_write();
        for id in 2..=4 {
            plugin.publish(id);
        }
        let ended = spawn(call_at_exits);
        plugin.wait_until_the_input_is_closed();
        disk.free();
        ended.recv_timeout(FACT_BUDGET).unwrap();
        let files: Vec<_> = (1..=4)
            .flat_map(|id| ["open".into(), id.to_string(), "close".into()])
            .collect();
        assert_eq!(disk.done(), files);
    }

    #[test]
    fn a_write_file_under_way_is_finished_before_the_exit_returns() {
        if in_the_parent() {
            return;
        }
        let disk = Disk::stuck();
        let plugin = Arc::new(Plugin::new("END_FLUSH", &disk, true, CAPTURE));
        let params = plugin.handle.ndarray_params;
        plugin.put(params.num_capture, 10).unwrap();
        plugin.put(params.capture, 1).unwrap();
        plugin.settle();
        for id in 1..=3 {
            plugin.publish(id);
        }
        plugin.settle();
        let flushed = spawn({
            let plugin = Arc::clone(&plugin);
            move || plugin.put(params.write_file, 1).unwrap()
        });
        disk.wait_for_a_stuck_write();
        let ended = spawn(|| end_file_plugins(FACT_BUDGET, FACT_BUDGET));
        wait_until("the plugin's end", || {
            plugin.publish(99) == PublishOutcome::ChannelClosed
        });
        assert!(ended.try_recv().is_err(), "the flush is still at work");
        disk.free();
        ended.recv_timeout(FACT_BUDGET).unwrap();
        assert_eq!(disk.done(), ["open", "1", "2", "3", "close"]);
        flushed.recv_timeout(FACT_BUDGET).unwrap();
    }

    #[test]
    fn a_plugin_stuck_in_its_write_does_not_hold_the_exit() {
        if in_the_parent() {
            return;
        }
        let (stuck, sound) = (Disk::stuck(), Arc::<Disk>::default());
        let _stuck = Plugin::stream_stuck_on_its_first_frame("END_STUCK", &stuck);
        let other = Plugin::new("END_SOUND", &sound, true, STREAM);
        other.put(other.handle.ndarray_params.capture, 1).unwrap();
        other.settle();
        other.publish(1);
        other.settle();
        spawn(|| end_file_plugins(Duration::ZERO, Duration::from_millis(100)))
            .recv_timeout(FACT_BUDGET)
            .expect("the exit gave the stuck plugin up");
        sound.wait_until("the other plugin's close", |s| {
            s.done == ["open", "1", "close"]
        });
        assert_eq!(stuck.done(), ["open"]);
    }

    #[test]
    fn the_frames_still_queued_at_the_limit_are_counted_as_dropped() {
        if in_the_parent() {
            return;
        }
        let disk = Disk::stuck();
        let plugin = Plugin::stream_stuck_on_its_first_frame("END_LIMIT", &disk);
        let ended = spawn(|| end_file_plugins(Duration::ZERO, FACT_BUDGET));
        wait_until("three dropped arrays", || {
            plugin.get(plugin.handle.plugin_params.dropped_arrays) == 3
        });
        disk.free();
        ended.recv_timeout(FACT_BUDGET).unwrap();
        assert_eq!(disk.done(), ["open", "1", "close"]);
        assert_eq!(plugin.get(plugin.handle.ndarray_params.num_captured), 1);
        assert_eq!(plugin.get(plugin.handle.ndarray_params.capture), 0);
    }

    #[test]
    fn the_limit_holds_for_the_frames_of_a_queue_just_replaced() {
        if in_the_parent() {
            return;
        }
        let disk = Disk::stuck();
        let plugin = Plugin::stream_stuck_on_its_first_frame("END_RESIZE", &disk);
        plugin
            .put(plugin.handle.plugin_params.queue_size, 8)
            .unwrap();
        let ended = spawn(|| end_file_plugins(Duration::ZERO, FACT_BUDGET));
        wait_until("the end begun", || *BEGUN.borrow());
        disk.stick_from(2);
        wait_until("the backlog dropped behind the second frame", || {
            plugin.get(plugin.handle.plugin_params.dropped_arrays) >= 2
        });
        disk.free();
        ended.recv_timeout(FACT_BUDGET).unwrap();
        let done = disk.done();
        assert!(!done.contains(&"3".to_string()), "{done:?}");
        assert_eq!(done.last().unwrap(), "close");
    }

    #[test]
    fn nothing_is_written_once_the_file_is_closed() {
        if in_the_parent() {
            return;
        }
        let disk = Arc::<Disk>::default();
        let plugin = Plugin::new("END_AFTER", &disk, true, STREAM);
        let params = plugin.handle.ndarray_params;
        plugin.put(params.capture, 1).unwrap();
        plugin.settle();
        plugin.publish(1);
        end_file_plugins(FACT_BUDGET, FACT_BUDGET);
        assert_eq!(disk.done(), ["open", "1", "close"]);

        for reason in [params.capture, params.write_file] {
            assert!(plugin.put(reason, 1).is_err());
            assert_eq!(plugin.get(reason), 0);
        }
        plugin.put(params.capture, 0).unwrap();
        plugin
            .put(plugin.handle.plugin_params.queue_size, 5)
            .unwrap();
        assert_eq!(plugin.publish(2), PublishOutcome::ChannelClosed);
        assert_eq!(disk.done(), ["open", "1", "close"]);
    }
}
