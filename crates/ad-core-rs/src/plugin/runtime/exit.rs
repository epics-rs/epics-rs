//! The end of the plugins, as the IOC ends.
//!
//! C ADCore tells no plugin of the exit (only an `ASYN_DESTRUCTIBLE` port
//! gets one, asynManager.c:2098-2100); its open HDF5 file is saved by
//! libhdf5's own `atexit` hook. Here one exit callback ends the plugins that
//! write files and those that feed them, in the order of the data: an input
//! is closed once no plugin that feeds it is at work any more, so what is
//! queued anywhere above a file is in it. One limit holds for them all.

use std::sync::mpsc::{Sender, channel};
use std::sync::{Arc, LazyLock, Weak};
use std::thread;
use std::time::{Duration, Instant};

use asyn_rs::port_handle::{PortHandle, WeakPortHandle};
use epics_libcom_rs::runtime::exit::{CALL_LIMIT, at_exit};
use epics_libcom_rs::runtime::sync::mpsc::{UnboundedSender, WeakUnboundedSender};
use epics_libcom_rs::runtime::time::{deadline_after, deadline_from_now};
use tokio::sync::watch;

use super::PluginParamMsg;
use crate::plugin::channel::{NDArraySender, WeakNDArraySender};
use crate::plugin::file_base::FILES;
use crate::plugin::wiring::WiringRegistry;

/// How long the plugins may go on with the frames queued before the end.
const DRAIN_LIMIT: Duration = Duration::from_secs(10);
/// How long past [`DRAIN_LIMIT`] the exit waits for a plugin that writes to
/// its file. One that closes it is waited for to its end.
const CLOSE_LIMIT: Duration = Duration::from_secs(20);
/// How long past [`DRAIN_LIMIT`] a plugin that writes no file has to say what
/// it drops, and a plugin whose file has closed to say that it is over.
const DROP_LIMIT: Duration = Duration::from_secs(1);

/// A running plugin. Every handle is weak, so the registry keeps none alive.
struct Plugin {
    port: String,
    handle: WeakPortHandle,
    data_loop: WeakUnboundedSender<PluginParamMsg>,
    input: WeakNDArraySender,
    wiring: Weak<WiringRegistry>,
    writes_files: bool,
}

impl Plugin {
    /// Whether it cannot end before this thread returns: its data loop's or
    /// one of its callback threads, told by their names, or one in a request
    /// of its port that closes its file.
    fn waits_for_this_thread(&self) -> bool {
        let port = &*self.port;
        self.handle.waits_for_this_thread() && FILES.on_this_thread()
            || thread::current().name().is_some_and(|name| {
                name.strip_prefix("plugin-data-") == Some(port)
                    || (name.strip_prefix(port)).is_some_and(|rest| rest.starts_with("_Plugin_"))
            })
    }
}

/// How far the exit has come with a plugin.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Stage {
    /// Its input is open.
    Waiting,
    /// Its input is closed, and it works on what it has.
    Ending,
    Over,
}

/// One plugin input and what feeds it; `None` is a driver, which the exit
/// does not wait for.
struct Feed {
    source: Option<usize>,
    plugin: usize,
}

/// Tells the exit, when dropped, that a plugin is over.
#[derive(Debug)]
pub(super) struct Ended {
    plugin: usize,
    exit: Sender<usize>,
}

impl Drop for Ended {
    fn drop(&mut self) {
        let _ = self.exit.send(self.plugin);
    }
}

static PLUGINS: parking_lot::Mutex<Vec<Plugin>> = parking_lot::Mutex::new(Vec::new());

static BEGUN: LazyLock<watch::Sender<bool>> = LazyLock::new(|| watch::Sender::new(false));

/// Resolves once the exit has begun to end the plugins, for a wait of the
/// data loop that does not read the `End` sent to it.
pub(super) async fn begun() {
    let _ = BEGUN.subscribe().wait_for(|begun| *begun).await;
}

/// Have the exit end the plugin `input` belongs to, if it writes files or
/// feeds one that does.
///
/// Every plugin registers the callback, and the first one run ends them all:
/// exit callbacks run last first, so that is before any plugin's port stops.
pub(super) fn register(
    handle: &PortHandle,
    data_loop: &UnboundedSender<PluginParamMsg>,
    input: &NDArraySender,
    wiring: &Arc<WiringRegistry>,
    writes_files: bool,
) {
    {
        let mut plugins = PLUGINS.lock();
        plugins.retain(|p| p.data_loop.strong_count() > 0);
        plugins.push(Plugin {
            port: input.port_name().to_string(),
            handle: handle.downgrade(),
            data_loop: data_loop.downgrade(),
            input: input.downgrade(),
            wiring: Arc::downgrade(wiring),
            writes_files,
        });
    }
    at_exit("NDPluginDriver plugins", || {
        end_plugins(DRAIN_LIMIT, CLOSE_LIMIT)
    });
}

fn end_plugins(drain: Duration, close: Duration) {
    BEGUN.send_replace(true);
    let begun = Instant::now();
    let drain_until = deadline_from_now(drain);
    let say_until = deadline_from_now(drain + DROP_LIMIT);
    let mut close_until = deadline_from_now(drain + close);
    let mut say_at = drain_until;
    let plugins = std::mem::take(&mut *PLUGINS.lock());
    let plugins = that_reach_a_file(plugins);
    let mut stages = vec![Stage::Waiting; plugins.len()];
    // One that calls the exit itself is left as it is.
    let calls = plugins.iter().position(Plugin::waits_for_this_thread);
    if let Some(calls) = calls {
        stages[calls] = Stage::Over;
    }
    let (exit, over) = channel();
    let end = |plugin: usize, stages: &mut [Stage]| {
        stages[plugin] = Stage::Ending;
        let ended = Ended {
            plugin,
            exit: exit.clone(),
        };
        if let Some(data_loop) = plugins[plugin].data_loop.upgrade() {
            let _ = data_loop.send(PluginParamMsg::End { drain_until, ended });
        }
    };
    loop {
        while let Some(next) = next_to_end(&stages, &feeds(&plugins)) {
            end(next, &mut stages);
        }
        if Instant::now() >= drain_until {
            for plugin in 0..plugins.len() {
                if stages[plugin] == Stage::Waiting {
                    end(plugin, &mut stages);
                }
            }
        }
        let waiting = stages.contains(&Stage::Waiting);
        let at_work: Vec<_> = (plugins.iter().zip(&stages))
            .filter(|&(_, &stage)| stage != Stage::Over)
            .map(|(plugin, _)| plugin)
            .collect();
        if at_work.is_empty() {
            break;
        }
        let writes_files = at_work.iter().any(|plugin| plugin.writes_files);
        let now = Instant::now();
        if FILES.under_way() {
            close_until = close_until.max(deadline_after(now, 2 * DROP_LIMIT));
        }
        let last = if writes_files { close_until } else { say_until };
        if now >= say_at {
            say_at = deadline_after(now, CALL_LIMIT);
            if !FILES.say() {
                let ports: Vec<_> = at_work.iter().map(|plugin| &*plugin.port).collect();
                epics_libcom_rs::stderr_println!(
                    "exit: waiting for {}, {} s at most",
                    ports.join(", "),
                    last.saturating_duration_since(now)
                        .as_millis()
                        .div_ceil(1000)
                );
            }
        }
        let until = if waiting { drain_until } else { last };
        let look = until.min(deadline_after(now, DROP_LIMIT));
        match over.recv_timeout(look.saturating_duration_since(now)) {
            Ok(plugin) => stages[plugin] = Stage::Over,
            Err(_) if waiting || Instant::now() < until => {}
            Err(_) => break,
        }
    }
    let after = begun.elapsed().as_secs();
    for (nr, (plugin, stage)) in plugins.iter().zip(stages).enumerate() {
        if stage == Stage::Over && calls != Some(nr) {
            continue;
        }
        let (work, loss) = if plugin.writes_files {
            ("its file", "the file may be incomplete")
        } else {
            ("an array", "it is dropped")
        };
        let queued = match plugin.input.queued() {
            0 => String::new(),
            n => format!(", and so are {n} arrays still queued"),
        };
        epics_libcom_rs::stderr_println!(
            "{}: still at work on {work} {after} s after the IOC began to end, {loss}{queued}",
            plugin.port
        );
    }
}

/// `plugins` without those no file waits for.
fn that_reach_a_file(plugins: Vec<Plugin>) -> Vec<Plugin> {
    let feeds = feeds(&plugins);
    let stages = vec![Stage::Waiting; plugins.len()];
    let mut reach: Vec<_> = plugins.iter().map(|p| p.writes_files).collect();
    for file in (0..plugins.len()).filter(|&p| plugins[p].writes_files) {
        for (reach, above) in reach.iter_mut().zip(above(file, &stages, &feeds)) {
            *reach |= above;
        }
    }
    let mut reach = reach.into_iter();
    plugins
        .into_iter()
        .filter(|_| reach.next().unwrap_or(false))
        .collect()
}

/// Every input of `plugins` that takes arrays, as they are wired now.
fn feeds(plugins: &[Plugin]) -> Vec<Feed> {
    let index = |port: &str| plugins.iter().position(|p| p.port == port);
    let mut wirings: Vec<&Weak<WiringRegistry>> = Vec::new();
    for plugin in plugins {
        if !wirings.iter().any(|w| w.ptr_eq(&plugin.wiring)) {
            wirings.push(&plugin.wiring);
        }
    }
    wirings
        .into_iter()
        .filter_map(Weak::upgrade)
        .flat_map(|wiring| wiring.feeds())
        .filter_map(|(source, plugin)| {
            Some(Feed {
                source: index(&source),
                plugin: index(&plugin)?,
            })
        })
        .collect()
}

/// The plugin whose input can be closed next: one that only plugins it feeds
/// itself still feed, so outside a ring one that none feeds. A ring is
/// entered where a driver or a plugin that is over feeds it, as that is where
/// the frames not seen yet come in.
fn next_to_end(stages: &[Stage], feeds: &[Feed]) -> Option<usize> {
    let above: Vec<_> = (0..stages.len())
        .map(|plugin| above(plugin, stages, feeds))
        .collect();
    let entry = |plugin| {
        feeds.iter().any(|feed| {
            feed.plugin == plugin && feed.source.is_none_or(|s| stages[s] == Stage::Over)
        })
    };
    (0..stages.len())
        .filter(|&p| stages[p] == Stage::Waiting)
        .filter(|&p| (0..stages.len()).all(|source| !above[p][source] || above[source][p]))
        .min_by_key(|&p| !entry(p))
}

/// Which plugins can still give `plugin` an array, straight or through
/// others.
fn above(plugin: usize, stages: &[Stage], feeds: &[Feed]) -> Vec<bool> {
    let mut above = vec![false; stages.len()];
    let mut open = vec![plugin];
    while let Some(plugin) = open.pop() {
        if stages[plugin] != Stage::Waiting {
            continue;
        }
        for source in feeds
            .iter()
            .filter(|feed| feed.plugin == plugin)
            .filter_map(|feed| feed.source)
        {
            if stages[source] != Stage::Over && !above[source] {
                above[source] = true;
                open.push(source);
            }
        }
    }
    above
}

#[cfg(test)]
mod tests {
    use std::path::Path;
    use std::sync::{Arc, mpsc};

    use asyn_rs::interfaces::InterfaceMask;
    use asyn_rs::port::{PortDriverBase, PortFlags};
    use asyn_rs::request::RequestOp;
    use asyn_rs::user::AsynUser;
    use epics_libcom_rs::runtime::exit::{call_at_exits, exit};
    use fact_budget::FACT_BUDGET;
    use parking_lot::{Condvar, Mutex, MutexGuard};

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

    /// The open of a file, before every frame.
    const OPEN: i32 = -1;

    #[derive(Default)]
    struct DiskState {
        done: Vec<String>,
        /// The write of a frame of this id or a later one waits.
        stuck_from: Option<i32>,
        waiting: bool,
        /// A close ends the process with status 3.
        close_exits: bool,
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

        /// Waits while the frame `id` is stuck.
        fn pass(&self, id: i32) -> MutexGuard<'_, DiskState> {
            let mut state = self.state.lock();
            state.waiting = true;
            self.changed.notify_all();
            while state.stuck_from.is_some_and(|from| id >= from) {
                self.changed.wait(&mut state);
            }
            state.waiting = false;
            state
        }
    }

    struct DiskWriter {
        disk: Arc<Disk>,
        multi: bool,
    }

    impl NDFileWriter for DiskWriter {
        fn open_file(&mut self, _: &Path, _: NDFileOpenMode, _: &NDArray) -> ADResult<()> {
            self.disk.pass(OPEN).done.push("open".to_string());
            Ok(())
        }

        fn write_file(&mut self, array: &Arc<NDArray>) -> ADResult<()> {
            let mut state = self.disk.pass(array.unique_id);
            state.done.push(array.unique_id.to_string());
            Ok(())
        }

        fn read_file(&mut self, _: &NDArrayPool) -> ADResult<NDArray> {
            Err(ADError::UnsupportedConversion("not a reader".into()))
        }

        fn close_file(&mut self) -> ADResult<()> {
            if self.disk.state.lock().close_exits {
                exit(3);
            }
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

    /// A [`Relay`] panics on the frame of this id.
    const FATAL: i32 = 66;

    /// Hands each frame on once `disk` lets it pass.
    struct Relay<const ON_THE_DATA_LOOP: bool> {
        disk: Arc<Disk>,
    }

    impl<const ON_THE_DATA_LOOP: bool> NDPluginProcess for Relay<ON_THE_DATA_LOOP> {
        const ASYN_FLAGS: PortFlags = ASYN_CANBLOCK;
        const INTERFACE_MASK: InterfaceMask = InterfaceMask::GENERIC_POINTER;
        const INTERRUPT_MASK: InterfaceMask = Self::INTERFACE_MASK;
        const HOLDS_PORT_LOCK: bool = ON_THE_DATA_LOOP;

        fn process_array(&self, array: &Arc<NDArray>, _pool: &NDArrayPool) -> ProcessResult {
            assert_ne!(array.unique_id, FATAL);
            drop(self.disk.pass(array.unique_id));
            ProcessResult::forward(array, vec![])
        }

        fn plugin_type(&self) -> &str {
            "exit test relay"
        }
    }

    struct Plugin {
        handle: PluginRuntimeHandle,
    }

    impl Plugin {
        /// Running with callbacks on and a queue of three, fed by `source`.
        fn relay<const ON_THE_DATA_LOOP: bool>(
            port: &str,
            disk: &Arc<Disk>,
            source: &str,
            wiring: &Arc<WiringRegistry>,
        ) -> Self {
            let (handle, _) = create_plugin_runtime(
                &asyn_rs::asyn_record::claim_port(port).unwrap(),
                Relay::<ON_THE_DATA_LOOP> {
                    disk: Arc::clone(disk),
                },
                0,
                3,
                0,
                source,
                Arc::clone(wiring),
                DEFAULT_PLUGIN_THREADS.with_max_threads(2),
            );
            handle.connect_to_array_port(wiring).unwrap();
            let plugin = Self { handle };
            plugin
                .put(plugin.handle.plugin_params.enable_callbacks, 1)
                .unwrap();
            plugin.settle();
            plugin
        }

        /// A stream capture fed by `source`, with room for every frame here.
        fn stream_behind(
            source: &str,
            port: &str,
            disk: &Arc<Disk>,
            wiring: &WiringRegistry,
        ) -> Self {
            let plugin = Self::new(port, disk, true, STREAM).with_room();
            plugin.put(plugin.handle.ndarray_params.capture, 1).unwrap();
            plugin.settle();
            wiring
                .subscribe(plugin.handle.array_sender(), source, 0)
                .unwrap();
            plugin
        }

        fn with_room(self) -> Self {
            self.put(self.handle.plugin_params.queue_size, 16).unwrap();
            self.settle();
            self
        }

        /// The first of four frames held by `disk`, the others filling the
        /// queue.
        fn stick_on_the_first_frame(&self, disk: &Disk) {
            assert_eq!(self.publish(1), PublishOutcome::Delivered);
            disk.wait_for_a_stuck_write();
            for id in 2..=4 {
                assert_eq!(self.publish(id), PublishOutcome::Delivered);
            }
        }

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
            let dir = std::env::temp_dir();
            for (reason, value) in [
                (params.file_path, dir.to_str().unwrap()),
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
            plugin.stick_on_the_first_frame(disk);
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

        /// Hand frames on in their order from here on, however long one waits.
        fn sort(&self) {
            let params = self.handle.plugin_params;
            self.handle
                .port_runtime()
                .port_handle()
                .write_float64_blocking(params.sort_time, 0, NEVER.as_secs_f64())
                .unwrap();
            self.put(params.sort_size, 10).unwrap();
            self.put(params.sort_mode, 1).unwrap();
            self.settle();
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
        let ended = spawn(|| end_plugins(FACT_BUDGET, FACT_BUDGET));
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
    fn a_capture_still_at_its_open_is_ended_before_the_exit_returns() {
        if in_the_parent() {
            return;
        }
        let disk = Arc::<Disk>::default();
        let plugin = Arc::new(Plugin::new("END_OPEN", &disk, true, STREAM));
        let capture = plugin.handle.ndarray_params.capture;
        disk.stick_from(OPEN);
        let started = spawn({
            let plugin = Arc::clone(&plugin);
            move || plugin.put(capture, 1).unwrap()
        });
        disk.wait_for_a_stuck_write();
        let ended = spawn(|| end_plugins(FACT_BUDGET, FACT_BUDGET));
        plugin.wait_until_the_input_is_closed();
        assert!(ended.try_recv().is_err(), "the file is still being opened");
        disk.free();
        ended.recv_timeout(FACT_BUDGET).unwrap();
        started.recv_timeout(FACT_BUDGET).unwrap();
        let mut done = disk.done();
        done.retain(|step| step != "99");
        assert_eq!(done, ["open", "close"]);
        assert_eq!(plugin.get(capture), 0);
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
        spawn(|| end_plugins(Duration::ZERO, Duration::from_millis(100)))
            .recv_timeout(FACT_BUDGET)
            .expect("the exit gave the stuck plugin up");
        sound.wait_until("the other plugin's close", |s| {
            s.done == ["open", "1", "close"]
        });
        assert_eq!(stuck.done(), ["open"]);
    }

    /// `close` ends the process from the plugin's own close: it is named and
    /// not waited for, and the file of another plugin takes its frames.
    fn ends_the_process_from_its_close(port: &str, mode: i32, close: fn(&Plugin)) {
        if !own_process::is_child() {
            let begun = Instant::now();
            let output = own_process::Child::of_this_test().output();
            let [stdout, stderr] =
                [output.stdout, output.stderr].map(|out| String::from_utf8(out).unwrap());
            assert_eq!(output.status.code(), Some(3), "{stderr}");
            assert!(
                stderr.contains(&format!("{port}: still at work on its file 0 s after")),
                "{stderr}"
            );
            let frames = ["open", "1", "2", "3", "4", "close"];
            assert!(stdout.contains(&format!("{frames:?}")), "{stdout}{stderr}");
            assert!(begun.elapsed() < DRAIN_LIMIT, "{stderr}");
            return;
        }
        let (disk, other) = (Arc::<Disk>::default(), Disk::stuck());
        let written = Arc::clone(&other);
        at_exit("the other file", move || println!("{:?}", written.done()));
        let queued = Arc::clone(&other);
        let _other = Plugin::stream_stuck_on_its_first_frame("END_OTHER", &other);
        let plugin = Plugin::new(port, &disk, mode == STREAM, mode);
        disk.state.lock().close_exits = true;
        at_exit("frees the other file", move || queued.free());
        close(&plugin);
        loop {
            thread::park();
        }
    }

    #[test]
    fn a_close_on_the_data_loop_may_end_the_process() {
        ends_the_process_from_its_close("END_LOOP", SINGLE, |plugin| {
            let auto_save = plugin.handle.ndarray_params.auto_save;
            plugin.put(auto_save, 1).unwrap();
            plugin.settle();
            plugin.publish(1);
        });
    }

    #[test]
    fn a_close_in_a_put_may_end_the_process() {
        ends_the_process_from_its_close("END_PORT", STREAM, |plugin| {
            let capture = plugin.handle.ndarray_params.capture;
            plugin.put(capture, 1).unwrap();
            plugin.settle();
            plugin.publish(1);
            plugin.settle();
            let _ = plugin.put(capture, 0);
        });
    }

    #[test]
    fn the_frames_still_queued_at_the_limit_are_counted_as_dropped() {
        if in_the_parent() {
            return;
        }
        let disk = Disk::stuck();
        let plugin = Plugin::stream_stuck_on_its_first_frame("END_LIMIT", &disk);
        let ended = spawn(|| end_plugins(Duration::ZERO, FACT_BUDGET));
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
    fn a_file_has_longer_to_close_than_the_rest_to_end() {
        if let Some(stderr) = stderr_of_this_test() {
            assert!(!stderr.contains("still at work"), "{stderr}");
            return;
        }
        let disk = Disk::stuck();
        let _plugin = Plugin::stream_stuck_on_its_first_frame("END_LATE", &disk);
        let begun = Instant::now();
        let ended = spawn(|| end_plugins(Duration::ZERO, FACT_BUDGET));
        wait_until("the end of the others' time", || {
            begun.elapsed() > 2 * DROP_LIMIT
        });
        disk.free();
        ended.recv_timeout(FACT_BUDGET).unwrap();
        assert_eq!(disk.done(), ["open", "1", "close"]);
    }

    #[test]
    fn the_limit_holds_for_the_frames_of_a_queue_just_replaced() {
        if in_the_parent() {
            return;
        }
        let disk = Disk::stuck();
        let plugin = Plugin::stream_stuck_on_its_first_frame("END_RESIZE", &disk);
        // Answered once the frames of the old queue are done.
        let queue_size = plugin.handle.plugin_params.queue_size;
        let port = plugin.handle.port_runtime().port_handle().clone();
        let resized = spawn(move || port.write_int32_blocking(queue_size, 0, 8).unwrap());
        wait_until("the new queue", || {
            plugin.handle.array_sender().max_capacity() == 8
        });
        assert!(
            resized.try_recv().is_err(),
            "a frame is still being written"
        );
        let ended = spawn(|| end_plugins(Duration::ZERO, FACT_BUDGET));
        wait_until("the end begun", || *BEGUN.borrow());
        disk.stick_from(2);
        wait_until("the backlog dropped behind the second frame", || {
            plugin.get(plugin.handle.plugin_params.dropped_arrays) >= 2
        });
        disk.free();
        ended.recv_timeout(FACT_BUDGET).unwrap();
        resized.recv_timeout(FACT_BUDGET).unwrap();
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
        end_plugins(FACT_BUDGET, FACT_BUDGET);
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

    /// Longer than a test may take: a wait that lasts this long fails it.
    const NEVER: Duration = Duration::from_secs(3600);

    /// What this test printed to stderr as a process of its own; `None` in
    /// that process, which goes on with the test.
    fn stderr_of_this_test() -> Option<String> {
        if own_process::is_child() {
            return None;
        }
        let output = own_process::Child::of_this_test().output();
        let stderr = String::from_utf8_lossy(&output.stderr).into_owned();
        assert!(output.status.success(), "{stderr}");
        Some(stderr)
    }

    #[test]
    fn the_frames_queued_above_a_file_are_in_it() {
        if in_the_parent() {
            return;
        }
        let (slow, disk) = (Disk::stuck(), Arc::<Disk>::default());
        let wiring = Arc::new(WiringRegistry::new());
        let first = Plugin::relay::<false>("CHAIN_A", &slow, "", &wiring);
        let _second = Plugin::relay::<false>("CHAIN_B", &disk, "CHAIN_A", &wiring).with_room();
        let _file = Plugin::stream_behind("CHAIN_B", "CHAIN_FILE", &disk, &wiring);
        first.stick_on_the_first_frame(&slow);

        let ended = spawn(call_at_exits);
        first.wait_until_the_input_is_closed();
        slow.free();
        ended.recv_timeout(FACT_BUDGET).unwrap();
        assert_eq!(disk.done(), ["open", "1", "2", "3", "4", "close"]);
    }

    #[test]
    fn a_ring_ends_where_the_driver_feeds_it() {
        if let Some(stderr) = stderr_of_this_test() {
            assert!(
                stderr.contains("RING_B: 4 arrays given to plugins that had ended are dropped"),
                "{stderr}"
            );
            return;
        }
        let (slow, disk) = (Disk::stuck(), Arc::<Disk>::default());
        let wiring = Arc::new(WiringRegistry::new());
        wiring.register_output("RING_DRIVER", Arc::new(Mutex::new(NDArrayOutput::new())));
        // Created before the plugin the driver feeds, so that the order of
        // creation is not what decides.
        let back = Plugin::relay::<false>("RING_B", &disk, "", &wiring).with_room();
        let entry = Plugin::relay::<false>("RING_A", &slow, "RING_DRIVER", &wiring);
        wiring
            .subscribe(back.handle.array_sender(), "RING_A", 0)
            .unwrap();
        wiring
            .subscribe(entry.handle.array_sender(), "RING_B", 0)
            .unwrap();
        let _file = Plugin::stream_behind("RING_B", "RING_FILE", &disk, &wiring);
        entry.stick_on_the_first_frame(&slow);

        let ended = spawn(|| end_plugins(NEVER, NEVER));
        entry.wait_until_the_input_is_closed();
        slow.free();
        ended.recv_timeout(FACT_BUDGET).unwrap();
        assert_eq!(disk.done(), ["open", "1", "2", "3", "4", "close"]);
    }

    #[test]
    fn a_hung_callback_thread_does_not_hold_the_exit() {
        if let Some(stderr) = stderr_of_this_test() {
            assert!(
                stderr.contains("HUNG_A: 4 arrays still in the plugin as the IOC ends are dropped"),
                "{stderr}"
            );
            return;
        }
        let (hung, disk) = (Disk::stuck(), Arc::<Disk>::default());
        let wiring = Arc::new(WiringRegistry::new());
        let relay = Plugin::relay::<false>("HUNG_A", &hung, "", &wiring);
        let file = Plugin::stream_behind("HUNG_A", "HUNG_FILE", &disk, &wiring);
        file.publish(10);
        file.settle();
        relay.stick_on_the_first_frame(&hung);
        spawn(|| end_plugins(Duration::ZERO, NEVER))
            .recv_timeout(FACT_BUDGET)
            .expect("the exit gave the hung plugin up at the limit");
        assert_eq!(disk.done(), ["open", "10", "close"]);
        assert_eq!(relay.get(relay.handle.plugin_params.dropped_arrays), 4);
    }

    #[test]
    fn a_hung_data_thread_does_not_hold_the_exit() {
        if let Some(stderr) = stderr_of_this_test() {
            assert!(
                stderr.contains("LOOP_A: still at work on an array")
                    && stderr.contains("it is dropped, and so are 3 arrays still queued"),
                "{stderr}"
            );
            return;
        }
        let (hung, disk) = (Disk::stuck(), Arc::<Disk>::default());
        let wiring = Arc::new(WiringRegistry::new());
        let relay = Plugin::relay::<true>("LOOP_A", &hung, "", &wiring);
        let file = Plugin::stream_behind("LOOP_A", "LOOP_FILE", &disk, &wiring);
        file.publish(10);
        file.settle();
        relay.stick_on_the_first_frame(&hung);
        spawn(|| end_plugins(Duration::ZERO, NEVER))
            .recv_timeout(FACT_BUDGET)
            .expect("the exit gave the hung plugin up with the file closed");
        assert_eq!(disk.done(), ["open", "10", "close"]);
    }

    #[test]
    fn a_frame_lost_to_a_panic_does_not_hold_the_exit() {
        if in_the_parent() {
            return;
        }
        let disk = Arc::<Disk>::default();
        let wiring = Arc::new(WiringRegistry::new());
        let relay = Plugin::relay::<false>("LOST_A", &disk, "", &wiring);
        let _file = Plugin::stream_behind("LOST_A", "LOST_FILE", &disk, &wiring);
        relay
            .put(relay.handle.plugin_params.num_threads, 2)
            .unwrap();
        relay.settle();
        relay.publish(FATAL);
        relay.settle();
        relay.publish(1);
        spawn(|| end_plugins(NEVER, NEVER))
            .recv_timeout(FACT_BUDGET)
            .expect("the exit does not wait for the lost frame");
        assert_eq!(disk.done(), ["open", "1", "close"]);
    }

    /// A file plugin that holds the frame 3 for its order, in front of a
    /// blocking plugin that hangs on it.
    fn sorting_file_before_a_hung_plugin(port: &str, disk: &Arc<Disk>, hung: &Arc<Disk>) -> Plugin {
        hung.stick_from(3);
        let file = Plugin::new(port, disk, true, STREAM);
        let wiring = Arc::new(WiringRegistry::new());
        wiring.register_output(port, Arc::clone(file.handle.array_output()));
        let next = Plugin::relay::<true>(&format!("{port}_NEXT"), hung, port, &wiring);
        next.put(next.handle.plugin_params.blocking_callbacks, 1)
            .unwrap();
        next.settle();
        file.put(file.handle.ndarray_params.array_callbacks, 1)
            .unwrap();
        file.put(file.handle.ndarray_params.capture, 1).unwrap();
        file.settle();
        file.publish(1);
        file.settle();
        file.sort();
        file.publish(3);
        file.settle();
        file
    }

    #[test]
    fn a_file_is_closed_before_its_held_frames_are_handed_on() {
        if in_the_parent() {
            return;
        }
        let (disk, hung) = (Arc::<Disk>::default(), Arc::<Disk>::default());
        let _file = sorting_file_before_a_hung_plugin("HELD_FILE", &disk, &hung);
        spawn(|| end_plugins(NEVER, NEVER));
        hung.wait_for_a_stuck_write();
        assert_eq!(disk.done(), ["open", "1", "3", "close"]);
    }

    #[test]
    fn a_hung_plugin_takes_no_held_frame_past_the_limit() {
        if let Some(stderr) = stderr_of_this_test() {
            assert!(
                stderr.contains(
                    "CUT_FILE: 1 arrays held for their order as the IOC ends are dropped, \
                     CUT_FILE_NEXT had no room for them"
                ),
                "{stderr}"
            );
            return;
        }
        let (disk, hung) = (Arc::<Disk>::default(), Arc::<Disk>::default());
        let _file = sorting_file_before_a_hung_plugin("CUT_FILE", &disk, &hung);
        spawn(|| end_plugins(Duration::from_millis(100), NEVER))
            .recv_timeout(FACT_BUDGET)
            .expect("the exit gave the held frame up");
        assert_eq!(disk.done(), ["open", "1", "3", "close"]);
    }

    #[test]
    fn the_frames_held_for_their_order_are_handed_on_at_the_end() {
        if in_the_parent() {
            return;
        }
        let disk = Arc::<Disk>::default();
        let wiring = Arc::new(WiringRegistry::new());
        let relay = Plugin::relay::<false>("SORT_A", &disk, "", &wiring);
        let _file = Plugin::stream_behind("SORT_A", "SORT_FILE", &disk, &wiring);
        relay.publish(1);
        relay.settle();
        relay.sort();
        relay.publish(3);
        relay.settle();
        disk.wait_until("the frame in order", |s| s.done == ["open", "1"]);
        end_plugins(NEVER, NEVER);
        assert_eq!(disk.done(), ["open", "1", "3", "close"]);
    }

    #[test]
    fn the_held_frames_wait_for_room_and_not_for_a_hung_plugin() {
        if let Some(stderr) = stderr_of_this_test() {
            assert!(
                stderr.contains(
                    "ROOM_A: 7 arrays held for their order as the IOC ends are dropped, \
                     ROOM_HUNG had no room for them"
                ) && !stderr.contains("ROOM_FILE had no room"),
                "{stderr}"
            );
            return;
        }
        let (disk, hung) = (Arc::<Disk>::default(), Disk::stuck());
        let wiring = Arc::new(WiringRegistry::new());
        let relay = Plugin::relay::<false>("ROOM_A", &Arc::default(), "", &wiring);
        let stuck = Plugin::relay::<false>("ROOM_HUNG", &hung, "ROOM_A", &wiring);
        let file = Plugin::stream_behind("ROOM_A", "ROOM_FILE", &disk, &wiring);
        for plugin in [&stuck, &file] {
            plugin
                .put(plugin.handle.plugin_params.queue_size, 1)
                .unwrap();
            plugin.settle();
        }
        relay.publish(1);
        hung.wait_for_a_stuck_write();
        disk.wait_until("the frame in order", |s| s.done == ["open", "1"]);
        relay.sort();
        disk.stick_from(3);
        for id in 3..11 {
            relay.publish(id);
            relay.settle();
        }
        let ended = spawn(|| end_plugins(Duration::from_secs(1), NEVER));
        disk.wait_for_a_stuck_write();
        disk.free();
        ended.recv_timeout(FACT_BUDGET).unwrap();
        assert_eq!(
            disk.done(),
            [
                "open", "1", "3", "4", "5", "6", "7", "8", "9", "10", "close"
            ]
        );
    }

    #[test]
    fn a_plugin_no_file_waits_for_is_left_alone() {
        if in_the_parent() {
            return;
        }
        let (hung, disk) = (Disk::stuck(), Arc::<Disk>::default());
        let wiring = Arc::new(WiringRegistry::new());
        let relay = Plugin::relay::<false>("ALONE_A", &hung, "", &wiring);
        let file = Plugin::stream_behind("ALONE_A", "ALONE_FILE", &disk, &wiring);
        file.put(file.handle.plugin_params.enable_callbacks, 0)
            .unwrap();
        file.settle();
        relay.stick_on_the_first_frame(&hung);
        spawn(|| end_plugins(NEVER, NEVER))
            .recv_timeout(FACT_BUDGET)
            .expect("no file waits for the hung plugin");
        assert_eq!(relay.publish(5), PublishOutcome::DroppedQueueFull);
    }

    /// On random wirings, rings among them: every plugin is ended, none
    /// while one that can still give it an array is at work unless that waits
    /// for it in turn, and a ring first where frames come into it.
    #[test]
    fn plugins_end_in_the_order_of_the_data() {
        let mut seed = 1u32;
        let mut random = |below: usize| {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 16) as usize % below
        };
        for _ in 0..2000 {
            let plugins = 1 + random(7);
            let feeds: Vec<Feed> = (0..random(12))
                .map(|_| Feed {
                    source: (random(5) > 0).then(|| random(plugins)),
                    plugin: random(plugins),
                })
                .collect();
            let mut stages = vec![Stage::Waiting; plugins];
            while stages.iter().any(|&stage| stage != Stage::Over) {
                while let Some(next) = next_to_end(&stages, &feeds) {
                    assert_eq!(stages[next], Stage::Waiting);
                    let gives = who_can_give_to_whom(&stages, &feeds);
                    let comes_in = |to: usize| {
                        feeds.iter().any(|f| {
                            f.plugin == to && f.source.is_none_or(|s| stages[s] == Stage::Over)
                        })
                    };
                    for source in (0..plugins).filter(|&p| gives[p][next]) {
                        assert!(gives[next][source], "{source} feeds {next}: {stages:?}");
                        assert!(comes_in(next) || !comes_in(source));
                    }
                    stages[next] = Stage::Ending;
                }
                let ending: Vec<_> = (0..plugins)
                    .filter(|&p| stages[p] == Stage::Ending)
                    .collect();
                assert!(!ending.is_empty(), "{stages:?} wait for nothing");
                stages[ending[random(ending.len())]] = Stage::Over;
            }
        }
    }

    /// `[from][to]`, straight or through others.
    fn who_can_give_to_whom(stages: &[Stage], feeds: &[Feed]) -> Vec<Vec<bool>> {
        let plugins = stages.len();
        let mut gives = vec![vec![false; plugins]; plugins];
        for feed in feeds {
            if let Some(source) = feed.source
                && stages[source] != Stage::Over
                && stages[feed.plugin] == Stage::Waiting
            {
                gives[source][feed.plugin] = true;
            }
        }
        for via in 0..plugins {
            for from in 0..plugins {
                for to in 0..plugins {
                    gives[from][to] |= gives[from][via] && gives[via][to];
                }
            }
        }
        gives
    }
}
