use std::borrow::Borrow;
use std::marker::PhantomData;
use std::sync::Arc;

use parking_lot::{Condvar, Mutex, MutexGuard};

use crate::attributes::NDAttributeList;
use crate::error::{ADError, ADResult};
use crate::ndarray::{NDArray, NDDataType, NDDimension};
use crate::ndarray_pool::DriverPool;

use super::file_base::{
    FileIo, FlushStep, FrameFrom, FrameStatus, Leave, NDFileMode, NDFileWriter, NDPluginFileBase,
    StreamClose, WriteEnd, attr_file_number, read_file_base,
};
use super::runtime::{
    AttributeView, OffPort, ParamPost, ParamUpdate, PluginPool, ProcessResult, SettledWrite,
    WriteOutcome, WriteVerdict,
};
use asyn_rs::request::AsOf;
use asyn_rs::trace::TraceMask;

/// Param indices for file plugin control (looked up once at registration time).
#[derive(Default, Clone, Copy)]
pub struct FileParamIndices {
    pub file_path: Option<usize>,
    pub file_name: Option<usize>,
    pub file_number: Option<usize>,
    pub file_template: Option<usize>,
    pub auto_increment: Option<usize>,
    pub write_file: Option<usize>,
    pub read_file: Option<usize>,
    pub write_mode: Option<usize>,
    pub num_capture: Option<usize>,
    pub capture: Option<usize>,
    pub auto_save: Option<usize>,
    pub file_path_exists: Option<usize>,
    pub write_status: Option<usize>,
    pub write_message: Option<usize>,
    pub full_file_name: Option<usize>,
    pub file_temp_suffix: Option<usize>,
    pub num_captured: Option<usize>,
    pub lazy_open: Option<usize>,
    pub delete_driver_file: Option<usize>,
    pub free_capture: Option<usize>,
    pub array_counter: Option<usize>,
    pub execution_time: Option<usize>,
}

/// Generic file plugin controller that wraps any NDFileWriter with the full
/// C ADCore NDPluginFile control-plane logic: auto_save, capture, stream,
/// temp_suffix rename, param updates, error reporting.
///
/// Each file format plugin (TIFF, HDF5, JPEG) creates one of these and
/// delegates `process_array`, `register_params`, and `on_param_change` to it.
///
/// # Capture state invariant (B8)
///
/// MUST: `capture_active`, `file_base.capture_buffer` / `file_base.is_open`,
/// `file_base.num_captured` and the `CAPTURE` PV are only mutated together,
/// and only through `start_capture()` and `end_capture_state()`, which
/// `stop_capture()` and `abort_capture()` end through.
/// No other method may
/// flip `capture_active` directly. This makes capture start/stop a single
/// owned transition so a mode switch or buffer-full event cannot leave the
/// state inconsistent (e.g. a stream open while `capture_active` is false).
///
/// MUST: a start runs its file I/O with the port lock let go, so it leaves
/// its capture's id in `starting`, which every end clears, and the capture
/// runs only if the id is still there.
///
/// MUST NOT: once an end of the capture has begun, a frame opens a file or
/// writes into the one being closed; nor, once a new capture has started,
/// changes it. The end clears `capture_active` in the
/// section that claims the close, a frame enters I/O only from a section that
/// found it set, and `PortIo` keeps I/O in section order. Each start makes a
/// new capture id, and a frame back from I/O counts, ends, aborts or reopens
/// only under the id it came in with.
///
/// MUST: a param reads what the latest section of the port lock set it to,
/// as in C, which sets it there. A frame's sets reach the port after the
/// lock is let go, so each carries the date of the section that made it
/// (`push_as_of`), what a port write set is recorded, each set with its
/// section, and the port drops a frame's set older than that. A write beside
/// the port queues a section's sets before it lets the lock go
/// (`ParamPost::set`), and the port records them as it stores them, so that
/// each value reaches the clients (`ParamPost::ends_in`).
pub struct FilePluginController<W: NDFileWriter> {
    pub file_base: NDPluginFileBase,
    /// C's `fileMutexId`: held for file I/O, which runs with the port lock
    /// released. Never locked from inside it.
    pub writer: Arc<Mutex<W>>,
    pub params: FileParamIndices,
    pub auto_save: bool,
    /// Capture/stream-in-progress flag. INVARIANT: only `start_capture` /
    /// `stop_capture` / `abort_capture` may write this (B8).
    pub capture_active: bool,
    /// The capture whose start is still at its file.
    starting: Option<u64>,
    pub lazy_open: bool,
    pub latest_array: Option<Arc<NDArray>>,
    /// This plugin's asyn port name, for FilePluginDestination matching (G9).
    port_name: String,
    /// The `getAttributes` view of the callback or write running now, from
    /// its [`ParamPost`]; the writer and each hand-on read it.
    view: Option<AttributeView>,
    /// C `pNDArrayPool`, which `readFile` allocates from.
    pool: PluginPool,
    work: Arc<FileWork>,
    turns: Turns,
}

/// The frames and writes at work on the plugin's files. Each lets the port
/// lock go for its I/O, so the lock alone does not show that one, such as a
/// flush of many frames, is under way. MUST NOT: one starts after
/// [`Self::end`].
#[derive(Default)]
struct FileWork {
    state: Mutex<FileWorkState>,
    idle: Condvar,
}

#[derive(Default)]
struct FileWorkState {
    running: usize,
    ended: bool,
}

struct FileWorkGuard(Arc<FileWork>);

impl Drop for FileWorkGuard {
    fn drop(&mut self) {
        self.0.state.lock().running -= 1;
        self.0.idle.notify_all();
    }
}

impl FileWork {
    /// `None` once ended.
    fn start(self: &Arc<Self>) -> Option<FileWorkGuard> {
        let mut state = self.state.lock();
        if state.ended {
            return None;
        }
        state.running += 1;
        Some(FileWorkGuard(Arc::clone(self)))
    }

    /// Refuse what has not started and wait for what has. Not to be called
    /// with the port lock held, which that work takes again.
    fn end(&self) {
        let mut state = self.state.lock();
        state.ended = true;
        while state.running > 0 {
            self.idle.wait(&mut state);
        }
    }
}

/// The files of a plugin, closed for good.
pub trait FileEnd {
    /// End the capture and close its file once the frames and writes at work
    /// on it are through; from the call on no other starts. `post` is where
    /// the close's `getAttributes` reads from.
    fn end_file(&self, post: &mut dyn ParamPost) -> ProcessResult;
}

impl<W: NDFileWriter> FileEnd for Mutex<FilePluginController<W>> {
    fn end_file(&self, post: &mut dyn ParamPost) -> ProcessResult {
        let work = Arc::clone(&self.lock().work);
        work.end();
        let mut result = ProcessResult::empty();
        let mut port = self.lock();
        port.view = post.attribute_view();
        let (ended, stopped) = stop_capture(&mut port, post);
        // Also one a WriteFile opened outside a capture before the mode moved
        // from Stream.
        let closed = stopped
            .and_then(|()| NDPluginFileBase::close_stream_io(&mut PortIo::new(&mut port, post)));
        port.push_capture_end(&mut result.param_updates, ended);
        if let Err(e) = closed {
            port.push_error_updates(
                &mut result.param_updates,
                &mut result.trace,
                false,
                false,
                &e,
            );
        }
        result
    }
}

/// The order file steps reach the writer in: that in which the port lock
/// decided them. A step waits for its turn with the port lock let go, so
/// nothing that needs that lock waits for the disk.
#[derive(Default)]
struct Turns {
    next: u64,
    running: Arc<(Mutex<u64>, Condvar)>,
}

impl Turns {
    fn take(&mut self) -> Turn {
        let at = self.next;
        self.next += 1;
        Turn {
            at,
            running: Arc::clone(&self.running),
        }
    }
}

/// One step's place; dropping it lets the next step run.
struct Turn {
    at: u64,
    running: Arc<(Mutex<u64>, Condvar)>,
}

impl Turn {
    fn come(&self) -> MutexGuard<'_, u64> {
        let (running, passed) = &*self.running;
        let mut running = running.lock();
        while *running != self.at {
            passed.wait(&mut running);
        }
        running
    }
}

impl Drop for Turn {
    fn drop(&mut self) {
        *self.come() += 1;
        self.running.1.notify_all();
    }
}

impl<W: NDFileWriter> FilePluginController<W> {
    /// Record `sets`, made but not posted yet, into the view.
    fn record<U: Borrow<ParamUpdate>>(&self, sets: impl IntoIterator<Item = U>) {
        if let Some(view) = &self.view {
            view.record(sets.into_iter().filter_map(|u| u.borrow().stored()));
        }
    }

    /// The sets C has made by the time the writer runs that the store does
    /// not have yet: `createFileName`'s FileNumber and FilePathExists, and
    /// FullFileName, FileName and AutoIncrement until they are posted.
    fn file_sets(&self) -> impl Iterator<Item = ParamUpdate> {
        let name = self
            .params
            .full_file_name
            .zip(self.file_base.unposted_name());
        let attr = self.file_base.unposted_attr();
        let p = self.params;
        self.create_file_name_sets()
            .chain(
                name.into_iter()
                    .map(|(r, name)| ParamUpdate::octet(r, name.to_owned())),
            )
            .chain(
                p.file_name
                    .zip(attr.file_name)
                    .map(|(r, name)| ParamUpdate::octet(r, name)),
            )
            .chain(
                p.auto_increment
                    .zip(attr.auto_increment)
                    .map(|(r, on)| ParamUpdate::int32(r, on as i32)),
            )
    }

    pub fn new(writer: W) -> Self {
        let mut file_base = NDPluginFileBase::new();
        file_base.set_writer(&writer);
        Self {
            file_base,
            writer: Arc::new(Mutex::new(writer)),
            params: FileParamIndices::default(),
            auto_save: false,
            capture_active: false,
            starting: None,
            lazy_open: false,
            latest_array: None,
            port_name: String::new(),
            view: None,
            pool: PluginPool::new(DriverPool::standalone(0)),
            work: Arc::default(),
            turns: Turns::default(),
        }
    }

    /// Take the plugin's pool, as its
    /// [`NDPluginProcess::bind_pool`](super::runtime::NDPluginProcess::bind_pool)
    /// gets it; until then, a standalone one.
    pub fn bind_pool(&mut self, pool: PluginPool) {
        self.pool = pool;
    }

    /// Set this plugin's asyn port name (used for FilePluginDestination
    /// routing, G9); [`Self::register_params`] sets it from the port.
    pub fn set_port_name(&mut self, name: impl Into<String>) {
        self.port_name = name.into();
    }

    /// Look up all standard file param indices from the port driver base.
    pub fn register_params(
        &mut self,
        base: &mut asyn_rs::port::PortDriverBase,
    ) -> asyn_rs::error::AsynResult<()> {
        self.port_name = base.port_name.to_string();
        self.params.file_path = base.find_param("FILE_PATH");
        self.params.file_name = base.find_param("FILE_NAME");
        self.params.file_number = base.find_param("FILE_NUMBER");
        self.params.file_template = base.find_param("FILE_TEMPLATE");
        self.params.auto_increment = base.find_param("AUTO_INCREMENT");
        self.params.write_file = base.find_param("WRITE_FILE");
        self.params.read_file = base.find_param("READ_FILE");
        self.params.write_mode = base.find_param("WRITE_MODE");
        self.params.num_capture = base.find_param("NUM_CAPTURE");
        self.params.capture = base.find_param("CAPTURE");
        self.params.auto_save = base.find_param("AUTO_SAVE");
        self.params.file_path_exists = base.find_param("FILE_PATH_EXISTS");
        self.params.write_status = base.find_param("WRITE_STATUS");
        self.params.write_message = base.find_param("WRITE_MESSAGE");
        self.params.full_file_name = base.find_param("FULL_FILE_NAME");
        self.params.file_temp_suffix = base.find_param("FILE_TEMP_SUFFIX");
        self.params.num_captured = base.find_param("NUM_CAPTURED");
        self.params.lazy_open = base.find_param("FILE_LAZY_OPEN");
        self.params.delete_driver_file = base.find_param("DELETE_DRIVER_FILE");
        self.params.free_capture = base.find_param("FREE_CAPTURE");
        self.params.array_counter = base.find_param("ARRAY_COUNTER");
        self.params.execution_time = base.find_param("EXECUTION_TIME");
        Ok(())
    }

    // ── capture state owner (B8) ──

    /// C `attrIsProcessingRequired` (NDPluginFile.cpp:629-651), the file
    /// plugins'
    /// [`crate::plugin::runtime::NDPluginProcess::processing_required`]: a string
    /// `FilePluginDestination` other than "all" or this plugin's port name
    /// means the frame is not for this plugin.
    pub fn processing_required(&self, array: &NDArray) -> bool {
        match array
            .attributes
            .get("FilePluginDestination")
            .and_then(|attr| attr.value.as_string_typed())
        {
            // C `getValueInfo` only runs the compare when the attribute is
            // string-typed; a numeric attribute is read as `ND_ERROR` and the
            // frame is processed (treated as "no destination set").
            Some(dest) => {
                // C runs the compare for any non-empty string (getValueInfo
                // size = strlen+1, guarded `> 1`).
                if dest.is_empty() {
                    return true;
                }
                // C tests "all" with `epicsStrnCaseCmp(dest,"all",min(len,3))`,
                // `len` counting the NUL, so "a" and "al" are compared with
                // their terminator and fail; the port name with a
                // full-length compare.
                let matches_all =
                    dest.len() >= 3 && dest.as_bytes()[..3].eq_ignore_ascii_case(b"all");
                matches_all || dest.eq_ignore_ascii_case(&self.port_name)
            }
            None => true,
        }
    }

    /// FileName and AutoIncrement as a frame's attributes set them, once.
    fn push_attr_updates(&mut self, updates: &mut Vec<ParamUpdate>) {
        let attr = self.file_base.post_attr();
        let p = self.params;
        updates.extend(
            p.file_name
                .zip(attr.file_name)
                .map(|(r, name)| ParamUpdate::octet(r, name)),
        );
        updates.extend(
            p.auto_increment
                .zip(attr.auto_increment)
                .map(|(r, on)| ParamUpdate::int32(r, on as i32)),
        );
    }

    /// C posts a nonzero `WriteFile`/`ReadFile` before its file I/O
    /// (NDPluginFile.cpp:808-811, :823-826).
    pub fn posts_before_write(&self, reason: usize, value: i32) -> bool {
        value != 0 && [self.params.write_file, self.params.read_file].contains(&Some(reason))
    }

    /// The writes that reach the file: the disk is not the port thread's to
    /// wait for.
    pub fn off_port_writes(&self) -> Vec<usize> {
        let p = self.params;
        [p.write_file, p.read_file, p.capture, p.write_mode]
            .into_iter()
            .flatten()
            .collect()
    }

    /// C `NDPluginFile::writeOctet` on the port thread: the setting is in
    /// the controller before any file I/O written after it.
    pub fn write_octet(
        &mut self,
        reason: usize,
        verdict: WriteVerdict<Vec<u8>>,
    ) -> WriteOutcome<Vec<u8>> {
        self.store_octet(reason, &verdict.kept());
        verdict.into()
    }

    /// [`FileControl::store_int32`] for the octet settings.
    pub fn store_octet(&mut self, reason: usize, value: &[u8]) {
        let p = self.params;
        if Some(reason) == p.file_path {
            self.file_base.set_file_path(value);
            let set = p.file_path_exists.into_iter().chain([reason]);
            self.file_base.as_of().record_write(set.map(|r| (r, 0)));
            return;
        }
        let field = if Some(reason) == p.file_name {
            &mut self.file_base.file_name
        } else if Some(reason) == p.file_template {
            &mut self.file_base.file_template
        } else if Some(reason) == p.file_temp_suffix {
            &mut self.file_base.temp_suffix
        } else {
            return;
        };
        *field = value.to_vec();
        self.file_base.as_of().record_write([(reason, 0)]);
    }

    /// Date the sets pushed from here on with the port lock's section running
    /// now; every section a frame pushes in starts with it, and of a write
    /// each one before its last.
    fn push_as_of(&self, updates: &mut Vec<ParamUpdate>) {
        updates.push(ParamUpdate::AsOf(self.file_base.as_of()));
    }

    /// `doCapture`'s checks and the readbacks C sets before it
    /// (NDPluginFile.cpp:831-856, :418-490).
    fn check_capture(
        &self,
        value: i32,
        verdict: WriteVerdict<i32>,
        updates: &mut Vec<ParamUpdate>,
    ) -> WriteOutcome<i32> {
        let p = self.params;
        let set_str = |updates: &mut Vec<ParamUpdate>, idx: Option<usize>, v: &str| {
            updates.extend(idx.map(|r| ParamUpdate::octet(r, v.to_owned())));
        };
        let has_array = self.latest_array.is_some();
        let out = WriteOutcome::from(verdict);
        let lazy = self.file_base.lazy_open;
        if value != 0 {
            updates.extend(write_ok(p));
            set_str(updates, p.full_file_name, "");
        }
        let failed = |out: WriteOutcome<i32>, line: &str| {
            WriteOutcome {
                verdict: zeroed(false),
                ..out
            }
            .print(TraceMask::ERROR, line)
            .settled()
        };
        if !has_array && !lazy {
            if value == 0 {
                return out;
            }
            return failed(
                out,
                "NDPluginFile::doCapture: ERROR, must collect an array to get dimensions first\n",
            );
        }
        match self.file_base.mode() {
            // C refuses a stop in Single mode as well, against its own
            // comment that only capture=1 is the error (NDPluginFile.cpp:452);
            // not copied, a stop is a no-op as with no array (:431).
            NDFileMode::Single if value != 0 => {
                set_str(
                    updates,
                    p.write_message,
                    "ERROR: capture not supported in Single mode",
                );
                return failed(
                    out,
                    "NDPluginFile:doCapture ERROR: capture not supported in Single mode\n",
                );
            }
            NDFileMode::Capture if value != 0 && !has_array => {
                return failed(
                    out,
                    "NDPluginFile::doCapture ERROR: No arrays collected: cannot allocate capture buffer\n",
                );
            }
            NDFileMode::Stream | NDFileMode::Single | NDFileMode::Capture => {}
        }
        if lazy {
            set_str(updates, p.write_message, "Lazy Open...");
        }
        out
    }

    // ── helpers ──

    /// `began` is the section C sets WriteStatus OK in, so an error set
    /// since stays.
    fn push_success_updates(&self, updates: &mut Vec<ParamUpdate>, began: AsOf) {
        updates.push(ParamUpdate::AsOf(began));
        updates.extend(write_ok(self.params));
        self.push_written_updates(updates);
    }

    fn push_written_updates(&self, updates: &mut Vec<ParamUpdate>) {
        self.push_as_of(updates);
        self.push_create_file_name_updates(updates);
        updates.extend(self.params.read_file.map(|r| ParamUpdate::int32(r, 0)));
    }

    /// Emit the `CAPTURE` PV update reflecting the current `capture_active`
    /// flag; only `start_capture` and `end_capture_state` call it, in the
    /// section that set the flag.
    fn push_capture_update(&self, updates: &mut Vec<ParamUpdate>) {
        if let Some(idx) = self.params.capture {
            updates.push(ParamUpdate::Int32 {
                reason: idx,
                addr: 0,
                value: if self.capture_active { 1 } else { 0 },
            });
        }
    }

    /// What C `writeFileBase` sets and posts before a Single or Capture
    /// write (NDPluginFile.cpp:231-232, :240-241, :278-279); both end by
    /// setting WriteFile back to 0 (:265, :329). Stream mode leaves
    /// WriteFile to `doCapture`.
    fn write_file_start(&self) -> Vec<ParamUpdate> {
        let write_file = self.params.write_file.map(|r| ParamUpdate::int32(r, 1));
        write_ok(self.params).chain(write_file).collect()
    }

    fn push_write_file_end(&self, updates: &mut Vec<ParamUpdate>) {
        if let Some(reason) = self.params.write_file {
            updates.push(ParamUpdate::int32(reason, 0));
        }
    }

    /// ArrayCounter as a capture flush starts, which it counts up per
    /// frame "so the user can see the array rate" and is set back to once
    /// the frames are written (NDPluginFile.cpp:283-287, :316-323).
    fn flush_array_counter(&self, post: &dyn ParamPost) -> Option<(usize, i32)> {
        let reason = self.params.array_counter?;
        Some((reason, post.int32(reason)?))
    }

    /// The posts C makes inside a capture flush, per [`FlushStep`], each
    /// after the frame it follows is handed on (NDPluginFile.cpp:301-321);
    /// a frame's failure lines go onto `trace`. `pending` is what the callback
    /// has set and not posted: it goes out with WriteFile 1 in C's one
    /// `callParamCallbacks` (NDPluginFile.cpp:278-279), and what an open sets
    /// with the next frame. The caller posts what is left.
    fn flush_post<'a>(
        &self,
        post: &'a mut dyn ParamPost,
        trace: &'a mut Vec<(TraceMask, String)>,
        pending: &'a mut Vec<ParamUpdate>,
    ) -> impl FnMut(FlushStep<'_>) + 'a {
        let mut start = Some(self.write_file_start());
        let mut array_counter = self.flush_array_counter(post);
        let p = self.params;
        let view = self.view.clone();
        move |step| match step {
            FlushStep::Start => {
                let mut sets = std::mem::take(pending);
                sets.extend(start.take().unwrap_or_default());
                post.post(sets);
            }
            FlushStep::Opening {
                file_number,
                file_path_exists,
                full_file_name,
                file_name,
                auto_increment,
                as_of,
            } => {
                let sets = [
                    p.file_name
                        .zip(file_name)
                        .map(|(r, name)| ParamUpdate::octet(r, name.to_owned())),
                    p.auto_increment
                        .zip(auto_increment)
                        .map(|(r, on)| ParamUpdate::int32(r, on as i32)),
                    p.file_number.map(|r| ParamUpdate::int32(r, file_number)),
                    p.full_file_name
                        .zip(full_file_name)
                        .map(|(r, name)| ParamUpdate::octet(r, name.to_owned())),
                    p.file_path_exists
                        .zip(file_path_exists)
                        .map(|(r, v)| ParamUpdate::int32(r, v as i32)),
                ];
                pending.push(ParamUpdate::AsOf(as_of.clone()));
                let opened = pending.len();
                pending.extend(sets.into_iter().flatten());
                if let Some(view) = &view {
                    view.record(pending[opened..].iter().filter_map(|u| u.stored()));
                }
                post.set(pending);
            }
            FlushStep::Frame {
                num_captured,
                elapsed,
                status,
                handed_on: frame,
                as_of,
            } => {
                if let Some(frame) = frame {
                    if let Some(view) = &view {
                        view.record(write_ok(p).filter_map(|u| u.stored()));
                    }
                    post.hand_on(frame);
                }
                if let Some((_, count)) = &mut array_counter {
                    *count = count.wrapping_add(1);
                }
                let mut sets = std::mem::take(pending);
                let failed = match status {
                    FrameStatus::Untouched => None,
                    FrameStatus::Ok(closes) => {
                        sets.push(ParamUpdate::AsOf(closes.clone()));
                        sets.extend(write_ok(p));
                        None
                    }
                    FrameStatus::Failed(e) => {
                        trace.extend(e.lines().iter().map(|l| (TraceMask::ERROR, l.clone())));
                        Some(e.to_string())
                    }
                };
                sets.extend(
                    [
                        Some(ParamUpdate::AsOf(as_of.clone())),
                        p.num_captured
                            .map(|r| ParamUpdate::int32(r, num_captured as i32)),
                        array_counter.map(|(r, count)| ParamUpdate::int32(r, count)),
                        p.execution_time
                            .map(|r| ParamUpdate::float64(r, elapsed.as_secs_f64() * 1e3)),
                        p.write_status
                            .filter(|_| failed.is_some())
                            .map(|r| ParamUpdate::int32(r, 1)),
                        p.write_message
                            .zip(failed)
                            .map(|(r, v)| ParamUpdate::octet(r, v)),
                    ]
                    .into_iter()
                    .flatten(),
                );
                post.post(sets)
            }
        }
    }

    fn num_captured_set(&self) -> Option<ParamUpdate> {
        let n = self.file_base.num_captured() as i32;
        self.params.num_captured.map(|r| ParamUpdate::int32(r, n))
    }

    fn push_num_captured_update(&self, updates: &mut Vec<ParamUpdate>) {
        updates.extend(self.num_captured_set());
    }

    /// What C `createFileName` sets besides the name: FileNumber, and
    /// FilePathExists from its `checkPath` (asynNDArrayDriver.cpp:203-218).
    fn create_file_name_sets(&self) -> impl Iterator<Item = ParamUpdate> + use<W> {
        let p = self.params;
        let exists = p.file_path_exists.zip(self.file_base.file_path_exists());
        [
            exists.map(|(r, v)| ParamUpdate::int32(r, v as i32)),
            p.file_number
                .map(|r| ParamUpdate::int32(r, self.file_base.file_number)),
        ]
        .into_iter()
        .flatten()
    }

    fn push_create_file_name_updates(&self, updates: &mut Vec<ParamUpdate>) {
        updates.extend(self.create_file_name_sets());
    }

    /// Re-publish every readback `NDFileBase` owns, read back out of it.
    ///
    /// A file operation can fail part-way through and leave that state moved:
    /// a failed capture flush has freed the buffer and burnt a file number per
    /// name it made, while the value the controller pushed before the flush
    /// still names the frames it held. Every exit that follows a file
    /// operation re-reads rather than trusting what an earlier line in the
    /// same cycle pushed.
    fn push_file_base_readbacks(&mut self, updates: &mut Vec<ParamUpdate>) {
        self.push_num_captured_update(updates);
        self.push_create_file_name_updates(updates);
        self.push_full_file_name_update(updates);
    }

    /// The failure exit of one `process_array` cycle: keep everything the cycle
    /// accumulated, add the error surface, and re-derive the `file_base`
    /// readbacks over the top of whatever the cycle published before it failed.
    fn fail_cycle(&mut self, proc_result: &mut ProcessResult, err: &ADError) {
        let ProcessResult {
            param_updates,
            trace,
            ..
        } = proc_result;
        self.push_error_updates(param_updates, trace, false, false, err);
        self.push_file_base_readbacks(&mut proc_result.param_updates);
    }

    /// The one move to no capture: `capture_active` and `starting` cleared,
    /// and the posts that makes, with WriteFile 0 if `write_file`.
    fn end_capture_state(&mut self, write_file: bool) -> CaptureEnd {
        self.capture_active = false;
        self.starting = None;
        let mut posts = Vec::new();
        self.push_as_of(&mut posts);
        self.push_capture_update(&mut posts);
        if write_file {
            self.push_write_file_end(&mut posts);
        }
        CaptureEnd { posts }
    }

    /// A write once [`FileEnd::end_file`] has closed the files: one that asks
    /// for a file is refused.
    fn ended_int32(
        &self,
        reason: usize,
        value: i32,
        verdict: WriteVerdict<i32>,
    ) -> WriteOutcome<i32> {
        let p = self.params;
        let file = [p.write_file, p.read_file, p.capture].contains(&Some(reason));
        if !file || value == 0 {
            return verdict.into();
        }
        WriteOutcome::from(zeroed(false))
            .print(
                TraceMask::ERROR,
                "NDPluginFile::writeInt32: ERROR, the IOC is ending",
            )
            .settled()
    }

    /// A frame's end posts, last, as C ends the capture after its write.
    fn push_capture_end(&self, updates: &mut Vec<ParamUpdate>, end: Option<CaptureEnd>) {
        if let Some(end) = end {
            updates.extend(end.posts);
            self.push_as_of(updates);
        }
    }

    /// Whether a capture has started since `capture`, the one a frame came
    /// in under.
    fn superseded(&self, capture: u64) -> bool {
        self.file_base.capture_id() != capture
    }

    /// FullFileName, if an open has made one since it was last posted.
    fn push_full_file_name_update(&mut self, updates: &mut Vec<ParamUpdate>) {
        // With what named the file, if a flush posted no frame of it.
        self.push_attr_updates(updates);
        let name = self.file_base.post_name();
        if let (Some(idx), Some(name)) = (self.params.full_file_name, name) {
            updates.push(ParamUpdate::octet(idx, name.to_owned()));
        }
    }

    /// Append the error surface for a failed file operation onto the updates
    /// the caller has already accumulated, and the lines C prints for it onto
    /// `trace`. `NDFileWriteMessage` takes the error's text.
    ///
    /// Takes the accumulator rather than returning a fresh `Vec`, so an error
    /// exit **cannot** replace what the same cycle published before it failed:
    /// there is no return value to assign over one. Every site here used to
    /// build a fresh vector and then either assign it (`process_array`) or
    /// return it in place of the accumulator (`on_param_change`), which threw
    /// away the `NDFileNumCaptured`, `FilePathExists` and `Capture_RBV` updates
    /// that same cycle had already produced.
    ///
    /// C++ has no equivalent move. `NDPluginFile::processCallbacks` writes into
    /// the asyn parameter library as it goes and flushes once at its single
    /// exit, `callParamCallbacks()` (`NDPluginFile.cpp:789`), and
    /// `writeFileBase` sets `NDFileWriteStatus`/`NDFileWriteMessage` clean at
    /// `:231-232` then overwrites them with the error at `:259-260`. No line in
    /// it discards a parameter another line already set.
    fn push_error_updates(
        &self,
        updates: &mut Vec<ParamUpdate>,
        trace: &mut Vec<(TraceMask, String)>,
        read_reason: bool,
        write_reason: bool,
        err: &ADError,
    ) {
        trace.extend(err.lines().iter().map(|l| (TraceMask::ERROR, l.clone())));
        if write_reason {
            if let Some(idx) = self.params.write_file {
                updates.push(ParamUpdate::Int32 {
                    reason: idx,
                    addr: 0,
                    value: 0,
                });
            }
        }
        if read_reason {
            if let Some(idx) = self.params.read_file {
                updates.push(ParamUpdate::Int32 {
                    reason: idx,
                    addr: 0,
                    value: 0,
                });
            }
        }
        if let Some(idx) = self.params.write_status {
            updates.push(ParamUpdate::Int32 {
                reason: idx,
                addr: 0,
                value: 1,
            });
        }
        if let Some(idx) = self.params.write_message {
            updates.push(ParamUpdate::octet(idx, err.to_string()));
        }
    }
}

/// WriteStatus OK and an empty WriteMessage, which `writeFileBase` and
/// `openFileBase` set first (NDPluginFile.cpp:41-42, :231-232). A frame is
/// handed on only after its own open, or in a multi-array file while no
/// frame has failed, so every hand-on reads them.
fn write_ok(p: FileParamIndices) -> impl Iterator<Item = ParamUpdate> {
    [
        p.write_status.map(|r| ParamUpdate::int32(r, 0)),
        p.write_message
            .map(|r| ParamUpdate::octet(r, String::new())),
    ]
    .into_iter()
    .flatten()
}

/// The plugin's port lock as the file I/O sees it. C releases it around
/// every `openFile`/`writeFile`/`readFile`/`closeFile` (NDPluginFile.cpp:
/// 62-76, :247-251, :296-300), so a frame callback is never queued behind a
/// file write.
pub trait PortLock<C> {
    fn controller(&mut self) -> &mut C;
    fn unlocked<R>(&mut self, f: impl FnOnce() -> R) -> R;
}

impl<C> PortLock<C> for MutexGuard<'_, C> {
    fn controller(&mut self) -> &mut C {
        self
    }

    fn unlocked<R>(&mut self, f: impl FnOnce() -> R) -> R {
        MutexGuard::unlocked(self, f)
    }
}

/// A controller no lock guards, as in the unit tests.
#[cfg(test)]
impl<W: NDFileWriter> PortLock<Self> for FilePluginController<W> {
    fn controller(&mut self) -> &mut Self {
        self
    }

    fn unlocked<R>(&mut self, f: impl FnOnce() -> R) -> R {
        f()
    }
}

/// The file-base step of a port: `base` under the port lock, `io` with it
/// released and the writer's lock held.
struct PortIo<'a, P, W> {
    port: &'a mut P,
    waited_for: bool,
    writer: PhantomData<fn() -> W>,
}

impl<'a, P, W> PortIo<'a, P, W> {
    /// The steps of the work `post` posts for.
    fn new(port: &'a mut P, post: &dyn ParamPost) -> Self {
        Self {
            port,
            waited_for: post.port_waits(),
            writer: PhantomData,
        }
    }
}

impl<W: NDFileWriter, P: PortLock<FilePluginController<W>>> FileIo for PortIo<'_, P, W> {
    fn base(&mut self) -> &mut NDPluginFileBase {
        &mut self.port.controller().file_base
    }

    fn leave(&mut self) -> ADResult<Leave> {
        let waited_for = self.waited_for;
        self.base().leave(waited_for)
    }

    /// The turn is taken before the port lock is let go, so a close claimed
    /// after a frame's step runs after that step, never inside it.
    fn io<R>(&mut self, _: Leave, f: impl FnOnce(&mut dyn NDFileWriter) -> R) -> R {
        let c = self.port.controller();
        let writer = Arc::clone(&c.writer);
        c.record(c.file_sets());
        let view = c.view.clone();
        let turn = c.turns.take();
        self.port.unlocked(move || {
            drop(turn.come());
            let mut writer = writer.lock();
            match &view {
                Some(view) => view.with_evaluated(|list| writer.set_plugin_attributes(list)),
                None => writer.set_plugin_attributes(&NDAttributeList::new()),
            }
            f(&mut *writer)
        })
    }

    fn unlocked<R>(&mut self, f: impl FnOnce() -> R) -> R {
        self.port.unlocked(f)
    }
}

/// Room for what a frame that is written sets, dates included, in one go.
const WRITTEN_FRAME_UPDATES: usize = 16;

/// The NDPluginFile entry points that reach the file, called on the locked
/// controller so the I/O can release the lock.
pub trait FileControl<W> {
    /// Process an incoming array: auto_save, capture buffering, stream write.
    ///
    /// The frame is kept by reference, as C's `pArray->reserve()` keeps it
    /// (NDPluginFile.cpp:744); nothing here copies the data. `post` takes
    /// the posts C makes inside the callback, ahead of the result's updates.
    fn process_array(&mut self, array: &Arc<NDArray>, post: &mut dyn ParamPost) -> ProcessResult;

    /// C `NDPluginFile::writeInt32` (NDPluginFile.cpp:799-870) on the port
    /// thread: `validate_int32` then, unless that settled the write,
    /// `store_int32` with the value the param keeps.
    fn write_int32(
        &mut self,
        reason: usize,
        value: i32,
        verdict: WriteVerdict<i32>,
        post: &mut dyn ParamPost,
    ) -> WriteOutcome<i32>;

    /// [`Self::write_int32`] beside the port, for a write of
    /// [`FilePluginController::off_port_writes`].
    fn int32_off_port(
        &mut self,
        reason: usize,
        value: i32,
        verdict: WriteVerdict<i32>,
        port: OffPort,
    ) -> SettledWrite;

    /// The writes `NDPluginFile::writeInt32` acts on (NDPluginFile.cpp:
    /// 808-856), with the file I/O inside the write as C does it; the
    /// readbacks they leave are side params. A WriteFile with no array or a
    /// `doCapture` that fails (:418-490) is settled with C's console line.
    /// C drops the status each leaves, and the base class's, with `status =
    /// callParamCallbacks();` (:865); not copied, the write fails with
    /// C's `if (status)` line (:867). `post` takes the posts C makes inside
    /// the write.
    fn validate_int32(
        &mut self,
        reason: usize,
        value: i32,
        verdict: WriteVerdict<i32>,
        post: &mut dyn ParamPost,
    ) -> WriteOutcome<i32>;

    /// Mirror a stored int32 setting into the controller. The settings live
    /// here, not in the param library, because `process_array` runs without
    /// it; they are written only from the write path, in write order. `out`
    /// is the write's outcome so far, and the value stored is what it keeps.
    fn store_int32(&mut self, reason: usize, out: WriteOutcome<i32>) -> WriteOutcome<i32>;
}

impl<W: NDFileWriter, P: PortLock<FilePluginController<W>>> FileControl<W> for P {
    fn process_array(&mut self, array: &Arc<NDArray>, post: &mut dyn ParamPost) -> ProcessResult {
        let Some(_work) = self.controller().work.start() else {
            return ProcessResult {
                counted: false,
                ..ProcessResult::empty()
            };
        };
        let mut proc_result = ProcessResult::empty();
        let mut end = None;
        let array = Arc::clone(array);
        let c = self.controller();
        // Back from I/O that let the port lock go, the frame changes the
        // capture's state only while no capture has started since this one.
        let capture = c.file_base.capture_id();
        c.view = post.attribute_view();
        c.latest_array = Some(Arc::clone(&array));
        // C counts only a frame it saves, buffers or streams, and sets
        // ArrayCounter back for any other (NDPluginFile.cpp:727-731,
        // :749-781, :789).
        proc_result.counted = match c.file_base.mode() {
            NDFileMode::Single => c.auto_save,
            NDFileMode::Capture => false,
            NDFileMode::Stream => c.capture_active,
        };

        // `Some` only where C calls writeFileBase, which alone sets
        // WriteStatus/WriteMessage (NDPluginFile.cpp:745-785): the section
        // that began in.
        let c = self.controller();
        let mut write_end = WriteEnd::default();
        let result: ADResult<Option<AsOf>> = match c.file_base.mode() {
            NDFileMode::Single => {
                if c.auto_save {
                    let began = c.file_base.as_of();
                    let mut started = std::mem::take(&mut proc_result.param_updates);
                    started.push(ParamUpdate::AsOf(began.clone()));
                    started.extend(c.write_file_start());
                    post.post(started);
                    let r;
                    (r, write_end) = write_single(self, array, post);
                    let c = self.controller();
                    proc_result.param_updates.reserve(WRITTEN_FRAME_UPDATES);
                    c.push_as_of(&mut proc_result.param_updates);
                    c.push_num_captured_update(&mut proc_result.param_updates);
                    c.push_write_file_end(&mut proc_result.param_updates);
                    if !c.superseded(capture) {
                        end = abort_on_writer_abort(self, &r);
                    }
                    r.map(|()| Some(began))
                } else {
                    Ok(None)
                }
            }
            NDFileMode::Capture => {
                if c.capture_active {
                    c.push_as_of(&mut proc_result.param_updates);
                    // C buffers while NumCaptured < NumCapture and ends the
                    // capture once they are equal, whatever the flush returns
                    // (NDPluginFile.cpp:756-768), so NumCapture 0 buffers
                    // nothing and ends on the first frame. `>=` rather than C's
                    // `==`: NumCapture lowered below NumCaptured mid-capture, or
                    // negative, leaves C capturing nothing forever.
                    let target = c.file_base.num_capture_target();
                    // G12: validate frame dims/dtype in Capture mode too.
                    let latest = Arc::clone(&array);
                    let valid = (c.file_base.num_captured() as i64) < i64::from(target)
                        && c.file_base.frame_valid(&array).map_or_else(
                            |lines| {
                                let lines = lines.into_iter().map(|l| (TraceMask::ERROR, l));
                                proc_result.trace.extend(lines);
                                false
                            },
                            |()| true,
                        );
                    if valid {
                        proc_result.counted = true;
                        c.file_base.capture_array(array);
                        c.push_num_captured_update(&mut proc_result.param_updates);
                    }
                    if c.file_base.num_captured() as i64 >= i64::from(target) {
                        let saved = if c.auto_save {
                            let began = c.file_base.as_of();
                            let array_counter = c.flush_array_counter(post);
                            let lock = &mut PortIo::new(self, post);
                            let mut posted = lock.port.controller().flush_post(
                                post,
                                &mut proc_result.trace,
                                &mut proc_result.param_updates,
                            );
                            let r;
                            (r, write_end) = NDPluginFileBase::flush_capture_status_io(
                                lock,
                                &latest,
                                &mut posted,
                            );
                            drop(posted);
                            let c = self.controller();
                            c.push_as_of(&mut proc_result.param_updates);
                            proc_result.param_updates.extend(
                                array_counter.map(|(r, start)| ParamUpdate::int32(r, start)),
                            );
                            c.push_write_file_end(&mut proc_result.param_updates);
                            c.push_num_captured_update(&mut proc_result.param_updates);
                            if r.is_ok() {
                                c.push_full_file_name_update(&mut proc_result.param_updates);
                            }
                            r.map(|()| Some(began))
                        } else {
                            Ok(None)
                        };
                        if !self.controller().superseded(capture) {
                            end = end_capture(self, &saved, post);
                        }
                        saved
                    } else {
                        Ok(None)
                    }
                } else {
                    Ok(None)
                }
            }
            NDFileMode::Stream => {
                if c.capture_active {
                    let began = c.file_base.as_of();
                    proc_result.param_updates.reserve(WRITTEN_FRAME_UPDATES);
                    c.record(&proc_result.param_updates);
                    let (r, close);
                    (r, write_end, close) = write_stream_frame(
                        &mut PortIo::new(self, post),
                        array,
                        capture,
                        FrameFrom::Callback,
                        &mut |a| post.hand_on(a),
                    );
                    let current = !self.controller().superseded(capture);
                    if current {
                        end = abort_on_writer_abort(self, &r);
                    }
                    let c = self.controller();
                    c.push_as_of(&mut proc_result.param_updates);
                    if r.is_ok() {
                        // C++ NDPluginFile::processCallbacks publishes
                        // NDFileNumCaptured after every successful stream
                        // write — without this an unbounded stream
                        // (NumCapture=0) reports NumCaptured_RBV=0 forever.
                        c.push_num_captured_update(&mut proc_result.param_updates);
                    }
                    let target = c.file_base.num_capture_target();
                    // Or at the frame that reaches NumCapture (:780-782).
                    if close
                        || current
                            && r.is_ok()
                            && target > 0
                            && c.file_base.num_captured() as i64 >= i64::from(target)
                    {
                        let (ended, stopped) = if close {
                            close_on_attr(self, &mut write_end, post)
                        } else {
                            stop_capture(self, post)
                        };
                        end = ended;
                        let c = self.controller();
                        c.push_as_of(&mut proc_result.param_updates);
                        if let Err(e) = stopped {
                            print_write_end(&mut proc_result.trace, &write_end);
                            c.fail_cycle(&mut proc_result, &e);
                            c.push_capture_end(&mut proc_result.param_updates, end);
                            return proc_result;
                        }
                        c.push_full_file_name_update(&mut proc_result.param_updates);
                    }
                    r.map(|()| Some(began))
                } else {
                    Ok(None)
                }
            }
        };

        let c = self.controller();
        match result {
            Ok(Some(began)) => {
                c.push_success_updates(&mut proc_result.param_updates, began);
                c.push_full_file_name_update(&mut proc_result.param_updates);
            }
            Ok(None) => {}
            Err(err) => c.fail_cycle(&mut proc_result, &err),
        }
        // processCallbacks ignores writeFileBase's status here, but not its
        // lines; Stream's count is the comment in `process_array_inner`.
        print_write_end(&mut proc_result.trace, &write_end);
        c.push_capture_end(&mut proc_result.param_updates, end);
        proc_result
    }

    fn write_int32(
        &mut self,
        reason: usize,
        value: i32,
        verdict: WriteVerdict<i32>,
        post: &mut dyn ParamPost,
    ) -> WriteOutcome<i32> {
        let out = self.validate_int32(reason, value, verdict, post);
        if out.settled {
            return out;
        }
        store_with(self, reason, out, post)
    }

    fn int32_off_port(
        &mut self,
        reason: usize,
        value: i32,
        verdict: WriteVerdict<i32>,
        mut port: OffPort,
    ) -> SettledWrite {
        let out = self.write_int32(reason, value, verdict, &mut port);
        port.settle(out, Some(self.controller().file_base.as_of()))
    }

    fn validate_int32(
        &mut self,
        reason: usize,
        value: i32,
        verdict: WriteVerdict<i32>,
        post: &mut dyn ParamPost,
    ) -> WriteOutcome<i32> {
        let mut updates = Vec::new();
        let mut out = match self.controller().work.start() {
            Some(_work) => act_int32(self, reason, value, verdict, post, &mut updates),
            None => self.controller().ended_int32(reason, value, verdict),
        };
        let c = self.controller();
        if Some(reason) == c.params.capture {
            // Another port's write may have started or ended a capture during
            // the file I/O of this one.
            let (WriteVerdict::Accept(kept) | WriteVerdict::Refuse { keep: kept, .. }) =
                &mut out.verdict;
            *kept = c.capture_active.into();
        }
        post.ends_in(reason, &updates, &c.file_base.as_of());
        let out = out.set_updates(updates);
        match out.verdict {
            WriteVerdict::Refuse { .. } => out.print(
                TraceMask::ERROR,
                format!(
                    "NDPluginFile::writeInt32 error, status=3 function={reason}, value={value}\n"
                ),
            ),
            WriteVerdict::Accept(_) => out,
        }
    }

    fn store_int32(&mut self, reason: usize, out: WriteOutcome<i32>) -> WriteOutcome<i32> {
        store_with(self, reason, out, &mut ())
    }
}

/// [`FileControl::store_int32`], with the poster of the write it ends.
fn store_with<W: NDFileWriter, P: PortLock<FilePluginController<W>>>(
    port: &mut P,
    reason: usize,
    mut out: WriteOutcome<i32>,
    post: &mut dyn ParamPost,
) -> WriteOutcome<i32> {
    let value = out.verdict.kept();
    let Some(_work) = port.controller().work.start() else {
        return out;
    };
    let c = port.controller();
    let p = c.params;
    let mut updates = Vec::new();
    if Some(reason) == p.file_number {
        c.file_base.file_number = value;
    } else if Some(reason) == p.auto_increment {
        c.file_base.auto_increment = value != 0;
    } else if Some(reason) == p.auto_save {
        c.auto_save = value != 0;
    } else if Some(reason) == p.write_mode {
        // B17: WriteMode transitions are gated through stop_capture so a
        // mode switch mid-capture cannot leave a stream file open.
        let mut mode = NDFileMode::from_i32(value);
        // Again where another port's write started one during the close.
        while (port.controller().capture_active || port.controller().starting.is_some())
            && mode != port.controller().file_base.mode()
        {
            post.set(&mut updates);
            let (ended, stopped) = stop_capture(port, post);
            let c = port.controller();
            if let Some(ended) = ended {
                updates.extend(ended.posts);
            } else {
                mode = c.file_base.mode();
                out.verdict = WriteVerdict::Refuse {
                    keep: mode as i32,
                    message: String::new(),
                };
            }
            c.push_as_of(&mut updates);
            if let Err(e) = stopped {
                c.push_error_updates(&mut updates, &mut out.trace, false, false, &e);
            }
        }
        port.controller().file_base.set_mode(mode);
    } else if Some(reason) == p.num_capture {
        // C keeps the int as written: 0 or less ends a Capture on the first
        // frame here and never ends a Stream (NDPluginFile.cpp:756-781).
        c.file_base.set_num_capture(value);
    } else if Some(reason) == p.lazy_open {
        c.lazy_open = value != 0;
    } else if Some(reason) == p.delete_driver_file {
        // Unlike LazyOpen, C reads this at each write (NDPluginFile.cpp:378).
        c.file_base.delete_driver_file = value != 0;
    } else {
        return out;
    }
    post.ends_in(reason, &updates, &port.controller().file_base.as_of());
    out.set_updates(updates)
}

/// Start capture/stream (single owner of the capture-state transition).
///
/// B8: clears the capture buffer, resets validation state, sets
/// `capture_active`, and emits the `CAPTURE`/`NUM_CAPTURED` PV updates.
/// B9: for a non-lazy Stream plugin whose writer supports multiple arrays
/// the file is opened eagerly here (C++ `doCapture`) so a bad path is
/// reported at capture-start; a lazy plugin defers to the first frame.
///
/// A capture still running ends first, as C sets NDFileCapture 0 before
/// `doCapture` (NDPluginFile.cpp:837) and NDFileHDF5's `openFile` closes the
/// file that is open, whatever that returns (NDFileHDF5.cpp:222,
/// :3613-3626). A failed close is reported and the new capture starts.
fn start_capture<W: NDFileWriter, P: PortLock<FilePluginController<W>>>(
    port: &mut P,
    updates: &mut Vec<ParamUpdate>,
    trace: &mut Vec<(TraceMask, String)>,
    post: &mut dyn ParamPost,
) -> ADResult<()> {
    // One lock section with `begin_capture`: a frame still in its write posts
    // after this put, so it must come back to the new capture's count.
    let (ended, close) = claim_stop(port, post)?;
    updates.extend(ended.posts);
    let c = port.controller();
    // C's freeCaptureBuffer, NumCaptured 0 with it, whatever the start
    // goes on to do (NDPluginFile.cpp:404, :462, :480).
    c.file_base.begin_capture();
    let capture = c.file_base.capture_id();
    c.starting = Some(capture);
    c.push_num_captured_update(updates);
    if c.file_base.mode() == NDFileMode::Capture {
        // NDPluginFile.cpp:470.
        c.file_base.register_init_frame(c.latest_array.as_deref());
    }
    // C clears NDFullFileName as a capture starts (NDPluginFile.cpp:847).
    c.file_base.clear_full_file_name();
    post.set(updates);
    let closed = NDPluginFileBase::run_close_io(&mut PortIo::new(port, post), close);
    let c = port.controller();
    c.push_as_of(updates);
    if let Err(e) = closed {
        c.push_error_updates(updates, trace, false, false, &e);
    }
    let mut opened = Ok(());
    if c.starting == Some(capture)
        && c.file_base.mode() == NDFileMode::Stream
        && !c.file_base.lazy_open
        && !c.file_base.one_frame_per_file()
    {
        // B9: eager open — needs a frame to know the layout, and one that
        // does not name the file, as C leaves that to the first frame
        // (NDPluginFile.cpp:442-445, :478). C asks only of FilePluginFileName,
        // but the first frame renames on FilePluginFileNumber as well.
        let unnamed = c.latest_array.clone().filter(|a| {
            a.attributes.get("FilePluginFileName").is_none() && attr_file_number(a).is_none()
        });
        if let Some(array) = unnamed {
            post.set(updates);
            opened = NDPluginFileBase::open_stream_io(&mut PortIo::new(port, post), &array);
            let c = port.controller();
            c.push_as_of(updates);
            c.push_create_file_name_updates(updates);
            c.push_attr_updates(updates);
            // Also where a frame back from its write during the open took the
            // name: its post is older than this section.
            let _ = c.file_base.post_name();
            let name = c.file_base.full_file_name().to_owned();
            updates.extend(c.params.full_file_name.map(|r| ParamUpdate::octet(r, name)));
        }
    }
    let c = port.controller();
    let overtaken = c.starting.take_if(|start| *start == capture).is_none();
    opened?;
    if overtaken {
        return Ok(());
    }
    c.capture_active = true;
    c.push_capture_update(updates);
    if c.file_base.mode() == NDFileMode::Stream {
        // `stop_capture` sets it back to 0. C sets it whatever the open
        // returned (NDPluginFile.cpp:479-481), a defect not copied.
        updates.extend(c.params.write_file.map(|r| ParamUpdate::int32(r, 1)));
    }
    Ok(())
}

/// What ending a capture posts, dated with the section of the port lock that
/// ended it.
#[must_use]
struct CaptureEnd {
    posts: Vec<ParamUpdate>,
}

/// The lock section of [`stop_capture`]: the close of its stream file claimed
/// under the name it has now, and the capture ended.
fn claim_stop<W: NDFileWriter, P: PortLock<FilePluginController<W>>>(
    port: &mut P,
    post: &dyn ParamPost,
) -> ADResult<(CaptureEnd, Option<(Leave, StreamClose)>)> {
    let stream = port.controller().file_base.mode() == NDFileMode::Stream;
    let close = if stream {
        NDPluginFileBase::claim_close(&mut PortIo::new(port, post))?
    } else {
        None
    };
    Ok((port.controller().end_capture_state(stream), close))
}

/// Stop capture/stream (single owner of the capture-state transition).
///
/// B8/B17: ends the capture and in Stream mode closes the stream file and
/// sets WriteFile 0 (NDPluginFile.cpp:482-486); outside Stream it keeps the
/// port lock. Idempotent.
///
/// The capture ends in the lock section that claims the close, as C sets
/// NDFileCapture 0 before `doCapture` closes (NDPluginFile.cpp:806, :485),
/// so a frame that comes in while the close has the lock released finds no
/// capture to open a file for. A failed close is still reported, with
/// `Capture_RBV` at 0. No [`CaptureEnd`] where the close got no [`Leave`]: the
/// capture runs on.
fn stop_capture<W: NDFileWriter, P: PortLock<FilePluginController<W>>>(
    port: &mut P,
    post: &mut dyn ParamPost,
) -> (Option<CaptureEnd>, ADResult<()>) {
    let (mut end, close) = match claim_stop(port, post) {
        Ok(claimed) => claimed,
        Err(e) => return (None, Err(e)),
    };
    post.set(&mut end.posts);
    let closed = NDPluginFileBase::run_close_io(&mut PortIo::new(port, post), close);
    (Some(end), closed)
}

/// C writeFileBase's Stream arm (NDPluginFile.cpp:333-361), which the
/// callback and a WriteFile both run: the frame is written, and whether its
/// FilePluginClose then ends the stream (attrFileCloseCheck, :359,
/// :496-519), for the caller to end it.
fn write_stream_frame<W: NDFileWriter, P: PortLock<FilePluginController<W>>>(
    lock: &mut PortIo<'_, P, W>,
    array: Arc<NDArray>,
    capture: u64,
    from: FrameFrom,
    hand_on: &mut dyn FnMut(&Arc<NDArray>),
) -> (ADResult<()>, WriteEnd, bool) {
    let c = lock.port.controller();
    c.record(write_ok(c.params));
    let (written, write_end) = match from {
        FrameFrom::Callback => NDPluginFileBase::process_array_status_io(lock, array, hand_on),
        FrameFrom::WriteFile { capturing } => {
            NDPluginFileBase::write_file_status_io(lock, array, hand_on, capturing)
        }
    };
    // C ends the stream here leaving WriteFile 1 unless a WriteFile wrote
    // the frame (:508-512, :820), and for a writer that holds one frame then
    // closes the frame's file a second time (:510, :361): TIFF fails that
    // with "NULL TIFF file", leaving the frame uncounted, and JPEG finishes
    // its file twice. Neither defect is copied: the frame's file is closed
    // once, and no stream file is open.
    let close = write_end.close && !lock.port.controller().superseded(capture);
    (written, write_end, close)
}

/// C's attrFileCloseCheck (NDPluginFile.cpp:359, :496-519): the stream a
/// frame's FilePluginClose ends. The close is a step of writeFileBase, so a
/// failed one prints with the frame's lines, before its DeleteDriverFile
/// line; a close at NumCapture comes after writeFileBase (:780-782).
fn close_on_attr<W: NDFileWriter, P: PortLock<FilePluginController<W>>>(
    port: &mut P,
    write_end: &mut WriteEnd,
    post: &mut dyn ParamPost,
) -> (Option<CaptureEnd>, ADResult<()>) {
    let (ended, stopped) = stop_capture(port, post);
    (ended, stopped.map_err(|e| write_end.close_failed(e)))
}

/// The one owner that ends a capture after its flush, whatever the flush
/// returned (NDPluginFile.cpp:762-768): a writer abort through
/// `abort_capture`, anything else through `stop_capture`, which outside
/// Stream keeps the port lock.
fn end_capture<T, W: NDFileWriter, P: PortLock<FilePluginController<W>>>(
    port: &mut P,
    flushed: &ADResult<T>,
    post: &mut dyn ParamPost,
) -> Option<CaptureEnd> {
    abort_on_writer_abort(port, flushed).or_else(|| stop_capture(port, post).0)
}

/// Run `abort_capture` if `written` is a writer abort.
fn abort_on_writer_abort<T, W: NDFileWriter, P: PortLock<FilePluginController<W>>>(
    port: &mut P,
    written: &ADResult<T>,
) -> Option<CaptureEnd> {
    matches!(written, Err(e) if e.is_aborted()).then(|| abort_capture(port))
}

/// End the capture after the writer aborted ([`ADError::Aborted`]), the
/// third path of the B8 transition. C's writer sets NDFileCapture and
/// NDWriteFile to 0 (NDFileHDF5.cpp:1549-1552) and has closed its file, so
/// unlike `stop_capture` there is no close and no temp rename.
fn abort_capture<W: NDFileWriter, P: PortLock<FilePluginController<W>>>(
    port: &mut P,
) -> CaptureEnd {
    let c = port.controller();
    c.file_base.writer_aborted();
    c.end_capture_state(true)
}

/// The writes `NDPluginFile::writeInt32` acts on (NDPluginFile.cpp:808-856)
/// and the status each leaves, which `FileControl::validate_int32` keeps.
fn act_int32<W: NDFileWriter, P: PortLock<FilePluginController<W>>>(
    port: &mut P,
    reason: usize,
    value: i32,
    verdict: WriteVerdict<i32>,
    post: &mut dyn ParamPost,
    updates: &mut Vec<ParamUpdate>,
) -> WriteOutcome<i32> {
    let c = port.controller();
    c.view = post.attribute_view();
    let p = c.params;
    let mut trace = Vec::new();
    let reaches_file = if Some(reason) == p.capture {
        c.file_base.is_open() || value != 0 && c.file_base.mode() == NDFileMode::Stream
    } else {
        value != 0 && [p.write_file, p.read_file].contains(&Some(reason))
    };
    if reaches_file && let Err(err) = c.file_base.leave(post.port_waits()) {
        let mut out = WriteOutcome::from(zeroed(false));
        c.push_as_of(updates);
        c.push_error_updates(updates, &mut out.trace, false, false, &err);
        return out;
    }
    if Some(reason) == p.write_file && value != 0 {
        let Some(array) = c.latest_array.clone() else {
            return WriteOutcome::from(zeroed(false))
                .print(
                    TraceMask::ERROR,
                    "NDPluginFile::writeInt32: ERROR, no valid array to write",
                )
                .settled();
        };
        let began = c.file_base.as_of();
        let mut ok = vec![ParamUpdate::AsOf(began.clone())];
        ok.extend(write_ok(p));
        post.set(&mut ok);
        let (result, write_end) = match c.file_base.mode() {
            NDFileMode::Single => {
                let mut start = vec![ParamUpdate::AsOf(began)];
                start.extend(c.write_file_start());
                post.post(start);
                write_single(port, array, post)
            }
            NDFileMode::Capture => {
                updates.push(ParamUpdate::AsOf(began));
                let array_counter = c.flush_array_counter(post);
                let lock = &mut PortIo::new(port, post);
                let c = lock.port.controller();
                let mut posted = c.flush_post(post, &mut trace, updates);
                let flushed = NDPluginFileBase::flush_capture_status_io(lock, &array, &mut posted);
                drop(posted);
                port.controller().push_as_of(updates);
                updates.extend(array_counter.map(|(r, start)| ParamUpdate::int32(r, start)));
                flushed
            }
            NDFileMode::Stream => {
                let capture = c.file_base.capture_id();
                let capturing = c.capture_active;
                let (written, mut write_end, close) = write_stream_frame(
                    &mut PortIo::new(port, post),
                    array,
                    capture,
                    FrameFrom::WriteFile { capturing },
                    &mut |a| post.hand_on(a),
                );
                let written = if close {
                    let (ended, stopped) = close_on_attr(port, &mut write_end, post);
                    updates.extend(ended.into_iter().flat_map(|e| e.posts));
                    written.and(stopped)
                } else {
                    written
                };
                (written, write_end)
            }
        };
        let c = port.controller();
        // C sets the flag back to 0, since this could be a busy record (:820).
        let mut out = WriteOutcome::from(zeroed(!write_end.failed));
        out.trace = trace;
        match &result {
            Ok(()) => {
                updates.append(&mut ok);
                c.push_written_updates(updates);
                c.push_num_captured_update(updates);
                c.push_full_file_name_update(updates);
            }
            Err(err) => {
                // The write that failed is `flush_capture` in Capture
                // mode, which lands frames one at a time, so the
                // readbacks have to come back off `file_base`.
                c.push_as_of(updates);
                c.push_error_updates(updates, &mut out.trace, false, true, err);
                c.push_file_base_readbacks(updates);
            }
        }
        print_write_end(&mut out.trace, &write_end);
        if let Some(ended) = abort_on_writer_abort(port, &result) {
            updates.extend(ended.posts);
        }
        return out;
    }
    if Some(reason) == p.read_file && value != 0 {
        let refused = c.file_base.refuse_beside_stream("readFileBase");
        let leave = match refused.and_then(|()| c.file_base.leave(post.port_waits())) {
            Ok(leave) => leave,
            Err(err) => {
                let mut out = WriteOutcome::from(zeroed(false));
                c.push_error_updates(updates, &mut out.trace, true, false, &err);
                return out;
            }
        };
        let mut ok = vec![ParamUpdate::AsOf(c.file_base.as_of())];
        ok.extend(write_ok(p));
        post.set(&mut ok);
        let name = c.file_base.open_file_name();
        let layout = NDArray::new(vec![NDDimension::new(1)], NDDataType::UInt8);
        let pool = c.pool.current();
        let result = name.and_then(|name| {
            let path = crate::driver::ndarray_driver::os_path(&name);
            PortIo::new(port, post).io(leave, |w| {
                read_file_base(w, &path, &layout, pool.pool()).map(Arc::new)
            })
        });
        let c = port.controller();
        let mut out = WriteOutcome::from(zeroed(result.is_ok()));
        return match result {
            Ok(array) => {
                c.latest_array = Some(array.clone());
                updates.append(&mut ok);
                c.push_written_updates(updates);
                c.push_full_file_name_update(updates);
                out.publish_read(array)
            }
            Err(err) => {
                // The name, and FileNumber past it, are set before the
                // open that failed (:146-155).
                c.push_error_updates(updates, &mut out.trace, true, false, &err);
                c.push_create_file_name_updates(updates);
                c.push_full_file_name_update(updates);
                let refused: ADResult<()> = Err(err);
                if let Some(ended) = abort_on_writer_abort(port, &refused) {
                    updates.extend(ended.posts);
                }
                out
            }
        };
    }
    // C frees on any write, 0 included (:855-856).
    if Some(reason) == p.free_capture {
        c.file_base.clear_capture();
        c.push_num_captured_update(updates);
        return verdict.into();
    }
    if Some(reason) != p.capture {
        return verdict.into();
    }
    if value != 0 {
        // C latches it at every start, before doCapture (:839-843).
        c.file_base.lazy_open = c.lazy_open;
    }
    c.push_as_of(updates);
    let mut out = c.check_capture(value, verdict, updates);
    // B8: capture start/stop routes through the single owner. A refused
    // start ends the running capture as well: C has set NDFileCapture 0
    // before it checks (:837).
    let started = if value != 0 && !out.settled {
        start_capture(port, updates, &mut out.trace, post)
    } else {
        post.set(updates);
        let (ended, stopped) = stop_capture(port, post);
        updates.extend(ended.into_iter().flat_map(|e| e.posts));
        stopped
    };
    if let Err(e) = started {
        let c = port.controller();
        c.push_as_of(updates);
        c.push_error_updates(updates, &mut out.trace, false, false, &e);
        out.verdict = zeroed(false);
    }
    out
}

/// The flag a C write sets back to 0 (NDPluginFile.cpp:820, :829, :854),
/// failing the write unless the status it leaves is `asynSuccess`.
fn zeroed(status_ok: bool) -> WriteVerdict<i32> {
    if status_ok {
        WriteVerdict::Accept(0)
    } else {
        WriteVerdict::Refuse {
            keep: 0,
            message: String::new(),
        }
    }
}

fn write_single<W: NDFileWriter, P: PortLock<FilePluginController<W>>>(
    port: &mut P,
    array: Arc<NDArray>,
    post: &mut dyn ParamPost,
) -> (ADResult<()>, WriteEnd) {
    let c = port.controller();
    if let Err(e) = c.file_base.count_single() {
        return (Err(e), WriteEnd::failure());
    }
    c.record(c.num_captured_set());
    let lock = &mut PortIo::new(port, post);
    NDPluginFileBase::process_array_status_io(lock, array, &mut |a| post.hand_on(a))
}

/// The lines C prints for a frame's writeFileBase ([`WriteEnd::printed`]).
fn print_write_end(trace: &mut Vec<(TraceMask, String)>, write_end: &WriteEnd) {
    trace.extend(write_end.printed().map(|l| (TraceMask::ERROR, l.clone())));
}

/// The port's side of a writer's settings: a write lands here at once, never
/// behind a file write that holds the writer (C stores the param; the writer
/// reads it at open, per frame and at close).
pub struct SettingsStore<T>(Arc<Mutex<(u64, T)>>);

impl<T> Clone for SettingsStore<T> {
    fn clone(&self) -> Self {
        Self(self.0.clone())
    }
}

impl<T> SettingsStore<T> {
    pub fn update(&self, f: impl FnOnce(&mut T)) {
        let mut store = self.0.lock();
        f(&mut store.1);
        store.0 += 1;
    }

    pub fn get<R>(&self, f: impl FnOnce(&T) -> R) -> R {
        f(&self.0.lock().1)
    }
}

/// The writer's copy of its settings, refreshed from the [`SettingsStore`]
/// only where the writer calls [`WriterSettings::refresh`].
pub struct WriterSettings<T> {
    store: SettingsStore<T>,
    cfg: T,
    seen: u64,
}

impl<T: Clone> WriterSettings<T> {
    pub fn new(cfg: T) -> Self {
        Self {
            store: SettingsStore(Arc::new(Mutex::new((0, cfg.clone())))),
            cfg,
            seen: 0,
        }
    }

    pub fn store(&self) -> SettingsStore<T> {
        self.store.clone()
    }

    pub fn refresh(&mut self) {
        let store = self.store.0.lock();
        if store.0 != self.seen {
            self.cfg = store.1.clone();
            self.seen = store.0;
        }
    }
}

impl<T> std::ops::Deref for WriterSettings<T> {
    type Target = T;

    fn deref(&self) -> &T {
        &self.cfg
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
    use crate::error::ADError;
    use crate::ndarray::{NDArray, NDDataType, NDDimension};
    use crate::plugin::file_base::NDFileOpenMode;
    use asyn_rs::param::ParamValue;
    use asyn_rs::request::ParamSetValue;
    use std::path::Path;

    /// Mock writer that records operations.
    struct MockWriter {
        opens: usize,
        /// The path of each `open_file`.
        opened: Vec<String>,
        writes: usize,
        closes: usize,
        multi: bool,
        /// Make `close_file` fail, standing in for the ENOSPC / read-only-mount
        /// close that a real writer cannot complete.
        fail_close: bool,
        /// Fail every `write_file` past this many successful ones, standing in
        /// for a volume that fills part way through a multi-frame flush.
        fail_write_after: Option<usize>,
        /// Fail only the `write_file` call with this number, from 1.
        fail_write_number: Option<usize>,
        /// Make `read_file` return `array(77)`.
        readable: bool,
        /// Make `open_file` fail with a line of the writer's own.
        fail_open: bool,
        /// What the failed open's library said beside that line.
        open_cause: Option<String>,
        /// Make `write_file` close its file and abort, as NDFileHDF5 does.
        abort_write: bool,
        /// How long each `write_file` takes.
        write_time: std::time::Duration,
        /// The last `set_num_capture`.
        num_capture: Option<i32>,
    }
    impl MockWriter {
        fn new(multi: bool) -> Self {
            Self {
                opens: 0,
                opened: Vec::new(),
                writes: 0,
                closes: 0,
                multi,
                fail_close: false,
                fail_write_after: None,
                fail_write_number: None,
                readable: false,
                fail_open: false,
                open_cause: None,
                abort_write: false,
                write_time: std::time::Duration::ZERO,
                num_capture: None,
            }
        }
    }
    impl NDFileWriter for MockWriter {
        fn open_file(&mut self, p: &Path, _m: NDFileOpenMode, _a: &NDArray) -> ADResult<()> {
            self.opens += 1;
            self.opened.push(p.display().to_string());
            if self.fail_open {
                return Err(ADError::Reported {
                    lines: vec!["Mock::openFile cannot open\n".into()],
                    message: "cannot open".into(),
                    cause: self.open_cause.clone(),
                });
            }
            Ok(())
        }
        fn write_file(&mut self, _a: &Arc<NDArray>) -> ADResult<()> {
            self.writes += 1;
            std::thread::sleep(self.write_time);
            if self.abort_write {
                return Err(ADError::Aborted(Box::new(ADError::Reported {
                    lines: vec!["Mock::writeFile Aborting\n".into()],
                    message: "aborted".into(),
                    cause: None,
                })));
            }
            if let Some(n) = self.fail_write_after {
                if self.writes > n {
                    return Err(ADError::UnsupportedConversion("disk full".into()));
                }
            }
            if self.fail_write_number == Some(self.writes) {
                return Err(ADError::UnsupportedConversion("disk full".into()));
            }
            Ok(())
        }
        fn read_file(&mut self, _pool: &crate::ndarray_pool::NDArrayPool) -> ADResult<NDArray> {
            if self.readable {
                return Ok(array(77));
            }
            Err(ADError::UnsupportedConversion("n/a".into()))
        }
        fn close_file(&mut self) -> ADResult<()> {
            self.closes += 1;
            if self.fail_close {
                return Err(ADError::UnsupportedConversion("disk full".into()));
            }
            Ok(())
        }
        fn supports_multiple_arrays(&self) -> bool {
            self.multi
        }
        fn set_num_capture(&mut self, n: i32) {
            self.num_capture = Some(n);
        }
    }

    fn array(id: i32) -> NDArray {
        let mut a = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
        a.unique_id = id;
        a
    }

    fn with_str_attr(mut a: NDArray, name: &str, val: &str) -> NDArray {
        a.attributes.add(NDAttribute::new_static(
            name,
            "",
            NDAttrSource::Driver,
            NDAttrValue::String(val.to_string()),
        ));
        a
    }

    fn with_i32_attr(mut a: NDArray, name: &str, val: i32) -> NDArray {
        a.attributes.add(NDAttribute::new_static(
            name,
            "",
            NDAttrSource::Driver,
            NDAttrValue::Int32(val),
        ));
        a
    }

    #[test]
    fn test_g9_destination_routing_skips_other_port() {
        // G9: a frame addressed to another plugin via FilePluginDestination
        // is not this plugin's; one for its port or "all" is.
        let mut c = FilePluginController::new(MockWriter::new(true));
        c.set_port_name("MYFILE");
        let required =
            |dest| c.processing_required(&with_str_attr(array(1), "FilePluginDestination", dest));
        assert!(!required("OTHER"));
        assert!(required("MYFILE"));
        assert!(required("all"));
    }

    #[test]
    fn test_g9_numeric_destination_attr_processed_not_stringified() {
        // ADC-11 parity: C `attrIsProcessingRequired` only compares a
        // *string-typed* FilePluginDestination (getValueInfo guard); a numeric
        // attribute reads as ND_ERROR and the frame is processed. The Rust port
        // must not stringify the numeric (42 -> "42") and then skip the frame.
        let mut c = FilePluginController::new(MockWriter::new(true));
        c.set_port_name("MYFILE");
        assert!(c.processing_required(&with_i32_attr(array(1), "FilePluginDestination", 42)));
    }

    #[test]
    fn test_g9_numeric_filename_attr_ignored() {
        // ADC-11 parity: C `attrFileNameSet` only adopts a string-typed
        // FilePluginFileName; a numeric attribute leaves NDFileName unchanged
        // and forces no reopen.
        let mut c = FilePluginController::new(MockWriter::new(true));
        c.set_port_name("F");
        let before = c.file_base.file_name.clone();
        let renamed =
            c.file_base
                .name_from_attributes(&with_i32_attr(array(1), "FilePluginFileName", 7));
        assert!(
            !renamed.file_name && !renamed.file_number,
            "numeric FilePluginFileName must not force a reopen"
        );
        assert_eq!(
            c.file_base.file_name, before,
            "numeric FilePluginFileName must not redefine the filename"
        );
        assert!(
            c.file_base.unposted_attr().file_name.is_none(),
            "numeric FilePluginFileName must not post a FileName param update"
        );
    }

    /// C attrFileNameSet takes FilePluginFileNumber only as NDAttrInt32
    /// (NDPluginFile.cpp:607-617): any other number names no file and leaves
    /// AutoIncrement on.
    #[test]
    fn a_file_number_attribute_names_a_file_only_as_int32() {
        let numbers = [
            NDAttrValue::Int16(7),
            NDAttrValue::UInt32(7),
            NDAttrValue::Int64(7),
            NDAttrValue::Float64(7.9),
        ];
        for value in numbers {
            let what = format!("{value:?}");
            let mut c = write_port(0, NDFileMode::Capture as i32);
            c.file_base.file_name = b"pv".to_vec();
            c.file_base.file_template = b"%s%s_%d.h5".to_vec();
            c.file_base.file_number = 3;
            c.file_base.auto_increment = true;
            c.file_base.set_num_capture(1);
            c.auto_save = true;
            c.latest_array = Some(Arc::new(array(0)));
            capture_on(&mut c);
            let mut frame = array(1);
            frame.attributes.add(NDAttribute::new_static(
                "FilePluginFileNumber",
                "",
                NDAttrSource::Driver,
                value,
            ));
            let r = c.process_array(&Arc::new(frame), &mut ());
            assert_eq!(c.writer.lock().opened, ["pv_3.h5"], "{what}");
            assert!(c.file_base.auto_increment, "{what}");
            let auto = c.params.auto_increment.unwrap();
            assert_eq!(int_update(&r.param_updates, auto), None, "{what}");
        }
    }

    #[test]
    fn test_g9_destination_compare_matches_c_attr_is_processing_required() {
        // ADC-12: replicate C `attrIsProcessingRequired` comparison exactly —
        // "all" is a 3-char prefix match and any non-empty string is compared
        // (no blanket `len <= 1 -> process`).
        let mut c = FilePluginController::new(MockWriter::new(true));
        c.set_port_name("MYFILE");
        let required =
            |dest| c.processing_required(&with_str_attr(array(1), "FilePluginDestination", dest));
        assert!(required("allfoo"));
        assert!(!required("x"));
        assert!(!required("a"));
        assert!(!required("al"));
    }

    #[test]
    fn test_g9_file_close_attribute_forces_close() {
        // G9: a FilePluginClose attribute forces an open stream to close.
        let mut c = FilePluginController::new(MockWriter::new(true));
        c.set_port_name("F");
        c.file_base.set_mode(NDFileMode::Stream);
        c.file_base.set_num_capture(10);
        c.file_base.lazy_open = true;
        let mut updates = Vec::new();
        c.process_array(&Arc::new(array(1)), &mut ()); // cache an array
        start_capture(&mut c, &mut updates, &mut Vec::new(), &mut ()).unwrap();
        let _ = &updates;
        c.process_array(&Arc::new(array(2)), &mut ()); // opens + writes
        assert!(c.file_base.is_open());

        c.process_array(
            &Arc::new(with_i32_attr(array(3), "FilePluginClose", 1)),
            &mut (),
        );
        assert!(
            !c.file_base.is_open(),
            "FilePluginClose must close the file"
        );
        assert!(!c.capture_active, "close attribute stops capture");
    }

    #[test]
    fn test_b8_capture_owner_round_trip() {
        // B8: start_capture / stop_capture own the capture state together.
        let mut c = FilePluginController::new(MockWriter::new(true));
        c.set_port_name("F");
        c.file_base.set_mode(NDFileMode::Capture);
        c.params.capture = Some(7);
        let mut updates = Vec::new();
        start_capture(&mut c, &mut updates, &mut Vec::new(), &mut ()).unwrap();
        assert!(c.capture_active);
        let (ended, stopped) = stop_capture(&mut c, &mut ());
        stopped.unwrap();
        updates.extend(ended.unwrap().posts);
        assert!(!c.capture_active);
        // CAPTURE PV updates emitted on each transition.
        assert!(!updates.is_empty());
    }

    #[test]
    fn test_b9_non_lazy_opens_eagerly_at_capture_start() {
        // B9: a non-lazy stream plugin opens the file at capture-start.
        let mut c = FilePluginController::new(MockWriter::new(true));
        c.set_port_name("F");
        c.file_base.set_mode(NDFileMode::Stream);
        c.lazy_open = false;
        c.process_array(&Arc::new(array(1)), &mut ()); // cache a frame for the layout
        let mut updates = Vec::new();
        start_capture(&mut c, &mut updates, &mut Vec::new(), &mut ()).unwrap();
        assert!(
            c.file_base.is_open(),
            "non-lazy stream opens at capture start"
        );
        assert_eq!(c.writer.lock().opens, 1);
    }

    #[test]
    fn test_b9_lazy_defers_open_to_first_frame() {
        let mut c = FilePluginController::new(MockWriter::new(true));
        c.set_port_name("F");
        c.file_base.set_mode(NDFileMode::Stream);
        c.file_base.set_num_capture(10);
        c.file_base.lazy_open = true;
        c.process_array(&Arc::new(array(1)), &mut ());
        let mut updates = Vec::new();
        start_capture(&mut c, &mut updates, &mut Vec::new(), &mut ()).unwrap();
        assert!(
            !c.file_base.is_open(),
            "lazy stream does NOT open at capture start"
        );
        c.process_array(&Arc::new(array(2)), &mut ());
        assert!(c.file_base.is_open(), "lazy stream opens on first frame");
    }

    #[test]
    fn test_g12_capture_mode_validates_frames() {
        // G12: Capture mode rejects frames of mismatched dimensions.
        let mut c = FilePluginController::new(MockWriter::new(true));
        c.set_port_name("F");
        c.file_base.set_mode(NDFileMode::Capture);
        c.file_base.set_num_capture(10);
        c.latest_array = Some(Arc::new(array(0)));
        let mut updates = Vec::new();
        start_capture(&mut c, &mut updates, &mut Vec::new(), &mut ()).unwrap();

        c.process_array(&Arc::new(array(1)), &mut ()); // as the array before the capture
        assert_eq!(c.file_base.num_captured(), 1);

        // Mismatched frame: different dimension size → rejected.
        let mut big = NDArray::new(vec![NDDimension::new(8)], NDDataType::UInt8);
        big.unique_id = 2;
        c.process_array(&Arc::new(big), &mut ());
        assert_eq!(c.file_base.num_captured(), 1, "mismatched frame rejected");

        // Matching frame: accepted.
        c.process_array(&Arc::new(array(3)), &mut ());
        assert_eq!(c.file_base.num_captured(), 2);
    }

    /// D6: `ReadFile` on a truncated or malformed file must still close the
    /// writer it opened, or every attempt leaks another open handle and leaves
    /// `current_path` set for the next Single-mode write to run against.
    #[test]
    fn read_file_closes_the_writer_when_the_read_fails() {
        let mut c = FilePluginController::new(MockWriter::new(false));
        c.set_port_name("F");
        c.params.read_file = Some(9);

        // MockWriter::read_file always fails, standing in for the malformed file.
        c.write_int32(9, 1, WriteVerdict::Accept(1), &mut ());

        assert_eq!(c.writer.lock().opens, 1);
        assert_eq!(
            c.writer.lock().closes,
            1,
            "a failed read must still close the file it opened"
        );
    }

    /// D3: `stop_capture` owns the whole B8 transition, so a failing
    /// `close_stream` must not leave `capture_active` set — the error is
    /// reported, the state still moves.
    #[test]
    fn stop_capture_clears_capture_active_when_the_close_fails() {
        let mut c = FilePluginController::new(MockWriter::new(true));
        c.set_port_name("F");
        c.params.capture = Some(7);
        c.file_base.set_mode(NDFileMode::Stream);
        c.file_base.set_num_capture(0);
        c.process_array(&Arc::new(array(1)), &mut ());

        let mut updates = Vec::new();
        start_capture(&mut c, &mut updates, &mut Vec::new(), &mut ()).unwrap();
        assert!(c.capture_active);
        assert!(c.file_base.is_open());

        c.writer.lock().fail_close = true;
        let (ended, stopped) = stop_capture(&mut c, &mut ());
        assert!(stopped.is_err(), "the close failure is still reported");
        assert!(
            !c.capture_active,
            "capture state must not latch on a failed close"
        );
        assert!(
            ended.unwrap().posts.iter().any(|u| matches!(
                u,
                ParamUpdate::Int32 {
                    reason: 7,
                    value: 0,
                    ..
                }
            )),
            "CAPTURE=0 must still be posted"
        );
    }

    /// D3, the operator-visible path: `caput Capture 0` with a failing stream
    /// close must leave `Capture_RBV` at 0, not latched at 1.
    #[test]
    fn capture_off_param_write_reports_error_with_capture_rbv_cleared() {
        let mut c = FilePluginController::new(MockWriter::new(true));
        c.set_port_name("F");
        c.params.capture = Some(7);
        c.file_base.set_mode(NDFileMode::Stream);
        c.file_base.set_num_capture(0);
        c.process_array(&Arc::new(array(1)), &mut ());

        c.write_int32(7, 1, WriteVerdict::Accept(1), &mut ());
        assert!(c.capture_active);

        c.writer.lock().fail_close = true;
        let out = c.write_int32(7, 0, WriteVerdict::Accept(0), &mut ());
        assert!(!c.capture_active);
        assert_eq!(
            side_int(&out, 7),
            Some(0),
            "Capture_RBV must read 0 after the failed close"
        );
    }

    #[test]
    fn test_b17_write_mode_switch_closes_open_stream() {
        // B17: switching WriteMode mid-stream closes the open file.
        let mut c = FilePluginController::new(MockWriter::new(true));
        c.set_port_name("F");
        c.file_base.set_mode(NDFileMode::Stream);
        c.file_base.set_num_capture(10);
        c.params.write_mode = Some(5);
        c.lazy_open = false;
        c.process_array(&Arc::new(array(1)), &mut ());
        let mut updates = Vec::new();
        start_capture(&mut c, &mut updates, &mut Vec::new(), &mut ()).unwrap();
        assert!(c.file_base.is_open());

        // Switch to Capture mode while a stream is open.
        let mode = NDFileMode::Capture as i32;
        c.write_int32(5, mode, WriteVerdict::Accept(mode), &mut ());
        assert!(
            !c.file_base.is_open(),
            "mode switch must close the open stream"
        );
        assert!(!c.capture_active);
    }

    /// The mode put is the mode frames are then saved in, whatever closing the
    /// running Stream file returned.
    #[test]
    fn a_write_mode_switch_stores_the_mode_whatever_the_close_returns() {
        for mode in [NDFileMode::Single, NDFileMode::Capture] {
            for (capturing, fail_close) in [(false, false), (true, false), (true, true)] {
                for auto_save in [false, true] {
                    let what = format!("{mode:?} {capturing} {fail_close} {auto_save}");
                    let mut c = write_port(0, NDFileMode::Stream as i32);
                    c.auto_save = auto_save;
                    c.latest_array = Some(Arc::new(array(0)));
                    if capturing {
                        capture_on(&mut c);
                    }
                    c.writer.lock().fail_close = fail_close;
                    let put = mode as i32;
                    let reason = c.params.write_mode.unwrap();
                    let out = c.write_int32(reason, put, WriteVerdict::Accept(put), &mut ());
                    c.writer.lock().fail_close = false;

                    assert_eq!(out.verdict.kept(), put, "{what}");
                    assert_eq!(c.file_base.mode(), mode, "{what}");
                    assert!(!c.capture_active && !c.file_base.is_open(), "{what}");
                    let status = c.params.write_status.unwrap();
                    assert_eq!(side_int(&out, status), fail_close.then_some(1), "{what}");
                    assert_eq!(message(&c, &out).is_some(), fail_close, "{what}");

                    for id in 1..=3 {
                        c.process_array(&Arc::new(array(id)), &mut ());
                    }
                    let saved = if auto_save && mode == NDFileMode::Single {
                        3
                    } else {
                        0
                    };
                    assert_eq!(c.writer.lock().writes, saved, "{what}");
                }
            }
        }
    }

    /// C buffers a Capture frame only while NumCaptured < NumCapture and ends
    /// the capture once they are equal (NDPluginFile.cpp:756-768), so
    /// NumCapture 0 buffers nothing and ends on the first frame; with AutoSave
    /// that frame's writeFileBase finds the buffer empty (:270-276).
    #[test]
    fn capture_with_num_capture_zero_ends_on_the_first_frame() {
        for auto_save in [false, true] {
            let mut c = capture_controller(true);
            c.file_base.set_num_capture(0);
            c.auto_save = auto_save;
            let r = c.process_array(&Arc::new(array(1)), &mut ());
            assert_eq!(c.file_base.num_captured(), 0, "autosave {auto_save}");
            assert_eq!(c.writer.lock().opens, 0, "autosave {auto_save}");
            assert!(!c.capture_active, "autosave {auto_save}");
            let status = int_update(&r.param_updates, WRITE_STATUS);
            assert_eq!(status, auto_save.then_some(1), "autosave {auto_save}");
            let lines: Vec<&str> = r.trace.iter().map(|(_, l)| l.as_str()).collect();
            let want: &[&str] = if auto_save {
                &["NDPluginFile::writeFileBase: ERROR, capture buffer is empty\n"]
            } else {
                &[]
            };
            assert_eq!(lines, want, "autosave {auto_save}");
        }
    }

    /// C hands the writer NumCapture as the int it is (NDPluginFile.cpp:228,
    /// NDFileHDF5.cpp:187), and a Stream with a negative one never ends (:780).
    #[test]
    fn a_negative_num_capture_reaches_the_writer_signed() {
        let mut c = write_port(0, NDFileMode::Stream as i32);
        c.store_int32(
            c.params.num_capture.unwrap(),
            WriteVerdict::Accept(-1).into(),
        );
        c.latest_array = Some(Arc::new(array(1)));
        capture_on(&mut c);
        for id in 1..=3 {
            c.process_array(&Arc::new(array(id)), &mut ());
        }
        assert_eq!(c.writer.lock().num_capture, Some(-1));
        assert_eq!(c.file_base.num_captured(), 3);
        assert!(c.capture_active);
    }

    /// The controller keeps the frame it was handed, as C's `pArray->reserve()`
    /// does (NDPluginFile.cpp:744); it never copies the data.
    #[test]
    fn the_latest_array_is_the_input_arc_itself() {
        let mut c = FilePluginController::new(MockWriter::new(true));
        c.set_port_name("F");
        let input = Arc::new(array(1));
        c.process_array(&input, &mut ());
        assert!(Arc::ptr_eq(c.latest_array.as_ref().unwrap(), &input));
    }

    #[test]
    fn stream_mode_publishes_num_captured_per_frame() {
        // C++ NDPluginFile::processCallbacks sets NDFileNumCaptured after
        // every successful stream write. With NumCapture=0 (unbounded — the
        // ophyd-async writer convention) the target-reached branch never
        // runs, so a per-frame update is the only way NumCaptured_RBV moves.
        let mut c = FilePluginController::new(MockWriter::new(true));
        c.set_port_name("F");
        c.params.num_captured = Some(42);
        c.file_base.set_mode(NDFileMode::Stream);
        c.file_base.set_num_capture(0);
        let mut updates = Vec::new();
        c.process_array(&Arc::new(array(1)), &mut ()); // latest_array for the eager open
        start_capture(&mut c, &mut updates, &mut Vec::new(), &mut ()).unwrap();
        for (id, expected) in [(2, 1), (3, 2)] {
            let r = c.process_array(&Arc::new(array(id)), &mut ());
            let published = r.param_updates.iter().find_map(|u| match u {
                ParamUpdate::Int32 {
                    reason: 42, value, ..
                } => Some(*value),
                _ => None,
            });
            assert_eq!(
                published,
                Some(expected),
                "frame {id}: NUM_CAPTURED update missing or wrong"
            );
        }
    }

    /// C counts a frame it saves, buffers or streams, whether or not the
    /// write then fails, and sets ArrayCounter back for any other
    /// (NDPluginFile.cpp:727-731, :749-781, :789).
    #[test]
    fn a_file_plugin_counts_the_frames_c_counts() {
        let small = || NDArray::new(vec![NDDimension::new(2)], NDDataType::UInt8);
        for (what, mode, auto_save, capture, fail, frame, counted) in [
            (
                "single autosave",
                NDFileMode::Single,
                true,
                false,
                false,
                array(1),
                true,
            ),
            (
                "single autosave failing",
                NDFileMode::Single,
                true,
                false,
                true,
                array(1),
                true,
            ),
            (
                "single",
                NDFileMode::Single,
                false,
                false,
                false,
                array(1),
                false,
            ),
            (
                "capture buffered",
                NDFileMode::Capture,
                false,
                true,
                false,
                array(1),
                true,
            ),
            (
                "capture invalid",
                NDFileMode::Capture,
                false,
                true,
                false,
                small(),
                false,
            ),
            (
                "capture idle",
                NDFileMode::Capture,
                true,
                false,
                false,
                array(1),
                false,
            ),
            (
                "stream",
                NDFileMode::Stream,
                false,
                true,
                false,
                array(1),
                true,
            ),
            (
                "stream failing",
                NDFileMode::Stream,
                false,
                true,
                true,
                array(1),
                true,
            ),
            (
                "stream idle",
                NDFileMode::Stream,
                false,
                false,
                false,
                array(1),
                false,
            ),
        ] {
            let mut c = capture_controller(true);
            c.file_base.set_mode(mode);
            c.file_base.set_num_capture(5);
            c.auto_save = auto_save;
            c.capture_active = capture;
            // The first frame sets the dims a later one is checked against.
            c.process_array(&Arc::new(array(0)), &mut ());
            c.writer.lock().fail_write_after = fail.then_some(0);
            let r = c.process_array(&Arc::new(frame), &mut ());
            assert_eq!(r.counted, counted, "{what}");
        }
    }

    /// The value the parameter library would end up holding for `reason`:
    /// the LAST update in the cycle wins, exactly as repeated
    /// `setIntegerParam` calls do before a single `callParamCallbacks`.
    fn int_update(updates: &[ParamUpdate], reason: usize) -> Option<i32> {
        updates.iter().rev().find_map(|u| match u {
            ParamUpdate::Int32 {
                reason: r, value, ..
            } if *r == reason => Some(*value),
            _ => None,
        })
    }

    /// `int_update` for a frame's updates reaching the port now, after the
    /// writes made so far.
    fn int_stored(updates: &[ParamUpdate], reason: usize) -> Option<i32> {
        ParamUpdate::param_sets(updates)
            .filter_map(|set| match set {
                ParamSetValue::Value {
                    reason: r,
                    value: ParamValue::Int32(v),
                    ..
                } if r == reason => Some(v),
                ParamSetValue::ValueAsOf {
                    reason: r,
                    addr,
                    value: ParamValue::Int32(v),
                    as_of,
                } if r == reason && as_of.stands(r, addr) => Some(v),
                _ => None,
            })
            .last()
    }

    /// Each setting put is recorded, so a frame's older set of it is dropped.
    #[test]
    fn a_setting_put_outranks_every_set_before_it() {
        let mut c = write_port(0, NDFileMode::Single as i32);
        let p = c.params;
        for (name, reason) in [
            ("FileNumber", p.file_number),
            ("AutoIncrement", p.auto_increment),
            ("AutoSave", p.auto_save),
            ("WriteMode", p.write_mode),
            ("NumCapture", p.num_capture),
            ("LazyOpen", p.lazy_open),
            ("DeleteDriverFile", p.delete_driver_file),
        ] {
            let (before, reason) = (c.file_base.as_of(), reason.unwrap());
            assert!(before.stands(reason, 0), "{name}");
            c.store_int32(reason, WriteVerdict::Accept(1).into());
            assert!(!before.stands(reason, 0), "{name}");
            assert!(c.file_base.as_of().stands(reason, 0), "{name}");
        }
        for (name, reason, sets) in [
            ("FilePath", p.file_path, p.file_path),
            ("FilePathExists", p.file_path, p.file_path_exists),
            ("FileName", p.file_name, p.file_name),
            ("FileTemplate", p.file_template, p.file_template),
            ("TempSuffix", p.file_temp_suffix, p.file_temp_suffix),
        ] {
            let (before, sets) = (c.file_base.as_of(), sets.unwrap());
            c.store_octet(reason.unwrap(), b"x");
            assert!(!before.stands(sets, 0), "{name}");
            assert!(c.file_base.as_of().stands(sets, 0), "{name}");
        }
    }

    /// `int_update` for the side params a write stores.
    fn side_int<T>(out: &WriteOutcome<T>, reason: usize) -> Option<i32> {
        out.side.iter().rev().find_map(|s| match s {
            super::super::runtime::SideParam::Int32 {
                reason: r, value, ..
            } if *r == reason => Some(*value),
            _ => None,
        })
    }

    const NUM_CAPTURED: usize = 61;
    const WRITE_STATUS: usize = 62;
    const FILE_NUMBER: usize = 63;
    const PATH_EXISTS: usize = 64;
    const WRITE_FILE: usize = 65;

    fn capture_controller(multi: bool) -> FilePluginController<MockWriter> {
        let mut c = FilePluginController::new(MockWriter::new(multi));
        c.set_port_name("F");
        c.params.num_captured = Some(NUM_CAPTURED);
        c.params.write_status = Some(WRITE_STATUS);
        c.params.file_number = Some(FILE_NUMBER);
        c.params.file_path_exists = Some(PATH_EXISTS);
        c.params.write_file = Some(WRITE_FILE);
        c.file_base.set_mode(NDFileMode::Capture);
        // The single-image arm burns a file number per name it makes, which
        // is what makes NDFileNumber_RBV stale after a partial flush.
        c.file_base.auto_increment = true;
        c.auto_save = true;
        c.capture_active = true;
        // The frame doCapture(1) registers (NDPluginFile.cpp:470).
        c.file_base.register_init_frame(Some(&array(0)));
        c
    }

    /// C's single-image flush tries every frame under its own name and frees
    /// the buffer however it ends (NDPluginFile.cpp:288-325), so a writer
    /// failing frames 3 and 4 of 4 leaves NumCaptured 0, four numbers burnt
    /// and the failure standing.
    #[test]
    fn a_failed_single_image_flush_frees_the_buffer() {
        let mut c = capture_controller(false);
        c.file_base.set_num_capture(4);
        c.writer.lock().fail_write_after = Some(2);
        let first_number = c.file_base.file_number;

        let mut last = ProcessResult::empty();
        for id in 1..=4 {
            last = c.process_array(&Arc::new(array(id)), &mut ());
        }

        assert_eq!(c.writer.lock().writes, 4, "C writes past the failure");
        assert_eq!(c.file_base.num_captured(), 0);
        assert_eq!(int_update(&last.param_updates, NUM_CAPTURED), Some(0));
        assert_eq!(
            int_update(&last.param_updates, FILE_NUMBER),
            Some(first_number + 4),
            "every name made burns a number, the failed frames' included \
             (asynNDArrayDriver.cpp:216-218)"
        );
        assert_eq!(int_update(&last.param_updates, WRITE_STATUS), Some(1));
    }

    /// C checks the path only where `createFileName` names a file
    /// (asynNDArrayDriver.cpp:203), so a buffered frame and the flush's
    /// WriteFile post (NDPluginFile.cpp:278-279) carry no FilePathExists, and
    /// each flushed frame's post (:320) carries its open's check, the failed
    /// ones' included, as does the error exit.
    #[test]
    fn a_capture_flush_posts_the_path_check_of_each_open() {
        let mut c = capture_controller(false);
        c.file_base.file_path = std::env::temp_dir().display().to_string().into();
        c.file_base.set_num_capture(4);
        c.writer.lock().fail_write_after = Some(2);

        for id in 1..=3 {
            let r = c.process_array(&Arc::new(array(id)), &mut ());
            assert_eq!(int_update(&r.param_updates, PATH_EXISTS), None, "{id}");
        }
        let mut posts = Vec::new();
        let r = c.process_array(&Arc::new(array(4)), &mut posts);

        assert_eq!(int_update(&posts[0], PATH_EXISTS), None);
        assert_eq!(posts.len(), 5);
        for frame in &posts[1..] {
            assert_eq!(int_update(frame, PATH_EXISTS), Some(1));
        }
        assert_eq!(int_update(&r.param_updates, PATH_EXISTS), Some(1));
    }

    /// C `checkPath` returns before NDFilePathExists on an empty FilePath
    /// (asynNDArrayDriver.cpp:105), so a frame written with no path leaves
    /// FilePathExists_RBV undefined.
    #[test]
    fn an_empty_file_path_does_not_define_file_path_exists() {
        let mut c = capture_controller(false);
        c.params.file_path = Some(66);
        c.store_octet(66, b"");
        let r = c.process_array(&Arc::new(array(1)), &mut ());
        assert_eq!(int_update(&r.param_updates, PATH_EXISTS), None);
    }

    /// C sets FilePathExists only in `checkPath`, at `createFileName` and at
    /// a FilePath write (asynNDArrayDriver.cpp:203, :530), so a frame
    /// streamed into an open file leaves the FilePath write's value standing.
    #[test]
    fn a_stream_frame_into_an_open_file_keeps_the_file_path_writes_check() {
        let mut c = FilePluginController::new(MockWriter::new(true));
        c.set_port_name("F");
        c.params.file_path = Some(66);
        c.params.file_path_exists = Some(PATH_EXISTS);
        c.file_base.set_mode(NDFileMode::Stream);
        c.file_base.set_num_capture(0);
        c.capture_active = true;
        c.store_octet(66, std::env::temp_dir().display().to_string().as_bytes());
        let r = c.process_array(&Arc::new(array(1)), &mut ());
        assert_eq!(int_update(&r.param_updates, PATH_EXISTS), Some(1));

        // The port's FilePath write has set FilePathExists 0 (base_octet).
        c.store_octet(66, b"/adcore-no-such-dir-for-path-exists/");
        let r = c.process_array(&Arc::new(array(2)), &mut ());
        assert_eq!(c.writer.lock().opens, 1, "the second frame opens nothing");
        assert_ne!(int_update(&r.param_updates, PATH_EXISTS), Some(1));
    }

    /// A formerly-bypassing exit: the Stream close ran its own
    /// `return ProcessResult::sink(..)` past the tail, so the
    /// `NDFileNumCaptured` this cycle had already published for the frame that
    /// DID reach disk went with it.
    #[test]
    fn a_failed_stream_close_keeps_the_count_the_same_cycle_published() {
        let mut c = FilePluginController::new(MockWriter::new(true));
        c.set_port_name("F");
        c.params.num_captured = Some(NUM_CAPTURED);
        c.params.write_status = Some(WRITE_STATUS);
        c.file_base.set_mode(NDFileMode::Stream);
        c.file_base.set_num_capture(1);
        c.capture_active = true;
        c.writer.lock().fail_close = true;

        let r = c.process_array(&Arc::new(array(1)), &mut ());

        assert_eq!(
            int_update(&r.param_updates, NUM_CAPTURED),
            Some(1),
            "the frame reached disk before the close failed"
        );
        assert_eq!(
            int_update(&r.param_updates, WRITE_STATUS),
            Some(1),
            "the close failure is still reported"
        );
    }

    /// The control-plane twin of `a_failed_single_image_flush_frees_the_buffer`:
    /// a manual `WriteFile` frees the buffer the same way, and its error exit
    /// publishes the count.
    #[test]
    fn a_failed_manual_write_republishes_the_capture_count() {
        let mut c = capture_controller(false);
        c.file_base.set_num_capture(10); // short of it: buffered, never written
        for id in 1..=4 {
            c.process_array(&Arc::new(array(id)), &mut ());
        }
        assert_eq!(c.file_base.num_captured(), 4, "all four are buffered");

        c.writer.lock().fail_write_after = Some(2);
        let out = c.write_int32(WRITE_FILE, 1, WriteVerdict::Accept(1), &mut ());

        assert_eq!(c.writer.lock().writes, 4, "C writes past the failure");
        assert_eq!(side_int(&out, NUM_CAPTURED), Some(0));
        assert_eq!(side_int(&out, WRITE_STATUS), Some(1));
    }

    /// A multi-array flush frees the buffer and posts NumCaptured 0 however
    /// it ends, a failed open or write included (NDPluginFile.cpp:282, :325,
    /// freeCaptureBuffer); the writer is not called past the failing frame
    /// (:295).
    #[test]
    fn a_failed_multi_array_flush_frees_the_buffer() {
        for fail_open in [false, true] {
            let mut c = capture_controller(true);
            c.file_base.set_num_capture(10); // short of it: buffered, never written
            for id in 1..=3 {
                c.process_array(&Arc::new(array(id)), &mut ());
            }
            c.writer.lock().fail_write_after = Some(1);
            c.writer.lock().fail_open = fail_open;
            let out = c.write_int32(WRITE_FILE, 1, WriteVerdict::Accept(1), &mut ());
            assert_eq!(
                side_int(&out, WRITE_STATUS),
                Some(1),
                "open fails: {fail_open}"
            );
            assert_eq!(
                side_int(&out, NUM_CAPTURED),
                Some(0),
                "open fails: {fail_open}"
            );
            assert_eq!(c.file_base.num_captured(), 0, "open fails: {fail_open}");
            let writes = if fail_open { 0 } else { 2 };
            assert_eq!(c.writer.lock().writes, writes, "open fails: {fail_open}");
        }
    }

    /// C ends the capture once the target is met whatever writeFileBase
    /// returned (NDPluginFile.cpp:762-768), so a failed autosave flush does
    /// not leave the next NumCapture frames to be captured as a second run.
    #[test]
    fn a_failed_autosave_capture_flush_ends_the_capture() {
        const CAPTURE: usize = 66;
        for multi in [true, false] {
            let mut c = capture_controller(multi);
            c.params.capture = Some(CAPTURE);
            c.file_base.set_num_capture(2);
            c.writer.lock().fail_write_after = Some(0);
            c.process_array(&Arc::new(array(1)), &mut ());
            let r = c.process_array(&Arc::new(array(2)), &mut ());
            assert_eq!(int_update(&r.param_updates, WRITE_STATUS), Some(1));
            assert_eq!(
                int_update(&r.param_updates, CAPTURE),
                Some(0),
                "multi {multi}"
            );
            assert!(!c.capture_active, "multi {multi}");
            c.process_array(&Arc::new(array(3)), &mut ());
            assert_eq!(c.file_base.num_captured(), 0, "multi {multi}");
        }
    }

    fn num_captured_posts(posts: &[Vec<ParamUpdate>]) -> Vec<Option<i32>> {
        posts.iter().map(|p| int_update(p, NUM_CAPTURED)).collect()
    }

    fn num_captured_sets(updates: &[ParamUpdate]) -> Vec<i32> {
        updates
            .iter()
            .filter_map(|u| match u {
                ParamUpdate::Int32 {
                    reason: NUM_CAPTURED,
                    value,
                    ..
                } => Some(*value),
                _ => None,
            })
            .collect()
    }

    /// C posts what the callback has set with WriteFile 1 in one
    /// callParamCallbacks, then NumCaptured counted down per frame of the
    /// capture flush (NDPluginFile.cpp:278-279, :315-321), so a monitor sees
    /// 3 2 1 0, and nothing after the flush sets it back to 3.
    #[test]
    fn an_autosave_capture_flush_posts_num_captured_per_frame() {
        for multi in [true, false] {
            let mut c = capture_controller(multi);
            c.file_base.set_num_capture(3);
            let mut posts = Vec::new();
            c.process_array(&Arc::new(array(1)), &mut posts);
            c.process_array(&Arc::new(array(2)), &mut posts);
            assert!(posts.is_empty(), "multi {multi}");
            let r = c.process_array(&Arc::new(array(3)), &mut posts);
            assert_eq!(
                num_captured_posts(&posts),
                [Some(3), Some(2), Some(1), Some(0)],
                "multi {multi}"
            );
            assert_eq!(int_update(&posts[0], WRITE_FILE), Some(1), "multi {multi}");
            assert_eq!(num_captured_sets(&r.param_updates), [0], "multi {multi}");
        }
    }

    /// One sequence of what a port sees: a callParamCallbacks, or a frame
    /// handed to endProcessCallbacks.
    #[derive(Debug, PartialEq)]
    enum Step {
        Post,
        Frame(i32),
    }

    #[derive(Debug, Default)]
    struct Log(Vec<Step>);

    impl ParamPost for Log {
        fn post(&mut self, _updates: Vec<ParamUpdate>) {
            self.0.push(Step::Post);
        }
        fn hand_on(&mut self, array: &Arc<NDArray>) {
            self.0.push(Step::Frame(array.unique_id));
        }
    }

    fn frames(log: &Log) -> Vec<i32> {
        log.0
            .iter()
            .filter_map(|s| match s {
                Step::Frame(id) => Some(*id),
                Step::Post => None,
            })
            .collect()
    }

    /// C hands each frame whose write ran to endProcessCallbacks: a
    /// multi-array flush stops after the failed write, a single-image one
    /// tries every frame, and a frame whose file never opened goes nowhere
    /// (NDPluginFile.cpp:288-322).
    #[test]
    fn a_capture_flush_hands_on_the_frames_it_wrote() {
        for (multi, fail_write, fail_open, handed_on) in [
            (true, None, false, vec![1, 2, 3]),
            (true, Some(2), false, vec![1, 2]),
            (false, Some(2), false, vec![1, 2, 3]),
            (true, None, true, vec![]),
            (false, None, true, vec![]),
        ] {
            let case = format!("multi {multi} fail_write {fail_write:?} fail_open {fail_open}");
            let mut c = capture_controller(multi);
            c.writer.lock().fail_write_number = fail_write;
            c.writer.lock().fail_open = fail_open;
            c.file_base.set_num_capture(3);
            let mut log = Log::default();
            for id in 1..3 {
                c.process_array(&Arc::new(array(id)), &mut log);
                assert!(frames(&log).is_empty(), "{case}");
            }
            let r = c.process_array(&Arc::new(array(3)), &mut log);
            assert_eq!(frames(&log), handed_on, "{case}");
            assert!(r.output_arrays.is_empty(), "{case}");
        }
    }

    /// C's capture loop writes frame N, hands it to endProcessCallbacks,
    /// then posts NumCaptured for it (NDPluginFile.cpp:296-321), so a
    /// downstream plugin has frame N before a monitor sees its count, in
    /// the frame callback and in a WriteFile write alike.
    #[test]
    fn a_capture_flush_hands_each_frame_on_before_its_post() {
        let order = vec![
            Step::Post,
            Step::Frame(1),
            Step::Post,
            Step::Frame(2),
            Step::Post,
            Step::Frame(3),
            Step::Post,
        ];
        for autosave in [true, false] {
            let mut c = capture_controller(true);
            c.auto_save = autosave;
            c.file_base.set_num_capture(3);
            let mut log = Log::default();
            for id in 1..=2 {
                c.process_array(&Arc::new(array(id)), &mut log);
            }
            if autosave {
                c.process_array(&Arc::new(array(3)), &mut log);
            } else {
                c.process_array(&Arc::new(array(3)), &mut log);
                let write_file = c.params.write_file.unwrap();
                c.write_int32(write_file, 1, WriteVerdict::Accept(1), &mut log);
            }
            assert_eq!(log.0, order, "autosave {autosave}");
        }
    }

    /// A single image or a streamed frame goes on once its file opened,
    /// whether or not the write then failed (NDPluginFile.cpp:244-252,
    /// :335-349).
    #[test]
    fn a_saved_or_streamed_frame_is_handed_on_once_its_file_opened() {
        for (mode, fail_write, fail_open, handed_on) in [
            (NDFileMode::Single, false, false, vec![5]),
            (NDFileMode::Single, true, false, vec![5]),
            (NDFileMode::Single, false, true, vec![]),
            (NDFileMode::Stream, false, false, vec![5]),
            (NDFileMode::Stream, true, false, vec![5]),
            (NDFileMode::Stream, false, true, vec![]),
        ] {
            let case = format!("{mode:?} fail_write {fail_write} fail_open {fail_open}");
            let mut c = FilePluginController::new(MockWriter::new(true));
            c.set_port_name("F");
            c.file_base.set_mode(mode);
            c.auto_save = true;
            c.capture_active = true;
            c.writer.lock().fail_write_number = fail_write.then_some(1);
            c.writer.lock().fail_open = fail_open;
            let mut log = Log::default();
            let r = c.process_array(&Arc::new(array(5)), &mut log);
            assert_eq!(frames(&log), handed_on, "{case}");
            assert!(r.output_arrays.is_empty(), "{case}");
        }
    }

    /// WriteFile posts WriteFile 1, writes, then hands on what it wrote with
    /// no beginProcessCallbacks to count it, before its final post
    /// (NDPluginFile.cpp:239-252, :801-820).
    #[test]
    fn write_file_hands_on_the_frame_it_wrote() {
        let mut c = write_port(0, 0);
        c.auto_save = false;
        let frame = Arc::new(array(9));
        let mut log = Log::default();
        c.process_array(&frame, &mut log);
        assert!(log.0.is_empty());
        let write_file = c.params.write_file.unwrap();
        let out = c.write_int32(write_file, 1, WriteVerdict::Accept(1), &mut log);
        assert_eq!(log.0, [Step::Post, Step::Frame(9)]);
        assert_eq!(out.publish, crate::plugin::runtime::Published::Nothing);
    }

    /// An empty capture buffer refuses before WriteFile 1 (NDPluginFile.cpp:
    /// 270-276), so nothing is posted until the callback ends.
    #[test]
    fn an_empty_capture_flush_posts_nothing_before_the_callback_ends() {
        let mut c = capture_controller(true);
        c.file_base.set_num_capture(0);
        let mut posts = Vec::new();
        let r = c.process_array(&Arc::new(array(1)), &mut posts);
        assert!(posts.is_empty());
        assert_eq!(int_update(&r.param_updates, WRITE_STATUS), Some(1));
    }

    /// A failed frame still counts: a single-image flush opens per frame and
    /// counts each (NDPluginFile.cpp:292-318); a multi-array flush counts
    /// past a failed write, and counts none when its file never opened.
    #[test]
    fn a_failed_capture_flush_still_counts_num_captured_down() {
        for (multi, fail_open, counted) in [
            (true, false, vec![Some(2), Some(1), Some(0)]),
            (false, false, vec![Some(2), Some(1), Some(0)]),
            (false, true, vec![Some(2), Some(1), Some(0)]),
            (true, true, vec![]),
        ] {
            let mut c = capture_controller(multi);
            c.file_base.set_num_capture(3);
            c.writer.lock().fail_write_after = Some(1);
            c.writer.lock().fail_open = fail_open;
            c.process_array(&Arc::new(array(1)), &mut ());
            c.process_array(&Arc::new(array(2)), &mut ());
            let mut posts = Vec::new();
            let r = c.process_array(&Arc::new(array(3)), &mut posts);
            let case = format!("multi {multi} fail_open {fail_open}");
            assert_eq!(num_captured_posts(&posts[1..]), counted, "{case}");
            assert_eq!(
                int_update(&r.param_updates, NUM_CAPTURED),
                Some(0),
                "{case}"
            );
        }
    }

    /// A flushed frame's failure is set and printed with that frame's
    /// post. A single-image frame sets OK or Error as its open, write and
    /// close go (NDPluginFile.cpp:41-42, :144-145, :308-309), so the flush
    /// ends on the last frame's; a multi-array frame sets only its write's
    /// failure (:302-313).
    #[test]
    fn a_capture_flush_posts_each_frames_write_status() {
        const WRITE_MESSAGE: usize = 66;
        let message = |updates: &[ParamUpdate]| {
            updates.iter().rev().find_map(|u| match u {
                ParamUpdate::Octet {
                    reason: WRITE_MESSAGE,
                    value,
                    ..
                } => Some(String::from_utf8(value.clone()).unwrap()),
                _ => None,
            })
        };
        let failed = Some("Error writing file, status=3".to_string());
        let ok = Some(String::new());
        for (multi, statuses, messages, last) in [
            (
                false,
                [Some(0), Some(1), Some(0)],
                [ok.clone(), failed.clone(), ok.clone()],
                0,
            ),
            (true, [None, Some(1), None], [None, failed.clone(), None], 1),
        ] {
            let mut c = capture_controller(multi);
            c.params.write_message = Some(WRITE_MESSAGE);
            c.file_base.set_num_capture(3);
            c.writer.lock().fail_write_number = Some(2);
            c.process_array(&Arc::new(array(1)), &mut ());
            c.process_array(&Arc::new(array(2)), &mut ());
            let mut posts = Vec::new();
            let r = c.process_array(&Arc::new(array(3)), &mut posts);
            let frames = &posts[1..];
            assert_eq!(
                frames
                    .iter()
                    .map(|p| int_update(p, WRITE_STATUS))
                    .collect::<Vec<_>>(),
                statuses,
                "multi {multi}"
            );
            assert_eq!(
                frames.iter().map(|p| message(p)).collect::<Vec<_>>(),
                messages,
                "multi {multi}"
            );
            assert_eq!(
                int_update(&r.param_updates, WRITE_STATUS),
                Some(last),
                "multi {multi}"
            );
            let lines: Vec<&str> = r
                .trace
                .iter()
                .map(|(_, l)| l.as_str())
                .filter(|l| l.contains("Error writing file"))
                .collect();
            assert_eq!(
                lines,
                ["NDPluginFile::writeFileBase Error writing file, status=3\n"],
                "multi {multi}: printed once"
            );
        }
    }

    /// The first post after an open carries the FileNumber it left and its
    /// FullFileName (asynNDArrayDriver.cpp:216-219, NDPluginFile.cpp:51,
    /// :321): every frame's single-image, the first's for a multi-array file.
    #[test]
    fn a_capture_flush_posts_each_frames_file_name() {
        const FULL_FILE_NAME: usize = 67;
        let name = |updates: &[ParamUpdate]| {
            updates.iter().rev().find_map(|u| match u {
                ParamUpdate::Octet {
                    reason: FULL_FILE_NAME,
                    value,
                    ..
                } => Some(String::from_utf8(value.clone()).unwrap()),
                _ => None,
            })
        };
        let sep = std::path::MAIN_SEPARATOR;
        for (multi, numbers, names) in [
            (false, [6, 7, 8].map(Some), [Some(5), Some(6), Some(7)]),
            (true, [Some(6), None, None], [Some(5), None, None]),
        ] {
            let mut c = capture_controller(multi);
            c.params.full_file_name = Some(FULL_FILE_NAME);
            c.file_base.file_path = "/p/".into();
            c.file_base.file_name = "f".into();
            c.file_base.file_template = "%s%s_%d".into();
            c.file_base.file_number = 5;
            c.file_base.set_num_capture(3);
            c.process_array(&Arc::new(array(1)), &mut ());
            c.process_array(&Arc::new(array(2)), &mut ());
            let mut posts = Vec::new();
            c.process_array(&Arc::new(array(3)), &mut posts);
            let frames = &posts[1..];
            assert_eq!(
                frames
                    .iter()
                    .map(|p| int_update(p, FILE_NUMBER))
                    .collect::<Vec<_>>(),
                numbers,
                "multi {multi}"
            );
            assert_eq!(
                frames.iter().map(|p| name(p)).collect::<Vec<_>>(),
                names.map(|n| n.map(|n| format!("/p{sep}f_{n}"))),
                "multi {multi}"
            );
        }
    }

    /// C sets FullFileName only where it names a file (NDPluginFile.cpp:52),
    /// so a monitor sees each opened file's name once: a single image's per
    /// frame, a multi-array capture's or a stream's once for its N frames.
    #[test]
    fn full_file_name_is_posted_once_per_open() {
        const FULL_FILE_NAME: usize = 67;
        const N: i32 = 3;
        for (what, mode, multi, auto_save) in [
            ("single", NDFileMode::Single, true, true),
            ("single WriteFile", NDFileMode::Single, true, false),
            ("capture", NDFileMode::Capture, true, true),
            ("capture WriteFile", NDFileMode::Capture, true, false),
            ("capture single-image", NDFileMode::Capture, false, true),
            ("stream", NDFileMode::Stream, true, false),
        ] {
            let mut c = capture_controller(multi);
            c.params.full_file_name = Some(FULL_FILE_NAME);
            c.file_base.file_name = "f".into();
            c.file_base.file_template = "%s%s_%3.3d.dat".into();
            c.file_base.set_mode(mode);
            c.file_base.set_num_capture(N);
            c.auto_save = auto_save;
            let mut posted = Vec::new();
            for id in 1..=N {
                let mut posts = Vec::new();
                let r = c.process_array(&Arc::new(array(id)), &mut posts);
                posted.extend(posts.into_iter().flatten());
                posted.extend(r.param_updates);
                if !auto_save && mode != NDFileMode::Stream {
                    let mut posts = Vec::new();
                    let out = c.write_int32(WRITE_FILE, 1, WriteVerdict::Accept(1), &mut posts);
                    posted.extend(posts.into_iter().flatten());
                    posted.extend(out.side.into_iter().filter_map(|s| match s {
                        super::super::runtime::SideParam::Octet { reason, value, .. } => {
                            Some(ParamUpdate::octet(reason, value))
                        }
                        _ => None,
                    }));
                }
            }
            let names: Vec<String> = posted
                .into_iter()
                .filter_map(|u| match u {
                    ParamUpdate::Octet {
                        reason: FULL_FILE_NAME,
                        value,
                        ..
                    } => Some(String::from_utf8(value).unwrap()),
                    _ => None,
                })
                .collect();
            let writer = c.writer.lock();
            assert!(!writer.opened.is_empty(), "{what}");
            assert_eq!(names, writer.opened, "{what}");
        }
    }

    /// A WriteFile in Capture mode runs the same flush inside the write
    /// (NDPluginFile.cpp:817-819), posting the same countdown.
    #[test]
    fn a_write_file_capture_flush_posts_num_captured_per_frame() {
        for multi in [true, false] {
            let mut c = capture_controller(multi);
            c.auto_save = false;
            c.file_base.set_num_capture(5);
            for id in 1..=3 {
                c.process_array(&Arc::new(array(id)), &mut ());
            }
            let mut posts = Vec::new();
            let out = c.write_int32(WRITE_FILE, 1, WriteVerdict::Accept(1), &mut posts);
            assert_eq!(
                num_captured_posts(&posts),
                [None, Some(2), Some(1), Some(0)],
                "multi {multi}"
            );
            assert_eq!(side_int(&out, NUM_CAPTURED), Some(0), "multi {multi}");
        }
    }

    /// C `writeFileBase` posts WriteStatus OK, an empty WriteMessage and
    /// WriteFile 1 before a Single or Capture write, and sets WriteFile back
    /// to 0 however the write ends (NDPluginFile.cpp:231-241, :265, :278-279,
    /// :329).
    #[test]
    fn a_single_or_capture_write_posts_write_file_around_it() {
        for mode in [NDFileMode::Single, NDFileMode::Capture] {
            for fail in [false, true] {
                let mut c = capture_controller(true);
                c.file_base.set_mode(mode);
                c.file_base.set_num_capture(1);
                c.writer.lock().fail_write_after = fail.then_some(0);
                let mut posts = Vec::new();
                let r = c.process_array(&Arc::new(array(1)), &mut posts);
                let case = format!("{mode:?} fail {fail}");
                let start = posts
                    .iter()
                    .find(|p| int_update(p, WRITE_FILE) == Some(1))
                    .unwrap_or_else(|| panic!("{case}: no WriteFile 1 post"));
                assert_eq!(int_update(start, WRITE_STATUS), Some(0), "{case}");
                assert_eq!(int_update(&r.param_updates, WRITE_FILE), Some(0), "{case}");
                assert_eq!(
                    int_update(&r.param_updates, WRITE_STATUS),
                    Some(fail as i32),
                    "{case}"
                );
            }
        }
    }

    /// Stream mode leaves WriteFile to `doCapture`, which holds it at 1 for
    /// the whole stream (NDPluginFile.cpp:476-487): a streamed frame does
    /// not set it.
    #[test]
    fn a_streamed_frame_leaves_write_file_alone() {
        let mut c = capture_controller(true);
        c.file_base.set_mode(NDFileMode::Stream);
        c.file_base.set_num_capture(3);
        let mut posts = Vec::new();
        let r = c.process_array(&Arc::new(array(1)), &mut posts);
        assert_eq!(c.writer.lock().writes, 1);
        assert!(posts.iter().all(|p| int_update(p, WRITE_FILE).is_none()));
        assert_eq!(int_update(&r.param_updates, WRITE_FILE), None);
    }

    /// C times each frame of a capture flush and posts it as ExecutionTime
    /// with that frame's NumCaptured (NDPluginFile.cpp:289, :319-321), in
    /// the frame callback and in a WriteFile write alike.
    #[test]
    fn a_capture_flush_posts_execution_time_per_frame() {
        const EXECUTION_TIME: usize = 67;
        let write_time = std::time::Duration::from_millis(5);
        for (multi, autosave) in [(true, true), (false, true), (true, false), (false, false)] {
            let mut c = capture_controller(multi);
            c.params.execution_time = Some(EXECUTION_TIME);
            c.auto_save = autosave;
            c.file_base.set_num_capture(3);
            c.writer.lock().write_time = write_time;
            let mut posts = Vec::new();
            for id in 1..=3 {
                c.process_array(&Arc::new(array(id)), &mut posts);
            }
            if !autosave {
                c.write_int32(WRITE_FILE, 1, WriteVerdict::Accept(1), &mut posts);
            }
            let times: Vec<f64> = posts
                .iter()
                .filter(|p| int_update(p, NUM_CAPTURED).is_some_and(|n| n < 3))
                .map(|p| {
                    p.iter()
                        .find_map(|u| match u {
                            ParamUpdate::Float64 {
                                reason: EXECUTION_TIME,
                                value,
                                ..
                            } => Some(*value),
                            _ => None,
                        })
                        .expect("a frame post without ExecutionTime")
                })
                .collect();
            let case = format!("multi {multi} autosave {autosave}");
            assert_eq!(times.len(), 3, "{case}");
            assert!(
                times.iter().all(|&ms| ms >= write_time.as_secs_f64() * 1e3),
                "{case}: {times:?}"
            );
        }
    }

    /// The posts of a port whose ArrayCounter reads `counter`.
    struct CounterPort {
        posts: Vec<Vec<ParamUpdate>>,
        counter: (usize, i32),
    }

    impl ParamPost for CounterPort {
        fn post(&mut self, updates: Vec<ParamUpdate>) {
            self.posts.push(updates);
        }

        fn hand_on(&mut self, _array: &Arc<NDArray>) {}

        fn int32(&self, reason: usize) -> Option<i32> {
            (reason == self.counter.0).then_some(self.counter.1)
        }
    }

    /// C counts ArrayCounter up from its value per flushed frame, posting
    /// each, then sets it back (NDPluginFile.cpp:283-287, :316-323), in the
    /// frame callback and in a WriteFile write alike.
    #[test]
    fn a_capture_flush_counts_array_counter_per_frame_then_restores_it() {
        const ARRAY_COUNTER: usize = 68;
        for (multi, autosave) in [(true, true), (false, true), (true, false), (false, false)] {
            let case = format!("multi {multi} autosave {autosave}");
            let mut c = capture_controller(multi);
            c.params.array_counter = Some(ARRAY_COUNTER);
            c.auto_save = autosave;
            c.file_base.set_num_capture(3);
            let mut port = CounterPort {
                posts: Vec::new(),
                counter: (ARRAY_COUNTER, 10),
            };
            for id in 1..=2 {
                c.process_array(&Arc::new(array(id)), &mut port);
            }
            let restored = if autosave {
                let r = c.process_array(&Arc::new(array(3)), &mut port);
                int_update(&r.param_updates, ARRAY_COUNTER)
            } else {
                c.process_array(&Arc::new(array(3)), &mut port);
                let out = c.write_int32(WRITE_FILE, 1, WriteVerdict::Accept(1), &mut port);
                side_int(&out, ARRAY_COUNTER)
            };
            let counted: Vec<i32> = port
                .posts
                .iter()
                .filter_map(|p| int_update(p, ARRAY_COUNTER))
                .collect();
            assert_eq!(counted, [11, 12, 13], "{case}");
            assert_eq!(restored, Some(10), "{case}");
        }
    }

    /// A writer abort during that flush ends the capture through the abort
    /// owner alone: one Capture 0 and WriteFile 0, as NDFileHDF5.cpp:1549-1552.
    #[test]
    fn an_aborted_autosave_capture_flush_ends_the_capture_once() {
        const CAPTURE: usize = 66;
        let mut c = capture_controller(true);
        c.params.capture = Some(CAPTURE);
        c.file_base.set_num_capture(2);
        c.writer.lock().abort_write = true;
        c.process_array(&Arc::new(array(1)), &mut ());
        let r = c.process_array(&Arc::new(array(2)), &mut ());
        let captures = r
            .param_updates
            .iter()
            .filter(|u| {
                matches!(
                    u,
                    ParamUpdate::Int32 {
                        reason: CAPTURE,
                        ..
                    }
                )
            })
            .count();
        assert_eq!(captures, 1, "the abort owner's alone");
        assert_eq!(int_update(&r.param_updates, CAPTURE), Some(0));
        assert_eq!(int_update(&r.param_updates, WRITE_FILE), Some(0));
        assert!(!c.capture_active);
    }

    /// C refuses a Capture-mode WriteFile with nothing captured
    /// (NDPluginFile.cpp:270-276).
    #[test]
    fn a_capture_write_with_an_empty_buffer_reports_it() {
        const WRITE_MESSAGE: usize = 66;
        let mut c = capture_controller(true);
        c.params.write_message = Some(WRITE_MESSAGE);
        c.capture_active = false;
        c.process_array(&Arc::new(array(1)), &mut ());
        let out = c.write_int32(WRITE_FILE, 1, WriteVerdict::Accept(1), &mut ());
        assert_eq!(side_int(&out, WRITE_STATUS), Some(1));
        let message = out.side.iter().rev().find_map(|s| match s {
            super::super::runtime::SideParam::Octet {
                reason: WRITE_MESSAGE,
                value,
                ..
            } => Some(std::str::from_utf8(value).unwrap()),
            _ => None,
        });
        assert_eq!(message, Some("ERROR, no capture buffer present"));
        let lines: Vec<&str> = out.trace.iter().map(|(_, l)| l.as_str()).collect();
        assert_eq!(
            lines,
            ["NDPluginFile::writeFileBase: ERROR, capture buffer is empty\n"]
        );
        assert_eq!(c.writer.lock().opens, 0);
    }

    /// C sets WriteStatus/WriteMessage only inside writeFileBase
    /// (NDPluginFile.cpp:745-785), so a frame that writes nothing — Single
    /// with AutoSave=0, Capture short of its target, Stream while not
    /// capturing — leaves a
    /// failed WriteFile's status standing.
    #[test]
    fn a_frame_that_writes_nothing_keeps_a_failed_write_status() {
        for mode in [NDFileMode::Single, NDFileMode::Capture, NDFileMode::Stream] {
            let mut c = capture_controller(false);
            c.file_base.set_mode(mode);
            c.auto_save = false;
            // Capture buffers short of its target, so the flush has a frame
            // to fail on and no frame reaches a write.
            c.capture_active = mode == NDFileMode::Capture;
            c.file_base.set_num_capture(10);
            c.process_array(&Arc::new(array(1)), &mut ());
            c.writer.lock().fail_write_after = Some(0);
            let out = c.write_int32(WRITE_FILE, 1, WriteVerdict::Accept(1), &mut ());
            assert_eq!(
                side_int(&out, WRITE_STATUS),
                Some(1),
                "{mode:?} write fails"
            );

            let r = c.process_array(&Arc::new(array(2)), &mut ());
            assert_eq!(
                int_update(&r.param_updates, WRITE_STATUS),
                None,
                "{mode:?}: a frame that wrote nothing must not reset WriteStatus"
            );
        }
    }

    /// C NDFileHDF5::writeFile's abort (NDFileHDF5.cpp:1549-1552): the writer
    /// closed the file itself and set Capture and WriteFile to 0, and
    /// NDPluginFile never runs closeFileBase for it, so nothing is closed or
    /// renamed and the next frame is not written.
    #[test]
    fn a_writer_abort_drops_the_stream_without_a_close() {
        const CAPTURE: usize = 66;
        let dir = std::env::temp_dir().join(format!("abort-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut c = capture_controller(true);
        c.params.capture = Some(CAPTURE);
        c.file_base.set_mode(NDFileMode::Stream);
        c.file_base.file_path = format!("{}/", dir.display()).into();
        c.file_base.temp_suffix = ".tmp".into();
        c.file_base.set_num_capture(10);
        c.capture_active = false;
        c.file_base.lazy_open = true;
        c.process_array(&Arc::new(array(1)), &mut ());
        start_capture(&mut c, &mut Vec::new(), &mut Vec::new(), &mut ()).unwrap();
        c.process_array(&Arc::new(array(2)), &mut ());
        assert!(c.file_base.is_open());

        c.writer.lock().abort_write = true;
        let r = c.process_array(&Arc::new(array(3)), &mut ());
        assert!(!c.capture_active, "the abort ends the capture");
        assert!(!c.file_base.is_open(), "the writer closed the file");
        assert_eq!(int_update(&r.param_updates, CAPTURE), Some(0));
        assert_eq!(int_update(&r.param_updates, WRITE_FILE), Some(0));
        assert_eq!(int_update(&r.param_updates, WRITE_STATUS), Some(1));
        let lines: Vec<&str> = r.trace.iter().map(|(_, l)| l.as_str()).collect();
        assert_eq!(
            lines,
            [
                "Mock::writeFile Aborting\n",
                "NDPluginFile::writeFileBase Error writing file, status=3\n"
            ]
        );
        assert_eq!(c.writer.lock().closes, 0, "no closeFileBase after an abort");

        c.process_array(&Arc::new(array(4)), &mut ());
        assert_eq!(c.writer.lock().writes, 2, "Capture=0 writes no more frames");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The same abort through a WriteFile put.
    #[test]
    fn a_writer_abort_on_write_file_drops_the_capture() {
        const CAPTURE: usize = 66;
        let mut c = capture_controller(true);
        c.params.capture = Some(CAPTURE);
        c.file_base.set_num_capture(10);
        c.process_array(&Arc::new(array(1)), &mut ());
        c.writer.lock().abort_write = true;
        let out = c.write_int32(WRITE_FILE, 1, WriteVerdict::Accept(1), &mut ());
        assert!(!c.capture_active);
        assert_eq!(side_int(&out, CAPTURE), Some(0));
        assert_eq!(side_int(&out, WRITE_FILE), Some(0));
    }

    /// The success boundary: nothing above may turn a clean flush into an
    /// error surface or leave a stale count behind.
    #[test]
    fn a_clean_capture_flush_reports_no_frames_left_and_no_error() {
        let mut c = capture_controller(false);
        c.file_base.set_num_capture(4);

        let mut last = ProcessResult::empty();
        for id in 1..=4 {
            last = c.process_array(&Arc::new(array(id)), &mut ());
        }

        assert_eq!(c.file_base.num_captured(), 0);
        assert_eq!(int_update(&last.param_updates, NUM_CAPTURED), Some(0));
        assert_eq!(int_update(&last.param_updates, WRITE_STATUS), Some(0));
    }

    /// A controller wired to a port with the NDFile params, at the given
    /// LazyOpen and FileWriteMode.
    fn write_port(lazy: i32, mode: i32) -> FilePluginController<MockWriter> {
        port_with(MockWriter::new(true), lazy, mode)
    }

    /// [`write_port`] with `writer`.
    fn port_with(writer: MockWriter, lazy: i32, mode: i32) -> FilePluginController<MockWriter> {
        let mut base = asyn_rs::port::PortDriverBase::new(
            "F",
            1,
            Default::default(),
            asyn_rs::port::InterfaceMask::NONE,
            asyn_rs::port::InterfaceMask::NONE,
        );
        crate::params::ndarray_driver::NDArrayDriverParams::create(&mut base).unwrap();
        let mut c = FilePluginController::new(writer);
        c.register_params(&mut base).unwrap();
        c.store_int32(
            c.params.lazy_open.unwrap(),
            WriteVerdict::Accept(lazy).into(),
        );
        c.store_int32(
            c.params.write_mode.unwrap(),
            WriteVerdict::Accept(mode).into(),
        );
        c
    }

    fn capture_on(c: &mut FilePluginController<MockWriter>) -> WriteOutcome<i32> {
        c.write_int32(
            c.params.capture.unwrap(),
            1,
            WriteVerdict::Accept(1),
            &mut (),
        )
    }

    fn message(c: &FilePluginController<MockWriter>, out: &WriteOutcome<i32>) -> Option<String> {
        out.side.iter().rev().find_map(|s| match s {
            super::super::runtime::SideParam::Octet { reason, value, .. }
                if Some(*reason) == c.params.write_message =>
            {
                Some(String::from_utf8(value.clone()).unwrap())
            }
            _ => None,
        })
    }

    /// C opens a Single file from WriteFile or AutoSave, a Capture file, or
    /// one to read, through the writer a Stream file is open on, and loses
    /// the stream (NDPluginFile.cpp:244, :280, :160); each is refused.
    #[test]
    fn an_open_stream_file_refuses_every_other_open() {
        const REFUSED: &str = "ERROR, a stream file is open";
        let mut c = write_port(0, NDFileMode::Stream as i32);
        let p = c.params;
        c.latest_array = Some(Arc::new(array(1)));
        capture_on(&mut c);
        assert!(c.file_base.is_open());
        let untouched = |c: &FilePluginController<MockWriter>, case: &str| {
            let w = c.writer.lock();
            assert_eq!((w.opens, w.closes), (1, 0), "{case}");
            assert!(c.file_base.is_open(), "{case}");
        };

        c.file_base.set_mode(NDFileMode::Single);
        let out = write_file(&mut c);
        assert_eq!(message(&c, &out).as_deref(), Some(REFUSED));
        assert_eq!(
            out.trace,
            error_lines(&[
                "NDPluginFile::writeFileBase: ERROR, a stream file is open\n",
                &refused_line(p.write_file.unwrap(), 1),
            ])
        );
        untouched(&c, "Single WriteFile");

        c.auto_save = true;
        let result = c.process_array(&Arc::new(array(2)), &mut ());
        let saved = result.param_updates.iter().rev().find_map(|u| match u {
            ParamUpdate::Octet { reason, value, .. } if Some(*reason) == p.write_message => {
                Some(String::from_utf8(value.clone()).unwrap())
            }
            _ => None,
        });
        assert_eq!(saved.as_deref(), Some(REFUSED));
        untouched(&c, "AutoSave frame");

        c.file_base.set_mode(NDFileMode::Capture);
        c.file_base.capture_array(Arc::new(array(3)));
        let out = write_file(&mut c);
        assert_eq!(message(&c, &out).as_deref(), Some(REFUSED));
        untouched(&c, "Capture WriteFile");

        let out = c.write_int32(p.read_file.unwrap(), 1, WriteVerdict::Accept(1), &mut ());
        assert_eq!(message(&c, &out).as_deref(), Some(REFUSED));
        assert_eq!(
            out.trace,
            error_lines(&[
                "NDPluginFile::readFileBase: ERROR, a stream file is open\n",
                &refused_line(p.read_file.unwrap(), 1),
            ])
        );
        untouched(&c, "ReadFile");
    }

    /// A Stream of a writer that holds one frame opens no file at the start
    /// and leaves none open: each frame's file is opened, written and closed
    /// with it, and its name posted with it (NDPluginFile.cpp:334-361, :478,
    /// :484).
    #[test]
    fn a_one_frame_writer_streams_a_file_per_frame() {
        let mut c = port_with(MockWriter::new(false), 0, NDFileMode::Stream as i32);
        let name = c.params.full_file_name.unwrap();
        c.file_base.file_name = b"s".to_vec();
        c.file_base.file_template = b"%s%s_%d.tif".to_vec();
        c.file_base.auto_increment = true;
        c.file_base.set_num_capture(3);
        c.latest_array = Some(Arc::new(array(0)));
        capture_on(&mut c);
        assert_eq!(c.writer.lock().opens, 0, "no file at the start");
        let mut names = Vec::new();
        for id in 1..=3 {
            let r = c.process_array(&Arc::new(array(id)), &mut ());
            names.extend(r.param_updates.iter().filter_map(|u| match u {
                ParamUpdate::Octet { reason, value, .. } if *reason == name => {
                    Some(String::from_utf8(value.clone()).unwrap())
                }
                _ => None,
            }));
        }
        let w = c.writer.lock();
        assert_eq!((w.opens, w.writes, w.closes), (3, 3, 3));
        assert_eq!(names, ["s_0.tif", "s_1.tif", "s_2.tif"]);
        assert!(!c.capture_active);
        assert!(!c.file_base.is_open());
    }

    /// C's supportsMultipleArrays is a constructor constant, so a capture
    /// flush goes by the shape the writer stated at construction: a file per
    /// frame for a one-frame writer, whatever it would answer now.
    #[test]
    fn a_capture_flush_goes_by_the_writers_stated_shape() {
        let mut c = port_with(MockWriter::new(false), 0, NDFileMode::Capture as i32);
        c.file_base.file_template = b"%s%s_%d.tif".to_vec();
        c.file_base.auto_increment = true;
        c.file_base.set_num_capture(2);
        c.auto_save = true;
        c.latest_array = Some(Arc::new(array(0)));
        c.writer.lock().multi = true;
        capture_on(&mut c);
        for id in 1..=2 {
            c.process_array(&Arc::new(array(id)), &mut ());
        }
        assert_eq!(c.writer.lock().opened, ["_0.tif", "_1.tif"]);
    }

    /// C makes FilePath's directories only as FilePath is written, to the
    /// CreateDirectory depth (asynNDArrayDriver.cpp:123-176, :529-536), so a
    /// Single write, from WriteFile or AutoSave, makes none.
    #[test]
    fn a_single_write_makes_no_directory() {
        let mut c = write_port(0, NDFileMode::Single as i32);
        let create_dir = {
            let mut base = asyn_rs::port::PortDriverBase::new(
                "F",
                1,
                Default::default(),
                asyn_rs::port::InterfaceMask::NONE,
                asyn_rs::port::InterfaceMask::NONE,
            );
            crate::params::ndarray_driver::NDArrayDriverParams::create(&mut base)
                .unwrap()
                .0
                .create_dir
        };
        c.store_int32(create_dir, WriteVerdict::Accept(1).into());
        let dir = std::env::temp_dir().join(format!("fc-nodir-{}", std::process::id()));
        c.file_base.file_path = format!("{}/a/b/", dir.display()).into();
        c.latest_array = Some(Arc::new(array(1)));
        write_file(&mut c);
        c.auto_save = true;
        c.process_array(&Arc::new(array(2)), &mut ());
        assert_eq!(c.writer.lock().writes, 2);
        let made = dir.exists();
        std::fs::remove_dir_all(&dir).ok();
        assert!(!made, "a Single write made {}", dir.display());
    }

    /// C frees the capture buffer, setting NumCaptured 0, at every Capture
    /// or Stream start past its mode check, a Stream start whose open fails
    /// included (NDPluginFile.cpp:404, :462, :478-480).
    #[test]
    fn a_refused_stream_start_posts_num_captured_0() {
        let mut c = write_port(0, NDFileMode::Stream as i32);
        let nc = c.params.num_captured.unwrap();
        c.latest_array = Some(Arc::new(array(0)));
        c.file_base.set_num_capture(2);
        capture_on(&mut c);
        c.process_array(&Arc::new(array(1)), &mut ());
        c.process_array(&Arc::new(array(2)), &mut ());
        assert!(!c.capture_active);
        assert_eq!(c.file_base.num_captured(), 2);

        c.writer.lock().fail_open = true;
        let out = capture_on(&mut c);
        assert!(matches!(out.verdict, WriteVerdict::Refuse { .. }));
        assert_eq!(c.file_base.num_captured(), 0);
        assert_eq!(side_int(&out, nc), Some(0));
    }

    /// A Stream start whose open fails leaves WriteFile as it was: C sets it
    /// 1 whatever the open returned (NDPluginFile.cpp:479-481), so
    /// WriteFile_RBV says writing with no capture running.
    #[test]
    fn a_refused_stream_start_posts_no_write_file_1() {
        let mut c = write_port(0, NDFileMode::Stream as i32);
        let write_file = c.params.write_file.unwrap();
        c.latest_array = Some(Arc::new(array(0)));
        c.writer.lock().fail_open = true;
        let out = capture_on(&mut c);
        assert!(matches!(out.verdict, WriteVerdict::Refuse { .. }));
        assert_ne!(side_int(&out, write_file), Some(1));
        c.writer.lock().fail_open = false;
        let out = capture_on(&mut c);
        assert!(matches!(out.verdict, WriteVerdict::Accept(1)));
        assert_eq!(side_int(&out, write_file), Some(1));
    }

    /// A FilePluginFileNumber turns AutoIncrement off and says so, as C's
    /// attrFileNameSet sets NDAutoIncrement 0 (NDPluginFile.cpp:613-616),
    /// whether or not it renumbers the file, so the open does not move
    /// FileNumber past the number the next frame names.
    #[test]
    fn a_file_number_attribute_posts_auto_increment_0() {
        for number in [0, 7] {
            let mut c = write_port(1, NDFileMode::Stream as i32);
            let auto = c.params.auto_increment.unwrap();
            c.store_int32(auto, WriteVerdict::Accept(1).into());
            c.file_base.set_num_capture(10);
            capture_on(&mut c);
            let frame = || Arc::new(with_i32_attr(array(1), "FilePluginFileNumber", number));
            let r = c.process_array(&frame(), &mut ());
            assert!(!c.file_base.auto_increment, "number {number}");
            assert_eq!(
                int_update(&r.param_updates, auto),
                Some(0),
                "number {number}"
            );
            c.process_array(&frame(), &mut ());
            assert_eq!(c.writer.lock().opens, 1, "number {number}");
            assert_eq!(c.file_base.file_number, number, "number {number}");
        }
    }

    /// A Stream start whose frame names the file, by FilePluginFileName or
    /// FilePluginFileNumber, opens nothing: the first frame renames it, so
    /// C leaves the open to that frame (NDPluginFile.cpp:442-445, :478) and
    /// no file is made under the name or number the attribute replaces.
    #[test]
    fn a_stream_start_named_by_its_frame_opens_no_file() {
        for (named, file) in [
            (
                with_str_attr(array(1), "FilePluginFileName", "attr"),
                "attr_0.h5",
            ),
            (
                with_i32_attr(array(1), "FilePluginFileNumber", 7),
                "pv_7.h5",
            ),
        ] {
            let named = Arc::new(named);
            let mut c = write_port(0, NDFileMode::Stream as i32);
            c.file_base.file_name = b"pv".to_vec();
            c.file_base.file_template = b"%s%s_%d.h5".to_vec();
            c.file_base.set_num_capture(10);
            c.latest_array = Some(Arc::clone(&named));
            capture_on(&mut c);
            assert_eq!(c.writer.lock().opens, 0, "{file}");
            c.process_array(&named, &mut ());
            assert_eq!(c.writer.lock().opened, [file]);
        }

        // A FilePluginFileNumber that is no NDAttrInt32 names nothing, so
        // the start opens the file.
        let mut unnamed = array(1);
        unnamed.attributes.add(NDAttribute::new_static(
            "FilePluginFileNumber",
            "",
            NDAttrSource::Driver,
            NDAttrValue::Float64(7.0),
        ));
        let mut c = write_port(0, NDFileMode::Stream as i32);
        c.file_base.file_name = b"pv".to_vec();
        c.file_base.file_template = b"%s%s_%d.h5".to_vec();
        c.file_base.set_num_capture(10);
        c.latest_array = Some(Arc::new(unnamed));
        capture_on(&mut c);
        assert_eq!(c.writer.lock().opened, ["pv_0.h5"]);
    }

    /// A Single file is named by its frame's FilePluginFileName and
    /// FilePluginFileNumber, frame by frame, from AutoSave as from WriteFile,
    /// as a Capture or Stream file is. C applies them at an open only once a
    /// capture start has seen a FilePluginFileName (NDPluginFile.cpp:38-39,
    /// :245, :444); that flag is not copied.
    #[test]
    fn a_single_file_is_named_by_its_frame() {
        let mut c = write_port(0, NDFileMode::Single as i32);
        let p = c.params;
        c.file_base.file_name = b"pv".to_vec();
        c.file_base.file_template = b"%s%s_%d.h5".to_vec();
        c.file_base.auto_increment = true;
        c.auto_save = true;
        let named = with_str_attr(array(1), "FilePluginFileName", "attr");
        let r = c.process_array(&Arc::new(named), &mut ());
        assert!(r.param_updates.iter().any(|u| matches!(
            u,
            ParamUpdate::Octet { reason, value, .. }
                if Some(*reason) == p.file_name && value == b"attr"
        )));
        let numbered = with_i32_attr(array(2), "FilePluginFileNumber", 7);
        let r = c.process_array(&Arc::new(numbered), &mut ());
        assert_eq!(
            int_update(&r.param_updates, p.auto_increment.unwrap()),
            Some(0)
        );
        c.process_array(&Arc::new(array(3)), &mut ());
        c.latest_array = Some(Arc::new(with_i32_attr(array(4), "FilePluginFileNumber", 9)));
        let out = write_file(&mut c);
        assert!(matches!(out.verdict, WriteVerdict::Accept(0)));
        assert_eq!(
            c.writer.lock().opened,
            ["attr_0.h5", "attr_7.h5", "attr_7.h5", "attr_9.h5"]
        );
    }

    /// A Capture file is named by the FilePluginFileName/FilePluginFileNumber
    /// of the first frame written into it, a capture at a time: a capture
    /// whose first frame names nothing uses the PVs, whatever a later frame
    /// carries (NDPluginFile.cpp:38-39, :290, :581-620).
    #[test]
    fn a_capture_file_is_named_by_its_first_frame() {
        let named = |id, name: &str| Arc::new(with_str_attr(array(id), "FilePluginFileName", name));
        for (multi, files) in [
            (true, &["a_0.h5", "a_1.h5"][..]),
            (false, &["a_0.h5", "b_1.h5", "b_2.h5", "late_3.h5"][..]),
        ] {
            let mut c = port_with(MockWriter::new(multi), 0, NDFileMode::Capture as i32);
            let file_name = c.params.file_name.unwrap();
            c.file_base.file_name = b"pv".to_vec();
            c.file_base.file_template = b"%s%s_%d.h5".to_vec();
            c.file_base.auto_increment = true;
            c.file_base.set_num_capture(2);
            c.auto_save = true;
            c.latest_array = Some(Arc::new(array(0)));
            let mut posts = Vec::new();
            capture_on(&mut c);
            c.process_array(&named(1, "a"), &mut posts);
            let r = c.process_array(&named(2, "b"), &mut posts);
            posts.push(r.param_updates);
            let names: Vec<_> = posts
                .into_iter()
                .flatten()
                .filter_map(|u| match u {
                    ParamUpdate::Octet { reason, value, .. } if reason == file_name => Some(value),
                    _ => None,
                })
                .collect();
            let expected: &[&[u8]] = if multi { &[b"a"] } else { &[b"a", b"b"] };
            assert_eq!(names, expected, "multi {multi}");
            capture_on(&mut c);
            c.process_array(&Arc::new(array(3)), &mut ());
            c.process_array(&named(4, "late"), &mut ());
            assert_eq!(c.writer.lock().opened, files, "multi {multi}");
        }

        let mut c = write_port(0, NDFileMode::Capture as i32);
        let auto = c.params.auto_increment.unwrap();
        c.file_base.file_name = b"pv".to_vec();
        c.file_base.file_template = b"%s%s_%d.h5".to_vec();
        c.file_base.auto_increment = true;
        c.file_base.set_num_capture(1);
        c.auto_save = true;
        c.latest_array = Some(Arc::new(array(0)));
        capture_on(&mut c);
        let mut posts = Vec::new();
        let frame = with_i32_attr(array(1), "FilePluginFileNumber", 7);
        let r = c.process_array(&Arc::new(frame), &mut posts);
        posts.push(r.param_updates);
        assert_eq!(c.writer.lock().opened, ["pv_7.h5"]);
        assert!(!c.file_base.auto_increment);
        let posted: Vec<_> = posts.into_iter().flatten().collect();
        assert_eq!(int_update(&posted, auto), Some(0));

        // A file that never opened posts no frame: its name goes out at the
        // callback's end.
        let mut c = write_port(0, NDFileMode::Capture as i32);
        let file_name = c.params.file_name.unwrap();
        c.file_base.set_num_capture(1);
        c.auto_save = true;
        c.latest_array = Some(Arc::new(array(0)));
        capture_on(&mut c);
        c.writer.lock().fail_open = true;
        let r = c.process_array(&named(1, "a"), &mut ());
        assert!(r.param_updates.iter().any(|u| matches!(
            u,
            ParamUpdate::Octet { reason, value, .. } if *reason == file_name && value == b"a"
        )));
    }

    /// C latches LazyOpen at every Capture=1 write, before doCapture can
    /// refuse it (NDPluginFile.cpp:839-843), so a stop after a refused lazy
    /// start runs, and says "Lazy Open...", as that latch says (:429, :852).
    #[test]
    fn a_refused_start_latches_lazy_open() {
        let mut c = write_port(1, NDFileMode::Capture as i32);
        let capture = c.params.capture.unwrap();
        let out = capture_on(&mut c);
        assert!(matches!(out.verdict, WriteVerdict::Refuse { .. }));
        let out = c.write_int32(capture, 0, WriteVerdict::Accept(0), &mut ());
        assert!(matches!(out.verdict, WriteVerdict::Accept(0)));
        assert_eq!(message(&c, &out).as_deref(), Some("Lazy Open..."));
    }

    /// C counts a Stream frame in processCallbacks (NDPluginFile.cpp:775-
    /// 779), not in writeFileBase, so a WriteFile into a running stream is
    /// written but not counted, and the stream still ends on its NumCapture
    /// callback frames.
    #[test]
    fn a_write_file_into_a_stream_is_not_counted() {
        let mut c = write_port(0, NDFileMode::Stream as i32);
        let nc = c.params.num_captured.unwrap();
        c.latest_array = Some(Arc::new(array(0)));
        c.file_base.set_num_capture(3);
        capture_on(&mut c);
        c.process_array(&Arc::new(array(1)), &mut ());
        let out = write_file(&mut c);
        assert!(matches!(out.verdict, WriteVerdict::Accept(0)));
        assert_eq!(c.writer.lock().writes, 2);
        assert_eq!(c.file_base.num_captured(), 1);
        assert_eq!(side_int(&out, nc), Some(1));
        c.process_array(&Arc::new(array(2)), &mut ());
        assert!(c.capture_active, "two callback frames of three");
        c.process_array(&Arc::new(array(3)), &mut ());
        assert!(!c.capture_active);
        assert_eq!(c.writer.lock().writes, 4);
    }

    /// A Stream WriteFile opens a file only for a running capture. With
    /// none, C's non-lazy writeFileBase finds the frame invalid if no open
    /// registered one, or else writes into no file and fails at the writer
    /// (NDPluginFile.cpp:338-357, NDFileHDF5.cpp:1384-1389), and a later
    /// Single write must not be refused beside a file left open.
    #[test]
    fn a_stream_write_file_opens_only_for_a_running_capture() {
        for lazy in [0, 1] {
            let mut c = write_port(lazy, NDFileMode::Stream as i32);
            c.latest_array = Some(Arc::new(array(1)));
            let out = write_file(&mut c);
            assert!(matches!(out.verdict, WriteVerdict::Refuse { .. }));
            assert_eq!(
                message(&c, &out).as_deref(),
                Some("Invalid frame. Ignoring."),
                "lazy {lazy}"
            );
            assert_eq!(c.writer.lock().opens, 0, "lazy {lazy}");
            assert!(!c.file_base.is_open());
            let mode = c.params.write_mode.unwrap();
            c.store_int32(mode, WriteVerdict::Accept(0).into());
            let out = write_file(&mut c);
            assert!(
                matches!(out.verdict, WriteVerdict::Accept(0)),
                "lazy {lazy}"
            );
        }

        let mut c = write_port(0, NDFileMode::Stream as i32);
        c.latest_array = Some(Arc::new(array(1)));
        c.file_base.set_num_capture(10);
        capture_on(&mut c);
        let capture = c.params.capture.unwrap();
        c.write_int32(capture, 0, WriteVerdict::Accept(0), &mut ());
        let out = write_file(&mut c);
        assert!(matches!(out.verdict, WriteVerdict::Refuse { .. }));
        assert_eq!(
            message(&c, &out).as_deref(),
            Some("Error writing file, status=3")
        );
        assert_eq!(c.writer.lock().opens, 1);

        let mut c = write_port(1, NDFileMode::Stream as i32);
        c.latest_array = Some(Arc::new(array(1)));
        capture_on(&mut c);
        let out = write_file(&mut c);
        assert!(matches!(out.verdict, WriteVerdict::Accept(0)));
        assert!(c.file_base.is_open(), "a lazy capture's WriteFile opens");
    }

    /// A WriteFile frame into a running stream renames the file by its
    /// FilePluginFileName or FilePluginFileNumber as a callback frame does:
    /// C's attrFileNameCheck is in writeFileBase, which both run
    /// (NDPluginFile.cpp:335, :530-576).
    #[test]
    fn a_write_file_into_a_stream_renames_by_its_attributes() {
        let mut c = write_port(0, NDFileMode::Stream as i32);
        let file_name = c.params.file_name.unwrap();
        c.file_base.file_name = b"pv".to_vec();
        c.file_base.file_template = b"%s%s_%d.h5".to_vec();
        c.file_base.set_num_capture(10);
        c.latest_array = Some(Arc::new(array(0)));
        capture_on(&mut c);
        c.latest_array = Some(Arc::new(with_str_attr(
            array(1),
            "FilePluginFileName",
            "renamed",
        )));
        let out = write_file(&mut c);
        assert!(matches!(out.verdict, WriteVerdict::Accept(0)));
        let w = c.writer.lock();
        assert_eq!(w.opened, ["pv_0.h5", "renamed_0.h5"]);
        assert_eq!((w.writes, w.closes), (1, 1));
        drop(w);
        assert!(out.side.iter().any(|s| matches!(
            s,
            super::super::runtime::SideParam::Octet { reason, value, .. }
                if *reason == file_name && value == b"renamed"
        )));
    }

    /// A frame renaming the stream is written into the renamed file even
    /// when the old file's close fails, from a callback as from WriteFile:
    /// C's attrFileNameCheck ignores closeFileBase's status, and openFileBase
    /// sets WriteStatus back to OK (NDPluginFile.cpp:570-572, :41-42), so the
    /// close's line is all that is left of it, printed before any of the
    /// open's.
    #[test]
    fn a_failed_close_of_a_renamed_stream_still_writes_the_frame() {
        let close_line = "NDPluginFile::closeFileBase Error closing file, status=3\n";
        for (write_file_frame, fail_open) in [(false, false), (true, false), (false, true)] {
            let what = format!("WriteFile {write_file_frame}, failed open {fail_open}");
            let mut c = write_port(0, NDFileMode::Stream as i32);
            let p = c.params;
            c.file_base.file_name = b"pv".to_vec();
            c.file_base.file_template = b"%s%s_%d.h5".to_vec();
            c.file_base.auto_increment = true;
            c.file_base.set_num_capture(10);
            c.latest_array = Some(Arc::new(array(0)));
            capture_on(&mut c);
            c.writer.lock().fail_close = true;
            c.writer.lock().fail_open = fail_open;
            let renamed = Arc::new(with_str_attr(array(1), "FilePluginFileName", "renamed"));
            let (status, full_name, trace) = if write_file_frame {
                c.latest_array = Some(renamed);
                let out = write_file(&mut c);
                let name = out.side.iter().rev().find_map(|s| match s {
                    super::super::runtime::SideParam::Octet { reason, value, .. }
                        if Some(*reason) == p.full_file_name =>
                    {
                        Some(value.clone())
                    }
                    _ => None,
                });
                (side_int(&out, p.write_status.unwrap()), name, out.trace)
            } else {
                let r = c.process_array(&renamed, &mut ());
                let name = r.param_updates.iter().rev().find_map(|u| match u {
                    ParamUpdate::Octet { reason, value, .. }
                        if Some(*reason) == p.full_file_name =>
                    {
                        Some(value.clone())
                    }
                    _ => None,
                });
                (
                    int_update(&r.param_updates, p.write_status.unwrap()),
                    name,
                    r.trace,
                )
            };
            assert_eq!(
                c.writer.lock().opened,
                ["pv_0.h5", "renamed_1.h5"],
                "{what}"
            );
            assert_eq!(full_name.as_deref(), Some(&b"renamed_1.h5"[..]), "{what}");
            assert_eq!(c.file_base.file_number, 2, "{what}");
            if fail_open {
                assert_eq!(status, Some(1), "{what}");
                assert_eq!(
                    trace,
                    error_lines(&[
                        close_line,
                        "Mock::openFile cannot open\n",
                        "NDPluginFile::openFileBase Error opening file renamed_1.h5, status=3\n",
                    ]),
                    "{what}"
                );
                continue;
            }
            assert_eq!(status, Some(0), "{what}");
            assert_eq!(trace, error_lines(&[close_line]), "{what}");
            assert_eq!(c.writer.lock().writes, 1, "{what}");
            c.process_array(&Arc::new(array(2)), &mut ());
            let w = c.writer.lock();
            assert_eq!(
                (w.opens, w.writes),
                (2, 2),
                "{what}: the next frame joins it"
            );
        }
    }

    /// A Single write refused beside an open stream sets nothing first, so
    /// the stream's NumCaptured stays its own.
    #[test]
    fn a_refused_single_write_keeps_the_streams_num_captured() {
        let mut c = write_port(0, NDFileMode::Stream as i32);
        let p = c.params;
        c.latest_array = Some(Arc::new(array(1)));
        c.file_base.set_num_capture(10);
        capture_on(&mut c);
        c.process_array(&Arc::new(array(1)), &mut ());
        c.process_array(&Arc::new(array(2)), &mut ());
        assert_eq!(c.file_base.num_captured(), 2);
        c.file_base.set_mode(NDFileMode::Single);

        let nc = p.num_captured.unwrap();
        let out = write_file(&mut c);
        assert_eq!(c.file_base.num_captured(), 2, "Single WriteFile");
        assert_ne!(side_int(&out, nc), Some(1), "Single WriteFile");

        c.auto_save = true;
        let result = c.process_array(&Arc::new(array(3)), &mut ());
        assert_eq!(c.file_base.num_captured(), 2, "AutoSave frame");
        assert_ne!(
            int_update(&result.param_updates, nc),
            Some(1),
            "AutoSave frame"
        );
    }

    /// C's Stream arm neither writes nor hands on a frame isFrameValid
    /// refuses, and sets WriteStatus Error / WriteMessage "Invalid frame.
    /// Ignoring." (NDPluginFile.cpp:333-342), from a frame callback and from
    /// a WriteFile write alike.
    #[test]
    fn an_invalid_stream_frame_is_refused_as_c_is_frame_valid() {
        let mut c = write_port(1, 2);
        c.file_base.set_num_capture(10);
        capture_on(&mut c);
        let (status, msg) = (c.params.write_status.unwrap(), c.params.write_message);
        let mut log = Log::default();
        c.process_array(&Arc::new(array(1)), &mut log);
        let mut odd = NDArray::new(vec![NDDimension::new(8)], NDDataType::UInt8);
        odd.unique_id = 2;
        let r = c.process_array(&Arc::new(odd), &mut log);
        assert_eq!(frames(&log), [1]);
        assert_eq!(c.writer.lock().writes, 1);
        assert_eq!(c.file_base.num_captured(), 1);
        assert_eq!(int_update(&r.param_updates, status), Some(1));
        let posted = r.param_updates.iter().rev().find_map(|u| match u {
            ParamUpdate::Octet { reason, value, .. } if Some(*reason) == msg => {
                Some(std::str::from_utf8(value).unwrap())
            }
            _ => None,
        });
        assert_eq!(posted, Some("Invalid frame. Ignoring."));

        let write_file = c.params.write_file.unwrap();
        let out = c.write_int32(write_file, 1, WriteVerdict::Accept(1), &mut log);
        assert_eq!(frames(&log), [1]);
        assert_eq!(c.writer.lock().writes, 1);
        assert_eq!(side_int(&out, status), Some(1));
        assert_eq!(
            message(&c, &out).as_deref(),
            Some("Invalid frame. Ignoring.")
        );
    }

    fn shaped(id: i32, dims: &[usize], data_type: NDDataType) -> Arc<NDArray> {
        let dims = dims.iter().map(|&n| NDDimension::new(n)).collect();
        let mut a = NDArray::new(dims, data_type);
        a.unique_id = id;
        Arc::new(a)
    }

    /// C `isFrameValid` compares only bytes per element and the X/Y size
    /// (NDPluginFile.cpp:688-701).
    #[test]
    fn a_frame_valid_compares_only_element_bytes_and_x_y_size() {
        for (case, first, next) in [
            (
                "Int16 to UInt16",
                shaped(1, &[4, 4], NDDataType::Int16),
                shaped(2, &[4, 4], NDDataType::UInt16),
            ),
            (
                "third dimension",
                shaped(1, &[4, 4, 2], NDDataType::Int16),
                shaped(2, &[4, 4, 3], NDDataType::Int16),
            ),
        ] {
            let mut c = write_port(1, NDFileMode::Stream as i32);
            c.file_base.set_num_capture(10);
            capture_on(&mut c);
            let mut log = Log::default();
            c.process_array(&first, &mut log);
            let r = c.process_array(&next, &mut log);
            assert_eq!(frames(&log), [1, 2], "{case}");
            assert!(r.trace.is_empty(), "{case}: {:?}", r.trace);
        }
    }

    /// C registers the frame a file opens with (NDPluginFile.cpp:64), so a
    /// non-lazy stream checks its first frame against the array before the
    /// capture, while a lazy one opens with, and registers, the frame.
    #[test]
    fn a_first_stream_frame_is_checked_against_the_array_it_opened_with() {
        for (lazy, handed_on) in [(0, vec![]), (1, vec![2])] {
            let mut c = write_port(lazy, NDFileMode::Stream as i32);
            c.file_base.set_num_capture(10);
            c.latest_array = Some(Arc::new(array(1)));
            capture_on(&mut c);
            let mut log = Log::default();
            let r = c.process_array(&shaped(2, &[8], NDDataType::UInt8), &mut log);
            assert_eq!(frames(&log), handed_on, "lazy {lazy}");
            let refused = error_lines(&[
                "NDPluginFile::isFrameValid: WARNING: Frame dimensions have changed X:4,8 Y:0,0]\n",
            ]);
            assert_eq!(r.trace == refused, lazy == 0, "lazy {lazy}: {:?}", r.trace);
        }
    }

    /// C doCapture(1) registers the array before the capture
    /// (NDPluginFile.cpp:470), and buffers only frames that match it (:756).
    #[test]
    fn a_capture_buffers_only_frames_matching_the_array_before_it() {
        let mut c = write_port(0, NDFileMode::Capture as i32);
        c.file_base.set_num_capture(10);
        c.latest_array = Some(Arc::new(array(1)));
        capture_on(&mut c);
        let r = c.process_array(&shaped(2, &[8], NDDataType::UInt8), &mut ());
        assert_eq!(c.file_base.num_captured(), 0);
        assert_eq!(
            r.trace,
            error_lines(&[
                "NDPluginFile::isFrameValid: WARNING: Frame dimensions have changed X:4,8 Y:0,0]\n",
            ])
        );
        c.process_array(&Arc::new(array(3)), &mut ());
        assert_eq!(c.file_base.num_captured(), 1);
    }

    /// `"%s::%s: ERROR, must collect an array to get dimensions first\n"`
    /// (NDPluginFile.cpp:435): Capture and Stream alike, Capture left 0.
    #[test]
    fn capture_without_an_array_fails_unless_lazy_as_c_do_capture_does() {
        for mode in [1, 2] {
            let mut c = write_port(0, mode);
            let out = capture_on(&mut c);
            assert_eq!(out.verdict, zeroed(false));
            assert!(out.settled);
            assert_eq!(
                out.trace,
                error_lines(&[
                    "NDPluginFile::doCapture: ERROR, must collect an array to get dimensions first\n",
                    &refused_line(c.params.capture.unwrap(), 1),
                ])
            );
            assert_eq!(message(&c, &out).as_deref(), Some(""));
        }
    }

    /// `"%s::%s ERROR: No arrays collected: cannot allocate capture buffer\n"`
    /// (NDPluginFile.cpp:465): a lazy Capture still needs an array.
    #[test]
    fn a_lazy_capture_without_an_array_fails_as_c_do_capture_does() {
        let mut c = write_port(1, 1);
        let out = capture_on(&mut c);
        assert_eq!(out.verdict, zeroed(false));
        assert!(out.settled);
        assert_eq!(
            out.trace,
            error_lines(&[
                "NDPluginFile::doCapture ERROR: No arrays collected: cannot allocate capture buffer\n",
                &refused_line(c.params.capture.unwrap(), 1),
            ])
        );
    }

    /// NDPluginFile.cpp:452 makes only capture=1 an error in Single mode; a
    /// stop succeeds with no line and no WriteMessage, and a start still fails.
    #[test]
    fn a_stop_in_single_mode_succeeds() {
        let mut c = write_port(0, NDFileMode::Single as i32);
        c.latest_array = Some(Arc::new(array(1)));
        let capture = c.params.capture.unwrap();
        let out = c.write_int32(capture, 0, WriteVerdict::Accept(0), &mut ());
        assert_eq!(out.verdict, WriteVerdict::Accept(0));
        assert!(out.trace.is_empty(), "{:?}", out.trace);
        assert_eq!(message(&c, &out), None);
        assert!(!c.capture_active);

        let out = capture_on(&mut c);
        assert_eq!(out.verdict, zeroed(false));
        assert_eq!(
            message(&c, &out).as_deref(),
            Some("ERROR: capture not supported in Single mode")
        );
    }

    /// `if (this->lazyOpen) setStringParam(NDFileWriteMessage, "Lazy Open...");`
    /// (NDPluginFile.cpp:852): a lazy Stream starts with no array.
    #[test]
    fn a_lazy_stream_without_an_array_starts_as_c_write_int32_does() {
        let mut c = write_port(1, 2);
        let out = capture_on(&mut c);
        assert_eq!(out.verdict, WriteVerdict::Accept(1));
        assert!(!out.settled);
        assert!(out.trace.is_empty());
        assert_eq!(message(&c, &out).as_deref(), Some("Lazy Open..."));
    }

    /// `"%s::%s: ERROR, no valid array to write"` (NDPluginFile.cpp:816):
    /// WriteFile drops back to 0, WriteMessage is untouched, the write
    /// fails.
    #[test]
    fn write_file_without_an_array_prints_as_c_write_int32_does() {
        let mut c = write_port(0, 0);
        let write_file = c.params.write_file.unwrap();
        let out = c.write_int32(write_file, 1, WriteVerdict::Accept(1), &mut ());
        assert_eq!(out.verdict, zeroed(false));
        assert!(out.settled);
        assert!(out.side.is_empty());
        assert_eq!(
            out.trace,
            error_lines(&[
                "NDPluginFile::writeInt32: ERROR, no valid array to write",
                &refused_line(write_file, 1),
            ])
        );
    }

    /// C's `if (status)` line (NDPluginFile.cpp:867).
    fn refused_line(reason: usize, value: i32) -> String {
        format!("NDPluginFile::writeInt32 error, status=3 function={reason}, value={value}\n")
    }

    /// The status C drops at NDPluginFile.cpp:865 fails the write: the base
    /// class's, readFileBase's and writeFileBase's. A Capture flush of an
    /// empty buffer sets WriteStatus but leaves writeFileBase's status at
    /// success (:270-276), and succeeds.
    #[test]
    fn a_write_fails_with_the_status_c_drops() {
        let mut c = write_port(0, 0);
        let clamp = WriteVerdict::Refuse {
            keep: 1,
            message: String::new(),
        };
        let out = c.write_int32(999, 98, clamp.clone(), &mut ());
        assert_eq!(out.verdict, clamp);
        assert_eq!(out.trace, error_lines(&[&refused_line(999, 98)]));

        let read_file = c.params.read_file.unwrap();
        let out = c.write_int32(read_file, 1, WriteVerdict::Accept(1), &mut ());
        assert_eq!(out.verdict, zeroed(false));
        assert_eq!(
            out.trace.last(),
            error_lines(&[&refused_line(read_file, 1)]).last()
        );

        let p = c.params;
        let dir = std::env::temp_dir().to_string_lossy().into_owned() + "/";
        c.store_octet(p.file_path.unwrap(), dir.as_bytes());
        c.store_octet(p.file_template.unwrap(), b"%s%s_%d.x");
        c.latest_array = Some(Arc::new(array(1)));
        c.writer.lock().fail_open = true;
        let write_file = p.write_file.unwrap();
        let out = c.write_int32(write_file, 1, WriteVerdict::Accept(1), &mut ());
        assert_eq!(out.verdict, zeroed(false));
        assert_eq!(
            out.trace.last(),
            error_lines(&[&refused_line(write_file, 1)]).last()
        );

        c.store_int32(p.write_mode.unwrap(), WriteVerdict::Accept(1).into());
        let out = c.write_int32(write_file, 1, WriteVerdict::Accept(1), &mut ());
        assert_eq!(out.verdict, WriteVerdict::Accept(0));
        assert_eq!(side_int(&out, p.write_status.unwrap()), Some(1));
    }

    /// writeFileBase's DeleteDriverFile step fails its status once the
    /// write has landed (NDPluginFile.cpp:376-391): WriteFile fails, C says
    /// why only when `remove` does, and WriteStatus stays the write's. An
    /// empty Capture buffer leaves the status clean, so the step still runs.
    #[test]
    fn a_driver_file_left_undeleted_fails_write_file() {
        let missing = std::env::temp_dir()
            .join(format!("nodel-{}", std::process::id()))
            .join("raw");
        let missing = missing.to_str().unwrap().to_string();
        let unremoved = format!(
            "NDPluginFile::writeFileBase: error deleting file {missing}, error=No such file or directory\n"
        );
        let empty = "NDPluginFile::writeFileBase: ERROR, capture buffer is empty\n";
        for (mode, frame, lines, status) in [
            (
                0,
                with_str_attr(array(1), "DriverFileName", &missing),
                vec![unremoved.as_str()],
                0,
            ),
            (0, with_i32_attr(array(1), "DriverFileName", 7), vec![], 0),
            (
                1,
                with_str_attr(array(1), "DriverFileName", &missing),
                vec![empty, unremoved.as_str()],
                1,
            ),
        ] {
            let mut c = base_port();
            let p = c.params;
            c.store_int32(p.write_mode.unwrap(), WriteVerdict::Accept(mode).into());
            c.file_base.delete_driver_file = true;
            c.latest_array = Some(Arc::new(frame));
            let out = write_file(&mut c);
            assert_eq!(out.verdict, zeroed(false), "{lines:?}");
            let refused = refused_line(p.write_file.unwrap(), 1);
            let mut want = lines.clone();
            want.push(&refused);
            assert_eq!(out.trace, error_lines(&want));
            assert_eq!(side_int(&out, p.write_status.unwrap()), Some(status));
        }
    }

    /// A DeleteDriverFile write takes effect at the next write, with no
    /// capture started in between (NDPluginFile.cpp:378).
    #[test]
    fn delete_driver_file_is_read_at_each_write() {
        let missing = std::env::temp_dir()
            .join(format!("nolatch-{}", std::process::id()))
            .join("raw");
        let missing = missing.to_str().unwrap().to_string();
        let mut c = base_port();
        let p = c.params;
        c.latest_array = Some(Arc::new(with_str_attr(
            array(1),
            "DriverFileName",
            &missing,
        )));
        for (delete, ok) in [(1, false), (0, true)] {
            c.store_int32(
                p.delete_driver_file.unwrap(),
                WriteVerdict::Accept(delete).into(),
            );
            assert_eq!(write_file(&mut c).verdict, zeroed(ok), "{delete}");
        }
    }

    /// processCallbacks drops writeFileBase's status (NDPluginFile.cpp:751),
    /// not the line its DeleteDriverFile step prints.
    #[test]
    fn a_saved_frame_prints_why_its_driver_file_stays() {
        let missing = std::env::temp_dir()
            .join(format!("nosave-{}", std::process::id()))
            .join("raw");
        let missing = missing.to_str().unwrap().to_string();
        let mut c = base_port();
        c.auto_save = true;
        c.file_base.delete_driver_file = true;
        let frame = with_str_attr(array(2), "DriverFileName", &missing);
        let result = c.process_array(&Arc::new(frame), &mut ());
        assert_eq!(
            result.trace,
            error_lines(&[&format!(
                "NDPluginFile::writeFileBase: error deleting file {missing}, error=No such file or directory\n"
            )])
        );
    }

    /// NDPluginFile.cpp:808-822: WriteFile writes inside the write, leaves
    /// the readbacks for the same callParamCallbacks, and drops back to 0.
    #[test]
    fn write_file_writes_inside_the_write_as_c_write_int32_does() {
        let mut c = write_port(0, 0);
        let p = c.params;
        let dir = std::env::temp_dir().to_string_lossy().into_owned() + "/";
        c.store_octet(p.file_path.unwrap(), dir.as_bytes());
        c.store_octet(p.file_template.unwrap(), b"%s%s_%3.3d.x");
        c.store_int32(p.auto_increment.unwrap(), WriteVerdict::Accept(1).into());
        c.store_int32(p.file_number.unwrap(), WriteVerdict::Accept(7).into());
        c.latest_array = Some(Arc::new(array(1)));
        let out = c.write_int32(p.write_file.unwrap(), 1, WriteVerdict::Accept(1), &mut ());
        assert_eq!(out.verdict, WriteVerdict::Accept(0));
        assert_eq!(c.writer.lock().writes, 1);
        assert_eq!(side_int(&out, p.write_status.unwrap()), Some(0));
        assert_eq!(side_int(&out, p.file_number.unwrap()), Some(8));
    }

    /// A writer whose `write_file` holds until the test lets it go.
    struct GateWriter(Arc<std::sync::Barrier>);

    impl NDFileWriter for GateWriter {
        fn open_file(&mut self, _p: &Path, _m: NDFileOpenMode, _a: &NDArray) -> ADResult<()> {
            Ok(())
        }
        fn write_file(&mut self, _a: &Arc<NDArray>) -> ADResult<()> {
            self.0.wait(); // entered
            self.0.wait(); // released
            Ok(())
        }
        fn read_file(&mut self, _pool: &crate::ndarray_pool::NDArrayPool) -> ADResult<NDArray> {
            Ok(array(0))
        }
        fn close_file(&mut self) -> ADResult<()> {
            Ok(())
        }
    }

    /// C unlocks the port around `writeFile` (NDPluginFile.cpp:247-251), so
    /// a frame callback during a busy WriteFile runs instead of queueing
    /// until the file is written.
    #[test]
    fn a_frame_during_a_busy_write_file_is_not_blocked() {
        let gate = Arc::new(std::sync::Barrier::new(2));
        let mut base = asyn_rs::port::PortDriverBase::new(
            "F",
            1,
            Default::default(),
            asyn_rs::port::InterfaceMask::NONE,
            asyn_rs::port::InterfaceMask::NONE,
        );
        crate::params::ndarray_driver::NDArrayDriverParams::create(&mut base).unwrap();
        let mut c = FilePluginController::new(GateWriter(Arc::clone(&gate)));
        c.register_params(&mut base).unwrap();
        let p = c.params;
        c.store_octet(
            p.file_path.unwrap(),
            (std::env::temp_dir().to_string_lossy() + "/").as_bytes(),
        );
        c.store_octet(p.file_template.unwrap(), b"%s%s_%d.x");
        c.latest_array = Some(Arc::new(array(1)));
        let ctrl = Arc::new(Mutex::new(c));

        let writing = {
            let ctrl = Arc::clone(&ctrl);
            std::thread::spawn(move || {
                ctrl.lock()
                    .write_int32(p.write_file.unwrap(), 1, WriteVerdict::Accept(1), &mut ())
            })
        };
        gate.wait(); // the write is inside write_file
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        let frame = {
            let ctrl = Arc::clone(&ctrl);
            std::thread::spawn(move || {
                ctrl.lock().process_array(&Arc::new(array(2)), &mut ());
                done_tx.send(()).unwrap();
            })
        };
        let returned = done_rx.recv_timeout(std::time::Duration::from_secs(5));
        gate.wait(); // release the write
        assert!(returned.is_ok(), "process_array waited for write_file");
        frame.join().unwrap();
        let out = writing.join().unwrap();
        assert_eq!(side_int(&out, p.write_status.unwrap()), Some(0));
        assert_eq!(ctrl.lock().latest_array.as_ref().unwrap().unique_id, 2);
    }

    /// NDPluginFile.cpp:189-193: the array ReadFile reads goes downstream
    /// from the write, and ReadFile drops back to 0 (:829).
    #[test]
    fn read_file_publishes_from_the_write_as_c_read_file_base_does() {
        let mut c = write_port(0, 0);
        c.writer.lock().readable = true;
        let read_file = c.params.read_file.unwrap();
        let out = c.write_int32(read_file, 1, WriteVerdict::Accept(1), &mut ());
        assert_eq!(out.verdict, WriteVerdict::Accept(0));
        let crate::plugin::runtime::Published::Read(read) = &out.publish else {
            panic!("ReadFile publishes its array: {:?}", out.publish);
        };
        assert_eq!(read.unique_id, 77);
        assert!(Arc::ptr_eq(read, c.latest_array.as_ref().unwrap()));
        assert_eq!(side_int(&out, c.params.write_status.unwrap()), Some(0));
    }

    /// asynNDArrayDriver.cpp:216-218 via readFileBase (:146): a ReadFile
    /// makes the name, so AutoIncrement moves FileNumber, read or not.
    #[test]
    fn read_file_moves_file_number_as_c_create_file_name_does() {
        for readable in [true, false] {
            let mut c = write_port(0, 0);
            let p = c.params;
            c.writer.lock().readable = readable;
            c.store_octet(p.file_template.unwrap(), b"%s%s_%d.x");
            c.store_int32(p.auto_increment.unwrap(), WriteVerdict::Accept(1).into());
            c.store_int32(p.file_number.unwrap(), WriteVerdict::Accept(5).into());
            let out = c.write_int32(p.read_file.unwrap(), 1, WriteVerdict::Accept(1), &mut ());
            assert_eq!(
                side_int(&out, p.file_number.unwrap()),
                Some(6),
                "{readable}"
            );
            assert_eq!(c.file_base.full_file_name(), b"_5.x");
        }
    }

    /// A setting written before a Capture is what the capture runs with:
    /// both are applied on the write path, in write order.
    #[test]
    fn a_capture_runs_with_the_settings_written_before_it() {
        let mut c = write_port(0, 0);
        let p = c.params;
        c.latest_array = Some(Arc::new(array(1)));
        c.write_int32(p.write_mode.unwrap(), 2, WriteVerdict::Accept(2), &mut ());
        let out = capture_on(&mut c);
        assert_eq!(out.verdict, WriteVerdict::Accept(1));
        assert!(c.capture_active);
        assert!(c.file_base.is_open(), "a non-lazy stream opens at capture");
    }

    /// NDPluginFile.cpp:855-856: FreeCapture frees the buffer whatever the
    /// written value.
    #[test]
    fn free_capture_frees_on_any_write_as_c_write_int32_does() {
        let mut c = capture_controller(false);
        c.params.free_capture = Some(66);
        c.file_base.set_num_capture(10); // short of it: buffered, never written
        c.process_array(&Arc::new(array(1)), &mut ());
        assert_eq!(c.file_base.num_captured(), 1);
        let out = c.write_int32(66, 0, WriteVerdict::Accept(0), &mut ());
        assert_eq!(c.file_base.num_captured(), 0);
        assert_eq!(side_int(&out, NUM_CAPTURED), Some(0));
    }

    /// A Single-mode port named `/d/f_<n>` with a frame to write and the
    /// WriteMessage/WriteStatus readbacks wired.
    fn base_port() -> FilePluginController<MockWriter> {
        let mut c = write_port(0, 0);
        c.file_base.file_path = "/d/".into();
        c.file_base.file_name = "f".into();
        c.file_base.file_template = "%s%s_%d".into();
        c.latest_array = Some(Arc::new(array(1)));
        c
    }

    /// `base_port`'s first name: checkPath terminates `/d/` with the OS
    /// separator, as C on Windows does.
    fn d_f0() -> String {
        format!("/d{}f_0", std::path::MAIN_SEPARATOR)
    }

    fn write_file(c: &mut FilePluginController<MockWriter>) -> WriteOutcome<i32> {
        let reason = c.params.write_file.unwrap();
        c.write_int32(reason, 1, WriteVerdict::Accept(1), &mut ())
    }

    fn error_lines(lines: &[&str]) -> Vec<(TraceMask, String)> {
        lines
            .iter()
            .map(|l| (TraceMask::ERROR, l.to_string()))
            .collect()
    }

    /// `f`'s result and what it printed to this thread's stderr.
    fn stderr_of<R>(f: impl FnOnce() -> R) -> (R, String) {
        #[derive(Clone, Default)]
        struct Sink(std::rc::Rc<std::cell::RefCell<Vec<u8>>>);
        impl std::io::Write for Sink {
            fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
                std::cell::RefCell::borrow_mut(&self.0).extend_from_slice(buf);
                Ok(buf.len())
            }
            fn flush(&mut self) -> std::io::Result<()> {
                Ok(())
            }
        }
        let sink = Sink::default();
        let r = epics_libcom_rs::runtime::stdio::redirect_stderr(sink.clone(), f);
        let printed = String::from_utf8(sink.0.take()).unwrap();
        (r, printed)
    }

    /// NDPluginFile.cpp:66-73: the writer's own lines, then C's, and C's
    /// text in WriteMessage; on stderr only what the writer's library said
    /// beside its line, as C's HDF5 prints its own.
    #[test]
    fn a_failed_open_prints_open_file_base_after_the_writer() {
        let mut c = base_port();
        c.writer.lock().fail_open = true;
        c.writer.lock().open_cause = Some("disk full".into());
        let (_, stderr) = stderr_of(|| write_file(&mut c));
        assert_eq!(stderr, "NDPluginFile::openFileBase: disk full\n");

        let mut c = base_port();
        c.writer.lock().fail_open = true;
        let (out, stderr) = stderr_of(|| write_file(&mut c));
        assert_eq!(stderr, "", "the writer's line says why");
        assert_eq!(
            out.trace,
            error_lines(&[
                "Mock::openFile cannot open\n",
                &format!(
                    "NDPluginFile::openFileBase Error opening file {}, status=3\n",
                    d_f0()
                ),
                &refused_line(c.params.write_file.unwrap(), 1),
            ])
        );
        assert_eq!(
            message(&c, &out),
            Some(format!("Error opening file {}, status=3", d_f0()))
        );
        assert_eq!(side_int(&out, c.params.write_status.unwrap()), Some(1));
    }

    /// NDPluginFile.cpp:254-260, from a frame (AutoSave) as from WriteFile.
    #[test]
    fn a_failed_frame_write_prints_write_file_base() {
        let mut c = base_port();
        c.auto_save = true;
        c.writer.lock().fail_write_after = Some(0);
        let (result, stderr) = stderr_of(|| c.process_array(&Arc::new(array(2)), &mut ()));
        assert_eq!(
            stderr,
            "NDPluginFile::writeFileBase: unsupported conversion: disk full\n"
        );
        assert_eq!(
            result.trace,
            error_lines(&["NDPluginFile::writeFileBase Error writing file, status=3\n"])
        );
        let message = result.param_updates.iter().rev().find_map(|u| match u {
            ParamUpdate::Octet { reason, value, .. } if Some(*reason) == c.params.write_message => {
                Some(String::from_utf8(value.clone()).unwrap())
            }
            _ => None,
        });
        assert_eq!(message.as_deref(), Some("Error writing file, status=3"));
    }

    /// NDPluginFile.cpp:104-127: a failed close, and a temp file that cannot
    /// be renamed — the mock never creates it.
    #[test]
    fn a_failed_close_or_rename_prints_close_file_base() {
        let mut c = base_port();
        c.writer.lock().fail_close = true;
        let (out, stderr) = stderr_of(|| write_file(&mut c));
        assert_eq!(
            stderr,
            "NDPluginFile::closeFileBase: unsupported conversion: disk full\n"
        );
        assert_eq!(
            out.trace,
            error_lines(&[
                "NDPluginFile::closeFileBase Error closing file, status=3\n",
                &refused_line(c.params.write_file.unwrap(), 1),
            ])
        );
        assert_eq!(
            message(&c, &out).as_deref(),
            Some("Error closing file, status=3")
        );

        let mut c = base_port();
        c.file_base.temp_suffix = ".tmp".into();
        let (out, stderr) = stderr_of(|| write_file(&mut c));
        assert_eq!(stderr, "", "a rename has no writer error");
        let text = format!("Error renaming temporary file {0}.tmp to {0}", d_f0());
        assert_eq!(
            out.trace,
            error_lines(&[
                &format!("NDPluginFile::closeFileBase {text}\n"),
                &refused_line(c.params.write_file.unwrap(), 1),
            ])
        );
        assert_eq!(message(&c, &out), Some(text));
    }

    /// C `createFileName` runs `checkPath` first (asynNDArrayDriver.cpp:203),
    /// so a WriteFile or ReadFile open terminates FilePath and refreshes
    /// FilePathExists, whatever FilePath was holding.
    #[test]
    fn write_file_and_read_file_check_the_path_as_create_file_name_does() {
        let dir = std::env::temp_dir().join(format!("fc-checkpath-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        for op in ["WriteFile", "ReadFile"] {
            let mut c = base_port();
            c.file_base.file_path = dir.display().to_string().into();
            let reason = match op {
                "WriteFile" => c.params.write_file,
                _ => c.params.read_file,
            };
            let out = c.write_int32(reason.unwrap(), 1, WriteVerdict::Accept(1), &mut ());
            assert_eq!(
                c.file_base.full_file_name(),
                format!("{}{}f_0", dir.display(), std::path::MAIN_SEPARATOR).as_bytes(),
                "{op}"
            );
            assert_eq!(
                side_int(&out, c.params.file_path_exists.unwrap()),
                Some(1),
                "{op}"
            );
        }
        std::fs::remove_dir_all(&dir).ok();
    }

    /// NDPluginFile.cpp:47-52: no file is opened and FileNumber stays. The
    /// Rust side also says so for a read, which C leaves at WriteStatus OK.
    #[test]
    fn a_template_no_name_fits_fails_every_open() {
        const TEMPLATE: &str = "%s%s_%.70000d.tif";
        const LINE: &str =
            "createFileName: error creating full file name, fileTemplate=%s%s_%.70000d.tif\n";
        let failed = |c: &FilePluginController<MockWriter>, out: &WriteOutcome<i32>, op: &str| {
            assert!(
                out.trace.iter().any(|(_, l)| l == LINE),
                "{op}: {:?}",
                out.trace
            );
            assert_eq!(
                message(c, out).as_deref(),
                Some("Error creating full file name"),
                "{op}"
            );
            assert_eq!(
                side_int(out, c.params.write_status.unwrap()),
                Some(1),
                "{op}"
            );
            assert_eq!(c.file_base.file_number, 5, "{op}");
            // A capture start clears it (:847).
            let name = c.file_base.full_file_name();
            assert_eq!(name.ends_with(b"f_4"), op != "Stream", "{op}");
            assert_eq!(name.is_empty(), op == "Stream", "{op}");
            assert_eq!(c.writer.lock().opens, 1, "{op}");
        };
        for op in ["WriteFile", "ReadFile", "Stream"] {
            let mut c = base_port();
            c.file_base.file_number = 4;
            c.file_base.auto_increment = true;
            write_file(&mut c);
            c.file_base.file_template = TEMPLATE.into();
            let out = match op {
                "WriteFile" => write_file(&mut c),
                "ReadFile" => {
                    let reason = c.params.read_file.unwrap();
                    c.write_int32(reason, 1, WriteVerdict::Accept(1), &mut ())
                }
                _ => {
                    let mode = c.params.write_mode.unwrap();
                    let stream = NDFileMode::Stream as i32;
                    c.store_int32(mode, WriteVerdict::Accept(stream).into());
                    capture_on(&mut c)
                }
            };
            failed(&c, &out, op);
        }
    }

    /// NDPluginFile.cpp:160-180, the double space included.
    #[test]
    fn a_failed_read_prints_read_file_base() {
        let mut c = base_port();
        let reason = c.params.read_file.unwrap();
        let (out, stderr) =
            stderr_of(|| c.write_int32(reason, 1, WriteVerdict::Accept(1), &mut ()));
        assert_eq!(
            stderr,
            "NDPluginFile::readFileBase: unsupported conversion: n/a\n"
        );
        assert_eq!(
            out.trace,
            error_lines(&[
                &format!(
                    "NDPluginFile::readFileBase Error  file {}, status=3\n",
                    d_f0()
                ),
                &refused_line(reason, 1),
            ])
        );
        assert_eq!(
            message(&c, &out),
            Some(format!("Error  file {}, status=3", d_f0()))
        );

        let mut c = base_port();
        c.writer.lock().fail_open = true;
        let (out, stderr) =
            stderr_of(|| c.write_int32(reason, 1, WriteVerdict::Accept(1), &mut ()));
        assert_eq!(stderr, "", "the writer's line says why");
        assert_eq!(
            out.trace,
            error_lines(&[
                "Mock::openFile cannot open\n",
                &format!(
                    "NDPluginFile::readFileBase Error opening file {}, status=3\n",
                    d_f0()
                ),
                &refused_line(reason, 1),
            ])
        );
        // C ignores the close's status after a read (NDPluginFile.cpp:181),
        // not what HDF5 prints.
        let mut c = base_port();
        c.writer.lock().readable = true;
        c.writer.lock().fail_close = true;
        let (out, stderr) =
            stderr_of(|| c.write_int32(reason, 1, WriteVerdict::Accept(1), &mut ()));
        assert_eq!(
            stderr,
            "NDPluginFile::readFileBase: unsupported conversion: disk full\n"
        );
        assert!(out.trace.is_empty(), "{:?}", out.trace);
    }

    const CAPTURE: usize = 66;

    /// Holds a writer call part way: the call and the test meet once as it
    /// starts and once to let it go on.
    #[derive(Clone)]
    struct Gate(Arc<std::sync::Barrier>);

    impl Gate {
        fn new() -> Self {
            Self(Arc::new(std::sync::Barrier::new(2)))
        }

        fn meet(&self) {
            self.0.wait();
        }
    }

    /// A writer whose open, write or close can be held part way, logging
    /// each call in the order the file sees them.
    #[derive(Default)]
    struct HeldWriter {
        log: Arc<Mutex<Vec<&'static str>>>,
        open: bool,
        hold_open: Option<Gate>,
        hold_write: Option<Gate>,
        hold_close: Option<Gate>,
        hold_attrs: Option<Gate>,
        fail_next_open: bool,
        fail_next_write: bool,
        fail_next_close: bool,
        abort_next_write: bool,
        writes_on_close: bool,
        /// Make the file each open names, so a TempSuffix rename has one
        /// to move.
        makes_files: bool,
        /// One frame per file.
        single_image: bool,
    }

    impl NDFileWriter for HeldWriter {
        fn open_file(&mut self, p: &Path, _m: NDFileOpenMode, _a: &NDArray) -> ADResult<()> {
            if let Some(gate) = self.hold_open.take() {
                gate.meet();
                gate.meet();
            }
            if std::mem::take(&mut self.fail_next_open) {
                self.log.lock().push("open failed");
                return Err(ADError::UnsupportedConversion("open failed".into()));
            }
            if self.makes_files {
                std::fs::write(p, b"")?;
            }
            self.log.lock().push("open");
            self.open = true;
            Ok(())
        }
        fn write_file(&mut self, _a: &Arc<NDArray>) -> ADResult<()> {
            if let Some(gate) = self.hold_write.take() {
                gate.meet();
                gate.meet();
            }
            if std::mem::take(&mut self.abort_next_write) {
                self.open = false;
                self.log.lock().push("aborted");
                return Err(ADError::Aborted(Box::new(ADError::UnsupportedConversion(
                    "abort".into(),
                ))));
            }
            if std::mem::take(&mut self.fail_next_write) {
                return Err(ADError::UnsupportedConversion("write failed".into()));
            }
            if !self.open {
                self.log.lock().push("write with no file");
                return Err(ADError::UnsupportedConversion("no file open".into()));
            }
            self.log.lock().push("write");
            Ok(())
        }
        fn read_file(&mut self, _pool: &crate::ndarray_pool::NDArrayPool) -> ADResult<NDArray> {
            Err(ADError::UnsupportedConversion("n/a".into()))
        }
        fn close_file(&mut self) -> ADResult<()> {
            if let Some(gate) = self.hold_close.take() {
                gate.meet();
                gate.meet();
            }
            if std::mem::take(&mut self.open) {
                self.log.lock().push("close");
            }
            if std::mem::take(&mut self.fail_next_close) {
                return Err(ADError::UnsupportedConversion("disk full".into()));
            }
            Ok(())
        }
        fn supports_multiple_arrays(&self) -> bool {
            !self.single_image
        }
        fn writes_incrementally(&self) -> bool {
            !self.writes_on_close
        }
        fn set_plugin_attributes(&mut self, _a: &NDAttributeList) {
            if let Some(gate) = self.hold_attrs.take() {
                gate.meet();
                gate.meet();
            }
        }
    }

    type SharedPort = Arc<Mutex<FilePluginController<HeldWriter>>>;

    /// A port behind its lock, streaming with NumCapture 0, and its file log.
    fn streaming(lazy: bool) -> (SharedPort, Arc<Mutex<Vec<&'static str>>>) {
        let writer = HeldWriter::default();
        let log = Arc::clone(&writer.log);
        let mut c = FilePluginController::new(writer);
        c.set_port_name("F");
        c.params.capture = Some(CAPTURE);
        c.params.write_status = Some(WRITE_STATUS);
        c.params.num_captured = Some(NUM_CAPTURED);
        c.file_base.set_mode(NDFileMode::Stream);
        c.file_base.set_num_capture(0);
        c.lazy_open = lazy;
        c.latest_array = Some(Arc::new(array(0)));
        let port = Arc::new(Mutex::new(c));
        capture_write(&port, 1);
        assert!(port.lock().capture_active);
        (port, log)
    }

    fn capture_write(port: &SharedPort, value: i32) -> WriteOutcome<i32> {
        let verdict = WriteVerdict::Accept(value);
        FileControl::write_int32(&mut port.lock(), CAPTURE, value, verdict, &mut ())
    }

    fn spawn_frame(port: &SharedPort, id: i32) -> std::thread::JoinHandle<ProcessResult> {
        let port = Arc::clone(port);
        std::thread::spawn(move || {
            FileControl::process_array(&mut port.lock(), &Arc::new(array(id)), &mut ())
        })
    }

    fn spawn_stop(port: &SharedPort) -> std::thread::JoinHandle<WriteOutcome<i32>> {
        let port = Arc::clone(port);
        std::thread::spawn(move || capture_write(&port, 0))
    }

    /// Wait, while a held writer call has the port lock let go, until the
    /// other thread's lock section has run: it holds the lock, or `ran`
    /// shows its effect, in which case the lock comes back held.
    fn until_its_section<'a>(
        port: &'a SharedPort,
        what: &str,
        ran: impl Fn(&FilePluginController<HeldWriter>) -> bool,
    ) -> Option<MutexGuard<'a, FilePluginController<HeldWriter>>> {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        loop {
            match port.try_lock() {
                None => return None,
                Some(c) if ran(&c) => return Some(c),
                Some(_) => {}
            }
            assert!(std::time::Instant::now() < deadline, "{what}");
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
    }

    /// A frame that comes in while a stop's close has the port lock released
    /// finds the capture ended: it opens no second file and writes nothing.
    #[test]
    fn a_frame_during_the_stop_close_opens_no_file() {
        let (port, log) = streaming(false);
        let gate = Gate::new();
        port.lock().writer.lock().hold_close = Some(gate.clone());
        let stop = spawn_stop(&port);
        gate.meet();
        let frame = spawn_frame(&port, 1);
        // A frame that wrongly opens a file waits on the writer the close
        // holds, with the port lock.
        drop(until_its_section(&port, "the frame never ran", |c| {
            c.latest_array.as_ref().is_some_and(|a| a.unique_id == 1)
        }));
        gate.meet();
        stop.join().unwrap();
        let r = frame.join().unwrap();

        assert_eq!(*log.lock(), ["open", "close"]);
        let c = port.lock();
        assert!(!c.file_base.is_open());
        assert!(!c.capture_active);
        assert_eq!(int_update(&r.param_updates, CAPTURE), None);
    }

    /// A stop that comes in while a lazy frame's open is under way closes the
    /// file after the frame's write, never between the open and the write.
    #[test]
    fn a_stop_during_a_lazy_open_closes_after_the_write() {
        let (port, log) = streaming(true);
        let gate = Gate::new();
        port.lock().writer.lock().hold_open = Some(gate.clone());
        let frame = spawn_frame(&port, 1);
        gate.meet();
        let stop = spawn_stop(&port);
        // Held if free, so a frame that retakes the port lock between its open
        // and its write does so behind the stop's close.
        let held = until_its_section(&port, "the stop never ran", |c| !c.capture_active);
        gate.meet();
        if held.is_some() {
            let deadline =
                epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while log.lock().len() < 2 {
                assert!(
                    std::time::Instant::now() < deadline,
                    "neither the write nor the close followed the open: {:?}",
                    *log.lock()
                );
                std::thread::sleep(std::time::Duration::from_millis(1));
            }
        }
        drop(held);
        let r = frame.join().unwrap();
        let out = stop.join().unwrap();

        assert_eq!(*log.lock(), ["open", "write", "close"]);
        assert_eq!(int_update(&r.param_updates, WRITE_STATUS), Some(0));
        assert_eq!(side_int(&out, CAPTURE), Some(0));
        assert!(!port.lock().file_base.is_open());
    }

    /// A frame's posts go out once the port lock is let go, after any stop it
    /// raced, so a frame posts CAPTURE only when it ends the capture.
    #[test]
    fn a_stream_frame_posts_no_capture_state() {
        for fail in [false, true] {
            let mut c = FilePluginController::new(MockWriter::new(true));
            c.set_port_name("F");
            c.params.capture = Some(CAPTURE);
            c.params.write_status = Some(WRITE_STATUS);
            c.file_base.set_mode(NDFileMode::Stream);
            c.file_base.set_num_capture(0);
            c.latest_array = Some(Arc::new(array(0)));
            c.write_int32(CAPTURE, 1, WriteVerdict::Accept(1), &mut ());
            c.writer.lock().fail_write_number = fail.then_some(1);
            let r = c.process_array(&Arc::new(array(1)), &mut ());
            let status = int_update(&r.param_updates, WRITE_STATUS);
            assert_eq!(status, Some(fail as i32), "fail {fail}");
            assert_eq!(int_update(&r.param_updates, CAPTURE), None, "fail {fail}");
        }
    }

    /// A Stream that reaches NumCapture or gets FilePluginClose ends whatever
    /// the close returned, as C's `doCapture(0)` and `attrFileCloseCheck` do
    /// (NDPluginFile.cpp:485-486, :510-512): the next frame opens no file.
    #[test]
    fn a_failed_close_at_the_end_of_a_stream_ends_the_capture() {
        for close_attr in [false, true] {
            let mut c = FilePluginController::new(MockWriter::new(true));
            c.set_port_name("F");
            c.params.capture = Some(CAPTURE);
            c.file_base.set_mode(NDFileMode::Stream);
            c.file_base.set_num_capture(if close_attr { 0 } else { 1 });
            c.latest_array = Some(Arc::new(array(0)));
            c.write_int32(CAPTURE, 1, WriteVerdict::Accept(1), &mut ());
            c.writer.lock().fail_close = true;
            let frame = if close_attr {
                with_i32_attr(array(1), "FilePluginClose", 1)
            } else {
                array(1)
            };
            let r = c.process_array(&Arc::new(frame), &mut ());
            let capture = int_update(&r.param_updates, CAPTURE);
            assert_eq!(capture, Some(0), "FilePluginClose {close_attr}");
            assert!(!c.capture_active, "FilePluginClose {close_attr}");
            c.process_array(&Arc::new(array(2)), &mut ());
            assert_eq!(c.writer.lock().opens, 1, "FilePluginClose {close_attr}");
        }
    }

    /// C's FilePluginClose close runs inside writeFileBase, after a rename's
    /// close and before the DeleteDriverFile step, so its failure prints
    /// between their lines (NDPluginFile.cpp:335, :359, :376-391), from a
    /// callback as from WriteFile. The close at NumCapture runs after
    /// writeFileBase (:780-782) and prints after them.
    #[test]
    fn a_failed_stream_close_prints_where_c_closes() {
        let missing = std::env::temp_dir()
            .join(format!("nodel-order-{}", std::process::id()))
            .join("raw");
        let missing = missing.to_str().unwrap().to_string();
        let unremoved = format!(
            "NDPluginFile::writeFileBase: error deleting file {missing}, error=No such file or directory\n"
        );
        let unrenamed = |name: &str| {
            format!(
                "NDPluginFile::closeFileBase Error renaming temporary file {name}.tmp to {name}\n"
            )
        };
        let (pv, renamed) = (unrenamed("pv_0.h5"), unrenamed("renamed_0.h5"));
        for (close_attr, write_file_frame) in [(true, false), (true, true), (false, false)] {
            let what = format!("FilePluginClose {close_attr}, WriteFile {write_file_frame}");
            let mut c = write_port(0, NDFileMode::Stream as i32);
            let p = c.params;
            c.file_base.file_name = b"pv".to_vec();
            c.file_base.file_template = b"%s%s_%d.h5".to_vec();
            c.file_base.temp_suffix = b".tmp".to_vec();
            c.file_base.delete_driver_file = true;
            c.file_base.set_num_capture(if close_attr { 10 } else { 1 });
            c.latest_array = Some(Arc::new(array(0)));
            capture_on(&mut c);
            let mut frame = with_str_attr(array(1), "DriverFileName", &missing);
            if close_attr {
                frame = with_str_attr(frame, "FilePluginFileName", "renamed");
                frame = with_i32_attr(frame, "FilePluginClose", 1);
            }
            let refused = refused_line(p.write_file.unwrap(), 1);
            let (trace, want) = if write_file_frame {
                c.latest_array = Some(Arc::new(frame));
                let out = write_file(&mut c);
                (out.trace, vec![&*pv, &*renamed, &*unremoved, &*refused])
            } else if close_attr {
                let r = c.process_array(&Arc::new(frame), &mut ());
                (r.trace, vec![&*pv, &*renamed, &*unremoved])
            } else {
                let r = c.process_array(&Arc::new(frame), &mut ());
                (r.trace, vec![&*unremoved, &*pv])
            };
            assert_eq!(trace, error_lines(&want), "{what}");
            assert!(!c.capture_active, "{what}");
        }
    }

    /// A FilePluginClose C's `getValue(NDAttrInt32)` cannot read, a string
    /// or undefined, fails writeFileBase after the write (NDPluginFile.cpp:
    /// 514-516): the frame is written but not counted, keeps its driver file
    /// and ends nothing, and a WriteFile of it fails. For a one-frame writer
    /// the close's status replaces that one (:360-361).
    #[test]
    fn an_unreadable_file_plugin_close_fails_the_frame() {
        let dir = std::env::temp_dir().join(format!("fc-closeattr-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let driver_file = dir.join("raw");
        for multi in [true, false] {
            for write_file_frame in [false, true] {
                for value in [NDAttrValue::String("1".into()), NDAttrValue::Undefined] {
                    let what = format!("multi {multi}, WriteFile {write_file_frame}, {value:?}");
                    std::fs::write(&driver_file, b"raw").unwrap();
                    let mut c = port_with(MockWriter::new(multi), 0, NDFileMode::Stream as i32);
                    let p = c.params;
                    c.file_base.delete_driver_file = true;
                    c.file_base.set_num_capture(10);
                    c.latest_array = Some(Arc::new(array(0)));
                    capture_on(&mut c);
                    let mut frame =
                        with_str_attr(array(1), "DriverFileName", driver_file.to_str().unwrap());
                    frame.attributes.add(NDAttribute::new_static(
                        "FilePluginClose",
                        "",
                        NDAttrSource::Driver,
                        value,
                    ));
                    let trace = if write_file_frame {
                        c.latest_array = Some(Arc::new(frame));
                        let out = write_file(&mut c);
                        assert_eq!(out.verdict, zeroed(!multi), "{what}");
                        out.trace
                    } else {
                        let r = c.process_array(&Arc::new(frame), &mut ());
                        let status = int_update(&r.param_updates, p.write_status.unwrap());
                        assert_ne!(status, Some(1), "{what}");
                        r.trace
                    };
                    let refused = refused_line(p.write_file.unwrap(), 1);
                    let want: &[&str] = if multi && write_file_frame {
                        &[&refused]
                    } else {
                        &[]
                    };
                    assert_eq!(trace, error_lines(want), "{what}");
                    assert_eq!(c.writer.lock().writes, 1, "{what}");
                    let counted = !multi && !write_file_frame;
                    assert_eq!(c.file_base.num_captured(), counted as usize, "{what}");
                    assert_eq!(driver_file.exists(), multi, "{what}");
                    assert!(c.capture_active, "{what}");
                    assert_eq!(c.file_base.is_open(), multi, "{what}");
                }
            }
        }
        std::fs::remove_dir_all(&dir).ok();
    }

    /// Stop and restart the capture on the controller itself, which keeps
    /// the port lock throughout, as both can run while a frame waits for it.
    fn restart(c: &mut FilePluginController<HeldWriter>) {
        c.write_int32(CAPTURE, 0, WriteVerdict::Accept(0), &mut ());
        c.write_int32(CAPTURE, 1, WriteVerdict::Accept(1), &mut ());
        assert!(c.capture_active);
    }

    /// A frame back from its write after a stop and restart, or after a
    /// Capture=1 alone, neither counts itself into the new capture nor ends
    /// it on NumCapture.
    #[test]
    fn a_frame_back_from_its_write_leaves_a_restarted_capture_alone() {
        for stop_first in [false, true] {
            let (port, log) = streaming(false);
            port.lock().file_base.set_num_capture(1);
            let gate = Gate::new();
            port.lock().writer.lock().hold_write = Some(gate.clone());
            let frame = spawn_frame(&port, 1);
            gate.meet();
            let mut held = port.lock();
            gate.meet();
            if stop_first {
                restart(&mut held);
            } else {
                held.write_int32(CAPTURE, 1, WriteVerdict::Accept(1), &mut ());
            }
            drop(held);
            let r = frame.join().unwrap();

            let what = format!("stop first {stop_first}");
            assert_eq!(*log.lock(), ["open", "write", "close", "open"], "{what}");
            let c = port.lock();
            assert!(c.capture_active, "{what}");
            assert!(c.file_base.is_open(), "{what}");
            assert_eq!(c.file_base.num_captured(), 0, "{what}");
            assert_eq!(
                int_update(&r.param_updates, NUM_CAPTURED),
                Some(0),
                "{what}"
            );
            assert_eq!(int_update(&r.param_updates, CAPTURE), None, "{what}");
        }
    }

    /// A frame that comes back from its write while a Capture=1 closes the
    /// file posts the new capture's count: its posts run after the put's.
    #[test]
    fn a_frame_back_during_a_restarts_close_posts_the_new_count() {
        let (port, log) = streaming(false);
        let (write, close) = (Gate::new(), Gate::new());
        {
            let c = port.lock();
            let mut w = c.writer.lock();
            w.hold_write = Some(write.clone());
            w.hold_close = Some(close.clone());
        }
        let frame = spawn_frame(&port, 1);
        write.meet();
        let put = {
            let port = Arc::clone(&port);
            std::thread::spawn(move || capture_write(&port, 1))
        };
        drop(until_its_section(
            &port,
            "the running capture never ended",
            |c| !c.capture_active,
        ));
        write.meet();
        close.meet();
        let r = frame.join().unwrap();
        close.meet();
        let out = put.join().unwrap();

        assert_eq!(int_stored(&r.param_updates, NUM_CAPTURED), Some(0));
        assert_eq!(side_int(&out, NUM_CAPTURED), Some(0));
        assert_eq!(int_stored(&r.param_updates, CAPTURE), None);
        assert_eq!(side_int(&out, CAPTURE), Some(1));
        assert_eq!(*log.lock(), ["open", "write", "close", "open"]);
        assert_eq!(port.lock().file_base.num_captured(), 0);
    }

    /// Capture=1 during a Stream capture closes that one's file under its
    /// own name, as Capture=0 does, and begins the next whatever the close
    /// returned.
    #[test]
    fn a_capture_put_during_a_stream_closes_its_file_and_begins_the_next() {
        let dir = std::env::temp_dir().join(format!("fc-again-{}", std::process::id()));
        for lazy in [false, true] {
            for frames in [0, 2] {
                for suffix in ["", ".tmp"] {
                    for fail_close in [false, true] {
                        let what = format!("{lazy} {frames} {suffix:?} {fail_close}");
                        std::fs::create_dir_all(&dir).unwrap();
                        let writer = HeldWriter {
                            makes_files: true,
                            ..HeldWriter::default()
                        };
                        let log = Arc::clone(&writer.log);
                        let mut c = FilePluginController::new(writer);
                        c.set_port_name("F");
                        c.params.capture = Some(CAPTURE);
                        c.params.write_file = Some(WRITE_FILE);
                        c.params.write_status = Some(WRITE_STATUS);
                        c.params.num_captured = Some(NUM_CAPTURED);
                        c.file_base.file_path = format!("{}/", dir.display()).into();
                        c.file_base.file_name = b"old".to_vec();
                        c.file_base.file_template = b"%s%s_%d".to_vec();
                        c.file_base.auto_increment = true;
                        c.file_base.temp_suffix = suffix.into();
                        c.file_base.set_mode(NDFileMode::Stream);
                        c.file_base.set_num_capture(0);
                        c.lazy_open = lazy;
                        c.latest_array = Some(Arc::new(array(0)));
                        let put = |c: &mut FilePluginController<HeldWriter>,
                                   value|
                         -> WriteOutcome<i32> {
                            c.write_int32(CAPTURE, value, WriteVerdict::Accept(value), &mut ())
                        };
                        put(&mut c, 1);
                        for id in 1..=frames {
                            c.process_array(&Arc::new(array(id)), &mut ());
                        }
                        let opened = !lazy || frames > 0;
                        assert_eq!(c.file_base.is_open(), opened, "{what}");

                        c.file_base.file_name = b"new".to_vec();
                        c.writer.lock().fail_next_close = fail_close;
                        let out = put(&mut c, 1);
                        c.writer.lock().fail_next_close = false;
                        assert_eq!(out.verdict.kept(), 1, "{what}");
                        assert_eq!(side_int(&out, CAPTURE), Some(1), "{what}");
                        assert_eq!(side_int(&out, WRITE_FILE), Some(1), "{what}");
                        assert_eq!(side_int(&out, NUM_CAPTURED), Some(0), "{what}");
                        let failed = opened && fail_close;
                        assert_eq!(side_int(&out, WRITE_STATUS), Some(failed as i32), "{what}");
                        assert_eq!(out.trace.is_empty(), !failed, "{what}");
                        assert!(c.capture_active, "{what}");
                        assert_eq!(c.file_base.is_open(), !lazy, "{what}");

                        c.process_array(&Arc::new(array(9)), &mut ());
                        let stop = put(&mut c, 0);
                        assert!(stop.trace.is_empty(), "{what}: {:?}", stop.trace);
                        assert!(!c.capture_active && !c.file_base.is_open(), "{what}");

                        let mut calls = Vec::new();
                        if opened {
                            calls.push("open");
                            calls.extend((0..frames).map(|_| "write"));
                            calls.push("close");
                        }
                        calls.extend(["open", "write", "close"]);
                        assert_eq!(*log.lock(), calls, "{what}");
                        let mut files: Vec<_> = std::fs::read_dir(&dir)
                            .unwrap()
                            .map(|e| e.unwrap().file_name().into_string().unwrap())
                            .collect();
                        files.sort();
                        let want: &[&str] = if opened {
                            &["new_1", "old_0"]
                        } else {
                            &["new_0"]
                        };
                        assert_eq!(files, want, "{what}");
                        std::fs::remove_dir_all(&dir).unwrap();
                    }
                }
            }
        }
    }

    /// A Capture=1 that is refused has ended the running capture all the
    /// same, as C sets NDFileCapture 0 before `doCapture` checks anything
    /// (NDPluginFile.cpp:837): no frame after it is written.
    #[test]
    fn a_refused_capture_put_leaves_no_capture_running() {
        // The new file cannot be opened.
        let (port, log) = streaming(false);
        port.lock().writer.lock().fail_next_open = true;
        let out = capture_write(&port, 1);
        assert_eq!(out.verdict.kept(), 0);
        assert_eq!(side_int(&out, CAPTURE), Some(0));
        assert_eq!(side_int(&out, WRITE_STATUS), Some(1));
        spawn_frame(&port, 1).join().unwrap();
        assert_eq!(*log.lock(), ["open", "close", "open failed"]);
        assert!(!port.lock().capture_active && !port.lock().file_base.is_open());

        // A lazy capture that has no array yet, started again without
        // LazyOpen.
        let mut c = write_port(1, NDFileMode::Stream as i32);
        let p = c.params;
        capture_on(&mut c);
        assert!(c.capture_active);
        c.lazy_open = false;
        let out = capture_on(&mut c);
        assert_eq!(out.verdict.kept(), 0);
        assert_eq!(side_int(&out, p.write_file.unwrap()), Some(0));
        c.process_array(&Arc::new(array(1)), &mut ());
        assert!(!c.capture_active);
        assert_eq!(c.writer.lock().opens, 0);
    }

    /// Capture=1 during a Capture mode capture frees its frames and buffers
    /// anew, and opens no file.
    #[test]
    fn a_capture_put_during_a_buffered_capture_buffers_anew() {
        let mut c = write_port(0, NDFileMode::Capture as i32);
        let p = c.params;
        c.file_base.set_num_capture(10);
        c.latest_array = Some(Arc::new(array(0)));
        capture_on(&mut c);
        for id in 1..=3 {
            c.process_array(&Arc::new(array(id)), &mut ());
        }
        assert_eq!(c.file_base.num_captured(), 3);
        let out = capture_on(&mut c);
        assert_eq!(side_int(&out, p.capture.unwrap()), Some(1));
        assert_eq!(side_int(&out, p.num_captured.unwrap()), Some(0));
        c.process_array(&Arc::new(array(4)), &mut ());
        assert_eq!(c.file_base.num_captured(), 1);
        assert_eq!(c.writer.lock().opens, 0);
    }

    /// A frame whose FilePluginFileName reopens the stream closes the old
    /// file, opens its own and writes into it in one I/O window, so a stop,
    /// or a stop and restart, claimed while the close runs closes the frame's
    /// file after the write: the frame is in exactly one file, the one its
    /// attributes name, whichever the order.
    #[test]
    fn a_reopen_across_a_stop_writes_the_frame_into_its_own_file() {
        for and_restart in [false, true] {
            let (port, log) = streaming(false);
            let gate = Gate::new();
            port.lock().writer.lock().hold_close = Some(gate.clone());
            let frame = {
                let port = Arc::clone(&port);
                std::thread::spawn(move || {
                    let renamed = with_str_attr(array(1), "FilePluginFileName", "renamed");
                    FileControl::process_array(&mut port.lock(), &Arc::new(renamed), &mut ())
                })
            };
            gate.meet();
            let ended = port.lock().file_base.capture_id();
            let stop = {
                let port = Arc::clone(&port);
                std::thread::spawn(move || {
                    let mut held = port.lock();
                    held.lazy_open = true;
                    if and_restart {
                        restart(&mut held);
                    } else {
                        held.write_int32(CAPTURE, 0, WriteVerdict::Accept(0), &mut ());
                    }
                })
            };
            drop(until_its_section(&port, "the stop never ran", |c| {
                c.file_base.capture_id() != ended || !c.capture_active
            }));
            gate.meet();
            stop.join().unwrap();
            let r = frame.join().unwrap();

            let what = format!("restart {and_restart}");
            assert_eq!(
                *log.lock(),
                ["open", "close", "open", "write", "close"],
                "{what}"
            );
            assert_eq!(
                int_update(&r.param_updates, WRITE_STATUS),
                Some(0),
                "{what}"
            );
            let c = port.lock();
            assert_eq!(c.capture_active, and_restart, "{what}");
            assert!(!c.file_base.is_open(), "{what}");
            assert_eq!(c.file_base.file_name, b"renamed", "{what}");
        }
    }

    /// A stop claimed while a renaming frame's close of the old file runs
    /// and fails renames the temp file of the frame's own file, which the
    /// frame opened and wrote after the failed close, so the stop has a
    /// file to rename and nothing to report.
    #[test]
    fn a_stop_during_a_failed_reclose_renames_the_frames_temp_file() {
        let dir = std::env::temp_dir().join(format!("fc-reclose-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let (port, log) = streaming(true);
        {
            let mut c = port.lock();
            c.file_base.file_path = format!("{}/", dir.display()).into();
            c.file_base.file_name = b"pv".to_vec();
            c.file_base.file_template = b"%s%s_%d.h5".to_vec();
            c.file_base.temp_suffix = b".tmp".to_vec();
            c.writer.lock().makes_files = true;
        }
        spawn_frame(&port, 1).join().unwrap();
        let gate = Gate::new();
        {
            let c = port.lock();
            let mut w = c.writer.lock();
            w.hold_close = Some(gate.clone());
            w.fail_next_close = true;
        }
        let frame = {
            let port = Arc::clone(&port);
            std::thread::spawn(move || {
                let renamed = with_str_attr(array(2), "FilePluginFileName", "renamed");
                FileControl::process_array(&mut port.lock(), &Arc::new(renamed), &mut ())
            })
        };
        gate.meet();
        let stop = spawn_stop(&port);
        drop(until_its_section(&port, "the stop never ran", |c| {
            !c.capture_active
        }));
        gate.meet();
        let stopped = stop.join().unwrap();
        let r = frame.join().unwrap();

        assert_eq!(
            *log.lock(),
            ["open", "write", "close", "open", "write", "close"]
        );
        assert_eq!(int_update(&r.param_updates, WRITE_STATUS), Some(0));
        assert!(matches!(stopped.verdict, WriteVerdict::Accept(0)));
        assert_eq!(stopped.trace, []);
        let mut files: Vec<_> = std::fs::read_dir(&dir)
            .unwrap()
            .map(|e| e.unwrap().file_name().into_string().unwrap())
            .collect();
        files.sort();
        assert_eq!(files, ["pv_0.h5", "renamed_0.h5"]);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// NDPluginFile.cpp:570-572: the old file is closed before the new name
    /// is made.
    #[test]
    fn a_renaming_frame_whose_name_fails_still_closes_the_old_file() {
        for fail_close in [false, true] {
            let dir = std::env::temp_dir().join(format!(
                "fc-rename-noname-{}-{fail_close}",
                std::process::id()
            ));
            std::fs::create_dir_all(&dir).unwrap();
            let (port, log) = streaming(true);
            {
                let mut c = port.lock();
                c.file_base.file_path = format!("{}/", dir.display()).into();
                c.file_base.file_name = b"pv".to_vec();
                c.file_base.file_template = b"%s%s_%d.h5".to_vec();
                c.file_base.temp_suffix = b".tmp".to_vec();
                c.writer.lock().makes_files = true;
            }
            let frame = |frame| FileControl::process_array(&mut port.lock(), &frame, &mut ());
            frame(Arc::new(array(1)));
            port.lock().file_base.file_template = b"%s%s_%.70000d.h5".to_vec();
            port.lock().writer.lock().fail_next_close = fail_close;
            let renamed = with_str_attr(array(2), "FilePluginFileName", "renamed");
            let r = frame(Arc::new(renamed));

            assert_eq!(*log.lock(), ["open", "write", "close"], "{fail_close}");
            assert_eq!(int_update(&r.param_updates, WRITE_STATUS), Some(1));
            let line = |start: &str| r.trace.iter().position(|(_, l)| l.starts_with(start));
            let closed = line("NDPluginFile::closeFileBase");
            assert_eq!(closed, fail_close.then_some(0), "{:?}", r.trace);
            assert!(line("createFileName: error") > closed, "{:?}", r.trace);
            assert!(!port.lock().file_base.is_open());
            let files: Vec<_> = std::fs::read_dir(&dir)
                .unwrap()
                .map(|e| e.unwrap().file_name().into_string().unwrap())
                .collect();
            assert_eq!(files, ["pv_0.h5"], "{fail_close}");

            port.lock().file_base.file_template = b"%s%s_%d.h5".to_vec();
            let r = frame(Arc::new(array(3)));
            assert_eq!(int_update(&r.param_updates, WRITE_STATUS), Some(0));
            assert_eq!(*log.lock(), ["open", "write", "close", "open", "write"]);
            std::fs::remove_dir_all(&dir).unwrap();
        }
    }

    /// An autosave flush that ends after a stop and restart leaves the new
    /// capture running with the frame it registered (NDPluginFile.cpp:470).
    #[test]
    fn a_capture_flush_across_a_restart_leaves_the_new_capture_alone() {
        let writer = HeldWriter::default();
        let log = Arc::clone(&writer.log);
        let mut c = FilePluginController::new(writer);
        c.set_port_name("F");
        c.params.capture = Some(CAPTURE);
        c.file_base.set_mode(NDFileMode::Capture);
        c.file_base.set_num_capture(1);
        c.auto_save = true;
        c.latest_array = Some(Arc::new(array(0)));
        let port = Arc::new(Mutex::new(c));
        capture_write(&port, 1);
        let gate = Gate::new();
        port.lock().writer.lock().hold_write = Some(gate.clone());
        let frame = spawn_frame(&port, 1);
        gate.meet();
        let mut held = port.lock();
        gate.meet();
        restart(&mut held);
        drop(held);
        frame.join().unwrap();

        assert_eq!(*log.lock(), ["open", "write", "close"]);
        let c = port.lock();
        assert!(c.capture_active);
        assert!(c.file_base.frame_valid(&array(2)).is_ok());
    }

    fn spawn_close_attr(port: &SharedPort) -> std::thread::JoinHandle<ProcessResult> {
        let port = Arc::clone(port);
        std::thread::spawn(move || {
            let close = with_i32_attr(array(1), "FilePluginClose", 1);
            FileControl::process_array(&mut port.lock(), &Arc::new(close), &mut ())
        })
    }

    /// A frame that ended the capture, on NumCapture or FilePluginClose,
    /// with a restart landing while its close had the lock released, posts
    /// none of its end after the restart's posts.
    #[test]
    fn a_capture_end_across_a_restart_posts_no_capture() {
        for close_attr in [false, true] {
            let (port, log) = streaming(false);
            port.lock().params.write_file = Some(WRITE_FILE);
            port.lock()
                .file_base
                .set_num_capture(if close_attr { 0 } else { 1 });
            let gate = Gate::new();
            port.lock().writer.lock().hold_close = Some(gate.clone());
            let frame = if close_attr {
                spawn_close_attr(&port)
            } else {
                spawn_frame(&port, 1)
            };
            gate.meet();
            let mut held = port.lock();
            gate.meet();
            restart(&mut held);
            drop(held);
            let r = frame.join().unwrap();

            let expected = ["open", "write", "close", "open"];
            assert_eq!(*log.lock(), expected, "FilePluginClose {close_attr}");
            assert!(port.lock().capture_active, "FilePluginClose {close_attr}");
            let capture = int_stored(&r.param_updates, CAPTURE);
            assert_eq!(capture, None, "FilePluginClose {close_attr}");
            let write_file = int_stored(&r.param_updates, WRITE_FILE);
            assert_eq!(write_file, None, "FilePluginClose {close_attr}");
        }
    }

    /// C acts on FilePluginClose only in Stream mode, after writing the
    /// frame that carries it (NDPluginFile.cpp:359, :496-519), so that frame
    /// is its file's last; a saved or buffered frame ignores it.
    #[test]
    fn a_close_attr_frame_is_written_into_the_file_it_closes() {
        let close = || Arc::new(with_i32_attr(array(1), "FilePluginClose", 1));
        let (port, log) = streaming(false);
        FileControl::process_array(&mut port.lock(), &close(), &mut ());
        assert_eq!(*log.lock(), ["open", "write", "close"]);
        assert!(!port.lock().capture_active);
        assert_eq!(port.lock().file_base.num_captured(), 1);

        let mut c = FilePluginController::new(MockWriter::new(true));
        c.set_port_name("F");
        c.auto_save = true;
        c.process_array(&close(), &mut ());
        let w = c.writer.lock();
        assert_eq!((w.opens, w.writes, w.closes), (1, 1, 1), "Single");
        drop(w);

        let mut c = FilePluginController::new(MockWriter::new(true));
        c.set_port_name("F");
        c.params.capture = Some(CAPTURE);
        c.file_base.set_mode(NDFileMode::Capture);
        c.file_base.set_num_capture(10);
        c.latest_array = Some(Arc::new(array(0)));
        c.write_int32(CAPTURE, 1, WriteVerdict::Accept(1), &mut ());
        c.process_array(&close(), &mut ());
        assert!(c.capture_active, "Capture");
        assert_eq!(c.file_base.num_captured(), 1, "Capture");

        // A WriteFile into the stream writes through the same check, and
        // sets WriteFile back to 0 (:359, :508-512, :820).
        for lazy in [0, 1] {
            let mut c = write_port(lazy, NDFileMode::Stream as i32);
            let capture = c.params.capture.unwrap();
            c.file_base.set_num_capture(10);
            c.latest_array = Some(close());
            capture_on(&mut c);
            let out = write_file(&mut c);
            assert!(
                matches!(out.verdict, WriteVerdict::Accept(0)),
                "lazy {lazy}"
            );
            assert!(!c.capture_active, "lazy {lazy}");
            assert_eq!(side_int(&out, capture), Some(0), "lazy {lazy}");
            let w = c.writer.lock();
            assert_eq!((w.opens, w.writes, w.closes), (1, 1, 1), "lazy {lazy}");
        }
    }

    /// A FilePluginClose frame whose one close lets the lock go, with a
    /// restart landing meanwhile, leaves the restart's file open.
    #[test]
    fn a_close_attr_across_a_restart_keeps_the_new_file() {
        let (port, log) = streaming(false);
        let gate = Gate::new();
        port.lock().writer.lock().hold_close = Some(gate.clone());
        let frame = spawn_close_attr(&port);
        gate.meet();
        let mut held = port.lock();
        gate.meet();
        restart(&mut held);
        drop(held);
        frame.join().unwrap();

        let c = port.lock();
        assert!(c.capture_active);
        assert_eq!(*log.lock(), ["open", "write", "close", "open"]);
        assert!(c.file_base.is_open());
    }

    /// The same with Capture 1 written through the port lock, which lets it
    /// go for the eager open.
    #[test]
    fn a_close_attr_across_a_port_start_keeps_the_new_file() {
        let (port, log) = streaming(false);
        let gate = Gate::new();
        port.lock().writer.lock().hold_close = Some(gate.clone());
        let frame = spawn_close_attr(&port);
        gate.meet();
        let ended = port.lock().file_base.capture_id();
        let start = {
            let port = Arc::clone(&port);
            std::thread::spawn(move || capture_write(&port, 1))
        };
        drop(until_its_section(&port, "the start never ran", |c| {
            c.file_base.capture_id() != ended
        }));
        gate.meet();
        start.join().unwrap();
        frame.join().unwrap();

        let c = port.lock();
        assert!(c.capture_active);
        assert_eq!(*log.lock(), ["open", "write", "close", "open"]);
        assert!(c.file_base.is_open());
    }

    /// The controller states its writer to the base
    /// as it is made, so a writer that writes only on close is refused a
    /// stream for what it is.
    #[test]
    fn a_writer_that_writes_on_close_is_refused_a_stream() {
        let writer = HeldWriter {
            writes_on_close: true,
            ..HeldWriter::default()
        };
        let log = Arc::clone(&writer.log);
        let mut c = FilePluginController::new(writer);
        c.set_port_name("F");
        c.params.capture = Some(CAPTURE);
        c.file_base.set_mode(NDFileMode::Stream);
        c.latest_array = Some(Arc::new(array(0)));

        let err = start_capture(&mut c, &mut Vec::new(), &mut Vec::new(), &mut ()).unwrap_err();
        assert!(err.to_string().contains("cannot stream"), "{err}");
        assert!(!c.capture_active);
        assert!(log.lock().is_empty());
    }

    /// A WriteMode switch that ends a running Stream posts that end,
    /// Capture 0 and WriteFile 0.
    #[test]
    fn a_write_mode_switch_ending_a_capture_posts_its_end() {
        const WRITE_MODE: usize = 5;
        let mut c = FilePluginController::new(MockWriter::new(true));
        c.set_port_name("F");
        c.params.capture = Some(CAPTURE);
        c.params.write_file = Some(WRITE_FILE);
        c.params.write_mode = Some(WRITE_MODE);
        c.file_base.set_mode(NDFileMode::Stream);
        c.latest_array = Some(Arc::new(array(0)));
        c.write_int32(CAPTURE, 1, WriteVerdict::Accept(1), &mut ());
        assert!(c.capture_active);

        let mode = NDFileMode::Capture as i32;
        let out = c.write_int32(WRITE_MODE, mode, WriteVerdict::Accept(mode), &mut ());
        assert!(!c.capture_active);
        assert_eq!(side_int(&out, CAPTURE), Some(0));
        assert_eq!(side_int(&out, WRITE_FILE), Some(0));
    }

    /// Keeps what a write sets before its outcome.
    #[derive(Default)]
    struct SetsAhead(Vec<ParamUpdate>);

    impl ParamPost for SetsAhead {
        fn post(&mut self, updates: Vec<ParamUpdate>) {
            self.0.extend(updates);
        }
        fn set(&mut self, updates: &mut Vec<ParamUpdate>) {
            self.0.append(updates);
        }
        fn hand_on(&mut self, _array: &Arc<NDArray>) {}
    }

    /// A WriteMode switch that ends a second capture, started during its first
    /// close, sets that close's error before it lets the lock go again, where
    /// another write's result may follow.
    #[test]
    fn a_write_mode_switch_sets_a_failed_close_before_the_next() {
        const WRITE_MODE: usize = 5;
        let (port, log) = streaming(false);
        let gate = Gate::new();
        {
            let mut c = port.lock();
            c.params.write_mode = Some(WRITE_MODE);
            let mut writer = c.writer.lock();
            writer.hold_close = Some(gate.clone());
            writer.fail_next_close = true;
        }
        let switch = {
            let port = Arc::clone(&port);
            std::thread::spawn(move || {
                let mode = NDFileMode::Capture as i32;
                let verdict = WriteVerdict::Accept(mode);
                let mut ahead = SetsAhead::default();
                let c = &mut port.lock();
                let out = FileControl::write_int32(c, WRITE_MODE, mode, verdict, &mut ahead);
                (out, ahead.0)
            })
        };
        gate.meet();
        let ended = port.lock().file_base.capture_id();
        let start = {
            let port = Arc::clone(&port);
            std::thread::spawn(move || capture_write(&port, 1))
        };
        drop(until_its_section(&port, "the start never ran", |c| {
            c.file_base.capture_id() != ended
        }));
        gate.meet();
        let (out, ahead) = switch.join().unwrap();
        start.join().unwrap();

        let error = |u: &ParamUpdate| {
            matches!(
                u,
                ParamUpdate::Int32 {
                    reason: WRITE_STATUS,
                    value: 1,
                    ..
                }
            )
        };
        let failed = ahead.iter().any(error);
        assert!(failed, "log {:?}", *log.lock());
        assert_eq!(side_int(&out, WRITE_STATUS), None);
        assert!(!port.lock().capture_active);
    }

    /// A stop while a lazy frame claims its open, before the claim is set,
    /// closes the file the frame then opens and writes.
    #[test]
    fn a_stop_during_a_lazy_claim_leaves_no_file_open() {
        let (port, log) = streaming(true);
        let gate = Gate::new();
        port.lock().writer.lock().hold_attrs = Some(gate.clone());
        let frame = spawn_frame(&port, 1);
        gate.meet();
        let stop = spawn_stop(&port);
        drop(until_its_section(&port, "the stop never ran", |c| {
            !c.capture_active
        }));
        gate.meet();
        stop.join().unwrap();
        frame.join().unwrap();

        let c = port.lock();
        assert!(!c.capture_active);
        assert!(!c.file_base.is_open(), "log {:?}", *log.lock());
        assert_eq!(*log.lock(), ["open", "write", "close"]);
    }

    /// A lazy open that fails while a stop and an eager restart land leaves
    /// the restart's file open for the next frame.
    #[test]
    fn a_failed_lazy_open_across_a_restart_keeps_the_new_file() {
        let (port, log) = streaming(true);
        let gate = Gate::new();
        {
            let c = port.lock();
            let mut w = c.writer.lock();
            w.hold_open = Some(gate.clone());
            w.fail_next_open = true;
        }
        let frame = spawn_frame(&port, 1);
        gate.meet();
        let mut held = port.lock();
        gate.meet();
        held.lazy_open = false;
        restart(&mut held);
        drop(held);
        frame.join().unwrap();

        assert!(port.lock().file_base.is_open(), "log {:?}", *log.lock());
        spawn_frame(&port, 2).join().unwrap();
        assert_eq!(*log.lock(), ["open failed", "open", "write"]);
    }

    /// A Stream write the writer aborts while a stop and restart land
    /// leaves the new capture and its file.
    #[test]
    fn a_stream_abort_across_a_restart_leaves_the_new_capture() {
        let (port, log) = streaming(false);
        let gate = Gate::new();
        {
            let c = port.lock();
            let mut w = c.writer.lock();
            w.hold_write = Some(gate.clone());
            w.abort_next_write = true;
        }
        let frame = spawn_frame(&port, 1);
        gate.meet();
        let mut held = port.lock();
        gate.meet();
        restart(&mut held);
        drop(held);
        frame.join().unwrap();

        let c = port.lock();
        assert!(c.capture_active, "log {:?}", *log.lock());
        assert!(c.file_base.is_open());
    }

    /// A Single autosave write the writer aborts while WriteMode goes to
    /// Stream and a capture starts leaves that capture and its file.
    #[test]
    fn a_single_abort_across_a_stream_start_leaves_the_capture() {
        let writer = HeldWriter::default();
        let log = Arc::clone(&writer.log);
        let mut c = FilePluginController::new(writer);
        c.set_port_name("F");
        c.params.capture = Some(CAPTURE);
        c.file_base.set_mode(NDFileMode::Single);
        c.file_base.set_num_capture(0);
        c.auto_save = true;
        let port = Arc::new(Mutex::new(c));
        let gate = Gate::new();
        {
            let c = port.lock();
            let mut w = c.writer.lock();
            w.hold_write = Some(gate.clone());
            w.abort_next_write = true;
        }
        let frame = spawn_frame(&port, 1);
        gate.meet();
        let mut held = port.lock();
        gate.meet();
        held.file_base.set_mode(NDFileMode::Stream);
        held.write_int32(CAPTURE, 1, WriteVerdict::Accept(1), &mut ());
        assert!(held.capture_active);
        drop(held);
        frame.join().unwrap();

        let c = port.lock();
        assert!(c.capture_active, "log {:?}", *log.lock());
        assert!(c.file_base.is_open());
    }

    /// A port lock whose holder, once it has let the lock go, waits at
    /// `gate` before running the step it let it go for, and at `back` before
    /// taking it again.
    struct PausedPort<'a> {
        guard: MutexGuard<'a, FilePluginController<HeldWriter>>,
        gate: Option<Gate>,
        back: Option<Gate>,
    }

    impl PortLock<FilePluginController<HeldWriter>> for PausedPort<'_> {
        fn controller(&mut self) -> &mut FilePluginController<HeldWriter> {
            &mut self.guard
        }

        fn unlocked<R>(&mut self, f: impl FnOnce() -> R) -> R {
            let pause = |gate: Option<Gate>| {
                if let Some(gate) = gate {
                    gate.meet();
                    gate.meet();
                }
            };
            let (gate, back) = (self.gate.take(), self.back.take());
            MutexGuard::unlocked(&mut self.guard, move || {
                pause(gate);
                let r = f();
                pause(back);
                r
            })
        }
    }

    /// A stop decided while a frame has let the lock go for its write, but
    /// has not run it yet, closes after that write.
    #[test]
    fn a_stop_while_a_frame_lets_the_lock_go_closes_after_its_write() {
        let (port, log) = streaming(false);
        let gate = Gate::new();
        let frame = {
            let port = Arc::clone(&port);
            let gate = gate.clone();
            std::thread::spawn(move || {
                let mut paused = PausedPort {
                    guard: port.lock(),
                    gate: Some(gate),
                    back: None,
                };
                FileControl::process_array(&mut paused, &Arc::new(array(1)), &mut ())
            })
        };
        gate.meet();
        let stop = spawn_stop(&port);
        drop(until_its_section(&port, "the stop never ran", |c| {
            !c.capture_active
        }));
        gate.meet();
        stop.join().unwrap();
        frame.join().unwrap();

        assert_eq!(*log.lock(), ["open", "write", "close"]);
        assert!(!port.lock().file_base.is_open());
    }

    /// A frame back from its write while a Capture=1 opens the next file
    /// takes nothing from the name the put posts.
    #[test]
    fn a_frame_back_during_a_restarts_open_leaves_the_name_to_the_put() {
        const FULL_FILE_NAME: usize = 67;
        let (port, _log) = streaming(false);
        let (back, open) = (Gate::new(), Gate::new());
        {
            let mut c = port.lock();
            c.params.full_file_name = Some(FULL_FILE_NAME);
            c.file_base.file_name = b"next".to_vec();
            c.file_base.file_template = b"%s%s".to_vec();
            c.writer.lock().hold_open = Some(open.clone());
        }
        let frame = {
            let port = Arc::clone(&port);
            let back = back.clone();
            std::thread::spawn(move || {
                let mut paused = PausedPort {
                    guard: port.lock(),
                    gate: None,
                    back: Some(back),
                };
                FileControl::process_array(&mut paused, &Arc::new(array(1)), &mut ())
            })
        };
        back.meet();
        let put = {
            let port = Arc::clone(&port);
            std::thread::spawn(move || capture_write(&port, 1))
        };
        open.meet();
        back.meet();
        frame.join().unwrap();
        open.meet();
        let out = put.join().unwrap();

        let name = out.side.iter().rev().find_map(|p| match p {
            super::super::runtime::SideParam::Octet {
                reason: FULL_FILE_NAME,
                value,
                ..
            } => Some(&value[..]),
            _ => None,
        });
        assert_eq!(name, Some(&b"next"[..]));
    }

    /// A frame that has written, or failed to, and waits at the gate before
    /// it takes the port lock again. Its result ends with all it posted.
    fn frame_back_at_the_lock(
        port: &SharedPort,
        failing: bool,
    ) -> (Gate, std::thread::JoinHandle<ProcessResult>) {
        let back = Gate::new();
        {
            let mut c = port.lock();
            c.params.write_file = Some(WRITE_FILE);
            c.writer.lock().fail_next_write = failing;
        }
        let frame = {
            let port = Arc::clone(port);
            let back = back.clone();
            std::thread::spawn(move || {
                let mut paused = PausedPort {
                    guard: port.lock(),
                    gate: None,
                    back: Some(back),
                };
                let mut posts = Vec::new();
                let array = Arc::new(array(1));
                let mut r = FileControl::process_array(&mut paused, &array, &mut posts);
                posts.push(r.param_updates);
                r.param_updates = posts.into_iter().flatten().collect();
                r
            })
        };
        back.meet();
        (back, frame)
    }

    fn put(port: &SharedPort, reason: usize, value: i32) -> WriteOutcome<i32> {
        let verdict = WriteVerdict::Accept(value);
        FileControl::write_int32(&mut port.lock(), reason, value, verdict, &mut ())
    }

    /// A running capture of `frames` frames, all but the last buffered.
    fn one_short(frames: i32, single_image: bool) -> SharedPort {
        let mut c = FilePluginController::new(HeldWriter {
            single_image,
            ..Default::default()
        });
        c.set_port_name("F");
        c.params.capture = Some(CAPTURE);
        c.params.num_captured = Some(NUM_CAPTURED);
        c.file_base.set_mode(NDFileMode::Capture);
        c.file_base.set_num_capture(frames);
        c.auto_save = true;
        c.latest_array = Some(Arc::new(array(0)));
        let port = Arc::new(Mutex::new(c));
        capture_write(&port, 1);
        for id in 1..frames {
            FileControl::process_array(&mut port.lock(), &Arc::new(array(id)), &mut ());
        }
        port
    }

    /// C counts a flushed frame after its write (NDPluginFile.cpp:292-321), so
    /// a put during the flush holds only until the next frame is written.
    #[test]
    fn a_flush_counts_on_past_a_put_during_it() {
        const ARRAY_COUNTER: usize = 68;
        for single_image in [true, false] {
            for (reason, value) in [(ARRAY_COUNTER, 500), (CAPTURE, 1)] {
                let case = format!("single image {single_image}, put of {reason}");
                let port = one_short(3, single_image);
                let write = Gate::new();
                {
                    let mut c = port.lock();
                    c.params.array_counter = Some(ARRAY_COUNTER);
                    c.writer.lock().hold_write = Some(write.clone());
                }
                let flush = {
                    let port = Arc::clone(&port);
                    std::thread::spawn(move || {
                        let mut post = CounterPort {
                            posts: Vec::new(),
                            counter: (ARRAY_COUNTER, 10),
                        };
                        let last = Arc::new(array(3));
                        FileControl::process_array(&mut port.lock(), &last, &mut post);
                        post.posts
                    })
                };
                write.meet();
                put(&port, reason, value);
                write.meet();
                let posts = flush.join().unwrap();

                let stored = |reason| {
                    let frames = posts[1..].iter();
                    frames.map(|p| int_stored(p, reason)).collect::<Vec<_>>()
                };
                assert_eq!(stored(ARRAY_COUNTER), [11, 12, 13].map(Some), "{case}");
                assert_eq!(stored(NUM_CAPTURED), [2, 1, 0].map(Some), "{case}");
            }
        }
    }

    /// C sets a file's OK as its close begins (NDPluginFile.cpp:93-94), so a
    /// put refused during the close keeps its error.
    #[test]
    fn a_put_refused_during_a_flushs_close_keeps_its_error() {
        const WRITE_MESSAGE: usize = 67;
        for single_image in [true, false] {
            let port = one_short(1, single_image);
            {
                let mut c = port.lock();
                c.params.write_status = Some(WRITE_STATUS);
                c.params.write_message = Some(WRITE_MESSAGE);
            }
            let (back, frame) = frame_back_at_the_lock(&port, false);
            let out = put(&port, WRITE_FILE, 1);
            back.meet();
            let frame = frame.join().unwrap();

            let case = format!("single image {single_image}");
            assert_eq!(side_int(&out, WRITE_STATUS), Some(1), "{case}");
            let stands = |reason| {
                ParamUpdate::param_sets(&frame.param_updates).any(|set| match set {
                    ParamSetValue::Value { reason: r, .. } => r == reason,
                    ParamSetValue::ValueAsOf {
                        reason: r,
                        addr,
                        as_of,
                        ..
                    } => r == reason && as_of.stands(r, addr),
                    _ => false,
                })
            };
            assert!(!stands(WRITE_STATUS), "{case}");
            assert!(!stands(WRITE_MESSAGE), "{case}");
            assert!(stands(NUM_CAPTURED), "{case}");
        }
    }

    /// The name a ReadFile opens while a flush is in its write is the last one
    /// made, so it stays in FullFileName.
    #[test]
    fn a_read_files_name_outlives_the_flush_it_ran_beside() {
        const FULL_FILE_NAME: usize = 67;
        const READ_FILE: usize = 69;
        for single_image in [true, false] {
            let port = one_short(1, single_image);
            {
                let mut c = port.lock();
                c.params.full_file_name = Some(FULL_FILE_NAME);
                c.params.read_file = Some(READ_FILE);
                c.file_base.file_name = b"flushed".to_vec();
                c.file_base.file_template = b"%s%s".to_vec();
            }
            let (back, frame) = frame_back_at_the_lock(&port, false);
            put(&port, CAPTURE, 1);
            let open = Gate::new();
            {
                let mut c = port.lock();
                c.file_base.file_name = b"read".to_vec();
                c.writer.lock().hold_open = Some(open.clone());
            }
            let read = {
                let port = Arc::clone(&port);
                std::thread::spawn(move || put(&port, READ_FILE, 1))
            };
            open.meet();
            back.meet();
            let frame = frame.join().unwrap();
            open.meet();
            let out = read.join().unwrap();

            let posted = ParamUpdate::param_sets(&frame.param_updates)
                .filter_map(|set| match set {
                    ParamSetValue::ValueAsOf {
                        reason: FULL_FILE_NAME,
                        addr,
                        value: ParamValue::Octet(name),
                        as_of,
                    } if as_of.stands(FULL_FILE_NAME, addr) => Some(name.to_vec()),
                    _ => None,
                })
                .last();
            let put = out.side.iter().rev().find_map(|p| match p {
                super::super::runtime::SideParam::Octet {
                    reason: FULL_FILE_NAME,
                    value,
                    ..
                } => Some(value.to_vec()),
                _ => None,
            });
            // The frame's posts wait for the put to end.
            assert_eq!(
                posted.or(put).as_deref(),
                Some(&b"read"[..]),
                "single image {single_image}"
            );
        }
    }

    /// C clears WriteStatus as a put begins, so the error of a frame that
    /// comes back during the put's I/O stays (NDPluginFile.cpp:231, :845).
    #[test]
    fn a_write_error_during_a_puts_io_outlives_the_puts_ok() {
        for reason in [CAPTURE, WRITE_FILE] {
            let (port, _log) = streaming(false);
            let (back, frame) = frame_back_at_the_lock(&port, true);
            let io = Gate::new();
            {
                let c = port.lock();
                let mut writer = c.writer.lock();
                match reason {
                    CAPTURE => writer.hold_open = Some(io.clone()),
                    _ => writer.hold_write = Some(io.clone()),
                }
            }
            let put = {
                let port = Arc::clone(&port);
                std::thread::spawn(move || put(&port, reason, 1))
            };
            io.meet();
            back.meet();
            let frame = frame.join().unwrap();
            io.meet();
            let out = put.join().unwrap();

            assert_eq!(side_int(&out, WRITE_STATUS), Some(0), "put of {reason}");
            assert_eq!(
                int_stored(&frame.param_updates, WRITE_STATUS),
                Some(1),
                "put of {reason}"
            );
        }
    }

    /// The other way round: a frame's OK is as old as the start of its
    /// write, so a put that failed since keeps its error.
    #[test]
    fn a_puts_error_during_a_frames_write_outlives_the_frames_ok() {
        for (reason, value) in [(CAPTURE, 0), (CAPTURE, 1), (WRITE_FILE, 1)] {
            let (port, _log) = streaming(false);
            let (back, frame) = frame_back_at_the_lock(&port, false);
            {
                let c = port.lock();
                let mut writer = c.writer.lock();
                match (reason, value) {
                    (CAPTURE, 0) => writer.fail_next_close = true,
                    (CAPTURE, _) => writer.fail_next_open = true,
                    _ => writer.fail_next_write = true,
                }
            }
            let out = put(&port, reason, value);
            back.meet();
            let frame = frame.join().unwrap();

            let case = format!("put of {value} to {reason}");
            assert_eq!(side_int(&out, WRITE_STATUS), Some(1), "{case}");
            assert_eq!(
                int_stored(&frame.param_updates, WRITE_STATUS),
                None,
                "{case}"
            );
        }
    }

    /// Capture 0 outside Stream mode closes no file, as C's doCapture(0)
    /// closes only a stream (NDPluginFile.cpp:482-485), and neither does
    /// FilePluginClose, which C acts on only after a Stream write (:359).
    #[test]
    fn a_stop_outside_stream_mode_closes_nothing() {
        let writer = HeldWriter::default();
        let log = Arc::clone(&writer.log);
        let mut c = FilePluginController::new(writer);
        c.set_port_name("F");
        c.params.capture = Some(CAPTURE);
        c.params.write_file = Some(WRITE_FILE);
        c.file_base.set_mode(NDFileMode::Stream);
        c.latest_array = Some(Arc::new(array(0)));
        c.write_int32(CAPTURE, 1, WriteVerdict::Accept(1), &mut ());
        assert!(c.file_base.is_open());
        c.file_base.set_mode(NDFileMode::Capture);

        c.write_int32(CAPTURE, 0, WriteVerdict::Accept(0), &mut ());
        assert_eq!(*log.lock(), ["open"]);
        assert!(c.file_base.is_open());

        let close = with_i32_attr(array(1), "FilePluginClose", 1);
        c.process_array(&Arc::new(close), &mut ());
        assert_eq!(*log.lock(), ["open"]);
        assert!(c.file_base.is_open());
    }

    /// A Stream ended by a frame, on NumCapture or FilePluginClose, sets
    /// WriteFile back to 0, as C's `doCapture(0)` does (NDPluginFile.cpp:486).
    #[test]
    fn a_stream_ended_by_a_frame_sets_write_file_0() {
        for close_attr in [false, true] {
            let mut c = FilePluginController::new(MockWriter::new(true));
            c.set_port_name("F");
            c.params.capture = Some(CAPTURE);
            c.params.write_file = Some(WRITE_FILE);
            c.file_base.set_mode(NDFileMode::Stream);
            c.file_base.set_num_capture(if close_attr { 0 } else { 1 });
            c.latest_array = Some(Arc::new(array(0)));
            let out = c.write_int32(CAPTURE, 1, WriteVerdict::Accept(1), &mut ());
            assert_eq!(side_int(&out, WRITE_FILE), Some(1));
            let frame = if close_attr {
                with_i32_attr(array(1), "FilePluginClose", 1)
            } else {
                array(1)
            };
            let r = c.process_array(&Arc::new(frame), &mut ());
            assert!(!c.capture_active, "FilePluginClose {close_attr}");
            let write_file = int_update(&r.param_updates, WRITE_FILE);
            assert_eq!(write_file, Some(0), "FilePluginClose {close_attr}");
        }
    }

    /// Capture 0 on the port ends a Stream with WriteFile 0
    /// (NDPluginFile.cpp:486).
    #[test]
    fn a_port_stop_in_stream_sets_write_file_0() {
        let mut c = FilePluginController::new(MockWriter::new(true));
        c.set_port_name("F");
        c.params.capture = Some(CAPTURE);
        c.params.write_file = Some(WRITE_FILE);
        c.file_base.set_mode(NDFileMode::Stream);
        c.latest_array = Some(Arc::new(array(0)));
        c.write_int32(CAPTURE, 1, WriteVerdict::Accept(1), &mut ());

        let out = c.write_int32(CAPTURE, 0, WriteVerdict::Accept(0), &mut ());
        assert!(!c.capture_active);
        assert_eq!(side_int(&out, WRITE_FILE), Some(0));
    }

    /// A port Capture 0 while a Capture-mode autosave flush writes posts no
    /// WriteFile 0 over the flush's 1: C's doCapture(0) sets NDWriteFile only
    /// for a Stream (NDPluginFile.cpp:482-486).
    #[test]
    fn a_port_stop_during_a_capture_flush_posts_no_write_file() {
        let mut c = FilePluginController::new(HeldWriter::default());
        c.set_port_name("F");
        c.params.capture = Some(CAPTURE);
        c.params.write_file = Some(WRITE_FILE);
        c.file_base.set_mode(NDFileMode::Capture);
        c.file_base.set_num_capture(1);
        c.auto_save = true;
        c.latest_array = Some(Arc::new(array(0)));
        let port = Arc::new(Mutex::new(c));
        capture_write(&port, 1);
        let gate = Gate::new();
        port.lock().writer.lock().hold_write = Some(gate.clone());
        let frame = spawn_frame(&port, 1);
        gate.meet();
        let out = capture_write(&port, 0);
        gate.meet();
        frame.join().unwrap();

        assert!(!port.lock().capture_active);
        assert_eq!(side_int(&out, WRITE_FILE), None);
    }

    /// A FilePluginClose frame outside Stream mode leaves the capture and
    /// WriteFile alone (NDPluginFile.cpp:359).
    #[test]
    fn a_close_attr_outside_stream_mode_posts_no_write_file() {
        let mut c = FilePluginController::new(MockWriter::new(true));
        c.set_port_name("F");
        c.params.capture = Some(CAPTURE);
        c.params.write_file = Some(WRITE_FILE);
        c.file_base.set_mode(NDFileMode::Capture);
        c.file_base.set_num_capture(10);
        c.latest_array = Some(Arc::new(array(0)));
        c.write_int32(CAPTURE, 1, WriteVerdict::Accept(1), &mut ());

        let close = with_i32_attr(array(1), "FilePluginClose", 1);
        let r = c.process_array(&Arc::new(close), &mut ());
        assert!(c.capture_active);
        assert_eq!(int_update(&r.param_updates, CAPTURE), None);
        assert_eq!(int_update(&r.param_updates, WRITE_FILE), None);
    }
}
