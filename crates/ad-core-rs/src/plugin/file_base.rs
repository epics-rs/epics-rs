//! File-writing plugin base: file-name construction, the capture buffer, and
//! the flush that drains it.
//!
//! A capture flush frees the buffer however it ends, as C does at
//! `NDPluginFile.cpp:325` (`freeCaptureBuffer()`), so a frame whose write
//! fails is lost.
//!
//! File numbering follows C: `asynNDArrayDriver::createFileName` advances
//! `NDFileNumber` as it makes the name (`asynNDArrayDriver.cpp:216-219`), and
//! [`NDPluginFileBase::open_file_name`] is the one place that does it here, so
//! a failed open or ReadFile consumes its number.
//!
//! C++ line numbers here resolve against ADCore `R3-14-111-g6c53844e`, the
//! revision this port was written from; `NDPluginFile.cpp` is byte-identical
//! between it and the checkout at `R3-14-173-g926bb4c8`.

use std::path::{Path, PathBuf};
use std::sync::{Arc, LazyLock, Weak};
use std::time::{Duration, Instant};

use crate::attributes::{NDAttrValue, NDAttribute, NDAttributeList};
use crate::driver::ndarray_driver::{full_file_name, full_file_name_error, os_path};
use crate::error::{ADError, ADResult};
use crate::finalize::Finalize;
use crate::ndarray::NDArray;
use crate::ndarray_pool::NDArrayPool;
use asyn_rs::request::{AsOf, ParamWrites};
use epics_libcom_rs::runtime::exit::{Closer, Closing};

/// File write modes matching C++ NDFileMode_t.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NDFileMode {
    Single = 0,
    Capture = 1,
    Stream = 2,
}

impl NDFileMode {
    pub fn from_i32(v: i32) -> Self {
        match v {
            0 => Self::Single,
            1 => Self::Capture,
            _ => Self::Stream,
        }
    }
}

/// C `NDFileOpenMode_t` (NDPluginFile.h:10-16): the access bits `openFile`
/// is called with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NDFileOpenMode(u8);

impl NDFileOpenMode {
    pub const READ: Self = Self(0x01);
    pub const WRITE: Self = Self(0x02);
    pub const APPEND: Self = Self(0x04);
    pub const MULTIPLE: Self = Self(0x08);

    pub fn contains(self, bits: Self) -> bool {
        self.0 & bits.0 == bits.0
    }

    /// The `openFile` refusal of C's write-only formats, which return
    /// asynError for a read or an append and print nothing.
    pub fn refuse_read_or_append(self, writer: &str) -> ADResult<()> {
        if self.contains(Self::READ) || self.contains(Self::APPEND) {
            return Err(ADError::UnsupportedConversion(format!(
                "{writer} opens files only to write"
            )));
        }
        Ok(())
    }
}

impl std::ops::BitOr for NDFileOpenMode {
    type Output = Self;

    fn bitor(self, rhs: Self) -> Self {
        Self(self.0 | rhs.0)
    }
}

/// Trait for file format writers.
pub trait NDFileWriter: Send + Sync {
    fn open_file(&mut self, path: &Path, mode: NDFileOpenMode, array: &NDArray) -> ADResult<()>;
    /// Write one frame. The frame arrives as its `Arc` (C `NDArray*` with
    /// `reserve()` available) so a writer that materialises the file later
    /// can hold it without copying.
    fn write_file(&mut self, array: &Arc<NDArray>) -> ADResult<()>;
    /// Read the open file into an array from `pool`, the plugin's
    /// `pNDArrayPool` C `readFile` allocates from (NDFileTIFF.cpp:515).
    fn read_file(&mut self, pool: &NDArrayPool) -> ADResult<NDArray>;
    fn close_file(&mut self) -> ADResult<()>;
    fn supports_multiple_arrays(&self) -> bool {
        true
    }
    /// Inform the writer of the configured capture count (`NDFileNumCapture`)
    /// before the next `open_file`, signed as C's `int`. A writer whose
    /// on-disk layout depends on the capture target (e.g. HDF5 chunk sizing,
    /// C `calculateAttributeChunking`) uses it; the default ignores it.
    fn set_num_capture(&mut self, _n: i32) {}
    /// The plugin's own NDAttributesFile set as C `getAttributes` returns it
    /// to `openFile`/`writeFile`, evaluated from the callback's view ahead
    /// of the call. A writer keeps it with `clone_from`, which reuses the
    /// storage of the set it kept last; one whose C counterpart never calls
    /// `getAttributes` ignores it.
    fn set_plugin_attributes(&mut self, _attributes: &NDAttributeList) {}
    /// Whether [`write_file`](NDFileWriter::write_file) has put the frame on
    /// disk by the time it returns.
    ///
    /// A writer that answers `false` only materialises the file in
    /// `close_file`; see [`NDPluginFileBase::open_stream`] for what that rules
    /// out. The default is `true`.
    ///
    /// Read once, with [`supports_multiple_arrays`](Self::supports_multiple_arrays),
    /// by [`NDPluginFileBase::set_writer`]; neither is asked again.
    fn writes_incrementally(&self) -> bool {
        true
    }
}

/// A multi-frame writer's own NDAttribute list — C's `pFileAttributes`
/// (`NDFileHDF5.h`, `NDFileNetCDF.h`, `NDFileNexus.h`), which is deliberately
/// separate from the list on any one frame.
///
/// It is **sticky for the life of the file**. `NDAttributeList::copy`
/// (`NDAttributeList.cpp:185-205`) walks the input list and either overwrites
/// the same-named output entry or appends a new one — it never removes — and
/// the writers clear it in `openFile` alone (`NDFileHDF5.cpp:243`,
/// `NDFileNetCDF.cpp:72`) and merge each subsequent frame into it
/// (`NDFileHDF5.cpp:1437`, `NDFileNetCDF.cpp:362`). So an attribute that
/// appears in one frame and is absent from the next keeps its previous value
/// for the rest of the file, and that value is what the later frame's record
/// carries. Reading the frame's own list instead makes a drop-out look like a
/// missing value, which each writer then has to invent a rule for — a zero, or
/// the first frame's value.
///
/// Only [`open`](FileAttributes::open) may reset the contents, so the mid-file
/// clear that would reintroduce that miss cannot be written; and because the
/// list only ever grows, the order of the names is a stable prefix of every
/// later state of it.
#[derive(Debug, Clone, Default)]
pub struct FileAttributes {
    list: NDAttributeList,
}

impl FileAttributes {
    /// Start a new file from the plugin's set and `array`'s attributes on
    /// top (C `openFile`: `clear()`, `getAttributes`, then `copy`).
    pub fn open(&mut self, plugin: &NDAttributeList, array: &NDArray) {
        self.list.clear();
        self.frame(plugin, array);
    }

    /// Merge the plugin's set and one frame's attributes in (C `writeFile`:
    /// `getAttributes` and `copy` with no clear).
    pub fn frame(&mut self, plugin: &NDAttributeList, array: &NDArray) {
        self.list.copy_from(plugin);
        self.list.copy_from(&array.attributes);
    }

    /// The current value for `name`, which is the most recent frame that
    /// carried it, not necessarily the frame being written.
    pub fn get(&self, name: &str) -> Option<&NDAttribute> {
        self.list.get(name)
    }

    /// Every attribute seen since [`open`](FileAttributes::open), in the order
    /// the names first appeared.
    pub fn iter(&self) -> impl Iterator<Item = &NDAttribute> {
        self.list.iter()
    }

    pub fn len(&self) -> usize {
        self.list.len()
    }

    pub fn is_empty(&self) -> bool {
        self.list.is_empty()
    }
}

/// asynError, the status C's base messages quote for a failed writer call.
const WRITER_ERROR: i32 = 3;

/// What a writer call's error says that its lines do not, under
/// NDPluginFile's `base` step, on stderr, where C's HDF5 and the other file
/// libraries print theirs.
fn print_writer_error(base: &str, e: &ADError) {
    if let Some(reason) = e.unstated() {
        let reason = format!("NDPluginFile::{base}: {reason}\n");
        let _ = epics_libcom_rs::runtime::stdio::with_stderr(|w| w.write_all(reason.as_bytes()));
    }
}

/// A failure under NDPluginFile's `base` step: the lines the writer printed,
/// then C's own, with C's `message` for `NDFileWriteMessage`.
fn base_failure(writer: Option<&ADError>, base: &str, message: String) -> ADError {
    let mut lines = Vec::new();
    if let Some(e) = writer {
        print_writer_error(base, e);
        lines.extend_from_slice(e.lines());
    }
    lines.push(format!("NDPluginFile::{base} {message}\n"));
    ADError::Reported {
        lines,
        message,
        cause: None,
    }
}

/// The writer's `openFile` as C `openFileBase` (NDPluginFile.cpp:62-73) or
/// `readFileBase` (:158-168) reports it.
fn open_file_base<W: NDFileWriter + ?Sized>(
    w: &mut W,
    base: &str,
    path: &Path,
    mode: NDFileOpenMode,
    layout: &NDArray,
) -> ADResult<()> {
    w.open_file(path, mode, layout).map_err(|e| {
        let message = format!(
            "Error opening file {}, status={WRITER_ERROR}",
            path.display()
        );
        let failure = base_failure(Some(&e), base, message);
        if e.is_aborted() {
            ADError::Aborted(Box::new(failure))
        } else {
            failure
        }
    })
}

/// The writer's open of a Stream file [`NDPluginFileBase::claim_stream`]
/// named.
fn open_stream_file(
    w: &mut dyn NDFileWriter,
    num_capture: i32,
    path: &Path,
    layout: &NDArray,
) -> ADResult<()> {
    w.set_num_capture(num_capture);
    open_file_base(
        w,
        "openFileBase",
        path,
        NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
        layout,
    )
}

/// The writer's `writeFile` as C `writeFileBase` reports it
/// (NDPluginFile.cpp:253-260, :302-309, :350-357).
fn write_file_base<W: NDFileWriter + ?Sized>(w: &mut W, array: &Arc<NDArray>) -> ADResult<()> {
    w.write_file(array).map_err(|e| {
        let message = format!("Error writing file, status={WRITER_ERROR}");
        let failure = base_failure(Some(&e), "writeFileBase", message);
        if e.is_aborted() {
            ADError::Aborted(Box::new(failure))
        } else {
            failure
        }
    })
}

/// C writeFileBase's refusal of a frame isFrameValid rejects
/// (NDPluginFile.cpp:338-342).
fn invalid_frame(lines: Vec<String>) -> ADError {
    ADError::Reported {
        lines,
        message: "Invalid frame. Ignoring.".into(),
        cause: None,
    }
}

/// C `closeFileBase` (NDPluginFile.cpp:83-130): the writer's `closeFile`,
/// then the temp file `path` renamed to `final_path` when there is one,
/// whether or not the close succeeded. A failed rename's message replaces the
/// close's, and C prints only the one left.
fn close_file_base<W: NDFileWriter + ?Sized>(
    w: &mut W,
    path: &Path,
    final_path: Option<&Path>,
) -> ADResult<()> {
    let _closing = closing_file(path);
    let closed = w.close_file();
    let renamed = final_path.map_or(Ok(()), |final_path| {
        std::fs::rename(path, final_path).map_err(|_| {
            format!(
                "Error renaming temporary file {} to {}",
                path.display(),
                final_path.display()
            )
        })
    });
    let message = match (&closed, renamed) {
        (_, Err(message)) => message,
        (Err(_), Ok(())) => format!("Error closing file, status={WRITER_ERROR}"),
        (Ok(()), Ok(())) => return Ok(()),
    };
    Err(base_failure(
        closed.as_ref().err(),
        "closeFileBase",
        message,
    ))
}

/// Of the files that must not be left half closed when the IOC ends.
pub(crate) static FILES: LazyLock<Closer> = LazyLock::new(|| Closer::new("the data files"));

/// `path` closes, until the drop of what this returns.
pub fn closing_file(path: &Path) -> Closing {
    FILES.begin_with(format!("file '{}'", path.display()))
}

/// Open `path` as the `base` step names it, run `body` against the open
/// writer, and close — exactly once, on every exit path out of `body`.
///
/// The close is the finalizer, so a failing `write_file` or `read_file` cannot
/// leave the writer holding an open file (for HDF5 an H5 file id, plus a stale
/// `current_path`). C skips `closeFileBase` after a failed `writeFile` and
/// leaks the open file (NDPluginFile.cpp:253-263; a capture flush at
/// :302-313 and :326-327); that defect is not copied. Every [`NDFileWriter::close_file`] is a no-op when nothing
/// is open, so an `open_file` that itself fails is safe to close as well, and
/// the guard can cover the open too rather than starting just after it.
///
/// `close` runs only when `body` succeeded; when it failed, its error is the
/// one worth returning and the guard's close reports nothing.
fn with_open_file<W: NDFileWriter + ?Sized, R>(
    writer: &mut W,
    base: &str,
    path: &Path,
    mode: NDFileOpenMode,
    layout: &NDArray,
    body: impl FnOnce(&mut W) -> ADResult<R>,
    close: impl FnOnce(&mut W) -> ADResult<()>,
) -> ADResult<R> {
    let mut open = Finalize::new(writer, |w: &mut W| {
        let _closing = closing_file(path);
        let _ = w.close_file();
    });
    let value = open.run(|w| {
        open_file_base(w, base, path, mode, layout)?;
        body(w)
    })?;
    let closed = open.run(close);
    open.disarm();
    closed.map(|()| value)
}

/// C `readFileBase`'s file I/O (NDPluginFile.cpp:156-182): open, read, and a
/// close whose status C ignores.
pub(crate) fn read_file_base<W: NDFileWriter + ?Sized>(
    writer: &mut W,
    path: &Path,
    layout: &NDArray,
    pool: &NDArrayPool,
) -> ADResult<NDArray> {
    const BASE: &str = "readFileBase";
    let read = |w: &mut W| {
        w.read_file(pool).map_err(|e| {
            let message = format!("Error  file {}, status={WRITER_ERROR}", path.display());
            base_failure(Some(&e), BASE, message)
        })
    };
    let close = |w: &mut W| {
        if let Err(e) = w.close_file() {
            print_writer_error(BASE, &e);
        }
        Ok(())
    };
    with_open_file(
        writer,
        BASE,
        path,
        NDFileOpenMode::READ,
        layout,
        read,
        close,
    )
}

/// The number `array`'s FilePluginFileNumber names a file by: C's
/// attrFileNameSet takes it only as NDAttrInt32 (NDPluginFile.cpp:607-617).
/// C's Stream attrFileNameCheck reads any number as Int32 and sets
/// FileNumber from it (:555-565), which attrFileNameSet then leaves alone,
/// so with AutoIncrement on another number reopens and truncates one file
/// at every frame; not copied.
pub(crate) fn attr_file_number(array: &NDArray) -> Option<i32> {
    match array.attributes.get("FilePluginFileNumber")?.value {
        NDAttrValue::Int32(number) => Some(number),
        _ => None,
    }
}

/// What C's writeFileBase leaves beside WriteStatus and WriteMessage once
/// its frame is done.
#[derive(Debug, Default)]
pub(crate) struct WriteEnd {
    /// The lines of steps the frame outlived before C's DeleteDriverFile
    /// step, in the order C prints them: a stream rename's failed close
    /// (NDPluginFile.cpp:570-572) and a failed FilePluginClose close (:359).
    pub lines: Vec<String>,
    /// The line of a DeleteDriverFile `remove` that failed, the last step
    /// (:376-391).
    pub deleted: Option<String>,
    /// C's `status` is not asynSuccess: the frame failed, or a
    /// DeleteDriverFile `remove` or a FilePluginClose read did, which set
    /// neither WriteStatus nor WriteMessage.
    pub failed: bool,
    /// The written Stream frame's FilePluginClose ends the stream (C
    /// attrFileCloseCheck, NDPluginFile.cpp:359, :496-519).
    pub close: bool,
}

impl WriteEnd {
    pub(crate) fn failure() -> Self {
        Self {
            failed: true,
            ..Self::default()
        }
    }

    /// The failed close of a frame's FilePluginClose, which C runs inside
    /// writeFileBase (NDPluginFile.cpp:359): its lines join the frame's,
    /// and the error keeps only WriteStatus and WriteMessage.
    pub(crate) fn close_failed(&mut self, e: ADError) -> ADError {
        self.lines.extend_from_slice(e.lines());
        e.without_lines()
    }

    /// Every line, in the order C prints them.
    pub(crate) fn printed(&self) -> impl Iterator<Item = &String> {
        self.lines.iter().chain(&self.deleted)
    }
}

/// C attrFileCloseCheck's `getValue(NDAttrInt32)` of `array`'s
/// FilePluginClose (NDPluginFile.cpp:506): whether it closes the stream, or
/// `None` for a string or undefined value, which that read refuses
/// (NDAttribute.cpp:352-358).
fn file_close(array: &NDArray) -> Option<bool> {
    let Some(attr) = array.attributes.get("FilePluginClose") else {
        return Some(false);
    };
    // C's `(epicsInt32)` keeps an integer's low 32 bits and makes a float 0
    // only inside (-1, 1); x86-64 gives INT_MIN for NaN and out of range.
    Some(match attr.value {
        NDAttrValue::Float32(v) => v.abs() >= 1.0 || v.is_nan(),
        NDAttrValue::Float64(v) => v.abs() >= 1.0 || v.is_nan(),
        ref v => v.as_i64()? as i32 != 0,
    })
}

/// The lines a stream file's close failed with.
fn close_lines(closed: ADResult<()>) -> Vec<String> {
    closed.map_or_else(|e| e.lines().to_vec(), |()| Vec::new())
}

/// `e` with `lines`, which C printed before it, ahead of its own.
fn after_lines(mut lines: Vec<String>, e: ADError) -> ADError {
    if lines.is_empty() {
        return e;
    }
    match e {
        ADError::Reported {
            lines: own,
            message,
            cause,
        } => {
            lines.extend(own);
            ADError::Reported {
                lines,
                message,
                cause,
            }
        }
        ADError::Aborted(e) => ADError::Aborted(Box::new(after_lines(lines, *e))),
        e => ADError::Reported {
            lines,
            message: e.to_string(),
            cause: e.unstated(),
        },
    }
}

/// The file I/O half of NDPluginFile's locking. C runs `openFile`,
/// `writeFile`, `readFile` and `closeFile` with the port lock released and
/// `fileMutex` held (NDPluginFile.cpp:62-76, :247-251), so a frame callback
/// can queue while a file is written. `io` is that window; `base` is the
/// state the port lock guards, and is never reached from inside `io`.
///
/// An implementation states its writer to the base with
/// [`NDPluginFileBase::set_writer`]; a base never told refuses to stream.
pub trait FileIo {
    fn base(&mut self) -> &mut NDPluginFileBase;
    /// Leave for a step that this section of the port lock claims, asked for
    /// before it changes anything.
    fn leave(&mut self) -> ADResult<Leave> {
        self.base().leave(false)
    }
    fn io<R>(&mut self, leave: Leave, f: impl FnOnce(&mut dyn NDFileWriter) -> R) -> R;
    /// `f` with the port lock released: a frame is handed on so, for the
    /// plugin below may read this port.
    fn unlocked<R>(&mut self, f: impl FnOnce() -> R) -> R {
        f()
    }
}

/// That a file step may wait for the steps claimed before it; only
/// [`FileIo::leave`] gives it.
#[must_use]
pub struct Leave(());

/// A base and writer with no port lock between them.
struct InPlace<'a> {
    base: &'a mut NDPluginFileBase,
    writer: &'a mut dyn NDFileWriter,
}

impl<'a> InPlace<'a> {
    fn new(base: &'a mut NDPluginFileBase, writer: &'a mut dyn NDFileWriter) -> Self {
        base.set_writer(&*writer);
        Self { base, writer }
    }
}

impl FileIo for InPlace<'_> {
    fn base(&mut self) -> &mut NDPluginFileBase {
        self.base
    }

    fn io<R>(&mut self, _: Leave, f: impl FnOnce(&mut dyn NDFileWriter) -> R) -> R {
        f(self.writer)
    }
}

/// Called after each frame of a write: the time it took, the frame if its
/// write ran, and the failure if it failed.
type FrameWritten<'a> = dyn FnMut(Duration, Option<&Arc<NDArray>>, Option<&ADError>) + 'a;

/// Write `frames` into one file at `path` and rename it to `final_path`,
/// calling `written` after each frame with the time it took, the frame if
/// its write ran, and, for the frame whose write failed, the failure. As C
/// (NDPluginFile.cpp:290-322), a failed frame stops the writes, not the
/// calls; a frame whose write ran is the one C hands to endProcessCallbacks.
fn write_one_file(
    writer: &mut dyn NDFileWriter,
    num_capture: i32,
    mode: NDFileOpenMode,
    path: &Path,
    final_path: Option<&Path>,
    frames: &[Arc<NDArray>],
    written: &mut FrameWritten<'_>,
) -> ADResult<()> {
    writer.set_num_capture(num_capture);
    with_open_file(
        writer,
        "openFileBase",
        path,
        mode,
        &frames[0],
        |w| {
            let mut result = Ok(());
            for arr in frames {
                let start = Instant::now();
                let fresh = result.is_ok();
                if fresh {
                    result = write_file_base(w, arr);
                }
                written(
                    start.elapsed(),
                    fresh.then_some(arr),
                    result.as_ref().err().filter(|_| fresh),
                );
            }
            result
        },
        |w| close_file_base(w, path, final_path),
    )
}

/// A `callParamCallbacks` C makes inside a capture flush.
#[derive(Debug, Clone, Copy)]
pub enum FlushStep<'a> {
    /// The buffer holds frames and the files are about to be opened
    /// (NDPluginFile.cpp:278-279).
    Start,
    /// A file was named, or could not be, and its open comes next: what C has
    /// set by then and posts with the next frame, or as the flush ends.
    Opening {
        /// FileNumber and FilePathExists as `createFileName` left them
        /// (asynNDArrayDriver.cpp:203-219), and the FullFileName it made
        /// (NDPluginFile.cpp:51).
        file_number: i32,
        file_path_exists: Option<bool>,
        full_file_name: Option<&'a [u8]>,
        /// FileName and AutoIncrement, if a frame's FilePluginFileName or
        /// FilePluginFileNumber named the file (NDPluginFile.cpp:38-39,
        /// :597-616).
        file_name: Option<&'a [u8]>,
        auto_increment: Option<bool>,
        /// The port lock's section that set them.
        as_of: &'a AsOf,
    },
    /// One buffered frame is done, failed or not, with `num_captured` left,
    /// `elapsed` after it started; a multi-array file that never opened has
    /// none (:288-321).
    Frame {
        num_captured: usize,
        elapsed: Duration,
        status: FrameStatus<'a>,
        /// The frame, when its write ran: C hands it to endProcessCallbacks
        /// (NDPluginFile.cpp:296-301).
        handed_on: Option<&'a Arc<NDArray>>,
        /// When the frame was done: C sets the rest after its write
        /// (NDPluginFile.cpp:292-321).
        as_of: &'a AsOf,
    },
}

/// What a flushed frame left in WriteStatus/WriteMessage.
#[derive(Debug, Clone, Copy)]
pub enum FrameStatus<'a> {
    /// A multi-array frame that wrote, or came after the failed one: C sets
    /// neither (NDPluginFile.cpp:294-313).
    Untouched,
    /// A single-image frame whose file was written and closed, and when C set
    /// that OK: as the close began (:93-94).
    Ok(&'a AsOf),
    /// The frame's failure, which C prints and sets as it happens.
    Failed(&'a ADError),
}

/// What brings a frame to the base: C counts a Stream frame in
/// processCallbacks (NDPluginFile.cpp:775-779), not in the writeFileBase a
/// WriteFile runs (:812-813), which opens a stream file only for a running
/// capture.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum FrameFrom {
    Callback,
    WriteFile { capturing: bool },
}

/// File path/name management and capture buffering for file plugins.
///
/// Paths, names and the template are the bytes C's `char *` holds, as the
/// driver's are.
pub struct NDPluginFileBase {
    pub file_path: Vec<u8>,
    pub file_name: Vec<u8>,
    pub file_number: i32,
    pub file_template: Vec<u8>,
    pub auto_increment: bool,
    pub temp_suffix: Vec<u8>,
    pub lazy_open: bool,
    pub delete_driver_file: bool,
    capture_buffer: Vec<Arc<NDArray>>,
    num_capture: i32,
    num_captured: usize,
    /// Which capture the count, the buffer and `init_frame` belong to: each
    /// start makes a new one, and a step that ran with the port lock let go
    /// changes them only if it is unchanged.
    capture_id: u64,
    /// The params the port's writes have set, by the port lock's sections.
    writes: Arc<ParamWrites>,
    /// The writer as whoever built the base stated it, rather than asked
    /// through `FileIo::io`, which lets the port lock go; `None` until
    /// stated.
    writer: Option<WriterShape>,
    is_open: bool,
    /// Alive while a multi-array capture flush has its file open.
    flushing: Weak<()>,
    mode: NDFileMode,
    full_file_name: Vec<u8>,
    /// `full_file_name` was made by an open and is not posted yet.
    name_unposted: bool,
    /// FileName and AutoIncrement set by a frame's attributes, not posted
    /// yet.
    attr_unposted: AttrSet,
    /// `NDFilePathExists` as the last `checkPath` left it; `None` until a
    /// non-empty FilePath is checked (asynNDArrayDriver.cpp:104).
    file_path_exists: Option<bool>,
    /// C `ndArrayInfoInit`: what `isFrameValid` compares a frame against.
    init_frame: Option<InitFrame>,
}

/// A claimed close of the open stream file, and the TempSuffix rename after
/// it.
#[must_use]
pub(crate) struct StreamClose {
    path: PathBuf,
    final_path: Option<PathBuf>,
}

impl StreamClose {
    fn run(&self, w: &mut dyn NDFileWriter) -> ADResult<()> {
        close_file_base(w, &self.path, self.final_path.as_deref())
    }
}

/// What a frame's FilePluginFileName and FilePluginFileNumber changed.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Renamed {
    pub file_name: bool,
    pub file_number: bool,
}

#[derive(Debug, Clone, Copy, Default)]
struct AttrSet {
    file_name: bool,
    auto_increment: bool,
}

/// FileName and AutoIncrement as a frame's attributes set them, for their
/// owner to post.
#[derive(Debug, Clone, Default)]
pub(crate) struct AttrPost {
    pub file_name: Option<Vec<u8>>,
    pub auto_increment: Option<bool>,
}

/// What the base reads of its writer once, at [`NDPluginFileBase::set_writer`].
#[derive(Debug, Clone, Copy)]
struct WriterShape {
    /// C `supportsMultipleArrays`, a constructor constant.
    multiple: bool,
    incremental: bool,
}

/// The part of C's `NDArrayInfo_t` that `isFrameValid` compares.
#[derive(Debug, Clone, Copy, PartialEq)]
struct InitFrame {
    bytes_per_element: usize,
    x_size: usize,
    y_size: usize,
}

impl InitFrame {
    fn of(array: &NDArray) -> Self {
        let info = array.info();
        Self {
            bytes_per_element: info.bytes_per_element,
            x_size: info.x_size,
            y_size: info.y_size,
        }
    }
}

impl NDPluginFileBase {
    pub fn new() -> Self {
        Self {
            file_path: Vec::new(),
            file_name: Vec::new(),
            file_number: 0,
            file_template: Vec::new(),
            auto_increment: false,
            temp_suffix: Vec::new(),
            lazy_open: false,
            delete_driver_file: false,
            capture_buffer: Vec::new(),
            num_capture: 1,
            num_captured: 0,
            capture_id: 0,
            writes: Arc::default(),
            writer: None,
            is_open: false,
            flushing: Weak::new(),
            mode: NDFileMode::Single,
            full_file_name: Vec::new(),
            name_unposted: false,
            attr_unposted: AttrSet::default(),
            file_path_exists: None,
            init_frame: None,
        }
    }

    /// The file name `file_template` makes of the path, name and number, as
    /// C `createFileName` formats it.
    pub fn create_file_name(&self) -> ADResult<Vec<u8>> {
        let template = &self.file_template;
        full_file_name(template, &self.file_path, &self.file_name, self.file_number).ok_or_else(
            || ADError::Reported {
                lines: vec![format!("{}\n", full_file_name_error(template))],
                message: "Error creating full file name".into(),
                cause: None,
            },
        )
    }

    /// Get the temp file path (if temp_suffix is set).
    pub fn temp_file_path(&self) -> Option<PathBuf> {
        if self.temp_suffix.is_empty() {
            None
        } else {
            let mut name = self.create_file_name().ok()?;
            name.extend_from_slice(&self.temp_suffix);
            Some(os_path(&name).into_owned())
        }
    }

    /// `NDFullFileName`: the name the last open made.
    pub fn full_file_name(&self) -> &[u8] {
        &self.full_file_name
    }

    /// C clears NDFullFileName as a capture starts (NDPluginFile.cpp:847);
    /// the capture write posts the empty name itself.
    pub fn clear_full_file_name(&mut self) {
        self.full_file_name.clear();
        self.name_unposted = false;
    }

    /// The name an open made that is not posted yet.
    pub(crate) fn unposted_name(&self) -> Option<&[u8]> {
        self.name_unposted.then_some(self.full_file_name.as_slice())
    }

    /// The name an open made, once: C sets NDFullFileName only where it
    /// names a file (NDPluginFile.cpp:52, :157), so it is posted once per
    /// open, not with every frame written into it.
    pub(crate) fn post_name(&mut self) -> Option<&[u8]> {
        std::mem::take(&mut self.name_unposted).then_some(self.full_file_name.as_slice())
    }

    /// C attrFileNameSet (NDPluginFile.cpp:581-620): name the next file from
    /// `array`'s FilePluginFileName, if a string, and FilePluginFileNumber,
    /// if an Int32 ([`attr_file_number`]), which turns AutoIncrement off
    /// whether or not it changes the number.
    pub(crate) fn name_from_attributes(&mut self, array: &NDArray) -> Renamed {
        let mut renamed = Renamed::default();
        if let Some(name) = array
            .attributes
            .get("FilePluginFileName")
            .and_then(|attr| attr.value.as_string_typed())
        {
            // C's Stream check compares without case and only over the
            // attribute's length (NDPluginFile.cpp:550), so `scan` against
            // FileName `scan2` keeps the open file; not copied.
            if !name.is_empty() && name.as_bytes() != self.file_name {
                self.file_name = name.as_bytes().to_vec();
                renamed.file_name = true;
                self.attr_unposted.file_name = true;
            }
        }
        if let Some(num) = attr_file_number(array) {
            if std::mem::take(&mut self.auto_increment) {
                self.attr_unposted.auto_increment = true;
            }
            renamed.file_number = num != self.file_number;
            self.file_number = num;
        }
        renamed
    }

    /// FileName and AutoIncrement as a frame's attributes left them, not
    /// posted yet.
    pub(crate) fn unposted_attr(&self) -> AttrPost {
        let set = self.attr_unposted;
        AttrPost {
            file_name: set.file_name.then(|| self.file_name.clone()),
            auto_increment: set.auto_increment.then_some(self.auto_increment),
        }
    }

    /// [`unposted_attr`](Self::unposted_attr), once.
    pub(crate) fn post_attr(&mut self) -> AttrPost {
        let post = self.unposted_attr();
        self.attr_unposted = AttrSet::default();
        post
    }

    /// The [`FlushStep::Opening`] of a flush that has just named a file, in
    /// the same section: a name or attribute set later is another open's.
    fn post_opening(&mut self, posted: &mut dyn FnMut(FlushStep<'_>)) {
        let attr = self.post_attr();
        posted(FlushStep::Opening {
            file_number: self.file_number,
            file_path_exists: self.file_path_exists,
            as_of: &self.as_of(),
            full_file_name: self.post_name(),
            file_name: attr.file_name.as_deref(),
            auto_increment: attr.auto_increment,
        });
    }

    /// Store a FilePath write. The port's `writeOctet` has just checked it
    /// (asynNDArrayDriver.cpp:529-536); checking again here keeps
    /// `file_path_exists` the port's FilePathExists.
    pub(crate) fn set_file_path(&mut self, path: &[u8]) {
        self.file_path = path.to_vec();
        self.check_path();
    }

    /// C `checkPath()` (asynNDArrayDriver.cpp:98-109) on FilePath: normalize
    /// it and record whether the directory exists.
    fn check_path(&mut self) {
        if !self.file_path.is_empty() {
            let exists = crate::driver::ndarray_driver::check_path_bytes(&mut self.file_path);
            self.file_path_exists = Some(exists);
        }
    }

    pub(crate) fn file_path_exists(&self) -> Option<bool> {
        self.file_path_exists
    }

    /// C `createFileName` at an open (asynNDArrayDriver.cpp:192-219): the
    /// path is checked, the name is made and AutoIncrement moves FileNumber
    /// past it there, whether or not the open then succeeds. A name that
    /// cannot be made leaves both as they were.
    pub fn open_file_name(&mut self) -> ADResult<Vec<u8>> {
        self.check_path();
        self.full_file_name = self.create_file_name()?;
        self.name_unposted = true;
        if self.auto_increment {
            self.file_number += 1;
        }
        Ok(self.full_file_name.clone())
    }

    /// Open the next file name, under its temp suffix when one is set; the
    /// second path is the final name to rename to. `opening` is the frame
    /// the file opens with, which C `openFileBase` registers for
    /// `isFrameValid` (NDPluginFile.cpp:64).
    fn write_path(&mut self, opening: &NDArray) -> ADResult<(PathBuf, Option<PathBuf>)> {
        let mut name = self.open_file_name()?;
        self.register_init_frame(Some(opening));
        let final_path = os_path(&name).into_owned();
        Ok(if self.temp_suffix.is_empty() {
            (final_path, None)
        } else {
            name.extend_from_slice(&self.temp_suffix);
            (os_path(&name).into_owned(), Some(final_path))
        })
    }

    /// Delete the driver's original file for `array` when `delete_driver_file`
    /// is set, keyed off the `DriverFileName` attribute. C deletes it for
    /// `pArrays[0]` once per successful writeFileBase, in every write mode
    /// (NDPluginFile.cpp:376-391).
    fn delete_driver_file(&self, array: &NDArray) -> WriteEnd {
        if !self.delete_driver_file {
            return WriteEnd::default();
        }
        let Some(attr) = array.attributes.get("DriverFileName") else {
            return WriteEnd::default();
        };
        // `getValue(NDAttrString, …)` is ND_ERROR for any other type
        // (NDAttribute.cpp:353, :357, :386), so no file is removed.
        let Some(driver_file) = attr.value.as_string_typed() else {
            return WriteEnd::failure();
        };
        if driver_file.is_empty() {
            return WriteEnd::default();
        }
        // C returns remove()'s -1 as writeFileBase's asynStatus.
        match std::fs::remove_file(driver_file) {
            Ok(()) => WriteEnd::default(),
            Err(e) => WriteEnd {
                deleted: Some(format!(
                    "NDPluginFile::writeFileBase: error deleting file {driver_file}, error={}\n",
                    epics_libcom_rs::runtime::crt_errno::strerror(&e)
                )),
                ..WriteEnd::failure()
            },
        }
    }

    /// Process an incoming array according to the current file mode, with
    /// the writer called in place. [`process_array_io`](Self::process_array_io)
    /// is the same step for a caller that has a port lock to release.
    /// The DeleteDriverFile status goes nowhere: there is no port to print to.
    pub fn process_array(
        &mut self,
        array: Arc<NDArray>,
        writer: &mut dyn NDFileWriter,
    ) -> ADResult<()> {
        Self::process_array_io(&mut InPlace::new(self, writer), array, &mut |_| {})
    }

    /// [`flush_capture_io`](Self::flush_capture_io) with the writer in place
    /// and no port to post or print to.
    pub fn flush_capture(&mut self, writer: &mut dyn NDFileWriter, out: &NDArray) -> ADResult<()> {
        Self::flush_capture_io(&mut InPlace::new(self, writer), out, &mut |_| {})
    }

    /// [`open_stream_io`](Self::open_stream_io) with the writer in place.
    pub fn open_stream(&mut self, writer: &mut dyn NDFileWriter, array: &NDArray) -> ADResult<()> {
        Self::open_stream_io(&mut InPlace::new(self, writer), array)
    }

    /// [`force_close_io`](Self::force_close_io) with the writer in place.
    pub fn force_close(&mut self, writer: &mut dyn NDFileWriter) -> ADResult<()> {
        Self::force_close_io(&mut InPlace::new(self, writer))
    }

    /// [`close_stream_io`](Self::close_stream_io) with the writer in place.
    pub fn close_stream(&mut self, writer: &mut dyn NDFileWriter) -> ADResult<()> {
        Self::close_stream_io(&mut InPlace::new(self, writer))
    }

    /// Process an incoming array according to the current file mode,
    /// passing `handed_on` each frame whose write ran, as C hands it to
    /// endProcessCallbacks (NDPluginFile.cpp:252, :301, :349).
    pub fn process_array_io(
        lock: &mut impl FileIo,
        array: Arc<NDArray>,
        handed_on: &mut dyn FnMut(&Arc<NDArray>),
    ) -> ADResult<()> {
        Self::process_array_status_io(lock, array, handed_on).0
    }

    /// [`process_array_io`](Self::process_array_io), and the status C's
    /// writeFileBase ends with.
    pub(crate) fn process_array_status_io(
        lock: &mut impl FileIo,
        array: Arc<NDArray>,
        handed_on: &mut dyn FnMut(&Arc<NDArray>),
    ) -> (ADResult<()>, WriteEnd) {
        Self::status(Self::process_array_inner(
            lock,
            array,
            handed_on,
            FrameFrom::Callback,
        ))
    }

    /// [`process_array_status_io`](Self::process_array_status_io) for the
    /// frame a Stream WriteFile writes, `capturing` while a capture runs.
    pub(crate) fn write_file_status_io(
        lock: &mut impl FileIo,
        array: Arc<NDArray>,
        handed_on: &mut dyn FnMut(&Arc<NDArray>),
        capturing: bool,
    ) -> (ADResult<()>, WriteEnd) {
        Self::status(Self::process_array_inner(
            lock,
            array,
            handed_on,
            FrameFrom::WriteFile { capturing },
        ))
    }

    fn status(result: ADResult<WriteEnd>) -> (ADResult<()>, WriteEnd) {
        match result {
            Ok(end) => (Ok(()), end),
            Err(e) => (Err(e), WriteEnd::failure()),
        }
    }

    fn process_array_inner(
        lock: &mut impl FileIo,
        array: Arc<NDArray>,
        handed_on: &mut dyn FnMut(&Arc<NDArray>),
        from: FrameFrom,
    ) -> ADResult<WriteEnd> {
        let base = lock.base();
        let num_capture = base.num_capture;
        match base.mode {
            NDFileMode::Single => {
                base.refuse_beside_stream("writeFileBase")?;
                Self::write_own_file(lock, NDFileOpenMode::WRITE, &array, handed_on)?;
                Ok(lock.base().delete_driver_file(&array))
            }
            NDFileMode::Capture => {
                // C buffers while NumCaptured < NumCapture and writes once they
                // are equal (NDPluginFile.cpp:756-765), so NumCapture 0
                // buffers nothing and finds the buffer empty.
                if (base.num_captured as i64) < i64::from(base.num_capture) {
                    base.capture_buffer.push(Arc::clone(&array));
                    base.num_captured = base.capture_buffer.len();
                }
                if base.num_captured as i64 >= i64::from(base.num_capture) {
                    let (flushed, end) = Self::flush_capture_status_io(lock, &array, &mut |step| {
                        if let FlushStep::Frame {
                            handed_on: Some(frame),
                            ..
                        } = step
                        {
                            handed_on(frame);
                        }
                    });
                    flushed?;
                    return Ok(end);
                }
                Ok(WriteEnd::default())
            }
            // C opens, writes and closes a file per frame for a writer that
            // holds one frame (NDPluginFile.cpp:334-361); the open registers
            // the frame it is checked against, so it is always valid.
            NDFileMode::Stream if base.one_frame_per_file() => {
                let capture = base.capture_id;
                let mode = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
                Self::write_own_file(lock, mode, &array, handed_on)?;
                let base = lock.base();
                let end = base.delete_driver_file(&array);
                base.count_streamed(capture, from);
                // C's closeFileBase status replaces attrFileCloseCheck's
                // (:359-361), so an unreadable FilePluginClose fails nothing.
                Ok(WriteEnd {
                    close: file_close(&array) == Some(true),
                    ..end
                })
            }
            NDFileMode::Stream => {
                // The open and the write share one I/O window, so a close
                // claimed after this frame lands after its write. C opens and
                // writes in two (NDPluginFile.cpp:335, :344-348), and a stop
                // between them closes the file the write then fails on; not
                // copied.
                let capture = lock.base().capture_id;
                if from == (FrameFrom::WriteFile { capturing: false }) {
                    lock.base().refuse_unopened_stream(&array)?;
                }
                let leave = lock.leave()?;
                // C's attrFileNameCheck (NDPluginFile.cpp:335, :530-576): a
                // frame whose FilePluginFileName or FilePluginFileNumber
                // renames the file closes the open one for its own. The
                // close is in the frame's I/O window too, so a stop or
                // restart claimed while it runs closes the frame's file after
                // the write: the frame lands in exactly one file, the one its
                // attributes name. C's rename also sets NumCaptured to 1
                // (:571), which a WriteFile leaves, so the next frame opens
                // the open file again (:541-542); neither is copied, the
                // count is kept.
                let renamed = lock.base().name_from_attributes(&array);
                let reclose = if renamed.file_name || renamed.file_number {
                    Self::claim_close(lock)?
                } else {
                    None
                };
                let opening = match Self::claim_stream(lock, &array) {
                    Ok(opening) => opening,
                    // C has closed the old file before it makes the name
                    // (:570-572).
                    Err(e) => {
                        let closed = Self::run_close_io(lock, reclose);
                        return Err(after_lines(close_lines(closed), e));
                    }
                };
                // C checks the frame after the open, then neither writes it
                // nor hands it on (NDPluginFile.cpp:333-342).
                let valid = lock.base().frame_valid(&array);
                let (closed, written) = lock.io(leave, |w| {
                    // C ignores closeFileBase's status here and its
                    // openFileBase sets WriteStatus back to OK (:570-572,
                    // :41-42): the renamed file is opened and written all
                    // the same, and the close leaves only its lines.
                    let closed = reclose.as_ref().map_or(Ok(()), |(_, close)| close.run(w));
                    let written = match &opening {
                        Some((_, path)) => open_stream_file(w, num_capture, path, &array),
                        None => Ok(()),
                    }
                    .map(|()| {
                        valid.is_ok().then(|| {
                            w.set_num_capture(num_capture);
                            write_file_base(w, &array)
                        })
                    });
                    (closed, written)
                });
                let current = lock.base().capture_id == capture;
                let ended = match written {
                    Err(e) => {
                        if current {
                            lock.base().is_open = false;
                        }
                        Err(e)
                    }
                    Ok(None) => Err(invalid_frame(valid.err().unwrap_or_default())),
                    Ok(Some(written)) => {
                        lock.unlocked(|| handed_on(&array));
                        written.map(|()| {
                            // An unreadable FilePluginClose fails C's
                            // writeFileBase (:514-516), so the written frame
                            // keeps its driver file and is not counted.
                            let Some(close) = file_close(&array) else {
                                return WriteEnd::failure();
                            };
                            let base = lock.base();
                            let end = base.delete_driver_file(&array);
                            // C counts the frame only if writeFileBase's
                            // status is clean (NDPluginFile.cpp:775-777), so
                            // a driver file it cannot delete leaves a written
                            // frame uncounted; not copied.
                            base.count_streamed(capture, from);
                            WriteEnd { close, ..end }
                        })
                    }
                };
                let closed = close_lines(closed);
                match ended {
                    Ok(end) => Ok(WriteEnd {
                        lines: closed,
                        ..end
                    }),
                    Err(e) => Err(after_lines(closed, e)),
                }
            }
        }
    }

    /// `array` alone into a file of its own, named by its attributes,
    /// opened with `mode`, closed, and renamed from TempSuffix: a Single
    /// file, or a Stream frame of a writer that holds one
    /// (NDPluginFile.cpp:245-263, :334-361). C names a Single file by its
    /// frame only once a capture start has seen a FilePluginFileName
    /// (:38-39, :444); that flag is not copied.
    fn write_own_file(
        lock: &mut impl FileIo,
        mode: NDFileOpenMode,
        array: &Arc<NDArray>,
        handed_on: &mut dyn FnMut(&Arc<NDArray>),
    ) -> ADResult<()> {
        let leave = lock.leave()?;
        let base = lock.base();
        let num_capture = base.num_capture;
        base.name_from_attributes(array);
        let (write_path, final_path) = base.write_path(array)?;
        let mut ran = false;
        let written = lock.io(leave, |w| {
            write_one_file(
                w,
                num_capture,
                mode,
                &write_path,
                final_path.as_deref(),
                std::slice::from_ref(array),
                &mut |_, frame, _| ran = frame.is_some(),
            )
        });
        if ran {
            lock.unlocked(|| handed_on(array));
        }
        written
    }

    /// Flush capture buffer: open file, write all buffered arrays, close.
    ///
    /// For writers that support multiple arrays (HDF5, NeXus), we open once,
    /// write all frames, and close once.
    /// For single-image writers (JPEG, TIFF), we open/write/close for each
    /// frame individually, auto-incrementing the filename between each.
    ///
    /// The flush frees the buffer however it ends, as C does
    /// (NDPluginFile.cpp:325, `freeCaptureBuffer`), so a failed frame is lost.
    /// A multi-array flush writes none past the failing one (:295); a
    /// single-image flush tries every frame and ends on the last one's
    /// outcome (:288-322). A frame's failure goes out with its
    /// [`FlushStep::Frame`], so the error returned for it has no lines left
    /// to print.
    ///
    /// `out` is C's `pArrayOut`, the newest frame (`pArrays[0]`): its driver
    /// file alone is deleted, once, when writeFileBase ends in success
    /// (:376-391).
    ///
    /// `posted` is each `callParamCallbacks` C makes inside the flush, in
    /// order (see [`FlushStep`]).
    pub fn flush_capture_io(
        lock: &mut impl FileIo,
        out: &NDArray,
        posted: &mut dyn FnMut(FlushStep<'_>),
    ) -> ADResult<()> {
        Self::flush_capture_status_io(lock, out, posted).0
    }

    /// [`flush_capture_io`](Self::flush_capture_io), and the status C's
    /// writeFileBase ends with ([`Self::write_capture`]).
    pub(crate) fn flush_capture_status_io(
        lock: &mut impl FileIo,
        out: &NDArray,
        posted: &mut dyn FnMut(FlushStep<'_>),
    ) -> (ADResult<()>, WriteEnd) {
        let (result, status_ok) = Self::write_capture(lock, out, posted);
        if !status_ok {
            return (result, WriteEnd::failure());
        }
        (result, lock.base().delete_driver_file(out))
    }

    /// The Capture arm of C `writeFileBase` (NDPluginFile.cpp:268-330): the
    /// error to report, and whether C's `status` ends in success. They differ
    /// where C sets WriteStatus but not `status`: the empty-buffer refusal,
    /// and a single-image flush whose last frame landed after an earlier one
    /// failed.
    fn write_capture(
        lock: &mut impl FileIo,
        out: &NDArray,
        posted: &mut dyn FnMut(FlushStep<'_>),
    ) -> (ADResult<()>, bool) {
        if lock.base().capture_buffer.is_empty() {
            // NDPluginFile.cpp:270-276.
            let err = ADError::Reported {
                lines: vec!["NDPluginFile::writeFileBase: ERROR, capture buffer is empty\n".into()],
                message: "ERROR, no capture buffer present".into(),
                cause: None,
            };
            return (Err(err), true);
        }
        let refused = lock.base().refuse_beside_stream("writeFileBase");
        let leave = match refused.and_then(|()| lock.leave()) {
            Ok(leave) => leave,
            Err(err) => return (Err(err), false),
        };
        let capture = lock.base().capture_id;
        let flushed = Self::write_frames(lock, leave, out, posted);
        // NDPluginFile.cpp:328, unless a new capture has registered its own.
        let base = lock.base();
        if base.capture_id == capture {
            base.register_init_frame(None);
        }
        flushed
    }

    /// The buffered frames of [`Self::write_capture`], opening with `out` as
    /// C's multi-array open does (NDPluginFile.cpp:280).
    fn write_frames(
        lock: &mut impl FileIo,
        leave: Leave,
        out: &NDArray,
        posted: &mut dyn FnMut(FlushStep<'_>),
    ) -> (ADResult<()>, bool) {
        posted(FlushStep::Start);
        let num_capture = lock.base().num_capture;
        // Frames a capture adds while the files are written start a new
        // buffer.
        let base = lock.base();
        let frames = std::mem::take(&mut base.capture_buffer);
        let mut left = base.num_captured;
        base.num_captured = 0;
        let writes = Arc::clone(&base.writes);
        let mut count_down = |posted: &mut dyn FnMut(FlushStep<'_>),
                              elapsed,
                              status: FrameStatus<'_>,
                              handed_on: Option<&Arc<NDArray>>| {
            left = left.saturating_sub(1);
            posted(FlushStep::Frame {
                num_captured: left,
                elapsed,
                status,
                handed_on,
                as_of: &writes.as_of(),
            });
        };
        if !lock.base().one_frame_per_file() {
            // Multi-array format: open once, write all, close once.
            if let Some(first) = frames.first() {
                // A file is named by the first frame written into it. C
                // names it from pArrays[0], the newest frame, which a
                // WriteFile after the capture may not have buffered, and only
                // under a flag the first FilePluginFileName sets for good
                // (NDPluginFile.cpp:38-39, :444, :590); its attrFileNameCheck
                // then opens the file again at the last frame (:541-542) and
                // reads a missing FilePluginFileNumber through NULL
                // (:566-567). None of that is copied.
                lock.base().name_from_attributes(first);
            }
            let paths = lock.base().write_path(out);
            lock.base().post_opening(posted);
            let (write_path, final_path) = match paths {
                Ok(paths) => paths,
                Err(e) => return (Err(e), false),
            };
            let mut frame_failed = false;
            let flushing = Arc::new(());
            lock.base().flushing = Arc::downgrade(&flushing);
            let written = lock.io(leave, |w| {
                write_one_file(
                    w,
                    num_capture,
                    NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE,
                    &write_path,
                    final_path.as_deref(),
                    &frames,
                    &mut |elapsed, frame, failed| {
                        // The write's failure is the one returned.
                        frame_failed |= failed.is_some();
                        count_down(
                            posted,
                            elapsed,
                            failed.map_or(FrameStatus::Untouched, FrameStatus::Failed),
                            frame,
                        )
                    },
                )
            });
            drop(flushing);
            let ok = written.is_ok();
            return (
                written.map_err(|e| if frame_failed { e.without_lines() } else { e }),
                ok,
            );
        }
        // Single-image format: open/write/close per frame with auto-increment.
        let mut last = Ok(());
        for arr in &frames {
            let start = Instant::now();
            let paths = lock.leave().and_then(|leave| {
                lock.base().name_from_attributes(arr);
                Ok((leave, lock.base().write_path(arr)?))
            });
            lock.base().post_opening(posted);
            let (mut ran, mut closes) = (false, None);
            let written = paths.and_then(|(leave, (write_path, final_path))| {
                lock.io(leave, |w| {
                    write_one_file(
                        w,
                        num_capture,
                        NDFileOpenMode::WRITE,
                        &write_path,
                        final_path.as_deref(),
                        std::slice::from_ref(arr),
                        &mut |_, frame, _| {
                            ran = frame.is_some();
                            closes = Some(writes.as_of());
                        },
                    )
                })
            });
            // Counted whether or not its file opened (:292-318).
            let status = match &written {
                Err(e) => FrameStatus::Failed(e),
                Ok(()) => FrameStatus::Ok(closes.get_or_insert_with(|| writes.as_of())),
            };
            let elapsed = start.elapsed();
            lock.unlocked(|| count_down(posted, elapsed, status, ran.then_some(arr)));
            last = written;
        }
        let ok = last.is_ok();
        (last.map_err(ADError::without_lines), ok)
    }

    /// Open the Stream-mode file — the single owner of a stream open.
    ///
    /// The eager open at capture start (C++ `doCapture` opens the file then so
    /// a bad path is reported at capture-start rather than on the first frame,
    /// NDPluginFile.cpp:478-479, B9) and the lazy open on the first frame both
    /// come through here, so Stream mode's precondition is stated once: every
    /// frame the mode accepts is on disk when `process_array` returns, which is
    /// what lets the controller publish `NDFileNumCaptured` per frame. A writer
    /// that holds frames until `close_file` cannot keep that promise, and an
    /// unbounded stream (`NumCapture=0`) never reaches a close, so the open is
    /// refused here instead of growing in RAM behind a readback that reports
    /// those frames as captured.
    ///
    /// `array` supplies the layout the writer needs at open time. A no-op when
    /// a file is already open; `is_open` is claimed before the writer opens,
    /// so a frame arriving while the open runs queues behind it on the writer
    /// instead of opening a second file.
    pub fn open_stream_io(lock: &mut impl FileIo, array: &NDArray) -> ADResult<()> {
        let Some((leave, path)) = Self::claim_stream(lock, array)? else {
            return Ok(());
        };
        let (num_capture, capture) = (lock.base().num_capture, lock.base().capture_id);
        let opened = lock.io(leave, |w| open_stream_file(w, num_capture, &path, array));
        if opened.is_err() && lock.base().capture_id == capture {
            lock.base().is_open = false;
        }
        opened
    }

    /// The decision half of [`Self::open_stream_io`], under the port lock:
    /// the path to open, with `is_open` claimed for it, or `None` when a file
    /// is already open or the writer holds one frame per file, which C never
    /// opens a stream file for (NDPluginFile.cpp:334, :478).
    fn claim_stream(lock: &mut impl FileIo, array: &NDArray) -> ADResult<Option<(Leave, PathBuf)>> {
        if lock.base().is_open {
            return Ok(None);
        }
        let cannot_stream = match lock.base().writer {
            Some(WriterShape {
                multiple: false, ..
            }) => return Ok(None),
            Some(WriterShape {
                incremental: true, ..
            }) => None,
            Some(WriterShape {
                incremental: false, ..
            }) => Some(
                "this file format writes the whole file when it is closed and \
                 cannot stream; use FileWriteMode=Capture",
            ),
            None => Some(
                "the file base was not told what its writer is \
                 (NDPluginFileBase::set_writer)",
            ),
        };
        if let Some(why) = cannot_stream {
            return Err(ADError::UnsupportedConversion(why.into()));
        }
        let leave = lock.leave()?;
        let base = lock.base();
        let (write_path, _) = base.write_path(array)?;
        base.is_open = true;
        Ok(Some((leave, write_path)))
    }

    /// Force a file close. Safe to call when no file is open.
    pub fn force_close_io(lock: &mut impl FileIo) -> ADResult<()> {
        Self::close_stream_io(lock)
    }

    /// Close stream mode.
    ///
    /// The close owns `is_open` and clears it before the writer runs, so a
    /// failing `close_file` or temp rename ends the open state and reports the
    /// error instead of latching the plugin open against a file it can no
    /// longer write.
    pub fn close_stream_io(lock: &mut impl FileIo) -> ADResult<()> {
        let close = Self::claim_close(lock)?;
        Self::run_close_io(lock, close)
    }

    /// The I/O half of [`Self::close_stream_io`].
    pub(crate) fn run_close_io(
        lock: &mut impl FileIo,
        close: Option<(Leave, StreamClose)>,
    ) -> ADResult<()> {
        close.map_or(Ok(()), |(leave, close)| lock.io(leave, |w| close.run(w)))
    }

    /// The decision half of [`Self::close_stream_io`], under the port lock:
    /// the open stream file's close, with `is_open` cleared for it.
    pub(crate) fn claim_close(lock: &mut impl FileIo) -> ADResult<Option<(Leave, StreamClose)>> {
        if !lock.base().is_open {
            return Ok(None);
        }
        let leave = lock.leave()?;
        let base = lock.base();
        base.is_open = false;
        // C renames the name the open made, NDFullFileName (:96-117).
        let final_name = &base.full_file_name;
        let final_path = os_path(final_name).into_owned();
        let close = if base.temp_suffix.is_empty() {
            StreamClose {
                path: final_path,
                final_path: None,
            }
        } else {
            let temp = [&final_name[..], &base.temp_suffix].concat();
            StreamClose {
                path: os_path(&temp).into_owned(),
                final_path: Some(final_path),
            }
        };
        Ok(Some((leave, close)))
    }

    /// The writer closed the stream file itself ([`ADError::Aborted`]): C
    /// runs no `closeFileBase` for it, so there is no close and no rename.
    pub fn writer_aborted(&mut self) {
        self.is_open = false;
    }

    pub fn is_open(&self) -> bool {
        self.is_open
    }

    pub fn set_mode(&mut self, mode: NDFileMode) {
        self.mode = mode;
    }

    pub fn set_num_capture(&mut self, n: i32) {
        self.num_capture = n;
    }

    pub fn num_captured(&self) -> usize {
        self.num_captured
    }

    /// Count a Stream frame written under `capture`, unless a capture has
    /// started since or a WriteFile wrote it.
    fn count_streamed(&mut self, capture: u64, from: FrameFrom) {
        if from == FrameFrom::Callback && self.capture_id == capture {
            self.num_captured += 1;
        }
    }

    /// A Stream WriteFile with no capture running has no file to write to.
    /// C's non-lazy writeFileBase checks the frame, then writes into none
    /// and fails at the writer (NDPluginFile.cpp:338-357,
    /// NDFileHDF5.cpp:1384-1389); the lazy one opens a file nothing closes
    /// (:333-335), a defect not copied.
    fn refuse_unopened_stream(&self, array: &NDArray) -> ADResult<()> {
        if self.is_open {
            return Ok(());
        }
        Err(match self.frame_valid(array) {
            Err(lines) => invalid_frame(lines),
            Ok(()) => base_failure(
                None,
                "writeFileBase",
                format!("Error writing file, status={WRITER_ERROR}"),
            ),
        })
    }

    /// C opens a Single or Capture file, or one to read, through the writer
    /// an open Stream file is on, and the stream is lost (NDPluginFile.cpp:244,
    /// :280, :290 and :160). That is a C defect, not copied: such an open is
    /// refused while a stream file is open.
    pub(crate) fn refuse_beside_stream(&self, caller: &str) -> ADResult<()> {
        if !self.is_open {
            return Ok(());
        }
        Err(ADError::Reported {
            lines: vec![format!(
                "NDPluginFile::{caller}: ERROR, a stream file is open\n"
            )],
            message: "ERROR, a stream file is open".into(),
            cause: None,
        })
    }

    /// A capture flush hands its frames on with its file open, so a plugin
    /// below that puts on this port must not wait for that file. `waited_for`
    /// is whether another port's work waits for the step
    /// ([`ParamPost::port_waits`](super::runtime::ParamPost::port_waits)).
    pub(crate) fn leave(&self, waited_for: bool) -> ADResult<Leave> {
        if !waited_for || self.flushing.strong_count() == 0 {
            return Ok(Leave(()));
        }
        Err(ADError::Reported {
            lines: vec![
                "NDPluginFile::writeInt32: ERROR, a capture file is being written\n".into(),
            ],
            message: "ERROR, a capture file is being written".into(),
            cause: None,
        })
    }

    pub fn mode(&self) -> NDFileMode {
        self.mode
    }

    pub fn num_capture_target(&self) -> i32 {
        self.num_capture
    }

    pub fn capture_array(&mut self, array: Arc<NDArray>) {
        self.capture_buffer.push(array);
        self.num_captured = self.capture_buffer.len();
    }

    /// Single mode's NumCaptured, which C sets to 1 before the open for
    /// writers that read it there (NDPluginFile.cpp:242-244). Refused first
    /// beside a stream file, whose NumCaptured it would reset.
    pub fn count_single(&mut self) -> ADResult<()> {
        self.refuse_beside_stream("writeFileBase")?;
        self.num_captured = 1;
        Ok(())
    }

    pub fn clear_capture(&mut self) {
        self.capture_buffer.clear();
        self.num_captured = 0;
    }

    /// A capture starting: a new [`Self::capture_id`], with the buffer and
    /// count cleared.
    pub(crate) fn begin_capture(&mut self) {
        self.capture_id = self.capture_id.wrapping_add(1);
        self.clear_capture();
    }

    /// State the writer this base writes through: its
    /// [`NDFileWriter::supports_multiple_arrays`] and
    /// [`NDFileWriter::writes_incrementally`]. A stream is refused until it
    /// is stated.
    pub fn set_writer(&mut self, writer: &dyn NDFileWriter) {
        self.writer = Some(WriterShape {
            multiple: writer.supports_multiple_arrays(),
            incremental: writer.writes_incrementally(),
        });
    }

    /// The stated writer holds one frame per file, so a Stream frame gets a
    /// file of its own and no stream file is ever open.
    pub(crate) fn one_frame_per_file(&self) -> bool {
        matches!(
            self.writer,
            Some(WriterShape {
                multiple: false,
                ..
            })
        )
    }

    /// The capture the last [`Self::begin_capture`] started.
    pub(crate) fn capture_id(&self) -> u64 {
        self.capture_id
    }

    /// What dates the sets of this file's params, for a plugin that sets
    /// params of its own beside them.
    pub fn param_writes(&self) -> Arc<ParamWrites> {
        Arc::clone(&self.writes)
    }

    /// The date of the port lock's section running now.
    pub(crate) fn as_of(&self) -> AsOf {
        self.writes.as_of()
    }

    /// C `isFrameValid` (NDPluginFile.cpp:665-705): the frame's bytes per
    /// element and X/Y size against the registered frame's, or the lines C
    /// prints refusing it.
    pub fn frame_valid(&self, array: &NDArray) -> Result<(), Vec<String>> {
        let Some(init) = self.init_frame else {
            return Err(vec![
                "NDPluginFile::isFrameValid: no init array info was registered\n".into(),
            ]);
        };
        let frame = InitFrame::of(array);
        let mut lines = Vec::new();
        if init.bytes_per_element != frame.bytes_per_element {
            lines.push(format!(
                "NDPluginFile::isFrameValid: WARNING: Datatype bit-width has changed. \
                 Was: {}bytes now: {}bytes\n",
                init.bytes_per_element, frame.bytes_per_element
            ));
        }
        if (init.x_size, init.y_size) != (frame.x_size, frame.y_size) {
            lines.push(format!(
                "NDPluginFile::isFrameValid: WARNING: Frame dimensions have changed \
                 X:{},{} Y:{},{}]\n",
                init.x_size, frame.x_size, init.y_size, frame.y_size
            ));
        }
        if lines.is_empty() { Ok(()) } else { Err(lines) }
    }

    /// C `registerInitFrameInfo`: the frame later frames are checked
    /// against, or none.
    pub fn register_init_frame(&mut self, array: Option<&NDArray>) {
        self.init_frame = array.map(InitFrame::of);
    }
}

/// The files this process's writers hold: C libhdf5's shared-file list,
/// against which a create that would truncate a file the process holds open
/// is refused (H5Fint.c:1254-1269). rust-hdf5 keeps none, and its SWMR
/// writer gives up its file lock at `start_swmr`.
pub mod held_files {
    use std::collections::BTreeMap;
    use std::path::Path;

    use parking_lot::Mutex;

    /// What makes two opens one file: device and inode, as libhdf5's sec2
    /// driver compares them (`H5FD__sec2_cmp`), so a hard link, a symlink or
    /// another spelling of a held file is that file; elsewhere the canonical
    /// path, as rust-hdf5 compares its own opens.
    #[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
    struct FileIdentity {
        #[cfg(unix)]
        dev_ino: (u64, u64),
        #[cfg(not(unix))]
        canonical: std::path::PathBuf,
    }

    impl FileIdentity {
        /// The file `path` names now, if any.
        fn of(path: &Path) -> Option<Self> {
            #[cfg(unix)]
            {
                use std::os::unix::fs::MetadataExt;
                let meta = std::fs::metadata(path).ok()?;
                Some(Self {
                    dev_ino: (meta.dev(), meta.ino()),
                })
            }
            #[cfg(not(unix))]
            {
                Some(Self {
                    canonical: std::fs::canonicalize(path).ok()?,
                })
            }
        }
    }

    /// Counted, as a file its holder closed can lose its name and give its
    /// inode to another create before the holder lets go.
    static HELD: Mutex<BTreeMap<FileIdentity, usize>> = Mutex::new(BTreeMap::new());

    pub const REFUSAL: &str = "unable to truncate a file which is already open";

    /// A writer's hold on the file its create made, let go on drop.
    pub struct HeldFile(FileIdentity);

    /// Whether `path` names a file a writer holds.
    pub fn is_held(path: &Path) -> bool {
        let held = HELD.lock();
        FileIdentity::of(path).is_some_and(|id| held.contains_key(&id))
    }

    /// `make`'s file at `path`, held from its create on, unless `path` names
    /// a held file.
    pub fn create<F>(
        path: &Path,
        make: impl FnOnce(&Path) -> Result<F, String>,
    ) -> Result<(F, HeldFile), String> {
        let mut held = HELD.lock();
        if FileIdentity::of(path).is_some_and(|id| held.contains_key(&id)) {
            return Err(REFUSAL.to_owned());
        }
        let file = make(path)?;
        let id = FileIdentity::of(path)
            .ok_or_else(|| format!("{} is gone after its create", path.display()))?;
        *held.entry(id.clone()).or_default() += 1;
        Ok((file, HeldFile(id)))
    }

    impl Drop for HeldFile {
        fn drop(&mut self) {
            let mut held = HELD.lock();
            if let Some(n) = held.get_mut(&self.0) {
                *n -= 1;
                if *n == 0 {
                    held.remove(&self.0);
                }
            }
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        use std::path::PathBuf;

        fn scratch(name: &str) -> PathBuf {
            let dir = std::env::temp_dir().join(format!("held-{name}-{}", std::process::id()));
            std::fs::create_dir_all(&dir).unwrap();
            dir
        }

        fn write(path: &Path, bytes: &[u8]) -> Result<(), String> {
            std::fs::write(path, bytes).map_err(|e| e.to_string())
        }

        /// The create itself is the gate: a held file is refused there, and
        /// nothing is made.
        #[test]
        fn a_create_of_a_held_file_is_refused_and_makes_nothing() {
            let dir = scratch("refused");
            let path = dir.join("held.h5");
            let ((), holder) = create(&path, |p| write(p, b"")).unwrap();
            let mut made = false;
            let refused = create(&path, |_| {
                made = true;
                Ok(())
            });
            assert_eq!(refused.err().as_deref(), Some(REFUSAL));
            assert!(!made);
            drop(holder);
            assert!(create(&path, |_| Ok(())).is_ok(), "let go on drop");
            std::fs::remove_dir_all(&dir).ok();
        }

        /// Two holds on one file: the first let go leaves it held.
        #[cfg(unix)]
        #[test]
        fn a_file_held_twice_stays_held_until_both_let_go() {
            let dir = scratch("twice");
            let path = dir.join("x.h5");
            let ((), first) = create(&path, |p| write(p, b"")).unwrap();
            let moved = dir.join("moved.h5");
            std::fs::rename(&path, &moved).unwrap();
            let ((), second) = create(&path, |p| {
                std::fs::hard_link(&moved, p).map_err(|e| e.to_string())
            })
            .unwrap();
            drop(first);
            assert!(is_held(&path), "the second hold let go with the first");
            drop(second);
            assert!(!is_held(&path));
            std::fs::remove_dir_all(&dir).ok();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ndarray::{NDDataType, NDDimension};

    /// Test file writer that records operations.
    struct MockWriter {
        opens: Vec<PathBuf>,
        writes: usize,
        closes: usize,
        multi: bool,
        fail_open: bool,
        /// Make `close_file` fail, standing in for the ENOSPC / read-only-mount
        /// close that leaves a real writer unable to finalise.
        fail_close: bool,
        /// Make `write_file` fail, standing in for the ENOSPC write.
        fail_write: bool,
        /// Make `write_file` fail for the frame with this `unique_id` only.
        fail_id: Option<i32>,
        /// Whether `write_file` is durable, as netCDF's is not.
        incremental: bool,
    }

    impl MockWriter {
        fn new(multi: bool) -> Self {
            Self {
                opens: Vec::new(),
                writes: 0,
                closes: 0,
                multi,
                fail_open: false,
                fail_close: false,
                fail_write: false,
                fail_id: None,
                incremental: true,
            }
        }
    }

    impl NDFileWriter for MockWriter {
        fn open_file(
            &mut self,
            path: &Path,
            _mode: NDFileOpenMode,
            _array: &NDArray,
        ) -> ADResult<()> {
            self.opens.push(path.to_path_buf());
            if self.fail_open {
                return Err(ADError::UnsupportedConversion("no such path".into()));
            }
            Ok(())
        }
        fn write_file(&mut self, array: &Arc<NDArray>) -> ADResult<()> {
            if self.fail_write || self.fail_id == Some(array.unique_id) {
                return Err(crate::error::ADError::UnsupportedConversion(
                    "disk full".into(),
                ));
            }
            self.writes += 1;
            Ok(())
        }
        fn read_file(&mut self, _pool: &NDArrayPool) -> ADResult<NDArray> {
            Err(crate::error::ADError::UnsupportedConversion(
                "not implemented".into(),
            ))
        }
        fn close_file(&mut self) -> ADResult<()> {
            self.closes += 1;
            if self.fail_close {
                return Err(crate::error::ADError::UnsupportedConversion(
                    "disk full".into(),
                ));
            }
            Ok(())
        }
        fn supports_multiple_arrays(&self) -> bool {
            self.multi
        }
        fn writes_incrementally(&self) -> bool {
            self.incremental
        }
    }

    fn make_array(id: i32) -> Arc<NDArray> {
        let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
        arr.unique_id = id;
        Arc::new(arr)
    }

    #[test]
    fn test_single_mode() {
        let mut fb = NDPluginFileBase::new();
        fb.file_path = "/tmp/".into();
        fb.file_name = "test_".into();
        fb.file_number = 1;
        fb.auto_increment = true;
        fb.set_mode(NDFileMode::Single);

        let mut writer = MockWriter::new(false);
        fb.process_array(make_array(1), &mut writer).unwrap();

        assert_eq!(writer.opens.len(), 1);
        assert_eq!(writer.writes, 1);
        assert_eq!(writer.closes, 1);
        assert_eq!(fb.file_number, 2); // auto-incremented
    }

    #[test]
    fn test_capture_mode() {
        let mut fb = NDPluginFileBase::new();
        fb.file_path = "/tmp/".into();
        fb.file_name = "cap_".into();
        fb.set_mode(NDFileMode::Capture);
        fb.set_num_capture(3);

        let mut writer = MockWriter::new(true);

        // Buffer 3 arrays
        fb.process_array(make_array(1), &mut writer).unwrap();
        assert_eq!(writer.writes, 0); // not flushed yet
        fb.process_array(make_array(2), &mut writer).unwrap();
        assert_eq!(writer.writes, 0);
        fb.process_array(make_array(3), &mut writer).unwrap();
        // Should have flushed
        assert_eq!(writer.opens.len(), 1);
        assert_eq!(writer.writes, 3);
        assert_eq!(writer.closes, 1);
    }

    #[test]
    fn test_capture_mode_single_image_format() {
        let mut fb = NDPluginFileBase::new();
        fb.file_path = "/tmp/".into();
        fb.file_name = "jpeg_".into();
        fb.file_number = 0;
        fb.auto_increment = true;
        fb.set_mode(NDFileMode::Capture);
        fb.set_num_capture(3);

        let mut writer = MockWriter::new(false); // single-image format

        fb.process_array(make_array(1), &mut writer).unwrap();
        fb.process_array(make_array(2), &mut writer).unwrap();
        fb.process_array(make_array(3), &mut writer).unwrap();
        // Should have flushed with open/write/close per frame
        assert_eq!(writer.opens.len(), 3);
        assert_eq!(writer.writes, 3);
        assert_eq!(writer.closes, 3);
        assert_eq!(fb.file_number, 3); // auto-incremented 3 times
    }

    #[test]
    fn test_stream_mode() {
        let mut fb = NDPluginFileBase::new();
        fb.file_path = "/tmp/".into();
        fb.file_name = "stream_".into();
        fb.set_mode(NDFileMode::Stream);

        let mut writer = MockWriter::new(true);

        fb.process_array(make_array(1), &mut writer).unwrap();
        fb.process_array(make_array(2), &mut writer).unwrap();
        fb.process_array(make_array(3), &mut writer).unwrap();

        assert_eq!(writer.opens.len(), 1); // opened once
        assert_eq!(writer.writes, 3);
        assert_eq!(writer.closes, 0); // not closed yet

        fb.close_stream(&mut writer).unwrap();
        assert_eq!(writer.closes, 1);
    }

    /// C opens, writes and closes a file per Stream frame for a writer that
    /// holds one frame, each under its own FileNumber and renamed from its
    /// TempSuffix name, and opens none at the start (NDPluginFile.cpp:334-361,
    /// :478).
    #[test]
    fn a_stream_of_a_one_frame_writer_writes_a_file_per_frame() {
        let dir = std::env::temp_dir().join(format!("fb-stream1-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut fb = NDPluginFileBase::new();
        fb.file_path = format!("{}/", dir.display()).into();
        fb.file_name = "s".into();
        fb.file_template = "%s%s_%d.tif".into();
        fb.file_number = 1;
        fb.auto_increment = true;
        fb.temp_suffix = ".tmp".into();
        fb.set_mode(NDFileMode::Stream);
        fb.set_num_capture(3);
        let mut writer = Touch(MockWriter::new(false));
        fb.open_stream(&mut writer, &make_array(0)).unwrap();
        for id in 1..=3 {
            fb.process_array(make_array(id), &mut writer).unwrap();
        }
        fb.close_stream(&mut writer).unwrap();
        let opened: Vec<_> = writer
            .0
            .opens
            .iter()
            .map(|p| p.file_name().unwrap().to_str().unwrap())
            .collect();
        assert_eq!(opened, ["s_1.tif.tmp", "s_2.tif.tmp", "s_3.tif.tmp"]);
        assert_eq!((writer.0.writes, writer.0.closes), (3, 3));
        assert_eq!(fb.file_number, 4);
        assert_eq!(fb.num_captured(), 3);
        for n in 1..=3 {
            assert!(dir.join(format!("s_{n}.tif")).is_file(), "s_{n}.tif");
            assert!(!dir.join(format!("s_{n}.tif.tmp")).exists());
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    /// `epicsSnprintf` with an empty FileTemplate makes an empty name
    /// (asynNDArrayDriver.cpp:210-211); nothing stands in for the template.
    fn an_empty_template_makes_an_empty_name() {
        let mut fb = NDPluginFileBase::new();
        fb.file_path = "/data/".into();
        fb.file_name = "img_".into();
        fb.file_number = 42;
        assert_eq!(fb.create_file_name().unwrap(), b"");
    }

    #[test]
    fn test_create_file_name_template() {
        let mut fb = NDPluginFileBase::new();
        fb.file_path = "/data/".into();
        fb.file_name = "img_".into();
        fb.file_number = 5;
        fb.file_template = "%s%s%d.tif".into();
        assert_eq!(fb.create_file_name().unwrap(), b"/data/img_5.tif");
    }

    #[test]
    fn test_create_file_name_printf_specs() {
        // B10: %-, width-only space pad, %0Nd zero pad, %%.
        let mut fb = NDPluginFileBase::new();
        fb.file_path = "/d/".into();
        fb.file_name = "f".into();
        fb.file_number = 7;

        fb.file_template = "%s%s_%3.3d.dat".into();
        assert_eq!(fb.create_file_name().unwrap(), b"/d/f_007.dat");

        // Width-only → space pad, right-justified.
        fb.file_template = "%s%s_%5d".into();
        assert_eq!(fb.create_file_name().unwrap(), b"/d/f_    7");

        // Left-justify.
        fb.file_template = "%s%s_%-5d".into();
        assert_eq!(fb.create_file_name().unwrap(), b"/d/f_7    ");

        // Zero-pad flag.
        fb.file_template = "%s%s_%05d".into();
        assert_eq!(fb.create_file_name().unwrap(), b"/d/f_00007");

        // Literal percent.
        fb.file_template = "%s%s_%d%%".into();
        assert_eq!(fb.create_file_name().unwrap(), b"/d/f_7%");
    }

    #[test]
    fn test_auto_increment() {
        let mut fb = NDPluginFileBase::new();
        fb.file_path = "/tmp/".into();
        fb.file_name = "t_".into();
        fb.file_number = 0;
        fb.auto_increment = true;
        fb.set_mode(NDFileMode::Single);

        let mut writer = MockWriter::new(false);
        fb.process_array(make_array(1), &mut writer).unwrap();
        assert_eq!(fb.file_number, 1);
        fb.process_array(make_array(2), &mut writer).unwrap();
        assert_eq!(fb.file_number, 2);
    }

    #[test]
    fn test_temp_suffix() {
        let mut fb = NDPluginFileBase::new();
        fb.file_path = "/data/".into();
        fb.file_name = "img_".into();
        fb.file_template = "%s%s%4.4d".into();
        fb.file_number = 1;
        fb.temp_suffix = ".tmp".into();

        let temp = fb.temp_file_path().unwrap();
        assert_eq!(temp.to_str().unwrap(), "/data/img_0001.tmp");
    }

    /// C closeFileBase renames NDFullFileName (NDPluginFile.cpp:96-117),
    /// the name the open made, not one made again after FileNumber moved.
    #[test]
    fn a_stream_close_renames_the_temp_file_it_opened() {
        let dir = std::env::temp_dir().join(format!("fb-tmp-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut fb = NDPluginFileBase::new();
        fb.file_path = format!("{}/", dir.display()).into();
        fb.file_name = "s".into();
        fb.file_template = "%s%s_%d.h5".into();
        fb.file_number = 3;
        fb.auto_increment = true;
        fb.temp_suffix = ".tmp".into();
        fb.set_mode(NDFileMode::Stream);
        let mut writer = Touch(MockWriter::new(true));
        fb.open_stream(&mut writer, &make_array(1)).unwrap();
        assert_eq!(fb.file_number, 4);
        fb.close_stream(&mut writer).unwrap();
        assert!(dir.join("s_3.h5").is_file());
        assert_eq!(fb.file_number, 4);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// A writer whose open creates the file, so a rename has one to move.
    struct Touch(MockWriter);
    impl NDFileWriter for Touch {
        fn open_file(&mut self, p: &Path, m: NDFileOpenMode, a: &NDArray) -> ADResult<()> {
            std::fs::write(p, b"")?;
            self.0.open_file(p, m, a)
        }
        fn write_file(&mut self, a: &Arc<NDArray>) -> ADResult<()> {
            self.0.write_file(a)
        }
        fn read_file(&mut self, pool: &NDArrayPool) -> ADResult<NDArray> {
            self.0.read_file(pool)
        }
        fn close_file(&mut self) -> ADResult<()> {
            self.0.close_file()
        }
        fn supports_multiple_arrays(&self) -> bool {
            self.0.supports_multiple_arrays()
        }
        fn writes_incrementally(&self) -> bool {
            true
        }
    }

    /// C closeFileBase renames the temp file after a failed closeFile as
    /// after a clean one (NDPluginFile.cpp:103-117), in Stream mode and for
    /// a Single file alike; the error is still the close's.
    #[test]
    fn a_failed_close_still_renames_the_temp_file() {
        let dir = std::env::temp_dir().join(format!("fb-closefail-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        for (mode, name) in [
            (NDFileMode::Stream, "s_0.h5"),
            (NDFileMode::Single, "s_1.h5"),
        ] {
            let mut fb = NDPluginFileBase::new();
            fb.file_path = format!("{}/", dir.display()).into();
            fb.file_name = "s".into();
            fb.file_template = "%s%s_%d.h5".into();
            fb.file_number = if mode == NDFileMode::Stream { 0 } else { 1 };
            fb.temp_suffix = ".tmp".into();
            fb.set_mode(mode);
            let mut writer = Touch(MockWriter::new(true));
            writer.0.fail_close = true;
            let err = if mode == NDFileMode::Stream {
                fb.open_stream(&mut writer, &make_array(1)).unwrap();
                fb.close_stream(&mut writer).unwrap_err()
            } else {
                fb.process_array(make_array(1), &mut writer).unwrap_err()
            };
            assert_eq!(err.to_string(), "Error closing file, status=3");
            assert!(dir.join(name).is_file(), "{mode:?}: temp file not renamed");
            assert!(!dir.join(format!("{name}.tmp")).exists());
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }

    fn make_array_with_driver_file(id: i32, driver_file: &str) -> Arc<NDArray> {
        use crate::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
        let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
        arr.unique_id = id;
        arr.attributes.add(NDAttribute::new_static(
            "DriverFileName",
            "",
            NDAttrSource::Driver,
            NDAttrValue::String(driver_file.to_string()),
        ));
        Arc::new(arr)
    }

    /// Driver files named `<tag>_<id>` for ids 1..=n, created on disk.
    fn driver_files(tag: &str, n: i32) -> Vec<PathBuf> {
        (1..=n)
            .map(|id| {
                let f = std::env::temp_dir()
                    .join(format!("adcore_{tag}_{id}_{}.raw", std::process::id()));
                std::fs::write(&f, b"x").unwrap();
                f
            })
            .collect()
    }

    fn capture_deleting(tag: &str, num_capture: i32) -> NDPluginFileBase {
        let mut fb = NDPluginFileBase::new();
        fb.file_path = format!("{}/", std::env::temp_dir().display()).into();
        fb.file_name = format!("{tag}_").into();
        fb.delete_driver_file = true;
        fb.set_mode(NDFileMode::Capture);
        fb.set_num_capture(num_capture);
        fb
    }

    /// C deletes the DriverFileName of `pArrays[0]` once, after the write,
    /// when writeFileBase ends in success (NDPluginFile.cpp:376-391): a
    /// capture flush deletes the newest frame's file, not each frame's.
    #[test]
    fn a_capture_flush_deletes_only_the_newest_driver_file() {
        for multi in [true, false] {
            let files = driver_files(&format!("capdel{multi}"), 2);
            let mut fb = capture_deleting("capdel", 2);
            let mut writer = MockWriter::new(multi);
            for (id, f) in (1..).zip(&files) {
                fb.process_array(
                    make_array_with_driver_file(id, f.to_str().unwrap()),
                    &mut writer,
                )
                .unwrap();
            }
            assert!(files[0].exists(), "multi {multi}: frame 1's file is kept");
            assert!(
                !files[1].exists(),
                "multi {multi}: pArrays[0]'s file is deleted"
            );
            std::fs::remove_file(&files[0]).ok();
        }
    }

    /// C's single-image flush ends on the last frame's status (:288-322), so
    /// a failing last frame keeps the file and fails the flush, and a failing
    /// earlier one does neither.
    #[test]
    fn a_single_image_flush_deletes_on_the_last_frames_status() {
        for (fail_id, deleted) in [(2, false), (1, true)] {
            let files = driver_files(&format!("capsi{fail_id}"), 2);
            let mut fb = capture_deleting("capsi", 2);
            let mut writer = MockWriter::new(false);
            writer.fail_id = Some(fail_id);
            fb.process_array(
                make_array_with_driver_file(1, files[0].to_str().unwrap()),
                &mut writer,
            )
            .unwrap();
            let flushed = fb.process_array(
                make_array_with_driver_file(2, files[1].to_str().unwrap()),
                &mut writer,
            );
            assert_eq!(flushed.is_ok(), deleted, "frame {fail_id} fails");
            assert!(
                files[0].exists(),
                "frame {fail_id} fails: frame 1's file is kept"
            );
            assert_eq!(!files[1].exists(), deleted, "frame {fail_id} fails");
            for f in &files {
                std::fs::remove_file(f).ok();
            }
        }
    }

    /// The empty-buffer refusal leaves C's status at success (:270-276), so
    /// the newest frame's driver file is still deleted.
    #[test]
    fn an_empty_capture_buffer_still_deletes_the_driver_file() {
        let files = driver_files("capempty", 1);
        let mut fb = capture_deleting("capempty", 0);
        let mut writer = MockWriter::new(true);
        let err = fb
            .process_array(
                make_array_with_driver_file(1, files[0].to_str().unwrap()),
                &mut writer,
            )
            .unwrap_err();
        assert_eq!(err.to_string(), "ERROR, no capture buffer present");
        assert!(!files[0].exists());
    }

    /// D6: a Single-mode write that fails must still close the file it opened,
    /// or the writer keeps the handle (for HDF5 an H5 file id) until some later
    /// open happens to displace it.
    #[test]
    fn single_write_closes_the_file_when_the_write_fails() {
        let mut fb = NDPluginFileBase::new();
        fb.file_path = "/tmp/".into();
        fb.file_name = "adcore_single_fail_".into();
        fb.set_mode(NDFileMode::Single);

        let mut writer = MockWriter::new(false);
        writer.fail_write = true;
        assert!(fb.process_array(make_array(1), &mut writer).is_err());
        assert_eq!(writer.opens.len(), 1);
        assert_eq!(
            writer.closes, 1,
            "a failed write must still close the file it opened"
        );
    }

    /// D6: the same open/close pairing inside `flush_capture`, for every
    /// frame C tries past a failure (NDPluginFile.cpp:288-322).
    #[test]
    fn flush_capture_closes_the_file_when_a_frame_write_fails() {
        let (mut fb, mut writer) = partial_flush_fixture();
        writer.fail_write = true;
        assert!(fb.flush_capture(&mut writer, &make_array(2)).is_err());
        assert_eq!(writer.opens.len(), 2, "C tries every frame");
        assert_eq!(
            writer.closes, 2,
            "each file opened for a failing frame is still closed"
        );
    }

    /// Two frames buffered for a single-image (open/write/close per frame)
    /// writer, ready to flush.
    fn partial_flush_fixture() -> (NDPluginFileBase, MockWriter) {
        let mut fb = NDPluginFileBase::new();
        fb.file_path = "/tmp/".into();
        fb.file_name = "adcore_partial_".into();
        fb.set_mode(NDFileMode::Capture);
        fb.set_num_capture(2);
        fb.capture_array(make_array(1));
        fb.capture_array(make_array(2));
        (fb, MockWriter::new(false))
    }

    /// D1: a stream close whose `close_file` fails must still leave the base
    /// closed, so the plugin can open a new file once the disk is freed.
    #[test]
    fn close_stream_clears_is_open_when_close_file_fails() {
        let mut fb = NDPluginFileBase::new();
        fb.file_path = "/tmp/".into();
        fb.file_name = "adcore_wedge_".into();
        fb.set_mode(NDFileMode::Stream);

        let mut writer = MockWriter::new(true);
        fb.process_array(make_array(1), &mut writer).unwrap();
        assert!(fb.is_open());

        writer.fail_close = true;
        assert!(
            fb.close_stream(&mut writer).is_err(),
            "the close failure is still reported"
        );
        assert!(
            !fb.is_open(),
            "a failed close must still end the open state"
        );

        writer.fail_close = false;
        fb.process_array(make_array(2), &mut writer).unwrap();
        assert_eq!(
            writer.opens.len(),
            2,
            "the next frame opens a new stream file instead of appending to the stale handle"
        );
    }

    /// The next capture has claimed its own file by the time the open of the
    /// last one is back with the port lock.
    #[test]
    fn an_overtaken_open_that_fails_leaves_the_next_captures_file_open() {
        struct Overtaken<'a>(InPlace<'a>);
        impl FileIo for Overtaken<'_> {
            fn base(&mut self) -> &mut NDPluginFileBase {
                self.0.base()
            }
            fn io<R>(&mut self, leave: Leave, f: impl FnOnce(&mut dyn NDFileWriter) -> R) -> R {
                let opened = self.0.io(leave, f);
                let base = self.base();
                base.begin_capture();
                base.is_open = true;
                opened
            }
        }
        let mut fb = NDPluginFileBase::new();
        fb.set_mode(NDFileMode::Stream);
        let mut writer = MockWriter::new(true);
        writer.fail_open = true;
        let mut lock = Overtaken(InPlace::new(&mut fb, &mut writer));
        assert!(NDPluginFileBase::open_stream_io(&mut lock, &make_array(1)).is_err());
        assert!(fb.is_open());
    }

    /// D1, second exit path: the temp-to-final rename is the other `?` between
    /// the close and the marker clear.
    #[test]
    fn close_stream_clears_is_open_when_temp_rename_fails() {
        let mut fb = NDPluginFileBase::new();
        // A directory that does not exist, so the rename fails with ENOENT.
        fb.file_path = "/tmp/adcore-no-such-dir-for-close-stream/".into();
        fb.file_name = "norename_".into();
        fb.temp_suffix = ".tmp".into();
        fb.set_mode(NDFileMode::Stream);

        let mut writer = MockWriter::new(true);
        fb.process_array(make_array(1), &mut writer).unwrap();
        assert!(fb.is_open());

        assert!(fb.close_stream(&mut writer).is_err());
        assert!(
            !fb.is_open(),
            "a failed temp rename must still end the open state"
        );
    }

    /// F4: Stream mode's contract is that a frame `process_array` accepts is on
    /// disk when it returns — that is what `NDFileNumCaptured` reports. A
    /// writer that only materialises the file in `close_file` cannot keep it,
    /// and an unbounded stream never reaches a close, so the open is refused
    /// rather than accumulating the whole stream in RAM.
    #[test]
    fn stream_open_is_refused_for_a_writer_that_writes_only_on_close() {
        let mut fb = NDPluginFileBase::new();
        fb.file_path = "/tmp/".into();
        fb.file_name = "stream_".into();
        fb.set_mode(NDFileMode::Stream);
        fb.set_num_capture(0);

        let mut writer = MockWriter::new(true);
        writer.incremental = false;

        assert!(fb.process_array(make_array(1), &mut writer).is_err());
        assert!(writer.opens.is_empty(), "no file may be opened");
        assert_eq!(writer.writes, 0, "no frame may be handed to the writer");
        assert!(!fb.is_open());
        assert_eq!(
            fb.num_captured(),
            0,
            "NumCaptured must not count a frame that is not on disk"
        );
    }

    /// C reads FilePluginClose through an `(epicsInt32)` cast (NDAttribute.cpp:
    /// 318-334): a wide integer by its low 32 bits, a float as x86-64
    /// truncates it, to INT_MIN for NaN and out of range.
    #[test]
    fn file_plugin_close_reads_as_a_c_epics_int32() {
        use crate::attributes::NDAttrSource;
        let close = |value| {
            let mut arr = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
            arr.attributes.add(NDAttribute::new_static(
                "FilePluginClose",
                "",
                NDAttrSource::Driver,
                value,
            ));
            file_close(&arr)
        };
        assert_eq!(file_close(&make_array(1)), Some(false));
        assert_eq!(close(NDAttrValue::Int32(0)), Some(false));
        assert_eq!(close(NDAttrValue::Int64(1 << 32)), Some(false));
        assert_eq!(close(NDAttrValue::UInt64(u64::MAX)), Some(true));
        assert_eq!(close(NDAttrValue::Float64(0.9)), Some(false));
        assert_eq!(close(NDAttrValue::Float64(-0.9)), Some(false));
        assert_eq!(close(NDAttrValue::Float64(f64::NAN)), Some(true));
        assert_eq!(close(NDAttrValue::Float32(4294967296.0)), Some(true));
        assert_eq!(close(NDAttrValue::String("0".into())), None);
        assert_eq!(close(NDAttrValue::Undefined), None);
    }

    /// A `FileIo` whose base was never told its writer is refused a
    /// stream, not taken for one that writes as it goes.
    #[test]
    fn a_base_never_told_how_its_writer_writes_refuses_a_stream() {
        struct Unstated<'a> {
            base: &'a mut NDPluginFileBase,
            writer: &'a mut MockWriter,
        }
        impl FileIo for Unstated<'_> {
            fn base(&mut self) -> &mut NDPluginFileBase {
                self.base
            }
            fn io<R>(&mut self, _: Leave, f: impl FnOnce(&mut dyn NDFileWriter) -> R) -> R {
                f(self.writer)
            }
        }
        let mut fb = NDPluginFileBase::new();
        fb.file_path = "/tmp/".into();
        fb.file_name = "stream_".into();
        fb.set_mode(NDFileMode::Stream);
        let mut writer = MockWriter::new(true);

        let mut io = Unstated {
            base: &mut fb,
            writer: &mut writer,
        };
        let err = NDPluginFileBase::open_stream_io(&mut io, &make_array(1)).unwrap_err();
        assert!(err.to_string().contains("set_writer"), "{err}");
        assert!(writer.opens.is_empty());
        assert!(!fb.is_open());
    }
}
