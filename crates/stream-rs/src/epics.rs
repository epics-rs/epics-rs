//! `StreamEpics.cc`: the record layer, C's `Stream` subclass of
//! `StreamCore`, and the device support functions `devStream.h` declares
//! for the record types' `dev*Stream.c`.
//!
//! A record type's device support builds a [`StreamDevice`] with its
//! [`StreamRecordType`], which carries its `initRecord` and the `readData`
//! / `writeData` it hands C's `streamInitRecord` in [`StreamInitArgs`];
//! those reach the record's value through the record
//! and its `dbCommon` and print or scan it through the [`StreamIo`] they are
//! given (C's `streamPrintf` / `streamScanf`).
//!
//! # Locking
//!
//! C's bus, timer and `exec` callbacks take only the stream's mutex and
//! write the record unlocked. Here the record is held first, everywhere:
//! an entry into the core from another thread passes the gate, which holds
//! the record with [`AsyncDbHandle::with_held`] and lends the
//! [`HeldInstance`] to the hooks for the entry's run. The dset calls are
//! lent it by the framework ([`DeviceSupport::lends_held`]) and lend it the
//! same way; a bus answering inline, on the thread that holds the core,
//! finds it lent. A bus driver's callback, whose thread may hold the port,
//! takes no record lock: the record's next hold runs it
//! (`DriverGate::deliver`). `initRecord` waits for its `@init` run holding
//! nothing (`Stream::init_wait`). A `%(record.FIELD)` input's `dbPut`,
//! `dbPutField` and `dbProcess` go through the hold, as C makes them from
//! inside the callback, and answer at once: the records a protocol's
//! formats name join the record's lock set before the hold that installs
//! it ([`InitHold::set_lock_partners`]), so the hold covers them and no
//! entry takes a second set.

use std::cell::{Cell, RefCell};
use std::collections::VecDeque;
use std::num::NonZeroU64;
use std::ptr::NonNull;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, OnceLock, Weak, mpsc};
use std::thread::ThreadId;
use std::time::{Duration, Instant};

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::background::{CallbackBody, CallbackCell};
use epics_base_rs::runtime::general_time::EPICS_EPOCH_UNIX_SECS;
use epics_base_rs::runtime::offload::OffloadPool;
use epics_base_rs::runtime::task::{
    CallbackPriority, StackSizeClass, ThreadPriority, background_arm, on_callback_thread,
    start_cell_background,
};
use epics_base_rs::server::builtin_devices::timestamp::epics_time_to_strftime;
use epics_base_rs::server::database::{
    AsyncDbHandle, DbAddr, DeviceDone, DeviceDoneSource, FieldPut, HeldInstance, InitHold,
    ProcessCallback, RecordBand, UnheldLinkPut,
};
use epics_base_rs::server::device_support::{
    DeviceInitOutcome, DevicePost, DeviceReadOutcome, DeviceSupport, IoIntrAction, IoIntrCmd,
    ReadStart, WriteStart,
};
use epics_base_rs::server::driver_support::{DriverSupport, register_driver_support};
use epics_base_rs::server::ioc_app::{InitHookState, init_hook_register};
use epics_base_rs::server::recgbl::alarm_status::{
    CALC_ALARM, COMM_ALARM, NO_ALARM, READ_ALARM, TIMEOUT_ALARM, UDF_ALARM, WRITE_ALARM,
};
use epics_base_rs::server::recgbl::{
    AlarmResetResult, EventMask, alarm_condition_string, rec_gbl_set_sevr,
};
use epics_base_rs::server::record::{
    AlarmSeverity, CommonFields, ContextSubroutineFn, EPICS_TIME_EVENT_DEVICE_TIME, HwLink,
    OwnFrame, ParsedLink, Record, ScanType, coerce_put_value, parse_link_v2,
};
use epics_base_rs::types::{DbFieldType, DbfCode, EpicsValue, PvString, RecordName, WallTime};
use epics_libcom_rs::cfmt::CFloat;
use epics_libcom_rs::runtime::stdio::stdout_bytes;
use parking_lot::{Condvar, Mutex};

use crate::StreamBuffer;
use crate::bus::{ClientBus, DriverCallback, DriverCallbackKind, Released, StreamIoStatus};
use crate::core::{
    ABORTED, ACCEPT_INPUT, DriverGate, Entry, INIT_RUN, Parsed, ProtocolResult, RunId, SCAN_TRIED,
    StartMode, StreamCore, StreamCoreHooks, StreamCoreLock, ValueMatch,
};
use crate::error::{STREAM_ERROR, stream_debug_print, stream_error};
use crate::format::{
    DOUBLE_FORMAT, ENUM_FORMAT, PSEUDO_FORMAT, SIGNED_FORMAT, STRING_FORMAT, StreamFormat,
    UNSIGNED_FORMAT,
};
use crate::{cmsg, debug, protocol};

/// devStream.h's return values.
pub const OK: i64 = 0;
pub const ERROR: i64 = -1;
pub const DO_NOT_CONVERT: i64 = 2;

/// devSup.h `S_dev_badInitRet`
pub const S_DEV_BAD_INIT_RET: i64 = (514 << 16) | 11;
/// devLib.h `S_dev_noDevice`
pub const S_DEV_NO_DEVICE: i64 = (503 << 16) | 18;

/// `MAX_STRING_SIZE`: a DBF_STRING element's bytes.
pub(crate) const MAX_STRING_SIZE: usize = 40;

/// More flags: 0x00FFFFFF used by StreamCore
const VALUE_RECEIVED: u64 = 0x0200000;

/// The DBF type of a [`Format`], with its `dbFldTypes.h` code.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Dbf {
    String = 0,
    Char = 1,
    Long = 5,
    Ulong = 6,
    Double = 10,
    Enum = 11,
}

impl Dbf {
    /// `pamapdbfType[type].strvalue`
    pub fn name(self) -> &'static str {
        match self {
            Dbf::String => "DBF_STRING",
            Dbf::Char => "DBF_CHAR",
            Dbf::Long => "DBF_LONG",
            Dbf::Ulong => "DBF_ULONG",
            Dbf::Double => "DBF_DOUBLE",
            Dbf::Enum => "DBF_ENUM",
        }
    }

    /// `dbfMapping[format.type]`: C's table maps the type 0 to its 0,
    /// DBF_STRING, and has no row for a pseudo format, which never reaches
    /// a record.
    fn of(format_type: i32) -> Dbf {
        match format_type {
            UNSIGNED_FORMAT => Dbf::Ulong,
            SIGNED_FORMAT => Dbf::Long,
            ENUM_FORMAT => Dbf::Enum,
            DOUBLE_FORMAT => Dbf::Double,
            _ => Dbf::String,
        }
    }
}

/// `format_t`: the DBF type the record reads or writes, and the format.
pub struct Format<'a> {
    pub type_: Dbf,
    pub priv_: &'a StreamFormat<'a>,
}

/// `streamIoFunction`: a record type's `readData` or `writeData`, returning
/// [`OK`], [`ERROR`] or [`DO_NOT_CONVERT`].
pub type StreamIoFunction =
    fn(&StreamIo<'_>, &mut dyn Record, &mut CommonFields, &Format<'_>) -> i64;

/// What `readData` and `writeData` print and scan the value with.
pub struct StreamIo<'a> {
    core: &'a StreamCore<StreamHooks>,
}

impl StreamIo<'_> {
    /// The record's name.
    pub fn name(&self) -> &str {
        self.core.name()
    }

    /// `streamScanf(record, format, &long)`, `Stream::scan`'s long case.
    pub fn scanf_long(&self, format: &Format<'_>, value: &mut i64) -> i64 {
        match format.type_ {
            Dbf::Ulong | Dbf::Long | Dbf::Enum => self
                .scan(format, |c| c.scan_value_long(format.priv_, value))
                .min(OK as isize) as i64,
            _ => self.illegal_scan(format),
        }
    }

    /// `streamScanf(record, format, &double)`
    pub fn scanf_double(&self, format: &Format<'_>, value: &mut f64) -> i64 {
        match format.type_ {
            Dbf::Double => self
                .scan(format, |c| c.scan_value_double(format.priv_, value))
                .min(OK as isize) as i64,
            _ => self.illegal_scan(format),
        }
    }

    /// `streamScanfN(record, format, value, value.len())`: the bytes
    /// written, the terminator included, or [`ERROR`].
    pub fn scanf_string(&self, format: &Format<'_>, value: &mut [u8]) -> isize {
        if format.type_ != Dbf::String {
            return self.illegal_scan(format) as isize;
        }
        let mut size = value.len();
        let n = self.scan(format, |c| {
            c.scan_value_string(format.priv_, value, &mut size)
        });
        if n < 0 { n } else { size as isize }
    }

    /// `streamPrintf(record, format, long)`: [`OK`] or [`ERROR`].
    ///
    /// `long` is 64 bits on every OS. C bug not copied: on LLP64 Windows
    /// C's `long` is 32 bits, so its `(long)` casts cut an int64 value
    /// that C on Linux prints whole.
    pub fn printf_long(&self, format: &Format<'_>, value: i64) -> i64 {
        self.print(format, |c| match format.type_ {
            Dbf::Ulong | Dbf::Long | Dbf::Enum => c.print_value_long(format.priv_, value),
            _ => self.illegal_print(format),
        })
    }

    /// `streamPrintf(record, format, double)`
    pub fn printf_double(&self, format: &Format<'_>, value: f64) -> i64 {
        self.print(format, |c| match format.type_ {
            Dbf::Double => c.print_value_double(format.priv_, value),
            _ => self.illegal_print(format),
        })
    }

    /// `streamPrintf(record, format, char*)`: `value` up to its first 0x00.
    pub fn printf_string(&self, format: &Format<'_>, value: &[u8]) -> i64 {
        self.print(format, |c| match format.type_ {
            Dbf::String => c.print_value_string(format.priv_, value),
            _ => self.illegal_print(format),
        })
    }

    /// `record->pact`: a protocol `process` started is running.
    pub fn pact(&self) -> bool {
        self.core.hooks.run.get() == Run::Active
    }

    /// `db_post_events(record, &field, mask)` with the field's `value` now,
    /// posted by whoever holds the record before it lets go.
    pub fn post_events(&self, field: &'static str, value: EpicsValue, mask: EventMask) {
        self.post(DevicePost { field, mask, value });
    }

    /// The posts `recGblResetAlarms` made for `reset`, as
    /// [`Self::post_events`] does.
    pub fn post_alarm_reset(&self, common: &CommonFields, reset: &AlarmResetResult) {
        for post in DevicePost::alarm_reset(common, reset) {
            self.post(post);
        }
    }

    fn post(&self, post: DevicePost) {
        let shared = &self.core.hooks.shared;
        // No database, no monitors.
        if shared.db.get().is_some() {
            shared.posts.lock().push(post);
        }
    }

    /// `INIT_RUN`, `!interruptAccept`: the record is processed by its
    /// `@init` run, before iocInit ends.
    pub fn init_run(&self) -> bool {
        !self
            .core
            .hooks
            .shared
            .db
            .get()
            .is_some_and(AsyncDbHandle::interrupt_accept)
    }

    /// `streamPrintf`, `Stream::print`'s type switch given as `print`.
    fn print(
        &self,
        format: &Format<'_>,
        print: impl FnOnce(&StreamCore<StreamHooks>) -> bool,
    ) -> i64 {
        debug!(format!(
            "streamPrintf({},format=%{})\n",
            self.name(),
            format.priv_.conv as char
        ));
        if print(self.core) { OK } else { ERROR }
    }

    /// C reads the `va_arg` its format's type names, whatever the caller
    /// passed: a type no `dev*Stream.c` passes is refused here.
    fn illegal_print(&self, format: &Format<'_>) -> bool {
        stream_error(&cmsg!(format!(
            "INTERNAL ERROR ({}): Illegal format type {}\n",
            self.name(),
            format.type_ as i32
        )));
        false
    }

    /// `Stream::scan`, the scan given: [`ERROR`] or the bytes it took.
    fn scan(
        &self,
        _format: &Format<'_>,
        scan: impl FnOnce(&StreamCore<StreamHooks>) -> isize,
    ) -> isize {
        let core = self.core;
        let hooks = &core.hooks;
        // first remove old value from inputLine (in case we are scanning arrays)
        core.consumed_input
            .set(core.consumed_input.get() + hooks.current_value_length.get() as usize);
        hooks.current_value_length.set(0);
        let n = scan(core);
        hooks.current_value_length.set(n);
        debug!(format!("Stream::scan() currentValueLength={n}\n"));
        if n < 0 {
            // important for arrays with less than NELM elements
            hooks.current_value_length.set(0);
            return ERROR as isize;
        }
        // Don't remove scanned value from inputLine yet, because
        // we might need the string in a later error message.
        n
    }

    /// Whether the input goes on with a value of `format`: up to `most` are
    /// scanned and let go, a string into `size` bytes.
    pub fn skip_values(&self, format: &Format<'_>, most: usize, size: usize) -> bool {
        self.core.skip_values(format.priv_, most, size)
    }

    fn illegal_scan(&self, format: &Format<'_>) -> i64 {
        stream_error(&cmsg!(format!(
            "INTERNAL ERROR ({}): Illegal format type {}\n",
            self.name(),
            format.type_ as i32
        )));
        ERROR
    }
}

/// What a record type's `initRecord` passes `streamInitRecord`, and how it
/// returns the status.
pub struct StreamInitArgs {
    /// The text of the record's INP or OUT.
    pub link: String,
    pub read_data: Option<StreamIoFunction>,
    pub write_data: Option<StreamIoFunction>,
    /// `streamInitRecord(...) == ERROR ? ERROR : OK`; else the status as is.
    pub map_error: bool,
}

impl StreamInitArgs {
    fn status(&self, status: i64) -> i64 {
        if !self.map_error || status == ERROR {
            status
        } else {
            OK
        }
    }
}

/// A record type's `dev*Stream.c`.
pub trait StreamRecordType: Send + Sync + 'static {
    /// What C's `initRecord` changes in the record (`mask <<= shft`,
    /// `sevr = 0`) before its call of `streamInitRecord`: once, when the
    /// record is initialized. C's `streamReload` runs it again, which shifts
    /// MASK out from under the value.
    fn init_record(&self, _record: &mut dyn Record, _common: &mut CommonFields) {}

    /// What C's `initRecord` passes `streamInitRecord`, on every
    /// `streamReload` too: it cannot change the record.
    fn init_args(&self, common: &CommonFields) -> StreamInitArgs;

    /// Whether `read_data` would take the input, scanned like there and let
    /// go: nothing is changed. The default is for one that takes any value, a
    /// string of up to 39 bytes.
    fn takes_input(
        &self,
        io: &StreamIo<'_>,
        _record: &mut dyn Record,
        format: &Format<'_>,
    ) -> bool {
        io.skip_values(format, 1, MAX_STRING_SIZE)
    }

    /// Whether the dset's I/O entry writes (`streamWrite`); else it reads.
    fn is_output(&self) -> bool;

    /// The dset's I/O entry: `streamRead` / `streamWrite`, unless the record
    /// type wraps it.
    fn read_write(&self, stream: &Stream, held: &HeldInstance<'_>) -> i64 {
        stream.read_write(held)
    }
}

/// The record a hook may reach: lent by the thread that holds it, for one
/// run of the core, and handed only to that thread.
#[derive(Default)]
struct RecordSlot(Mutex<Option<Lent>>);

struct Lent {
    record: LentRecord,
    thread: ThreadId,
}

/// How the record is lent: held, so a `%(record.FIELD)` input puts and
/// processes through the hold, or borrowed by `scanDelete`'s
/// `get_ioint_info`, which the framework calls under the borrow and whose
/// abort scans nothing.
enum LentRecord {
    Held(NonNull<HeldInstance<'static>>),
    Borrowed {
        record: NonNull<dyn Record>,
        common: NonNull<CommonFields>,
    },
}

// SAFETY: a `Lent` is dereferenced only on the thread that lent it (see
// `RecordSlot::take`). Each lend holds the record, so the slot holds one
// thread's entries at a time.
unsafe impl Send for Lent {}

impl RecordSlot {
    /// Run `f` with the record `held` lent to it.
    fn lend<R>(&self, held: &HeldInstance<'_>, f: impl FnOnce() -> R) -> R {
        // Only the lifetime changes; see `put`.
        let held = NonNull::from(held).cast::<HeldInstance<'static>>();
        self.put(LentRecord::Held(held), f)
    }

    /// [`Self::lend`] for a record `scanDelete` borrows.
    fn lend_borrowed<R>(
        &self,
        record: &mut dyn Record,
        common: &mut CommonFields,
        f: impl FnOnce() -> R,
    ) -> R {
        let record: NonNull<dyn Record + '_> = NonNull::from(record);
        // SAFETY: only the trait object's lifetime bound changes; see `put`.
        let record: NonNull<dyn Record> = unsafe { std::mem::transmute(record) };
        let common = NonNull::from(common);
        self.put(LentRecord::Borrowed { record, common }, f)
    }

    /// The pointers are handed out by `take`, on this thread, until `f`
    /// returns, while the hold or borrow they came from is the caller's.
    fn put<R>(&self, record: LentRecord, f: impl FnOnce() -> R) -> R {
        let lent = Lent {
            record,
            thread: std::thread::current().id(),
        };
        let previous = self.0.lock().replace(lent);
        assert!(
            previous
                .as_ref()
                .is_none_or(|p| p.thread == std::thread::current().id()),
            "a record lent on two threads at once"
        );
        struct Restore<'a>(&'a RecordSlot, Option<Lent>);
        impl Drop for Restore<'_> {
            fn drop(&mut self) {
                *self.0.0.lock() = self.1.take();
            }
        }
        let _restore = Restore(self, previous);
        f()
    }

    /// The lent record taken out of the slot for `f`, on the thread that
    /// lent it; `None` elsewhere, or while it is out to a `take` further up
    /// this thread's stack.
    fn take<R>(&self, f: impl FnOnce(&mut LentRecord) -> R) -> Option<R> {
        let lent = {
            let mut slot = self.0.lock();
            match slot.as_ref() {
                Some(l) if l.thread == std::thread::current().id() => slot.take()?,
                _ => return None,
            }
        };
        struct PutBack<'a>(&'a RecordSlot, Option<Lent>);
        impl Drop for PutBack<'_> {
            fn drop(&mut self) {
                *self.0.0.lock() = self.1.take();
            }
        }
        let mut back = PutBack(self, Some(lent));
        let lent = back.1.as_mut().expect("taken above");
        Some(f(&mut lent.record))
    }

    /// The record and its `dbCommon`.
    fn with<R>(&self, f: impl FnOnce(&mut dyn Record, &mut CommonFields) -> R) -> Option<R> {
        self.take(|lent| match lent {
            // SAFETY: see `put`; taken out of the slot, so no second `take`
            // hands out the same lend while this one is out.
            LentRecord::Held(held) => unsafe { held.as_ref() }.with(f),
            LentRecord::Borrowed { record, common } => unsafe {
                f(record.as_mut(), common.as_mut())
            },
        })
    }

    /// The record and the frame its hold lends it; `None` for a borrowed
    /// record, from which `scanDelete`'s abort formats nothing.
    fn with_own<R>(&self, f: impl FnOnce(&mut dyn Record, OwnFrame<'_>) -> R) -> Option<R> {
        self.held(|held| held.with_own(f))
    }

    /// The hold, for a `%(record.FIELD)` input's puts and processes; `None`
    /// for a borrowed record.
    fn held<R>(&self, f: impl FnOnce(&HeldInstance<'_>) -> R) -> Option<R> {
        self.take(|lent| match lent {
            // SAFETY: as in `with`.
            LentRecord::Held(held) => Some(f(unsafe { held.as_ref() })),
            LentRecord::Borrowed { .. } => None,
        })
        .flatten()
    }
}

/// What the input of a bus driver kept while the record is held may take, in
/// bytes. The one that reaches it is kept whole.
const INBOX_SIZE: usize = crate::core::INPUT_SIZE;

/// What came of an `@init` run.
enum InitEnd {
    /// It could not be started.
    Refused,
    Ended {
        status: i64,
        convert: i64,
    },
}

/// What the gate and the device support share outside the core.
struct Shared {
    name: String,
    slot: RecordSlot,
    db: OnceLock<AsyncDbHandle>,
    /// `record->prio`, which the bus reads from its own thread.
    band: RecordBand,
    /// The core, for the callbacks that enter it.
    lock: OnceLock<Weak<StreamCoreLock<StreamHooks>>>,
    /// The record type's entries: an output's completing pass calls its I/O
    /// entry as C's `rset->process` does.
    record_type: OnceLock<Arc<dyn StreamRecordType>>,
    /// The completion the pass that started the protocol was given.
    device_done: Mutex<Option<DeviceDone>>,
    /// C's `processCallback`: [`RecordProcess`] on a callback band.
    process_callback: OnceLock<Arc<CallbackCell<RecordProcess>>>,
    /// The record's re-entry, an input's completing pass.
    reprocess: OnceLock<ProcessCallback>,
    /// The `timer`, made with the stream: a start restarts it.
    timer: Arc<CallbackCell<TimerExpiry>>,
    /// The `commandCallback`.
    command_callback: Arc<CallbackCell<CommandCallback>>,
    /// The `initDone` of the `@init` run a thread waits for: told the run's
    /// end ([`Self::signal_init_done`]), or dropped untold when another start
    /// takes the run's place ([`Self::make_way`]). Held only while that run
    /// is live.
    init_done: Mutex<Option<mpsc::Sender<InitEnd>>>,
    /// Taken for a `streamInitRecord`, outside its holds: the lock partners
    /// [`Stream::install`] declares are those of the protocol it replaces and
    /// the one it installs, which another init would change.
    init_pass: Mutex<()>,
    /// The process callbacks requested, and how many of those requests a
    /// run has started after: `streamReload` waits for the second.
    process_requested: AtomicU64,
    process_served: Mutex<u64>,
    process_signal: Condvar,
    /// The process callback's, one at a time: a request made while one runs
    /// brings another callback thread. A reload's from the stop of the old
    /// protocol to the start of the new, for the record to stay active: a
    /// process in between would start the old one, and be aborted.
    process_turn: Mutex<()>,
    /// The thread whose next [`Self::process`] is the process callback's.
    callback_pass: Mutex<Option<ThreadId>>,
    /// What the [`Self::with_held`]s holding the record owe once the
    /// outermost lets go; with none holding it, a process callback request
    /// goes out at once.
    owed: Mutex<Owing>,
    /// The `db_post_events` calls of the record's `readData`, for whoever
    /// holds the record to post before it lets go.
    posts: Mutex<Vec<DevicePost>>,
    inbox: Mutex<Inbox>,
    /// The link puts of the runs a landing took on: made by the
    /// `inbox_callback`, as the landing's thread holds the record.
    landed_puts: Mutex<Vec<(UnheldLinkPut, RunId)>>,
    inbox_callback: Arc<CallbackCell<InboxCallback>>,
}

/// The bus driver's callbacks, for the record's next hold to run, and the
/// entries a suspended run puts off ([`StreamCoreHooks::put_off`]). Each has
/// its effect in the order they came in, and before any protocol the record
/// starts after them ([`Shared::make_way`]).
#[derive(Default)]
struct Inbox {
    /// While it holds any, a landing is owed and the
    /// [`Shared::inbox_callback`] requested, or they are behind a
    /// suspension, whose [`Entry::LinkPut`] runs them.
    waiting: Waiting,
    /// One is running: those waiting come after it.
    running: bool,
}

/// The callbacks an [`Inbox`] keeps, and the bytes they take.
#[derive(Default)]
struct Waiting {
    callbacks: VecDeque<DriverCallback>,
    size: usize,
}

impl Waiting {
    fn push_back(&mut self, callback: DriverCallback) {
        self.size += callback.size;
        self.callbacks.push_back(callback);
    }

    fn push_front(&mut self, callback: DriverCallback) {
        self.size += callback.size;
        self.callbacks.push_front(callback);
    }

    fn pop_front(&mut self) -> Option<DriverCallback> {
        let callback = self.callbacks.pop_front()?;
        self.size -= callback.size;
        Some(callback)
    }

    /// Whether the last was a `kind`, which is dropped then.
    fn drop_last(&mut self, kind: DriverCallbackKind) -> bool {
        let last = self.callbacks.back().is_some_and(|last| last.kind == kind);
        if last && let Some(callback) = self.callbacks.pop_back() {
            self.size -= callback.size;
        }
        last
    }

    /// The last of them did not run at once: whether there is one.
    fn begins_to_wait(&mut self) -> bool {
        if self.callbacks.is_empty() {
            return false;
        }
        let now = Instant::now();
        for callback in self.callbacks.iter_mut().rev() {
            if callback.called.is_some() {
                break;
            }
            callback.called = Some(now);
        }
        true
    }

    /// Whether input that comes next is lost: no room is left, or the start
    /// of it may be in a gap still to be read.
    fn loses_input(&self) -> bool {
        use DriverCallbackKind::{Connect, Event, GapEnd};
        self.size >= INBOX_SIZE || self.ends_in_gap(&[Event, Connect, GapEnd])
    }

    /// Whether the last gap stands for input lost now too. One before an
    /// event does not: the event may start another `in`.
    fn in_gap(&self) -> bool {
        self.ends_in_gap(&[DriverCallbackKind::Connect])
    }

    /// Whether a gap is the last kept but for those of the kinds `behind`.
    fn ends_in_gap(&self, behind: &[DriverCallbackKind]) -> bool {
        self.callbacks
            .iter()
            .rev()
            .find(|kept| !behind.contains(&kept.kind))
            .is_some_and(|kept| kept.kind == DriverCallbackKind::Gap)
    }
}

/// [`Inbox::running`], until dropped.
struct InboxRun<'a> {
    inbox: &'a Mutex<Inbox>,
    /// How many were waiting as it began.
    waiting: usize,
}

impl<'a> InboxRun<'a> {
    /// `None` inside another, or with nothing to run.
    fn open(inbox: &'a Mutex<Inbox>) -> Option<Self> {
        let mut state = inbox.lock();
        if state.running || state.waiting.callbacks.is_empty() {
            return None;
        }
        state.running = true;
        let waiting = state.waiting.callbacks.len();
        Some(Self { inbox, waiting })
    }
}

impl Drop for InboxRun<'_> {
    fn drop(&mut self) {
        self.inbox.lock().running = false;
    }
}

impl DriverGate for Shared {
    fn interrupt_accept(&self) -> bool {
        self.db.get().is_some_and(AsyncDbHandle::interrupt_accept)
    }

    fn deliver(&self, callback: DriverCallback) -> Option<DriverCallback> {
        let Some(db) = self.db.get() else {
            return Some(callback);
        };
        if self.keep(callback) {
            db.land_or_owe(&self.name);
        }
        let prio = self.band.priority();
        let waits = self.inbox.lock().waiting.begins_to_wait();
        if waits && !db.request_callback(prio, &self.inbox_callback) {
            // an `@init` run of iocInit's may wait for it before the bands
            // are up
            background_arm();
            db.request_callback(prio, &self.inbox_callback);
        }
        None
    }
}

impl Shared {
    /// [`AsyncDbHandle::with_held`], the posts `f` made delivered after
    /// the record is let go: the bus, timer and `exec` callbacks this holds
    /// the record for run unlocked in C.
    fn with_held<R>(
        &self,
        db: &AsyncDbHandle,
        f: impl FnOnce(&HeldInstance<'_>) -> R,
    ) -> Option<R> {
        let (r, posts, owed) = db.with_held(&self.name, |held| {
            let owed = OwedScope::open(self);
            let r = f(held);
            (r, std::mem::take(&mut *self.posts.lock()), owed.close())
        })?;
        db.post_events(&self.name, posts);
        self.settle(owed, |puts| self.make_link_puts(db, puts));
        Some(r)
    }

    /// matchValue's `dbPutField`s to a link field, made holding neither the
    /// record nor the core: its status takes the suspended run on.
    fn make_link_puts(&self, db: &AsyncDbHandle, puts: Vec<(UnheldLinkPut, RunId)>) {
        for (put, run) in puts {
            let status = db
                .put_unheld(put)
                .map_or_else(|status| status.get(), |()| 0);
            if let Some(lock) = self.lock.get().and_then(Weak::upgrade) {
                lock.link_put_callback(run, status);
            }
        }
    }

    /// `callback` put into the inbox, of the input what comes before the
    /// inbox is full ([`INBOX_SIZE`]); a gap behind it stands for the rest.
    /// Whether it is owed a landing: a run of the inbox takes what waited as
    /// it began.
    fn keep(&self, callback: DriverCallback) -> bool {
        let inbox = &mut *self.inbox.lock();
        let owed = inbox.waiting.callbacks.is_empty() || inbox.running;
        let waiting = &mut inbox.waiting;
        match callback.kind {
            // with nothing between them, the last reconnect stands for all
            DriverCallbackKind::Connect => {
                waiting.drop_last(DriverCallbackKind::GapEnd);
                waiting.drop_last(callback.kind);
                waiting.push_back(callback);
            }
            DriverCallbackKind::Input if waiting.loses_input() => {
                if let Some(lock) = self.lock.get().and_then(Weak::upgrade) {
                    // the gap before a gap's end tells of this too
                    let told = waiting.drop_last(DriverCallbackKind::GapEnd);
                    if !told && !waiting.in_gap() {
                        waiting.push_back(lock.gap());
                    }
                    waiting.push_back(lock.gap_end(callback));
                }
            }
            _ => waiting.push_back(callback),
        }
        owed
    }

    /// The bus driver's callbacks run, the record lent: those waiting now, as
    /// a driver may have the next one there before this hold ends. Its
    /// [`DriverGate::deliver`] asks for the run after.
    fn run_inbox(&self, lock: &StreamCoreLock<StreamHooks>) {
        let Some(running) = InboxRun::open(&self.inbox) else {
            return;
        };
        let mut left = running.waiting;
        while left > 0 {
            let Some(mut callback) = self.inbox.lock().waiting.pop_front() else {
                return;
            };
            match lock.dispatch_driver(&mut callback) {
                Some(false) => left -= 1,
                unfinished => {
                    callback.called.get_or_insert_with(Instant::now);
                    self.inbox.lock().waiting.push_front(callback);
                    if unfinished.is_none() {
                        return;
                    }
                }
            }
        }
    }

    /// Before a protocol starts, the record lent: what the bus's driver
    /// called back goes to the run before it, and the thread waiting for an
    /// `@init` run the start takes the place of waits no more, which C leaves
    /// in `initDone.wait()` for good.
    fn make_way(&self, lock: &StreamCoreLock<StreamHooks>) {
        self.run_inbox(lock);
        *self.init_done.lock() = None;
    }

    /// Whether the record's cycle that shows how its last run ended is still
    /// to come: no run starts before it, whose end would take its status.
    fn cycle_comes_first(&self, lock: &StreamCoreLock<StreamHooks>) -> bool {
        matches!(lock.lock().hooks.run.get(), Run::Finished { .. })
    }

    /// `startProtocol(mode)` of an I/O Intr or `@init` run, the record lent.
    /// After a cycle that [comes first](Self::cycle_comes_first) it is
    /// [`Self::restart`] that starts it, and what the device sends an I/O Intr
    /// one from here on is its input.
    fn start_in_turn(&self, lock: &StreamCoreLock<StreamHooks>, mode: StartMode) -> bool {
        let core = lock.lock();
        let io_intr = mode == StartMode::StartAsync;
        // the bus takes no input before it is asked
        if !self.cycle_comes_first(lock) || io_intr && !core.bus().bus_supports_async_read() {
            return lock.start_protocol(mode);
        }
        core.await_start(mode);
        core.hooks.turn.set(Turn::Due(mode));
        true
    }

    /// The I/O Intr run of a record with that SCAN, lent. A run that goes on
    /// or is due brings it back at its end ([`Self::restart`]), and
    /// `initHookAfterIocRunning` in an IOC not running.
    fn start_io_intr(
        &self,
        lock: &StreamCoreLock<StreamHooks>,
        scan: ScanType,
        start: &str,
        says: impl FnOnce(&str) -> String,
    ) {
        if scan != ScanType::IoIntr || !self.interrupt_accept() {
            return;
        }
        self.run_inbox(lock);
        let core = lock.lock();
        if core.running() || core.hooks.turn.get() == Turn::Due(StartMode::StartInit) {
            return;
        }
        drop(core);
        debug!(says(&self.name));
        if !self.start_in_turn(lock, StartMode::StartAsync) {
            stream_error(&cmsg!(format!(
                "{}: Can't {start} \"I/O Intr\" protocol\n",
                self.name
            )));
        }
    }

    /// The start that is [due](Turn::Due), once, the record lent.
    fn restart(
        &self,
        lock: &StreamCoreLock<StreamHooks>,
        scan: ScanType,
        says: impl FnOnce(&str) -> String,
    ) {
        let core = lock.lock();
        let Turn::Due(mode) = core.hooks.turn.get() else {
            return;
        };
        core.hooks.turn.set(Turn::None);
        drop(core);
        if mode != StartMode::StartInit {
            self.start_io_intr(lock, scan, "restart", says);
            return;
        }
        let waiting = self.init_done.lock().clone();
        if !self.start_in_turn(lock, mode)
            && let Some(done) = waiting
        {
            *self.init_done.lock() = None;
            self.signal_init_done(done, InitEnd::Refused);
        }
    }

    /// `startProtocol(StartInit)`, the record lent, for a caller that waits
    /// for the run's end once it holds the record no more.
    fn start_init(&self, lock: &StreamCoreLock<StreamHooks>) -> Option<mpsc::Receiver<InitEnd>> {
        self.make_way(lock);
        let (done, wait) = mpsc::channel();
        *self.init_done.lock() = Some(done);
        if self.start_in_turn(lock, StartMode::StartInit) {
            return Some(wait);
        }
        *self.init_done.lock() = None;
        None
    }

    /// [`Self::start_init`] for `iocRun`, with nothing held. It ends a run of
    /// the record's own first; C starts over it and leaves the record active.
    fn init_at_run(&self, lock: &StreamCoreLock<StreamHooks>) -> Option<mpsc::Receiver<InitEnd>> {
        self.held(|_| {
            self.run_inbox(lock);
            let core = lock.lock();
            if core.hooks.run.get() == Run::Active {
                core.finish_protocol(ProtocolResult::Abort);
            }
            drop(core);
            self.start_init(lock)
        })?
    }

    /// [`Self::run_inbox`] on a thread that holds the record and may not let
    /// it go for the link puts. The posts are the caller's to make.
    fn land_inbox(&self, held: &HeldInstance<'_>) {
        let (Some(db), Some(lock)) = (self.db.get(), self.lock.get().and_then(Weak::upgrade))
        else {
            return;
        };
        let owed = OwedScope::open(self);
        self.slot.lend(held, || self.run_inbox(&lock));
        self.settle(owed.close(), |puts| {
            if !puts.is_empty() {
                self.landed_puts.lock().extend(puts);
                db.request_callback(self.band.priority(), &self.inbox_callback);
            }
        });
    }

    /// What the outermost [`OwedScope`] left, `link_puts` given its link
    /// puts.
    fn settle(&self, mut owed: Owed, link_puts: impl FnOnce(Vec<(UnheldLinkPut, RunId)>)) {
        link_puts(std::mem::take(&mut owed.link_puts));
        owed.signal_init_done();
        // C's callback requests processCallback after its `dbPutField`s and
        // posts, which this hold makes once it lets the record go.
        if let Some(request) = owed.process {
            self.issue_process(request.get());
        }
    }

    /// `callbackRequest(&processCallback)`, once no [`Self::with_held`]
    /// holds the record.
    fn request_process(&self) {
        let request =
            NonZeroU64::MIN.saturating_add(self.process_requested.fetch_add(1, Ordering::AcqRel));
        let mut owing = self.owed.lock();
        if owing.depth > 0 {
            owing.owed.process = Some(request);
        } else {
            drop(owing);
            self.issue_process(request.get());
        }
    }

    /// `initDone.signal()`, once no [`Self::with_held`] holds the record:
    /// C's `readData` posted before the finish signalling it, and a put
    /// the wait lets through must not post first.
    fn signal_init_done(&self, done: mpsc::Sender<InitEnd>, end: InitEnd) {
        let mut owing = self.owed.lock();
        if owing.depth > 0 {
            owing.owed.init_done = Some((done, end));
        } else {
            let _ = done.send(end);
        }
    }

    /// Owe `put` to the [`Self::with_held`] holding the record, for `run`
    /// to go on with its status; `false` with none holding it.
    fn owe_link_put(&self, put: UnheldLinkPut, run: RunId) -> bool {
        let mut owing = self.owed.lock();
        if owing.depth > 0 {
            owing.owed.link_puts.push((put, run));
        }
        owing.depth > 0
    }

    fn issue_process(&self, request: u64) {
        let prio = self.band.priority();
        let queued = match (self.db.get(), self.process_callback.get()) {
            (Some(db), Some(cell)) => db.request_callback(prio, cell),
            _ => false,
        };
        if !queued {
            // refused: no run will come for it
            if let Some(lock) = self.lock.get().and_then(Weak::upgrade) {
                let core = lock.lock();
                core.hooks.cycle_over();
                if core.hooks.turn.get() == Turn::Due(StartMode::StartInit) {
                    *self.init_done.lock() = None;
                }
            }
            self.served(request);
        }
    }

    /// The gate: the record, then the core.
    fn enter(&self, lock: &StreamCoreLock<StreamHooks>, run: RunId, entry: Entry<'_>) -> isize {
        let Some(db) = self.db.get() else {
            return lock.dispatch(run, entry);
        };
        self.with_held(db, |held| {
            self.slot.lend(held, || {
                let answer = lock.dispatch(run, entry);
                if let Entry::LinkPut(_) | Entry::BusTimer(_) = entry {
                    self.run_inbox(lock);
                }
                answer
            })
        })
        .unwrap_or(0)
    }

    /// Every process callback requested up to `request` has run.
    fn served(&self, request: u64) {
        let mut served = self.process_served.lock();
        *served = (*served).max(request);
        self.process_signal.notify_all();
    }

    /// Wait until a run of the process callback has finished after every
    /// request made so far.
    fn wait_process_callbacks(&self) {
        let requested = self.process_requested.load(Ordering::Acquire);
        let mut served = self.process_served.lock();
        while *served < requested {
            self.process_signal.wait(&mut served);
        }
    }

    /// Run `f` with the record held and lent, given its SCAN; `None` when
    /// the stream has no database or the record is gone.
    fn held<R>(&self, f: impl FnOnce(ScanType) -> R) -> Option<R> {
        self.with_held(self.db.get()?, |held| {
            let scan = held.with(|_, common| common.scan);
            self.slot.lend(held, || f(scan))
        })
    }

    /// `Stream::process()`, the record lent: with what `convert` the record
    /// goes on, if it does.
    fn process(&self, lock: &StreamCoreLock<StreamHooks>) -> Option<i64> {
        let core = lock.lock();
        let hooks = &core.hooks;
        let name = self.name.as_str();
        debug!(format!("Stream::process({name})\n"));
        let run = hooks.run.get();
        let callback = self.is_callback_pass();
        if run == Run::Active {
            // begun by a pass that took the place of the process callback's
            return Some(hooks.convert.get());
        }
        let (io_intr, proc_field, tpro) = self.slot.with(|_, common| {
            (
                common.scan == ScanType::IoIntr,
                common.proc_field,
                common.tpro,
            )
        })?;
        if callback {
            hooks.cycle_over();
        }
        // C's record clears PACT at the end of this pass. One no process
        // callback made, with SCAN no longer "I/O Intr", takes the place of
        // the callback's: its own run's end is what it shows.
        match run {
            Run::Finished { pact, status } if callback || io_intr || pact => {
                return self.complete(hooks, status);
            }
            // idle under the callback, the pass that took its place is over
            _ if io_intr || callback && run == Run::Idle => {
                return self.complete(hooks, hooks.status.get());
            }
            _ => {}
        }
        debug!(format!("Stream::process({name}) start\n"));
        // before the status is this run's
        self.make_way(lock);
        hooks.status.set(NO_ALARM as i64);
        hooks.convert.set(OK);
        if tpro != 0 {
            let msg = cmsg!(b"start protocol '", &*core.protocolname.borrow(), b"'\n");
            stream_debug_print(Some(name), 0, &msg);
        }
        let init = proc_field == 2;
        hooks.run.set(Run::Starting);
        let started = lock.start_protocol(if init {
            StartMode::StartInit
        } else {
            StartMode::StartNormal
        });
        let run = hooks.run.replace(Run::Idle);
        if !started {
            let status = hooks.status.get();
            debug!(format!(
                "Stream::process({name}): could not start {}protocol, status={} ({status})\n",
                if init { "@init " } else { "" },
                alarm_text(status)
            ));
            self.slot.with(|_, common| {
                let stat = if status != 0 {
                    status as u16
                } else {
                    UDF_ALARM
                };
                rec_gbl_set_sevr(common, stat, AlarmSeverity::Invalid);
                common.proc_field = 0;
            });
            hooks.untold.take();
            core.start_next();
            return None;
        }
        debug!(format!("Stream::process({name}): protocol started\n"));
        if run == Run::FinishedInline {
            // C sets PACT here (StreamEpics.cc:884-885) after a synchronous
            // bus already finished the protocol, and protocolFinishHook
            // (:1036-1041) requested no processCallback as PACT was still
            // 0, so the record stays active for good: this pass completes.
            let convert = self.complete(hooks, hooks.status.get());
            core.start_next();
            return convert;
        }
        hooks.run.set(Run::Active);
        Some(hooks.convert.get())
    }

    /// Whether this [`Self::process`] is the process callback's own.
    fn is_callback_pass(&self) -> bool {
        self.callback_pass
            .lock()
            .take_if(|thread| *thread == std::thread::current().id())
            .is_some()
    }

    /// `Stream::process()`'s completing pass after a run that ended with
    /// `status`, the record lent: as [`Self::process`] answers.
    fn complete(&self, hooks: &StreamHooks, status: i64) -> Option<i64> {
        let name = self.name.as_str();
        self.slot.with(|_, common| common.proc_field = 0);
        let untold = hooks.untold.take();
        if status != NO_ALARM as i64 {
            self.slot.with(|_, common| {
                rec_gbl_set_sevr(common, status as u16, AlarmSeverity::Invalid);
            });
            debug!(format!(
                "Stream::process({name}) error status={} ({status})\n",
                alarm_text(status)
            ));
            return None;
        }
        if let Some(held) = untold {
            self.slot.with(|_, common| {
                if (common.sevr, common.stat) == (AlarmSeverity::NoAlarm, NO_ALARM) {
                    // this cycle's reset sees the alarm end and posts it
                    (common.sevr, common.stat) = held;
                }
            });
        }
        let convert = hooks.convert.get();
        debug!(format!(
            "Stream::process({name}) ready. {}\n",
            convert_text(convert)
        ));
        Some(convert)
    }
}

/// What a [`Shared::with_held`] owes once it lets the record go.
#[derive(Default)]
struct Owed {
    /// The last process callback request's number.
    process: Option<NonZeroU64>,
    /// matchValue's link field puts, each with the run waiting for it.
    link_puts: Vec<(UnheldLinkPut, RunId)>,
    /// An `@init` run finished: its `initDone`, after the posts.
    init_done: Option<(mpsc::Sender<InitEnd>, InitEnd)>,
}

impl Owed {
    fn signal_init_done(&mut self) {
        if let Some((done, end)) = self.init_done.take() {
            let _ = done.send(end);
        }
    }
}

/// [`Shared::owed`]: the record's set keeps holds on other threads out,
/// so the [`OwedScope`]s open are one thread's nested holds.
#[derive(Default)]
struct Owing {
    /// The [`OwedScope`]s open: the outermost's close takes [`Self::owed`].
    depth: u32,
    owed: Owed,
}

/// What a [`Shared::with_held`] comes to owe, opened and closed under its
/// hold.
struct OwedScope<'a> {
    shared: &'a Shared,
    open: bool,
}

impl<'a> OwedScope<'a> {
    fn open(shared: &'a Shared) -> Self {
        shared.owed.lock().depth += 1;
        Self { shared, open: true }
    }

    /// What to do once the hold lets go: nothing when a `with_held` further
    /// out takes it.
    fn close(mut self) -> Owed {
        self.restore().unwrap_or_default()
    }

    fn restore(&mut self) -> Option<Owed> {
        if !std::mem::take(&mut self.open) {
            return None;
        }
        let mut owing = self.shared.owed.lock();
        owing.depth -= 1;
        (owing.depth == 0).then(|| std::mem::take(&mut owing.owed))
    }
}

impl Drop for OwedScope<'_> {
    /// Unwinding out of the hold: the request and `initDone` go out under
    /// it, the posts are dropped, and a link put, which must not be made
    /// there, is not made.
    fn drop(&mut self) {
        let Some(mut owed) = self.restore() else {
            return;
        };
        owed.signal_init_done();
        if let Some(request) = owed.process {
            self.shared.issue_process(request.get());
        }
    }
}

/// Where the protocol a `process` pass starts stands.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Run {
    /// None runs: C's `record->pact` 0.
    Idle,
    /// `process` is in `startProtocol`.
    Starting,
    /// The protocol finished before `startProtocol` returned.
    FinishedInline,
    /// The protocol `process` started is running: C's `record->pact` 1.
    Active,
    /// That one, `pact`, or an I/O Intr run has ended with `status`: the
    /// record's cycle that shows it is requested.
    Finished { pact: bool, status: i64 },
    /// An I/O Intr run was aborted: a cycle of the record is requested, which
    /// no start waits for.
    Aborted,
}

/// Where the core's run stands for the one after it.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Turn {
    /// No run to follow: none yet, or the last was aborted.
    None,
    Running,
    /// The run to start after the record's cycle: an I/O Intr record's next,
    /// once one has ended by itself, or an `@init` run.
    Due(StartMode),
}

/// `epicsAlarmConditionStrings[status]`, or "ERROR" outside it.
fn alarm_text(status: i64) -> &'static str {
    match u16::try_from(status).map(alarm_condition_string) {
        Ok(text) if !text.is_empty() => text,
        _ => "ERROR",
    }
}

/// Whether the record converts the value it was given. C prints "convert"
/// for DO_NOT_CONVERT and "don't convert" for the rest (StreamEpics.cc
/// `initRecord` and `process`), the wrong way round.
fn convert_text(convert: i64) -> &'static str {
    if convert == DO_NOT_CONVERT {
        "don't convert"
    } else {
        "convert"
    }
}

/// C's `recordProcessCallback`, the body of the stream's `processCallback`.
struct RecordProcess(Weak<Shared>);

impl CallbackBody for RecordProcess {
    fn run(&self) {
        let Some(shared) = self.0.upgrade() else {
            return;
        };
        struct Served<'a>(&'a Shared, u64);
        impl Drop for Served<'_> {
            fn drop(&mut self) {
                self.0.served(self.1);
            }
        }
        let _turn = shared.process_turn.lock();
        let request = shared.process_requested.load(Ordering::Acquire);
        let _served = Served(&shared, request);
        let Some(lock) = shared.lock.get().and_then(Weak::upgrade) else {
            return;
        };
        if lock.lock().hooks.cycle_due() {
            shared.process_record(&lock);
        }
        // restart protocol for next turn
        shared.held(|scan| {
            if shared.process_requested.load(Ordering::Acquire) != request {
                // the later request's run goes on from here
                return;
            }
            // a simulated record's cycle asks no device
            lock.lock().hooks.cycle_over();
            shared.restart(&lock, scan, |name| {
                format!("recordProcessCallback({name}) restart async protocol\n")
            });
            lock.lock().start_next();
        });
    }
}

impl Shared {
    /// `recordProcessCallback` up to the restart of the I/O Intr run.
    fn process_record(self: &Arc<Self>, lock: &Arc<StreamCoreLock<StreamHooks>>) {
        struct Pass<'a>(&'a Mutex<Option<ThreadId>>);
        impl Drop for Pass<'_> {
            fn drop(&mut self) {
                *self.0.lock() = None;
            }
        }
        let name = self.name.as_str();
        // process record
        // This will call streamReadWrite.
        debug!(format!("recordProcessCallback({name}) processing record\n"));
        *self.callback_pass.lock() = Some(std::thread::current().id());
        let _pass = Pass(&self.callback_pass);
        let output = self.record_type.get().is_some_and(|t| t.is_output());
        let pending = {
            let core = lock.lock();
            match core.hooks.run.get() {
                Run::Finished { pact: true, .. } => self.device_done.lock().take(),
                // that of a pass begun meanwhile is its own run's
                _ => None,
            }
        };
        if let (true, Some(done)) = (output, pending) {
            // An output's pass ends with the device's completion, which runs
            // no device code: the record type's I/O entry runs here. With no
            // pass pending (I/O Intr) the record processes, as C's
            // rset->process does for every record.
            let stream = Stream {
                lock: lock.clone(),
                shared: self.clone(),
            };
            if let (Some(db), Some(record_type)) = (self.db.get(), self.record_type.get()) {
                self.with_held(db, |held| record_type.read_write(&stream, held));
            }
            // C's rset->process completes the write before the "done" line.
            done.complete_now();
        } else if let Some(reprocess) = self.reprocess.get() {
            reprocess.process_now();
        }
        debug!(format!(
            "recordProcessCallback({name}) processing record done\n"
        ));
    }
}

/// The hold that runs [`Shared::inbox`] when no other comes, and makes the
/// link puts another's left.
struct InboxCallback(Weak<Shared>);

impl CallbackBody for InboxCallback {
    fn run(&self) {
        let Some(shared) = self.0.upgrade() else {
            return;
        };
        let (Some(db), Some(lock)) = (shared.db.get(), shared.lock.get().and_then(Weak::upgrade))
        else {
            return;
        };
        shared.with_held(db, |held| {
            shared.slot.lend(held, || shared.run_inbox(&lock));
        });
        let puts = std::mem::take(&mut *shared.landed_puts.lock());
        shared.make_link_puts(db, puts);
    }
}

/// `expire(currentTime)` (StreamEpics.cc:950-954): the timer's expiry,
/// unless a start came after the fire.
struct TimerExpiry {
    shared: Weak<Shared>,
    /// The run that started the timer, held over the start and over the taking
    /// of an expiry.
    run: Mutex<Option<RunId>>,
}

impl CallbackBody for TimerExpiry {
    fn run(&self) {
        let Some(shared) = self.shared.upgrade() else {
            return;
        };
        let due = {
            let run = self.run.lock();
            run.filter(|_| shared.timer.take_due_unless_restarted())
        };
        if let Some(run) = due
            && let Some(lock) = shared.lock.get().and_then(Weak::upgrade)
        {
            lock.timer_callback(run);
        }
    }
}

/// `executeCommand()` (StreamEpics.cc:1509-1513): the `exec` line, run by
/// the shell holding neither the record nor the core.
struct CommandCallback {
    shared: Weak<Shared>,
    /// The line, and the run its end belongs to.
    command: Mutex<Option<(RunId, Vec<u8>)>>,
}

impl CallbackBody for CommandCallback {
    fn run(&self) {
        let Some((run, line)) = self.command.lock().take() else {
            return;
        };
        let Some(shared) = self.shared.upgrade() else {
            return;
        };
        let exec = Arc::new(Exec {
            shared,
            run,
            done: AtomicBool::new(false),
        });
        EXEC.set(Some(exec.clone()));
        let done = (exec.shared.db.get()).is_some_and(|db| db.iocsh_cmd(line));
        exec.done.store(done, Ordering::Release);
        EXEC.set(None);
    }
}

/// An `exec` whose command runs, or whose record's own reload that the
/// command asked for: as in C, where the command makes the reload itself,
/// `run` goes on after both, and not at all if the reload stopped it.
struct Exec {
    shared: Arc<Shared>,
    run: RunId,
    done: AtomicBool,
}

thread_local! {
    /// The one whose command this thread runs.
    static EXEC: RefCell<Option<Arc<Exec>>> = const { RefCell::new(None) };
}

impl Drop for Exec {
    fn drop(&mut self) {
        if let Some(lock) = self.shared.lock.get().and_then(Weak::upgrade) {
            lock.exec_callback(
                self.run,
                if *self.done.get_mut() {
                    StreamIoStatus::StreamIoSuccess
                } else {
                    StreamIoStatus::StreamIoFault
                },
            );
        }
    }
}

/// Who asks for a reload.
enum Asker {
    /// The shell, or a sub record.
    Other,
    /// The `exec` of a record that is not reloaded, or of an `@init` run,
    /// which ends first.
    Exec,
    /// The `exec` of a record that is.
    Own(Arc<Exec>),
}

impl Asker {
    /// On the thread that asks for the records `asked` matches.
    fn here(asked: impl Fn(&str) -> bool) -> Self {
        EXEC.with_borrow(|exec| {
            let Some(exec) = exec else {
                return Self::Other;
            };
            let init = (exec.shared.lock.get().and_then(Weak::upgrade))
                .is_none_or(|lock| lock.lock().flags.get() & INIT_RUN != 0);
            if init || !asked(&exec.shared.name) {
                Self::Exec
            } else {
                Self::Own(exec.clone())
            }
        })
    }

    /// The run of `shared` that asks.
    fn run(&self, shared: &Arc<Shared>) -> Option<RunId> {
        match self {
            Self::Own(exec) if Arc::ptr_eq(&exec.shared, shared) => Some(exec.run),
            _ => None,
        }
    }
}

/// `Stream`'s members, C's beside StreamCore's: the core's hooks.
pub struct StreamHooks {
    shared: Arc<Shared>,
    link: RefCell<String>,
    read_data: Cell<Option<StreamIoFunction>>,
    write_data: Cell<Option<StreamIoFunction>>,
    /// The alarm status of the last run, or [`ERROR`] before the record
    /// was initialized.
    status: Cell<i64>,
    convert: Cell<i64>,
    current_value_length: Cell<isize>,
    /// `ioscanpvt`: set once the record has been initialized.
    initialized: Cell<bool>,
    /// The protocol a `process` pass started: C's `record->pact` as
    /// `process` sets it.
    run: Cell<Run>,
    turn: Cell<Turn>,
    /// The run has put a value into the record.
    took_value: Cell<bool>,
    /// The SEVR and STAT an `@init` has cleared and clients still hold.
    untold: Cell<Option<(AlarmSeverity, u16)>>,
}

impl StreamHooks {
    /// An `@init` has given the record a value, so it is not UDF/INVALID, as
    /// records start. Clients are told by the record's next cycle, which has
    /// converted the value and looked at its limits.
    fn init_clears_alarm(&self) {
        self.with_record(|_, common| {
            let held = (common.sevr, common.stat);
            if self.shared.interrupt_accept() && held != (AlarmSeverity::NoAlarm, NO_ALARM) {
                self.untold.set(Some(held));
            }
            (common.sevr, common.stat) = (AlarmSeverity::NoAlarm, NO_ALARM);
        });
    }

    /// Whether a cycle of the record is requested and still to come.
    fn cycle_due(&self) -> bool {
        matches!(self.run.get(), Run::Finished { .. } | Run::Aborted)
    }

    /// That cycle has been, or will not be.
    fn cycle_over(&self) {
        if self.cycle_due() {
            self.run.set(Run::Idle);
        }
    }

    /// The cycle that is due shows it.
    fn reload_failed(&self) {
        if let Run::Finished { pact, status } = self.run.get()
            && status == NO_ALARM as i64
        {
            let status = UDF_ALARM as i64;
            self.run.set(Run::Finished { pact, status });
        }
    }

    fn with_record<R>(&self, f: impl FnOnce(&mut dyn Record, &mut CommonFields) -> R) -> Option<R> {
        self.shared.slot.with(f)
    }

    /// Whether a put of `text` finds a state, a choice or a number in it.
    fn takes_text(&self, addr: &DbAddr, text: PvString) -> bool {
        let takes = |record: &mut dyn Record, _: &mut CommonFields| {
            let field = addr.field.as_str();
            record.get_field(field).is_none_or(|held| {
                let value = EpicsValue::String(text);
                coerce_put_value(record, field, held.db_field_type(), value).is_ok()
            })
        };
        if addr.record.as_bytes() == self.shared.name.as_bytes() {
            self.with_record(takes)
        } else {
            self.shared
                .db
                .get()
                .and_then(|db| db.with_instance(addr.record.as_bytes(), takes))
        }
        .unwrap_or(true)
    }

    /// `Stream::formatValue`'s `%([record.]field)` half: the value from that
    /// field of this or another record.
    fn format_field(&self, core: &StreamCore<Self>, format: &StreamFormat, addr: &DbAddr) -> bool {
        let Some(db) = self.shared.db.get() else {
            return false;
        };
        let own = addr.record.as_bytes() == self.shared.name.as_bytes();
        let record = addr.record.to_str_lossy();
        let field = addr.field.as_str();

        // Handle time stamps special. %T converter takes double.
        if field == "TIME" {
            if format.type_ != DOUBLE_FORMAT {
                stream_error(&cmsg!(
                    core.name(),
                    b": can only read double values from TIME field\n"
                ));
                return false;
            }
            let time = if own {
                // if getting time from own record, update timestamp first
                self.shared.slot.held(|held| {
                    let time = held.time_stamp();
                    held.with(|_, common| common.time = time);
                    time
                })
            } else {
                db.with_instance(addr.record.as_bytes(), |_, common| common.time)
            };
            let Some(time) = time else {
                return false;
            };
            // the EPICS epoch (1990) is C's, the unix one (1970) is WallTime's
            let time = time.unix_secs() as f64 + time.subsec_nanos() as f64 * 1e-9;
            debug!(format!(
                "Stream::formatValue({}): read {:.6} from TIME field\n",
                core.name(),
                CFloat(time)
            ));
            return core.print_value_double(format, time);
        }

        // C reaches this in its print loop, after a dbGet whose type it reads
        // past the end of dbfMapping
        if format.type_ == PSEUDO_FORMAT {
            stream_error(&cmsg!(
                core.name(),
                b": %(FIELD) syntax not allowed with pseudo formats\n"
            ));
            return false;
        }

        // print (U)CHAR arrays as string
        let char_string = format.type_ == STRING_FORMAT
            && matches!(addr.field_type, DbfCode::Char | DbfCode::UChar);
        let dbr = match format.type_ {
            _ if char_string => DbFieldType::Char,
            UNSIGNED_FORMAT => DbFieldType::ULong,
            SIGNED_FORMAT => DbFieldType::Long,
            ENUM_FORMAT => DbFieldType::Enum,
            DOUBLE_FORMAT => DbFieldType::Double,
            _ => DbFieldType::String,
        };
        let name = [addr.record.as_bytes(), b".", addr.field_part().as_bytes()].concat();
        let nelem = addr.no_elements as usize;
        // The frame for another record's field too: it is how a dbGet that
        // waits for that record serves the reads owed to this one.
        let mut addr = db.db_get_addr(&name);
        let value = (self.shared.slot)
            .with_own(|rec, own| addr.get(dbr, nelem, Some(own.of(&*rec))))
            .unwrap_or_else(|| addr.get(dbr, nelem, None));
        let Some(value) = value else {
            stream_error(&cmsg!(format!(
                "{}: dbGet({record}.{field}, {}) failed\n",
                core.name(),
                Dbf::of(format.type_).name()
            )));
            return false;
        };
        debug!(format!(
            "Stream::formatValue({}): got {} elements\n",
            core.name(),
            value.count()
        ));

        // terminate CHAR array as string
        if char_string {
            let bytes = match &value {
                EpicsValue::CharArray(a) | EpicsValue::UCharArray(a) => a.to_vec(),
                EpicsValue::Char(b) | EpicsValue::UChar(b) => vec![*b],
                _ => Vec::new(),
            };
            let end = bytes.len().min(nelem.saturating_sub(1));
            return core.print_value_string(format, &bytes[..end]);
        }
        match &value {
            EpicsValue::ULong(v) => core.print_value_long(format, *v as i64),
            EpicsValue::ULongArray(a) => a.iter().all(|&v| core.print_value_long(format, v as i64)),
            EpicsValue::Long(v) => core.print_value_long(format, *v as i64),
            EpicsValue::LongArray(a) => a.iter().all(|&v| core.print_value_long(format, v as i64)),
            EpicsValue::Enum(v) => core.print_value_long(format, *v as i64),
            EpicsValue::EnumArray(a) => a.iter().all(|&v| core.print_value_long(format, v as i64)),
            EpicsValue::Double(v) => core.print_value_double(format, *v),
            EpicsValue::DoubleArray(a) => a.iter().all(|&v| core.print_value_double(format, v)),
            EpicsValue::String(v) => core.print_value_string(format, v.as_bytes()),
            EpicsValue::StringArray(a) => a
                .iter()
                .all(|v| core.print_value_string(format, v.as_bytes())),
            _ => false,
        }
    }

    /// `Stream::matchValue`'s `%([record.]field)` half: up to NELM values
    /// scanned and put to that field, with `dbPut` into this record or
    /// during `@init` and `dbPutField` into another record. It consumes
    /// the input itself.
    fn match_field(
        &self,
        core: &StreamCore<Self>,
        format: &StreamFormat,
        addr: &DbAddr,
    ) -> ValueMatch<PutShown> {
        let Some(db) = self.shared.db.get() else {
            return ValueMatch::Failed;
        };
        let name = core.name();
        let own = addr.record.as_bytes() == self.shared.name.as_bytes();
        let record = addr.record.to_str_lossy();
        let field = addr.field.as_str();
        let nelem = addr.no_elements as usize;
        let char_array = matches!(addr.field_type, DbfCode::Char | DbfCode::UChar);
        let init_run = !db.interrupt_accept();

        let mut longs = Vec::new();
        let mut doubles = Vec::new();
        let mut strings = Vec::new();
        let mut chars = Vec::new();
        let (mut lval, mut dval) = (0i64, 0f64);
        let mut nord = 0;
        let mut consumed = 0;
        while nord < nelem {
            consumed = match format.type_ {
                UNSIGNED_FORMAT | SIGNED_FORMAT | ENUM_FORMAT => {
                    let consumed = core.scan_value_long(format, &mut lval);
                    if consumed >= 0 {
                        longs.push(lval);
                    }
                    debug!(format!(
                        "Stream::matchValue({name}): {record}.{field}[{nord}] = {lval}\n"
                    ));
                    consumed
                }
                DOUBLE_FORMAT => {
                    let consumed = core.scan_value_double(format, &mut dval);
                    if consumed >= 0 {
                        doubles.push(dval);
                    }
                    debug!(format!(
                        "Stream::matchValue({name}): {record}.{field}[{nord}] = {}\n",
                        alt_g(dval)
                    ));
                    consumed
                }
                STRING_FORMAT if char_array => {
                    // string to char array
                    chars = vec![0; nelem];
                    let mut size = nelem;
                    let consumed = core.scan_value_string(format, &mut chars, &mut size);
                    chars.truncate(size);
                    consumed
                }
                STRING_FORMAT => {
                    let mut buffer = [0; MAX_STRING_SIZE];
                    let mut size = MAX_STRING_SIZE;
                    let consumed = core.scan_value_string(format, &mut buffer, &mut size);
                    let end = buffer.iter().position(|&b| b == 0).unwrap_or(size);
                    if consumed >= 0 {
                        strings.push(PvString::from(&buffer[..end]));
                    }
                    consumed
                }
                _ => {
                    stream_error(&cmsg!(format!(
                        "INTERNAL ERROR: Stream::matchValue {name}: Illegal format type\n"
                    )));
                    return ValueMatch::Failed;
                }
            };
            // C's `nord = nelem` for a char array (StreamEpics.cc:1344) comes
            // before this test, so a failed scan never reaches the `if
            // (!nord)` scan error, writes the buffer and matches: a C
            // defect, not copied
            if consumed < 0 {
                break;
            }
            core.consumed_input
                .set(core.consumed_input.get() + consumed as usize);
            nord = if format.type_ == STRING_FORMAT && char_array {
                // this shortcuts the loop
                nelem
            } else {
                nord + 1
            };
        }
        if nord == 0 {
            // scan error: set other record to alarm status
            if !own {
                db.with_instance(addr.record.as_bytes(), |_, common| {
                    rec_gbl_set_sevr(common, CALC_ALARM, AlarmSeverity::Invalid);
                });
                if !init_run {
                    // process other record to send alarm monitor
                    self.shared
                        .slot
                        .held(|held| held.db_process(addr.record.as_bytes()));
                }
            }
            return ValueMatch::Failed;
        }
        if field == "TIME" {
            if format.type_ != DOUBLE_FORMAT {
                stream_error(&cmsg!(
                    name,
                    b": can only write double values to TIME field\n"
                ));
                return ValueMatch::Failed;
            }
            let time = record_time(dval);
            debug!(format!(
                "Stream::matchValue({name}): writing {}.{} to {record}.TIME field\n",
                time.unix_secs() - EPICS_EPOCH_UNIX_SECS,
                time.subsec_nanos()
            ));
            let set = |_: &mut dyn Record, common: &mut CommonFields| {
                common.time = time;
                common.set_tse(EPICS_TIME_EVENT_DEVICE_TIME);
            };
            let written = if own {
                self.with_record(set)
            } else {
                db.with_instance(addr.record.as_bytes(), set)
            };
            return match written {
                Some(()) => ValueMatch::Matched,
                None => ValueMatch::Failed,
            };
        }
        // the failed line's "%.*s": the buffer to the last scan's count
        let string = match format.type_ {
            STRING_FORMAT if char_array => {
                // write strings to [U]CHAR arrays
                nord = chars.len();
                shown_at(&chars, consumed).to_vec()
            }
            STRING_FORMAT => shown_at(strings[0].as_bytes(), consumed).to_vec(),
            _ => Vec::new(),
        };
        // The debug line prints the field buffer itself, `nelem` slots of
        // the put's DBF type: `fieldBuffer.expand()` (StreamEpics.cc:1445).
        let shown = {
            let (slots, width): (Vec<u8>, usize) = match format.type_ {
                STRING_FORMAT if char_array => (chars.clone(), 1),
                UNSIGNED_FORMAT => (
                    longs
                        .iter()
                        .flat_map(|&v| (v as u32).to_ne_bytes())
                        .collect(),
                    4,
                ),
                SIGNED_FORMAT => (
                    longs
                        .iter()
                        .flat_map(|&v| (v as i32).to_ne_bytes())
                        .collect(),
                    4,
                ),
                ENUM_FORMAT => (
                    longs
                        .iter()
                        .flat_map(|&v| (v as u16).to_ne_bytes())
                        .collect(),
                    2,
                ),
                DOUBLE_FORMAT => (doubles.iter().flat_map(|v| v.to_ne_bytes()).collect(), 8),
                _ => (
                    strings
                        .iter()
                        .flat_map(|s| {
                            let mut slot = [0; MAX_STRING_SIZE];
                            let text = s.as_bytes();
                            let n = text.len().min(MAX_STRING_SIZE);
                            slot[..n].copy_from_slice(&text[..n]);
                            slot
                        })
                        .collect(),
                    MAX_STRING_SIZE,
                ),
            };
            let mut field_buffer = StreamBuffer::new();
            field_buffer.append(&slots);
            field_buffer.append_repeat(0, (nelem * width).saturating_sub(slots.len()) as isize);
            String::from_utf8_lossy(field_buffer.expand().bytes()).into_owned()
        };
        let value = match format.type_ {
            STRING_FORMAT if char_array => EpicsValue::CharArray(chars.into()),
            // nord elements: one is the field's scalar, more an array
            UNSIGNED_FORMAT => match longs[..] {
                [v] => EpicsValue::ULong(v as u32),
                _ => EpicsValue::ULongArray(
                    longs.iter().map(|&v| v as u32).collect::<Vec<_>>().into(),
                ),
            },
            SIGNED_FORMAT => match longs[..] {
                [v] => EpicsValue::Long(v as i32),
                _ => EpicsValue::LongArray(
                    longs.iter().map(|&v| v as i32).collect::<Vec<_>>().into(),
                ),
            },
            ENUM_FORMAT => match longs[..] {
                [v] => EpicsValue::Enum(v as u16),
                _ => EpicsValue::EnumArray(
                    longs.iter().map(|&v| v as u16).collect::<Vec<_>>().into(),
                ),
            },
            DOUBLE_FORMAT => match doubles[..] {
                [v] => EpicsValue::Double(v),
                _ => EpicsValue::DoubleArray(doubles.into()),
            },
            _ => match strings.len() {
                1 => EpicsValue::String(strings.pop().unwrap()),
                _ => EpicsValue::StringArray(strings.into()),
            },
        };
        let dbf = if format.type_ == STRING_FORMAT && char_array {
            Dbf::Char
        } else {
            Dbf::of(format.type_)
        };
        let put = PutShown {
            putfunc: if own || init_run {
                "dbPut"
            } else {
                "dbPutField"
            },
            record: addr.record.clone(),
            field: field.to_owned(),
            dbf,
            shown,
            lval,
            dval,
            string,
            nord,
        };
        let status = if own || init_run {
            // write into own record, thus don't process it
            // in @init we must not process other record
            let status = self.shared.slot.held(|held| held.db_put(addr, value));
            if init_run && !own {
                // clean error status of other record in @init
                db.with_instance(addr.record.as_bytes(), |_, common| {
                    common.udf = 0;
                    common.sevr = AlarmSeverity::NoAlarm;
                    common.stat = NO_ALARM;
                });
            }
            status
        } else {
            // write into other record, thus process it
            match self.shared.slot.held(|held| held.db_put_field(addr, value)) {
                Some(FieldPut::Done(status)) => Some(status),
                // the hold makes it once it lets go, the run suspended here
                Some(FieldPut::Unheld(link_put)) => {
                    if self.shared.owe_link_put(link_put, core.run_id()) {
                        return ValueMatch::Put(put);
                    }
                    None
                }
                None => None,
            }
        };
        let status = match status {
            Some(Ok(())) => 0,
            Some(Err(status)) => status.get(),
            // no hold lent to put through
            None => -1,
        };
        if self.put_done(core, &put, status) {
            ValueMatch::Matched
        } else {
            ValueMatch::Failed
        }
    }

    /// matchValue after its put of `status`: whether the value matched.
    fn put_done(&self, core: &StreamCore<Self>, put: &PutShown, status: i32) -> bool {
        let name = core.name();
        debug!(format!(
            "Stream::matchValue({name}): {}({}.{}, {}, {}) status=0x{:x}\n",
            put.putfunc,
            put.record.to_str_lossy(),
            put.field,
            put.dbf.name(),
            put.shown,
            status as u32
        ));
        if status != 0 {
            core.flags.set(core.flags.get() & !SCAN_TRIED);
            stream_error(&put.failed(name));
            return false;
        }
        true
    }
}

/// matchValue's put, as its debug and failed lines show it
/// (StreamEpics.cc:1440-1475).
pub struct PutShown {
    putfunc: &'static str,
    record: RecordName,
    field: String,
    dbf: Dbf,
    /// The value, as the debug line has it.
    shown: String,
    lval: i64,
    dval: f64,
    /// The scan buffer, as [`shown_at`] the last scan's `consumed`.
    string: Vec<u8>,
    nord: usize,
}

impl PutShown {
    /// `"%s: %s(%s.%s, %s, <value>, %zu) failed\n"`, the value as `%li`,
    /// `%#g` or `"%.*s"`.
    fn failed(&self, name: &str) -> Vec<u8> {
        let head = format!(
            "{name}: {}({}.{}, {}, ",
            self.putfunc,
            self.record.to_str_lossy(),
            self.field,
            self.dbf.name()
        );
        let tail = format!(", {}) failed\n", self.nord);
        match self.dbf {
            Dbf::Ulong | Dbf::Long | Dbf::Enum => cmsg!(head, self.lval.to_string(), tail),
            Dbf::Double => cmsg!(head, alt_g(self.dval), tail),
            Dbf::String | Dbf::Char => cmsg!(head, b"\"", self.string, b"\"", tail),
        }
    }
}

/// The TIME of `unix` seconds as C's `epicsTimeStamp` holds it: seconds since
/// 1990 wrapped into 32 bits, and microseconds, today's precision of a
/// double. NaN and the infinities are 1990.
fn record_time(unix: f64) -> WallTime {
    let past = unix - EPICS_EPOCH_UNIX_SECS as f64;
    let secs = past.rem_euclid(2f64.powi(32)).floor() as u32;
    let micros = (((past - past.floor()) * 1e6) as u32).min(999_999);
    WallTime::from_unix(EPICS_EPOCH_UNIX_SECS + u64::from(secs), micros * 1000)
}

/// C's `"%.*s"` of `buffer` at the precision `consumed`: to its first NUL,
/// and past no more than `consumed` bytes unless that is negative.
fn shown_at(buffer: &[u8], consumed: isize) -> &[u8] {
    let end = buffer.iter().position(|&b| b == 0).unwrap_or(buffer.len());
    &buffer[..usize::try_from(consumed).map_or(end, |c| end.min(c))]
}

impl StreamCoreHooks for StreamHooks {
    type FieldAddress = DbAddr;
    type LinkPut = PutShown;

    fn input_hook(&self, core: &StreamCore<Self>, input: &[u8]) {
        if self.with_record(|_, c| c.tpro).unwrap_or(0) > 1 {
            let msg = cmsg!(
                b"received \"",
                StreamBuffer::from_bytes(input).expand(),
                b"\"\n"
            );
            stream_debug_print(Some(core.name()), 0, &msg);
        }
    }

    fn protocol_start_hook(&self, _: &StreamCore<Self>) {
        self.took_value.set(false);
        self.turn.set(Turn::Running);
    }

    fn protocol_finish_hook(&self, core: &StreamCore<Self>, result: ProtocolResult) {
        debug!(format!(
            "Stream::protocolFinishHook({}, {})\n",
            core.name(),
            result.to_str()
        ));
        let ended = result != ProtocolResult::Abort;
        let turn = self.turn.replace(if ended {
            Turn::Due(StartMode::StartAsync)
        } else {
            Turn::None
        });
        let flags = core.flags.get();
        // one still due ends as one that runs
        let init = match turn {
            Turn::Running => flags & (INIT_RUN | ABORTED) == INIT_RUN,
            due => due == Turn::Due(StartMode::StartInit),
        };
        if !ended && !init && turn != Turn::Running {
            // An abort after the run's end, which has asked for the
            // record's cycle: C asks again and sends the output twice.
            return;
        }
        let run = self.run.get();
        let pact = matches!(run, Run::Active | Run::Finished { pact: true, .. });
        let (io_intr, proc_field, tpro) = self
            .with_record(|_, c| (c.scan == ScanType::IoIntr, c.proc_field, c.tpro))
            .unwrap_or((false, 0, 0));
        if tpro != 0 {
            let msg = cmsg!(
                result.to_str(),
                b". out=\"",
                core.output_line.borrow().expand(),
                b"\", in=\"",
                core.input_line.borrow().expand(),
                b"\"\n"
            );
            stream_debug_print(Some(core.name()), 0, &msg);
        }
        let status = match result {
            ProtocolResult::Success => {
                if flags & VALUE_RECEIVED != 0 {
                    self.with_record(|_, common| common.udf = 0);
                }
                if flags & INIT_RUN != 0 && self.took_value.get() {
                    self.init_clears_alarm();
                }
                NO_ALARM
            }
            ProtocolResult::LockTimeout | ProtocolResult::ReplyTimeout => TIMEOUT_ALARM,
            ProtocolResult::WriteTimeout => WRITE_ALARM,
            ProtocolResult::ReadTimeout => READ_ALARM,
            ProtocolResult::ScanError | ProtocolResult::FormatError => CALC_ALARM,
            ProtocolResult::Offline => COMM_ALARM,
            ProtocolResult::Abort | ProtocolResult::Fault => {
                if pact || io_intr {
                    stream_error(&cmsg!(core.name(), b": Protocol aborted\n"));
                }
                UDF_ALARM
            }
        };
        self.status.set(status as i64);
        let next_run = ended && io_intr && self.shared.interrupt_accept();
        if next_run {
            // re-enable early input
            core.set_flags(ACCEPT_INPUT);
        }
        let terminating = TERMINATING.load(Ordering::Acquire);
        if init {
            let waited = self.shared.init_done.lock().take();
            // C tests `record->proc` alone, which a put to a disabled record
            // leaves at 2 whatever run this is
            let shown = waited.is_none() && core.reinit_failed(result);
            if !shown && (waited.is_some() || core.reinit_runs() || proc_field != 2) {
                debug!(format!(
                    "Stream::protocolFinishHook {}: signalling init done\n",
                    core.name()
                ));
                if let Some(done) = waited {
                    let (status, convert) = (self.status.get(), self.convert.get());
                    self.shared
                        .signal_init_done(done, InitEnd::Ended { status, convert });
                } else if core.process_waits() {
                    // as `Stream::process` set it
                    self.convert.set(OK);
                } else if next_run && !terminating {
                    self.shared.request_process();
                }
                return;
            }
        }
        if run == Run::Starting {
            // process completes the record when startProtocol returns
            self.run.set(Run::FinishedInline);
        } else if (pact || io_intr) && !terminating {
            // process record in callback thread to break possible recursion
            if ended || pact {
                let status = self.status.get();
                self.run.set(Run::Finished { pact, status });
            } else if run == Run::Idle {
                self.run.set(Run::Aborted);
            }
            self.shared.request_process();
        }
    }

    fn start_timer(&self, core: &StreamCore<Self>, timeout_ms: u64) {
        debug!(format!(
            "Stream::startTimer(stream={}, timeout={timeout_ms}) = {:.6} seconds\n",
            core.name(),
            CFloat(timeout_ms as f64 * 0.001)
        ));
        // A stream no `iocBuild` ran for arms bands still in `cbInit`, or
        // the expiry would be refused.
        background_arm();
        let mut run = self.shared.timer.body().run.lock();
        *run = Some(core.run_id());
        start_cell_background(
            self.shared.band.priority(),
            Duration::from_millis(timeout_ms),
            &self.shared.timer,
        );
    }

    fn format_value(
        &self,
        core: &StreamCore<Self>,
        format: &StreamFormat,
        fieldaddress: Option<&DbAddr>,
    ) -> bool {
        // C's line has no closing parenthesis
        debug!(format!(
            "Stream::formatValue({}, format=%{}, fieldaddr={}\n",
            core.name(),
            format.conv as char,
            c_ptr(fieldaddress.map(|a| std::ptr::from_ref(a).cast()))
        ));
        if let Some(address) = fieldaddress {
            // Format like "%([record.]field)..." has requested to get value
            // from field of this or other record.
            return self.format_field(core, format, address);
        }
        let fmt = Format {
            type_: Dbf::of(format.type_),
            priv_: format,
        };
        debug!(format!(
            "Stream::formatValue({}) format=%{} type={}\n",
            core.name(),
            format.conv as char,
            fmt.type_.name()
        ));
        let Some(write_data) = self.write_data.get() else {
            stream_error(&cmsg!(core.name(), b": No writeData() function provided\n"));
            return false;
        };
        let io = StreamIo { core };
        let status = self
            .with_record(|record, common| write_data(&io, record, common, &fmt))
            .unwrap_or(ERROR);
        if status == ERROR {
            debug!(format!(
                "Stream::formatValue({}): writeData failed\n",
                core.name()
            ));
            return false;
        }
        true
    }

    fn match_value(
        &self,
        core: &StreamCore<Self>,
        format: &StreamFormat,
        fieldaddress: Option<&DbAddr>,
    ) -> ValueMatch<PutShown> {
        if let Some(address) = fieldaddress {
            // Format like "%([record.]field)..." has requested to put value
            // to field of this or other record.
            return self.match_field(core, format, address);
        }
        let fmt = Format {
            type_: Dbf::of(format.type_),
            priv_: format,
        };
        // no fieldaddress (the "normal" case)
        let Some(read_data) = self.read_data.get() else {
            stream_error(&cmsg!(core.name(), b": No readData() function provided\n"));
            return ValueMatch::Failed;
        };
        self.current_value_length.set(0);
        let io = StreamIo { core };
        // this will call scan()
        let convert = self
            .with_record(|record, common| read_data(&io, record, common, &fmt))
            .unwrap_or(ERROR);
        self.convert.set(convert);
        if convert == ERROR {
            debug!(format!(
                "Stream::matchValue({}): readData failed\n",
                core.name()
            ));
            if self.current_value_length.get() > 0 {
                let line = core.input_line.borrow();
                let consumed = core.consumed_input.get();
                stream_error(&cmsg!(
                    core.name(),
                    b": Record does not accept input \"",
                    line.expand_range(consumed as isize, 19),
                    if line.length() - consumed > 20 {
                        "..."
                    } else {
                        ""
                    },
                    b"\"\n"
                ));
                core.flags.set(core.flags.get() & !SCAN_TRIED);
            }
            return ValueMatch::Failed;
        }
        core.flags.set(core.flags.get() | VALUE_RECEIVED);
        self.took_value.set(true);
        core.consumed_input
            .set(core.consumed_input.get() + self.current_value_length.get() as usize);
        debug!(format!(
            "Stream::matchValue({}): success, {} bytes consumed\n",
            core.name(),
            self.current_value_length.get()
        ));
        ValueMatch::Matched
    }

    fn takes_value(
        &self,
        core: &StreamCore<Self>,
        format: &StreamFormat,
        fieldaddress: Option<&DbAddr>,
    ) -> bool {
        if let Some(addr) = fieldaddress {
            let elements = addr.no_elements as usize;
            let chars = matches!(addr.field_type, DbfCode::Char | DbfCode::UChar);
            if elements == 1 && !chars && format.type_ == STRING_FORMAT {
                let mut text = [0; MAX_STRING_SIZE];
                let mut size = MAX_STRING_SIZE;
                let consumed = core.scan_value_string(format, &mut text, &mut size);
                let Ok(consumed) = usize::try_from(consumed) else {
                    return false;
                };
                core.consumed_input
                    .set(core.consumed_input.get() + consumed);
                let end = text.iter().position(|&b| b == 0).unwrap_or(size);
                return self.takes_text(addr, PvString::from(&text[..end]));
            }
            let (most, size) = if chars && format.type_ == STRING_FORMAT {
                (elements.min(1), elements)
            } else {
                (elements, MAX_STRING_SIZE)
            };
            return core.skip_values(format, most, size);
        }
        let Some(record_type) = self.shared.record_type.get() else {
            return false;
        };
        let fmt = Format {
            type_: Dbf::of(format.type_),
            priv_: format,
        };
        self.current_value_length.set(0);
        let io = StreamIo { core };
        let takes = self
            .with_record(|record, _| record_type.takes_input(&io, record, &fmt))
            .unwrap_or(false);
        core.consumed_input
            .set(core.consumed_input.get() + self.current_value_length.get() as usize);
        takes
    }

    fn link_put_done(&self, core: &StreamCore<Self>, put: PutShown, status: i32) -> bool {
        self.put_done(core, &put, status)
    }

    fn idle(&self, _core: &StreamCore<Self>) -> bool {
        matches!(self.run.get(), Run::Idle | Run::Active) && !TERMINATING.load(Ordering::Acquire)
    }

    fn reads_over(&self, _core: &StreamCore<Self>, field: Option<&DbAddr>) -> bool {
        self.shared.record_type.get().is_some_and(|t| t.is_output())
            && field.is_none_or(|addr| addr.record == *self.shared.name)
    }

    fn put_off(&self, entry: DriverCallback) {
        self.shared.keep(entry);
    }

    fn execute(&self, core: &StreamCore<Self>) -> bool {
        let shared = &self.shared;
        let line = core.output_line.borrow().cstr().to_vec();
        *shared.command_callback.body().command.lock() = Some((core.run_id(), line));
        // an `@init` run of iocInit's comes before the bands are up
        background_arm();
        (shared.db.get())
            .is_some_and(|db| db.request_callback(shared.band.priority(), &shared.command_callback))
    }

    fn get_field_address(&self, _core: &StreamCore<Self>, fieldname: &[u8]) -> Option<DbAddr> {
        let db = self.shared.db.get()?;
        let own = self.shared.name.as_bytes();
        let resolve = |name: &[u8]| {
            (self.shared.slot)
                .with_own(|record, own| db.name_to_dbaddr(name, Some(own.of(&*record))))
                .unwrap_or_else(|| db.name_to_dbaddr(name, None))
        };
        if fieldname.contains(&b'.') {
            // record.FIELD (access to other record)
            resolve(fieldname)
        } else {
            // FIELD in this record or VAL in other record
            resolve(&[own, b".", fieldname].concat())
                .filter(|addr| addr.field.as_bytes() == fieldname)
                .or_else(|| resolve(&[fieldname, b".VAL"].concat()))
        }
    }

    fn priority(&self, _core: &StreamCore<Self>) -> i64 {
        i64::from(self.shared.band.prio())
    }

    fn interrupt_accept(&self, _core: &StreamCore<Self>) -> bool {
        self.shared.interrupt_accept()
    }
}

/// `drvStreamInit` has run.
static DRV_INIT: OnceLock<()> = OnceLock::new();

/// Set by `streamExitHook`: no record is processed after the protocol ends.
static TERMINATING: AtomicBool = AtomicBool::new(false);

/// stream.dbd's `driver(stream)`: the `stream` drvet (StreamEpics.cc:276-280),
/// whose `drvStreamInit` iocInit runs in `initDrvSup` (iocInit.c:167) whether
/// or not a record uses it.
pub fn register_driver() {
    register_driver_support("stream", Arc::new(Drvet));
}

/// `StreamVersion` (StreamVersion.c) as a build without git or `.VERSION`
/// metadata spells it: the StreamDevice release this crate ports, with no
/// commit date or hash, those of a C build naming its StreamDevice
/// checkout.
pub const STREAM_VERSION: &str = "StreamDevice 2.8.26";

/// `struct drvet stream`
struct Drvet;

impl DriverSupport for Drvet {
    fn report(&self, interest: i32) -> Option<Vec<u8>> {
        Some(report(interest))
    }

    fn init(&self) {
        drv_init();
    }
}

/// `Stream::report(interest)`, its `printf`s' bytes.
fn report(interest: i32) -> Vec<u8> {
    use std::io::Write as _;
    let mut out = Vec::new();
    let _ = writeln!(out, "  {STREAM_VERSION}");
    out.extend_from_slice(b"  (C) 1999 Dirk Zimoch (dirk.zimoch@psi.ch)\n");
    if interest == 100 {
        let _ = write!(out, "\n{}", crate::core::license());
        return out;
    }
    out.extend_from_slice(b"  Use interest level 100 for license information\n");
    out.extend_from_slice(b"  registered bus interfaces:\n");
    for name in crate::bus::stream_bus_interface_names() {
        let _ = writeln!(out, "    {name}");
    }
    if interest < 1 {
        return out;
    }
    out.extend_from_slice(b"  registered converters:\n");
    for c in 0..=255u8 {
        if let Some(converter) = crate::converter::find(c) {
            out.extend_from_slice(b"    %");
            out.push(c);
            let _ = writeln!(out, " {}", converter.name);
        }
    }
    out.extend_from_slice(b"  connected records:\n");
    for stream in all_streams() {
        if interest == 2 {
            let _ = writeln!(out, "\n{}: {}", stream.name(), stream.link());
            let _ = stream.lock.lock().print_protocol(&mut out);
        } else {
            let _ = writeln!(out, "    {}: {}", stream.name(), stream.link());
            if interest == 3 {
                let mut buffer = StreamBuffer::new();
                stream.lock.lock().print_status(&mut buffer);
                out.extend_from_slice(b"      ");
                out.extend_from_slice(buffer.bytes());
                out.push(b'\n');
            }
        }
    }
    out
}

/// `Stream::drvInit`, the driver's `init`.
fn drv_init() {
    DRV_INIT.get_or_init(|| {
        debug!(b"drvStreamInit()\n");
        match std::env::var("STREAM_PROTOCOL_PATH") {
            Ok(path) => protocol::set_path(Some(&path)),
            Err(_) => {
                epics_base_rs::stderr_println!(
                    "drvStreamInit: Warning! STREAM_PROTOCOL_PATH not set."
                );
            }
        }
        debug!(format!(
            "StreamProtocolParser::path = {}\n",
            protocol::path().as_deref().unwrap_or("(null)")
        ));
        crate::error::set_print_timestamp_function(|| {
            epics_time_to_strftime("%Y/%m/%d %H:%M:%S.%06f", WallTime::now())
        });
        crate::error::set_get_thread_name_function(Some(|| {
            Some(epics_base_rs::runtime::task::thread_name_self())
        }));
        init_hook_register(Arc::new(init_hook));
        epics_base_rs::runtime::exit::at_exit("streamExitHook", || {
            TERMINATING.store(true, Ordering::Release);
        });
    });
}

/// `Stream::initHook(state)`
fn init_hook(state: InitHookState) {
    let all: Vec<Arc<Shared>> = streams()
        .lock()
        .iter()
        .filter_map(Weak::upgrade)
        .map(|lock| lock.lock().hooks.shared.clone())
        .collect();
    let lock_of = |shared: &Shared| shared.lock.get().and_then(Weak::upgrade);
    match state {
        InitHookState::AtIocRun => {
            // re-run @init handlers after restart
            static IN_IOC_INIT: AtomicBool = AtomicBool::new(true);
            if IN_IOC_INIT.swap(false, Ordering::AcqRel) {
                // We don't want to run @init twice in iocInit
                return;
            }
            for shared in all {
                let Some(lock) = lock_of(&shared) else {
                    continue;
                };
                shared.held(|_| lock.lock().hears_again());
                if !lock.lock().on_init.borrow().is_set() {
                    continue;
                }
                let name = shared.name.as_str();
                debug!(format!("{name}: running @init handler\n"));
                let refused = shared
                    .init_at_run(&lock)
                    .is_none_or(|wait| matches!(wait.recv(), Ok(InitEnd::Refused)));
                if refused {
                    // C goes on to wait for a run that never came to be
                    stream_error(&cmsg!(name, b": @init handler failed.\n"));
                }
            }
        }
        InitHookState::AtIocPause => {
            // stop polling I/O Intr
            for shared in all {
                let Some(lock) = lock_of(&shared) else {
                    continue;
                };
                shared.held(|scan| {
                    if scan == ScanType::IoIntr {
                        debug!(format!("{}: stopping \"I/O Intr\"\n", shared.name));
                        lock.lock().finish_protocol(ProtocolResult::Abort);
                    }
                });
            }
        }
        InitHookState::AfterIocRunning => {
            // start polling I/O Intr
            for shared in all {
                let Some(lock) = lock_of(&shared) else {
                    continue;
                };
                shared.held(|scan| {
                    shared.start_io_intr(&lock, scan, "start", |name| {
                        format!("{name}: starting \"I/O Intr\"\n")
                    });
                });
            }
        }
        _ => {}
    }
}

/// `streamInit(after)`, the dset's `init`: errors are on while the
/// protocol files are read.
pub(crate) fn stream_init(after: bool) {
    static ERRORS: Mutex<Option<ErrorsOn>> = Mutex::new(None);
    static BEFORE: AtomicBool = AtomicBool::new(true);
    static AFTER: AtomicBool = AtomicBool::new(true);
    if after {
        if AFTER.swap(false, Ordering::AcqRel) {
            *ERRORS.lock() = None;
            protocol::free();
        }
    } else if BEFORE.swap(false, Ordering::AcqRel) {
        *ERRORS.lock() = Some(ErrorsOn::new());
    }
}

/// `streamError` on while protocol files are read, and set back once the
/// last of those that read at the same time has ended.
struct ErrorsOn;

/// How many [`ErrorsOn`] there are, and `streamError` before the first.
static ERRORS_ON: Mutex<(usize, i32)> = Mutex::new((0, 0));

impl ErrorsOn {
    fn new() -> Self {
        let mut on = ERRORS_ON.lock();
        let old = STREAM_ERROR.swap(1, Ordering::Relaxed);
        if on.0 == 0 {
            on.1 = old;
        }
        on.0 += 1;
        Self
    }
}

impl Drop for ErrorsOn {
    fn drop(&mut self) {
        let mut on = ERRORS_ON.lock();
        on.0 -= 1;
        if on.0 == 0 {
            STREAM_ERROR.store(on.1, Ordering::Relaxed);
        }
    }
}

/// The parts of an INST_IO link: `filename protocol bus [addr [params]]`.
struct Link<'a> {
    filename: &'a str,
    protocol: &'a str,
    busname: &'a str,
    addr: i64,
    busparam: &'a str,
}

/// `Stream::initRecord`'s link parse.
fn parse_link(s: &str) -> Link<'_> {
    let b = s.as_bytes();
    let at = |i: usize| b.get(i).copied().unwrap_or(0);
    let space = |c: u8| crate::cstr::c_isspace(c as i32);
    let mut p = 0;

    while space(at(p)) {
        p += 1;
    }
    let filename_start = p;
    while at(p) != 0 && !space(at(p)) {
        p += 1;
    }
    let filename = &s[filename_start..p];
    if at(p) != 0 {
        p += 1;
    }

    while space(at(p)) {
        p += 1;
    }
    let protocol_start = p;
    while at(p) != 0 && !space(at(p)) && at(p) != b'(' {
        p += 1;
    }
    let name_end = p;
    while space(at(p)) {
        p += 1;
    }
    let protocol = if at(p) == b'(' {
        let mut brackets = 0;
        loop {
            p += 1;
            match at(p) {
                0 => break,
                b'(' => brackets += 1,
                b')' => brackets -= 1,
                b'\\' => {
                    p += 1;
                    if at(p) == 0 {
                        break;
                    }
                }
                c if space(c) && brackets < 0 => break,
                _ => {}
            }
        }
        let protocol = &s[protocol_start..p];
        if at(p) != 0 {
            p += 1;
        }
        protocol
    } else {
        // C steps back one byte to end the name at the space before the
        // bus name, so the spaces before that one stay in the protocol name
        // ("p   " for "p    P", StreamEpics.cc initRecord); it ends at
        // the name here.
        &s[protocol_start..name_end]
    };

    while space(at(p)) {
        p += 1;
    }
    let bus_start = p;
    while at(p) != 0 && !space(at(p)) {
        p += 1;
    }
    let busname = &s[bus_start..p];
    if at(p) != 0 {
        p += 1;
    }

    let (addr, n) = crate::cstr::c_strtol(crate::cstr::CPtr::new(&b[p..]), 0);
    p += n;
    while space(at(p)) {
        p += 1;
    }
    Link {
        filename,
        protocol,
        busname,
        addr,
        busparam: &s[p..],
    }
}

/// The stream of one record: C's `Stream`, the record's `dpvt`.
pub struct Stream {
    lock: Arc<StreamCoreLock<StreamHooks>>,
    shared: Arc<Shared>,
}

/// One `streamInitRecord` at a time, keeping the bus its `attachBus`
/// replaces until the pass ends, past its holds: the bus's drops wait for
/// its running callbacks (cancelRequest, asynManager.c:1647-1655), which may
/// be waiting for the record or the core.
struct InitPass<'a> {
    replaced: Released,
    _pass: parking_lot::MutexGuard<'a, ()>,
}

fn after_reload(name: &str) -> String {
    format!("Stream::initRecord {name}: restarting \"I/O Intr\" after reload\n")
}

/// Every stream, in creation order: C's `first` / `next`.
fn streams() -> &'static Mutex<Vec<Weak<StreamCoreLock<StreamHooks>>>> {
    static STREAMS: OnceLock<Mutex<Vec<Weak<StreamCoreLock<StreamHooks>>>>> = OnceLock::new();
    STREAMS.get_or_init(Default::default)
}

impl Stream {
    /// `new Stream(record, ...)`
    fn new(
        name: &str,
        band: RecordBand,
        db: Option<AsyncDbHandle>,
        record_type: Arc<dyn StreamRecordType>,
    ) -> Self {
        let shared = Arc::new_cyclic(|me: &Weak<Shared>| Shared {
            name: name.to_string(),
            slot: RecordSlot::default(),
            db: OnceLock::new(),
            band,
            lock: OnceLock::new(),
            record_type: OnceLock::from(record_type),
            device_done: Mutex::new(None),
            process_callback: OnceLock::from(CallbackCell::new(RecordProcess(me.clone()))),
            reprocess: OnceLock::new(),
            timer: CallbackCell::new(TimerExpiry {
                shared: me.clone(),
                run: Mutex::new(None),
            }),
            command_callback: CallbackCell::new(CommandCallback {
                shared: me.clone(),
                command: Mutex::new(None),
            }),
            init_done: Mutex::new(None),
            init_pass: Mutex::new(()),
            process_requested: AtomicU64::new(0),
            process_served: Mutex::new(0),
            process_signal: Condvar::new(),
            process_turn: Mutex::new(()),
            callback_pass: Mutex::new(None),
            owed: Mutex::new(Owing::default()),
            posts: Mutex::new(Vec::new()),
            inbox: Mutex::default(),
            landed_puts: Mutex::new(Vec::new()),
            inbox_callback: CallbackCell::new(InboxCallback(me.clone())),
        });
        if let Some(db) = db {
            let _ = shared.reprocess.set(db.process_callback(name));
            let _ = shared.db.set(db);
        }
        let gate_shared = shared.clone();
        let lock = StreamCoreLock::build(
            name,
            |_| StreamHooks {
                shared: shared.clone(),
                link: RefCell::new(String::new()),
                read_data: Cell::new(None),
                write_data: Cell::new(None),
                status: Cell::new(ERROR),
                convert: Cell::new(DO_NOT_CONVERT),
                current_value_length: Cell::new(0),
                initialized: Cell::new(false),
                run: Cell::new(Run::Idle),
                turn: Cell::new(Turn::None),
                took_value: Cell::new(false),
                untold: Cell::new(None),
            },
            Some(Box::new(move |lock, run, entry| {
                gate_shared.enter(lock, run, entry)
            })),
            Some(shared.clone()),
        );
        let _ = shared.lock.set(Arc::downgrade(&lock));
        streams().lock().push(Arc::downgrade(&lock));
        Self { lock, shared }
    }

    /// The record's name.
    pub fn name(&self) -> &str {
        &self.shared.name
    }

    /// `streamInitRecord(record, ioLink, readData, writeData)` from its
    /// link checks to `initRecord`'s protocol parse, in the hold that ran
    /// the record type's `initRecord` and stopped the running protocol: the
    /// protocol parsed and whether it compiled, which [`Self::install`]
    /// makes the record's, or the status to return.
    fn stage(
        &self,
        held: &HeldInstance<'_>,
        args: &StreamInitArgs,
        replaced: &mut Released,
    ) -> Result<(Parsed<DbAddr>, bool), i64> {
        let name = self.name();
        {
            let core = self.lock.lock();
            core.hooks.read_data.set(args.read_data);
            core.hooks.write_data.set(args.write_data);
        }
        let link = match parse_link_v2(&args.link) {
            ParsedLink::Hw(HwLink::InstIo { string }) => string,
            // a field the .db leaves out is the device's INST_IO, empty
            ParsedLink::None => String::new(),
            other => {
                stream_error(&cmsg!(format!(
                    "{name}: Wrong I/O link type {}\n",
                    other.db_link_type().c_name()
                )));
                return Err(S_DEV_BAD_INIT_RET);
            }
        };
        let link = link.as_str();
        if link.is_empty() {
            stream_error(&cmsg!(
                name,
                b": Empty I/O link. Forgot the leading '@' or confused INP with OUT or link is too long ?\n"
            ));
            return Err(S_DEV_BAD_INIT_RET);
        }
        // (re)initialize bus and protocol
        debug!(format!("streamInitRecord({name}): calling initRecord\n"));
        *self.lock.lock().hooks.link.borrow_mut() = link.to_string();
        self.shared
            .slot
            .lend(held, || self.init_protocol(link, replaced))
            .map_err(|status| self.init_done(status))
    }

    /// `streamInitRecord` from `initRecord`'s protocol parse on, the record
    /// let go between holds. The records `parsed`'s formats name join the
    /// record's lock set before it can run, beside those of the protocol it
    /// replaces; one hold stops a run of that one, installs `parsed` and
    /// starts it if it `compiled`; then the replaced protocol's records
    /// leave the set. [`Self::init_end`] takes what comes back.
    fn install(
        &self,
        hold: &mut InitHold<'_>,
        parsed: Parsed<DbAddr>,
        compiled: bool,
    ) -> Result<mpsc::Receiver<InitEnd>, i64> {
        let own = self.name().as_bytes();
        let targets = |parsed: &Parsed<DbAddr>| -> Vec<RecordName> {
            parsed
                .field_addresses()
                .filter(|addr| addr.record.as_bytes() != own)
                .map(|addr| addr.record.clone())
                .collect()
        };
        let new = targets(&parsed);
        let old = targets(&self.lock.lock().installed());
        hold.set_lock_partners(old.into_iter().chain(new.iter().cloned()));
        let started = hold.held(|held| {
            self.shared.slot.lend(held, || {
                let core = self.lock.lock();
                if core.running() {
                    // a process between the holds started the old protocol
                    core.finish_protocol(ProtocolResult::Abort);
                }
                core.install(parsed);
                drop(core);
                if compiled {
                    self.init_start()
                } else {
                    Err(S_DEV_NO_DEVICE)
                }
            })
        });
        hold.set_lock_partners(new);
        started
    }

    /// The rest of `streamInitRecord`: the `@init` run [`Self::install`]
    /// `started` waited for, or the status it gave in place of one.
    fn init_end(
        &self,
        hold: &mut InitHold<'_>,
        started: Result<mpsc::Receiver<InitEnd>, i64>,
    ) -> i64 {
        self.init_done(started.map_or_else(|status| status, |wait| self.init_wait(hold, &wait)))
    }

    /// `streamInitRecord`'s end, with the status `initRecord` returned.
    fn init_done(&self, status: i64) -> i64 {
        let name = self.name();
        if status != OK && status != DO_NOT_CONVERT {
            stream_error(&cmsg!(name, b": Record initialization failed\n"));
        } else {
            self.lock.lock().hooks.initialized.set(true);
        }
        debug!(format!(
            "streamInitRecord({name}) done status={}\n",
            c_alt_hex(status)
        ));
        status
    }

    /// `Stream::initRecord(linkstring)` up to the protocol parse, the record
    /// lent: the core's protocol as the parse wrote it, whose
    /// `%(record.FIELD)` formats every entry puts to and processes holding
    /// this record, and whether it compiled.
    fn init_protocol(
        &self,
        linkstring: &str,
        replaced: &mut Released,
    ) -> Result<(Parsed<DbAddr>, bool), i64> {
        let name = self.name();
        debug!(format!(
            "Stream::initRecord {name}: parse link string \"{linkstring}\"\n"
        ));
        let link = parse_link(linkstring);
        debug!(format!(
            "Stream::initRecord {name}: filename=\"{}\" protocol=\"{}\" bus=\"{}\" addr={} params=\"{}\"\n",
            link.filename, link.protocol, link.busname, link.addr, link.busparam
        ));
        if link.filename.is_empty() {
            stream_error(&cmsg!(name, b": Missing protocol file name\n"));
            return Err(S_DEV_BAD_INIT_RET);
        }
        if link.protocol.is_empty() {
            stream_error(&cmsg!(name, b": Missing protocol name\n"));
            return Err(S_DEV_BAD_INIT_RET);
        }
        if link.busname.is_empty() {
            stream_error(&cmsg!(name, b": Missing bus name\n"));
            return Err(S_DEV_BAD_INIT_RET);
        }

        // attach to bus interface
        debug!(format!(
            "Stream::initRecord {name}: attachBus(\"{}\", {}, \"{}\")\n",
            link.busname, link.addr, link.busparam
        ));
        let (attached, released) =
            self.lock
                .attach_bus(link.busname, link.addr as i32, link.busparam);
        replaced.keep(released);
        if !attached {
            stream_error(&cmsg!(format!(
                "{name}: Can't attach to bus {} {}\n",
                link.busname, link.addr
            )));
            return Err(S_DEV_NO_DEVICE);
        }

        // parse protocol file
        debug!(format!(
            "Stream::initRecord {name}: parse(\"{}\", \"{}\")\n",
            link.filename, link.protocol
        ));
        let core = self.lock.lock();
        let mut parsed = core.installed();
        let compiled = core.parse(&mut parsed, link.filename, link.protocol.as_bytes());
        drop(core);
        if !compiled {
            stream_error(&cmsg!(name, b": Protocol parse error\n"));
        }
        Ok((parsed, compiled))
    }

    /// `Stream::initRecord` from the parsed protocol to the start of its
    /// `@init` run, the record lent: the run for [`Self::init_wait`], or the
    /// status to return.
    fn init_start(&self) -> Result<mpsc::Receiver<InitEnd>, i64> {
        let name = self.name();
        // record is ready to use
        let reload = {
            let core = self.lock.lock();
            core.hooks.status.set(NO_ALARM as i64);
            core.hooks.initialized.get()
        };
        if reload {
            // we have been called by streamReload
            debug!(format!(
                "Stream::initRecord {name}: re-initialize after streamReload\n"
            ));
        } else {
            debug!(format!(
                "Stream::initRecord {name}: initialize the first time\n"
            ));
        }
        if self.lock.lock().on_init.borrow().is_set() {
            // initialize the record from hardware
            return self
                .shared
                .start_init(&self.lock)
                .ok_or_else(|| self.init_refused());
        }
        self.start_reloaded();
        Err(DO_NOT_CONVERT) // no @init handler, keep DOL
    }

    /// The end of `Stream::initRecord` for an `@init` run that could not be
    /// started, the record lent.
    fn init_refused(&self) -> i64 {
        stream_error(&cmsg!(self.name(), b": Can't start @init handler\n"));
        self.start_reloaded();
        ERROR
    }

    /// The I/O Intr run of a record that was initialized before, lent.
    fn start_reloaded(&self) {
        let reload = self.lock.lock().hooks.initialized.get();
        if let (true, Some(scan)) = (reload, self.shared.slot.with(|_, c| c.scan)) {
            self.shared
                .start_io_intr(&self.lock, scan, "restart", after_reload);
        }
    }

    /// `initDone.wait()` and the end of `Stream::initRecord`, the record
    /// held for neither: what ends the run may need the record, or one of
    /// its lock set, or a callback thread that waits for them.
    fn init_wait(&self, hold: &mut InitHold<'_>, wait: &mpsc::Receiver<InitEnd>) -> i64 {
        let name = self.name();
        debug!(format!("Stream::initRecord {name}: waiting for initDone\n"));
        let end = wait.recv();
        debug!(format!("Stream::initRecord {name}: initDone\n"));
        let (status, convert) = match end {
            Ok(InitEnd::Ended { status, convert }) => (status, convert),
            Ok(InitEnd::Refused) => {
                return hold.held(|held| self.shared.slot.lend(held, || self.init_refused()));
            }
            // the record goes on with the run that took its place
            Err(_) => return DO_NOT_CONVERT,
        };
        hold.held(|held| {
            // not once a later run has set the stream's status
            let last = self.lock.lock().hooks.status.get() == status;
            let scan = held.with(|_, common| {
                if last && status != NO_ALARM as i64 {
                    common.stat = status as u16;
                }
                common.scan
            });
            self.shared.slot.lend(held, || {
                self.shared.restart(&self.lock, scan, after_reload);
            });
        });
        if status != NO_ALARM as i64 {
            stream_error(&cmsg!(name, b": @init handler failed\n"));
            return ERROR;
        }
        debug!(format!(
            "Stream::initRecord {name}: initialized. {}\n",
            convert_text(convert)
        ));
        convert
    }

    /// `streamReadWrite(record)`, the dset's I/O entry.
    pub fn read_write(&self, held: &HeldInstance<'_>) -> i64 {
        if self.lock.lock().hooks.status.get() == ERROR {
            held.with(|_, common| rec_gbl_set_sevr(common, UDF_ALARM, AlarmSeverity::Invalid));
            return ERROR;
        }
        self.shared
            .slot
            .lend(held, || self.shared.process(&self.lock).unwrap_or(ERROR))
    }

    /// A protocol `process` started is running: the record stays active.
    fn active(&self) -> bool {
        self.lock.lock().hooks.run.get() == Run::Active
    }

    /// A whole `streamInitRecord`, taken outside its holds.
    fn init_pass(&self) -> InitPass<'_> {
        let pass = self.shared.init_pass.lock();
        InitPass {
            replaced: Released::default(),
            _pass: pass,
        }
    }

    /// `streamInitRecord`'s start for a record that has its stream. The run
    /// that asks ends as after its last command. An I/O Intr one that another
    /// record's `exec` stops shows no alarm, as in C on the callback thread
    /// they share.
    fn stop_running_protocol(&self, held: &HeldInstance<'_>, asker: &Asker) {
        // stop any running protocol
        debug!(format!(
            "streamInitRecord({}): stop running protocol\n",
            self.name()
        ));
        self.shared.slot.lend(held, || {
            let core = self.lock.lock();
            if asker.run(&self.shared) == Some(core.run_id()) {
                core.finish_protocol(ProtocolResult::Success);
            }
            core.finish_protocol(ProtocolResult::Abort);
            let run = &core.hooks.run;
            if run.get() == Run::Aborted {
                let status = match asker {
                    Asker::Other => UDF_ALARM,
                    Asker::Exec | Asker::Own(_) => NO_ALARM,
                };
                run.set(Run::Finished {
                    pact: false,
                    status: status as i64,
                });
            }
        });
    }

    /// `record->dset->init_record(record)` as `streamReload` calls it, less
    /// what the record type's `initRecord` changes in the record:
    /// `streamInitRecord` again.
    ///
    /// C holds no record lock here. The shell's reload races the process
    /// callback of the protocol it aborts, which in practice finishes the
    /// record with the abort's alarm; one on the callback thread comes before
    /// it.
    fn reinit_record(&self, db: &AsyncDbHandle, asker: &Asker) -> Option<i64> {
        let name = self.name();
        let record_type = self.shared.record_type.get()?;
        let mut pass = self.init_pass();
        let turn = self.shared.process_turn.lock();
        let status = db.with_init_hold(name, |hold| {
            let (args, staged) = hold.held(|held| {
                let args = held.with(|_, common| {
                    let args = record_type.init_args(common);
                    debug!(format!(
                        "streamInitRecord({name}): SEVR={}\n",
                        common.sevr as i32
                    ));
                    args
                });
                self.stop_running_protocol(held, asker);
                let staged = self.stage(held, &args, &mut pass.replaced);
                if !matches!(staged, Ok((_, true))) {
                    self.lock.lock().hooks.reload_failed();
                }
                (args, staged)
            });
            let installed = staged.map(|(parsed, compiled)| self.install(hold, parsed, compiled));
            drop(turn);
            self.shared.wait_process_callbacks();
            args.status(installed.map_or_else(
                |status| status,
                |started| {
                    // the next reload is to end an @init run that has no end
                    // of its own
                    drop(pass);
                    self.init_end(hold, started)
                },
            ))
        })?;
        db.post_events(name, std::mem::take(&mut *self.shared.posts.lock()));
        Some(status)
    }

    /// The link text after the `@`, as `ioLink->value.instio.string`.
    fn link(&self) -> String {
        self.lock.lock().hooks.link.borrow().clone()
    }
}

/// Every stream, in creation order, as C walks `Stream::first`.
fn all_streams() -> Vec<Stream> {
    streams()
        .lock()
        .iter()
        .filter_map(Weak::upgrade)
        .map(|lock| {
            let shared = lock.lock().hooks.shared.clone();
            Stream { lock, shared }
        })
        .collect()
}

fn glob(name: &str, pattern: &str) -> bool {
    epics_base_rs::runtime::epics_string::epics_str_glob_match(name.as_bytes(), pattern.as_bytes())
}

/// The reloads that callback threads and sub records ask for. A reload waits
/// for callbacks of its records and takes their locks, so neither may run
/// it itself. More than one at a time: one may wait for an `@init` run that
/// only the next one ends.
static RELOADS: OffloadPool =
    OffloadPool::new("streamReload", ThreadPriority::Low).with_stack(StackSizeClass::Big);

/// `streamReload(recordname)`: stop the protocol of each stream, all of them
/// for no name or an empty one, and read its protocol file again; the record
/// is otherwise left as it is. `out` is the shell's stdout. On a callback
/// thread, where a protocol's `exec` runs, the reload is queued and its
/// lines go to the process's stdout.
pub fn stream_reload(recordname: Option<&str>, out: &mut dyn std::io::Write) -> i64 {
    if !on_callback_thread() {
        return reload(recordname, &Asker::Other, out);
    }
    queue_reload(recordname.map(str::to_owned), ())
}

/// `done` is dropped once the reload is over, or never began.
fn queue_reload(recordname: Option<String>, done: impl Send + 'static) -> i64 {
    let asker = Asker::here(|name| asked(name, recordname.as_deref()));
    match RELOADS.spawn(move || {
        let _done = done;
        let mut out = Vec::new();
        reload(recordname.as_deref(), &asker, &mut out);
        stdout_bytes(&out);
    }) {
        Ok(()) => OK,
        Err(e) => {
            stream_error(format!("streamReload: Can't start thread: {e}\n").as_bytes());
            ERROR
        }
    }
}

/// `streamReloadSub` under both its names (StreamEpics.cc:166-169,
/// 263-267), for sub and aSub: every stream's reload. The record stays
/// active until it is done, so its forward link finds the new protocols.
pub(crate) fn subroutines() -> [(&'static str, ContextSubroutineFn); 2] {
    /// Ends the record's cycle however the reload ended, or never began.
    struct Done(ProcessCallback);
    impl Drop for Done {
        fn drop(&mut self) {
            self.0.request(CallbackPriority::Low);
        }
    }
    ["streamReload", "streamReloadSub"].map(|name| {
        let sub: ContextSubroutineFn = Box::new(|_, ctx| {
            if let Some(done) = ctx.pend().map(Done) {
                queue_reload(None, done);
            }
            Ok(OK)
        });
        (name, sub)
    })
}

/// Whether `streamReload(recordname)` reloads `name`.
fn asked(name: &str, recordname: Option<&str>) -> bool {
    recordname.is_none_or(|pattern| pattern.is_empty() || glob(name, pattern))
}

fn reload(recordname: Option<&str>, asker: &Asker, out: &mut dyn std::io::Write) -> i64 {
    let _errors = ErrorsOn::new();
    // what another reload or iocInit has read may be old by now
    protocol::free();
    // The shell that runs this has a database: C's "No database has been
    // loaded" (no pdbbase) cannot happen here.
    debug!(format!(
        "streamReload({})\n",
        recordname.unwrap_or("(null)")
    ));
    let mut streams = all_streams();
    streams.retain(|stream| asked(stream.name(), recordname));
    // the one that asks first: it may have locked the bus an `@init` needs
    streams.sort_by_key(|stream| asker.run(&stream.shared).is_none());
    for stream in streams {
        let name = stream.name();
        // This cancels any running protocol and reloads
        // the protocol file
        let status = stream
            .shared
            .db
            .get()
            .and_then(|db| stream.reinit_record(db, asker));
        if matches!(status, Some(OK | DO_NOT_CONVERT)) {
            let _ = writeln!(out, "{name}: Protocol reloaded");
        } else {
            stream_error(&cmsg!(name, b": Protocol reload failed\n"));
        }
    }
    protocol::free();
    OK
}

/// `streamReportRecord(recordname)`: each matching stream's link, status
/// and protocol; all of them for no name.
pub fn stream_report_record(recordname: Option<&str>, out: &mut dyn std::io::Write) -> i64 {
    for stream in all_streams() {
        let name = stream.name();
        if recordname.is_some_and(|pattern| !glob(name, pattern)) {
            continue;
        }
        let _ = writeln!(out, "{name}: {}", stream.link());
        let core = stream.lock.lock();
        let mut buffer = StreamBuffer::new();
        core.print_status(&mut buffer);
        let _ = out.write_all(buffer.bytes());
        let _ = out.write_all(b"\n");
        let _ = core.print_protocol(out);
        let _ = out.write_all(b"\n");
    }
    OK
}

/// `streamSetLogfile`: debug and error lines also go to `filename`,
/// truncated; none closes the file.
pub fn stream_set_logfile(filename: Option<&str>, _: &mut dyn std::io::Write) -> i64 {
    let file = match filename.map(std::fs::File::create).transpose() {
        Ok(file) => file,
        Err(e) => {
            epics_base_rs::stderr_println!(
                "Opening file {} failed: {}",
                filename.unwrap_or_default(),
                epics_libcom_rs::runtime::crt_errno::strerror(&e)
            );
            return ERROR;
        }
    };
    crate::error::set_stream_debug_file(
        file.map(|f| Box::new(f) as Box<dyn std::io::Write + Send>),
    );
    OK
}

/// `streamRegistrar`'s iocsh commands `streamReload`,
/// `streamReportRecord` and `streamSetLogfile`.
pub fn iocsh_commands() -> Vec<epics_base_rs::server::iocsh::registry::CommandDef> {
    use epics_base_rs::server::iocsh::registry::{
        ArgDesc, ArgType, ArgValue, CommandContext, CommandDef, CommandOutcome,
    };
    type Command = fn(Option<&str>, &mut dyn std::io::Write) -> i64;
    let def = |name: &'static str, arg: &'static str, run: Command| {
        CommandDef::new(
            name,
            vec![ArgDesc {
                name: arg,
                arg_type: ArgType::String,
            }],
            // C's iocshFuncDef has no usage: help prints the synopsis only
            "",
            move |args: &[ArgValue], ctx: &CommandContext| {
                let arg = match args.first() {
                    Some(ArgValue::String(s)) => Some(s.to_str_lossy().into_owned()),
                    _ => None,
                };
                let mut out = Vec::new();
                run(arg.as_deref(), &mut out);
                // println_bytes adds the newline the last line has
                if let Some(text) = out.strip_suffix(b"\n") {
                    ctx.println_bytes(text);
                }
                Ok(CommandOutcome::Continue)
            },
        )
    };
    vec![
        def("streamReload", "recordname", stream_reload),
        def("streamReportRecord", "recordname", stream_report_record),
        def("streamSetLogfile", "filename", stream_set_logfile),
    ]
}

/// C's `%p`: glibc prints a null pointer as "(nil)".
fn c_ptr(p: Option<*const ()>) -> String {
    p.map_or_else(|| "(nil)".to_string(), |p| format!("{p:p}"))
}

/// C's `%#lx` of a `long`.
fn c_alt_hex(v: i64) -> String {
    if v == 0 {
        "0".to_string()
    } else {
        format!("{:#x}", v as u64)
    }
}

/// A record's `DTYP stream` device support: C's dset for the record type,
/// whose `dpvt` is the [`Stream`].
pub struct StreamDevice {
    record_type: Arc<dyn StreamRecordType>,
    stream: Option<Stream>,
    db: Option<AsyncDbHandle>,
    band: RecordBand,
    name: String,
    /// What the pass's I/O entry returned, for the read that follows it.
    status: i64,
    /// `ioscanpvt`, held so the record stays on the I/O Intr list: nothing
    /// requests a scan on it, the stream processes its record itself.
    ioscanpvt: Option<epics_base_rs::runtime::sync::mpsc::Sender<()>>,
}

impl StreamDevice {
    pub fn new(record_type: impl StreamRecordType) -> Self {
        Self {
            record_type: Arc::new(record_type),
            stream: None,
            db: None,
            band: RecordBand::default(),
            name: String::new(),
            status: ERROR,
            ioscanpvt: None,
        }
    }

    /// The record's stream, once the record was initialized.
    pub fn stream(&self) -> Option<&Stream> {
        self.stream.as_ref()
    }

    /// `streamGetIointInfo(cmd, record, ppvt)` up to its `cmd` switch: the
    /// record's stream, if it has one.
    fn ioint_stream(&self, cmd: IoIntrCmd) -> Option<&Stream> {
        let stream = self.stream.as_ref();
        let ioscanpvt = stream.filter(|s| s.lock.lock().hooks.initialized.get());
        debug!(format!(
            "streamGetIointInfo({},cmd={}): stream={}, ioscanpvt={}\n",
            self.name,
            cmd as i32,
            c_ptr(stream.map(|s| Arc::as_ptr(&s.shared).cast::<()>())),
            c_ptr(ioscanpvt.map(|s| Arc::as_ptr(&s.lock).cast::<()>()))
        ));
        if stream.is_none() {
            stream_error(b"streamGetIointInfo called without stream instance\n");
        }
        stream
    }

    /// The pass's call of the dset's I/O entry. A protocol it started ends
    /// the pass; the completion gets the record's `done`.
    fn read_write(&mut self, held: &HeldInstance<'_>, done: &DeviceDoneSource<'_>) -> bool {
        let Some(stream) = self.stream.as_ref() else {
            held.with(|_, common| rec_gbl_set_sevr(common, UDF_ALARM, AlarmSeverity::Invalid));
            self.status = ERROR;
            return false;
        };
        self.status = self.record_type.read_write(stream, held);
        let started = stream.active();
        if started {
            *stream.shared.device_done.lock() = Some(done.device_done());
        }
        started
    }
}

/// A dset status the record's `init_record` passes on.
fn init_error(status: i64) -> CaError {
    CaError::InvalidValue(format!("init_record status {status:#x}"))
}

impl DeviceSupport for StreamDevice {
    fn bind_database(&mut self, db: AsyncDbHandle) {
        self.db = Some(db);
    }

    fn set_record_band(&mut self, band: RecordBand) {
        self.band = band;
    }

    fn set_record_info(&mut self, name: &str, _scan: ScanType) {
        self.name = name.to_string();
    }

    /// A `%(record.FIELD)` input puts and processes from inside `init`,
    /// the I/O entry and `scanAdd`, as C's `matchValue` does with its
    /// record locked.
    fn lends_held(&self) -> bool {
        true
    }

    fn init_held(&mut self, hold: &mut InitHold<'_>) -> CaResult<DeviceInitOutcome> {
        let name = self.name.clone();
        let created = self.stream.is_none();
        let stream = self.stream.get_or_insert_with(|| {
            Stream::new(
                &name,
                self.band.clone(),
                self.db.clone(),
                self.record_type.clone(),
            )
        });
        // kept past the wait for @init: a streamReload that ended this run
        // would leave the record without its I/O Intr
        let mut pass = stream.init_pass();
        let record_type = &self.record_type;
        let (args, staged) = hold.held(|held| {
            let args = held.with(|record, common| {
                if created {
                    record_type.init_record(record, common);
                }
                let args = record_type.init_args(common);
                debug!(format!(
                    "streamInitRecord({name}): SEVR={}\n",
                    common.sevr as i32
                ));
                args
            });
            if created {
                // initialize the first time
                debug!(format!(
                    "streamInitRecord({name}): create new Stream object\n"
                ));
            } else {
                stream.stop_running_protocol(held, &Asker::Other);
            }
            let staged = stream.stage(held, &args, &mut pass.replaced);
            (args, staged)
        });
        let status = staged.map_or_else(
            |status| status,
            |(parsed, compiled)| {
                let started = stream.install(hold, parsed, compiled);
                stream.init_end(hold, started)
            },
        );
        match args.status(status) {
            OK => Ok(DeviceInitOutcome::ok()),
            DO_NOT_CONVERT => Ok(DeviceInitOutcome::DoNotConvert(Default::default())),
            status => Err(init_error(status)),
        }
    }

    fn read_begin_held(
        &mut self,
        held: &HeldInstance<'_>,
        done: &DeviceDoneSource<'_>,
    ) -> CaResult<ReadStart> {
        Ok(if self.read_write(held, done) {
            ReadStart::Pending
        } else {
            ReadStart::Synchronous
        })
    }

    fn read_common(
        &mut self,
        _record: &mut dyn Record,
        _common: &mut CommonFields,
    ) -> CaResult<DeviceReadOutcome> {
        // The alarm of a failure is the stream's, raised in the pass.
        Ok(match self.status {
            OK => DeviceReadOutcome::ok(),
            DO_NOT_CONVERT => DeviceReadOutcome::computed(Default::default()),
            _ => DeviceReadOutcome::failed(),
        })
    }

    fn write_begin_held(
        &mut self,
        held: &HeldInstance<'_>,
        done: &DeviceDoneSource<'_>,
    ) -> CaResult<WriteStart> {
        // A failure's alarm is the stream's, raised in the pass, so it is
        // Completed, never the framework's write failure: C's record raises
        // nothing for the dset's ERROR.
        Ok(if self.read_write(held, done) {
            WriteStart::Pending
        } else {
            WriteStart::Completed
        })
    }

    fn write(&mut self, _record: &mut dyn Record) -> CaResult<()> {
        unreachable!("write_begin_common never asks for the write")
    }

    /// `streamGetIointInfo`'s `cmd` 1, as `scanDelete` calls it, under the
    /// borrow; `scanAdd`'s is [`Self::get_ioint_info_add_held`].
    fn get_ioint_info(
        &mut self,
        record: &mut dyn Record,
        common: &mut CommonFields,
        cmd: IoIntrCmd,
    ) -> bool {
        let Some(stream) = self.ioint_stream(cmd) else {
            return false;
        };
        match cmd {
            IoIntrCmd::Add => unreachable!("scanAdd lends the record to get_ioint_info_add_held"),
            IoIntrCmd::Delete => {
                // SCAN is no longer "I/O Intr"
                debug!(format!(
                    "streamGetIointInfo({}): abort protocol\n",
                    self.name
                ));
                stream.shared.slot.lend_borrowed(record, common, || {
                    stream.lock.lock().finish_protocol(ProtocolResult::Abort)
                });
            }
        }
        true
    }

    /// `streamGetIointInfo`'s `cmd` 0, as `scanAdd` calls it.
    fn get_ioint_info_add_held(&mut self, held: &HeldInstance<'_>) -> bool {
        let Some(stream) = self.ioint_stream(IoIntrCmd::Add) else {
            return false;
        };
        let name = self.name.as_str();
        if !self
            .db
            .as_ref()
            .is_some_and(AsyncDbHandle::interrupt_accept)
        {
            // We will start polling later in initHook.
            debug!(format!("streamGetIointInfo({name}): start later...\n"));
            return true;
        }
        debug!(format!("streamGetIointInfo({name}): start protocol\n"));
        // SCAN has been set to "I/O Intr"
        let started = stream.shared.slot.lend(held, || {
            stream.shared.make_way(&stream.lock);
            stream
                .shared
                .start_in_turn(&stream.lock, StartMode::StartAsync)
        });
        if !started {
            stream_error(&cmsg!(name, b": Can't start \"I/O Intr\" protocol\n"));
        }
        true
    }

    /// The `ioscanpvt` `streamGetIointInfo` hands `scanAdd`: none before the
    /// record was initialized.
    fn io_intr_receiver(&mut self) -> Option<epics_base_rs::runtime::sync::mpsc::Receiver<()>> {
        let initialized = self
            .stream
            .as_ref()
            .is_some_and(|s| s.lock.lock().hooks.initialized.get());
        if !initialized {
            return None;
        }
        let (tx, rx) = epics_base_rs::runtime::sync::mpsc::channel(1);
        self.ioscanpvt = Some(tx);
        Some(rx)
    }

    fn land_callback(
        &mut self,
        _record: &mut dyn Record,
        _common: &mut CommonFields,
    ) -> Option<DevicePost> {
        let shared = &self.stream.as_ref()?.shared;
        if !shared.inbox.lock().waiting.callbacks.is_empty() {
            let landing = shared.clone();
            // owed until this call has returned: a run takes a hold of its own
            shared
                .db
                .get()?
                .run_io_intr_callback_with(&shared.name, move |held| {
                    landing.land_inbox(held);
                    IoIntrAction::Skip
                });
        }
        None
    }

    fn dtyp(&self) -> &str {
        "stream"
    }

    fn posts_from_device(&self) -> bool {
        true
    }

    fn take_device_posts(&mut self) -> Vec<DevicePost> {
        self.stream
            .as_ref()
            .map(|s| std::mem::take(&mut *s.shared.posts.lock()))
            .unwrap_or_default()
    }
}

/// C's `%#g`.
fn alt_g(value: f64) -> String {
    let mut out = StreamBuffer::new();
    crate::cprintf::print_double(&mut out, b"%#g", value);
    String::from_utf8_lossy(out.bytes()).into_owned()
}

#[cfg(test)]
mod tests {
    use super::*;
    use epics_base_rs::server::records::ai::AiRecord;

    struct NoRecordType;

    impl StreamRecordType for NoRecordType {
        fn init_args(&self, _: &CommonFields) -> StreamInitArgs {
            unreachable!("never initialized")
        }

        fn is_output(&self) -> bool {
            false
        }
    }

    /// A protocol finish inside a hold nested in another of the same record
    /// owes its request to the outer one, issued once that lets go.
    #[test]
    fn a_nested_holds_process_request_goes_to_the_outer_hold() {
        let stream = Stream::new(
            "nested",
            RecordBand::default(),
            None,
            Arc::new(NoRecordType),
        );
        let outer = OwedScope::open(&stream.shared);
        let inner = OwedScope::open(&stream.shared);
        stream.shared.request_process();
        assert_eq!(inner.close().process, None, "issued under the outer hold");
        assert_eq!(outer.close().process.map(NonZeroU64::get), Some(1));
    }

    /// A device that reconnects again and again while the record is held does
    /// not grow the inbox.
    #[test]
    fn the_inbox_keeps_one_reconnect() {
        let stream = Stream::new("inbox", RecordBand::default(), None, Arc::new(NoRecordType));
        for _ in 0..3 {
            let connect = DriverCallback::connect(|| ());
            stream.shared.keep(connect);
        }
        assert_eq!(stream.shared.inbox.lock().waiting.callbacks.len(), 1);
    }

    /// A run that stops at a link's put, or at an `@init` still held, has as
    /// many lines behind it as come: only its own end asks for the next.
    #[test]
    fn a_line_behind_another_is_owed_no_landing() {
        let stream = Stream::new("lines", RecordBand::default(), None, Arc::new(NoRecordType));
        let owed = [(); 3].map(|()| stream.shared.keep(DriverCallback::input(|| false)));
        assert_eq!(owed, [true, false, false]);
    }

    /// Input is lost until the last gap is read, with a gap of its own behind
    /// an event, whose `in` may be another, and none behind a reconnect.
    #[test]
    fn input_is_lost_while_a_gap_waits() {
        use DriverCallbackKind::{Connect, Event, Gap, GapEnd, Input};
        let stream = Stream::new("gaps", RecordBand::default(), None, Arc::new(NoRecordType));
        let input = || DriverCallback::input(|| false);
        let keep = |callback| {
            stream.shared.keep(callback);
        };
        let kept = || -> Vec<_> {
            let inbox = stream.shared.inbox.lock();
            inbox.waiting.callbacks.iter().map(|c| c.kind).collect()
        };
        let read = || drop(stream.shared.inbox.lock().waiting.pop_front());

        keep(input().holding(INBOX_SIZE));
        keep(input());
        keep(input());
        assert_eq!(kept(), [Input, Gap, GapEnd]);
        for _ in 0..2 {
            keep(DriverCallback::connect(|| ()));
            assert_eq!(kept(), [Input, Gap, Connect]);
            keep(input());
            assert_eq!(kept(), [Input, Gap, Connect, GapEnd]);
        }
        keep(DriverCallback::event(|| ()));
        read();
        keep(input());
        keep(input());
        assert_eq!(kept(), [Gap, Connect, GapEnd, Event, Gap, GapEnd]);
        (0..5).for_each(|_| read());
        keep(input());
        assert_eq!(kept(), [GapEnd, Input]);
    }

    /// A reconnect takes the place of no input, and keeps its place behind
    /// what came before it.
    #[test]
    fn a_full_inbox_keeps_its_input_beside_a_reconnect() {
        let stream = Stream::new("inbox", RecordBand::default(), None, Arc::new(NoRecordType));
        let ran = Arc::new(Mutex::new(Vec::new()));
        let note = |note: usize| {
            let ran = ran.clone();
            move || ran.lock().push(note)
        };
        let input = |n| {
            let note = note(n);
            let input = DriverCallback::input(move || {
                note();
                false
            });
            stream.shared.keep(input.holding(INBOX_SIZE / 4));
        };
        let connect = |n| stream.shared.keep(DriverCallback::connect(note(n)));
        connect(0);
        (1..=4).for_each(input);
        connect(5);
        connect(6);
        let waiting = std::mem::take(&mut stream.shared.inbox.lock().waiting);
        for mut callback in waiting.callbacks {
            while callback.run() {}
        }
        assert_eq!(*ran.lock(), [0, 1, 2, 3, 4, 6]);
    }

    /// The VAL an `init` longout's stream has posted once `hold`, which
    /// runs the `@init` finish, has ended `initHookAtIocRun`'s wait: `hold`
    /// is given whether it has.
    fn posted_by_the_init_wait_end(
        hold: impl FnOnce(&Stream, &AsyncDbHandle, &dyn Fn() -> bool),
    ) -> Option<f64> {
        use epics_base_rs::server::database::PvDatabase;
        use epics_base_rs::server::database::db_access::DbSubscription;
        use epics_base_rs::server::records::longout::LongoutRecord;

        epics_base_rs::runtime::task::test_block_on(async {
            let db = PvDatabase::new();
            db.add_record("init", Box::new(LongoutRecord::default()))
                .await
                .unwrap();
            let mut sub =
                DbSubscription::subscribe_with_mask(&db, "init", 0, EventMask::VALUE.bits())
                    .await
                    .unwrap();
            while sub.try_recv_event().is_ok() {}
            let handle = db.async_handle();
            let stream = Stream::new(
                "init",
                RecordBand::default(),
                Some(handle.clone()),
                Arc::new(NoRecordType),
            );
            let (done, wait) = mpsc::channel();
            *stream.shared.init_done.lock() = Some(done);
            let ended = Cell::new(false);
            let has_ended = || {
                ended.set(ended.get() || wait.try_recv().is_ok());
                ended.get()
            };
            hold(&stream, &handle, &has_ended);
            assert!(has_ended(), "the wait never ended");
            let posted = sub.try_recv_event().ok()?;
            posted.value().as_value().and_then(|v| v.to_f64())
        })
    }

    /// `readData`'s post of VAL.
    fn post_val(stream: &Stream) {
        stream.shared.posts.lock().push(DevicePost {
            field: "VAL",
            mask: EventMask::VALUE,
            value: EpicsValue::Long(5),
        });
    }

    /// The `@init` run's finish.
    fn finish_init(stream: &Stream) {
        let core = stream.lock.lock();
        core.flags.set(core.flags.get() | INIT_RUN);
        core.hooks.protocol_start_hook(&core);
        core.hooks
            .protocol_finish_hook(&core, ProtocolResult::Success);
    }

    /// An `@init` run a bus callback finishes holding the record ends
    /// `initHookAtIocRun`'s wait only once its `readData` posts are out, as
    /// C's do before `protocolFinishHook` signals `initDone`
    /// (`StreamEpics.cc:1026-1029`): a put after `iocRun` cannot post first.
    #[test]
    fn an_init_runs_wait_ends_after_its_posts() {
        let posted = posted_by_the_init_wait_end(|stream, handle, has_ended| {
            stream.shared.with_held(handle, |_| {
                post_val(stream);
                finish_init(stream);
                assert!(!has_ended(), "the wait ended under the hold");
            });
        });
        assert_eq!(posted, Some(5.0));
    }

    /// An `@init` finish in a hold nested in another of the record ends
    /// the wait only once the outer hold has let go and posted.
    #[test]
    fn a_nested_holds_init_finish_waits_for_the_outer_holds_posts() {
        let posted = posted_by_the_init_wait_end(|stream, handle, has_ended| {
            stream.shared.with_held(handle, |_| {
                stream.shared.with_held(handle, |_| finish_init(stream));
                post_val(stream);
                assert!(!has_ended(), "the wait ended under the outer hold");
            });
        });
        assert_eq!(posted, Some(5.0));
    }

    /// `Stream::startTimer` restarts the stream's one timer
    /// (StreamEpics.cc:1066-1072, timer.cpp:65-126): a restarted `wait`
    /// leaves none of the starts it replaced pending.
    #[test]
    fn a_restarted_protocol_timer_keeps_one_pending_expiry() {
        let stream = Stream::new("timer", RecordBand::default(), None, Arc::new(NoRecordType));
        let core = stream.lock.lock();
        core.hooks.start_timer(&core, 1_000_000);
        let held = Arc::weak_count(&stream.shared);
        for _ in 0..1000 {
            core.hooks.start_timer(&core, 1_000_000);
        }
        assert_eq!(
            Arc::weak_count(&stream.shared),
            held,
            "a superseded start is still pending"
        );
    }

    /// Boundary: a `wait` started after the fire and before the run it
    /// requested. That expiry was the replaced wait's, so its run never
    /// reaches `timerCallback`, which here, with no wait pending, would
    /// complain.
    #[test]
    fn a_start_after_the_fire_revokes_its_expiry() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use epics_base_rs::runtime::task::spawn_background;
        let budget = fact_budget::FACT_BUDGET;
        let capture = crate::error::capture_process_stderr();
        let stream = Stream::new("timer", RecordBand::default(), None, Arc::new(NoRecordType));
        let band = stream.shared.band.priority();
        background_arm();
        let (started_tx, started) = mpsc::channel();
        let (release, held) = mpsc::channel::<()>();
        drop(spawn_background(band, async move {
            started_tx.send(()).unwrap();
            let _ = held.recv();
        }));
        started.recv_timeout(budget).unwrap();
        let core = stream.lock.lock();
        core.hooks.start_timer(&core, 1);
        let fired_by = epics_libcom_rs::runtime::time::deadline_from_now(budget);
        while !stream.shared.timer.is_queued() {
            assert!(
                std::time::Instant::now() < fired_by,
                "the timer never fired"
            );
            std::thread::yield_now();
        }
        core.hooks.start_timer(&core, 1_000_000);
        drop(core);
        let (ran_tx, ran) = mpsc::channel();
        drop(spawn_background(band, async move {
            ran_tx.send(()).unwrap();
        }));
        release.send(()).unwrap();
        ran.recv_timeout(budget).unwrap();
        let printed = String::from_utf8_lossy(&capture.take()).into_owned();
        assert!(!printed.contains("timerCallback"), "{printed:?}");
    }

    #[test]
    #[should_panic(expected = "a record lent on two threads at once")]
    fn a_lend_while_another_thread_has_the_slot_panics() {
        let slot = RecordSlot::default();
        let (mut a, mut b) = (AiRecord::default(), AiRecord::default());
        let (mut ca, mut cb) = (CommonFields::default(), CommonFields::default());
        slot.lend_borrowed(&mut a, &mut ca, || {
            std::thread::scope(|s| {
                let lent = s.spawn(|| slot.lend_borrowed(&mut b, &mut cb, || ()));
                if let Err(panic) = lent.join() {
                    epics_base_rs::runtime::background::facility::resume(panic);
                }
            })
        });
    }
}
