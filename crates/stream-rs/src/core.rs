//! `StreamCore.h` / `StreamCore.cc`: the protocol engine, a client of both
//! the protocol parser and a bus, and the boundary to the record layer
//! that subclasses it (`StreamEpics`'s `Stream`).
//!
//! C's `StreamCore` is a base class whose protected members the record
//! layer reads and writes, and whose virtual methods it implements. Here
//! [`StreamCore`] holds those members and the record layer's
//! [`StreamCoreHooks`] implementation, and every hook is handed the core.
//! The core sits in a [`StreamCoreLock`], C's recursive `lockMutex`: a bus
//! may call back from inside a request, on the requesting thread, so the
//! members are cells and no borrow of one is held across a bus or hook call.
//!
//! The hooks, C's virtual methods:
//!
//! - `get_field_address(fieldname)`: for `%(FIELD)` formats, the field's
//!   address, `None` when there is no such field. C appends the address
//!   structure to the compiled code; here the code carries its index into
//!   the addresses its [`Code`] holds, and the core hands the address back
//!   to `format_value` / `match_value`.
//! - `format_value(format, fieldaddress)`: take the value from the field
//!   (or the default location for `format.type_`) and print it with the
//!   matching `print_value_*`, once per element of an array (the separator
//!   is added by the core).
//! - `match_value(format, fieldaddress)`: scan with the matching
//!   `scan_value_*` and store the value, moving `consumed_input` past it;
//!   for arrays, once per element until a scan fails (the separator is
//!   matched by the core).
//! - `start_timer` (answered with [`StreamCoreLock::timer_callback`]),
//!   `execute` (answered with [`StreamCoreLock::exec_callback`]), and the
//!   start / input / finish hooks.
//!
//! The record layer keeps C's list of all streams (`first` / `next`): only
//! its reports and reload walk it.

use std::cell::{Cell, RefCell};
use std::collections::VecDeque;
use std::io::Write;
use std::num::NonZeroU64;
use std::ops::Range;
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU64, Ordering};
use std::sync::{Arc, Weak};
use std::time::{Duration, Instant};

use epics_libcom_rs::cfmt::CFloat;
use parking_lot::{ReentrantMutex, ReentrantMutexGuard};

use crate::buffer::StreamBuffer;
use crate::bus::{self, BusInterface, ClientBus, ReadInput, Released, StreamIoStatus};
use crate::cmsg;
use crate::converter::{self, ESC, Wants};
use crate::cstr::{CPtr, c_isspace};
use crate::debug;
use crate::error::{AnsiMode, Ch, ansi_escape, stream_error, stream_error_at};
use crate::format::{
    COMPARE_FLAG, DEFAULT_FLAG, DOUBLE_FORMAT, ENUM_FORMAT, FIX_WIDTH_FLAG, NEEDS_ORIGINAL_FORMAT,
    PSEUDO_FORMAT, SIGNED_FORMAT, SKIP_FLAG, STREAM_FORMAT_TYPE_STR, STRING_FORMAT, StreamFormat,
    UNSIGNED_FORMAT,
};
use crate::protocol::{self, FormatType, Protocol, codes};

/// `streamErrorDeadTime`: seconds in which repeated timeout errors of a
/// stream are counted instead of printed.
pub static STREAM_ERROR_DEAD_TIME: AtomicI32 = AtomicI32::new(0);

// Flags: 0x00FFFFFF reserved for StreamCore
pub const NONE: u64 = 0x0000;
pub const IGNORE_EXTRA_INPUT: u64 = 0x0001;
pub const INIT_RUN: u64 = 0x0002;
pub const ASYNC_MODE: u64 = 0x0004;
pub const GOT_VALUE: u64 = 0x0008;
pub const BUS_OWNER: u64 = 0x0010;
pub const SEPARATOR: u64 = 0x0020;
pub const SCAN_TRIED: u64 = 0x0040;
pub const ACCEPT_INPUT: u64 = 0x0100;
pub const ACCEPT_EVENT: u64 = 0x0200;
pub const LOCK_PENDING: u64 = 0x0400;
pub const WRITE_PENDING: u64 = 0x0800;
pub const WAIT_PENDING: u64 = 0x1000;
pub const ABORTED: u64 = 0x2000;
pub const BUS_PENDING: u64 = LOCK_PENDING | WRITE_PENDING | WAIT_PENDING;
pub const CLEAR_ON_START: u64 = INIT_RUN
    | ASYNC_MODE
    | GOT_VALUE
    | ABORTED
    | SEPARATOR
    | SCAN_TRIED
    | ACCEPT_INPUT
    | ACCEPT_EVENT
    | BUS_PENDING;

/// `ENUM(ProtocolResult, ...)`
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProtocolResult {
    Success,
    LockTimeout,
    WriteTimeout,
    ReplyTimeout,
    ReadTimeout,
    ScanError,
    FormatError,
    Abort,
    Fault,
    Offline,
}

impl ProtocolResult {
    /// `toStr`
    pub fn to_str(self) -> &'static str {
        match self {
            Self::Success => "Success",
            Self::LockTimeout => "LockTimeout",
            Self::WriteTimeout => "WriteTimeout",
            Self::ReplyTimeout => "ReplyTimeout",
            Self::ReadTimeout => "ReadTimeout",
            Self::ScanError => "ScanError",
            Self::FormatError => "FormatError",
            Self::Abort => "Abort",
            Self::Fault => "Fault",
            Self::Offline => "Offline",
        }
    }
}

/// `ENUM(StartMode, ...)`
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StartMode {
    StartNormal,
    StartInit,
    StartAsync,
}

impl StartMode {
    /// `toStr`
    pub fn to_str(self) -> &'static str {
        match self {
            Self::StartNormal => "StartNormal",
            Self::StartInit => "StartInit",
            Self::StartAsync => "StartAsync",
        }
    }
}

/// `ENUM(Commands, ...)`: the first byte of each compiled command.
pub mod commands {
    pub const END: u8 = 0;
    pub const IN: u8 = 1;
    pub const OUT: u8 = 2;
    pub const WAIT: u8 = 3;
    pub const EVENT: u8 = 4;
    pub const EXEC: u8 = 5;
    pub const CONNECT: u8 = 6;
    pub const DISCONNECT: u8 = 7;

    /// `toStr`
    pub fn to_str(c: u8) -> &'static str {
        match c {
            END => "end",
            IN => "in",
            OUT => "out",
            WAIT => "wait",
            EVENT => "event",
            EXEC => "exec",
            CONNECT => "connect",
            DISCONNECT => "disconnect",
            _ => "invalid",
        }
    }
}
use commands::*;

/// StreamCore's virtual methods, implemented by the record layer. Each is
/// called with the core's lock held.
pub trait StreamCoreHooks: Send + Sized + 'static {
    /// What a `%(FIELD)` format names (C's `DBADDR`).
    type FieldAddress: Send + Sync + 'static;
    /// What a matchValue that ends in a put the record layer makes outside
    /// the core keeps for its status ([`ValueMatch::Put`]).
    type LinkPut: Send;
    fn protocol_start_hook(&self, _core: &StreamCore<Self>) {}
    fn input_hook(&self, _core: &StreamCore<Self>, _input: &[u8]) {}
    fn protocol_finish_hook(&self, _core: &StreamCore<Self>, _result: ProtocolResult) {}
    /// Whether the record has taken the last run's result, so that an
    /// `@init` a new connection is owed may run on its own.
    fn idle(&self, _core: &StreamCore<Self>) -> bool {
        true
    }
    /// Whether the record's process sends its value, and an `in` that stores
    /// in `field`, or in the record's value, could read over it.
    fn reads_over(&self, _core: &StreamCore<Self>, _field: Option<&Self::FieldAddress>) -> bool {
        false
    }
    fn start_timer(&self, core: &StreamCore<Self>, timeout_ms: u64);
    fn format_value(
        &self,
        core: &StreamCore<Self>,
        format: &StreamFormat,
        fieldaddress: Option<&Self::FieldAddress>,
    ) -> bool;
    fn match_value(
        &self,
        core: &StreamCore<Self>,
        format: &StreamFormat,
        fieldaddress: Option<&Self::FieldAddress>,
    ) -> ValueMatch<Self::LinkPut>;
    /// Whether [`Self::match_value`] would take the input, consumed like
    /// there: nothing else is changed. The default is for one that takes any
    /// value of `format`.
    fn takes_value(
        &self,
        core: &StreamCore<Self>,
        format: &StreamFormat,
        _fieldaddress: Option<&Self::FieldAddress>,
    ) -> bool {
        core.skip_values(format, 1, 40)
    }
    /// The rest of a matchValue that ended in [`ValueMatch::Put`], given the
    /// put's `status` ([`Entry::LinkPut`]): whether the value matched.
    fn link_put_done(&self, core: &StreamCore<Self>, put: Self::LinkPut, status: i32) -> bool;
    /// `entry` came while the run is suspended at a put: to run after its
    /// [`Entry::LinkPut`], each once and in order, holding what an entry
    /// holds. The core is locked.
    fn put_off(&self, entry: bus::DriverCallback);
    /// `execute`: start the `exec` command in `core.output_line`. The
    /// default is C's: not supported.
    fn execute(&self, core: &StreamCore<Self>) -> bool {
        stream_error(&cmsg!(
            core.name(),
            b": Command 'exec' not implemented on this system\n"
        ));
        false
    }
    /// `getFieldAddress`, for the parser.
    fn get_field_address(
        &self,
        core: &StreamCore<Self>,
        fieldname: &[u8],
    ) -> Option<Self::FieldAddress>;
    /// `priority`, for the bus's queue.
    fn priority(&self, _core: &StreamCore<Self>) -> i64 {
        0
    }
    /// `interruptAccept`, for the bus's asynchronous input.
    fn interrupt_accept(&self, core: &StreamCore<Self>) -> bool;
}

/// What [`StreamCoreHooks::match_value`] made of a format.
pub enum ValueMatch<P> {
    /// C's `true`: the value matched, its input consumed.
    Matched,
    /// C's `false`.
    Failed,
    /// The value goes to a put C makes inside matchValue, which the record
    /// layer makes holding neither the record nor the core: the run waits
    /// for its status ([`Entry::LinkPut`]).
    Put(P),
}

/// `class MutexLock`: the core, locked.
pub type MutexLock<'a, H> = ReentrantMutexGuard<'a, StreamCore<H>>;

/// A [`StreamCore`] behind C's recursive `lockMutex`. The bus is given a
/// [`Weak`] to this, and the record layer's timer and `exec` answer here.
pub struct StreamCoreLock<H: StreamCoreHooks> {
    me: Weak<Self>,
    core: ReentrantMutex<StreamCore<H>>,
    gate: Option<EntryGate<H>>,
    driver_gate: Option<Arc<dyn DriverGate>>,
    /// The core's, for a driver's thread, which does not wait for the core.
    in_terminator_defined: Arc<AtomicBool>,
    accepts_input: Arc<AtomicBool>,
    owner: Arc<RunOwner>,
}

/// An entry into the core from outside it, each a StreamCore method that
/// takes the lock in C: a bus callback, the record layer's timer expiring,
/// or its `exec` command finishing.
#[derive(Clone, Copy, Debug)]
pub enum Entry<'a> {
    Lock(StreamIoStatus),
    Write(StreamIoStatus),
    Read(StreamIoStatus, ReadInput<'a>),
    Event(StreamIoStatus),
    Connect(StreamIoStatus),
    Disconnect(StreamIoStatus),
    /// The device connected, or was lost, and no command of the run asked for
    /// it: of no run ([`bus::Client::async_connect_callback`]).
    AsyncConnect(StreamIoStatus),
    AsyncDisconnect,
    Timer,
    Exec(StreamIoStatus),
    /// The status of the put a suspended run waits for, 0 for success.
    LinkPut(i32),
    /// The bus's timer expired ([`bus::Client::timer_expired`]).
    BusTimer(&'a bus::Expiry),
}

/// Input that waits for an `in`: `input_buffer`, `unparsed_input`,
/// `ended_input`, `old_input`, `rest` and `ages` of [`StreamCore`].
#[derive(Default)]
struct KeptInput {
    /// Input was lost before it.
    lost: bool,
    old: bool,
    buffer: StreamBuffer,
    status: Option<StreamIoStatus>,
    ended: usize,
    rest: bool,
    ages: Ages,
}

/// The parts an input came in.
enum Ages {
    /// A timeout ends it: since when the first and the later ones wait. The
    /// time an `in` waits for more of it is the device's and does not count.
    Since(Instant, Vec<Part>),
    /// It has an end of its own.
    Parts {
        /// Where the last one begins, below 0 if that is taken off.
        last: isize,
        /// Behind how much of it the port was silent, while an `@init` had it.
        silences: Vec<usize>,
    },
}

impl Default for Ages {
    fn default() -> Self {
        Self::Parts {
            last: 0,
            silences: Vec::new(),
        }
    }
}

#[derive(Clone, Copy)]
struct Part {
    /// Where it begins. One at the end of the input is its terminator, which
    /// the input is without.
    from: usize,
    since: Instant,
}

impl Ages {
    /// More came behind the first `from` bytes.
    fn go_on(&mut self, from: usize, came: impl FnOnce() -> Instant) {
        let (since, later) = match self {
            Self::Since(since, later) => (since, later),
            Self::Parts { last, .. } => {
                *last = from as isize;
                return;
            }
        };
        let came = came();
        let last = later.last().map_or(*since, |part| part.since);
        // parts as good as together are one, or there is no end of them
        if came.duration_since(last) < MAX_LAG / 32 {
            return;
        }
        let old = later.partition_point(|part| came.duration_since(part.since) >= MAX_LAG);
        later.drain(..old);
        later.push(Part { from, since: came });
    }

    /// `input` goes on behind the first `from` bytes.
    fn join(&mut self, from: usize, input: &Self, now: impl FnOnce() -> Instant) {
        self.go_on(from, || match input {
            Self::Since(since, _) => *since,
            Self::Parts { .. } => now(),
        });
        if let (Self::Parts { last, .. }, Self::Parts { last: begins, .. }) = (self, input) {
            *last += begins;
        }
    }

    /// The first `size` bytes are taken off.
    fn take_off(&mut self, size: usize) {
        match self {
            Self::Since(since, later) => {
                let begun = later.partition_point(|part| part.from <= size);
                if let Some(first) = later.drain(..begun).next_back() {
                    *since = first.since;
                }
                for part in later {
                    part.from -= size;
                }
            }
            Self::Parts { last, silences } => {
                *last -= size as isize;
                silences.retain_mut(|silence| {
                    let left = *silence > size;
                    *silence = silence.saturating_sub(size);
                    left
                });
            }
        }
    }

    fn silent_behind(&mut self, size: usize) {
        if let Self::Parts { silences, .. } = self
            && silences.last().is_none_or(|last| *last < size)
        {
            silences.push(size);
        }
    }

    fn silences(&self) -> &[usize] {
        match self {
            Self::Since(..) => &[],
            Self::Parts { silences, .. } => silences,
        }
    }

    /// The first `text` bytes are left, the end of which goes up to `line`.
    fn cut_off(&mut self, text: usize, line: usize) {
        match self {
            Self::Since(..) if line == 0 => *self = Self::default(),
            Self::Since(_, later) => {
                later.retain(|part| part.from < line);
                for part in later {
                    part.from = part.from.min(text);
                }
            }
            Self::Parts { silences, .. } => silences.retain(|silence| *silence <= text),
        }
    }

    /// An `in` waited from `stands` on for what `came`.
    fn stood(&mut self, stands: Instant, came: Instant) {
        let Self::Since(since, later) = self else {
            return;
        };
        let stood = came.duration_since(stands);
        let later = later.iter_mut().map(|part| &mut part.since);
        for since in std::iter::once(since).chain(later) {
            *since = since
                .checked_add(stood)
                .map_or(came, |since| since.min(came));
        }
    }

    /// Whether what ends at `end` waits for [`MAX_LAG`]; `None`: the last.
    fn is_old(&self, end: Option<usize>) -> bool {
        let Self::Since(since, later) = self else {
            return false;
        };
        let is_old = |since: Instant| since.elapsed() >= MAX_LAG;
        let mut later = later.iter();
        let part = later.rfind(|part| end.is_none_or(|end| part.from < end));
        is_old(*since) && part.is_none_or(|part| is_old(part.since))
    }

    fn size(&self) -> usize {
        match self {
            Self::Since(_, later) => later.capacity() * size_of::<Part>(),
            Self::Parts { silences, .. } => silences.capacity() * size_of::<usize>(),
        }
    }
}

/// Whether a record has left out input and goes on at the newest.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Late {
    No,
    Yes,
    /// Its `in` is at the bus since, which is to tell whether it waits.
    Asks,
}

impl KeptInput {
    fn size(&self) -> usize {
        size_of::<Self>() + self.buffer.capacity() + self.ages.size()
    }

    /// Takes off what came before the first silence in it.
    fn split_at_silence(&mut self) -> Option<Self> {
        let size = *self.ages.silences().first()?;
        self.ages.take_off(size);
        let mut later = Self::default();
        if size < self.buffer.length() {
            later.old = self.old;
            later.buffer = StreamBuffer::from_bytes(&self.buffer.bytes()[size..]);
            later.status = self.status.replace(StreamIoStatus::StreamIoSuccess);
            later.ended = std::mem::take(&mut self.ended);
            later.ages = std::mem::take(&mut self.ages);
        }
        let mut first = std::mem::replace(self, later);
        first.buffer.truncate(size as isize);
        Some(first)
    }

    /// More comes behind it, so a line begun that a new connection has ended
    /// is no input.
    fn drop_ended_line(&mut self) {
        let ended = std::mem::take(&mut self.ended);
        if ended > 0 {
            let left = self.buffer.length().saturating_sub(ended);
            self.buffer.truncate(left as isize);
            self.ages.cut_off(left, left);
            if left == 0 {
                (self.status, self.rest) = (None, false);
            }
        }
    }

    /// It needs no timeout to end, nor has it a new connection, nor was any
    /// lost before it.
    fn is_whole(&self) -> bool {
        use StreamIoStatus::{StreamIoEnd, StreamIoTimeout};
        !self.lost && self.ended == 0 && matches!(self.status, Some(StreamIoEnd | StreamIoTimeout))
    }
}

/// The input behind the one in `input_buffer`, in order.
#[derive(Default)]
struct InputBehind {
    inputs: VecDeque<KeptInput>,
    size: usize,
    /// No more is kept until half of it is taken.
    full: bool,
}

impl InputBehind {
    fn push_front(&mut self, input: KeptInput) {
        self.size += input.size();
        self.inputs.push_front(input);
    }

    fn push_back(&mut self, input: KeptInput) {
        self.size += input.size();
        self.inputs.push_back(input);
    }

    /// `input` came behind all of these.
    fn add(&mut self, input: KeptInput) {
        if let Some(mut last) = self.pop_back() {
            last.drop_ended_line();
            if last.lost || last.status.is_some() {
                self.push_back(last);
            }
        }
        self.push_back(input);
    }

    fn pop_back(&mut self) -> Option<KeptInput> {
        let last = self.inputs.pop_back()?;
        self.size -= last.size();
        Some(last)
    }

    fn pop_front(&mut self) -> Option<KeptInput> {
        let next = self.inputs.pop_front()?;
        self.size -= next.size();
        Some(next)
    }

    /// Whether it is full now, with `kept` bytes waiting for an `in`, and
    /// whether it was before.
    fn fills(&mut self, kept: usize, limit: usize) -> (bool, bool) {
        let was = self.full;
        self.full = self.is_full(kept, limit);
        (self.full, was)
    }

    fn is_full(&self, kept: usize, limit: usize) -> bool {
        kept >= if self.full { limit / 2 } else { limit }
    }
}

/// What an I/O Intr record keeps over the `@init` of a new connection, which
/// is through with it. The time since is not the record's.
struct Aside {
    inputs: InputBehind,
    since: Instant,
    /// The line begun last there, whose rest is skipped.
    cut: Option<CutLine>,
}

impl Aside {
    fn now() -> Self {
        Self {
            inputs: InputBehind::default(),
            since: Instant::now(),
            cut: None,
        }
    }
}

/// An `in` of the `@init` that an I/O Intr record waits behind.
#[derive(Clone, Copy)]
struct Asks {
    since: Instant,
    /// A read for it has brought what did not end it.
    read: bool,
    /// Input came that was no answer to it.
    refused: bool,
}

impl Asks {
    fn waited(&self) -> u64 {
        self.since.elapsed().as_millis() as u64
    }
}

/// What the input kept for a record may take, in bytes. The line that reaches
/// it is kept whole.
pub(crate) const INPUT_SIZE: usize = 1 << 20;

/// The longest input an `in` waits for, in bytes, and what is kept of input
/// that has to be read in order, where `MaxInput` is not larger.
const LONGEST_INPUT: usize = if cfg!(target_os = "rtems") {
    8 << 20
} else {
    64 << 20
};

/// How long input waits for its turn before an I/O Intr record goes on at the
/// newest.
const MAX_LAG: Duration = Duration::from_secs(1);

/// How many lines an `in` is let read on over in a try. It gets more once it
/// has read half of them, within the bounds of [`look_far`].
const LOOK_AHEAD: usize = 64;

/// What the tries from the lines of a piece may still read in more than
/// [`LOOK_AHEAD`] lines, so that they take no more time than its length does.
/// A try that needs more ends the search: a match behind it could be a part of
/// what it reads.
struct Far {
    bytes: usize,
    /// A regex has looked on like this in all that is left, for nothing: it
    /// finds no more from a line behind.
    vain: LooksOn,
}

fn look_far(piece: usize) -> Far {
    Far {
        bytes: INPUT_SIZE.saturating_add(piece.saturating_mul(16)),
        vain: LooksOn::No,
    }
}

/// How a regex that finds no match in the input line goes on behind it.
#[derive(Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord)]
enum LooksOn {
    #[default]
    No,
    /// Its match may begin there.
    Begin,
    /// Its match has begun where it began to read.
    Rest,
}

/// A line whose rest is skipped up to its end.
struct CutLine {
    /// What has come of it, or of its terminator.
    line: StreamBuffer,
    /// None of it was lost, `MaxInput` tells its end too.
    counted: bool,
    /// The bytes that runs which had asked for their input have skipped, since
    /// the last that ended for it.
    skipped: usize,
}

/// Where the line that begins at `from` ends, if it has come whole.
fn line_end(
    buffer: &StreamBuffer,
    from: usize,
    terminator: &[u8],
    longest: usize,
) -> Option<usize> {
    let end = if terminator.is_empty() {
        -1
    } else {
        buffer.find(terminator, from as isize)
    };
    if end >= 0 && end as usize - from <= longest {
        Some(end as usize + terminator.len())
    } else {
        (buffer.length() - from >= longest).then(|| from + longest)
    }
}

/// The run an [`Entry`] belongs to: the one in progress when it was made,
/// none between runs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RunId(Option<NonZeroU64>);

/// The run the entries made now belong to, which the core sets under its
/// lock and an entry reads outside it.
#[derive(Default)]
struct RunOwner {
    run: AtomicU64,
}

impl RunOwner {
    fn now(&self) -> RunId {
        RunId(NonZeroU64::new(self.run.load(Ordering::Acquire)))
    }

    fn set(&self, run: RunId) {
        self.run
            .store(run.0.map_or(0, NonZeroU64::get), Ordering::Release);
    }

    /// Whether `run` has ended; no run never does.
    fn has_ended(&self, run: RunId) -> bool {
        run.0.is_some() && run != self.now()
    }
}

/// The record starts an I/O Intr run again as soon as one ends, C without a
/// pause for as long as the port refuses its request.
const REFUSED_PAUSE_MS: u64 = 1000;

/// Where the run stands between entries.
enum RunState<P> {
    /// As its flags and command say.
    Running,
    /// In matchInput, at a put the record layer makes outside the core
    /// ([`ValueMatch::Put`]): only that put's [`Entry::LinkPut`] goes on
    /// from here.
    Suspended(Suspension<P>),
    /// An I/O Intr run whose command was refused before it heard anything: it
    /// ends with this after [`REFUSED_PAUSE_MS`], or as the bus connects.
    Refused(ProtocolResult),
}

/// Whether the connection is a new one whose `@init` has not started.
#[derive(Clone, Copy, PartialEq, Eq)]
enum InitOwed {
    No,
    Now,
    /// It was, and is closed again: the next one is, whoever opens it.
    AtConnect,
}

/// What the loss of its connection does to an `@init`: the next connection has
/// its own, but one whose forerunner went that way goes on, as C's does, and is
/// that of the connection that comes up under it, however it ends. The device
/// may drop the link for what the `@init` itself sends.
#[derive(Clone, Copy, PartialEq, Eq)]
enum InitLoss {
    No,
    Lost,
    /// The `@init` before this one lost its connection.
    Again,
    /// And this one has.
    GoesOn,
}

/// A start that waits for its turn.
#[derive(Clone, Copy)]
struct Start {
    mode: StartMode,
    /// The command it begins at.
    index: usize,
}

impl From<StartMode> for Start {
    fn from(mode: StartMode) -> Self {
        Self { mode, index: 0 }
    }
}

/// Whether the run is the `@init` of a new connection.
#[derive(Clone, Copy)]
enum Reinit {
    No,
    /// It is, and `then` starts at its end.
    Runs {
        then: Option<Start>,
    },
    /// It ends with its connection.
    Lost {
        then: Option<Start>,
    },
}

/// A run's matchInput, stopped at a format whose put it waits for.
struct Suspension<P> {
    /// The format's offset in the running list's code.
    format: usize,
    /// matchInput's `delta` there.
    delta: isize,
    caller: MatchCaller,
    put: P,
}

/// Where a matchInput goes back to once it is done.
#[derive(Clone, Copy)]
enum MatchCaller {
    /// readCallback.
    Read {
        status: StreamIoStatus,
        /// What it was as the input came.
        arrived: StreamIoStatus,
        command_start: usize,
    },
    /// finishProtocol, reparsing the input for a `@mismatch` handler that
    /// starts with `in`.
    Reparse,
}

/// The first bytes of the input.
#[derive(Clone, Copy, Default)]
struct Line {
    text: usize,
    /// With its terminator.
    line: usize,
}

/// The bytes a compiled string holds as they are, `None` for all else.
fn literals(mut code: CPtr<'_>) -> Vec<Option<u8>> {
    let mut literals = Vec::new();
    loop {
        match code.peek() {
            0 => return literals,
            command @ (codes::FORMAT_FIELD | codes::FORMAT) => {
                code.advance(1);
                if command == codes::FORMAT_FIELD {
                    code.advance(code.strlen() + 1);
                    code.advance(2 + u16::from_ne_bytes([code.at(0), code.at(1)]) as usize);
                }
                code.advance(code.strlen() + 1);
                StreamFormat::extract(&mut code);
                literals.push(None);
                continue;
            }
            codes::SKIP | codes::WHITESPACE => literals.push(None),
            ESC => {
                code.advance(1);
                literals.push(Some(code.peek()));
            }
            byte => literals.push(Some(byte)),
        }
        code.advance(1);
    }
}

/// What a dry match says of an input line. One that leaves some of it tells
/// whether it is `over` a line end that the `in` does not spell out.
enum Fit {
    No {
        over: bool,
        /// [`Dry::looks_on`]
        looks_on: LooksOn,
    },
    /// All of it matches; a value read back within the match is `unsure`.
    All { unsure: bool },
    /// It matches and leaves lines behind these unread, `None` if a format
    /// has rewritten it.
    Lines { read: Option<Line>, over: bool },
}

/// What begins at a line of a piece.
enum Begins {
    /// The next input, which is [`StreamCore::one`].
    Input,
    /// A line of something else. A match behind a line end that the `in` has
    /// read `over` is a part of it.
    Other { over: bool },
}

/// The state of a dry match: what a real one does to the record's side.
#[derive(Default)]
struct Dry<'a> {
    /// The fields it has a value for, `None` for the record's own.
    put: Vec<Option<&'a [u8]>>,
    /// It ended at a comparison with such a value.
    unsure: bool,
    /// A format has rewritten the input line.
    rewritten: bool,
    looks_on: LooksOn,
    /// The part of the input line that a format takes, and has no value for.
    refused: Range<usize>,
}

/// How many `terminator`s are spelt out in `literals`, and whether one is at
/// the end.
fn ends_spelt(terminator: &[u8], mut literals: &[Option<u8>]) -> (usize, bool) {
    let mut count = 0;
    while !literals.is_empty() {
        if literals.len() >= terminator.len()
            && terminator.iter().zip(literals).all(|(b, l)| Some(*b) == *l)
        {
            count += 1;
            literals = &literals[terminator.len()..];
            if literals.is_empty() {
                return (count, true);
            }
        } else {
            literals = &literals[1..];
        }
    }
    (count, false)
}

/// The length of the lines of white space that `text` begins with.
fn blank_lines(terminator: &[u8], text: &[u8]) -> usize {
    let mut length = 0;
    for end in memchr::memmem::find_iter(text, terminator) {
        let mut line = text[length..end].iter();
        if !line.all(|&byte| c_isspace(byte as i8 as i32)) {
            break;
        }
        length = end + terminator.len();
    }
    length
}

/// What an input came to.
enum Taken {
    Done,
    /// It is incomplete: the number of bytes to read additionally, -1 when
    /// not known.
    More(isize),
    /// Its `in` starts over: C calls evalIn() there, inside the readCallback()
    /// evalIn() itself calls, once more for each line that does not match.
    Restart,
}

/// What a matchInput came to.
enum Matching<P> {
    Done(bool),
    /// The format at `format` waits for `put`, `delta` there.
    Put {
        format: usize,
        delta: isize,
        put: P,
    },
}

/// How an [`Entry`] from a thread that does not hold the core reaches it:
/// the record layer takes what it must hold before the core (StreamEpics
/// takes the record), then calls [`StreamCoreLock::dispatch`].
pub type EntryGate<H> =
    Box<dyn Fn(&StreamCoreLock<H>, RunId, Entry<'_>) -> isize + Send + Sync + 'static>;

/// How a bus driver's callback reaches the core. Its thread may hold the
/// port, which the holder of the record or the core may be waiting for, so
/// neither call waits for either.
pub(crate) trait DriverGate: Send + Sync {
    /// `interruptAccept`
    fn interrupt_accept(&self) -> bool;
    /// `callback`, for the record's next hold to run by
    /// [`StreamCoreLock::dispatch_driver`]; given back with no record to
    /// hold.
    fn deliver(&self, callback: bus::DriverCallback) -> Option<bus::DriverCallback>;
}

impl<H: StreamCoreHooks> StreamCoreLock<H> {
    /// `StreamCore()` for the stream `name` (C's `streamname`, which the
    /// record layer sets to the record name). `hooks` is given the handle
    /// the record layer's timer and `exec` callbacks answer to.
    pub fn new(name: &str, hooks: impl FnOnce(&Weak<Self>) -> H) -> Arc<Self> {
        Self::build(name, hooks, None, None)
    }

    /// [`Self::new`] with every [`Entry`] from another thread passed
    /// through `gate`.
    pub fn new_gated(
        name: &str,
        hooks: impl FnOnce(&Weak<Self>) -> H,
        gate: EntryGate<H>,
    ) -> Arc<Self> {
        Self::build(name, hooks, Some(gate), None)
    }

    /// `gate` for the entries of other threads, `driver_gate` for the bus
    /// driver's callbacks among them.
    pub(crate) fn build(
        name: &str,
        hooks: impl FnOnce(&Weak<Self>) -> H,
        gate: Option<EntryGate<H>>,
        driver_gate: Option<Arc<dyn DriverGate>>,
    ) -> Arc<Self> {
        let owner = Arc::new(RunOwner::default());
        Arc::new_cyclic(|me| {
            let core = StreamCore::new(name, hooks(me), owner.clone());
            Self {
                me: me.clone(),
                in_terminator_defined: core.in_terminator_defined.clone(),
                accepts_input: core.accepts_input.clone(),
                core: ReentrantMutex::new(core),
                gate,
                driver_gate,
                owner,
            }
        })
    }

    /// `entry`, made now.
    fn enter(&self, entry: Entry<'_>) -> isize {
        self.enter_as(self.owner.now(), entry)
    }

    fn enter_as(&self, run: RunId, entry: Entry<'_>) -> isize {
        match &self.gate {
            // A bus answering inside a request, on the requesting thread,
            // is behind the gate already.
            Some(gate) if !self.core.is_owned_by_current_thread() => gate(self, run, entry),
            _ => self.dispatch(run, entry),
        }
    }

    /// Run `entry` on the core, the lock taken; nothing when the protocol
    /// was aborted or `run` has ended, but for the bus's timer. C tests
    /// `Aborted` before it takes the lock; here the flags are read under it,
    /// as they are only shared through it. The gate can wait out the end of
    /// `run` and the start of the next, which C's window
    /// (AsynDriverInterface.cc:930 to StreamCore.cc:961) is too short for.
    ///
    /// C makes the put of [`ValueMatch::Put`] holding the core. No thread
    /// may wait here for a run suspended at one, as the put may need it.
    pub fn dispatch(&self, run: RunId, entry: Entry<'_>) -> isize {
        self.entered(|core| (self.dispatch_locked(core, run, entry), true))
    }

    /// `f` on the core, the lock taken, and then what is to start behind the
    /// run it ended; within another entry that is for the outer one, and `f`
    /// that did nothing has none.
    fn entered<R>(&self, f: impl FnOnce(&StreamCore<H>) -> (R, bool)) -> R {
        let nested = self.core.is_owned_by_current_thread();
        let core = self.lock();
        let (answer, acted) = f(&core);
        if acted && !nested {
            core.start_next();
        }
        answer
    }

    fn dispatch_locked(&self, core: &StreamCore<H>, run: RunId, entry: Entry<'_>) -> isize {
        // the bus's timer runs whatever became of the run, as C's does; the
        // callbacks it makes are tested as they come in
        let bus_timer = matches!(entry, Entry::BusTimer(_));
        if !bus_timer && (core.has(ABORTED) || self.owner.has_ended(run)) {
            match entry {
                Entry::AsyncConnect(_) => core.owe_init(),
                Entry::AsyncDisconnect => core.owe_at_connect(),
                Entry::Read(status, input) => core.refuse_input(status, input.bytes()),
                _ => {}
            }
            return 0;
        }
        match entry {
            Entry::LinkPut(status) => core.link_put_callback(status),
            // only its put's status takes a suspended run on
            _ if core.suspended() => core.hooks.put_off(self.put_off(core, run, entry)),
            Entry::Lock(status) => core.lock_callback(status),
            Entry::Write(status) => core.write_callback(status),
            Entry::Read(status, input) => return core.read_callback(status, input),
            Entry::Event(status) => core.event_callback(status),
            Entry::Connect(status) => core.connect_callback(status),
            Entry::Disconnect(status) => core.disconnect_callback(status),
            Entry::AsyncConnect(status) => core.async_connect_callback(status),
            Entry::AsyncDisconnect => core.async_disconnect_callback(),
            Entry::Timer => core.timer_callback(),
            Entry::Exec(status) => core.exec_callback(status),
            Entry::BusTimer(expire) => expire.run(),
        }
        0
    }

    /// `entry` of `run` for [`StreamCoreHooks::put_off`]. The bus has its
    /// answer by then, 0: the `in` after the put asks it to read.
    fn put_off(&self, core: &StreamCore<H>, run: RunId, entry: Entry<'_>) -> bus::DriverCallback {
        let me = self.me.clone();
        let enter = move |entry: Entry<'_>| {
            if let Some(me) = me.upgrade() {
                me.dispatch(run, entry);
            }
        };
        let entry: Entry<'static> = match entry {
            Entry::Read(status, input) => {
                let size = input.bytes().len();
                let input = input.to_owned();
                let mut callback = bus::DriverCallback::input(move || {
                    enter(Entry::Read(status, input.as_input()));
                    false
                })
                .holding(size);
                callback.called = Some(core.came());
                return callback;
            }
            Entry::BusTimer(expire) => {
                let expire = expire.clone();
                return bus::DriverCallback::event(move || enter(Entry::BusTimer(&expire)));
            }
            Entry::Lock(status) => Entry::Lock(status),
            Entry::Write(status) => Entry::Write(status),
            Entry::Event(status) => Entry::Event(status),
            Entry::Connect(status) => Entry::Connect(status),
            Entry::Disconnect(status) => Entry::Disconnect(status),
            Entry::AsyncConnect(status) => Entry::AsyncConnect(status),
            Entry::AsyncDisconnect => Entry::AsyncDisconnect,
            Entry::Timer => Entry::Timer,
            Entry::Exec(status) => Entry::Exec(status),
            Entry::LinkPut(status) => Entry::LinkPut(status),
        };
        bus::DriverCallback::event(move || enter(entry))
    }

    /// What takes the place of lost input.
    pub(crate) fn gap(&self) -> bus::DriverCallback {
        let me = self.me.clone();
        bus::DriverCallback::new(bus::DriverCallbackKind::Gap, move || {
            if let Some(me) = me.upgrade() {
                me.lock().input_lost();
            }
            Some(false)
        })
    }

    /// `last` of the input lost: its end tells whether what comes next begins
    /// a line; one step with the skip, or a run that starts then would take it.
    pub(crate) fn gap_end(&self, mut last: bus::DriverCallback) -> bus::DriverCallback {
        let me = self.me.clone();
        let (size, unsent) = (last.size, last.unsent);
        let mut begins = true;
        bus::DriverCallback::new(bus::DriverCallbackKind::GapEnd, move || {
            if std::mem::take(&mut begins)
                && !me.upgrade().is_some_and(|me| me.lock().skip_cut_line())
            {
                return Some(false);
            }
            last.take_step()
        })
        .holding(size)
        .unsent(unsent)
    }

    /// One step of a bus driver's callback on the core, whether another is
    /// left; `None` while it rests, or none run with the run suspended.
    pub(crate) fn dispatch_driver(&self, driver: &mut bus::DriverCallback) -> Option<bool> {
        self.entered(|core| {
            if core.suspended() {
                return (None, false);
            }
            // the time behind an owed `@init` is not the record's, as in `Aside`
            core.driver_called
                .set(driver.called.filter(|_| !driver.paused));
            core.unsent.set(driver.unsent);
            let left = self.step(driver);
            core.unsent.set(false);
            core.driver_called.set(None);
            (left, left.is_some())
        })
    }

    /// One step of `driver`, see its `take_step`, and the silence before and
    /// behind it.
    fn step(&self, driver: &mut bus::DriverCallback) -> Option<bool> {
        if std::mem::take(&mut driver.silence) && self.silence_parts(false) {
            return Some(true);
        }
        let left = driver.take_step();
        self.lock().cut_over.set(false);
        let silent = |silent: &Arc<AtomicBool>| silent.load(Ordering::Acquire);
        if left == Some(false) && driver.silent.as_ref().is_some_and(silent) {
            self.silence_parts(driver.paused);
        }
        left
    }

    /// A silence ends a line, in an entry of its own: the run may be over with
    /// that, or suspended, which is the answer.
    fn silence_parts(&self, paused: bool) -> bool {
        self.lock().silence_ends(paused);
        if !self.lock().is_parted() {
            return false;
        }
        let end = ReadInput::Bytes(&[]);
        self.enter(Entry::Read(StreamIoStatus::StreamIoTimeout, end));
        self.lock().suspended()
    }

    /// `MutexLock lock(this)`
    pub fn lock(&self) -> MutexLock<'_, H> {
        self.core.lock()
    }

    /// `attachBus(busname, addr, param)`: whether a bus is attached, and
    /// the one it replaced, which the caller drops holding neither the
    /// record nor the core.
    pub fn attach_bus(&self, busname: &str, addr: i32, param: &str) -> (bool, Released) {
        let core = self.lock();
        let released = core.release_bus();
        let Some(me) = self.me.upgrade() else {
            return (false, released);
        };
        let client: Arc<dyn bus::Client> = me;
        let Some(bus) = bus::find(&client, busname, addr, param) else {
            stream_error(&cmsg!(
                b"Cannot find a bus named '",
                busname,
                b"' for '",
                core.name(),
                b"'\n"
            ));
            return (false, released);
        };
        let bus = Arc::new(bus);
        debug!(format!(
            "StreamCore::attachBus(busname=\"{busname}\", addr={addr}, param=\"{param}\") businterface={:p}\n",
            Arc::as_ptr(&bus)
        ));
        *core.businterface.borrow_mut() = Some(bus);
        (true, released)
    }

    /// `startProtocol(startMode)`
    pub fn start_protocol(&self, start_mode: StartMode) -> bool {
        self.lock().start_protocol(start_mode)
    }

    /// `timerCallback`: the timer `run` had the record layer start
    /// (`start_timer`) has expired. C's expiry goes to the run it finds.
    pub fn timer_callback(&self, run: RunId) {
        self.enter_as(run, Entry::Timer);
    }

    /// `execCallback(status)`: the command `run` started by `execute` is
    /// done.
    pub fn exec_callback(&self, run: RunId, status: StreamIoStatus) {
        self.enter_as(run, Entry::Exec(status));
    }

    /// The status of the put `run` was suspended at ([`ValueMatch::Put`]).
    pub fn link_put_callback(&self, run: RunId, status: i32) {
        self.enter_as(run, Entry::LinkPut(status));
    }
}

/// The bus callbacks.
impl<H: StreamCoreHooks> bus::Client for StreamCoreLock<H> {
    fn timer_expired(&self, expire: &bus::Expiry) {
        self.enter(Entry::BusTimer(expire));
    }

    fn driver_callback(&self, callback: bus::DriverCallback) {
        // A driver answering inside a request has the core already, C's
        // recursive mutex.
        let here = match &self.driver_gate {
            Some(gate) if !self.in_entry() => gate.deliver(callback),
            _ => Some(callback),
        };
        if let Some(mut callback) = here {
            let unsent = callback.unsent;
            if unsent {
                self.lock().unsent.set(true);
            }
            // what a connection starts begins only behind this entry
            let once = callback.kind == bus::DriverCallbackKind::Connect;
            let mut left = self.step(&mut callback);
            while left == Some(true) && !once {
                left = self.step(&mut callback);
            }
            if unsent {
                self.lock().unsent.set(false);
            }
            if left != Some(false)
                && let Some(gate) = &self.driver_gate
            {
                let _ = gate.deliver(callback);
            }
        }
    }

    fn in_entry(&self) -> bool {
        self.driver_gate.is_none() || self.core.is_owned_by_current_thread()
    }

    fn init_waits(&self) -> bool {
        let core = self.lock();
        core.owes_init() && !core.running()
    }

    fn keeps_input(&self) -> bool {
        self.driver_gate.is_some()
    }

    fn hold(&self, f: &mut dyn FnMut()) {
        let _core = self.lock();
        f()
    }

    fn lock_callback(&self, status: StreamIoStatus) {
        self.enter(Entry::Lock(status));
    }

    fn write_callback(&self, status: StreamIoStatus) {
        self.enter(Entry::Write(status));
    }

    fn read_callback(&self, status: StreamIoStatus, input: ReadInput<'_>) -> isize {
        self.enter(Entry::Read(status, input))
    }

    fn event_callback(&self, status: StreamIoStatus) {
        self.enter(Entry::Event(status));
    }

    fn input_ends(&self) -> bool {
        self.lock().input_ends()
    }

    fn keeps_old_input(&self) -> bool {
        self.lock().aside.borrow().is_some()
    }

    fn hears_end(&self) -> bool {
        self.lock().hears_end()
    }

    fn connect_callback(&self, status: StreamIoStatus) {
        self.enter(Entry::Connect(status));
    }

    fn async_connect_callback(&self, status: StreamIoStatus) {
        self.enter_as(RunId(None), Entry::AsyncConnect(status));
    }

    fn async_disconnect_callback(&self) {
        self.enter_as(RunId(None), Entry::AsyncDisconnect);
    }

    fn disconnect_callback(&self, status: StreamIoStatus) {
        self.enter(Entry::Disconnect(status));
    }

    fn answer(&self, entry: Entry<'_>, current: &dyn Fn() -> bool) -> isize {
        // a run leaves the bus before the next one is `now`
        let run = self.owner.now();
        if !current() {
            return 0;
        }
        self.enter_as(run, entry)
    }

    fn priority(&self) -> i64 {
        let core = self.lock();
        core.hooks.priority(&core)
    }

    fn interrupt_accept(&self) -> bool {
        if let Some(gate) = &self.driver_gate {
            return gate.interrupt_accept();
        }
        let core = self.lock();
        core.hooks.interrupt_accept(&core)
    }

    fn in_terminator_defined(&self) -> bool {
        self.in_terminator_defined.load(Ordering::Relaxed)
    }

    fn accepts_input(&self) -> bool {
        self.accepts_input.load(Ordering::Relaxed)
    }

    fn get_in_terminator(&self) -> Option<Vec<u8>> {
        self.lock().get_in_terminator()
    }

    fn get_out_terminator(&self) -> Option<Vec<u8>> {
        self.lock().get_out_terminator()
    }

    fn name(&self) -> String {
        self.lock().name().to_string()
    }
}

/// A compiled command list (see [`StreamCore::commands`]).
pub type CommandList<A> = RefCell<Arc<Code<A>>>;

/// A compiled command list, with the field addresses its `%(FIELD)`
/// formats name by index. C appends each address to the code itself: a run
/// holding its list holds the addresses its code was compiled with.
pub struct Code<A> {
    buffer: StreamBuffer,
    field_addresses: Arc<[A]>,
    /// [`StreamCoreHooks::reads_over`] holds for an `in` of the list.
    reads_over: bool,
}

impl<A> Code<A> {
    /// The addresses of the protocol the list was compiled with, shared by
    /// its other lists.
    pub fn field_addresses(&self) -> &[A] {
        &self.field_addresses
    }
}

impl<A> Default for Code<A> {
    fn default() -> Self {
        Self {
            buffer: StreamBuffer::new(),
            field_addresses: Arc::new([]),
            reads_over: false,
        }
    }
}

impl<A> std::ops::Deref for Code<A> {
    type Target = StreamBuffer;

    fn deref(&self) -> &StreamBuffer {
        &self.buffer
    }
}

/// The members C's `parse` and `compile` write. [`StreamCore::parse`]
/// writes a copy of the core's ([`StreamCore::installed`]), which nothing
/// runs until [`StreamCore::install`] makes it the core's.
pub struct Parsed<A> {
    protocolname: StreamBuffer,
    ignore_extra_input: bool,
    lock_timeout: u64,
    write_timeout: u64,
    reply_timeout: u64,
    read_timeout: u64,
    poll_period: u64,
    max_input: u64,
    in_terminator_defined: bool,
    out_terminator_defined: bool,
    in_terminator: StreamBuffer,
    out_terminator: StreamBuffer,
    separator: StreamBuffer,
    /// `commands`, `onInit`, `onWriteTimeout`, `onReplyTimeout`,
    /// `onReadTimeout`, `onMismatch`.
    lists: [Arc<Code<A>>; 6],
}

impl<A> Parsed<A> {
    /// The addresses the lists' `%(FIELD)` formats name. A failed compile
    /// leaves the lists after the one it failed in as they were.
    pub fn field_addresses(&self) -> impl Iterator<Item = &A> {
        self.lists.iter().flat_map(|code| code.field_addresses())
    }
}

/// The address a compiled `%(FIELD)` format names: `address` is its index
/// into the addresses of the list it was read from.
fn field_address<'a, A>(field_addresses: &'a [A], address: &[u8]) -> &'a A {
    &field_addresses[u32::from_ne_bytes(address.try_into().unwrap()) as usize]
}

/// `StreamCore`'s members. A member the record layer reads or writes in C
/// is public.
pub struct StreamCore<H: StreamCoreHooks> {
    streamname: String,
    pub flags: Cell<u64>,
    businterface: RefCell<Option<Arc<BusInterface>>>,

    pub protocolname: RefCell<StreamBuffer>,
    pub lock_timeout: Cell<u64>,
    pub write_timeout: Cell<u64>,
    pub reply_timeout: Cell<u64>,
    pub read_timeout: Cell<u64>,
    pub poll_period: Cell<u64>,
    pub max_input: Cell<u64>,
    in_terminator_defined: Arc<AtomicBool>,
    /// `ACCEPT_INPUT` of the flags, for input the record has not asked for.
    accepts_input: Arc<AtomicBool>,
    out_terminator_defined: Cell<bool>,
    pub in_terminator: RefCell<StreamBuffer>,
    pub out_terminator: RefCell<StreamBuffer>,
    pub separator: RefCell<StreamBuffer>,
    /// The compiled command lists: the protocol and its handlers. A
    /// running protocol holds its own reference, so a reload cannot pull
    /// the code from under it.
    pub commands: CommandList<H::FieldAddress>,
    pub on_init: CommandList<H::FieldAddress>,
    pub on_write_timeout: CommandList<H::FieldAddress>,
    pub on_reply_timeout: CommandList<H::FieldAddress>,
    pub on_read_timeout: CommandList<H::FieldAddress>,
    pub on_mismatch: CommandList<H::FieldAddress>,
    active_command: Cell<u8>,
    /// `commandIndex`: the list running and the offset in it. The list is
    /// held, so a reload cannot pull it from under a running protocol.
    code: RefCell<Arc<Code<H::FieldAddress>>>,
    command_index: Cell<usize>,
    /// Where the active command stands.
    active_index: Cell<usize>,
    running_handler: Cell<ProtocolResult>,
    previous_result: Cell<ProtocolResult>,
    number_of_errors: Cell<u32>,
    last_error_time: Cell<i64>,
    /// The status the input in `input_buffer` came with that waits for an
    /// `in`, if there is any.
    unparsed_input: Cell<Option<StreamIoStatus>>,
    /// The bytes at the end of `input_buffer` that a new connection has made a
    /// whole input, with the terminator before them: what comes by it takes
    /// their place.
    ended_input: Cell<usize>,
    /// What is in `input_buffer` came by an earlier connection.
    old_input: Cell<bool>,
    /// What came behind that input, each after a loss or whole by itself: none
    /// of these while an `in` waits.
    behind: RefCell<InputBehind>,
    /// Only while an `@init` runs for a new connection: this and then what
    /// waits for an `in` is the record's input in the order it came.
    aside: RefCell<Option<Aside>>,
    asks: Cell<Option<Asks>>,
    /// What the bus's driver called back with was sent before the output.
    unsent: Cell<bool>,
    /// The line whose rest is skipped.
    cut_line: RefCell<Option<CutLine>>,
    /// The silence before the input that comes has ended one.
    cut_over: Cell<bool>,
    /// When the bus's driver made the callback that runs.
    driver_called: Cell<Option<Instant>>,
    pub output_line: RefCell<StreamBuffer>,
    pub input_buffer: RefCell<StreamBuffer>,
    pub input_line: RefCell<StreamBuffer>,
    /// What `input_line` is of the input.
    one: Cell<Line>,
    /// `input_buffer` is what is left of a piece behind lines that were an
    /// input.
    rest: Cell<bool>,
    /// How long `input_buffer` has waited for an `in`.
    ages: RefCell<Ages>,
    /// An `in` waits for more of the input since then.
    stands: Cell<Option<Instant>>,
    /// The `in` found the line begun, and none of it has come since.
    found: Cell<bool>,
    late: Cell<Late>,
    /// The run has taken an input or dropped what was kept for an output.
    read: Cell<bool>,
    pub consumed_input: Cell<usize>,
    /// The protocol starts so far.
    runs: Cell<u64>,
    owner: Arc<RunOwner>,
    run_state: RefCell<RunState<H::LinkPut>>,
    /// The run has had an input that matched, or an event.
    heard: Cell<bool>,
    /// The run has had the bus.
    begun: Cell<bool>,
    /// An `@init` came to be owed during the run, and what the run has sent is
    /// lost to it.
    cut: Cell<bool>,
    init_owed: Cell<InitOwed>,
    init_loss: Cell<InitLoss>,
    reinit: Cell<Reinit>,

    pub hooks: H,
}

/// What the bus answered to a command's request. A refused one is a fault:
/// `Offline` is only for a lock refused, as in C.
fn accepted(request: bool) -> Result<(), ProtocolResult> {
    request.then_some(()).ok_or(ProtocolResult::Fault)
}

/// `extract<unsigned long>(c)`
fn extract_ulong(c: &mut CPtr<'_>) -> u64 {
    let mut b = [0u8; 8];
    for (i, x) in b.iter_mut().enumerate() {
        *x = c.at(i);
    }
    c.advance(8);
    u64::from_ne_bytes(b)
}

/// `strcspn(s, reject)`
fn c_strcspn(s: CPtr<'_>, reject: &[u8]) -> usize {
    let mut n = 0;
    while s.at(n) != 0 && !reject.contains(&s.at(n)) {
        n += 1;
    }
    n
}

impl<H: StreamCoreHooks> StreamCore<H> {
    fn new(name: &str, hooks: H, owner: Arc<RunOwner>) -> Self {
        Self {
            streamname: name.to_string(),
            flags: Cell::new(NONE),
            businterface: RefCell::new(None),
            protocolname: RefCell::new(StreamBuffer::new()),
            lock_timeout: Cell::new(0),
            write_timeout: Cell::new(0),
            reply_timeout: Cell::new(0),
            read_timeout: Cell::new(0),
            poll_period: Cell::new(0),
            max_input: Cell::new(0),
            in_terminator_defined: Arc::default(),
            accepts_input: Arc::default(),
            out_terminator_defined: Cell::new(false),
            in_terminator: RefCell::new(StreamBuffer::new()),
            out_terminator: RefCell::new(StreamBuffer::new()),
            separator: RefCell::new(StreamBuffer::new()),
            commands: RefCell::new(Arc::default()),
            on_init: RefCell::new(Arc::default()),
            on_write_timeout: RefCell::new(Arc::default()),
            on_reply_timeout: RefCell::new(Arc::default()),
            on_read_timeout: RefCell::new(Arc::default()),
            on_mismatch: RefCell::new(Arc::default()),
            active_command: Cell::new(END),
            code: RefCell::new(Arc::default()),
            command_index: Cell::new(0),
            active_index: Cell::new(0),
            running_handler: Cell::new(ProtocolResult::Success),
            previous_result: Cell::new(ProtocolResult::Success),
            number_of_errors: Cell::new(0),
            last_error_time: Cell::new(0),
            unparsed_input: Cell::new(None),
            ended_input: Cell::new(0),
            old_input: Cell::new(false),
            behind: RefCell::default(),
            aside: RefCell::default(),
            asks: Cell::new(None),
            unsent: Cell::new(false),
            cut_line: RefCell::new(None),
            cut_over: Cell::new(false),
            driver_called: Cell::new(None),
            output_line: RefCell::new(StreamBuffer::new()),
            input_buffer: RefCell::new(StreamBuffer::new()),
            input_line: RefCell::new(StreamBuffer::new()),
            one: Cell::default(),
            rest: Cell::default(),
            ages: RefCell::default(),
            stands: Cell::new(None),
            found: Cell::new(false),
            late: Cell::new(Late::No),
            read: Cell::default(),
            consumed_input: Cell::new(0),
            runs: Cell::new(0),
            owner,
            run_state: RefCell::new(RunState::Running),
            heard: Cell::new(false),
            begun: Cell::new(false),
            cut: Cell::new(false),
            init_owed: Cell::new(InitOwed::No),
            init_loss: Cell::new(InitLoss::No),
            reinit: Cell::new(Reinit::No),
            hooks,
        }
    }

    pub fn name(&self) -> &str {
        &self.streamname
    }

    fn has(&self, f: u64) -> bool {
        self.flags.get() & f != 0
    }

    pub(crate) fn set_flags(&self, f: u64) {
        self.flags.set(self.flags.get() | f);
        self.tell_accepts_input();
    }

    fn clear_flags(&self, f: u64) {
        self.flags.set(self.flags.get() & !f);
        self.tell_accepts_input();
    }

    fn tell_accepts_input(&self) {
        let answered = self.active_command.get() == IN && !self.unasked();
        let accepts = self.has(ACCEPT_INPUT) && self.keeps_lines() && !answered;
        self.accepts_input.store(accepts, Ordering::Relaxed);
    }

    pub(crate) fn bus(&self) -> Option<Arc<BusInterface>> {
        self.businterface.borrow().clone()
    }

    fn bus_supports_event(&self) -> bool {
        self.bus().bus_supports_event()
    }

    /// `releaseBus`: the bus, to drop once neither the record nor the core
    /// is held.
    pub fn release_bus(&self) -> Released {
        self.unlock_bus();
        let mut bus = self.businterface.borrow_mut().take();
        bus.bus_release()
    }

    // debug functions /////////////////////////////////////////////

    /// `printCommands`
    fn print_commands(buffer: &mut StreamBuffer, code: &StreamBuffer) {
        let mut c = code.ptr(0);
        loop {
            let cmd = c.peek();
            c.advance(1);
            match cmd {
                END => return,
                IN => {
                    buffer.append(b"    in \"");
                    c = protocol::print_string(buffer, c);
                    buffer.append(b"\";\n");
                }
                OUT => {
                    buffer.append(b"    out \"");
                    c = protocol::print_string(buffer, c);
                    buffer.append(b"\";\n");
                }
                WAIT => {
                    let timeout = extract_ulong(&mut c);
                    buffer.print(format_args!("    wait {}; # ms\n", timeout as i64));
                }
                EVENT => {
                    let eventnumber = extract_ulong(&mut c);
                    let timeout = extract_ulong(&mut c);
                    buffer.print(format_args!(
                        "    event({}) {}; # ms\n",
                        eventnumber as i64, timeout as i64
                    ));
                }
                EXEC => {
                    buffer.append(b"    exec \"");
                    c = protocol::print_string(buffer, c);
                    buffer.append(b"\";\n");
                }
                CONNECT => {
                    let timeout = extract_ulong(&mut c);
                    buffer.print(format_args!("    connect {}; # ms\n", timeout as i64));
                }
                DISCONNECT => {
                    buffer.append(b"    disconnect;\n");
                }
                _ => {
                    buffer
                        .append(ansi_escape(AnsiMode::RedBold).as_bytes())
                        .append(b"GARBAGE: ");
                    c = protocol::print_string(buffer, CPtr::at_offset(c.base(), c.offset() - 1));
                    buffer
                        .append(ansi_escape(AnsiMode::Reset).as_bytes())
                        .append(b"\n");
                }
            }
        }
    }

    /// `printProtocol(file)`
    pub fn print_protocol(&self, file: &mut dyn Write) -> std::io::Result<()> {
        let mut buffer = StreamBuffer::new();
        let mut out = Vec::new();
        out.extend_from_slice(&cmsg!(self.protocolname.borrow().cstr(), b" {\n"));
        out.extend_from_slice(
            format!(
                "  extraInput    = {};\n",
                if self.has(IGNORE_EXTRA_INPUT) {
                    "ignore"
                } else {
                    "error"
                }
            )
            .as_bytes(),
        );
        for (label, value, unit) in [
            ("lockTimeout  ", self.lock_timeout.get(), "ms"),
            ("readTimeout  ", self.read_timeout.get(), "ms"),
            ("replyTimeout ", self.reply_timeout.get(), "ms"),
            ("writeTimeout ", self.write_timeout.get(), "ms"),
            ("pollPeriod   ", self.poll_period.get(), "ms"),
            ("maxInput     ", self.max_input.get(), "bytes"),
        ] {
            out.extend_from_slice(format!("  {label} = {}; # {unit}\n", value as i64).as_bytes());
        }
        for (label, value) in [
            ("inTerminator ", &self.in_terminator),
            ("outTerminator", &self.out_terminator),
            ("separator    ", &self.separator),
        ] {
            protocol::print_string(buffer.clear(), value.borrow().ptr(0));
            out.extend_from_slice(&cmsg!(b"  ", label, b" = \"", buffer.cstr(), b"\";\n"));
        }
        for (label, handler) in [
            ("@Init", &self.on_init),
            ("@ReplyTimeout", &self.on_reply_timeout),
            ("@ReadTimeout", &self.on_read_timeout),
            ("@WriteTimeout", &self.on_write_timeout),
            ("@Mismatch", &self.on_mismatch),
        ] {
            let handler = handler.borrow().clone();
            if handler.is_set() {
                Self::print_commands(buffer.clear(), &handler);
                out.extend_from_slice(&cmsg!(b"  ", label, b" {\n", buffer.cstr(), b"  }\n"));
            }
        }
        let commands = self.commands.borrow().clone();
        Self::print_commands(buffer.clear(), &commands);
        out.extend_from_slice(&cmsg!(b"\n", buffer.cstr(), b"}\n"));
        file.write_all(&out)
    }

    ///////////////////////////////////////////////////////////////////////

    // Parse the protocol

    /// `parse(filename, protocolname)`: `protocolname` may carry
    /// substitutions, `name(sub1, sub2)`. C writes the core's members under
    /// a protocol still running; here `parsed`, for [`Self::install`], as
    /// far as C writes them when it fails.
    pub fn parse(
        &self,
        parsed: &mut Parsed<H::FieldAddress>,
        filename: &str,
        protocolname_arg: &[u8],
    ) -> bool {
        let mut protocolname = StreamBuffer::from_bytes(protocolname_arg);
        // extract substitutions from protocolname "name ( sub1, sub2 ) "
        let mut i = protocolname.find_byte(b'(', 0);
        if i < 0 {
            i = 0;
        }
        while protocolname.get(i - 1) == b' ' {
            i -= 1;
            protocolname.remove(i, 1);
        }
        if protocolname.get(i) == b'(' {
            while i < protocolname.length() as isize {
                if protocolname.get(i - 1) == b' ' {
                    i -= 1;
                    protocolname.remove(i, 1); // remove trailing space
                }
                protocolname.set_byte(i, 0); // replace initial '(' and separating ',' with '\0'
                if protocolname.get(i + 1) == b' ' {
                    protocolname.remove(i + 1, 1); // remove leading space
                }
                let mut brackets = 0;
                loop {
                    i += 1;
                    i += c_strcspn(protocolname.ptr(i), b",()\\") as isize;
                    let c = protocolname.get(i);
                    if c == b'(' {
                        brackets += 1;
                    } else if c == b')' {
                        brackets -= 1;
                    } else if c == b',' && brackets <= 0 {
                        break;
                    } else if c == b'\\' {
                        if protocolname.get(i + 1) == b'\\' {
                            i += 1; // keep '\\'
                        } else {
                            protocolname.remove(i, 1); // else skip over next char
                        }
                    }
                    if i >= protocolname.length() as isize {
                        break;
                    }
                }
            }
            // should have closing parentheses
            if protocolname.get(-1) != b')' {
                stream_error(&cmsg!(
                    b"Missing ')' after substitutions '",
                    protocolname_arg,
                    b"'\n"
                ));
                parsed.protocolname = protocolname;
                return false;
            }
            protocolname.truncate(-1); // remove ')'
            if protocolname.get(-1) == b' ' {
                protocolname.truncate(-1); // remove trailing space
            }
            debug!(
                b"StreamCore::parse \"",
                protocolname_arg,
                b"\" -> \"",
                protocolname.expand(),
                b"\"\n"
            );
        }
        parsed.protocolname = protocolname.clone();
        let Some(mut protocol) = protocol::get_protocol(filename, &protocolname) else {
            stream_error(&cmsg!(
                b"while reading protocol '",
                protocolname.cstr(),
                b"' for '",
                self.name(),
                b"'\n"
            ));
            return false;
        };
        if !self.compile(&mut protocol, parsed) {
            stream_error(&cmsg!(
                b"while compiling protocol '",
                protocolname_arg,
                b"' for '",
                self.name(),
                b"'\n"
            ));
            return false;
        }
        true
    }

    /// `compile(protocol)`
    fn compile(&self, protocol: &mut Protocol, parsed: &mut Parsed<H::FieldAddress>) -> bool {
        let extra_input_names: [&[u8]; 2] = [b"error", b"ignore"];
        const MAX: u64 = 0xFFFF_FFFF;

        // default values for protocol variables
        parsed.ignore_extra_input = false;
        let mut lock_timeout = 5000;
        let mut read_timeout = 100;
        let mut reply_timeout = 1000;
        let mut write_timeout = 100;
        let mut max_input = 0;
        let mut poll_period = 1000;
        let (mut in_defined, mut out_defined) = (false, false);
        let store = |parsed: &mut Parsed<H::FieldAddress>, lock, read, reply, write, max, poll| {
            parsed.lock_timeout = lock;
            parsed.read_timeout = read;
            parsed.reply_timeout = reply;
            parsed.write_timeout = write;
            parsed.max_input = max;
            parsed.poll_period = poll;
            parsed.in_terminator_defined = in_defined;
            parsed.out_terminator_defined = out_defined;
        };
        store(
            parsed,
            lock_timeout,
            read_timeout,
            reply_timeout,
            write_timeout,
            max_input,
            poll_period,
        );

        let mut ignore_extra_input = 0u16;
        if !protocol.get_enum_variable(b"extrainput", &mut ignore_extra_input, &extra_input_names) {
            return false;
        }
        parsed.ignore_extra_input = ignore_extra_input != 0;

        let numbers_ok = protocol.get_number_variable(b"locktimeout", &mut lock_timeout, MAX)
            && protocol.get_number_variable(b"readtimeout", &mut read_timeout, MAX)
            && protocol.get_number_variable(b"replytimeout", &mut reply_timeout, MAX)
            && protocol.get_number_variable(b"writetimeout", &mut write_timeout, MAX)
            && protocol.get_number_variable(b"maxinput", &mut max_input, MAX)
            // use replyTimeout as default for pollPeriod
            && protocol.get_number_variable(b"replytimeout", &mut poll_period, MAX)
            && protocol.get_number_variable(b"pollperiod", &mut poll_period, MAX);
        store(
            parsed,
            lock_timeout,
            read_timeout,
            reply_timeout,
            write_timeout,
            max_input,
            poll_period,
        );
        if !numbers_ok {
            return false;
        }

        let mut in_terminator = StreamBuffer::new();
        let mut out_terminator = StreamBuffer::new();
        let mut separator = StreamBuffer::new();
        let strings_ok = protocol.get_string_variable(
            b"interminator",
            &mut in_terminator,
            Some(&mut in_defined),
        ) && protocol.get_string_variable(
            b"outterminator",
            &mut out_terminator,
            Some(&mut out_defined),
        ) && (in_defined
            || protocol.get_string_variable(
                b"terminator",
                &mut in_terminator,
                Some(&mut in_defined),
            ))
            && (out_defined
                || protocol.get_string_variable(
                    b"terminator",
                    &mut out_terminator,
                    Some(&mut out_defined),
                ))
            && protocol.get_string_variable(b"separator", &mut separator, None);
        parsed.in_terminator_defined = in_defined;
        parsed.out_terminator_defined = out_defined;
        parsed.in_terminator = in_terminator;
        parsed.out_terminator = out_terminator;
        parsed.separator = separator;
        if !strings_ok {
            return false;
        }

        let mut client = Compiler {
            core: self,
            field_addresses: Vec::new(),
            reads_over: false,
        };
        let handlers: [Option<&[u8]>; 6] = [
            None,
            Some(b"@init"),
            Some(b"@writetimeout"),
            Some(b"@replytimeout"),
            Some(b"@readtimeout"),
            Some(b"@mismatch"),
        ];
        let mut codes = Vec::new();
        let mut ok = true;
        for handler in handlers {
            let mut code = StreamBuffer::new();
            ok = protocol.get_commands(handler, &mut code, &mut client);
            codes.push((code, std::mem::take(&mut client.reads_over)));
            if !ok {
                break;
            }
        }
        let field_addresses: Arc<[H::FieldAddress]> = client.field_addresses.into();
        for (list, (buffer, reads_over)) in parsed.lists.iter_mut().zip(codes) {
            *list = Arc::new(Code {
                buffer,
                field_addresses: field_addresses.clone(),
                reads_over,
            });
        }

        ok && protocol.check_unused()
    }

    /// The members [`Self::parse`] writes, the core's.
    pub fn installed(&self) -> Parsed<H::FieldAddress> {
        Parsed {
            protocolname: self.protocolname.borrow().clone(),
            ignore_extra_input: self.flags.get() & IGNORE_EXTRA_INPUT != 0,
            lock_timeout: self.lock_timeout.get(),
            write_timeout: self.write_timeout.get(),
            reply_timeout: self.reply_timeout.get(),
            read_timeout: self.read_timeout.get(),
            poll_period: self.poll_period.get(),
            max_input: self.max_input.get(),
            in_terminator_defined: self.in_terminator_defined.load(Ordering::Relaxed),
            out_terminator_defined: self.out_terminator_defined.get(),
            in_terminator: self.in_terminator.borrow().clone(),
            out_terminator: self.out_terminator.borrow().clone(),
            separator: self.separator.borrow().clone(),
            lists: [
                &self.commands,
                &self.on_init,
                &self.on_write_timeout,
                &self.on_reply_timeout,
                &self.on_read_timeout,
                &self.on_mismatch,
            ]
            .map(|list| list.borrow().clone()),
        }
    }

    /// Make `parsed` the core's members. A protocol still running keeps the
    /// list it holds.
    pub fn install(&self, parsed: Parsed<H::FieldAddress>) {
        *self.protocolname.borrow_mut() = parsed.protocolname;
        if parsed.ignore_extra_input {
            self.set_flags(IGNORE_EXTRA_INPUT);
        } else {
            self.clear_flags(IGNORE_EXTRA_INPUT);
        }
        self.lock_timeout.set(parsed.lock_timeout);
        self.write_timeout.set(parsed.write_timeout);
        self.reply_timeout.set(parsed.reply_timeout);
        self.read_timeout.set(parsed.read_timeout);
        self.bus().bus_set_silence(parsed.read_timeout);
        self.poll_period.set(parsed.poll_period);
        self.max_input.set(parsed.max_input);
        self.in_terminator_defined
            .store(parsed.in_terminator_defined, Ordering::Relaxed);
        self.out_terminator_defined
            .set(parsed.out_terminator_defined);
        *self.in_terminator.borrow_mut() = parsed.in_terminator;
        self.cut_line.take();
        *self.out_terminator.borrow_mut() = parsed.out_terminator;
        *self.separator.borrow_mut() = parsed.separator;
        let [
            commands,
            on_init,
            on_write_timeout,
            on_reply_timeout,
            on_read_timeout,
            on_mismatch,
        ] = parsed.lists;
        *self.commands.borrow_mut() = commands;
        *self.on_init.borrow_mut() = on_init;
        *self.on_write_timeout.borrow_mut() = on_write_timeout;
        *self.on_reply_timeout.borrow_mut() = on_reply_timeout;
        *self.on_read_timeout.borrow_mut() = on_read_timeout;
        *self.on_mismatch.borrow_mut() = on_mismatch;
    }

    /// A protocol is running: C's `printStatus` shows its `activeCommand`.
    pub fn running(&self) -> bool {
        // a run suspended in the reparse of a `@mismatch` handler has no
        // active command
        self.active_command.get() != END || self.suspended()
    }

    /// The run an entry made now belongs to.
    pub fn run_id(&self) -> RunId {
        self.owner.now()
    }

    fn suspended(&self) -> bool {
        matches!(*self.run_state.borrow(), RunState::Suspended(_))
    }

    /// The run's suspension, ended: only here does a run leave one, for
    /// its put's status or at the run's end.
    fn end_suspension(&self) -> Option<Suspension<H::LinkPut>> {
        let RunState::Suspended(suspension) = self.run_state.replace(RunState::Running) else {
            return None;
        };
        Some(suspension)
    }

    // Protocol execution /////////////////////////////////////////////////

    /// The byte at the command index, 0 (`end`) past the list, as C reads
    /// the terminating zero of an empty list.
    fn command_byte(&self) -> u8 {
        let code = self.code.borrow();
        code.bytes()
            .get(self.command_index.get())
            .copied()
            .unwrap_or(END)
    }

    /// `commandIndex = list()`, at its command `index`
    fn run_list(&self, list: &CommandList<H::FieldAddress>, index: usize) {
        *self.code.borrow_mut() = list.borrow().clone();
        self.command_index.set(index);
    }

    /// `startProtocol(startMode)`, the lock held.
    pub fn start_protocol(&self, start_mode: StartMode) -> bool {
        let reinit = self.reinit_runs();
        let started = if (reinit || self.owes_init()) && self.init_goes_first(start_mode) {
            let can_start = self.can_start(start_mode);
            // one that waits for the bus for good starts over, with a limit
            let limit = start_mode == StartMode::StartNormal && self.has(LOCK_PENDING);
            if can_start && reinit && !limit {
                let then = Some(start_mode.into());
                self.reinit.set(Reinit::Runs { then });
            } else if can_start {
                self.pay_init(Some(start_mode.into()));
            }
            can_start
        } else {
            self.reinit.set(Reinit::No);
            if start_mode == StartMode::StartInit {
                self.init_owed.set(InitOwed::No);
            } else if reinit {
                self.init_owed.set(InitOwed::Now);
            }
            self.start(start_mode.into())
        };
        self.start_next();
        started
    }

    /// Whether a new connection's `@init` has yet to start.
    fn owes_init(&self) -> bool {
        self.init_owed.get() == InitOwed::Now
            && self.on_init.borrow().is_set()
            && self.businterface.borrow().is_some()
    }

    /// Whether the start waits for the end of a new connection's `@init`. It
    /// goes ahead with a value the `@init` could read over.
    fn init_goes_first(&self, start_mode: StartMode) -> bool {
        match start_mode {
            StartMode::StartInit => false,
            StartMode::StartAsync => true,
            StartMode::StartNormal => !self.on_init.borrow().reads_over,
        }
    }

    /// The `@init` a new connection is owed starts, `then` behind it.
    fn pay_init(&self, then: Option<Start>) {
        self.init_owed.set(InitOwed::No);
        self.reinit.set(Reinit::Runs { then });
        self.start(StartMode::StartInit.into());
    }

    /// The one place where a run starts behind another: with none under way,
    /// a new connection's `@init` before anything else, then the start that
    /// waited for its end. One that can start over behind the `@init` is none.
    pub(crate) fn start_next(&self) {
        while !self.has(ABORTED) {
            let starts_over = self.owes_init().then(|| self.starts_over()).flatten();
            if self.running() && starts_over.is_none() {
                return;
            }
            let then = match self.reinit.replace(Reinit::No) {
                _ if starts_over.is_some() => starts_over,
                Reinit::Runs { then } | Reinit::Lost { then } => then,
                Reinit::No => None,
            };
            // the process pass to come starts it
            let then = then.filter(|t| t.mode != StartMode::StartAsync || self.hooks.idle(self));
            if self.owes_init() && (then.is_some() || self.hooks.idle(self)) {
                self.pay_init(then);
            } else if let Some(start) = then {
                self.start(start);
            } else {
                return;
            }
        }
    }

    /// How the run under way starts over, if it can: one that has heard nothing
    /// yet and, but for an I/O Intr run, has not had the bus either. A value the
    /// `@init` reads over stays ahead of it. A run that has not had the bus goes
    /// on at the command it waits in: an `exec` before that has run.
    fn starts_over(&self) -> Option<Start> {
        if !self.running() || self.heard.get() || self.has(INIT_RUN) {
            return None;
        }
        let waits = match self.active_command.get() {
            IN => !self.input_buffer.borrow().is_set(),
            EVENT => true,
            _ => self.has(LOCK_PENDING),
        };
        let unsent = !self.begun.get() && self.running_handler.get() == ProtocolResult::Success;
        let (mode, whole) = if self.has(ASYNC_MODE) {
            (StartMode::StartAsync, true)
        } else {
            let mode = StartMode::StartNormal;
            (mode, unsent && self.init_goes_first(mode))
        };
        let index = if unsent { self.active_index.get() } else { 0 };
        (waits && whole).then_some(Start { mode, index })
    }

    /// Whether the run under way is the `@init` of a new connection.
    pub(crate) fn reinit_runs(&self) -> bool {
        !matches!(self.reinit.get(), Reinit::No)
    }

    /// Whether `status` is that of a new connection's `@init` that failed on
    /// it, with no run behind it that has the record show its own.
    pub(crate) fn reinit_failed(&self, status: ProtocolResult) -> bool {
        status != ProtocolResult::Success
            && matches!(self.reinit.get(), Reinit::Runs { .. })
            && !self.process_waits()
    }

    /// Whether a process waits for the end of a new connection's `@init`. That
    /// `@init` waits for the bus no longer than the process would.
    pub(crate) fn process_waits(&self) -> bool {
        match self.reinit.get() {
            Reinit::Runs { then } | Reinit::Lost { then } => {
                then.is_some_and(|t| t.mode == StartMode::StartNormal)
            }
            Reinit::No => false,
        }
    }

    fn init_runs(&self) -> bool {
        self.running() && self.has(INIT_RUN)
    }

    fn begins(&self) {
        if !self.begun.replace(true) && self.has(INIT_RUN) {
            self.init_loss.set(match self.init_loss.get() {
                InitLoss::Lost => InitLoss::Again,
                _ => InitLoss::No,
            });
        }
    }

    /// The `@init` run ends.
    fn init_ends(&self) {
        self.take_back();
        if self.init_loss.get() == InitLoss::GoesOn {
            self.init_loss.set(InitLoss::No);
        }
    }

    /// The connection the `@init` under way began on is gone.
    fn lose_init(&self) {
        if self.begun.get() {
            self.init_loss.set(match self.init_loss.get() {
                InitLoss::No | InitLoss::Lost => InitLoss::Lost,
                InitLoss::Again | InitLoss::GoesOn => InitLoss::GoesOn,
            });
        }
        if let Reinit::Runs { then } = self.reinit.get()
            && self.init_loss.get() != InitLoss::GoesOn
        {
            self.reinit.set(Reinit::Lost { then });
            self.clear_flags(BUS_PENDING);
            if self.begun.get() && self.aside.borrow().is_none() {
                // the answer to what it has sent
                self.drop_input();
            }
            self.finish_protocol(ProtocolResult::Offline);
        }
    }

    fn can_start(&self, start_mode: StartMode) -> bool {
        match start_mode {
            StartMode::StartInit => self.on_init.borrow().is_set(),
            StartMode::StartAsync if !self.bus().bus_supports_async_read() => {
                stream_error(&cmsg!(
                    self.name(),
                    b": Businterface does not support async mode\n"
                ));
                false
            }
            _ => self.commands.borrow().is_set(),
        }
    }

    fn start(&self, start: Start) -> bool {
        let start_mode = start.mode;
        debug!(format!(
            "StreamCore::startProtocol({}, startMode={})\n",
            self.name(),
            start_mode.to_str()
        ));
        if self.businterface.borrow().is_none() {
            stream_error(&cmsg!(self.name(), b": No businterface attached\n"));
            return false;
        }
        let listens = self.awaits_input();
        self.forget_run();
        if let Reinit::Runs { then } = self.reinit.get() {
            if listens || then.is_some_and(|then| then.mode == StartMode::StartAsync) {
                // its `in`s are for what comes by its own connection
                self.put_aside(|input| input.old);
            }
        } else {
            self.take_back();
        }
        if !self.can_start(start_mode) {
            return false;
        }
        match start_mode {
            StartMode::StartInit => {
                self.bus().bus_init_started();
                self.set_flags(INIT_RUN);
                if self.aside.borrow().is_some() {
                    self.set_flags(ACCEPT_INPUT);
                }
                self.run_list(&self.on_init, start.index);
            }
            StartMode::StartAsync => {
                self.set_flags(ASYNC_MODE);
                self.run_list(&self.commands, start.index);
            }
            StartMode::StartNormal => self.run_list(&self.commands, start.index),
        }
        self.owner.set(self.next_run());
        self.hooks.protocol_start_hook(self);
        self.started(self.next_command())
    }

    /// Whether the run waited for the end [`Self::started`] put off.
    fn end_refused(&self) -> bool {
        let RunState::Refused(status) = *self.run_state.borrow() else {
            return false;
        };
        self.clear_flags(WAIT_PENDING);
        self.finish_protocol(status);
        true
    }

    /// Nothing of the last run is left to the next.
    fn forget_run(&self) {
        if self.running() {
            if self.has(INIT_RUN) {
                self.init_ends();
            }
            self.active_command.set(END);
            self.leave_bus();
        }
        // entries of the run before this one are dropped from here on
        self.owner.set(RunId(None));
        self.end_suspension();
        self.stand_no_more();
        self.clear_flags(CLEAR_ON_START);
        self.running_handler.set(ProtocolResult::Success);
        self.heard.set(false);
        self.read.set(false);
        self.begun.set(false);
        self.cut.set(false);
    }

    /// [`Self::start_protocol`] has to wait, the lock held: what comes until
    /// then is the input of an I/O Intr run and belongs to no other.
    pub(crate) fn await_start(&self, start_mode: StartMode) {
        self.forget_run();
        if start_mode == StartMode::StartAsync {
            self.set_flags(ACCEPT_INPUT);
        }
    }

    fn next_run(&self) -> RunId {
        self.runs.set(self.runs.get() + 1);
        RunId(NonZeroU64::new(self.runs.get()))
    }

    /// The bus's lock given back, if the run has it: no other way clears
    /// [`BUS_OWNER`].
    fn unlock_bus(&self) {
        if self.has(BUS_OWNER) {
            self.bus().bus_unlock();
            self.clear_flags(BUS_OWNER);
        }
    }

    /// The run is over for the bus.
    fn leave_bus(&self) {
        self.unlock_bus();
        self.bus().bus_finish();
    }

    /// `finishProtocol(status)`
    pub fn finish_protocol(&self, status: ProtocolResult) {
        let mut status = status;
        if status == ProtocolResult::Abort {
            self.aside.take();
        }
        debug!(format!(
            "StreamCore::finishProtocol({}, {}) {}bus owner\n",
            self.name(),
            status.to_str(),
            if self.has(BUS_OWNER) { "" } else { "not " }
        ));
        // a run that ends waits for no put
        self.end_suspension();
        // a process waits for the bus no longer than its LockTimeout, behind an
        // `@init` neither
        let no_bus = status == ProtocolResult::LockTimeout && !self.begun.get();
        if (status == ProtocolResult::Abort || no_bus && self.process_waits())
            && let Reinit::Runs { then } = self.reinit.replace(Reinit::No)
        {
            self.init_owed.set(InitOwed::Now);
            if then.is_some() {
                // the end is that of the run behind it
                self.clear_flags(INIT_RUN);
            }
        }

        if status == ProtocolResult::Success && self.has(BUS_PENDING) {
            stream_error(&cmsg!(format!(
                "StreamCore::finishProtocol({}, {}): Still waiting for {}{}{}\n",
                self.name(),
                status.to_str(),
                if self.has(LOCK_PENDING) {
                    "lockSuccess() "
                } else {
                    ""
                },
                if self.has(WRITE_PENDING) {
                    "writeSuccess() "
                } else {
                    ""
                },
                if self.has(WAIT_PENDING) {
                    "timerCallback()"
                } else {
                    ""
                }
            )));
            status = ProtocolResult::Fault;
        }
        self.active_command.set(END);

        if self.running_handler.get() != ProtocolResult::Success || self.has(INIT_RUN) {
            // get original error status
            if status == ProtocolResult::Success {
                status = self.running_handler.get();
            }
        } else {
            if status == ProtocolResult::Success && self.cut.get() && self.begun.get() {
                status = ProtocolResult::Offline;
            }
            // save original error status
            self.running_handler.set(status);
            // look for error handler; an empty one runs too, as C's
            // `onX()` of an empty buffer is never NULL
            let handler = match status {
                ProtocolResult::Success => {
                    self.previous_result.set(ProtocolResult::Success);
                    self.number_of_errors.set(0);
                    None
                }
                ProtocolResult::WriteTimeout => Some(&self.on_write_timeout),
                ProtocolResult::ReplyTimeout => Some(&self.on_reply_timeout),
                ProtocolResult::ReadTimeout => Some(&self.on_read_timeout),
                ProtocolResult::ScanError => {
                    let handler = self.on_mismatch.borrow().clone();
                    // reparse old input if first command in handler is 'in'
                    if handler.get(0) == IN {
                        debug!(
                            b"reparsing input \"",
                            self.input_line.borrow().expand(),
                            b"\"\n"
                        );
                        *self.code.borrow_mut() = handler;
                        self.command_index.set(1);
                        if let Some(matches) = self.match_input(MatchCaller::Reparse) {
                            self.reparse_done(matches);
                        }
                        return;
                    } else {
                        Some(&self.on_mismatch)
                    }
                }
                _ => {
                    if status == ProtocolResult::Abort {
                        self.set_flags(ABORTED);
                    }
                    // get rid of all the rubbish whe might have collected
                    self.drop_input();
                    None
                }
            };
            if let Some(handler) = handler {
                debug!(b"starting exception handler\n");
                // execute handler
                self.run_list(handler, 0);
                self.eval_command();
                return;
            }
        }
        self.finish_unhandled(status);
    }

    /// finishProtocol's end, with no handler to run.
    fn finish_unhandled(&self, status: ProtocolResult) {
        if self.has(INIT_RUN) {
            self.init_ends();
        }
        self.leave_bus();
        // what comes from here on belongs to no run, as an I/O Intr
        // record's early input; what C drops after an abort (Aborted), to
        // one that never runs
        self.owner.set(match status {
            ProtocolResult::Abort => self.next_run(),
            _ => RunId(None),
        });
        self.clear_flags(ACCEPT_INPUT | ACCEPT_EVENT);
        self.hooks.protocol_finish_hook(self, status);
    }

    /// finishProtocol after the `@mismatch` handler's `in` reparsed the
    /// input.
    fn reparse_done(&self, matches: bool) {
        if matches {
            self.eval_command();
        } else {
            self.finish_unhandled(ProtocolResult::ScanError);
        }
    }

    /// `evalCommand`: whether the command started. One that does not has ended
    /// the run ([`Self::started`]).
    fn eval_command(&self) -> bool {
        if self.has(BUS_PENDING) {
            // C's message has no newline.
            stream_error(&cmsg!(format!(
                "StreamCore::evalCommand({}): Still waiting for {}{}{}",
                self.name(),
                if self.has(LOCK_PENDING) {
                    "lockSuccess() "
                } else {
                    ""
                },
                if self.has(WRITE_PENDING) {
                    "writeSuccess() "
                } else {
                    ""
                },
                if self.has(WAIT_PENDING) {
                    "timerCallback()"
                } else {
                    ""
                }
            )));
            return false;
        }
        let command = self.next_command();
        self.started(command)
    }

    /// The command at the command index, evaluated: how a run ends for which
    /// it does not start.
    fn next_command(&self) -> Result<(), ProtocolResult> {
        let command = self.command_byte();
        self.active_command.set(command);
        debug!(format!(
            "StreamCore::evalCommand({}): activeCommand = {}\n",
            self.name(),
            commands::to_str(command)
        ));
        self.active_index.set(self.command_index.get());
        self.command_index.set(self.command_index.get() + 1);
        match command {
            OUT => self.eval_out(),
            IN => {
                let asks = Asks {
                    since: Instant::now(),
                    read: false,
                    refused: false,
                };
                self.asks.set(self.aside.borrow().is_some().then_some(asks));
                self.eval_in()
            }
            WAIT => {
                self.eval_wait();
                Ok(())
            }
            EVENT => self.eval_event(),
            EXEC => self.eval_exec(),
            END => {
                self.finish_protocol(ProtocolResult::Success);
                Ok(())
            }
            CONNECT => self.eval_connect(),
            DISCONNECT => self.eval_disconnect(),
            _ => {
                stream_error(&cmsg!(format!(
                    "INTERNAL ERROR ({}): illegal command code 0x{:02x}\n",
                    self.name(),
                    command
                )));
                Err(ProtocolResult::Fault)
            }
        }
    }

    /// The one end of a run whose command, or whose request for it, is
    /// refused: nothing calls back for it. That of an I/O Intr run which no
    /// device paces (`heard`) is put off to [`Self::end_refused`].
    fn started(&self, command: Result<(), ProtocolResult>) -> bool {
        let Err(status) = command else {
            return true;
        };
        self.clear_flags(BUS_PENDING);
        if !self.has(ASYNC_MODE) || self.heard.get() {
            self.finish_protocol(status);
            return false;
        }
        self.leave_bus();
        self.active_command.set(WAIT);
        self.run_state.replace(RunState::Refused(status));
        self.set_flags(WAIT_PENDING);
        self.hooks.start_timer(self, REFUSED_PAUSE_MS);
        true
    }

    // Handle 'out' command

    /// `evalOut`
    fn eval_out(&self) -> Result<(), ProtocolResult> {
        // flush all unread input
        if self.aside.borrow().is_some() {
            // only what comes from here on answers the `@init`
            self.leave_kept();
        } else {
            self.drop_input();
            self.cut_line.take();
        }
        self.read.set(true);
        self.input_line.borrow_mut().clear();
        if !self.format_output() {
            return Err(ProtocolResult::FormatError);
        }
        self.output_line
            .borrow_mut()
            .append_buffer(&self.out_terminator.borrow());
        debug!(
            b"StreamCore::evalOut: outputLine = \"",
            self.output_line.borrow().expand(),
            b"\"\n"
        );
        if self.command_byte() == IN {
            // prepare for early input
            self.set_flags(ACCEPT_INPUT);
        }
        if self.command_byte() == EVENT {
            // prepare for early event
            self.set_flags(ACCEPT_EVENT);
        }
        if !self.has(BUS_OWNER) {
            let timeout = if self.has(INIT_RUN) && !self.process_waits() {
                0
            } else {
                self.lock_timeout.get()
            };
            debug!(format!(
                "StreamCore::evalOut({}): lockRequest({})\n",
                self.name(),
                timeout as i64
            ));
            self.set_flags(LOCK_PENDING);
            if !self.bus().bus_lock_request(timeout) {
                debug!(format!(
                    "StreamCore::evalOut({}): lockRequest failed. Device is offline.\n",
                    self.name()
                ));
                return Err(ProtocolResult::Offline);
            }
            return Ok(());
        }
        self.write_request()
    }

    /// `busWriteRequest(outputLine(), outputLine.length(), writeTimeout)`;
    /// the line is copied, so a write answered from inside the request
    /// finds it unborrowed.
    fn write_request(&self) -> Result<(), ProtocolResult> {
        self.set_flags(WRITE_PENDING);
        let line = self.output_line.borrow().bytes().to_vec();
        accepted(
            self.bus()
                .bus_write_request(&line, self.write_timeout.get()),
        )
    }

    /// `formatOutput`
    fn format_output(&self) -> bool {
        let code = self.code.borrow().clone();
        let mut c = CPtr::at_offset(code.bytes(), self.command_index.get());
        self.output_line.borrow_mut().clear();
        let ok = self.format_output_from(&mut c, code.field_addresses());
        self.command_index.set(c.offset());
        ok
    }

    fn format_output_from(&self, c: &mut CPtr<'_>, fields: &[H::FieldAddress]) -> bool {
        loop {
            let mut command = c.peek();
            c.advance(1);
            if command == codes::EOS {
                return true;
            }
            match command {
                codes::FORMAT_FIELD | codes::FORMAT => {
                    // code layout:
                    // [field <eos> addrlen AddressStructure] formatstring <eos> StreamFormat [info]
                    let mut field: Option<(&[u8], &H::FieldAddress)> = None;
                    if command == codes::FORMAT_FIELD {
                        debug!(format!(
                            "StreamCore::formatOutput({}): StreamProtocolParser::redirect_format\n",
                            self.name()
                        ));
                        let field_name = c.cstr();
                        c.advance(field_name.len() + 1);
                        let addrlen = u16::from_ne_bytes([c.at(0), c.at(1)]) as usize;
                        c.advance(2);
                        let start = c.offset().min(c.base().len());
                        let end = (c.offset() + addrlen).min(c.base().len());
                        field = Some((field_name, field_address(fields, &c.base()[start..end])));
                        c.advance(addrlen);
                    }
                    let formatstring = c.offset();
                    // jump after <eos>
                    while c.peek() != 0 {
                        if c.peek() == ESC {
                            c.advance(1);
                        }
                        c.advance(1);
                    }
                    let formatstr = StreamBuffer::from_bytes(
                        &c.base()[formatstring.min(c.base().len())..c.offset().min(c.base().len())],
                    );
                    c.advance(1);

                    let fmt = StreamFormat::extract(c);
                    debug!(
                        format!("StreamCore::formatOutput({}): format = %", self.name()),
                        formatstr.expand(),
                        b"\n"
                    );

                    if fmt.type_ == PSEUDO_FORMAT {
                        let printed = converter::find(fmt.conv).is_some_and(|r| {
                            r.converter
                                .print_pseudo(&fmt, &mut self.output_line.borrow_mut())
                        });
                        if !printed {
                            // C prints the raw format string, up to its <eos>.
                            stream_error(&cmsg!(
                                self.name(),
                                b": Can't print pseudo value '%",
                                formatstr.cstr(),
                                b"'\n"
                            ));
                            return false;
                        }
                        continue;
                    }
                    self.clear_flags(SEPARATOR);
                    if !self
                        .hooks
                        .format_value(self, &fmt, field.map(|(_, address)| address))
                    {
                        match field {
                            Some((field_name, _)) => stream_error(&cmsg!(
                                self.name(),
                                b": Cannot format field '",
                                field_name,
                                b"' with '%",
                                formatstr.expand(),
                                b"'\n"
                            )),
                            None => stream_error(&cmsg!(
                                self.name(),
                                b": Cannot format value with '%",
                                formatstr.expand(),
                                b"'\n"
                            )),
                        }
                        return false;
                    }
                }
                codes::WHITESPACE => {
                    self.output_line.borrow_mut().append_byte(b' ');
                }
                codes::SKIP => {}
                _ => {
                    if command == ESC {
                        // escaped literal byte
                        command = c.peek();
                        c.advance(1);
                    }
                    // literal byte
                    self.output_line.borrow_mut().append_byte(command);
                }
            }
        }
    }

    /// `printSeparator`
    fn print_separator(&self) {
        if !self.has(SEPARATOR) {
            self.set_flags(SEPARATOR);
            return;
        }
        let separator = self.separator.borrow();
        let mut out = self.output_line.borrow_mut();
        let sep = separator.bytes();
        let mut i = 0;
        while i < sep.len() {
            match sep[i] {
                codes::WHITESPACE => {
                    out.append_byte(b' '); // print single space
                }
                codes::SKIP => {}
                ESC => {
                    // escaped literal byte
                    i += 1;
                    out.append_byte(separator.get(i as isize));
                }
                b => {
                    // literal byte
                    out.append_byte(b);
                }
            }
            i += 1;
        }
    }

    /// `printValue(fmt, long)`
    pub fn print_value_long(&self, fmt: &StreamFormat, value: i64) -> bool {
        if fmt.type_ != UNSIGNED_FORMAT && fmt.type_ != SIGNED_FORMAT && fmt.type_ != ENUM_FORMAT {
            stream_error(&cmsg!(
                self.name(),
                b": printValue(long) called with %",
                Ch(fmt.conv as i32),
                b" format\n"
            ));
            return false;
        }
        self.print_separator();
        let printed = converter::find(fmt.conv).is_some_and(|r| {
            r.converter
                .print_long(fmt, &mut self.output_line.borrow_mut(), value)
        });
        if !printed {
            stream_error(&cmsg!(format!(
                "{}: Formatting value {} failed\n",
                self.name(),
                value
            )));
            return false;
        }
        debug!(
            format!(
                "StreamCore::printValue({}, %{}, {} = 0x{:x}): \"",
                self.name(),
                fmt.conv as char,
                value,
                value
            ),
            self.output_line.borrow().expand(),
            b"\"\n"
        );
        true
    }

    /// `printValue(fmt, double)`
    pub fn print_value_double(&self, fmt: &StreamFormat, value: f64) -> bool {
        if fmt.type_ != DOUBLE_FORMAT {
            stream_error(&cmsg!(
                self.name(),
                b": printValue(double) called with %",
                Ch(fmt.conv as i32),
                b" format\n"
            ));
            return false;
        }
        self.print_separator();
        let printed = converter::find(fmt.conv).is_some_and(|r| {
            r.converter
                .print_double(fmt, &mut self.output_line.borrow_mut(), value)
        });
        if !printed {
            stream_error(&cmsg!(format!(
                "{}: Formatting value {:#} failed\n",
                self.name(),
                CFloat(value).g()
            )));
            return false;
        }
        debug!(
            format!(
                "StreamCore::printValue({}, %{}, {:#}): \"",
                self.name(),
                fmt.conv as char,
                CFloat(value).g()
            ),
            self.output_line.borrow().expand(),
            b"\"\n"
        );
        true
    }

    /// `printValue(fmt, char*)`: `value` up to its first 0x00.
    pub fn print_value_string(&self, fmt: &StreamFormat, value: &[u8]) -> bool {
        let value = &value[..value.iter().position(|&b| b == 0).unwrap_or(value.len())];
        if fmt.type_ != STRING_FORMAT {
            stream_error(&cmsg!(
                self.name(),
                b": printValue(char*) called with %",
                Ch(fmt.conv as i32),
                b" format\n"
            ));
            return false;
        }
        self.print_separator();
        let printed = converter::find(fmt.conv).is_some_and(|r| {
            r.converter
                .print_string(fmt, &mut self.output_line.borrow_mut(), value)
        });
        if !printed {
            stream_error(&cmsg!(
                self.name(),
                b": Formatting value \"",
                StreamBuffer::from_bytes(value).expand(),
                b"\" failed\n"
            ));
            return false;
        }
        debug!(
            format!(
                "StreamCore::printValue({}, %{}, \"",
                self.name(),
                fmt.conv as char
            ),
            value,
            b"\"): \"",
            self.output_line.borrow().expand(),
            b"\"\n"
        );
        true
    }

    /// `lockCallback(status)`, the lock held.
    fn lock_callback(&self, status: StreamIoStatus) {
        debug!(format!(
            "StreamCore::lockCallback({}, {})\n",
            self.name(),
            status.to_str()
        ));
        if !self.has(LOCK_PENDING) {
            stream_error(&cmsg!(format!(
                "{}: StreamCore::lockCallback({}) called unexpectedly\n",
                self.name(),
                status.to_str()
            )));
            return;
        }
        self.clear_flags(LOCK_PENDING);
        match status {
            StreamIoStatus::StreamIoSuccess => {
                self.set_flags(BUS_OWNER);
                self.begins();
            }
            StreamIoStatus::StreamIoTimeout => {
                debug!(format!(
                    "{}: Cannot lock device within {} ms, device seems to be busy\n",
                    self.name(),
                    self.lock_timeout.get() as i64
                ));
                self.finish_protocol(ProtocolResult::LockTimeout);
                return;
            }
            StreamIoStatus::StreamIoFault => {
                stream_error(&cmsg!(
                    self.name(),
                    b": Locking failed because of a device fault\n"
                ));
                self.finish_protocol(ProtocolResult::LockTimeout);
                return;
            }
            _ => {
                stream_error(&cmsg!(format!(
                    "StreamCore::lockCallback({}) unexpected status {}\n",
                    self.name(),
                    status.to_str()
                )));
                self.finish_protocol(ProtocolResult::Fault);
                return;
            }
        }
        self.started(self.write_request());
    }

    /// `writeCallback(status)`, the lock held.
    fn write_callback(&self, status: StreamIoStatus) {
        debug!(format!(
            "StreamCore::writeCallback({}, {})\n",
            self.name(),
            status.to_str()
        ));
        if !self.has(WRITE_PENDING) {
            stream_error(&cmsg!(format!(
                "{}: StreamCore::writeCallback({}) called unexpectedly\n",
                self.name(),
                status.to_str()
            )));
            return;
        }
        self.clear_flags(WRITE_PENDING);
        if status != StreamIoStatus::StreamIoSuccess {
            self.finish_protocol(ProtocolResult::WriteTimeout);
            return;
        }
        self.eval_command();
    }

    // Handle 'in' command

    /// What is in the input buffer waits for an `in`; it came with `status`.
    fn keep_input(&self, status: StreamIoStatus) {
        let kept = self.input_buffer.borrow().is_set();
        self.unparsed_input.set(kept.then_some(status));
        if kept {
            self.begin_age();
        } else {
            self.ages.take();
            self.ended_input.set(0);
            self.old_input.set(false);
        }
    }

    /// Only where a timeout ends the input is a record to go on at the newest.
    fn begin_age(&self) {
        if self.timeout_ends_input() {
            let ages = &mut *self.ages.borrow_mut();
            if let Ages::Parts { .. } = ages {
                *ages = Ages::Since(self.came(), Vec::new());
            }
        }
    }

    /// The `in` waits for more of what is kept.
    fn stand(&self) {
        if self.unasked() && self.timeout_ends_input() {
            self.begin_age();
            self.stands.set(Some(Instant::now()));
        }
    }

    fn stand_no_more(&self) {
        if let Some(stands) = self.stands.take() {
            self.ages.borrow_mut().stood(stands, self.came());
        }
    }

    /// Only a timeout ends the input: there is no terminator and the number
    /// of bytes is not limited.
    fn timeout_ends_input(&self) -> bool {
        !self.in_terminator.borrow().is_set() && self.max_input.get() == 0
    }

    /// No output of the record has asked for the input that comes.
    fn unasked(&self) -> bool {
        self.has(ASYNC_MODE) || !self.running()
    }

    /// What comes is the input of an I/O Intr record, but for the answer to the
    /// `@init` of a new connection.
    fn keeps_lines(&self) -> bool {
        self.unasked() || self.aside.borrow().is_some()
    }

    /// The bus's own terminator, where it ends the lines of the input for want
    /// of a protocol that tells their end.
    fn bus_terminator(&self) -> Option<Arc<[u8]>> {
        if self.unasked() {
            self.kept_terminator()
        } else {
            None
        }
    }

    /// More than a pause ends the lines that are kept.
    fn lines_have_ends(&self) -> bool {
        !self.timeout_ends_input() || self.kept_terminator().is_some()
    }

    /// [`Self::bus_terminator`] of what is kept.
    fn kept_terminator(&self) -> Option<Arc<[u8]>> {
        if !self.keeps_lines()
            || !self.timeout_ends_input()
            || self.in_terminator_defined.load(Ordering::Relaxed)
        {
            return None;
        }
        let terminator = self.bus().bus_input_terminator();
        (!terminator.is_empty()).then_some(terminator)
    }

    /// The connection is a new one. A line begun is dropped, unless its end is
    /// not for a terminator to tell. True for an `in` that waits with one: its
    /// read is to time out.
    fn input_ends(&self) -> bool {
        let waits = self.active_command.get() == IN;
        let begun = waits && self.input_buffer.borrow().is_set();
        let owed = self.aside.borrow().is_some();
        if owed {
            self.leave_kept();
            self.swap_aside();
        }
        self.cut_line.take();
        if owed || !waits {
            self.at_last_input(|| self.end_last_line());
        }
        self.old_input.set(self.input_buffer.borrow().is_set());
        for input in &mut self.behind.borrow_mut().inputs {
            input.old = true;
        }
        if owed {
            self.swap_aside();
        }
        if self.init_owed.get() == InitOwed::AtConnect {
            self.owe_now();
        }
        begun
    }

    /// Nothing that comes goes on with it.
    fn end_last_line(&self) {
        let timed = self.timeout_ends_input();
        if timed && self.is_whole() {
            // it is an input as it is
        } else if timed || self.is_whole() {
            self.end_begun_line();
        } else {
            self.drop_begun_line();
        }
    }

    /// The input kept needs no timeout to end.
    fn is_whole(&self) -> bool {
        let status = self.unparsed_input.get();
        status.is_some_and(|status| self.is_end(status))
    }

    /// What was kept last, or is skipped, is the begin of a line.
    fn has_begun(&self) -> bool {
        self.cut_line.borrow().is_some() || self.at_last_input(|| self.has_begun_line())
    }

    /// The input ends with the begin of a line.
    fn has_begun_line(&self) -> bool {
        let input = self.input_buffer.borrow();
        !self.is_whole() && self.whole_lines(&input) < input.length()
    }

    /// The `in` that waits reads an empty line and nothing else.
    fn asks_for_an_end(&self) -> bool {
        let code = self.code.borrow();
        self.active_command.get() == IN
            && CPtr::at_offset(code.bytes(), self.command_index.get()).peek() == 0
    }

    /// [`Self::has_begun`] of what is aside.
    fn has_begun_aside(&self) -> bool {
        self.aside.borrow().as_ref().is_some_and(|aside| {
            let begun = |last: &KeptInput| {
                !last.status.is_some_and(|status| self.is_end(status))
                    && self.whole_lines(&last.buffer) < last.buffer.length()
            };
            aside.cut.is_some() || aside.inputs.inputs.back().is_some_and(begun)
        })
    }

    /// The last input is what is aside.
    fn is_all_aside(&self) -> bool {
        !self.input_buffer.borrow().is_set()
            && self.behind.borrow().inputs.is_empty()
            && self.cut_line.borrow().is_none()
    }

    fn is_end(&self, status: StreamIoStatus) -> bool {
        status == StreamIoStatus::StreamIoEnd
            || status == StreamIoStatus::StreamIoTimeout && self.timeout_ends_input()
    }

    fn end_begun_line(&self) {
        if self.unparsed_input.get().is_some() {
            self.unparsed_input.set(Some(StreamIoStatus::StreamIoEnd));
            let buffer = self.input_buffer.borrow();
            let (lines, begun) = buffer.bytes().split_at(self.whole_lines(&buffer));
            let ended = if begun.is_empty() {
                0
            } else {
                let terminator = self.line_terminator();
                let before = lines.ends_with(&terminator).then_some(terminator.len());
                begun.len() + before.unwrap_or(0)
            };
            self.ended_input.set(ended);
        }
    }

    /// What there was of it. The lines before it are whole, and need no more
    /// input.
    fn drop_begun_line(&self) -> Option<StreamBuffer> {
        let status = self.unparsed_input.get()?;
        if self.is_end(status) {
            return None;
        }
        let input = self.input_buffer.take();
        let whole = self.whole_lines(&input);
        let (end, status) = match self.kept_terminator() {
            Some(terminator) if whole > 0 => {
                (whole - terminator.len(), StreamIoStatus::StreamIoEnd)
            }
            _ => (whole, status),
        };
        let begun = if whole == 0 {
            input
        } else {
            let (lines, begun) = input.bytes().split_at(whole);
            self.input_buffer.borrow_mut().set(&lines[..end]);
            StreamBuffer::from_bytes(begun)
        };
        self.ages.borrow_mut().cut_off(end, whole);
        self.keep_input(status);
        begun.is_set().then_some(begun)
    }

    /// The rest of `line` is skipped.
    fn cut(&self, line: &[u8], counted: bool) {
        let split = match self.longest_line() {
            usize::MAX => self.line_terminator().len().saturating_sub(1),
            longest => longest,
        };
        self.cut_line.replace(Some(CutLine {
            line: StreamBuffer::from_bytes(&line[line.len().saturating_sub(split)..]),
            counted,
            skipped: 0,
        }));
    }

    /// Input is missing behind a line begun: whether the rest of one is
    /// skipped now.
    fn cut_begun_line(&self) -> bool {
        if self.cut_line.borrow().is_none()
            && let Some(line) = self.at_last_input(|| self.drop_begun_line())
        {
            self.cut(line.bytes(), true);
        }
        self.cut_line.borrow().is_some()
    }

    /// No `in` accepts `input`: the line it goes on with is not joined with
    /// what comes later. A line that begins in it is, or the LF of a device
    /// with CR LF would cost the next line where the terminator is CR.
    fn refuse_input(&self, status: StreamIoStatus, input: &[u8]) {
        use StreamIoStatus::{StreamIoEnd, StreamIoSuccess, StreamIoTimeout};
        let cut = self.cut_line.borrow().is_some() || self.cut_over.get();
        if !self.lines_have_ends()
            || input.is_empty() && status != StreamIoEnd
            || !(cut || self.cut_begun_line())
        {
            return;
        }
        let Some(rest) = self.behind_cut_line(status, ReadInput::Bytes(input)) else {
            return;
        };
        let rest = StreamBuffer::from_bytes(rest.bytes());
        let begun = &rest.bytes()[self.whole_lines(&rest)..];
        if matches!(status, StreamIoSuccess | StreamIoTimeout) && !begun.is_empty() {
            self.begin_input();
            self.at_last_input(|| {
                self.append_input(status, begun.len() as isize, begun);
                self.keep_input(status);
            });
        }
    }

    /// The core was not told of the input during an iocPause, so not of the end
    /// of a line that is skipped either.
    pub(crate) fn hears_again(&self) {
        self.cut_line.take();
    }

    /// Input was lost: the `in` that finds no whole line before it ends its
    /// run. Losses with nothing between them are one.
    fn input_lost(&self) {
        if self.loses_input() && self.active_command.get() == IN {
            self.meet_loss();
        }
    }

    /// Whether there is one to be told of the loss.
    fn loses_input(&self) -> bool {
        stream_error(&cmsg!(
            self.name(),
            b": Input lost, too much came before the record read it\n"
        ));
        let accepted = self.has(ACCEPT_INPUT);
        if !self.skip_cut_line() && !accepted {
            return false;
        }
        if accepted {
            self.loss_waits();
        }
        true
    }

    /// What was lost came behind all input that is kept.
    fn loss_waits(&self) {
        self.at_last_input(|| self.drop_ended_line());
        let mut behind = self.behind.borrow_mut();
        match behind.inputs.back_mut() {
            Some(last) if last.status.is_none() && !last.old => last.lost = true,
            _ => behind.push_back(KeptInput {
                lost: true,
                ..KeptInput::default()
            }),
        }
    }

    fn input_limit(&self) -> usize {
        LONGEST_INPUT.max(self.max_input.get() as usize)
    }

    /// Whether `length` bytes with no end are more than a line may have with
    /// the begin of its terminator.
    fn is_too_long(&self, length: usize) -> bool {
        let limit = self.input_limit();
        length > limit && length >= limit + self.line_terminator().len()
    }

    fn say_too_long(&self) {
        stream_error(&cmsg!(
            self.name(),
            b": Input lost, protocol '",
            self.protocolname.borrow().cstr(),
            format!(
                "' keeps no more than {} bytes for an 'in' (MaxInput sets another limit)\n",
                self.input_limit()
            )
        ));
    }

    /// Too much is kept for the `in`s to come: the line begun is lost.
    fn lose_begun_line(&self) {
        self.say_too_long();
        if let Some(line) = self.at_last_input(|| self.drop_begun_line()) {
            self.cut(line.bytes(), true);
        }
        self.loss_waits();
    }

    /// Input that came before its `in`. Of what would be too much the line
    /// begun is lost first, up to its end in `input`.
    fn keep_early_input(&self, status: StreamIoStatus, size: isize, input: &[u8]) {
        use StreamIoStatus::StreamIoSuccess;
        let bounded = size > 0 && self.timeout_ends_input() && self.keeps_lines();
        let (last, last_length) = self.at_last_input(|| {
            (
                self.unparsed_input.get(),
                self.input_buffer.borrow().length(),
            )
        });
        let open = last == Some(StreamIoSuccess);
        let aside = self
            .aside
            .borrow()
            .as_ref()
            .map_or(0, |aside| aside.inputs.size);
        let before = self.input_buffer.borrow().length() + self.behind.borrow().size + aside;
        let too_long = if bounded {
            open && self.is_too_long(last_length)
        } else if size > 0 {
            let limit = self.input_limit() + self.in_terminator.borrow().length();
            let (full, was) = self.behind.borrow_mut().fills(before, limit);
            if full && was {
                self.lose_input(status, input);
                return;
            }
            full
        } else {
            false
        };
        if too_long {
            self.lose_begun_line();
            if self.cut_line.borrow().is_none() {
                self.lose_input(status, input);
            } else if let Some(rest) = self.behind_cut_line(status, ReadInput::Bytes(input)) {
                self.keep_early_input(status, rest.size(), rest.bytes());
            }
            return;
        }
        if bounded && !open {
            let (full, was) = self.behind.borrow_mut().fills(before, INPUT_SIZE);
            if full {
                if !was {
                    self.loses_input();
                }
                self.lose_input(status, input);
                return;
            }
        }
        if size > 0 {
            self.begin_input();
        }
        self.at_last_input(|| {
            self.append_input(status, size, input);
            self.keep_input(status);
        });
        if bounded
            && open
            && self.behind.borrow().is_full(before, INPUT_SIZE)
            && let Some(rest) = self.at_last_input(|| self.take_behind_open_line(input.len()))
        {
            self.behind.borrow_mut().full = true;
            self.loses_input();
            self.lose_input(status, rest.bytes());
        }
    }

    /// What comes now goes on with the last that is kept, but not with what is
    /// whole by itself or came by an earlier connection.
    fn begin_input(&self) {
        let lost = {
            let behind = self.behind.borrow();
            behind.inputs.back().is_some_and(|last| last.lost)
        };
        let begins = self.at_last_input(|| {
            if self.old_input.get() {
                self.drop_ended_line();
                let kept = lost || self.unparsed_input.get().is_some();
                self.old_input.set(kept);
                kept
            } else {
                self.keeps_lines() && self.is_whole()
            }
        });
        if begins {
            self.behind.borrow_mut().push_back(KeptInput::default());
        }
    }

    fn drop_ended_line(&self) {
        let mut input = KeptInput::default();
        self.swap_input(&mut input);
        input.drop_ended_line();
        self.swap_input(&mut input);
    }

    /// The input of the `in` is too long. Its first `end` bytes are the line,
    /// or more of that is to come.
    fn lose_line(&self, status: StreamIoStatus, end: Option<usize>) -> Taken {
        self.say_too_long();
        let input = self.input_buffer.take();
        if let Some(end) = end {
            self.input_buffer.borrow_mut().set(&input.bytes()[end..]);
            self.ages.borrow_mut().take_off(end);
        } else if status != StreamIoStatus::StreamIoTimeout
            && self.behind.borrow().inputs.is_empty()
        {
            self.cut(input.bytes(), true);
        }
        self.keep_input(status);
        let mut rest = KeptInput {
            lost: true,
            ..KeptInput::default()
        };
        self.swap_input(&mut rest);
        self.behind.borrow_mut().push_front(rest);
        self.meet_loss()
    }

    /// Whether what comes next is skipped up to the end of its line.
    fn skip_cut_line(&self) -> bool {
        let skips = self.lines_have_ends() && (self.has(ACCEPT_INPUT) || self.cut_begun_line());
        if skips {
            self.cut(&[], false);
        }
        skips
    }

    /// The last `size` bytes of the input went on with its last line: takes
    /// off what is behind the end of that, if they have it.
    fn take_behind_open_line(&self, size: usize) -> Option<StreamBuffer> {
        let terminator = self.kept_terminator()?;
        let rest = {
            let input = self.input_buffer.borrow();
            let from = (input.length() - size).saturating_sub(terminator.len() - 1);
            let end = usize::try_from(input.find(&terminator, from as isize)).ok()?;
            let line = end + terminator.len();
            let rest = StreamBuffer::from_bytes(&input.bytes()[line..]);
            drop(input);
            self.input_buffer.borrow_mut().truncate(end as isize);
            self.ages.borrow_mut().cut_off(end, line);
            rest
        };
        self.keep_input(StreamIoStatus::StreamIoEnd);
        rest.is_set().then_some(rest)
    }

    /// `input` is lost, with the begin of the line it leaves open.
    fn lose_input(&self, status: StreamIoStatus, input: &[u8]) {
        let (mut line, counted) = self
            .cut_line
            .take()
            .map_or((StreamBuffer::new(), true), |cut| (cut.line, cut.counted));
        line.append(input);
        let begun = &line.bytes()[self.whole_lines(&line)..];
        let is_whole =
            self.timeout_ends_input() && self.keeps_lines() && self.kept_terminator().is_none();
        if status == StreamIoStatus::StreamIoSuccess && !begun.is_empty() && !is_whole {
            self.cut(begun, counted);
        }
    }

    /// The run ends with the loss its `in` found. What came behind that is
    /// input behind what waited for the end of an `@init`. The `in` of such an
    /// `@init` leaves the loss to the record and starts over.
    fn meet_loss(&self) -> Taken {
        let mut behind = self.behind.take();
        if let Some(next) = behind.inputs.front_mut() {
            next.lost = false;
        }
        if self.aside.borrow().is_some() {
            let cut = self.cut_line.take();
            self.leave_broken_off();
            self.at_aside(|| {
                self.cut_line.take();
                self.loss_waits();
            });
            self.cut_line.replace(cut);
            self.keep_in_order(InputBehind::default(), behind);
            return Taken::Restart;
        }
        self.clear_input();
        self.finish_protocol(ProtocolResult::Fault);
        let kept = self.take_kept();
        self.keep_in_order(kept, behind);
        Taken::Done
    }

    /// The input is used up: whether there is one behind it, no loss between.
    fn next_input(&self) -> bool {
        let mut behind = self.behind.borrow_mut();
        if behind.inputs.front().is_none_or(|next| next.lost) {
            return false;
        }
        let next = behind.pop_front();
        drop(behind);
        self.swap_input(&mut next.unwrap_or_default());
        true
    }

    /// `f` with the last of what waits as the input.
    fn at_last_input<R>(&self, f: impl FnOnce() -> R) -> R {
        let last = self.behind.borrow_mut().pop_back();
        let Some(mut last) = last else {
            return f();
        };
        self.swap_input(&mut last);
        let done = f();
        self.swap_input(&mut last);
        self.behind.borrow_mut().push_back(last);
        done
    }

    fn swap_input(&self, kept: &mut KeptInput) {
        std::mem::swap(&mut *self.input_buffer.borrow_mut(), &mut kept.buffer);
        kept.status = self.unparsed_input.replace(kept.status);
        kept.ended = self.ended_input.replace(kept.ended);
        kept.old = self.old_input.replace(kept.old);
        kept.rest = self.rest.replace(kept.rest);
        std::mem::swap(&mut *self.ages.borrow_mut(), &mut kept.ages);
    }

    /// A line is begun, and a silence behind it is the timeout of its read. If
    /// it has an end that is the read of the `in` that waits, which gives one it
    /// found begun all its time.
    fn is_parted(&self) -> bool {
        self.has(ACCEPT_INPUT)
            && self.unasked()
            && (self.timeout_ends_input() || self.active_command.get() == IN && !self.found.get())
            && self.at_last_input(|| self.has_begun_line())
    }

    /// The port called back with an end alone: takes it as the end of the line
    /// begun last aside, or tells whether it is input of the run. A read of
    /// the run's own still brings it an empty answer.
    fn hears_end(&self) -> bool {
        let begun = self.is_all_aside() && self.has_begun_aside();
        if begun && !self.asks_for_an_end() {
            self.leave_to_record(StreamIoStatus::StreamIoEnd, ReadInput::Bytes(&[]));
            return false;
        }
        begun || self.has_begun()
    }

    /// A silence is over and ends a line cut. In a wait of an `@init` it ends
    /// one begun too, but what the `@init` has not taken may be its answer yet:
    /// that is parted there as it is left to the record. Its `in` ends no line
    /// begun, with its own read or a look. Where a silence alone ends the input
    /// it is a terminator, whatever command but that `in` stands.
    fn silence_ends(&self, paused: bool) {
        let is_timed = || paused || self.is_timed();
        let mut cut = self.cut_over.get();
        cut |= self.timeout_ends_input() && self.cut_line.take().is_some();
        if self.aside.borrow().is_some() {
            if self.timeout_ends_input() {
                let all_aside = self.is_all_aside();
                cut |= all_aside && self.silence_ends_aside();
                if self.active_command.get() != IN {
                    let end = || {
                        self.at_last_input(|| {
                            if self.has_begun_line() {
                                self.keep_input(StreamIoStatus::StreamIoTimeout);
                            }
                        })
                    };
                    if all_aside {
                        self.at_aside(end);
                    } else {
                        end();
                    }
                }
            } else if self.active_command.get() != IN {
                if self.is_all_aside() {
                    if self.at_aside(is_timed) {
                        self.silence_ends_aside();
                    }
                } else if is_timed() {
                    self.at_last_input(|| {
                        let size = self.input_buffer.borrow().length();
                        self.ages.borrow_mut().silent_behind(size);
                    });
                }
            }
        } else if !self.running() && !self.timeout_ends_input() && is_timed() {
            self.at_last_input(|| self.drop_begun_line());
        }
        self.cut_over.set(cut);
    }

    /// ReadTimeout runs behind the last input: it does not behind a line begun
    /// in one piece with the end of the line before, as in C.
    fn is_timed(&self) -> bool {
        self.at_last_input(|| {
            let whole = self.whole_lines(&self.input_buffer.borrow());
            matches!(&*self.ages.borrow(), Ages::Parts { last, .. } if *last >= whole as isize)
        })
    }

    /// The silence is behind all that is aside. Whether it ends a line cut.
    fn silence_ends_aside(&self) -> bool {
        self.at_aside(|| {
            if !self.timeout_ends_input() {
                self.at_last_input(|| self.drop_begun_line());
            }
            self.timeout_ends_input() && self.cut_line.take().is_some()
        })
    }

    /// What of `input` is behind the line a loss has cut; `None` when that
    /// line is all there is to tell of it. Where a timeout ends the input it
    /// ends that line too, or a device that sends no terminator is not heard
    /// again.
    fn behind_cut_line<'a>(
        &self,
        status: StreamIoStatus,
        input: ReadInput<'a>,
    ) -> Option<ReadInput<'a>> {
        use StreamIoStatus::{StreamIoEnd, StreamIoSuccess, StreamIoTimeout};
        let mut cut_line = self.cut_line.borrow_mut();
        let Some(CutLine {
            line,
            counted,
            skipped,
        }) = cut_line.as_mut()
        else {
            return Some(input);
        };
        let terminator = self.line_terminator();
        let timeout_ends = self.timeout_ends_input();
        if timeout_ends && self.keeps_lines() && terminator.is_empty() {
            *cut_line = None;
            let ends_it = status == StreamIoEnd && input.size() == 0;
            return (!ends_it).then_some(input);
        }
        let input = input.bytes();
        if !self.unasked() {
            *skipped += input.len();
        }
        let before = line.length();
        line.append(input);
        let longest = self.longest_line();
        let end = if *counted {
            line_end(line, 0, &terminator, longest)
        } else {
            let full = (line.length() >= longest).then_some(line.length());
            line_end(line, 0, &terminator, usize::MAX).or(full)
        };
        let rest = end.map_or(&[][..], |end| &input[end - before..]);
        let timed_out = timeout_ends && status == StreamIoTimeout;
        if end.is_some() || status == StreamIoEnd || timed_out {
            *cut_line = None;
        } else {
            if longest == usize::MAX {
                let split = terminator.len().saturating_sub(1);
                line.remove_front(line.length().saturating_sub(split));
            }
        }
        (!rest.is_empty() || !timed_out && !matches!(status, StreamIoSuccess | StreamIoEnd))
            .then_some(ReadInput::Bytes(rest))
    }

    /// Whether a run that has asked for its input has skipped enough of a line:
    /// it holds the bus.
    fn skips_too_much(&self) -> bool {
        let limit = self.input_limit();
        let mut cut_line = self.cut_line.borrow_mut();
        let skipped = cut_line
            .as_mut()
            .filter(|cut| cut.skipped > limit)
            .map(|cut| cut.skipped = 0);
        skipped.is_some()
    }

    /// When the input came that is being read, which may have waited for the
    /// record since.
    fn came(&self) -> Instant {
        self.driver_called.get().unwrap_or_else(Instant::now)
    }

    fn longest_line(&self) -> usize {
        match self.max_input.get() {
            0 => usize::MAX,
            max_input => max_input as usize,
        }
    }

    /// What ends a line of the input, the protocol's or else the bus's; empty
    /// for none.
    fn line_terminator(&self) -> Arc<[u8]> {
        let own = self.in_terminator.borrow();
        if own.is_set() {
            own.bytes().into()
        } else {
            self.kept_terminator().unwrap_or_default()
        }
    }

    /// The length of the lines in `buffer` that have come whole.
    fn whole_lines(&self, buffer: &StreamBuffer) -> usize {
        let (terminator, longest) = (self.line_terminator(), self.longest_line());
        let mut whole = 0;
        while let Some(end) = line_end(buffer, whole, &terminator, longest) {
            whole = end;
        }
        whole
    }

    /// What is kept and comes with no run under way is the input of an I/O Intr
    /// run.
    fn awaits_input(&self) -> bool {
        !self.running() && self.has(ACCEPT_INPUT)
    }

    /// What is kept up to the last that is `aside` waits for the end of the
    /// `@init`.
    fn put_aside(&self, aside: impl Fn(&KeptInput) -> bool) {
        let mut behind = self.take_kept();
        let count = behind
            .inputs
            .iter()
            .rposition(aside)
            .map_or(0, |last| last + 1);
        self.aside.borrow_mut().get_or_insert_with(Aside::now);
        for mut input in (0..count).map_while(|_| behind.pop_front()) {
            while let Some(first) = input.split_at_silence() {
                self.add_aside(first);
                self.silence_ends_aside();
            }
            self.add_aside(input);
        }
        self.behind.replace(behind);
        self.next_input();
    }

    /// `input` came behind all that is aside, and goes on with a line begun
    /// there.
    fn add_aside(&self, mut input: KeptInput) {
        self.at_aside(|| {
            let cut = self.cut_line.borrow().is_some();
            if input.lost {
                self.cut_line.take();
            } else {
                let Some(status) = input.status else {
                    return;
                };
                if cut {
                    let rest = self
                        .behind_cut_line(status, ReadInput::Bytes(input.buffer.bytes()))
                        .map(|rest| StreamBuffer::from_bytes(rest.bytes()));
                    let Some(rest) = rest.filter(|rest| rest.is_set()) else {
                        return;
                    };
                    let skipped = input.buffer.length() - rest.length();
                    input.ages.take_off(skipped);
                    input.buffer = rest;
                }
            }
            let joins = !input.lost
                && self.at_last_input(|| {
                    let status = self.unparsed_input.get();
                    status.is_some_and(|status| !self.is_end(status))
                        && self.old_input.get() == input.old
                });
            if joins {
                self.at_last_input(|| {
                    let from = self.input_buffer.borrow().length();
                    let ages = &mut *self.ages.borrow_mut();
                    ages.join(from, &input.ages, || self.came());
                    self.input_buffer.borrow_mut().append(input.buffer.bytes());
                    self.unparsed_input.set(input.status);
                    self.ended_input.set(input.ended);
                });
            } else {
                let mut kept = self.take_kept();
                kept.add(input);
                self.behind.replace(kept);
                self.next_input();
            }
        });
    }

    /// The `@init` is through with what is kept: it is the record's.
    fn leave_kept(&self) {
        if self.unparsed_input.get().is_none() {
            self.keep_input(StreamIoStatus::StreamIoSuccess);
        }
        self.put_aside(|_| true);
        let cut = self.cut_line.take();
        if let Some(aside) = &mut *self.aside.borrow_mut()
            && cut.is_some()
        {
            aside.cut = cut;
        }
    }

    /// [`Self::leave_kept`], and nothing goes on with a line begun.
    fn leave_broken_off(&self) {
        self.leave_kept();
        self.at_aside(|| self.at_last_input(|| self.drop_begun_line()));
    }

    /// `input` came behind what is aside and is no answer to the `@init`.
    fn leave_to_record(&self, status: StreamIoStatus, input: ReadInput<'_>) {
        self.at_aside(|| {
            if let Some(rest) = self.behind_cut_line(status, input) {
                self.keep_early_input(status, rest.size(), rest.bytes());
            }
        });
    }

    /// [`Self::leave_to_record`] of what an `in` kept, with its `silences`.
    fn leave_refused(&self, status: StreamIoStatus, refused: &[u8], silences: &[usize]) {
        let mut from = 0;
        for &silence in silences.iter().filter(|silence| **silence < refused.len()) {
            let input = ReadInput::Bytes(&refused[from..silence]);
            self.leave_to_record(StreamIoStatus::StreamIoSuccess, input);
            self.silence_ends_aside();
            from = silence;
        }
        self.leave_to_record(status, ReadInput::Bytes(&refused[from..]));
    }

    /// `f` with what is aside as what waits for an `in`.
    fn at_aside<R>(&self, f: impl FnOnce() -> R) -> R {
        self.swap_aside();
        let done = f();
        self.swap_aside();
        done
    }

    fn swap_aside(&self) {
        let mut kept = self.take_kept();
        if let Some(aside) = &mut *self.aside.borrow_mut() {
            std::mem::swap(&mut aside.inputs, &mut kept);
            std::mem::swap(&mut aside.cut, &mut *self.cut_line.borrow_mut());
        }
        self.behind.replace(kept);
        self.next_input();
    }

    /// All the `@init` has not taken is the next input again.
    fn take_back(&self) {
        if self.aside.borrow().is_none() {
            return;
        }
        self.leave_kept();
        let Some(Aside {
            mut inputs,
            since,
            cut,
        }) = self.aside.take()
        else {
            return;
        };
        let now = Instant::now();
        for input in &mut inputs.inputs {
            input.ages.stood(since, now);
        }
        self.behind.replace(inputs);
        self.next_input();
        self.cut_line.replace(cut);
        self.late.set(Late::No);
    }

    fn take_kept(&self) -> InputBehind {
        let mut input = KeptInput::default();
        self.swap_input(&mut input);
        let mut kept = self.behind.take();
        if input.status.is_some() {
            kept.push_front(input);
        }
        kept
    }

    fn keep_in_order(&self, mut inputs: InputBehind, later: InputBehind) {
        inputs.full = later.full;
        for input in later.inputs {
            inputs.add(input);
        }
        self.behind.replace(inputs);
        self.next_input();
    }

    /// No `in` gets what is in the input buffer.
    fn drop_input(&self) {
        self.behind.take();
        self.late.set(Late::No);
        self.clear_input();
    }

    fn clear_input(&self) {
        self.input_buffer.borrow_mut().clear();
        self.unparsed_input.set(None);
        self.ended_input.set(0);
        self.old_input.set(false);
        self.rest.set(false);
        self.ages.take();
        self.stands.set(None);
    }

    /// `evalIn`
    fn eval_in(&self) -> Result<(), ProtocolResult> {
        self.set_flags(ACCEPT_INPUT);
        let mut expected_input;
        let mut begun;
        loop {
            (expected_input, begun) = (self.max_input.get() as isize, false);
            // handle early input
            if let Some(status) = self.unparsed_input.get() {
                debug!(
                    format!("StreamCore::evalIn({}): early input: ", self.name()),
                    self.input_buffer.borrow().expand(),
                    b"\n"
                );
                match self.take_input(status, ReadInput::Bytes(&[])) {
                    Taken::Done => return Ok(()),
                    // -1: don't know how much
                    Taken::More(size) => (expected_input, begun) = (size.max(0), true),
                    Taken::Restart => continue,
                }
            } else if self.next_input() {
                continue;
            }
            if self.behind.borrow().inputs.is_empty() {
                break;
            }
            let Taken::Restart = self.meet_loss() else {
                return Ok(());
            };
        }
        if begun {
            self.stand();
        }
        self.found.set(begun);
        if self.late.get() != Late::No {
            self.late.set(Late::Asks);
        }
        if self.has(ASYNC_MODE) {
            // release bus
            if self.has(BUS_OWNER) {
                debug!(format!(
                    "StreamCore::evalIn({}): unlocking bus\n",
                    self.name()
                ));
                self.unlock_bus();
            }
            let (bus, poll_period) = (self.bus(), self.poll_period.get());
            let read_timeout = self.read_timeout.get();
            return accepted(if begun {
                let timeout_ends = self.timeout_ends_input();
                bus.bus_read_more_request(poll_period, read_timeout, expected_input, timeout_ends)
            } else {
                bus.bus_read_request(poll_period, read_timeout, expected_input, true)
            });
        }
        let mut reply_timeout = self.reply_timeout.get();
        if let Some(asks) = self.asks.get() {
            let waited = asks.waited();
            if (asks.read || reply_timeout > 0) && waited >= self.answer_time() {
                return Err(self.no_answer());
            }
            reply_timeout = reply_timeout.saturating_sub(waited);
            if begun && self.timeout_ends_input() {
                let pause = match reply_timeout {
                    0 => self.read_timeout.get(),
                    left => left.min(self.read_timeout.get()),
                };
                return accepted(self.bus().bus_read_more_request(
                    pause,
                    pause,
                    expected_input,
                    true,
                ));
            }
        }
        // continue with readCallback() in another thread
        accepted(self.bus().bus_read_request(
            reply_timeout,
            self.read_timeout.get(),
            expected_input,
            false,
        ))
    }

    /// `readCallback(status, input, size)`, the lock held: the number of
    /// bytes to read additionally, -1 when not known. C's check for an
    /// illegal status has no counterpart; the enum holds none.
    fn read_callback(&self, status: StreamIoStatus, input: ReadInput<'_>) -> isize {
        self.stand_no_more();
        if input.size() > 0 {
            self.found.set(false);
        }
        if self.late.get() == Late::Asks
            && self.active_command.get() == IN
            && !self.bus().bus_found_at_once()
        {
            let whole = self.whole_lines(&self.input_buffer.borrow());
            self.late.set(if whole > 0 && self.holds_input(whole) {
                Late::Yes
            } else {
                Late::No
            });
        }
        let input = if !self.has(ACCEPT_INPUT) {
            Some(input)
        } else if self.cut_over.take() && input.size() == 0 && self.unasked() {
            None
        } else {
            self.behind_cut_line(status, input)
        };
        let taken = match input {
            Some(input) => self.take_input(status, input),
            None if self.active_command.get() != IN => Taken::Done,
            None if self.skips_too_much() => {
                self.say_too_long();
                self.meet_loss()
            }
            None => Taken::Restart,
        };
        match taken {
            Taken::Done => 0,
            Taken::More(size) => {
                self.stand();
                size
            }
            Taken::Restart => {
                let asks = self.asks.get();
                self.asks.set(asks.map(|asks| Asks { read: true, ..asks }));
                self.started(self.eval_in());
                0
            }
        }
    }

    /// How long an `in` goes on past what is no answer to it, in ms.
    fn answer_time(&self) -> u64 {
        match self.reply_timeout.get() {
            0 => self.read_timeout.get(),
            time => time,
        }
    }

    /// The `in` has waited for all its time: what that is to the run.
    fn no_answer(&self) -> ProtocolResult {
        let refused = self.asks.get().is_some_and(|asks| asks.refused);
        let (result, what) = if refused {
            (ProtocolResult::ScanError, "No reply that matches")
        } else {
            (ProtocolResult::ReplyTimeout, "No reply")
        };
        if self.check_should_print(result) {
            stream_error(&cmsg!(
                format!(
                    "{}: {what} within {} ms to \"",
                    self.name(),
                    self.answer_time() as i64
                ),
                self.output_line.borrow().expand(),
                b"\"\n"
            ));
        }
        result
    }

    /// The port was too busy for the read of an `in` that has had its time, and
    /// was heard all the same.
    fn heard_no_answer(&self) -> bool {
        self.asks
            .get()
            .is_some_and(|asks| asks.refused && asks.waited() >= self.answer_time())
    }

    fn take_input(&self, status: StreamIoStatus, given: ReadInput<'_>) -> Taken {
        use StreamIoStatus::*;
        let size = given.size();
        let input = given.bytes();
        let arrived = if status == StreamIoFault && self.heard_no_answer() {
            StreamIoNoReply
        } else {
            status
        };
        let mut status = arrived;
        if self.has(ABORTED) {
            return Taken::Done;
        }

        debug!(
            format!(
                "StreamCore::readCallback({}, {} input=\"",
                self.name(),
                status.to_str()
            ),
            StreamBuffer::from_bytes(input).expand(),
            // C prints the size_t: a take-back of 1 is 18446744073709551615
            format!("\", size={})\n", size as usize)
        );

        if !self.has(ACCEPT_INPUT) {
            stream_error(&cmsg!(
                format!(
                    "{}: StreamCore::readCallback({}, \"",
                    self.name(),
                    status.to_str()
                ),
                StreamBuffer::from_bytes(input).expand(),
                b"\") called unexpectedly\n"
            ));
            self.refuse_input(status, input);
            return Taken::Done;
        }
        match status {
            StreamIoTimeout => {
                if self.timeout_ends_input() {
                    status = StreamIoEnd;
                }
                // else timeout might be ok if we find a terminator
            }
            StreamIoSuccess | StreamIoEnd => {}
            StreamIoNoReply => {
                if self.has(ASYNC_MODE) {
                    // just restart in asyn mode
                    debug!(format!(
                        "StreamCore::readCallback({}) no async input: just restart\n",
                        self.name()
                    ));
                    return Taken::Restart;
                }
                let result = self.no_answer();
                if self.aside.borrow().is_none() {
                    self.drop_input();
                }
                self.finish_protocol(result);
                return Taken::Done;
            }
            StreamIoFault => {
                let msg = {
                    let buffer = self.input_buffer.borrow();
                    let n = buffer.length();
                    cmsg!(
                        format!(
                            "{}: I/O error after reading {} byte{}: \"{}",
                            self.name(),
                            n,
                            if n == 1 { "" } else { "s" },
                            if n > 20 { "..." } else { "" }
                        ),
                        buffer.expand_range(-20, 20),
                        b"\"\n"
                    )
                };
                stream_error(&msg);
                if self.aside.borrow().is_some() {
                    self.leave_broken_off();
                } else {
                    self.drop_input();
                }
                self.finish_protocol(ProtocolResult::Fault);
                return Taken::Done;
            }
        }
        self.hooks.input_hook(self, input);
        let before_output = self.unsent.get() && self.begun.get() || self.has(LOCK_PENDING);
        let waits = self.active_command.get() == IN;
        if self.aside.borrow().is_some() && before_output
            || size == 0
                && arrived == StreamIoStatus::StreamIoEnd
                && !waits
                && self.is_all_aside()
                && self.has_begun_aside()
        {
            self.leave_kept();
            self.leave_to_record(arrived, given);
            return if waits { Taken::Restart } else { Taken::Done };
        }
        if !waits {
            // early input, stop here and wait for in command
            self.keep_early_input(arrived, size, input);
            return Taken::Done;
        }
        self.append_input(arrived, size, input);

        // prepare to parse the input
        let command_start = self.command_index.get();
        let mut end: isize = -1;
        let mut termlen = 0;
        let max_input = self.max_input.get();
        let length = self.input_buffer.borrow().length();
        if arrived == StreamIoTimeout && length == 0 && self.aside.borrow().is_some() {
            // what the timeout was for is the record's
            return Taken::Restart;
        }

        {
            let terminator = self.in_terminator.borrow();
            if terminator.is_set() {
                // look for terminator
                // performance issue for long inputs that come in chunks:
                // do not parse old chunks again or performance decreases to O(n^2)
                // but make sure to get all terminators in multi-line input
                let start = if self.unparsed_input.get().is_some() {
                    // multi-line input sets 'unparsedInput' and removes the line
                    // remaining unparsed lines are left at start of inputBuffer
                    0
                } else {
                    // long line does not set 'unparsedInput' but keeps
                    // already parsed chunks in inputBuffer
                    // start parsing at beginning of new data
                    // but beware of split terminators
                    (length as isize - size - terminator.length() as isize).max(0)
                };
                end = self.input_buffer.borrow().find(terminator.bytes(), start);
                if end >= 0 {
                    termlen = terminator.length();
                    debug!(
                        format!("StreamCore::readCallback({}) inTerminator ", self.name()),
                        terminator.expand(),
                        format!(" at position {end}\n")
                    );
                } else {
                    debug!(
                        format!("StreamCore::readCallback({}) inTerminator ", self.name()),
                        terminator.expand(),
                        b" not found\n"
                    );
                }
            }
        }
        if status == StreamIoEnd && end < 0 {
            // no terminator but end flag
            debug!(format!(
                "StreamCore::readCallback({}) end flag received\n",
                self.name()
            ));
            end = length as isize;
        }
        if max_input != 0 && end < 0 && max_input <= length as u64 {
            // no terminator but maxInput bytes read
            debug!(format!(
                "StreamCore::readCallback({}) maxInput size {} reached\n",
                self.name(),
                max_input
            ));
            end = max_input as isize;
        }
        if max_input != 0 && end >= 0 && end as u64 > max_input {
            // limit input length to maxInput (ignore terminator)
            end = max_input as isize;
            termlen = 0;
        }
        if end >= 0 {
            // be forgiving with timeout because end is found
            if status == StreamIoTimeout {
                status = StreamIoEnd;
            }
        }
        if end > self.input_limit() as isize || end < 0 && self.is_too_long(length) {
            return self.lose_line(arrived, (end >= 0).then_some(end as usize + termlen));
        }
        if end < 0 {
            // no end found
            if status != StreamIoTimeout {
                // input is incomplete - wait for more
                debug!(format!(
                    "StreamCore::readCallback({}) wait for more input\n",
                    self.name()
                ));
                self.set_flags(ACCEPT_INPUT);
                // it has been searched
                self.unparsed_input.set(None);
                return Taken::More(if max_input != 0 {
                    max_input as isize - length as isize
                } else {
                    -1 // We don't know for how much to wait
                });
            }
            if self.aside.borrow().is_some() {
                self.keep_input(StreamIoSuccess);
                self.leave_kept();
                return Taken::Restart;
            }
            // try to parse what we got
            end = length as isize;
            if self.has(ASYNC_MODE) {
                debug!(format!(
                    "StreamCore::readCallback({}) async timeout: just restart\n",
                    self.name()
                ));
                self.clear_input();
                self.command_index.set(command_start);
                return Taken::Restart;
            } else if self.check_should_print(ProtocolResult::ReadTimeout) {
                let msg = cmsg!(
                    format!(
                        "{}: Timeout after reading {} byte{} \"{}",
                        self.name(),
                        end,
                        if end == 1 { "" } else { "s" },
                        if end > 20 { "..." } else { "" }
                    ),
                    self.input_buffer.borrow().expand_from(-20),
                    b"\"\n"
                );
                stream_error(&msg);
            }
        }

        let whole = Line {
            text: end as usize,
            line: end as usize + termlen,
        };
        let is_input = if self.aside.borrow().is_some() {
            if !self.find_answer(whole, arrived) {
                return Taken::Restart;
            }
            true
        } else {
            self.set_one_input(whole)
        };
        debug!(
            format!("StreamCore::readCallback({}) input line: \"", self.name()),
            self.input_line.borrow().expand(),
            b"\"\n"
        );
        let caller = MatchCaller::Read {
            status,
            arrived,
            command_start,
        };
        if !is_input {
            return self.match_done(caller, false);
        }
        match self.match_input(caller) {
            Some(matches) => self.match_done(caller, matches),
            None => Taken::Done,
        }
    }

    /// Whether `whole`, or a line of it, answers the `@init` an I/O Intr record
    /// waits behind: the input begins with it then. The rest is the record's.
    fn find_answer(&self, whole: Line, arrived: StreamIoStatus) -> bool {
        use StreamIoStatus::StreamIoEnd;
        let terminator = self
            .kept_terminator()
            .filter(|terminator| self.first_line(terminator, whole.text).is_some());
        let (found, mut refused) = match &terminator {
            Some(terminator) => self.find_input(terminator, whole, &mut look_far(whole.text)),
            None => (self.is_input(&[], whole), StreamBuffer::new()),
        };
        let silences = self.ages.borrow().silences().to_vec();
        self.ages.borrow_mut().take_off(refused.length());
        if !found {
            let left = whole.line - refused.length();
            refused.append(&self.input_buffer.borrow().bytes()[..left]);
            self.input_buffer.borrow_mut().remove_front(left);
            self.ages.borrow_mut().take_off(left);
            self.keep_input(arrived);
            self.leave_refused(arrived, refused.bytes(), &silences);
            let asks = self.asks.get();
            self.asks.set(asks.map(|asks| Asks {
                refused: true,
                ..asks
            }));
            return false;
        }
        let status = self.unparsed_input.replace(Some(arrived));
        if let Some(terminator) = &terminator
            && refused.is_set()
        {
            let end = refused.length() - terminator.len();
            self.leave_refused(StreamIoEnd, &refused.bytes()[..end], &silences);
        }
        self.at_aside(|| {
            // the answer is not in the middle of a line
            self.cut_line.take();
            self.at_last_input(|| {
                if self.lines_have_ends() {
                    self.drop_begun_line();
                } else if self.unparsed_input.get().is_some() {
                    self.unparsed_input.set(Some(StreamIoEnd));
                }
            });
        });
        self.unparsed_input.set(status);
        true
    }

    /// `whole` is the next input, or what of it is; false when none is. A run
    /// whose next input has waited for [`MAX_LAG`] begins with the newest one
    /// for its `in`, and so does every run after it until the record has
    /// waited for its device: what came before is dropped.
    fn set_one_input(&self, whole: Line) -> bool {
        let begins = || !self.read.get() && self.unasked() && self.timeout_ends_input();
        if self.late.get() == Late::No || !begins() {
            let is_one = self.set_next_input(whole);
            let one = self.one.get();
            if !is_one || !self.is_old(one) || !begins() {
                return is_one;
            }
            let length = self.input_buffer.borrow().length();
            if !self.holds_input(length) {
                self.set_input(one);
                return true;
            }
        }
        self.set_next_input(self.skip_old_input())
    }

    fn set_next_input(&self, whole: Line) -> bool {
        if let Some(terminator) = self.bus_terminator()
            && (self.rest.get() || self.first_line(&terminator, whole.text).is_some())
        {
            return self.choose_input(&terminator, whole);
        }
        self.set_input(whole);
        true
    }

    /// The input line is the text of `line`, the first of the input.
    fn set_input(&self, line: Line) {
        self.input_line
            .borrow_mut()
            .set(&self.input_buffer.borrow().bytes()[..line.text]);
        self.one.set(line);
    }

    /// The first line within the first `text` bytes of the input, where
    /// `terminator` ends one.
    fn first_line(&self, terminator: &[u8], text: usize) -> Option<Line> {
        let end = usize::try_from(self.input_buffer.borrow().find(terminator, 0)).ok()?;
        let line = end + terminator.len();
        (line <= text).then_some(Line { text: end, line })
    }

    /// Which of the lines of a piece are the next input: all of them, as in
    /// C, else those found by [`Self::find_input`]. No try makes a put, for
    /// only one match may: that of the lines found, or where there are none
    /// that of the whole piece, which fails. The rest of a piece has had its
    /// match, so it is dropped with none.
    fn choose_input(&self, terminator: &[u8], whole: Line) -> bool {
        let mut far = look_far(whole.text);
        let (found, mut skipped) = self.find_input(terminator, whole, &mut far);
        if found || self.rest.get() {
            self.ages.borrow_mut().take_off(skipped.length());
            self.rest.set(self.rest.get() || skipped.is_set());
            return found;
        }
        if skipped.is_set() {
            let mut input = self.input_buffer.borrow_mut();
            skipped.append(input.bytes());
            *input = skipped;
        }
        self.set_input(whole);
        true
    }

    /// Takes the lines before the next input in `whole` off the input, or all
    /// but the last where there is none. What is left of [`look_far`] is `far`.
    fn find_input(&self, terminator: &[u8], whole: Line, far: &mut Far) -> (bool, StreamBuffer) {
        let spelt = self.lines_spelt(terminator);
        let mut left = whole;
        let mut skipped = StreamBuffer::new();
        // what is left at the last line an input can begin with
        let mut last = None;
        if !self.rest.get() && self.is_one_input(terminator, spelt, whole) {
            return (true, skipped);
        }
        loop {
            match self.begins_with(terminator, spelt, left, far) {
                Begins::Input => return (true, skipped),
                Begins::Other { over: true } if last.is_none() => {
                    let input = self.input_buffer.borrow();
                    let blank = blank_lines(terminator, &input.bytes()[..left.text]);
                    last = Some(left.text - blank);
                }
                Begins::Other { .. } => {}
            }
            let line = self.first_line(terminator, left.text);
            let Some(Line { line, .. }) = line.filter(|line| line.line < left.text) else {
                break;
            };
            if last.is_some_and(|last| left.text - line < last) {
                break;
            }
            let mut input = self.input_buffer.borrow_mut();
            skipped.append(&input.bytes()[..line]);
            input.remove_front(line);
            left.text -= line;
            left.line -= line;
        }
        self.one.set(left);
        (false, skipped)
    }

    /// Whether a piece is one input, or its first lines are and the rest of it
    /// is ignored.
    fn is_one_input(&self, terminator: &[u8], spelt: Option<(usize, bool)>, whole: Line) -> bool {
        let first = match spelt {
            Some(spelt) => self.first_lines(terminator, spelt, whole),
            None => whole,
        };
        match self.fit(terminator, whole) {
            Fit::All { unsure } => !unsure || first.text == whole.text,
            Fit::Lines { read, .. } if self.has(IGNORE_EXTRA_INPUT) => {
                let line = if spelt.is_some() {
                    Some(first).filter(|line| read.is_none_or(|read| read.text <= line.text))
                } else {
                    read
                };
                if !line.is_some_and(|line| self.is_input(terminator, line)) {
                    self.set_input(whole);
                }
                true
            }
            _ => false,
        }
    }

    /// What `left` begins with: as many lines as the `in` spells out, matched
    /// alone as if no more had come, else all it reads.
    fn begins_with(
        &self,
        terminator: &[u8],
        spelt: Option<(usize, bool)>,
        left: Line,
        far: &mut Far,
    ) -> Begins {
        let mut lines = LOOK_AHEAD;
        if let Some(spelt) = spelt {
            if self.is_input(terminator, self.first_lines(terminator, spelt, left)) {
                return Begins::Input;
            }
            lines = lines.max(spelt.0.saturating_mul(2));
        }
        // a format that has read over a line end may fail at what is behind it
        let mut over = false;
        let mut ahead = self.first_lines(terminator, (lines, true), left);
        loop {
            let fit = self.fit(terminator, ahead);
            over |= match fit {
                Fit::No { over, .. } | Fit::Lines { over, .. } => over,
                Fit::All { .. } => {
                    let code = self.code.borrow();
                    let code = CPtr::at_offset(code.bytes(), self.command_index.get());
                    self.reads_over(terminator, &literals(code), false)
                }
            };
            let all = match fit {
                Fit::All { .. } => true,
                Fit::Lines { read: None, .. } => self.has(IGNORE_EXTRA_INPUT),
                _ => false,
            };
            // what comes behind is not to change it
            let looks_on = match fit {
                Fit::No { looks_on, .. } => looks_on,
                _ => LooksOn::No,
            };
            let wants_more = all || looks_on > far.vain;
            let reads_on =
                wants_more || looks_on == LooksOn::No && self.consumed_input.get() > ahead.text / 2;
            if ahead.text == left.text {
                far.vain = far.vain.max(looks_on);
            }
            if ahead.text < left.text && reads_on {
                lines = lines.saturating_mul(2);
                let more = self.first_lines(terminator, (lines, true), left);
                let Some(bytes) = far.bytes.checked_sub(more.text) else {
                    let input = self.input_buffer.borrow();
                    let read = &input.bytes()[..ahead.text];
                    let blank = blank_lines(terminator, read) == read.len();
                    return Begins::Other {
                        over: over || wants_more && !blank,
                    };
                };
                far.bytes = bytes;
                ahead = more;
                continue;
            }
            return match fit {
                Fit::All { .. } => Begins::Input,
                Fit::Lines { read: None, .. } if all => Begins::Input,
                Fit::Lines {
                    read: Some(read), ..
                } if matches!(self.fit(terminator, read), Fit::All { .. }) => Begins::Input,
                _ => Begins::Other { over },
            };
        }
    }

    /// Whether `line`, the first of the input, waits for [`MAX_LAG`].
    fn is_old(&self, line: Line) -> bool {
        let inside = line.line < self.input_buffer.borrow().length();
        self.ages.borrow().is_old(inside.then_some(line.line))
    }

    /// Whether there is an input for the `in` in the first `length` bytes.
    fn holds_input(&self, length: usize) -> bool {
        let input = self.input_buffer.take();
        self.input_buffer.borrow_mut().set(&input.bytes()[..length]);
        let newest = self.newest_input(&self.bus_terminator().unwrap_or_default());
        self.input_buffer.replace(input);
        newest.is_some()
    }

    /// Drops all input before the newest one, which is in what is left.
    fn skip_old_input(&self) -> Line {
        let terminator = self.bus_terminator().unwrap_or_default();
        let mut behind = self.behind.take();
        let mut piece = KeptInput::default();
        self.swap_input(&mut piece);
        behind.push_front(piece);
        let waiting = behind.inputs.iter().skip(1);
        let last = waiting.take_while(|next| next.is_whole()).count();
        let (piece, from) = (0..=last)
            .rev()
            .find_map(|piece| {
                self.swap_input(&mut behind.inputs[piece]);
                let from = self.newest_input(&terminator);
                self.swap_input(&mut behind.inputs[piece]);
                Some((piece, from?))
            })
            .unwrap_or((last, 0));
        for _ in 0..=piece {
            self.swap_input(&mut behind.pop_front().unwrap_or_default());
        }
        self.behind.replace(behind);
        if piece > 0 || from > 0 {
            self.late.set(Late::Yes);
        }
        if from > 0 {
            self.input_buffer.borrow_mut().remove_front(from);
            self.ages.borrow_mut().take_off(from);
            self.rest.set(true);
        }
        let length = self.input_buffer.borrow().length();
        Line {
            text: length,
            line: length,
        }
    }

    /// Where in the piece its newest input begins, the last of those it would
    /// be taken by; `None` when it holds none.
    fn newest_input(&self, terminator: &[u8]) -> Option<usize> {
        let length = self.input_buffer.borrow().length();
        let left = |from: usize| Line {
            text: length - from,
            line: length - from,
        };
        if terminator.is_empty() {
            return self.is_input(terminator, left(0)).then_some(0);
        }
        let piece = self.input_buffer.borrow().clone();
        let rest = self.rest.get();
        let (mut newest, mut from) = (None, 0);
        let mut far = look_far(length);
        while from < length {
            let (found, skipped) = self.find_input(terminator, left(from), &mut far);
            if !found {
                break;
            }
            let start = from + skipped.length();
            newest = Some(start);
            let line = self.one.get().line;
            self.input_buffer.borrow_mut().remove_front(line);
            from = start + line;
            self.rest.set(true);
        }
        self.rest.set(rest);
        self.input_buffer.replace(piece);
        newest
    }

    /// How many lines the `in` at `command_index` reads by the `terminator`s
    /// it spells out, and whether it ends with one; `None` when an array may
    /// go on from line to line.
    fn lines_spelt(&self, terminator: &[u8]) -> Option<(usize, bool)> {
        let count = |code: CPtr<'_>| ends_spelt(terminator, &literals(code));
        if count(self.separator.borrow().ptr(0)).0 > 0 {
            return None;
        }
        let code = self.code.borrow();
        let (count, ended) = count(CPtr::at_offset(code.bytes(), self.command_index.get()));
        Some((count + usize::from(!ended), ended))
    }

    /// The first `lines` lines of `left`, all of it when it has not as many.
    /// Where the `in` spells out their end it is of their text.
    fn first_lines(&self, terminator: &[u8], (lines, ended): (usize, bool), left: Line) -> Line {
        let input = self.input_buffer.borrow();
        let mut end = 0;
        for _ in 0..lines {
            let Some(at) = usize::try_from(input.find(terminator, end as isize))
                .ok()
                .filter(|at| at + terminator.len() <= left.text)
            else {
                return left;
            };
            end = at + terminator.len();
        }
        Line {
            text: if ended { end } else { end - terminator.len() },
            line: end,
        }
    }

    /// Whether `line`, or the lines of it that it reads, match alone: those
    /// are [`Self::one`] then.
    fn is_input(&self, terminator: &[u8], line: Line) -> bool {
        match self.fit(terminator, line) {
            Fit::No { .. } => false,
            Fit::All { .. } => true,
            Fit::Lines { read, .. } => {
                if read.is_some_and(|read| matches!(self.fit(terminator, read), Fit::All { .. })) {
                    return true;
                }
                self.set_input(line);
                self.has(IGNORE_EXTRA_INPUT)
            }
        }
    }

    /// What `line` is as the input line, matched without a put.
    fn fit(&self, terminator: &[u8], line: Line) -> Fit {
        self.set_input(line);
        self.consumed_input.set(0);
        let flags = self.flags.get();
        let code = self.code.borrow().clone();
        let mut c = CPtr::at_offset(code.bytes(), self.command_index.get());
        let mut dry = Dry::default();
        let matching =
            self.match_input_from(&mut c, code.field_addresses(), 0, None, Some(&mut dry));
        self.flags.set(flags);
        let matches = matches!(matching, Matching::Done(true));
        let over = || {
            let mut read = literals(CPtr::at_offset(
                &code.bytes()[..c.offset().min(code.bytes().len())],
                self.command_index.get(),
            ));
            if !matches {
                read.pop();
            }
            self.reads_over(terminator, &read, dry.rewritten)
                || self.refuses_over(terminator, &dry.refused)
        };
        let fit = if matches {
            self.fit_up_to(terminator, dry.unsure, dry.rewritten, over)
        } else {
            Fit::No {
                over: over(),
                looks_on: dry.looks_on,
            }
        };
        if dry.rewritten {
            self.set_input(line);
        }
        fit
    }

    /// Whether the `in` has read a line end that is not among its `literals`
    /// up to there, or `rewritten` one. Those of the blank lines in front do
    /// not count: the message of a format that skips them begins behind them.
    fn reads_over(&self, terminator: &[u8], literals: &[Option<u8>], rewritten: bool) -> bool {
        if terminator.is_empty() {
            return false;
        }
        let ends = |text: &[u8]| memchr::memmem::find_iter(text, terminator).count();
        let line = self.input_line.borrow();
        let read = &line.bytes()[..self.consumed_input.get().min(line.length())];
        if ends(&read[blank_lines(terminator, read)..]) > ends_spelt(terminator, literals).0 {
            return true;
        }
        let input = self.input_buffer.borrow();
        let input = &input.bytes()[..self.one.get().text];
        rewritten && ends(line.bytes()) != ends(input) && blank_lines(terminator, input) == 0
    }

    /// Whether a format has `refused` a line end, like [`Self::reads_over`].
    fn refuses_over(&self, terminator: &[u8], refused: &Range<usize>) -> bool {
        if terminator.is_empty() {
            return false;
        }
        let line = self.input_line.borrow();
        let read = &line.bytes()[..refused.end];
        let begin = blank_lines(terminator, read).max(refused.start);
        memchr::memmem::find(&read[begin..], terminator).is_some()
    }

    /// The [`Fit`] of an input line that matches up to `consumed_input`.
    fn fit_up_to(
        &self,
        terminator: &[u8],
        unsure: bool,
        rewritten: bool,
        over: impl Fn() -> bool,
    ) -> Fit {
        let line = self.input_line.borrow();
        let consumed = self.consumed_input.get();
        let (read, unread) = line.bytes().split_at(consumed.min(line.length()));
        if unsure || unread.is_empty() {
            return Fit::All { unsure };
        }
        let ignore = self.has(IGNORE_EXTRA_INPUT);
        if terminator.is_empty() {
            return if ignore {
                Fit::All { unsure }
            } else {
                Fit::No {
                    over: false,
                    looks_on: LooksOn::No,
                }
            };
        }
        let lines = if read.ends_with(terminator) {
            Some(Line {
                text: consumed,
                line: consumed,
            })
        } else {
            let end = if unread.starts_with(terminator) {
                Ok(consumed)
            } else if ignore {
                usize::try_from(line.find(terminator, consumed as isize))
            } else {
                return Fit::No {
                    over: over(),
                    looks_on: LooksOn::No,
                };
            };
            end.ok().map(|end| Line {
                text: end,
                line: end + terminator.len(),
            })
        };
        match lines {
            Some(lines) => Fit::Lines {
                read: (!rewritten).then_some(lines),
                over: over(),
            },
            // the rest of the line is ignored
            None => Fit::All { unsure },
        }
    }

    /// `StreamBuffer::append`: a negative size deletes from the end.
    fn append_input(&self, status: StreamIoStatus, size: isize, input: &[u8]) {
        use StreamIoStatus::StreamIoEnd;
        let ends = status == StreamIoEnd && self.unparsed_input.get() != Some(StreamIoEnd);
        if size != 0 || ends {
            let mut buffer = self.input_buffer.borrow_mut();
            let mut ages = self.ages.borrow_mut();
            if size < 0 {
                let left = buffer.length().saturating_sub(size.unsigned_abs());
                buffer.truncate(left as isize);
                ages.cut_off(left, left);
            } else {
                ages.go_on(buffer.length(), || self.came());
                buffer.append(input);
            }
        }
        debug!(
            format!("StreamCore::readCallback({}) inputBuffer=\"", self.name()),
            self.input_buffer.borrow().expand(),
            format!("\", size {}\n", self.input_buffer.borrow().length())
        );
    }

    /// matchInput's `caller`, after it.
    fn match_done(&self, caller: MatchCaller, matches: bool) -> Taken {
        let MatchCaller::Read {
            status,
            arrived,
            command_start,
        } = caller
        else {
            self.reparse_done(matches);
            return Taken::Done;
        };
        let line = self.one.get().line;
        let mut input = self.input_buffer.borrow_mut();
        input.remove_front(line);
        let left = input.is_set();
        drop(input);
        self.ages.borrow_mut().take_off(line);
        self.rest.set(left && self.bus_terminator().is_some());
        self.keep_input(arrived);
        self.read_done(status, command_start, matches)
    }

    /// readCallback after matchInput, the line taken off the input.
    fn read_done(&self, status: StreamIoStatus, command_start: usize, matches: bool) -> Taken {
        use StreamIoStatus::*;
        if self.input_buffer.borrow().is_set() {
            debug!(
                format!(
                    "StreamCore::readCallback({}) unparsed input left: \"",
                    self.name()
                ),
                self.input_buffer.borrow().expand(),
                b"\"\n"
            );
        }
        if !matches {
            if status == StreamIoTimeout {
                // we have not forgotten the timeout
                self.finish_protocol(ProtocolResult::ReadTimeout);
                return Taken::Done;
            }
            if self.has(ASYNC_MODE) {
                debug!(format!(
                    "StreamCore::readCallback({}) async match failure: just restart\n",
                    self.name()
                ));
                self.command_index.set(command_start);
                return Taken::Restart;
            }
            debug!(format!(
                "StreamCore::readCallback({}) match failure\n",
                self.name()
            ));
            self.finish_protocol(ProtocolResult::ScanError);
            return Taken::Done;
        }
        if status == StreamIoTimeout {
            // we have not forgotten the timeout
            self.finish_protocol(ProtocolResult::ReadTimeout);
            return Taken::Done;
        }
        // end input mode and do next command
        //// flags &= ~(AsyncMode|AcceptInput);
        // -- should we tell someone that input has finished? --
        self.heard.set(true);
        self.read.set(true);
        self.eval_command();
        Taken::Done
    }

    /// Whether `matchInput` reports a mismatch: not in asynchronous mode
    /// (then we just wait for new matching input), nor when a `@mismatch`
    /// handler is installed that starts with `in` (then we reparse the
    /// input), nor in a trial.
    fn report_mismatch(&self, trial: bool) -> bool {
        !trial && !self.has(ASYNC_MODE) && self.on_mismatch.borrow().get(0) != IN
    }

    /// `matchInput`: `None` when the run is suspended at a put
    /// ([`ValueMatch::Put`]), which goes on to `caller` once its status is
    /// in ([`Self::link_put_callback`]).
    fn match_input(&self, caller: MatchCaller) -> Option<bool> {
        self.consumed_input.set(0);
        self.match_input_at(self.command_index.get(), 0, None, caller)
    }

    /// matchInput from the command at `at`, `delta` there; `put` is the
    /// put the format there waits for, with its status.
    fn match_input_at(
        &self,
        at: usize,
        delta: isize,
        put: Option<(H::LinkPut, i32)>,
        caller: MatchCaller,
    ) -> Option<bool> {
        let code = self.code.borrow().clone();
        let mut c = CPtr::at_offset(code.bytes(), at);
        let matches = match self.match_input_from(&mut c, code.field_addresses(), delta, put, None)
        {
            Matching::Done(matches) => matches,
            Matching::Put { format, delta, put } => {
                self.run_state.replace(RunState::Suspended(Suspension {
                    format,
                    delta,
                    caller,
                    put,
                }));
                return None;
            }
        };
        self.command_index.set(c.offset());
        Some(matches)
    }

    /// The status of the put the run is suspended at: its format's
    /// matchValue ends, then matchInput and its caller go on from there.
    fn link_put_callback(&self, status: i32) {
        let Some(Suspension {
            format,
            delta,
            caller,
            put,
        }) = self.end_suspension()
        else {
            return;
        };
        if let Some(matches) = self.match_input_at(format, delta, Some((put, status)), caller)
            && let Taken::Restart = self.match_done(caller, matches)
        {
            self.started(self.eval_in());
        }
    }

    /// What a format that has not matched reads all the same.
    fn read_on(&self, fmt: &StreamFormat, dry: &mut Dry<'_>) {
        let line = self.input_line.borrow();
        let input = line.ptr(self.consumed_input.get() as isize);
        match converter::find(fmt.conv).map(|conv| conv.converter.wants(fmt, input)) {
            Some(Wants::Nothing(Range { start, end })) => {
                let from = self.consumed_input.get();
                dry.refused = from + start..from + end;
            }
            Some(Wants::Rest) => self.consumed_input.set(line.length()),
            Some(Wants::Match { begun: false }) => dry.looks_on = LooksOn::Begin,
            Some(Wants::Match { begun: true }) => {
                self.consumed_input.set(line.length());
                dry.looks_on = LooksOn::Rest;
            }
            None => {}
        }
    }

    /// matchInput itself. A `dry` one puts no value, and compares with the
    /// values as they are.
    fn match_input_from<'c>(
        &self,
        c: &mut CPtr<'c>,
        fields: &[H::FieldAddress],
        mut delta: isize,
        mut put: Option<(H::LinkPut, i32)>,
        mut dry: Option<&mut Dry<'c>>,
    ) -> Matching<H::LinkPut> {
        loop {
            let at = c.offset();
            let mut command = c.peek();
            c.advance(1);
            if command == codes::EOS {
                break;
            }
            match command {
                codes::FORMAT_FIELD | codes::FORMAT => {
                    let mut field: Option<(&'c [u8], &H::FieldAddress)> = None;
                    if command == codes::FORMAT_FIELD {
                        // code layout:
                        // field <eos> addrlen AddressStructure formatstring <eos> StreamFormat [info]
                        let field_name = c.cstr();
                        c.advance(field_name.len() + 1);
                        let addrlen = u16::from_ne_bytes([c.at(0), c.at(1)]) as usize;
                        c.advance(2);
                        let start = c.offset().min(c.base().len());
                        let end = (c.offset() + addrlen).min(c.base().len());
                        field = Some((field_name, field_address(fields, &c.base()[start..end])));
                        c.advance(addrlen);
                    }
                    // code layout:
                    // formatstring <eos> StreamFormat [info]
                    let mut formatstring = StreamBuffer::new();
                    *c = protocol::print_string(&mut formatstring, *c);

                    let fmt = StreamFormat::extract(c);
                    if put.is_none() {
                        // printed when the format was first come to
                        debug!(
                            format!("StreamCore::matchInput({}): format = \"%", self.name()),
                            formatstring.bytes(),
                            b"\"\n"
                        );
                    }

                    if fmt.flags & SKIP_FLAG != 0
                        || fmt.type_ == PSEUDO_FORMAT
                        || fmt.type_ == NEEDS_ORIGINAL_FORMAT
                    {
                        let Some(conv) = converter::find(fmt.conv).map(|r| &*r.converter) else {
                            return Matching::Done(false);
                        };
                        let mut consumed = match fmt.type_ {
                            UNSIGNED_FORMAT | SIGNED_FORMAT | ENUM_FORMAT => {
                                let line = self.input_line.borrow();
                                conv.scan_long(
                                    &fmt,
                                    line.ptr(self.consumed_input.get() as isize),
                                    &mut 0,
                                )
                            }
                            DOUBLE_FORMAT => {
                                let line = self.input_line.borrow();
                                conv.scan_double(
                                    &fmt,
                                    line.ptr(self.consumed_input.get() as isize),
                                    &mut 0.0,
                                )
                            }
                            STRING_FORMAT => {
                                let line = self.input_line.borrow();
                                conv.scan_string(
                                    &fmt,
                                    line.ptr(self.consumed_input.get() as isize),
                                    &mut [],
                                    &mut 0,
                                )
                            }
                            PSEUDO_FORMAT => {
                                // pass complete input line for scan and/or re-write
                                let mut line = self.input_line.borrow_mut();
                                let size = line.length() as isize;
                                let mut cursor = self.consumed_input.get();
                                if let Some(dry) = &mut dry {
                                    dry.rewritten = true;
                                }
                                let consumed = conv.scan_pseudo(&fmt, &mut line, &mut cursor);
                                self.consumed_input.set(cursor);
                                delta += line.length() as isize - size; // track length changes
                                debug!(format!("after rewrite delta={delta}\n"));
                                consumed
                            }
                            NEEDS_ORIGINAL_FORMAT => {
                                // pass original input with adjusted current position
                                debug!(format!("before checksum delta={delta}\n"));
                                // correct for length changes
                                match self.consumed_input.get().checked_add_signed(-delta) {
                                    Some(mut cursor) => {
                                        let consumed = conv.scan_pseudo(
                                            &fmt,
                                            &mut self.input_buffer.borrow_mut(),
                                            &mut cursor,
                                        );
                                        self.consumed_input
                                            .set(cursor.saturating_add_signed(delta));
                                        consumed
                                    }
                                    // before the start of the original input
                                    None => -1,
                                }
                            }
                            _ => {
                                stream_error(&cmsg!(format!(
                                    "INTERNAL ERROR ({}): illegal format.type 0x{:02x}\n",
                                    self.name(),
                                    fmt.type_
                                )));
                                return Matching::Done(false);
                            }
                        };
                        if consumed < 0 && fmt.flags & DEFAULT_FLAG != 0 {
                            consumed = 0;
                        }
                        // a raw format counts its width, there or not, and a
                        // checksum may be read from behind the line
                        let rest = self.input_left();
                        // under ExtraInput = Ignore the input may end in it
                        if consumed < 0 || consumed as usize > rest && !self.has(IGNORE_EXTRA_INPUT)
                        {
                            if let Some(dry) = &mut dry {
                                self.read_on(&fmt, dry);
                            }
                            if self.report_mismatch(dry.is_some()) {
                                self.input_mismatch(formatstring.bytes(), None);
                            }
                            return Matching::Done(false);
                        }
                        self.consumed_input
                            .set(self.consumed_input.get() + (consumed as usize).min(rest));
                        continue;
                    }
                    if fmt.flags & COMPARE_FLAG != 0 {
                        if let Some(dry) = &mut dry
                            && dry.put.contains(&field.map(|(name, _)| name))
                        {
                            dry.unsure = true;
                            return Matching::Done(true);
                        }
                        self.output_line.borrow_mut().clear();
                        self.clear_flags(SEPARATOR);
                        if !self
                            .hooks
                            .format_value(self, &fmt, field.map(|(_, address)| address))
                        {
                            match field {
                                _ if dry.is_some() => {}
                                Some((field_name, _)) => stream_error(&cmsg!(
                                    self.name(),
                                    b": Cannot format variable \"",
                                    field_name,
                                    b"\" with \"%",
                                    formatstring.bytes(),
                                    b"\"\n"
                                )),
                                None => stream_error(&cmsg!(
                                    self.name(),
                                    b": Cannot format value with \"%",
                                    formatstring.bytes(),
                                    b"\"\n"
                                )),
                            }
                            return Matching::Done(false);
                        }
                        let consumed = self.consumed_input.get();
                        let line = self.input_line.borrow();
                        let output = self.output_line.borrow();
                        debug!(
                            format!("StreamCore::matchInput({}): compare \"", self.name()),
                            line.expand_range(consumed as isize, output.length() as isize),
                            b"\" with \"",
                            output.expand(),
                            b"\"\n"
                        );
                        if self.input_left() < output.length() {
                            if self.report_mismatch(dry.is_some()) {
                                stream_error(&cmsg!(
                                    self.name(),
                                    b": Input \"",
                                    if line.length() > 20 { "..." } else { "" },
                                    line.expand_from(-20),
                                    b"\" too short. No match for format \"%",
                                    formatstring.bytes(),
                                    b"\" (\"",
                                    output.expand(),
                                    b"\")\n"
                                ));
                            }
                            return Matching::Done(false);
                        }
                        if !output
                            .bytes()
                            .iter()
                            .enumerate()
                            .all(|(i, &b)| line.get((consumed + i) as isize) == b)
                        {
                            if self.report_mismatch(dry.is_some()) {
                                let output = output.clone();
                                drop(line);
                                self.input_mismatch(formatstring.bytes(), Some(&output));
                            }
                            return Matching::Done(false);
                        }
                        self.consumed_input.set(consumed + output.length());
                        continue;
                    }
                    let matched = match put.take() {
                        Some((put, status)) => self.hooks.link_put_done(self, put, status),
                        None => {
                            self.clear_flags(SEPARATOR);
                            let address = field.map(|(_, address)| address);
                            if let Some(dry) = &mut dry {
                                let from = self.consumed_input.get();
                                if self.hooks.takes_value(self, &fmt, address) {
                                    dry.put.push(field.map(|(name, _)| name));
                                    continue;
                                }
                                // else the value has been read and is refused
                                if self.consumed_input.get() == from {
                                    self.read_on(&fmt, dry);
                                }
                                return Matching::Done(false);
                            }
                            match self.hooks.match_value(self, &fmt, address) {
                                ValueMatch::Matched => true,
                                ValueMatch::Failed => false,
                                ValueMatch::Put(put) => {
                                    return Matching::Put {
                                        format: at,
                                        delta,
                                        put,
                                    };
                                }
                            }
                        }
                    };
                    if !matched {
                        if self.report_mismatch(dry.is_some()) {
                            if self.has(SCAN_TRIED) {
                                self.input_mismatch(formatstring.bytes(), None);
                            } else {
                                stream_error(&cmsg!(
                                    self.name(),
                                    b": Format \"%",
                                    formatstring.bytes(),
                                    b"\" has data type ",
                                    STREAM_FORMAT_TYPE_STR
                                        .get(fmt.type_ as usize)
                                        .copied()
                                        .unwrap_or(""),
                                    b" which is not supported by \"",
                                    match field {
                                        Some((field_name, _)) => field_name,
                                        None => self.name().as_bytes(),
                                    },
                                    b"\".\n"
                                ));
                            }
                        }
                        return Matching::Done(false);
                    }
                    // matchValue() has already removed consumed bytes from inputBuffer
                }
                codes::SKIP => {
                    // ignore next input byte (if exists)
                    let consumed = self.consumed_input.get();
                    if consumed < self.input_line.borrow().length() {
                        self.consumed_input.set(consumed + 1);
                    }
                }
                codes::WHITESPACE => {
                    // any number of whitespace (including 0)
                    let line = self.input_line.borrow();
                    let mut consumed = self.consumed_input.get();
                    while consumed < line.length()
                        && c_isspace(line.get(consumed as isize) as i8 as i32)
                    {
                        consumed += 1;
                    }
                    self.consumed_input.set(consumed);
                }
                _ => {
                    if command == ESC {
                        // escaped literal byte
                        command = c.peek();
                        c.advance(1);
                    }
                    // literal byte
                    let consumed = self.consumed_input.get();
                    let line = self.input_line.borrow();
                    // the literal up to the next control byte; C's
                    // `char` is signed, so bytes from 0x80 on end it too
                    let expected = || {
                        let mut i = 0;
                        while c.at(i) as i8 >= b' ' as i8 {
                            i += 1;
                        }
                        let start = c.offset() - 1;
                        StreamBuffer::from_bytes(
                            &c.base()[start..(start + i + 1).min(c.base().len())],
                        )
                        .expand()
                    };
                    if consumed >= line.length() {
                        if self.report_mismatch(dry.is_some()) {
                            stream_error(&cmsg!(
                                self.name(),
                                b": Input \"",
                                if line.length() > 20 { "..." } else { "" },
                                line.expand_from(-20),
                                b"\" too short.\n"
                            ));
                            stream_error(&cmsg!(b"No match for \"", expected(), b"\"\n"));
                        }
                        return Matching::Done(false);
                    }
                    if command != line.get(consumed as isize) {
                        if self.report_mismatch(dry.is_some()) {
                            let rest = self.input_left();
                            stream_error(&cmsg!(
                                self.name(),
                                b": Input \"",
                                if consumed > 20 { "..." } else { "" },
                                line.expand_range(
                                    if consumed > 20 {
                                        consumed as isize - 20
                                    } else {
                                        0
                                    },
                                    40
                                ),
                                if rest > 20 { "..." } else { "" },
                                b"\"\n"
                            ));
                            stream_error(&cmsg!(
                                format!(
                                    "{}: mismatch after {} byte{} \"{}",
                                    self.name(),
                                    consumed,
                                    if consumed == 1 { "" } else { "s" },
                                    if consumed > 10 { "..." } else { "" }
                                ),
                                line.expand_range(
                                    if consumed > 10 {
                                        consumed as isize - 10
                                    } else {
                                        0
                                    },
                                    if consumed > 10 { 10 } else { consumed as isize }
                                ),
                                b"\"\n"
                            ));
                            stream_error(&cmsg!(
                                self.name(),
                                b": got \"",
                                line.expand_range(consumed as isize, 10),
                                if rest > 10 { "..." } else { "" },
                                b"\" where \"",
                                expected(),
                                b"\" was expected\n"
                            ));
                        }
                        return Matching::Done(false);
                    }
                    self.consumed_input.set(consumed + 1);
                }
            }
        }
        if dry.is_some() {
            return Matching::Done(true);
        }
        let consumed = self.consumed_input.get();
        let line = self.input_line.borrow();
        let surplus = self.input_left();
        if surplus > 0 && !self.has(IGNORE_EXTRA_INPUT) {
            if self.report_mismatch(dry.is_some()) {
                stream_error(&cmsg!(
                    format!(
                        "{}: {} byte{} surplus input \"",
                        self.name(),
                        surplus,
                        if surplus == 1 { "" } else { "s" }
                    ),
                    line.expand_range(consumed as isize, 20),
                    if surplus > 20 { "..." } else { "" },
                    b"\"\n"
                ));

                if consumed > 20 {
                    stream_error(&cmsg!(
                        format!(
                            "{}: after {} byte{} \"...",
                            self.name(),
                            consumed,
                            if consumed == 1 { "" } else { "s" }
                        ),
                        line.expand_range(consumed as isize - 20, 20),
                        b"\"\n"
                    ));
                } else {
                    stream_error(&cmsg!(
                        format!(
                            "{}: after {} byte{}: \"",
                            self.name(),
                            consumed,
                            if consumed == 1 { "" } else { "s" }
                        ),
                        line.expand_range(0, consumed as isize),
                        b"\"\n"
                    ));
                }
            }
            return Matching::Done(false);
        }
        Matching::Done(true)
    }

    /// The bytes of the input line still to match: none is consumed from
    /// behind its end.
    fn input_left(&self) -> usize {
        self.input_line
            .borrow()
            .length()
            .saturating_sub(self.consumed_input.get())
    }

    /// `"%s: Input \"%s%s\" does not match format \"%%%s\"[ (\"%s\")]\n"`
    fn input_mismatch(&self, formatstring: &[u8], output: Option<&StreamBuffer>) {
        let consumed = self.consumed_input.get();
        let line = self.input_line.borrow();
        let mut msg = cmsg!(
            self.name(),
            b": Input \"",
            line.expand_range(consumed as isize, 20),
            if self.input_left() > 20 { "..." } else { "" },
            b"\" does not match format \"%",
            formatstring,
            b"\""
        );
        if let Some(output) = output {
            msg.extend(cmsg!(b" (\"", output.expand(), b"\")"));
        }
        msg.push(b'\n');
        drop(line);
        stream_error(&msg);
    }

    /// `matchSeparator`
    fn match_separator(&self) -> bool {
        // called before value is read, first value has Separator flag cleared
        // for second and next value set Separator flag

        let separator = self.separator.borrow();
        if !separator.is_set() {
            // empty separator matches
            return true;
        }
        if !self.has(SEPARATOR) {
            // before first element, don't expect separator yet
            self.set_flags(SEPARATOR);
            return true;
        }
        let line = self.input_line.borrow();
        let mut j = self.consumed_input.get();
        let mut i = 0;
        while i < separator.length() {
            // behind its end the line reads as 0x00, which is no input
            let input = line.bytes().get(j).copied();
            match separator.get(i as isize) {
                codes::SKIP if input.is_some() => {
                    j += 1;
                }
                codes::WHITESPACE => {
                    while c_isspace(line.get(j as isize) as i8 as i32) {
                        j += 1;
                    }
                }
                s => {
                    let s = if s == ESC {
                        i += 1;
                        separator.get(i as isize)
                    } else {
                        s
                    };
                    if input != Some(s) {
                        // no match
                        // don't complain here, just return false
                        debug!(
                            format!("StreamCore::matchSeparator({}) separator \"", self.name()),
                            separator.expand(),
                            b"\" not found\n"
                        );
                        return false;
                    }
                    j += 1;
                }
            }
            i += 1;
        }
        // separator successfully read
        debug!(
            format!("StreamCore::matchSeparator({}) separator \"", self.name()),
            separator.expand(),
            b"\" found\n"
        );
        self.consumed_input.set(j);
        true
    }

    /// `scanValue(fmt, long&)`: the bytes the value takes, -1 when it does
    /// not match.
    pub fn scan_value_long(&self, fmt: &StreamFormat, value: &mut i64) -> isize {
        if fmt.type_ != UNSIGNED_FORMAT && fmt.type_ != SIGNED_FORMAT && fmt.type_ != ENUM_FORMAT {
            stream_error(&cmsg!(
                self.name(),
                b": scanValue(long&) called with %",
                Ch(fmt.conv as i32),
                b" format\n"
            ));
            return -1;
        }
        self.set_flags(SCAN_TRIED);
        if !self.match_separator() {
            return -1;
        }
        let consumed_input = self.consumed_input.get();
        let line = self.input_line.borrow();
        let mut consumed = converter::find(fmt.conv).map_or(-1, |r| {
            r.converter
                .scan_long(fmt, line.ptr(consumed_input as isize), value)
        });
        if consumed < 0 {
            // C's format ends "failed\\n" (StreamCore.cc scanValue(long&)):
            // a backslash, an n and no line end, which joins the next line.
            debug!(
                format!(
                    "StreamCore::scanValue({}, format=%{}, long) input=\"",
                    self.name(),
                    fmt.conv as char
                ),
                line.expand_from(consumed_input as isize),
                b"\" failed\n"
            );
            if fmt.flags & DEFAULT_FLAG != 0 {
                *value = 0;
                consumed = 0;
            } else {
                return -1;
            }
        }
        debug!(
            format!(
                "StreamCore::scanValue({}, format=%{}, long) input=\"",
                self.name(),
                fmt.conv as char
            ),
            line.expand_range(consumed_input as isize, consumed),
            format!("\" value={value}\n")
        );
        if fmt.flags & FIX_WIDTH_FLAG != 0 && consumed as u64 != fmt.width {
            return -1;
        }
        if consumed as usize > self.input_left() {
            return -1;
        }
        self.set_flags(GOT_VALUE);
        consumed
    }

    /// `scanValue(fmt, double&)`
    pub fn scan_value_double(&self, fmt: &StreamFormat, value: &mut f64) -> isize {
        if fmt.type_ != DOUBLE_FORMAT {
            stream_error(&cmsg!(
                self.name(),
                b": scanValue(double&) called with %",
                Ch(fmt.conv as i32),
                b" format\n"
            ));
            return -1;
        }
        self.set_flags(SCAN_TRIED);
        if !self.match_separator() {
            return -1;
        }
        let consumed_input = self.consumed_input.get();
        let line = self.input_line.borrow();
        let mut consumed = converter::find(fmt.conv).map_or(-1, |r| {
            r.converter
                .scan_double(fmt, line.ptr(consumed_input as isize), value)
        });
        if consumed < 0 {
            debug!(
                format!(
                    "StreamCore::scanValue({}, format=%{}, double) input=\"",
                    self.name(),
                    fmt.conv as char
                ),
                line.expand_from(consumed_input as isize),
                b"\" failed\n"
            );
            if fmt.flags & DEFAULT_FLAG != 0 {
                *value = 0.0;
                consumed = 0;
            } else {
                return -1;
            }
        }
        debug!(
            format!(
                "StreamCore::scanValue({}, format=%{}, double) input=\"",
                self.name(),
                fmt.conv as char
            ),
            line.expand_range(consumed_input as isize, consumed),
            format!("\" value={:#}\n", CFloat(*value).g())
        );
        if fmt.flags & FIX_WIDTH_FLAG != 0
            && consumed != fmt.width.wrapping_add(fmt.prec as u64).wrapping_add(1) as isize
        {
            return -1;
        }
        if consumed as usize > self.input_left() {
            return -1;
        }
        self.set_flags(GOT_VALUE);
        consumed
    }

    /// Whether the input line goes on with a value of `format`: up to `most`
    /// are taken off it and let go. A string has to fit in `size` bytes, as in
    /// [`Self::scan_value_string`].
    pub fn skip_values(&self, format: &StreamFormat, most: usize, size: usize) -> bool {
        let strings = format.type_ == STRING_FORMAT;
        let mut string = vec![0; if strings { size } else { 0 }];
        let mut skip = || {
            let consumed = match format.type_ {
                UNSIGNED_FORMAT | SIGNED_FORMAT | ENUM_FORMAT => {
                    self.scan_value_long(format, &mut 0)
                }
                DOUBLE_FORMAT => self.scan_value_double(format, &mut 0.0),
                STRING_FORMAT => {
                    let mut size = string.len();
                    self.scan_value_string(format, &mut string, &mut size)
                }
                _ => -1,
            };
            let consumed = usize::try_from(consumed).ok()?;
            self.consumed_input
                .set(self.consumed_input.get() + consumed);
            Some(())
        };
        (0..most).map_while(|_| skip()).count() > 0
    }

    /// `scanValue(fmt, char*, size)`: `value` holds at most `value.len()`
    /// bytes, the terminating 0x00 included; `size` is set to the bytes
    /// written.
    pub fn scan_value_string(
        &self,
        fmt: &StreamFormat,
        value: &mut [u8],
        size: &mut usize,
    ) -> isize {
        if fmt.type_ != STRING_FORMAT {
            stream_error(&cmsg!(
                self.name(),
                b": scanValue(char*) called with %",
                Ch(fmt.conv as i32),
                b" format\n"
            ));
            return -1;
        }
        self.set_flags(SCAN_TRIED);
        if !self.match_separator() {
            return -1;
        }
        let consumed_input = self.consumed_input.get();
        let line = self.input_line.borrow();
        let mut consumed = converter::find(fmt.conv).map_or(-1, |r| {
            r.converter
                .scan_string(fmt, line.ptr(consumed_input as isize), value, size)
        });
        if consumed < 0 {
            debug!(
                format!(
                    "StreamCore::scanValue({}, format=%{}, char*, size={}) input=\"",
                    self.name(),
                    fmt.conv as char,
                    size
                ),
                line.expand_from(consumed_input as isize),
                b"\" failed\n"
            );
            if fmt.flags & DEFAULT_FLAG != 0 {
                if let Some(v) = value.first_mut() {
                    *v = 0;
                }
                consumed = 0;
            } else {
                return -1;
            }
        }
        debug!(
            format!(
                "StreamCore::scanValue({}, format=%{}, char*, size={}) input=\"",
                self.name(),
                fmt.conv as char,
                size
            ),
            line.expand_from(consumed_input as isize),
            b"\" value=\"",
            StreamBuffer::from_bytes(&value[..(*size).min(value.len())]).expand(),
            b"\"\n"
        );
        if fmt.flags & FIX_WIDTH_FLAG != 0 && consumed as u64 != fmt.width {
            return -1;
        }
        if consumed as usize > self.input_left() {
            return -1;
        }
        self.set_flags(GOT_VALUE);
        consumed
    }

    /// `checkShouldPrint(newErrorType)`: whether to print an error of this
    /// type, from the type and time of the last one; counts the errors
    /// left unprinted and reports them when it prints again.
    fn check_should_print(&self, new_error_type: ProtocolResult) -> bool {
        let now = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.as_secs() as i64);
        let dead_time = STREAM_ERROR_DEAD_TIME.load(Ordering::Relaxed);
        if self.previous_result.get() != new_error_type {
            self.previous_result.set(new_error_type);
            self.number_of_errors.set(0);
            self.last_error_time.set(now);
            true
        } else if (now - self.last_error_time.get()) as i32 > dead_time {
            self.last_error_time.set(now);
            if self.number_of_errors.get() != 0 {
                stream_error(&cmsg!(format!(
                    "{}: {} additional errors of the following type seen in the last {} seconds\n",
                    self.name(),
                    self.number_of_errors.get(),
                    dead_time
                )));
            }
            self.number_of_errors.set(0);
            true
        } else {
            self.number_of_errors.set(self.number_of_errors.get() + 1);
            false
        }
    }

    /// `extract<unsigned long>(commandIndex)`
    fn extract_command_ulong(&self) -> u64 {
        let code = self.code.borrow().clone();
        let mut c = CPtr::at_offset(code.bytes(), self.command_index.get());
        let value = extract_ulong(&mut c);
        self.command_index.set(c.offset());
        value
    }

    // Handle 'event' command

    /// `evalEvent`
    fn eval_event(&self) -> Result<(), ProtocolResult> {
        // code layout:
        // eventmask timeout
        let event_mask = self.extract_command_ulong();
        let event_timeout = self.extract_command_ulong();
        if self.has(ASYNC_MODE) && event_timeout == 0 {
            self.unlock_bus();
        }
        self.set_flags(ACCEPT_EVENT);
        accepted(self.bus().bus_accept_event(event_mask, event_timeout))
    }

    /// `eventCallback(status)`, the lock held.
    fn event_callback(&self, status: StreamIoStatus) {
        debug!(format!(
            "StreamCore::eventCallback({}, {}) activeCommand: {}\n",
            self.name(),
            status.to_str(),
            commands::to_str(self.active_command.get())
        ));

        if !self.has(ACCEPT_EVENT) {
            stream_error(&cmsg!(format!(
                "{}: StreamCore::eventCallback({}) called unexpectedly\n",
                self.name(),
                status.to_str()
            )));
            return;
        }
        self.clear_flags(ACCEPT_EVENT);
        match status {
            StreamIoStatus::StreamIoTimeout => {
                stream_error(&cmsg!(self.name(), b": No event from device\n"));
                self.finish_protocol(ProtocolResult::ReplyTimeout);
            }
            StreamIoStatus::StreamIoSuccess => {
                self.heard.set(true);
                self.eval_command();
            }
            _ => {
                stream_error(&cmsg!(format!(
                    "{}: Event error from device: {}\n",
                    self.name(),
                    status.to_str()
                )));
                self.finish_protocol(ProtocolResult::Fault);
            }
        }
    }

    // Handle 'wait' command

    /// `evalWait`
    fn eval_wait(&self) {
        let wait_timeout = self.extract_command_ulong();
        self.set_flags(WAIT_PENDING);
        self.hooks.start_timer(self, wait_timeout);
    }

    /// `timerCallback`, the lock held.
    fn timer_callback(&self) {
        debug!(format!("StreamCore::timerCallback({})\n", self.name()));
        if !self.has(WAIT_PENDING) {
            stream_error(&cmsg!(
                self.name(),
                b": StreamCore::timerCallback() called unexpectedly\n"
            ));
            return;
        }
        self.clear_flags(WAIT_PENDING);
        if !self.end_refused() {
            self.eval_command();
        }
    }

    /// `evalExec`
    fn eval_exec(&self) -> Result<(), ProtocolResult> {
        if !self.format_output() {
            return Err(ProtocolResult::FormatError);
        }
        debug!(
            b"StreamCore::evalExec: command = \"",
            self.output_line.borrow().expand(),
            b"\"\n"
        );
        // release bus
        if self.has(BUS_OWNER) {
            debug!(format!(
                "StreamCore::evalExec({}): unlocking bus\n",
                self.name()
            ));
            self.unlock_bus();
        }
        if !self.hooks.execute(self) {
            stream_error(&cmsg!(
                self.name(),
                b": executing command \"",
                self.output_line.borrow().cstr(),
                b"\"\n"
            ));
            return Err(ProtocolResult::Fault);
        }
        Ok(())
    }

    /// `execCallback(status)`, the lock held.
    fn exec_callback(&self, status: StreamIoStatus) {
        let active = self.active_command.get();
        debug!(format!(
            "StreamCore::execCallback({}, {}) activeCommand: {}\n",
            self.name(),
            status.to_str(),
            commands::to_str(active)
        ));

        if active != EXEC {
            stream_error(&cmsg!(format!(
                "{}: execCallback ({}) called unexpectedly during command {}\n",
                self.name(),
                status.to_str(),
                commands::to_str(active)
            )));
        } else if status != StreamIoStatus::StreamIoSuccess {
            stream_error(&cmsg!(
                self.name(),
                b": Shell command \"",
                self.output_line.borrow().cstr(),
                b"\" failed\n"
            ));
            self.finish_protocol(ProtocolResult::Fault);
        } else {
            self.eval_command();
        }
    }

    /// `evalConnect`
    fn eval_connect(&self) -> Result<(), ProtocolResult> {
        let connect_timeout = self.extract_command_ulong();
        if !self.bus().bus_connect_request(connect_timeout) {
            stream_error(&cmsg!(
                self.name(),
                b": Connect not supported for this bus\n"
            ));
            return Err(ProtocolResult::Fault);
        }
        Ok(())
    }

    /// `connectCallback(status)`, the lock held.
    fn connect_callback(&self, status: StreamIoStatus) {
        let active = self.active_command.get();
        debug!(format!(
            "StreamCore::connectCallback({}, {}) activeCommand: {}\n",
            self.name(),
            status.to_str(),
            commands::to_str(active)
        ));

        if active == END {
            // asynchronous connect
            self.owe_init();
        } else if active != CONNECT {
            stream_error(&cmsg!(format!(
                "{}: connectCallback({}) called unexpectedly during command {}\n",
                self.name(),
                status.to_str(),
                commands::to_str(active)
            )));
        } else if status != StreamIoStatus::StreamIoSuccess {
            stream_error(&cmsg!(self.name(), b": Connect failed\n"));
            self.finish_protocol(ProtocolResult::Fault);
        } else {
            self.eval_command();
        }
    }

    /// [`Self::connect_callback`] of a connect that no command asked for,
    /// whatever runs. An `@init` that still waits for the bus has it for the
    /// new connection.
    fn async_connect_callback(&self, status: StreamIoStatus) {
        self.end_refused();
        debug!(format!(
            "StreamCore::connectCallback({}, {}) activeCommand: {}\n",
            self.name(),
            status.to_str(),
            commands::to_str(self.active_command.get())
        ));
        if self.init_runs() {
            if self.has(LOCK_PENDING) && !self.begun.get() {
                return;
            }
            self.lose_init();
        }
        match self.init_loss.get() {
            InitLoss::GoesOn => self.init_owed.set(InitOwed::No),
            _ => self.owe_now(),
        }
    }

    /// The connection has its `@init`.
    fn owe_init(&self) {
        self.init_owed.set(InitOwed::Now);
    }

    /// The connection has its `@init` behind the run under way, which wipes
    /// what that has sent unless it reads it back.
    fn owe_now(&self) {
        self.owe_init();
        let read_back = !self.begun.get() && self.on_init.borrow().reads_over;
        if self.running() && self.on_init.borrow().is_set() && !read_back {
            self.cut.set(true);
        }
    }

    /// The device was lost, and the `@init` of that connection with it, whether
    /// it has started or not: what is behind it waits for no answer to it.
    fn async_disconnect_callback(&self) {
        self.owe_at_connect();
        if self.init_runs() {
            if self.reinit_runs() && !self.begun.get() {
                self.init_owed.set(InitOwed::AtConnect);
            }
            self.lose_init();
        }
    }

    /// The connection is closed: an `@init` still owed waits for the next.
    fn owe_at_connect(&self) {
        if self.init_owed.get() != InitOwed::No {
            self.init_owed.set(InitOwed::AtConnect);
        }
    }

    /// `evalDisconnect`
    fn eval_disconnect(&self) -> Result<(), ProtocolResult> {
        if !self.bus().bus_disconnect() {
            stream_error(&cmsg!(self.name(), b": Cannot disconnect from this bus\n"));
            return Err(ProtocolResult::Fault);
        }
        Ok(())
    }

    /// `disconnectCallback(status)`, the lock held.
    fn disconnect_callback(&self, status: StreamIoStatus) {
        let active = self.active_command.get();
        debug!(format!(
            "StreamCore::disconnectCallback({}, {}) activeCommand: {}\n",
            self.name(),
            status.to_str(),
            commands::to_str(active)
        ));

        if active != DISCONNECT {
            // asynchronous disconnect
            self.clear_flags(BUS_PENDING);
            self.finish_protocol(ProtocolResult::Offline);
        } else if status != StreamIoStatus::StreamIoSuccess {
            stream_error(&cmsg!(self.name(), b": Disconnect failed\n"));
            self.finish_protocol(ProtocolResult::Fault);
        } else {
            self.owe_at_connect();
            self.eval_command();
        }
    }

    /// `printStatus(buffer)`
    pub fn print_status(&self, buffer: &mut StreamBuffer) {
        let active = self.active_command.get();
        buffer.print(format_args!(
            "active command={} ",
            if active != 0 {
                commands::to_str(active)
            } else {
                "none"
            }
        ));
        let flags = self.flags.get();
        buffer.print(format_args!("flags=0x{flags:04x}"));
        for (f, name) in [
            (IGNORE_EXTRA_INPUT, " IgnoreExtraInput"),
            (INIT_RUN, " InitRun"),
            (ASYNC_MODE, " AsyncMode"),
            (GOT_VALUE, " GotValue"),
            (BUS_OWNER, " BusOwner"),
            (SEPARATOR, " Separator"),
            (SCAN_TRIED, " ScanTried"),
            (ACCEPT_INPUT, " AcceptInput"),
            (ACCEPT_EVENT, " AcceptEvent"),
            (LOCK_PENDING, " LockPending"),
            (WRITE_PENDING, " WritePending"),
            (WAIT_PENDING, " WaitPending"),
            (ABORTED, " Aborted"),
        ] {
            if flags & f != 0 {
                buffer.append(name.as_bytes());
            }
        }
        self.bus().bus_print_status(buffer);
    }

    /// `getInTerminator`: `None` when no terminator is defined.
    pub fn get_in_terminator(&self) -> Option<Vec<u8>> {
        self.in_terminator_defined
            .load(Ordering::Relaxed)
            .then(|| self.in_terminator.borrow().bytes().to_vec())
    }

    /// `getOutTerminator`: `None` when no terminator is defined.
    pub fn get_out_terminator(&self) -> Option<Vec<u8>> {
        self.out_terminator_defined
            .get()
            .then(|| self.out_terminator.borrow().bytes().to_vec())
    }
}

impl<H: StreamCoreHooks> Drop for StreamCore<H> {
    /// `~StreamCore()`
    fn drop(&mut self) {
        debug!(format!(
            "~StreamCore({}) {:p}\n",
            self.name(),
            self as *const Self
        ));
        // The last client reference: no callback of the bus is in the client
        // on another thread.
        drop(self.release_bus());
    }
}

/// `license()`
pub fn license() -> &'static str {
    concat!(
        "StreamDevice is free software: You can redistribute it and/or modify\n",
        "it under the terms of the GNU Lesser General Public License as published\n",
        "by the Free Software Foundation, either version 3 of the License, or\n",
        "(at your option) any later version.\n",
        "\n",
        "StreamDevice is distributed in the hope that it will be useful,\n",
        "but WITHOUT ANY WARRANTY; without even the implied warranty of\n",
        "MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the\n",
        "GNU Lesser General Public License for more details\n",
        "\n",
        "You should have received a copy of the GNU Lesser General Public License\n",
        "along with StreamDevice. If not, see https://www.gnu.org/licenses/.\n",
    )
}

/// The core as `StreamProtocolParser::Client`, while it compiles: the
/// addresses its `%(FIELD)` formats name, in the order their indices count.
struct Compiler<'a, H: StreamCoreHooks> {
    core: &'a StreamCore<H>,
    field_addresses: Vec<H::FieldAddress>,
    reads_over: bool,
}

impl<H: StreamCoreHooks> protocol::Client for Compiler<'_, H> {
    /// `compileCommand`
    fn compile_command(
        &mut self,
        protocol: &mut Protocol,
        buffer: &mut StreamBuffer,
        command: CPtr<'_>,
        args: &mut CPtr<'_>,
    ) -> bool {
        const MAX: u64 = 0xFFFF_FFFF;
        let mut timeout = 0u64;
        let name = command.cstr();

        match name {
            b"in" | b"out" | b"exec" => {
                let (code, format_type) = match name {
                    b"in" => (IN, FormatType::ScanFormat),
                    b"out" => (OUT, FormatType::PrintFormat),
                    _ => (EXEC, FormatType::PrintFormat),
                };
                buffer.append_byte(code);
                if !protocol.compile_string(buffer, args, format_type, Some(self), 0) {
                    return false;
                }
                buffer.append_byte(codes::EOS);
                true
            }
            b"wait" | b"connect" => {
                buffer.append_byte(if name == b"wait" { WAIT } else { CONNECT });
                if !protocol.compile_number(&mut timeout, args, MAX) {
                    return false;
                }
                buffer.append(&timeout.to_ne_bytes());
                true
            }
            b"event" => {
                if !self.core.bus_supports_event() {
                    stream_error_at(
                        command.line_number(),
                        protocol.filename(),
                        b"Events not supported by businterface.\n",
                    );
                    return false;
                }
                let mut eventmask = 0xffff_ffffu64;
                buffer.append_byte(EVENT);
                if args.peek() == b'(' {
                    args.advance(1);
                    if !protocol.compile_number(&mut eventmask, args, MAX) {
                        return false;
                    }
                    if args.peek() != b')' {
                        stream_error_at(
                            command.line_number(),
                            protocol.filename(),
                            &cmsg!(b"Expect ')' instead of: '", args.cstr(), b"'\n"),
                        );
                        return false;
                    }
                    args.advance(1);
                    while c_isspace(args.peek() as i8 as i32) {
                        args.advance(1);
                    }
                }
                buffer.append(&eventmask.to_ne_bytes());
                if args.peek() != 0 && !protocol.compile_number(&mut timeout, args, MAX) {
                    return false;
                }
                buffer.append(&timeout.to_ne_bytes());
                true
            }
            b"disconnect" => {
                buffer.append_byte(DISCONNECT);
                true
            }
            _ => {
                stream_error_at(
                    command.line_number(),
                    protocol.filename(),
                    &cmsg!(b"Unknown command name '", name, b"'\n"),
                );
                false
            }
        }
    }

    fn get_field_address(&mut self, fieldname: &[u8], address: &mut StreamBuffer) -> bool {
        let Some(field) = self.core.hooks.get_field_address(self.core, fieldname) else {
            return false;
        };
        address.append(&(self.field_addresses.len() as u32).to_ne_bytes());
        self.field_addresses.push(field);
        true
    }

    fn stores(&mut self, address: Option<&[u8]>) {
        let field = address.map(|address| field_address(&self.field_addresses, address));
        self.reads_over |= self.core.hooks.reads_over(self.core, field);
    }

    fn name(&self) -> String {
        self.core.name().to_string()
    }
}
