//! C `caPutLogTask.c`, with the `LOGDATA` of `caPutLogTask.h`: the queue
//! the listener feeds, the burst filter, and the line each logged put
//! becomes.

use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock};
use std::thread::JoinHandle;

use epics_base_rs::server::builtin_devices::timestamp::{
    epics_time_to_strftime_bytes, epics_time_to_strftime_in,
};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::pv::ProcessVariable;
use epics_base_rs::server::record::RecordCell;
use epics_base_rs::types::{DbfCode, EpicsValue, WallTime};
use epics_libcom_rs::cfmt::CFloat;
use epics_libcom_rs::runtime::log::{ErrlogSevEnum, errlog_sev_printf};
use epics_libcom_rs::runtime::task::WorkerLine;
use epics_libcom_rs::runtime::time::duration_from_secs;
use epics_libcom_rs::{epics_print, epics_println};

use crate::client::Clients;
use crate::queue::MessageQueue;
use crate::{
    CA_PUT_LOG_ALL, CA_PUT_LOG_ALL_NO_FILTER, CA_PUT_LOG_ERROR, CA_PUT_LOG_NONE,
    CA_PUT_LOG_ON_CHANGE, CA_PUT_LOG_SUCCESS,
};

/// `caPutLogTask.h:13`.
pub const MAX_USERID_SIZE: usize = 32;
/// `caPutLogTask.h:14`.
pub const MAX_HOSTID_SIZE: usize = 256;
/// C `PVNAME_STRINGSZ` (`dbDefs.h:73`), the size of `LOGDATA::pv_name`.
pub const PVNAME_STRINGSZ: usize = 61;
/// `caPutLogTask.h:16`.
pub const MAX_ARRAY_SIZE_BYTES: usize = 400;
/// C `MAX_STRING_SIZE` (`dbDefs.h`).
pub const MAX_STRING_SIZE: usize = 40;
/// `caPutLogTask.h:18`.
pub const DEFAULT_BURST_TIMEOUT: f64 = 5.0;
/// `caPutLogTask.c:87`.
pub const DEFAULT_TIME_FMT: &[u8] = b"%d-%b-%y %H:%M:%S";

/// `caPutLogTask.c:84`.
const MAX_BUF_SIZE: usize = 256;
/// `log_msg`'s `space`: one byte is kept for the newline.
const SPACE: usize = MAX_BUF_SIZE - 1;
/// `caPutLogTask.c:119`.
const MAX_MSGS: usize = 1000;
/// The first message's receive timeout (`caPutLogTask.c:249`).
const FIRST_RECEIVE_TIMEOUT: f64 = 5.0;

/// C `caPutLogDebug` (`caPutLogTask.c:114`), the iocsh variable.
pub static CA_PUT_LOG_DEBUG: AtomicI32 = AtomicI32::new(0);

fn debug() -> bool {
    CA_PUT_LOG_DEBUG.load(Ordering::Relaxed) != 0
}

/// C `VALUE` (`caPutLogTask.h:20-46`): the bytes `dbGetField` left, in the
/// host's byte order, read through the member the `LOGDATA` type names.
#[derive(Clone)]
pub struct Value(pub [u8; MAX_ARRAY_SIZE_BYTES]);

impl Default for Value {
    fn default() -> Self {
        Self([0; MAX_ARRAY_SIZE_BYTES])
    }
}

impl std::fmt::Debug for Value {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_tuple("Value").field(&&self.0[..16]).finish()
    }
}

macro_rules! elements {
    ($($get:ident $set:ident $t:ty),* $(,)?) => {$(
        pub fn $get(&self, i: usize) -> $t {
            const N: usize = std::mem::size_of::<$t>();
            <$t>::from_ne_bytes(self.0[i * N..(i + 1) * N].try_into().expect("element"))
        }
        pub fn $set(&mut self, i: usize, v: $t) {
            const N: usize = std::mem::size_of::<$t>();
            self.0[i * N..(i + 1) * N].copy_from_slice(&v.to_ne_bytes());
        }
    )*};
}

impl Value {
    elements! {
        i8_at set_i8 i8, u8_at set_u8 u8, i16_at set_i16 i16, u16_at set_u16 u16,
        i32_at set_i32 i32, u32_at set_u32 u32, i64_at set_i64 i64, u64_at set_u64 u64,
        f32_at set_f32 f32, f64_at set_f64 f64,
    }

    /// The C string at byte `at`: up to its NUL, which C's `strlen` seeks
    /// past the element's 40 bytes when they hold none.
    pub fn c_str(&self, at: usize) -> &[u8] {
        let rest = &self.0[at.min(MAX_ARRAY_SIZE_BYTES)..];
        &rest[..rest.iter().position(|&b| b == 0).unwrap_or(rest.len())]
    }

    /// `a_string[i]` as a `DBR_STRING` get fills it: at most 39 bytes, the
    /// rest of the element NUL.
    pub fn set_string(&mut self, i: usize, s: &[u8]) {
        let slot = &mut self.0[i * MAX_STRING_SIZE..(i + 1) * MAX_STRING_SIZE];
        let s = &s[..s.iter().position(|&b| b == 0).unwrap_or(s.len())];
        let n = s.len().min(MAX_STRING_SIZE - 1);
        slot.fill(0);
        slot[..n].copy_from_slice(&s[..n]);
    }
}

/// Which field a put went to: C compares `pfield`, the address of the
/// field's storage (`caPutLogAs.c:146`), so a `$` channel and a plain one on
/// one field are the same PV to the burst filter. The owner is held, so its
/// address is not another's while a put to it is queued.
#[derive(Clone)]
pub struct FieldId(FieldOwner);

#[derive(Clone)]
enum FieldOwner {
    Record(Arc<RecordCell>, Arc<str>),
    Pv(Arc<ProcessVariable>),
    /// A put with no channel, known by the bytes of its name alone.
    Named(Arc<[u8]>),
}

impl FieldId {
    pub fn record(record: Arc<RecordCell>, field: Arc<str>) -> Self {
        Self(FieldOwner::Record(record, field))
    }

    pub fn pv(pv: Arc<ProcessVariable>) -> Self {
        Self(FieldOwner::Pv(pv))
    }

    pub fn named(name: Arc<[u8]>) -> Self {
        Self(FieldOwner::Named(name))
    }
}

impl PartialEq for FieldId {
    fn eq(&self, other: &Self) -> bool {
        match (&self.0, &other.0) {
            (FieldOwner::Record(a, f), FieldOwner::Record(b, g)) => {
                Arc::ptr_eq(a, b) && f.eq_ignore_ascii_case(g)
            }
            (FieldOwner::Pv(a), FieldOwner::Pv(b)) => Arc::ptr_eq(a, b),
            // A PV name, which is case-sensitive.
            (FieldOwner::Named(a), FieldOwner::Named(b)) => a == b,
            _ => false,
        }
    }
}

impl std::fmt::Debug for FieldId {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let mut d = f.debug_struct("FieldId");
        match &self.0 {
            FieldOwner::Record(r, field) => {
                d.field("record", &Arc::as_ptr(r)).field("field", field)
            }
            FieldOwner::Pv(p) => d.field("pv", &Arc::as_ptr(p)),
            FieldOwner::Named(name) => d.field("name", &format_args!("{}", name.escape_ascii())),
        }
        .finish()
    }
}

/// C `LOGDATA` (`caPutLogTask.h:48-66`). The three names are what
/// `epicsSnprintf` left in their arrays: cut to one byte under the size.
#[derive(Clone, Debug)]
pub struct LogData {
    pub userid: Vec<u8>,
    pub hostid: Vec<u8>,
    pub pv_name: Vec<u8>,
    pub pfield: FieldId,
    /// A `DBR_*` code, `DbfCode::String` through `DbfCode::Enum`.
    pub dbr_type: DbfCode,
    pub old_value: Value,
    /// `new_value.time`.
    pub new_time: WallTime,
    /// `new_value.value`.
    pub new_value: Value,
    pub is_array: bool,
    pub old_size: i64,
    pub old_log_size: i64,
    pub new_size: i64,
    pub new_log_size: i64,
}

/// C `isDbrNumeric` (`caPutLogTask.c:122`).
pub fn is_dbr_numeric(t: DbfCode) -> bool {
    let t = t as u8;
    t > DbfCode::String as u8 && t <= DbfCode::Enum as u8
}

/// C `val_min` (`caPutLogTask.c:422-459`), as the task calls it:
/// `dst = min(a, dst)` with `min(x, y)` being `x < y ? x : y`.
fn val_min(dst: &mut Value, a: &Value, t: DbfCode) {
    macro_rules! min {
        ($get:ident, $set:ident) => {{
            let (x, y) = (a.$get(0), dst.$get(0));
            dst.$set(0, if x < y { x } else { y });
        }};
    }
    match t {
        DbfCode::Char => min!(i8_at, set_i8),
        DbfCode::UChar => min!(u8_at, set_u8),
        DbfCode::Short => min!(i16_at, set_i16),
        DbfCode::UShort | DbfCode::Enum => min!(u16_at, set_u16),
        DbfCode::Long => min!(i32_at, set_i32),
        DbfCode::ULong => min!(u32_at, set_u32),
        DbfCode::Int64 => min!(i64_at, set_i64),
        DbfCode::UInt64 => min!(u64_at, set_u64),
        DbfCode::Float => min!(f32_at, set_f32),
        DbfCode::Double => min!(f64_at, set_f64),
        _ => {}
    }
}

/// C `val_max` (`caPutLogTask.c:461-498`): `dst = max(a, dst)` with
/// `max(x, y)` being `x < y ? y : x`.
fn val_max(dst: &mut Value, a: &Value, t: DbfCode) {
    macro_rules! max {
        ($get:ident, $set:ident) => {{
            let (x, y) = (a.$get(0), dst.$get(0));
            dst.$set(0, if x < y { y } else { x });
        }};
    }
    match t {
        DbfCode::Char => max!(i8_at, set_i8),
        DbfCode::UChar => max!(u8_at, set_u8),
        DbfCode::Short => max!(i16_at, set_i16),
        DbfCode::UShort | DbfCode::Enum => max!(u16_at, set_u16),
        DbfCode::Long => max!(i32_at, set_i32),
        DbfCode::ULong => max!(u32_at, set_u32),
        DbfCode::Int64 => max!(i64_at, set_i64),
        DbfCode::UInt64 => max!(u64_at, set_u64),
        DbfCode::Float => max!(f32_at, set_f32),
        DbfCode::Double => max!(f64_at, set_f64),
        _ => {}
    }
}

/// C `val_equal` (`caPutLogTask.c:503-534`).
fn val_equal(a: &Value, b: &Value, t: DbfCode) -> bool {
    match t {
        DbfCode::Char => a.i8_at(0) == b.i8_at(0),
        DbfCode::UChar => a.u8_at(0) == b.u8_at(0),
        DbfCode::Short => a.i16_at(0) == b.i16_at(0),
        DbfCode::UShort | DbfCode::Enum => a.u16_at(0) == b.u16_at(0),
        DbfCode::Long => a.i32_at(0) == b.i32_at(0),
        DbfCode::ULong => a.u32_at(0) == b.u32_at(0),
        DbfCode::Int64 => a.i64_at(0) == b.i64_at(0),
        DbfCode::UInt64 => a.u64_at(0) == b.u64_at(0),
        DbfCode::Float => a.f32_at(0) == b.f32_at(0),
        DbfCode::Double => a.f64_at(0) == b.f64_at(0),
        DbfCode::String => a.c_str(0) == b.c_str(0),
        _ => false,
    }
}

/// C `val_assign` (`caPutLogTask.c:539-578`): the member the type names;
/// a string through `epicsSnprintf(dst->v_string, MAX_STRING_SIZE, "%s")`,
/// which leaves the bytes after its NUL as they were.
fn val_assign(dst: &mut Value, src: &Value, t: DbfCode) {
    let n = match t {
        DbfCode::Char | DbfCode::UChar => 1,
        DbfCode::Short | DbfCode::UShort | DbfCode::Enum => 2,
        DbfCode::Long | DbfCode::ULong | DbfCode::Float => 4,
        DbfCode::Int64 | DbfCode::UInt64 | DbfCode::Double => 8,
        _ => {
            let s = src.c_str(0);
            let n = s.len().min(MAX_STRING_SIZE - 1);
            let s = s[..n].to_vec();
            dst.0[..n].copy_from_slice(&s);
            dst.0[n] = 0;
            return;
        }
    };
    dst.0[..n].copy_from_slice(&src.0[..n]);
}

/// `epicsSnprintf(pbuf, buflen, ...)` of already formatted `text`: as much
/// as fits before the NUL, and the length it wanted.
fn snprintf(pbuf: &mut [u8], text: &[u8]) -> usize {
    if let Some(room) = pbuf.len().checked_sub(1) {
        let n = text.len().min(room);
        pbuf[..n].copy_from_slice(&text[..n]);
        pbuf[n] = 0;
    }
    text.len()
}

/// C `epicsStrnEscapedFromRaw` (`epicsString.c:120-160`): `src` escaped
/// into `dst`, cut wherever `dst` ends, with its NUL. The length the whole
/// escape needs.
fn escaped_from_raw(dst: &mut [u8], src: &[u8]) -> usize {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut rem = dst.len();
    let mut at = 0;
    let mut ndst = 0;
    let mut out = |c: u8| {
        ndst += 1;
        rem = rem.saturating_sub(1);
        if rem > 0 {
            dst[at] = c;
            at += 1;
        }
    };
    for &c in src {
        let esc = match c {
            0x07 => Some(b'a'),
            0x08 => Some(b'b'),
            0x0c => Some(b'f'),
            b'\n' => Some(b'n'),
            b'\r' => Some(b'r'),
            b'\t' => Some(b't'),
            0x0b => Some(b'v'),
            b'\\' | b'\'' | b'"' => Some(c),
            0 => Some(b'0'),
            _ => None,
        };
        match esc {
            Some(e) => {
                out(b'\\');
                out(e);
            }
            None if (0x20..0x7f).contains(&c) => out(c),
            None => {
                out(b'\\');
                out(b'x');
                out(HEX[usize::from(c >> 4)]);
                out(HEX[usize::from(c & 0x0f)]);
            }
        }
    }
    if !dst.is_empty() {
        dst[at] = 0;
    }
    ndst
}

/// C `val_to_string` (`caPutLogTask.c:583-621`) into `pbuf`, whose length is
/// C's `buflen`. Returns what C returns: for a number the length it wanted,
/// for a string the length it wrote.
fn val_to_string(pbuf: &mut [u8], v: &Value, t: DbfCode) -> usize {
    let text = match t {
        // `(int)pval->v_uint8` for both: a CHAR prints unsigned.
        DbfCode::Char | DbfCode::UChar => v.u8_at(0).to_string(),
        DbfCode::Short => v.i16_at(0).to_string(),
        DbfCode::UShort | DbfCode::Enum => v.u16_at(0).to_string(),
        DbfCode::Long => v.i32_at(0).to_string(),
        DbfCode::ULong => v.u32_at(0).to_string(),
        DbfCode::Float => CFloat(f64::from(v.f32_at(0))).g().to_string(),
        DbfCode::Double => CFloat(v.f64_at(0)).g().to_string(),
        DbfCode::Int64 => v.i64_at(0).to_string(),
        DbfCode::UInt64 => v.u64_at(0).to_string(),
        _ => {
            let buflen = pbuf.len();
            if buflen < 3 {
                return 0;
            }
            pbuf[0] = b'"';
            escaped_from_raw(&mut pbuf[1..buflen - 1], v.c_str(0));
            let mut n = pbuf.iter().position(|&b| b == 0).unwrap_or(buflen);
            pbuf[n] = b'"';
            n += 1;
            pbuf[n] = 0;
            return n;
        }
    };
    snprintf(pbuf, text.as_bytes())
}

/// `log_msg`'s `buffer`, filled as its `epicsSnprintf` calls fill it.
struct MsgBuf {
    buf: [u8; MAX_BUF_SIZE],
    len: usize,
}

impl MsgBuf {
    /// `len += epicsSnprintf(msg+len, space-len, "%s", text)`.
    fn print(&mut self, text: &[u8]) {
        self.len += snprintf(&mut self.buf[self.len..SPACE], text);
    }

    /// `len += val_to_string(msg+len, space-len, v, t)`.
    fn value(&mut self, v: &Value, t: DbfCode) {
        self.len += val_to_string(&mut self.buf[self.len..SPACE], v, t);
    }

    fn full(&self) -> bool {
        self.len >= SPACE
    }
}

/// One line for the log servers, without its newline, and whether
/// `log_msg` cut it (`do_log`'s `truncated`).
pub(crate) type Line = (Vec<u8>, bool);

/// C `log_msg` (`caPutLogTask.c:368-420`). `None` for an unchanged single put
/// under `caPutLogOnChange`.
pub(crate) fn log_msg(
    old: &Value,
    data: &LogData,
    burst: i32,
    min: &Value,
    max: &Value,
    config: i32,
    time_format: &[u8],
) -> Option<Line> {
    let t = data.dbr_type;
    if burst == 0
        && config == CA_PUT_LOG_ON_CHANGE
        && val_equal(&data.old_value, &data.new_value, t)
    {
        return None;
    }
    let mut m = MsgBuf {
        buf: [0; MAX_BUF_SIZE],
        len: 0,
    };
    // C asserts this is not empty (`caPutLogTask.c:387`).
    let time = epics_time_to_strftime_bytes(SPACE, time_format, data.new_time);
    m.buf[..time.len()].copy_from_slice(&time);
    m.len = time.len();

    let truncated = |m: &MsgBuf| Some((m.buf[..SPACE - 1].to_vec(), true));
    let mut head =
        Vec::with_capacity(8 + data.hostid.len() + data.userid.len() + data.pv_name.len());
    for part in [&data.hostid, &data.userid, &data.pv_name] {
        head.push(b' ');
        head.extend_from_slice(part);
    }
    head.extend_from_slice(b" new=");
    m.print(&head);
    if m.full() {
        return truncated(&m);
    }
    m.value(&data.new_value, t);
    if m.full() {
        return truncated(&m);
    }
    m.print(b" old=");
    if m.full() {
        return truncated(&m);
    }
    m.value(old, t);
    if m.full() {
        return truncated(&m);
    }
    if burst != 0 && is_dbr_numeric(t) {
        for (label, v) in [(&b" min="[..], min), (&b" max="[..], max)] {
            m.print(label);
            if m.full() {
                return truncated(&m);
            }
            m.value(v, t);
            if m.full() {
                return truncated(&m);
            }
        }
    }
    Some((m.buf[..m.len].to_vec(), false))
}

/// C `val_dump` (`caPutLogTask.c:623-647`).
fn val_dump(data: &LogData) {
    let mut old = [0u8; 512];
    let mut new = [0u8; 512];
    let n = val_to_string(&mut old, &data.old_value, data.dbr_type).min(511);
    let m = val_to_string(&mut new, &data.new_value, data.dbr_type).min(511);
    let time = epics_time_to_strftime_in(64, "%Y-%m-%dT%H:%M:%S", data.new_time);
    epics_print!(
        "pdata = {:p}\nuserid = {}\nhostid = {}\npv_name = {}\npfield = {:?}\ntype = {}\n\
         old_value = {}\nnew_value.time = {}\nnew_value.value = {}\n",
        data,
        String::from_utf8_lossy(&data.userid),
        String::from_utf8_lossy(&data.hostid),
        String::from_utf8_lossy(&data.pv_name),
        data.pfield,
        data.dbr_type as u8,
        String::from_utf8_lossy(&old[..n]),
        time,
        String::from_utf8_lossy(&new[..m]),
    );
}

/// The task loop's state between messages (`caPutLogTask.c:239-245`).
struct Burst {
    current: Box<LogData>,
    old: Value,
    max: Value,
    min: Value,
    sent: bool,
    burst: i32,
}

impl Burst {
    /// `caPutLogTask.c:259-264`.
    fn new(first: Box<LogData>) -> Self {
        let t = first.dbr_type;
        let mut b = Self {
            old: Value::default(),
            max: Value::default(),
            min: Value::default(),
            current: first,
            sent: false,
            burst: 0,
        };
        val_assign(&mut b.old, &b.current.old_value, t);
        val_assign(&mut b.max, &b.current.new_value, t);
        val_assign(&mut b.min, &b.current.new_value, t);
        b
    }

    fn log(&self, config: i32, time_format: &[u8]) -> Option<Line> {
        log_msg(
            &self.old,
            &self.current,
            self.burst,
            &self.min,
            &self.max,
            config,
            time_format,
        )
    }

    /// The receive timed out (`caPutLogTask.c:272-279`).
    fn timeout(&mut self, config: i32, time_format: &[u8]) -> Option<Line> {
        if self.sent {
            return None;
        }
        let line = self.log(config, time_format);
        val_assign(
            &mut self.old,
            &self.current.new_value,
            self.current.dbr_type,
        );
        self.sent = true;
        self.burst = 0;
        line
    }

    /// The next message (`caPutLogTask.c:283-335`).
    fn next(
        &mut self,
        next: Box<LogData>,
        config: i32,
        total: &AtomicI32,
        time_format: &[u8],
    ) -> Option<Line> {
        if next.pfield == self.current.pfield && config != CA_PUT_LOG_ALL_NO_FILTER {
            if debug() {
                epics_println!("caPutLog: received a message, same pv");
                val_dump(&next);
            }
            self.current = next;
            total.fetch_add(1, Ordering::Relaxed);
            let t = self.current.dbr_type;
            if self.sent {
                val_assign(&mut self.max, &self.current.new_value, t);
                val_assign(&mut self.min, &self.current.new_value, t);
                self.sent = false;
                self.burst = 0;
            } else if is_dbr_numeric(t) {
                self.burst += 1;
                val_max(&mut self.max, &self.current.new_value, t);
                val_min(&mut self.min, &self.current.new_value, t);
            }
            return None;
        }
        if debug() {
            epics_println!("caPutLog: received a message, different pv");
            val_dump(&next);
        }
        let line = if self.sent {
            None
        } else {
            self.sent = true;
            self.log(config, time_format)
        };
        self.current = next;
        let t = self.current.dbr_type;
        val_assign(&mut self.old, &self.current.old_value, t);
        val_assign(&mut self.max, &self.current.new_value, t);
        val_assign(&mut self.min, &self.current.new_value, t);
        self.sent = false;
        self.burst = 0;
        line
    }
}

/// Where `do_log` also writes: C's `pcaPutLogPV`, `EPICS_AS_PUT_LOG_PV`
/// resolved in this database.
struct LogPv {
    db: PvDatabase,
    record: Vec<u8>,
    field: String,
}

struct Shared {
    clients: &'static Clients,
    /// C `caPutLogConfig`.
    config: AtomicI32,
    /// C `burstTimeout`, as `f64` bits.
    burst_timeout: AtomicU64,
    /// C `timeFormat`.
    time_format: Mutex<Vec<u8>>,
    /// C `caPutLogQ`, made by the first start.
    queue: OnceLock<MessageQueue<Box<LogData>>>,
    /// `caPutLogTaskSend`'s `overflow`.
    overflow: AtomicBool,
    /// C `caPutLogTotalCount`.
    total_count: AtomicI32,
    log_pv: Mutex<Option<Arc<LogPv>>>,
    /// The `caPutLog` thread `epicsThreadGetId` finds.
    worker: Mutex<Option<Worker>>,
    workers: WorkerLine,
    /// Set once the worker started last has ended. The next one waits for it:
    /// the last line of the one is to be written before the first of the
    /// other. Changed under `worker`.
    last_ended: Mutex<Arc<OnceLock<()>>>,
}

/// Sets its cell when dropped.
struct Ends(Arc<OnceLock<()>>);

impl Drop for Ends {
    fn drop(&mut self) {
        let _ = self.0.set(());
    }
}

/// A started `caPutLog` thread.
struct Worker {
    /// Its own, so that one stopped by the log PV's processing still ends
    /// when the task is started again before that returns.
    stopped: Arc<AtomicBool>,
    thread: JoinHandle<()>,
}

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

impl Shared {
    fn burst_timeout(&self) -> f64 {
        f64::from_bits(self.burst_timeout.load(Ordering::Relaxed))
    }

    fn time_format(&self) -> Vec<u8> {
        lock(&self.time_format).clone()
    }

    /// C `do_log` (`caPutLogTask.c:340-366`).
    fn do_log(&self, (msg, truncated): Line) {
        if truncated {
            errlog_sev_printf(ErrlogSevEnum::Minor, "caPutLog: message truncated\n");
        }
        let mut line = msg;
        line.push(b'\n');
        self.clients.send(&line);
        // Not held across the put, whose processing may start the task anew.
        let pv = lock(&self.log_pv).clone();
        if let Some(pv) = pv {
            // The newline becomes the NUL, sent with the text (`:358-359`).
            *line.last_mut().expect("newline") = 0;
            let put = pv.db.put_record_field_from_ca_no_notify(
                pv.record.as_slice(),
                &pv.field,
                EpicsValue::CharArray(line.into()),
            );
            let status = match epics_libcom_rs::runtime::task::block_on_sync(put) {
                Ok(Ok(())) => 0,
                Ok(Err(e)) => epics_base_rs::error::DbStatus::of_error(&e).get(),
                Err(_) => -1,
            };
            if status != 0 {
                errlog_sev_printf(
                    ErrlogSevEnum::Major,
                    &format!("caPutLog: dbPutField to Log PV failed, status = {status}\n"),
                );
            }
        }
    }
}

/// C `caPutLogTask` (`caPutLogTask.c:237-338`).
fn task(shared: Arc<Shared>, stopped: Arc<AtomicBool>) {
    let queue = shared.queue.get().expect("queue made before the thread");
    let running = || {
        !stopped.load(Ordering::Relaxed) && shared.config.load(Ordering::Relaxed) != CA_PUT_LOG_NONE
    };

    let mut first = None;
    while running() {
        if let Some(msg) = queue.receive_timeout(duration_from_secs(FIRST_RECEIVE_TIMEOUT)) {
            first = Some(msg);
            break;
        }
    }
    let Some(first) = first.filter(|_| running()) else {
        return;
    };
    if debug() {
        epics_println!("caPutLog: received a message");
        val_dump(&first);
    }
    let mut state = Burst::new(first);
    while running() {
        let received = queue.receive_timeout(duration_from_secs(shared.burst_timeout()));
        let config = shared.config.load(Ordering::Relaxed);
        let line = match received {
            Some(next) => state.next(next, config, &shared.total_count, &shared.time_format()),
            None => state.timeout(config, &shared.time_format()),
        };
        if let Some(line) = line {
            shared.do_log(line);
        }
    }
    errlog_sev_printf(ErrlogSevEnum::Info, "caPutLog: log task exiting\n");
}

/// The caPutLog task: C's file statics of `caPutLogTask.c` and the thread
/// they drive.
pub struct Task {
    shared: Arc<Shared>,
}

impl Task {
    /// A stopped task writing to `clients`.
    pub fn new(clients: &'static Clients) -> Self {
        Self {
            shared: Arc::new(Shared {
                clients,
                config: AtomicI32::new(CA_PUT_LOG_ON_CHANGE),
                burst_timeout: AtomicU64::new(0f64.to_bits()),
                time_format: Mutex::new(DEFAULT_TIME_FMT.to_owned()),
                queue: OnceLock::new(),
                overflow: AtomicBool::new(false),
                total_count: AtomicI32::new(0),
                log_pv: Mutex::new(None),
                worker: Mutex::new(None),
                workers: WorkerLine::new(),
                last_ended: Mutex::new(Arc::new(OnceLock::from(()))),
            }),
        }
    }

    /// C `caPutLogTaskStart` (`caPutLogTask.c:125-179`); `db` is the IOC's,
    /// whose access security must be active and which resolves
    /// `EPICS_AS_PUT_LOG_PV`. A running task only takes the new settings.
    pub fn start(&self, config: i32, timeout: f64, db: &PvDatabase) -> i32 {
        let s = &self.shared;
        if db.acf().load_full().is_none() {
            errlog_sev_printf(
                ErrlogSevEnum::Major,
                "caPutLog: access security disabled, exiting now\n",
            );
            return CA_PUT_LOG_ERROR;
        }
        if s.queue.get().is_none() {
            let Some(queue) = MessageQueue::new(MAX_MSGS) else {
                errlog_sev_printf(
                    ErrlogSevEnum::Fatal,
                    "caPutLog: message queue creation failed\n",
                );
                return CA_PUT_LOG_ERROR;
            };
            let _ = s.queue.set(queue);
        }

        let name = epics_libcom_rs::runtime::env::get("EPICS_AS_PUT_LOG_PV")
            .map(|v| v.to_string_lossy().into_owned().into_bytes())
            .filter(|v| !v.is_empty());
        let pv = match name {
            None => {
                if debug() {
                    errlog_sev_printf(
                        ErrlogSevEnum::Minor,
                        "caPutLog: EPICS_AS_PUT_LOG_PV variable not defined. CA Put Logging to PV is disabled\n",
                    );
                }
                None
            }
            Some(name) if let Some(addr) = db.async_handle().name_to_dbaddr(&name, None) => {
                let mut field = addr.field;
                if addr.char_view {
                    field.push('$');
                }
                Some(Arc::new(LogPv {
                    db: db.clone(),
                    record: addr.record.as_bytes().to_vec(),
                    field,
                }))
            }
            Some(_) => {
                errlog_sev_printf(
                    ErrlogSevEnum::Major,
                    "caPutLog: PV for CA Put Logging not found, logging to PV disabled\n",
                );
                None
            }
        };
        *lock(&s.log_pv) = pv;

        s.config.store(config, Ordering::Relaxed);
        let timeout = if timeout > 0.0 {
            timeout
        } else {
            DEFAULT_BURST_TIMEOUT
        };
        s.burst_timeout.store(timeout.to_bits(), Ordering::Relaxed);

        let mut worker = lock(&s.worker);
        if worker.as_ref().is_some_and(|w| !w.thread.is_finished()) {
            if debug() {
                errlog_sev_printf(ErrlogSevEnum::Info, "caPutLog: task already running\n");
            }
            return CA_PUT_LOG_SUCCESS;
        }
        let stopped = Arc::new(AtomicBool::new(false));
        let (shared, told) = (Arc::clone(s), Arc::clone(&stopped));
        let ended = Arc::new(OnceLock::new());
        let mut last_ended = lock(&s.last_ended);
        let (before, ends) = (Arc::clone(&last_ended), Ends(Arc::clone(&ended)));
        match epics_libcom_rs::runtime::task::spawn_dedicated_thread(
            "caPutLog".to_string(),
            epics_libcom_rs::runtime::task::ThreadPriority::Low,
            epics_libcom_rs::runtime::task::StackSizeClass::Small,
            s.workers.worker(move || {
                let _ends = ends;
                before.wait();
                task(shared, told)
            }),
        ) {
            Ok(thread) => {
                *worker = Some(Worker { stopped, thread });
                *last_ended = ended;
                CA_PUT_LOG_SUCCESS
            }
            Err(_) => {
                errlog_sev_printf(ErrlogSevEnum::Fatal, "caPutLog: thread creation failed\n");
                CA_PUT_LOG_ERROR
            }
        }
    }

    /// C `caPutLogTaskStop` (`caPutLogTask.c:195-202`): the thread sees the
    /// change at its next receive timeout, and its unlogged put is dropped.
    pub fn stop(&self) {
        self.shared.config.store(CA_PUT_LOG_NONE, Ordering::Relaxed);
        epics_println!("waiting for caPutLogTask to terminate");
        let worker = lock(&self.shared.worker).take();
        if let Some(Worker { stopped, thread }) = worker {
            stopped.store(true, Ordering::Relaxed);
            let _ = self.shared.workers.join(thread);
        }
    }

    /// C `caPutLogTaskSend` (`caPutLogTask.c:204-219`): the put is dropped
    /// when the queue is full, with one message until a send succeeds.
    pub fn send(&self, data: Box<LogData>) {
        let s = &self.shared;
        let Some(queue) = s.queue.get() else {
            return;
        };
        match queue.try_send(data) {
            Ok(()) => s.overflow.store(false, Ordering::Relaxed),
            Err(_) => {
                if !s.overflow.swap(true, Ordering::Relaxed) {
                    errlog_sev_printf(ErrlogSevEnum::Minor, "caPutLog: message queue overflow\n");
                }
            }
        }
    }

    /// C `caPutLogTaskShow` (`caPutLogTask.c:181-193`).
    pub fn show(&self) {
        epics_print!("{}", self.show_text());
    }

    fn show_text(&self) -> String {
        let config = self.shared.config.load(Ordering::Relaxed);
        let state = match config {
            CA_PUT_LOG_NONE => "disabled",
            CA_PUT_LOG_ON_CHANGE => "default (on change, squash bursts)",
            CA_PUT_LOG_ALL => "all (same value too, squash bursts)",
            CA_PUT_LOG_ALL_NO_FILTER => "no filter (every single put)",
            _ => "invalid",
        };
        format!(
            "caPutLog mode: {config} = {state}\ncaPutLog Total Count: {}\n",
            self.shared.total_count.load(Ordering::Relaxed)
        )
    }

    /// C `caPutLogSetTimeFmt` (`caPutLogTask.c:221-225`).
    pub fn set_time_fmt(&self, format: Option<&[u8]>) {
        if let Some(format) = format {
            *lock(&self.shared.time_format) = format.to_owned();
        }
    }

    /// C `caPutLogSetBurstTimeout` (`caPutLogTask.c:227-235`).
    pub fn set_burst_timeout(&self, timeout: f64) {
        let timeout = if timeout > 0.0 {
            timeout
        } else {
            errlog_sev_printf(
                ErrlogSevEnum::Minor,
                &format!(
                    "caPutLog: invalid timeout value = {}. Setting default value = {}\n",
                    epics_libcom_rs::cfmt::CFloat(timeout),
                    epics_libcom_rs::cfmt::CFloat(DEFAULT_BURST_TIMEOUT),
                ),
            );
            DEFAULT_BURST_TIMEOUT
        };
        self.shared
            .burst_timeout
            .store(timeout.to_bits(), Ordering::Relaxed);
    }

    /// Whether the `caPutLog` thread is running.
    pub fn is_running(&self) -> bool {
        lock(&self.shared.worker)
            .as_ref()
            .is_some_and(|w| !w.thread.is_finished())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn put(pv: &str, t: DbfCode, old: Value, new: Value) -> Box<LogData> {
        Box::new(LogData {
            userid: b"u".to_vec(),
            hostid: b"h".to_vec(),
            pv_name: pv.as_bytes().to_vec(),
            pfield: FieldId::named(pv.as_bytes().into()),
            dbr_type: t,
            old_value: old,
            new_time: WallTime::from_unix(1_700_000_000, 0),
            new_value: new,
            is_array: false,
            old_size: 1,
            old_log_size: 1,
            new_size: 1,
            new_log_size: 1,
        })
    }

    fn double(v: f64) -> Value {
        let mut x = Value::default();
        x.set_f64(0, v);
        x
    }

    fn string(s: &[u8]) -> Value {
        let mut x = Value::default();
        x.set_string(0, s);
        x
    }

    /// `log_msg` with the time format `T`, so the line does not depend on
    /// the zone, and no burst.
    fn line(d: &LogData, config: i32) -> Option<String> {
        let v = Value::default();
        log_msg(&d.old_value, d, 0, &v, &v, config, b"T")
            .map(|(l, _)| String::from_utf8(l).unwrap())
    }

    #[test]
    fn each_dbr_type_prints_as_val_to_string_formats_it() {
        macro_rules! v {
            ($set:ident, $x:expr) => {{
                let mut v = Value::default();
                v.$set(0, $x);
                v
            }};
        }
        // caPutLogTask.c:585-611: CHAR and UCHAR "%d" of v_uint8, SHORT
        // "%hd", USHORT and ENUM "%hu", LONG "%ld", ULONG "%lu", FLOAT and
        // DOUBLE "%g", INT64 "%lld", UINT64 "%llu".
        let cases = [
            (
                DbfCode::Double,
                double(1234.56789),
                double(0.0),
                "1234.57 old=0",
            ),
            (
                DbfCode::Double,
                double(1e-5),
                double(1e20),
                "1e-05 old=1e+20",
            ),
            (
                DbfCode::Double,
                double(f64::NAN),
                double(-f64::INFINITY),
                "nan old=-inf",
            ),
            (
                DbfCode::Float,
                v!(set_f32, 0.1),
                v!(set_f32, -2.5),
                "0.1 old=-2.5",
            ),
            (DbfCode::Char, v!(set_i8, -1), v!(set_i8, 65), "255 old=65"),
            (DbfCode::UChar, v!(set_u8, 200), v!(set_u8, 0), "200 old=0"),
            (DbfCode::Short, v!(set_i16, -5), v!(set_i16, 7), "-5 old=7"),
            (
                DbfCode::UShort,
                v!(set_u16, 65535),
                v!(set_u16, 0),
                "65535 old=0",
            ),
            (DbfCode::Enum, v!(set_u16, 3), v!(set_u16, 1), "3 old=1"),
            (
                DbfCode::Long,
                v!(set_i32, i32::MIN),
                v!(set_i32, 1),
                "-2147483648 old=1",
            ),
            (
                DbfCode::ULong,
                v!(set_u32, u32::MAX),
                v!(set_u32, 0),
                "4294967295 old=0",
            ),
            (
                DbfCode::Int64,
                v!(set_i64, i64::MIN),
                v!(set_i64, 0),
                "-9223372036854775808 old=0",
            ),
            (
                DbfCode::UInt64,
                v!(set_u64, u64::MAX),
                v!(set_u64, 0),
                "18446744073709551615 old=0",
            ),
            // :612-619 and epicsString.c:135-153: quoted, escaped.
            (
                DbfCode::String,
                string(b"a\"b\n\x80'\\\x07"),
                string(b""),
                r#""a\"b\n\x80\'\\\a" old="""#,
            ),
        ];
        for (t, new, old, want) in cases {
            let d = put("pv", t, old, new);
            // :390-391: time, then " %s %s %s new=" of host, user, PV.
            assert_eq!(
                line(&d, CA_PUT_LOG_ALL).unwrap(),
                format!("T h u pv new={want}")
            );
        }
    }

    #[test]
    fn the_default_time_format_renders_the_put_time() {
        let d = put("pv", DbfCode::Double, double(1.0), double(2.0));
        let v = Value::default();
        let (l, truncated) = log_msg(&d.old_value, &d, 0, &v, &v, 1, DEFAULT_TIME_FMT).unwrap();
        let mut want = epics_time_to_strftime_bytes(SPACE, b"%d-%b-%y %H:%M:%S", d.new_time);
        want.extend_from_slice(b" h u pv new=2 old=1");
        assert_eq!(l, want);
        assert!(!truncated);
    }

    /// C keeps the format `caPutLogSetTimeFmt` was given (`caPutLogTask.c:221-225`)
    /// and `epicsTimeToStrftime` copies its bytes into the line (:384).
    #[test]
    fn the_time_format_keeps_bytes_that_are_not_utf8() {
        let d = put("pv", DbfCode::Double, double(1.0), double(2.0));
        let v = Value::default();
        let (l, _) = log_msg(&d.old_value, &d, 0, &v, &v, 1, b"\xff\xfeT").unwrap();
        assert_eq!(l, b"\xff\xfeT h u pv new=2 old=1");

        // A format 85 such bytes long: 85 bytes of time, as C writes it.
        let format = [0xffu8; 85];
        let (l, _) = log_msg(&d.old_value, &d, 0, &v, &v, 1, &format).unwrap();
        assert_eq!(&l[..86], [&format[..], b" "].concat());
    }

    #[test]
    fn a_burst_adds_min_and_max_to_a_number_only() {
        // caPutLogTask.c:406-418.
        let d = put("pv", DbfCode::Double, double(0.0), double(3.0));
        let (l, _) = log_msg(&double(0.0), &d, 2, &double(1.0), &double(5.0), 1, b"T").unwrap();
        assert_eq!(l, b"T h u pv new=3 old=0 min=1 max=5");
        let d = put("pv", DbfCode::String, string(b"a"), string(b"b"));
        let (l, _) = log_msg(&string(b"a"), &d, 2, &string(b"x"), &string(b"y"), 1, b"T").unwrap();
        assert_eq!(l, br#"T h u pv new="b" old="a""#);
    }

    #[test]
    fn on_change_skips_an_unchanged_single_put_only() {
        // caPutLogTask.c:378-381: config 0, no burst, old == new.
        let same = put("pv", DbfCode::Double, double(1.0), double(1.0));
        assert_eq!(line(&same, CA_PUT_LOG_ON_CHANGE), None);
        assert!(line(&same, CA_PUT_LOG_ALL).is_some());
        let v = Value::default();
        assert!(log_msg(&same.old_value, &same, 1, &v, &v, 0, b"T").is_some());
        let text = put("pv", DbfCode::String, string(b"abc"), string(b"abc"));
        assert_eq!(line(&text, CA_PUT_LOG_ON_CHANGE), None);
        // val_equal compares with ==, which a NaN never is.
        let nan = put("pv", DbfCode::Double, double(f64::NAN), double(f64::NAN));
        assert!(line(&nan, CA_PUT_LOG_ON_CHANGE).is_some());
    }

    #[test]
    fn a_line_past_255_bytes_is_cut_to_254_and_reported() {
        // caPutLogTask.c:392: the head alone overflows.
        let mut d = put("pv", DbfCode::Double, double(1.0), double(2.0));
        d.hostid = vec![b'H'; 255];
        let v = Value::default();
        let (l, truncated) = log_msg(&d.old_value, &d, 0, &v, &v, 1, b"T").unwrap();
        assert_eq!(l, [&b"T "[..], &[b'H'; 252]].concat());
        assert!(truncated);

        // :612-619: a string fills what is left and closes its quote, so
        // " old=" is what overflows.
        let d = put("pv", DbfCode::String, string(b"o"), string(&[b'a'; 39]));
        let mut long = d.clone();
        long.new_value = Value([b'a'; MAX_ARRAY_SIZE_BYTES]);
        long.new_value.0[300] = 0;
        let (l, truncated) = log_msg(&d.old_value, &long, 0, &v, &v, 1, b"T").unwrap();
        let mut want = b"T h u pv new=\"".to_vec();
        want.resize(253, b'a');
        want.push(b'"');
        assert_eq!(l, want);
        assert!(truncated);
    }

    #[test]
    fn a_string_cut_at_the_end_of_the_line_is_not_reported() {
        // The old value is the last field: the string stops at 254 bytes
        // with its quote, len < space, and do_log gets NO.
        let mut d = put("pv", DbfCode::String, string(b""), string(b"x"));
        d.old_value = Value([b'a'; MAX_ARRAY_SIZE_BYTES]);
        d.old_value.0[300] = 0;
        let v = Value::default();
        let (l, truncated) = log_msg(&d.old_value, &d, 0, &v, &v, 1, b"T").unwrap();
        let mut want = b"T h u pv new=\"x\" old=\"".to_vec();
        want.resize(253, b'a');
        want.push(b'"');
        assert_eq!(l, want);
        assert!(!truncated);
    }

    #[test]
    fn an_escape_is_cut_inside_its_sequence() {
        // epicsString.c:132: OUT counts every byte and stores while there is
        // room, so a cut can split "\n" after its backslash.
        let mut d = put("pvx", DbfCode::String, string(b""), string(b""));
        d.new_value = Value([b'\n'; MAX_ARRAY_SIZE_BYTES]);
        d.new_value.0[300] = 0;
        let v = Value::default();
        let (l, truncated) = log_msg(&d.old_value, &d, 0, &v, &v, 1, b"T").unwrap();
        // "T h u pvx new=" is 14 bytes: the escape gets 255-14-2-1 = 238
        // bytes of the 600 it needs, 119 pairs.
        let mut want = b"T h u pvx new=\"".to_vec();
        want.extend(b"\\n".repeat(119));
        want.push(b'"');
        assert_eq!(l.len(), 254);
        assert_eq!(l, want);
        assert!(truncated);

        let mut d = put("pvxy", DbfCode::String, string(b""), string(b""));
        d.new_value = Value([b'\n'; MAX_ARRAY_SIZE_BYTES]);
        d.new_value.0[300] = 0;
        let (l, _) = log_msg(&d.old_value, &d, 0, &v, &v, 1, b"T").unwrap();
        let mut want = b"T h u pvxy new=\"".to_vec();
        want.extend(b"\\n".repeat(118));
        want.extend(b"\\\"");
        assert_eq!(l, want);
    }

    #[test]
    fn a_burst_of_one_pv_logs_once_with_its_range() {
        let total = AtomicI32::new(0);
        let at = |old, new| put("A", DbfCode::Double, double(old), double(new));
        let mut b = Burst::new(at(0.0, 1.0));
        assert_eq!(b.next(at(1.0, 5.0), 0, &total, b"T"), None);
        assert_eq!(b.next(at(5.0, 3.0), 0, &total, b"T"), None);
        // caPutLogTask.c:272-279: the timeout logs the first old value and
        // the burst's range.
        let (l, _) = b.timeout(0, b"T").unwrap();
        assert_eq!(l, b"T h u A new=3 old=0 min=1 max=5");
        assert_eq!(b.timeout(0, b"T"), None);
        // :295-302: after a log, the next put of the PV starts a new burst
        // whose old value is the last one logged.
        assert_eq!(b.next(at(3.0, 7.0), 0, &total, b"T"), None);
        let (l, _) = b.timeout(0, b"T").unwrap();
        assert_eq!(l, b"T h u A new=7 old=3");
        // :293: only a put of the same PV is counted.
        assert_eq!(total.load(Ordering::Relaxed), 3);
    }

    #[test]
    fn another_pv_logs_the_pending_put_at_once() {
        let total = AtomicI32::new(0);
        let mut b = Burst::new(put("A", DbfCode::Double, double(0.0), double(1.0)));
        // caPutLogTask.c:318-321.
        let (l, _) = b
            .next(
                put("BB", DbfCode::Long, Value::default(), Value::default()),
                1,
                &total,
                b"T",
            )
            .unwrap();
        assert_eq!(l, b"T h u A new=1 old=0");
        let (l, _) = b.timeout(1, b"T").unwrap();
        assert_eq!(l, b"T h u BB new=0 old=0");
        assert_eq!(total.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn names_that_differ_in_case_are_two_pvs() {
        // PV names are case-sensitive, so `RING:X` is another PV.
        let total = AtomicI32::new(0);
        let mut b = Burst::new(put("ring:x", DbfCode::Double, double(0.0), double(1.0)));
        let (l, _) = b
            .next(
                put("RING:X", DbfCode::Double, double(1.0), double(2.0)),
                0,
                &total,
                b"T",
            )
            .unwrap();
        assert_eq!(l, b"T h u ring:x new=1 old=0");
        assert_eq!(total.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn no_filter_logs_every_put_of_one_pv() {
        // caPutLogTask.c:283: AllNoFilter takes the different-PV branch.
        let total = AtomicI32::new(0);
        let at = |old, new| put("A", DbfCode::Double, double(old), double(new));
        let mut b = Burst::new(at(0.0, 1.0));
        let (l, _) = b.next(at(1.0, 2.0), 2, &total, b"T").unwrap();
        assert_eq!(l, b"T h u A new=1 old=0");
        let (l, _) = b.next(at(2.0, 2.0), 2, &total, b"T").unwrap();
        assert_eq!(l, b"T h u A new=2 old=1");
        assert_eq!(total.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn a_string_burst_keeps_no_count_and_compares_its_last_put() {
        let total = AtomicI32::new(0);
        let at = |old: &[u8], new: &[u8]| put("S", DbfCode::String, string(old), string(new));
        let mut b = Burst::new(at(b"a", b"b"));
        assert_eq!(b.next(at(b"b", b"b"), 0, &total, b"T"), None);
        // :304-308: no burst for a string, so log_msg's on-change test runs
        // on the last put, which changed nothing.
        assert_eq!(b.timeout(0, b"T"), None);
        let mut b = Burst::new(at(b"a", b"b"));
        assert_eq!(b.next(at(b"b", b"c"), 0, &total, b"T"), None);
        let (l, _) = b.timeout(0, b"T").unwrap();
        assert_eq!(l, br#"T h u S new="c" old="a""#);
    }

    #[test]
    fn show_names_the_mode() {
        static CLIENTS: Clients = Clients::new();
        let task = Task::new(&CLIENTS);
        // caPutLogTask.c:184-192; the config starts at 0.
        assert_eq!(
            task.show_text(),
            "caPutLog mode: 0 = default (on change, squash bursts)\ncaPutLog Total Count: 0\n"
        );
        task.shared.config.store(7, Ordering::Relaxed);
        assert!(task.show_text().starts_with("caPutLog mode: 7 = invalid\n"));
    }

    /// `dbNameToAddr` resolves a record's field only (`caPutLogTask.c:154-160`),
    /// so a PV no record holds is refused once, at the start.
    #[epics_base_rs::epics_test]
    async fn a_log_pv_no_record_holds_is_refused_at_the_start() {
        if own_process::rerun_with_env(&[("EPICS_AS_PUT_LOG_PV", Some("CPL:SPV"))]) {
            return;
        }
        use epics_base_rs::server::access_security::parse_acf;

        let errlog = crate::put_log::tests::errlog_lines();
        let db = PvDatabase::new();
        db.add_pv("CPL:SPV", EpicsValue::CharArray(vec![0; 64].into()))
            .await
            .unwrap();
        db.acf().store(Some(Arc::new(
            parse_acf("ASG(DEFAULT) { RULE(1, WRITE, TRAPWRITE) }").unwrap(),
        )));
        let clients: &'static Clients = Box::leak(Box::new(Clients::new()));
        let task = Arc::new(Task::new(clients));
        let starter = Arc::clone(&task);
        let db2 = db.clone();
        let status = std::thread::spawn(move || starter.start(CA_PUT_LOG_ALL, 0.01, &db2))
            .join()
            .unwrap();
        assert_eq!(status, CA_PUT_LOG_SUCCESS);
        assert!(lock(&task.shared.log_pv).is_none());
        let stopper = Arc::clone(&task);
        std::thread::spawn(move || stopper.stop()).join().unwrap();
        epics_libcom_rs::runtime::log::errlog_flush();
        assert_eq!(
            errlog.lock().unwrap().as_str(),
            "sevr=major caPutLog: PV for CA Put Logging not found, logging to PV disabled\n"
        );
    }

    #[epics_base_rs::epics_test]
    async fn a_started_task_writes_each_line_to_the_servers_and_the_pv() {
        if own_process::rerun_with_env(&[("EPICS_AS_PUT_LOG_PV", Some("CPL:LOG"))]) {
            return;
        }
        use epics_base_rs::server::access_security::parse_acf;
        use std::io::{BufRead, BufReader};

        let server = std::net::TcpListener::bind("127.0.0.1:0").expect("bind");
        let port = server.local_addr().expect("addr").port();
        let clients: &'static Clients = Box::leak(Box::new(Clients::new()));
        assert_eq!(
            clients.init(Some(format!("127.0.0.1:{port}").as_bytes())),
            0
        );

        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .db_string(
                r#"record(waveform, "CPL:LOG") { field(FTVL, "CHAR") field(NELM, "256") }"#,
                &Default::default(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        db.acf().store(Some(Arc::new(
            parse_acf("ASG(DEFAULT) { RULE(1, WRITE, TRAPWRITE) }").unwrap(),
        )));
        let task = Arc::new(Task::new(clients));
        // From a thread with no runtime entered, as iocsh starts it.
        let starter = Arc::clone(&task);
        let db2 = db.clone();
        let status = std::thread::spawn(move || starter.start(CA_PUT_LOG_ALL, 0.01, &db2))
            .join()
            .unwrap();
        assert_eq!(status, CA_PUT_LOG_SUCCESS);
        task.set_time_fmt(Some(b"T"));
        task.send(put("REC", DbfCode::Double, double(1.0), double(2.5)));

        let (s, _) = server.accept().expect("accept");
        s.set_read_timeout(Some(fact_budget::FACT_BUDGET)).unwrap();
        let mut got = Vec::new();
        BufReader::new(s).read_until(b'\n', &mut got).unwrap();
        assert_eq!(got, b"T h u REC new=2.5 old=1\n");

        // The PV is written after the servers; the stop joins the thread,
        // which writes it before it looks at the config again.
        let stopper = Arc::clone(&task);
        std::thread::spawn(move || stopper.stop()).join().unwrap();
        let EpicsValue::CharArray(chars) = db.get_pv("CPL:LOG").unwrap() else {
            panic!("CPL:LOG is a char waveform");
        };
        let text = chars
            .iter()
            .take_while(|&&c| c != 0)
            .copied()
            .collect::<Vec<_>>();
        assert_eq!(text, b"T h u REC new=2.5 old=1");
    }

    /// A started task whose log PV's processing calls `on_put` with it and
    /// its database. The PV's processing runs on the `caPutLog` thread.
    async fn task_whose_log_pv_calls(
        on_put: impl Fn(&Task, &PvDatabase) + Send + Sync + 'static,
    ) -> (Arc<Task>, Arc<PvDatabase>) {
        let clients: &'static Clients = Box::leak(Box::new(Clients::new()));
        let task = Arc::new(Task::new(clients));
        let ioc = Arc::new(std::sync::OnceLock::<Arc<PvDatabase>>::new());
        let (called, its_ioc) = (Arc::clone(&task), Arc::clone(&ioc));
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .register_subroutine("onPut", move |_| {
                on_put(&called, its_ioc.get().expect("started after"));
                Ok(0)
            })
            .db_string(
                r#"record(waveform, "CPL:LOG") {
                       field(FTVL, "CHAR") field(NELM, "256") field(FLNK, "CPL:SUB")
                   }
                   record(sub, "CPL:SUB") { field(SNAM, "onPut") }"#,
                &Default::default(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        db.acf().store(Some(Arc::new(
            epics_base_rs::server::access_security::parse_acf(
                "ASG(DEFAULT) { RULE(1, WRITE, TRAPWRITE) }",
            )
            .unwrap(),
        )));
        let _ = ioc.set(db.clone());
        let starter = Arc::clone(&task);
        let db2 = db.clone();
        let status = std::thread::spawn(move || starter.start(CA_PUT_LOG_ALL, 0.01, &db2))
            .join()
            .unwrap();
        assert_eq!(status, CA_PUT_LOG_SUCCESS);
        (task, db)
    }

    /// The log PV's processing may exit the IOC, this stop with it.
    #[epics_base_rs::epics_test]
    async fn the_log_pvs_processing_stops_the_task() {
        if own_process::rerun_with_env(&[("EPICS_AS_PUT_LOG_PV", Some("CPL:LOG"))]) {
            return;
        }
        let (tx, rx) = std::sync::mpsc::channel();
        let (task, _db) = task_whose_log_pv_calls(move |task, _| {
            task.stop();
            let _ = tx.send(());
        })
        .await;
        task.send(put("REC", DbfCode::Double, double(1.0), double(2.5)));
        rx.recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the stop returned to the record");
    }

    /// `caPutLogReconf` from the log PV's processing returns to it.
    #[epics_base_rs::epics_test]
    async fn the_log_pvs_processing_reconfigures_the_task() {
        if own_process::rerun_with_env(&[("EPICS_AS_PUT_LOG_PV", Some("CPL:LOG"))]) {
            return;
        }
        let (tx, rx) = std::sync::mpsc::channel();
        let (task, _db) = task_whose_log_pv_calls(move |task, db| {
            let _ = tx.send(task.start(CA_PUT_LOG_ALL, 0.01, db));
        })
        .await;
        task.send(put("REC", DbfCode::Double, double(1.0), double(2.5)));
        assert_eq!(
            rx.recv_timeout(fact_budget::FACT_BUDGET),
            Ok(CA_PUT_LOG_SUCCESS)
        );
    }

    /// Boundary: stopped and started before the processing returns. The
    /// stopped thread ends, and the new one logs the next put.
    #[epics_base_rs::epics_test]
    async fn the_log_pvs_processing_restarts_the_task() {
        if own_process::rerun_with_env(&[("EPICS_AS_PUT_LOG_PV", Some("CPL:LOG"))]) {
            return;
        }
        let (exited, exits) = std::sync::mpsc::channel();
        epics_libcom_rs::runtime::log::errlog_add_listener(move |m| {
            if m.contains("log task exiting") {
                let _ = exited.send(());
            }
        });
        let (tx, rx) = std::sync::mpsc::channel();
        let restarted = AtomicBool::new(false);
        let (task, _db) = task_whose_log_pv_calls(move |task, db| {
            if !restarted.swap(true, Ordering::Relaxed) {
                task.stop();
                assert_eq!(task.start(CA_PUT_LOG_ALL, 0.01, db), CA_PUT_LOG_SUCCESS);
            }
            let _ = tx.send(());
        })
        .await;
        task.send(put("REC", DbfCode::Double, double(1.0), double(2.5)));
        rx.recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the restart returned to the record");
        exits
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the stopped thread ended");
        task.send(put("REC", DbfCode::Double, double(2.5), double(3.5)));
        rx.recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the new thread logs the next put");
    }

    /// A second task, for a test to let time pass by: what it writes takes
    /// at least a burst timeout a line.
    async fn another_task() -> (impl Fn() + Send + Sync, Arc<PvDatabase>) {
        let (tx, written) = std::sync::mpsc::channel();
        let written = Mutex::new(written);
        let (task, db) = task_whose_log_pv_calls(move |_, _| {
            let _ = tx.send(());
        })
        .await;
        let writes_20_lines = move || {
            for _ in 0..20 {
                task.send(put("REC", DbfCode::Double, double(1.0), double(2.5)));
                lock(&written)
                    .recv_timeout(fact_budget::FACT_BUDGET)
                    .expect("the other task writes");
            }
        };
        (writes_20_lines, db)
    }

    /// Boundary: the same with the new thread stopped too before the
    /// processing returns, when it has had time to want the log PV.
    #[epics_base_rs::epics_test]
    async fn the_log_pvs_processing_stops_the_task_it_restarted() {
        if own_process::rerun_with_env(&[("EPICS_AS_PUT_LOG_PV", Some("CPL:LOG"))]) {
            return;
        }
        let (another_writes, _another_db) = another_task().await;
        let (tx, rx) = std::sync::mpsc::channel();
        let (task, _db) = task_whose_log_pv_calls(move |task, db| {
            task.stop();
            assert_eq!(task.start(CA_PUT_LOG_ALL, 0.01, db), CA_PUT_LOG_SUCCESS);
            task.send(put("REC", DbfCode::Double, double(2.5), double(3.5)));
            another_writes();
            task.stop();
            let _ = tx.send(());
        })
        .await;
        task.send(put("REC", DbfCode::Double, double(1.0), double(2.5)));
        rx.recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the second stop returned to the record");
    }

    /// Boundary: a start beside a stop that is still waiting for its worker.
    /// The one started takes no put before that worker has written its last
    /// line.
    #[epics_base_rs::epics_test]
    async fn a_task_started_beside_a_stop_writes_after_the_one_stopped() {
        if own_process::rerun_with_env(&[("EPICS_AS_PUT_LOG_PV", Some("CPL:LOG"))]) {
            return;
        }
        let (tx, first) = std::sync::mpsc::channel();
        let (go, wait) = std::sync::mpsc::channel::<()>();
        let wait = Mutex::new(wait);
        let (task, db) = task_whose_log_pv_calls(move |_, _| {
            let _ = tx.send(());
            let _ = lock(&wait).recv();
        })
        .await;
        let (another_writes, _another_db) = another_task().await;
        task.send(put("REC", DbfCode::Double, double(1.0), double(2.5)));
        first
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the first line is written");

        let stopper = Arc::clone(&task);
        let stop = std::thread::spawn(move || stopper.stop());
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while lock(&task.shared.worker).is_some() {
            assert!(std::time::Instant::now() < deadline, "never stopped");
            std::thread::yield_now();
        }
        let queue = task.shared.queue.get().expect("started");
        let next = || put("REC", DbfCode::Double, double(2.5), double(3.5));
        while queue.try_send(next()).is_ok() {}
        let starter = Arc::clone(&task);
        let status = std::thread::spawn(move || starter.start(CA_PUT_LOG_ALL, 0.01, &db))
            .join()
            .unwrap();
        assert_eq!(status, CA_PUT_LOG_SUCCESS);
        another_writes();
        assert!(queue.try_send(next()).is_err(), "a put was taken");

        drop(go);
        stop.join().unwrap();
        first
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the one started writes");
    }

    /// Boundary: a third start beside two stops. The second worker, told to
    /// stop before it had its turn, has it before the third, which runs on.
    #[epics_base_rs::epics_test]
    async fn a_stop_does_not_wait_for_a_worker_started_after_it() {
        if own_process::rerun_with_env(&[("EPICS_AS_PUT_LOG_PV", Some("CPL:LOG"))]) {
            return;
        }
        let (tx, first) = std::sync::mpsc::channel();
        let (go, wait) = std::sync::mpsc::channel::<()>();
        let wait = Mutex::new(wait);
        let (task, db) = task_whose_log_pv_calls(move |_, _| {
            let _ = tx.send(());
            let _ = lock(&wait).recv();
        })
        .await;
        task.send(put("REC", DbfCode::Double, double(1.0), double(2.5)));
        first
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the first line is written");
        let stopped = || {
            let (tx, stopped) = std::sync::mpsc::channel();
            let stopper = Arc::clone(&task);
            std::thread::spawn(move || {
                stopper.stop();
                let _ = tx.send(());
            });
            let deadline =
                epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while lock(&task.shared.worker).is_some() {
                assert!(std::time::Instant::now() < deadline, "never stopped");
                std::thread::yield_now();
            }
            stopped
        };
        let one = stopped();
        assert_eq!(task.start(CA_PUT_LOG_ALL, 0.01, &db), CA_PUT_LOG_SUCCESS);
        let two = stopped();
        assert_eq!(task.start(CA_PUT_LOG_ALL, 0.01, &db), CA_PUT_LOG_SUCCESS);
        drop(go);
        for stop in [one, two] {
            stop.recv_timeout(fact_budget::FACT_BUDGET)
                .expect("the stop returned");
        }
        assert!(task.is_running());
    }

    /// `dbPutField(pcaPutLogPV, DBR_CHAR, msg, len+1)` (`caPutLogTask.c:358`)
    /// into an lso VAL, which `cvt_dbaddr` makes a one-element `DBF_STRING`
    /// (`lsoRecord.c:183-186`): `dbPut` clamps the request to that element and
    /// `putCharString` stores the line's first char as its decimal.
    #[epics_base_rs::epics_test]
    async fn a_long_string_log_pv_stores_the_first_chars_decimal() {
        if own_process::rerun_with_env(&[("EPICS_AS_PUT_LOG_PV", Some("CPL:LSO"))]) {
            return;
        }
        use epics_base_rs::server::access_security::parse_acf;

        let clients: &'static Clients = Box::leak(Box::new(Clients::new()));
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .db_string(
                r#"record(lso, "CPL:LSO") { field(SIZV, "128") }"#,
                &Default::default(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        db.acf().store(Some(Arc::new(
            parse_acf("ASG(DEFAULT) { RULE(1, WRITE, TRAPWRITE) }").unwrap(),
        )));
        let task = Arc::new(Task::new(clients));
        let starter = Arc::clone(&task);
        let db2 = db.clone();
        let status = std::thread::spawn(move || starter.start(CA_PUT_LOG_ALL, 0.01, &db2))
            .join()
            .unwrap();
        assert_eq!(status, CA_PUT_LOG_SUCCESS);
        task.set_time_fmt(Some(b"T"));
        task.send(put("REC", DbfCode::Double, double(1.0), double(2.5)));
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while db.get_pv("CPL:LSO.LEN").unwrap() == EpicsValue::ULong(0) {
            assert!(
                std::time::Instant::now() < deadline,
                "the log PV was never written"
            );
            std::thread::yield_now();
        }

        let stopper = Arc::clone(&task);
        std::thread::spawn(move || stopper.stop()).join().unwrap();
        assert_eq!(
            (
                db.get_pv("CPL:LSO").unwrap(),
                db.get_pv("CPL:LSO.LEN").unwrap()
            ),
            (
                EpicsValue::CharArray(b"84\0".to_vec().into()),
                EpicsValue::ULong(3)
            )
        );
    }
}
