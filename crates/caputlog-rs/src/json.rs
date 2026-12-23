//! C `caPutJsonLogTask.cpp`: the JSON put logger, which logs each put as one
//! yajl-generated object to its own servers and an optional PV.

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, OnceLock};
use std::thread::JoinHandle;

use epics_base_rs::server::builtin_devices::timestamp::epics_time_to_strftime_in;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::types::{DbfCode, EpicsValue, PvString};
use epics_libcom_rs::cfmt::CFloat;
use epics_libcom_rs::epics_println;
use epics_libcom_rs::runtime::exit::at_exit;
use epics_libcom_rs::runtime::log::{ErrlogSevEnum, errlog_sev_printf};
use epics_libcom_rs::runtime::stdio::stdout_bytes;
use epics_libcom_rs::runtime::time::duration_from_secs;

use crate::client::{Added, Clients, stderr_line, tokens};
use crate::listener::PutLogAs;
use crate::queue::MessageQueue;
use crate::task::{LogData, MAX_ARRAY_SIZE_BYTES, MAX_STRING_SIZE, Value, is_dbr_numeric};
use crate::{
    CA_PUT_LOG_ALL, CA_PUT_LOG_ALL_NO_FILTER, CA_PUT_LOG_ERROR, CA_PUT_LOG_NONE,
    CA_PUT_LOG_ON_CHANGE, CA_PUT_LOG_SUCCESS,
};

/// C `caPutLogJsonMsgQueueSize` (`caPutJsonLogTask.cpp:52`), read when the
/// logger is made.
pub static CA_PUT_LOG_JSON_MSG_QUEUE_SIZE: AtomicI32 = AtomicI32::new(1000);

/// C `EPICS_CA_JSON_PUT_LOG_ADDR` (`caPutJsonLogTask.cpp:53`), default empty.
pub const EPICS_CA_JSON_PUT_LOG_ADDR: &str = "EPICS_CA_JSON_PUT_LOG_ADDR";

/// The PV `configurePvLogging` reads (`caPutJsonLogTask.cpp:302`).
pub const EPICS_AS_PUT_JSON_LOG_PV: &str = "EPICS_AS_PUT_JSON_LOG_PV";

/// C `DEFAULT_BURST_TIMEOUT` (`caPutLogTask.h:16`).
const DEFAULT_BURST_TIMEOUT: f64 = 5.0;

/// `interBufferSize` (`caPutJsonLogTask.cpp:456-458`).
const INTER_BUFFER_SIZE: usize = MAX_ARRAY_SIZE_BYTES + 1;

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

/// The states of a yajl generator (`yajl_gen.c`'s `yajl_gen_state`).
#[derive(Clone, Copy, PartialEq)]
enum GenState {
    Start,
    MapStart,
    MapKey,
    MapVal,
    ArrayStart,
    InArray,
    Complete,
}

/// A yajl status other than `yajl_gen_status_ok`.
#[derive(Debug)]
pub(crate) struct GenError;

/// `yajl_gen` with no flags, as `buildJsonMsg` allocates it: no spaces, no
/// solidus escape, no UTF-8 check (`yajl_gen.c`).
struct Gen {
    out: Vec<u8>,
    states: Vec<GenState>,
}

impl Gen {
    fn new() -> Self {
        Self {
            out: Vec::new(),
            states: vec![GenState::Start],
        }
    }

    fn top(&mut self) -> &mut GenState {
        self.states.last_mut().expect("depth 0 is never popped")
    }

    /// `ENSURE_VALID_STATE`.
    fn valid(&mut self) -> Result<(), GenError> {
        match *self.top() {
            GenState::Complete => Err(GenError),
            _ => Ok(()),
        }
    }

    /// `ENSURE_NOT_KEY`.
    fn not_key(&mut self) -> Result<(), GenError> {
        match *self.top() {
            GenState::MapKey | GenState::MapStart => Err(GenError),
            _ => Ok(()),
        }
    }

    /// `INSERT_SEP`.
    fn sep(&mut self) {
        match *self.top() {
            GenState::MapKey | GenState::InArray => self.out.push(b','),
            GenState::MapVal => self.out.push(b':'),
            _ => {}
        }
    }

    /// `APPENDED_ATOM`.
    fn appended(&mut self) {
        let top = self.top();
        *top = match *top {
            GenState::Start => GenState::Complete,
            GenState::MapStart | GenState::MapKey => GenState::MapVal,
            GenState::ArrayStart => GenState::InArray,
            GenState::MapVal => GenState::MapKey,
            s => s,
        };
    }

    fn open(&mut self, state: GenState, c: u8) -> Result<(), GenError> {
        self.valid()?;
        self.not_key()?;
        self.sep();
        self.states.push(state);
        self.out.push(c);
        Ok(())
    }

    fn close(&mut self, c: u8) -> Result<(), GenError> {
        self.valid()?;
        if self.states.len() > 1 {
            self.states.pop();
        }
        self.appended();
        self.out.push(c);
        Ok(())
    }

    fn map_open(&mut self) -> Result<(), GenError> {
        self.open(GenState::MapStart, b'{')
    }

    fn map_close(&mut self) -> Result<(), GenError> {
        self.close(b'}')
    }

    fn array_open(&mut self) -> Result<(), GenError> {
        self.open(GenState::ArrayStart, b'[')
    }

    fn array_close(&mut self) -> Result<(), GenError> {
        self.close(b']')
    }

    /// `yajl_gen_string`: a key in a key's place, else a value.
    fn string(&mut self, s: &[u8]) -> Result<(), GenError> {
        self.valid()?;
        self.sep();
        self.out.push(b'"');
        encode(&mut self.out, s);
        self.out.push(b'"');
        self.appended();
        Ok(())
    }

    /// `yajl_gen_number`: the text as given.
    fn number(&mut self, s: &[u8]) -> Result<(), GenError> {
        self.valid()?;
        self.not_key()?;
        self.sep();
        self.out.extend_from_slice(s);
        self.appended();
        Ok(())
    }

    /// `yajl_gen_integer`: `"%lld"`.
    fn integer(&mut self, n: i64) -> Result<(), GenError> {
        self.number(n.to_string().as_bytes())
    }
}

/// C `yajl_string_encode` (`yajl_encode.c:30-92`) for JSON, not JSON5.
fn encode(out: &mut Vec<u8>, s: &[u8]) {
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    for &c in s {
        match c {
            b'\r' => out.extend_from_slice(b"\\r"),
            b'\n' => out.extend_from_slice(b"\\n"),
            b'\\' => out.extend_from_slice(b"\\\\"),
            b'"' => out.extend_from_slice(b"\\\""),
            0x0c => out.extend_from_slice(b"\\f"),
            0x08 => out.extend_from_slice(b"\\b"),
            b'\t' => out.extend_from_slice(b"\\t"),
            c if c < 32 => {
                out.extend_from_slice(b"\\u00");
                out.push(HEX[usize::from(c >> 4)]);
                out.push(HEX[usize::from(c & 0x0f)]);
            }
            c => out.push(c),
        }
    }
}

/// C `dbValueSize` of a `DBR` type.
fn value_size(t: DbfCode) -> usize {
    match t {
        DbfCode::String => MAX_STRING_SIZE,
        DbfCode::Char | DbfCode::UChar => 1,
        DbfCode::Short | DbfCode::UShort | DbfCode::Enum => 2,
        DbfCode::Long | DbfCode::ULong | DbfCode::Float => 4,
        _ => 8,
    }
}

/// The C string of element `i` of a `DBR_STRING` array.
fn string_at(v: &Value, i: usize) -> &[u8] {
    if i * MAX_STRING_SIZE >= MAX_ARRAY_SIZE_BYTES {
        return &[];
    }
    v.c_str(i * MAX_STRING_SIZE)
}

/// Whether element `i` of type `t` lies inside `VALUE`.
fn in_value(t: DbfCode, i: usize) -> bool {
    (i + 1) * value_size(t) <= MAX_ARRAY_SIZE_BYTES
}

/// C `fieldVal2Str` (`caPutJsonLogTask.cpp:835-877`) into its
/// `interBuffer`: at most 400 bytes.
fn field_val_to_str(v: &Value, t: DbfCode, i: usize) -> Vec<u8> {
    if t != DbfCode::Char && !in_value(t, i) {
        return Vec::new();
    }
    let mut s = match t {
        DbfCode::Char => return v.c_str(0).to_vec(),
        DbfCode::String => {
            let s = string_at(v, i);
            return s[..s.len().min(INTER_BUFFER_SIZE - 1)].to_vec();
        }
        DbfCode::UChar => v.u8_at(i).to_string(),
        DbfCode::Short => v.i16_at(i).to_string(),
        DbfCode::UShort | DbfCode::Enum => v.u16_at(i).to_string(),
        DbfCode::Long => v.i32_at(i).to_string(),
        DbfCode::ULong => v.u32_at(i).to_string(),
        DbfCode::Int64 => v.i64_at(i).to_string(),
        DbfCode::UInt64 => v.u64_at(i).to_string(),
        DbfCode::Float => format!("{:.8}", CFloat(f64::from(v.f32_at(i))).g()),
        DbfCode::Double => format!("{:.17}", CFloat(v.f64_at(i)).g()),
        _ => return Vec::new(),
    }
    .into_bytes();
    // :871-875: a float that prints as an integer gets ".0".
    if matches!(t, DbfCode::Float | DbfCode::Double)
        && !s.is_empty()
        && s.iter().all(|c| b"0123456789-".contains(c))
        && s.len() < INTER_BUFFER_SIZE - 2
    {
        s.extend_from_slice(b".0");
    }
    s
}

/// C `testForSpecialValues` (`caPutJsonLogTask.cpp:879-898`), as the JSON
/// string `buildJsonMsg` writes for it.
fn special(v: &Value, t: DbfCode, i: usize) -> Option<&'static [u8]> {
    let d = match t {
        DbfCode::Float if in_value(t, i) => f64::from(v.f32_at(i)),
        DbfCode::Double if in_value(t, i) => v.f64_at(i),
        _ => return None,
    };
    if d.is_nan() {
        Some(b"Nan")
    } else if d.is_infinite() && d > 0.0 {
        Some(b"Infinity")
    } else if d.is_infinite() {
        Some(b"-Infinity")
    } else {
        None
    }
}

/// C `compareValues` (`caPutJsonLogTask.cpp:815-833`).
fn compare_values(d: &LogData) -> bool {
    if d.is_array && d.old_log_size != d.new_log_size {
        return false;
    }
    let size = if d.is_array {
        d.old_log_size.max(0) as usize
    } else {
        1
    };
    if d.dbr_type == DbfCode::String {
        let slot = |v: &Value, i: usize| -> Vec<u8> {
            let s = string_at(v, i);
            s[..s.len().min(MAX_STRING_SIZE)].to_vec()
        };
        (0..size).all(|i| slot(&d.old_value, i) == slot(&d.new_value, i))
    } else {
        let n = (size * value_size(d.dbr_type)).min(MAX_ARRAY_SIZE_BYTES);
        d.old_value.0[..n] == d.new_value.0[..n]
    }
}

/// One side of the put, `new` or `old`.
fn values(g: &mut Gen, v: &Value, d: &LogData, log_size: i64) -> Result<(), GenError> {
    if d.dbr_type == DbfCode::Char {
        return g.string(&field_val_to_str(v, DbfCode::Char, 0));
    }
    for i in 0..log_size.max(0) as usize {
        if let Some(text) = special(v, d.dbr_type, i) {
            g.string(text)?;
        } else if d.dbr_type == DbfCode::String {
            g.string(&field_val_to_str(v, d.dbr_type, i))?;
        } else {
            g.number(&field_val_to_str(v, d.dbr_type, i))?;
        }
    }
    Ok(())
}

/// C `buildJsonMsg` (`caPutJsonLogTask.cpp:449-700`) up to the generated
/// object: `None` where on-change logging skips an unchanged put.
pub(crate) fn build_json(
    old: &Value,
    d: &LogData,
    burst: i32,
    min: &Value,
    max: &Value,
    config: i32,
    metadata: &BTreeMap<Vec<u8>, Vec<u8>>,
) -> Result<Option<Vec<u8>>, GenError> {
    if config == CA_PUT_LOG_ON_CHANGE && burst == 0 && compare_values(d) {
        return Ok(None);
    }
    let mut g = Gen::new();
    g.map_open()?;
    g.string(b"date")?;
    g.string(epics_time_to_strftime_in(INTER_BUFFER_SIZE, "%Y-%m-%d", d.new_time).as_bytes())?;
    g.string(b"time")?;
    g.string(epics_time_to_strftime_in(INTER_BUFFER_SIZE, "%H:%M:%S.%03f", d.new_time).as_bytes())?;
    g.string(b"host")?;
    g.string(&d.hostid)?;
    g.string(b"user")?;
    g.string(&d.userid)?;
    for (k, v) in metadata {
        g.string(k)?;
        g.string(v)?;
    }
    g.string(b"pv")?;
    g.string(&d.pv_name)?;

    g.string(b"new")?;
    if d.is_array {
        g.array_open()?;
    }
    values(&mut g, &d.new_value, d, d.new_log_size)?;
    if d.is_array {
        g.array_close()?;
        g.string(b"new-size")?;
        g.integer(d.new_size)?;
    }

    g.string(b"old")?;
    if d.is_array {
        g.array_open()?;
    }
    values(&mut g, old, d, d.old_log_size)?;
    if d.is_array {
        g.array_close()?;
        g.string(b"old-size")?;
        g.integer(d.old_size)?;
    }

    if burst != 0 && is_dbr_numeric(d.dbr_type) && !d.is_array {
        g.string(b"min")?;
        g.number(&field_val_to_str(min, d.dbr_type, 0))?;
        g.string(b"max")?;
        g.number(&field_val_to_str(max, d.dbr_type, 0))?;
        g.string(b"burst")?;
        g.integer(i64::from(burst))?;
    }
    g.map_close()?;
    Ok(Some(g.out))
}

/// `std::min` and `std::max` of element 0, as `calculateMin` and
/// `calculateMax` call them (`caPutJsonLogTask.cpp:735-813`).
fn min_max(res: &mut Value, a: &Value, b: &Value, t: DbfCode, max: bool) {
    macro_rules! pick {
        ($get:ident, $set:ident) => {{
            let (a, b) = (a.$get(0), b.$get(0));
            // std::max(a, b) is (a < b) ? b : a; std::min(a, b) is (b < a) ? b : a.
            let v = if max {
                if a < b { b } else { a }
            } else if b < a {
                b
            } else {
                a
            };
            res.$set(0, v)
        }};
    }
    match t {
        DbfCode::Char => pick!(i8_at, set_i8),
        DbfCode::UChar => pick!(u8_at, set_u8),
        DbfCode::Short => pick!(i16_at, set_i16),
        DbfCode::UShort | DbfCode::Enum => pick!(u16_at, set_u16),
        DbfCode::Long => pick!(i32_at, set_i32),
        DbfCode::ULong => pick!(u32_at, set_u32),
        DbfCode::Int64 => pick!(i64_at, set_i64),
        DbfCode::UInt64 => pick!(u64_at, set_u64),
        DbfCode::Float => pick!(f32_at, set_f32),
        DbfCode::Double => pick!(f64_at, set_f64),
        _ => *res = Value::default(),
    }
}

/// The burst state of `caPutJsonLogTask` (`caPutJsonLogTask.cpp:324-428`).
struct Burst {
    current: Box<LogData>,
    old: Value,
    max: Value,
    min: Value,
    sent: bool,
    burst: i32,
}

/// What the logger hands on: `buildJsonMsg`'s inputs at the time it ran.
type Build<'a> = (&'a Value, &'a LogData, i32, &'a Value, &'a Value);

impl Burst {
    fn new(first: Box<LogData>) -> Self {
        let mut s = Self {
            old: first.old_value.clone(),
            max: Value::default(),
            min: Value::default(),
            current: first,
            sent: false,
            burst: 0,
        };
        // :339-342.
        if s.current.new_size > 0 && s.current.dbr_type != DbfCode::Char {
            s.max = s.current.new_value.clone();
            s.min = s.current.new_value.clone();
        }
        s
    }

    /// :358-366.
    fn timeout(&mut self, log: impl FnOnce(Build<'_>)) {
        if !self.sent {
            log((&self.old, &self.current, self.burst, &self.min, &self.max));
            self.old = self.current.new_value.clone();
            self.sent = true;
            self.burst = 0;
        }
    }

    /// :374-424.
    fn next(
        &mut self,
        next: Box<LogData>,
        config: i32,
        total: &AtomicI32,
        log: impl FnOnce(Build<'_>),
    ) {
        if next.pfield == self.current.pfield
            && config != CA_PUT_LOG_ALL_NO_FILTER
            && self.current.dbr_type != DbfCode::Char
        {
            self.current = next;
            total.fetch_add(1, Ordering::Relaxed);
            if self.sent {
                self.max = self.current.new_value.clone();
                self.min = self.current.new_value.clone();
                self.sent = false;
                self.burst = 0;
            } else if is_dbr_numeric(self.current.dbr_type) && self.current.new_size == 1 {
                self.burst += 1;
                let (new, t) = (&self.current.new_value, self.current.dbr_type);
                let (max, min) = (self.max.clone(), self.min.clone());
                min_max(&mut self.max, new, &max, t, true);
                min_max(&mut self.min, new, &min, t, false);
            }
        } else {
            if !self.sent {
                log((&self.old, &self.current, self.burst, &self.min, &self.max));
            }
            self.current = next;
            total.fetch_add(1, Ordering::Relaxed);
            self.old = self.current.old_value.clone();
            self.max = self.current.new_value.clone();
            self.min = self.current.new_value.clone();
            self.sent = false;
            self.burst = 0;
        }
    }
}

/// `pCaPutJsonLogPV`, resolved in its database.
struct LogPv {
    db: PvDatabase,
    record: Vec<u8>,
    field: String,
    /// `field_type == DBR_CHAR`.
    chars: bool,
}

/// C `CaPutJsonLogTask`.
pub struct JsonLog {
    clients: &'static Clients,
    config: AtomicI32,
    /// `burstTimeout`, as `f64` bits.
    burst_timeout: AtomicU64,
    /// C `caPutJsonLogQ`.
    queue: MessageQueue<Box<LogData>>,
    /// `threadId`, never cleared.
    thread: Mutex<Option<JoinHandle<()>>>,
    task_stopper: AtomicBool,
    log_pv: Mutex<Option<Arc<LogPv>>>,
    total_count: AtomicI32,
    metadata: Mutex<BTreeMap<Vec<u8>, Vec<u8>>>,
    listener: PutLogAs,
}

static JSON_CLIENTS: Clients = Clients::new();
static INSTANCE: OnceLock<JsonLog> = OnceLock::new();

/// C `CaPutJsonLogTask::getInstance` (`caPutJsonLogTask.cpp:58-70`): `None`
/// while [`CA_PUT_LOG_JSON_MSG_QUEUE_SIZE`] makes no queue.
pub fn json_log() -> Option<&'static JsonLog> {
    if let Some(log) = INSTANCE.get() {
        return Some(log);
    }
    let Some(log) = JsonLog::new(&JSON_CLIENTS) else {
        errlog_sev_printf(
            ErrlogSevEnum::Major,
            "caPutJsonLog: Failed to construct CA put JSON logger\n",
        );
        return None;
    };
    Some(INSTANCE.get_or_init(|| log))
}

fn queue_capacity(size: i32) -> usize {
    size as u32 as usize
}

impl JsonLog {
    /// A logger writing to `clients`, with a queue of
    /// [`CA_PUT_LOG_JSON_MSG_QUEUE_SIZE`] puts, read as the `unsigned int`
    /// capacity C's `epicsMessageQueue` takes, so -1 asks for 4294967295;
    /// `None` where `epicsMessageQueueCreate` makes no queue of that size.
    pub fn new(clients: &'static Clients) -> Option<Self> {
        let queue = MessageQueue::new(queue_capacity(
            CA_PUT_LOG_JSON_MSG_QUEUE_SIZE.load(Ordering::Relaxed),
        ))?;
        Some(Self {
            clients,
            config: AtomicI32::new(CA_PUT_LOG_ON_CHANGE),
            burst_timeout: AtomicU64::new(0f64.to_bits()),
            queue,
            thread: Mutex::new(None),
            task_stopper: AtomicBool::new(false),
            log_pv: Mutex::new(None),
            total_count: AtomicI32::new(0),
            metadata: Mutex::new(BTreeMap::new()),
            listener: PutLogAs::default(),
        })
    }

    /// C `reconfigure` (`caPutJsonLogTask.cpp:94-107`).
    pub fn reconfigure(&self, config: i32, timeout: f64) -> i32 {
        if !(CA_PUT_LOG_NONE..=CA_PUT_LOG_ALL_NO_FILTER).contains(&config) {
            errlog_sev_printf(
                ErrlogSevEnum::Minor,
                "caPutJsonLog: invalid config request, setting to default 'caPutJsonLogAll'\n",
            );
            self.config.store(CA_PUT_LOG_ALL, Ordering::Relaxed);
        } else {
            self.config.store(config, Ordering::Relaxed);
        }
        self.set_burst_timeout(timeout)
    }

    /// C `report` (`caPutJsonLogTask.cpp:109-125`).
    pub fn report(&self, level: i32) -> i32 {
        if self.clients.is_empty() {
            errlog_sev_printf(
                ErrlogSevEnum::Minor,
                "caPutJsonLog: no clients initialised\n",
            );
            return CA_PUT_LOG_ERROR;
        }
        stdout_bytes(&self.clients.show(level as u32));
        epics_println!(
            "caPutJsonLog: Total count = {}",
            self.total_count.load(Ordering::Relaxed)
        );
        CA_PUT_LOG_SUCCESS
    }

    /// C `addMetadata` (`caPutJsonLogTask.cpp:127-138`): no value removes the
    /// property.
    pub fn add_metadata(&self, property: Option<&[u8]>, value: Option<&[u8]>) -> i32 {
        let Some(property) = property else {
            errlog_sev_printf(ErrlogSevEnum::Minor, "caPutJsonLog: NULL key supplied\n");
            return CA_PUT_LOG_ERROR;
        };
        let mut metadata = lock(&self.metadata);
        match value {
            None => {
                metadata.remove(property);
            }
            Some(value) => {
                metadata.insert(property.to_vec(), value.to_vec());
            }
        }
        CA_PUT_LOG_SUCCESS
    }

    /// C `getMetadata`.
    pub fn metadata(&self) -> BTreeMap<Vec<u8>, Vec<u8>> {
        lock(&self.metadata).clone()
    }

    /// C `removeAllMetadata`.
    pub fn remove_all_metadata(&self) {
        lock(&self.metadata).clear();
    }

    /// C `setBurstTimeout` (`caPutJsonLogTask.cpp:287-295`).
    pub fn set_burst_timeout(&self, timeout: f64) -> i32 {
        let timeout = if timeout > 0.0 {
            timeout
        } else {
            DEFAULT_BURST_TIMEOUT
        };
        self.burst_timeout
            .store(timeout.to_bits(), Ordering::Relaxed);
        CA_PUT_LOG_SUCCESS
    }

    /// C `initialize` (`caPutJsonLogTask.cpp:160-217`), on the IOC `db`.
    pub fn initialize(
        &'static self,
        db: &PvDatabase,
        address: Option<&[u8]>,
        config: i32,
        timeout: f64,
    ) -> i32 {
        self.reconfigure(config, timeout);
        if config == CA_PUT_LOG_NONE {
            errlog_sev_printf(ErrlogSevEnum::Info, "caPutJsonLog: disabled\n");
            return CA_PUT_LOG_SUCCESS;
        }
        self.configure_pv_logging(db);

        let env;
        let list = match address {
            Some(a) if !a.is_empty() => Some(a),
            _ => {
                env = epics_libcom_rs::runtime::env::get(EPICS_CA_JSON_PUT_LOG_ADDR)
                    .map(|v| v.to_string_lossy().into_owned().into_bytes());
                env.as_deref().filter(|v| !v.is_empty())
            }
        };
        let Some(list) = list else {
            errlog_sev_printf(
                ErrlogSevEnum::Major,
                "caPutJsonLog: server address not specified\n",
            );
            return CA_PUT_LOG_ERROR;
        };
        for token in tokens(list) {
            self.configure_server_logging(token);
        }
        if self.clients.is_empty() {
            return CA_PUT_LOG_ERROR;
        }

        if lock(&self.thread).is_none() {
            let status = self.start(db);
            if status != CA_PUT_LOG_SUCCESS {
                return status;
            }
            if self
                .listener
                .init(db, move |d| self.add_put_to_queue(d), || {})
                != CA_PUT_LOG_SUCCESS
            {
                errlog_sev_printf(
                    ErrlogSevEnum::Minor,
                    "caPutJsonLog: failed to configure Access security\n",
                );
                return CA_PUT_LOG_ERROR;
            }
            at_exit("caPutJsonLogExit", move || {
                self.stop();
            });
        }
        CA_PUT_LOG_SUCCESS
    }

    /// C `start` (`caPutJsonLogTask.cpp:219-240`).
    fn start(&'static self, db: &PvDatabase) -> i32 {
        if db.acf().load_full().is_none() {
            errlog_sev_printf(
                ErrlogSevEnum::Major,
                "caPutJsonLog: access security disabled, exiting now\n",
            );
            return CA_PUT_LOG_ERROR;
        }
        self.task_stopper.store(false, Ordering::Relaxed);
        match epics_libcom_rs::runtime::task::spawn_dedicated_thread(
            "caPutJsonLog".to_string(),
            epics_libcom_rs::runtime::task::ThreadPriority::Low,
            epics_libcom_rs::runtime::task::StackSizeClass::Small,
            move || self.task(),
        ) {
            Ok(handle) => {
                *lock(&self.thread) = Some(handle);
                CA_PUT_LOG_SUCCESS
            }
            Err(_) => {
                errlog_sev_printf(
                    ErrlogSevEnum::Fatal,
                    "caPutJsonLog: thread creation failed\n",
                );
                CA_PUT_LOG_ERROR
            }
        }
    }

    /// C `stop` (`caPutJsonLogTask.cpp:242-251`): the thread ends at its next
    /// receive.
    pub fn stop(&self) -> i32 {
        self.task_stopper.store(true, Ordering::Relaxed);
        self.listener.stop();
        CA_PUT_LOG_SUCCESS
    }

    /// C `configureServerLogging` (`caPutJsonLogTask.cpp:253-285`).
    fn configure_server_logging(&self, address: &[u8]) -> i32 {
        let shown = String::from_utf8_lossy(address);
        match self.clients.add(address) {
            Added::New => CA_PUT_LOG_SUCCESS,
            Added::Repeated => {
                stderr_line(format!(
                    "caPutJsonLog: address {shown} already configured\n"
                ));
                CA_PUT_LOG_SUCCESS
            }
            Added::BadAddress => {
                errlog_sev_printf(
                    ErrlogSevEnum::Major,
                    "caPutJsonLog: bad address or host name\n",
                );
                CA_PUT_LOG_ERROR
            }
            Added::NoClient => {
                stderr_line(format!("caPutJsonLog: cannot create logClient {shown}\n"));
                CA_PUT_LOG_ERROR
            }
        }
    }

    /// C `configurePvLogging` (`caPutJsonLogTask.cpp:297-322`): an empty
    /// name is a name, which no PV has.
    fn configure_pv_logging(&self, db: &PvDatabase) -> i32 {
        let Some(name) = epics_libcom_rs::runtime::env::get(EPICS_AS_PUT_JSON_LOG_PV) else {
            *lock(&self.log_pv) = None;
            return CA_PUT_LOG_SUCCESS;
        };
        let name = name.to_string_lossy().into_owned();
        let Some(addr) = db.async_handle().name_to_dbaddr(name.as_bytes(), None) else {
            *lock(&self.log_pv) = None;
            errlog_sev_printf(
                ErrlogSevEnum::Major,
                "caPutJsonLog: PV for CA Put Logging not found, logging to PV disabled\n",
            );
            return CA_PUT_LOG_ERROR;
        };
        let mut field = addr.field.clone();
        if addr.char_view {
            field.push('$');
        }
        *lock(&self.log_pv) = Some(Arc::new(LogPv {
            db: db.clone(),
            record: addr.record.as_bytes().to_vec(),
            field,
            chars: addr.field_type == DbfCode::Char,
        }));
        CA_PUT_LOG_SUCCESS
    }

    /// C `caPutJsonLogTask` (`caPutJsonLogTask.cpp:324-428`).
    fn task(&self) {
        self.total_count.store(0, Ordering::Relaxed);
        let mut state = Burst::new(self.queue.receive());
        while !self.task_stopper.load(Ordering::Relaxed) {
            let received = self
                .queue
                .receive_timeout(duration_from_secs(f64::from_bits(
                    self.burst_timeout.load(Ordering::Relaxed),
                )));
            let config = self.config.load(Ordering::Relaxed);
            if config == CA_PUT_LOG_NONE {
                continue;
            }
            match received {
                None => state.timeout(|b| self.build_json_msg(b)),
                Some(next) => {
                    state.next(next, config, &self.total_count, |b| self.build_json_msg(b))
                }
            }
        }
        self.task_stopper.store(false, Ordering::Relaxed);
        errlog_sev_printf(ErrlogSevEnum::Info, "caPutJsonLog: log task exiting\n");
    }

    /// C `addPutToQueue` (`caPutJsonLogTask.cpp:430-436`).
    pub fn add_put_to_queue(&self, data: Box<LogData>) {
        if self.queue.try_send(data).is_err() {
            errlog_sev_printf(
                ErrlogSevEnum::Minor,
                "caPutJsonLog: message queue overflow\n",
            );
        }
    }

    /// C `buildJsonMsg`'s logging (`caPutJsonLogTask.cpp:683-699`): the PV
    /// first, then the servers with a newline.
    fn build_json_msg(&self, (old, d, burst, min, max): Build<'_>) {
        let config = self.config.load(Ordering::Relaxed);
        let json = build_json(old, d, burst, min, max, config, &lock(&self.metadata));
        let mut json = match json {
            Ok(Some(json)) => json,
            Ok(None) => return,
            Err(GenError) => {
                errlog_sev_printf(
                    ErrlogSevEnum::Minor,
                    "caPutJsonLog: JSON generation error\n",
                );
                return;
            }
        };
        self.log_to_pv(&json);
        json.push(b'\n');
        self.clients.send(&json);
    }

    /// C `logToPV` (`caPutJsonLogTask.cpp:711-733`): a char PV takes the text
    /// without its NUL, any other one string.
    fn log_to_pv(&self, msg: &[u8]) {
        // Not held across the put, whose processing may initialize anew.
        let Some(pv) = lock(&self.log_pv).clone() else {
            return;
        };
        let value = if pv.chars {
            EpicsValue::CharArray(msg.to_vec().into())
        } else {
            EpicsValue::String(PvString::from(msg))
        };
        let put = pv
            .db
            .put_record_field_from_ca_no_notify(pv.record.as_slice(), &pv.field, value);
        let status = match epics_libcom_rs::runtime::task::block_on_sync(put) {
            Ok(Ok(())) => 0,
            Ok(Err(e)) => epics_base_rs::error::DbStatus::of_error(&e).get(),
            Err(_) => -1,
        };
        if status != 0 {
            errlog_sev_printf(
                ErrlogSevEnum::Major,
                &format!("caPutJsonLog: dbPutField to Log PV failed, status = {status}\n"),
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::task::FieldId;
    use epics_base_rs::types::WallTime;

    const T: (u64, u32) = (1_700_000_000, 123_456_789);

    fn put(pv: &str, t: DbfCode, old: Value, new: Value) -> Box<LogData> {
        Box::new(LogData {
            userid: b"u".to_vec(),
            hostid: b"h".to_vec(),
            pv_name: pv.as_bytes().to_vec(),
            pfield: FieldId::named(pv.as_bytes().into()),
            dbr_type: t,
            old_value: old,
            new_time: WallTime::from_unix(T.0, T.1),
            new_value: new,
            is_array: false,
            old_size: 1,
            old_log_size: 1,
            new_size: 1,
            new_log_size: 1,
        })
    }

    fn value(f: impl FnOnce(&mut Value)) -> Value {
        let mut v = Value::default();
        f(&mut v);
        v
    }

    fn double(x: f64) -> Value {
        value(|v| v.set_f64(0, x))
    }

    /// `{"date":..,"time":..,"host":"h","user":"u",` then `rest`.
    fn object(rest: &str) -> String {
        let t = WallTime::from_unix(T.0, T.1);
        format!(
            r#"{{"date":"{}","time":"{}","host":"h","user":"u",{rest}"#,
            epics_time_to_strftime_in(INTER_BUFFER_SIZE, "%Y-%m-%d", t),
            epics_time_to_strftime_in(INTER_BUFFER_SIZE, "%H:%M:%S.%03f", t),
        )
    }

    fn json(d: &LogData, config: i32) -> Option<String> {
        let none = BTreeMap::new();
        let v = Value::default();
        build_json(&d.old_value, d, 0, &v, &v, config, &none)
            .unwrap()
            .map(|j| String::from_utf8(j).unwrap())
    }

    #[test]
    fn a_scalar_prints_as_field_val_to_str_formats_it() {
        macro_rules! v {
            ($set:ident, $x:expr) => {
                value(|v| v.$set(0, $x))
            };
        }
        // caPutJsonLogTask.cpp:835-877: "%.8g" and "%.17g" with ".0" on an
        // integral float, the integers in their C conversions.
        let cases = [
            (DbfCode::Double, double(2.0), double(1.5), "2.0", "1.5"),
            (
                DbfCode::Double,
                double(0.1),
                double(-0.0),
                "0.10000000000000001",
                "-0.0",
            ),
            (DbfCode::Double, double(1e20), double(-3.0), "1e+20", "-3.0"),
            (
                DbfCode::Float,
                v!(set_f32, 0.1),
                v!(set_f32, 3.0),
                "0.1",
                "3.0",
            ),
            (
                DbfCode::Long,
                v!(set_i32, -5),
                v!(set_i32, i32::MAX),
                "-5",
                "2147483647",
            ),
            (
                DbfCode::ULong,
                v!(set_u32, u32::MAX),
                v!(set_u32, 0),
                "4294967295",
                "0",
            ),
            (DbfCode::Short, v!(set_i16, -7), v!(set_i16, 1), "-7", "1"),
            (
                DbfCode::UShort,
                v!(set_u16, 65535),
                v!(set_u16, 1),
                "65535",
                "1",
            ),
            (DbfCode::Enum, v!(set_u16, 3), v!(set_u16, 1), "3", "1"),
            (DbfCode::UChar, v!(set_u8, 200), v!(set_u8, 1), "200", "1"),
            (
                DbfCode::Int64,
                v!(set_i64, i64::MIN),
                v!(set_i64, 1),
                "-9223372036854775808",
                "1",
            ),
            (
                DbfCode::UInt64,
                v!(set_u64, u64::MAX),
                v!(set_u64, 1),
                "18446744073709551615",
                "1",
            ),
            // :555-569: special values as strings, never as numbers.
            (
                DbfCode::Double,
                double(f64::NAN),
                double(f64::INFINITY),
                r#""Nan""#,
                r#""Infinity""#,
            ),
            (
                DbfCode::Float,
                v!(set_f32, f32::NEG_INFINITY),
                v!(set_f32, 1.0),
                r#""-Infinity""#,
                "1.0",
            ),
        ];
        for (t, new, old, n, o) in cases {
            let d = put("pv", t, old, new);
            assert_eq!(
                json(&d, CA_PUT_LOG_ALL).unwrap(),
                object(&format!(r#""pv":"pv","new":{n},"old":{o}}}"#))
            );
        }
    }

    #[test]
    fn a_string_is_escaped_as_yajl_does() {
        // yajl_encode.c:30-92: \r \n \\ \" \f \b \t, other controls as
        // uppercase \u00XX; '/' and bytes past 0x7f as they are.
        let mut new = Value::default();
        new.set_string(0, b"a\"b\\c\n\t\r\x08\x0c\x01\x1f\x7f/\xc3\xa9");
        let d = put("pv", DbfCode::String, Value::default(), new);
        let got = json(&d, CA_PUT_LOG_ALL).unwrap().into_bytes();
        let want = object(r#""pv":"pv","new":"a\"b\\c\n\t\r\b\f\u0001\u001F"#).into_bytes();
        let want = [&want[..], b"\x7f/\xc3\xa9\",\"old\":\"\"}"].concat();
        assert_eq!(got, want);
    }

    #[test]
    fn an_array_lists_its_elements_and_sizes() {
        // :541-591: brackets, then "new-size"; "old" alike.
        let mut d = put("wf", DbfCode::Double, Value::default(), double(1.0));
        d.new_value.set_f64(1, 2.5);
        d.new_value.set_f64(2, f64::NAN);
        d.is_array = true;
        (d.new_log_size, d.new_size, d.old_log_size, d.old_size) = (3, 60, 0, 0);
        assert_eq!(
            json(&d, CA_PUT_LOG_ALL).unwrap(),
            object(r#""pv":"wf","new":[1.0,2.5,"Nan"],"new-size":60,"old":[],"old-size":0}"#)
        );

        let mut d = put("ws", DbfCode::String, Value::default(), Value::default());
        d.new_value.set_string(0, b"a");
        d.new_value.set_string(1, b"b");
        d.is_array = true;
        (d.new_log_size, d.new_size, d.old_log_size, d.old_size) = (2, 2, 1, 1);
        assert_eq!(
            json(&d, CA_PUT_LOG_ALL).unwrap(),
            object(r#""pv":"ws","new":["a","b"],"new-size":2,"old":[""],"old-size":1}"#)
        );
    }

    #[test]
    fn a_char_channel_is_one_string() {
        // :546-551: DBR_CHAR prints the whole value "%s".
        let mut new = Value::default();
        new.0[..5].copy_from_slice(b"hello");
        let mut d = put("lso.$", DbfCode::Char, Value::default(), new);
        d.is_array = true;
        (d.new_log_size, d.new_size, d.old_log_size, d.old_size) = (6, 6, 1, 0);
        assert_eq!(
            json(&d, CA_PUT_LOG_ALL).unwrap(),
            object(r#""pv":"lso.$","new":["hello"],"new-size":6,"old":[""],"old-size":0}"#)
        );
    }

    #[test]
    fn metadata_goes_between_user_and_pv_in_key_order() {
        // :516-525: std::map order.
        let mut metadata = BTreeMap::new();
        metadata.insert(b"b".to_vec(), b"2".to_vec());
        metadata.insert(b"a".to_vec(), b"x\"y".to_vec());
        let d = put(
            "pv",
            DbfCode::Long,
            Value::default(),
            value(|v| v.set_i32(0, 1)),
        );
        let v = Value::default();
        let got = build_json(&d.old_value, &d, 0, &v, &v, 1, &metadata)
            .unwrap()
            .unwrap();
        assert_eq!(
            String::from_utf8(got).unwrap(),
            object(r#""a":"x\"y","b":"2","pv":"pv","new":1,"old":0}"#)
        );
    }

    #[test]
    fn a_burst_of_a_number_adds_its_range() {
        // :650-677.
        let d = put("pv", DbfCode::Double, double(0.0), double(3.0));
        let none = BTreeMap::new();
        let got = build_json(&d.old_value, &d, 2, &double(1.0), &double(5.0), 1, &none)
            .unwrap()
            .unwrap();
        assert_eq!(
            String::from_utf8(got).unwrap(),
            object(r#""pv":"pv","new":3.0,"old":0.0,"min":1.0,"max":5.0,"burst":2}"#)
        );
    }

    #[test]
    fn on_change_compares_the_bytes() {
        // :463-466 and :815-833: memcmp, so a NaN equals itself.
        let same = put("pv", DbfCode::Double, double(f64::NAN), double(f64::NAN));
        assert_eq!(json(&same, CA_PUT_LOG_ON_CHANGE), None);
        let signed = put("pv", DbfCode::Double, double(0.0), double(-0.0));
        assert!(json(&signed, CA_PUT_LOG_ON_CHANGE).is_some());
        let mut grown = put("wf", DbfCode::Long, Value::default(), Value::default());
        grown.is_array = true;
        grown.new_log_size = 2;
        assert!(json(&grown, CA_PUT_LOG_ON_CHANGE).is_some());
        let text = put(
            "s",
            DbfCode::String,
            value(|v| v.set_string(0, b"x")),
            value(|v| v.set_string(0, b"x")),
        );
        assert_eq!(json(&text, CA_PUT_LOG_ON_CHANGE), None);
        assert!(json(&same, CA_PUT_LOG_ALL).is_some());
    }

    #[test]
    fn values_past_one_in_a_scalar_turn_into_keys() {
        // A failed read leaves DBR_STRING with caPutLogMaxArraySize's 10
        // (caPutLogAs.c:147-159); not an array, yajl takes every second
        // string as a key (yajl_gen.c APPENDED_ATOM).
        let mut d = put("pv", DbfCode::String, Value::default(), Value::default());
        d.old_value.set_string(0, b"Not Accessible");
        d.new_value.set_string(0, b"Not Accessible");
        (d.old_log_size, d.new_log_size) = (10, 10);
        assert_eq!(
            json(&d, CA_PUT_LOG_ALL).unwrap(),
            object(
                r#""pv":"pv","new":"Not Accessible","":"","":"","":"","":"","":"old","Not Accessible":"","":"","":"","":"","":""}"#
            )
        );
    }

    fn log_all(
        b: &mut Burst,
        step: impl FnOnce(&mut Burst, &mut dyn FnMut(Build<'_>)),
    ) -> Vec<String> {
        let mut lines = Vec::new();
        step(b, &mut |(old, d, burst, min, max)| {
            let none = BTreeMap::new();
            let j = build_json(old, d, burst, min, max, CA_PUT_LOG_ALL, &none)
                .unwrap()
                .unwrap();
            lines.push(String::from_utf8(j).unwrap());
        });
        lines
    }

    #[test]
    fn a_burst_of_one_pv_logs_once_with_its_range() {
        let total = AtomicI32::new(0);
        let at = |old, new| put("A", DbfCode::Double, double(old), double(new));
        let mut b = Burst::new(at(0.0, 1.0));
        for (old, new) in [(1.0, 5.0), (5.0, 3.0)] {
            let lines = log_all(&mut b, |b, log| b.next(at(old, new), 0, &total, log));
            assert!(lines.is_empty());
        }
        // caPutJsonLogTask.cpp:358-366, :395-399.
        assert_eq!(
            log_all(&mut b, |b, log| b.timeout(log)),
            [object(
                r#""pv":"A","new":3.0,"old":0.0,"min":1.0,"max":5.0,"burst":2}"#
            )]
        );
        assert!(log_all(&mut b, |b, log| b.timeout(log)).is_empty());
        // :385-392: the next put of the PV starts again from what was logged.
        assert!(log_all(&mut b, |b, log| b.next(at(3.0, 7.0), 0, &total, log)).is_empty());
        assert_eq!(
            log_all(&mut b, |b, log| b.timeout(log)),
            [object(r#""pv":"A","new":7.0,"old":3.0}"#)]
        );
        assert_eq!(total.load(Ordering::Relaxed), 3);
    }

    #[test]
    fn another_pv_a_char_pv_or_no_filter_log_each_put() {
        let total = AtomicI32::new(0);
        let mut b = Burst::new(put("A", DbfCode::Double, double(0.0), double(1.0)));
        // :404-424.
        assert_eq!(
            log_all(&mut b, |b, log| {
                b.next(
                    put("B", DbfCode::Double, double(9.0), double(8.0)),
                    0,
                    &total,
                    log,
                )
            }),
            [object(r#""pv":"A","new":1.0,"old":0.0}"#)]
        );
        assert_eq!(
            log_all(&mut b, |b, log| {
                b.next(
                    put("B", DbfCode::Double, double(8.0), double(7.0)),
                    2,
                    &total,
                    log,
                )
            }),
            [object(r#""pv":"B","new":8.0,"old":9.0}"#)]
        );
        let chars = |c: u8| value(|v| v.0[0] = c);
        let mut b = Burst::new(put("C", DbfCode::Char, chars(b'a'), chars(b'b')));
        // :376: a DBR_CHAR put is never squashed.
        assert_eq!(
            log_all(&mut b, |b, log| {
                b.next(
                    put("C", DbfCode::Char, chars(b'b'), chars(b'c')),
                    0,
                    &total,
                    log,
                )
            }),
            [object(r#""pv":"C","new":"b","old":"a"}"#)]
        );
    }

    #[epics_base_rs::epics_test]
    async fn a_started_logger_writes_each_object_to_the_servers_and_the_pv() {
        if own_process::rerun_with_env(&[(EPICS_AS_PUT_JSON_LOG_PV, Some("CPJ:LOG"))]) {
            return;
        }
        use crate::put_log::tests::errlog_lines;
        use epics_base_rs::server::access_security::{
            TrapWriteChannel, TrapWriteMeta, parse_acf, put_with_trap,
        };
        use epics_base_rs::server::database::channel_io::channel_create;
        use std::io::{BufRead, BufReader};

        let server = std::net::TcpListener::bind("127.0.0.1:0").expect("bind");
        let addr = format!("127.0.0.1:{}", server.local_addr().unwrap().port());
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .db_string(
                r#"record(waveform, "CPJ:LOG") { field(FTVL, "CHAR") field(NELM, "1024") }
                   record(longout, "CPJ:L") { field(VAL, "4") }"#,
                &Default::default(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        db.acf().store(Some(Arc::new(
            parse_acf("ASG(DEFAULT) { RULE(1, WRITE, TRAPWRITE) }").unwrap(),
        )));
        let errlog = errlog_lines();
        let clients: &'static Clients = Box::leak(Box::new(Clients::new()));
        let log: &'static JsonLog = Box::leak(Box::new(JsonLog::new(clients).unwrap()));
        log.add_metadata(Some(b"ioc"), Some(b"test"));
        let db2 = Arc::clone(&db);
        // From a thread outside the runtime, as iocsh starts it.
        let status = std::thread::spawn(move || {
            log.initialize(&db2, Some(addr.as_bytes()), CA_PUT_LOG_ALL, 0.01)
        })
        .join()
        .unwrap();
        assert_eq!(status, CA_PUT_LOG_SUCCESS);

        let opened = channel_create(&db, b"CPJ:L", None)
            .await
            .ok()
            .map(|c| TrapWriteChannel::of_db_channel(&db, &c));
        let channel = || opened.clone();
        let meta = TrapWriteMeta {
            pv_name: b"CPJ:L",
            user: b"u",
            host: "h",
            peer: "h",
            dbr_type: 0,
            channel: &channel,
        };
        put_with_trap(true, meta, EpicsValue::Long(-6), |v| async {
            db.put_record_field_from_ca_no_notify("CPJ:L", "VAL", v)
                .await
        })
        .await
        .unwrap();

        let (s, _) = server.accept().expect("accept");
        s.set_read_timeout(Some(fact_budget::FACT_BUDGET)).unwrap();
        let mut got = Vec::new();
        BufReader::new(s).read_until(b'\n', &mut got).unwrap();
        let got = String::from_utf8(got).unwrap();
        // The date and time are the put's, which the test does not know.
        let at = got.find(r#""host""#).expect("host");
        assert_eq!(
            &got[at..],
            "\"host\":\"h\",\"user\":\"u\",\"ioc\":\"test\",\"pv\":\"CPJ:L\",\"new\":-6,\"old\":4}\n"
        );
        assert!(got.starts_with(r#"{"date":""#), "{got}");

        // :695-697: the PV took the object, without the newline or a NUL,
        // before the servers did.
        let EpicsValue::CharArray(chars) = db.get_pv("CPJ:LOG").unwrap() else {
            panic!("CPJ:LOG is a char waveform");
        };
        assert_eq!(&chars[..], got.trim_end_matches('\n').as_bytes());

        // :242-251 and caPutLogAs.c:98-109.
        log.stop();
        errlog_flush_and_check(&errlog, "caPutLog: disabled\n");
    }

    /// The log PV's processing may configure the logger anew. Boundaries: it
    /// sets a log PV, then none.
    #[epics_base_rs::epics_test]
    async fn the_log_pvs_processing_initializes_the_logger() {
        if own_process::rerun_with_env(&[(EPICS_AS_PUT_JSON_LOG_PV, Some("CPJ:LOG"))]) {
            return;
        }
        let server = std::net::TcpListener::bind("127.0.0.1:0").expect("bind");
        let addr = format!("127.0.0.1:{}", server.local_addr().unwrap().port());
        let clients: &'static Clients = Box::leak(Box::new(Clients::new()));
        let log: &'static JsonLog = Box::leak(Box::new(JsonLog::new(clients).unwrap()));
        let initialize =
            move |db: &PvDatabase| log.initialize(db, Some(addr.as_bytes()), CA_PUT_LOG_ALL, 0.01);
        let ioc = Arc::new(OnceLock::<Arc<PvDatabase>>::new());
        let (tx, rx) = std::sync::mpsc::channel();
        let processed = AtomicI32::new(0);
        let (its_ioc, again) = (Arc::clone(&ioc), initialize.clone());
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .register_subroutine("onPut", move |_| {
                let _ = tx.send(match processed.fetch_add(1, Ordering::Relaxed) {
                    0 => again(its_ioc.get().expect("started after")),
                    _ => again(&PvDatabase::new()),
                });
                Ok(0)
            })
            .db_string(
                r#"record(waveform, "CPJ:LOG") {
                       field(FTVL, "CHAR") field(NELM, "1024") field(FLNK, "CPJ:SUB")
                   }
                   record(sub, "CPJ:SUB") { field(SNAM, "onPut") }"#,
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
        let _ = ioc.set(Arc::clone(&db));
        let db2 = Arc::clone(&db);
        let status = std::thread::spawn(move || initialize(&db2)).join().unwrap();
        assert_eq!(status, CA_PUT_LOG_SUCCESS);

        for what in ["a log PV", "none"] {
            log.add_put_to_queue(put("REC", DbfCode::Double, double(1.0), double(2.5)));
            assert_eq!(
                rx.recv_timeout(fact_budget::FACT_BUDGET),
                Ok(CA_PUT_LOG_SUCCESS),
                "{what}"
            );
        }
        assert!(lock(&log.log_pv).is_none());
        log.stop();
    }

    /// C callocs the queue (`osdMessageQueue.cpp`), so a size is room the
    /// process reserves and writes only as puts arrive, and a size it cannot
    /// reserve makes no logger, with `getInstance`'s message, while the IOC
    /// goes on (`caPutJsonLogTask.cpp:58-70`).
    #[cfg(target_os = "linux")]
    #[test]
    fn a_queue_size_is_reserved_unwritten_and_one_too_big_makes_no_logger() {
        if own_process::rerun_with_env::<Option<&str>>(&[]) {
            return;
        }
        fn statm_bytes(field: usize) -> usize {
            let statm = std::fs::read_to_string("/proc/self/statm").expect("statm");
            let pages: usize = statm
                .split_whitespace()
                .nth(field)
                .unwrap()
                .parse()
                .unwrap();
            // SAFETY: sysconf reads a constant.
            pages * unsafe { libc::sysconf(libc::_SC_PAGESIZE) } as usize
        }
        let errlog = crate::put_log::tests::errlog_lines();
        let clients: &'static Clients = Box::leak(Box::new(Clients::new()));

        // 16 Mi puts: the room of one pointer each is reserved, none written.
        CA_PUT_LOG_JSON_MSG_QUEUE_SIZE.store(1 << 24, Ordering::Relaxed);
        let resident = statm_bytes(1);
        let log = JsonLog::new(clients).expect("room the process can reserve");
        let grew = statm_bytes(1).saturating_sub(resident);
        assert!(grew < 32 << 20, "the queue wrote {grew} bytes when made");
        drop(log);

        let limit = (statm_bytes(0) + (1 << 30)) as libc::rlim_t;
        let room = libc::rlimit {
            rlim_cur: limit,
            rlim_max: libc::RLIM_INFINITY,
        };
        // SAFETY: a valid rlimit.
        assert_eq!(unsafe { libc::setrlimit(libc::RLIMIT_AS, &room) }, 0);
        CA_PUT_LOG_JSON_MSG_QUEUE_SIZE.store(1 << 28, Ordering::Relaxed);
        assert!(json_log().is_none());
        errlog_flush_and_check(
            &errlog,
            "caPutJsonLog: Failed to construct CA put JSON logger\n",
        );
    }

    /// `caPutJsonLogTask`'s `epicsMessageQueue(caPutLogJsonMsgQueueSize, ...)`
    /// passes the `int` to an `unsigned int` (`caPutJsonLogTask.cpp:73`).
    #[test]
    fn a_negative_queue_size_is_the_unsigned_capacity_c_asks_for() {
        assert_eq!(queue_capacity(-1), 4_294_967_295);
        assert_eq!(queue_capacity(i32::MIN), 2_147_483_648);
        assert_eq!(queue_capacity(1000), 1000);
    }

    fn errlog_flush_and_check(errlog: &Mutex<String>, want: &str) {
        epics_libcom_rs::runtime::log::errlog_flush();
        let seen = errlog.lock().unwrap().clone();
        assert!(seen.contains(want), "{seen}");
    }
}
