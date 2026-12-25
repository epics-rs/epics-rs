//! `saveData_writeXDR.c`'s task: `saveData_Init`, the CA connections the
//! req file names, `saveDataTask`'s message loop and its `proc_*` handlers.
//!
//! One thread owns every piece of state. C's CA callbacks write some of it
//! from the CA thread (`dataMonitor`'s handshake and `nb_scan_running`, the
//! `pdest` strings); here a subscription only forwards its value into the
//! queue, and the task does that work when it takes the message, in the
//! order the messages came.
//!
//! The channels are [`CaClientContext`]'s: a name this IOC serves is an
//! in-process channel, as C's `dbServiceIOInit` gives saveData's
//! `ca_context_create`; any other goes to the network.

use std::collections::VecDeque;
use std::future::Future;
use std::pin::pin;
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicI64, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, LazyLock, OnceLock, Weak};
use std::task::{Context, Poll};
use std::time::{Duration, Instant};

use epics_base_rs::error::CaError;
use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::task::{
    BlockingBridge, ThreadDrive, ThreadPriority, apply_to_current_thread, run_blocking, timeout,
};
use epics_base_rs::runtime::time::deadline_from_now;
use epics_base_rs::server::builtin_devices::timestamp::epics_time_to_strftime;
use epics_base_rs::server::database::{
    CaClientContext, ClientChannel, ClientFuture, ClientSubscription, Connection, GetSlot,
    IssuedGet, QueuedSubscription, SubscriptionQueue,
};
use epics_base_rs::server::iocsh::register_command;
use epics_base_rs::server::iocsh::registry::{
    ArgDesc, ArgType, ArgValue, CommandContext, CommandDef, CommandOutcome, CommandResult, ival,
    sval,
};
use epics_base_rs::server::iocsh::vars::{VarAccess, VarDef, register_variable};
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::{
    DBR_CHAR, DBR_CTRL_CHAR, DBR_CTRL_DOUBLE, DBR_CTRL_FLOAT, DBR_CTRL_LONG, DBR_CTRL_SHORT,
    DBR_DOUBLE, DBR_FLOAT, DBR_LONG, DBR_SHORT, DBR_STRING, DBR_TIME_SHORT,
};
use epics_base_rs::types::{DbFieldType, EpicsValue, PvString, WallTime};
use epics_libcom_rs::cfmt::CFloat;
use futures_util::future::join_all;
use parking_lot::Mutex;

use super::mda::{
    self, DEBUG_SAVE_DATA_MSG, Env, ExtraPv, ExtraPvState, ExtraValue, Header, MAX_STRING_SIZE,
    SCAN_NBD, SCAN_NBP, SCAN_NBT, STATUS_ACTIVE_FS_ERROR, STATUS_ACTIVE_OK, STATUS_INACTIVE, Scan,
    XXNV_OK, bounded, debug, file_status, message, path,
};
use super::req_file::ReqFile;

/// `SAVE_DATA_VERSION`.
pub const SAVE_DATA_VERSION: &str = "1.32.1";

/// `saveData_MessagePolicy`: how `.CPT` events reach the queue — 0 wait
/// for room, 1 drop when full, 2 drop when full and at most one per
/// `cpt_wait_time`, 3 wait and at most one per `cpt_wait_time`.
pub static MESSAGE_POLICY: AtomicI32 = AtomicI32::new(0);

/// `maxAllowedRetries`.
static MAX_ALLOWED_RETRIES: AtomicI64 = AtomicI64::new(5);
/// `retryWaitInSecs`.
static RETRY_WAIT_IN_SECS: AtomicI64 = AtomicI64::new(20);
/// `cpt_wait_time` in seconds, as `f64` bits.
static CPT_WAIT_TIME: AtomicU64 = AtomicU64::new(0);

/// `MAX_MSG`: the queue's depth.
const MAX_MSG: usize = 1000;
/// `PVNAME_STRINGSZ`.
const PVNAME_STRINGSZ: usize = 61;
/// `PREFIX_SIZE`.
const PREFIX_SIZE: usize = PVNAME_STRINGSZ / 2;
/// `COMPONENT_STRING_SIZE`.
const COMPONENT_STRING_SIZE: usize = 256;
/// `MAX_UNITS_SIZE`.
const MAX_UNITS_SIZE: usize = 8;
/// `HANDSHAKE_BUSY` / `HANDSHAKE_DONE`.
const HANDSHAKE_BUSY: i16 = 1;
const HANDSHAKE_DONE: i16 = 0;
const DBE_VALUE: u16 = 1;
const DBE_ALARM: u16 = 4;
/// `ca_add_event`'s mask.
const DBE_DEFAULT: u16 = DBE_VALUE | DBE_ALARM;
const STAMP_FORMAT: &str = "%b %d, %Y %H:%M:%S.%06f";

/// C `DebugMsg<n>(d, ...)`: printed when `d <= debug_saveDataMsg`.
macro_rules! debug_msg {
    ($d:expr, $($arg:tt)*) => {
        if $d <= DEBUG_SAVE_DATA_MSG.load(Ordering::Relaxed) {
            epics_base_rs::stdout_print!($($arg)*);
        }
    };
}

fn cpt_wait_time() -> f64 {
    f64::from_bits(CPT_WAIT_TIME.load(Ordering::Relaxed))
}
/// A C string out of a CA value: a `DBR_STRING`, or a `DBR_CHAR` array
/// (a `.$` long string) up to its NUL.
fn value_string(v: &EpicsValue) -> PvString {
    match v {
        EpicsValue::String(s) => s.clone(),
        EpicsValue::CharArray(a) | EpicsValue::UCharArray(a) => {
            let b = a.as_slice();
            let end = b.iter().position(|&c| c == 0).unwrap_or(b.len());
            b[..end].into()
        }
        EpicsValue::Char(0) | EpicsValue::UChar(0) => PvString::new(),
        // Every read here asks for DBR_STRING; a number is that conversion.
        other => match other.convert_to(epics_base_rs::types::DbFieldType::String) {
            EpicsValue::String(s) => s,
            _ => PvString::new(),
        },
    }
}

/// Every element of a CA value as `f64`.
fn elements(v: &EpicsValue) -> Vec<f64> {
    fn all<T: Copy + Into<f64>>(a: &[T]) -> Vec<f64> {
        a.iter().map(|&x| x.into()).collect()
    }
    match v {
        EpicsValue::DoubleArray(a) => a.as_slice().to_vec(),
        EpicsValue::FloatArray(a) => all(a.as_slice()),
        EpicsValue::LongArray(a) => all(a.as_slice()),
        EpicsValue::ShortArray(a) => all(a.as_slice()),
        EpicsValue::EnumArray(a) => all(a.as_slice()),
        EpicsValue::CharArray(a) | EpicsValue::UCharArray(a) => all(a.as_slice()),
        EpicsValue::Int64Array(a) => a.as_slice().iter().map(|&x| x as f64).collect(),
        other => other.to_f64().into_iter().collect(),
    }
}

fn units(s: &Snapshot) -> PvString {
    s.units()
        .map(|u| bounded(u, MAX_UNITS_SIZE))
        .unwrap_or_default()
}

/// `ca_field_type` → the type `connectPV` gets the value as. CA reports
/// the unsigned and 64-bit fields as the old type that holds them
/// (`dbDBRnewToDBRold`), so every field type has one.
fn extra_dbr_type(native: DbFieldType) -> u16 {
    match native {
        DbFieldType::String | DbFieldType::Enum => DBR_STRING,
        DbFieldType::Char | DbFieldType::UChar => DBR_CTRL_CHAR,
        DbFieldType::Short => DBR_CTRL_SHORT,
        DbFieldType::Long | DbFieldType::UShort => DBR_CTRL_LONG,
        DbFieldType::Float => DBR_CTRL_FLOAT,
        DbFieldType::Double | DbFieldType::Int64 | DbFieldType::UInt64 | DbFieldType::ULong => {
            DBR_CTRL_DOUBLE
        }
    }
}

/// `extraValCallback`: the value a get of `dbr_type` delivered.
fn extra_value(dbr_type: u16, s: &Snapshot) -> ExtraValue {
    let units = units(s);
    let v = elements(&s.value);
    match dbr_type {
        DBR_STRING => ExtraValue::String(bounded(value_string(&s.value), MAX_STRING_SIZE)),
        DBR_CTRL_CHAR => ExtraValue::Char {
            units,
            value: v.iter().map(|&x| x as i64 as u8).collect(),
        },
        DBR_CTRL_SHORT => ExtraValue::Short {
            units,
            value: v.iter().map(|&x| x as i16).collect(),
        },
        DBR_CTRL_LONG => ExtraValue::Long {
            units,
            value: v.iter().map(|&x| x as i32).collect(),
        },
        DBR_CTRL_FLOAT => ExtraValue::Float {
            units,
            value: v.iter().map(|&x| x as f32).collect(),
        },
        _ => ExtraValue::Double { units, value: v },
    }
}

/// The elements an extra PV is read and kept with: one of a `DBR_STRING`,
/// whatever the field holds (`connectPV`).
fn extra_count(ch: &Chan, dbr_type: u16) -> u32 {
    match dbr_type {
        DBR_STRING => 1,
        _ => ch.element_count().unwrap_or(1),
    }
}

type Chan = Arc<dyn ClientChannel>;
/// A [`Ca::monitor`] subscription (C's `evid`).
type Monitor = QueuedSubscription;
/// The queue as a monitor's handler sends to it.
type Queue = SubscriptionQueue<Msg>;

/// A channel and the subscription on it (C's `cpxds`/`crxds`/`cdxds` with
/// their `descMonitor`).
struct Watched {
    _ch: Chan,
    _sub: Option<Monitor>,
    /// What it sent counts as long as this lives.
    _alive: Arc<()>,
}

/// Where a `descMonitor` string lands (C's `pdest`).
#[derive(Debug, Clone, Copy)]
enum Dest {
    Pxds(usize, usize),
    Rxds(usize, usize),
    Dxds(usize, usize),
}

/// `MSG_SCAN_DATA`.
#[derive(Clone, Copy)]
struct Data {
    scan: usize,
    stamp: WallTime,
    val: i16,
    /// How often the record had been lost when it told this.
    breaks: usize,
}

/// One `epicsMessageQueue` message.
enum Msg {
    Data(Data),
    /// The starts (0) and ends (1) yet to be taken of what it told.
    Steps(Data, &'static [i16]),
    Npts {
        scan: usize,
        val: i32,
    },
    Cpt {
        scan: usize,
        val: i32,
    },
    Pxnv {
        scan: usize,
        i: usize,
        val: i16,
    },
    Rxnv {
        scan: usize,
        i: usize,
        val: i16,
    },
    Dxnv {
        scan: usize,
        i: usize,
        val: i16,
    },
    Txnv {
        scan: usize,
        i: usize,
        val: i16,
    },
    Txcd {
        scan: usize,
        i: usize,
        val: f32,
    },
    Pxsm {
        scan: usize,
        i: usize,
        val: PvString,
    },
    /// `MSG_DESC`, from the [`Watched`] whose `_alive` this is.
    Desc {
        dest: Dest,
        val: PvString,
        watch: Weak<()>,
    },
    FileSystem(PvString),
    FileSubdir(PvString),
    FileBasename(PvString),
    RealTime1D(i32),
    /// `saveData_Info` / `saveData_PrintScanInfo`: the text, sent back.
    Info(Option<String>, std::sync::mpsc::Sender<String>),
    /// `saveData_Priority`.
    Priority(u32),
}

impl Msg {
    /// The scan whose record a monitor of its own sent this from.
    fn scan(&self) -> Option<usize> {
        match *self {
            Msg::Data(Data { scan, .. })
            | Msg::Steps(Data { scan, .. }, _)
            | Msg::Npts { scan, .. }
            | Msg::Cpt { scan, .. }
            | Msg::Pxnv { scan, .. }
            | Msg::Rxnv { scan, .. }
            | Msg::Dxnv { scan, .. }
            | Msg::Txnv { scan, .. }
            | Msg::Txcd { scan, .. }
            | Msg::Pxsm { scan, .. } => Some(scan),
            _ => None,
        }
    }
}

/// Whether a get was refused for its lost connection. The client refuses
/// before it reports the channel down, so only the error's text tells.
fn gone(refusal: &str) -> bool {
    static GONE: LazyLock<String> = LazyLock::new(|| CaError::Disconnected.to_string());
    refusal == *GONE
}

/// The CA half: `ca_search`, `ca_pend_io`, gets, puts and subscriptions,
/// run from the task thread.
struct Ca {
    ctx: CaClientContext,
    bridge: BlockingBridge,
    tx: mpsc::Sender<Msg>,
}

impl Ca {
    fn run<F: Future>(&self, f: F) -> F::Output {
        self.bridge.block_on(f)
    }

    /// `ca_search`: `None` for an empty name (`ECA_EMPTYSTR`) or no context.
    fn search(&self, name: impl AsRef<[u8]>) -> Option<Chan> {
        if name.as_ref().is_empty() {
            return None;
        }
        self.run(self.ctx.create_channel(name))
    }

    /// `ca_pend_io` over channels just searched: whether each connected
    /// within `secs`. A channel is pended once, on its first state.
    fn pend(&self, chans: &[Option<&Chan>], secs: f64) -> Vec<bool> {
        let d = epics_base_rs::runtime::time::duration_from_secs(secs);
        self.run(join_all(chans.iter().map(|ch| async move {
            let Some(ch) = ch else { return false };
            timeout(d, ch.connected()).await.ok().flatten().is_some()
        })))
    }

    /// `ca_search` + `ca_pend_io(secs)`: the channel, connected or not, and
    /// whether it connected.
    fn connect(&self, name: impl AsRef<[u8]>, secs: f64) -> (Option<Chan>, bool) {
        let ch = self.search(name);
        let up = self.pend(&[ch.as_ref()], secs)[0];
        (ch, up)
    }

    /// `ca_array_get`s completed by one `ca_pend_io(secs)`. `None` in the
    /// outer slot is the pend timing out, as one with a get whose answer its
    /// circuit or server lost does; an inner `Err` is a get refused at once
    /// (a disconnected channel, no read access), which leaves C's buffer as it
    /// was without failing the pend.
    fn gets(&self, reqs: &[(&Chan, u16, u32)], secs: f64) -> Option<Vec<Result<Snapshot, String>>> {
        let d = epics_base_rs::runtime::time::duration_from_secs(secs);
        let out = self.run(join_all(reqs.iter().map(|&(ch, t, n)| async move {
            let get = async {
                let mut slot = GetSlot::default();
                match ch.issue_get(t, n, &mut slot).await {
                    IssuedGet::Ready(got) => Ok(got.take()),
                    IssuedGet::Pending(reply) => reply.await.map(Ok).map_err(drop),
                }
            };
            timeout(d, get).await.unwrap_or(Err(()))
        })));
        out.into_iter().collect::<Result<_, _>>().ok()
    }

    fn get(&self, ch: &Chan, dbr_type: u16, count: u32, secs: f64) -> Option<Snapshot> {
        self.gets(&[(ch, dbr_type, count)], secs)?.pop()?.ok()
    }

    /// Single values, asked for again while an answer is lost. `None` for a
    /// channel there is not, that refuses or that stays away.
    fn values(&self, reqs: &[(&Option<Chan>, u16)]) -> Vec<Option<Snapshot>> {
        let asked: Vec<_> = reqs
            .iter()
            .filter_map(|&(ch, t)| Some((ch.as_ref()?, t, 1)))
            .collect();
        let lost = |got: &Result<_, String>| got.as_ref().is_err_and(|e| gone(e));
        let mut told = Vec::new();
        for _ in 0..8 {
            let Some(got) = self.gets(&asked, 5.0) else {
                continue;
            };
            told = got;
            if !told.iter().any(lost) {
                break;
            }
        }
        let mut told = told.into_iter();
        let value = |(ch, _): &(&Option<Chan>, u16)| ch.as_ref().and_then(|_| told.next()?.ok());
        reqs.iter().map(value).collect()
    }

    /// `ca_array_put`, issued and not waited on.
    fn put(&self, ch: Option<&Chan>, v: EpicsValue) {
        if let Some(ch) = ch {
            let _ = self.run(ch.put(v, false));
        }
    }

    /// [`Self::put`] with a get behind it: a circuit answers in order, so the
    /// get's reply tells that the put was taken.
    fn put_asked(&self, ch: &Chan, v: EpicsValue) -> Answer {
        self.run(async {
            if ch.put(v, false).await.is_err() {
                return Answer::Lost;
            }
            let mut slot = GetSlot::default();
            match ch.issue_get(DBR_SHORT, 1, &mut slot).await {
                IssuedGet::Ready(got) => match got.take() {
                    Ok(_) => Answer::Taken,
                    Err(_) => Answer::Lost,
                },
                IssuedGet::Pending(reply) => Answer::Asked(reply),
            }
        })
    }

    /// `ca_add_masked_array_event`: `f` turns each value into the message
    /// to queue and whether to wait for room (`epicsMessageQueueSend`) or
    /// drop it when the queue is full (`epicsMessageQueueTrySend`).
    fn monitor(
        &self,
        ch: &Chan,
        dbr_type: u16,
        count: u32,
        mask: u16,
        f: impl Fn(Snapshot) -> Option<(Msg, bool)> + Send + Sync + 'static,
    ) -> Option<Monitor> {
        self.monitor_queue(ch, dbr_type, count, mask, move |s, queue| match f(s) {
            Some((msg, true)) => {
                queue.send(msg);
            }
            Some((msg, false)) => {
                queue.try_send(msg);
            }
            None => {}
        })
    }

    /// `ca_add_masked_array_event` whose handler `f` sends to the queue.
    fn monitor_queue(
        &self,
        ch: &Chan,
        dbr_type: u16,
        count: u32,
        mask: u16,
        f: impl Fn(Snapshot, &Queue) + Send + Sync + 'static,
    ) -> Option<Monitor> {
        let tx = self.tx.clone();
        self.run(Monitor::new(&**ch, dbr_type, count, mask, tx, f))
            .ok()
    }
}

/// `cptMonitor`. Under policies 2 and 3 `cpt_time` is stamped once the
/// value is queued, not before its send as C's is: a value the full queue
/// drops, or whose wait its monitor's drop ended, reaches no file and must
/// not hold back the next `.CPT` value.
fn cpt_monitor(
    scan: usize,
    cpt_time: Arc<Mutex<Instant>>,
) -> impl Fn(Snapshot, &Queue) + Send + Sync + 'static {
    move |s, queue| {
        debug!(2, "cptMonitor:entry\n");
        let msg = Msg::Cpt {
            scan,
            val: s.value.to_f64().unwrap_or(0.0) as i32,
        };
        let policy = MESSAGE_POLICY.load(Ordering::Relaxed);
        let now = Instant::now();
        if matches!(policy, 2 | 3)
            && now.duration_since(*cpt_time.lock()).as_secs_f64() < cpt_wait_time()
        {
            return;
        }
        let queued = match policy {
            0 | 3 => queue.send(msg),
            1 | 2 => queue.try_send(msg),
            _ => false,
        };
        if matches!(policy, 2 | 3) && queued {
            *cpt_time.lock() = now;
        }
    }
}

/// Whether the record took the last put of `HANDSHAKE_DONE`.
enum Answer {
    Taken,
    /// The get behind the put.
    Asked(ClientFuture<Result<Snapshot, String>>),
    /// Its circuit went before it told.
    Lost,
}

/// A `SCAN`'s channels (its `chid` and `evid` fields).
struct ScanChans {
    hand_shake: Option<Chan>,
    answer: Answer,
    auto_hand_shake: Option<Chan>,
    data: Option<Chan>,
    mpts: Option<Chan>,
    npts: Option<Chan>,
    cpt: Option<Chan>,
    bcpt: Option<Chan>,
    pxnv: [Option<Chan>; SCAN_NBP],
    pxpv: [Option<Chan>; SCAN_NBP],
    pxsm: [Option<Chan>; SCAN_NBP],
    rxnv: [Option<Chan>; SCAN_NBP],
    rxpv: [Option<Chan>; SCAN_NBP],
    pxra: [Option<Chan>; SCAN_NBP],
    rxcv: [Option<Chan>; SCAN_NBP],
    pxds: [Option<Watched>; SCAN_NBP],
    pxeu: [Option<Chan>; SCAN_NBP],
    rxds: [Option<Watched>; SCAN_NBP],
    rxeu: [Option<Chan>; SCAN_NBP],
    dxnv: Vec<Option<Chan>>,
    dxpv: Vec<Option<Chan>>,
    dxda: Vec<Option<Chan>>,
    dxcv: Vec<Option<Chan>>,
    dxds: Vec<Option<Watched>>,
    dxeu: Vec<Option<Chan>>,
    txnv: [Option<Chan>; SCAN_NBT],
    txpv: [Option<Chan>; SCAN_NBT],
    txcd: [Option<Chan>; SCAN_NBT],
    /// `cpt_evid` (`cpt_monitored` is its presence).
    cpt_sub: Option<Monitor>,
    /// `cpt_time`, read by the `.CPT` forwarder.
    cpt_time: Arc<Mutex<Instant>>,
    data_conn: Option<ClientSubscription>,
    /// The record's connection came or went since [`Task::settled`].
    unsettled: Arc<AtomicBool>,
    /// The record was away since its settings were read.
    stale: bool,
    /// How often the record was lost.
    breaks: Arc<AtomicUsize>,
    /// The `breaks` of the last `.DATA` worked out.
    told: usize,
    /// The break after which its `.DATA` was waited for in vain.
    given_up: usize,
    /// The stamp that came with the last `.DATA`.
    run: WallTime,
    /// `.BCPT` as it was at the last end.
    points: i64,
    subs: Vec<Monitor>,
}

impl ScanChans {
    fn new() -> Self {
        Self {
            hand_shake: None,
            answer: Answer::Taken,
            auto_hand_shake: None,
            data: None,
            mpts: None,
            npts: None,
            cpt: None,
            bcpt: None,
            pxnv: Default::default(),
            pxpv: Default::default(),
            pxsm: Default::default(),
            rxnv: Default::default(),
            rxpv: Default::default(),
            pxra: Default::default(),
            rxcv: Default::default(),
            pxds: Default::default(),
            pxeu: Default::default(),
            rxds: Default::default(),
            rxeu: Default::default(),
            dxnv: vec![None; SCAN_NBD],
            dxpv: vec![None; SCAN_NBD],
            dxda: vec![None; SCAN_NBD],
            dxcv: vec![None; SCAN_NBD],
            dxds: (0..SCAN_NBD).map(|_| None).collect(),
            dxeu: vec![None; SCAN_NBD],
            txnv: Default::default(),
            txpv: Default::default(),
            txcd: Default::default(),
            cpt_sub: None,
            cpt_time: Arc::new(Mutex::new(Instant::now())),
            data_conn: None,
            unsettled: Arc::default(),
            stale: false,
            breaks: Arc::default(),
            told: 0,
            given_up: 0,
            run: WallTime::UNIX_EPOCH,
            points: 0,
            subs: Vec::new(),
        }
    }

    /// The record's channels for its positioners (7 each), detectors (4)
    /// and triggers (3).
    fn devices(&self) -> Vec<Option<&Chan>> {
        let mut all: Vec<Option<&Chan>> = Vec::new();
        for i in 0..SCAN_NBP {
            all.extend(
                [
                    &self.pxnv[i],
                    &self.pxpv[i],
                    &self.pxsm[i],
                    &self.rxnv[i],
                    &self.rxpv[i],
                    &self.pxra[i],
                    &self.rxcv[i],
                ]
                .map(Option::as_ref),
            );
        }
        for i in 0..SCAN_NBD {
            all.extend(
                [&self.dxnv[i], &self.dxpv[i], &self.dxda[i], &self.dxcv[i]].map(Option::as_ref),
            );
        }
        for i in 0..SCAN_NBT {
            all.extend([&self.txnv[i], &self.txpv[i], &self.txcd[i]].map(Option::as_ref));
        }
        all
    }
}

/// One extra PV's channel (`PV_NODE.channel`, `dbr_type`).
struct ExtraChan {
    ch: Chan,
    dbr_type: u16,
    pv: Arc<ExtraPv>,
}

/// What the MDA writes reach beyond the scan.
struct Io<'a> {
    ca: &'a Ca,
    save_status: &'a mut i16,
    status_ch: Option<&'a Chan>,
    message_ch: Option<&'a Chan>,
    filename_ch: Option<&'a Chan>,
    last_named: usize,
    extra: &'a [Arc<ExtraPv>],
}

impl Env for Io<'_> {
    fn save_status(&self) -> i16 {
        *self.save_status
    }

    fn set_save_status(&mut self, status: i16) {
        *self.save_status = status;
        self.ca.put(self.status_ch, EpicsValue::Short(status));
    }

    fn user_message(&mut self, msg: PvString) {
        self.ca.put(self.message_ch, EpicsValue::String(msg));
    }

    fn writing_to(&mut self, i: usize, fname: &PvString) {
        self.user_message(message("Writing to ", fname));
        if i == self.last_named {
            self.ca
                .put(self.filename_ch, EpicsValue::String(fname.clone()));
        }
    }

    fn extra_pvs(&self) -> &[Arc<ExtraPv>] {
        self.extra
    }
}

struct Task {
    ca: Ca,
    rx: mpsc::Receiver<Msg>,
    /// The messages off `rx`, in their order.
    ahead: VecDeque<Msg>,
    req_file: PvString,
    req_macros: PvString,
    scans: Vec<Scan>,
    chans: Vec<ScanChans>,
    extra: Vec<Arc<ExtraPv>>,
    extra_chans: Vec<ExtraChan>,
    save_status: i16,
    save_status_ch: Option<Chan>,
    message_ch: Option<Chan>,
    filename_ch: Option<Chan>,
    /// The scan whose run got its file's name last.
    last_named: usize,
    full_pathname_ch: Option<Chan>,
    counter_ch: Option<Chan>,
    file_subdir_ch: Option<Chan>,
    curr_retries_ch: Option<Chan>,
    total_retries_ch: Option<Chan>,
    abandoned_writes_ch: Option<Chan>,
    /// `file_system_state == FS_MOUNTED`.
    mounted: bool,
    /// `server_pathname`, and where its subdirectory starts
    /// (`server_subdir`).
    server_pathname: Vec<u8>,
    server_subdir: usize,
    /// `local_subdir`: the subdirectory as last set.
    local_subdir: Vec<u8>,
    real_time_1d: i32,
    ioc_prefix: PvString,
    basename: PvString,
    nb_scan_running: i32,
    curr_retries: i64,
    total_retries: i64,
    abandoned_writes: i64,
    subs: Vec<Monitor>,
}

impl Task {
    fn new(ca: Ca, rx: mpsc::Receiver<Msg>, req_file: PvString, req_macros: PvString) -> Task {
        Task {
            ca,
            rx,
            ahead: VecDeque::new(),
            req_file,
            req_macros,
            scans: Vec::new(),
            chans: Vec::new(),
            extra: Vec::new(),
            extra_chans: Vec::new(),
            save_status: STATUS_INACTIVE,
            save_status_ch: None,
            message_ch: None,
            filename_ch: None,
            last_named: 0,
            full_pathname_ch: None,
            counter_ch: None,
            file_subdir_ch: None,
            curr_retries_ch: None,
            total_retries_ch: None,
            abandoned_writes_ch: None,
            mounted: false,
            server_pathname: Vec::new(),
            server_subdir: 0,
            local_subdir: Vec::new(),
            real_time_1d: 1,
            ioc_prefix: PvString::new(),
            basename: PvString::new(),
            nb_scan_running: 0,
            curr_retries: 0,
            total_retries: 0,
            abandoned_writes: 0,
            subs: Vec::new(),
        }
    }
}

/// `msg_queue` and `threadId` once `saveData_Init` ran.
static TASK: OnceLock<mpsc::Sender<Msg>> = OnceLock::new();

/// `saveData_Init`: start the task on `fname` with `macros`, and return
/// once it has configured itself or given up (C suspends the caller until
/// then). C keeps 39 characters of each.
pub fn save_data_init(
    fname: impl AsRef<[u8]>,
    macros: impl AsRef<[u8]>,
    ctx: CaClientContext,
    bridge: BlockingBridge,
) {
    let (tx, rx) = mpsc::channel(MAX_MSG);
    if TASK.set(tx.clone()).is_err() {
        epics_base_rs::epics_println!("saveData already initialized");
        return;
    }
    epics_base_rs::epics_println!("saveData: message queue created");
    let (done_tx, done_rx) = std::sync::mpsc::channel();
    let ca = Ca { ctx, bridge, tx };
    let (fname, macros) = (fname.as_ref().into(), macros.as_ref().into());
    let spawned = std::thread::Builder::new()
        .name("saveDataTask".into())
        .spawn(move || {
            // C `PRIORITY`.
            apply_to_current_thread(ThreadPriority::Custom(
                ThreadPriority::CaServerHigh.value() + 4,
            ));
            save_data_task(ca, fname, macros, rx, done_tx);
        });
    if spawned.is_err() {
        debug!(1, "Unable to create saveDataTask\n");
        return;
    }
    let _ = done_rx.recv();
}

/// `epicsMessageQueueSend` on any thread but the task's: whether `msg` was
/// queued. Panics on the thread that drives a current-thread runtime, as that
/// may be the runtime the task's own calls need.
fn send(tx: &mpsc::Sender<Msg>, msg: Msg) -> bool {
    use tokio::runtime::{Handle, RuntimeFlavor};
    if Handle::try_current().is_ok_and(|rt| rt.runtime_flavor() == RuntimeFlavor::CurrentThread) {
        // Refuses that one thread, and waits on the others of the runtime.
        return tx.blocking_send(msg).is_ok();
    }
    // Past its coop budget a tokio task's poll wakes only through the
    // scheduler this wait holds up.
    let mut sent = pin!(tokio::task::unconstrained(tx.send(msg)));
    let drive = ThreadDrive::enter();
    let mut cx = Context::from_waker(drive.waker());
    loop {
        if let Poll::Ready(sent) = sent.as_mut().poll(&mut cx) {
            return sent.is_ok();
        }
        drive.park(None);
    }
}

/// Ask the task for text and wait for it.
fn ask(name: Option<&str>) -> Option<String> {
    let tx = TASK.get()?;
    let (reply, rx) = std::sync::mpsc::channel();
    let msg = Msg::Info(name.map(str::to_string), reply);
    run_blocking(|| send(tx, msg).then(|| rx.recv().ok())).flatten()
}

/// `saveData_PrintScanInfo`.
pub fn save_data_print_scan_info(name: &str) -> String {
    ask(Some(name)).unwrap_or_default()
}

/// `saveData_Info`.
pub fn save_data_info() -> String {
    ask(None).unwrap_or_else(|| "saveData: scan info:\n".to_string())
}

/// `saveData_Priority`: the task applies it when it takes the request.
pub fn save_data_priority(p: i32) {
    if let Some(tx) = TASK.get() {
        run_blocking(|| send(tx, Msg::Priority(p.max(0) as u32)));
    }
}

/// `saveData_SetCptWait_ms`. C computes `(double)(ms/1000)`, an integer
/// division that turns every wait under a second into none; the
/// millisecond value is kept here.
pub fn save_data_set_cpt_wait_ms(ms: i32) {
    CPT_WAIT_TIME.store((f64::from(ms) / 1000.0).to_bits(), Ordering::Relaxed);
}

/// `saveDataTask`.
fn save_data_task(
    ca: Ca,
    req_file: PvString,
    req_macros: PvString,
    rx: mpsc::Receiver<Msg>,
    done: std::sync::mpsc::Sender<()>,
) {
    debug!(1, "Task saveDataTask running...\n");
    CPT_WAIT_TIME.store(0.1f64.to_bits(), Ordering::Relaxed);
    let mut task = Task::new(ca, rx, req_file, req_macros);
    if task.init().is_err() {
        epics_base_rs::stdout_println!("saveData: Unable to configure saveDataTask");
        let _ = done.send(());
        // Dropped alone, the queue keeps a question still being sent, and its
        // asker waits: `TASK` outlives the task.
        task.rx.close();
        while task.rx.blocking_recv().is_some() {}
        return;
    }
    debug!(1, "saveDataTask waiting for messages\n");
    let _ = done.send(());
    while let Some(msg) = task.rx.blocking_recv() {
        task.take(msg);
    }
    debug!(
        1,
        "saveDataTask: epicsMessageQueueReceive returned neg. number\n"
    );
}

/// `req_readMacId` as C's callers see it: the length, -1 for an undefined
/// macro, and the name (empty then).
fn mac_id(rf: &mut ReqFile, max: usize) -> (i32, PvString) {
    match rf.read_mac_id(max) {
        Some(s) => (s.len() as i32, s),
        None => (-1, PvString::new()),
    }
}

/// `strcspn(s, ".")`.
fn record_part(s: &PvString) -> &[u8] {
    s.as_bytes()
        .split(|&c| c == b'.')
        .next()
        .unwrap_or_default()
}

fn joined(name: &PvString, suffix: &str) -> PvString {
    [name.as_bytes(), suffix.as_bytes()].concat().into()
}

/// The name of `pv`'s `.DESC`.
fn desc_name(pv: &PvString) -> PvString {
    bounded([record_part(pv), b".DESC"].concat(), PVNAME_STRINGSZ)
}

impl Task {
    fn io(&mut self) -> (&mut Vec<Scan>, &Vec<ScanChans>, Io<'_>) {
        (
            &mut self.scans,
            &self.chans,
            Io {
                ca: &self.ca,
                save_status: &mut self.save_status,
                status_ch: self.save_status_ch.as_ref(),
                message_ch: self.message_ch.as_ref(),
                filename_ch: self.filename_ch.as_ref(),
                last_named: self.last_named,
                extra: &self.extra,
            },
        )
    }

    fn send_user_message(&self, msg: impl Into<PvString>) {
        self.ca
            .put(self.message_ch.as_ref(), EpicsValue::String(msg.into()));
    }

    fn put_status(&self) {
        self.ca.put(
            self.save_status_ch.as_ref(),
            EpicsValue::Short(self.save_status),
        );
    }

    fn put_long(&self, ch: Option<&Chan>, v: i64) {
        self.ca.put(ch, EpicsValue::Long(v as i32));
    }

    fn put_full_pathname(&self) {
        let mut bytes = self.server_pathname.clone();
        bytes.push(0);
        self.ca.put(
            self.full_pathname_ch.as_ref(),
            EpicsValue::CharArray(bytes.into()),
        );
    }

    fn search_scan(&self, name: &PvString) -> Option<usize> {
        debug!(2, "searchScan '{name}'\n");
        self.scans.iter().position(|s| s.name == *name)
    }

    /// `initSaveDataTask`.
    fn init(&mut self) -> Result<(), ()> {
        let Some(mut rf) = ReqFile::open(&self.req_file, &self.req_macros) else {
            epics_base_rs::stdout_println!(
                "Unable to open \"{}\". saveDataTask aborted",
                self.req_file
            );
            return Err(());
        };

        // the IOC prefix
        if rf.goto_section("prefix") {
            self.ioc_prefix = mac_id(&mut rf, PREFIX_SIZE).1;
        }
        self.connect_retry_pvs();
        // punctuation to '_', so the prefix can name a file
        self.ioc_prefix = self
            .ioc_prefix
            .as_bytes()
            .iter()
            .map(|&c| if c.is_ascii_punctuation() { b'_' } else { c })
            .collect::<Vec<u8>>()
            .into();

        if !rf.goto_section("status") {
            epics_base_rs::stdout_println!("saveData: section [status] not found");
            return Err(());
        }
        let (n, name) = mac_id(&mut rf, PVNAME_STRINGSZ);
        if n == 0 {
            epics_base_rs::stdout_println!("saveData: status pv name not defined");
            return Err(());
        }
        let (ch, up) = self.ca.connect(&name, 0.5);
        self.save_status_ch = ch;
        if !up {
            epics_base_rs::stdout_println!("saveData: Unable to connect {name}");
            return Err(());
        }

        self.message_ch = self.optional_pv(&mut rf, "message", "message", "");
        self.filename_ch = self.optional_pv(&mut rf, "filename", "filename", "");
        self.full_pathname_ch = self.optional_pv(&mut rf, "fullPathName", "fullPathName", ".$");

        if !rf.goto_section("counter") {
            epics_base_rs::stdout_println!("saveData: section [counter] not found");
            return Err(());
        }
        let (n, name) = mac_id(&mut rf, PVNAME_STRINGSZ);
        if n == 0 {
            epics_base_rs::stdout_println!("saveData: counter pv name not defined");
            return Err(());
        }
        // connectCounter
        let (ch, up) = self.ca.connect(&name, 0.5);
        self.counter_ch = ch;
        if !up {
            epics_base_rs::stdout_println!("Can't connect counter {name}");
            epics_base_rs::stdout_println!("saveData: connectCounter({name}) failed ");
            return Err(());
        }

        if !rf.goto_section("fileSystem") {
            epics_base_rs::stdout_println!("saveData: section [fileSystem] not found");
            return Err(());
        }
        let (n, name) = mac_id(&mut rf, PVNAME_STRINGSZ);
        if n == 0 {
            epics_base_rs::stdout_println!("saveData: fileSystem pv name not defined");
            return Err(());
        }
        let name = joined(&name, ".$");
        if self
            .connect_long_string(&name, true, Msg::FileSystem)
            .is_none()
        {
            epics_base_rs::stdout_println!("saveData: connectFileSystem({name}) failed ");
            return Err(());
        }

        if !rf.goto_section("subdir") {
            epics_base_rs::stdout_println!("saveData: section [subdir] not found");
            return Err(());
        }
        let (n, name) = mac_id(&mut rf, PVNAME_STRINGSZ);
        if n == 0 {
            epics_base_rs::stdout_println!("saveData: subDir pv name not defined");
            return Err(());
        }
        let name = joined(&name, ".$");
        match self.connect_long_string(&name, true, Msg::FileSubdir) {
            Some(ch) => self.file_subdir_ch = Some(ch),
            None => {
                epics_base_rs::stdout_println!("saveData: connectSubdir({name}) failed ");
                return Err(());
            }
        }

        // We can run without the basename PV.
        if !rf.goto_section("basename") {
            epics_base_rs::stdout_println!("saveData: section [basename] not found");
        } else {
            let (n, name) = mac_id(&mut rf, PVNAME_STRINGSZ);
            if n == 0 {
                epics_base_rs::stdout_println!("saveData: baseName pv name not defined");
            } else {
                self.connect_long_string(&joined(&name, ".$"), false, Msg::FileBasename);
            }
        }

        if rf.goto_section("scanRecord") {
            while !rf.eos() {
                let (n, name) = mac_id(&mut rf, PVNAME_STRINGSZ);
                if n == 0 && rf.current() != Some(b',') {
                    // C loops here forever on a character that is neither
                    // an id nor a comment; step past it.
                    rf.read_char();
                    rf.skip_comment();
                    continue;
                }
                if rf.current() == Some(b',') {
                    rf.read_char();
                    let (_, hs) = mac_id(&mut rf, PVNAME_STRINGSZ);
                    epics_base_rs::stdout_println!(
                        "saveData: handshake PV '{hs}' ignored.  Using '{name}.AWAIT'"
                    );
                }
                let hand_shake = bounded(joined(&name, ".AWAIT"), PVNAME_STRINGSZ);
                let auto = bounded(joined(&name, ".AAWAIT"), PVNAME_STRINGSZ);
                debug!(2, "saveData: call connectScan({name},{hand_shake})\n");
                self.connect_scan(&name, &hand_shake, &auto);
            }
        }

        if rf.goto_section("extraPV") {
            while !rf.eos() {
                let (n, name) = mac_id(&mut rf, PVNAME_STRINGSZ);
                let desc = if rf.current() == Some(b'"') {
                    rf.read_string(PVNAME_STRINGSZ)
                } else {
                    PvString::new()
                };
                if n == 0 && desc.is_empty() {
                    // The same endless loop as [scanRecord] in C.
                    rf.read_char();
                    rf.skip_comment();
                    continue;
                }
                self.connect_pv(&name, &desc);
            }
        }

        if !rf.goto_section("realTime1D") {
            epics_base_rs::stdout_println!("saveData: section [realTime1D] not found");
        } else {
            let (n, name) = mac_id(&mut rf, PVNAME_STRINGSZ);
            if n == 0 {
                epics_base_rs::stdout_println!("saveData: realTime1D pv name not defined");
            } else {
                self.connect_real_time_1d(&name);
            }
        }

        self.monitor_scans();
        Ok(())
    }

    /// The optional `[message]` / `[filename]` / `[fullPathName]` PVs.
    fn optional_pv(
        &self,
        rf: &mut ReqFile,
        section: &str,
        what: &str,
        suffix: &str,
    ) -> Option<Chan> {
        if !rf.goto_section(section) {
            epics_base_rs::stdout_println!("saveData: section [{section}] not found");
            return None;
        }
        let (n, name) = mac_id(rf, PVNAME_STRINGSZ);
        if n == 0 {
            epics_base_rs::stdout_println!("saveData: {what} pv name not defined");
            return None;
        }
        self.ca
            .connect(bounded(joined(&name, suffix), PVNAME_STRINGSZ), 0.5)
            .0
    }

    /// `connectFileSystem` / `connectSubdir` / `connectBasename`: a `.$`
    /// long string monitored as `DBR_CHAR[256]`. `None` when it did not
    /// connect or cannot be monitored; `required` picks C's messages.
    fn connect_long_string(
        &mut self,
        name: &PvString,
        required: bool,
        msg: fn(PvString) -> Msg,
    ) -> Option<Chan> {
        let (ch, up) = self.ca.connect(name, 0.5);
        if !up {
            if required {
                epics_base_rs::stdout_println!(
                    "saveData: Unable to connect {name}\nsaveDataTask not initialized"
                );
            } else {
                epics_base_rs::stdout_println!("saveData: Unable to connect {name}");
            }
            return None;
        }
        let ch = ch?;
        let sub = self.ca.monitor(
            &ch,
            DBR_CHAR,
            COMPONENT_STRING_SIZE as u32,
            DBE_VALUE,
            move |s| {
                Some((
                    msg(bounded(value_string(&s.value), COMPONENT_STRING_SIZE)),
                    true,
                ))
            },
        );
        match sub {
            Some(sub) => self.subs.push(sub),
            None => {
                if required {
                    epics_base_rs::stdout_println!(
                        "saveData: Can't monitor {name}\nsaveDataTask not initialized"
                    );
                } else {
                    epics_base_rs::stdout_println!("saveData: Can't monitor {name}");
                }
                return None;
            }
        }
        Some(ch)
    }

    /// `connectRealTime1D`.
    fn connect_real_time_1d(&mut self, name: &PvString) {
        let (ch, up) = self.ca.connect(name, 0.5);
        let Some(ch) = ch.filter(|_| up) else {
            epics_base_rs::stdout_println!("saveData: Unable to connect {name}");
            return;
        };
        match self.ca.monitor(&ch, DBR_LONG, 1, DBE_DEFAULT, |s| {
            Some((
                Msg::RealTime1D(s.value.to_f64().unwrap_or(0.0) as i32),
                true,
            ))
        }) {
            Some(sub) => self.subs.push(sub),
            None => epics_base_rs::stdout_println!("saveData: Can't monitor {name}"),
        }
    }

    /// `connectRetryPVs`.
    fn connect_retry_pvs(&mut self) {
        let prefix = self.ioc_prefix.clone();
        let names = [
            "saveData_currRetries",
            "saveData_maxAllowedRetries",
            "saveData_totalRetries",
            "saveData_retryWaitInSecs",
            "saveData_abandonedWrites",
        ];
        let chans: Vec<Option<Chan>> = names
            .iter()
            .map(|n| self.ca.search(bounded(joined(&prefix, n), PVNAME_STRINGSZ)))
            .collect();
        let up = self
            .ca
            .pend(&chans.iter().map(Option::as_ref).collect::<Vec<_>>(), 0.5);
        if up.iter().any(|&u| !u) {
            epics_base_rs::stdout_println!("saveData: Can't connect to some or all retry PVs");
        }
        let [curr, max, total, wait, abandoned] =
            <[Option<Chan>; 5]>::try_from(chans).unwrap_or_else(|_| unreachable!("five names"));
        self.curr_retries_ch = curr;
        self.total_retries_ch = total;
        self.abandoned_writes_ch = abandoned;
        if let Some(ch) = max {
            let sub = self.ca.monitor(&ch, DBR_LONG, 1, DBE_DEFAULT, |s| {
                // maxAllowedRetriesMonitor
                let i = s.value.to_f64().unwrap_or(-1.0) as i64;
                if i >= 0 {
                    MAX_ALLOWED_RETRIES.store(i, Ordering::Relaxed);
                }
                epics_base_rs::stdout_println!(
                    "saveData:maxAllowedRetries = {}",
                    MAX_ALLOWED_RETRIES.load(Ordering::Relaxed)
                );
                None
            });
            match sub {
                Some(sub) => self.subs.push(sub),
                None => epics_base_rs::stdout_println!(
                    "saveData: Can't monitor {prefix}saveData_maxAllowedRetries.  Using default of {}",
                    MAX_ALLOWED_RETRIES.load(Ordering::Relaxed)
                ),
            }
        }
        if let Some(ch) = wait {
            let sub = self.ca.monitor(&ch, DBR_LONG, 1, DBE_DEFAULT, |s| {
                // retryWaitInSecsMonitor
                let i = s.value.to_f64().unwrap_or(-1.0) as i64;
                if i >= 0 {
                    RETRY_WAIT_IN_SECS.store(i, Ordering::Relaxed);
                }
                epics_base_rs::stdout_println!(
                    "saveData:retryWaitInSecs = {}",
                    RETRY_WAIT_IN_SECS.load(Ordering::Relaxed)
                );
                None
            });
            match sub {
                Some(sub) => self.subs.push(sub),
                None => epics_base_rs::stdout_println!(
                    "saveData: Can't monitor {prefix}saveData_retryWaitInSecs.  Using default of {}",
                    RETRY_WAIT_IN_SECS.load(Ordering::Relaxed)
                ),
            }
        }
    }

    /// `connectPV`.
    fn connect_pv(&mut self, pv: &PvString, desc: &PvString) {
        let (ch, up) = self.ca.connect(pv, 10.0);
        let Some(ch) = ch.filter(|_| up) else {
            epics_base_rs::stdout_println!("saveData: Unable to connect to {pv}");
            return;
        };
        let Some(dbr_type) = ch.native_type().map(extra_dbr_type) else {
            epics_base_rs::stdout_println!("saveData: {pv} has an unsupported type");
            return;
        };
        let count = extra_count(&ch, dbr_type) as usize;
        // `pval` zeroed at `count` elements until the first get lands.
        let value = match dbr_type {
            DBR_STRING => ExtraValue::String(PvString::new()),
            DBR_CTRL_CHAR => ExtraValue::Char {
                units: PvString::new(),
                value: vec![0; count],
            },
            DBR_CTRL_SHORT => ExtraValue::Short {
                units: PvString::new(),
                value: vec![0; count],
            },
            DBR_CTRL_LONG => ExtraValue::Long {
                units: PvString::new(),
                value: vec![0; count],
            },
            DBR_CTRL_FLOAT => ExtraValue::Float {
                units: PvString::new(),
                value: vec![0.0; count],
            },
            _ => ExtraValue::Double {
                units: PvString::new(),
                value: vec![0.0; count],
            },
        };
        let node = Arc::new(ExtraPv {
            name: bounded(pv, PVNAME_STRINGSZ),
            state: Mutex::new(ExtraPvState {
                desc: bounded(desc, MAX_STRING_SIZE),
                value,
            }),
        });
        let extra = ExtraChan {
            ch,
            dbr_type,
            pv: node.clone(),
        };
        // a first image of the value
        self.get_extra(&extra);

        if desc.is_empty() {
            // The req file gave no description: the record's DESC.
            let name = desc_name(pv);
            let (dch, up) = self.ca.connect(&name, 10.0);
            match dch.filter(|_| up) {
                None => epics_base_rs::stdout_println!("saveData: Unable to connect to {name}"),
                Some(dch) => {
                    // extraDescCallback
                    let node = node.clone();
                    self.ca.ctx.spawn(async move {
                        if let Ok(s) = dch.get(DBR_STRING, 1).await {
                            node.state.lock().desc =
                                bounded(value_string(&s.value), MAX_STRING_SIZE);
                        }
                    });
                }
            }
        }
        self.extra.push(node);
        self.extra_chans.push(extra);
    }

    /// `ca_array_get_callback(.., extraValCallback)` of one extra PV.
    fn get_extra(&self, extra: &ExtraChan) {
        let (ch, dbr_type, node) = (extra.ch.clone(), extra.dbr_type, extra.pv.clone());
        let count = extra_count(&ch, dbr_type);
        self.ca.ctx.spawn(async move {
            if let Ok(s) = ch.get(dbr_type, count).await {
                node.state.lock().value = extra_value(dbr_type, &s);
            }
        });
    }

    /// `getExtraPV`.
    fn get_extra_pvs(&self) {
        for extra in &self.extra_chans {
            self.get_extra(extra);
        }
    }

    /// `connectScan`.
    fn connect_scan(&mut self, name: &PvString, hand_shake: &PvString, auto_hand_shake: &PvString) {
        debug!(1, "connectScan({name})...\n");
        let ca = &self.ca;
        let mut scan = Scan::new(bounded(name, PVNAME_STRINGSZ));
        let mut c = ScanChans::new();

        c.hand_shake = ca.search(hand_shake);
        ca.pend(&[c.hand_shake.as_ref()], 1.0);
        c.auto_hand_shake = ca.search(auto_hand_shake);
        ca.pend(&[c.auto_hand_shake.as_ref()], 1.0);
        ca.put(c.auto_hand_shake.as_ref(), EpicsValue::Short(1));

        let field = |f: &str| ca.search(joined(&scan.name, &format!(".{f}")));
        c.data = field("DATA");
        c.mpts = field("MPTS");
        c.npts = field("NPTS");
        c.cpt = field("CPT");
        c.bcpt = field("BCPT");
        let up = ca.pend(
            &[&c.data, &c.mpts, &c.npts, &c.cpt, &c.bcpt].map(Option::as_ref),
            5.0,
        );
        if up.iter().any(|&u| !u) {
            epics_base_rs::stdout_println!("saveData: Unable to connect to {}", scan.name);
            self.disconnect_scan(c);
            return;
        }

        for i in 0..SCAN_NBP {
            let n = i + 1;
            c.pxnv[i] = field(&format!("P{n}NV"));
            c.pxpv[i] = field(&format!("P{n}PV"));
            c.pxsm[i] = field(&format!("P{n}SM"));
            c.rxnv[i] = field(&format!("R{n}NV"));
            c.rxpv[i] = field(&format!("R{n}PV"));
            c.pxra[i] = field(&format!("P{n}RA"));
            c.rxcv[i] = field(&format!("R{n}CV"));
        }
        for i in 0..SCAN_NBD {
            let n = i + 1;
            c.dxnv[i] = field(&format!("D{n:02}NV"));
            c.dxpv[i] = field(&format!("D{n:02}PV"));
            c.dxda[i] = field(&format!("D{n:02}DA"));
            c.dxcv[i] = field(&format!("D{n:02}CV"));
        }
        for i in 0..SCAN_NBT {
            let n = i + 1;
            c.txnv[i] = field(&format!("T{n}NV"));
            c.txpv[i] = field(&format!("T{n}PV"));
            c.txcd[i] = field(&format!("T{n}CD"));
        }
        let up = ca.pend(&c.devices(), 5.0);
        let mut up = up.into_iter();
        let mut take = |n: usize| (&mut up).take(n).all(|u| u);
        let pos_up: Vec<bool> = (0..SCAN_NBP).map(|_| take(7)).collect();
        let det_up: Vec<bool> = (0..SCAN_NBD).map(|_| take(4)).collect();
        let trg_up: Vec<bool> = (0..SCAN_NBT).map(|_| take(3)).collect();
        let nc = pos_up.iter().filter(|&&u| !u).count();
        for (i, _) in pos_up.iter().enumerate().filter(|(_, u)| !**u) {
            for ch in [
                &mut c.pxnv[i],
                &mut c.pxpv[i],
                &mut c.pxsm[i],
                &mut c.rxnv[i],
                &mut c.rxpv[i],
                &mut c.pxra[i],
                &mut c.rxcv[i],
            ] {
                *ch = None;
            }
            scan.pos[i].pxpv = PvString::new();
            scan.pos[i].pxsm = PvString::new();
            scan.pos[i].rxpv = PvString::new();
        }
        if nc > 0 {
            epics_base_rs::stdout_println!(
                "saveDataTask warning: {}: {nc} positioner(s) not connected",
                scan.name
            );
        }
        let nc = det_up.iter().filter(|&&u| !u).count();
        for (i, _) in det_up.iter().enumerate().filter(|(_, u)| !**u) {
            for ch in [
                &mut c.dxnv[i],
                &mut c.dxpv[i],
                &mut c.dxda[i],
                &mut c.dxcv[i],
            ] {
                *ch = None;
            }
            scan.det[i].dxpv = PvString::new();
        }
        if nc > 0 {
            epics_base_rs::stdout_println!(
                "saveDataTask warning: {}: {nc} detector(s) not connected",
                scan.name
            );
        }
        let nc = trg_up.iter().filter(|&&u| !u).count();
        for (i, _) in trg_up.iter().enumerate().filter(|(_, u)| !**u) {
            for ch in [&mut c.txnv[i], &mut c.txpv[i], &mut c.txcd[i]] {
                *ch = None;
            }
            scan.trg[i].txpv = PvString::new();
            scan.trg[i].txpv_rec = PvString::new();
        }
        if nc > 0 {
            epics_base_rs::stdout_println!(
                "saveDataTask warning: {}: {nc} trigger(s) not connected",
                scan.name
            );
        }

        // MPTS sizes the buffers.
        let mpts = c.mpts.as_ref().and_then(|ch| ca.get(ch, DBR_LONG, 1, 5.0));
        let Some(mpts) = mpts else {
            epics_base_rs::stdout_print!(
                "saveData: {}: Unable to read MPTS. Aborting connection",
                scan.name
            );
            self.disconnect_scan(c);
            return;
        };
        scan.mpts = mpts.value.to_f64().unwrap_or(0.0) as i64;
        debug!(
            1,
            "connectScan({name}): allocating {} pts for positioners\n", scan.mpts
        );
        for i in 0..SCAN_NBP {
            if c.pxra[i].is_some() {
                scan.pos[i].pxra = vec![0.0; scan.mpts.max(0) as usize];
            }
        }
        // Detector arrays wait for a valid D<n>NV (proc_scan_dxnv).
        *c.cpt_time.lock() = Instant::now();
        self.scans.push(scan);
        self.chans.push(c);
        debug!(1, "connectScan({name}) OK\n");
    }

    /// `disconnectScan`: dropping the channels clears them.
    fn disconnect_scan(&self, c: ScanChans) {
        if c.auto_hand_shake.is_some() {
            self.ca
                .put(c.auto_hand_shake.as_ref(), EpicsValue::Short(0));
        }
    }

    /// `monitorScans`: every DATA first, so their events keep their order.
    fn monitor_scans(&mut self) {
        for i in 0..self.scans.len() {
            self.monitor_scan(i, 0);
        }
        for i in 0..self.scans.len() {
            self.monitor_scan(i, 1);
        }
        self.update_scans();
    }

    /// `monitorScan`.
    fn monitor_scan(&mut self, scan: usize, pass: u8) {
        let ca = &self.ca;
        let name = self.scans[scan].name.clone();
        debug!(1, "monitorScan({name})...\n");
        let c = &mut self.chans[scan];
        let mut sub = |ch: &Option<Chan>,
                       t: u16,
                       f: Box<dyn Fn(Snapshot) -> Option<(Msg, bool)> + Send + Sync>|
         -> bool {
            let Some(ch) = ch else { return false };
            match ca.monitor(ch, t, 1, DBE_DEFAULT, f) {
                Some(s) => {
                    c.subs.push(s);
                    true
                }
                None => {
                    epics_base_rs::stdout_println!("Unable to monitor {name}");
                    false
                }
            }
        };
        let short = |s: &Snapshot| s.value.to_f64().unwrap_or(0.0) as i16;
        if pass == 0 {
            let breaks = c.breaks.clone();
            if let Some(ch) = &c.data {
                let (breaks, unsettled) = (breaks.clone(), c.unsettled.clone());
                let sub = ch.subscribe_connection(Box::new(move |state| {
                    if state == Connection::Disconnected {
                        breaks.fetch_add(1, Ordering::Relaxed);
                    }
                    unsettled.store(true, Ordering::Relaxed);
                }));
                c.data_conn = sub.ok();
            }
            sub(
                &c.data.clone(),
                DBR_TIME_SHORT,
                Box::new(move |s| {
                    Some((
                        Msg::Data(Data {
                            scan,
                            stamp: s.timestamp,
                            val: short(&s),
                            breaks: breaks.load(Ordering::Relaxed),
                        }),
                        true,
                    ))
                }),
            );
            return;
        }
        if c.npts.is_none() {
            epics_base_rs::stdout_println!("Unable to monitor {name} npts field");
            return;
        }
        if !sub(
            &c.npts.clone(),
            DBR_LONG,
            Box::new(move |s| {
                Some((
                    Msg::Npts {
                        scan,
                        val: s.value.to_f64().unwrap_or(0.0) as i32,
                    },
                    true,
                ))
            }),
        ) {
            return;
        }
        for i in 0..SCAN_NBP {
            let (nv, sm, rnv) = (c.pxnv[i].clone(), c.pxsm[i].clone(), c.rxnv[i].clone());
            if nv.is_none() || sm.is_none() || rnv.is_none() {
                debug!(2, "Unable to monitor {name} positioner {i}\n");
                return;
            }
            let ok = sub(
                &nv,
                DBR_SHORT,
                Box::new(move |s| {
                    Some((
                        Msg::Pxnv {
                            scan,
                            i,
                            val: short(&s),
                        },
                        true,
                    ))
                }),
            ) && sub(
                &sm,
                DBR_STRING,
                Box::new(move |s| {
                    Some((
                        Msg::Pxsm {
                            scan,
                            i,
                            val: value_string(&s.value),
                        },
                        true,
                    ))
                }),
            ) && sub(
                &rnv,
                DBR_SHORT,
                Box::new(move |s| {
                    Some((
                        Msg::Rxnv {
                            scan,
                            i,
                            val: short(&s),
                        },
                        true,
                    ))
                }),
            );
            if !ok {
                return;
            }
        }
        for i in 0..SCAN_NBD {
            let nv = c.dxnv[i].clone();
            if nv.is_none() {
                debug!(2, "Unable to monitor {name} detector {i}\n");
                return;
            }
            if !sub(
                &nv,
                DBR_SHORT,
                Box::new(move |s| {
                    Some((
                        Msg::Dxnv {
                            scan,
                            i,
                            val: short(&s),
                        },
                        true,
                    ))
                }),
            ) {
                return;
            }
        }
        for i in 0..SCAN_NBT {
            let (nv, cd) = (c.txnv[i].clone(), c.txcd[i].clone());
            if nv.is_none() || cd.is_none() {
                debug!(2, "Unable to monitor {name} trigger {i}\n");
                return;
            }
            let ok = sub(
                &nv,
                DBR_SHORT,
                Box::new(move |s| {
                    Some((
                        Msg::Txnv {
                            scan,
                            i,
                            val: short(&s),
                        },
                        true,
                    ))
                }),
            ) && sub(
                &cd,
                DBR_FLOAT,
                Box::new(move |s| {
                    Some((
                        Msg::Txcd {
                            scan,
                            i,
                            val: s.value.to_f64().unwrap_or(0.0) as f32,
                        },
                        true,
                    ))
                }),
            );
            if !ok {
                return;
            }
        }
        debug!(1, "monitorScan({name}) OK\n");
    }

    /// `updateScan`: find the inner scan this one's triggers start, and
    /// keep `.CPT` monitored while there is one or data is written point
    /// by point.
    fn update_scan(&mut self, scan: usize) {
        debug!(2, "updateScan:entry for '{}'\n", self.scans[scan].name);
        let mut nxt = None;
        for t in &self.scans[scan].trg {
            if t.txsc == 0 && t.txcd != 0.0 {
                debug!(
                    2,
                    "updateScan:{}: calling searchScan({})\n", self.scans[scan].name, t.txpv_rec
                );
                nxt = self.search_scan(&t.txpv_rec);
                if nxt.is_some() {
                    break;
                }
            }
        }
        let was = std::mem::replace(&mut self.scans[scan].nxt, nxt);
        if nxt != was
            && mda::chain(&self.scans, scan)
                .iter()
                .any(|&c| self.scans[c].nxt == Some(scan))
        {
            epics_base_rs::stdout_println!(
                "saveData: the links of scan '{}' lead back to it",
                self.scans[scan].name
            );
        }
        if nxt.is_none() && self.real_time_1d == 0 {
            if self.chans[scan].cpt_sub.take().is_some() {
                debug!(
                    2,
                    "updateScan:{}: clear .CPT subscription\n", self.scans[scan].name
                );
            }
        } else if self.chans[scan].cpt_sub.is_none() {
            debug!(
                2,
                "updateScan:{}: subscribe to .CPT\n", self.scans[scan].name
            );
            let cpt_time = self.chans[scan].cpt_time.clone();
            let sub = self.chans[scan].cpt.clone().and_then(|ch| {
                let cpt = cpt_monitor(scan, cpt_time);
                self.ca.monitor_queue(&ch, DBR_LONG, 1, DBE_VALUE, cpt)
            });
            match sub {
                Some(sub) => self.chans[scan].cpt_sub = Some(sub),
                None => debug!(2, "Unable to monitor {}.CPT\n", self.scans[scan].name),
            }
        }
        debug!(
            2,
            "updateScan:exit cpt_monitored = {}\n",
            i32::from(self.chans[scan].cpt_sub.is_some())
        );
    }

    fn update_scans(&mut self) {
        for i in 0..self.scans.len() {
            self.update_scan(i);
        }
    }

    fn take(&mut self, msg: Msg) {
        self.ahead.push_back(msg);
        while let Some(msg) = self.ahead.pop_front() {
            self.dispatch(msg);
        }
    }

    fn dispatch(&mut self, msg: Msg) {
        if msg.scan().is_some_and(|scan| !self.settled(scan)) {
            return;
        }
        match msg {
            Msg::Data(d) | Msg::Steps(d, _) if self.is_old(&d) => {}
            Msg::Data(_) | Msg::Steps(..) if self.misses_a_record() => {
                self.ahead.push_front(msg);
                self.hear_the_lost();
            }
            Msg::Data(d) => {
                self.ahead.push_front(msg);
                self.work_out(0, d);
            }
            Msg::Steps(d, []) if d.val == 1 => self.hand_shake_done(d.scan),
            Msg::Steps(_, []) => {}
            Msg::Steps(d, _) => {
                self.ahead.push_front(msg);
                self.take_step(d.scan);
            }
            Msg::Npts { scan, val } => {
                debug!(2, "saveDataTask: MSG_SCAN_NPTS, val={val}\n");
                self.scans[scan].next_npts = i64::from(val);
                debug_msg!(
                    2,
                    "{} MSG_SCAN_NPTS({})\n",
                    self.scans[scan].name,
                    self.scans[scan].next_npts
                );
            }
            Msg::Cpt { scan, val } => {
                debug!(2, "saveDataTask: MSG_SCAN_CPT, val={val}\n");
                self.proc_scan_cpt(scan, i64::from(val));
            }
            Msg::Pxnv { scan, i, val } => self.proc_scan_pxnv(scan, i, val),
            Msg::Rxnv { scan, i, val } => self.proc_scan_rxnv(scan, i, val),
            Msg::Dxnv { scan, i, val } => self.proc_scan_dxnv(scan, i, val),
            Msg::Txnv { scan, i, val } => self.proc_scan_txnv(scan, i, val),
            Msg::Txcd { scan, i, val } => {
                self.scans[scan].trg[i].txcd = val;
                self.update_scan(scan);
            }
            Msg::Pxsm { scan, i, val } => {
                self.scans[scan].pos[i].pxsm = bounded(val, MAX_STRING_SIZE);
            }
            Msg::Desc { dest, val, watch } => {
                if watch.strong_count() == 0 {
                    return;
                }
                // proc_desc
                let val = bounded(val, MAX_STRING_SIZE);
                match dest {
                    Dest::Pxds(s, i) => self.scans[s].pos[i].pxds = val,
                    Dest::Rxds(s, i) => self.scans[s].pos[i].rxds = val,
                    Dest::Dxds(s, i) => self.scans[s].det[i].dxds = val,
                }
            }
            Msg::FileSystem(fs) => {
                debug_msg!(2, "MSG_FILE_SYSTEM({fs})\n");
                self.remount_file_system(&fs);
            }
            Msg::FileSubdir(sd) => self.proc_file_subdir(&sd),
            Msg::FileBasename(bn) => {
                debug_msg!(2, "MSG_FILE_BASENAME({bn})\n");
                self.basename = bounded(bn, COMPONENT_STRING_SIZE);
            }
            Msg::RealTime1D(val) => {
                if self.real_time_1d != val {
                    self.real_time_1d = val;
                    self.update_scans();
                }
            }
            Msg::Info(name, reply) => {
                let text = match name {
                    Some(name) => self
                        .search_scan(&name.into())
                        .map(|i| self.info_scan(i))
                        .unwrap_or_default(),
                    None => self.info(),
                };
                let _ = reply.send(text);
            }
            Msg::Priority(p) => {
                apply_to_current_thread(ThreadPriority::Custom(p));
            }
        }
    }

    /// Wait for the channels of `scan`'s record, which return one by one
    /// after a break. `false` while none is back: what came from the record
    /// is then from before the break, and its monitors tell it again.
    fn settled(&mut self, scan: usize) -> bool {
        let c = &mut self.chans[scan];
        while c.unsettled.swap(false, Ordering::Relaxed) {
            let mut all = c.devices();
            all.extend([&c.data, &c.npts, &c.cpt, &c.bcpt].map(Option::as_ref));
            if all.iter().flatten().all(|ch| ch.native_type().is_none()) {
                c.unsettled.store(true, Ordering::Relaxed);
                return false;
            }
            all.push(c.hand_shake.as_ref());
            self.ca.pend(&all, 5.0);
            c.stale = true;
        }
        true
    }

    /// Whether `d` is from before a break: the record tells anew where it is.
    fn is_old(&self, d: &Data) -> bool {
        d.breaks < self.chans[d.scan].breaks.load(Ordering::Relaxed)
    }

    /// Whether a record is still to tell where it is after a break.
    fn misses_a_record(&self) -> bool {
        let owes = |c: &ScanChans| c.breaks.load(Ordering::Relaxed) > c.told.max(c.given_up);
        self.chans.iter().any(owes)
    }

    /// Wait for what each lost record tells first, and work it out where it
    /// is in the queue. They return in any order, and what the break hid of one
    /// scan may be inside another's run.
    fn hear_the_lost(&mut self) {
        let until = deadline_from_now(Duration::from_secs(5));
        let mut at = 0;
        while self.misses_a_record() {
            if at == self.ahead.len() {
                let left = until.saturating_duration_since(Instant::now());
                let Ok(Some(msg)) = self.ca.run(timeout(left, self.rx.recv())) else {
                    for c in &mut self.chans {
                        c.given_up = c.breaks.load(Ordering::Relaxed);
                    }
                    return;
                };
                self.ahead.push_back(msg);
            }
            match self.ahead[at] {
                Msg::Data(d) | Msg::Steps(d, _) if self.is_old(&d) => _ = self.ahead.remove(at),
                Msg::Data(d) if d.breaks > self.chans[d.scan].told => self.work_out(at, d),
                _ => at += 1,
            }
        }
    }

    /// Put what `d` tells of in its place `at` in the queue, or nothing when
    /// its record is away. It stays when a channel is lost under this.
    fn work_out(&mut self, at: usize, d: Data) {
        debug!(2, "saveDataTask: MSG_SCAN_DATA, val={}\n", d.val);
        if !self.settled(d.scan) {
            self.ahead.remove(at);
        } else if let Some(steps) = self.data_steps(d) {
            self.ahead[at] = Msg::Steps(d, steps);
        }
    }

    /// The place in the queue of the steps `scan` has yet to take.
    fn steps_of(&self, scan: usize) -> Option<(usize, Data, &'static [i16])> {
        let left = |(at, msg): (usize, &Msg)| match *msg {
            Msg::Steps(d, steps @ [_, ..]) if d.scan == scan && !self.is_old(&d) => {
                Some((at, d, steps))
            }
            _ => None,
        };
        self.ahead.iter().enumerate().find_map(left)
    }

    /// Take the next step of `scan`, or the one of another that has to come
    /// before it. Nothing when a record is lost again.
    fn take_step(&mut self, scan: usize) {
        let mut path = vec![scan];
        let mut next = scan;
        while let Some(before) = self.before(next) {
            match before {
                Some(other) if !path.contains(&other) => {
                    path.push(other);
                    next = other;
                }
                _ => return self.step(next),
            }
        }
    }

    /// The scan with a step to take before the next one of `scan`: one inside it
    /// whose run goes before, or one around it that is not to wait for this
    /// run. `None` when a record is lost before it tells.
    fn before(&mut self, scan: usize) -> Option<Option<usize>> {
        let first = |t: &Self, s| t.steps_of(s).map(|(_, _, steps)| steps[0]);
        let ends = first(self, scan)? == 1;
        let others: Vec<_> = (0..self.scans.len())
            .filter_map(|s| Some((s, first(self, s)?)))
            .collect();
        if !ends {
            for &(s, _) in others.iter().filter(|(_, step)| *step == 0) {
                if !self.refresh(s) {
                    return None;
                }
            }
        }
        for (s, step) in others.into_iter().filter(|(s, _)| *s != scan) {
            let inside = match ends {
                true => self.scans[s].next_outer == Some(scan),
                false => self.scans[scan].nxt == Some(s),
            };
            if inside && (ends && step == 1 || self.goes_before(s, scan)?) {
                return Some(Some(s));
            }
            // one that ends may have got its link in the break
            let around = self.scans[scan].next_outer == Some(s)
                || self.chans[s].stale
                || self.scans[s].nxt == Some(scan);
            if !ends && around && !self.goes_before(scan, s)? {
                return Some(Some(s));
            }
        }
        Some(None)
    }

    /// Whether the next run of `inner` goes before the next step of `outer`:
    /// before a start if it began earlier, before an end if it was for a point
    /// of that run. `None` when the record is lost before it tells.
    fn goes_before(&mut self, inner: usize, outer: usize) -> Option<bool> {
        let began = self.starts(inner);
        let Some(&start) = began.iter().flatten().next() else {
            return Some(false);
        };
        let hidden = match self.starts(outer)[..] {
            [] => false,
            [None, ..] => return Some(false),
            [Some(at), ref later @ ..] => {
                let hidden = start >= at;
                if hidden && (began[0].is_some() || !later.is_empty()) {
                    return Some(false);
                }
                hidden
            }
        };
        let ends = self.steps_of(outer).is_some_and(|(_, _, s)| s[0] == 1);
        if !ends && !hidden {
            return Some(true);
        }
        if ends && self.scans[inner].next_outer != Some(outer) {
            return Some(false);
        }
        if !self.settled(outer) {
            return None;
        }
        let c = &self.chans[outer];
        let counts = self.ca.values(&[(&c.cpt, DBR_LONG), (&c.bcpt, DBR_LONG)]);
        if counts.iter().any(Option::is_none) && self.misses_a_record() {
            return None;
        }
        let count = |i: usize| Some(counts[i].as_ref()?.value.to_f64()? as i64);
        // the run it hides gave the one `outer` started a point, if that has one
        let later = hidden && count(0) != Some(0);
        // an abort leaves the run of a point that is not counted
        let full = ends && count(1).is_some_and(|n| self.scans[outer].inner_runs > n);
        Some(!later && !full)
    }

    /// The stamps of the starts of `scan` in the queue, `None` for one that
    /// its record told no more.
    fn starts(&self, scan: usize) -> Vec<Option<WallTime>> {
        let mut starts = Vec::new();
        for msg in &self.ahead {
            let (d, steps) = match msg {
                Msg::Data(d) => (d, std::slice::from_ref(&d.val)),
                Msg::Steps(d, steps) => (d, *steps),
                _ => continue,
            };
            let n = steps.iter().filter(|&&step| step == 0).count();
            if d.scan == scan && n > 0 && !self.is_old(d) {
                starts.resize(starts.len() + n - 1, None);
                starts.push(Some(d.stamp));
            }
        }
        starts
    }

    /// Take the first step `scan` has left.
    fn step(&mut self, scan: usize) {
        let Some((at, d, steps)) = self.steps_of(scan) else {
            return;
        };
        let (&step, rest) = steps.split_first().expect("a step is left");
        if rest.is_empty() {
            self.ahead.remove(at);
        } else {
            self.ahead[at] = Msg::Steps(d, rest);
        }
        // `d` has the stamp of its last run only
        self.chans[scan].run = if rest.contains(&0) {
            WallTime::UNIX_EPOCH
        } else {
            d.stamp
        };
        self.data_monitor(scan, step);
        self.proc_scan_data(scan, d.stamp, step);
        if step == 1 {
            self.hand_shake_done(scan);
        }
    }

    /// Give a start of `scan` the settings its record and those inside it hold
    /// now: after a break `.DATA` may tell of it before their monitors tell
    /// what changed. `false` when the record is lost again: it is told anew.
    fn refresh(&mut self, scan: usize) -> bool {
        let mut k = 0;
        while let Some(&s) = mda::chain(&self.scans, scan).get(k) {
            if self.settled(s) && std::mem::take(&mut self.chans[s].stale) {
                self.take_settings_told_before(s);
                self.read_settings(s);
            }
            k += 1;
        }
        let c = &self.chans[scan];
        !c.stale && !c.unsettled.load(Ordering::Relaxed)
    }

    /// Take the settings `scan`'s record told before the break ahead of the
    /// messages between: taken in turn they would replace those read now.
    fn take_settings_told_before(&mut self, scan: usize) {
        let resumed = |msg: &Msg| matches!(msg, Msg::Steps(d, _) if d.scan == scan);
        let end = self.ahead.iter().position(resumed).unwrap_or(0);
        let (told, others): (Vec<_>, Vec<_>) = self.ahead.drain(..end).partition(|msg| {
            let event = matches!(msg, Msg::Cpt { .. } | Msg::Data(_) | Msg::Steps(..));
            msg.scan() == Some(scan) && !event
        });
        for msg in others.into_iter().rev() {
            self.ahead.push_front(msg);
        }
        for msg in told {
            self.dispatch(msg);
        }
    }

    /// Take the settings `scan`'s record holds as its monitors would tell them.
    /// A link of the name it had is left: it was up, or no scan had started.
    /// Without a name it is none, whatever status is told or read.
    fn read_settings(&mut self, scan: usize) {
        let (c, s) = (&self.chans[scan], &self.scans[scan]);
        type Link<'a> = (
            [&'a Option<Chan>; 2],
            (i16, &'a PvString),
            usize,
            fn(usize, usize, i16) -> Msg,
        );
        let mut links: Vec<Link> = Vec::new();
        for (i, p) in s.pos.iter().enumerate() {
            links.push((
                [&c.pxnv[i], &c.pxpv[i]],
                (p.pxnv, &p.pxpv),
                i,
                |scan, i, val| Msg::Pxnv { scan, i, val },
            ));
            links.push((
                [&c.rxnv[i], &c.rxpv[i]],
                (p.rxnv, &p.rxpv),
                i,
                |scan, i, val| Msg::Rxnv { scan, i, val },
            ));
        }
        for (i, d) in s.det.iter().enumerate() {
            links.push((
                [&c.dxnv[i], &c.dxpv[i]],
                (d.dxnv, &d.dxpv),
                i,
                |scan, i, val| Msg::Dxnv { scan, i, val },
            ));
        }
        for (i, t) in s.trg.iter().enumerate() {
            links.push((
                [&c.txnv[i], &c.txpv[i]],
                (t.txnv, &t.txpv),
                i,
                |scan, i, val| Msg::Txnv { scan, i, val },
            ));
        }
        let mut reqs = vec![(&c.npts, DBR_LONG)];
        reqs.extend(c.pxsm.iter().map(|ch| (ch, DBR_STRING)));
        reqs.extend(c.txcd.iter().map(|ch| (ch, DBR_FLOAT)));
        reqs.extend(
            links
                .iter()
                .flat_map(|l| [(l.0[0], DBR_SHORT), (l.0[1], DBR_STRING)]),
        );
        let got = self.ca.values(&reqs);
        let mut got = got.into_iter().map(|v| v.map(|v| v.value));
        let mut next = || got.next().flatten();
        let mut told = Vec::new();
        if let Some(v) = next() {
            let val = v.to_f64().unwrap_or(0.0) as i32;
            told.push(Msg::Npts { scan, val });
        }
        for i in 0..SCAN_NBP {
            if let Some(v) = next() {
                let val = value_string(&v);
                told.push(Msg::Pxsm { scan, i, val });
            }
        }
        for i in 0..SCAN_NBT {
            if let Some(v) = next() {
                let val = v.to_f64().unwrap_or(0.0) as f32;
                told.push(Msg::Txcd { scan, i, val });
            }
        }
        for (_, (status, name), i, msg) in links {
            if let (Some(nv), Some(pv)) = (next(), next()) {
                let pv = bounded(value_string(&pv), PVNAME_STRINGSZ);
                let nv = match pv.is_empty() {
                    true => mda::XXNV_NOPV,
                    false => nv.to_f64().unwrap_or(0.0) as i16,
                };
                if pv != *name || pv.is_empty() && nv != status {
                    told.push(msg(scan, i, nv));
                }
            }
        }
        for msg in told {
            self.dispatch(msg);
        }
    }

    /// The starts (0) and ends (1) of its scan that `d` tells of. The record
    /// posts them in turn. After a reconnect, or for events the server dropped,
    /// `val` is only the state it is in now: of the last run told, which the
    /// stamp shows, as the record takes one at each start, or of a later one.
    /// `None` when the record is lost again: it tells anew.
    fn data_steps(&mut self, d: Data) -> Option<&'static [i16]> {
        let scan = d.scan;
        let same = self.chans[scan].run == d.stamp;
        let resumed = d.breaks > self.chans[scan].told;
        let steps: &[i16] = match (self.scans[scan].data, d.val) {
            (0, 0) if resumed && same => {
                if self.answer_lost(scan) && self.holds_a_run_before(scan, d.stamp)? {
                    self.hand_shake_done(scan);
                }
                &[]
            }
            (last, val) if last == val && same => &[],
            (1, 1) => &[0, 1],
            (0, 1) if resumed && !same => &[0, 1],
            (_, 1) => &[1],
            (1, _) if !resumed => &[0],
            (last, _) => match self.holds_a_run_before(scan, d.stamp)? {
                false => &[0],
                true if last == 1 && self.answer_lost(scan) => {
                    if self.holds_what_was_saved(scan)? {
                        self.hand_shake_done(scan);
                        &[0]
                    } else {
                        &[0, 1, 0]
                    }
                }
                true if last == 1 => &[0, 1, 0],
                true => &[1, 0],
            },
        };
        self.chans[scan].told = d.breaks;
        Some(steps)
    }

    /// Whether `scan`'s record, in the run it began at `stamp`, still has the
    /// arrays of an earlier one: `.AWAIT` is set, and not by the end of this.
    /// `None` when the record is lost before it tells.
    fn holds_a_run_before(&self, scan: usize, stamp: WallTime) -> Option<bool> {
        let c = &self.chans[scan];
        let get = |ch: &Option<Chan>, dbr| {
            let Some(ch) = ch else { return Some(None) };
            // nothing tells `val` anew if the server is only slow
            let got = (0..8).find_map(|_| self.ca.gets(&[(ch, dbr, 1)], 5.0)?.pop());
            match got {
                Some(Err(e)) if gone(&e) => None,
                got => Some(got.and_then(Result::ok)),
            }
        };
        let is = |s: &Snapshot, v| s.value.to_f64() == Some(v);
        let Some(held) = get(&c.hand_shake, DBR_SHORT) else {
            // missing alone, or with the record?
            get(&c.data, DBR_TIME_SHORT)?;
            return (!c.unsettled.load(Ordering::Relaxed)).then_some(false);
        };
        if held.is_none_or(|s| is(&s, 0.0)) {
            return Some(false);
        }
        let data = get(&c.data, DBR_TIME_SHORT)?;
        Some(data.is_some_and(|s| is(&s, 0.0) && s.timestamp == stamp))
    }

    /// Whether the last end of `scan` may still wait for its answer: a break
    /// took the put, or only the reply behind it.
    fn answer_lost(&mut self, scan: usize) -> bool {
        let answer = &mut self.chans[scan].answer;
        let lost = match std::mem::replace(answer, Answer::Taken) {
            Answer::Taken => false,
            Answer::Asked(reply) => {
                let reply = self.ca.run(timeout(Duration::from_secs(5), reply));
                !matches!(reply, Ok(Ok(_)))
            }
            Answer::Lost => true,
        };
        if lost {
            *answer = Answer::Lost;
        }
        lost
    }

    /// Whether the arrays `scan`'s record holds are the ones saved last.
    /// `None` when the record is lost before it tells.
    fn holds_what_was_saved(&self, scan: usize) -> Option<bool> {
        let (c, s) = (&self.chans[scan], &self.scans[scan]);
        let mut held = s.clone();
        let ask = |_| fetch_bcpt(&self.ca, c).filter(|_| fetch_arrays(&self.ca, c, &mut held));
        let Some(points) = (0..8).find_map(ask) else {
            return (!c.unsettled.load(Ordering::Relaxed)).then_some(false);
        };
        let pos = |s: &Scan| {
            s.pos
                .iter()
                .flat_map(|p| &p.pxra)
                .map(|v| v.to_bits())
                .collect::<Vec<_>>()
        };
        let det = |s: &Scan| {
            s.det
                .iter()
                .flat_map(|d| &d.dxda)
                .flatten()
                .map(|v| v.to_bits())
                .collect::<Vec<_>>()
        };
        Some(points == c.points && pos(&held) == pos(s) && det(&held) == det(s))
    }

    /// `dataMonitor`'s bookkeeping, done as the task takes the event.
    fn data_monitor(&mut self, scan: usize, val: i16) {
        debug!(5, "dataMonitor({}): (DATA={val})\n", self.scans[scan].name);
        if self.scans[scan].data != -1 {
            if val == 1 {
                self.ca.put(
                    self.chans[scan].hand_shake.as_ref(),
                    EpicsValue::Short(HANDSHAKE_BUSY),
                );
            }
            if val == 0 {
                let was = self.nb_scan_running;
                self.nb_scan_running += 1;
                if was == 0 {
                    // C's file_system/subdir/basename `.DISP` puts are
                    // commented out there, so only the message clears.
                    self.send_user_message("");
                }
            }
            debug!(2, "\n nb_scan_running={}\n", self.nb_scan_running);
        }
    }

    /// The retry loop around one file write.
    fn with_retries(&mut self, scan: usize, mut write: impl FnMut(&mut Self, bool) -> bool) {
        for s in &mut self.scans {
            s.saved_seek_pos = 0;
        }
        self.curr_retries = 0;
        self.put_long(self.curr_retries_ch.as_ref(), self.curr_retries);
        loop {
            if write(self, self.curr_retries != 0) {
                return;
            }
            self.curr_retries += 1;
            if self.curr_retries <= MAX_ALLOWED_RETRIES.load(Ordering::Relaxed) {
                let wait = RETRY_WAIT_IN_SECS.load(Ordering::Relaxed);
                epics_base_rs::stdout_println!("saveData: ...will retry in {wait} seconds");
                self.total_retries += 1;
                self.put_long(self.total_retries_ch.as_ref(), self.total_retries);
                self.put_long(self.curr_retries_ch.as_ref(), self.curr_retries);
                std::thread::sleep(Duration::from_secs(wait.max(0) as u64));
            } else {
                epics_base_rs::stdout_println!(
                    "saveData: *******************************************"
                );
                epics_base_rs::stdout_println!(
                    "saveData: too many retries; abandoning data from scan '{}'",
                    self.scans[scan].name
                );
                epics_base_rs::stdout_println!(
                    "saveData: *******************************************"
                );
                self.abandoned_writes += 1;
                self.put_long(self.abandoned_writes_ch.as_ref(), self.abandoned_writes);
                return;
            }
        }
    }

    /// The record may use its arrays again.
    fn hand_shake_done(&mut self, scan: usize) {
        let c = &mut self.chans[scan];
        if let Some(ch) = &c.hand_shake {
            debug!(
                5,
                "proc_scan_data({}): done writing file {}; putting {HANDSHAKE_DONE} to .AWAIT\n",
                self.scans[scan].name,
                self.scans[scan].fname
            );
            let done = EpicsValue::Short(HANDSHAKE_DONE);
            c.answer = self.ca.put_asked(ch, done);
        }
    }

    /// `proc_scan_data`.
    fn proc_scan_data(&mut self, scan: usize, stamp: WallTime, val: i16) {
        debug!(
            5,
            "proc_scan_data({}):entry:pmsg->val={val}\n", self.scans[scan].name
        );
        if self.scans[scan].data == -1 {
            // only once, at init
            self.scans[scan].data = val;
            return;
        }
        let saved =
            self.save_status != STATUS_INACTIVE && self.save_status != STATUS_ACTIVE_FS_ERROR;
        if val == 0 {
            mda::begin(&mut self.scans, scan, saved);
        }
        if !saved {
            if val == 0 {
                self.send_user_message("Scan not being saved !!!!!");
            } else {
                self.nb_scan_running -= 1;
                debug!(
                    2,
                    "(save_status inactive) nb_scan_running={}\n", self.nb_scan_running
                );
                if self.nb_scan_running < 0 {
                    epics_base_rs::stdout_println!(
                        "proc_scan_data({}): nb_scan_running was {}.  Set to zero.",
                        self.scans[scan].name,
                        self.nb_scan_running
                    );
                    self.nb_scan_running = 0;
                }
                mda::end(&mut self.scans, scan);
            }
            self.scans[scan].data = val;
            return;
        }

        if val == 0 {
            self.scan_started(scan, stamp);
        } else if self.scans[scan].data == 0 && val == 1 {
            self.scan_ended(scan);
        }
        debug!(
            5,
            "proc_scan_data({}): exit({val})\n", self.scans[scan].name
        );
    }

    fn scan_started(&mut self, scan: usize, stamp: WallTime) {
        debug!(2, "scan started: {}\n", self.scans[scan].name);
        let ca = &self.ca;
        let c = &self.chans[scan];
        let s = &mut self.scans[scan];
        s.data = 0;

        let mut reqs: Vec<(&Chan, u16, u32)> = Vec::new();
        let mut slots = Vec::new();
        for i in 0..SCAN_NBP {
            if s.pos[i].saved {
                if let Some(ch) = &c.pxeu[i] {
                    reqs.push((ch, DBR_CTRL_DOUBLE, 1));
                    slots.push((0, i));
                }
                if let Some(ch) = &c.rxeu[i] {
                    reqs.push((ch, DBR_CTRL_DOUBLE, 1));
                    slots.push((1, i));
                }
            }
        }
        for i in 0..SCAN_NBD {
            if s.det[i].saved {
                if let Some(ch) = &c.dxeu[i] {
                    reqs.push((ch, DBR_CTRL_FLOAT, 1));
                    slots.push((2, i));
                }
            }
        }
        s.cpt = 0;
        match ca.gets(&reqs, 2.0) {
            None => epics_base_rs::stdout_println!("saveData: Unable to get all pos/rdb/det units"),
            Some(got) => {
                for ((kind, i), snap) in slots.into_iter().zip(got) {
                    let Ok(snap) = snap else { continue };
                    let u = units(&snap);
                    match kind {
                        0 => s.pos[i].pxeu = u,
                        1 => s.pos[i].rxeu = u,
                        _ => s.det[i].dxeu = u,
                    }
                }
            }
        }

        if self.scans[scan].outer.is_none() {
            debug!(3, "Outermost scan\n");
            match self.counter_ch.as_ref() {
                None => epics_base_rs::stdout_println!("saveData: unable to get scan number !!!"),
                Some(ch) => match self.ca.get(ch, DBR_LONG, 1, 0.5) {
                    None => {
                        epics_base_rs::stdout_println!("saveData: unable to get scan number !!!")
                    }
                    Some(v) => self.scans[scan].counter = v.value.to_f64().unwrap_or(0.0) as i64,
                },
            }
            if self.basename.is_empty() {
                self.basename = bounded(&self.ioc_prefix, COMPONENT_STRING_SIZE);
            }
            let counter = self.scans[scan].counter;
            let stem = [self.basename.as_bytes(), format!("{counter:04}").as_bytes()].concat();
            self.scans[scan].name_file(&self.server_pathname, &stem);
            self.last_named = scan;
            let (scans, _, mut io) = self.io();
            io.writing_to(scan, &scans[scan].fname);
            self.put_long(self.counter_ch.as_ref(), counter + 1);
            self.get_extra_pvs();
        }

        self.scans[scan].stamp = epics_time_to_strftime(STAMP_FORMAT, stamp);
        self.with_retries(scan, |t, retry| {
            let (scans, _, mut io) = t.io();
            mda::write_headers(scans, scan, retry, &mut io)
        });
    }

    fn scan_ended(&mut self, scan: usize) {
        self.scans[scan].data = 1;
        if self.scans[scan].header != Header::Unsaved {
            self.with_retries(scan, |t, retry| {
                if !t.settled(scan) {
                    return false;
                }
                let Some(points) = fetch_bcpt(&t.ca, &t.chans[scan]) else {
                    return false;
                };
                t.chans[scan].points = points;
                t.scans[scan].bcpt = points.min(t.scans[scan].npts);
                let (scans, chans, mut io) = t.io();
                let ca = io.ca;
                let c = &chans[scan];
                mda::write_headers(scans, scan, retry, &mut io)
                    && mda::write_scan_rec_completed(&mut scans[scan], retry, &mut io, |s| {
                        fetch_arrays(ca, c, s)
                    })
            });
        }
        mda::end(&mut self.scans, scan);
        self.nb_scan_running -= 1;
        debug!(
            2,
            "(save_status active) nb_scan_running={}\n", self.nb_scan_running
        );
    }

    /// `proc_scan_cpt`.
    fn proc_scan_cpt(&mut self, scan: usize, val: i64) {
        if self.save_status == STATUS_INACTIVE || self.save_status == STATUS_ACTIVE_FS_ERROR {
            return;
        }
        self.scans[scan].cpt = val;
        let s = &self.scans[scan];
        if s.data != 0 || s.header != Header::Written || !(1..=s.npts).contains(&s.cpt) {
            return;
        }
        debug!(
            2,
            "saveData:proc_scan_cpt: saving {}[{}] to {}\n",
            s.name,
            s.cpt - 1,
            s.fname
        );
        let c = &self.chans[scan];
        let mut reqs: Vec<(&Chan, u16, u32)> = Vec::new();
        let mut slots = Vec::new();
        for i in 0..SCAN_NBP {
            if let (true, Some(ch)) = (s.pos[i].saved, &c.rxcv[i]) {
                reqs.push((ch, DBR_DOUBLE, 1));
                slots.push((true, i));
            }
        }
        for i in 0..SCAN_NBD {
            if let (true, Some(ch)) = (s.det[i].saved, &c.dxcv[i]) {
                reqs.push((ch, DBR_FLOAT, 1));
                slots.push((false, i));
            }
        }
        let Some(got) = self.ca.gets(&reqs, 0.5) else {
            epics_base_rs::stdout_println!(
                "saveData:proc_scan_cpt: unable to get current detector values !!!"
            );
            return;
        };
        let s = &mut self.scans[scan];
        for ((pos, i), snap) in slots.into_iter().zip(got) {
            let Some(v) = snap.ok().and_then(|snap| snap.value.to_f64()) else {
                continue;
            };
            if pos {
                s.pos[i].rxcv = v;
            } else {
                s.det[i].dxcv = v as f32;
            }
        }
        let opened = Instant::now();
        let (scans, _, mut io) = self.io();
        mda::write_cpt(&scans[scan], &mut io);
        debug!(
            1,
            "saveData:proc_scan_cpt:{} data point written ({:.3}s)\n",
            self.scans[scan].name,
            CFloat(f64::from(opened.elapsed().as_secs_f32()))
        );
    }

    /// `ca_search` + `ca_pend_io(2.0)` of `<record>.DESC`: its value, and a
    /// monitor of the later ones into `dest`. The start that had the name
    /// read again is next in the queue, ahead of what a monitor sends first.
    fn watch_desc(&self, pv: &PvString, dest: Dest) -> (Option<Watched>, Option<PvString>) {
        let name = desc_name(pv);
        let (ch, up) = self.ca.connect(&name, 2.0);
        let Some(ch) = ch.filter(|_| up) else {
            debug!(2, "Unable to connect {name}\n");
            return (None, None);
        };
        let desc = self.ca.get(&ch, DBR_STRING, 1, 2.0);
        let desc = desc.map(|s| bounded(value_string(&s.value), MAX_STRING_SIZE));
        let _alive = Arc::new(());
        let watch = Arc::downgrade(&_alive);
        let _sub = self.ca.monitor(&ch, DBR_STRING, 1, DBE_DEFAULT, move |s| {
            Some((
                Msg::Desc {
                    dest,
                    val: value_string(&s.value),
                    watch: watch.clone(),
                },
                true,
            ))
        });
        let watched = Watched {
            _ch: ch,
            _sub,
            _alive,
        };
        (Some(watched), desc)
    }

    /// `ca_search` + `ca_pend_io(2.0)` of the PV itself, and a
    /// `DBR_CTRL_*` get for its units.
    fn connect_eu(&self, pv: &PvString, dbr_type: u16) -> (Option<Chan>, Option<PvString>) {
        let (ch, up) = self.ca.connect(pv, 2.0);
        let Some(ch) = ch.filter(|_| up) else {
            debug!(2, "Unable to connect {pv}\n");
            return (None, None);
        };
        let eu = self.ca.get(&ch, dbr_type, 1, 2.0).map(|s| units(&s));
        (Some(ch), eu)
    }

    /// A `.xxPV` name: the string, or `ERROR` when it cannot be read.
    fn get_name(&self, ch: &Option<Chan>, secs: f64) -> Option<PvString> {
        let ch = ch.as_ref()?;
        self.ca
            .get(ch, DBR_STRING, 1, secs)
            .map(|s| bounded(value_string(&s.value), PVNAME_STRINGSZ))
    }

    /// `proc_scan_pxnv`.
    fn proc_scan_pxnv(&mut self, scan: usize, i: usize, val: i16) {
        let p = &mut self.scans[scan].pos[i];
        p.pxnv = val;
        p.pxpv = PvString::new();
        p.pxds = PvString::new();
        p.pxeu = PvString::new();
        self.chans[scan].pxds[i] = None;
        self.chans[scan].pxeu[i] = None;
        if val == XXNV_OK {
            match self.get_name(&self.chans[scan].pxpv[i], 2.0) {
                None => {
                    debug!(2, "Unable to get {}.P{}PV\n", self.scans[scan].name, i + 1);
                    self.scans[scan].pos[i].pxpv = "ERROR".into();
                }
                Some(pv) => {
                    let (ds_ch, ds) = self.watch_desc(&pv, Dest::Pxds(scan, i));
                    self.chans[scan].pxds[i] = ds_ch;
                    let (ch, eu) = self.connect_eu(&pv, DBR_CTRL_DOUBLE);
                    self.chans[scan].pxeu[i] = ch;
                    let p = &mut self.scans[scan].pos[i];
                    p.pxpv = pv;
                    p.pxds = ds.unwrap_or_default();
                    p.pxeu = eu.unwrap_or_default();
                }
            }
        }
        debug_msg!(2, "{} MSG_SCAN_PXNV({val})\n", self.scans[scan].name);
    }

    /// `proc_scan_rxnv`: also takes the pseudo names `time` / `TIME`.
    fn proc_scan_rxnv(&mut self, scan: usize, i: usize, val: i16) {
        let p = &mut self.scans[scan].pos[i];
        p.rxnv = val;
        p.rxpv = PvString::new();
        p.rxds = PvString::new();
        p.rxeu = PvString::new();
        self.chans[scan].rxds[i] = None;
        self.chans[scan].rxeu[i] = None;
        match self.get_name(&self.chans[scan].rxpv[i], 0.5) {
            None => {
                debug!(2, "Unable to get {}.R{}PV\n", self.scans[scan].name, i + 1);
                self.scans[scan].pos[i].rxpv = "ERROR".into();
            }
            Some(pv) if val == XXNV_OK => {
                let (ds_ch, ds) = self.watch_desc(&pv, Dest::Rxds(scan, i));
                self.chans[scan].rxds[i] = ds_ch;
                let (ch, eu) = self.connect_eu(&pv, DBR_CTRL_DOUBLE);
                self.chans[scan].rxeu[i] = ch;
                let p = &mut self.scans[scan].pos[i];
                p.rxpv = pv;
                p.rxds = ds.unwrap_or_default();
                p.rxeu = eu.unwrap_or_default();
            }
            Some(pv) => {
                let p = &mut self.scans[scan].pos[i];
                if pv == "time" || pv == "TIME" {
                    p.rxnv = XXNV_OK;
                    p.rxeu = "second".into();
                    p.rxpv = pv;
                }
            }
        }
        debug_msg!(2, "{} MSG_SCAN_RXNV({val})\n", self.scans[scan].name);
    }

    /// `proc_scan_dxnv`.
    fn proc_scan_dxnv(&mut self, scan: usize, i: usize, val: i16) {
        let mpts = self.scans[scan].mpts.max(0) as usize;
        let d = &mut self.scans[scan].det[i];
        d.dxnv = val;
        d.dxpv = PvString::new();
        d.dxds = PvString::new();
        d.dxeu = PvString::new();
        self.chans[scan].dxds[i] = None;
        self.chans[scan].dxeu[i] = None;
        if val == XXNV_OK {
            if d.dxda.is_none() {
                d.dxda = Some(vec![0.0; mpts]);
            }
            match self.get_name(&self.chans[scan].dxpv[i], 1.0) {
                None => {
                    debug!(
                        2,
                        "Unable to get {}.D{:02}PV\n",
                        self.scans[scan].name,
                        i + 1
                    );
                    self.scans[scan].det[i].dxpv = "ERROR".into();
                }
                Some(pv) => {
                    let (ds_ch, ds) = self.watch_desc(&pv, Dest::Dxds(scan, i));
                    self.chans[scan].dxds[i] = ds_ch;
                    let (ch, eu) = self.connect_eu(&pv, DBR_CTRL_FLOAT);
                    self.chans[scan].dxeu[i] = ch;
                    let d = &mut self.scans[scan].det[i];
                    d.dxpv = pv;
                    d.dxds = ds.unwrap_or_default();
                    d.dxeu = eu.unwrap_or_default();
                }
            }
        }
        debug_msg!(2, "{} MSG_SCAN_DXNV({val})\n", self.scans[scan].name);
    }

    /// `proc_scan_txnv`.
    fn proc_scan_txnv(&mut self, scan: usize, i: usize, val: i16) {
        let t = &mut self.scans[scan].trg[i];
        // presume NOT linked to another sscan record
        t.txsc = 1;
        t.txnv = val;
        t.txpv = PvString::new();
        t.txpv_rec = PvString::new();
        if val == XXNV_OK {
            match self.get_name(&self.chans[scan].txpv[i], 2.0) {
                None => debug!(2, "Unable to get {}.T{}PV\n", self.scans[scan].name, i + 1),
                Some(pv) => {
                    let t = &mut self.scans[scan].trg[i];
                    let rec = record_part(&pv);
                    t.txsc = i16::from(&pv.as_bytes()[rec.len()..] != b".EXSC");
                    t.txpv_rec = rec.into();
                    t.txpv = pv;
                }
            }
        }
        self.update_scan(scan);
        debug_msg!(2, "{} MSG_SCAN_TXNV({val})\n", self.scans[scan].name);
    }

    /// `remount_file_system` (the non-vxWorks branch: nothing to mount). C
    /// cuts the name to 39 characters.
    fn remount_file_system(&mut self, filesystem: &PvString) {
        self.save_status = STATUS_ACTIVE_FS_ERROR;
        // reset the subdirectory to ""
        if !self.local_subdir.is_empty() {
            self.local_subdir.clear();
            self.ca.put(
                self.file_subdir_ch.as_ref(),
                EpicsValue::String(PvString::from("")),
            );
        }
        self.server_pathname = [filesystem.as_bytes(), b"/"].concat();
        // A name that fills the monitor's room may be the start of a longer one.
        self.mounted = self.server_pathname.len() < COMPONENT_STRING_SIZE;
        if !self.mounted {
            self.server_pathname.clear();
        }
        self.server_subdir = self.server_pathname.len();
        let msg = if !self.mounted {
            "Invalid file system !!!"
        } else if !check_rw_permission(&self.server_pathname) {
            "RW permission denied !!!"
        } else {
            self.save_status = STATUS_ACTIVE_OK;
            "saveData OK"
        };
        self.put_full_pathname();
        self.send_user_message(msg);
        self.put_status();
    }

    /// `proc_file_subdir`.
    fn proc_file_subdir(&mut self, subdir: &PvString) {
        if self.mounted {
            // the new directory differs from the previous one
            let subdir = subdir.as_bytes();
            if subdir == self.local_subdir {
                return;
            }
            // failure until a file can be created
            self.save_status = STATUS_ACTIVE_FS_ERROR;
            self.server_pathname.truncate(self.server_subdir);
            self.local_subdir.clear();
            for part in subdir.split(|&c| c == b'/').filter(|p| !p.is_empty()) {
                let part = part.iter().map(|&c| if c == b' ' { b'_' } else { c });
                self.server_pathname.extend(part.clone());
                self.local_subdir.extend(part);
                let _ = mkdir_0775(&self.server_pathname);
                self.server_pathname.push(b'/');
                self.local_subdir.push(b'/');
            }
            let path = self.server_pathname.clone();
            let msg = if file_status(&path).is_err() {
                self.server_pathname.truncate(self.server_subdir);
                self.local_subdir.clear();
                "Invalid directory !!!"
            } else if !check_rw_permission(&path) {
                self.server_pathname.truncate(self.server_subdir);
                self.local_subdir.clear();
                "RW permission denied !!!"
            } else {
                self.save_status = STATUS_ACTIVE_OK;
                "saveData OK"
            };
            self.put_full_pathname();
            self.send_user_message(msg);
            self.put_status();
        } else {
            self.send_user_message("Invalid file system !!!");
        }
        debug_msg!(2, "MSG_FILE_SUBDIR({subdir})\n");
    }

    /// `saveData_Info`.
    fn info(&self) -> String {
        let mut out = String::from("saveData: scan info:\n");
        for (i, s) in self.scans.iter().enumerate() {
            let chain: Vec<_> = mda::chain(&self.scans, i)
                .into_iter()
                .map(|c| self.scans[c].name.as_str_lossy())
                .collect();
            out += &format!("scan   : {}\n", s.name);
            out += &format!("  rank : {}\n", chain.len());
            out += &format!("  links:{}\n", chain.join("->"));
        }
        out
    }

    /// `infoScan`.
    fn info_scan(&self, i: usize) -> String {
        let s = &self.scans[i];
        let c = &self.chans[i];
        let n = &s.name;
        let mut o = format!("scan name: {n}\n");
        let mut line = |l: String| {
            o.push_str(&l);
            o.push('\n');
        };
        line(match &c.hand_shake {
            Some(_) => format!("hand shake: {n}.AWAIT"),
            None => " No hand shake".into(),
        });
        line(match &c.auto_hand_shake {
            Some(_) => format!("auto hand shake: {n}.AAWAIT"),
            None => " No auto hand shake".into(),
        });
        line(format!("{n}.DATA[{}]= {}", cs(&c.data), s.data));
        line(format!("{n}.MPTS[{}]= {}", cs(&c.mpts), s.mpts));
        line(format!("{n}.NPTS[{}]= {}", cs(&c.npts), s.next_npts));
        line(format!("{n}.CPT [{}]= {}", cs(&c.cpt), s.cpt));
        line(format!("{n}.BCPT [{}]= {}", cs(&c.bcpt), s.bcpt));
        for k in 0..SCAN_NBP {
            if c.pxnv[k].is_some() {
                line(format!(
                    "{n}.P{}NV[{}]= {}",
                    k + 1,
                    cs(&c.pxnv[k]),
                    s.pos[k].pxnv
                ));
            }
        }
        for k in 0..SCAN_NBP {
            if c.pxpv[k].is_some() {
                line(format!(
                    "{n}.P{}PV[{}]= {}",
                    k + 1,
                    cs(&c.pxpv[k]),
                    s.pos[k].pxpv
                ));
                line(format!("  DESC: {}", s.pos[k].pxds));
                line(format!("  EGU : {}", s.pos[k].pxeu));
            }
        }
        for k in 0..SCAN_NBP {
            if c.pxsm[k].is_some() {
                line(format!(
                    "{n}.P{}SM[{}]= {}",
                    k + 1,
                    cs(&c.pxsm[k]),
                    s.pos[k].pxsm
                ));
            }
        }
        for k in 0..SCAN_NBP {
            if c.rxnv[k].is_some() {
                line(format!(
                    "{n}.R{}NV[{}]= {}",
                    k + 1,
                    cs(&c.rxnv[k]),
                    s.pos[k].rxnv
                ));
            }
        }
        for k in 0..SCAN_NBP {
            if c.rxpv[k].is_some() {
                line(format!(
                    "{n}.R{}PV[{}]= {}",
                    k + 1,
                    cs(&c.rxpv[k]),
                    s.pos[k].rxpv
                ));
                line(format!("  DESC: {}", s.pos[k].rxds));
                line(format!("  EGU : {}", s.pos[k].rxeu));
            }
        }
        for k in 0..SCAN_NBP {
            if c.pxra[k].is_some() {
                let p = &s.pos[k].pxra;
                let addr = if p.is_empty() {
                    "(nil)".to_string()
                } else {
                    format!("{:p}", p.as_ptr())
                };
                line(format!("{n}.P{}RA[{}]= {addr}", k + 1, cs(&c.pxra[k])));
            }
        }
        for k in 0..SCAN_NBP {
            if c.rxcv[k].is_some() {
                line(format!(
                    "{n}.R{}CV[{}]= {:.6}",
                    k + 1,
                    cs(&c.rxcv[k]),
                    CFloat(s.pos[k].rxcv)
                ));
            }
        }
        for k in 0..SCAN_NBD {
            if c.dxnv[k].is_some() {
                line(format!(
                    "{n}.D{:02}NV[{}]= {}",
                    k + 1,
                    cs(&c.dxnv[k]),
                    s.det[k].dxnv
                ));
            }
        }
        for k in 0..SCAN_NBD {
            if c.dxpv[k].is_some() {
                line(format!(
                    "{n}.D{:02}PV[{}]= {}",
                    k + 1,
                    cs(&c.dxpv[k]),
                    s.det[k].dxpv
                ));
                line(format!("  DESC: {}", s.det[k].dxds));
                line(format!("  EGU : {}", s.det[k].dxeu));
            }
        }
        for k in 0..SCAN_NBD {
            if c.dxda[k].is_some() {
                let a = if s.det[k].dxda.is_some() {
                    "allocated"
                } else {
                    "not allocated"
                };
                line(format!("{n}.D{:02}DA[{}] ({a})", k + 1, cs(&c.dxda[k])));
            }
        }
        for k in 0..SCAN_NBD {
            if c.dxcv[k].is_some() {
                line(format!(
                    "{n}.D{:02}CV[{}]= {:.6}",
                    k + 1,
                    cs(&c.dxcv[k]),
                    CFloat(f64::from(s.det[k].dxcv))
                ));
            }
        }
        for k in 0..SCAN_NBT {
            if c.txnv[k].is_some() {
                line(format!(
                    "{n}.T{}NV[{}]= {}",
                    k + 1,
                    cs(&c.txnv[k]),
                    s.trg[k].txnv
                ));
            }
        }
        for k in 0..SCAN_NBT {
            if c.txpv[k].is_some() {
                line(format!(
                    "{n}.T{}PV[{}]= {}",
                    k + 1,
                    cs(&c.txpv[k]),
                    s.trg[k].txpv
                ));
            }
        }
        for k in 0..SCAN_NBT {
            if c.txcd[k].is_some() {
                line(format!(
                    "{n}.T{}CD[{}]= {:.6}",
                    k + 1,
                    cs(&c.txcd[k]),
                    CFloat(f64::from(s.trg[k].txcd))
                ));
            }
        }
        o
    }
}

/// `cs[ca_state(chid)]`. The channel trait reports no live state: a channel
/// that never connected is "not found", one with read access is
/// "still available", any other "unavailable".
fn cs(ch: &Option<Chan>) -> &'static str {
    match ch {
        None => "invalid chid                              ",
        Some(ch) if ch.native_type().is_none() => "valid chid, IOC not found                 ",
        Some(ch) if ch.access().0 => "valid chid, IOC was found, still available",
        Some(_) => "valid chid, IOC was found but unavailable ",
    }
}

/// The buffered cpt that goes with the arrays, or the last if it is refused;
/// `None` to ask again.
fn fetch_bcpt(ca: &Ca, c: &ScanChans) -> Option<i64> {
    let Some(ch) = &c.bcpt else {
        return Some(c.points);
    };
    match ca.gets(&[(ch, DBR_LONG, 1)], 1.0).as_deref() {
        Some([Ok(v)]) => Some(v.value.to_f64().unwrap_or(0.0) as i64),
        Some([Err(e)]) if !gone(e) => Some(c.points),
        _ => None,
    }
}

/// `writeScanRecCompleted`'s `ca_array_get`s of `P<n>RA` (`DBR_DOUBLE`) and
/// `D<nn>DA` (`DBR_FLOAT`), `bcpt` long, completed by `ca_pend_io(1.0)`.
fn fetch_arrays(ca: &Ca, c: &ScanChans, s: &mut Scan) -> bool {
    let count = s.bcpt.max(0) as u32;
    let mut reqs: Vec<(&Chan, u16, u32)> = Vec::new();
    let mut slots = Vec::new();
    for i in 0..SCAN_NBP {
        if s.pos[i].saved {
            match &c.pxra[i] {
                None => epics_base_rs::stdout_println!(
                    "saveData:writeScanRecCompleted: Can't get {} positioner array {i}",
                    s.name
                ),
                Some(ch) if count > 0 => {
                    reqs.push((ch, DBR_DOUBLE, count));
                    slots.push((true, i));
                }
                Some(_) => {}
            }
        }
    }
    for i in 0..SCAN_NBD {
        if s.det[i].saved && s.det[i].dxda.is_some() {
            match &c.dxda[i] {
                None => epics_base_rs::stdout_println!(
                    "saveData:writeScanRecCompleted: Can't get {} detector array {i}",
                    s.name
                ),
                Some(ch) if count > 0 => {
                    reqs.push((ch, DBR_FLOAT, count));
                    slots.push((false, i));
                }
                Some(_) => {}
            }
        }
    }
    let Some(got) = ca.gets(&reqs, 1.0) else {
        return false;
    };
    for ((pos, i), snap) in slots.into_iter().zip(got) {
        let snap = match snap {
            Ok(snap) => snap,
            Err(e) if gone(&e) => return false,
            Err(_) => {
                epics_base_rs::stdout_println!(
                    "saveData:writeScanRecCompleted: ca_array_get() ({} pts) failed for scan {}, {}{i}",
                    s.bcpt,
                    s.name,
                    if pos { 'p' } else { 'd' }
                );
                continue;
            }
        };
        let v = elements(&snap.value);
        if pos {
            let dst = &mut s.pos[i].pxra;
            for (d, x) in dst.iter_mut().zip(v.iter().take(count as usize)) {
                *d = *x;
            }
        } else if let Some(dst) = s.det[i].dxda.as_mut() {
            for (d, x) in dst.iter_mut().zip(v.iter().take(count as usize)) {
                *d = *x as f32;
            }
        }
    }
    true
}

/// `mkdir(path, 0775)`.
fn mkdir_0775(name: &[u8]) -> std::io::Result<()> {
    #[cfg(unix)]
    {
        use std::os::unix::fs::DirBuilderExt;
        std::fs::DirBuilder::new().mode(0o775).create(path(name))
    }
    #[cfg(not(unix))]
    std::fs::DirBuilder::new().create(path(name))
}

/// `checkRWpermission`: create and remove a `rix_` file in `dir`. C cuts that
/// file's path to 99 characters.
fn check_rw_permission(dir: &[u8]) -> bool {
    let named = |n| [dir, b"/rix", b"_".repeat(n).as_slice()].concat();
    let Some(tmp) = (1..100).map(named).find(|tmp| file_status(tmp).is_err()) else {
        return false;
    };
    let created = std::fs::OpenOptions::new()
        .read(true)
        .write(true)
        .create(true)
        .truncate(false)
        .open(path(&tmp));
    if created.is_err() || file_status(&tmp).is_err() {
        return false;
    }
    let _ = std::fs::remove_file(path(&tmp));
    true
}

/// The `[scanRecord]` and `[extraPV]` entries of a req file, as
/// `initSaveDataTask` reads them.
#[cfg(test)]
fn req_entries(path: &str, macros: &str) -> (Vec<PvString>, Vec<(PvString, PvString)>) {
    let mut rf = ReqFile::open(path, macros).unwrap();
    let mut scans = Vec::new();
    let mut extra = Vec::new();
    if rf.goto_section("scanRecord") {
        while !rf.eos() {
            let (n, name) = mac_id(&mut rf, PVNAME_STRINGSZ);
            if n == 0 && rf.current() != Some(b',') {
                rf.read_char();
                rf.skip_comment();
                continue;
            }
            if rf.current() == Some(b',') {
                rf.read_char();
                mac_id(&mut rf, PVNAME_STRINGSZ);
            }
            scans.push(name);
        }
    }
    if rf.goto_section("extraPV") {
        while !rf.eos() {
            let (n, name) = mac_id(&mut rf, PVNAME_STRINGSZ);
            let desc = if rf.current() == Some(b'"') {
                rf.read_string(PVNAME_STRINGSZ)
            } else {
                PvString::new()
            };
            if n == 0 && desc.is_empty() {
                rf.read_char();
                rf.skip_comment();
                continue;
            }
            extra.push((name, desc));
        }
    }
    (scans, extra)
}

fn arg_str(args: &[ArgValue], i: usize) -> PvString {
    sval(args, i).map_or_else(PvString::new, |s| s.as_bytes().into())
}

/// `saveDataRegistrar`: the seven commands and three variables.
pub fn register_save_data() {
    let s = |name| ArgDesc {
        name,
        arg_type: ArgType::String,
    };
    let int = |name| ArgDesc {
        name,
        arg_type: ArgType::Int,
    };
    register_command(CommandDef::new(
        "saveData_Init",
        vec![s("fname"), s("macros")],
        "",
        |args: &[ArgValue], ctx: &CommandContext| -> CommandResult {
            save_data_init(
                arg_str(args, 0),
                arg_str(args, 1),
                ctx.db().ca_client(),
                ctx.bridge().clone(),
            );
            Ok(CommandOutcome::Continue)
        },
    ));
    register_command(CommandDef::new(
        "saveData_PrintScanInfo",
        vec![s("name")],
        "",
        |args: &[ArgValue], ctx: &CommandContext| -> CommandResult {
            ctx.print_bytes(save_data_print_scan_info(&arg_str(args, 0).as_str_lossy()).as_bytes());
            Ok(CommandOutcome::Continue)
        },
    ));
    register_command(CommandDef::new(
        "saveData_Priority",
        vec![int("priority")],
        "",
        |args: &[ArgValue], _: &CommandContext| -> CommandResult {
            save_data_priority(ival(args, 0) as i32);
            Ok(CommandOutcome::Continue)
        },
    ));
    register_command(CommandDef::new(
        "saveData_SetCptWait_ms",
        vec![int("ms")],
        "",
        |args: &[ArgValue], _: &CommandContext| -> CommandResult {
            save_data_set_cpt_wait_ms(ival(args, 0) as i32);
            Ok(CommandOutcome::Continue)
        },
    ));
    register_command(CommandDef::new(
        "saveData_Version",
        vec![],
        "",
        |_: &[ArgValue], ctx: &CommandContext| -> CommandResult {
            ctx.println(&format!("saveData Version: {SAVE_DATA_VERSION}"));
            Ok(CommandOutcome::Continue)
        },
    ));
    register_command(CommandDef::new(
        "saveData_CVS",
        vec![],
        "",
        |_: &[ArgValue], ctx: &CommandContext| -> CommandResult {
            ctx.println("saveData CVS: $Id: saveData.c,v 1.46 2009-10-15 19:23:02 mooney Exp $");
            Ok(CommandOutcome::Continue)
        },
    ));
    register_command(CommandDef::new(
        "saveData_Info",
        vec![],
        "",
        |_: &[ArgValue], ctx: &CommandContext| -> CommandResult {
            ctx.print_bytes(save_data_info().as_bytes());
            Ok(CommandOutcome::Continue)
        },
    ));
    register_variable(VarDef {
        name: "debug_saveData",
        access: VarAccess::Int {
            get: || i64::from(mda::DEBUG_SAVE_DATA.load(Ordering::Relaxed)),
            set: |v| mda::DEBUG_SAVE_DATA.store(v as i32, Ordering::Relaxed),
        },
    });
    register_variable(VarDef {
        name: "debug_saveDataMsg",
        access: VarAccess::Int {
            get: || i64::from(DEBUG_SAVE_DATA_MSG.load(Ordering::Relaxed)),
            set: |v| DEBUG_SAVE_DATA_MSG.store(v as i32, Ordering::Relaxed),
        },
    });
    register_variable(VarDef {
        name: "saveData_MessagePolicy",
        access: VarAccess::Int {
            get: || i64::from(MESSAGE_POLICY.load(Ordering::Relaxed)),
            set: |v| MESSAGE_POLICY.store(v as i32, Ordering::Relaxed),
        },
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use epics_base_rs::server::database::PvDatabase;

    /// A stray character in `[scanRecord]` is stepped over; C spins on it.
    #[test]
    fn stray_char_in_scan_record_is_skipped() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("t.req");
        std::fs::write(
            &path,
            "[scanRecord]\n$(P)scan1 ! $(P)scan2,$(P)scanH\n[extraPV]\n$(P)a \"desc a\" ! $(P)b\n",
        )
        .unwrap();
        let (scans, extra) = req_entries(path.to_str().unwrap(), "P=x:");
        assert_eq!(scans, ["x:scan1", "x:scan2"]);
        assert_eq!(
            extra,
            [
                ("x:a".into(), "desc a".into()),
                ("x:b".into(), PvString::new())
            ]
        );
    }

    /// `saveData_SetCptWait_ms(100)` waits 0.1 s; C's integer division
    /// made it 0.
    #[test]
    fn cpt_wait_keeps_milliseconds() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        save_data_set_cpt_wait_ms(100);
        assert_eq!(cpt_wait_time(), 0.1);
    }

    /// `checkRWpermission` leaves nothing behind.
    #[test]
    fn rw_permission_leaves_no_file() {
        let dir = tempfile::tempdir().unwrap();
        assert!(check_rw_permission(dir.path().to_str().unwrap().as_bytes()));
        assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 0);
        assert!(!check_rw_permission(
            dir.path().join("missing").to_str().unwrap().as_bytes()
        ));
    }

    #[test]
    fn extra_types_follow_connect_pv() {
        assert_eq!(extra_dbr_type(DbFieldType::Enum), DBR_STRING);
        assert_eq!(extra_dbr_type(DbFieldType::UShort), DBR_CTRL_LONG);
        assert_eq!(extra_dbr_type(DbFieldType::Int64), DBR_CTRL_DOUBLE);
    }

    /// A channel's `DBR_CHAR` is unsigned, a field's own value may be signed.
    #[test]
    fn characters_of_either_sign_are_text_and_elements() {
        let chars = b"/data\0old".to_vec();
        for v in [
            EpicsValue::CharArray(chars.clone().into()),
            EpicsValue::UCharArray(chars.clone().into()),
        ] {
            assert_eq!(value_string(&v), "/data");
            assert_eq!(elements(&v).len(), chars.len());
        }
        for v in [EpicsValue::Char(0), EpicsValue::UChar(0)] {
            assert_eq!(value_string(&v), "");
        }
    }

    // RTEMS-EXEC-MODEL-ALLOW(2): checked, not waived — ran and passed under
    // `EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run -p sscan-rs`.
    /// `saveData_Info` and `saveData_Priority` wait for the task on any
    /// thread that calls them, also with the queue full, but the one that
    /// drives a current-thread runtime: the task may need that runtime.
    #[test]
    fn a_request_waits_for_the_task_on_a_runtime_s_thread() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (tx, mut rx) = mpsc::channel(1);
        assert!(TASK.set(tx).is_ok());
        let (took, priorities) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            while let Some(msg) = rx.blocking_recv() {
                match msg {
                    Msg::Info(None, reply) => reply.send("the scans".into()).unwrap(),
                    Msg::Priority(p) => took.send(p).unwrap(),
                    _ => unreachable!(),
                }
            }
        });
        let requests = || {
            for p in 1..=10 {
                save_data_priority(p);
            }
            save_data_info()
        };

        let multi = tokio::runtime::Runtime::new().unwrap();
        let one = tokio::runtime::Builder::new_current_thread()
            .build()
            .unwrap();
        let got = [
            requests(),
            multi.block_on(async { requests() }),
            multi.block_on(async { tokio::spawn(async move { requests() }).await.unwrap() }),
            one.block_on(async { tokio::task::spawn_blocking(requests).await.unwrap() }),
        ];
        assert_eq!(got, ["the scans"; 4]);
        let each: Vec<u32> = (1..=10).collect();
        assert_eq!(priorities.try_iter().collect::<Vec<_>>(), each.repeat(4));

        let refused = one.block_on(async { tokio::spawn(async move { requests() }).await });
        assert!(refused.unwrap_err().is_panic());
    }

    /// The task gives up while a question is counted into its queue and not
    /// stored: the asker is stalled in the allocation of the queue's second
    /// block.
    #[epics_base_rs::epics_test]
    async fn a_question_sent_as_the_task_gives_up_is_refused() {
        use epics_base_rs::runtime::sync::oneshot;
        use epics_base_rs::server::ioc_builder::IocBuilder;
        use std::sync::mpsc::RecvTimeoutError;

        const BLOCK: usize = 32;
        let (db, _) = IocBuilder::new().build().await.unwrap();
        let (tx, rx) = mpsc::channel(MAX_MSG);
        let ca = Ca {
            ctx: db.ca_client(),
            bridge: BlockingBridge::capture(),
            tx: tx.clone(),
        };
        let (done, ran) = oneshot::channel();
        std::thread::spawn(move || {
            let gate = alloc_count::stall::Gate::leaked();
            let (reply, answer) = std::sync::mpsc::channel();
            let asker = tx.clone();
            std::thread::spawn(move || {
                for _ in 0..BLOCK {
                    assert!(send(&asker, Msg::Priority(0)));
                }
                gate.arm_this_thread(BLOCK * size_of::<Msg>());
                send(&asker, Msg::Info(None, reply));
            });
            gate.wait_stalled("no question grew the queue");
            std::thread::spawn(move || {
                let (configured, _) = std::sync::mpsc::channel();
                save_data_task(ca, "no such.req".into(), PvString::new(), rx, configured);
            });
            alloc_count::stall::wait_for(|| tx.is_closed(), "the task never gave up");
            gate.release();
            let _ = done.send(answer.recv_timeout(fact_budget::FACT_BUDGET));
        });
        assert_eq!(ran.await, Ok(Err(RecvTimeoutError::Disconnected)));
    }

    /// The task thread drops a monitor whose value waits for room in the
    /// queue only that thread reads, as `updateScan` clears `.CPT` under
    /// `saveData_MessagePolicy` 0; the drop returns. C's
    /// `ca_clear_subscription` there waits on `cptMonitor` for good.
    #[epics_base_rs::epics_test]
    async fn dropping_a_monitor_ends_its_wait_for_room() {
        use epics_base_rs::runtime::sync::oneshot;
        use epics_base_rs::server::ioc_builder::IocBuilder;

        let (db, _) = IocBuilder::new()
            .db_string("record(ao, \"X\") {}\n", &std::collections::HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        let (tx, mut queue) = mpsc::channel(1);
        let ca = Ca {
            ctx: db.ca_client(),
            bridge: BlockingBridge::capture(),
            tx,
        };
        let (took_tx, mut took) = mpsc::unbounded_channel();
        let (clear, cleared_to_drop) = std::sync::mpsc::channel::<()>();
        let (dropped_tx, mut dropped) = oneshot::channel::<()>();
        std::thread::spawn(move || {
            let ch = ca.search("X").expect("X is served here");
            let monitor = ca.monitor(&ch, DBR_DOUBLE, 1, DBE_VALUE, move |s| {
                let val = s.value.to_f64().unwrap();
                let _ = took_tx.send(val);
                Some((
                    Msg::Cpt {
                        scan: 0,
                        val: val as i32,
                    },
                    true,
                ))
            });
            assert!(monitor.is_some(), "X is monitored");
            let _ = cleared_to_drop.recv();
            drop(monitor);
            let _ = dropped_tx.send(());
        });
        let budget = fact_budget::FACT_BUDGET;
        // The first value fills the queue; the next one waits for room.
        assert_eq!(timeout(budget, took.recv()).await, Ok(Some(0.0)));
        db.put_record_field_from_ca_no_notify("X", "VAL", EpicsValue::Double(1.0))
            .await
            .unwrap();
        assert_eq!(timeout(budget, took.recv()).await, Ok(Some(1.0)));

        clear.send(()).unwrap();
        let drop_returned = timeout(budget, &mut dropped).await;
        if drop_returned.is_err() {
            // Room for the waiting value, so the task thread gets past it.
            let _ = queue.recv().await;
        }
        assert_eq!(drop_returned, Ok(Ok(())), "the monitor's drop returned");
    }

    /// Under `saveData_MessagePolicy` 3, a `.CPT` value whose wait for room
    /// its monitor's drop ended does not count as sent: a `.CPT` monitor
    /// made again inside `cpt_wait_time` of it queues its first value.
    #[epics_base_rs::epics_test]
    async fn a_cpt_monitor_made_again_after_a_dropped_wait_queues_its_first_value() {
        use epics_base_rs::runtime::sync::oneshot;
        use epics_base_rs::server::ioc_builder::IocBuilder;

        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (db, _) = IocBuilder::new()
            .db_string("record(ao, \"X\") {}\n", &std::collections::HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        let (tx, mut queue) = mpsc::channel(1);
        let ca = Ca {
            ctx: db.ca_client(),
            bridge: BlockingBridge::capture(),
            tx,
        };
        let budget = fact_budget::FACT_BUDGET;
        MESSAGE_POLICY.store(3, Ordering::Relaxed);
        // not-a-wait: the window `cptMonitor` lets one value through in; the
        // whole test runs inside one.
        CPT_WAIT_TIME.store(budget.as_secs_f64().to_bits(), Ordering::Relaxed);
        // The scan's last `.CPT` value went out a window ago.
        let ago = Instant::now().checked_sub(budget);
        let cpt_time = Arc::new(Mutex::new(ago.expect("a clock older than a window")));
        ca.tx.try_send(Msg::Cpt { scan: 1, val: -1 }).unwrap();
        let (dropped_tx, dropped) = oneshot::channel::<()>();
        let (again_tx, again) = std::sync::mpsc::channel::<()>();
        let (_done, done) = std::sync::mpsc::channel::<()>();
        std::thread::spawn(move || {
            let ch = ca.search("X").expect("X is served here");
            let (entered_tx, entered) = std::sync::mpsc::channel();
            let cpt = cpt_monitor(0, cpt_time.clone());
            let first = ca.monitor_queue(&ch, DBR_LONG, 1, DBE_VALUE, move |s, queue| {
                let _ = entered_tx.send(());
                cpt(s, queue);
            });
            assert!(first.is_some(), "X is monitored");
            // Its first value waits for room in the full queue, or is about to.
            entered.recv_timeout(budget).expect("X's first value");
            drop(first);
            let _ = dropped_tx.send(());
            let _ = again.recv();
            let cpt = cpt_monitor(0, cpt_time);
            let again = ca.monitor_queue(&ch, DBR_LONG, 1, DBE_VALUE, cpt);
            assert!(again.is_some(), "X is monitored again");
            let _ = done.recv();
        });
        assert_eq!(
            timeout(budget, dropped).await,
            Ok(Ok(())),
            "the drop returned"
        );
        assert!(matches!(
            queue.try_recv(),
            Ok(Msg::Cpt { scan: 1, val: -1 })
        ));
        assert!(
            queue.try_recv().is_err(),
            "the dropped wait's value was queued"
        );

        again_tx.send(()).unwrap();
        assert!(
            matches!(
                timeout(budget, queue.recv()).await,
                Ok(Some(Msg::Cpt { scan: 0, val: 0 }))
            ),
            "the new monitor's first value was queued"
        );
    }

    /// Under `saveData_MessagePolicy` 2, a `.CPT` value its full queue drops
    /// does not count as sent: the next one, inside `cpt_wait_time` of it,
    /// is queued.
    #[epics_base_rs::epics_test]
    async fn a_cpt_value_its_full_queue_drops_holds_back_no_later_one() {
        use epics_base_rs::server::ioc_builder::IocBuilder;

        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (db, _) = IocBuilder::new()
            .db_string("record(ao, \"X\") {}\n", &std::collections::HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        let (tx, mut queue) = mpsc::channel(1);
        let ca = Ca {
            ctx: db.ca_client(),
            bridge: BlockingBridge::capture(),
            tx,
        };
        let budget = fact_budget::FACT_BUDGET;
        MESSAGE_POLICY.store(2, Ordering::Relaxed);
        // not-a-wait: the window `cptMonitor` lets one value through in; the
        // whole test runs inside one.
        CPT_WAIT_TIME.store(budget.as_secs_f64().to_bits(), Ordering::Relaxed);
        // The scan's last `.CPT` value went out a window ago.
        let ago = Instant::now().checked_sub(budget);
        let cpt_time = Arc::new(Mutex::new(ago.expect("a clock older than a window")));
        ca.tx.try_send(Msg::Cpt { scan: 1, val: -1 }).unwrap();
        let (handled_tx, mut handled) = mpsc::channel::<()>(4);
        let (_done, done) = std::sync::mpsc::channel::<()>();
        std::thread::spawn(move || {
            let ch = ca.search("X").expect("X is served here");
            let cpt = cpt_monitor(0, cpt_time);
            let monitor = ca.monitor_queue(&ch, DBR_LONG, 1, DBE_VALUE, move |s, queue| {
                cpt(s, queue);
                let _ = handled_tx.try_send(());
            });
            assert!(monitor.is_some(), "X is monitored");
            let _ = done.recv();
        });
        assert_eq!(
            timeout(budget, handled.recv()).await,
            Ok(Some(())),
            "X's first value"
        );
        assert!(matches!(
            queue.try_recv(),
            Ok(Msg::Cpt { scan: 1, val: -1 })
        ));
        assert!(
            queue.try_recv().is_err(),
            "the full queue took X's first value"
        );

        db.put_record_field_from_ca_no_notify("X", "VAL", EpicsValue::Double(1.0))
            .await
            .unwrap();
        assert!(
            matches!(
                timeout(budget, queue.recv()).await,
                Ok(Some(Msg::Cpt { scan: 0, val: 1 }))
            ),
            "X's next value was queued"
        );
    }

    /// Run `drive` as the task thread, over an outer scan (0) that starts an
    /// inner one (1), neither with a channel but what `drive` gives it.
    async fn on_task_thread(drive: impl FnOnce(&mut Task) + Send + 'static) {
        let db = ioc(
            "record(ao, \"X\") {}\nrecord(ao, \"D\") {}\nrecord(stringin, \"N\") {}\n\
             record(waveform, \"A\") { field(FTVL, \"FLOAT\") field(NELM, \"2\") }\n\
             record(waveform, \"P\") { field(FTVL, \"DOUBLE\") field(NELM, \"2\") }\n\
             record(ai, \"PV\") { field(DESC, \"new\") field(EGU, \"mm\") }\n\
             record(ao, \"D0\") {}\nrecord(ao, \"D1\") {}\nrecord(ao, \"D2\") {}\n\
             record(ao, \"H0\") {}\nrecord(ao, \"H1\") {}\nrecord(ao, \"H2\") {}\n\
             record(ao, \"B0\") {}\nrecord(ao, \"B1\") {}\nrecord(ao, \"B2\") {}\n\
             record(ao, \"C0\") {}\nrecord(ao, \"C1\") {}\nrecord(ao, \"C2\") {}\n",
        )
        .await;
        on_task_thread_of(&db, drive).await;
    }

    async fn ioc(records: &str) -> Arc<PvDatabase> {
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .db_string(records, &std::collections::HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        db
    }

    /// [`on_task_thread`] with the records of `db`.
    async fn on_task_thread_of(db: &PvDatabase, drive: impl FnOnce(&mut Task) + Send + 'static) {
        use epics_base_rs::runtime::sync::oneshot;

        let (tx, rx) = mpsc::channel(64);
        let ca = Ca {
            ctx: db.ca_client(),
            bridge: BlockingBridge::capture(),
            tx,
        };
        let (done, ran) = oneshot::channel::<()>();
        let thread = std::thread::spawn(move || {
            let _done = done;
            let mut t = Task::new(ca, rx, PvString::new(), PvString::new());
            t.basename = "t_".into();
            for name in ["outer", "inner"] {
                let mut s = Scan::new(name);
                s.data = 1;
                s.mpts = 2;
                s.next_npts = 2;
                s.det[0].dxnv = XXNV_OK;
                s.det[0].dxda = Some(vec![0.0; 2]);
                t.add(s);
            }
            t.scans[0].trg[0].txsc = 0;
            t.scans[0].trg[0].txpv_rec = "inner".into();
            t.dispatch(Msg::Txcd {
                scan: 0,
                i: 0,
                val: 1.0,
            });
            assert_eq!(t.scans[0].nxt, Some(1));
            drive(&mut t);
        });
        let _ = timeout(fact_budget::FACT_BUDGET, ran)
            .await
            .expect("the task thread ends");
        thread.join().expect("the task thread's checks hold");
    }

    /// A `.CPT` monitor and a description are given up while a value of
    /// theirs waits for room in the full queue: the task goes on, and the
    /// queue holds what it held.
    #[epics_base_rs::epics_test]
    async fn a_scan_gives_up_its_monitors_while_the_queue_is_full() {
        on_task_thread(|t| {
            let mut queued = 0;
            let point = |val| Msg::Cpt { scan: 1, val };
            while t.ca.tx.try_send(point(queued)).is_ok() {
                queued += 1;
            }
            let waiting = |t: &Task, name| {
                let ch = t.ca.search(name).expect("served here");
                let (entered_tx, entered) = std::sync::mpsc::channel();
                let sub = t.ca.monitor(&ch, DBR_LONG, 1, DBE_VALUE, move |_| {
                    let _ = entered_tx.send(());
                    Some((Msg::Cpt { scan: 0, val: -1 }, true))
                });
                let first = entered.recv_timeout(fact_budget::FACT_BUDGET);
                first.expect("the first value");
                (ch, sub)
            };

            t.chans[0].cpt_sub = waiting(t, "C0").1;
            t.real_time_1d = 0;
            t.scans[0].trg[0].txcd = 0.0;
            t.update_scan(0);
            assert!(t.chans[0].cpt_sub.is_none());

            let (_ch, _sub) = waiting(t, "PV");
            let _alive = Arc::new(());
            t.chans[0].pxds[0] = Some(Watched { _ch, _sub, _alive });
            t.proc_scan_pxnv(0, 0, 1);
            assert!(t.chans[0].pxds[0].is_none());

            for val in 0..queued {
                let msg = t.rx.try_recv();
                assert!(matches!(msg, Ok(Msg::Cpt { scan: 1, val: v }) if v == val));
            }
            assert!(t.rx.try_recv().is_err(), "a value of a monitor given up");
        })
        .await;
    }

    /// While a monitor of another IOC's PV waits for room in the queue, the
    /// PV of that IOC a positioner names is read as at any other time.
    #[epics_base_rs::epics_test]
    async fn a_remote_positioner_is_read_while_a_monitor_waits_for_room() {
        use epics_ca_rs::server::blocking::BlockingCaServer;

        let Some([port]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::tcp],
            own_process::ca_name_servers,
        ) else {
            return;
        };
        let far = ioc(
            "record(ao, \"FAR\") { field(DESC, \"far\") field(EGU, \"mm\") }\n\
             record(ao, \"BUSY\") {}\n",
        )
        .await;
        let server = Arc::new(BlockingCaServer::bind(("127.0.0.1", port), far).unwrap());
        let accept = std::thread::spawn({
            let server = server.clone();
            move || server.serve()
        });
        let here = ioc("record(stringin, \"N\") { field(VAL, \"FAR\") }\n").await;
        let reactor = epics_base_rs::runtime::task::Reactor::current().unwrap();
        epics_ca_rs::calink::install_calink_resolver(&here, reactor).await;
        on_task_thread_of(&here, |t| {
            let budget = fact_budget::FACT_BUDGET.as_secs_f64();
            while t.ca.tx.try_send(Msg::Cpt { scan: 1, val: 0 }).is_ok() {}
            let (busy, up) = t.ca.connect("BUSY", budget);
            assert!(up, "BUSY is served");
            let (entered_tx, entered) = std::sync::mpsc::channel();
            let monitor =
                t.ca.monitor(&busy.unwrap(), DBR_LONG, 1, DBE_VALUE, move |_| {
                    let _ = entered_tx.send(());
                    Some((Msg::Cpt { scan: 0, val: 1 }, true))
                });
            assert!(monitor.is_some(), "BUSY is monitored");
            entered
                .recv_timeout(fact_budget::FACT_BUDGET)
                .expect("BUSY's first value");

            t.chans[0].pxpv[0] = t.ca.search("N");
            t.proc_scan_pxnv(0, 0, XXNV_OK);
            let p = &t.scans[0].pos[0];
            let read = (&p.pxpv, &p.pxds, &p.pxeu);
            assert_eq!(read, (&"FAR".into(), &"far".into(), &"mm".into()));
            assert!(t.chans[0].pxds[0].is_some(), "the description is watched");
        })
        .await;
        server.shutdown();
        let _ = accept.join();
    }

    impl Task {
        /// Runs of two points.
        fn add(&mut self, scan: Scan) {
            self.scans.push(scan);
            self.chans.push(ScanChans::new());
            self.chans.last_mut().unwrap().points = 2;
        }

        fn has_records(&mut self) {
            for (s, c) in self.chans.iter_mut().enumerate() {
                let served = |f| Some(self.ca.search(format!("{f}{s}")).expect("served here"));
                (c.data, c.hand_shake) = (served("D"), served("H"));
                (c.cpt, c.bcpt) = (served("C"), served("B"));
            }
        }

        fn directory(&mut self, dir: &std::path::Path) {
            self.dispatch(Msg::FileSystem(dir.to_str().unwrap().into()));
        }

        fn data(&mut self, scan: usize, val: i16) {
            self.told(scan, self.chans[scan].run, val, 0);
        }

        /// `scan`'s record tells `val`, lost `breaks` times since it told last:
        /// for 2, the last of them as it is worked out and told anew.
        fn told(&mut self, scan: usize, stamp: WallTime, val: i16, breaks: usize) {
            self.tells(scan, stamp, val, breaks);
            self.take_all();
        }

        fn tells(&mut self, scan: usize, stamp: WallTime, val: i16, breaks: usize) {
            let lost = &self.chans[scan].breaks;
            let now = lost.load(Ordering::Relaxed) + breaks.min(1);
            lost.store(now, Ordering::Relaxed);
            for breaks in now..now + breaks.max(1) {
                let msg = Msg::Data(Data {
                    scan,
                    stamp,
                    val,
                    breaks,
                });
                assert!(self.ca.tx.try_send(msg).is_ok(), "the queue has room");
            }
        }

        fn take_all(&mut self) {
            while let Ok(msg) = self.rx.try_recv() {
                self.take(msg);
            }
        }

        /// The points and the end of `scan`, each of its values `v`.
        fn finish(&mut self, scan: usize, v: f32) {
            for val in 1..=2 {
                self.scans[scan].det[0].dxcv = v;
                self.dispatch(Msg::Cpt { scan, val });
            }
            self.scans[scan].det[0].dxda = Some(vec![v; 2]);
            self.data(scan, 1);
        }

        /// `scan` by itself, in scan number `counter` if a file is its own.
        fn run(&mut self, scan: usize, counter: i64, v: f32) {
            self.scans[scan].counter = counter;
            self.data(scan, 0);
            self.finish(scan, v);
        }

        fn run_2d(&mut self, counter: i64) {
            self.scans[0].counter = counter;
            self.data(0, 0);
            self.run(1, counter, 1.0);
            self.run(1, counter, 2.0);
            self.finish(0, 3.0);
        }
    }

    fn files(dir: &std::path::Path) -> std::collections::BTreeMap<String, Vec<u8>> {
        let read = std::fs::read_dir(dir).unwrap().map(|f| {
            let f = f.unwrap();
            let name = f.file_name().into_string().unwrap();
            (name, std::fs::read(f.path()).unwrap())
        });
        read.collect()
    }

    /// `[fileSystem]` as its record tells it, up to the 254 characters that
    /// leave room for the "/". Each shorter name is the start of the longer
    /// ones, and a directory too.
    #[epics_base_rs::epics_test]
    async fn a_directory_is_taken_by_its_whole_name_or_not_at_all() {
        let db = ioc("record(lso, \"F\") { field(SIZV, \"512\") }\n\
             record(lso, \"P\") { field(SIZV, \"512\") }\nrecord(stringout, \"M\") {}\n")
        .await;
        on_task_thread_of(&db, |t| {
            fn told(t: &mut Task) -> Msg {
                let next = timeout(fact_budget::FACT_BUDGET, t.rx.recv());
                t.ca.run(next).expect("F's value").unwrap()
            }
            let (m, p) = (t.ca.search("M"), t.ca.search("P.$"));
            t.ca.pend(&[m.as_ref(), p.as_ref()], 5.0);
            (t.message_ch, t.full_pathname_ch) = (m.clone(), p.clone());
            let f = t.connect_long_string(&"F.$".into(), true, Msg::FileSystem);
            told(t);
            let set = |t: &mut Task, name: &str| {
                let name = [name.as_bytes(), b"\0"].concat();
                t.ca.put(f.as_ref(), EpicsValue::CharArray(name.into()));
                let msg = told(t);
                t.dispatch(msg);
                let read = |ch: &Option<Chan>, ty, count| {
                    let v = t.ca.get(ch.as_ref().unwrap(), ty, count, 5.0).unwrap();
                    value_string(&v.value).to_string()
                };
                (read(&m, DBR_STRING, 1), read(&p, DBR_CHAR, 512))
            };

            let tmp = tempfile::tempdir().unwrap();
            let base = tmp.path().to_str().unwrap();
            let name = |len: usize| format!("{base}/{}", "x".repeat(len - base.len() - 1));
            let all = |dir: &str| {
                let read = std::fs::read_dir(dir).unwrap();
                let mut all: Vec<_> = read.map(|f| f.unwrap().path()).collect();
                all.sort();
                all
            };
            // A temporary directory's own name can be longer than the first.
            let fits = |len: &usize| *len > base.len() + 1;
            let mut dirs: Vec<std::path::PathBuf> = Vec::new();
            for len in [39, 40, 94, 95, 98, 99, 100, 200, 254]
                .into_iter()
                .filter(fits)
            {
                let dir = name(len);
                let path = format!("{dir}/");
                let denied = ("RW permission denied !!!".into(), path.clone());
                assert_eq!(set(t, &dir), denied, "{len}, not there");
                std::fs::create_dir(&dir).unwrap();
                set(t, base);
                assert_eq!(set(t, &dir), ("saveData OK".into(), path), "{len}");
                t.run(1, len as i64, 1.0);
                let file = std::path::Path::new(&dir).join(format!("t_{len:04}.mda"));
                assert_eq!(all(&dir), [file], "{len}");
                dirs.push(dir.into());
            }
            for len in [255, 256] {
                let dir = name(len);
                std::fs::create_dir(&dir).unwrap();
                set(t, base);
                let refused = ("Invalid file system !!!".into(), String::new());
                assert_eq!(set(t, &dir), refused, "{len}");
                t.send_user_message("");
                t.dispatch(Msg::FileSubdir("sub".into()));
                let told = t.ca.get(m.as_ref().unwrap(), DBR_STRING, 1, 5.0).unwrap();
                assert_eq!(value_string(&told.value), refused.0.as_str(), "{len}");
                t.run(1, len as i64, 1.0);
                assert!(all(&dir).is_empty(), "{len}");
                dirs.push(dir.into());
            }
            dirs.sort();
            assert_eq!(all(base), dirs, "nothing beside the directories");
        })
        .await;
    }

    /// A scan goes to the file of an outer one only while that one runs and
    /// is saved.
    #[epics_base_rs::epics_test]
    async fn an_inner_scan_run_alone_has_a_file_of_its_own() {
        on_task_thread(|t| {
            let dir = tempfile::tempdir().unwrap();
            let gone = dir.path().join("gone");

            let alone = dir.path().join("alone");
            std::fs::create_dir(&alone).unwrap();
            t.directory(&alone);
            t.run(1, 3, 5.0);
            let alone = files(&alone);
            assert_eq!(alone.keys().collect::<Vec<_>>(), ["t_0003.mda"]);

            // The directory is lost for the second 2-D scan: before its
            // start, in its first inner scan, before its end, or not at all.
            for lost_at in 0..=3 {
                let sub = dir.path().join(lost_at.to_string());
                std::fs::create_dir(&sub).unwrap();
                t.directory(&sub);
                t.run_2d(1);
                let first = files(&sub);
                assert_eq!(first.keys().collect::<Vec<_>>(), ["t_0001.mda"]);

                t.scans[0].counter = 2;
                for step in 0..=3 {
                    if step == lost_at && lost_at != 3 {
                        t.directory(&gone);
                    }
                    match step {
                        0 => t.data(0, 0),
                        1 => t.run(1, 2, 1.0),
                        2 => t.finish(0, 3.0),
                        _ => {}
                    }
                }
                t.directory(&sub);
                let before = files(&sub);
                assert_eq!(before.len(), if lost_at == 0 { 1 } else { 2 });

                t.run(1, 3, 5.0);
                let mut after = files(&sub);
                assert_eq!(
                    after.remove("t_0003.mda"),
                    Some(alone["t_0003.mda"].clone())
                );
                assert!(
                    after == before,
                    "lost at {lost_at}: a finished file changed"
                );
            }
        })
        .await;
    }

    /// A link lost before the end takes nothing out of the file, also where
    /// the header is written after that.
    #[epics_base_rs::epics_test]
    async fn a_run_keeps_the_links_it_started_with() {
        on_task_thread(|t| {
            RETRY_WAIT_IN_SECS.store(0, Ordering::Relaxed);
            let dir = tempfile::tempdir().unwrap();
            let link = |t: &mut Task, val| {
                let (scan, i) = (1, 0);
                t.dispatch(Msg::Pxnv { scan, i, val });
                t.dispatch(Msg::Dxnv { scan, i, val });
                t.dispatch(Msg::Txnv { scan, i, val });
            };
            let served = |t: &Task, name| t.ca.search(name).expect("served here");
            let (point, array) = (served(t, "X"), served(t, "A"));
            t.ca.put(Some(&point), EpicsValue::Double(4.0));
            t.ca.put(Some(&array), EpicsValue::FloatArray(vec![7.0; 2].into()));
            t.chans[1].rxcv[0] = Some(point.clone());
            t.chans[1].dxcv[0] = Some(point);
            t.chans[1].pxra[0] = Some(array.clone());
            t.chans[1].dxda[0] = Some(array);
            t.chans[1].points = 1;
            let mut whole = None;
            for (lost_at, late) in [(0, true), (4, false), (0, false), (1, false), (3, false)] {
                let sub = dir.path().join(format!("{lost_at}{late}"));
                std::fs::create_dir(&sub).unwrap();
                t.directory(&sub);
                t.scans[1].counter = 1;
                link(t, XXNV_OK);
                let away = dir.path().join("away");
                if late {
                    std::fs::rename(&sub, &away).unwrap();
                }
                t.data(1, 0);
                if late {
                    std::fs::rename(&away, &sub).unwrap();
                }
                for step in 0..=3 {
                    if step == lost_at {
                        link(t, mda::XXNV_BADPV);
                    }
                    let s = &mut t.scans[1];
                    if late {
                        // the names, which nothing here serves, went as well
                        s.pos[0].pxpv = "ERROR".into();
                        s.det[0].dxpv = "ERROR".into();
                    }
                    (s.pos[0].rxcv, s.det[0].dxcv) = (9.0, 9.0);
                    s.pos[0].pxra = vec![9.0; 2];
                    s.det[0].dxda = Some(vec![9.0; 2]);
                    if step < 3 {
                        t.dispatch(Msg::Cpt { scan: 1, val: step });
                    }
                    if step == 2 && !late {
                        let points = files(&sub).remove("t_0001.mda").unwrap();
                        let has = |v: &[u8]| points.windows(v.len()).any(|w| w == v);
                        assert!(has(&4f64.to_be_bytes()) && has(&4f32.to_be_bytes()));
                    }
                }
                t.data(1, 1);
                let saved = files(&sub).remove("t_0001.mda").unwrap();
                let has = |v: &[u8]| saved.windows(v.len()).any(|w| w == v);
                assert!(has(&7f64.to_be_bytes()) && has(&7f32.to_be_bytes()));
                assert_eq!(
                    *whole.get_or_insert(saved.clone()),
                    saved,
                    "lost at {lost_at}, header late: {late}"
                );
            }
        })
        .await;
    }

    /// A scan that started unsaved has no place in any file, also when the
    /// directory is back before its end.
    #[epics_base_rs::epics_test]
    async fn a_scan_started_unsaved_writes_nothing() {
        on_task_thread(|t| {
            let dir = tempfile::tempdir().unwrap();
            t.directory(dir.path());
            t.run(1, 1, 5.0);
            let before = files(dir.path());

            // A point that comes after the end.
            t.scans[1].det[0].dxcv = 6.0;
            t.dispatch(Msg::Cpt { scan: 1, val: 1 });
            assert!(files(dir.path()) == before, "a finished file changed");

            t.directory(&dir.path().join("gone"));
            t.data(1, 0);
            t.directory(dir.path());
            t.finish(1, 6.0);
            assert!(files(dir.path()) == before, "a finished file changed");
        })
        .await;
    }

    /// A 2-D scan whose `.DATA` is told again, wherever its connection broke,
    /// has the file of one that was not.
    #[epics_base_rs::epics_test]
    async fn a_run_told_again_stays_in_its_place() {
        on_task_thread(|t| {
            let dir = tempfile::tempdir().unwrap();
            let served = |t: &Task, name| t.ca.search(name).expect("served here");
            let (await_, data) = (served(t, "X"), served(t, "D"));
            t.chans[1].hand_shake = Some(await_.clone());
            t.chans[1].data = Some(data.clone());
            let get = |t: &Task, ch| t.ca.get(ch, DBR_TIME_SHORT, 1, 1.0).unwrap();
            let awaits = |t: &Task| get(t, &await_).value.to_f64() != Some(0.0);
            // a run of the inner record begins, or ends with its arrays at `v`
            let begins = |t: &mut Task| {
                t.ca.put(Some(&data), EpicsValue::Short(0));
                get(t, &data).timestamp
            };
            let ends = |t: &mut Task, v: f32| {
                t.scans[1].det[0].dxda = Some(vec![v; 2]);
                t.ca.put(Some(&data), EpicsValue::Short(1));
                t.ca.put(Some(&await_), EpicsValue::Short(1));
            };
            let mut plain = None;
            for case in 0..=10 {
                let sub = dir.path().join(case.to_string());
                std::fs::create_dir(&sub).unwrap();
                t.directory(&sub);
                t.scans[0].counter = 1;
                t.data(0, 0);
                if case == 1 {
                    // its record never ran before
                    t.scans[1].data = -1;
                    t.told(1, WallTime::UNIX_EPOCH, 0, 0);
                }
                t.scans[1].det[0].dxcv = 1.0;
                let first = begins(t);
                if !(4..=7).contains(&case) {
                    t.told(1, first, 0, 0);
                }
                let second = match case {
                    // told again as it runs, and as it is over
                    1 => {
                        t.told(1, first, 0, 1);
                        ends(t, 1.0);
                        t.told(1, first, 1, 1);
                        t.told(1, first, 1, 1);
                        begins(t)
                    }
                    // told again, with its end on the way
                    2 => {
                        ends(t, 1.0);
                        t.told(1, first, 0, 1);
                        assert!(awaits(t), "answered before its end came");
                        t.told(1, first, 1, 0);
                        begins(t)
                    }
                    // its end was missed
                    3 | 8 => {
                        ends(t, 1.0);
                        begins(t)
                    }
                    // all of it was missed
                    4 | 5 => {
                        ends(t, 1.0);
                        t.told(1, first, 1, usize::from(case == 4));
                        begins(t)
                    }
                    6 => {
                        ends(t, 1.0);
                        begins(t)
                    }
                    // its start came late, with its end on the way
                    7 => {
                        ends(t, 1.0);
                        t.told(1, first, 0, 1);
                        assert!(awaits(t), "answered before its end came");
                        t.told(1, first, 1, 0);
                        begins(t)
                    }
                    // it was given up
                    9 | 10 => begins(t),
                    _ => {
                        ends(t, 1.0);
                        t.told(1, first, 1, 0);
                        begins(t)
                    }
                };
                if case == 10 {
                    ends(t, 2.0);
                    t.told(1, second, 1, 1);
                } else {
                    t.told(1, second, 0, usize::from(case != 8));
                    assert!(!awaits(t), "case {case}: the first run's end is answered");
                    t.finish(1, 2.0);
                }
                t.finish(0, 3.0);
                let mut saved = std::fs::read(sub.join("t_0001.mda")).unwrap();
                for run in [first, second] {
                    let time = epics_time_to_strftime(STAMP_FORMAT, run);
                    for at in 0..saved.len() - time.len() {
                        if saved[at..].starts_with(time.as_bytes()) {
                            saved[at..at + time.len()].fill(0);
                        }
                    }
                }
                assert_eq!(files(&sub).len(), 1, "case {case}");
                assert_eq!(t.scans[1].slot, 1, "case {case}: the second run's place");
                if case >= 9 {
                    continue;
                }
                assert_eq!(t.nb_scan_running, 0, "case {case}");
                assert_eq!(*plain.get_or_insert(saved.clone()), saved, "case {case}");
            }
        })
        .await;
    }

    /// Runs of the records of `t.scans`, each started by the points of the one
    /// before.
    struct Nested {
        /// Each start (0) and end (1) of a scan.
        steps: Vec<(usize, i16)>,
        /// The points an outer run is to have at its start.
        npts: i64,
        /// The points an inner run gives the one around it.
        points: i16,
    }

    /// The runs of `nested`. Before step `from` those of `lost` go away.
    /// They return `hidden` steps later, or when none goes on unanswered, and
    /// tell where they are in that order; the last `late` events of before may
    /// be in the queue still. After `again` messages they are lost once more.
    /// The files, and whether so many steps were hidden.
    fn nested_scans_with_a_break(
        t: &mut Task,
        nested: &Nested,
        (from, late, hidden, again): (usize, usize, usize, Option<usize>),
        lost: &[usize],
    ) -> (std::collections::BTreeMap<String, Vec<u8>>, bool) {
        let set = |t: &Task, ch: &Option<Chan>, v| t.ca.put(ch.as_ref(), EpicsValue::Short(v));
        let get = |t: &Task, ch: &Option<Chan>| {
            let got = t.ca.get(ch.as_ref().unwrap(), DBR_TIME_SHORT, 1, 1.0);
            let got = got.expect("served here");
            (got.value.to_f64().unwrap() as i16, got.timestamp)
        };
        let send = |t: &Task, scan: usize, stamp| {
            let val = get(t, &t.chans[scan].data).0;
            let breaks = t.chans[scan].breaks.load(Ordering::Relaxed);
            let msg = Msg::Data(Data {
                scan,
                stamp,
                val,
                breaks,
            });
            assert!(t.ca.tx.try_send(msg).is_ok(), "the queue has room");
        };
        let dir = tempfile::tempdir().unwrap();
        t.directory(dir.path());
        let steps = &nested.steps;
        let innermost = t.scans.len() - 1;
        for s in 0..=innermost {
            set(t, &t.chans[s].data, 1);
            t.scans[s].counter = 1;
            if s != innermost {
                t.scans[s].next_npts = nested.npts;
            }
        }
        let mut cpt = vec![0; t.scans.len()];
        let mut stamps: Vec<_> = t.chans.iter().map(|c| c.run).collect();
        let mut times = Vec::new();
        let (mut away, mut all) = (false, false);
        for k in 0..=steps.len() {
            if k == from {
                for &s in lost {
                    t.chans[s].breaks.fetch_add(1, Ordering::Relaxed);
                }
                away = true;
            }
            // an end waits for the answer to the one before it, a start for none
            let waits = |t: &Task, s: usize| get(t, &t.chans[s].hand_shake).0 != 0;
            let goes_on = |t: &Task| {
                let step = steps.get(k);
                step.filter(|&&(s, val)| val == 0 || !waits(t, s))
            };
            let returns = away && (k == from + hidden || goes_on(t).is_none());
            if returns {
                (away, all) = (false, k == from + hidden);
                for &s in lost {
                    send(t, s, stamps[s]);
                }
                if let Some(messages) = again {
                    t.ahead.extend(std::iter::from_fn(|| t.rx.try_recv().ok()));
                    for _ in 0..messages {
                        if let Some(msg) = t.ahead.pop_front() {
                            t.dispatch(msg);
                        }
                    }
                    for &s in lost {
                        t.chans[s].breaks.fetch_add(1, Ordering::Relaxed);
                        send(t, s, stamps[s]);
                    }
                }
            }
            if returns || goes_on(t).is_none() {
                t.take_all();
            }
            let Some(&(s, val)) = goes_on(t) else {
                assert_eq!(k, steps.len(), "unanswered");
                break;
            };
            set(t, &t.chans[s].data, val);
            if val == 0 {
                cpt[s] = 0;
                set(t, &t.chans[s].cpt, 0);
                stamps[s] = get(t, &t.chans[s].data).1;
                times.push(epics_time_to_strftime(STAMP_FORMAT, stamps[s]));
            } else {
                t.scans[s].det[0].dxda = Some(vec![k as f32; 2]);
                if s == innermost {
                    cpt[s] = 2;
                    set(t, &t.chans[s].cpt, 2);
                }
                set(t, &t.chans[s].bcpt, cpt[s]);
                set(t, &t.chans[s].hand_shake, 1);
                let of_this_run = s > 0 && stamps[s] > stamps[s - 1];
                if of_this_run && get(t, &t.chans[s - 1].data).0 == 0 {
                    cpt[s - 1] += nested.points;
                    set(t, &t.chans[s - 1].cpt, cpt[s - 1]);
                }
            }
            if !away || !lost.contains(&s) {
                send(t, s, stamps[s]);
            }
            if !away && !(k < from && k + late >= from) {
                t.take_all();
            }
        }
        let mut saved = files(dir.path());
        for file in saved.values_mut() {
            for time in &times {
                for at in 0..file.len() - time.len() {
                    if file[at..].starts_with(time.as_bytes()) {
                        file[at..at + time.len()].fill(0);
                    }
                }
            }
        }
        (saved, all)
    }

    /// The runs of `nested` have the same files with the records of `lost`
    /// away, before any step up to `last` and for any number of them.
    fn a_break_changes_no_file(
        t: &mut Task,
        nested: &Nested,
        last: usize,
        lost: &[usize],
        (late, again): (usize, Option<usize>),
    ) -> std::collections::BTreeMap<String, Vec<u8>> {
        let (whole, _) = nested_scans_with_a_break(t, nested, (0, 0, 0, None), &[]);
        let steps = &nested.steps;
        for from in 0..=last {
            for hidden in 0.. {
                let at = (from, late, hidden, again);
                let (saved, all) = nested_scans_with_a_break(t, nested, at, lost);
                let names: Vec<_> = saved.keys().collect();
                assert!(whole == saved, "{steps:?} {at:?} {lost:?}: {names:?}");
                assert_eq!(t.nb_scan_running, 0, "{steps:?} {at:?} {lost:?}");
                if !all {
                    break;
                }
            }
        }
        whole
    }

    /// `run` with each of `lost` and each of `breaks`, on a task thread each:
    /// the limit of one is no limit of them all.
    async fn with_each_break(
        lost: &[&'static [usize]],
        breaks: &[(usize, Option<usize>)],
        run: impl Fn(&mut Task, &[usize], (usize, Option<usize>)) + Copy + Send + 'static,
    ) {
        for &at in breaks {
            for &lost in lost {
                on_task_thread(move |t| run(t, lost, at)).await;
            }
        }
    }

    /// Nested scans whose records are lost, before any step and for any number
    /// of them, have the files of those whose are not, whatever order of `lost`
    /// they return in.
    async fn a_break_takes_no_scan_out_of_the_one_around_it(
        levels: usize,
        lost: &[&'static [usize]],
        breaks: &[(usize, Option<usize>)],
    ) {
        fn nested(s: usize, levels: usize, inside: usize, steps: &mut Vec<(usize, i16)>) {
            if s < levels {
                for _ in 0..if s == 0 { 2 } else { inside } {
                    steps.push((s, 0));
                    nested(s + 1, levels, inside, steps);
                    steps.push((s, 1));
                }
            }
        }
        with_each_break(lost, breaks, move |t, lost, at| {
            if levels == 3 {
                let mut core = t.scans[1].clone();
                core.name = "core".into();
                t.add(core);
                t.scans[1].trg[0].txsc = 0;
                t.scans[1].trg[0].txpv_rec = "core".into();
                let (scan, i, val) = (1, 0, 1.0);
                t.dispatch(Msg::Txcd { scan, i, val });
            }
            t.has_records();
            for inside in 1..=2 {
                let mut steps = Vec::new();
                nested(0, levels, inside, &mut steps);
                // the second outer scan is as the first
                let last = steps.len() / 2 + 1;
                let (npts, points) = (2, 1);
                let nested = Nested {
                    steps,
                    npts,
                    points,
                };
                let whole = a_break_changes_no_file(t, &nested, last, lost, at);
                let names: Vec<_> = whole.keys().collect();
                assert_eq!(names, ["t_0001.mda", "t_0001_01.mda"]);
            }
            let in_vain = |c: &ScanChans| c.given_up > 0;
            assert!(!t.chans.iter().any(in_vain), "a record told, waited for");
        })
        .await;
    }

    /// [`a_break_changes_no_file`] of two scans, the outer one's runs being
    /// others than of a full number of points with an inner run each.
    async fn a_break_changes_no_file_of(steps: &'static [(usize, i16)], npts: i64, points: i16) {
        let lost: &[&[usize]] = &[&[0, 1], &[1, 0], &[0], &[1]];
        let breaks = [(0, None), (1, None), (0, Some(0)), (0, Some(1))];
        with_each_break(lost, &breaks, move |t, lost, at| {
            t.has_records();
            let steps = steps.to_vec();
            let last = steps.len();
            let nested = Nested {
                steps,
                npts,
                points,
            };
            a_break_changes_no_file(t, &nested, last, lost, at);
        })
        .await;
    }

    #[epics_base_rs::epics_test]
    async fn a_break_changes_no_file_of_an_aborted_scan() {
        let steps = &[
            (0, 0),
            (1, 0),
            (1, 1),
            (1, 0),
            (0, 1),
            (1, 1),
            (0, 0),
            (1, 0),
            (1, 1),
            (1, 0),
            (1, 1),
            (0, 1),
        ];
        a_break_changes_no_file_of(steps, 2, 1).await;
    }

    /// The record waits for its inner scan before it starts again.
    #[epics_base_rs::epics_test]
    async fn a_break_changes_no_file_of_a_scan_started_after_an_abort() {
        let steps = &[
            (0, 0),
            (1, 0),
            (0, 1),
            (1, 1),
            (0, 0),
            (1, 0),
            (1, 1),
            (1, 0),
            (1, 1),
            (0, 1),
        ];
        a_break_changes_no_file_of(steps, 2, 1).await;
    }

    /// Aborted twice, it does not.
    #[epics_base_rs::epics_test]
    async fn a_break_changes_no_file_of_a_scan_aborted_and_started_again() {
        let steps = &[
            (0, 0),
            (1, 0),
            (0, 1),
            (0, 0),
            (1, 1),
            (1, 0),
            (1, 1),
            (1, 0),
            (1, 1),
            (0, 1),
        ];
        a_break_changes_no_file_of(steps, 2, 1).await;
    }

    #[epics_base_rs::epics_test]
    async fn a_break_changes_no_file_of_a_scan_given_more_points() {
        let steps = &[
            (0, 0),
            (1, 0),
            (1, 1),
            (1, 0),
            (1, 1),
            (0, 1),
            (0, 0),
            (1, 0),
            (1, 1),
            (1, 0),
            (1, 1),
            (0, 1),
        ];
        a_break_changes_no_file_of(steps, 1, 1).await;
    }

    #[epics_base_rs::epics_test]
    async fn a_break_changes_no_file_of_a_scan_of_arrays() {
        let steps = &[
            (0, 0),
            (1, 0),
            (1, 1),
            (0, 1),
            (0, 0),
            (1, 0),
            (1, 1),
            (0, 1),
        ];
        a_break_changes_no_file_of(steps, 2, 2).await;
    }

    #[epics_base_rs::epics_test]
    async fn a_break_changes_no_file_of_an_inner_scan_run_alone() {
        let steps = &[
            (1, 0),
            (1, 1),
            (0, 0),
            (1, 0),
            (1, 1),
            (0, 1),
            (1, 0),
            (1, 1),
            (0, 0),
            (1, 0),
            (1, 1),
            (0, 1),
        ];
        a_break_changes_no_file_of(steps, 1, 1).await;
    }

    #[epics_base_rs::epics_test]
    async fn a_break_changes_no_file_of_an_inner_scan_run_alone_after_an_abort() {
        let steps = &[
            (0, 0),
            (1, 0),
            (1, 1),
            (1, 0),
            (0, 1),
            (1, 1),
            (1, 0),
            (1, 1),
            (0, 0),
            (1, 0),
            (1, 1),
            (0, 1),
        ];
        a_break_changes_no_file_of(steps, 3, 1).await;
    }

    #[epics_base_rs::epics_test]
    async fn a_break_takes_no_scan_out_of_two_nested() {
        let lost: &[&[usize]] = &[&[0, 1], &[1, 0], &[0], &[1]];
        let breaks = &[(0, None), (1, None), (2, None)];
        a_break_takes_no_scan_out_of_the_one_around_it(2, lost, breaks).await;
    }

    #[epics_base_rs::epics_test]
    async fn two_breaks_take_no_scan_out_of_two_nested() {
        let lost: &[&[usize]] = &[&[0, 1], &[1, 0], &[0], &[1]];
        let breaks = &[(0, Some(0)), (0, Some(1)), (0, Some(2)), (0, Some(3))];
        a_break_takes_no_scan_out_of_the_one_around_it(2, lost, breaks).await;
    }

    #[epics_base_rs::epics_test]
    async fn a_break_takes_no_scan_out_of_three_nested() {
        let lost: &[&[usize]] = &[&[0, 1, 2], &[2, 1, 0], &[1, 2, 0], &[2, 0], &[1]];
        a_break_takes_no_scan_out_of_the_one_around_it(3, lost, &[(0, None)]).await;
    }

    /// A scan whose number has files gets the first free `_nn`, however many
    /// there are and however long the path.
    #[epics_base_rs::epics_test]
    async fn a_duplicate_name_overwrites_no_file() {
        on_task_thread(|t| {
            let dir = tempfile::tempdir().unwrap();
            t.directory(dir.path());
            let names = (0..=99).map(|n| match n {
                0 => "t_0001.mda".to_string(),
                n => format!("t_0001_{n:02}.mda"),
            });
            for name in names {
                std::fs::write(dir.path().join(name), "kept").unwrap();
            }
            t.run(1, 1, 5.0);
            t.run(1, 1, 6.0);
            let mut after = files(dir.path());
            assert_eq!(t.scans[1].fname, "t_0001_101.mda");
            assert!(after.remove("t_0001_100.mda").is_some());
            assert!(after.remove("t_0001_101.mda").is_some());
            assert_eq!(after.len(), 100);
            assert!(after.values().all(|v| v == b"kept"));

            let long = ["a".repeat(200), "b".repeat(200)].join("/");
            t.dispatch(Msg::FileSubdir(long.as_str().into()));
            t.basename = "c".repeat(120).into();
            t.run(1, 1, 5.0);
            t.run(1, 2, 6.0);
            assert_eq!(files(&dir.path().join(long)).len(), 2);
        })
        .await;
    }

    /// A 2-D scan of three inner scans, whose directory is away from step
    /// `away` until step `back`: the outer start (0), the start and the end of
    /// each inner scan (1, 2; 3, 4; 5, 6), the outer end (7).
    fn scan_2d_with_an_outage(t: &mut Task, away: usize, back: usize) -> Vec<u8> {
        let mut files = scan_2d_beside(&[], t, away, back);
        assert_eq!(files.len(), 1, "{away}..{back}: {:?}", files.keys());
        files.remove("t_0001.mda").unwrap()
    }

    /// The files after a [`scan_2d_with_an_outage`] in a directory that holds
    /// those of the names `there_before`.
    fn scan_2d_beside(
        there_before: &[&str],
        t: &mut Task,
        away: usize,
        back: usize,
    ) -> std::collections::BTreeMap<String, Vec<u8>> {
        let dir = tempfile::tempdir().unwrap();
        let (here, there) = (dir.path().join("here"), dir.path().join("there"));
        std::fs::create_dir(&here).unwrap();
        for name in there_before {
            std::fs::write(here.join(name), "kept").unwrap();
        }
        t.directory(&here);
        t.scans[0].counter = 1;
        t.scans[0].next_npts = 3;
        for step in 0..=7 {
            if step == away {
                std::fs::rename(&here, &there).unwrap();
            }
            if step == back {
                std::fs::rename(&there, &here).unwrap();
            }
            match step {
                0 => t.data(0, 0),
                7 => t.finish(0, 9.0),
                _ if step % 2 == 1 => t.data(1, 0),
                _ => t.finish(1, step as f32),
            }
        }
        if back == 8 {
            std::fs::rename(&there, &here).unwrap();
        }
        files(&here)
    }

    #[derive(Clone, Copy, PartialEq)]
    enum Line {
        Up,
        /// Lost under the next get, whose failure is told first.
        Breaks,
        /// Lost with its record ahead of the next get, which is refused.
        Drops,
        /// The same, but the record is there.
        DropsAlone,
        /// Up without read access.
        Denied,
        Down,
        /// Down till someone waits for it.
        Returns,
    }

    /// A channel served here, on a line the test sets.
    struct Lined {
        chan: Chan,
        line: Arc<Mutex<Line>>,
        breaks: Arc<AtomicUsize>,
        unsettled: Arc<AtomicBool>,
        puts: Arc<Mutex<Vec<EpicsValue>>>,
    }

    impl Lined {
        fn chan(&self) -> Result<&Chan, String> {
            match *self.line.lock() {
                Line::Up | Line::Breaks | Line::Drops | Line::DropsAlone => Ok(&self.chan),
                Line::Down | Line::Returns => Err(CaError::Disconnected.to_string()),
                Line::Denied => Err("no read access".into()),
            }
        }
    }

    #[async_trait::async_trait]
    impl ClientChannel for Lined {
        fn native_type(&self) -> Option<DbFieldType> {
            self.chan().ok()?.native_type()
        }

        fn element_count(&self) -> Option<u32> {
            self.chan().ok()?.element_count()
        }

        fn access(&self) -> (bool, bool) {
            self.chan().map_or((false, false), |ch| ch.access())
        }

        fn subscribe_connection(
            &self,
            handler: Box<dyn Fn(Connection) + Send + Sync>,
        ) -> Result<ClientSubscription, String> {
            let mut line = self.line.lock();
            if *line == Line::Returns {
                *line = Line::Up;
            }
            match *line {
                Line::Down => Ok(ClientSubscription::new(handler)),
                _ => self.chan.subscribe_connection(handler),
            }
        }

        async fn issue_get<'s>(
            &self,
            dbr_type: u16,
            count: u32,
            slot: &'s mut GetSlot,
        ) -> IssuedGet<'s> {
            let line = *self.line.lock();
            if line == Line::Breaks {
                *self.line.lock() = Line::Up;
                return IssuedGet::Pending(Box::pin(async { Err("lost".into()) }));
            }
            if matches!(line, Line::Drops | Line::DropsAlone) {
                *self.line.lock() = Line::Returns;
                let lost = usize::from(line == Line::Drops);
                self.breaks.fetch_add(lost, Ordering::Relaxed);
                self.unsettled.store(true, Ordering::Relaxed);
            }
            match self.chan() {
                Ok(ch) => ch.issue_get(dbr_type, count, slot).await,
                Err(e) => slot.ready(Err(e)),
            }
        }

        async fn subscribe(
            &self,
            _: u16,
            _: u32,
            _: u16,
            _: Box<dyn Fn(epics_base_rs::error::CaResult<Snapshot>) + Send + Sync>,
        ) -> Result<ClientSubscription, String> {
            unreachable!()
        }

        async fn put(
            &self,
            value: EpicsValue,
            callback: bool,
        ) -> Result<Option<epics_base_rs::server::database::PutCompletion>, String> {
            self.puts.lock().push(value.clone());
            self.chan()?.put(value, callback).await
        }
    }

    /// The channels of a record that was lost return one by one, `.DATA` not
    /// last.
    #[epics_base_rs::epics_test]
    async fn a_scan_waits_for_the_channels_of_its_record() {
        on_task_thread(|t| {
            RETRY_WAIT_IN_SECS.store(0, Ordering::Relaxed);
            let dir = tempfile::tempdir().unwrap();
            let served = |name| t.ca.search(name).expect("served here");
            let [points, array, await_, name] = ["X", "A", "D", "N"].map(served);
            t.ca.put(Some(&name), EpicsValue::String("X".into()));
            let line = |t: &Task, chan: &Chan| {
                let line = Arc::new(Mutex::new(Line::Up));
                let lined: Chan = Arc::new(Lined {
                    chan: chan.clone(),
                    line: line.clone(),
                    breaks: t.chans[1].breaks.clone(),
                    unsettled: t.chans[1].unsettled.clone(),
                    puts: Default::default(),
                });
                (Some(lined), line)
            };
            let c = line(t, &points);
            let lines: [_; 4];
            (t.chans[1].bcpt, lines) = {
                let (dxda, a) = line(t, &array);
                let (hand_shake, h) = line(t, &await_);
                let (dxpv, n) = line(t, &name);
                t.chans[1].dxda[0] = dxda;
                t.chans[1].hand_shake = hand_shake;
                t.chans[1].dxpv[0] = dxpv;
                (c.0, [c.1, a, h, n])
            };
            let set = |t: &Task, to: [Line; 4]| {
                for (line, to) in lines.iter().zip(to) {
                    *line.lock() = to;
                }
                let lost = to.iter().any(|l| matches!(l, Line::Down | Line::Returns));
                t.chans[1].unsettled.store(lost, Ordering::Relaxed);
            };

            let (up, down, returns) = (Line::Up, Line::Down, Line::Returns);
            let (breaks, drops, denied) = (Line::Breaks, Line::Drops, Line::Denied);
            let mut whole = None;
            for (case, at_the_end) in [
                [up; 4],
                [returns, up, up, up],
                [up, returns, up, up],
                [up, up, returns, up],
                [returns, returns, returns, up],
                [breaks, up, up, up],
                [up, breaks, up, up],
                [drops, up, up, up],
                [up, drops, up, up],
                [down; 4],
                [up, denied, up, up],
            ]
            .into_iter()
            .enumerate()
            {
                let sub = dir.path().join(case.to_string());
                std::fs::create_dir(&sub).unwrap();
                t.directory(&sub);
                // the end of the file and the arrays of the run before
                t.scans[1].saved_seek_pos = 4;
                t.chans[1].points = 0;
                t.scans[1].det[0].dxda = Some(vec![9.0; 2]);
                t.scans[1].counter = 1;
                set(t, [up, up, up, returns]);
                let named = Msg::Dxnv {
                    scan: 1,
                    i: 0,
                    val: XXNV_OK,
                };
                t.dispatch(named);
                t.data(1, 0);
                t.ca.put(Some(&points), EpicsValue::Double(2.0));
                t.ca.put(Some(&array), EpicsValue::FloatArray(vec![5.0; 2].into()));
                t.ca.put(Some(&await_), EpicsValue::Double(1.0));
                set(t, at_the_end);
                t.data(1, 1);
                let awaits = |t: &Task| {
                    let got = t.ca.get(&await_, DBR_DOUBLE, 1, 1.0).unwrap();
                    got.value.to_f64() != Some(0.0)
                };
                if at_the_end == [down; 4] {
                    assert!(awaits(t), "a lost record's value was taken");
                    for (line, to) in lines.iter().zip([returns, returns, returns, up]) {
                        *line.lock() = to;
                    }
                    t.data(1, 1);
                }
                if at_the_end.contains(&drops) {
                    t.data(1, 1);
                }
                assert!(!awaits(t), "case {case}: the record still waits");
                let saved = files(&sub).remove("t_0001.mda").unwrap();
                let kept = at_the_end[1] == denied;
                let value: f32 = if kept { 9.0 } else { 5.0 };
                assert!(saved.windows(4).any(|w| w == value.to_be_bytes()));
                if !kept {
                    assert_eq!(*whole.get_or_insert(saved.clone()), saved, "case {case}");
                }
                assert_eq!(t.scans[1].det[0].dxpv, "X");
            }

            // The first of two runs is over unseen; the record is lost again
            // as it is asked whether it still has it.
            t.chans[1].data = Some(points.clone());
            let begins = |t: &mut Task| {
                t.ca.put(Some(&points), EpicsValue::Double(0.0));
                let got = t.ca.get(&points, DBR_TIME_SHORT, 1, 1.0).unwrap();
                got.timestamp
            };
            let second = begins(t);
            for (lost, times) in [(breaks, 1), (drops, 2)] {
                t.told(1, WallTime::UNIX_EPOCH, 0, 0);
                t.ca.put(Some(&await_), EpicsValue::Double(1.0));
                set(t, [up, up, lost, up]);
                t.told(1, second, 0, times);
                t.told(1, second, 0, 1);
                let got = t.ca.get(&await_, DBR_DOUBLE, 1, 1.0).unwrap();
                assert_eq!(got.value.to_f64(), Some(0.0), "the first run is not saved");
            }

            // The record is lost as it tells the next and stays away: no other
            // waits for it twice. It is back at the end.
            let third = begins(t);
            t.chans[1].data = t.chans[1].bcpt.clone();
            set(t, [down, down, drops, down]);
            t.chans[1].unsettled.store(false, Ordering::Relaxed);
            let from = Instant::now();
            t.told(1, third, 0, 1);
            let waited = from.elapsed();
            t.data(0, 0);
            t.data(0, 1);
            assert!(from.elapsed() < waited + waited / 2, "waited again");
            let begun = epics_time_to_strftime(STAMP_FORMAT, third);
            assert_ne!(t.scans[1].stamp, begun, "told by a lost record");
            set(t, [up; 4]);
            t.told(1, third, 1, 0);
            assert_eq!((t.scans[1].data, &t.scans[1].stamp), (1, &begun));

            // All of it but `.AWAIT` is back.
            let fourth = begins(t);
            set(t, [up, up, down, up]);
            t.chans[1].unsettled.store(false, Ordering::Relaxed);
            t.told(1, fourth, 0, 1);
            assert_eq!(t.scans[1].data, 0);
        })
        .await;
    }

    /// The three inner scans of a file of [`scan_2d_with_an_outage`].
    fn inner_scans(file: &[u8]) -> [Option<&[u8]>; 3] {
        const TABLE: usize = 40;
        let at = |pos: usize| u32::from_be_bytes(file[pos..pos + 4].try_into().unwrap()) as usize;
        let size = at(TABLE + 8) - at(TABLE);
        let size = if at(TABLE + 4) == 0 { size } else { size / 2 };
        [0, 4, 8].map(|slot| {
            let pos = at(TABLE + slot);
            (pos != 0).then(|| &file[pos..pos + size])
        })
    }

    #[epics_base_rs::epics_test]
    async fn a_header_given_up_is_written_with_the_next_data() {
        on_task_thread(|t| {
            RETRY_WAIT_IN_SECS.store(0, Ordering::Relaxed);
            let whole = scan_2d_with_an_outage(t, 9, 9);
            for (away, back) in [(0, 1), (0, 2), (1, 2), (3, 4), (5, 6)] {
                let got = scan_2d_with_an_outage(t, away, back);
                assert!(got == whole, "{away}..{back}");
            }
            // The second inner scan is lost, the others are where they were.
            let [first, _, third] = inner_scans(&whole);
            for (away, back) in [(3, 5), (4, 5)] {
                let got = scan_2d_with_an_outage(t, away, back);
                let got = inner_scans(&got);
                assert!((got[0], got[2]) == (first, third), "{away}..{back}");
                assert_eq!(got[1].is_none(), away == 3);
            }
        })
        .await;
    }

    /// The directory is away as the scan starts, so a name in it looks free:
    /// no file there is overwritten when the header is written after all, with
    /// an inner scan or at the end, and the new name is told.
    #[epics_base_rs::epics_test]
    async fn a_header_written_late_overwrites_no_file() {
        on_task_thread(|t| {
            RETRY_WAIT_IN_SECS.store(0, Ordering::Relaxed);
            t.filename_ch = t.ca.search("N");
            t.ca.pend(&[t.filename_ch.as_ref()], 5.0);
            let taken = ["t_0001.mda", "t_0001_01.mda"];
            for back in 1..=7 {
                let alone = scan_2d_with_an_outage(t, 0, back);
                let mut files = scan_2d_beside(&taken, t, 0, back);
                for name in taken {
                    let kept = files.remove(name).unwrap();
                    assert_eq!(kept, b"kept", "back at {back}: {name}");
                }
                let new = files.remove("t_0001_02.mda").unwrap();
                assert!(new == alone, "back at {back}");
                assert!(files.is_empty(), "back at {back}: {:?}", files.keys());
                let told =
                    t.ca.get(t.filename_ch.as_ref().unwrap(), DBR_STRING, 1, 5.0);
                assert_eq!(
                    told.unwrap().value,
                    EpicsValue::String("t_0001_02.mda".into())
                );
            }
            // Away until the scan is over: given up.
            let files = scan_2d_beside(&taken, t, 0, 8);
            assert_eq!(files.len(), 2);
            assert!(files.values().all(|v| v == b"kept"));
        })
        .await;
    }

    /// `[filename]` stays at the run named last when an earlier one, its
    /// header still owed, takes another name.
    #[epics_base_rs::epics_test]
    async fn a_header_written_late_leaves_the_name_of_a_later_run() {
        on_task_thread(|t| {
            RETRY_WAIT_IN_SECS.store(0, Ordering::Relaxed);
            t.filename_ch = t.ca.search("N");
            t.ca.pend(&[t.filename_ch.as_ref()], 5.0);
            let (mut s, inner) = (Scan::new("other"), &t.scans[1]);
            (s.data, s.mpts, s.next_npts, s.counter) = (1, 2, 2, 2);
            s.det = inner.det.clone();
            t.add(s);
            let dir = tempfile::tempdir().unwrap();
            let (here, there) = (dir.path().join("here"), dir.path().join("there"));
            for later_run_over in [false, true] {
                std::fs::create_dir(&here).unwrap();
                std::fs::write(here.join("t_0001.mda"), "kept").unwrap();
                t.directory(&here);
                std::fs::rename(&here, &there).unwrap();
                t.scans[0].counter = 1;
                t.data(0, 0);
                std::fs::rename(&there, &here).unwrap();
                t.data(2, 0);
                if later_run_over {
                    t.finish(2, 1.0);
                }
                t.data(0, 1);
                if !later_run_over {
                    t.finish(2, 1.0);
                }
                let names: Vec<_> = files(&here).into_keys().collect();
                assert_eq!(names, ["t_0001.mda", "t_0001_01.mda", "t_0002.mda"]);
                let told = t.filename_ch.as_ref().unwrap();
                let told = t.ca.get(told, DBR_STRING, 1, 5.0).unwrap();
                assert_eq!(told.value, EpicsValue::String("t_0002.mda".into()));
                std::fs::remove_dir_all(&here).unwrap();
            }
        })
        .await;
    }

    /// A run whose header was given up takes those inside it along when the
    /// scan around it starts anew; the next of these is not held up by it.
    #[epics_base_rs::epics_test]
    async fn a_run_inside_one_given_up_has_a_file_of_its_own() {
        on_task_thread(|t| {
            RETRY_WAIT_IN_SECS.store(0, Ordering::Relaxed);
            let (mut s, inner) = (Scan::new("innermost"), &t.scans[1]);
            (s.data, s.mpts, s.next_npts) = (1, 2, 2);
            s.det = inner.det.clone();
            t.add(s);
            t.scans[1].trg[0].txsc = 0;
            t.scans[1].trg[0].txpv_rec = "innermost".into();
            t.dispatch(Msg::Txcd {
                scan: 1,
                i: 0,
                val: 1.0,
            });
            assert_eq!(t.scans[1].nxt, Some(2));
            let dir = tempfile::tempdir().unwrap();
            let (here, there) = (dir.path().join("here"), dir.path().join("there"));
            for in_a_run in [false, true] {
                std::fs::create_dir(&here).unwrap();
                t.directory(&here);
                std::fs::rename(&here, &there).unwrap();
                for scan in 0..=2 {
                    t.scans[scan].counter = 1;
                    t.data(scan, 0);
                }
                if !in_a_run {
                    t.finish(2, 1.0);
                }
                t.data(0, 1);
                std::fs::rename(&there, &here).unwrap();
                let given_up = t.abandoned_writes;
                t.data(0, 0);
                if in_a_run {
                    t.finish(2, 1.0);
                }
                t.run(2, 3, 5.0);
                assert_eq!(t.abandoned_writes, given_up);
                let names: Vec<_> = files(&here).into_keys().collect();
                assert_eq!(names, ["t_0001.mda", "t_0003.mda"]);
                std::fs::remove_dir_all(&here).unwrap();
                t.data(1, 1);
                t.data(0, 1);
            }
        })
        .await;
    }

    /// An inner scan that starts when each point of the outer one has had its
    /// own finds no place in that file.
    #[epics_base_rs::epics_test]
    async fn an_inner_scan_past_the_last_point_has_a_file_of_its_own() {
        on_task_thread(|t| {
            let dir = tempfile::tempdir().unwrap();
            t.directory(dir.path());
            t.run_2d(1);
            t.scans[0].counter = 2;
            t.data(0, 0);
            t.run(1, 3, 1.0);
            t.run(1, 3, 2.0);
            t.run(1, 3, 5.0);
            t.finish(0, 3.0);
            let files = files(dir.path());
            assert_eq!(
                files.keys().collect::<Vec<_>>(),
                ["t_0001.mda", "t_0002.mda", "t_0003.mda"]
            );
            // The scan number is all they differ by.
            assert!(files["t_0001.mda"][8..] == files["t_0002.mda"][8..]);
        })
        .await;
    }

    /// NPTS may be written while its scan runs; the file has room for the
    /// points its header says, the next run has the new number.
    #[epics_base_rs::epics_test]
    async fn a_run_keeps_the_npts_it_started_with() {
        on_task_thread(|t| {
            let dir = tempfile::tempdir().unwrap();
            t.directory(dir.path());
            t.run_2d(1);
            for (counter, npts) in [(2, 1), (3, 3)] {
                t.dispatch(Msg::Npts { scan: 0, val: 2 });
                t.scans[0].counter = counter;
                t.data(0, 0);
                t.dispatch(Msg::Npts { scan: 0, val: npts });
                t.run(1, counter, 1.0);
                t.run(1, counter, 2.0);
                t.scans[0].det[0].dxcv = 4.0;
                t.dispatch(Msg::Cpt { scan: 0, val: 3 });
                t.chans[0].points = 3;
                t.finish(0, 3.0);
            }
            t.run_2d(4);
            let mut files = files(dir.path());
            let next = files.remove("t_0004.mda").unwrap();
            assert_eq!(next[32..36], 3i32.to_be_bytes());
            let whole = &files["t_0001.mda"][8..];
            assert_eq!(files.len(), 3);
            for (name, file) in &files {
                assert!(&file[8..] == whole, "{name}");
            }
        })
        .await;
    }

    #[epics_base_rs::epics_test]
    async fn scans_linked_in_a_ring_have_a_rank_each() {
        on_task_thread(|t| {
            let dir = tempfile::tempdir().unwrap();
            t.directory(dir.path());
            t.run_2d(1);
            for (back_to, counter) in [("outer", 2), ("inner", 3)] {
                t.scans[1].trg[0].txsc = 0;
                t.scans[1].trg[0].txpv_rec = back_to.into();
                t.dispatch(Msg::Txcd {
                    scan: 1,
                    i: 0,
                    val: 1.0,
                });
                t.run_2d(counter);
                assert!(t.info().contains("  rank : 2\n  links:outer->inner\n"));
            }
            assert!(t.info().contains("  rank : 1\n  links:inner\n"));
            let files = files(dir.path());
            assert_eq!(files.len(), 3);
            for (name, file) in &files {
                assert!(file[8..] == files["t_0001.mda"][8..], "{name}");
            }
        })
        .await;
    }

    /// A break takes the answer to an end, or only the word that it was taken.
    /// The record goes on after it and each run is saved once.
    #[epics_base_rs::epics_test]
    async fn an_answer_lost_in_a_break_is_given_again() {
        on_task_thread(|t| {
            let dir = tempfile::tempdir().unwrap();
            let served = |t: &Task, name| t.ca.search(name).expect("served here");
            let [await_, data, array] = ["X", "D", "A"].map(|name| served(t, name));
            let line = |chan: &Chan, line: &Arc<Mutex<Line>>, t: &Task| -> Option<Chan> {
                Some(Arc::new(Lined {
                    chan: chan.clone(),
                    line: line.clone(),
                    breaks: t.chans[1].breaks.clone(),
                    unsettled: t.chans[1].unsettled.clone(),
                    puts: Default::default(),
                }))
            };
            let [answers, arrays] = [(); 2].map(|()| Arc::new(Mutex::new(Line::Up)));
            t.chans[1].hand_shake = line(&await_, &answers, t);
            t.chans[1].dxda[0] = line(&array, &arrays, t);
            t.chans[1].data = Some(data.clone());
            let get = |t: &Task, ch| t.ca.get(ch, DBR_TIME_SHORT, 1, 1.0).unwrap();
            let awaits = |t: &Task| get(t, &await_).value.to_f64() != Some(0.0);
            // a run of the inner record begins, or ends with its arrays at `v`
            let begins = |t: &Task| {
                t.ca.put(Some(&data), EpicsValue::Short(0));
                get(t, &data).timestamp
            };
            let ends = |t: &Task, v: f32| {
                let v = EpicsValue::FloatArray(vec![v; 2].into());
                t.ca.put(Some(&array), v);
                t.ca.put(Some(&data), EpicsValue::Short(1));
                t.ca.put(Some(&await_), EpicsValue::Short(1));
            };
            let mut plain = None;
            let cases = [
                "plain",
                "put lost",
                "put lost, next start told before the break",
                "put lost, then .AWAIT as it is asked",
                "put lost, then the record as its arrays are read",
                "put lost, next start told, then .AWAIT as it is asked",
                "reply lost, next run missed",
                "reply lost, next run missed, then the record as its arrays are read",
                "answered, next run missed",
                "answered, then held by a user",
            ];
            for (i, case) in cases.into_iter().enumerate() {
                let sub = dir.path().join(i.to_string());
                std::fs::create_dir(&sub).unwrap();
                t.directory(&sub);
                t.scans[0].counter = 1;
                t.scans[0].next_npts = 3;
                t.data(0, 0);
                let first = begins(t);
                t.told(1, first, 0, 0);
                ends(t, 1.0);
                *answers.lock() = match case {
                    _ if case.starts_with("put lost") => Line::Down,
                    _ if case.starts_with("reply lost") => Line::Breaks,
                    _ => Line::Up,
                };
                let missed = case.contains("missed");
                let mut second = begins(t);
                t.told(1, first, 1, 0);
                assert_eq!(awaits(t), case.starts_with("put lost"), "{case}");
                *answers.lock() = Line::Up;
                if missed {
                    ends(t, 2.0);
                    second = begins(t);
                }
                if case.contains("told") || case.contains("user") || case == "plain" {
                    t.told(1, second, 0, 0);
                }
                if case.contains("user") {
                    t.ca.put(Some(&await_), EpicsValue::Short(1));
                }
                if case.contains("asked") {
                    *answers.lock() = Line::DropsAlone;
                    t.told(1, second, 0, 1);
                }
                if case.contains("read") {
                    *arrays.lock() = Line::Drops;
                    t.told(1, second, 0, 2);
                }
                if case != "plain" && !case.contains("asked") {
                    t.told(1, second, 0, 1);
                    t.told(1, second, 0, 1);
                }
                assert_eq!(awaits(t), case.contains("user"), "{case}");
                let mut third = second;
                if !missed {
                    ends(t, 2.0);
                    t.told(1, second, 1, 0);
                    third = begins(t);
                    t.told(1, third, 0, 0);
                }
                ends(t, 3.0);
                t.told(1, third, 1, 0);
                assert!(!awaits(t), "{case}");
                t.finish(0, 9.0);
                let mut saved = std::fs::read(sub.join("t_0001.mda")).unwrap();
                for run in [first, second, third] {
                    let time = epics_time_to_strftime(STAMP_FORMAT, run);
                    for at in 0..saved.len() - time.len() {
                        if saved[at..].starts_with(time.as_bytes()) {
                            saved[at..at + time.len()].fill(0);
                        }
                    }
                }
                assert_eq!(files(&sub).len(), 1, "{case}");
                assert_eq!(t.nb_scan_running, 0, "{case}");
                assert_eq!(*plain.get_or_insert(saved.clone()), saved, "{case}");
            }
        })
        .await;
    }

    /// A break hides what changed in a record. Its next start, told first when
    /// it is back, has the file of one whose changes were told before it.
    #[epics_base_rs::epics_test]
    async fn a_start_takes_what_changed_in_a_break() {
        on_task_thread(|t| {
            RETRY_WAIT_IN_SECS.store(0, Ordering::Relaxed);
            let dir = tempfile::tempdir().unwrap();
            let data = t.ca.search("D");
            let line = Arc::new(Mutex::new(Line::Up));
            let [ok, one, name] = ["D", "X", "N"].map(|name| {
                let chan: Chan = Arc::new(Lined {
                    chan: t.ca.search(name).expect("served here"),
                    line: line.clone(),
                    breaks: t.chans[1].breaks.clone(),
                    unsettled: t.chans[1].unsettled.clone(),
                    puts: Default::default(),
                });
                Some(chan)
            });
            let away: Option<Chan> = Some(Arc::new(Lined {
                chan: t.ca.search("X").expect("served here"),
                line: Arc::new(Mutex::new(Line::Down)),
                breaks: Default::default(),
                unsettled: Default::default(),
                puts: Default::default(),
            }));
            let status = ok.clone();
            t.ca.put(one.as_ref(), EpicsValue::Double(1.0));
            t.ca.put(name.as_ref(), EpicsValue::String("PV".into()));
            let c = &mut t.chans[1];
            (c.npts, c.txcd[0], c.pxsm[0], c.data) = (one.clone(), one, name.clone(), data);
            (c.pxnv[0], c.pxpv[0]) = (ok.clone(), name.clone());
            (c.rxnv[0], c.rxpv[0]) = (ok.clone(), name.clone());
            (c.dxnv[0], c.dxpv[0]) = (ok.clone(), name.clone());
            (c.txnv[0], c.txpv[0]) = (ok, name);
            t.scans[1].pos[0].pxra = vec![0.0; 2];

            let tell_changes = |t: &mut Task| {
                let (scan, i, val) = (1, 0, XXNV_OK);
                let pv = "PV".into();
                for msg in [
                    Msg::Npts { scan, val: 1 },
                    Msg::Pxnv { scan, i, val },
                    Msg::Pxsm { scan, i, val: pv },
                    Msg::Rxnv { scan, i, val },
                    Msg::Dxnv { scan, i, val },
                    Msg::Txnv { scan, i, val },
                    Msg::Txcd { scan, i, val: 1.0 },
                ] {
                    t.dispatch(msg);
                }
            };
            let as_before = |t: &mut Task| {
                let mut s = Scan::new("inner");
                s.data = 1;
                (s.mpts, s.next_npts) = (2, 2);
                (s.pos[0].pxsm, s.pos[0].pxra) = ("OLD".into(), vec![0.0; 2]);
                (s.det[0].dxnv, s.det[0].dxpv) = (XXNV_OK, "OLD".into());
                s.det[0].dxda = Some(vec![0.0; 2]);
                t.scans[1] = s;
                t.chans[1].stale = false;
            };
            let second = t.chans[1].run + Duration::from_secs(1);
            let mut plain = [None, None];
            for (i, (case, outer)) in [
                ("told", false),
                ("start missed", false),
                ("end told first", false),
                ("an answer lost", false),
                ("lost again", false),
                ("links lost alone", false),
                ("the end before missed, lost again", false),
                ("told, start missed, then links down", false),
                ("one channel stays away", false),
                ("told", true),
                ("start missed", true),
                ("other settings told before the break", true),
            ]
            .into_iter()
            .enumerate()
            {
                as_before(t);
                if case.starts_with("the end before") {
                    t.directory(&dir.path().join("gone"));
                    t.data(1, 0);
                }
                let sub = dir.path().join(i.to_string());
                std::fs::create_dir(&sub).unwrap();
                t.directory(&sub);
                (t.scans[0].counter, t.scans[1].counter) = (1, 1);
                if case.starts_with("told") {
                    tell_changes(t);
                }
                let down = case.ends_with("down");
                t.ca.put(
                    status.as_ref(),
                    EpicsValue::Double(if down { 6.0 } else { 0.0 }),
                );
                t.chans[1].txcd[1] = None;
                if case == "one channel stays away" {
                    t.chans[1].txcd[1] = away.clone();
                    t.chans[1].stale = true;
                } else if case != "told" {
                    t.chans[1].unsettled.store(true, Ordering::Relaxed);
                }
                if case == "end told first" {
                    t.data(1, 1);
                }
                *line.lock() = match case {
                    "an answer lost" => Line::Breaks,
                    "links lost alone" => Line::DropsAlone,
                    _ if case.ends_with("lost again") => Line::Drops,
                    _ if outer => Line::Returns,
                    _ => Line::Up,
                };
                t.take_all();
                if outer {
                    t.tells(0, t.chans[0].run, 0, 0);
                }
                if case.starts_with("other settings") {
                    let (scan, i, val) = (1, 0, mda::XXNV_BADPV);
                    for msg in [
                        Msg::Npts { scan, val: 2 },
                        Msg::Pxnv { scan, i, val },
                        Msg::Rxnv { scan, i, val },
                        Msg::Dxnv { scan, i, val },
                    ] {
                        assert!(t.ca.tx.try_send(msg).is_ok(), "the queue has room");
                    }
                }
                let breaks = match case {
                    "end told first" => 0,
                    _ if case.ends_with("lost again") => 2,
                    _ => 1,
                };
                t.told(1, second, 0, breaks);
                if case != "told" {
                    tell_changes(t);
                }
                t.finish(1, 1.0);
                if outer {
                    t.finish(0, 2.0);
                }
                t.chans[1].run = WallTime::UNIX_EPOCH;
                let saved = files(&sub);
                assert_eq!(saved.keys().collect::<Vec<_>>(), ["t_0001.mda"], "{case}");
                let plain = plain[usize::from(outer)].get_or_insert(saved.clone());
                assert!(*plain == saved, "{case}, outer {outer}");
            }
        })
        .await;
    }

    /// An outer scan linked to its inner one in the break that hid both starts,
    /// which are told in either order; the outer's run before may end in it too.
    /// With the inner one linked back to it either may be the outer one.
    #[epics_base_rs::epics_test]
    async fn a_scan_linked_in_a_break_is_inside_the_other() {
        on_task_thread(|t| {
            let dir = tempfile::tempdir().unwrap();
            let served = |t: &Task, name| Some(t.ca.search(name).expect("served here"));
            let [ok, one, name] = ["D", "X", "N"].map(|name| served(t, name));
            t.ca.put(ok.as_ref(), EpicsValue::Double(0.0));
            t.ca.put(one.as_ref(), EpicsValue::Double(1.0));
            t.ca.put(name.as_ref(), EpicsValue::String("inner.EXSC".into()));
            let held = served(t, "H0");
            let cases = [(0, 1), (1, 0)].into_iter().flat_map(|order| {
                [(false, false), (true, false), (false, true)]
                    .map(|(runs, ring)| (order, runs, ring))
            });
            for (i, ((first, second), runs, ring)) in cases.enumerate() {
                let case = format!("{first} told first, one before: {runs}, ring: {ring}");
                let sub = dir.path().join(i.to_string());
                std::fs::create_dir(&sub).unwrap();
                t.directory(&sub);
                (t.scans[0].counter, t.scans[1].counter) = (1, 1);
                (t.scans[1].trg[0].txsc, t.scans[1].trg[0].txpv_rec) = (0, "outer".into());
                let (scan, val) = (1, f32::from(u8::from(ring)));
                t.dispatch(Msg::Txcd { scan, i: 0, val });
                let (scan, i, val) = (0, 0, 1);
                t.dispatch(Msg::Txnv { scan, i, val });
                assert_eq!(t.scans[0].nxt, None);
                if runs {
                    t.data(0, 0);
                    t.chans[0].data = served(t, "D0");
                    t.ca.put(t.chans[0].data.as_ref(), EpicsValue::Short(0));
                    t.chans[0].hand_shake = held.clone();
                    t.ca.put(held.as_ref(), EpicsValue::Short(1));
                }
                let c = &mut t.chans[0];
                (c.txnv[0], c.txpv[0]) = (ok.clone(), name.clone());
                c.txcd[0] = one.clone();
                c.unsettled.store(true, Ordering::Relaxed);
                let stamp = match runs {
                    true => t.ca.get(c.data.as_ref().unwrap(), DBR_TIME_SHORT, 1, 1.0),
                    false => None,
                };
                let stamp = stamp.map_or(c.run + Duration::from_secs(1), |s| s.timestamp);
                t.tells(first, stamp, 0, 1);
                t.tells(second, stamp, 0, 1);
                t.take_all();
                t.finish(1, 1.0);
                t.finish(0, 2.0);
                assert_eq!(files(&sub).len(), 1 + usize::from(runs), "{case}");
                if !ring {
                    assert_eq!(t.scans[1].outer, Some(0), "{case}");
                }
                (t.chans[0].data, t.chans[0].hand_shake) = (None, None);
            }
        })
        .await;
    }

    /// An outer scan's link taken away in its run, or after it and told first
    /// after a break: its runs so far stay inside it, by its count of points.
    #[epics_base_rs::epics_test]
    async fn a_link_taken_away_leaves_the_inner_runs_inside() {
        on_task_thread(|t| {
            t.has_records();
            let cases = [(false, 2), (false, 0), (true, 2), (true, 0)];
            for (in_the_run, points) in cases {
                let dir = tempfile::tempdir().unwrap();
                t.directory(dir.path());
                t.ca.put(t.chans[0].bcpt.as_ref(), EpicsValue::Short(points));
                (t.scans[0].counter, t.scans[1].counter) = (1, 1);
                let link = |val| Msg::Txcd { scan: 0, i: 0, val };
                t.dispatch(link(1.0));
                let stamps = [1, 2, 3].map(|n| t.chans[1].run + Duration::from_secs(n));
                t.told(0, stamps[0], 0, 0);
                t.told(1, stamps[1], 0, 0);
                t.finish(1, 1.0);
                if in_the_run {
                    t.dispatch(link(0.0));
                }
                // the inner scan's second run and the outer's end are hidden
                assert!(t.ca.tx.try_send(link(0.0)).is_ok());
                t.tells(0, stamps[0], 1, 1);
                t.tells(1, stamps[2], 1, 1);
                t.take_all();
                let saved = 1 + usize::from(points == 0);
                assert_eq!(files(dir.path()).len(), saved, "{in_the_run} {points}");
            }
        })
        .await;
    }

    /// An outer record whose `.CPT` or `.BCPT` is not back yet, or is lost again
    /// as it is asked, is asked once it is back; one whose count alone stays away
    /// is not waited for.
    #[epics_base_rs::epics_test]
    async fn an_outer_count_lost_moves_no_inner_run() {
        on_task_thread(|t| {
            RETRY_WAIT_IN_SECS.store(0, Ordering::Relaxed);
            let dir = tempfile::tempdir().unwrap();
            let served = |t: &Task, name| Some(t.ca.search(name).expect("served here"));
            for s in 0..2 {
                let [data, hand_shake] = ["D", "H"].map(|f| served(t, format!("{f}{s}")));
                (t.chans[s].data, t.chans[s].hand_shake) = (data, hand_shake);
            }
            // for no point counted, the hidden run was not for one of the outer's
            let cases = [
                (0, Line::Returns, 2, 2),
                (0, Line::Drops, 2, 2),
                (1, Line::Drops, 0, 3),
                (1, Line::Down, 2, 2),
            ];
            for (i, (count, line, points, saved)) in cases.into_iter().enumerate() {
                t.ca.put(served(t, "B0".into()).as_ref(), EpicsValue::Short(points));
                let sub = dir.path().join(i.to_string());
                std::fs::create_dir(&sub).unwrap();
                t.directory(&sub);
                (t.scans[0].counter, t.scans[1].counter) = (1, 1);
                t.data(0, 0);
                t.data(1, 0);
                t.finish(1, 1.0);
                let lines = [0, 1].map(|_| Arc::new(Mutex::new(Line::Up)));
                let lined = |n: usize, name: &str| {
                    let lined: Chan = Arc::new(Lined {
                        chan: served(t, name.into()).unwrap(),
                        line: lines[n].clone(),
                        breaks: t.chans[0].breaks.clone(),
                        unsettled: t.chans[0].unsettled.clone(),
                        puts: Default::default(),
                    });
                    Some(lined)
                };
                (t.chans[0].cpt, t.chans[0].bcpt) = (lined(0, "C0"), lined(1, "B0"));
                // the inner scan's second run, the outer's end and start and
                // the inner's start are hidden
                let stamps = [0, 1].map(|s| {
                    let data = t.chans[s].data.clone();
                    t.ca.put(data.as_ref(), EpicsValue::Short(0));
                    t.ca.put(t.chans[s].hand_shake.as_ref(), EpicsValue::Short(1));
                    let told = t.ca.get(&data.unwrap(), DBR_TIME_SHORT, 1, 1.0);
                    told.expect("served here").timestamp
                });
                t.tells(1, stamps[1], 0, 1);
                t.tells(0, stamps[0], 0, 1);
                t.hear_the_lost();
                if line == Line::Drops {
                    let breaks = t.chans[0].breaks.load(Ordering::Relaxed) + 1;
                    let msg = Msg::Data(Data {
                        scan: 0,
                        stamp: stamps[0],
                        val: 0,
                        breaks,
                    });
                    assert!(t.ca.tx.try_send(msg).is_ok(), "the queue has room");
                }
                *lines[count].lock() = line;
                t.chans[0].unsettled.store(true, Ordering::Relaxed);
                while let Some(msg) = t.ahead.pop_front() {
                    t.dispatch(msg);
                }
                t.take_all();
                assert_eq!((t.scans[0].data, t.scans[1].data), (0, 0));
                let (outer, inner) = (&t.scans[0], &t.scans[1]);
                assert_eq!((outer.inner_runs, inner.outer, inner.slot), (1, Some(0), 0));
                t.finish(1, 3.0);
                t.finish(0, 4.0);
                assert_eq!(files(&sub).len(), saved, "{i}");
            }
        })
        .await;
    }

    /// The outer scan ended behind a break, and the start of its last inner run
    /// is in the queue still: that one's end may come after what the outer
    /// record tells, and the outer's count be refused, its line being settled
    /// or not.
    #[epics_base_rs::epics_test]
    async fn the_last_inner_run_is_inside_whatever_else_is_told() {
        on_task_thread(|t| {
            t.has_records();
            t.ca.put(t.chans[0].bcpt.as_ref(), EpicsValue::Short(2));
            let count = t.chans[0].bcpt.take();
            for (line, settled) in [
                (Line::Up, true),
                (Line::Denied, true),
                (Line::Denied, false),
            ] {
                let dir = tempfile::tempdir().unwrap();
                t.directory(dir.path());
                t.chans[0].bcpt = Some(Arc::new(Lined {
                    chan: count.clone().unwrap(),
                    line: Arc::new(Mutex::new(line)),
                    breaks: Default::default(),
                    unsettled: Default::default(),
                    puts: Default::default(),
                }));
                let stamps = [1, 2, 3].map(|n| t.chans[0].run + Duration::from_secs(n));
                t.told(0, stamps[0], 0, 0);
                t.told(1, stamps[1], 0, 0);
                t.finish(1, 1.0);
                t.tells(1, stamps[2], 0, 0);
                t.tells(0, stamps[0], 1, 1);
                t.scans[1].det[0].dxda = Some(vec![2.0; 2]);
                t.tells(1, stamps[2], 1, 0);
                let start = t.rx.try_recv().unwrap();
                t.ahead.push_back(start);
                t.hear_the_lost();
                t.chans[0].unsettled.store(!settled, Ordering::Relaxed);
                while let Some(msg) = t.ahead.pop_front() {
                    t.dispatch(msg);
                }
                assert_eq!((t.scans[1].outer, t.scans[1].slot), (Some(0), 1));
                t.take_all();
                assert_eq!((t.scans[0].data, t.scans[1].data), (1, 1));
                assert_eq!(files(dir.path()).len(), 1);
            }
        })
        .await;
    }

    /// A telling from before the last break is not asked about: `.DATA` may be
    /// the one channel of its record that is not back yet.
    #[epics_base_rs::epics_test]
    async fn an_old_telling_is_not_asked_about() {
        on_task_thread(|t| {
            let [data, hand_shake] = ["D", "H0"].map(|name| {
                let chan: Chan = Arc::new(Lined {
                    chan: t.ca.search(name).expect("served here"),
                    line: Arc::new(Mutex::new(Line::Down)),
                    breaks: Default::default(),
                    unsettled: Default::default(),
                    puts: Default::default(),
                });
                Some(chan)
            });
            (t.chans[1].data, t.chans[1].hand_shake) = (data, hand_shake);
            let stamp = t.chans[1].run + Duration::from_secs(1);
            t.tells(1, stamp, 0, 1);
            t.tells(0, stamp, 0, 1);
            t.chans[1].breaks.fetch_add(1, Ordering::Relaxed);
            t.ahead.extend(std::iter::from_fn(|| t.rx.try_recv().ok()));
            t.hear_the_lost();
            assert!(matches!(t.ahead.make_contiguous(), [Msg::Steps(d, [0])] if d.scan == 0));
        })
        .await;
    }

    /// Only what the record itself told of its settings before the break is
    /// taken ahead of its turn.
    #[epics_base_rs::epics_test]
    async fn settings_told_before_a_break_are_taken_first() {
        on_task_thread(|t| {
            let (scan, val) = (1, 1);
            let start = Data {
                scan,
                val: 0,
                stamp: t.chans[1].run,
                breaks: 0,
            };
            t.ahead.extend([
                Msg::Npts { scan: 0, val: 7 },
                Msg::Cpt { scan, val },
                Msg::Npts { scan, val: 5 },
                Msg::Npts { scan, val: 6 },
                Msg::Steps(start, &[0]),
                Msg::Npts { scan, val: 8 },
            ]);
            t.take_settings_told_before(1);
            assert_eq!((t.scans[0].next_npts, t.scans[1].next_npts), (2, 6));
            assert!(matches!(
                t.ahead.make_contiguous(),
                [
                    Msg::Npts { scan: 0, val: 7 },
                    Msg::Cpt { scan: 1, val: 1 },
                    Msg::Steps(_, [0]),
                    Msg::Npts { scan: 1, val: 8 }
                ]
            ));
        })
        .await;
    }

    /// A link whose name was cleared in a break is no link of the next run,
    /// though its status told before the break is taken with the name of now,
    /// or is read just before the name is cleared.
    #[epics_base_rs::epics_test]
    async fn a_link_cleared_in_a_break_is_none() {
        on_task_thread(|t| {
            let served = |t: &Task, name| Some(t.ca.search(name).expect("served here"));
            let (status, name) = (served(t, "D"), served(t, "N"));
            t.ca.put(name.as_ref(), EpicsValue::String("".into()));
            let c = &mut t.chans[1];
            (c.pxnv[0], c.pxpv[0]) = (status.clone(), name.clone());
            (c.rxnv[0], c.rxpv[0]) = (status.clone(), name.clone());
            (c.dxnv[0], c.dxpv[0]) = (status.clone(), name.clone());
            (c.txnv[0], c.txpv[0]) = (status.clone(), name);
            for read in [mda::XXNV_NOPV, XXNV_OK] {
                t.ca.put(status.as_ref(), EpicsValue::Double(read.into()));
                t.chans[1].stale = true;
                let (scan, i, val) = (1, 0, XXNV_OK);
                t.ahead.extend([
                    Msg::Pxnv { scan, i, val },
                    Msg::Rxnv { scan, i, val },
                    Msg::Dxnv { scan, i, val },
                    Msg::Txnv { scan, i, val },
                ]);
                let start = Data {
                    scan,
                    val: 0,
                    stamp: t.chans[1].run,
                    breaks: 0,
                };
                t.ahead.push_back(Msg::Steps(start, &[0]));
                assert!(t.refresh(1));
                t.ahead.clear();
                let s = &t.scans[1];
                let held = [s.pos[0].pxnv, s.pos[0].rxnv, s.det[0].dxnv, s.trg[0].txnv];
                assert_eq!(held, [mda::XXNV_NOPV; 4], "{read}");
            }
        })
        .await;
    }

    /// The description a link's PV had when the link was given another, taken
    /// from the queue only then, is not the other's.
    #[epics_base_rs::epics_test]
    async fn a_description_stays_with_its_pv() {
        on_task_thread(|t| {
            let (tx, mut queue) = mpsc::channel(8);
            t.ca.tx = tx;
            let served = |t: &Task, name| Some(t.ca.search(name).expect("served here"));
            let (ok, name, desc) = (served(t, "D"), served(t, "N"), served(t, "X.DESC"));
            t.ca.put(ok.as_ref(), EpicsValue::Double(0.0));
            let c = &mut t.chans[1];
            (c.pxnv[0], c.pxpv[0]) = (ok.clone(), name.clone());
            (c.rxnv[0], c.rxpv[0]) = (ok.clone(), name.clone());
            (c.dxnv[0], c.dxpv[0]) = (ok, name.clone());
            let (scan, i, val) = (1, 0, XXNV_OK);
            type Link = (fn(usize, usize, i16) -> Msg, fn(&Scan) -> PvString);
            let links: [Link; 3] = [
                (
                    |scan, i, val| Msg::Pxnv { scan, i, val },
                    |s| s.pos[0].pxds.clone(),
                ),
                (
                    |scan, i, val| Msg::Rxnv { scan, i, val },
                    |s| s.pos[0].rxds.clone(),
                ),
                (
                    |scan, i, val| Msg::Dxnv { scan, i, val },
                    |s| s.det[0].dxds.clone(),
                ),
            ];
            for (link, held) in links {
                let relink = |t: &mut Task, pv: &str| {
                    t.ca.put(name.as_ref(), EpicsValue::String(pv.into()));
                    t.dispatch(link(scan, i, val));
                };
                t.ca.put(desc.as_ref(), EpicsValue::String("other".into()));
                relink(t, "PV");
                assert_eq!(held(&t.scans[1]), "new");
                let of_before = queue.blocking_recv().unwrap();
                assert!(matches!(&of_before, Msg::Desc { val, .. } if *val == "new"));
                relink(t, "X");
                t.dispatch(of_before);
                assert_eq!(held(&t.scans[1]), "other");
                t.ca.put(desc.as_ref(), EpicsValue::String("later".into()));
                while held(&t.scans[1]) != "later" {
                    let msg = queue.blocking_recv().unwrap();
                    t.dispatch(msg);
                }
                t.dispatch(link(scan, i, 1));
                assert_eq!(held(&t.scans[1]), "");
                while queue.try_recv().is_ok() {}
            }
        })
        .await;
    }

    /// A run with another point, or another value in one, is not the one saved.
    #[epics_base_rs::epics_test]
    async fn arrays_are_what_was_saved_in_every_point() {
        on_task_thread(|t| {
            let dir = tempfile::tempdir().unwrap();
            t.directory(dir.path());
            let [points, pos, det] = ["X", "P", "A"].map(|name| t.ca.search(name).unwrap());
            t.chans[1].bcpt = Some(points.clone());
            t.chans[1].pxra[0] = Some(pos.clone());
            t.chans[1].dxda[0] = Some(det.clone());
            t.scans[1].pos[0].pxnv = XXNV_OK;
            t.scans[1].pos[0].pxra = vec![0.0; 2];
            let holds = |t: &Task, n: f64, p: f64, d: f32| {
                t.ca.put(Some(&points), EpicsValue::Double(n));
                t.ca.put(Some(&pos), EpicsValue::DoubleArray(vec![p, 0.0].into()));
                t.ca.put(Some(&det), EpicsValue::FloatArray(vec![d, 0.0].into()));
            };
            // with more points than it started with, NPTS was raised in the run
            for (npts, saved) in [(1, 1.0), (1, 2.0), (2, 2.0)] {
                t.scans[1].next_npts = npts;
                holds(t, saved, 1.0, 2.0);
                t.data(1, 0);
                t.data(1, 1);
                for ((n, p, d), same) in [
                    ((saved, 1.0, 2.0), true),
                    ((3.0 - saved, 1.0, 2.0), false),
                    ((saved, 1.5, 2.0), false),
                    ((saved, 1.0, 2.5), false),
                ] {
                    holds(t, n, p, d);
                    let holds = t.holds_what_was_saved(1);
                    assert_eq!(holds, Some(same), "{npts} {saved}: {n} {p} {d}");
                }
            }
        })
        .await;
    }

    /// The record packs no later scan's data before AWAIT is 0 again, which
    /// is asked for at each end, saved or not.
    #[epics_base_rs::epics_test]
    async fn each_end_is_answered_once() {
        on_task_thread(|t| {
            let dir = tempfile::tempdir().unwrap();
            let (here, gone) = (dir.path().to_path_buf(), dir.path().join("gone"));
            let x = t.ca.search("X");
            t.ca.pend(&[x.as_ref()], 5.0);
            let puts = Arc::new(Mutex::new(Vec::new()));
            t.chans[1].hand_shake = Some(Arc::new(Lined {
                chan: x.clone().unwrap(),
                line: Arc::new(Mutex::new(Line::Up)),
                breaks: Default::default(),
                unsettled: Default::default(),
                puts: puts.clone(),
            }));
            let mut check = |case, directory, data, vals: &[i16]| {
                t.directory(directory);
                t.scans[1].data = data;
                t.ca.put(x.as_ref(), EpicsValue::Short(HANDSHAKE_BUSY));
                for &val in vals {
                    t.data(1, val);
                }
                let v = t.ca.get(x.as_ref().unwrap(), DBR_LONG, 1, 5.0).unwrap();
                assert_eq!(v.value.to_f64(), Some(f64::from(HANDSHAKE_DONE)), "{case}");
                // A second answer would be one to the next run's end.
                let mut puts = std::mem::take(&mut *puts.lock());
                puts.retain(|v| *v == EpicsValue::Short(HANDSHAKE_DONE));
                assert_eq!(puts.len(), 1, "{case}");
            };
            check("saved", &here, 1, &[0, 1]);
            check("not saved", &gone, 1, &[0, 1]);
            check("said twice", &here, 1, &[1]);
            check("over before the first event", &here, -1, &[1]);
        })
        .await;
    }

    /// A start that is next in the queue has the descriptions in its header,
    /// as it has the units.
    #[epics_base_rs::epics_test]
    async fn a_description_is_read_with_the_units() {
        on_task_thread(|t| {
            for (field, val) in [("X.EGU", "X"), ("X.DESC", "the x")] {
                let ch = t.ca.search(field);
                t.ca.pend(&[ch.as_ref()], 5.0);
                t.ca.put(ch.as_ref(), EpicsValue::String(val.into()));
            }
            // the PV's name is what .EGU holds
            let name = t.ca.search("X.EGU");
            t.ca.pend(&[name.as_ref()], 5.0);
            t.chans[1].pxpv[0] = name.clone();
            t.chans[1].rxpv[0] = name.clone();
            t.chans[1].dxpv[0] = name;
            let (scan, i, val) = (1, 0, XXNV_OK);
            t.dispatch(Msg::Pxnv { scan, i, val });
            t.dispatch(Msg::Rxnv { scan, i, val });
            t.dispatch(Msg::Dxnv { scan, i, val });
            let (p, d) = (&t.scans[1].pos[0], &t.scans[1].det[0]);
            assert_eq!([&p.pxpv, &p.pxds, &p.pxeu], ["X", "the x", "X"]);
            assert_eq!([&p.rxpv, &p.rxds, &p.rxeu], ["X", "the x", "X"]);
            assert_eq!([&d.dxpv, &d.dxds, &d.dxeu], ["X", "the x", "X"]);
        })
        .await;
    }

    /// Latin-1, as a C IOC's screens and files have it, is not UTF-8.
    #[epics_base_rs::epics_test]
    async fn text_is_saved_byte_for_byte() {
        on_task_thread(|t| {
            let chan = |t: &Task, name: &str| {
                let ch = t.ca.search(name);
                t.ca.pend(&[ch.as_ref()], 5.0);
                ch
            };
            let put = |t: &Task, ch: &Option<Chan>, text: &[u8]| {
                t.ca.put(ch.as_ref(), EpicsValue::String(PvString::from_bytes(text)));
            };
            let name = chan(t, "N");
            put(t, &name, b"X");
            put(t, &chan(t, "X.DESC"), b"moved 5 \xb5m");
            put(t, &chan(t, "X.EGU"), b"\xb5m");
            t.chans[1].pxpv[0] = name.clone();
            t.filename_ch = name.clone();
            let (scan, i, val) = (1, 0, XXNV_OK);
            t.dispatch(Msg::Pxnv { scan, i, val });

            let dir = tempfile::tempdir().unwrap();
            t.directory(dir.path());
            // as the monitor of [basename] gives it, "p_" for a file system
            // that takes UTF-8 names only
            let base = if cfg!(target_os = "linux") {
                b"\xb5_"
            } else {
                b"p_"
            };
            let text = EpicsValue::CharArray([base.as_slice(), b"\0"].concat().into());
            let text = bounded(value_string(&text), COMPONENT_STRING_SIZE);
            t.dispatch(Msg::FileBasename(text));
            t.run(1, 7, 1.0);

            let fname = [base.as_slice(), b"0007.mda"].concat();
            let file = std::fs::read_dir(dir.path()).unwrap().next().unwrap();
            let file = file.unwrap();
            assert_eq!(file.file_name().as_encoded_bytes(), fname);
            let v = t.ca.get(name.as_ref().unwrap(), DBR_STRING, 1, 5.0);
            assert_eq!(v.unwrap().value, EpicsValue::String(fname.into()));
            let mda = std::fs::read(file.path()).unwrap();
            for text in [b"moved 5 \xb5m".as_slice(), b"\0\0\0\x02\xb5m"] {
                let found = mda.windows(text.len()).any(|w| w == text);
                assert!(found, "{}", text.escape_ascii());
            }
        })
        .await;
    }
}
