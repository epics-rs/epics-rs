use epics_base_rs::server::record::{RecordFields, record_impl};
use std::any::Any;
use std::time::Instant;

use super::dbd_generated;
use epics_base_rs::error::CaResult;
use epics_base_rs::server::device_support::{Dpvt, SoftDtyp};
use epics_base_rs::server::recgbl::{self, EventMask, alarm_status};
use epics_base_rs::server::record::{
    AlarmSeverity, CommonFields, CycleHooks, CycleMarks, CyclePostMask, FieldDesc,
    FieldMetadataOverride, InputFetchPolicy, InputLinkRequest, LinkRead, LinkReadAs, LinkType,
    OutTarget, ProcessAction, ProcessActions, ProcessContext, ProcessOutcome, Record,
    parse_link_v2, parse_output_link_v2,
};
use epics_base_rs::types::{EpicsValue, PvString};

/// Feedback mode for the epid record.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(i16)]
pub enum FeedbackMode {
    #[default]
    Pid = 0,
    MaxMin = 1,
}

impl From<i16> for FeedbackMode {
    fn from(v: i16) -> Self {
        match v {
            1 => FeedbackMode::MaxMin,
            _ => FeedbackMode::Pid,
        }
    }
}

/// Feedback on/off state.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(i16)]
pub enum FeedbackState {
    #[default]
    Off = 0,
    On = 1,
}

impl From<i16> for FeedbackState {
    fn from(v: i16) -> Self {
        match v {
            1 => FeedbackState::On,
            _ => FeedbackState::Off,
        }
    }
}

/// Extended PID feedback control record.
///
/// Ported from EPICS std module `epidRecord.c`.
/// Supports PID and Max/Min feedback modes with anti-windup,
/// bumpless turn-on, output deadband, and hysteresis-based alarms.
#[derive(RecordFields)]
#[record(
    type = "epid",
    crate_path = "epics_base_rs",
    slots = "crate::records::dbd_generated::slots"
)]
pub struct EpidRecord {
    // --- PID control ---
    /// Setpoint (VAL)
    pub val: f64,
    /// Setpoint mode: 0=supervisory, 1=closed_loop (SMSL)
    pub smsl: i16,
    /// Setpoint input link (STPL) — resolved by framework
    pub stpl: PvString,
    /// Controlled value input link (INP) — resolved by framework
    pub inp: PvString,
    /// Output link (OUTL) — resolved by framework
    pub outl: PvString,
    /// Readback trigger link (TRIG)
    pub trig: PvString,
    /// Trigger value (TVAL)
    pub tval: f64,
    /// Controlled value (CVAL), read-only
    pub cval: f64,
    /// Previous controlled value (CVLP), read-only
    pub cvlp: f64,
    /// Output value (OVAL), read-only
    pub oval: f64,
    /// Previous output value (OVLP), read-only
    pub ovlp: f64,
    /// Proportional gain (KP)
    pub kp: f64,
    /// Integral gain — repeats per second (KI)
    pub ki: f64,
    /// Derivative gain (KD)
    pub kd: f64,
    /// Proportional component (P), read-only
    pub p: f64,
    /// Previous P (PP), read-only
    pub pp: f64,
    /// Integral component (I), writable for bumpless init
    pub i: f64,
    /// Previous I (IP)
    pub ip: f64,
    /// Derivative component (D), read-only
    pub d: f64,
    /// Previous D (DP), read-only
    pub dp: f64,
    /// Error = setpoint - controlled value (ERR), read-only
    pub err: f64,
    /// Previous error (ERRP), read-only
    pub errp: f64,
    /// Delta time in seconds (DT), writable for fast mode
    pub dt: f64,
    /// Previous delta time (DTP)
    pub dtp: f64,
    /// Minimum delta time between calculations (MDT)
    pub mdt: f64,
    /// Feedback mode: PID or MaxMin (FMOD)
    pub fmod: i16,
    /// Feedback on/off (FBON)
    pub fbon: i16,
    /// Previous feedback on/off (FBOP)
    pub fbop: i16,
    /// Output deadband (ODEL)
    pub odel: f64,

    // --- Display ---
    /// Display precision (PREC)
    pub prec: i16,
    /// Engineering units (EGU)
    pub egu: PvString,
    /// High operating range (HOPR)
    pub hopr: f64,
    /// Low operating range (LOPR)
    pub lopr: f64,
    /// High drive limit (DRVH)
    pub drvh: f64,
    /// Low drive limit (DRVL)
    pub drvl: f64,

    // --- Alarm ---
    /// Hihi deviation limit (HIHI)
    pub hihi: f64,
    /// Lolo deviation limit (LOLO)
    pub lolo: f64,
    /// High deviation limit (HIGH)
    pub high: f64,
    /// Low deviation limit (LOW)
    pub low: f64,
    /// Hihi severity (HHSV)
    pub hhsv: i16,
    /// Lolo severity (LLSV)
    pub llsv: i16,
    /// High severity (HSV)
    pub hsv: i16,
    /// Low severity (LSV)
    pub lsv: i16,
    /// Alarm deadband / hysteresis (HYST)
    pub hyst: f64,
    /// Last value alarmed (LALM), read-only
    pub lalm: f64,

    // --- Monitor deadband ---
    /// Archive deadband (ADEL)
    pub adel: f64,
    /// Monitor deadband (MDEL)
    pub mdel: f64,
    /// Last value archived (ALST), read-only
    pub alst: f64,
    /// Last value monitored (MLST), read-only
    pub mlst: f64,

    // --- Internal time tracking ---
    /// Time of the last PID pass (CT); `None` until the first one.
    #[state]
    pub(crate) ct: Option<Instant>,
    /// The first pass since CT that had no measurement.
    #[state]
    held_at: Option<Instant>,
    /// The last CVAL that was a number: what MaxMin compares the next with.
    #[state]
    pub pcval: f64,
    /// Previous time (CTP) — tracked for monitor change detection
    #[allow(dead_code)]
    #[state]
    pub(crate) ctp: Instant,

    // --- Internal flags ---
    /// Set by the framework (via set_device_did_compute) to indicate
    /// device support's read() already performed the PID computation.
    /// process() checks this to avoid running the built-in PID a second time.
    #[state]
    device_did_compute: bool,
    /// Set by `do_pid` when the `INP` link is a CONSTANT link (a literal
    /// value, not a PV reference). C `devEpidSoft.c:110-112`
    /// (`if (pepid->inp.type == CONSTANT) recGblSetSevr(...,SOFT_ALARM,
    /// INVALID_ALARM)`): with a constant INP there is "nothing to
    /// control", so the PID compute is skipped and SOFT/INVALID is
    /// raised. The `before_outputs` hook reads this flag and
    /// applies the severity via `recGblSetSevr`.
    #[state]
    pub inp_constant: bool,
    /// This cycle's `do_pid` status, which `epidRecord.c:214` returns:
    /// the `1` of a sub-MDT pass (`devEpidSoft.c:125`). Taken by `process`.
    #[state]
    pub(crate) pid_status: epics_base_rs::error::DbResult,
    /// The `MONITOR_POSTS` entries whose field moved off its own old copy this
    /// cycle, taken by `take_cycle_posted_fields`.
    #[state]
    monitor_marks: u128,
    /// The `dbCommon.udf` byte, pushed by the framework via
    /// [`Record::set_process_context`] immediately before `process()`.
    /// C `epidRecord.c:195` skips `do_pid` only while `udf == TRUE`. The
    /// matching `UDF_ALARM` (C `epidRecord.c:199`,
    /// `recGblSetSevr(pepid,UDF_ALARM,pepid->udfs)`) is raised by the
    /// framework's centralised `rec_gbl_check_udf` after `process()`.
    #[state]
    udf: u8,
    /// UDFS, pushed with `udf` for the gate's raise (`epidRecord.c:199`).
    #[state]
    udfs: AlarmSeverity,
    /// True iff the device-support compute decided to write the OUTL
    /// output link this cycle. In C the OUTL `dbPutLink` lives INSIDE
    /// `do_pid` and fires only when `pepid->fbon && outl.type != CONSTANT`
    /// (`devEpidSoft.c:220`, `devEpidSoftCallback.c:256`), and only when
    /// `do_pid` reached that line — i.e. NOT on the sub-MDT early return
    /// (`devEpidSoft.c:125`) nor the CONSTANT-INP early return
    /// (`devEpidSoft.c:110-112`). The Fast support (`devEpidFast.c`)
    /// drives the DAC through its own output port and never writes OUTL.
    /// `do_pid` is the single owner: it clears this at entry (so every
    /// early return leaves it false) and sets it to `fbon != 0` only on
    /// the success path. Records whose device support never calls
    /// `do_pid` (Fast) leave it false → no framework OUTL write, matching
    /// C. The CONSTANT/empty-link skip (`outl.type != CONSTANT`) is the
    /// framework's no-op on a constant OUTL `WriteDbLink`.
    #[state]
    outl_write: bool,
    /// This cycle's way through `process()` and `do_pid`, decided by the
    /// input stage and taken by `process()`. `None` on a cycle with no input
    /// stage, where `process()` asks [`EpidRecord::judge_gate`].
    #[state]
    pub(crate) course: Option<Course>,
    /// `do_pid` met a C `recGblSetSevr(pepid,LINK_ALARM,INVALID_ALARM)` site;
    /// `before_outputs` raises it.
    #[state]
    pub(crate) link_failed: bool,
    /// The PID came to a NaN and left the loop as it was; `before_outputs`
    /// raises CALC/INVALID.
    #[state]
    pub(crate) calc_failed: bool,
    /// OUTL's value on the feedback-on edge, C's `i` / `oval` local
    /// (`devEpidSoft.c:155,181`); `None` if this pass read none, or a NaN.
    #[state]
    pub(crate) outl_seed: Option<f64>,
    /// `do_pid`'s `epicsTimeGetCurrent(&ct)` (`devEpidSoft.c:122`), when this
    /// pass took it ahead of the OUTL read: the read and the PID stand on one
    /// answer to `dt < mdt`.
    #[state]
    pub(crate) pid_now: Option<Instant>,
    /// The soft dset the record runs: `devEpidSoftCallback` for `Async` (the
    /// one that drives TRIG), `devEpidSoft` for the rest, `None` for a device
    /// of its own (`devEpidFast`). Taken from the dset bound at init through
    /// [`Record::set_process_context`]; a runtime DTYP put leaves it, as C
    /// leaves `prec->dset`.
    #[state]
    soft: Option<SoftDtyp>,
    /// This cycle reached a C `udf = FALSE` site; the `before_outputs` hook,
    /// sole owner of `common.udf` ([`Record::clears_udf`] is false), applies
    /// it. C clears `udf` only at init for a CONSTANT `STPL`
    /// ([`Record::post_init_finalize_undef`]) and on a closed-loop
    /// `dbGetLink(stpl)` success (`epidRecord.c:191-193`), so any other byte,
    /// 2 included, stands.
    #[state]
    udf_cleared: bool,
    /// How this cycle puts TRIG, decided on its `ResolveOutTarget`: only the
    /// stored link knows a DB name this IOC does not serve is a `CA_LINK`.
    #[state]
    trigger: Trigger,
}

/// The arms of `devEpidSoftCallback.c:112-147`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Trigger {
    /// A CONSTANT or empty TRIG: `dbPutLink` puts nothing.
    None,
    /// `dbPutLink`, whose target has processed when it returns.
    Inline,
    /// `dbCaPutLinkCallback`: the PID runs once the triggered chain is done.
    Callback,
}

/// Where this cycle's `process()` goes, in the order C's `process()` and
/// `devEpidSoftCallback.c::do_pid` decide it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Course {
    /// `udf == TRUE` (`epidRecord.c:195-202`): no `do_pid`, no tail.
    Shut,
    /// `do_pid` runs.
    Run,
    /// `dbCaPutLinkCallback` took the CA TRIG (`devEpidSoftCallback.c:143-145`):
    /// PACT is set and `epidRecord.c:207` returns before the tail. The
    /// trigger in flight is `Dpvt::Triggered`, which a device-link put
    /// replaces as C's clears `pact`.
    Triggered,
    /// The TRIG put failed (`devEpidSoftCallback.c:121-124`, `:136-139`):
    /// `do_pid` returns its status before the INP read; the tail runs.
    TrigFailed(epics_base_rs::error::DbStatus),
    /// The INP read failed (`devEpidSoft.c:113-116`,
    /// `devEpidSoftCallback.c:149-152`): `do_pid` returns 0 before the PID.
    InpFailed,
}

impl Default for EpidRecord {
    fn default() -> Self {
        let now = Instant::now();
        Self {
            val: 0.0,
            smsl: 0,
            stpl: PvString::new(),
            inp: PvString::new(),
            outl: PvString::new(),
            trig: PvString::new(),
            tval: 0.0,
            cval: 0.0,
            cvlp: 0.0,
            oval: 0.0,
            ovlp: 0.0,
            kp: 0.0,
            ki: 0.0,
            kd: 0.0,
            p: 0.0,
            pp: 0.0,
            i: 0.0,
            ip: 0.0,
            d: 0.0,
            dp: 0.0,
            err: 0.0,
            errp: 0.0,
            dt: 0.0,
            dtp: 0.0,
            mdt: 0.0,
            fmod: 0,
            fbon: 0,
            fbop: 0,
            odel: 0.0,
            prec: 0,
            egu: PvString::new(),
            hopr: 0.0,
            lopr: 0.0,
            drvh: 0.0,
            drvl: 0.0,
            hihi: 0.0,
            lolo: 0.0,
            high: 0.0,
            low: 0.0,
            hhsv: 0,
            llsv: 0,
            hsv: 0,
            lsv: 0,
            hyst: 0.0,
            lalm: 0.0,
            adel: 0.0,
            mdel: 0.0,
            alst: 0.0,
            mlst: 0.0,
            ct: None,
            held_at: None,
            pcval: 0.0,
            ctp: now,
            device_did_compute: false,
            inp_constant: false,
            pid_status: Ok(()),
            monitor_marks: 0,
            soft: Some(SoftDtyp::Plain),
            udf: 1,
            udfs: AlarmSeverity::Invalid,
            outl_write: false,
            course: None,
            link_failed: false,
            calc_failed: false,
            outl_seed: None,
            pid_now: None,
            udf_cleared: false,
            trigger: Trigger::None,
        }
    }
}

impl EpidRecord {
    /// Decide the alarm condition using hysteresis-based threshold
    /// comparison on VAL. Ported from epidRecord.c `checkAlarms()`,
    /// which mirrors `aiRecord.c::checkAlarms` — per-level hysteresis
    /// against VAL with `lalm` tracking the last-alarmed threshold.
    ///
    /// Returns `Some((stat, sevr, alev))` where `stat` is the canonical
    /// `epicsAlarmCondition` status code (`HIHI_ALARM`, `HIGH_ALARM`,
    /// `LOLO_ALARM`, `LOW_ALARM`), `sevr` the configured severity, and
    /// `alev` the threshold that fired (the candidate `lalm` value).
    /// Returns `None` when VAL is inside the (hysteresis-adjusted) limits.
    ///
    /// `lalm` (last-alarmed threshold) is committed by the caller, NOT
    /// here, for the alarm case. C `aiRecord.c:403-406` gates the `lalm`
    /// update on `recGblSetSevr` actually raising the severity:
    /// `if (recGblSetSevr(...)) prec->lalm = alev;`. A lower-severity
    /// alarm that loses to an already-higher pending severity must NOT
    /// advance `lalm`, or the hysteresis band would be silently re-based.
    /// The [`Record::check_alarms`] trait hook below performs that gate.
    ///
    /// The no-alarm case writes `lalm = val` here unconditionally,
    /// matching C `aiRecord.c:409` (`prec->lalm = val;` — not gated).
    pub fn check_alarms(&mut self) -> Option<(u16, AlarmSeverity, f64)> {
        let val = self.val;
        let hyst = self.hyst;
        let lalm = self.lalm;

        // HIHI alarm
        if self.hhsv != 0 && (val >= self.hihi || (lalm == self.hihi && val >= self.hihi - hyst)) {
            return Some((
                alarm_status::HIHI_ALARM,
                AlarmSeverity::from_u16(self.hhsv as u16),
                self.hihi,
            ));
        }

        // LOLO alarm
        if self.llsv != 0 && (val <= self.lolo || (lalm == self.lolo && val <= self.lolo + hyst)) {
            return Some((
                alarm_status::LOLO_ALARM,
                AlarmSeverity::from_u16(self.llsv as u16),
                self.lolo,
            ));
        }

        // HIGH alarm
        if self.hsv != 0 && (val >= self.high || (lalm == self.high && val >= self.high - hyst)) {
            return Some((
                alarm_status::HIGH_ALARM,
                AlarmSeverity::from_u16(self.hsv as u16),
                self.high,
            ));
        }

        // LOW alarm
        if self.lsv != 0 && (val <= self.low || (lalm == self.low && val <= self.low + hyst)) {
            return Some((
                alarm_status::LOW_ALARM,
                AlarmSeverity::from_u16(self.lsv as u16),
                self.low,
            ));
        }

        // No alarm — C `aiRecord.c:409` resets LALM to VAL unconditionally.
        self.lalm = val;
        None
    }

    /// True when the record is bound to `devEpidSoftCB`
    /// (`stdSupport.dbd:14`, DTYP `"Async Soft Channel"`) — the only epid
    /// device support that touches the TRIG readback link.
    /// The UDF gate, `epidRecord.c:189-201`, and its one owner: a closed-loop
    /// `dbGetLink(stpl)` success clears UDF (applied by `before_outputs`), and
    /// the cycle runs `do_pid` unless UDF is exactly TRUE.
    fn judge_gate(&mut self, stpl_read: bool) -> bool {
        self.udf_cleared = self.smsl == 1 && stpl_read;
        self.udf_cleared || self.udf != 1
    }

    pub fn is_async_callback_dtyp(&self) -> bool {
        self.soft == Some(SoftDtyp::Async)
    }

    /// `do_pid`'s `dt` at `now`, or `None` for a pass inside MDT
    /// (`devEpidSoft.c:121-125`). The first pass has no interval: C's CT is
    /// then the EPICS epoch, so that pass is never inside MDT and its D is 0.
    ///
    /// After held passes it ends at the first of them, or MDT after CT if that
    /// is later: the time without a measurement is never in it.
    pub(crate) fn dt_at(&self, now: Instant) -> Option<f64> {
        let Some(ct) = self.ct else {
            return Some(0.0);
        };
        let after_ct = |at: Instant| at.duration_since(ct).as_secs_f64();
        if after_ct(now) < self.mdt {
            return None;
        }
        Some(match self.held_at {
            None => after_ct(now),
            Some(at) => after_ct(at).max(self.mdt),
        })
    }

    /// Ends a pass at `now` that had no measurement: the loop stays as it is.
    /// Feedback seen off is noted, so that turning it on again starts from OUTL.
    pub(crate) fn hold(&mut self, now: Instant) {
        self.held_at.get_or_insert(now);
        if self.fbon == 0 {
            self.fbop = 0;
        }
    }

    /// Ends a pass at `now` whose PID ran over `dt`.
    pub(crate) fn computed(&mut self, now: Instant, dt: f64) {
        self.held_at = None;
        self.ct = Some(now);
        self.dt = dt;
    }

    /// Owner setter for `EpidRecord::outl_write`. Only `do_pid` calls
    /// this — it clears the flag at entry and re-enables it per `fbon`
    /// on the success path, mirroring C's OUTL `dbPutLink` gate
    /// (`devEpidSoft.c:220`). Keeping it private to a setter preserves
    /// the single-owner invariant.
    pub fn set_outl_write(&mut self, write: bool) {
        self.outl_write = write;
    }

    /// C `monitor()`'s secondaries (`epidRecord.c:376-408`): each posts when it
    /// differs from its own old copy, never from the value last published, and
    /// the copy then takes it.
    pub fn update_monitors(&mut self) {
        let pairs = [
            (self.oval, &mut self.ovlp),
            (self.p, &mut self.pp),
            (self.i, &mut self.ip),
            (self.d, &mut self.dp),
            (self.dt, &mut self.dtp),
            (self.err, &mut self.errp),
            (self.cval, &mut self.cvlp),
        ];
        for (bit, (field, old)) in pairs.into_iter().enumerate() {
            if *old != field {
                self.monitor_marks |= 1 << bit;
                *old = field;
            }
        }

        if !self.cval.is_nan() {
            self.pcval = self.cval;
        }

        // VAL deadband baselines (MLST/ALST) are NOT advanced here: C
        // `epidRecord.c:346-374` posts VAL and advances them in one place,
        // `monitor()`, and advancing them first suppressed every VAL post.
    }
}

/// C `monitor()`'s secondaries in its post order (`epidRecord.c:376-408`), the
/// bit order of `EpidRecord::update_monitors`. `:376` REASSIGNS `monitor_mask =
/// DBE_LOG|DBE_VALUE`, so unlike VAL they carry no alarm bits. `CT` is
/// `DBF_NOACCESS` (`epidRecord.dbd:226`) and has no CA-visible field.
const MONITOR_POSTS_NAMED: [(&str, CyclePostMask); 7] = [
    ("OVAL", CyclePostMask::ValueLog),
    ("P", CyclePostMask::ValueLog),
    ("I", CyclePostMask::ValueLog),
    ("D", CyclePostMask::ValueLog),
    ("DT", CyclePostMask::ValueLog),
    ("ERR", CyclePostMask::ValueLog),
    ("CVAL", CyclePostMask::ValueLog),
];

static MONITOR_POSTS: [(epics_base_rs::server::record::FieldIx, CyclePostMask); 7] =
    epics_base_rs::server::record::declared_post_table(
        dbd_generated::EPID_FIELDS,
        MONITOR_POSTS_NAMED,
    );

#[record_impl(crate_path = "epics_base_rs")]
impl Record for EpidRecord {
    fn record_type(&self) -> &'static str {
        "epid"
    }

    /// `epidRecord.c:238-261` and `:263-286` are one switch with TWO windows,
    /// not one: `VAL`/`HIHI`/`HIGH`/`LOW`/`LOLO`/`CVAL` answer `hopr`/`lopr`,
    /// and `OVAL`/`P`/`I`/`D` — the controller output and its three gain terms
    /// — answer `drvh`/`drvl` instead, because they live on the actuator's
    /// scale and not the process variable's. The first window is the
    /// record-level cache; the second cannot be, since a record has only one
    /// cache and epid needs two ranges at once.
    fn field_metadata_override(&self, field: &str) -> Option<FieldMetadataOverride> {
        ["OVAL", "P", "I", "D"]
            .iter()
            .any(|f| field.eq_ignore_ascii_case(f))
            .then(|| FieldMetadataOverride {
                disp_limits: Some((self.drvh, self.drvl)),
                ctrl_limits: Some((self.drvh, self.drvl)),
                ..Default::default()
            })
    }

    /// The feedback-on edge (`FBOP==0 && FBON!=0`) reads OUTL to start from:
    /// into `I` for PID (`devEpidSoft.c:155`), into `OVAL` for Max/Min
    /// (`:181`). `do_pid` takes it from `outl_seed`.
    ///
    /// The read processes a `PP` target and inherits its `MS` severity, so it
    /// is asked for only on a pass that comes to C's line: past the UDF gate
    /// (`epidRecord.c:195`), the TRIG and INP returns (`devEpidSoft.c:110-116`)
    /// and `dt < mdt` (`:125`). `devEpidFast.c` has no such line.
    fn pre_process_actions(&mut self) -> ProcessActions {
        self.outl_seed = None;
        self.pid_now = None;
        let edge = self.fbon != 0 && self.fbop == 0 && matches!(self.fmod, 0 | 1);
        if !edge
            || self.soft.is_none()
            || self.course != Some(Course::Run)
            || parse_link_v2(&self.inp).is_constant_type()
            || parse_output_link_v2(&self.outl).is_constant_type()
        {
            return ProcessActions::new();
        }
        let now = Instant::now();
        self.pid_now = Some(now);
        if self.dt_at(now).is_none() {
            return ProcessActions::new();
        }
        ProcessActions::from(vec![ProcessAction::GetLink { link_field: "OUTL" }])
    }

    fn process(&mut self) -> CaResult<ProcessOutcome> {
        // In the C code, process() always calls pdset->do_pid() — a custom
        // device support function unique to the epid record. In Rust, the
        // framework has a generic DeviceSupport trait with read()/write()
        // and no custom function pointers.
        //
        // For non-"Soft Channel" DTYPs (e.g. "Fast Epid"), the framework
        // calls DeviceSupport::read() BEFORE process(). That read() runs
        // the driver-specific PID and sets pid_done = true.
        //
        // For "Soft Channel" or no device support, the framework skips
        // read(), so pid_done stays false and process() runs the built-in
        // PID here.

        // C `epidRecord.c:189-203`: the UDF gate is taken only on the
        // non-callback pass (`if (!pact)`). `device_did_compute` is the
        // Rust equivalent of "device support already ran do_pid" — the
        // callback pass — so the gate applies only when it is false.
        //
        // The gate itself is `judge_gate`'s, judged after the STPL read.

        let course = self.course.take().unwrap_or_else(|| {
            if self.judge_gate(false) {
                Course::Run
            } else {
                Course::Shut
            }
        });
        // CA-TRIG trigger pass: C `epidRecord.c:207`
        // `if (!pact && pepid->pact) return(0)` returns BEFORE
        // `recGblGetTimeStamp` / `checkAlarms` / `monitor` /
        // `recGblFwdLink`, so the trigger pass runs none of the tail; the
        // reprocess pass runs `do_pid` and the tail exactly once.
        //
        // `device_did_compute` is cleared here because the trigger pass
        // performed NO compute — without this reset the reprocess pass
        // could observe a stale `true`.
        if course == Course::Triggered {
            self.device_did_compute = false;
            return Ok(ProcessOutcome::async_pending());
        }
        if course == Course::Shut && !self.device_did_compute {
            // C `epidRecord.c:195-202`: while `udf==TRUE`, skip
            // `do_pid` entirely and `return 0` — *before*
            // `recGblGetTimeStamp`, `checkAlarms`, `monitor` and
            // `recGblFwdLink`, so nothing is stamped, committed,
            // posted, written to OUTL or forward-linked. The UDF raise
            // (:199) stays pending for the next `recGblResetAlarms`.
            return Ok(ProcessOutcome::complete_no_emit_raising(
                alarm_status::UDF_ALARM,
                self.udfs,
            ));
        }

        if !self.device_did_compute {
            self.course = Some(course);
            crate::device_support::epid_soft::EpidSoftDeviceSupport::do_pid(self);
        }
        self.device_did_compute = false; // Reset for next cycle
        let status = std::mem::replace(&mut self.pid_status, Ok(()));

        // Alarm evaluation is NOT done here. The framework invokes the
        // `Record::check_alarms` trait hook (below) after the outputs,
        // which is where the computed severity is applied to SEVR/STAT
        // via `recGblSetSevr`. Calling the inherent `check_alarms` here
        // would advance `lalm` an extra time and double-step the
        // hysteresis state, so it is deliberately omitted.

        // Device support actions are now merged by the framework
        let actions = Vec::new();
        Ok(ProcessOutcome {
            status,
            ..ProcessOutcome::complete_with(actions)
        })
    }

    /// What C has done to UDF and the pending severity by its OUTL put
    /// (`devEpidSoft.c:221`).
    fn before_outputs(&mut self, common: &mut CommonFields) {
        if std::mem::take(&mut self.udf_cleared) {
            common.udf = 0;
        }
        // C `devEpidSoft.c:110-112` / `devEpidSoftCallback.c:112-114`:
        // a CONSTANT `INP` link means "nothing to control" — raise
        // SOFT_ALARM/INVALID_ALARM. `do_pid` set `inp_constant` and
        // skipped the compute.
        if self.inp_constant {
            recgbl::rec_gbl_set_sevr(common, alarm_status::SOFT_ALARM, AlarmSeverity::Invalid);
        }
        if std::mem::take(&mut self.link_failed) {
            recgbl::rec_gbl_set_sevr(common, alarm_status::LINK_ALARM, AlarmSeverity::Invalid);
        }
        if std::mem::take(&mut self.calc_failed) {
            recgbl::rec_gbl_set_sevr(common, alarm_status::CALC_ALARM, AlarmSeverity::Invalid);
        }
    }

    /// `monitor()` reads the record as the OUTL chain left it.
    fn after_outputs(&mut self) -> std::ops::ControlFlow<()> {
        self.update_monitors();
        std::ops::ControlFlow::Continue(())
    }

    /// Per-record alarm hook — C `epidRecord.c::checkAlarms`.
    ///
    /// The framework calls this after the outputs; it computes the
    /// HIHI/HIGH/LOW/LOLO condition (with `lalm` hysteresis) via the
    /// inherent [`EpidRecord::check_alarms`] and applies the result to
    /// the record's pending alarm state with `recGblSetSevr`. That
    /// accumulates into `nsta`/`nsev` (raise-only / maximize-severity),
    /// which the framework later transfers to `STAT`/`SEVR` via
    /// `recGblResetAlarms`. Returning `None` raises nothing, so a value
    /// that stays inside the limits leaves the record un-alarmed and a
    /// held value does not re-fire.
    fn check_alarms(&mut self, common: &mut CommonFields) {
        // C `epidRecord.c:309` `if (pepid->udf == TRUE) return`: the UDF_ALARM
        // itself is raised by `rec_gbl_check_udf` (`udf_alarm_on_exact_one`).
        if common.udf == 1 {
            return;
        }
        if let Some((stat, sevr, alev)) = EpidRecord::check_alarms(self) {
            // C `aiRecord.c:405-406`: `if (recGblSetSevr(...)) prec->lalm = alev;`
            // — the LALM update is gated on `recGblSetSevr` returning TRUE,
            // i.e. on the alarm actually raising the pending severity.
            if recgbl::rec_gbl_set_sevr(common, stat, sevr) {
                self.lalm = alev;
            }
        }
    }

    fn take_cycle_posted_fields(&mut self) -> CycleMarks {
        CycleMarks::of(&MONITOR_POSTS, std::mem::take(&mut self.monitor_marks))
    }

    /// C `monitor()` (`epidRecord.c:340-410`): VAL against MDEL/ADEL with the
    /// alarm mask, then the secondaries `update_monitors` marked.
    fn monitor(&mut self, m: &mut epics_base_rs::server::record::Monitor<'_>) {
        let mut mask = m.alarm_mask();
        recgbl::check_open_coded_deadband(
            &mut self.mlst,
            self.val,
            self.mdel,
            &mut mask,
            EventMask::VALUE,
        );
        recgbl::check_open_coded_deadband(
            &mut self.alst,
            self.val,
            self.adel,
            &mut mask,
            EventMask::LOG,
        );
        m.post_val(mask);
        m.post_marks(self.take_cycle_posted_fields(), mask);
    }

    fn declared_fields(&self) -> &'static [FieldDesc] {
        dbd_generated::EPID_FIELDS
    }

    fn declared_dbaddr_fields(&self) -> Option<&'static [&'static str]> {
        Some(dbd_generated::EPID_DBADDR)
    }

    fn declared_noaccess_fields(&self) -> &'static [&'static str] {
        dbd_generated::EPID_NOACCESS
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn Any> {
        Some(self)
    }

    /// `common.udf` is the `before_outputs` hook's alone: C never re-derives
    /// it from VAL, so a byte of 2 put through a link stands.
    fn clears_udf(&self) -> bool {
        false
    }

    fn soft_read_clears_udf(&self) -> bool {
        false
    }

    fn rederives_udf_on_computed_read(&self) -> bool {
        false
    }

    /// C tests `udf == TRUE` at both `epidRecord.c:195` and `:309`.
    fn udf_alarm_on_exact_one(&self) -> bool {
        true
    }

    fn set_device_did_compute(&mut self, did_compute: bool) {
        self.device_did_compute = did_compute;
    }

    /// C `epidRecord.c:195` reads `pepid->udf` at the top of
    /// `process()`. The framework owns `dbCommon.udf`; this hook
    /// captures it so `process()` can gate `do_pid` on it.
    fn set_process_context(&mut self, ctx: &ProcessContext) {
        self.udf = ctx.udf;
        self.udfs = ctx.udfs;
        self.soft = ctx.soft;
    }

    /// C `devEpidSoftCallback.c:120-132` — the DB-type TRIG readback
    /// link write.
    ///
    /// `devEpidSoftCallback.c::do_pid`, within ONE process pass, does:
    ///   1. `if (ptriglink->type != CA_LINK)` →
    ///      `dbPutLink(ptriglink, DBR_DOUBLE, &pepid->tval, 1)`
    ///      (`devEpidSoftCallback.c:121-127`) — a synchronous write that
    ///      processes the triggered source chain;
    ///   2. `dbGetLink(&pepid->inp, DBR_DOUBLE, &pepid->cval, ...)`
    ///      (`devEpidSoftCallback.c:149`) — read CVAL from INP;
    ///   3. run the PID.
    ///
    /// So for a DB-type TRIG link the trigger write must land BEFORE
    /// this cycle's `INP -> CVAL` fetch. The framework resolves input
    /// links before `pre_process_actions`, so the TRIG write is emitted
    /// here, from `pre_input_link_actions`, which the framework runs
    /// strictly before the input-link fetch.
    ///
    /// Only the `devEpidSoftCallback` DSET drives the TRIG link —
    /// `devEpidSoft` (`devEpidSoft.c`) and `devEpidFast`
    /// (`devEpidFast.c`) contain no reference to `trig` at all. That
    /// DSET is selected by `stdSupport.dbd:14`
    /// `device(epid,CONSTANT,devEpidSoftCB,"Async Soft Channel")`, so
    /// the gate is the dbd DTYP string and nothing else.
    ///
    /// Both TRIG link types are fired from `gate_after_pre_input_reads`,
    /// behind the UDF gate, the single site that writes TRIG. C branches on the link type inside one
    /// `if (!pepid->pact)` block (`devEpidSoftCallback.c:116-147`): a
    /// DB link is written synchronously and falls through to the PID in
    /// the same pass; a CA link cannot be waited on, so C fires
    /// `dbCaPutLinkCallback`, sets `pact` and returns, and the PID runs
    /// on the callback pass. That `pact` is `Dpvt::Triggered` here, set by
    /// [`Record::set_out_link_write_status`] once the put is taken, and its
    /// arm below is C's `!pepid->pact` guard: on the callback pass the
    /// trigger block is skipped entirely. A device-link put replaces the
    /// `dpvt` (`dbAccess.c:1192-1194`), so the callback a put lands before
    /// fires the trigger again, as C's does.
    fn pre_input_link_actions(
        &mut self,
        _dol_is_constant: bool,
        dpvt: &mut Dpvt,
    ) -> ProcessActions {
        self.course = None;
        // C `epidRecord.c:187` `if (!pact)`: the CA-TRIG callback pass
        // (`devEpidSoftCallback.c:116`) takes no setpoint, no gate and no
        // second trigger.
        if self.is_async_callback_dtyp() && matches!(dpvt, Dpvt::Triggered) {
            *dpvt = Dpvt::Null;
            self.course = Some(Course::Run);
            return ProcessActions::new();
        }
        let mut actions = Vec::new();
        // C `epidRecord.c:190`, ahead of the gate it decides.
        if self.smsl == 1 {
            actions.push(ProcessAction::ReadDbLink {
                link_field: "STPL",
                target_field: "VAL",
            });
        }
        if self.is_async_callback_dtyp() {
            actions.push(ProcessAction::ResolveOutTarget { link_field: "TRIG" });
        }
        actions.into()
    }

    fn cycle_hooks(&self) -> CycleHooks {
        CycleHooks::ALL
            .union(CycleHooks::PRE_INPUT_GATE)
            .union(CycleHooks::OUTPUTS_FIRST)
    }

    fn gate_after_pre_input_reads(
        &mut self,
        resolved: &[&'static str],
        _dpvt: &mut Dpvt,
    ) -> Option<ProcessActions> {
        if self.course.is_some() {
            return Some(ProcessActions::new());
        }
        if !self.judge_gate(resolved.contains(&"STPL")) {
            self.course = Some(Course::Shut);
            return None;
        }
        self.course = Some(Course::Run);
        // A CONSTANT INP returns before the TRIG block
        // (`devEpidSoftCallback.c:112-114`), and `do_pid` raises SOFT/INVALID.
        // C returns only when that raise took, so a cycle already INVALID (a
        // failed closed-loop STPL read) puts TRIG and runs the PID on a stale
        // CVAL; that C defect is not copied.
        //
        if !self.is_async_callback_dtyp() || parse_link_v2(&self.inp).is_constant_type() {
            return Some(ProcessActions::new());
        }
        let link_field = "TRIG";
        let value = EpicsValue::Double(self.tval);
        Some(match self.trigger {
            Trigger::None => ProcessActions::new(),
            Trigger::Inline => vec![ProcessAction::WriteDbLink { link_field, value }].into(),
            Trigger::Callback => {
                vec![ProcessAction::WriteDbLinkNotify { link_field, value }].into()
            }
        })
    }

    fn set_out_link_write_status(
        &mut self,
        link_field: &'static str,
        _value: &EpicsValue,
        status: epics_base_rs::error::DbResult,
        dpvt: &mut Dpvt,
    ) -> ProcessActions {
        if link_field != "TRIG" {
            return ProcessActions::new();
        }
        match (status, self.trigger) {
            (Err(status), trigger) => {
                self.course = Some(Course::TrigFailed(status));
                if trigger == Trigger::Callback {
                    return vec![ProcessAction::CancelReprocess].into();
                }
            }
            // `pepid->pact = TRUE`: the callback reprocesses the record.
            (Ok(()), Trigger::Callback) => {
                *dpvt = Dpvt::Triggered;
                self.course = Some(Course::Triggered);
            }
            (Ok(()), _) => {}
        }
        ProcessActions::new()
    }

    fn set_resolved_out_target(&mut self, link_field: &str, target: OutTarget) {
        if link_field == "TRIG" {
            // A PV Access TRIG is C's `JSON_LINK`, put without a wait
            // (`devEpidSoftCallback.c:117-125`); its target is as remote as a
            // CA one, so it is waited on here.
            self.trigger = match target.link_type {
                LinkType::Constant => Trigger::None,
                LinkType::Ca => Trigger::Callback,
                _ if parse_output_link_v2(&self.trig).external().is_some() => Trigger::Callback,
                _ => Trigger::Inline,
            };
        }
    }

    /// C `epidRecord.c:160-164` `init_record`: when `STPL` is a
    /// CONSTANT link holding a valid constant, `recGblInitConstantLink`
    /// seeds `VAL` from the constant and `udf` is cleared. The
    /// framework owns `dbCommon.udf`; this hook is its controlled
    /// access point. Runs once after `init_record`.
    ///
    /// For `SMSL == closed_loop` the framework also fetches `STPL` into
    /// `VAL` via `multi_input_links` every cycle; the constant seed
    /// here matters for the supervisory (`SMSL=0`) case and for the
    /// first cycle before any process.
    fn post_init_finalize_undef(&mut self, udf: &mut u8) -> CaResult<()> {
        // `epidRecord.c:161` tests `type == CONSTANT` at pass 1, after
        // `dbInitLink`, which leaves CONSTANT as it found it.
        let parsed = parse_link_v2(&self.stpl);
        if parsed.is_constant_type() {
            if let Some(EpicsValue::Double(v)) = parsed.constant_value() {
                self.val = v;
                *udf = 0;
            }
        }
        Ok(())
    }

    /// The OUTL readback `pre_process_actions` asked for.
    fn link_read_result(&mut self, link_field: &'static str, read: LinkRead) -> ProcessActions {
        if let ("OUTL", LinkRead::Value(v)) = (link_field, read) {
            self.outl_seed = v.to_f64().filter(|v| !v.is_nan());
        }
        ProcessActions::new()
    }

    /// STPL (`epidRecord.c:190`), INP and OUTL (`devEpidSoft.c:113,155,181`)
    /// are all read at `DBR_DOUBLE`.
    fn input_link_request(&self, _link_field: &str) -> InputLinkRequest {
        InputLinkRequest::As(LinkReadAs::Double)
    }

    /// C `epidRecord.c:158-164`:
    ///
    /// ```c
    /// if (pepid->stpl.type == CONSTANT) {
    ///     if (recGblInitConstantLink(&pepid->stpl, DBF_DOUBLE, &pepid->val))
    ///         pepid->udf = FALSE;
    /// }
    /// ```
    ///
    /// The setpoint of a constant-STPL epid is loaded ONCE, here — at process
    /// `dbGetLink(&prec->stpl, ...)` delivers nothing (it returns success, so
    /// the closed-loop UDF clear at `:191` still fires), which is why an
    /// operator `caput REC.VAL` on a constant-STPL epid holds.
    fn constant_init_links(&self) -> Vec<epics_base_rs::server::record::ConstantInitLink> {
        vec![
            epics_base_rs::server::record::ConstantInitLink::dol_to_val("STPL", "VAL")
                .type_constant(),
        ]
    }

    /// INP is the controlled value, read by `do_pid` alone: both soft dsets'
    /// `init_record` load nothing from it.
    fn input_read_by_device_support(&self) -> bool {
        false
    }

    /// C reads INP inside `do_pid` (`devEpidSoft.c:113`,
    /// `devEpidSoftCallback.c:149`), behind the `udf == TRUE` return
    /// (`epidRecord.c:195`) and the TRIG block's returns (`:121-145`): only a
    /// cycle on its way to the PID reads it.
    fn narrows_input_links(&self) -> bool {
        true
    }

    fn select_input_links(
        &self,
        _selector: Option<u16>,
    ) -> Option<&'static [(&'static str, &'static str)]> {
        matches!(self.course, Some(c) if c != Course::Run).then_some(&[])
    }

    fn input_fetch_policy(&self) -> InputFetchPolicy {
        InputFetchPolicy::AbortOnFirstFailure
    }

    fn set_fetch_gate_failed(&mut self, failed: bool) {
        if failed && self.course == Some(Course::Run) {
            self.course = Some(Course::InpFailed);
        }
    }

    fn multi_input_links(&self) -> &'static [(&'static str, &'static str)] {
        // STPL is read ahead of the gate, in `pre_input_link_actions`.
        &[("INP", "CVAL")]
    }

    fn declares_multi_output_links(&self) -> bool {
        true
    }

    fn picks_multi_output_buffer(&self) -> bool {
        false
    }

    fn multi_output_links(&self) -> &[(&'static str, &'static str)] {
        // C `epidRecord.c:195-202`: on a UDF-gated cycle `process()`
        // returns before `do_pid` writes the output — suppress the
        // OUTL->OVAL write so a stale OVAL is not pushed downstream.
        //
        // C `devEpidSoft.c:220` / `devEpidSoftCallback.c:256`: the OUTL
        // `dbPutLink` fires only when `fbon && outl.type != CONSTANT`,
        // and only when `do_pid` reached that line (not the sub-MDT or
        // CONSTANT-INP early returns); the Fast support never writes
        // OUTL. `do_pid` owns `outl_write` and encodes exactly that
        // condition, so the framework OUTL write is gated on it.
        if !self.outl_write {
            return &[];
        }
        // OUTL -> OVAL (output link)
        static LINKS: &[(&str, &str)] = &[("OUTL", "OVAL")];
        LINKS
    }
}

#[cfg(test)]
mod menu_choice_tests {
    use super::EpidRecord;
    use epics_base_rs::server::record::{FieldDeclaration, Record, RecordInstance};
    use epics_base_rs::types::EpicsValue;

    /// The choices a client sees are the DECLARATION's — `epidRecord.dbd`'s
    /// `menu()` on each field — and the index↔string mapping is wire-visible.
    /// This used to assert them through `Record::menu_field_choices`, a hand
    /// written table that declared the same menus a second time; `SMSL` needed
    /// a per-record mapping there only because the shared-menu registry keys
    /// `menuOmsl` by the field name `OMSL`. The declaration has no such
    /// problem: the `.dbd` says `field(SMSL,DBF_MENU) { menu(menuOmsl) }`, so
    /// the FieldDesc points straight at base's `MENU_OMSL`.
    #[test]
    fn epid_menu_choices_come_from_the_declaration() {
        let rec = EpidRecord::default();
        let menu = |name: &str| {
            rec.field_list()
                .iter()
                .find(|f| f.name == name)
                .unwrap_or_else(|| panic!("{name} is declared"))
                .menu
        };
        assert_eq!(menu("FMOD"), Some(&["PID", "Max/Min"][..]));
        let fbstate = &["Off", "On"][..];
        assert_eq!(menu("FBON"), Some(fbstate));
        assert_eq!(menu("FBOP"), Some(fbstate));
        assert_eq!(menu("SMSL"), Some(&["supervisory", "closed_loop"][..]));
        assert_eq!(menu("VAL"), None);
    }

    // End-to-end: SMSL is served as Short; the base snapshot path promotes
    // it to DBR_ENUM and attaches the menuOmsl labels.
    #[test]
    fn epid_smsl_snapshot_is_enum_with_labels() {
        let mut rec = EpidRecord::default();
        rec.put_field("SMSL", EpicsValue::Short(1)).unwrap(); // closed_loop
        let inst = RecordInstance::new("PID:SMSL", rec);

        let snap = inst.snapshot_for_field("SMSL").unwrap();
        assert_eq!(snap.value, EpicsValue::Enum(1));
        assert_eq!(
            snap.enums.as_ref().unwrap().strings,
            vec!["supervisory", "closed_loop"]
        );
    }
}
