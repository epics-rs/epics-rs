//! The `scanparm` record — port of `scanparmRecord.c`.
//!
//! A scanparm holds one positioner's scan parameters and, on LOAD or GO,
//! writes them through its output links into an sscan record (`OSP` to
//! `P1SP`, `OSC` to `EXSC`, ...). IACT reads the sscan's BUSY so a running
//! scan is never re-loaded; IMP reads its MPTS to clamp NP.

use epics_base_rs::server::record::{RecordFields, record_impl};
use std::sync::atomic::{AtomicI32, Ordering};

use super::dbd_generated;
use epics_base_rs::error::{CaError, CaResult, DbResult};
use epics_base_rs::server::database::AsyncDbHandle;
use epics_base_rs::server::device_support::Dpvt;
use epics_base_rs::server::record::{
    ConstantInitLink, CycleHooks, CycleMarks, CyclePostMask, CycleValue, FieldDesc, FieldIx,
    FieldMetadataOverride, InputLinkRequest, LinkRead, LinkReadAs, PostStage, ProcessAction,
    ProcessActions, ProcessOutcome, ProcessStatusRule, Record, ReturnPact, StampPoint,
};
use epics_base_rs::types::{DbFieldType, EpicsValue, PvString, RecordName};

/// iocsh `scanparmRecordDebug`: non-zero prints `process()`'s three traces.
pub static SCANPARM_RECORD_DEBUG: AtomicI32 = AtomicI32::new(0);

/// The iocsh variable `sscanSupport.dbd` declares for the record.
pub(crate) fn iocsh_vars() -> Vec<epics_base_rs::server::iocsh::vars::VarDef> {
    use epics_base_rs::server::iocsh::vars::{VarAccess, VarDef};
    vec![VarDef {
        name: "scanparmRecordDebug",
        access: VarAccess::Int {
            get: || i64::from(SCANPARM_RECORD_DEBUG.load(Ordering::Relaxed)),
            set: |v| SCANPARM_RECORD_DEBUG.store(v as i32, Ordering::Relaxed),
        },
    }]
}

fn debug() -> bool {
    SCANPARM_RECORD_DEBUG.load(Ordering::Relaxed) != 0
}

/// C `#define VERSION 3.0`, stored into VERS by `init_record` pass 0
/// (`scanparmRecord.c:117-120`).
const VERSION: f32 = 3.0;

/// The NP posts `process()` makes ahead of its link writes
/// (`scanparmRecord.c:145-152`).
static PROCESS_POSTS: [(FieldIx, CyclePostMask); 1] =
    epics_base_rs::server::record::declared_post_table(
        dbd_generated::SCANPARM_FIELDS,
        [("NP", CyclePostMask::Value)],
    );

/// `monitor()`'s one post: STEP with `recGblResetAlarms`' mask | DBE_VALUE,
/// only when it moved (`scanparmRecord.c:274-283`).
static MONITOR_POSTS: [(FieldIx, CyclePostMask); 1] =
    epics_base_rs::server::record::declared_post_table(
        dbd_generated::SCANPARM_FIELDS,
        [("STEP", CyclePostMask::MonitorValue)],
    );

/// The parameter writes LOAD and GO make, in C order
/// (`scanparmRecord.c:157-200`): `(link field, value field)`.
const LOAD_LINKS: [(&str, &str); 11] = [
    ("OPRE", "PRE"),
    ("OPPV", "PPV"),
    ("ORPV", "RPV"),
    ("OTPV", "TPV"),
    ("ODPV", "DPV"),
    ("OSM", "SM"),
    ("OSP", "SP"),
    ("OEP", "EP"),
    ("ONP", "NP"),
    ("OAR", "AR"),
    ("OAFT", "AFT"),
];

/// The writes only GO makes, after [`LOAD_LINKS`] (`scanparmRecord.c:208-214`).
const GO_LINKS: [(&str, &str); 2] = [("OAQT", "AQT"), ("OSC", "SC")];

/// The `dbPutLink` in flight. C reads each put's field, and GO and LOAD, after
/// the chains of the puts ahead of it, so each put is made once the one before
/// has reported.
#[derive(Clone, Copy, Default)]
enum InFlight {
    #[default]
    None,
    /// Entry `at` of [`LOAD_LINKS`], or of [`GO_LINKS`] with `go`; `last` when
    /// a failure of it returns from `process()`.
    Group {
        go: bool,
        at: usize,
        last: bool,
    },
    Ogo,
    Oload,
}

#[derive(Default, RecordFields)]
#[record(
    type = "scanparm",
    crate_path = "epics_base_rs",
    slots = "crate::records::dbd_generated::slots"
)]
pub struct ScanparmRecord {
    pub vers: f32,
    pub val: f64,
    pub prec: i16,
    pub pre: i16,
    pub opre: PvString,
    pub sm: u16,
    pub osm: PvString,
    pub ar: u16,
    pub oar: PvString,
    pub aft: u16,
    pub oaft: PvString,
    pub ppv: PvString,
    pub rpv: PvString,
    pub dpv: PvString,
    pub tpv: PvString,
    pub oppv: PvString,
    pub orpv: PvString,
    pub odpv: PvString,
    pub otpv: PvString,
    pub sp: f64,
    pub osp: PvString,
    pub ep: f64,
    pub oep: PvString,
    pub np: i32,
    pub onp: PvString,
    pub sc: i16,
    pub osc: PvString,
    pub aqt: f64,
    pub oaqt: PvString,
    pub mp: i32,
    pub imp: PvString,
    pub act: i16,
    pub iact: PvString,
    pub load: i16,
    pub oload: PvString,
    pub go: i16,
    pub ogo: PvString,
    pub step: f64,
    pub lstp: f64,

    /// Both of `process()`'s `dbGetLink`s succeeded this cycle; C returns
    /// their status ahead of everything else when either fails (`:136-142`).
    #[state]
    reads_ok: bool,
    /// `prec->name`, for the debug traces.
    #[state]
    name: String,
    #[state]
    in_flight: InFlight,
    #[state]
    process_posts: u128,
    #[state]
    monitor_posts: u128,
}

impl ScanparmRecord {
    fn link_text(&self, link: &str) -> &PvString {
        match link {
            "OPRE" => &self.opre,
            "OSM" => &self.osm,
            "OAR" => &self.oar,
            "OAFT" => &self.oaft,
            "OPPV" => &self.oppv,
            "ORPV" => &self.orpv,
            "ODPV" => &self.odpv,
            "OTPV" => &self.otpv,
            "OSP" => &self.osp,
            "OEP" => &self.oep,
            "ONP" => &self.onp,
            "OSC" => &self.osc,
            "OAQT" => &self.oaqt,
            "OLOAD" => &self.oload,
            "OGO" => &self.ogo,
            "IMP" => &self.imp,
            "IACT" => &self.iact,
            _ => unreachable!("{link} is not a scanparm link"),
        }
    }

    /// C's `plink->value.pv_link.pvname && pvname[0]`: only a link that names
    /// something is put through.
    fn names_a_target(&self, link: &str) -> bool {
        !self.link_text(link).as_ref().is_empty()
    }

    /// `process()`'s put group from entry `from` on, then what follows it.
    /// `if (status) return(status);` (`scanparmRecord.c:206`, `:219`) reads the
    /// last put the group made, so only that one returns, and it returns ahead
    /// of `pact = TRUE`.
    fn group_from(&mut self, go: bool, from: usize) -> Vec<ProcessAction> {
        let links: &[_] = if go { &GO_LINKS } else { &LOAD_LINKS };
        let mut due = (from..links.len()).filter(|&at| self.names_a_target(links[at].0));
        let Some(at) = due.next() else {
            return if go { self.start() } else { self.go_group() };
        };
        let last = due.next().is_none();
        let (link_field, field) = links[at];
        let value = self.get_field(field).expect("a declared scanparm field");
        self.in_flight = InFlight::Group { go, at, last };
        vec![if last {
            ProcessAction::WriteDbLinkOrReturn {
                link_field,
                value,
                pact: ReturnPact::Clear,
            }
        } else {
            ProcessAction::WriteDbLink { link_field, value }
        }]
    }

    /// The writes only GO makes, past a LOAD group that did not return (:208-220).
    fn go_group(&mut self) -> Vec<ProcessAction> {
        if self.go == 0 {
            return self.start();
        }
        let puts = self.group_from(true, 0);
        if !debug() {
            return puts;
        }
        let mut actions = vec![ProcessAction::Trace {
            prefix: "scanparm(",
            suffix: "):process:starting scan",
        }];
        actions.extend(puts);
        actions
    }

    /// `if (psr->go)`: OGO's put and the clear after it (:248-254).
    fn start(&mut self) -> Vec<ProcessAction> {
        if self.go == 0 {
            return self.loaded();
        }
        if self.names_a_target("OGO") {
            self.in_flight = InFlight::Ogo;
            return vec![ProcessAction::WriteDbLink {
                link_field: "OGO",
                value: EpicsValue::Short(self.go),
            }];
        }
        self.started()
    }

    /// GO clears right after its own put, posted with a bare DBE_VALUE, so
    /// OLOAD's target reads it already 0 (:252-262).
    fn started(&mut self) -> Vec<ProcessAction> {
        let mut actions = vec![clear("GO")];
        actions.extend(self.loaded());
        actions
    }

    /// `if (psr->load)`: OLOAD's put and the clear after it (:256-262).
    fn loaded(&mut self) -> Vec<ProcessAction> {
        if self.load == 0 {
            return Vec::new();
        }
        if self.names_a_target("OLOAD") {
            self.in_flight = InFlight::Oload;
            return vec![ProcessAction::WriteDbLink {
                link_field: "OLOAD",
                value: EpicsValue::Short(self.load),
            }];
        }
        vec![clear("LOAD")]
    }

    /// `(ep - sp) / (np - 1)`, the step size `init_record` and `process()`
    /// both derive.
    fn step_size(&self) -> f64 {
        (self.ep - self.sp) / f64::from(self.np - 1)
    }
}

/// `field = 0; db_post_events(&field, DBE_VALUE)`, at its place among the puts.
fn clear(field: &'static str) -> ProcessAction {
    ProcessAction::PutInLinkStage {
        field,
        value: CycleValue::Short(0),
        post: PostStage::Output,
    }
}

fn short(name: &str, value: EpicsValue) -> CaResult<i16> {
    match value.convert_to(DbFieldType::Short) {
        EpicsValue::Short(v) => Ok(v),
        _ => Err(CaError::TypeMismatch(name.into())),
    }
}

fn long(name: &str, value: EpicsValue) -> CaResult<i32> {
    match value.convert_to(DbFieldType::Long) {
        EpicsValue::Long(v) => Ok(v),
        _ => Err(CaError::TypeMismatch(name.into())),
    }
}

#[record_impl(crate_path = "epics_base_rs")]
impl Record for ScanparmRecord {
    fn record_type(&self) -> &'static str {
        "scanparm"
    }

    fn init_record(&mut self, pass: u8) -> CaResult<()> {
        if pass == 0 {
            self.vers = VERSION;
            return Ok(());
        }
        // A constant IMP is seeded into MP by `constant_init_links` (:124-126).
        // No monitor can exist yet, so C's NP post here has no reader.
        if self.np < 2 {
            self.np = 2;
        }
        self.lstp = self.step_size();
        Ok(())
    }

    /// C seeds a constant IMP with `recGblInitConstantLink(&imp, DBF_SHORT,
    /// &mp)` under `if (psr->imp.type == CONSTANT)` (`scanparmRecord.c:122-125`),
    /// two bytes into the DBF_LONG MP; the port loads it at MP's own type.
    fn constant_init_links(&self) -> Vec<ConstantInitLink> {
        vec![ConstantInitLink::new("IMP", "MP").type_constant()]
    }

    /// IACT first; IMP is read from [`Self::link_read_result`] only once IACT
    /// read cleanly (`scanparmRecord.c:136-141`).
    fn pre_process_actions(&mut self) -> ProcessActions {
        ProcessActions::from(vec![ProcessAction::GetLink { link_field: "IACT" }])
    }

    /// `dbGetLink(&iact, DBR_SHORT, ..)` and `dbGetLink(&imp, DBR_LONG, ..)`
    /// (`scanparmRecord.c:136`, `:141`).
    fn input_link_request(&self, link_field: &str) -> InputLinkRequest {
        InputLinkRequest::As(match link_field {
            "IMP" => LinkReadAs::Long,
            _ => LinkReadAs::Short,
        })
    }

    fn link_read_result(&mut self, link_field: &'static str, read: LinkRead) -> ProcessActions {
        let ok = !matches!(read, LinkRead::Failed);
        if let LinkRead::Value(v) = read {
            match link_field {
                "IACT" => self.act = short(link_field, v).unwrap_or(self.act),
                _ => self.mp = long(link_field, v).unwrap_or(self.mp),
            }
        }
        // C prints ACT only past its status check and MP ahead of it
        // (`scanparmRecord.c:137-146`).
        if debug() && link_field == "IACT" && ok {
            println!("scanparm({}):process:act={}", self.name, self.act);
        }
        if debug() && link_field == "IMP" {
            println!("scanparm({}):process:mp={}", self.name, self.mp);
        }
        if link_field == "IACT" && ok {
            return ProcessActions::from(vec![ProcessAction::GetLink { link_field: "IMP" }]);
        }
        self.reads_ok = ok && link_field == "IMP";
        ProcessActions::new()
    }

    fn process(&mut self) -> CaResult<ProcessOutcome> {
        // `if (status) return(status);` after either read: no write, no
        // clear, no monitor and no forward link.
        if !std::mem::take(&mut self.reads_ok) {
            return Ok(ProcessOutcome::complete_no_emit());
        }

        if self.np > self.mp {
            self.np = self.mp;
            self.process_posts = 1;
        }
        if self.np < 2 {
            self.np = 2;
            self.process_posts = 1;
        }
        self.step = self.step_size();

        let actions = if self.act == 0 && (self.load != 0 || self.go != 0) {
            self.group_from(false, 0)
        } else {
            self.start()
        };
        Ok(ProcessOutcome::complete_with(actions))
    }

    fn set_link_type(&mut self, link_field: &str, link_type: LinkType) {
        let Some(bit) = output_bit(link_field) else {
            return;
        };
        if link_type == LinkType::Constant {
            self.wired &= !bit;
        } else {
            self.wired |= bit;
        }
    }

    /// Makes what follows the put `InFlight` names; past a failed last put
    /// of a group the framework returns, and nothing follows.
    fn set_out_link_write_status(
        &mut self,
        _link_field: &'static str,
        _value: &EpicsValue,
        status: DbResult,
        _dpvt: &mut Dpvt,
    ) -> ProcessActions {
        match std::mem::take(&mut self.in_flight) {
            InFlight::Group { last: true, .. } if status.is_err() => Vec::new(),
            InFlight::Group { go, at, .. } => self.group_from(go, at + 1),
            InFlight::Ogo => self.started(),
            InFlight::Oload => vec![clear("LOAD")],
            InFlight::None => Vec::new(),
        }
        .into()
    }

    /// `recGblGetTimeStamp` follows the OGO and OLOAD puts (`scanparmRecord.c:263`),
    /// so a cycle that returns at a failed put keeps the previous TIME.
    fn stamp_point(&self) -> StampPoint {
        StampPoint::AfterLinkWrites
    }

    /// `return(status)` (:271) is the last of the OGO and OLOAD puts
    /// (:250-258); a returning group put leaves through its own action.
    fn set_async_context(&mut self, name: RecordName, _db: AsyncDbHandle) {
        self.name = String::from_utf8_lossy(name.as_bytes()).into_owned();
    }

    fn process_status_rule(&self) -> ProcessStatusRule {
        ProcessStatusRule::ZERO.with_status_links(&["OGO", "OLOAD"])
    }

    /// `scanparmRecord.c` names `udf` nowhere: process neither clears it nor
    /// raises UDF_ALARM on it.
    fn clears_udf(&self) -> bool {
        false
    }

    fn raises_udf_alarm(&self) -> bool {
        false
    }

    fn cycle_hooks(&self) -> CycleHooks {
        CycleHooks::CYCLE_POSTED
            .union(CycleHooks::PROCESS_POSTED)
            .union(CycleHooks::MONITOR_RESET)
    }

    /// `monitor()` resets the alarms and posts STEP only when the step moved
    /// (`scanparmRecord.c:280-283`), on a cycle that got that far.
    fn monitor_resets_alarms(&mut self) -> bool {
        let moved = self.step != self.lstp;
        self.monitor_posts = u128::from(moved);
        if moved {
            self.lstp = self.step;
        }
        moved
    }

    fn take_process_posted_fields(&mut self) -> CycleMarks {
        CycleMarks::of(&PROCESS_POSTS, std::mem::take(&mut self.process_posts))
    }

    fn take_cycle_posted_fields(&mut self) -> CycleMarks {
        CycleMarks::of(&MONITOR_POSTS, std::mem::take(&mut self.monitor_posts))
    }

    /// C `monitor()` (`scanparmRecord.c:275-284`) posts STEP alone, and only
    /// when it moved; VAL is never posted.
    fn monitor(&mut self, m: &mut epics_base_rs::server::record::Monitor<'_>) {
        let mask = m.alarm_mask();
        m.post_marks(self.take_cycle_posted_fields(), mask);
    }

    /// `get_precision` answers 2 for VERS and PREC everywhere else
    /// (`scanparmRecord.c:286-297`).
    fn field_metadata_override(&self, field: &str) -> Option<FieldMetadataOverride> {
        field
            .eq_ignore_ascii_case("VERS")
            .then(|| FieldMetadataOverride {
                precision: Some(2),
                ..Default::default()
            })
    }

    fn declared_fields(&self) -> &'static [FieldDesc] {
        dbd_generated::SCANPARM_FIELDS
    }

    fn declared_dbaddr_fields(&self) -> Option<&'static [&'static str]> {
        Some(dbd_generated::SCANPARM_DBADDR)
    }

    fn declared_noaccess_fields(&self) -> &'static [&'static str] {
        dbd_generated::SCANPARM_NOACCESS
    }
}
