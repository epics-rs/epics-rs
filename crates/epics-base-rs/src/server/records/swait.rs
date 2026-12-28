use crate::server::record::{RecordFields, record_impl};
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use std::time::Instant;

use super::calc_compile;
use super::link_status::{SWAIT_NO_PV, SWAIT_PV_NC, SWAIT_PV_OK, SWAIT_PV_STATUS_CHOICES};
use crate::calc::NumericInputs;
use crate::calc::{Rpcl, eval as calc_eval};
use crate::error::{CaError, CaResult};
use crate::runtime::background::{CallbackPriority, QueueBody, QueueCell, QueueTurns};
use crate::runtime::task::request_cell;
use crate::server::database::AsyncDbHandle;
use crate::server::rec_dyn_link::{
    CaType, Deliver, Io, LinkEvent, LinkHost, LinkSpec, NOTIFY_IN_PROGRESS, OUTPUT_START,
    RecDynLink,
};
use crate::server::recgbl::PutReport;
use crate::server::record::ScanType;
use crate::server::record::{
    FieldMetadataOverride, MENU_YES_NO, ProcessAction, ProcessOutcome, Record, RecordProcessResult,
};
use crate::types::PvString;
use crate::types::{EpicsValue, c_cast};

/// The PV-status fields, in C's `NUM_LINKS` order: the twelve inputs
/// (`INAV`..`INLV`), then `DOLV`, then `OUTV`. C keeps the statuses in one
/// contiguous array starting at `pwait->inav` and walks it with the link names
/// starting at `pwait->inan` (swaitRecord.c:334-338, 686-687), so the index of
/// a status field IS the index of its link.
const SWAIT_PV_STATUS_FIELDS: [&str; 14] = [
    "INAV", "INBV", "INCV", "INDV", "INEV", "INFV", "INGV", "INHV", "INIV", "INJV", "INKV", "INLV",
    "DOLV", "OUTV",
];

/// C `DOL_INDEX` and `OUT_INDEX`: the links after the twelve inputs.
const DOL_INDEX: usize = 12;
const OUT_INDEX: usize = 13;

/// The callbacks swait hands `recDynLink` (`swaitRecord.c`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Cb {
    /// `pvSearchCallback`.
    Search,
    /// `notifyCallback`.
    Notify,
    /// `inputChanged`.
    Input,
}

/// What is to be done under the record's lock, in its order: queued without
/// it, applied from a callback worker.
#[derive(Default)]
struct Inbox(Mutex<VecDeque<Queued>>);

enum Queued {
    /// An event of the link of this index, its generation, and whether the
    /// `callbackRequest` its `inputChanged` makes would run when it came.
    Link(usize, u64, LinkEvent, bool),
    /// An ODLY wait that owes a pass ended.
    OwedPass,
}

impl Inbox {
    /// The oldest entry, and whether more are queued behind it.
    fn pop(&self) -> Option<(Queued, bool)> {
        let mut queue = self.0.lock().unwrap();
        let oldest = queue.pop_front()?;
        Some((oldest, !queue.is_empty()))
    }
}

/// The record's [`Inbox`] applied under its hold, as one cell per record: C
/// runs each link callback on the `recDynLink` task (swaitRecord.c:818-926),
/// and a full band here delays the events, never drops them. Each is applied
/// under a hold of its own, as each of C's callbacks takes `dbScanLock`.
struct LinkEvents {
    name: crate::types::RecordName,
    h: AsyncDbHandle,
    inbox: Arc<Inbox>,
}

impl QueueBody for LinkEvents {
    fn queued(&self) -> usize {
        self.inbox.0.lock().unwrap().len()
    }

    fn serve_oldest(&self) -> Option<CallbackPriority> {
        let name = &self.name;
        let next = self.h.with_held(name, |held| {
            let (owes, next) = held.with(|rec, common| {
                let swait = rec.as_any_mut()?.downcast_mut::<SwaitRecord>()?;
                let (oldest, more) = swait.inbox.pop()?;
                let owes = swait.serve(oldest, common.scan);
                Some((owes, more.then(|| swait.band.priority())))
            })?;
            match owes {
                Owes::Nothing => {}
                Owes::Process => {
                    let _ = held.db_process(name);
                    held.with(|rec, _| {
                        let swait = rec.as_any_mut()?.downcast_mut::<SwaitRecord>()?;
                        swait.pass_ended();
                        Some(())
                    });
                }
                Owes::FwdLink => held.fwd_link(),
            }
            next
        });
        next.flatten()
    }
}

/// What the inputs have to do with a pass; the last two are why they process
/// an I/O Intr record, the stronger last.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum InputPass {
    /// One of them had no value to read.
    Unread,
    /// An input's first value at the start of the IOC, and when that was.
    Start(Instant),
    /// An input changed, or a process asked for in a start's wait is owed.
    Changed,
}

/// What an entry of the [`Inbox`] leaves the callback worker to do outside the
/// record's borrow.
enum Owes {
    Nothing,
    /// `ioIntProcess`'s `dbProcess`.
    Process,
    /// `notifyCallback`'s `recGblFwdLink`.
    FwdLink,
}

/// C `isBlank`: a non-empty name of white space alone.
fn is_blank(name: &[u8]) -> bool {
    !name.is_empty() && name.iter().all(|b| matches!(b, b' ' | b'\t'..=b'\r'))
}

/// `swaitRecord.dbd:431` `char rpcl[184]`.
const SWAIT_RPCL_SIZE: usize = 184;

// swait (string wait) record from synApps calc module.
// Functionally equivalent to scalcout, but uses INxN/INxP naming for input links
// (INxN = link name, INxP = process passive flag) instead of INPx.
// Supports 12 numeric inputs (A-L), a CALC expression, and a single output link.
// DOL/DOLD: desired output; DOPT: 0=use CALC, 1=use DOLD; OOPT: output condition.
#[derive(RecordFields)]
#[record(type = "swait", get_else = Self::get_other_field, put_else = Self::put_other_field)]
pub struct SwaitRecord {
    #[field(put = Self::put_val)]
    pub val: f64,
    #[field(put = Self::put_calc)]
    pub calc: PvString,
    /// C `RPCL`. Always a program: an empty or uncompilable CALC carries C's
    /// empty `END_EXPRESSION` postfix, which `calcPerform` refuses to run, so
    /// the record alarms on every process. See [`calc_compile`].
    #[state]
    rpcl: Rpcl<SWAIT_RPCL_SIZE>,
    /// CLCV ("CALC Valid", `swaitRecord.dbd:433`, `DBF_LONG`) — `postfix()`'s
    /// return status, stored on every compile (`swaitRecord.c:304` at init,
    /// `:561` in `special(SPC_CALC)`) and posted `DBE_VALUE` (`:309`, `:566`).
    /// 0 when the CALC compiled, -1 when it did not; the same
    /// `calc_compile`-owned status calcout/scalcout/acalcout store.
    #[field(put = Self::put_clcv)]
    pub clcv: i32,
    /// INIT ("Initialized?", `swaitRecord.dbd:42`, `DBF_SHORT`, `SPC_NOMOD`).
    /// C `swaitRecord.c:330` and `:374` set `pwait->init = TRUE` in
    /// `init_record` and NOTHING ever clears it — unlike `ai`/`ao`'s INIT this
    /// is not a conversion phase but a latch: "this record has been through
    /// init_record".
    init: i16,
    /// This cycle's `calcPerform` outcome. C `swaitRecord.c:409-410`:
    /// `if (calcPerform(...)) recGblSetSevr(pwait, CALC_ALARM, INVALID_ALARM)`.
    ///
    /// A per-cycle fact, not record state: [`Record::check_alarms`] — the single
    /// owner of this record's alarm transitions — CONSUMES it (`mem::take`), so
    /// it cannot outlive the cycle that set it. A cycle whose calc never ran
    /// (the fetch gate failed, or the record is simulated) therefore raises no
    /// CALC_ALARM, exactly as C's per-cycle `nsev`/`nsta` do.
    #[state]
    calc_alarm: bool,
    /// A successful `calcPerform` ran this cycle — C `swaitRecord.c:411`
    /// (`} else pwait->udf = FALSE;`), the ONLY place swait's own code clears
    /// UDF (the other, `:419`, is the simulation SIOL read, which the
    /// framework's simulation owner performs). Same producer/consumer shape as
    /// [`Self::calc_alarm`]: raised by the calc, consumed by
    /// [`Record::check_alarms`], which is the only code allowed to touch
    /// `common.udf` on swait's behalf. C never sets `udf = TRUE` and never
    /// re-derives it from VAL, so nothing else may either — see
    /// [`Record::clears_udf`]/[`Record::raises_udf_alarm`] below.
    #[state]
    calc_succeeded: bool,
    #[field(put = Self::put_oopt)]
    pub oopt: i16,
    #[field(put = Self::put_dopt)]
    pub dopt: i16,
    // DOLN ("DOL PV Name", C `swaitRecord.dbd:150`, DBF_STRING/SPC_MOD) and
    // DOLD ("Desired Output Data", :466). With DOPT="Use DOL", C `execOutput`
    // (swaitRecord.c:763-772) reads DOLN's link into DOLD at OUTPUT time and
    // writes DOLD to OUT. With DOLV not PV_OK the get is skipped and DOLD keeps
    // whatever was written to it (an operator/client put, or the init value).
    #[field(put = Self::put_doln)]
    pub doln: PvString,
    #[field(put = Self::put_dold)]
    pub dold: f64,
    // OVAL ("Old Value", C `swaitRecord.dbd:440`): the VAL of the PREVIOUS
    // cycle. C sets it at `swaitRecord.c:471` (`pwait->oval = pwait->val`,
    // after the OOPT test that reads it) and never posts it or writes it out —
    // its only consumer is the OOPT comparison (:432-446). It is NOT an output
    // staging cell: `execOutput` composes the output value from VAL or DOLD.
    #[field(put = Self::put_oval)]
    pub oval: f64,
    // OEVT ("Output Event") — C `swaitRecord.c` `pwait->oevt` (DBF_USHORT).
    // When output fires and `oevt > 0`, `execOutput` posts the numeric
    // software event (`post_event((int)oevt)`, swaitRecord.c:797); see
    // [`Record::output_event`]. swait has no IVOA field, so the post is
    // never suppressed by the framework Don't_drive veto.
    #[field(put = Self::put_oevt)]
    pub oevt: u16,
    // ODLY ("Output Execute Delay", seconds) — C `swaitRecord.c` `pwait->odly`
    // (DBF_FLOAT). When output fires and `odly > 0`, `schedOutput`
    // (swaitRecord.c:719) defers the OUT write + forward link + OEVT post by
    // `odly` seconds via the watchdog, holding the record active (PACT=1); when
    // `odly == 0` it calls `execOutput` immediately. `f32` mirrors the C
    // `float` field so a CA client sees DBR_FLOAT (not DBR_DOUBLE).
    #[field(put = Self::put_odly)]
    pub odly: f32,
    /// OUTN ("OUT PV Name", `swaitRecord.dbd:158`, DBF_STRING/SPC_MOD): the
    /// name of the output link, a PV name and not a link field.
    #[field(put = Self::put_outn)]
    pub outn: PvString,
    #[field(put = Self::put_prec)]
    pub prec: i16,
    // MDEL / ADEL (C `swaitRecord.dbd:477-486`, both DBF_DOUBLE): the monitor
    // and archive deadbands `monitor()` (swaitRecord.c:622-640) tests VAL
    // against to build `monitor_mask`. The record had neither field, so both
    // read back as the framework's 0.0 default and every VAL change crossed
    // both deadbands — and a client could not set them at all
    // (`FieldNotFound`). The A..L input posts inherit this mask, which is what
    // makes their DBE_LOG bit conditional.
    #[field(put = Self::put_mdel)]
    pub mdel: f64,
    #[field(put = Self::put_adel)]
    pub adel: f64,
    /// MLST / ALST — C `swaitRecord.dbd`, both `DBF_DOUBLE`
    /// `special(SPC_NOMOD)`. `monitor()` deadbands VAL against them
    /// (swaitRecord.c:630,639). The record served neither, so the
    /// framework had no cell to remember the last posted value in and
    /// treated every cycle as the first one.
    #[field(put = Self::put_mlst)]
    pub mlst: f64,
    #[field(put = Self::put_alst)]
    pub alst: f64,
    // INxN: input link names; INxP: process passive flags (0/1)
    #[state]
    pub inp_names: [PvString; 12], // INAN..INLN
    #[state]
    pub inp_passive: [i16; 12], // INAP..INLP
    // numeric input values A-L
    #[state]
    pub num_vals: [f64; 12],
    // LA..LL ("Last Val of Input x", C `swaitRecord.dbd:298-331`, DBF_DOUBLE,
    // no SPC_NOMOD so a client may write them). C `monitor()`
    // (swaitRecord.c:647-654) is the single writer during processing: for each
    // input it changed, it posts the input, advances `*pprev = *pnew`, and
    // posts the previous-value field too — both with `monitor_mask | DBE_VALUE`.
    // The record had no LA..LL at all,
    // so the change history C publishes was unreadable and a put was rejected
    // with `FieldNotFound`.
    #[state]
    pub prev_vals: [f64; 12],
    // INAV..INLV / DOLV / OUTV — the `menu(swaitINAV)` PV-connection status of
    // each link, indexed as `SWAIT_PV_STATUS_FIELDS` (C keeps the same array,
    // swaitRecord.c:334-338). Read-only to clients (`special(SPC_NOMOD)`,
    // swaitRecord.dbd:166-250). Each is its link's state, written by
    // `name_changed` and `pv_search_callback`.
    #[state]
    pv_status: [i16; 14],
    /// C `caLinkStruct[NUM_LINKS]`, indexed as `pv_status`.
    #[state]
    links: [RecDynLink<Cb>; 14],
    #[state]
    inbox: Arc<Inbox>,
    /// The band link events are applied on, read at each request. C sets
    /// `ioProcCb`'s at init and on a `PRIO` special (swaitRecord.c:315, :573).
    #[state]
    band: crate::server::database::RecordBand,
    /// The `pv_status` and link-name posts owed, a bit per link.
    #[state]
    status_posts: u16,
    #[state]
    name_posts: u16,
    // This cycle's `fetch_values()` outcome. C `swaitRecord.c::process`
    // (407-414):
    //
    // ```c
    // if (fetch_values(pwait)==0) {
    //     if (calcPerform(...)) recGblSetSevr(pwait,CALC_ALARM,INVALID_ALARM);
    //     else pwait->udf = FALSE;
    // } else {
    //     recGblSetSevr(pwait,READ_ALARM,INVALID_ALARM);
    // }
    // ```
    //
    // — so unlike the calc family, a failed input ALSO raises READ_ALARM at
    // INVALID severity. The OOPT switch that follows (:425) is outside the
    // gate and runs against the frozen VAL.
    #[state]
    fetch_failed: bool,
    /// The input the last pass had no value of. An I/O Intr record passes again
    /// when that has come, whatever the input's INxP: C leaves such a record in
    /// alarm until another input changes.
    #[state]
    missing: Option<usize>,
    // Simulation mode — C `swaitRecord.dbd:497-517` (SIOL, SVAL, SIML, SIMM,
    // SIMS) and `swaitRecord.c:402-422`. The record had none of these fields, so
    // a swait could not be put into simulation at all: SIMM was unreadable and
    // unwritable, a SIML/SIOL link could not be configured, and every cycle ran
    // the real input fetch + calc.
    //
    // SIML ("Sim Mode Location", DBF_INLINK) refreshes SIMM every process
    // (`:402`); SIMM ("Simulation Mode", menuYesNo) selects the branch; SIOL
    // ("Sim Input Specifctn", DBF_INLINK) feeds SVAL ("Simulation Value",
    // DBF_DOUBLE), which becomes VAL; SIMS ("Sim mode Alarm Svrty",
    // menuAlarmSevr) is the severity of the SIMM_ALARM every simulated cycle
    // raises (`:421`).
    //
    // The framework owns the branch (`Record::simulation_substitutes_input_stage`
    // + `check_simulation_mode`): it resolves SIMM from SIML, reads SIOL into
    // SVAL, writes VAL, raises SIMM_ALARM, and pushes `simulation_active` here.
    pub siml: PvString,
    #[field(put = Self::put_simm)]
    pub simm: i16,
    pub siol: PvString,
    #[field(put = Self::put_sval)]
    pub sval: f64,
    #[field(put = Self::put_sims)]
    pub sims: i16,
    // This cycle's simulation state, pushed by the framework through
    // `set_simulation_active` before `process()`. C `swaitRecord.c:407/415`: a
    // simulated cycle takes the `else` branch, which runs NEITHER
    // `fetch_values()` NOR `calcPerform()`.
    #[state]
    simulation_active: bool,
    // The record's name and database, which every link is added on.
    #[state]
    async_ctx: Option<(crate::types::RecordName, AsyncDbHandle)>,
    #[state]
    link_events: Option<Arc<QueueCell<LinkEvents>>>,
    /// This cycle's SCAN is I/O Intr.
    #[state]
    io_intr: bool,
    /// What the inputs have to do with the pass under way.
    #[state]
    input_pass: Option<InputPass>,
    /// Why they ask for one after the ODLY wait, C `cbStruct.procPending`.
    #[state]
    owed_pass: Option<InputPass>,
    /// This pass runs `recGblFwdLink`: C `process` when it schedules no
    /// output (swaitRecord.c:477-480), `execOutput` when OUTV is not PV OK
    /// (`:791-795`); otherwise OUT's put callback runs it (`:378-386`).
    #[state]
    fwd_link: bool,
    // A refused CALC put's report, made by `special()` under the put's hold
    // and printed by the put's owner after it.
    #[state]
    put_report: Option<PutReport>,
    #[state]
    cached_should_output: bool,
    // ODLY delay state (C `cbStruct.outputWait`, an internal flag — swait has
    // no DLYA database field, unlike scalcout). `output_wait` marks that the
    // current `process()` call is the watchdog continuation re-entry; on it the
    // captured `pending_output` decision is restored so the framework writes
    // OUT + posts OEVT exactly once after the delay.
    #[state]
    output_wait: bool,
    #[state]
    pending_output: bool,
    /// This pass ends an ODLY wait: `execOutput` alone, ahead of
    /// `recGblGetTimeStamp` and `monitor()` (`swaitRecord.c:394-397`).
    #[state]
    delay_end: bool,
    /// It put nothing: the wait was a start's.
    #[state]
    withheld: bool,
    /// The CLCV/CALC/CLCV posts owed by a CALC `special()`.
    #[state]
    calc_post: bool,
    /// This cycle's `monitor()` posts of A..L and LA..LL, a bit per input.
    #[state]
    input_changes: u16,
    /// `execOutput`'s read moved DOLD (`swaitRecord.c:769-770`).
    #[state]
    dold_post: bool,
}

impl Default for SwaitRecord {
    fn default() -> Self {
        Self {
            val: 0.0,
            calc: PvString::new(),
            rpcl: Rpcl::empty(),
            clcv: 0,
            init: 0,
            calc_alarm: false,
            calc_succeeded: false,
            oopt: 0,
            dopt: 0,
            doln: PvString::new(),
            dold: 0.0,
            oval: 0.0,
            oevt: 0,
            odly: 0.0,
            outn: PvString::new(),
            prec: 0,
            mdel: 0.0,
            adel: 0.0,
            mlst: 0.0,
            alst: 0.0,
            inp_names: Default::default(),
            inp_passive: [0; 12],
            num_vals: [0.0; 12],
            prev_vals: [0.0; 12],
            // C `init_record` sets NO_PV for every blank name (swaitRecord.c:349),
            // and every name starts blank.
            pv_status: [SWAIT_NO_PV; 14],
            links: std::array::from_fn(|_| RecDynLink::default()),
            inbox: Arc::default(),
            band: Default::default(),
            status_posts: 0,
            name_posts: 0,
            fetch_failed: false,
            missing: None,
            siml: PvString::new(),
            simm: 0,
            siol: PvString::new(),
            sval: 0.0,
            sims: 0,
            simulation_active: false,
            async_ctx: None,
            link_events: None,
            io_intr: false,
            input_pass: None,
            owed_pass: None,
            fwd_link: true,
            put_report: None,
            cached_should_output: true,
            output_wait: false,
            pending_output: false,
            delay_end: false,
            withheld: false,
            calc_post: false,
            input_changes: 0,
            dold_post: false,
        }
    }
}

// Channel letters A-L in order
const CHAN: [char; 12] = ['A', 'B', 'C', 'D', 'E', 'F', 'G', 'H', 'I', 'J', 'K', 'L'];

impl SwaitRecord {
    /// C `swaitRecord.c:304,561` — swait compiles its CALC with the **numeric**
    /// `postfix()`, not `sCalcPostfix()`. Its grammar is therefore epics-base
    /// calc's: no SVAL, no string literals, no sCalc string functions.
    fn recompile(&mut self) {
        // Through the compile owner, so a bad CALC gets C's errlog line and
        // leaves the empty program behind — `.ok()` discarded both, and the
        // record then had nothing to run and nothing to alarm about.
        //
        // C `swaitRecord.c:304`/`:561` — `pwait->clcv = postfix(pwait->calc,
        // pwait->rpcl, &error_number)`. swait keeps the status in CLCV and
        // returns 0 from `special()`, so the put SUCCEEDS and the client reads
        // the verdict back from CLCV (the calcout/scalcout/acalcout disposition,
        // not calcRecord's S_db_badField rejection).
        let compiled = calc_compile::postfix_into(self.calc.as_bytes(), &mut self.rpcl);
        self.clcv = compiled.status;
    }

    /// C `recGblRecordError(S_db_badField, pwait, pmessage)` on a CALC
    /// `postfix()` refused (swaitRecord.c:305-307, :562-564); swait writes no
    /// `calcErrorStr` line. Returned, not printed: `special()` runs under the
    /// put's hold.
    fn bad_calc_report(&self, pmessage: &'static str) -> Option<PutReport> {
        (self.clcv != 0).then_some(PutReport::RecordError {
            status: "Illegal field value",
            message: pmessage,
            then: None,
        })
    }

    /// Build the calc inputs. `prev_val` is the cell C passes as `presult`, which
    /// the `VAL` token (`FETCH_VAL`) pushes — for swait that is `&pwait->val`
    /// (C `swaitRecord.c:409`), i.e. the *previous* VAL.
    ///
    /// swait supplies TWELVE args, not the engine's 21: `swaitRecord.dbd:250-331`
    /// declares A..L and nothing else numbered, so `&pwait->a` is twelve doubles
    /// long. Handing the count to the engine is what makes M..U not exist here —
    /// see [`NumericInputs::with_counts`] and CBUG-G3 for what C does instead.
    fn build_inputs(&self, prev_val: f64) -> NumericInputs {
        let mut inputs = NumericInputs::with_counts(CHAN.len());
        inputs.vars[..CHAN.len()].copy_from_slice(&self.num_vals);
        inputs.prev_val = prev_val;
        inputs
    }

    /// Land the calc pass's variable stores back in A..L — the inverse of
    /// [`Self::build_inputs`], and the record's ONLY write-back of an engine var
    /// set.
    ///
    /// C `swaitRecord.c:409` is `calcPerform(&pwait->a, &pwait->val, pwait->rpcl)`
    /// — a pointer INTO the record, so the store opcode
    /// (`calcPerform.c:101-123`) IS the field write and `CALC="A:=A+1;A"`
    /// increments the record's A. The engine here evaluates an owned copy, so
    /// without this the store was dropped on the floor.
    ///
    /// Only the twelve args swait supplies come back, because only those twelve
    /// can have been written: the engine takes the count from
    /// [`Self::build_inputs`] and a store past L never lands.
    fn apply_stores(&mut self, inputs: &NumericInputs) {
        self.num_vals.copy_from_slice(&inputs.vars[..CHAN.len()]);
    }

    /// C `swaitRecord.c:425-450` — the OOPT switch, whose "old value" operand
    /// is `pwait->oval` (the previous cycle's VAL), passed in as `old` because
    /// C reads it BEFORE `:471` overwrites it with the new VAL.
    ///
    /// "On Change" is a MDEL-deadband test, not an inequality: C
    /// `swaitRecord.c:432` is `if (fabs(pwait->oval - pwait->val) > pwait->mdel)`,
    /// the same rule as sCalcout (`sCalcoutRecord.c:379`) and aCalcout
    /// (`aCalcoutRecord.c:318`). With the default MDEL=0 the two rules agree; a
    /// configured MDEL makes a sub-deadband change fire the OUT link on the port
    /// and not on C.
    ///
    /// `calcout` is NOT in that group and must not be copied from here: base
    /// writes it as `!(fabs(pval-val) <= mdel)` (`calcoutRecord.c:257`), which
    /// takes the opposite branch on NaN. These four records have four separate
    /// upstreams and only three of them agree.
    fn eval_should_output(&self, old: f64) -> bool {
        match self.oopt {
            0 => true,
            1 => (old - self.val).abs() > self.mdel,
            2 => self.val == 0.0,
            3 => self.val != 0.0,
            4 => old != 0.0 && self.val == 0.0,
            5 => old == 0.0 && self.val != 0.0,
            _ => false,
        }
    }

    fn inp_name_index(name: &str) -> Option<usize> {
        // INxN: INAN, INBN, INCN, INDN, INEN, INFN, INGN, INHN, ININ, INJN, INKN, INLN
        let bytes = name.as_bytes();
        if bytes.len() == 4 && bytes[0] == b'I' && bytes[1] == b'N' && bytes[3] == b'N' {
            CHAN.iter().position(|&c| c == bytes[2] as char)
        } else {
            None
        }
    }

    fn inp_passive_index(name: &str) -> Option<usize> {
        // INxP: INAP, INBP, INCP, ...
        let bytes = name.as_bytes();
        if bytes.len() == 4 && bytes[0] == b'I' && bytes[1] == b'N' && bytes[3] == b'P' {
            CHAN.iter().position(|&c| c == bytes[2] as char)
        } else {
            None
        }
    }

    fn num_val_index(name: &str) -> Option<usize> {
        match name.as_bytes() {
            [c @ b'A'..=b'L'] => Some(usize::from(c - b'A')),
            _ => None,
        }
    }

    /// LA..LL — the previous value of input A..L.
    fn prev_val_index(name: &str) -> Option<usize> {
        let bytes = name.as_bytes();
        if bytes.len() == 2 && bytes[0] == b'L' {
            CHAN.iter().position(|&c| c == bytes[1] as char)
        } else {
            None
        }
    }

    /// `INAV`..`INLV` / `DOLV` / `OUTV` → the index of the link they describe.
    fn pv_status_index(name: &str) -> Option<usize> {
        SWAIT_PV_STATUS_FIELDS.iter().position(|&f| f == name)
    }

    /// The `recDynLink` a name field names: INAN..INLN, DOLN and OUTN.
    fn dyn_link_index(name: &str) -> Option<usize> {
        match name {
            "DOLN" => Some(DOL_INDEX),
            "OUTN" => Some(OUT_INDEX),
            _ => Self::inp_name_index(name),
        }
    }

    fn link_name(&mut self, li: usize) -> &mut PvString {
        match li {
            DOL_INDEX => &mut self.doln,
            OUT_INDEX => &mut self.outn,
            _ => &mut self.inp_names[li],
        }
    }

    /// The closure link `li`'s events are handed to: queued, then applied
    /// under the record's lock from a callback worker, so the `recDynLink`
    /// threads never wait on that lock.
    fn deliver(&self, li: usize) -> Option<Deliver> {
        let events = self.link_events.clone()?;
        let inbox = self.inbox.clone();
        let band = self.band.clone();
        Some(Arc::new(move |generation, event| {
            let admitted = events.body().h.admits_callback_request();
            inbox
                .0
                .lock()
                .unwrap()
                .push_back(Queued::Link(li, generation, event, admitted));
            let _ = request_cell(band.priority(), &events);
        }))
    }

    /// `recDynLinkAddInput` / `recDynLinkAddOutput` on link `li`'s name.
    fn add_link(&mut self, li: usize) {
        let Some(deliver) = self.deliver(li) else {
            return;
        };
        let Some((name, handle)) = &self.async_ctx else {
            return;
        };
        let pvname = match li {
            DOL_INDEX => &self.doln,
            OUT_INDEX => &self.outn,
            _ => &self.inp_names[li],
        };
        let spec = LinkSpec {
            io: if li < OUT_INDEX {
                Io::Input
            } else {
                Io::Output
            },
            ca_type: CaType::Double,
            scalar: true,
            search_callback: Some(Cb::Search),
            // C hands DOL `inputChanged` too, whose `&pwait->inap + 12` reads
            // the first bytes of CALC and whose `&pwait->a + 12` writes LA, so
            // a DOL change processes an I/O Intr record. Not copied.
            monitor_callback: (li < DOL_INDEX).then_some(Cb::Input),
        };
        let host = LinkHost {
            handle,
            record: name.as_bytes(),
        };
        self.links[li].add(host, &pvname.as_str_lossy(), spec, deliver);
    }

    /// C `special(after)` on a link name (swaitRecord.c:507-552): a blank name
    /// is reset to empty, a name searched for afresh as `PV_NC`, and an empty
    /// one leaves the link `NO_PV`.
    fn name_changed(&mut self, li: usize) {
        let old = self.pv_status[li];
        let name = self.link_name(li);
        let blank = is_blank(name.as_bytes());
        if blank {
            *name = PvString::new();
        }
        let named = !name.is_empty();
        if blank {
            self.name_posts |= 1 << li;
        }
        if named {
            self.pv_status[li] = SWAIT_PV_NC;
            self.add_link(li);
        } else if old != SWAIT_NO_PV {
            self.pv_status[li] = SWAIT_NO_PV;
            self.links[li].clear();
        }
        if self.pv_status[li] != old {
            self.status_posts |= 1 << li;
        }
    }

    /// `recDynLink` applies the event, then the callback C would call runs.
    /// An `ioIntProcess` requested after `callbackStop` never runs, so its
    /// input is neither stored nor processed.
    fn serve(&mut self, queued: Queued, scan: ScanType) -> Owes {
        let (li, generation, event, admitted) = match queued {
            Queued::Link(li, generation, event, admitted) => (li, generation, event, admitted),
            Queued::OwedPass => return self.take_owed_pass(),
        };
        let found = matches!(event, LinkEvent::Ctrl(_));
        let value = event.monitored();
        match self.links[li].apply(generation, event) {
            Some(Cb::Search) => self.pv_search_callback(li, found),
            Some(Cb::Input) if admitted && self.input_changed(li, value, scan) => {
                return Owes::Process;
            }
            Some(Cb::Notify) => {
                self.fwd_link = true;
                return Owes::FwdLink;
            }
            Some(Cb::Input) | None => {}
        }
        Owes::Nothing
    }

    /// C `:801-805`: an input changed during the wait processes the record
    /// again, unless a pass since has read it and waits itself.
    fn take_owed_pass(&mut self) -> Owes {
        if self.output_wait {
            return Owes::Nothing;
        }
        self.input_pass = self.owed_pass.take();
        match self.input_pass {
            Some(_) => Owes::Process,
            None => Owes::Nothing,
        }
    }

    /// A pass the inputs asked for has run. One that found the record disabled
    /// left its reason, which is not the next pass's.
    fn pass_ended(&mut self) {
        if !self.output_wait {
            self.input_pass = None;
        }
    }

    /// C `inputChanged` and the `ioIntProcess` it requests
    /// (swaitRecord.c:818-900), one lock hold here: on an I/O Intr record an
    /// INxP input takes the monitored value, each its own as from `monitorQ`,
    /// and the record processes, or owes a process once the ODLY wait ends.
    /// Not with a value ahead of its link's connect, of which the pass would
    /// have none: it comes again behind that.
    fn input_changed(&mut self, li: usize, value: Option<f64>, scan: ScanType) -> bool {
        if scan != ScanType::IoIntr {
            return false;
        }
        let Some(value) = value else {
            return false;
        };
        if self.inp_passive[li] != 0 {
            self.num_vals[li] = value;
        } else if self.missing != Some(li) {
            return false;
        }
        if self.input(li, true).is_none() {
            return false;
        }
        let pass = match self.links[li].start_of_value(&self.links[OUT_INDEX]) {
            Some(start) => InputPass::Start(start),
            None => InputPass::Changed,
        };
        if self.output_wait {
            self.owed_pass = self.owed_pass.max(Some(pass));
            return false;
        }
        self.input_pass = Some(pass);
        true
    }

    /// C `pvSearchCallback` (swaitRecord.c:976-1000), called with what the
    /// link learned then, which may have changed since.
    fn pv_search_callback(&mut self, li: usize, found: bool) {
        let status = if found { SWAIT_PV_OK } else { SWAIT_PV_NC };
        if self.pv_status[li] != status {
            self.pv_status[li] = status;
            self.status_posts |= 1 << li;
        }
    }

    /// C `execOutput` (swaitRecord.c:752-790): with OUTV PV_OK, DOLD read from
    /// DOL when DOPT says so and DOLV is PV_OK, then a put with completion,
    /// or a plain put when one is still in progress, and the forward link
    /// left to the completion; otherwise the cycle's forward link. OEVT goes
    /// out from [`Record::output_event`].
    ///
    /// Returns whether OUT was left alone, as at an OUTV that is not PV_OK,
    /// because at the start of the IOC `pass` has an input's first value or
    /// lacks one: C finds OUT not yet searched for. Here it is connected by
    /// then, for a pass somebody asks for.
    fn exec_output(&mut self, pass: Option<InputPass>) -> bool {
        let dol = if self.dopt != 0 {
            self.links[DOL_INDEX].current()
        } else {
            None
        };
        let no_dol = self.dopt != 0 && self.pv_status[DOL_INDEX] != SWAIT_NO_PV && dol.is_none();
        let start = match pass {
            Some(InputPass::Start(at)) => Some(at),
            Some(InputPass::Changed) | None if !no_dol => None,
            _ => self.links[OUT_INDEX].searched_at_start(),
        };
        let withheld = start.is_some_and(|at| at.elapsed() < OUTPUT_START);
        // C's `recGblFwdLink` here (`:794`) runs inside `schedOutput` (`:427`)
        // ahead of `monitor()` (`:475`), so the FLNK target reads this VAL with
        // the last cycle's SEVR, STAT and TIME. The cycle's tail runs it after
        // the posts, as the put callback's comes after them. Not copied.
        self.fwd_link = withheld || !self.links[OUT_INDEX].is_ready();
        if !self.fwd_link {
            let value = if self.dopt != 0 {
                if let Some(v) = dol {
                    self.dold_post |= v != self.dold;
                    self.dold = v;
                }
                self.dold
            } else {
                self.val
            };
            match self.links[OUT_INDEX].put_callback(value, Cb::Notify) {
                NOTIFY_IN_PROGRESS => {
                    self.links[OUT_INDEX].put(value);
                }
                // The channel has closed since.
                -1 => self.fwd_link = true,
                _ => {}
            }
        }
        withheld
    }

    /// C `fetch_values` (swaitRecord.c:686-705): a `PV_NC` input, or a
    /// `PV_OK` one whose `recDynLinkGet` fails, fails the fetch at once; a
    /// `NO_PV` input keeps its value. `Err` is the input that failed it.
    fn fetch_values(&mut self) -> Result<(), usize> {
        for i in 0..DOL_INDEX {
            if self.pv_status[i] != SWAIT_NO_PV {
                self.num_vals[i] = self.input(i, self.io_intr).ok_or(i)?;
            }
        }
        Ok(())
    }

    /// What a pass has from the link of input `i`: an I/O Intr record's INxP
    /// input the value its monitor brought, as both that and the link's status
    /// are the callbacks' to set. A link has no value until its present
    /// connection has brought one: C reads 0 from a channel ahead of its first
    /// event, after every reconnect too.
    fn input(&self, i: usize, io_intr: bool) -> Option<f64> {
        if io_intr && self.inp_passive[i] != 0 {
            let valued = self.pv_status[i] == SWAIT_PV_OK && self.links[i].is_valued();
            valued.then_some(self.num_vals[i])
        } else {
            self.links[i].current()
        }
    }
}

/// Choice labels for the `swait` output-execute-option menu, in index
/// order. C `menu(swaitOOPT)` (`swaitRecord.dbd`): the six `longoutOOPT`
/// choices plus a trailing "Never" (index 6) that suppresses output.
const SWAIT_OOPT_CHOICES: &[&str] = &[
    "Every Time",
    "On Change",
    "When Zero",
    "When Non-zero",
    "Transition To Zero",
    "Transition To Non-zero",
    "Never",
];

/// Choice labels for the `swait` output-data-option menu, in index order.
/// C `menu(swaitDOPT)` (`swaitRecord.dbd`): 0="Use VAL" (the calculated
/// result), 1="Use DOL" (the value fetched through the `DOL` link).
const SWAIT_DOPT_CHOICES: &[&str] = &["Use VAL", "Use DOL"];

/// C `swaitRecord.c` `get_precision`: `else if (paddr->pfield == (void *)&pwait->odly)
/// *precision = 3;` — the one field swait answers with a literal instead of PREC.
const SWAIT_ODLY_PRECISION: i16 = 3;

/// The link-name fields, in `pv_status` order.
const SWAIT_LINK_NAME_FIELDS: [&str; 14] = [
    "INAN", "INBN", "INCN", "INDN", "INEN", "INFN", "INGN", "INHN", "ININ", "INJN", "INKN", "INLN",
    "DOLN", "OUTN",
];

/// `special()`'s CALC posts, `execOutput`'s DOLD, then each link's status
/// and name, all of them a literal `DBE_VALUE` in C.
const SWAIT_POSTS_NAMED: [(&str, crate::server::record::CyclePostMask); 32] = {
    use crate::server::record::CyclePostMask::Value;
    let mut t = [("", Value); 32];
    t[0] = ("CLCV", Value);
    t[1] = ("CALC", Value);
    t[2] = ("CLCV", Value);
    t[3] = ("DOLD", Value);
    let mut i = 0;
    while i < 14 {
        t[4 + i] = (SWAIT_PV_STATUS_FIELDS[i], Value);
        t[18 + i] = (SWAIT_LINK_NAME_FIELDS[i], Value);
        i += 1;
    }
    t
};

impl SwaitRecord {
    #[inline(always)]
    fn put_val(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        self.val = value
            .to_f64()
            .ok_or_else(|| CaError::TypeMismatch("VAL".into()))?;
        Ok(())
    }

    #[inline(always)]
    fn put_calc(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        if let EpicsValue::String(s) = value {
            self.calc = s;
            self.recompile();
        } else {
            return Err(CaError::TypeMismatch("CALC".into()));
        }
        Ok(())
    }

    #[inline(always)]
    fn put_clcv(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        self.clcv = value
            .to_f64()
            .ok_or_else(|| CaError::TypeMismatch("CLCV".into()))? as i32;
        Ok(())
    }

    #[inline(always)]
    fn put_oopt(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        if let EpicsValue::Short(v) = value {
            self.oopt = v;
        }
        Ok(())
    }

    #[inline(always)]
    fn put_dopt(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        if let EpicsValue::Short(v) = value {
            self.dopt = v;
        }
        Ok(())
    }

    #[inline(always)]
    fn put_doln(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        if let EpicsValue::String(s) = value {
            self.doln = s;
        } else {
            return Err(CaError::TypeMismatch("DOLN".into()));
        }
        Ok(())
    }

    #[inline(always)]
    fn put_dold(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        self.dold = value
            .to_f64()
            .ok_or_else(|| CaError::TypeMismatch("DOLD".into()))?;
        Ok(())
    }

    #[inline(always)]
    fn put_oval(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        self.oval = value
            .to_f64()
            .ok_or_else(|| CaError::TypeMismatch("OVAL".into()))?;
        Ok(())
    }

    #[inline(always)]
    fn put_oevt(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        self.oevt = value
            .to_f64()
            .ok_or_else(|| CaError::TypeMismatch("OEVT".into()))? as u16;
        Ok(())
    }

    #[inline(always)]
    fn put_odly(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        self.odly = c_cast::f64_to_f32(
            value
                .to_f64()
                .ok_or_else(|| CaError::TypeMismatch("ODLY".into()))?,
        );
        Ok(())
    }

    #[inline(always)]
    fn put_outn(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        if let EpicsValue::String(s) = value {
            self.outn = s;
        } else {
            return Err(CaError::TypeMismatch("OUTN".into()));
        }
        Ok(())
    }

    #[inline(always)]
    fn put_prec(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        if let EpicsValue::Short(v) = value {
            self.prec = v;
        }
        Ok(())
    }

    #[inline(always)]
    fn put_mdel(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        self.mdel = value
            .to_f64()
            .ok_or_else(|| CaError::TypeMismatch("MDEL".into()))?;
        Ok(())
    }

    #[inline(always)]
    fn put_adel(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        self.adel = value
            .to_f64()
            .ok_or_else(|| CaError::TypeMismatch("ADEL".into()))?;
        Ok(())
    }

    #[inline(always)]
    fn put_mlst(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        self.mlst = value
            .to_f64()
            .ok_or_else(|| CaError::TypeMismatch("MLST".into()))?;
        Ok(())
    }

    #[inline(always)]
    fn put_alst(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        self.alst = value
            .to_f64()
            .ok_or_else(|| CaError::TypeMismatch("ALST".into()))?;
        Ok(())
    }

    #[inline(always)]
    fn put_simm(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        self.simm = value
            .to_f64()
            .ok_or_else(|| CaError::TypeMismatch("SIMM".into()))? as i16;
        Ok(())
    }

    #[inline(always)]
    fn put_sval(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        self.sval = value
            .to_f64()
            .ok_or_else(|| CaError::TypeMismatch("SVAL".into()))?;
        Ok(())
    }

    #[inline(always)]
    fn put_sims(&mut self, _name: &'static str, value: EpicsValue) -> CaResult<()> {
        self.sims = value
            .to_f64()
            .ok_or_else(|| CaError::TypeMismatch("SIMS".into()))? as i16;
        Ok(())
    }

    /// The fields no member stores.
    #[inline(always)]
    fn get_other_field(&self, name: &str) -> Option<EpicsValue> {
        if let Some(idx) = Self::num_val_index(name) {
            return Some(EpicsValue::Double(self.num_vals[idx]));
        }
        if let Some(idx) = Self::prev_val_index(name) {
            return Some(EpicsValue::Double(self.prev_vals[idx]));
        }
        if let Some(idx) = Self::pv_status_index(name) {
            return Some(EpicsValue::Enum(self.pv_status[idx] as u16));
        }
        if let Some(idx) = Self::inp_name_index(name) {
            return Some(EpicsValue::String(self.inp_names[idx].clone().into()));
        }
        if let Some(idx) = Self::inp_passive_index(name) {
            return Some(EpicsValue::Short(self.inp_passive[idx]));
        }
        None
    }

    /// The fields no member stores.
    #[inline(always)]
    fn put_other_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        if let Some(idx) = Self::num_val_index(name) {
            self.num_vals[idx] = value
                .to_f64()
                .ok_or_else(|| CaError::TypeMismatch(name.into()))?;
        } else if let Some(idx) = Self::prev_val_index(name) {
            self.prev_vals[idx] = value
                .to_f64()
                .ok_or_else(|| CaError::TypeMismatch(name.into()))?;
        } else if let Some(idx) = Self::pv_status_index(name) {
            // SPC_NOMOD to clients.
            self.pv_status[idx] = value
                .to_f64()
                .ok_or_else(|| CaError::TypeMismatch(name.into()))?
                as i16;
        } else if let Some(idx) = Self::inp_name_index(name) {
            if let EpicsValue::String(s) = value {
                self.inp_names[idx] = s;
            } else {
                return Err(CaError::TypeMismatch(name.into()));
            }
        } else if let Some(idx) = Self::inp_passive_index(name) {
            if let EpicsValue::Short(v) = value {
                self.inp_passive[idx] = v;
            } else {
                return Err(CaError::TypeMismatch(name.into()));
            }
        } else {
            return Err(CaError::FieldNotFound(name.to_string()));
        }
        Ok(())
    }
}

#[record_impl]
impl Record for SwaitRecord {
    crate::slot_map!(crate::server::record::dbd_generated::slots::swait;
        fields:
        OVAL => oval,
        INIT => init;
        custom: INAN, INBN, INCN, INDN, INEN, INFN, INGN, INHN, ININ, INJN, INKN, INLN, DOLN,
            OUTN, INAV, INBV, INCV, INDV, INEV, INFV, INGV, INHV, INIV, INJV, INKV, INLV, DOLV, OUTV,
            A, B, C, D, E, F, G, H, I, J, K, L, LA, LB, LC, LD, LE, LF, LG, LH, LI, LJ, LK, LL,
            INAP, INBP, INCP, INDP, INEP, INFP, INGP, INHP, INIP, INJP, INKP, INLP, CALC, CLCV,
            VAL, PREC, OOPT, ODLY, DOPT, DOLD, OEVT, ADEL, MDEL, ALST, MLST, SIOL, SVAL, SIML,
            SIMM, SIMS;
        spill: VERS, HOPR, LOPR, CBST);

    /// `swaitRecord.c:416` reads SIOL at `DBR_DOUBLE` and `:402` SIML at
    /// `DBR_ENUM`, so a source that request cannot convert is a failed read.
    fn input_link_request(&self, link_field: &str) -> crate::server::record::InputLinkRequest {
        crate::server::record::InputLinkRequest::As(match link_field {
            "SIOL" => crate::server::record::LinkReadAs::Double,
            "SIML" => crate::server::record::LinkReadAs::Enum,
            _ => crate::server::record::LinkReadAs::Native,
        })
    }

    fn acts_before_process(&self) -> bool {
        false
    }

    fn cycle_hooks(&self) -> crate::server::record::CycleHooks {
        crate::server::record::CycleHooks::WRITE_POSTED
            .union(crate::server::record::CycleHooks::PUT_REPORT)
            .union(crate::server::record::CycleHooks::OUTPUT_HOOKS)
            .union(crate::server::record::CycleHooks::CONTEXT)
            .union(crate::server::record::CycleHooks::MONITOR_RESET)
            .union(crate::server::record::CycleHooks::STAMP_REQUEST)
    }

    fn monitor_resets_alarms(&mut self) -> bool {
        !self.delay_end
    }

    fn take_time_stamp_request(&mut self) -> bool {
        !self.delay_end
    }

    fn set_process_context(&mut self, ctx: &crate::server::record::ProcessContext) {
        self.io_intr = ctx.scan == ScanType::IoIntr;
    }

    fn should_fire_forward_link(&self) -> bool {
        self.fwd_link
    }

    fn owns_io_intr_list(&self) -> bool {
        true
    }

    fn take_put_report(&mut self) -> Option<PutReport> {
        self.put_report.take()
    }

    /// The same rset shape as `bo`'s `HIGH` and `busy`'s `HIGH`: one named
    /// field answered with a constant. `ODLY` is `DBF_FLOAT`, so it clears
    /// `dbAccess.c:388-389`'s float/double gate and the 3 reaches the wire.
    fn field_metadata_override(&self, field: &str) -> Option<FieldMetadataOverride> {
        field
            .eq_ignore_ascii_case("ODLY")
            .then(|| FieldMetadataOverride {
                precision: Some(SWAIT_ODLY_PRECISION),
                ..Default::default()
            })
    }

    /// C `swaitRecord.c:614-656`; on the pass that ends a delay, the DOLD post
    /// `execOutput` makes (`:769-770`).
    fn monitor(&mut self, m: &mut crate::server::record::Monitor<'_>) {
        use crate::server::recgbl::{EventMask, check_open_coded_deadband};
        use crate::server::record::FieldSlot;
        use crate::server::record::dbd_generated::slots::swait;
        let mut mask = m.alarm_mask();
        if self.delay_end {
            let marks = self.take_cycle_posted_fields();
            m.post_marks(marks, mask);
            return;
        }
        check_open_coded_deadband(
            &mut self.mlst,
            self.val,
            self.mdel,
            &mut mask,
            EventMask::VALUE,
        );
        check_open_coded_deadband(
            &mut self.alst,
            self.val,
            self.adel,
            &mut mask,
            EventMask::LOG,
        );
        m.post(swait::VAL, mask);
        let posts = mask | EventMask::VALUE;
        let mut changes = std::mem::take(&mut self.input_changes);
        while changes != 0 {
            let i = changes.trailing_zeros() as u16;
            changes &= changes - 1;
            m.post(FieldSlot(swait::A.0 + i), posts);
            m.post(FieldSlot(swait::LA.0 + i), posts);
        }
        let marks = self.take_cycle_posted_fields();
        m.post_marks(marks, mask);
    }

    fn record_type(&self) -> &'static str {
        "swait"
    }

    /// `if (pwait->siml.type == CONSTANT)` and the same test on SIOL
    /// (`swaitRecord.c:663-670`).
    fn sim_seed_guard(&self) -> crate::server::record::SeedGuard {
        crate::server::record::SeedGuard::TypeConstant
    }

    /// Record-specific `DBF_MENU` fields, served as `DBR_ENUM` with the
    /// menu's choice labels in `.dbd` index order (`swaitRecord.dbd`):
    /// `OOPT` is `menu(swaitOOPT)`, `DOPT` is `menu(swaitDOPT)`,
    /// `INAV`..`INLV`/`DOLV`/`OUTV` are `menu(swaitINAV)`, and `SIMM` is
    /// `menu(menuYesNo)` (`swaitRecord.dbd:510-513`) — the two-choice menu, not
    /// the NO/YES/RAW `menuSimm` of the base analog records: swait has no raw
    /// value to simulate. (`SIMS` is the shared `menuAlarmSevr`.)
    fn menu_field_choices(&self, field: &str) -> Option<&'static [&'static str]> {
        match field {
            "OOPT" => Some(SWAIT_OOPT_CHOICES),
            "DOPT" => Some(SWAIT_DOPT_CHOICES),
            "SIMM" => Some(MENU_YES_NO),
            _ if Self::pv_status_index(field).is_some() => Some(SWAIT_PV_STATUS_CHOICES),
            _ => None,
        }
    }

    fn init_record(&mut self, pass: u8) -> CaResult<()> {
        if pass == 1 {
            // C `swaitRecord.c:302`, after pass 0 returned at :280.
            self.recompile();
            // Not under a put's hold, so it prints at once.
            if let Some(report) = self.bad_calc_report("swait:init_record: Illegal CALC field") {
                let name = self
                    .async_ctx
                    .as_ref()
                    .map_or("Unknown".into(), |(n, _)| n.to_str_lossy());
                report.emit(&name, "");
            }
            // C `swaitRecord.c:330`: `pwait->init = TRUE;` — and never cleared.
            self.init = 1;
        }
        Ok(())
    }

    /// A `.db` CALC is stored as text, as `dbPutString` stores it; C compiles
    /// it in `init_record` pass 1, and only a put's `special` compiles it
    /// earlier.
    fn load_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        match (name, value) {
            ("CALC", EpicsValue::String(s)) => self.calc = s,
            (name, value) => return self.put_field(name, value),
        }
        Ok(())
    }

    fn set_async_context(&mut self, name: crate::types::RecordName, db: AsyncDbHandle) {
        self.link_events = Some(QueueTurns::cell(LinkEvents {
            name: name.clone(),
            h: db.clone(),
            inbox: self.inbox.clone(),
        }));
        self.async_ctx = Some((name, db));
    }

    fn set_record_band(&mut self, band: crate::server::database::RecordBand) {
        self.band = band;
    }

    /// C `init_record` pass 1's search of every PV name (swaitRecord.c:334-371).
    /// `iocInit` calls this again after the loader did; C adds each link
    /// once, so one already added keeps its channel.
    fn init_links(&mut self, _common: &crate::server::record::CommonFields) {
        for li in 0..self.links.len() {
            if self.links[li].is_added() {
                continue;
            }
            let name = self.link_name(li);
            if is_blank(name.as_bytes()) {
                *name = PvString::new();
            }
            if name.is_empty() {
                self.pv_status[li] = SWAIT_NO_PV;
            } else {
                self.pv_status[li] = SWAIT_PV_NC;
                self.add_link(li);
            }
        }
    }

    /// A put to a PV-name field re-runs the search — see `name_changed`.
    fn special(
        &mut self,
        field: &str,
        after: bool,
        _common: &crate::server::record::CommonFields,
    ) -> CaResult<()> {
        if !after {
            return Ok(());
        }
        if let Some(li) = Self::dyn_link_index(field) {
            self.name_changed(li);
        }
        self.calc_post = field == "CALC";
        if self.calc_post {
            self.put_report = self.bad_calc_report("swaitRecord:special: Illegal CALC field");
        }
        Ok(())
    }

    /// C `special(SPC_CALC)` posts CLCV, CALC, CLCV, each a literal
    /// `DBE_VALUE` (swaitRecord.c:566-568), and does not process.
    fn take_cycle_posted_fields(&mut self) -> crate::server::record::CycleMarks {
        use crate::server::record::CycleMarks;
        let calc = if std::mem::take(&mut self.calc_post) {
            0b111
        } else {
            0
        };
        let dold = u32::from(std::mem::take(&mut self.dold_post)) << 3;
        let links = u64::from(std::mem::take(&mut self.status_posts)) << 4
            | u64::from(std::mem::take(&mut self.name_posts)) << 18;
        static SWAIT_POSTS: [(
            crate::server::record::FieldIx,
            crate::server::record::CyclePostMask,
        ); 32] = crate::server::record::declared_post_table(
            crate::server::record::dbd_generated::SWAIT_FIELDS,
            SWAIT_POSTS_NAMED,
        );
        CycleMarks::of(&SWAIT_POSTS, u128::from(u64::from(calc | dold) | links))
    }

    fn check_alarms(&mut self, common: &mut crate::server::record::CommonFields) {
        use crate::server::recgbl::{self, alarm_status};
        use crate::server::record::AlarmSeverity;

        // C `swaitRecord.c:409-410` — a failed `calcPerform` is
        // `recGblSetSevr(pwait, CALC_ALARM, INVALID_ALARM)`. Consuming the flag
        // here is what keeps it a per-cycle fact: a cycle that ran no calc (the
        // fetch gate failed, or the record is simulated) finds it already
        // cleared and raises nothing, exactly as C's `nsev`/`nsta` — reset by
        // `recGblResetAlarms` every cycle — behave.
        if std::mem::take(&mut self.calc_alarm) {
            // C `swaitRecord.c:410` uses PLAIN `recGblSetSevr(pwait, CALC_ALARM,
            // INVALID_ALARM)` — NULL message (empty namsg); PVA falls back to
            // the "CALC" condition string. No fabricated literal.
            recgbl::rec_gbl_set_sevr(common, alarm_status::CALC_ALARM, AlarmSeverity::Invalid);
        }

        // C `swaitRecord.c:412-414`: the `else` arm of the fetch gate —
        // `recGblSetSevr(pwait, READ_ALARM, INVALID_ALARM)`. This is what makes
        // swait's gate visible to a client even though VAL simply freezes; the
        // calc family raises nothing at all on the same failure.
        if std::mem::take(&mut self.fetch_failed) {
            recgbl::rec_gbl_set_sevr(common, alarm_status::READ_ALARM, AlarmSeverity::Invalid);
        }

        // C `swaitRecord.c:411` — the ONE swait-owned UDF write, and it only
        // ever clears. Applied here because `check_alarms` is the only hook
        // that owns `common`; the calc raised the flag, this consumes it. A
        // cycle whose calc failed, or that never ran one (fetch gate, or a
        // simulated cycle — where the framework's SIOL owner has already done
        // C `:419` itself), leaves UDF exactly as it was.
        if std::mem::take(&mut self.calc_succeeded) {
            common.udf = 0;
        }

        // A process asked for in a wait that then put nothing was dropped.
        if std::mem::take(&mut self.withheld) && common.lcnt != 0 {
            self.owed_pass = Some(InputPass::Changed);
        }
    }

    /// C `swaitRecord.c` never assigns `udf = TRUE` and never re-derives UDF
    /// from VAL — the record has no `checkAlarms` at all. So the framework's
    /// per-cycle `udf = value_is_undefined()` must not run: it invented a UDF
    /// that C does not have (a `0/0` VAL is NaN, yet C's `calcPerform` returns
    /// 0 and `:411` clears UDF) and, conversely, cleared the UDF of a swait
    /// whose calc had never once succeeded, just because VAL happened not to be
    /// NaN. UDF is set only at init and cleared only by `check_alarms` (:411)
    /// and by the simulation SIOL read (:419).
    fn clears_udf(&self) -> bool {
        false
    }

    /// C swait has no UDF guard anywhere (`swaitRecord.c` names UDF_ALARM in no
    /// line), so an undefined swait reports NO alarm from UDF — only the
    /// CALC/READ/SIMM alarms above. See [`Record::raises_udf_alarm`].
    fn raises_udf_alarm(&self) -> bool {
        false
    }

    /// C `swaitRecord.c:402-422` — swait's simulation replaces `fetch_values()`
    /// and `calcPerform()`, and nothing else: the OOPT switch (`:425`),
    /// `execOutput`, the monitors and the forward link all still run. So it is
    /// the input-STAGE shape, not the whole-cycle `readValue` of ai/bi.
    /// `swaitRecord.c:407-422` has no `default:` arm — the simulation test is a
    /// plain `if (pwait->simm == menuYesNoNO) { … } else { /* SIMULATION MODE */
    /// … }`, so ANY non-NO SIMM (including the 2 that every other menuYesNo
    /// record rejects with SOFT_ALARM/INVALID) simulates from SIOL.
    fn rejects_illegal_sim_mode(&self) -> bool {
        false
    }

    fn simulation_substitutes_input_stage(&self) -> bool {
        true
    }

    fn set_simulation_active(&mut self, active: bool) {
        self.simulation_active = active;
    }

    fn process(&mut self) -> CaResult<ProcessOutcome> {
        // ODLY continuation: this is the watchdog re-process scheduled by a
        // previous cycle (C `swaitRecord.c::process` `if (pact && outputWait)
        // execOutput`, line 394). Do NOT re-evaluate CALC / OOPT — C runs
        // `execOutput` directly. Restore the captured output decision so the
        // framework posts OEVT this cycle, then clear the wait flag. Mirrors
        // scalcout's `dlya == 1` branch (swait has no DLYA field — the wait
        // state is the internal `output_wait` flag, as C uses
        // `cbStruct.outputWait`).
        self.delay_end = std::mem::take(&mut self.output_wait);
        if self.delay_end {
            let pass = self.input_pass.take();
            self.withheld = self.exec_output(pass) && self.io_intr;
            self.cached_should_output = self.pending_output;
            self.pending_output = false;
            if !self.io_intr {
                self.owed_pass = None;
            } else if (self.withheld || self.owed_pass.is_some())
                && let Some(events) = &self.link_events
            {
                self.inbox.0.lock().unwrap().push_front(Queued::OwedPass);
                let _ = request_cell(self.band.priority(), events);
            }
            return Ok(ProcessOutcome::complete());
        }

        self.fwd_link = true;

        // C `swaitRecord.c:432-446` compares against `pwait->oval`, which still
        // holds the PREVIOUS cycle's VAL at this point; `:471` advances it after
        // the OOPT decision.
        let old_val = self.oval;

        // C `swaitRecord.c:408-414` runs the calc only `if (fetch_values(pwait)
        // ==0)`. A failed input freezes VAL and UDF and raises
        // READ_ALARM/INVALID instead (see `check_alarms`). The OOPT decision
        // below stays outside the gate, as in C — it runs against the frozen
        // VAL.
        // C `swaitRecord.c:415-422` — a SIMULATED cycle takes the `else` branch,
        // which runs neither `fetch_values()` nor `calcPerform()`: VAL already
        // holds SVAL and SIMM_ALARM is already raised (both by the framework's
        // simulation owner). No calc runs, so no CALC_ALARM — and none can leak
        // in from an earlier failed cycle, because `check_alarms` consumed it.
        self.missing = if self.simulation_active {
            None
        } else {
            self.fetch_values().err()
        };
        self.fetch_failed = self.missing.is_some();
        if !self.simulation_active && !self.fetch_failed {
            // C `swaitRecord.c:409-410` — inside that gate, `calcPerform` runs
            // unconditionally, and a -1 is CALC_ALARM/INVALID with VAL left
            // alone. An empty or uncompilable CALC is the empty program and
            // fails here every cycle.
            let mut inputs = self.build_inputs(self.val);
            let outcome = calc_eval(&self.rpcl, &mut inputs);
            // C writes the stores through `&pwait->a` as the expression runs, so
            // they stand whether or not a later operator failed the perform.
            self.apply_stores(&inputs);
            match outcome {
                Ok(v) => {
                    self.val = v;
                    // C `:411` — `} else pwait->udf = FALSE;`. calcPerform's
                    // status is the whole test: a NaN/Inf result is a SUCCESS
                    // to base's calcPerform (it has no isnan check, unlike
                    // sCalcPerform), so `0/0` clears UDF here just as `1+1`
                    // does. `check_alarms` applies it.
                    self.calc_succeeded = true;
                }
                Err(_) => self.calc_alarm = true,
            }
        }

        // Cache before framework calls should_output() via trait dispatch.
        self.cached_should_output = self.eval_should_output(old_val);
        // C `schedOutput` (swaitRecord.c:719-729) without ODLY: `execOutput`
        // at once, ahead of the OVAL update.
        let pass = match self.input_pass.take() {
            Some(InputPass::Changed) | None if self.fetch_failed => Some(InputPass::Unread),
            asked => asked,
        };
        let delayed = self.odly > 0.0;
        if self.cached_should_output && !delayed {
            self.exec_output(pass);
        }
        // C `swaitRecord.c:471`: `pwait->oval = pwait->val;` — unconditional,
        // after the OOPT test. OVAL is the old-value tracker, NOT the output
        // value: `execOutput` composes the output from VAL/DOLD.
        self.oval = self.val;

        // C `swaitRecord.c::monitor` (647-654): each input that differs from
        // its LA..LL posts, advances `*pprev = *pnew`, and posts LA..LL.
        let mut changes = 0;
        for (i, (new, prev)) in self.num_vals.iter().zip(&mut self.prev_vals).enumerate() {
            if *new != *prev {
                *prev = *new;
                changes |= 1 << i;
            }
        }
        self.input_changes = changes;

        // ODLY (C `swaitRecord.c::schedOutput`, lines 719-729): when output
        // should fire and ODLY > 0, defer ONLY the OUT write + OEVT + forward
        // link by ODLY seconds via the watchdog, holding the record active
        // (C keeps PACT=1). The value side (VAL + changed inputs + alarm fields)
        // is NOT deferred: C `process` calls `monitor()` (line 475) on THIS
        // (delay-start) cycle, before returning async — only `execOutput`
        // (delay-end) is delayed, and it posts no monitors. The delaying cycle
        // captures the output decision and suppresses this cycle's OUT/OEVT
        // (`cached_should_output = false`), then re-processes after the delay;
        // the `output_wait` branch above emits the output exactly once.
        if self.cached_should_output && delayed {
            self.pending_output = self.cached_should_output;
            self.output_wait = true;
            self.input_pass = pass;
            // C `:404`: this pass has read what an owed one would.
            self.owed_pass = None;
            self.fwd_link = false;
            self.cached_should_output = false;
            let delay = crate::runtime::time::duration_from_secs(self.odly as f64);
            // `CompleteDeferOutput`, NOT bare `AsyncPending`: swait posts the
            // value side at the START of the delay (C `monitor()` at line 475,
            // reached because `schedOutput` set `async=TRUE` but `process` falls
            // through to `monitor()` before the `if(!async)` forward-link tail).
            // The framework therefore runs its full monitor epilogue this cycle
            // (VAL with MDEL/ADEL deadband + alarm mask, changed inputs) and
            // defers only the OUT/OEVT/FLNK tail, holding PACT for the watchdog
            // window via the `ReprocessAfter` continuation that releases it —
            // matching the C comment (not a statement) at `swaitRecord.c:716`,
            // "THE RECORD REMAINS ACTIVE WHILE WAITING ON THE WATCHDOG". A bare
            // `AsyncPending` would have deferred
            // the value side to delay-end too (the calcout/scalcout/acalcout
            // shape, whose C `process` returns BEFORE `monitor()`); swait's C
            // does not, so VAL must post now.
            return Ok(ProcessOutcome {
                result: RecordProcessResult::CompleteDeferOutput,
                actions: vec![ProcessAction::ReprocessAfter(delay)],
                device_did_compute: false,
                status: Ok(()),
            });
        }

        Ok(ProcessOutcome::complete())
    }

    fn should_output(&self) -> bool {
        self.cached_should_output
    }

    /// `OEVT` ("Output Event"): post the numeric output event when output
    /// fires. C `swaitRecord.c` `execOutput` runs `if (pwait->oevt > 0)
    /// post_event((int)pwait->oevt);` (swaitRecord.c:797) right after the OUT
    /// write / forward link, on every cycle where output fires
    /// (`cached_should_output`). swait has no IVOA field, so — like its C —
    /// the post is never IVOA-suppressed. Stringified so the numeric event
    /// matches a `SCAN="Event"` record's `EVNT`.
    fn output_event(&self) -> Option<crate::types::PvString> {
        if self.cached_should_output && self.oevt > 0 {
            Some(self.oevt.to_string().into())
        } else {
            None
        }
    }

    fn val(&self) -> Option<EpicsValue> {
        Some(EpicsValue::Double(self.val))
    }

    // C `swaitRecord.dbd` declares SIML/SIMM/SIOL/SIMS and no SDLY, so the
    // simulation is always synchronous: the -1.0 `check_simulation_mode`
    // takes for an undeclared SDLY.
}

#[cfg(test)]
mod process_tests {
    use super::*;

    /// R9-74: OOPT="On Change" is `fabs(oval - val) > mdel`
    /// (C `swaitRecord.c:432`), not `val != oval`. A change that stays inside
    /// MDEL must not drive OUT; one that crosses it must.
    #[test]
    fn r9_74_swait_on_change_honours_mdel_deadband() {
        let mut rec = SwaitRecord::default();
        rec.put_field("CALC", EpicsValue::String("A".into()))
            .unwrap();
        rec.put_field("OOPT", EpicsValue::Short(1)).unwrap();
        rec.put_field("MDEL", EpicsValue::Double(2.0)).unwrap();

        rec.put_field("A", EpicsValue::Double(1.0)).unwrap();
        rec.process().unwrap();
        assert_eq!(rec.val, 1.0);
        assert!(
            !rec.should_output(),
            "|oval - val| = 1.0 is inside MDEL=2.0 — C does not schedule output"
        );

        rec.put_field("A", EpicsValue::Double(5.0)).unwrap();
        rec.process().unwrap();
        assert!(
            rec.should_output(),
            "|1.0 - 5.0| = 4.0 exceeds MDEL=2.0 — C schedules output"
        );
    }

    /// The CALC `VAL` token reads the *previous* VAL: C `swaitRecord.c:409`
    /// calls `sCalcPerform(&pwait->a, ..., &pwait->val, ...)`, so `FETCH_VAL`
    /// pushes `*presult` = the VAL from the last cycle. `CALC="VAL+A"` therefore
    /// accumulates instead of collapsing to `A` every cycle.
    #[test]
    fn r5_2_sibling_calc_val_token_reads_previous_val() {
        let mut rec = SwaitRecord::default();
        rec.put_field("CALC", EpicsValue::String("VAL+A".into()))
            .unwrap();
        rec.put_field("A", EpicsValue::Double(2.0)).unwrap();

        rec.process().unwrap();
        assert_eq!(rec.val, 2.0, "first cycle: 0 + A");
        rec.process().unwrap();
        assert_eq!(rec.val, 4.0, "second cycle: previous VAL (2) + A");
        rec.process().unwrap();
        assert_eq!(rec.val, 6.0, "third cycle: previous VAL (4) + A");
    }

    /// Boundary: a CALC with no `VAL` token is unaffected by the seeding — the
    /// result is still a pure function of the inputs.
    #[test]
    fn r5_2_sibling_calc_without_val_token_is_unchanged() {
        let mut rec = SwaitRecord::default();
        rec.put_field("CALC", EpicsValue::String("A+1".into()))
            .unwrap();
        rec.put_field("A", EpicsValue::Double(5.0)).unwrap();

        rec.process().unwrap();
        assert_eq!(rec.val, 6.0);
        rec.process().unwrap();
        assert_eq!(rec.val, 6.0, "no VAL token: no accumulation");
    }

    #[epics_macros_rs::epics_test]
    async fn a_run_applies_all_the_link_events_waiting() {
        use crate::runtime::task::spawn_background;
        crate::runtime::task::background_arm();
        let db = crate::server::database::PvDatabase::new();
        db.add_record("W", Box::new(SwaitRecord::default()))
            .await
            .unwrap();
        let (inbox, events, band) = db
            .async_handle()
            .with_own("W", |rec, _| {
                let s = rec
                    .as_any_mut()
                    .unwrap()
                    .downcast_mut::<SwaitRecord>()
                    .unwrap();
                (
                    s.inbox.clone(),
                    s.link_events.clone().unwrap(),
                    s.band.priority(),
                )
            })
            .unwrap();
        let queued = || {
            let inbox = inbox.clone();
            spawn_background(band, async move { inbox.0.lock().unwrap().len() })
        };

        let (started_tx, started) = std::sync::mpsc::channel();
        let (release, held) = std::sync::mpsc::channel::<()>();
        drop(spawn_background(band, async move {
            started_tx.send(()).unwrap();
            let _ = held.recv();
        }));
        started.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
        for _ in 0..51 {
            inbox
                .0
                .lock()
                .unwrap()
                .push_back(Queued::Link(0, 0, LinkEvent::Down, true));
            request_cell(band, &events).unwrap();
        }
        let behind = queued();
        drop(release);
        assert_eq!(behind.await.unwrap(), 0);
    }
}
