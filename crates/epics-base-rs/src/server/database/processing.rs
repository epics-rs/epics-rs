/// The records whose `dbProcess` frame is live on the current chain.
///
/// C keeps this marker on the record — `processTarget` claims
/// `dbRec2Pvt(pdst)->procThread` before `dbProcess(pdst)`
/// (`dbDbLink.c:500-503`) and the frame that claimed it clears it on unwind
/// (`:523-526`). The port cannot put it there: its frame has released the
/// record lock by the time it unwinds, and re-taking it to clear a flag would
/// cost more than the marker saves. So the marker travels with the chain.
///
/// What it travelled in was a `HashSet<Arc<str>>`, which hashed the record
/// name on the way in and again on the way out and allocated a table to hold,
/// at the depth a scan cycle actually reaches, one entry. The depth is the
/// point: a scan of a record whose links are unwired is depth one, so the
/// first claim lives in a field and only a real cascade allocates.
///
/// The entry is the record cell's identity, as C's marker is on the record
/// itself: an alias claims the same entry as its target, and a claim costs no
/// name clone or compare.
#[derive(Debug, Default)]
pub struct ProcStack {
    /// Depth one.
    head: Option<CellId>,
    /// Depth two and beyond.
    rest: ManuallyDrop<Vec<CellId>>,
    /// The cycles of this chain parked at a hop.
    conts: ManuallyDrop<Conts>,
    /// What the run of this chain put through `ca` links so far.
    puts: ManuallyDrop<ChainPuts>,
    /// The innermost frame's record was active, in the run of another chain.
    refused: bool,
    /// The record whose device's hold lives beneath the outermost frame.
    held: Option<CellId>,
}

impl Drop for ProcStack {
    /// Whether anything is left to free is seen in place.
    #[inline(always)]
    fn drop(&mut self) {
        let buffers = self.rest.capacity() | self.conts.0.capacity();
        if buffers != 0 || self.puts.any() {
            // SAFETY: called here alone, once.
            unsafe { self.free() }
        }
    }
}

/// A record cell's address, compared and never dereferenced. It stays unique
/// while it is on the stack because the frame that claimed it holds the
/// cell's `Arc` until it releases it. Non-zero, so `head` is one word.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct CellId(std::num::NonZeroUsize);

impl CellId {
    fn of(rec: &Arc<RecordCell>) -> Self {
        CellId(std::ptr::NonNull::from(&**rec).addr())
    }
}

impl ProcStack {
    pub fn new() -> Self {
        Self::default()
    }

    /// # Safety
    /// As [`ManuallyDrop::drop`].
    #[inline(never)]
    unsafe fn free(&mut self) {
        // SAFETY: the caller's.
        unsafe {
            ManuallyDrop::drop(&mut self.rest);
            ManuallyDrop::drop(&mut self.conts);
            ManuallyDrop::drop(&mut self.puts);
        }
    }

    /// The chain of a run asked for by one with `puts` behind it.
    pub(super) fn behind(puts: ChainPuts) -> Self {
        let mut visited = Self::default();
        visited.stay_behind(&puts);
        visited
    }

    /// The chain of a hold on `rec`, which goes on with what the holds before
    /// it put, and when another record it processes is done.
    fn of_hold(rec: InFrame<'_>) -> Self {
        let mut visited = Self::default();
        visited.held = Some(CellId::of(rec.unframed()));
        if rec.read().holds_pact() {
            visited.begin_run(rec, true);
        } else {
            visited.stay_behind(&rec.unframed().chain_puts.take_next());
        }
        visited
    }

    /// `rec`'s cycle, or what it does next, goes on with the hold's puts.
    fn end_hold(self, rec: InFrame<'_>) {
        if self.puts.any() {
            self.leave_puts(rec);
        }
    }

    /// [`Self::behind`] for the next record of a list, each its own run.
    pub(super) fn stay_behind(&mut self, puts: &ChainPuts) {
        self.puts.join(puts);
    }

    /// Claim `name` for the calling frame. `false` when it is already on the
    /// chain — C's cycle — and then the caller has claimed nothing and must
    /// not release anything.
    pub fn claim(&mut self, rec: &Arc<RecordCell>) -> bool {
        if self.holds(rec) {
            return false;
        }
        let id = CellId::of(rec);
        match self.head {
            None => self.head = Some(id),
            Some(_) => self.rest.push(id),
        }
        self.comes_to(rec);
        true
    }

    /// Release what [`Self::claim`] took, on the frame's unwind.
    pub(crate) fn release(&mut self, rec: &Arc<RecordCell>) {
        let id = CellId::of(rec);
        if self.rest.is_empty() {
            if self.head == Some(id) {
                self.head = None;
            }
        } else if let Some(i) = self.rest.iter().rposition(|n| *n == id) {
            self.rest.remove(i);
        } else if self.head == Some(id) {
            self.head = None;
        }
    }

    pub(super) fn puts(&self) -> &ChainPuts {
        &self.puts
    }

    /// A put `rec` makes, or one made with no record, by its place in line.
    #[inline(always)]
    pub(super) fn stage<T>(
        &mut self,
        rec: Option<&Arc<RecordCell>>,
        put: impl FnOnce(&mut Putting<'_>) -> T,
    ) -> T {
        let own = rec.map(|rec| &rec.own_run);
        let staged = put(&mut Putting::new(&mut self.puts, own));
        if let Some(rec) = rec {
            self.comes_to(rec);
        }
        staged
    }

    /// The chain has come to `rec`, to run it, ask for a run or change a
    /// field, or back to it from one it processed: a run `rec` asks for from
    /// now on stays behind the chain's puts.
    #[inline(always)]
    pub(super) fn comes_to(&self, rec: &Arc<RecordCell>) {
        if self.puts.any() {
            rec.came_with.add(&self.puts);
        }
    }

    /// `rec`'s frame begins under its set: its run goes on with the puts
    /// left on `rec`, of which those of a cycle are for what `goes_on` with it.
    #[inline(always)]
    pub(super) fn begin_run(&mut self, rec: InFrame<'_>, goes_on: bool) {
        let left = &rec.unframed().chain_puts;
        if !left.any() || !goes_on && rec.read().holds_pact() {
            return;
        }
        if !goes_on {
            left.begin_cycle(|| !rec.read().record.should_fire_forward_link());
        }
        if goes_on || left.any_next() {
            self.take_puts(rec, goes_on);
        }
    }

    #[cold]
    #[inline(never)]
    fn take_puts(&mut self, rec: InFrame<'_>, goes_on: bool) {
        let left = &rec.unframed().chain_puts;
        self.puts.go_on_with(match goes_on {
            true => left.take(),
            false => left.take_next(),
        });
    }

    /// `rec`'s frame ends: what goes on with its cycle, a completion or a put's
    /// callback, goes on with the run's puts.
    #[inline(always)]
    pub(super) fn end_run(&mut self, rec: InFrame<'_>) {
        if self.puts.any() && !std::mem::take(&mut self.refused) {
            let active = rec.read().holds_pact();
            (rec.unframed().chain_puts).leave(&self.puts, active);
            self.end_chain(rec);
        }
    }

    /// `rec` keeps this run's puts, for its cycle or what it does next.
    fn leave_puts(&self, rec: InFrame<'_>) {
        let left = &rec.unframed().chain_puts;
        if rec.read().holds_pact() {
            left.leave(&self.puts, true);
        } else {
            left.leave_next(&self.puts);
        }
    }

    /// With the outermost frame, `rec`'s, the run is over.
    #[inline(always)]
    fn end_chain(&mut self, rec: InFrame<'_>) {
        let held = self
            .held
            .is_some_and(|held| held != CellId::of(rec.unframed()));
        if self.rest.is_empty() && !held {
            *self.puts = ChainPuts::default();
        }
    }

    /// How many frames are live on this chain.
    pub fn len(&self) -> usize {
        usize::from(self.head.is_some()) + self.rest.len()
    }

    /// Whether no frame is live on this chain — the entry is the outermost.
    pub fn is_empty(&self) -> bool {
        self.head.is_none() && self.rest.is_empty()
    }

    /// Whether a frame for `rec` is live on this chain.
    pub fn holds(&self, rec: &Arc<RecordCell>) -> bool {
        let id = CellId::of(rec);
        self.head == Some(id) || self.rest.contains(&id)
    }

    /// How many cycles of this chain are parked at a hop.
    fn parked(&self) -> usize {
        self.conts.0.len()
    }

    /// Park the cycle `cycle_end` ends at `hop`, owing `after` once the
    /// target has returned ([`PvDatabase::drive_hops`]).
    #[inline(always)]
    fn park(&mut self, cycle_end: &mut CycleEndGuard<'_>, after: After, hop: Hop) {
        self.conts.push(Cont {
            rec: Arc::clone(cycle_end.rec.unframed()),
            claimed: cycle_end.claimed,
            in_process_was: cycle_end.in_process.hand_on(),
            pact_was: None,
            owes: std::mem::take(&mut cycle_end.owes),
            after,
            hop,
        });
    }
}

use std::mem::ManuallyDrop;
use std::ops::ControlFlow;

/// One of the trace lines C `dbProcess` and `processTarget` print,
/// `"%s: ..."` on stdout. Their context is `dbServerClient`'s name or else
/// `epicsThreadGetNameSelf()`, cut to C's `char context[40]`
/// (`dbAccess.c:527-534`, `dbDbLink.c:462-466`).
#[cold]
pub(super) fn trace_dbprocess(line: std::fmt::Arguments<'_>) {
    let mut context = crate::server::db_server::db_server_client()
        .unwrap_or_else(crate::runtime::task::thread_name_self);
    context.truncate(context.floor_char_boundary(39));
    crate::stdout_println!("{context}: {line}");
}
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};

use crate::error::{CaError, CaResult, DbResult, DbStatus};
use crate::runtime::background::facility::run_isolated;
use crate::runtime::interrupt_accept::OutstandingClaim;
use crate::server::device_support::{DeviceSlot, LentTo};
use crate::server::record::record_instance::PassKind;
use crate::server::record::record_instance::{
    ForwardTarget, FwdLink, FwdLinkRest, LinkScanMove, PactHold, PactWait, ScanAdd, ScanMove,
};
use crate::server::record::{
    CycleHooks, CycleLink, DelayedCallback, InputFetchPolicy, NotifyWaitSet, OwnFrame, OwnRecord,
    PactExit, RawSoftEntry, RecordCell, RecordInstance, RecordMut, SoftRead, SoftReading,
    StampPoint,
};
use crate::types::{DbFieldType, EpicsValue, PvString, RecordName};

use super::links::ReadDest;
use super::{ChainPuts, FrameGate, InFrame, Putting, PvDatabase, debug_armed};

/// C `sCalcoutRecord.c` `STRING_SIZE` (:198) — the 40-byte buffer behind every
/// string field a string-input link writes into: a DBR_STRING read carries at
/// most 39 bytes plus the NUL.
const STRING_FIELD_MAX_LEN: usize = 39;

/// `epicsStrSnPrintEscaped(*psvalue, STRING_SIZE-1, ...)` (:925) and
/// `epicsSnprintf(*psvalue, STRING_SIZE-1, ...)` (:940) are handed a 39-byte
/// size, so each keeps 38 characters and the NUL.
const STRING_SIZE_ARG_MAX_LEN: usize = STRING_FIELD_MAX_LEN - 1;

/// Cut a string-link value to `max` bytes.
fn truncate_string_field(s: PvString, max: usize) -> PvString {
    let bytes = s.as_bytes();
    if bytes.len() <= max {
        return s;
    }
    PvString::from_bytes(&bytes[..max])
}

/// The text of a [`Record::string_input_links`](crate::server::record::Record::string_input_links)
/// source, C `sCalcoutRecord.c::fetch_values` (895-937).
///
/// The record's request has told text from a number by the element count of
/// the SOURCE, so char data here is text even at one element or none: the
/// count received says nothing. C treats it as a C string (`strlen(tmpstr)`)
/// in `STRING_SIZE-1` elements and escapes it with `epicsStrSnPrintEscaped`
/// (`epicsString.c:230-261`), so it is cut at 39 bytes and at the first NUL.
fn string_link_text(value: &EpicsValue) -> PvString {
    let char_bytes: Option<&[u8]> = match value {
        EpicsValue::CharArray(b) | EpicsValue::UCharArray(b) => Some(b),
        EpicsValue::Char(b) | EpicsValue::UChar(b) => Some(std::slice::from_ref(b)),
        _ => None,
    };
    if let Some(bytes) = char_bytes {
        let src = &bytes[..bytes.len().min(STRING_FIELD_MAX_LEN)];
        let src = &src[..src.iter().position(|&b| b == 0).unwrap_or(src.len())];
        let mut out = String::with_capacity(src.len());
        for &b in src {
            match b {
                0x07 => out.push_str("\\a"),
                0x08 => out.push_str("\\b"),
                0x0c => out.push_str("\\f"),
                b'\n' => out.push_str("\\n"),
                b'\r' => out.push_str("\\r"),
                b'\t' => out.push_str("\\t"),
                0x0b => out.push_str("\\v"),
                b'\\' => out.push_str("\\\\"),
                b'\'' => out.push_str("\\'"),
                b'"' => out.push_str("\\\""),
                // C `isprint` in the "C" locale: ASCII 0x20..0x7e. Everything
                // else — including the high half — is escaped `\xHH`.
                _ if b.is_ascii_graphic() || b == b' ' => out.push(b as char),
                _ => out.push_str(&format!("\\x{b:02x}")),
            }
        }
        return truncate_string_field(PvString::from(out), STRING_SIZE_ARG_MAX_LEN);
    }
    match value.convert_to(DbFieldType::String) {
        EpicsValue::String(s) => truncate_string_field(s, STRING_FIELD_MAX_LEN),
        _ => PvString::new(),
    }
}

/// A cancellable, generation-gated handle that re-enters an async record's
/// `process()` exactly once.
///
/// C parity: epics-base `callbackRequest` / `callbackRequestDelayed`
/// (`callback.c`) post a one-shot callback that later runs the record's
/// `(*prset->process)(precord)` directly, bypassing `dbProcess`'s PACT
/// entry guard. Here, firing the token re-enters via
/// [`PvDatabase::process_record_continuation`] (the owner-driven
/// continuation that also bypasses the PACT guard).
///
/// # Cancellation is structural, not a runtime check
///
/// The record owns a monotonic generation counter (`reprocess_generation`).
/// Minting a token snapshots that counter as the token's `epoch` *after*
/// bumping it, so:
///
/// - minting a newer token for the same record (C `callbackRequestDelayed`
///   replacing an outstanding delayed callback), or
/// - [`PvDatabase::cancel_async_reentry`] (C `callbackCancelDelayed`),
///
/// each advance the counter past every outstanding token's `epoch`. A
/// stale token therefore re-enters *nothing*: [`AsyncToken::fire`] is the
/// sole re-entry path, the epoch comparison is owned in one place, and the
/// token is consumed (`self` by value) so it cannot fire twice. A consumer
/// never writes an `if generation == ...` guard — it holds the token and
/// calls `fire`; the no-op-when-stale is guaranteed by construction.
pub struct AsyncToken {
    /// Canonical record name to re-enter.
    name: RecordName,
    /// Shared generation counter owned by the record
    /// (`RecordInstance::reprocess_generation`).
    generation: Arc<AtomicU64>,
    /// Generation value captured at mint time. The token is current iff
    /// `generation == epoch`.
    epoch: u64,
}

impl AsyncToken {
    /// The record this token re-enters.
    pub fn record_name(&self) -> &RecordName {
        &self.name
    }

    /// True iff this token is still the current generation — no newer
    /// token was minted and no [`PvDatabase::cancel_async_reentry`] has
    /// run for the record since this token was minted. Read-only.
    pub fn is_current(&self) -> bool {
        self.generation.load(Ordering::Acquire) == self.epoch
    }

    /// Cancel this token (C `callbackCancelDelayed` for the holder's own
    /// pending re-entry): advance the generation so this and any other
    /// outstanding token for the record become stale, then consume the
    /// token. Use when the holder itself decides not to re-enter; use
    /// [`PvDatabase::cancel_async_reentry`] to cancel a token already
    /// handed to a timer / notify task.
    pub fn cancel(self) {
        self.generation.fetch_add(1, Ordering::AcqRel);
    }

    /// A read-only view of [`Self::is_current`] for a party that does not
    /// own the token.
    pub(crate) fn watch(&self) -> TokenWatch {
        TokenWatch {
            generation: self.generation.clone(),
            epoch: self.epoch,
        }
    }

    /// Fire the continuation: if still current, re-enter the record's
    /// `process()`, through the re-entry `ProcessCallback` shares. A stale
    /// (superseded / cancelled) token is a no-op. Consumes the token so it
    /// cannot fire twice.
    pub async fn fire(self, db: &PvDatabase) -> CaResult<()> {
        db.reenter_if_current(
            ProcessTarget::Name(&self.name),
            &self.generation,
            self.epoch,
        )
    }
}

/// A record's preallocated `epicsCallback` for C
/// `callbackRequestProcessCallback` (`callback.c:397-402`): queuing it re-enters
/// the record's `process()` on a callback band, under the record's lock set
/// (`ProcessCallback`, `:379-387`), allocating nothing per request.
///
/// Owned by the record support that completes asynchronously, as C's lives in
/// the record's private structure (`asynRecord.c:227`), and built once with
/// [`AsyncDbHandle::process_callback`]. Each run supersedes the record's
/// outstanding [`AsyncToken`]s, as minting one and firing it would.
#[derive(Clone)]
pub struct ProcessCallback(Arc<crate::runtime::background::CallbackCell<ProcessReentry>>);

impl ProcessCallback {
    /// C `callbackRequestProcessCallback(&cb, priority, prec)`, never refused
    /// for a full band. A request while one is queued is taken by that one.
    /// One made once the database's scan has stopped never runs, as C's
    /// after `callbackStop`.
    pub fn request(&self, priority: crate::runtime::task::CallbackPriority) {
        if admits_cell_request(&self.0.body().db) {
            // `Err` is only `NotInit`, which the band has logged.
            let _ = crate::runtime::task::request_cell(priority, &self.0);
        }
    }

    /// C `ProcessCallback`'s body on the calling thread (`callback.c:379-387`):
    /// the record's `process()` under its lock set, for a callback that has
    /// more to do once it returns (StreamEpics.cc `recordProcessCallback`
    /// restarts an I/O Intr protocol). The caller holds no lock set.
    pub fn process_now(&self) {
        use crate::runtime::background::CallbackBody;
        self.0.body().run();
    }
}

/// The body of a [`ProcessCallback`].
struct ProcessReentry {
    db: std::sync::Weak<super::PvDatabaseInner>,
    name: RecordName,
}

impl crate::runtime::background::CallbackBody for ProcessReentry {
    fn run(&self) {
        let Some(inner) = self.db.upgrade() else {
            return;
        };
        let db = PvDatabase { inner };
        let Some(rec) = db.get_record_no_resolve(&self.name) else {
            return;
        };
        let generation = rec.read().reprocess_generation.clone();
        let epoch = PvDatabase::advance_generation(&generation);
        let _ = db.reenter_if_current(
            ProcessTarget::Resolved(&self.name, &rec),
            &generation,
            epoch,
        );
    }
}

/// A record's `PRIO`, one per record and shared by everything that requests
/// a callback for it, read at request time without the record lock as C
/// reads `prec->prio` in `callbackRequestProcessCallback`. Only
/// `RecordInstance::set_prio` stores here, beside `common.prio`.
#[derive(Clone, Default, Debug)]
pub struct RecordBand(Arc<std::sync::atomic::AtomicI16>);

impl RecordBand {
    pub(crate) fn new(prio: i16) -> Self {
        Self(Arc::new(std::sync::atomic::AtomicI16::new(prio)))
    }

    pub(crate) fn set(&self, prio: i16) {
        self.0.store(prio, std::sync::atomic::Ordering::Relaxed);
    }

    /// `PRIO` now.
    pub fn prio(&self) -> i16 {
        self.0.load(std::sync::atomic::Ordering::Relaxed)
    }

    /// The band `PRIO` selects now.
    pub fn priority(&self) -> crate::runtime::task::CallbackPriority {
        crate::runtime::task::CallbackPriority::from_record_prio(self.prio())
    }
}

/// The completion of an asynchronous device read or write: C devAsyn's
/// `callbackRequestProcessCallback(&pPvt->processCallback, pr->prio, pr)` from
/// the port thread once the driver call ran, which re-enters the record's
/// `process()` on a callback band to end the cycle (devAsynFloat64.c:351,
/// devAsynInt32.c:582).
///
/// One per record, built at `add_loaded_record` as C's `processCallback` sits
/// in `devPvt` from init, so no request allocates; a write's outcome rides in
/// it to the completing pass as `pPvt->result.status` does, a read's stays
/// with the device support that ran it.
#[derive(Clone)]
pub struct DeviceDone(Arc<crate::runtime::background::QueueCell<DeviceReentry>>);

impl DeviceDone {
    /// The cell for `record` of `db`, on the band its `PRIO` selects.
    pub fn new(db: &PvDatabase, record: &crate::server::record::RecordInstance) -> Self {
        Self::with_db(
            Arc::downgrade(&db.inner),
            record.name.clone(),
            record.band.clone(),
            record.reprocess_generation.clone(),
        )
    }

    /// A cell no database owns, whose completion runs nothing: the
    /// `RecordInstance` default until `add_loaded_record` installs its own.
    pub(crate) fn detached(band: RecordBand) -> Self {
        Self::with_db(
            std::sync::Weak::new(),
            RecordName::from(&b""[..]),
            band,
            Arc::default(),
        )
    }

    fn with_db(
        db: std::sync::Weak<super::PvDatabaseInner>,
        name: RecordName,
        band: RecordBand,
        generation: Arc<AtomicU64>,
    ) -> Self {
        DeviceDone(crate::runtime::background::QueueTurns::cell(
            DeviceReentry {
                db,
                name,
                band,
                generation,
                epoch: AtomicU64::new(0),
                owed: std::sync::Mutex::new(Owed::default()),
                pending: std::sync::atomic::AtomicUsize::new(0),
            },
        ))
    }

    /// The record's band, read without the record lock as C's
    /// `callbackRequestProcessCallback` reads `pr->prio` on the port thread.
    pub fn priority(&self) -> crate::runtime::task::CallbackPriority {
        self.0.body().band.priority()
    }

    /// The database this record's completion re-enters.
    pub(crate) fn database(&self) -> AsyncDbHandle {
        AsyncDbHandle {
            inner: self.0.body().db.clone(),
        }
    }

    /// Queue the pass that completes an asynchronous write on `priority`,
    /// never refused for a full band. The write's alarm is the device's own,
    /// read through `last_alarm` on that pass. A request once the scan has
    /// stopped runs nothing, as [`ProcessCallback::request`]'s.
    pub fn complete(&self, priority: crate::runtime::task::CallbackPriority) {
        self.owe(priority, Completion::Write);
    }

    /// [`Self::complete`] for the put `writeValue` made through OUT: C
    /// `dbLinkAsyncComplete` (dbLink.c:450-457).
    pub(crate) fn complete_put(&self, priority: crate::runtime::task::CallbackPriority) {
        self.owe(priority, Completion::Put);
    }

    /// [`Self::complete`] on the record's band `delay` from now: C
    /// `callbackRequestProcessCallbackDelayed(prec->simpvt, prec->prio, prec,
    /// prec->sdly)`, the SDLY defer of an output's `writeValue`
    /// (`aoRecord.c:585`).
    pub(crate) fn complete_after(&self, delay: std::time::Duration) {
        let done = self.clone();
        // The task is C's ProcessCallback, so it runs the pass itself.
        self.database()
            .spawn_callback_after(self.priority(), delay, async move {
                done.complete_now();
            });
    }

    /// Queue the pass that ends a [`ReadStart::Pending`](crate::server::device_support::ReadStart::Pending)
    /// read on `priority`: the record's `process()` again with PACT set, whose
    /// [`DeviceSupport::read`](crate::server::device_support::DeviceSupport::read)
    /// applies what the device read. Never refused for a full band; a request
    /// once the scan has stopped runs nothing, as [`ProcessCallback::request`]'s.
    pub fn reprocess(&self, priority: crate::runtime::task::CallbackPriority) {
        self.owe(priority, Completion::Read);
    }

    /// One pass per request, in order, as C's asyn callback processes the
    /// record once per callback (devMcaAsyn.c:357-382). Only the first pass
    /// owed to an idle cell requests a run, and a run that leaves some owed
    /// requests the next: one at a time, as C runs them on the port thread,
    /// however many workers the band has.
    fn owe(&self, priority: crate::runtime::task::CallbackPriority, completion: Completion) {
        let body = self.0.body();
        // Judged before it is owed: the runs take what they find owed,
        // admitted or not.
        if admits_cell_request(&body.db) && self.push(completion) {
            if crate::runtime::task::request_cell(priority, &self.0).is_err() {
                crate::runtime::background::QueueBody::refused(&**body);
            }
        }
    }

    /// [`Self::complete`] on the calling thread, for a callback that runs
    /// the record's `process()` itself before it goes on (StreamEpics.cc
    /// `recordProcessCallback`). The caller holds no lock set. A pass owed
    /// already leaves this one to a run after its own, on the record's band.
    pub fn complete_now(&self) {
        use crate::runtime::background::CallbackBody;
        if self.push(Completion::Write) {
            self.0.body().run();
        }
    }

    /// [`Self::reprocess`] on the calling thread: C devMcaAsyn's port-thread
    /// callback, which runs `dbScanLock; process; dbScanUnlock` itself
    /// (devMcaAsyn.c:359-361, :381-383) and so never meets a full band. The
    /// caller holds no lock set. A pass owed already leaves this one to a run
    /// after its own, on the record's band.
    pub fn reprocess_now(&self) {
        use crate::runtime::background::CallbackBody;
        if self.push(Completion::Read) {
            self.0.body().run();
        }
    }

    /// Owe `completion`; true when the cell was idle, so the caller owns
    /// the run that takes it.
    fn push(&self, completion: Completion) -> bool {
        let body = self.0.body();
        let mut owed = body.owed.lock().unwrap();
        owed.push(completion);
        body.pending.fetch_add(1, Ordering::AcqRel) == 0
    }

    /// [`Self::reprocess`] at the record's band for the re-entry `epoch`
    /// names, for a completion that minted its own [`AsyncToken`].
    pub(crate) fn reprocess_at(&self, epoch: u64) {
        self.0.body().epoch.store(epoch, Ordering::Release);
        self.reprocess(self.priority());
    }
}

/// The passes a [`DeviceDone`] owes, oldest first, never refused: C's asyn
/// callback processes the record once per completion however many are
/// outstanding. The oldest sits apart, so the one-pass run takes it as a
/// single slot and `behind` allocates only when two are owed at once;
/// `next.is_none()` implies `behind` is empty.
struct Owed<T = Completion> {
    next: Option<T>,
    behind: std::collections::VecDeque<T>,
}

impl<T> Default for Owed<T> {
    fn default() -> Self {
        Self {
            next: None,
            behind: std::collections::VecDeque::new(),
        }
    }
}

impl<T> Owed<T> {
    fn push(&mut self, completion: T) {
        if self.next.is_none() {
            self.next = Some(completion);
        } else {
            self.behind.push_back(completion);
        }
    }

    fn pop(&mut self) -> Option<T> {
        let completion = self.next.take()?;
        self.next = self.behind.pop_front();
        Some(completion)
    }
}

/// Which pass a [`DeviceDone`] request runs.
enum Completion {
    /// The tail after an asynchronous write.
    Write,
    /// The callback of an asynchronous put through OUT.
    Put,
    /// The record's `process()` re-entered after an asynchronous read.
    Read,
}

/// What [`DeviceSupport::write_begin`](crate::server::device_support::DeviceSupport::write_begin)
/// and [`DeviceSupport::read_begin`](crate::server::device_support::DeviceSupport::read_begin)
/// are given to answer `Pending`: the record's [`DeviceDone`] and the band its
/// `PRIO` selects.
pub struct DeviceDoneSource<'a> {
    done: &'a DeviceDone,
    pact: bool,
    again: bool,
    sim_read: Option<crate::server::device_support::SimRead>,
}

impl<'a> DeviceDoneSource<'a> {
    /// Taken under the record's hold just before the device may queue: the
    /// generation now current is the one a read's completion re-enters on, so
    /// a cancel or a newer token in between makes that re-entry a no-op.
    pub fn new(done: &'a DeviceDone) -> Self {
        Self::arm(done, false)
    }

    /// [`Self::new`] for the pass a completion re-entered, which may queue
    /// again: C mca's status pass sends `mcaData` (devMcaAsyn.c:284-289).
    pub fn continuing(done: &'a DeviceDone) -> Self {
        Self::arm(done, true)
    }

    /// The ask after a [`ReadStart::Reentered`](crate::server::device_support::ReadStart::Reentered)
    /// pass, in the pass that answered it; `pact` is the record's PACT as the
    /// nested pass left it. After a
    /// [`ReadStart::ReadValue`](crate::server::device_support::ReadStart::ReadValue)
    /// answer it carries `sim_read`.
    pub fn asked_again(
        done: &'a DeviceDone,
        pact: bool,
        sim_read: Option<crate::server::device_support::SimRead>,
    ) -> Self {
        Self {
            again: true,
            sim_read,
            ..Self::arm(done, pact)
        }
    }

    fn arm(done: &'a DeviceDone, pact: bool) -> Self {
        let body = done.0.body();
        body.epoch
            .store(body.generation.load(Ordering::Acquire), Ordering::Release);
        Self {
            done,
            pact,
            again: false,
            sim_read: None,
        }
    }

    /// C `pr->pact` as the dset reads it: set on a pass a completion
    /// re-entered, where devAsyn's `if (!pr->pact) queueRequest` does not queue.
    pub fn pact(&self) -> bool {
        self.pact
    }

    /// Whether this pass already answered `Reentered` and ran that nested
    /// pass: C's code after a `send_msg` whose callback ran inline.
    pub fn again(&self) -> bool {
        self.again
    }

    /// What the record's `readValue` link half decided, on the ask after a
    /// [`ReadStart::ReadValue`](crate::server::device_support::ReadStart::ReadValue)
    /// answer.
    pub fn sim_read(&self) -> Option<&crate::server::device_support::SimRead> {
        self.sim_read.as_ref()
    }

    /// The record's band, C `pr->prio`.
    pub fn priority(&self) -> crate::runtime::task::CallbackPriority {
        self.done.priority()
    }

    /// The record's completion cell; a reference count, never an allocation.
    pub fn device_done(&self) -> DeviceDone {
        self.done.clone()
    }
}

/// The body of a [`DeviceDone`].
struct DeviceReentry {
    db: std::sync::Weak<super::PvDatabaseInner>,
    name: RecordName,
    band: RecordBand,
    /// The record's `reprocess_generation`, and its value when the request
    /// was queued.
    generation: Arc<AtomicU64>,
    epoch: AtomicU64,
    owed: std::sync::Mutex<Owed>,
    /// Passes owed and not yet run to their end, counted under `owed` after
    /// the push: nonzero is the one run that takes them.
    pending: std::sync::atomic::AtomicUsize,
}

impl crate::runtime::background::QueueBody for DeviceReentry {
    fn queued(&self) -> usize {
        self.pending.load(Ordering::Acquire)
    }

    fn serve_oldest(&self) -> Option<crate::runtime::task::CallbackPriority> {
        let db = PvDatabase {
            inner: self.db.upgrade()?,
        };
        let completion = self.owed.lock().unwrap().pop()?;
        match completion {
            Completion::Write => {
                let _ = db.complete_async_write(&self.name);
            }
            Completion::Put => db.complete_async_put(&self.name),
            Completion::Read => {
                if let Some(rec) = db.get_record_no_resolve(&self.name) {
                    let _ = db.reenter_if_current(
                        ProcessTarget::Resolved(&self.name, &rec),
                        &self.generation,
                        self.epoch.load(Ordering::Acquire),
                    );
                }
            }
        }
        // A pass owed while this one ran requested no run: it is ours to
        // serve or to request.
        (self.pending.fetch_sub(1, Ordering::AcqRel) != 1).then(|| self.band.priority())
    }

    /// The next pass owed requests afresh.
    fn refused(&self) {
        let mut owed = self.owed.lock().unwrap();
        *owed = Owed::default();
        self.pending.store(0, Ordering::Release);
    }
}

/// [`AsyncToken::is_current`], held apart from the token.
pub struct TokenWatch {
    generation: Arc<AtomicU64>,
    epoch: u64,
}

impl TokenWatch {
    pub(crate) fn is_current(&self) -> bool {
        self.generation.load(Ordering::Acquire) == self.epoch
    }
}

/// A record's delayed `CALLBACK`s, one [`CallbackCell`] each, built at its
/// first start: C gives every `CALLBACK` its own timer, so starting or
/// cancelling one leaves the record's others pending, and a restart keeps the
/// one timer entry (`timer.cpp:65-126`).
///
/// Each start and cancel holds the record's gate (C `dbScanLock`), as does the
/// run that asks [`CallbackCell::take_due`]; only
/// [`PvDatabase::cancel_async_reentry`] cancels without it, as C's
/// `callbackCancelDelayed` does.
///
/// [`CallbackCell`]: crate::runtime::background::CallbackCell
/// [`CallbackCell::take_due`]: crate::runtime::background::CallbackCell::take_due
#[derive(Default)]
pub(crate) struct DelayedCallbackTimers(std::sync::OnceLock<Box<RecordTimers>>);

type TimerCell<B> = Arc<crate::runtime::background::CallbackCell<B>>;

#[derive(Default)]
struct RecordTimers {
    callbacks: [std::sync::OnceLock<TimerCell<CallbackTimer>>; DelayedCallback::COUNT],
    reentry: std::sync::OnceLock<TimerCell<ReentryTimer>>,
    watchdog: std::sync::OnceLock<TimerCell<WatchdogTimer>>,
}

impl DelayedCallbackTimers {
    fn timers(&self) -> &RecordTimers {
        self.0.get_or_init(Default::default)
    }

    fn callback_cell(&self, callback: DelayedCallback) -> Option<&TimerCell<CallbackTimer>> {
        self.0.get()?.callbacks[callback.index()].get()
    }

    fn reentry_cell(&self) -> Option<&TimerCell<ReentryTimer>> {
        self.0.get()?.reentry.get()
    }

    fn watchdog_cell(&self) -> Option<&TimerCell<WatchdogTimer>> {
        self.0.get()?.watchdog.get()
    }

    /// C `epicsTimerCancel` on one `CALLBACK`.
    fn cancel(&self, callback: DelayedCallback) {
        if let Some(cell) = self.callback_cell(callback) {
            cell.cancel();
        }
    }
}

/// Start one of a record's [`DelayedCallbackTimers`] cells. C starts a
/// record's timers only after `iocBuild`'s `callbackInit` (`iocInit.c:152`);
/// a database no build ran on processes records too, so this arms bands still
/// in `cbInit`, as the I/O Intr pump does, or the fire would be refused.
fn start_timer<B: crate::runtime::background::CallbackBody>(
    priority: crate::runtime::task::CallbackPriority,
    delay: std::time::Duration,
    cell: &TimerCell<B>,
) {
    crate::runtime::task::background_arm();
    crate::runtime::task::start_cell_background(priority, delay, cell);
}

/// The record a [`DelayedCallbackTimers`] cell runs on, held by name and the
/// database weakly, as [`ProcessReentry`] holds it.
struct TimerTarget {
    db: std::sync::Weak<super::PvDatabaseInner>,
    name: RecordName,
}

impl TimerTarget {
    fn new(db: &PvDatabase, name: &[u8]) -> Self {
        Self {
            db: Arc::downgrade(&db.inner),
            name: RecordName::from(name),
        }
    }

    /// `due` in one hold of the record's gate, if `body`'s cell is still the
    /// record's and the fire that requested this run is still due.
    fn run_due<B: crate::runtime::background::CallbackBody>(
        &self,
        body: &B,
        cell_of: impl FnOnce(&DelayedCallbackTimers) -> Option<&TimerCell<B>>,
        due: impl FnOnce(&PvDatabase, InFrame<'_>, &TimerCell<B>),
    ) {
        let Some(inner) = self.db.upgrade() else {
            return;
        };
        let db = PvDatabase { inner };
        let Some(rec) = db.get_record_no_resolve(&self.name) else {
            return;
        };
        let gate = FrameGate::Taken(db.lock_instance(&rec));
        let frame = gate.frame(&rec);
        let cell = cell_of(frame.read().delayed_callbacks())
            .filter(|cell| std::ptr::eq(cell.body(), body))
            .cloned();
        if let Some(cell) = cell.filter(|cell| cell.take_due()) {
            due(&db, frame, &cell);
        }
    }
}

/// The body of a [`DelayedCallback`]'s cell: `boRecord.c::myCallbackFunc`
/// and its kin.
struct CallbackTimer {
    target: TimerTarget,
    callback: DelayedCallback,
}

impl crate::runtime::background::CallbackBody for CallbackTimer {
    fn admits(&self) -> bool {
        admits_cell_request(&self.target.db)
    }

    fn run(&self) {
        let callback = self.callback;
        self.target.run_due(
            self,
            |timers| timers.callback_cell(callback),
            |db, frame, cell| {
                if let Some(again) = db.delayed_callback_in(&self.target.name, frame, callback) {
                    let prio = frame.read().common.callback_priority();
                    start_timer(prio, again, cell);
                }
            },
        );
    }
}

/// The body of the record's re-entry cell, which
/// [`PvDatabase::schedule_delayed_reprocess`] and
/// [`PvDatabase::schedule_value_put`] start. They share
/// `reprocess_generation`, so they share one cell.
struct ReentryTimer {
    target: TimerTarget,
    /// The `reprocess_generation` epoch the last start minted.
    epoch: AtomicU64,
    /// Whether the last start was [`PvDatabase::schedule_value_put`]'s.
    value_put: std::sync::atomic::AtomicBool,
}

impl crate::runtime::background::CallbackBody for ReentryTimer {
    fn admits(&self) -> bool {
        admits_cell_request(&self.target.db)
    }

    fn run(&self) {
        self.target
            .run_due(self, DelayedCallbackTimers::reentry_cell, |db, frame, _| {
                let current = frame.read().reprocess_generation.load(Ordering::Acquire);
                // A token minted, or a cancel, since the start supersedes it.
                if current != self.epoch.load(Ordering::Relaxed) {
                    return;
                }
                let name = &self.target.name;
                if self.value_put.load(Ordering::Relaxed) {
                    db.value_put_in(name, frame, &mut ProcStack::new());
                } else {
                    let target = ProcessTarget::Resolved(name, frame.unframed());
                    let _ = db.run_process_frame(target, &mut ProcStack::new(), false, true, false);
                }
            });
    }
}

/// The body of the record's monitor watchdog cell:
/// `histogramRecord.c::wdogCallback` (`:102-124`).
struct WatchdogTimer {
    target: TimerTarget,
}

impl crate::runtime::background::CallbackBody for WatchdogTimer {
    fn admits(&self) -> bool {
        admits_cell_request(&self.target.db)
    }

    fn run(&self) {
        self.target.run_due(
            self,
            DelayedCallbackTimers::watchdog_cell,
            |db, frame, cell| {
                db.watchdog_tick_in(frame);
                // C: `if (prec->sdel > 0)` restarts the timer.
                if let Some(interval) = frame.read().record.watchdog_interval() {
                    let prio = crate::runtime::task::CallbackPriority::Low;
                    start_timer(prio, interval, cell);
                }
            },
        );
    }
}

/// [`CallbackRequests::verdict`]: no wake since the last poll.
const UNJUDGED: u8 = 0;
/// A wake made while the scan facility had not stopped.
const ADMITTED: u8 = 1;
/// Wakes all made once it had.
const REFUSED: u8 = 2;

/// The waker a [`PvDatabase::spawn_callback_after`] task polls its body with:
/// each wake is that body's next `callbackRequest`, judged as it is made.
struct CallbackRequests {
    scan: Arc<crate::server::scan::ScanControl>,
    /// The judgement of the wakes since the last poll; one admitted wake
    /// outweighs any refused one.
    verdict: std::sync::atomic::AtomicU8,
    /// The runtime task's own waker, as of its last poll.
    outer: std::sync::Mutex<Option<std::task::Waker>>,
}

impl CallbackRequests {
    /// Track `outer` and take the verdict that brought this poll.
    fn next_poll(&self, outer: &std::task::Waker) -> u8 {
        let mut held = self.outer.lock().unwrap();
        if !held.as_ref().is_some_and(|w| w.will_wake(outer)) {
            *held = Some(outer.clone());
        }
        drop(held);
        self.verdict.swap(UNJUDGED, Ordering::AcqRel)
    }
}

impl std::task::Wake for CallbackRequests {
    fn wake(self: Arc<Self>) {
        self.wake_by_ref();
    }

    fn wake_by_ref(self: &Arc<Self>) {
        if !admits_callback_request(&self.scan) {
            let _ = self.verdict.compare_exchange(
                UNJUDGED,
                REFUSED,
                Ordering::AcqRel,
                Ordering::Acquire,
            );
        } else {
            self.verdict.store(ADMITTED, Ordering::Release);
        }
        let outer = self.outer.lock().unwrap().clone();
        if let Some(outer) = outer {
            outer.wake();
        }
    }
}

/// Whether a `callbackRequest` made now runs: not once the scan facility has
/// stopped, as C `iocShutdown` runs `callbackStop` right after `scanStop`
/// (iocInit.c:733-735). Judged once, when the request is made: what it
/// admits runs to its end, as `callbackTask` empties its ring before it
/// rereads `shutdown` (callback.c:210-235).
fn admits_callback_request(scan: &crate::server::scan::ScanControl) -> bool {
    !scan.is_exiting()
}

/// [`admits_callback_request`] for the database a callback cell holds: a
/// request that outlives it is refused.
fn admits_cell_request(db: &std::sync::Weak<super::PvDatabaseInner>) -> bool {
    db.upgrade()
        .is_some_and(|inner| admits_callback_request(&inner.scan_ctl))
}

/// What a SoftCallback input dset's `getCallback` reads off the notified
/// target (`devAiSoftCallback.c:63-79`), held in its devPvt until the
/// re-entry applies it.
pub(crate) struct NotifiedRead {
    raw: Option<EpicsValue>,
    alarm: Option<super::links::SourceAlarm>,
    render: Option<crate::server::record::record_instance::SourceRender>,
    time: Option<crate::types::WallTime>,
}

impl std::fmt::Debug for NotifiedRead {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("NotifiedRead")
            .field("raw", &self.raw)
            .field("time", &self.time)
            .finish_non_exhaustive()
    }
}

/// How an out-of-band poster treats one field: C's record code writes a
/// field and then decides per field whether to `db_post_events` it.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum PostRule {
    /// Write and post.
    Always,
    /// Write and post only if the value differs from the held one; an
    /// equal value is neither written nor posted.
    OnChange,
    /// Write, never post.
    Silent,
    /// Neither write nor post.
    Skip,
}

/// One field of an out-of-band post. A bare `(field, value)` posts
/// [`PostRule::Always`].
pub trait PostItem {
    fn field(&self) -> &str;
    fn value(&self) -> &EpicsValue;
    fn rule(&self) -> PostRule;
    fn into_parts(self) -> (String, EpicsValue);
}

impl PostItem for (String, EpicsValue) {
    fn field(&self) -> &str {
        &self.0
    }
    fn value(&self) -> &EpicsValue {
        &self.1
    }
    fn rule(&self) -> PostRule {
        PostRule::Always
    }
    fn into_parts(self) -> (String, EpicsValue) {
        self
    }
}

impl PostItem for (String, EpicsValue, PostRule) {
    fn field(&self) -> &str {
        &self.0
    }
    fn value(&self) -> &EpicsValue {
        &self.1
    }
    fn rule(&self) -> PostRule {
        self.2
    }
    fn into_parts(self) -> (String, EpicsValue) {
        (self.0, self.1)
    }
}

/// A cycle-free handle for driving async-side database updates from
/// OUTSIDE a record's `process()` cycle.
///
/// Wraps a [`std::sync::Weak`] reference to the database: a record stashes
/// it (via [`crate::server::record::Record::set_async_context`]) without
/// creating an ownership cycle — the database owns the record, so a strong
/// `Arc<PvDatabaseInner>` stored on the record would leak the whole
/// database. Every call upgrades the `Weak` to a temporary [`PvDatabase`];
/// once the last strong owner drops, the upgrade fails and the call is a
/// no-op (nothing is stranded).
///
/// This is the out-of-band counterpart to the in-band re-entry
/// [`crate::server::record::ProcessAction`]s: a driver / callback thread
/// (asyn TRACE post, AQR cancel, motor intermediate readback) holds the
/// handle and pushes field updates or wires a completion-driven re-entry
/// without going through `process()`. It exposes exactly the c401e2f0
/// PACT primitive surface, each call guarded by the live-database check.
#[derive(Clone)]
pub struct AsyncDbHandle {
    inner: std::sync::Weak<super::PvDatabaseInner>,
}

/// A name whose value is read again and again, and what it resolved to: C's
/// `dbNameToAddr` once and a `dbGet` per read. Made by
/// [`AsyncDbHandle::db_get_addr`]; it resolves at the first read, and again
/// once a record, alias or simple PV has come or gone, so each read answers
/// for what the name means then. No value is kept.
#[derive(Clone)]
pub struct DbGetAddr {
    db: AsyncDbHandle,
    name: Box<[u8]>,
    /// With the [`PvDatabase::name_revision`] it was resolved under. Weak: an
    /// address kept past the removal of what it names does not hold it.
    target: Option<(u64, WeakDbGetTarget)>,
}

impl DbGetAddr {
    /// C `dbGet(&addr, dbr_type, buf, NULL, &count, NULL)`: the value
    /// [`AsyncDbHandle::db_get`] gives, without the metadata. `None` and `own`
    /// are as there.
    pub fn get(
        &mut self,
        dbr_type: DbFieldType,
        count: usize,
        own: Option<OwnRecord<'_>>,
    ) -> Option<EpicsValue> {
        let db = self.db.db()?;
        let revision = db.name_revision();
        let target = (self.target.take())
            .filter(|(at, _)| *at == revision)
            // One that has gone since: the name may have another by now.
            .and_then(|(_, target)| target.upgrade())
            .or_else(|| db.db_get_target(&self.name))?;
        let value = db.db_get_value(&target, dbr_type, count, own);
        self.target = Some((revision, target.downgrade()));
        value
    }
}

/// C `DBADDR`, what [`AsyncDbHandle::name_to_dbaddr`] resolves a name to.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DbAddr {
    /// The record's registered name, an alias resolved: `precord`.
    pub record: RecordName,
    /// The field as the record type declares it: `pfldDes->name`.
    pub field: String,
    /// `field_type`, after `cvt_dbaddr` and the `$` modifier: the `dbfType`
    /// itself, so a menu is `DBF_MENU`, a link `DBF_INLINK`/`OUTLINK`/`FWDLINK`
    /// and `TIME` `DBF_NOACCESS`.
    pub field_type: crate::types::DbfCode,
    /// `no_elements`.
    pub no_elements: u32,
    /// The name carried `$`: `dbr_field_type` is `DBR_CHAR`, and the field
    /// is read and put as its characters (`dbAccess.c:681-701`).
    pub char_view: bool,
}

impl DbAddr {
    /// The field part a by-name read or put takes this address by.
    pub fn field_part(&self) -> std::borrow::Cow<'_, str> {
        if self.char_view {
            format!("{}$", self.field).into()
        } else {
            self.field.as_str().into()
        }
    }
}

/// A record its device support holds, as C device support holds its record
/// under `dbScanLock` in a bus callback or a dset call: the record lent one
/// access at a time ([`Self::with`]), so that the puts and processes the
/// device makes from inside the hold dispatch their links as a DB link's
/// write in the record's own cycle does, and answer with their status.
pub struct HeldInstance<'a> {
    db: &'a PvDatabase,
    rec: InFrame<'a>,
    visited: std::cell::RefCell<&'a mut ProcStack>,
    hold: Hold,
}

/// Whose hold a [`HeldInstance`] is, which decides where a link field's
/// `dbPutField` is made.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Hold {
    /// A dset call's, which C makes under `dbScanLock`: in the hold.
    DsetCall,
    /// A bus, timer or `exec` entry's ([`AsyncDbHandle::with_held`]), which
    /// C makes holding no lock: by the caller, once the hold is down.
    Entry,
}

/// [`HeldInstance::db_put_field`]'s answer.
#[must_use = "an unheld link put is the caller's to make"]
#[derive(Debug)]
pub enum FieldPut {
    /// The `dbPutField`'s status.
    Done(DbResult),
    /// A link field's, from an entry's hold, past the refusals C makes
    /// before any lock: the caller makes the rest holding no set
    /// ([`AsyncDbHandle::put_unheld`]), and has its status from that.
    Unheld(super::field_io::UnheldLinkPut),
}

impl<'a> HeldInstance<'a> {
    /// A dset call's hold, the record's device out for the call: marked on
    /// the record until the hold drops, so a driver callback reaching it
    /// from inside the call is owed rather than run
    /// ([`AsyncDbHandle::run_io_intr_callback_with`]).
    pub(crate) fn new(db: &'a PvDatabase, rec: InFrame<'a>, visited: &'a mut ProcStack) -> Self {
        rec.unframed().lend_to_dset();
        Self {
            db,
            rec,
            visited: std::cell::RefCell::new(visited),
            hold: Hold::DsetCall,
        }
    }

    fn entry(db: &'a PvDatabase, rec: InFrame<'a>, visited: &'a mut ProcStack) -> Self {
        Self {
            db,
            rec,
            visited: std::cell::RefCell::new(visited),
            hold: Hold::Entry,
        }
    }

    /// The record and its `dbCommon`, borrowed for `f` alone.
    ///
    /// # Panics
    ///
    /// If `f` puts or processes through this hold: the record would be
    /// written while borrowed.
    pub fn with<R>(
        &self,
        f: impl FnOnce(
            &mut dyn crate::server::record::Record,
            &mut crate::server::record::CommonFields,
        ) -> R,
    ) -> R {
        let mut instance = self.rec.write();
        let instance = &mut *instance;
        f(&mut *instance.record, &mut instance.common)
    }

    /// The record, and the [`OwnFrame`] the hold lends its code, for `f`
    /// alone.
    ///
    /// # Panics
    ///
    /// As [`Self::with`].
    pub fn with_own<R>(
        &self,
        f: impl FnOnce(&mut dyn crate::server::record::Record, OwnFrame<'_>) -> R,
    ) -> R {
        let mut instance = self.rec.write();
        let (record, own) = instance.split_own();
        f(record, own)
    }

    /// [`Self::with`] with the record's bound device as well; `None` when
    /// none is bound, as inside a dset call, which has it out.
    ///
    /// # Panics
    ///
    /// As [`Self::with`].
    pub fn with_device<R>(
        &self,
        f: impl FnOnce(
            &mut dyn crate::server::record::Record,
            &mut crate::server::record::CommonFields,
            &mut dyn crate::server::device_support::DeviceSupport,
        ) -> R,
    ) -> Option<R> {
        let mut instance = self.rec.write();
        let instance = &mut *instance;
        let dev = instance.device.here_mut()?;
        Some(f(&mut *instance.record, &mut instance.common, dev))
    }

    /// C `recGblGetTimeStamp` from a dset call: the time of the record's TSEL,
    /// read here, or of its TSE. Returned rather than stored: the record's
    /// own stamp, later in the pass, reads both again as C's does, and takes
    /// `timeLast` from the TIME it finds.
    pub fn time_stamp(&self) -> crate::types::WallTime {
        let tsel = self.db.read_tsel(self.rec, &mut self.visited.borrow_mut());
        tsel.time(&self.rec.read().common)
    }

    /// [`PvDatabase::post_property`] on this record, inside the hold: C's
    /// `setEnums` and its `db_post_events(DBE_PROPERTY)` from an enum
    /// callback (devAsynInt32.c:712-766).
    pub fn put_property(
        &self,
        post: crate::server::device_support::PropertyPost,
    ) -> CaResult<Vec<String>> {
        let mut links = self.db.posted_links(
            self.rec.unframed(),
            post.writes.iter().map(|(f, v)| (f.as_str(), v)),
        );
        self.db
            .store_property(&mut self.rec.write(), post, &mut links)
    }

    /// C `dbPut(&addr, ...)`: this record's field or another's, the record
    /// not processed.
    pub fn db_put(&self, addr: &DbAddr, value: EpicsValue) -> DbResult {
        let (record, field) = (addr.record.as_bytes(), addr.field_part());
        self.on_the_chain(|visited| self.db.put_from_held(record, &field, value, false, visited))
    }

    /// C `dbPutLink(&prec->link, ...)` on this record's own link field, whose
    /// failure raises LINK_ALARM on it. An unset link takes the value and
    /// does nothing, as a CONSTANT one does in C.
    pub fn put_link(&self, link_field: &'static str, value: EpicsValue) -> DbResult {
        let visited = &mut **self.visited.borrow_mut();
        self.db
            .put_stored_link(self.rec, link_field, &value, None, visited)
    }

    /// C `dbPutField(&addr, ...)`: [`Self::db_put`] past `dbPutField`'s
    /// DISP refusal, then the record processed when the field is its `PROC`
    /// or a process-passive field of a Passive record. A link field is
    /// relinked as `dbPutFieldLink` relinks it, and nothing processed; from
    /// an entry's hold, by the caller ([`FieldPut::Unheld`]).
    pub fn db_put_field(&self, addr: &DbAddr, value: EpicsValue) -> FieldPut {
        let record = addr.record.as_bytes();
        let field = addr.field_part();
        if self.hold == Hold::Entry
            && let Some((name, rec, field)) = self.db.link_field(record, &field)
        {
            return match self.db.unheld_link_put(&rec, name, &field, value) {
                Ok(put) => FieldPut::Unheld(put),
                Err(e) => FieldPut::Done(Err(DbStatus::of_error(&e))),
            };
        }
        FieldPut::Done(
            self.on_the_chain(|visited| {
                self.db.put_from_held(record, &field, value, true, visited)
            }),
        )
    }

    /// C `dbProcess(precord)`.
    pub fn db_process(&self, record: impl AsRef<[u8]>) -> DbResult {
        self.on_the_chain(|visited| self.db.process_from_held(record.as_ref(), visited))
    }

    fn on_the_chain<R>(&self, f: impl FnOnce(&mut ProcStack) -> R) -> R {
        let visited = &mut **self.visited.borrow_mut();
        let r = f(visited);
        visited.comes_to(self.rec.unframed());
        r
    }

    /// C `recGblFwdLink(precord)` on the held record outside a process, as
    /// swait's `notifyCallback` calls it (swaitRecord.c:378-386): the
    /// forward link, the RPRO restart, the PUTF clear and the put-notify
    /// completion with its restart check that a cycle's tail makes.
    pub fn fwd_link(&self) {
        let name = self.rec.unframed().name().as_bytes();
        let visited = &mut **self.visited.borrow_mut();
        let goes_on = visited.is_empty();
        if goes_on {
            visited.begin_run(self.rec, true);
        }
        self.db.rec_gbl_fwd_link_in(name, self.rec, visited);
        if goes_on {
            visited.end_run(self.rec);
        }
    }
}

impl Drop for HeldInstance<'_> {
    fn drop(&mut self) {
        if self.hold == Hold::DsetCall {
            self.rec.unframed().return_from_dset();
        }
    }
}

/// A record its device support initialises, held a step at a time
/// ([`Self::held`]) so that between the steps it can join the records it
/// will put to from inside its hold ([`Self::set_lock_partners`]).
pub struct InitHold<'a> {
    db: &'a PvDatabase,
    rec: &'a Arc<RecordCell>,
}

impl<'a> InitHold<'a> {
    pub(crate) fn new(db: &'a PvDatabase, rec: &'a Arc<RecordCell>) -> Self {
        Self { db, rec }
    }

    /// `f` run with the record's set taken, and the marks it left posted
    /// under the same hold.
    pub fn held<R>(&mut self, f: impl FnOnce(&HeldInstance<'_>) -> R) -> R {
        let gate = FrameGate::of_instance(self.db, self.rec);
        let frame = gate.frame(self.rec);
        let mut visited = ProcStack::of_hold(frame);
        let r = f(&HeldInstance::new(self.db, frame, &mut visited));
        visited.end_hold(frame);
        super::field_io::emit_cycle_posts(&mut frame.write());
        r
    }

    /// Put the record behind one lock set with each of `partners`, as a DB
    /// link to it would, in place of the partners declared before. The
    /// relink takes their sets, which under the record's would be out of id
    /// order; `&mut self`, as [`Self::held`] borrows, keeps it out of a hold.
    pub fn set_lock_partners(&mut self, partners: impl IntoIterator<Item = RecordName>) {
        self.db.set_lock_partners(self.rec.name(), partners);
    }
}

fn hold_for<R>(
    db: &PvDatabase,
    rec: &Arc<RecordCell>,
    f: impl FnOnce(&HeldInstance<'_>) -> R,
) -> R {
    let gate = FrameGate::of_instance(db, rec);
    let frame = gate.frame(rec);
    let mut visited = ProcStack::of_hold(frame);
    let r = f(&HeldInstance::entry(db, frame, &mut visited));
    visited.end_hold(frame);
    super::field_io::emit_cycle_posts(&mut frame.write());
    r
}

impl AsyncDbHandle {
    /// Upgrade to a temporary owning [`PvDatabase`], or `None` if the
    /// database has been dropped.
    fn db(&self) -> Option<PvDatabase> {
        self.inner.upgrade().map(|inner| PvDatabase { inner })
    }

    /// The client of `set` is gone; see [`PvDatabase::cancel_notify`].
    pub(crate) fn cancel_notify(&self, set: &NotifyWaitSet) {
        if let Some(db) = self.db() {
            db.cancel_notify(set);
        }
    }

    /// True while the backing database is still alive.
    pub fn is_alive(&self) -> bool {
        self.inner.strong_count() > 0
    }

    /// C's `interruptAccept`, this database's: its scan facility runs.
    pub fn interrupt_accept(&self) -> bool {
        self.db().is_some_and(|db| db.scan_control().is_running())
    }

    /// C `callbackRequest`: [`Self::spawn_callback_after`] with no delay.
    pub fn spawn_callback<F>(&self, priority: crate::runtime::task::CallbackPriority, task: F)
    where
        F: std::future::Future<Output = ()> + Send + 'static,
    {
        self.spawn_callback_after(priority, std::time::Duration::ZERO, task);
    }

    /// C `callbackRequestDelayed`: `task` on `priority`'s band `delay` from
    /// now. The delay's expiry, and each later wake of `task`, is a new
    /// request, as C record support makes one again; a request made after
    /// this database's `scanStop` does not run, and `task` ends there.
    /// Nothing runs once the database is gone.
    pub fn spawn_callback_after<F>(
        &self,
        priority: crate::runtime::task::CallbackPriority,
        delay: std::time::Duration,
        task: F,
    ) where
        F: std::future::Future<Output = ()> + Send + 'static,
    {
        if let Some(db) = self.db() {
            db.spawn_callback_after(priority, delay, task);
        }
    }

    /// C `callbackRequest` of a record or device support's own callback
    /// `cell`, judged against this database's scan as [`Self::spawn_callback`]
    /// is: whether a run of it will come. None does once the scan has
    /// stopped or the database is gone, nor before `callbackInit`; a full
    /// band never refuses it.
    pub fn request_callback<B: crate::runtime::background::CallbackBody>(
        &self,
        priority: crate::runtime::task::CallbackPriority,
        cell: &Arc<crate::runtime::background::CallbackCell<B>>,
    ) -> bool {
        admits_cell_request(&self.inner)
            && crate::runtime::task::request_cell(priority, cell).is_ok()
    }

    /// C `iocshCmd(line)` called by device support, on the calling thread:
    /// whether it returned 0. The thread holds no record and no runtime
    /// runs on it. `false`, with nothing run, once the database is gone or
    /// where it was made outside a runtime.
    pub fn iocsh_cmd(&self, line: impl AsRef<[u8]>) -> bool {
        use crate::server::iocsh::{IocShell, registry::CommandOutcome};
        let Some(db) = self.db() else {
            return false;
        };
        let Some(bridge) = db.inner.link_puts.network().cloned() else {
            return false;
        };
        let outcome = IocShell::new(Arc::new(db), bridge).iocsh_cmd(line);
        !matches!(outcome, Ok(CommandOutcome::Failed) | Err(_))
    }

    /// Whether a `callbackRequest` made now would run.
    pub fn admits_callback_request(&self) -> bool {
        self.db()
            .is_some_and(|db| admits_callback_request(db.scan_control()))
    }

    /// C `dbNameToAddr(name)` succeeding: `name` is a field this database
    /// serves. [`Self::name_to_addr`] takes no lock, so a device asks this of
    /// its own record during its `init` or `process` as of any other.
    pub fn has_pv(&self, name: impl AsRef<[u8]>) -> bool {
        self.name_to_addr(name).is_some()
    }

    /// C `dbGet(&addr, DBR_STRING, buf, 0, 0, 0)`: one element as the
    /// source renders it, cut to `MAX_STRING_SIZE`. `None` is a failed
    /// `dbGet`. Read as [`Self::db_get`] reads, `own` as for it.
    pub fn get_dbr_string(
        &self,
        name: impl AsRef<[u8]>,
        own: Option<OwnRecord<'_>>,
    ) -> Option<PvString> {
        self.db()?
            .db_get_dbr_string(name.as_ref(), own)
            .map(crate::types::codec::cap_dbr_string)
    }

    /// C `dbNameToAddr(name, &addr)` succeeding, answered with
    /// `addr.no_elements`: 1, or the capacity `cvt_dbaddr` gives an array
    /// field (`NELM`, not `NORD`). `None` is a name that does not resolve.
    ///
    /// Takes no record's lock set, as C's takes no lock: sscan resolves a PV
    /// name from `special` while it holds its own record
    /// (`sscanRecord.c:2335`), and two scans naming each other's fields at
    /// once must not each wait on the other's set.
    pub fn name_to_addr(&self, name: impl AsRef<[u8]>) -> Option<u32> {
        let name = name.as_ref();
        let db = self.db()?;
        if let Some(pv) = db.simple_pv_bytes(name) {
            return Some(pv.no_elements());
        }
        let parts = super::DbNameParts::of(name);
        let (rec, field) = (db.get_record(parts.record)?, parts.field_or_val());
        let no_elements = db.resolve_addr(&rec, field)?;
        if !parts.char_view() {
            return Some(no_elements);
        }
        db.char_addressed(&rec, field, None).map(|(_, n)| n)
    }

    /// C `dbGet(&addr, dbr_type, buf, &options, &count, NULL)` with
    /// `options = DBR_UNITS | DBR_PRECISION | DBR_GR_DOUBLE | DBR_CTRL_DOUBLE`
    /// (`sscanRecord.c:2636`): the value in `dbr_type`, at most `count`
    /// elements — its element count is C's `nRequest` on return — and the
    /// field's metadata. `None` is a failed `dbGet`: no such field, or a value
    /// `dbr_type` cannot hold.
    ///
    /// `own` is the calling record when it calls from inside its own
    /// processing, its fields read from `own`. C's `dbGet` takes no lock;
    /// another record whose lock set is held elsewhere is read by its holder
    /// as it lets the set go.
    pub fn db_get(
        &self,
        name: impl AsRef<[u8]>,
        dbr_type: crate::types::DbFieldType,
        count: usize,
        own: Option<OwnRecord<'_>>,
    ) -> Option<crate::server::snapshot::Snapshot> {
        let request = CharGet {
            dbr: dbr_type,
            count,
        };
        let mut snap = self.db()?.db_get_snapshot(name.as_ref(), request, own)?;
        snap.value = crate::types::codec::snapshot_value_as(&snap, dbr_type).ok()?;
        snap.value.truncate(count);
        Some(snap)
    }

    /// C `dbGet(&addr, dbr_type, buf, NULL, &count, NULL)`: the value of
    /// [`Self::db_get`] alone. It reads `name`'s record and no other: a field
    /// like `calc`'s `A` has its metadata from its link's target, which the
    /// caller may hold. Only a `DBR_STRING`, rendered by that metadata, needs
    /// it here too.
    pub fn db_get_value(
        &self,
        name: impl AsRef<[u8]>,
        dbr_type: crate::types::DbFieldType,
        count: usize,
        own: Option<OwnRecord<'_>>,
    ) -> Option<EpicsValue> {
        let db = self.db()?;
        let target = db.db_get_target(name.as_ref())?;
        db.db_get_value(&target, dbr_type, count, own)
    }

    /// The address of `name` for reading its value again and again.
    pub fn db_get_addr(&self, name: impl AsRef<[u8]>) -> DbGetAddr {
        DbGetAddr {
            db: self.clone(),
            name: name.as_ref().into(),
            target: None,
        }
    }

    /// C `dbNameToAddr(name, &addr)` on a record field, the `DBADDR` a
    /// device keeps to reach it later. A `DBF_NOACCESS` name (`TIME`)
    /// resolves, as in C. Takes no lock: `own` is the calling record as for
    /// [`Self::db_get`], and another record's runtime-typed field has the
    /// type settled at its init.
    pub fn name_to_dbaddr(
        &self,
        name: impl AsRef<[u8]>,
        own: Option<OwnRecord<'_>>,
    ) -> Option<DbAddr> {
        let db = self.db()?;
        let parts = super::DbNameParts::of(name.as_ref());
        let char_view = parts.char_view();
        let (record, cell) = db.lookup_record(parts.record)?;
        let field = cell.canonical_field(parts.field_or_val()).into_owned();
        let no_elements = db.resolve_addr(&cell, &field)?;
        let own = own.and_then(|own| (own.name() == record.as_bytes()).then_some(own.record()));
        let (field_type, no_elements) = if char_view {
            db.char_addressed(&cell, &field, own)?
        } else {
            (db.addressed_field_type(&cell, &field, own)?, no_elements)
        };
        Some(DbAddr {
            record,
            field,
            field_type,
            no_elements,
            char_view,
        })
    }

    /// Out-of-band field post — see [`PvDatabase::post_fields`]. Returns an
    /// empty `Vec` (no-op) if the database has been dropped.
    pub fn post_fields(
        &self,
        name: impl AsRef<[u8]>,
        fields: Vec<(String, EpicsValue)>,
    ) -> CaResult<Vec<String>> {
        let name = name.as_ref();
        match self.db() {
            Some(db) => db.post_fields(name, fields),
            None => Ok(Vec::new()),
        }
    }

    /// [`PvDatabase::post_fields_with_mask`], dropped whole unless `current` holds
    /// once the record write lock is taken — see
    /// [`PvDatabase::post_fields_with_mask_if`].
    pub(crate) fn post_fields_with_mask_if<P: PostItem>(
        &self,
        name: impl AsRef<[u8]>,
        fields: Vec<P>,
        mask: crate::server::recgbl::EventMask,
        current: impl FnOnce() -> bool,
    ) -> CaResult<Vec<String>> {
        let name = name.as_ref();
        match self.db() {
            Some(db) => db.post_fields_with_mask_if(name, fields, mask, current),
            None => Ok(Vec::new()),
        }
    }

    /// Resolve a link's target field type for the sseq link-status
    /// diagnostics — see `PvDatabase::link_target_field_type`. `None` if
    /// the link is constant / external / unresolvable, or the database is
    /// gone.
    pub fn link_target_field_type(&self, link: impl AsRef<[u8]>) -> Option<crate::types::DbfCode> {
        match self.db() {
            Some(db) => db.link_target_field_type(link.as_ref()),
            None => None,
        }
    }

    /// The `plink->type` `dbInitLink` gives `link` in this IOC as it stands:
    /// [`ParsedLink::link_type_after_init`](crate::server::record::ParsedLink::link_type_after_init)
    /// of the link `relink` leaves. `None` if the database is gone.
    pub fn link_type_after_init(
        &self,
        link: impl AsRef<[u8]>,
    ) -> Option<crate::server::record::LinkType> {
        let db = self.db()?;
        let parsed = crate::server::record::parse_link_v2(link.as_ref());
        let parsed = db.relink(&parsed).unwrap_or(parsed);
        Some(parsed.link_type())
    }

    /// [`Self::link_target_field_type`] of a link already parsed for its field.
    pub fn parsed_link_target_field_type(
        &self,
        link: &crate::server::record::ParsedLink,
    ) -> Option<crate::types::DbfCode> {
        self.db()?.parsed_link_target_field_type(link)
    }

    pub(crate) fn link_connected(&self, link: &crate::server::record::ParsedLink) -> bool {
        self.db().is_some_and(|db| db.link_connected(link))
    }

    /// `PvDatabase::db_link_answer`: `db`'s cached answer. `None` if the
    /// database is gone.
    pub(crate) fn db_link_answer(
        &self,
        db: &crate::server::record::DbLink,
    ) -> Option<crate::server::record::DbLinkAnswer> {
        Some(self.db()?.db_link_answer(db))
    }

    /// The links `record` stores in `fields`, the parses its reads take.
    /// `None` if the record or the database is gone.
    pub(crate) fn stored_links(
        &self,
        record: impl AsRef<[u8]>,
        fields: &[&str],
    ) -> Option<Vec<Option<std::sync::Arc<crate::server::record::ParsedLink>>>> {
        let rec = self.db()?.get_record(record.as_ref())?;
        let inst = rec.read();
        Some(
            fields
                .iter()
                .map(|f| inst.stored_link_shared(f).cloned())
                .collect(),
        )
    }

    /// See `PvDatabase::link_check_classified`.
    pub fn link_check_classified(
        &self,
        record: impl AsRef<[u8]>,
        recheck: Option<std::time::Duration>,
    ) {
        if let Some(db) = self.db() {
            db.link_check_classified(record.as_ref(), recheck);
        }
    }

    /// See `PvDatabase::link_check_after`.
    pub fn link_check_after(&self, record: impl AsRef<[u8]>, delay: std::time::Duration) {
        if let Some(db) = self.db() {
            db.link_check_after(record.as_ref(), delay);
        }
    }

    /// See `PvDatabase::classifies_links_at_once`.
    pub(crate) fn classifies_links_at_once(&self) -> bool {
        self.db().is_some_and(|db| db.classifies_links_at_once())
    }

    /// Schedule a record's link-status classification — see
    /// `PvDatabase::schedule_record_init`. This is the ONE owner every
    /// record's `refresh_link_status` goes through: during the LOAD phase the
    /// classification is queued for `iocInit` (so it never reads a half-built
    /// database, and its result is final when `iocInit` returns), and on a
    /// complete database it is spawned at once. Dropped, unrun, if the database
    /// is gone.
    pub fn schedule_record_init(
        &self,
        record: impl AsRef<[u8]>,
        init: impl std::future::Future<Output = ()> + Send + 'static,
    ) {
        let record = record.as_ref();
        if let Some(db) = self.db() {
            db.schedule_record_init(record, init);
        }
    }

    /// Out-of-band `dbPutField` on any record field, common fields included —
    /// see [`PvDatabase::put_pv`]. `Ok(())` (no-op) if the database has been
    /// dropped.
    ///
    /// Unlike [`Self::post_fields`] (which writes through `put_field_internal`
    /// and only posts), this is the full put path: a `SCAN` write moves the
    /// record between scan buckets and fires the `get_ioint_info` hook. C
    /// records call `dbPutField` on their own fields exactly this way — asynRecord's
    /// `cancelIOInterruptScan` does `dbPutField(&scanAddr, DBR_LONG,
    /// &passiveScan, 1)` on its own `.SCAN` (asynRecord.c:794-806).
    pub async fn put_pv(&self, name: &str, value: EpicsValue) -> CaResult<()> {
        match self.db() {
            Some(db) => db.put_pv(name, value).await,
            None => Ok(()),
        }
    }

    /// Mint an async re-entry token — see [`PvDatabase::mint_async_token`].
    /// `None` if the record is absent or the database has been dropped.
    pub fn mint_async_token(&self, name: impl AsRef<[u8]>) -> Option<AsyncToken> {
        let name = name.as_ref();
        match self.db() {
            Some(db) => db.mint_async_token(name),
            None => None,
        }
    }

    /// The [`ProcessCallback`] that re-enters `name`, built once by the
    /// record support that owns it. `name` must be canonical. Holds the
    /// database weakly, as this handle does: a run after the database or
    /// the record is gone re-enters nothing.
    pub fn process_callback(&self, name: impl AsRef<[u8]>) -> ProcessCallback {
        let name = name.as_ref();
        ProcessCallback(crate::runtime::background::CallbackCell::new(
            ProcessReentry {
                db: self.inner.clone(),
                name: RecordName::from(name),
            },
        ))
    }

    /// Cancel an outstanding async re-entry — see
    /// [`PvDatabase::cancel_async_reentry`]. No-op if the database is gone.
    pub fn cancel_async_reentry(&self, name: impl AsRef<[u8]>) {
        let name = name.as_ref();
        if let Some(db) = self.db() {
            db.cancel_async_reentry(name);
        }
    }

    /// C `scanOnce(prec)`: process `name`, the caller's own record, once,
    /// after the caller lets go of it, with no Passive gate
    /// ([`PvDatabase::scan_once`]). No-op if the database is gone.
    pub fn scan_once(&self, name: &str) {
        if let Some(db) = self.db() {
            db.scan_once(name.as_bytes());
        }
    }

    /// The CA client context the record's own channels open on
    /// ([`PvDatabase::ca_client`]).
    pub fn ca_client(&self) -> super::CaClientContext {
        super::CaClientContext::from_weak(self.inner.clone())
    }

    /// [`PvDatabase::lacks_ca_client`]; a database that is gone lacks none.
    pub(crate) fn lacks_ca_client(&self) -> bool {
        self.db().is_some_and(|db| db.lacks_ca_client())
    }

    /// Changes whenever [`Self::lacks_ca_client`] may. `None` once the
    /// database is gone.
    pub(crate) fn ca_client_changes(&self) -> Option<tokio::sync::watch::Receiver<()>> {
        Some(self.inner.upgrade()?.ca_links.network_changes())
    }

    /// The database's `recDynLink` queues and their threads. `None` once
    /// the database is gone.
    pub(crate) fn rec_dyn_links(&self) -> Option<Arc<crate::server::rec_dyn_link::RecDynLinks>> {
        let inner = self.inner.upgrade()?;
        let links = inner.rec_dyn_links.get_or_init(|| {
            Arc::new(crate::server::rec_dyn_link::RecDynLinks::new(
                self.clone(),
                inner.scan_ctl.dyn_links_gate(),
            ))
        });
        links.clone().downcast().ok()
    }

    /// For a link of a record here that device support sets up before
    /// `iocRun`: `iocRun` waits, for up to a second, until the claim is
    /// dropped. It is to cover a search or an event already told, not an
    /// event that may never come. `None` while the database runs.
    pub fn claim_start(&self) -> Option<OutstandingClaim> {
        self.inner.upgrade()?.scan_ctl.claim_start()
    }

    /// C `dbScanLock`, the record's own code, `dbScanUnlock`, from a thread
    /// that holds no record: asynRecord's `exceptCallback` (asynRecord.c:911-916).
    /// The marks `f` leaves are posted under the same hold. A no-op if the
    /// record or the database is gone.
    pub fn with_record(
        &self,
        name: impl AsRef<[u8]>,
        f: impl FnOnce(&mut dyn crate::server::record::Record),
    ) {
        let name = name.as_ref();
        let Some(db) = self.db() else {
            return;
        };
        let Some(rec) = db.get_record(name) else {
            return;
        };
        // `write` takes the record's lock set: `dbScanLock`.
        let mut instance = rec.write();
        f(&mut *instance.record);
        super::field_io::emit_cycle_posts(&mut instance);
    }

    /// [`with_record`](Self::with_record) with the record's `dbCommon` as
    /// well, for device support that reads or raises it from a driver thread
    /// (StreamEpics.cc's bus callbacks). `SCAN` and `PRIO` change only through
    /// a put. `None` if the record or the database is gone.
    pub fn with_instance<R>(
        &self,
        name: impl AsRef<[u8]>,
        f: impl FnOnce(
            &mut dyn crate::server::record::Record,
            &mut crate::server::record::CommonFields,
        ) -> R,
    ) -> Option<R> {
        let rec = self.db()?.get_record(name.as_ref())?;
        let mut instance = rec.write();
        let instance = &mut *instance;
        let r = f(&mut *instance.record, &mut instance.common);
        super::field_io::emit_cycle_posts(instance);
        Some(r)
    }

    /// C `dbCaAddLinkCallback` for the link `field` of the record holds:
    /// `listener` is told the link's value and each event after it, the ones
    /// a read of the link is served from ([`LinkEventStore::listen`]); a PVA
    /// link tells nothing. `false` if no lset serves the link, whose reads go
    /// to the record it names. Not to be called under the record's hold.
    ///
    /// [`LinkEventStore::listen`]: super::LinkEventStore::listen
    pub fn listen_link(
        &self,
        name: impl AsRef<[u8]>,
        field: &str,
        listener: super::LinkListener,
    ) -> bool {
        let Some(db) = self.db() else {
            return false;
        };
        let events = db.get_record(name.as_ref()).and_then(|rec| {
            let instance = rec.read();
            let external = db.external_view(instance.stored_link(field)?)?;
            Some(external.open.events().clone())
        });
        let Some(events) = events else {
            return false;
        };
        events.listen(listener);
        true
    }

    /// [`with_record`](Self::with_record) with the [`OwnFrame`] the hold
    /// lends the record's code: sscan's link callbacks, which read PVs that
    /// can be the scan's own fields (`sscanRecord.c:2752`). `None` if the
    /// record or the database is gone.
    pub fn with_own<R>(
        &self,
        name: impl AsRef<[u8]>,
        f: impl FnOnce(&mut dyn crate::server::record::Record, OwnFrame<'_>) -> R,
    ) -> Option<R> {
        let rec = self.db()?.get_record(name.as_ref())?;
        let mut instance = rec.write();
        let (record, own) = instance.split_own();
        let r = f(record, own);
        super::field_io::emit_cycle_posts(&mut instance);
        Some(r)
    }

    /// C `dbScanLock`, a device's callback, `dbScanUnlock`, on the driver
    /// thread that calls it, `f` carrying the driver's data in as C's
    /// callbacks carry theirs: devEtherIP's `check_ao_callback` reads the PLC
    /// tag (drvEtherIP.c:819-823, devEtherIP.c:331-436), devMotorAsyn's
    /// `asynCallback` its message (devMotorAsyn.c:717-726). The hold is
    /// [`with_held`](Self::with_held)'s; the device's posts
    /// ([`take_device_posts`](crate::server::device_support::DeviceSupport::take_device_posts))
    /// go out inside it, then `f`'s answer: `dbProcess` inside it
    /// ([`HeldInstance::db_process`]), or `scanOnce` once it is let go.
    ///
    /// Nothing runs before `finishDevSup`: devMotorAsyn locks only once its
    /// `init(after)` set `dbScanLockOK` (devMotorAsyn.c:159-162,717), and
    /// drvEtherIP's scan task starts at `initHookAfterScanInit`
    /// (drvEtherIP.c:1457). Nor once the record or the database is gone.
    /// [`IoIntrRun::Refused`](crate::server::device_support::IoIntrRun::Refused)
    /// says so, for the caller's own branch: devMotorAsyn's
    /// `else if (pmsg->command == motorPosition)` (devMotorAsyn.c:728-729).
    ///
    /// On a port without `ASYN_CANBLOCK` devMotorAsyn's `queueRequest` runs
    /// `asynCallback`, and the driver's `statusCallback` with it, inline from
    /// the dset call (devMotorAsyn.c:641, asynManager.c:1555-1584), where C's
    /// `dbScanLock` recurses. Here that thread has the record borrowed or its
    /// device out, so the callback is owed instead: run, in arrival order,
    /// when the dset call returns, and at the latest before the record's set
    /// is let go. An asyn output's readback is not such a callback: devAsynInt32
    /// rings it and processes the record later on a callback thread
    /// (devAsynInt32.c:580-640), asyn-rs's pump through
    /// [`PvDatabase::process_record_readback`].
    pub fn run_io_intr_callback_with(
        &self,
        name: impl AsRef<[u8]>,
        f: impl FnOnce(&HeldInstance<'_>) -> crate::server::device_support::IoIntrAction
        + Send
        + 'static,
    ) -> crate::server::device_support::IoIntrRun {
        let db = self.db();
        match db.as_ref().and_then(|db| db.get_record(name.as_ref())) {
            Some(rec) => self.run_io_intr_callback_on(rec, f),
            None => crate::server::device_support::IoIntrRun::Refused,
        }
    }

    fn run_io_intr_callback_on(
        &self,
        rec: Arc<RecordCell>,
        f: impl FnOnce(&HeldInstance<'_>) -> crate::server::device_support::IoIntrAction
        + Send
        + 'static,
    ) -> crate::server::device_support::IoIntrRun {
        use crate::server::device_support::{IoIntrAction, IoIntrRun};
        let Some(db) = self.db() else {
            return IoIntrRun::Refused;
        };
        if !db.scan_control().dev_sup_gate().is_open() {
            return IoIntrRun::Refused;
        }
        if rec.busy_on_this_thread() {
            let (handle, own) = (self.clone(), rec.clone());
            super::owe_callback(
                &rec,
                Box::new(move || {
                    let _ = handle.run_io_intr_callback_on(own, f);
                }),
            );
            return IoIntrRun::Owed;
        }
        let asks_behind = hold_for(&db, &rec, |held| {
            let action = f(held);
            {
                let mut instance = held.rec.write();
                let posts = instance
                    .device
                    .here_mut()
                    .map(|dev| dev.take_device_posts())
                    .unwrap_or_default();
                instance.post_device_values(posts);
            }
            match action {
                IoIntrAction::Process => {
                    let _ = held.db_process(rec.name());
                    None
                }
                // An event of its own: behind what `f` put, not behind the
                // chains that came to the record.
                IoIntrAction::ScanOnce => Some(held.visited.borrow().puts().clone()),
                IoIntrAction::Skip => None,
            }
        });
        if let Some(puts) = asks_behind {
            db.scan_once_behind(&rec, puts);
        }
        IoIntrRun::Ran
    }

    /// [`run_io_intr_callback_with`](Self::run_io_intr_callback_with) the
    /// bound device's own
    /// [`io_intr_callback`](crate::server::device_support::DeviceSupport::io_intr_callback).
    pub fn run_io_intr_callback(
        &self,
        name: impl AsRef<[u8]>,
    ) -> crate::server::device_support::IoIntrRun {
        self.run_io_intr_callback_with(name, |held| {
            held.with_device(|record, common, dev| dev.io_intr_callback(record, common))
                .unwrap_or(crate::server::device_support::IoIntrAction::Skip)
        })
    }

    /// Has the record's device asked for what a driver's callback left with it
    /// ([`land_callback`](crate::server::device_support::DeviceSupport::land_callback))
    /// where C's callback has its turn under `dbScanLock`, without waiting for
    /// it: by the next thread that takes the record's lock set, before it
    /// reads any record. On a thread that holds the set, now; from inside the
    /// record's own dset call, once that returns. `false` if there is no such
    /// record.
    pub fn owe_landing(&self, name: impl AsRef<[u8]>) -> bool {
        self.land(name.as_ref(), false)
    }

    /// [`Self::owe_landing`], the next hold being this thread's, before the
    /// call returns, when no thread has the set.
    pub fn land_or_owe(&self, name: impl AsRef<[u8]>) -> bool {
        self.land(name.as_ref(), true)
    }

    fn land(&self, name: &[u8], if_free: bool) -> bool {
        let Some(rec) = self.db().and_then(|db| db.get_record(name)) else {
            return false;
        };
        if !rec.lock_record().held_by_this_thread() {
            super::owe_fresh_hold(&rec);
            if if_free {
                drop(rec.lock_record().try_acquire());
            }
        } else if rec.busy_on_this_thread() {
            let own = rec.clone();
            super::owe_callback(&rec, Box::new(move || own.land_callback()));
        } else {
            rec.land_callback();
        }
        true
    }

    /// [`with_instance`](Self::with_instance) for device support whose run
    /// puts to fields or processes records (StreamEpics.cc `matchValue`'s
    /// `dbPut`/`dbPutField`): the record's set taken, as C's `dbScanLock`,
    /// and the record lent as a [`HeldInstance`]. The marks left on the
    /// record are posted under the same hold. `None` if the record or the
    /// database is gone.
    pub fn with_held<R>(
        &self,
        name: impl AsRef<[u8]>,
        f: impl FnOnce(&HeldInstance<'_>) -> R,
    ) -> Option<R> {
        let db = self.db()?;
        let rec = db.get_record(name.as_ref())?;
        Some(hold_for(&db, &rec, f))
    }

    /// The rest of a link field's `dbPutField` an entry's hold handed back
    /// ([`FieldPut::Unheld`]), made holding no set as C's bus callback makes
    /// it: `dbPutFieldLink`'s `dbScanLockMany` takes the record and its new
    /// target in id order (`dbAccess.c:1118-1123`). A refusal under that
    /// lock is the status. `Err` if the database is gone.
    pub fn put_unheld(&self, put: super::field_io::UnheldLinkPut) -> DbResult {
        self.db()
            .map_or(Err(DbStatus::FAILED), |db| db.put_unheld_link(put))
    }

    /// The record's dset `init_record` run again, as C `streamReload` runs
    /// it: `f` given the record as an [`InitHold`]. `None` if the record or
    /// the database is gone.
    pub fn with_init_hold<R>(
        &self,
        name: impl AsRef<[u8]>,
        f: impl FnOnce(&mut InitHold<'_>) -> R,
    ) -> Option<R> {
        let db = self.db()?;
        let rec = db.get_record(name.as_ref())?;
        Some(f(&mut InitHold::new(&db, &rec)))
    }

    /// The `db_post_events` calls a device made on a thread that does not
    /// hold the record, as C's StreamDevice bus callbacks do: taken here,
    /// for the posts only, and nothing written.
    pub fn post_events(
        &self,
        name: impl AsRef<[u8]>,
        posts: Vec<crate::server::device_support::DevicePost>,
    ) {
        if posts.is_empty() {
            return;
        }
        if let Some(rec) = self.db().and_then(|db| db.get_record(name.as_ref())) {
            rec.write().post_device_values(posts);
        }
    }

    /// Arm a put-notify wait-set — see [`PvDatabase::new_put_notify`].
    /// Database-independent (re-exported associated fn).
    pub fn new_put_notify() -> (
        Arc<NotifyWaitSet>,
        crate::runtime::sync::oneshot::Receiver<()>,
    ) {
        PvDatabase::new_put_notify()
    }

    /// Wire a completion oneshot to an async re-entry — see
    /// [`PvDatabase::reprocess_on_notify`]. `None` if the database is gone
    /// (the `completion` receiver is dropped, stranding nothing).
    pub fn reprocess_on_notify(
        &self,
        token: AsyncToken,
        completion: crate::runtime::sync::oneshot::Receiver<()>,
    ) -> Option<crate::runtime::task::BackgroundTaskHandle<()>> {
        self.db()
            .map(|db| db.reprocess_on_notify(token, completion))
    }

    /// Issue a non-blocking put-with-completion to an OUT link — see
    /// [`PvDatabase::put_link_notify`]. `None` if the database is gone or
    /// the source record is missing.
    pub async fn put_link_notify(
        &self,
        record_name: impl AsRef<[u8]>,
        link_field: &'static str,
        value: EpicsValue,
    ) -> Option<crate::runtime::sync::oneshot::Receiver<()>> {
        let record_name = record_name.as_ref();
        match self.db() {
            Some(db) => db.put_link_notify(record_name, link_field, value).await,
            None => None,
        }
    }
}

/// Result of an aSub LFLG=READ subroutine re-resolution
/// (C `aSubRecord.c::fetch_values`). Computed outside the record's process
/// lock (the SUBL link read may touch another record) and applied inside it.
struct AsubDynamicSub {
    /// SNAM read from the SUBL link this cycle — written back to the record
    /// (C `dbGetLink` writes SNAM every READ cycle). `None` only when the
    /// link read failed (C `if (status) return status`), leaving SNAM as-is.
    snam: Option<String>,
    /// `Some` → swap the live subroutine and set ONAM to `snam` (the name
    /// changed and was found in the registry).
    swap: Option<Arc<crate::server::record::Subroutine>>,
    /// `true` → C `fetch_values` returns here, before A..U: the link read
    /// failed, or the changed name was not registered (`S_db_BadSub`). Goes
    /// to the cycle's fetch gate, which skips the inputs and `do_sub`.
    stops_fetch: bool,
}

/// Apply an aSub LFLG=READ resolution (from
/// [`PvDatabase::resolve_asub_dynamic_subroutine`]) to a locked record: write
/// the read-back SNAM, and swap the subroutine + set ONAM when the name
/// changed. A failed resolution is not acted on here: the input stage's fetch
/// gate already skipped the inputs and armed the `do_sub` skip.
fn apply_asub_dynamic_sub(instance: &mut RecordInstance, ds: &AsubDynamicSub) {
    if let Some(snam) = &ds.snam {
        let _ = instance
            .record
            .put_field("SNAM", EpicsValue::String(snam.as_str().into()));
    }
    if let Some(func) = &ds.swap {
        instance.subroutine = Some(func.clone());
        if let Some(snam) = &ds.snam {
            let _ = instance
                .record
                .put_field("ONAM", EpicsValue::String(snam.as_str().into()));
        }
    }
}

/// Convert an lset `(seconds_past_epoch, nanos, userTag)` timestamp
/// triple into the record-side `(WallTime, userTag)` pair, clamping
/// seconds/nanos to the valid `Duration` range.
pub(super) fn ext_time_pair((secs, ns, utag): (i64, i32, u64)) -> (crate::types::WallTime, u64) {
    let secs = secs.max(0) as u64;
    let ns = (ns.max(0) as u32).min(999_999_999);
    (crate::types::WallTime::from_unix(secs, ns), utag)
}

/// The alarm-field events `recGblResetAlarms` posts (recGbl.c:202-222), each
/// with its own per-field mask:
///
/// * `SEVR` — `DBE_VALUE`, ONLY when `prev_sevr != new_sevr`.
/// * `STAT`/`AMSG` — `stat_mask` = `DBE_ALARM` (on sevr- or amsg-change) |
///   `DBE_VALUE` (on stat-change).
/// * `ACKS` — `DBE_VALUE`, only when `stat_mask != 0` and `recGblResetAlarms`
///   raised it.
///
/// NOT the single owner of these masks, despite an earlier comment here that
/// claimed so. Two of the four `recGblResetAlarms` post sites call this helper
/// — the synchronous process epilogue (`process_record_with_links_inner`) and
/// the `CompleteAlarmOnly` cycle that skips that epilogue (transform
/// IVLA="Do Nothing"). The other two still open-code the identical mask
/// arithmetic and can therefore drift from it:
///
/// * `complete_async_record_inner` — the async-completion epilogue;
/// * `sim_process_tail` — the SIMM-mode input tail.
///
/// (The SDIS-disable post in `process_record_with_links_inner` is NOT a
/// client: it carries C's `dbAccess.c:586-593` mask, not
/// `recGblResetAlarms`'.)
/// The publication half of a process cycle: post the alarm fields under their
/// individual C masks and fan the snapshot out to subscribers.
///
/// Takes the guard the segment already holds. C publishes from inside
/// `monitor()`, which runs under the same `dbScanLock` that built the values
/// being published; the port used to drop its guard at the segment boundary
/// and immediately re-acquire it for this, paying a second acquisition per
/// cycle for a window in which it did nothing.
fn publish_cycle(
    instance: &mut RecordInstance,
    snapshot: &crate::server::record::ProcessSnapshot,
    alarm_posts: AlarmPosts,
) {
    // The cycle with no alarm movement makes one call.
    if alarm_posts.mask().is_empty() {
        instance.notify_from_snapshot(snapshot);
    } else {
        publish_alarm_cycle(instance, snapshot, alarm_posts);
    }
}

/// C `monitor()` opens with `recGblResetAlarms`, so SEVR/STAT/AMSG/ACKS reach
/// a client's queue ahead of the cycle's value posts.
#[inline(never)]
fn publish_alarm_cycle(
    instance: &mut RecordInstance,
    snapshot: &crate::server::record::ProcessSnapshot,
    alarm_posts: AlarmPosts,
) {
    instance.note_alarm_reset(alarm_posts.reset_mask());
    alarm_posts.for_each(|desc, mask| instance.notify_declared(None, desc, mask));
    // A value-class post advances the record's already-published state
    // (`RecordInstance::record_value_post`), so this is a `&mut` operation.
    instance.notify_from_snapshot(snapshot);
}

pub(crate) fn alarm_field_posts(
    common: &crate::server::record::CommonFields,
    alarm_result: &crate::server::recgbl::AlarmResetResult,
) -> AlarmPosts {
    use crate::server::recgbl::EventMask;

    let sevr_changed = common.sevr != alarm_result.prev_sevr;
    let stat_changed = common.stat != alarm_result.prev_stat;
    let stat_mask = {
        let mut m = EventMask::NONE;
        if sevr_changed || alarm_result.amsg_changed {
            m |= EventMask::ALARM;
        }
        if stat_changed {
            m |= EventMask::VALUE;
        }
        m
    };
    AlarmPosts {
        sevr: sevr_changed,
        stat_mask,
        acks: alarm_result.acks_posted,
    }
}

/// The alarm-field posts of one `recGblResetAlarms`, as the three facts that
/// decide them (see [`alarm_field_posts`]). The posts are a fixed rule over
/// these facts, so this carries the facts and replays the rule on demand —
/// a list held them before, and the cycle that posts nothing, which is most
/// of them, built and dropped it every time.
#[derive(Clone, Copy, Debug)]
pub struct AlarmPosts {
    sevr: bool,
    stat_mask: crate::server::recgbl::EventMask,
    acks: bool,
}

impl AlarmPosts {
    /// Each post in the order `recGblResetAlarms` makes them — `SEVR`, `STAT`,
    /// `AMSG`, `ACKS` — with its own C mask.
    pub fn for_each(
        &self,
        mut f: impl FnMut(&'static crate::server::record::FieldDesc, crate::server::recgbl::EventMask),
    ) {
        use crate::server::recgbl::EventMask;
        use crate::server::record::{dbd_generated::DB_COMMON_FIELDS as COMMON, declared_field_ix};
        const SEVR: usize = declared_field_ix(&[], "SEVR").0 as usize;
        const STAT: usize = declared_field_ix(&[], "STAT").0 as usize;
        const AMSG: usize = declared_field_ix(&[], "AMSG").0 as usize;
        const ACKS: usize = declared_field_ix(&[], "ACKS").0 as usize;
        if self.sevr {
            f(&COMMON[SEVR], EventMask::VALUE);
        }
        if !self.stat_mask.is_empty() {
            f(&COMMON[STAT], self.stat_mask);
            f(&COMMON[AMSG], self.stat_mask);
        }
        if self.acks {
            f(&COMMON[ACKS], EventMask::VALUE);
        }
    }

    /// The union of every post's mask; empty exactly when nothing posts.
    #[cfg_attr(not(debug_assertions), inline(always))]
    pub fn mask(&self) -> crate::server::recgbl::EventMask {
        use crate::server::recgbl::EventMask;
        let mut m = self.stat_mask;
        if self.sevr || self.acks {
            m |= EventMask::VALUE;
        }
        m
    }

    /// `recGblResetAlarms`'s return value: `DBE_ALARM` when it posted the
    /// alarm fields at all (`recGbl.c:209-212`).
    pub fn reset_mask(&self) -> crate::server::recgbl::EventMask {
        if self.stat_mask.is_empty() {
            crate::server::recgbl::EventMask::NONE
        } else {
            crate::server::recgbl::EventMask::ALARM
        }
    }
}

/// What one process cycle hands to its forward-link tail. The FLNK's own
/// PUTF and put-notify wait-set ride inside the [`ForwardTarget`] the tail
/// is handed, so only the target that needs them carries them.
#[derive(Clone, Copy)]
struct TailCtx<'a> {
    /// The cycle's `ProcessPlan`, so the tail's two type-static
    /// dispatchers can be skipped without re-taking the record's lock to ask
    /// what type it is.
    plan: &'a crate::server::record::record_instance::ProcessPlan,
}

use cycle_status::CycleStatus;

mod cycle_status {
    use super::*;

    /// C `process()`'s `long status`, gathered raw through the cycle and
    /// judged once against the type's [`ProcessStatusRule`]. A cycle that
    /// returned zero everywhere carries `None`, so its exit tests one word.
    ///
    /// [`ProcessStatusRule`]: crate::server::record::ProcessStatusRule
    #[derive(Clone, Copy)]
    pub(super) struct CycleStatus(Option<Failed>);

    /// The parts of a non-zero status; each keeps its first failure.
    #[derive(Clone, Copy)]
    struct Failed {
        /// A failed closed-loop DOL read.
        dol: DbResult,
        /// The soft dset's INP or OUT link.
        soft: DbResult,
        /// That link has no `dbGetLinkDBFtype`, for which `dbGetLinkLS` and
        /// `dbPutLinkLS` return 0 (`dbLink.c:497-536`).
        soft_untyped: bool,
        /// `readValue`/`writeValue`'s own: the device read or write, SIOL, SIMM.
        io: DbResult,
        /// IVOA "Don't drive outputs" skipped `writeValue`. Only read with a
        /// DOL failure, which the cycle records before deciding the skip.
        write_skipped: bool,
        /// The record's own: `do_sub`'s, [`ProcessOutcome::status`], a status
        /// link's.
        ///
        /// [`ProcessOutcome::status`]: crate::server::record::ProcessOutcome::status
        record: DbResult,
    }

    fn keep(part: &mut DbResult, e: DbStatus) {
        if part.is_ok() {
            *part = Err(e);
        }
    }

    impl CycleStatus {
        pub(super) const OK: Self = Self(None);

        #[cold]
        fn failed(&mut self) -> &mut Failed {
            self.0.get_or_insert(Failed {
                dol: Ok(()),
                soft: Ok(()),
                soft_untyped: false,
                io: Ok(()),
                write_skipped: false,
                record: Ok(()),
            })
        }

        #[cfg_attr(not(debug_assertions), inline(always))]
        pub(super) fn dol(&mut self, status: DbResult) {
            if let Err(e) = status {
                keep(&mut self.failed().dol, e);
            }
        }

        #[cfg_attr(not(debug_assertions), inline(always))]
        pub(super) fn io(&mut self, status: DbResult) {
            if let Err(e) = status {
                keep(&mut self.failed().io, e);
            }
        }

        #[cfg_attr(not(debug_assertions), inline(always))]
        pub(super) fn record(&mut self, status: DbResult) {
            if let Err(e) = status {
                keep(&mut self.failed().record, e);
            }
        }

        pub(super) fn soft_failed(&mut self, e: DbStatus, untyped: bool) {
            let failed = self.failed();
            keep(&mut failed.soft, e);
            failed.soft_untyped = untyped;
        }

        /// IVOA "Don't drive outputs" vetoed `writeValue`.
        pub(super) fn write_skipped(&mut self) {
            if let Some(failed) = &mut self.0 {
                failed.write_skipped = true;
            }
        }

        /// The cycle's frame result: `Err(ProcessStatus)` for a non-zero status.
        #[cfg_attr(not(debug_assertions), inline(always))]
        pub(super) fn frame_result(&self, guard: &mut DataGuard<'_>) -> CaResult<()> {
            match &self.0 {
                None => Ok(()),
                Some(failed) => failed.judged(guard).map_err(CaError::ProcessStatus),
            }
        }
    }

    impl Failed {
        #[cold]
        fn judged(&self, guard: &DataGuard<'_>) -> DbResult {
            let rdes = guard.rec.rdes();
            let ask = |instance: &RecordInstance| {
                (
                    rdes.process_status(&*instance.record),
                    instance.common.dtyp.soft(),
                )
            };
            // Asked under whatever hold the exit left, never taking one.
            let (rule, dtyp) = match &guard.held {
                Some(held) => ask(held),
                None => ask(&guard.rec.read()),
            };
            let soft = match dtyp {
                Some(d) if rule.soft.returns(d) && !(rule.ls && self.soft_untyped) => self.soft,
                _ => Ok(()),
            };
            let io = if rule.io { self.io.and(soft) } else { Ok(()) };
            let framework = match rule.dol {
                crate::server::record::DolStatus::Dropped => io,
                crate::server::record::DolStatus::UntilWrite if !self.write_skipped => io,
                crate::server::record::DolStatus::UntilWrite
                | crate::server::record::DolStatus::Kept => self.dol.and(io),
            };
            framework.and(self.record)
        }
    }
}

/// The arm of C's `switch (prec->simm)` a record's `readValue`/`writeValue`
/// takes, once its `if (!prec->pact)` SIML read has run
/// ([`PvDatabase::check_simulation_mode`]). An input takes it at the top of
/// `process()`, an output after `checkAlarms` and the IVOA test.
enum SimSwitch {
    /// `menuSimmNO`: the device read/write runs.
    No,
    /// The SIML read FAILED and the record's support returns on it before the
    /// switch ([`Record::aborts_on_failed_siml_read`](crate::server::record::Record::aborts_on_failed_siml_read); `busy` is the only one):
    ///
    /// ```c
    /// status=dbGetLink(&prec->siml,DBR_USHORT, &prec->simm,0,0);
    /// if (status)
    ///     return(status);      /* before write_busy AND before the SIOL dbPutLink */
    /// ```
    ///
    /// The LINK_ALARM that `dbGetLink`'s `setLinkAlarm` already raised is the
    /// only one; no SOFT_ALARM and no SIMM_ALARM is added.
    Aborted,
    /// The `default:` arm — a SIMM value outside the record's own menu
    /// (`SimMode::Illegal`):
    ///
    /// ```c
    /// default:
    ///     recGblSetSevr(prec, SOFT_ALARM, INVALID_ALARM);
    ///     status = -1;
    /// ```
    ///
    /// SOFT_ALARM/INVALID is already pending. No device I/O, no SIOL round-trip,
    /// no SIMM_ALARM, no VAL/UDF change; the record's `process()` ignores the
    /// `-1` and still runs `checkAlarms`, `monitor` and `recGblFwdLink`.
    Illegal,
    /// YES/RAW with `!pact && sdly >= 0`: C raises SIMM_ALARM, then
    /// `callbackRequestProcessCallbackDelayed(..., sdly)`, `pact = TRUE`, and
    /// `process()` returns 0 — no value, no monitor, no forward link this
    /// pass. The SIOL round-trip runs on the delayed pass.
    Defer {
        delay: std::time::Duration,
        sims: i16,
    },
    /// YES/RAW on the synchronous branch (`pact || sdly < 0`).
    Simulate(SimArm),
}

/// The YES/RAW arm's inputs: the SIOL link, SIMS, whether RAW carries RVAL.
struct SimArm {
    siol: Arc<crate::server::record::ParsedLink>,
    sims: i16,
    raw_mode: bool,
}

/// What an input's `readValue` left the cycle to do.
///
/// SIMM replaces only the device read with the SIOL read; `process()` still
/// runs `checkAlarms`/`monitor`/`recGblFwdLink(prec)`.
enum SimOutcome {
    /// SIMM disabled / no simulation link configured: run the record
    /// body normally.
    NotSimulated,
    /// The SIOL read + convert already ran here (`readValue` precedes the
    /// body). The caller must still run the forward-link / RPRO tail exactly
    /// as `recGblFwdLink` does for a real process cycle, but skips the
    /// (already-substituted) body. Carries the SIOL read's status,
    /// `readValue`'s.
    Simulated(DbResult),
    /// Simulated record whose simulation replaces only the INPUT STAGE of its
    /// body ([`Record::simulation_substitutes_input_stage`](crate::server::record::Record::simulation_substitutes_input_stage)) — swait. The SIOL
    /// read, the `VAL = SVAL` / `UDF = FALSE` write and the SIMM_ALARM raise
    /// have already happened here (C `swaitRecord.c:415-422`, which precedes the
    /// OOPT switch); the caller runs the record body with its input-link fetch
    /// suppressed, then the ordinary alarm/monitor/forward-link tail — none of
    /// which C's simulation branch skips.
    SimulatedInputStage,
    /// `readValue` returned before any I/O ([`SimSwitch::Illegal`] or
    /// [`SimSwitch::Aborted`]); nothing of the body is left to run. `siol` is
    /// read only for the stamp the cycle owes
    /// (`recGblGetTimeStampSimm(.., &prec->siol)`).
    IllegalMode {
        siol: Arc<crate::server::record::ParsedLink>,
    },
    /// [`SimSwitch::Defer`]: the SIOL read and the alarm/monitor tail run on
    /// the continuation, which re-enters with `is_continuation = true` and
    /// takes the synchronous branch.
    DeferRead(std::time::Duration),
}

/// Which link fields of a [`Record::multi_input_links`](crate::server::record::Record::multi_input_links) list are SET, read
/// once at the top of a process cycle and shared by both stages that want
/// them.
///
/// A mask, and nothing else. A `calc` declares twenty-one input links and a
/// stock database wires none of them, so any per-link entry — a text, a
/// parse, a set-link record — was a heap allocation per record per pass. The
/// parse and target of a set link live in the record's own cache
/// (`RecordInstance::parsed_inputs`) and are read from there, under the
/// record's guard, by the fetch that uses them.
pub struct InputLinkTexts {
    /// The list the mask indexes — a record's
    /// [`Record::multi_input_links`](crate::server::record::Record::multi_input_links), or the subset it selected for this pass.
    /// Carried WITH the mask, and the only list a reader is offered, so no
    /// reader can pair one list's slots with another list's bits.
    links: &'static [(&'static str, &'static str)],
    /// The record's own [`Record::multi_input_links`](crate::server::record::Record::multi_input_links) — the list the parse
    /// cache is indexed by, and what [`Self::links`] is unless the record
    /// narrowed it for this pass. Asked of the record once, here: the fetch
    /// loop and the resolved-links report take it from this value.
    own: &'static [(&'static str, &'static str)],
    /// Bit `slot` set when `links[slot]` holds a link text. Every declared
    /// list fits: the widest, `aSub`'s, has twenty-one entries.
    wired: u64,
    /// Whether the links were read at all. For a reader, a clear bit then
    /// means "unset"; without the flag it would also mean "never asked",
    /// which is the put paths below, and they must go to the record instead.
    read: bool,
}

impl InputLinkTexts {
    /// A caller that read nothing.
    pub fn none() -> Self {
        Self {
            links: &[],
            own: &[],
            wired: 0,
            read: false,
        }
    }

    /// The links of a type that declares none: read, and none set. A
    /// constant, so the cycle that has none borrows it and builds nothing.
    pub(crate) const READ_NONE: Self = Self {
        links: &[],
        own: &[],
        wired: 0,
        read: true,
    };

    /// The record's own set links, as `instance` holds them now.
    pub(crate) fn read_own(instance: &RecordInstance) -> Self {
        let own = instance.record.multi_input_links();
        Self::read_from(instance, own, own)
    }

    /// The set links of `links` — [`Self::own`] narrowed to the subset the
    /// record selected for this pass — as `instance` holds them now.
    pub(crate) fn read_narrowed(
        &self,
        instance: &RecordInstance,
        links: &'static [(&'static str, &'static str)],
    ) -> Self {
        Self::read_from(instance, self.own, links)
    }

    fn read_from(
        instance: &RecordInstance,
        own: &'static [(&'static str, &'static str)],
        links: &'static [(&'static str, &'static str)],
    ) -> Self {
        debug_assert!(links.len() <= u64::BITS as usize);
        // Which links are wired is asked of the record as ONE question —
        // `Record::set_input_link_slots`, whose default body is codegen'd per
        // record type and so reads the type's own fields inline. Walking the
        // list here instead put one vtable call per declared link in the
        // cycle: 21 for a `calc`, to learn that a stock database wires none
        // of them.
        //
        // Only for the record's OWN list. A caller that narrowed it — the
        // `sel` selected-input pass — is asking about a different list than
        // the record answered for, so it falls through to the walk.
        let masks = std::ptr::eq(links, own)
            .then(|| instance.record.set_input_link_slots())
            .flatten();
        let wired = match masks {
            Some((set, mut unknown)) => {
                let mut wired = set;
                while unknown != 0 {
                    let slot = unknown.trailing_zeros() as usize;
                    unknown &= unknown - 1;
                    if instance.link_is_set(links[slot].0) {
                        wired |= 1 << slot;
                    }
                }
                wired
            }
            None => links
                .iter()
                .enumerate()
                .filter(|(_, (link_field, _))| instance.link_is_set(link_field))
                .fold(0, |wired, (slot, _)| wired | 1 << slot),
        };
        Self {
            links,
            own,
            wired,
            read: true,
        }
    }

    /// Whether this pass read the links and found none of them set — the
    /// answer for a stock database, where a `calc`'s 21 declared inputs are
    /// all unwired. A reader that needs a set link for every one of its own
    /// entries is finished before it starts.
    pub(crate) fn none_set(&self) -> bool {
        self.read && self.wired == 0
    }

    /// The `(link_field, value_field)` pairs these texts were read from — the
    /// list to walk when fetching them.
    pub(crate) fn links(&self) -> &'static [(&'static str, &'static str)] {
        self.links
    }

    /// The record's own list — what the parse cache and the resolved-links
    /// report are indexed by, whether or not [`Self::links`] was narrowed.
    pub(crate) fn own(&self) -> &'static [(&'static str, &'static str)] {
        self.own
    }

    /// The set slots of [`Self::links`], as a mask — what a fetch walks, as
    /// C's `fetch_values` loop is over the record's links but its work is
    /// only on the set ones (`dbGetLink` on a constant link is a no-op
    /// success).
    pub(crate) fn wired(&self) -> u64 {
        self.wired
    }

    /// Whether `slot` of [`Self::links`] holds a link.
    pub(crate) fn is_set(&self, slot: usize) -> bool {
        1u64.checked_shl(slot as u32)
            .is_some_and(|bit| self.wired & bit != 0)
    }

    /// The link at `slot` of the multi-input list: what was pre-read if the
    /// cycle pre-read it, and otherwise what the record says now. `None` is
    /// an unset link on both paths — the one meaning this answers. The slot
    /// comes from [`RecordInstance::link_backed_metadata_input_slots`], fixed
    /// by the record type, so no caller searches this list by name.
    pub(crate) fn link_at(
        &self,
        slot: Option<usize>,
        instance: &RecordInstance,
        field: &str,
    ) -> Option<Arc<crate::server::record::ParsedLink>> {
        match slot.filter(|_| self.read) {
            Some(slot) => {
                debug_assert_eq!(
                    self.links.get(slot).map(|(lf, _)| *lf),
                    Some(field),
                    "a metadata slot must name the link it was taken for"
                );
                if !self.is_set(slot) {
                    return None;
                }
                instance.cached_multi_input(slot, field)
            }
            None => instance
                .stored_link_shared(field)
                .filter(|link| !matches!(***link, crate::server::record::ParsedLink::None))
                .map(Arc::clone),
        }
    }
}

/// One set link of the multi-input fetch, as the loop hands it to
/// [`PvDatabase::land_multi_input`].
struct MultiInputLink<'a> {
    link_field: &'static str,
    val_field: &'static str,
    parsed: &'a crate::server::record::ParsedLink,
    /// The route of the target the fetch resolved `parsed` to.
    route: Option<super::char_view::LinkRoute>,
    /// [`Record::input_link_request`](crate::server::record::Record::input_link_request) for the link — C's `dbrType` argument
    /// to `dbGetLink`.
    request: crate::server::record::InputLinkRequest,
}

/// The reader of a link conversion, which takes what a failed array read
/// left in its buffer: its record held for the cycle with the set its frame
/// holds, under which a `cvt_st_e` store into the source is a borrow, or its
/// frame, its data lock not held.
enum Reader<'a> {
    Held(
        &'a mut dyn crate::server::record::Record,
        &'a crate::server::database::SetGuard,
    ),
    Frame(InFrame<'a>),
}

impl Reader<'_> {
    /// [`PvDatabase::link_read_as`] of the reader, held in its frame only for
    /// a `FromSource` answer.
    #[inline(always)]
    fn read_as(
        &self,
        db: &PvDatabase,
        link_field: &'static str,
        link: &crate::server::record::ParsedLink,
        request: crate::server::record::InputLinkRequest,
    ) -> Option<crate::server::record::LinkReadAs> {
        db.link_read_as(link, request, |source| match self {
            Self::Held(record, _) => record.input_link_read_as_from_source(link_field, source),
            Self::Frame(rec) => rec
                .read()
                .record
                .input_link_read_as_from_source(link_field, source),
        })
    }

    /// What a failed array read left ([`ReadLeft`](super::links::ReadLeft)),
    /// landed in the reader.
    #[cold]
    #[inline(never)]
    fn land(self, link_field: &'static str, left: EpicsValue) {
        match self {
            Self::Held(record, _) => record.land_failed_array_read(link_field, left),
            Self::Frame(rec) => land_failed_read(rec, link_field, left),
        }
    }
}

/// What one link's read came to, for the fetch policy after it.
struct LinkOutcome {
    read_failed: bool,
}

impl PvDatabase {
    /// The tail of one `dbGetLink` into the reader: the read converted to
    /// the record's request, the LINK alarm on failure, the value stored,
    /// the source's severity inherited — in that order, C's, and in one frame
    /// so the value is moved once.
    #[inline]
    fn land_multi_input(
        &self,
        record: &mut dyn crate::server::record::Record,
        common: &mut crate::server::record::CommonFields,
        reader: InFrame<'_>,
        link: &MultiInputLink<'_>,
        plan: &crate::server::record::record_instance::ProcessPlan,
        (mut fetch, alarm, render): super::links::RenderedFetch,
    ) -> LinkOutcome {
        use crate::server::recgbl::simm::LinkFetch;
        let store_raw = self.convert_link_fetch_as(
            Reader::Held(&mut *record, reader.set()),
            link.link_field,
            super::links::ReadLink::Resolved(link.parsed, link.route),
            link.request,
            &mut fetch,
            render,
        );
        let mut read_failed = !fetch.is_ok();
        // A refused per-read constant load is C's `!ok` from
        // `recGblInitConstantLink`: the slot fails, with no LINK alarm.
        let mut load_refused = false;
        let (value, store_raw) = match fetch {
            LinkFetch::Value(v) => (Some(v), store_raw),
            LinkFetch::NoData if plan.constants_deliver_at_process => {
                // Loaded at the request's own type, so it is stored as read.
                let loaded = crate::server::record::constant_load_as(link.parsed, link.request);
                load_refused = loaded.is_none();
                (loaded, true)
            }
            _ => (None, store_raw),
        };
        let mut alarm = alarm;
        if let Some(value) = value
            && !deliver_multi_input(
                record,
                link.val_field,
                value,
                store_raw,
                plan.multi_input_is_db_get_link,
            )
        {
            read_failed = true;
            alarm = None;
        }
        // C `dbGetLink` on failure: `recGblSetSevrMsg(LINK_ALARM)` — for the
        // types whose fetch IS `dbGetLink`, and not for `S_db_noLSET`
        // (`dbLink.c:334-337`).
        if read_failed && plan.multi_input_is_db_get_link {
            self.get_link_failed(common, link.parsed, link.link_field);
        }
        read_failed |= load_refused;
        // MS/NMS propagation from the source record, C `recGblInheritSevrMsg`
        // inside a successful `dbGetLink`.
        if let Some(alarm) = alarm {
            self.fold_input_link_alarm(common, reader, link.parsed, alarm);
        }
        LinkOutcome { read_failed }
    }

    /// C `dbGetLink` on a DB link to a held local record, read at the
    /// reader's own type with no filter chain — the whole of `dbDbGetValue`'s
    /// scalar arm (`dbDbLink.c:220-232`) in one frame: the target's field
    /// read under its lock, the reader's `LINK_ALARM` on failure, the value
    /// stored, the target's committed severity inherited. Returns whether
    /// the read failed.
    ///
    /// The general path is [`Self::read_db_link_at`] into
    /// [`Self::land_multi_input`], which answers the same questions for every
    /// caller and so packs the value and alarm into a fetch and a source
    /// alarm on the way. This frame asks nothing the general one does not;
    /// it only keeps the value where it is consumed. Which is why its
    /// callers are gated on `ProcessPlan::multi_inputs_read_native`: the
    /// conversion step it omits is a no-op for a native request, and the
    /// inert-failure test it omits is settled `false` by the same plan bit.
    /// Self-reads are excluded by the caller as C excludes them from
    /// `recGblInheritSevrMsg` (`precord != dbChannelRecord(chan)`), so the
    /// inheritance needs no record test here.
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn fetch_native_db_input(
        &self,
        record: &mut dyn crate::server::record::Record,
        common: &mut crate::server::record::CommonFields,
        held: &crate::server::database::SetGuard,
        (db, at, native): (
            &crate::server::record::DbLink,
            &crate::server::record::record_instance::ResolvedTarget,
            crate::server::record::record_instance::NativeRead,
        ),
        (declared, cache_slot): (&'static [(&'static str, &'static str)], usize),
        db_get_link: bool,
    ) -> bool {
        use super::links::{LinkAlarm, inherit_sevr_msg, local_name};
        let target = db.target();
        let field: &str = &target.field;
        // The simple PV that shadows the field's spelling, asked as
        // `read_field_of` asks it — and never for `VAL`, whose spelling is
        // the record's own name.
        if native.shadowed {
            let pv_name = local_name(&target.record, field);
            if let Some(pv) = self.simple_pv_bytes(&pv_name) {
                let failed = !deliver_multi_input(
                    record,
                    declared[cache_slot].1,
                    pv.get(),
                    false,
                    db_get_link,
                );
                if failed && db_get_link {
                    crate::server::recgbl::rec_gbl_set_link_alarm(common, declared[cache_slot].0);
                }
                return failed;
            }
        }
        let inherits = native.inherits;
        let instance = at.rec.read_in(held);
        // A field the target hands out a slot for is read as the `f64` the
        // numeric funnel would make of it; any other goes by name and
        // through the funnel.
        let value = match at.put.field().slot() {
            Some(slot) => instance.record.get_slot_f64(slot).map(Ok),
            None => self
                .read_field_through_link(&instance, field, at)
                .map(|value| value.into_double()),
        };
        let alarm = inherits.then(|| LinkAlarm::committed(&instance.common));
        drop(instance);
        let Some(value) = value else {
            if db_get_link {
                crate::server::recgbl::rec_gbl_set_link_alarm(common, declared[cache_slot].0);
            }
            return true;
        };
        let stored = match value {
            Ok(f) => Some(f),
            Err(value) => {
                match deliver_converted(record, declared[cache_slot].1, value, db_get_link) {
                    Ok(stored) => stored,
                    Err(()) => {
                        if db_get_link {
                            crate::server::recgbl::rec_gbl_set_link_alarm(
                                common,
                                declared[cache_slot].0,
                            );
                        }
                        return true;
                    }
                }
            }
        };
        if let Some(f) = stored
            && !native
                .val_slot
                .is_some_and(|slot| record.put_slot_f64(slot, f))
        {
            let _ = record.put_multi_input_f64(declared[cache_slot].1, f);
        }
        if let Some(alarm) = alarm {
            inherit_sevr_msg(common, db.monitor_switch, &alarm);
        }
        false
    }
}

/// What one link of the multi-input fetch came to, before the reader's
/// fields were touched: unset, read under the reader's own hold, or not a
/// read that hold can make.
enum HeldFetch {
    /// The link is unset — C `dbConstGetValue` with nothing to deliver.
    Unset,
    Done(LinkOutcome),
    /// A read the general path owns: a target in no local record, the
    /// reader's own field, a `PP` source, a filtered target.
    NotHeld,
}

/// The fetch loop's fold of its links' outcomes — C `fetch_values`'
/// `status` under the record's [`InputFetchPolicy`], and the mask of links
/// that delivered (`RTN_SUCCESS(dbGetLink)` per link). One fold for both
/// shapes of the loop, so a policy is applied in one place.
#[derive(Default)]
struct FetchFold {
    resolved: u64,
    /// C `fetch_values` returned before its input loop: the read that names
    /// what the loop reads or runs failed — sel's `NVL` (`selRecord.c:423-425`),
    /// aSub's `SUBL` or the unregistered name it delivered
    /// (`aSubRecord.c:256-265`). Set before the loop, which then reads nothing.
    stopped_before_inputs: bool,
    /// This cycle's `fetch_values()` outcome — non-zero status in C, i.e.
    /// "the record body must not run" — under every policy but the sel one.
    fetch_values_failed: bool,
    /// C `fetch_values`' `status` local, for the record types that return
    /// it rather than an early/first-failure fold: assigned on EVERY pass of
    /// the loop, so at `return(status)` it holds the LAST link's status and
    /// an empty/constant link counts as a success.
    last_input_read_failed: bool,
}

impl FetchFold {
    /// Note one link's outcome; `true` when the policy ends the loop here.
    fn note(
        &mut self,
        policy: InputFetchPolicy,
        cache_slot: usize,
        is_last: bool,
        LinkOutcome { read_failed }: LinkOutcome,
    ) -> bool {
        self.last_input_read_failed = read_failed && is_last;
        if !read_failed && let Some(bit) = 1u64.checked_shl(cache_slot as u32) {
            self.resolved |= bit;
        }
        if read_failed {
            match policy {
                InputFetchPolicy::ReadAll => {}
                InputFetchPolicy::ReadAllGateOnFailure => {
                    self.fetch_values_failed = true;
                }
                InputFetchPolicy::AbortOnFirstFailure => {
                    self.fetch_values_failed = true;
                    self.last_input_read_failed = true;
                    return true;
                }
                // `sel`: the LAST link's status decides, and the loop
                // carries that decision to the gate after the loop.
                InputFetchPolicy::ReadAllGateOnLastFailure => {}
            }
        }
        false
    }

    /// C `fetch_values`' return, folded with its early return before the
    /// loop and the sel gate into the ONE boolean delivered to
    /// `Record::set_fetch_gate_failed` (calc/calcout/scalcout/acalcout/swait/
    /// sel) and `suppress_subroutine_run` (sub/aSub).
    ///
    /// C `selRecord.c::fetch_values` returns the status of its LAST
    /// `dbGetLink` (`:434-437` assigns `status` unguarded every pass), and
    /// `process` (`:114-116`) gates `do_sel` on it in EVERY mode. The gate is
    /// "the last link read FAILED" — never "a link delivered no value":
    /// `dbGetLink` on an unset OR constant link returns success
    /// (`dbConstGetValue`), and the field it would have written keeps its
    /// init-seeded value, which flows into `do_sel`.
    fn failed(&self, policy: InputFetchPolicy) -> bool {
        let failed = if matches!(policy, InputFetchPolicy::ReadAllGateOnLastFailure) {
            self.last_input_read_failed
        } else {
            self.fetch_values_failed
        };
        failed || self.stopped_before_inputs
    }
}

impl PvDatabase {
    /// One `dbGetLink` of the multi-input fetch, whichever way the link
    /// reads: the held native read where the plan allows it and the link is
    /// one, else the general read. `None` for an unset link, which C's loop
    /// visits as a `dbConstGetValue` success with nothing to deliver.
    ///
    /// `always`: the two loops are its callers, and the frame it would
    /// otherwise be — the held path's arguments moved in and the outcome
    /// moved out — is what the held path exists to avoid.
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn fetch_multi_input(
        &self,
        guard: &mut DataGuard<'_>,
        plan: &crate::server::record::record_instance::ProcessPlan,
        declared: &'static [(&'static str, &'static str)],
        cache_slot: usize,
        visited: &mut ProcStack,
    ) -> Option<LinkOutcome> {
        if plan.multi_inputs_read_native {
            match self.fetch_native_input_held(guard, plan, declared, cache_slot) {
                HeldFetch::Done(outcome) => return Some(outcome),
                HeldFetch::Unset => return None,
                HeldFetch::NotHeld => {}
            }
        }
        self.fetch_multi_input_general(guard, plan, declared, cache_slot, visited)
    }

    /// The common link of a wired record — a held local target read at its
    /// own type, no filter — through [`Self::fetch_native_db_input`], with
    /// the reader's guard held throughout. Decides from the cached parse and
    /// target alone, so a link it declines has cost the general path one
    /// cache hit.
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn fetch_native_input_held(
        &self,
        guard: &mut DataGuard<'_>,
        plan: &crate::server::record::record_instance::ProcessPlan,
        declared: &'static [(&'static str, &'static str)],
        cache_slot: usize,
    ) -> HeldFetch {
        use crate::server::record::record_instance::ParsedInputLink;
        let rec = guard.rec;
        let (inst, held) = guard.hold_in();
        // Under THIS hold, as the parse it validates is: a link before this
        // one may have released the guard, and a put to the text in that
        // window moved the count.
        let generation = inst.record.input_links_generation();
        let Some(entry) = ParsedInputLink::validated(
            &mut inst.parsed_inputs,
            &*inst.record,
            &inst.link_slots,
            cache_slot,
            declared,
            generation,
        ) else {
            return HeldFetch::Unset;
        };
        // C `dbGetLink`: a `ProcessPassive` DB input link processes its
        // passive source record before the value is read. The source's
        // cycle may read THIS record back through a link of its own, so it
        // runs with the guard released — as does a read of this record's
        // own field. Neither is this frame's, and the handle knows which
        // it is.
        let Some((db, at, native)) = entry.native_read(self, rec.unframed(), cache_slot) else {
            return HeldFetch::NotHeld;
        };
        HeldFetch::Done(LinkOutcome {
            read_failed: self.fetch_native_db_input(
                &mut *inst.record,
                &mut inst.common,
                held,
                (db, at, native),
                (declared, cache_slot),
                plan.multi_input_is_db_get_link,
            ),
        })
    }

    /// One `dbGetLink` of the multi-input fetch in its general form: the
    /// read converted to the record's request, a `PP` source processed
    /// first, a target found by name, the reader's own field read with the
    /// guard released — every case, through [`Self::land_multi_input`].
    /// Out of the loop's line so the loop carries the common case's frame
    /// alone.
    #[inline(never)]
    fn fetch_multi_input_general(
        &self,
        guard: &mut DataGuard<'_>,
        plan: &crate::server::record::record_instance::ProcessPlan,
        declared: &'static [(&'static str, &'static str)],
        cache_slot: usize,
        visited: &mut ProcStack,
    ) -> Option<LinkOutcome> {
        use crate::server::record::record_instance::ParsedInputLink;
        use crate::server::record::{InputLinkRequest, LinkProcessPolicy, LinkReadAs, ParsedLink};
        let (link_field, val_field) = declared[cache_slot];
        let rec = guard.rec;
        let (_, inputs, reader) = guard.hold().split_reader();
        let generation = reader.record.input_links_generation();
        let entry = ParsedInputLink::validated(
            inputs,
            &*reader.record,
            reader.links.slots(),
            cache_slot,
            declared,
            generation,
        )?;
        let request = if plan.multi_inputs_read_native {
            debug_assert!(
                reader.record.input_link_request(link_field)
                    == InputLinkRequest::As(LinkReadAs::Native),
                "{}: input_link_answers_fixed_at_type must be false for a \
                 per-instance input_link_request",
                reader.record.record_type()
            );
            InputLinkRequest::As(LinkReadAs::Native)
        } else {
            match entry.link_request(&*reader.record, link_field, generation) {
                // Every link before this one has landed: the loops visit
                // them in order, under this hold.
                InputLinkRequest::FromEarlierLinks => reader
                    .record
                    .input_link_read_as_from_earlier_links(link_field)
                    .map_or(InputLinkRequest::NotRead, InputLinkRequest::As),
                request => request,
            }
        };
        // C's `default: break`: the record's switch has no case for this
        // link, so `dbGetLink` is never called — no PP of the source, no
        // read, no LINK alarm, no target resolved.
        if matches!(request, InputLinkRequest::NotRead) {
            return not_read_slot();
        }
        let (parsed, target) = entry.target(self, rec.unframed(), cache_slot);
        let route = target.and_then(|at| at.route);
        // The native funnel is these readers' `DBR_DOUBLE`, which a `$`
        // link's or attribute's text answers itself, never its char image.
        let request = match request {
            InputLinkRequest::As(LinkReadAs::Native)
                if route.and_then(super::char_view::LinkRoute::text).is_some() =>
            {
                InputLinkRequest::As(LinkReadAs::Double)
            }
            request => request,
        };
        // C `dbGetLink`: a `ProcessPassive` DB input link processes its
        // passive source record before the value is read. The source's cycle
        // may read THIS record back through a link of its own, so it runs
        // with the guard released — as does a read of this record's own
        // field, and a read that has to find its target by name.
        let held_target = match (target, parsed) {
            (Some(at), ParsedLink::Db(db))
                if !Arc::ptr_eq(&at.rec, rec.unframed())
                    && db.policy != LinkProcessPolicy::ProcessPassive =>
            {
                Some((db, at))
            }
            _ => None,
        };
        // One landing site, so the read is written once into the frame it
        // is consumed from; the arms differ only in whether the parse and
        // the target are borrowed from the cache (the guard held, so nothing
        // can replace them) or cloned out to survive the release.
        let owned;
        let owned_target;
        let (record, common, parsed, read) = if let Some((db, at)) = held_target {
            let read = self.read_db_link_at(
                Some(rec.set()),
                Some((rec.unframed(), &reader)),
                db,
                at,
                request.renders_at_source(),
                None,
            );
            (&mut *reader.record, &mut *reader.common, parsed, read)
        } else {
            owned_target = target.cloned();
            owned = entry.parsed().clone();
            guard.release();
            // C `dbDbGetValue` returns `dbScanPassive`'s status unread.
            let read = match &*owned {
                ParsedLink::Db(db)
                    if self
                        .process_passive_db_source(Some(rec.unframed()), db, visited)
                        .is_err() =>
                {
                    (crate::server::recgbl::simm::LinkFetch::Failed, None, None)
                }
                _ => self.read_link_with_alarm_at(
                    Some(rec.unframed()),
                    &owned,
                    owned_target.as_ref(),
                    request.renders_at_source(),
                    None,
                ),
            };
            let inst = guard.hold();
            (&mut *inst.record, &mut inst.common, &*owned, read)
        };
        let link = MultiInputLink {
            link_field,
            val_field,
            parsed,
            route,
            request,
        };
        Some(self.land_multi_input(record, common, rec, &link, plan, read))
    }

    /// The input stage of a cycle that reads nothing but the record's own
    /// input links, each at its own type — see the shape test in
    /// [`Self::fetch_input_stage`]. The multi-input loop alone, over the
    /// record's own list, under the guard the caller holds; returns the
    /// resolved mask, the one thing the body wants of such a cycle.
    fn fetch_own_native_inputs(
        &self,
        guard: &mut DataGuard<'_>,
        plan: &crate::server::record::record_instance::ProcessPlan,
        link_texts: &InputLinkTexts,
        visited: &mut ProcStack,
    ) -> u64 {
        let declared = link_texts.own();
        let policy = plan.input_fetch_policy;
        let mut fold = FetchFold::default();
        // Over the set links only: C's loop visits every declared link, but
        // an unset one is a `dbConstGetValue` success with nothing to
        // deliver, so the passes it would make here are no-ops.
        let mut wired = link_texts.wired();
        while wired != 0 {
            let slot = wired.trailing_zeros() as usize;
            wired &= wired - 1;
            let Some(outcome) = self.fetch_multi_input(guard, plan, declared, slot, visited) else {
                continue;
            };
            if fold.note(policy, slot, slot + 1 == declared.len(), outcome) {
                break;
            }
        }
        let fetch_values_failed = fold.failed(policy);
        let inst = guard.hold();
        inst.set_fetch_gate_failed(fetch_values_failed);
        if fetch_values_failed {
            inst.skip_subroutine_this_cycle();
        }
        fold.resolved
    }
}

#[cold]
#[inline(never)]
fn not_read_slot() -> Option<LinkOutcome> {
    None
}

/// Whether [`PvDatabase::convert_link_fetch_as`] converts `fetch`. A native
/// request converts nothing — C's `dbGet` with the field's own `dbrType` is a
/// copy — so the fetch is left where it is, and the two tests that settle
/// that are the whole of what the common path pays: the conversion itself is
/// a frame of its own.
#[inline(always)]
fn link_fetch_converts(
    request: crate::server::record::InputLinkRequest,
    fetch: &crate::server::recgbl::simm::LinkFetch,
) -> bool {
    use crate::server::record::{InputLinkRequest, LinkReadAs};
    !matches!(request, InputLinkRequest::As(LinkReadAs::Native))
        && matches!(fetch, crate::server::recgbl::simm::LinkFetch::Value(_))
}

/// What a failed array read left ([`ReadLeft`](super::links::ReadLeft)) into
/// `rec`: C's `dbGet` converts in place, so what it wrote before the failure
/// is there whatever the status.
#[cold]
#[inline(never)]
fn land_failed_read(rec: InFrame<'_>, link_field: &'static str, left: EpicsValue) {
    rec.write().record.land_failed_array_read(link_field, left);
}

/// One `fetch_values` result into its value field — C's `dbGetLink(plink,
/// DBR_DOUBLE, &prec->a, ...)` store, for the types that funnel through the
/// numeric put and the ones that take the value as read.
///
/// `false` is C's non-zero `dbGetLink` status: the source cannot convert to
/// the requested type (a non-numeric string for a numeric request).
/// `db_get_link` is [`Record::multi_input_fetch_is_db_get_link`](crate::server::record::Record::multi_input_fetch_is_db_get_link).
#[inline]
fn deliver_multi_input(
    record: &mut dyn crate::server::record::Record,
    val_field: &'static str,
    value: EpicsValue,
    store_raw: bool,
    db_get_link: bool,
) -> bool {
    if store_raw {
        // A declared DBR-typed request (printf `%s`, `%ld`) already produced
        // the value the record asked for, at that type — the numeric funnel
        // below is the OTHER records' `DBR_DOUBLE` request, not a store rule.
        let _ = record.put_field_internal(val_field, value);
        return true;
    }
    // What a numeric source's `DBR_DOUBLE` fetch is; everything else
    // converts in its own frame.
    let f = match value.into_double() {
        Ok(f) => f,
        Err(value) => match deliver_converted(record, val_field, value, db_get_link) {
            Ok(Some(f)) => f,
            Ok(None) => return true,
            Err(()) => return false,
        },
    };
    let _ = record.put_multi_input_f64(val_field, f);
    true
}

/// [`deliver_multi_input`]'s non-`Double` arm: an array stored whole when
/// the field takes one, else the scalar the numeric funnel makes of it.
/// `Ok(None)` is a value stored; `Err` is a conversion C fails, which for a
/// scalar field's `dbGetLink` includes an empty source (`S_db_onlyOne`).
fn deliver_converted(
    record: &mut dyn crate::server::record::Record,
    val_field: &'static str,
    value: EpicsValue,
    db_get_link: bool,
) -> Result<Option<f64>, ()> {
    if !db_get_link {
        return dyn_link_element(value)
            .get_convert_f64()
            .map(Some)
            .ok_or(());
    }
    if value.is_array() && record.put_field_internal(val_field, value.clone()).is_ok() {
        return Ok(None);
    }
    super::links::link_value_as_f64(value).map(Some).ok_or(())
}

/// `recDynLinkGet`'s copy out of its `rdlSCALAR` CA buffer (`recDynLink.c:539`):
/// element 0, and of an empty source the zero the server fills it with.
fn dyn_link_element(value: EpicsValue) -> EpicsValue {
    super::links::element_0(value).unwrap_or(EpicsValue::Double(0.0))
}

/// The record's data guard across the guarded segments of one process cycle.
///
/// C holds `dbScanLock` for the whole of `dbProcess`. The port's segments each
/// re-took the lock because the work between them — link reads, link writes,
/// device output, forward-link and CP dispatch — may lock another record, or
/// this one again through a cyclic link, and so must run unlocked. That work
/// exists on a minority of cycles. One rule at every boundary: release only
/// across a boundary that performs such work, decided from state the previous
/// segment read under the guard; otherwise the next segment continues under
/// the guard the previous one held.
/// What a process frame is asked to run: a name still to be looked up, or a
/// scan-list entry already resolved to its canonical name and cell.
enum ProcessTarget<'a> {
    Name(&'a [u8]),
    Resolved(&'a [u8], &'a Arc<RecordCell>),
}

/// What the cycle prologue settled and [`PvDatabase::process_cycle`] consumes.
struct CycleCtx<'c, 'a> {
    name: &'c [u8],
    rec: InFrame<'a>,
    is_continuation: bool,
    device_callback: bool,
    /// The set's TPRO trace is on and this pass is a `dbProcess`, so it prints.
    traced: bool,
    plan: &'c crate::server::record::record_instance::ProcessPlan,
    facts: crate::server::record::record_instance::CycleFacts,
    input_link_texts: &'c InputLinkTexts,
}

/// What a cycle that reached C's `recGblFwdLink`, or a hop cycle's OUT
/// `processTarget`, leaves for [`PvDatabase::run_cycle_tail`].
enum CycleTail<'c> {
    /// A simulation exit: the FLNK as the record holds it, then the cycle end.
    Sim(CycleStatus),
    /// The complete pass: the `recGblFwdLink` resolved under the monitor
    /// segment's guard, the late restamp, the deferred actions, then the
    /// cycle end.
    Full {
        call: Option<FwdLink>,
        plan: &'c crate::server::record::record_instance::ProcessPlan,
        restamps: bool,
        actions: crate::server::record::ProcessActions,
        status: CycleStatus,
    },
}

/// The output stage of a hop cycle past its OUT put, which
/// [`PvDatabase::resume_out`] runs once the put's target has returned.
struct OutRest {
    stage: OutStage,
    actions: crate::server::record::ProcessActions,
    status: CycleStatus,
    restamps: bool,
    defers_output: bool,
}

/// What the dispatchers after a cycle's OUT put act on
/// ([`PvDatabase::output_rest`]).
struct OutStage {
    reached_conditional_write: bool,
    skip_out: bool,
    putf: bool,
    notify: Option<Arc<NotifyWaitSet>>,
    sim_output: Option<(Arc<crate::server::record::ParsedLink>, bool)>,
    link_writes: crate::server::record::ProcessActions,
}

/// The hop cycles parked on a chain, innermost last
/// ([`PvDatabase::drive_hops`]): the frames a recursing chain held on the
/// thread's stack. Their records stay claimed on the same [`ProcStack`]. The
/// buffer is the thread's between chains, so a chain's first park does not
/// allocate.
#[derive(Default)]
struct Conts(Vec<Cont>);

thread_local! {
    /// The [`Conts`] buffer no chain on this thread holds.
    static CONT_BUFFER: std::cell::Cell<Vec<Cont>> = const { std::cell::Cell::new(Vec::new()) };
}

impl Conts {
    #[inline(always)]
    fn push(&mut self, cont: Cont) {
        if self.0.capacity() == 0 {
            self.borrow_buffer();
        }
        self.0.push(cont);
    }

    #[cold]
    #[inline(never)]
    fn borrow_buffer(&mut self) {
        self.0 = CONT_BUFFER
            .try_with(std::cell::Cell::take)
            .unwrap_or_default();
    }

    fn pop(&mut self) -> Cont {
        self.0.pop().expect("a parked hop source")
    }

    fn top(&self) -> &Cont {
        self.0.last().expect("a parked hop source")
    }

    fn top_mut(&mut self) -> &mut Cont {
        self.0.last_mut().expect("a parked hop source")
    }

    /// The buffer back to the thread, which keeps the larger of two.
    #[cold]
    #[inline(never)]
    fn return_buffer(&mut self) {
        let mut buffer = std::mem::take(&mut self.0);
        buffer.clear();
        let _ = CONT_BUFFER.try_with(move |kept| {
            let held = kept.take();
            kept.set(if held.capacity() < buffer.capacity() {
                buffer
            } else {
                held
            });
        });
    }
}

impl Drop for Conts {
    #[inline(always)]
    fn drop(&mut self) {
        if self.0.capacity() != 0 {
            self.return_buffer();
        }
    }
}

impl std::fmt::Debug for Conts {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_tuple("Conts").field(&self.0.len()).finish()
    }
}

/// A hop cycle parked at its DB FLNK or OUT target while the target runs from
/// [`PvDatabase::drive_hops`]; [`PvDatabase::resume_cont`] runs the rest once
/// the target has returned.
///
/// Its set stays held by the chain's entry, or by the frame that took it,
/// which drives the chain itself; a gate held by the thread already is all
/// the cycle had.
struct Cont {
    rec: Arc<RecordCell>,
    /// A `dbProcess` frame's cycle, whose unwind the resume runs; a reentered
    /// pass ([`PvDatabase::run_reentered_pass`]) has none.
    claimed: bool,
    /// The cycle's [`PactHold`], up while its target runs: what
    /// [`CycleEndGuard::resumed`] makes it of again.
    in_process_was: bool,
    /// The source PACT the target's `processTarget` holds, put back as the
    /// cycle resumes.
    pact_was: Option<bool>,
    /// What the cycle still owes ([`CycleEndGuard`]).
    owes: Owes,
    after: After,
    /// The target the cycle handed out, which [`PvDatabase::enter_hop`]
    /// enters.
    hop: Hop,
}

/// What a cycle owes after its hop's target: [`CycleTail`] past the FLNK,
/// or past the OUT put.
enum After {
    Flnk(AfterFlnk, FwdLinkRest),
    Out(OutRest),
}

/// What a cycle owes after its FLNK target: [`CycleTail`] past the FLNK.
enum AfterFlnk {
    Sim(CycleStatus),
    Full {
        restamps: bool,
        actions: crate::server::record::ProcessActions,
        status: CycleStatus,
    },
}

/// The `processTarget` a parked cycle hands out, with the source's PUTF and
/// wait-set.
struct Hop {
    to: HopTo,
    putf: bool,
    notify: Option<Arc<NotifyWaitSet>>,
}

enum HopTo {
    /// C `dbScanFwdLink`'s.
    Flnk(super::RecordIdx),
    /// `dbDbPutValue`'s, on the lent target of the cycle's OUT put.
    Out(super::links::OutHop),
}

/// A [`HopTo`]'s target as its gate admitted it.
enum HopTarget<'d> {
    Db(&'d Arc<RecordCell>),
    Lent(ManuallyDrop<Arc<RecordCell>>),
}

/// A target's status as [`PvDatabase::drive_hops`] carries it to the cycle
/// that resumes on it: a word where a [`CaResult`] is twelve, an error being
/// rare.
type HopResult = Result<(), Box<CaError>>;

/// The cycles a [`PvDatabase::drive_hops`] runs above `base`: a panic
/// unwinding out of the driver abandons each as unwinding its frame would
/// have ended it.
struct HopChain<'a, 'v> {
    db: &'a PvDatabase,
    visited: &'v mut ProcStack,
    base: usize,
}

impl Drop for HopChain<'_, '_> {
    #[inline(always)]
    fn drop(&mut self) {
        if self.visited.parked() > self.base {
            self.abandon();
        }
    }
}

impl HopChain<'_, '_> {
    #[cold]
    #[inline(never)]
    fn abandon(&mut self) {
        while self.visited.parked() > self.base {
            let cont = self.visited.conts.pop();
            self.db.abandon_cont(cont);
        }
    }
}

/// The stack a thread keeps under the last target it recurses into: that
/// cycle's own calls, the hop frame below it and the driver. Four times a
/// debug build's need: 20000-deep FLNK and OUT PP chains on a `cbLow` stack
/// ran with 64 KiB and overflowed with 32.
const HOP_STACK_MARGIN: usize = 256 * 1024;

/// [`HOP_FLOOR`] before the thread's first target has read its stack.
const FLOOR_UNREAD: usize = usize::MAX;
/// [`HOP_FLOOR`] where every target asks [`hop_floor`]: the thread has no
/// stack bound to read, or a test rule.
const FLOOR_ASK: usize = usize::MAX - 1;

thread_local! {
    /// The address a target must be entered above to recurse on this thread.
    static HOP_FLOOR: std::cell::Cell<usize> = const { std::cell::Cell::new(FLOOR_UNREAD) };
}

/// Whether a target entered here recurses, its hops processed in its frame
/// as C's `processTarget` does, or runs as a hop frame that parks at each:
/// the thread has [`HOP_STACK_MARGIN`] left below this frame. The order is
/// the same either way.
#[inline(always)]
fn hop_recurses() -> bool {
    let here = 0u8;
    let at = std::ptr::addr_of!(here).addr();
    let floor = HOP_FLOOR.with(std::cell::Cell::get);
    if at > floor {
        return true;
    }
    floor >= FLOOR_ASK && hop_floor::ask(at, floor)
}

/// The hop rule's floor on the calling thread, which a test sets.
#[doc(hidden)]
pub mod hop_floor {
    use super::{FLOOR_ASK, FLOOR_UNREAD, HOP_FLOOR, HOP_STACK_MARGIN};
    use std::cell::RefCell;

    thread_local! {
        static LOG: RefCell<Option<Vec<usize>>> = const { RefCell::new(None) };
    }

    /// Where a target entered on this thread recurses.
    pub enum Rule {
        /// Above the low end of the thread's stack plus the margin.
        Os,
        /// Everywhere, each address a target is entered at logged
        /// ([`take_log`]).
        Log,
        /// Above `floor`, an address on the thread's stack.
        Floor(usize),
        /// Nowhere: every target is a hop frame.
        Park,
    }

    pub fn set(rule: Rule) {
        let (floor, log) = match rule {
            Rule::Os => (FLOOR_UNREAD, None),
            Rule::Log => (FLOOR_ASK, Some(Vec::new())),
            Rule::Floor(floor) => (floor.min(FLOOR_ASK - 1), None),
            Rule::Park => (FLOOR_ASK, None),
        };
        HOP_FLOOR.with(|f| f.set(floor));
        LOG.with(|l| *l.borrow_mut() = log);
    }

    /// The addresses [`Rule::Log`] logged, in entry order.
    pub fn take_log() -> Vec<usize> {
        LOG.with(|l| l.borrow_mut().take().unwrap_or_default())
    }

    /// [`super::hop_recurses`] at a floor that is no address.
    #[cold]
    #[inline(never)]
    pub(super) fn ask(at: usize, floor: usize) -> bool {
        if floor == FLOOR_UNREAD {
            let floor = crate::runtime::task::current_thread_stack_low()
                .and_then(|low| low.checked_add(HOP_STACK_MARGIN))
                .map_or(FLOOR_ASK, |floor| floor.min(FLOOR_ASK - 1));
            HOP_FLOOR.with(|f| f.set(floor));
            return at > floor;
        }
        LOG.with(|l| l.borrow_mut().as_mut().map(|log| log.push(at)).is_some())
    }
}

/// C `swaitRecord.c::process` (lines 425-481) on a deferring cycle:
/// `schedOutput` armed the ODLY watchdog (`async=TRUE`), so `process` ran
/// `monitor()` but skipped the `if(!async){recGblFwdLink; pact=FALSE;}`
/// tail, and the deferred `execOutput` (the scheduled `ReprocessAfter`
/// reprocess at delay-END) runs the OUT write, OEVT and FLNK. PACT is held
/// across the wait so a foreign `dbProcess` bails at the entry guard (C
/// keeps the record ACTIVE on the watchdog, swaitRecord.c:716), gated on
/// the `ReprocessAfter` that releases it. The tail's deferred-actions site
/// dispatches that `ReprocessAfter`; an `execute_process_actions_in` in the
/// cycle would enlarge its recursive frame (one overflowed the stack in the
/// deep-chain tests). The delaying cycle withholds `recGblFwdLink`, so PUTF
/// and RPRO stay for the continuation that makes the call.
#[cfg_attr(not(debug_assertions), inline(always))]
fn hold_deferred_pact(
    guard: &mut DataGuard<'_>,
    defers_output: bool,
    actions: &crate::server::record::ProcessActions,
) {
    if defers_output {
        let holds_pact_until_continuation = actions
            .iter()
            .any(|a| matches!(a, crate::server::record::ProcessAction::ReprocessAfter(_)));
        if holds_pact_until_continuation {
            guard.hold().enter_pact();
        }
    }
}

struct DataGuard<'a> {
    /// The frame's record, reached through the set the frame took at its
    /// entry. A `DataGuard` exists only inside a frame that holds it, so a
    /// hold is the borrow flag alone and never asks the thread or the set
    /// again.
    rec: InFrame<'a>,
    held: Option<crate::server::record::record_instance::HeldMut<'a>>,
}

impl<'a> DataGuard<'a> {
    fn new(rec: InFrame<'a>) -> Self {
        Self { rec, held: None }
    }

    /// The instance under the guard — taken now if the last boundary released it.
    ///
    /// `always`, as is [`Self::hold_in`]: the body asks a dozen times per
    /// cycle and the answer is a loaded pointer whenever the guard is held.
    /// Left to the inliner, one more caller of [`RecordCell::write`] flipped
    /// it out of line, at 150 instructions of frame per cycle.
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn hold(&mut self) -> &mut RecordInstance {
        let rec = self.rec;
        self.held.get_or_insert_with(|| rec.write())
    }

    /// [`Self::hold`] with the set guard alongside, for the link reads of
    /// the same set ([`RecordCell::read_in`]).
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn hold_in(&mut self) -> (&mut RecordInstance, &crate::server::database::SetGuard) {
        let rec = self.rec;
        self.held.get_or_insert_with(|| rec.write()).split()
    }

    /// Give the guard up ahead of work that may lock another record, or this one.
    fn release(&mut self) {
        self.held = None;
    }

    /// The driver callbacks owed to the record from inside a dset call that
    /// has returned, its device back ([`InFrame::run_owed_callbacks`]): run
    /// with the guard given up. Asked through the frame's
    /// [`InFrame::callbacks_owed`], so a return owed nothing keeps its held
    /// instance and pays the one test.
    #[cold]
    #[inline(never)]
    fn run_owed_callbacks(&mut self) {
        self.release();
        self.rec.run_owed_callbacks();
    }
}

/// C posts by hand inside `process()` whatever it then returns
/// (`sscanRecord.c:1040-1050`). The frame's guard drops on every exit of the
/// cycle, so what an early or failed exit left marked posts in this cycle; the
/// complete path drained its own ahead of `monitor()`.
impl Drop for DataGuard<'_> {
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn drop(&mut self) {
        if self.rec.process_plan().hooks.has(CycleHooks::HAND_POSTED) {
            post_hand_marks(self);
        }
    }
}

/// What the input stage hands the rest of the cycle. See
/// [`PvDatabase::fetch_input_stage`].
struct InputStage {
    is_soft: bool,
    /// The multi-input links whose fetch produced a value, one bit per slot
    /// of the record's own `multi_input_links` — C's `RTN_SUCCESS(dbGetLink)`
    /// per link, recorded at no cost and delivered as the bits it is
    /// ([`crate::server::record::ResolvedInputLinks`]), so every type's
    /// report is made.
    resolved: u64,
    /// What the link reads produced. `Reads::None` is the cycle that had
    /// nothing to read — a stock `calc` — and costs that cycle one tag, where
    /// a struct of empty results cost it every field's write and drop.
    reads: ManuallyDrop<Reads>,
}

/// What an [`InputStage`] read. `Inp` is the cycle whose only read is the soft
/// INP, which builds no [`LinkInputs`] to hold its value; `Typed` is that read
/// at a [`SoftRead`] request, which owns nothing. `Inp` leads so that
/// `None` and `Typed` take the last niches and the drop test is one compare.
enum Reads {
    Inp(Option<EpicsValue>),
    None,
    Typed(Option<SoftReading>),
    Links(LinkInputs),
}

/// `reads` is `ManuallyDrop` so that a stage which read nothing, the cycle
/// most records run, drops as one inline tag compare; the glue for what a
/// read produced is called only when there is something to free.
impl Drop for InputStage {
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn drop(&mut self) {
        if !matches!(*self.reads, Reads::None | Reads::Typed(_)) {
            self.drop_reads();
        }
    }
}

impl InputStage {
    #[cold]
    #[inline(never)]
    fn drop_reads(&mut self) {
        // SAFETY: called once, from `Drop`; `reads` is not used after.
        unsafe { ManuallyDrop::drop(&mut self.reads) }
    }

    fn links(&self) -> Option<&LinkInputs> {
        match &*self.reads {
            Reads::Links(links) => Some(links),
            _ => None,
        }
    }

    fn links_mut(&mut self) -> Option<&mut LinkInputs> {
        match &mut *self.reads {
            Reads::Links(links) => Some(links),
            _ => None,
        }
    }

    /// The links, made if the stage has none yet; an `Inp` value moves in.
    fn links_or_none(&mut self) -> &mut LinkInputs {
        if !matches!(*self.reads, Reads::Links(_)) {
            let mut links = LinkInputs::none();
            links.inp_value = self.take_inp_value();
            *self.reads = Reads::Links(links);
        }
        match &mut *self.reads {
            Reads::Links(links) => links,
            _ => unreachable!(),
        }
    }

    fn take_inp_value(&mut self) -> Option<EpicsValue> {
        match &mut *self.reads {
            Reads::Inp(value) => value.take(),
            Reads::Typed(reading) => reading.take().map(SoftReading::into_value),
            Reads::Links(links) => links.inp_value.take(),
            Reads::None => None,
        }
    }

    /// The soft INP read, in the shape it was read in.
    fn take_inp(&mut self) -> Option<InpRead> {
        match &mut *self.reads {
            Reads::Typed(reading) => reading.take().map(InpRead::Typed),
            Reads::Inp(value) => value.take().map(InpRead::Value),
            Reads::Links(links) => links.inp_value.take().map(InpRead::Value),
            Reads::None => None,
        }
    }
}

/// A soft INP read to apply: bare at a [`SoftRead`] request, wrapped at any
/// other.
enum InpRead {
    Typed(SoftReading),
    Value(EpicsValue),
}

/// C's `PN_LINK` for a SoftCallback INP: `add_record` found the channel
/// locally (`dbChannelCreate`) whatever its `CA` flag said, and kept only the
/// severity bits (`devAiSoftCallback.c:113-115`), so it is read and notified
/// as a local NPP DB link. `None` for a link that is neither DB nor CA.
fn pn_link(inp: &crate::server::record::ParsedLink) -> Option<crate::server::record::ParsedLink> {
    use crate::server::record::{DbLink, LinkFieldType, LinkProcessPolicy, ParsedLink};
    let (pv, ms) = match inp {
        ParsedLink::Db(db) => (db.pvname().clone(), db.monitor_switch),
        ParsedLink::Ca(ca) => (ca.pv.clone(), ca.monitor_switch),
        _ => return None,
    };
    Some(ParsedLink::db(DbLink::new(
        &pv,
        LinkProcessPolicy::NoProcess,
        ms,
        LinkFieldType::In,
    )))
}

/// The cycle's slot for the INP value [`CyclePlan::DbSoftIn`](crate::server::record::record_instance::CyclePlan::DbSoftIn) read, present in
/// the arm that reads one and a zero-sized nothing in every other, so those
/// arms carry no drop glue. The slot means one thing: the value to apply.
struct Arm<const DB_INP: bool>;

trait ArmInp {
    type Slot: Default + SoftDbSlot;
}

impl ArmInp for Arm<false> {
    type Slot = ();
}

impl ArmInp for Arm<true> {
    type Slot = Option<f64>;
}

trait SoftDbSlot {
    fn set(&mut self, value: Option<f64>);
    fn take(&mut self) -> Option<f64>;
}

impl SoftDbSlot for () {
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn set(&mut self, _: Option<f64>) {}
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn take(&mut self) -> Option<f64> {
        None
    }
}

impl SoftDbSlot for Option<f64> {
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn set(&mut self, value: Option<f64>) {
        *self = value;
    }
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn take(&mut self) -> Option<f64> {
        Option::take(self)
    }
}

/// What a soft DB-link INP read hands back: the source value at the type the
/// dset asked for. `f64` is the arm whose request is `DBR_DOUBLE`, and
/// [`SoftReading`] any [`SoftRead`] request, both reaching the record bare;
/// [`EpicsValue`] is every other request.
trait SoftDbValue: Sized {
    /// The request the value is read at.
    type Request: Copy;
    /// What a failed read left in the reader's INP buffer: nothing but for
    /// an array read.
    type Left;
    /// `None` is a failed read.
    fn read(
        db: &PvDatabase,
        held: &crate::server::database::SetGuard,
        link: &crate::server::record::ParsedLink,
        at: &crate::server::record::record_instance::ResolvedTarget,
        reader: super::links::HeldReaderAt<'_, '_>,
        request: Self::Request,
    ) -> (Option<Self>, Self::Left, Option<super::links::SourceAlarm>);
    /// Lands [`Self::Left`] in the reader's INP buffer.
    fn land(left: Self::Left, record: &mut dyn crate::server::record::Record);
    /// `request` at `n` elements ([`LinkReadAs::asking`](crate::server::record::LinkReadAs::asking)):
    /// a scalar one is one element already.
    fn asking(request: Self::Request, _n: usize) -> Self::Request {
        request
    }
}

impl SoftDbValue for f64 {
    type Request = ();
    type Left = ();

    #[cfg_attr(not(debug_assertions), inline(always))]
    fn read(
        db: &PvDatabase,
        held: &crate::server::database::SetGuard,
        link: &crate::server::record::ParsedLink,
        at: &crate::server::record::record_instance::ResolvedTarget,
        _: super::links::HeldReaderAt<'_, '_>,
        _: (),
    ) -> (Option<f64>, (), Option<super::links::SourceAlarm>) {
        match link {
            crate::server::record::ParsedLink::Db(d) => {
                let (value, alarm) = db.read_db_link_f64_at(held, d, at);
                (value, (), alarm)
            }
            _ => (None, (), None),
        }
    }

    #[cfg_attr(not(debug_assertions), inline(always))]
    fn land(_: (), _: &mut dyn crate::server::record::Record) {}
}

impl SoftDbValue for SoftReading {
    type Request = SoftRead;
    type Left = ();

    /// A `DBF_DOUBLE` VAL slot converts from its `f64`; every other source
    /// takes the link layer's conversion at the same request.
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn read(
        db: &PvDatabase,
        held: &crate::server::database::SetGuard,
        link: &crate::server::record::ParsedLink,
        at: &crate::server::record::record_instance::ResolvedTarget,
        reader: super::links::HeldReaderAt<'_, '_>,
        read: SoftRead,
    ) -> (Option<SoftReading>, (), Option<super::links::SourceAlarm>) {
        let crate::server::record::ParsedLink::Db(d) = link else {
            return (None, (), None);
        };
        if read == SoftRead::Double || at.f64_slot.is_some() {
            let (value, alarm) = db.read_db_link_f64_at(held, d, at);
            return (value.map(|v| read.reading_of_f64(v)), (), alarm);
        }
        match db.read_db_link_as_at(held, Some(reader), link, at, read.read_as(), ReadDest::None) {
            (Ok(value), alarm) => match read.reading_of(&value) {
                Some(reading) => (Some(reading), (), alarm),
                None => (None, (), None),
            },
            _ => (None, (), None),
        }
    }

    #[cfg_attr(not(debug_assertions), inline(always))]
    fn land(_: (), _: &mut dyn crate::server::record::Record) {}
}

impl SoftDbValue for EpicsValue {
    type Request = crate::server::record::LinkReadAs;
    type Left = super::links::ReadLeft;

    #[cfg_attr(not(debug_assertions), inline(always))]
    fn read(
        db: &PvDatabase,
        held: &crate::server::database::SetGuard,
        link: &crate::server::record::ParsedLink,
        at: &crate::server::record::record_instance::ResolvedTarget,
        reader: super::links::HeldReaderAt<'_, '_>,
        read_as: crate::server::record::LinkReadAs,
    ) -> (
        Option<EpicsValue>,
        super::links::ReadLeft,
        Option<super::links::SourceAlarm>,
    ) {
        let dest = ReadDest::Record(&*reader.1.record, "INP");
        match db.read_db_link_as_at(held, Some(reader), link, at, read_as, dest) {
            (Ok(value), alarm) => (Some(value), None, alarm),
            (Err(left), alarm) => (None, left, alarm),
        }
    }

    #[cfg_attr(not(debug_assertions), inline(always))]
    fn land(left: super::links::ReadLeft, record: &mut dyn crate::server::record::Record) {
        if let Some(left) = left {
            record.land_failed_array_read("INP", *left);
        }
    }

    fn asking(
        read_as: crate::server::record::LinkReadAs,
        n: usize,
    ) -> crate::server::record::LinkReadAs {
        read_as.asking(n)
    }
}

/// The per-link results of one input stage, present only for a cycle that
/// read at least one link.
struct LinkInputs {
    inp_value: Option<EpicsValue>,
    /// The record refused INP's count
    /// ([`Record::set_inp_nelements`](crate::server::record::Record::set_inp_nelements)),
    /// so the cycle read no INP and no read failed.
    inp_refused: bool,
    inp_source_time: Option<crate::types::WallTime>,
    resolved_link_fields: Vec<&'static str>,
    /// The `sel` NVL read as the index `SELN` takes (C `dbGetLink(&nvl,
    /// DBR_USHORT, &seln)`), kept apart from [`RareInputs`] so a `sel` cycle
    /// does not allocate one for a `u16`.
    sel_seln: Option<u16>,
    /// The closed-loop DOL read, with its OIF; `None` when the cycle read no
    /// DOL. Inline, since every `ao`/`bo`/`dfanout` cycle carries one.
    dol_fetch: Option<crate::server::recgbl::simm::LinkFetch>,
    dol_oif: i16,
    /// C's `if (status)` on the DOL read — kept past `dol_fetch`'s `take`.
    dol_read_failed: bool,
    link_alarms: LinkAlarms,
    /// The reads only a closed-loop DOL, `sel`, a string-input type or `aSub`
    /// make. Boxed so the cycle that has none of them — every `ai` — drops
    /// one null pointer, not six owners.
    rare: Option<Box<RareInputs>>,
}

/// The input links' alarms a cycle folds under its hold, C's
/// `recGblInheritSevrMsg` in each `dbGetLink`. Almost every alarmed cycle has
/// one (its INP), held inline so an alarmed input allocates nothing.
type LinkAlarms = smallvec::SmallVec<
    [(
        crate::server::record::MonitorSwitch,
        super::links::LinkAlarm,
    ); 1],
>;

/// See [`LinkInputs::rare`].
struct RareInputs {
    string_input_values: Vec<(String, EpicsValue)>,
    asub_dynamic: Option<AsubDynamicSub>,
}

impl InputStage {
    /// The stage's result for a cycle that had nothing to read: what the
    /// fetch produces when every link it would ask is unset.
    fn none(is_soft: bool, resolved: u64) -> Self {
        Self {
            is_soft,
            resolved,
            reads: ManuallyDrop::new(Reads::None),
        }
    }
}

impl LinkInputs {
    /// No link read anything — the shape a later stage fills in when it has a
    /// result of its own to record (the pre-process `ReadDbLink` reads).
    fn none() -> Self {
        Self {
            inp_value: None,
            inp_refused: false,
            inp_source_time: None,
            rare: None,
            sel_seln: None,
            dol_fetch: None,
            dol_oif: 0,
            dol_read_failed: false,
            resolved_link_fields: Vec::new(),
            link_alarms: LinkAlarms::new(),
        }
    }
}

/// C `dbProcess`'s `disa == disv` return (`dbAccess.c:570-593`). DISS is
/// read here, after the SDIS read that may have written it (`:582`). The
/// engine arm expands it in place: called out of line, even cold, it cost
/// calc ~30 instructions a cycle that never takes it. The owned arm reaches
/// it through [`PvDatabase::process_disabled`].
macro_rules! disabled_exit {
    ($db:expr, $name:ident, $guard:ident, $traced:ident) => {{
        let exit = {
            let instance = $guard.hold();
            // C `dbAccess.c:570-571`.
            if $traced {
                trace_dbprocess(format_args!("dbProcess of Disabled '{}'", instance.name));
            }
            // C `dbAccess.c:575-577` — clear rpro/putf and arm
            // notifyCompletion BEFORE the alarm check. Disabled
            // records skip processing entirely, so any pending
            // reprocess request is dropped (the next non-
            // disabled cycle will pick up fresh state) and the
            // CA put-notify caller must be released. A disabled
            // record drives no FLNK/OUT chain, so leaving the
            // wait-set here is its whole contribution.
            instance.common.rpro = 0;
            instance.common.putf = false;

            // C `dbAccess.c:579-580` — a record already in DISABLE_ALARM
            // skips the transition and its NSTA/NSEV clear, so a LINK alarm
            // the SDIS read raised stays pending for the next enabled cycle.
            if instance.common.stat != crate::server::recgbl::alarm_status::DISABLE_ALARM {
                use crate::server::recgbl::EventMask;
                instance.common.sevr =
                    crate::server::record::AlarmSeverity::from_u16(instance.common.diss as u16);
                instance.common.stat = crate::server::recgbl::alarm_status::DISABLE_ALARM;
                instance.common.nsev = crate::server::record::AlarmSeverity::NoAlarm;
                instance.common.nsta = 0;
                // C `dbAccess.c:586-593` posts each field with
                // its own mask:
                //   db_post_events(&stat, DBE_VALUE);
                //   db_post_events(&sevr, DBE_VALUE);
                //   db_post_events(&val,  DBE_VALUE|DBE_ALARM);
                // STAT/SEVR get DBE_VALUE only — a DBE_ALARM-only
                // subscriber on `.STAT`/`.SEVR` must NOT receive
                // this disable event. Only the value field
                // carries DBE_ALARM.
                instance.notify_field("STAT", EventMask::VALUE);
                instance.notify_field("SEVR", EventMask::VALUE);
                instance.notify_field("VAL", EventMask::VALUE | EventMask::ALARM);
            }
            // C `dbAccess.c:622-623`, at `all_done`.
            instance.leave_notify()
        };
        $guard.release();
        $db.apply_pact_exit($name, exit);
    }};
}

impl PvDatabase {
    /// Process a record by name, as a C `dbProcess` does.
    /// Alias-aware (epics-base PR #336).
    pub async fn process_record(&self, name: impl AsRef<[u8]>) -> CaResult<()> {
        let name = name.as_ref();
        // Delegate to the canonical engine path so a direct process fetches
        // input links (DOL/INPx), runs the record body, evaluates alarms,
        // writes outputs and dispatches FLNK exactly as a C `dbProcess` does.
        // Acquires the entry record's advisory write gate (foreign caller).
        let mut visited = ProcStack::new();
        self.process_record_with_links(name, &mut visited).await
    }

    /// Process a record with full link handling (INP -> process -> alarms -> OUT -> FLNK).
    /// Uses the visited set for cycle detection.
    ///
    /// Foreign-caller entry: FLNK dispatch, scan loop, scan_event, CA put,
    /// process(PROC=1) etc. Hits the PACT entry guard (mirrors C `dbProcess`
    /// at `dbAccess.c:537-559`) when the record is mid-async.
    ///
    /// this is a *foreign* full-processing entry, so it acquires
    /// the record's advisory write gate (`dbScanLock` analogue) for the
    /// entry record before processing. A QSRV atomic group or pvalink
    /// atomic scan-on-update epoch that holds `lock_records` over the
    /// same record blocks a foreign scan/event/FLNK-dispatch caller
    /// here, and vice versa — restoring the `DBManyLock` exclusion. The
    /// recursive FLNK / OUT / CP fan-out within one chain does NOT
    /// re-acquire the gate (`process_record_with_links_recursive_at`),
    /// mirroring C `processTarget` (`dbDbLink.c:436`) which asserts the
    /// target's lock set is already owned by the calling thread; the
    /// `visited` cycle guard prevents re-processing the entry record.
    pub fn process_record_with_links<'a>(
        &'a self,
        name: &'a (impl AsRef<[u8]> + ?Sized),
        visited: &'a mut ProcStack,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = CaResult<()>> + Send + 'a>> {
        let name = name.as_ref();
        Box::pin(async move { self.process_record_with_links_sync(name, visited) })
    }

    /// The same frame as [`Self::process_record_with_links`], called directly.
    ///
    /// `run_process_frame` and everything under it is synchronous — the H6
    /// contract the body's doc states — so the future the entry above hands
    /// back resolves without ever yielding, and its `Box::pin` is an
    /// allocation per record per scan cycle for nothing. A sweep already runs
    /// on a thread it is allowed to occupy, so it takes the frame directly.
    pub(crate) fn process_record_with_links_sync(
        &self,
        name: &[u8],
        visited: &mut ProcStack,
    ) -> CaResult<()> {
        self.run_process_frame(ProcessTarget::Name(name), visited, true, false, false)
    }

    /// [`Self::process_record_with_links_sync`] for a caller that already
    /// holds the instance — a scan sweep, whose list carries the handle beside
    /// the name it is walking.
    pub(crate) fn process_record_with_links_resolved(
        &self,
        name: &[u8],
        rec: &Arc<RecordCell>,
        visited: &mut ProcStack,
    ) -> CaResult<()> {
        self.run_process_frame(
            ProcessTarget::Resolved(name, rec),
            visited,
            true,
            false,
            false,
        )
    }

    /// Driver-callback (`asyn:READBACK`) full-processing entry.
    ///
    /// The single owner of this entry is the I/O Intr wiring
    /// (`crate::server::ioc_app::setup_io_intr` and its `ioc_builder`
    /// twin): its pump processes a record because the driver
    /// fired an interrupt callback, not because of a client put / FLNK /
    /// scan. `device_callback = true` tells
    /// `Self::run_process_frame` that, for an *output*
    /// record, this cycle must READ the callback value back into VAL and
    /// MUST NOT write it to the driver — C `devAsynInt32.c::processBo`
    /// (and `processAo`/`processLongout`/…) take the readback branch when
    /// `newOutputCallbackValue` is set, never `processCallbackOutput`'s
    /// `write()`. Without this, the readback re-asserts the setpoint and
    /// re-triggers the driver (e.g. AD `Acquire` looping). Input records
    /// (`!can_device_write`) are unaffected: their read stage already
    /// runs, and the no-write gate is keyed on the record being an output.
    ///
    /// Acquires the entry record's advisory write gate exactly like
    /// [`Self::process_record_with_links`] — the callback task is a
    /// foreign caller w.r.t. any QSRV atomic group / pvalink epoch.
    pub fn process_record_readback<'a>(
        &'a self,
        name: &'a (impl AsRef<[u8]> + ?Sized),
        visited: &'a mut ProcStack,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = CaResult<()>> + Send + 'a>> {
        let name = name.as_ref();
        Box::pin(async move { self.process_record_readback_sync(name, visited) })
    }

    /// [`Self::process_record_readback`] called directly, from the I/O Intr
    /// pump's callback run.
    pub(crate) fn process_record_readback_sync(
        &self,
        name: &[u8],
        visited: &mut ProcStack,
    ) -> CaResult<()> {
        self.run_process_frame(ProcessTarget::Name(name), visited, true, false, true)
    }

    /// A cycle that comes while the record's device is lent. C's dset would
    /// run here; ours is on the stack of the call that has it. A pass asked
    /// for during the init is owed, and answered as C answers one of a record
    /// with PACT; any other request fails. Neither leaves anything behind,
    /// PACT least of all: the record is whole again once the device is back.
    /// What a cycle under way holds is that cycle's: a request from inside it
    /// touches none of it, and a pass that resumes it ends it as C's callback
    /// does.
    #[cold]
    fn refuse_lent(
        &self,
        name: &[u8],
        to: LentTo,
        asked: Option<PassKind>,
        cycle_end: &mut CycleEndGuard<'_>,
        guard: &mut DataGuard<'_>,
        visited: &mut ProcStack,
    ) -> CaResult<()> {
        guard.release();
        let nested = cycle_end.in_process.nested();
        let owed = asked.filter(|_| to == LentTo::Init && !nested);
        if owed.is_none() {
            crate::server::recgbl::rec_gbl_record_error(
                &to.refusal().to_string(),
                &String::from_utf8_lossy(name),
                match to {
                    LentTo::Init => "dbProcess: device support is in its init",
                    LentTo::Call => "dbProcess: device support is in its own call",
                },
            );
        }
        if nested {
            cycle_end.owes = Owes::Nothing;
        } else if asked.is_some() {
            cycle_end.owes = Owes::Nothing;
            let instance = guard.hold();
            if let Some(kind) = owed {
                instance.owe_pass(kind);
            }
            instance.common.rpro = 0;
            instance.common.putf = false;
            let exit = instance.leave_notify();
            guard.release();
            self.apply_pact_exit(name, exit);
        } else {
            let rest = self.run_forward_link_tail(name, guard.rec, visited);
            let exit = cycle_end.take_in(guard);
            self.end_process_cycle(name, guard, exit, rest);
        }
        match owed {
            Some(_) => Ok(()),
            None => Err(CaError::ProcessStatus(to.refusal())),
        }
    }

    /// The passes of `rec` its init owes, now that it is over: under one hold
    /// of its lock set, so that no put-notify is restarted between two.
    pub(super) fn run_owed_passes(&self, rec: &Arc<RecordCell>) {
        let _set = self.lock_instance(rec);
        let owed = rec.write().take_owed_passes();
        for kind in owed {
            // A cycle begun since is not this callback's to end.
            if kind == PassKind::Callback && rec.read().holds_pact() {
                continue;
            }
            let _ = self.run_process_frame(
                ProcessTarget::Resolved(rec.name(), rec),
                &mut ProcStack::new(),
                false,
                kind == PassKind::Callback,
                kind == PassKind::Readback,
            );
        }
    }

    /// An output's callback-readback read, in its OUT stage: the device sets
    /// VAL (and states UDF) from the callback; whether the read failed. The
    /// record stamped before it, so a `TIME` that `tsel`'s stamp left to the
    /// device is taken here, with the value it belongs to.
    fn read_callback_value(instance: &mut RecordInstance, tsel: super::TselStamp) -> bool {
        let Some(mut dev) = instance.device.lend(LentTo::Call) else {
            return false;
        };
        let failed = match dev.read_common(&mut *instance.record, &mut instance.common) {
            Ok(outcome) => {
                use crate::server::device_support::DeviceUdf;
                match outcome.udf() {
                    DeviceUdf::Untouched => {}
                    DeviceUdf::Defined => instance.common.udf = 0,
                    DeviceUdf::Undefined => instance.common.udf = 1,
                }
                outcome.status.read_failed()
            }
            Err(_) => true,
        };
        instance.device.give_back(dev);
        if tsel.left_time_to_device(&instance.common) {
            Self::take_device_time(instance);
        }
        failed
    }

    /// Store the time and the tag the device gave with its last value. C
    /// device support writes `prec->time` and `prec->utag` itself; they are
    /// read in one borrow, so the pair is of one value.
    #[inline(always)]
    fn take_device_time(instance: &mut RecordInstance) {
        let Some(dev) = instance.device.here() else {
            return;
        };
        let (time, utag) = (dev.last_timestamp(), dev.last_utag());
        if let Some(time) = time {
            instance.common.time = time;
        }
        if let Some(utag) = utag {
            instance.common.utag = utag;
        }
    }

    /// Arm the frame's output driver-callback cycle before its readback pass
    /// — see [`crate::server::device_support::DeviceSupport::arm_readback_callback`].
    #[cold]
    fn arm_readback_callback(rec: InFrame<'_>) {
        let mut instance = rec.write();
        let Some(dev) = instance.device.here_mut() else {
            return;
        };
        use crate::server::device_support::DeviceUdf;
        match dev.arm_readback_callback() {
            DeviceUdf::Untouched => {}
            DeviceUdf::Defined => instance.common.udf = 0,
            DeviceUdf::Undefined => instance.common.udf = 1,
        }
    }

    /// Reconcile the frame's output driver-callback cycle after its readback
    /// pass — see
    /// [`crate::server::device_support::DeviceSupport::reconcile_readback_callback`].
    #[cold]
    fn reconcile_readback_callback(rec: InFrame<'_>) {
        if let Some(dev) = rec.write().device.here_mut() {
            dev.reconcile_readback_callback();
        }
    }

    /// full-processing entry for a caller that already owns the
    /// record's advisory write gate via [`PvDatabase::lock_records`] —
    /// the QSRV atomic group GET/PUT and the pvalink atomic
    /// scan-on-update epoch. The advisory gate is not
    /// reentrant; a transaction owner holding `lock_records` over the
    /// member set MUST use this entry to scan a member record, or it
    /// would deadlock against its own epoch guard. Foreign (non-owner)
    /// callers must use [`Self::process_record_with_links`] so the gate
    /// is taken.
    ///
    /// Synchronous: the gate is already held by the caller, so this entry has
    /// nothing to wait for. It goes straight to
    /// `process_record_with_links_body`, which is where the H6
    /// no-suspension contract lives.
    pub fn process_record_with_links_already_locked(
        &self,
        name: impl AsRef<[u8]>,
        visited: &mut ProcStack,
    ) -> CaResult<()> {
        let name = name.as_ref();
        self.run_process_frame(ProcessTarget::Name(name), visited, false, false, false)
    }

    /// One record's process frame: entry bookkeeping, the optional advisory
    /// write gate, the cycle, and the unwind that takes this frame's cycle
    /// marker back out of `visited`.
    ///
    /// **Invariant:** a name is in `visited` exactly while its frame is on the
    /// CURRENT PROCESS STACK — never "somewhere earlier in this cascade".
    /// Both of C's equivalents are stack conditions and nothing else:
    /// `processTarget` claims `procThread` at `dbDbLink.c:502-504` and clears
    /// it at `:521-526`, around one `dbProcess`; `dbProcess` itself tests
    /// `precord->pact` (`dbAccess.c:537`), set for the duration of a cycle.
    /// There is no set of already-processed records anywhere in C, and
    /// `dbProcess(pdst)` at `dbDbLink.c:511` is unconditional.
    ///
    /// **Owner/gate:** this function. [`Self::process_entry_prelude`]
    /// returning `Some` means THIS frame inserted the name, and this is the
    /// only place that takes it out again, or [`Self::resume_cont`] for a
    /// frame that parked at its FLNK. A `Some` returning through any
    /// other path would leave a marker outliving the stack it describes, and
    /// the guard would start refusing records C processes again — which is
    /// exactly what a diamond FLNK (`F` → `A`,`B`; `A` → `C`; `B` → `C`) hit.
    fn run_process_frame(
        &self,
        target: ProcessTarget<'_>,
        visited: &mut ProcStack,
        acquire_gate: bool,
        is_continuation: bool,
        device_callback: bool,
    ) -> CaResult<()> {
        self.process_frame::<false>(
            target,
            visited,
            acquire_gate,
            is_continuation,
            device_callback,
        )
    }

    /// [`Self::run_process_frame`] for a FLNK/OUT/CP target. The name must
    /// end in `run_process_frame`: the PT rigs count cycles by its entries.
    ///
    /// The target recurses as the entry's cycle does while the thread has
    /// the stack for it ([`hop_recurses`]); below that its cycle runs in a
    /// hop frame of its own, which parks on `visited` at a hop instead of
    /// processing the hop's target ([`Self::drive_hops`]).
    #[inline(never)]
    fn recursive_run_process_frame(
        &self,
        name: &[u8],
        rec: &Arc<RecordCell>,
        visited: &mut ProcStack,
    ) -> CaResult<()> {
        let target = ProcessTarget::Resolved(name, rec);
        if hop_recurses() {
            return self.process_frame::<false>(target, visited, false, false, false);
        }
        self.process_frame::<true>(target, visited, false, false, false)
    }

    #[inline(always)]
    fn process_frame<const HOP: bool>(
        &self,
        target: ProcessTarget<'_>,
        visited: &mut ProcStack,
        acquire_gate: bool,
        is_continuation: bool,
        mut device_callback: bool,
    ) -> CaResult<()> {
        // A `None` here found the name already present, so the marker is the
        // outer frame's and there is nothing to unwind.
        // Holds the registry's share of the name when the frame looked the
        // record up; `name` borrows it or the scan snapshot. A plain slice
        // stays in registers, where a borrowed-or-shared enum was spilled.
        let mut looked_up = None;
        let Some((name, rec)) = self.process_entry_prelude(target, &mut looked_up, visited)? else {
            return Ok(());
        };

        // advisory write gate (`dbScanLock(precord)` analogue).
        // A foreign full-processing entry (scan loop, scan_event, FLNK
        // dispatch from another chain, CA put, PINI/startup) acquires
        // the entry record's gate so it cannot interleave with a QSRV
        // atomic group or a pvalink atomic scan epoch holding
        // `lock_records` over the same record. `name` is already the
        // alias-resolved canonical name, the same key `lock_records`
        // uses. Not acquired when `acquire_gate` is false: either a
        // transaction owner already holds the gate via `lock_records`
        // (`process_record_with_links_already_locked`), or this is a
        // recursive FLNK/OUT/CP call within one chain
        // (`process_record_with_links_recursive_at`) — C `processTarget`
        // processes a link target under the lock set the caller already
        // owns, and re-acquiring would deadlock the non-reentrant gate.
        let record_gate = if acquire_gate {
            FrameGate::Taken(self.lock_instance(rec))
        } else {
            FrameGate::of_held(rec.lock_record())
        };

        // Breakpoint hook, C `dbAccess.c:504-515`:
        //
        //     if (lset_stack_count != 0) {
        //         if (dbBkpt(precord)) goto all_done;
        //     }
        //
        // guarding both the hook and its "skip record support" answer. Here
        // the guard is the `ArcSwapOption` load: `None` for a database nobody
        // is debugging, so this costs one relaxed atomic per processed record
        // where C costs one comparison.
        //
        // Under the gate, as C's `dbProcess` runs under `dbScanLock`: the
        // hook reads the record and orders the lock set before the
        // breakpoint stack, the one order every debugger path uses. A stop
        // parks the calling thread with the set given up — C drops
        // `dbScanLock` before `epicsThreadSuspendSelf` (`dbBkpt.c:794-796`)
        // — so `dbb`/`dbd`/`dbc`/`dbs` keep working and the set's other
        // records keep processing while one is stopped. The thread that
        // parks is never a runtime worker: the hook hands foreign processing
        // to the lock set's own continuation thread and returns `PutOff`, and
        // only that thread reaches the parking arm.
        //
        // The TPRO trace shares the gate (`dbAccess.c:519-526`, `:620-621`):
        // a TPRO record turns its set's trace on until it returns, FLNK chain
        // included. A continuation is C's `prset->process`, past both.
        let mut traced = false;
        if debug_armed() && !is_continuation {
            if let Some(table) = self.breakpoints_if_debugging() {
                use crate::server::database::breakpoint::Before;
                let before = table.before_process(self, name, device_callback);
                if before != Before::Run {
                    // C's `goto all_done`, which unwinds the same way the normal
                    // path does. `visited` was inserted by the prelude above and
                    // this frame owns it, so it comes out here as it would below.
                    if device_callback {
                        let frame = record_gate.frame(rec);
                        if before == Before::PutOff {
                            if let Some(dev) = frame.write().device.here_mut() {
                                dev.put_off_readback_callback();
                            }
                        } else {
                            Self::arm_readback_callback(frame);
                            Self::reconcile_readback_callback(frame);
                        }
                    }
                    visited.release(rec);
                    return Ok(());
                }
                device_callback |= table.goes_on_as_callback(name);
            }
            let frame = record_gate.frame(rec);
            traced = frame.trace_enter(frame.read().common.tpro != 0);
        }

        // C `outputCallbackCallback` arms, runs `dbProcess` and reconciles
        // under one `dbScanLock` (devAsynInt32.c:627-645), so no other pass
        // of the record runs between the arm and the pass it armed: a stop
        // above gives the set up, so the arm comes after it. A pass that
        // never reaches the read stage (PACT) leaves the arm set, and
        // reconcile drops the stale ring entry as C's `getCallbackValue`
        // fallback does.
        if device_callback {
            Self::arm_readback_callback(record_gate.frame(rec));
        }

        visited.begin_run(record_gate.frame(rec), is_continuation);

        // NO `.await` may appear below this line while `_record_gate` is
        // live — see the module note on `process_record_with_links_body`.
        let parked = visited.parked();
        let result = self.process_record_with_links_body::<HOP>(
            name,
            record_gate.frame(rec),
            visited,
            is_continuation,
            device_callback,
            traced,
            true,
        );
        if HOP && visited.parked() > parked {
            // The rest of this frame, its unwind included, runs in
            // `resume_cont` once its target has returned.
            if let FrameGate::Taken(_) = record_gate {
                // A set only this frame holds is released by it alone.
                return self.drive_hops(parked, visited);
            }
            return result;
        }
        record_gate.frame(rec).publish_hints();

        // Breakpoint auto-print, C `dbAccess.c:614-616` — after record
        // support, under the same `lset_stack_count` guard. Reloaded rather
        // than reusing the handle above: a `dbd` during this record's own
        // processing can have retired the observer, and C re-tests the count.
        if debug_armed() && !is_continuation {
            if let Some(table) = self.breakpoints_if_debugging() {
                table.after_process(self, name);
            }
            record_gate.frame(rec).trace_exit();
        }
        if device_callback {
            Self::reconcile_readback_callback(record_gate.frame(rec));
        }

        // The unwind. C `dbDbLink.c:521-526`, `if (claim_dst)
        // dbRec2Pvt(pdst)->procThread = NULL;` — after `dbProcess`, whatever
        // it returned.
        visited.end_run(record_gate.frame(rec));
        visited.release(rec);
        result
    }

    /// One entry point processed by a breakpoint continuation thread — C
    /// `dbBkptCont`'s `dbScanLock(precord); dbProcess(pqe->entrypoint);
    /// dbScanUnlock(precord);` (`dbBkpt.c:604-606`).
    ///
    /// The gate is acquired here, as for any other foreign entry, and the
    /// chain below may park inside the breakpoint hook. That is legal on this
    /// call and on no other: the caller is the lock set's dedicated thread,
    /// which exists to be parked, never a runtime worker.
    pub(crate) fn process_record_for_breakpoint(
        &self,
        name: &[u8],
        device_callback: bool,
    ) -> CaResult<()> {
        let puts = self
            .lookup_record(name)
            .map(|(_, rec)| rec.came_with.puts())
            .unwrap_or_default();
        self.run_process_frame(
            ProcessTarget::Name(name),
            &mut ProcStack::behind(puts),
            true,
            false,
            device_callback,
        )
    }

    /// recursive FLNK / OUT / CP fan-out entry within a single
    /// processing chain. Does NOT re-acquire the advisory write gate:
    /// the chain is one transaction whose entry record's gate is
    /// already held by the foreign entry, and C `processTarget`
    /// (`dbDbLink.c:436`) processes a link target under the lock set
    /// already owned by the calling thread. Re-acquiring per chain
    /// member would also create a lock-ordering deadlock between
    /// reverse FLNK chains.
    ///
    /// Synchronous, and recursive as a plain call: the chain runs inside the
    /// entry record's gate-held region, so it must not suspend. C's
    /// `processTarget` is likewise a direct call under the caller's lock set.
    pub(crate) fn process_record_with_links_recursive_at(
        &self,
        name: &[u8],
        rec: &Arc<RecordCell>,
        visited: &mut ProcStack,
    ) -> CaResult<()> {
        debug_assert_eq!(
            crate::server::record::record_instance::live_borrows::count(),
            0,
            "a frame dispatched a FLNK/OUT/CP target with a record borrow live"
        );
        let parked = visited.parked();
        let result = self.recursive_run_process_frame(name, rec, visited);
        if visited.parked() == parked {
            return result;
        }
        self.drive_hops(parked, visited)
    }

    /// The chain whose first cycle parked above `base`, run to its end from
    /// here: each target is entered by this loop and each parked cycle
    /// resumed by it, so a hop costs the chain a [`Cont`] and no stack. C
    /// recurses (`dbScanFwdLink` or `dbDbPutValue` -> `processTarget` ->
    /// `dbProcess`) at about 100 bytes a hop; a frame here is kilobytes.
    #[inline(never)]
    fn drive_hops(&self, base: usize, visited: &mut ProcStack) -> CaResult<()> {
        let chain = HopChain {
            db: self,
            visited,
            base,
        };
        loop {
            let parked = chain.visited.parked();
            let mut result = self.enter_hop(chain.visited);
            if chain.visited.parked() > parked {
                // The target parked handing out a target of its own.
                continue;
            }
            // A finished target's source resumes; one that parks again
            // hands out its next target.
            loop {
                let parked = chain.visited.parked();
                self.resume_cont(&mut result, chain.visited);
                if chain.visited.parked() == parked {
                    break;
                }
                if chain.visited.parked() == chain.base {
                    return result.map_err(|e| *e);
                }
            }
        }
    }

    /// C `processTarget` (`dbDbLink.c:474-528`) for the target the cycle
    /// parked on top handed out, with its hold of the source's PACT
    /// (`dbDbLink.c:457`) that [`Self::resume_cont`] puts back: the target's
    /// frame, or `Ok` when the gate refused it.
    #[inline(always)]
    fn enter_hop(&self, visited: &mut ProcStack) -> HopResult {
        let src = visited.conts.top();
        let Hop { to, putf, notify } = &src.hop;
        let target_src = super::links::TargetSrc {
            rec: Some(&src.rec),
            putf: *putf,
            notify: notify.as_ref(),
        };
        let admitted = match to {
            HopTo::Flnk(target) => self
                .record_at(*target)
                .filter(|target| {
                    self.admit_target(
                        target_src,
                        target,
                        super::links::ProcessTargetGate::ScanPassive,
                        None,
                        visited,
                    )
                })
                .map(HopTarget::Db),
            HopTo::Out(out) => {
                let gate = FrameGate::of_held(src.rec.lock_record());
                let held = gate.set();
                // SAFETY: the source parked holding `held` with nothing
                // run since its OUT put, a `dbPut`, which refuses a link
                // field; so its OUT cache is as `write_out_hop` read it.
                let target = unsafe { out.target.lend(held, &src.rec) };
                self.admit_target(target_src, &target, out.gate, Some(held), visited)
                    .then_some(HopTarget::Lent(target))
            }
        };
        let target: &Arc<RecordCell> = match &admitted {
            None => return Ok(()),
            Some(HopTarget::Db(target)) => target,
            Some(HopTarget::Lent(target)) => target,
        };
        let src = visited.conts.top_mut();
        src.pact_was = Some(src.rec.take_chain_pact());
        self.recursive_run_process_frame(target.name(), target, visited)
            .map_err(Box::new)
    }

    /// The rest of the cycle parked on top, once its target has returned
    /// `result`, which the cycle's own result replaces:
    /// `processTarget`'s PACT restore (`dbDbLink.c:514`), the rest of
    /// `process()` and the frame's unwind, as [`Self::process_frame`] would
    /// have run them. A cycle that reaches another hop parks again.
    #[inline(never)]
    fn resume_cont(&self, result: &mut HopResult, visited: &mut ProcStack) {
        let Cont {
            rec,
            claimed,
            in_process_was,
            pact_was,
            owes,
            after,
            hop: _,
        } = visited.conts.pop();
        if let Some(was) = pact_was {
            rec.restore_chain_pact(was);
        }
        visited.comes_to(&rec);
        let gate = FrameGate::of_held(rec.lock_record());
        let frame = gate.frame(&rec);
        let name: &[u8] = rec.name();
        let parked = visited.parked();
        *result = {
            let mut cycle_end =
                CycleEndGuard::resumed(self, name, frame, claimed, owes, in_process_was);
            let mut guard = DataGuard::new(frame);
            let result = self.after_hop(name, after, result, &mut cycle_end, &mut guard, visited);
            if visited.parked() > parked {
                // The next resume drops a guard of its own.
                std::mem::forget(guard);
            }
            result.map_err(Box::new)
        };
        if !claimed || visited.parked() > parked {
            return;
        }
        frame.publish_hints();
        if debug_armed() {
            if let Some(table) = self.breakpoints_if_debugging() {
                table.after_process(self, name);
            }
            frame.trace_exit();
        }
        visited.end_run(frame);
        visited.release(&rec);
    }

    /// A parked cycle a panic unwound past, ended as unwinding its frame
    /// would have: the PACT hold, the guard's drop, then the cycle end's.
    #[cold]
    fn abandon_cont(&self, cont: Cont) {
        let Cont {
            rec,
            claimed,
            in_process_was,
            pact_was,
            owes,
            after,
            hop,
        } = cont;
        if let Some(was) = pact_was {
            rec.restore_chain_pact(was);
        }
        drop((after, hop));
        let gate = FrameGate::of_held(rec.lock_record());
        let frame = gate.frame(&rec);
        let _cycle_end =
            CycleEndGuard::resumed(self, rec.name(), frame, claimed, owes, in_process_was);
        drop(DataGuard::new(frame));
    }

    /// Owner-driven continuation re-entry — bypasses the PACT entry guard.
    ///
    /// Used by `ProcessAction::ReprocessAfter` timer fires: the spawned
    /// re-entry task IS the owner of the async cycle, equivalent to C
    /// `callbackRequestDelayed`'s direct call to the record's `process()`
    /// (which bypasses `dbProcess`). Foreign callers must still go through
    /// `process_record_with_links` so FLNK / scan / CA put cannot race
    /// during the wait window.
    ///
    /// the timer fire is a fresh task — the original cycle's
    /// advisory gate was released when `process_record_with_links`
    /// returned async-pending. In C, `callbackRequestDelayed` dispatches
    /// through a callback that re-takes `dbScanLock(precord)` for the
    /// completion `process()`. This entry therefore re-acquires the
    /// advisory write gate, so the continuation cannot interleave with a
    /// QSRV atomic group or another foreign scan of the same record.
    pub fn process_record_continuation<'a>(
        &'a self,
        name: &'a (impl AsRef<[u8]> + ?Sized),
        visited: &'a mut ProcStack,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = CaResult<()>> + Send + 'a>> {
        let name = name.as_ref();
        Box::pin(async move {
            self.process_record_with_links_inner(name, visited, true, true, false)
                .await
        })
    }

    /// A cycle-free [`AsyncDbHandle`] for this database, handed to each
    /// record via [`crate::server::record::Record::set_async_context`] at
    /// registration. Holds only a `Weak` reference, so a record stashing
    /// it never keeps the database alive.
    pub fn async_handle(&self) -> AsyncDbHandle {
        AsyncDbHandle {
            inner: Arc::downgrade(&self.inner),
        }
    }

    /// Mint a fresh async re-entry [`AsyncToken`] for `name`.
    ///
    /// Minting advances the record's generation counter, so any
    /// previously-minted token for the same record is superseded — its
    /// [`AsyncToken::fire`] becomes a structural no-op. This mirrors C
    /// `callbackRequestDelayed` replacing an outstanding delayed callback
    /// for a record. `name` must be the canonical record name (the value
    /// of `RecordInstance::name`). Returns `None` if the record is absent.
    pub fn mint_async_token(&self, name: impl AsRef<[u8]>) -> Option<AsyncToken> {
        let name = name.as_ref();
        let rec = self.get_record_no_resolve(name)?;
        let generation = rec.read().reprocess_generation.clone();
        Some(Self::advance_async_generation(name, generation))
    }

    /// [`Self::mint_async_token`] for the frame's own record.
    fn mint_async_token_in(name: &[u8], rec: InFrame<'_>) -> AsyncToken {
        let generation = rec.read().reprocess_generation.clone();
        Self::advance_async_generation(name, generation)
    }

    fn advance_async_generation(
        name: &[u8],
        generation: Arc<std::sync::atomic::AtomicU64>,
    ) -> AsyncToken {
        let epoch = Self::advance_generation(&generation);
        AsyncToken {
            name: RecordName::from(name),
            generation,
            epoch,
        }
    }

    /// Supersede every outstanding token of the record that owns
    /// `generation`, answering the epoch that is now current.
    fn advance_generation(generation: &AtomicU64) -> u64 {
        generation.fetch_add(1, Ordering::AcqRel) + 1
    }

    /// The one re-entry of an async continuation: `target`'s `process()`
    /// under its lock set, past the PACT guard, unless a newer token or a
    /// cancel has advanced `generation` past `epoch`.
    fn reenter_if_current(
        &self,
        target: ProcessTarget<'_>,
        generation: &AtomicU64,
        epoch: u64,
    ) -> CaResult<()> {
        if generation.load(Ordering::Acquire) != epoch {
            return Ok(());
        }
        self.run_process_frame(target, &mut ProcStack::new(), true, true, false)
    }

    /// [`Self::spawn_callback_after`] with no delay: C `callbackRequest`.
    pub(crate) fn spawn_callback<F>(
        &self,
        priority: crate::runtime::task::CallbackPriority,
        task: F,
    ) -> crate::runtime::task::BackgroundTaskHandle<()>
    where
        F: std::future::Future<Output = ()> + Send + 'static,
    {
        self.spawn_callback_after(priority, std::time::Duration::ZERO, task)
    }

    /// The one spawner of this database's callback-band tasks: C
    /// `callbackRequestDelayed`, whose expiry is a `callbackRequest`
    /// (callback.c:404-408). That request reads no state, and `callbackTask`
    /// empties its ring before it rereads `shutdown` (callback.c:210-235,
    /// :341-376), so `callbackStop` after `scanStop` (iocInit.c:733-735)
    /// leaves a callback requested before it to run and one requested after
    /// it unrun. Each request is judged when it is made: the delay's expiry,
    /// and every later wake of `task` — a requeue, a sleep's expiry, a
    /// completion — as the request C's record support makes again. The
    /// runtime's own stop cannot do this: it is process-wide and comes later.
    pub(crate) fn spawn_callback_after<F>(
        &self,
        priority: crate::runtime::task::CallbackPriority,
        delay: std::time::Duration,
        task: F,
    ) -> crate::runtime::task::BackgroundTaskHandle<()>
    where
        F: std::future::Future<Output = ()> + Send + 'static,
    {
        // The scan cell, not the database: a task must not keep it alive.
        let requests = Arc::new(CallbackRequests {
            scan: Arc::clone(self.scan_control()),
            verdict: std::sync::atomic::AtomicU8::new(UNJUDGED),
            outer: std::sync::Mutex::new(None),
        });
        let admit = {
            let scan = Arc::clone(&requests.scan);
            move || admits_callback_request(&scan)
        };
        let inner = std::task::Waker::from(Arc::clone(&requests));
        crate::runtime::task::spawn_background_after_admitted(priority, delay, admit, async move {
            let mut task = std::pin::pin!(task);
            std::future::poll_fn(|cx| {
                if requests.next_poll(cx.waker()) == REFUSED {
                    return std::task::Poll::Ready(());
                }
                task.as_mut()
                    .poll(&mut std::task::Context::from_waker(&inner))
            })
            .await
        })
    }

    /// Cancel any outstanding async re-entry token for `name` (C
    /// `callbackCancelDelayed`): advance the record's generation counter so
    /// every previously-minted [`AsyncToken`] for it becomes stale and its
    /// `fire` is a no-op, and cancel the pending delayed re-entry or value
    /// put. A subsequent [`Self::mint_async_token`] produces a fresh, current
    /// token. No-op if the record is absent.
    pub fn cancel_async_reentry(&self, name: impl AsRef<[u8]>) {
        let name = name.as_ref();
        if let Some(rec) = self.get_record_no_resolve(name) {
            let instance = rec.read();
            Self::advance_generation(&instance.reprocess_generation);
            if let Some(cell) = instance.delayed_callbacks().reentry_cell() {
                cell.cancel();
            }
        }
    }

    /// The callback band `name`'s `PRIO` selects — C
    /// `callbackSetPriority(prec->prio, &pcb->callback)` (`seqRecord.c:146`).
    ///
    /// For the deferral sites that hold a record *name* rather than a locked
    /// instance. Takes the record's read lock, so it must not be called from
    /// inside that record's own `process()`/`special()` — those run under the
    /// instance write lock and read the band off the [`RecordBand`] handed to
    /// the record instead. A record that is gone answers `Low`, the band an
    /// unwritten `PRIO` already has; the work being scheduled for it is a
    /// no-op anyway.
    pub fn record_callback_priority(
        &self,
        name: impl AsRef<[u8]>,
    ) -> crate::runtime::task::CallbackPriority {
        let name = name.as_ref();
        match self.get_record_no_resolve(name) {
            Some(rec) => rec.read().common.callback_priority(),
            None => crate::runtime::task::CallbackPriority::Low,
        }
    }

    /// Schedule a delayed re-process of `name`. Used by both
    /// [`ProcessAction::ReprocessAfter`](crate::server::record::ProcessAction::ReprocessAfter) (record-driven owner re-entry: ODLY
    /// output delay, swait, sequence DLYn) and the `SDLY` async-simulation
    /// defer ([`SimOutcome::DeferRead`]). See [`Self::start_reentry`].
    fn schedule_delayed_reprocess(
        &self,
        name: &[u8],
        rec: InFrame<'_>,
        delay: std::time::Duration,
    ) {
        self.start_reentry(name, rec, delay, false);
    }

    /// C `callbackRequestDelayed` of the record's re-entry `CALLBACK`: advance
    /// its generation, as minting an [`AsyncToken`] does, so every
    /// outstanding token is superseded, and restart the record's one
    /// re-entry cell for the epoch that is now current. A start that fired
    /// and has not run runs for that epoch, as C's queued callback does.
    fn start_reentry(
        &self,
        name: &[u8],
        rec: InFrame<'_>,
        delay: std::time::Duration,
        value_put: bool,
    ) {
        let instance = rec.read();
        let epoch = Self::advance_generation(&instance.reprocess_generation);
        let cell = instance
            .delayed_callbacks()
            .timers()
            .reentry
            .get_or_init(|| {
                crate::runtime::background::CallbackCell::new(ReentryTimer {
                    target: TimerTarget::new(self, name),
                    epoch: AtomicU64::new(0),
                    value_put: std::sync::atomic::AtomicBool::new(false),
                })
            });
        cell.body().epoch.store(epoch, Ordering::Relaxed);
        cell.body().value_put.store(value_put, Ordering::Relaxed);
        let prio = instance.common.callback_priority();
        start_timer(prio, delay, cell);
    }

    /// Schedule C `callbackRequestDelayed` with a record-owned handler body —
    /// the single owner of [`ProcessAction::DelayedCallbackAfter`](crate::server::record::ProcessAction::DelayedCallbackAfter)
    /// and the port of `boRecord.c::myCallbackFunc` (:105-118).
    ///
    /// The fire runs [`Self::delayed_callback_in`] in one frame of the record
    /// gate (C `dbScanLock`). The handler's mutation is therefore reachable
    /// from the timer alone: no record flag survives the arm, so no other
    /// process cycle can consume the one-shot. Re-arming `callback` restarts
    /// its pending timer, exactly as C's re-`callbackRequestDelayed` does, and
    /// leaves the record's other callbacks alone ([`DelayedCallbackTimers`]).
    fn schedule_delayed_callback(
        &self,
        name: &[u8],
        rec: InFrame<'_>,
        delay: std::time::Duration,
        callback: DelayedCallback,
    ) {
        let instance = rec.read();
        let cell =
            instance.delayed_callbacks().timers().callbacks[callback.index()].get_or_init(|| {
                crate::runtime::background::CallbackCell::new(CallbackTimer {
                    target: TimerTarget::new(self, name),
                    callback,
                })
            });
        let prio = instance.common.callback_priority();
        start_timer(prio, delay, cell);
    }

    /// C `myCallbackFunc` inside its one `dbScanLock` (`boRecord.c:107-119`,
    /// `busyRecord.c:112-124`): the PACT test, the handler's VAL=0 and the
    /// `dbProcess` that drives it out share the frame, so no put lands between
    /// the zero and its pass. Answers the re-arm's delay.
    fn delayed_callback_in(
        &self,
        name: &[u8],
        rec: InFrame<'_>,
        callback: DelayedCallback,
    ) -> Option<std::time::Duration> {
        let outcome = rec.write().delayed_callback_fire_and_drain(callback);
        match outcome {
            crate::server::record::DelayedCallbackOutcome::Reprocess => {
                // C's `dbProcess` with PACT clear: a fresh pass, not an async
                // continuation, so an Async Soft Channel `write_bo` puts the
                // zero instead of taking its put as done.
                let target = ProcessTarget::Resolved(name, rec.unframed());
                let _ = self.run_process_frame(target, &mut ProcStack::new(), false, false, false);
                None
            }
            crate::server::record::DelayedCallbackOutcome::ScanOnce => {
                self.scan_once(name);
                None
            }
            crate::server::record::DelayedCallbackOutcome::Rearm(again) => Some(again),
            crate::server::record::DelayedCallbackOutcome::Drop => None,
        }
    }

    /// Schedule [`ProcessAction::ValuePutAfter`](crate::server::record::ProcessAction::ValuePutAfter):
    /// C throttle's `callbackRequestDelayed(&delayFuncCb, delay)`
    /// (`throttleRecord.c:593`). Shares the record's reprocess generation, so
    /// a newer arm supersedes a pending one as C's single callback does. See
    /// [`Self::start_reentry`].
    fn schedule_value_put(&self, name: &[u8], rec: InFrame<'_>, delay: std::time::Duration) {
        self.start_reentry(name, rec, delay, true);
    }

    /// C `delayFuncCallback` (`throttleRecord.c:530-538`): `valuePut` under
    /// `dbScanLock`, never `dbProcess` — no disable test, no PACT, no TPRO
    /// line and no `monitor()`; the record's own marks carry its posts, stamp
    /// and alarm reset.
    fn value_put_in(&self, name: &[u8], rec: InFrame<'_>, visited: &mut ProcStack) {
        visited.begin_run(rec, true);
        let actions = rec.write().record.delayed_value_put();
        self.execute_process_actions_in(name, rec, actions, visited);
        super::field_io::emit_cycle_posts(&mut rec.write());
        // `recGblFwdLink` (`:578`) runs ahead of `valuePut`'s stamp and reset.
        self.rec_gbl_fwd_link_in(name, rec, visited);
        // `checkAlarms` (`:604`) on both arms, ahead of the reset; the stamp
        // the tail takes first reads no alarm state.
        {
            let mut instance = rec.write();
            let instance = &mut *instance;
            instance.record.check_alarms(&mut instance.common);
            instance.evaluate_alarms();
        }
        self.post_value_put_tail(rec, visited);
        visited.end_run(rec);
    }

    /// [`Record::take_value_put_tail`](crate::server::record::Record::take_value_put_tail)
    /// for its two owners, [`Self::value_put_in`] and the cycle's hand drain:
    /// the STS post (`:592`), `recGblGetTimeStamp` (`:602`), then the reset
    /// and the SENT post.
    fn post_value_put_tail(&self, rec: InFrame<'_>, visited: &mut ProcStack) {
        let (head, reset) = rec.write().record.take_value_put_tail().split_at_reset();
        super::field_io::post_cycle_marks(&mut rec.write(), head);
        if !reset.is_empty() {
            self.rec_gbl_get_time_stamp_in(rec, visited);
            super::field_io::post_cycle_marks(&mut rec.write(), reset);
        }
    }

    /// (Re)arm a record's monitor watchdog — the single owner of the
    /// [`Record::watchdog_interval`](crate::server::record::Record::watchdog_interval) / [`Record::watchdog_fire`](crate::server::record::Record::watchdog_fire) tick, and the
    /// port of C `histogramRecord.c::wdogInit` + `wdogCallback` (:102-152).
    ///
    /// Called from exactly two places, C's own two `wdogInit` call sites: once
    /// per record at `iocInit` (C `init_record` pass 1, `:168`) and from
    /// [`ProcessAction::ArmWatchdog`](crate::server::record::ProcessAction::ArmWatchdog), which a record's `special()` emits when
    /// a put changed the period (histogram SDEL, `:266-268`).
    ///
    /// Arming restarts the record's watchdog cell, as C's
    /// `callbackRequestDelayed` restarts its pending timer; a tick that fired
    /// and has not run still runs, as C's queued `wdogCallback` does. An
    /// SDEL put to 0 leaves a pending tick to fire once, as C's `wdogInit`
    /// does nothing then (`histogramRecord.c:128`); a tick re-reads the
    /// interval to restart itself.
    ///
    /// The tick is NOT a process cycle: it takes the record lock (C
    /// `dbScanLock`), lets the record perform its own state change, stamps the
    /// record (C `recGblGetTimeStamp`) and posts `DBE_VALUE | DBE_LOG` monitors
    /// for the fields the record named — no `add_count`, no alarm tail, no
    /// FLNK. A record with no watchdog (`watchdog_interval() == None`) starts
    /// nothing.
    pub(crate) fn arm_watchdog(&self, name: &[u8]) {
        if let Some(rec) = self.get_record_no_resolve(name) {
            self.with_frame(&rec, |frame| self.arm_watchdog_in(frame));
        }
    }

    /// [`Self::arm_watchdog`] for a caller inside the record's frame.
    pub(crate) fn arm_watchdog_in(&self, frame: InFrame<'_>) {
        let instance = frame.read();
        let timers = instance.delayed_callbacks();
        let Some(interval) = instance.record.watchdog_interval() else {
            return;
        };
        let cell = timers.timers().watchdog.get_or_init(|| {
            crate::runtime::background::CallbackCell::new(WatchdogTimer {
                target: TimerTarget::new(self, &instance.name),
            })
        });
        // C `wdogInit` pins the tick to `priorityLow` (`histogramRecord.c:141`),
        // whatever the record's PRIO.
        let prio = crate::runtime::task::CallbackPriority::Low;
        start_timer(prio, interval, cell);
    }

    /// C `wdogCallback`'s one `dbScanLock` (`histogramRecord.c:112-116`): the
    /// count reset, the stamp and the post share it, so no pass of the record
    /// lands between them.
    fn watchdog_tick_in(&self, frame: InFrame<'_>) {
        let fields = frame.write().record.watchdog_fire();
        if fields.is_empty() {
            // C `wdogCallback`: `mcnt == 0` -> no stamp, no post; the timer
            // still re-arms. C tests `prec->mcnt` before it even takes
            // `dbScanLock` (`histogramRecord.c:111-112`), so no TSEL read
            // happens on an empty tick either.
            return;
        }
        // C stamps with `recGblGetTimeStamp` (`:113`), TSEL and all. A tick is
        // a chain of its own, as C's `wdogCallback` is.
        let tsel = self.read_tsel(frame, &mut ProcStack::new());
        let mut instance = frame.write();
        let inst = &mut *instance;
        tsel.stamp(&inst.name, &mut inst.common, || false);
        for field in fields {
            instance.notify_field(
                field,
                crate::server::recgbl::EventMask::VALUE | crate::server::recgbl::EventMask::LOG,
            );
        }
    }

    /// Post an async-side field update for `name` — the C `db_post_events`
    /// analogue called from device-support / async-callback context.
    ///
    /// Each `(field, value)` is written through the internal put (bypassing
    /// the read-only field gate, like a record's own `process()` writes)
    /// and a monitor event is posted with `DBE_VALUE | DBE_LOG` — the mask C
    /// device support uses for an out-of-process value post
    /// (`db_post_events(precord, &prec->field, DBE_VALUE | DBE_LOG)`).
    ///
    /// Unlike [`Self::complete_async_record`], this runs *no* alarm /
    /// timestamp / FLNK tail: it is the immediate "push these fields to
    /// monitors now" primitive (e.g. asyn TRACE info, motor intermediate
    /// readback) that is independent of any process cycle. Returns the
    /// field names actually posted, or [`CaError::ChannelNotFound`] if the
    /// record is absent.
    pub fn post_fields(
        &self,
        name: impl AsRef<[u8]>,
        fields: Vec<(String, EpicsValue)>,
    ) -> CaResult<Vec<String>> {
        let name = name.as_ref();
        self.post_fields_with_mask(
            name,
            fields,
            crate::server::recgbl::EventMask::VALUE | crate::server::recgbl::EventMask::LOG,
        )
    }

    /// Out-of-band PROPERTY-class post — the C
    /// `db_post_events(precord, &precord->val, DBE_PROPERTY)` analogue used
    /// for enum-string table re-propagation (asyn `callbackEnum`,
    /// devAsynInt32.c:712-766). Stores [`crate::server::device_support::PropertyPost::writes`] through the
    /// internal put and posts a single
    /// `DBE_PROPERTY` event on [`crate::server::device_support::PropertyPost::post_field`] so subscribers
    /// re-read enum choices / control metadata.
    ///
    /// The written fields are NOT posted on: C's `setEnums` re-keys
    /// ZRST/ZRVL/ZRSV… silently and the one `db_post_events` names
    /// `&pr->val`. See [`crate::server::device_support::PropertyPost`] for why the two sets are separate.
    ///
    /// Unlike [`Self::post_fields`] (which posts `DBE_VALUE | DBE_LOG`) this
    /// signals a *property* change, not a value change: a driver that re-keys
    /// its enum strings has not produced a new reading, only new choice
    /// labels. Returns the field names actually written.
    pub fn post_property(
        &self,
        name: impl AsRef<[u8]>,
        post: crate::server::device_support::PropertyPost,
    ) -> CaResult<Vec<String>> {
        let name = name.as_ref();
        let rec = {
            let records = self.inner.records.read();
            records.get(name).cloned()
        };
        let rec = rec
            .ok_or_else(|| CaError::ChannelNotFound(String::from_utf8_lossy(name).into_owned()))?;
        let mut links = self.posted_links(&rec, post.writes.iter().map(|(f, v)| (f.as_str(), v)));
        self.store_property(&mut rec.write(), post, &mut links)
    }

    /// [`Self::post_property`] on a record the caller holds.
    fn store_property(
        &self,
        inst: &mut crate::server::record::RecordInstance,
        post: crate::server::device_support::PropertyPost,
        links: &mut super::links::PostedLinks<'_>,
    ) -> CaResult<Vec<String>> {
        let mut written = Vec::with_capacity(post.writes.len());
        for (at, (field, value)) in post.writes.into_iter().enumerate() {
            self.put_internal_field_opening(inst, at, &field, value, links)?;
            written.push(field);
        }
        inst.notify_field(&post.post_field, crate::server::recgbl::EventMask::PROPERTY);
        Ok(written)
    }

    /// Shared body of [`Self::post_fields`] and the record-owned posters:
    /// write+notify each field under one record-write lock, posting `mask`.
    ///
    /// Reachable from the records module because a record's own
    /// `db_post_events` mask is the record's to choose — see
    /// [`crate::server::records::link_status::post_link_status`], where three
    /// records post `DBE_VALUE` and a fourth posts `DBE_VALUE|DBE_LOG`.
    pub(crate) fn post_fields_with_mask(
        &self,
        name: impl AsRef<[u8]>,
        fields: Vec<(String, EpicsValue)>,
        mask: crate::server::recgbl::EventMask,
    ) -> CaResult<Vec<String>> {
        let name = name.as_ref();
        self.post_fields_with_mask_if(name, fields, mask, || true)
    }

    /// [`Self::post_fields_with_mask`], asking `current` under the record
    /// write lock and posting nothing when it says no. A check made before
    /// the lock is taken can be overtaken by a put that holds it; asked under
    /// the lock, it sees every put that ran before this post. `current` runs
    /// before any item's [`PostItem::rule`] is read.
    pub(crate) fn post_fields_with_mask_if<P: PostItem>(
        &self,
        name: impl AsRef<[u8]>,
        fields: Vec<P>,
        mask: crate::server::recgbl::EventMask,
        current: impl FnOnce() -> bool,
    ) -> CaResult<Vec<String>> {
        let name = name.as_ref();
        let rec = {
            let records = self.inner.records.read();
            records.get(name).cloned()
        };
        let rec = rec
            .ok_or_else(|| CaError::ChannelNotFound(String::from_utf8_lossy(name).into_owned()))?;
        let mut links = self.posted_links(&rec, fields.iter().map(|p| (p.field(), p.value())));
        let mut inst = rec.write();
        if !current() {
            return Ok(Vec::new());
        }
        let mut posted = Vec::with_capacity(fields.len());
        for (at, item) in fields.into_iter().enumerate() {
            let rule = item.rule();
            let (field, value) = item.into_parts();
            if rule == PostRule::Skip
                || rule == PostRule::OnChange && inst.resolve_field(&field).as_ref() == Some(&value)
            {
                continue;
            }
            self.put_internal_field_opening(&mut inst, at, &field, value, &mut links)?;
            if rule != PostRule::Silent {
                inst.notify_field(&field, mask);
                posted.push(field);
            }
        }
        Ok(posted)
    }

    /// Resolve a link's target field [`DbFieldType`] for a LOCAL `DB_LINK`,
    /// a simple PV's for a link to one, or `None` for a constant / external /
    /// unresolvable link.
    ///
    /// C `dbNameToAddr` → `pAddr->field_type`, no filter applied: a `DB_LINK`
    /// whose target record is on this IOC reports its addressed field's
    /// type, from which a DB link's answer takes its filtered type
    /// ([`ChannelName::final_field_type_through`](crate::server::database::filters::ChannelName)). A constant or
    /// `CA`/`PVA` (external) link returns `None` — epics-base-rs has no
    /// client-side introspection of a remote field's type, so the caller
    /// renders those as the `DBF_unknown` sentinel.
    pub(crate) fn link_target_field_type(&self, link: &[u8]) -> Option<crate::types::DbfCode> {
        self.parsed_link_target_field_type(&crate::server::record::parse_link_v2(link))
    }

    /// [`Self::link_target_field_type`] of a link already parsed.
    pub(crate) fn parsed_link_target_field_type(
        &self,
        link: &crate::server::record::ParsedLink,
    ) -> Option<crate::types::DbfCode> {
        let crate::server::record::ParsedLink::Db(db) = link else {
            return None;
        };
        if let Some(pv) = self.simple_pv_target(db) {
            return Some(pv.db_field_type().dbf_code());
        }
        // Through the split: a filtered link's raw halves name a record that
        // does not exist (`SRC.VAL[0]` whole, field `VAL`), so `get_record`
        // missed and every filtered DB link reported no type at all.
        let rec = self.get_record(&db.target().record)?;
        self.db_link_field_type(db, &rec)
    }

    /// [`Self::parsed_link_target_field_type`] of `db` on `rec`, its target
    /// record, from the facts `rec` settled.
    pub(crate) fn db_link_field_type(
        &self,
        db: &crate::server::record::DbLink,
        rec: &crate::server::record::RecordCell,
    ) -> Option<crate::types::DbfCode> {
        let addressed = db.target();
        let field = if addressed.field.is_empty() {
            "VAL"
        } else {
            addressed.field.as_str()
        };
        // C `dbNameToAddr` takes no lock, and table's `init_record` asks
        // under its own set.
        if addressed.string_view {
            return self.char_addressed(rec, field, None).map(|(t, _)| t);
        }
        self.addressed_field_type(rec, field, None)
    }

    /// Create a put-notify wait-set for a downstream operation a record is
    /// about to drive, returning the wait-set (to attach to the downstream
    /// target instance's `notify`) and the completion receiver.
    ///
    /// C `dbNotify.c` `processNotify`: the set arms `pending = 1` for the
    /// downstream operation and fires the oneshot when that slot (plus any
    /// FLNK/OUT chain members that `enter` it) drains to zero — i.e. on
    /// `dbNotifyCompletion`. Pair with [`Self::reprocess_on_notify`] to
    /// re-enter a waiting record when the downstream completes (SSEQ
    /// `WAITn`).
    pub fn new_put_notify() -> (
        Arc<NotifyWaitSet>,
        crate::runtime::sync::oneshot::Receiver<()>,
    ) {
        let (tx, rx) = crate::runtime::sync::oneshot::channel();
        (NotifyWaitSet::new(tx), rx)
    }

    /// Wire a downstream put-notify completion to an async re-entry: spawn a
    /// task that awaits `completion` (the oneshot from
    /// [`Self::new_put_notify`], fired on `dbNotifyCompletion`) and then
    /// `token.fire`s, re-entering the waiting record's `process()`. A
    /// superseded / cancelled token re-enters nothing. Returns the spawned
    /// task handle; fire-and-forget callers may drop it.
    pub fn reprocess_on_notify(
        &self,
        token: AsyncToken,
        completion: crate::runtime::sync::oneshot::Receiver<()>,
    ) -> crate::runtime::task::BackgroundTaskHandle<()> {
        let prio = self.record_callback_priority(token.record_name());
        let db = self.clone();
        self.spawn_callback(prio, async move {
            // `Err` means the sender was dropped without firing (the
            // downstream op vanished); treat it the same as completion so a
            // waiting record is never stranded — `fire` is a no-op if the
            // token was meanwhile superseded.
            let _ = completion.await;
            let _ = token.fire(&db).await;
        })
    }

    /// `devAiSoftCallback.c::read_ai` and its six input twins, from the
    /// general stage's INP read. The first pass starts `dbProcessNotify` on
    /// INP's target and sets PACT (`:171-175`); the completion's callback
    /// reads the target (`getCallback`) and re-enters, and that pass applies
    /// what it read.
    #[cold]
    #[inline(never)]
    fn async_soft_inp_stage(
        &self,
        name: &[u8],
        guard: &mut DataGuard<'_>,
        is_soft: bool,
        wants_source_time: bool,
        visited: &mut ProcStack,
    ) -> InputStage {
        let rec = guard.rec;
        let instance = guard.hold();
        let pn = pn_link(instance.parsed_inp.link());
        let request = crate::server::record::InputLinkRequest::for_inp(
            &*instance.record,
            instance.common.dtyp.soft(),
        );
        if !instance.holds_pact() {
            instance.enter_pact();
            guard.release();
            let token = Self::mint_async_token_in(name, rec);
            let target = match &pn {
                Some(crate::server::record::ParsedLink::Db(db)) => self.db_link_addr(db),
                _ => None,
            };
            let completion = match target.filter(|at| !Arc::ptr_eq(&at.rec, rec.unframed())) {
                Some(at) => self.process_get_notify(&at, token.watch(), visited),
                None => {
                    let (tx, rx) = crate::runtime::sync::oneshot::channel();
                    let _ = tx.send(());
                    rx
                }
            };
            self.read_on_notify(token, completion, pn, request.renders_at_source());
            return InputStage::none(is_soft, 0);
        }
        let read = instance.dpvt.take_notified_read();
        guard.release();
        let (Some(pn), Some(read)) = (pn, read) else {
            return InputStage::none(is_soft, 0);
        };
        let NotifiedRead {
            raw,
            alarm,
            render,
            time,
        } = *read;
        let inp_value =
            raw.and_then(|v| self.typed_input_value_requested(rec, "INP", &pn, request, v, render));
        let mut links = LinkInputs::none();
        links.inp_source_time = time.filter(|_| wants_source_time && inp_value.is_some());
        links.inp_value = inp_value;
        links
            .link_alarms
            .extend(self.input_link_inheritance(rec, &pn, alarm));
        InputStage {
            is_soft,
            resolved: 0,
            reads: ManuallyDrop::new(Reads::Links(links)),
        }
    }

    /// C `processNotifyCommon` for a first `processGetRequest`
    /// (`dbNotify.c:207-271`): an owned or PACT target, one with a cycle on
    /// this chain included, takes the request on its restart list
    /// (`:213-231`), a Passive one is processed with PUTF
    /// in the request's wait-set (`:243-262`), and any other completes at
    /// once (`:263-270`).
    fn process_get_notify(
        &self,
        at: &crate::server::record::record_instance::ResolvedTarget,
        requester: TokenWatch,
        visited: &mut ProcStack,
    ) -> crate::runtime::sync::oneshot::Receiver<()> {
        let (tx, rx) = crate::runtime::sync::oneshot::channel();
        let notify = NotifyWaitSet::for_entry_record(&at.name, tx);
        {
            let mut tg = at.rec.write();
            if tg.notify_put_is_owned() || visited.holds(&at.rec) {
                visited.comes_to(&at.rec);
                tg.queue_notify_put(crate::server::record::DeferredNotify::ProcessGet {
                    notify,
                    requester,
                });
                return rx;
            }
            if tg.common.scan == crate::server::record::ScanType::Passive {
                super::field_io::NotifyArrival::Fresh.raise_putf(&mut tg.common);
                notify.enter();
                let _ = tg
                    .install_or_queue_notify(notify.clone())
                    .expect("not owned, tested above");
            } else {
                drop(tg);
                notify.leave_unprocessed();
                return rx;
            }
        }
        let _ = self.process_record_with_links_recursive_at(&at.name, &at.rec, visited);
        notify.leave();
        rx
    }

    /// [`Self::reprocess_on_notify`] with C `callDone`'s `getCallback` in
    /// front of the re-entry: the target is read once its notify completes,
    /// not when the requester runs again.
    fn read_on_notify(
        &self,
        token: AsyncToken,
        completion: crate::runtime::sync::oneshot::Receiver<()>,
        pn: Option<crate::server::record::ParsedLink>,
        render: bool,
    ) {
        let prio = self.record_callback_priority(token.record_name());
        let db = self.clone();
        self.spawn_callback(prio, async move {
            let _ = completion.await;
            if !token.is_current() {
                return;
            }
            let read = pn.map(|pn| {
                let mut visited = ProcStack::new();
                let mut time = None;
                let (raw, alarm, render) = db.read_link_value_soft_with_alarm(
                    None,
                    &pn,
                    true,
                    render,
                    &mut visited,
                    Some(&mut time),
                );
                Box::new(NotifiedRead {
                    raw,
                    alarm,
                    render,
                    time: time.map(|(t, _)| t),
                })
            });
            // `doneCallback`: `callbackRequestProcessCallback(&cb, prec->prio,
            // prec)` (`devAiSoftCallback.c:70-75`), at the band PRIO names now.
            if let Some(rec) = db.get_record(token.record_name()) {
                let done = {
                    let mut instance = rec.write();
                    if !token.is_current() {
                        return;
                    }
                    instance.dpvt.set_notified_read(read);
                    instance.device_done.clone()
                };
                done.reprocess_at(token.epoch);
            }
        });
    }

    /// Issue a put-WITH-completion to an OUT link and hand the caller only
    /// the completion receiver — the non-blocking sibling of
    /// [`Self::reprocess_on_notify`].
    ///
    /// Each call mints its own put-notify wait-set (C `dbProcessNotify`),
    /// writes the link through it with the source record's committed PUTF /
    /// alarm propagated (C `recGblInheritSevrMsg`), releases the initiator
    /// count, and returns the oneshot that fires on `dbNotifyCompletion`.
    /// The caller owns when (and whether) to await each receiver, so several
    /// puts can be outstanding at once — unlike
    /// [`crate::server::record::ProcessAction::WriteDbLinkNotify`], which wires the completion
    /// straight to a single superseding async re-entry token and so allows
    /// only one outstanding put per record. The put is made under a hold of
    /// the record taken here; a record whose puts keep an order makes them in
    /// its cycle, with
    /// [`crate::server::record::ProcessAction::WriteDbLinkCallback`].
    ///
    /// `record_name` is the source whose PUTF/alarm propagate into the
    /// target, `link_field` the OUT link it holds, `value` the value to
    /// write. `None` if the source record is gone; an empty link returns a
    /// receiver that fires immediately (nothing joined the set).
    pub async fn put_link_notify(
        &self,
        record_name: impl AsRef<[u8]>,
        link_field: &'static str,
        value: EpicsValue,
    ) -> Option<crate::runtime::sync::oneshot::Receiver<()>> {
        let record_name = record_name.as_ref();
        let rec = {
            let records = self.inner.records.read();
            records.get(record_name)?.clone()
        };
        let (waitset, completion) = Self::new_put_notify();
        // Seed the cycle-guard with the source so a target linking back
        // does not re-process it, exactly as a top-level OUT-link write
        // does (`process_record_with_links_inner` inserts its own name).
        let mut visited = ProcStack::new();
        visited.claim(&rec);
        // The link is read and put under one hold of the source's set, as C's
        // `processCallback` holds `dbScanLock`: a link another client clears
        // in between would name a record outside that set.
        self.with_frame(&rec, |frame| {
            visited.begin_run(frame, true);
            let (src_putf, parsed) = {
                let inst = frame.read();
                let parsed = inst
                    .stored_link_shared(link_field)
                    .filter(|l| !matches!(***l, crate::server::record::ParsedLink::None))
                    .cloned();
                (inst.common.putf, parsed)
            };
            if let Some(parsed) = parsed {
                // Through the put owner: C `dbPutLinkAsync` raises the source's
                // LINK_ALARM/INVALID on a failed put exactly as the synchronous
                // `dbPutLink` does (dbLink.c:467-469).
                let _ = self.write_out_link_value(
                    frame,
                    parsed,
                    super::PutSrc::Owned(value),
                    super::links::OutLinkSrc {
                        putf: src_putf,
                        notify: super::links::OutNotify::Callback(&waitset),
                        field: link_field,
                    },
                    &mut visited,
                );
            }
            visited.end_run(frame);
        });
        // Release the initiator's own count (C `dbProcessNotify` holds one
        // count for the requester and drops it after issuing the put). The
        // set then drains — firing `completion` — when the downstream
        // target(s) that joined via `join_put_notify` finish, or immediately
        // when the link was empty / the target completed synchronously.
        waitset.leave();
        Some(completion)
    }

    /// aSub LFLG=READ: read the subroutine name from the SUBL link and, when
    /// it changed, re-resolve the function from the registry. C
    /// `aSubRecord.c::fetch_values`. Returns `None` for any record that is
    /// not an aSub in READ mode (the common case), so the caller pays only a
    /// single brief read lock. Run BEFORE the process write lock so the SUBL
    /// link read cannot deadlock against this record.
    fn resolve_asub_dynamic_subroutine(
        &self,
        rec: InFrame<'_>,
        visited: &mut ProcStack,
    ) -> Option<AsubDynamicSub> {
        let (subl, onam, snam) = {
            let inst = rec.read();
            if inst.record.record_type() != "aSub" {
                return None;
            }
            // LFLG: IGNORE=0 (static, resolved at init), READ=1 (dynamic).
            let lflg = inst
                .record
                .get_field("LFLG")
                .and_then(|v| v.to_f64())
                .unwrap_or(0.0) as i16;
            if lflg != 1 {
                return None;
            }
            let read_str = |f: &str| match inst.record.get_field(f) {
                Some(EpicsValue::String(s)) => s.as_str_lossy().into_owned(),
                _ => String::new(),
            };
            (
                inst.cycle_link(CycleLink::Subl).clone(),
                read_str("ONAM"),
                read_str("SNAM"),
            )
        };

        // C `aSubRecord.c:256`: `dbGetLink(&prec->subl, DBR_STRING,
        // prec->snam, 0, 0)` — a plain read into SNAM. A CONSTANT (or unset)
        // SUBL delivers NOTHING here, so SNAM keeps the name
        // `recGblInitConstantLink(&subl, DBF_STRING, prec->snam)`
        // (`aSubRecord.c:126`) loaded at init — which is also what a `caput
        // REC.SNAM other` leaves in place.
        use crate::server::recgbl::simm::LinkFetch;
        let name: Option<String> = match self.db_get_link_in(rec, "SUBL", &subl, visited) {
            LinkFetch::Value(EpicsValue::String(s)) => Some(s.as_str_lossy().into_owned()),
            LinkFetch::Value(other) => unreachable!("a DBR_STRING read delivered {other:?}"),
            LinkFetch::NoData => Some(snam),
            LinkFetch::Failed => None,
        };

        let Some(name) = name else {
            // Link read failed — C `if (status) return status`, before A..U.
            return Some(AsubDynamicSub {
                snam: None,
                swap: None,
                stops_fetch: true,
            });
        };

        // Re-resolve only when the name changed (C `strcmp(snam, onam)`); an
        // empty name never resolves (do_sub's `snam[0]==0` short-circuit).
        if !name.is_empty() && name != onam {
            match self.find_subroutine_named(&name) {
                Some(f) => Some(AsubDynamicSub {
                    snam: Some(name),
                    swap: Some(f),
                    stops_fetch: false,
                }),
                // Name changed but not registered — C returns S_db_BadSub
                // before A..U; ONAM is left unchanged so it retries.
                None => Some(AsubDynamicSub {
                    snam: Some(name),
                    swap: None,
                    stops_fetch: true,
                }),
            }
        } else {
            Some(AsubDynamicSub {
                snam: Some(name),
                swap: None,
                stops_fetch: false,
            })
        }
    }

    /// The entry bookkeeping every process entry shares, before the advisory
    /// write gate is (or is not) taken: alias normalisation, the `visited`
    /// cycle guard and the records-map lookup.
    ///
    /// Factored out so the gate-taking entry
    /// ([`Self::process_record_with_links_inner`]) and the two gate-free
    /// entries (`process_record_with_links_body`'s direct callers)
    /// run it in the SAME order relative to the gate: bail decisions are made
    /// before any waiting, exactly as they were when this was open-coded.
    ///
    /// `Ok(None)` is "this entry did not run"; `Err` is C's `S_db_notFound`.
    ///
    /// A non-run is not silent: the cycle guard goes through
    /// [`Self::count_refused_active_entry`], which is C's already-active arm.
    /// There is no other non-run — C's `dbProcess` (`dbAccess.c:485`) has no
    /// link-depth counter, and neither does the port.
    ///
    /// The record keeps its put-notify: C's arm goes to `all_done` without
    /// `callNotifyCompletion` (`dbAccess.c:536-556`, `:619-622`), the
    /// membership being the running cycle's to end. Nobody joins a record of
    /// the chain for an entry that is refused here
    /// ([`Self::admit_target`], [`Self::process_get_notify`]).
    ///
    /// A `Name` entry's lookup lands in the caller's `looked_up`, so both arms
    /// hand the frame a plain borrow: a resolved sweep entry pays no refcount
    /// and no per-use arm test.
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn process_entry_prelude<'a>(
        &self,
        target: ProcessTarget<'a>,
        looked_up: &'a mut Option<(RecordName, Arc<RecordCell>)>,
        visited: &mut ProcStack,
    ) -> CaResult<Option<(&'a [u8], &'a Arc<RecordCell>)>> {
        // Normalise to the canonical record name once at entry — both
        // for cycle-detection (`visited` would otherwise treat alias
        // and canonical as distinct entries) and for the records-map
        // lookup below. Mirrors epics-base PR #336.
        //
        // This is the chain's ONE name resolution: the `Arc` is the records
        // map's own key, and every hop below — the cycle guard, the lock set,
        // the body — is handed a share of it rather than a copy.
        // A sweep walking a scan list already holds the instance the list
        // names, so it hands it over rather than paying this resolution again
        // per record per cycle. The records map stays the authority on whether
        // the record is still IN the database: `remove_record` destroys the
        // instance as it takes the key out of the bucket, so a handle that
        // outlived its key answers `is_destroyed`; the body checks that under
        // the data lock it takes anyway and reports the record missing.
        let (name, rec) = match target {
            ProcessTarget::Resolved(name, rec) => (name, rec),
            ProcessTarget::Name(name) => match self.lookup_record(name) {
                Some(found) => {
                    let (name, rec) = looked_up.insert(found);
                    (&**name, &*rec)
                }
                // Nothing is registered under the name — C `S_db_notFound`,
                // which C reaches in `dbNameToAddr` before `dbProcess` is
                // called at all. Answered BEFORE the marker goes in: this
                // frame is not going to run, and a marker left here is one
                // the caller's unwind never reaches. An alias whose target
                // has gone has always reported the TARGET as missing, so
                // resolve it for the message — off the hot path, where the
                // answer is an error anyway.
                None => {
                    let name = match self.resolve_alias(name) {
                        Some(target) => target.to_string(),
                        None => String::from_utf8_lossy(name).into_owned(),
                    };
                    return Err(CaError::ChannelNotFound(name));
                }
            },
        };

        if !visited.claim(rec) {
            // The name is already on the CURRENT STACK, so this is a genuine
            // cycle. C reaches the same decision through PACT: `processTarget`
            // forces `psrc->pact = TRUE` before it calls `dbProcess(pdst)`
            // (`dbDbLink.c:457`/`:512` at R7.0.10), and a record whose own
            // cycle is on the stack has had PACT set by its record support
            // anyway, so `dbProcess` takes its already-active arm
            // (`dbAccess.c:536-556`). That arm is NOT silent: it counts the
            // refused entry in LCNT and, past `MAX_LOCK`, raises
            // SCAN_ALARM/INVALID "Async in progress". The port sets PACT only
            // for an async defer, so this marker is the synchronous half of
            // C's `precord->pact` — and it owes the same arm.
            //
            // The marker belongs to the OUTER frame — only that frame may
            // remove it, which is why this path must not.
            //
            // Re-reaching a record that has already FINISHED elsewhere in the
            // cascade is a different thing entirely and does NOT arrive here:
            // its frame took its marker back out on unwind, so the diamond
            // processes twice exactly as C's unconditional
            // `dbProcess(pdst)` (`dbDbLink.c:512`) does.
            self.with_frame(rec, |frame| self.count_refused_active_entry(frame));
            return Ok(None);
        }

        Ok(Some((name, rec)))
    }

    /// C `dbProcess`'s already-active arm (`dbAccess.c:536-556` at R7.0.10)
    /// — the ONE place LCNT moves and the ONE place "Async in progress" is
    /// raised.
    ///
    /// C needs one test for "active" because its record support sets
    /// `precord->pact = TRUE` at the top of every `process()`, so PACT covers
    /// both the async wait and a cycle that is merely on the stack. The port
    /// sets PACT only for an async defer ([`RecordInstance::enter_pact`]), so
    /// "active" is two tests here: [`RecordInstance::is_processing`] for the
    /// async half, and the `visited` marker in
    /// [`Self::process_entry_prelude`] for the synchronous half. Two tests,
    /// one arm — both call this, so neither can decline more quietly than C.
    fn count_refused_active_entry(&self, rec: InFrame<'_>) {
        let mut instance = rec.write();

        // C `dbAccess.c:539-541`, printed before the bail decision; a TPRO
        // record re-entered on the stack has its set's trace on already.
        if debug_armed() && rec.set().tracing() {
            trace_dbprocess(format_args!(
                "dbProcess of Active '{}' with RPRO={}",
                instance.name, instance.common.rpro,
            ));
        }

        let snapshot = instance.max_lock_refusal();
        drop(instance);
        if let Some(snapshot) = snapshot {
            let inst = rec.read();
            inst.notify_from_snapshot(&snapshot);
        }
    }

    /// Run `f` with the frame gate of `rec`, for code outside any frame that
    /// needs a frame function: the set `rec` is in is taken (or recursed into)
    /// for the call, as `RecordCell::write` always did.
    #[inline]
    pub(crate) fn with_frame<R>(
        &self,
        rec: &Arc<RecordCell>,
        f: impl FnOnce(InFrame<'_>) -> R,
    ) -> R {
        let gate = FrameGate::of_held(rec.lock_record());
        f(gate.frame(rec))
    }

    /// The gate-taking entry — the ONLY `.await` in the whole H6 chain.
    ///
    /// Everything after the guard is bound lives in
    /// `process_record_with_links_body`, which is a plain `fn`: the
    /// L1 gate-held region contains zero suspension points by construction,
    /// which is what C's `dbProcess` gives for free (`dbScanLock` is a
    /// blocking mutex and the whole cycle between lock and unlock is
    /// straight-line C).
    async fn process_record_with_links_inner(
        &self,
        name: &[u8],
        visited: &mut ProcStack,
        is_continuation: bool,
        acquire_gate: bool,
        // This cycle is driven by a driver interrupt callback
        // (`asyn:READBACK` / SCAN="I/O Intr" output), not a put/FLNK/scan.
        // For an output record it forces the read-back-no-write contract
        // (C `devAsynInt32.c::processBo` `newOutputCallbackValue` branch).
        // Always `false` for client/FLNK/scan entries.
        device_callback: bool,
    ) -> CaResult<()> {
        self.run_process_frame(
            ProcessTarget::Name(name),
            visited,
            acquire_gate,
            is_continuation,
            device_callback,
        )
    }

    /// C `dbGetTimeStampTag` (`dbLink.c:418-430`) — the single owner of "read
    /// a link's source timestamp", dispatched to the target's lset.
    /// `dbDbGetTimeStampTag` (`dbDbLink.c`) copies the source record's `time`
    /// and `utag`; the CA lset answers from its cached monitor and the CA wire
    /// carries no userTag, so it contributes 0.
    ///
    /// The tag is always returned; C's callers differ only in whether they ask
    /// for it. `recGbl.c:317` passes `&prec->utag`, while every `std/dev` soft
    /// input dset reaches this through the `dbGetTimeStamp` macro
    /// (`dbLink.c:413-416`), which passes NULL — so those callers DROP the tag,
    /// and this port drops it at the same call sites C does.
    ///
    /// `None` is C's non-zero return (`S_db_noLSET`, or an unresolvable
    /// target). A `None` tag leaves the caller's `utag` as it is: a CA link,
    /// whose lset has only `getTimeStamp` (`dbCa.c:828`), and a simple PV of
    /// this IOC, which lends the time a GET of it shows.
    pub(super) fn db_get_time_stamp_tag(
        &self,
        link: &crate::server::record::ParsedLink,
    ) -> Option<(crate::types::WallTime, Option<u64>)> {
        match link {
            crate::server::record::ParsedLink::Db(l) => self.db_link_time_stamp_tag(l),
            crate::server::record::ParsedLink::Ca(_) => self.ca_link_time_stamp(link.external()?),
            crate::server::record::ParsedLink::Pva(_)
            | crate::server::record::ParsedLink::PvaJson(_) => {
                let (time, utag) = ext_time_pair(self.external_link_time(link.external()?)?);
                Some((time, Some(utag)))
            }
            // `lnkCalc_getTimestampTag` (`lnkCalc.c:749-762`) answers from
            // `clink->time`/`clink->utag` whenever the link has a `time`
            // input, read or not; no `time` key is C's `return -1` at `:761`.
            crate::server::record::ParsedLink::Calc(calc) => {
                calc.time_source?;
                let (time, utag) = calc.val.stamp();
                Some((time, Some(utag)))
            }
            _ => None,
        }
    }

    fn ca_link_time_stamp(
        &self,
        link: crate::server::record::ExternalRef<'_>,
    ) -> Option<(crate::types::WallTime, Option<u64>)> {
        let (time, _) = ext_time_pair(self.external_link_time(link)?);
        Some((time, None))
    }

    /// `recGblGetTimeStampSimm`'s two link reads for a simulated input, TSEL
    /// then SIOL.
    ///
    /// C reaches the SIOL arm (`recGbl.c:332-346`) only when `TSEL` leaves
    /// `TSE` at `epicsTimeEventDeviceTime` and is not a `.TIME` link, so the
    /// SIOL is looked at only then: every other cycle pays for the one `TSEL`
    /// read it always owed and nothing for a stamp it would discard. Takes
    /// other records' locks, so no data guard may be held.
    ///
    /// `value_time` is what a SIOL read that served the record's value left of
    /// its time; without one the link is asked.
    fn read_sim_stamp(
        &self,
        rec: InFrame<'_>,
        siol: &crate::server::record::ParsedLink,
        value_time: Option<Option<super::links::SourceTime>>,
        visited: &mut ProcStack,
    ) -> (super::TselStamp, SiolStamp) {
        if let Some(withheld) = Self::withheld_stamp(rec) {
            return (withheld, SiolStamp::Keep);
        }
        let (link, own_tse) = {
            let instance = rec.read();
            (Self::tsel_link(&instance), instance.common.tse())
        };
        let tsel = match link {
            None => super::TselStamp::None,
            Some(link) => self.read_tsel_link(rec, link, visited),
        };
        let tse = match tsel {
            super::TselStamp::Time(..) | super::TselStamp::TimeFailed => {
                return (tsel, SiolStamp::Keep);
            }
            super::TselStamp::Tse(tse) => tse,
            super::TselStamp::None | super::TselStamp::Failed => own_tse,
            super::TselStamp::Withheld => unreachable!("returned above"),
        };
        if tse != crate::server::record::EPICS_TIME_EVENT_DEVICE_TIME {
            return (tsel, SiolStamp::Keep);
        }
        (tsel, self.siol_stamp(rec, siol, value_time))
    }

    /// The SIOL half of `recGblGetTimeStampSimm` (`recGbl.c:332-346`). A SIOL
    /// that yields no stamp is errlogged here, with no guard held.
    #[inline(never)]
    fn siol_stamp(
        &self,
        rec: InFrame<'_>,
        siol: &crate::server::record::ParsedLink,
        value_time: Option<Option<super::links::SourceTime>>,
    ) -> SiolStamp {
        if crate::server::recgbl::simm::is_constant(siol) {
            return SiolStamp::Now;
        }
        match value_time.unwrap_or_else(|| self.db_get_time_stamp_tag(siol)) {
            Some((time, utag)) => SiolStamp::From(time, utag),
            None => {
                let pvname = match siol {
                    crate::server::record::ParsedLink::Db(l) => l.pvname().clone(),
                    crate::server::record::ParsedLink::Ca(ca) => ca.pv.clone(),
                    _ => crate::types::RecordName::from(""),
                };
                crate::runtime::log::errlog_vprintf(format_args!(
                    "recGblGetTimeStampSimm: dbGetTimeStamp (sim mode) failed, {}.SIOL = {pvname}\n",
                    rec.unframed().name()
                ));
                SiolStamp::Keep
            }
        }
    }

    /// The locality half of [`Self::db_get_time_stamp_tag`] for a DB link,
    /// decided by its answer: `dbInitLink` (`dbLink.c:115-128`) makes a DB
    /// link this IOC does not serve a CA link, so its timestamp comes from
    /// the CA lset's cached monitor and carries no userTag. The latch is the
    /// link's own, never a channel opened for the lookup.
    fn db_link_time_stamp_tag(
        &self,
        db: &crate::server::record::DbLink,
    ) -> Option<(crate::types::WallTime, Option<u64>)> {
        match self.db_link_target(db) {
            super::links::LinkTarget::Local(src) => {
                let g = src.read();
                Some((g.common.time, Some(g.common.utag)))
            }
            super::links::LinkTarget::LocalNotRecord => {
                Some((self.db_link_simple_pv(db)?.time(), None))
            }
            super::links::LinkTarget::External => self.ca_link_time_stamp(db.external()),
        }
    }

    /// C `recGblGetTimeStampSimm`'s TSEL half (`recGbl.c:315-323`): read the
    /// record's `TSEL` link as the `.TIME` form (`TIME`/`UTAG`) or as a `TSE`
    /// source (every other form).
    ///
    /// Reads only — the store and the `TSE`→`TIME` lookup that follows it in C
    /// are `TselStamp::stamp`, which cannot be reached without the value this
    /// returns. Call it at the record's stamp point, not at the head of the
    /// cycle: C reads `TSEL` inside `recGblGetTimeStamp`, so a `.TIME` TSEL
    /// sees whatever the cycle has already done to its source — `calcRecord.c`
    /// runs `fetch_values` (`:120`) before the stamp (`:127`), so an `INPn PP`
    /// that reprocessed the TSEL source moves the stamp this record adopts.
    /// The link read takes its own locks (a failed `dbGetLink` writes
    /// `LINK_ALARM` into this record), so it must not run under the caller's
    /// data guard — which is the whole reason C's single function is two here.
    fn read_tsel(&self, rec: InFrame<'_>, visited: &mut ProcStack) -> super::TselStamp {
        // Its own statement: the borrow ends before the read below, which
        // writes this record.
        let link = Self::tsel_link(&rec.read());
        match link {
            None => super::TselStamp::None,
            Some(link) => self.read_tsel_link(rec, link, visited),
        }
    }

    /// [`Self::read_tsel`] for the cycle's own stamp point: the one read that
    /// hands a pass with no `recGblGetTimeStamp` its
    /// [`TselStamp::Withheld`](super::TselStamp::Withheld), so no stamp site
    /// of the cycle stores TIME for it.
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn cycle_tsel(&self, rec: InFrame<'_>, visited: &mut ProcStack) -> super::TselStamp {
        if let Some(withheld) = Self::withheld_stamp(rec) {
            return withheld;
        }
        self.read_tsel(rec, visited)
    }

    #[cold]
    #[inline(never)]
    fn cycle_tsel_out_of_line(
        &self,
        rec: InFrame<'_>,
        visited: &mut ProcStack,
    ) -> super::TselStamp {
        self.cycle_tsel(rec, visited)
    }

    /// The stamp of a pass whose cycle stamp is withheld, `None` for every
    /// other: always for an own-stamp type, and for a
    /// [`CycleHooks::STAMP_REQUEST`] type unless the pass's `process()` asked
    /// — which the asking consumes. The plan answers for every type that
    /// never withholds, without the lock.
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn withheld_stamp(rec: InFrame<'_>) -> Option<super::TselStamp> {
        if !rec.process_plan().hooks.withholds_cycle_stamp() {
            return None;
        }
        Self::unrequested_stamp(&mut rec.write())
    }

    /// [`crate::server::record::Record::own_time_stamp`]'s TIME for a pass
    /// that did not ask, stored where a TSEL source's would be.
    #[cold]
    #[inline(never)]
    fn unrequested_stamp(instance: &mut RecordInstance) -> Option<super::TselStamp> {
        if Self::stamp_requested(instance) {
            return None;
        }
        Some(match instance.record.own_time_stamp() {
            Some(time) => super::TselStamp::Time(time, None),
            None => super::TselStamp::Withheld,
        })
    }

    #[cold]
    #[inline(never)]
    fn stamp_requested(instance: &mut RecordInstance) -> bool {
        instance.cycle_hooks().has(CycleHooks::STAMP_REQUEST)
            && instance.record.take_time_stamp_request()
    }

    /// The TSEL link this cycle has to read — `None` for a constant TSEL,
    /// decided under whatever guard the caller already holds. C `recGbl.c:315`
    /// wraps the whole TSEL read in `if (!dbLinkIsConstant(plink))`: a constant
    /// or unset TSEL is skipped outright and TSE keeps its own value.
    fn tsel_link(instance: &RecordInstance) -> Option<TselLink> {
        (instance.common.stamp_mode() == crate::server::record::StampMode::FromTsel).then(|| {
            TselLink {
                link: Arc::clone(instance.parsed_tsel.shared()),
                is_time: instance.common.tsel_is_time(),
            }
        })
    }

    /// The link half of [`Self::read_tsel`]. Takes other records' locks, so
    /// the caller's data guard must be released first.
    fn read_tsel_link(
        &self,
        rec: InFrame<'_>,
        tsel_link: TselLink,
        visited: &mut ProcStack,
    ) -> super::TselStamp {
        if tsel_link.is_time {
            // C `dbGetTimeStampTag(plink, &prec->time, &prec->utag)` and its
            // `return` (`recGbl.c:316-321`), taken whether it failed or not.
            match self.db_get_time_stamp_tag(&tsel_link.link) {
                Some((time, utag)) => super::TselStamp::Time(time, utag),
                None => {
                    crate::runtime::log::errlog_vprintf(format_args!(
                        "recGblGetTimeStamp: dbGetTimeStamp failed for {}.TSEL\n",
                        rec.unframed().name()
                    ));
                    super::TselStamp::TimeFailed
                }
            }
        } else {
            use crate::server::recgbl::simm::LinkFetch;
            // Non-`.TIME` TSEL: C `dbGetLink(&tsel, DBR_SHORT, &prec->tse)`
            // loads TSE from the link regardless of its type; a CONSTANT TSEL
            // never reaches here (`tsel_link`). A failed read, conversion
            // included, is `TselStamp::Failed`, whose LINK alarm the stamp
            // raises where C's read sits.
            let short = crate::server::record::InputLinkRequest::As(
                crate::server::record::LinkReadAs::Short,
            );
            match self.db_try_get_link_requested(rec, "TSEL", &tsel_link.link, short, visited, None)
            {
                LinkFetch::Value(val) => super::TselStamp::Tse(val.to_dbf_i16().unwrap_or(0)),
                LinkFetch::Failed => super::TselStamp::Failed,
                LinkFetch::NoData => super::TselStamp::None,
            }
        }
    }

    /// C `recGblGetTimeStamp` (`recGbl.c:305-308`) in full — the TSEL read
    /// followed by the TSE→TIME event lookup, for a soft record.
    ///
    /// The pair is spelled out at each stamp point that has its own data guard
    /// open; this is the entry for the callers that do not — `seq`, whose C
    /// `process` calls `recGblGetTimeStamp` once per link group
    /// (`seqRecord.c:261`).
    pub(crate) fn rec_gbl_get_time_stamp_in(&self, rec: InFrame<'_>, visited: &mut ProcStack) {
        let tsel = self.read_tsel(rec, visited);
        let mut instance = rec.write();
        let inst = &mut *instance;
        tsel.stamp(&inst.name, &mut inst.common, || false);
    }

    /// The cycle stamp of a [`StampPoint::is_late`] type, its TSEL read
    /// included.
    #[inline(never)]
    fn stamp_at_late_point(&self, guard: &mut DataGuard<'_>, visited: &mut ProcStack) {
        let tsel = self.tsel_under(guard, visited);
        let instance = guard.hold();
        let begun = instance.common.begin_stamp();
        instance.stamp_time_begun(begun, tsel);
    }

    /// The cycle's TSEL half of `recGblGetTimeStampSimm`, from under the data
    /// guard, which is let go only for a TSEL that is a link and held again on
    /// return.
    #[inline(always)]
    fn tsel_under(&self, guard: &mut DataGuard<'_>, visited: &mut ProcStack) -> super::TselStamp {
        match Self::tsel_link(guard.hold()) {
            None => super::TselStamp::None,
            Some(link) => {
                guard.release();
                let tsel = self.read_tsel_link(guard.rec, link, visited);
                guard.hold();
                tsel
            }
        }
    }

    /// The text every link in [`Record::multi_input_links`](crate::server::record::Record::multi_input_links) held when this
    /// process cycle started.
    ///
    /// A by-name field read is a linear search of the record type's declared
    /// names — around ninety on a calc — so the multi-input fetch reads the
    /// twelve `INPA`..`INPL` once, here.
    fn read_input_link_texts(instance: &RecordInstance) -> InputLinkTexts {
        InputLinkTexts::read_own(instance)
    }

    /// The input stage of a soft record whose only read is a DB link to
    /// another local record, read at the request the record names, under the
    /// guard the caller holds, as C `dbGetLink` reads through the held lock
    /// set. Nothing is cloned out and nothing is locked again; `None` for a
    /// link that needs the guard released (a PP source, a self-link, a target
    /// found by name, a remote timestamp to adopt), which takes the general
    /// path. `tell_nelements` is [`CycleHooks::INP_NELEMENTS`](crate::server::record::CycleHooks::INP_NELEMENTS).
    // Off the debug FLNK frame; see `process_cycle`.
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn soft_db_inp_stage(
        &self,
        rec: InFrame<'_>,
        instance: &mut crate::server::record::RecordInstance,
        tell_nelements: bool,
    ) -> Option<InputStage> {
        let crate::server::record::InputLinkRequest::As(read_as) =
            crate::server::record::InputLinkRequest::for_inp(
                &*instance.record,
                instance.common.dtyp.soft(),
            )
        else {
            return None;
        };
        // The Raw dset's read lands in RVAL through `raw_soft_input`, which
        // takes the value wrapped.
        let typed = SoftRead::of(read_as).filter(|_| {
            instance.common.dtyp.soft() != Some(crate::server::device_support::SoftDtyp::Raw)
        });
        // Forced General is the oracle the differential harness compares
        // against: the wrapped read every request took before.
        #[cfg(test)]
        let typed = typed.filter(|_| !instance.plan_forced_general);
        let reads = match typed {
            Some(read) => Reads::Typed(self.soft_db_inp_read::<SoftReading>(
                rec,
                instance,
                read,
                tell_nelements,
            )?),
            None => Reads::Inp(self.soft_db_inp_read::<EpicsValue>(
                rec,
                instance,
                read_as,
                tell_nelements,
            )?),
        };
        Some(InputStage {
            is_soft: true,
            resolved: 0,
            reads: ManuallyDrop::new(reads),
        })
    }

    /// The read of [`Self::soft_db_inp_stage`], at a request the caller
    /// already holds. The source's severity is inherited as the read
    /// returns, as `dbGetLink` raises it, so what is handed back is the one
    /// thing left to apply: the value, `None` for a read that failed.
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn soft_db_inp_read<V: SoftDbValue>(
        &self,
        rec: InFrame<'_>,
        instance: &mut crate::server::record::RecordInstance,
        request: V::Request,
        tell_nelements: bool,
    ) -> Option<Option<V>> {
        if !instance.dset_reads_inp()
            || !matches!(instance.parsed_inp.link(), crate::server::record::ParsedLink::Db(db)
            if db.policy != crate::server::record::LinkProcessPolicy::ProcessPassive)
        {
            return None;
        }
        let (link, at, reader) = self.inp_addr(instance)?;
        if Arc::ptr_eq(&at.rec, rec.unframed()) {
            return None;
        }
        // C `dbGetNelements`, settled with the address; told before the read,
        // whose failure must still find what the count decided, and asked
        // for. A refused count takes the general path, which carries the
        // refusal.
        let request = if tell_nelements {
            if !reader
                .record
                .set_inp_nelements(Some(i64::from(at.final_no_elements)))
            {
                return None;
            }
            V::asking(request, at.final_no_elements as usize)
        } else {
            request
        };
        let (value, left, alarm) = V::read(
            self,
            rec.set(),
            link,
            at,
            (rec.unframed(), &reader),
            request,
        );
        let inherited = self.input_link_inheritance(rec, link, alarm);
        if let Some((ms, alarm)) = inherited {
            super::links::inherit_sevr_msg(&mut instance.common, ms, &alarm);
        }
        instance.set_fetch_gate_failed(false);
        V::land(left, &mut *instance.record);
        Some(value)
    }

    /// `fetch_input_stage` for [`CyclePlan::ConstSoftIn`](crate::server::record::record_instance::CyclePlan::ConstSoftIn): INP constant, no
    /// other read, soft DTYP — the stage's own early return, taken without
    /// asking.
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn plain_input_stage(guard: &mut DataGuard<'_>) -> InputStage {
        let instance = guard.hold();
        instance.push_process_context();
        instance.set_fetch_gate_failed(false);
        InputStage::none(true, 0)
    }

    /// C `sCalcoutRecord.c::fetch_values` second loop; out of line because
    /// only string-input records run it and inlined it shifts the frame.
    #[cold]
    #[inline(never)]
    fn fetch_string_inputs(
        &self,
        rec: InFrame<'_>,
        name: &[u8],
        visited: &mut ProcStack,
        link_alarms: &mut LinkAlarms,
    ) -> Vec<(String, EpicsValue)> {
        let link_info: Vec<(
            Arc<crate::server::record::ParsedLink>,
            &'static str,
            &'static str,
        )> = {
            let instance = rec.read();
            rec.rdes()
                .string_input_links(&*instance.record)
                .iter()
                // C (:895-911): an unset link is neither CA_LINK nor
                // DB_LINK, so neither `dbGetLink` branch runs, `status`
                // stays 0, and the string field keeps whatever was last
                // put to it. Dropping it here is that same skip, taken
                // before the text is materialised rather than after.
                .filter_map(|(lf, vf)| {
                    let link = instance.record_link(lf);
                    (!matches!(**link, crate::server::record::ParsedLink::None))
                        .then(|| (link.clone(), *lf, *vf))
                })
                .collect()
        }; // read lock dropped
        let mut results = Vec::with_capacity(link_info.len());
        for (parsed, link_field, val_field) in &link_info {
            let parsed: &crate::server::record::ParsedLink = parsed;
            // C's `default: break`: a link the record's switch has no case
            // for is never `dbGetLink`ed — no PP of the source, no read,
            // no alarm, no value written (`fetch_multi_input_general`).
            let request = rec.read().record.input_link_request(link_field);
            if matches!(request, crate::server::record::InputLinkRequest::NotRead) {
                continue;
            }

            // C `sCalcoutRecord.c:916` / `:934` read these with `dbGetLink`
            // like every other input, so a failed one raises `setLinkAlarm`
            // (LINK/INVALID, AMSG `field INAA`) even though `fetch_values`
            // itself returns 0 (`:941`) and never gates `sCalcPerform`.
            let (fetch, alarm, _raw) = match parsed {
                crate::server::record::ParsedLink::Db(db)
                    if self
                        .process_passive_db_source(Some(rec.unframed()), db, visited)
                        .is_err() =>
                {
                    self.db_get_link_failed(rec, link_field, parsed);
                    (crate::server::recgbl::simm::LinkFetch::Failed, None, false)
                }
                _ => self.db_get_link_deferred(rec, link_field, parsed, None, request),
            };
            if let Some(pair) = self.input_link_inheritance(rec, parsed, alarm) {
                link_alarms.push(pair);
            }
            let text = match fetch {
                crate::server::recgbl::simm::LinkFetch::Value(value) => string_link_text(&value),
                // C (:894-911) only reads a CA_LINK or a DB_LINK; a
                // CONSTANT string link is never read and never seeded:
                // the `if (i < MAX_FIELDS)` gate around the seed
                // (`sCalcoutRecord.c:257-260`, under the comment "Don't
                // InitConstantLink the string links" at `:256`) skips
                // every string link, so `status` stays 0 and the string
                // field keeps what was last put to it — no diagnostic.
                crate::server::recgbl::simm::LinkFetch::NoData => continue,
                // C (:939-940): `epicsSnprintf(*psvalue, STRING_SIZE-1,
                // "%s:fetch(%s) failed", pcalc->name, sFldnames[i])` — the
                // failed fetch REPLACES the value with the diagnostic; the
                // previous string is not kept, and the record still computes.
                crate::server::recgbl::simm::LinkFetch::Failed => truncate_string_field(
                    PvString::from(format!(
                        "{}:fetch({val_field}) failed",
                        String::from_utf8_lossy(name)
                    )),
                    STRING_SIZE_ARG_MAX_LEN,
                ),
            };
            results.push((val_field.to_string(), EpicsValue::String(text)));
        }
        results
    }

    /// The process cycle's input stage — C's `dbGetLink` calls before the
    /// record body: the soft INP, the closed-loop DOL, the multi-input and
    /// string-input arrays, `sel`'s NVL. Runs with no record lock held, since
    /// every read takes the SOURCE's lock.
    ///
    /// The one guard it takes is for the two per-cycle hooks the record owes
    /// whatever its links say — the process-context push and
    /// `pre_input_link_actions`, which `compress` and `scalcout` use to reset
    /// cycle state — and for the facts that decide whether there is anything
    /// to read at all. A stock database wires none of a `calc`'s inputs, and
    /// that cycle used to walk the whole stage to learn it: the empty INP read
    /// through three classifiers, twelve slots asked for a text that was
    /// never set. It now gets [`InputStage::none`] from inside that guard.
    // Off the debug FLNK frame; see `process_cycle`.
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn fetch_input_stage(
        &self,
        name: &[u8],
        guard: &mut DataGuard<'_>,
        plan: &crate::server::record::record_instance::ProcessPlan,
        input_link_texts: &InputLinkTexts,
        visited: &mut ProcStack,
    ) -> InputStage {
        let rec = guard.rec;
        let shape = {
            let instance = guard.hold();

            let is_soft = instance.common.dtyp.is_soft();

            // C `vt.ptime = (dbLinkIsConstant(&prec->tsel) &&
            // prec->tse == epicsTimeEventDeviceTime) ? &prec->time : NULL`
            // — `devAiSoft.c:73-74`, and byte-for-byte the same in every one of
            // the 23 soft input dsets. TSE=-2 says "the device stamps this
            // record", and for a soft channel the device IS the INP link, so
            // `recGblGetTimeStampSimm` (recGbl.c:324-342) deliberately leaves
            // `time` alone and the dset is the only thing that fills it.
            //
            // The TSEL half is read here, ahead of the stamp point where
            // `read_tsel` runs, for the reason C can read it before
            // `recGblGetTimeStampSimm` does: this tests only whether the link
            // is CONSTANT, and a CONSTANT tsel is never loaded into TSE by
            // either — `recGbl.c:315` gates the `dbGetLink` on
            // `!dbLinkIsConstant` — so the two orders cannot disagree.
            let wants_source_time =
                instance.common.stamp_mode() == crate::server::record::StampMode::DeviceTime;

            // DOL link info for the records that perform C's SCALAR
            // closed-loop DOL fetch. Which records those are is
            // `Record::fetches_dol_closed_loop`, whose doc carries the C
            // citations and names the OMSL-bearing records that answer false.
            let dol = if plan.fetches_dol_closed_loop {
                let (omsl, oif) = instance.dol_mode();
                if omsl == 1 {
                    let dol_parsed = instance.cycle_link(CycleLink::Dol).clone();
                    // C `!dbLinkIsConstant(&prec->dol)` gates the per-cycle
                    // DOL fetch in every OMSL record (e.g.
                    // `aoRecord.c:181`, `boRecord.c:192`,
                    // `dfanoutRecord.c:117`): a *constant* DOL is applied to
                    // VAL exactly once at init via `recGblInitConstantLink`
                    // and never re-sourced at process — so a client caput to
                    // VAL is not clobbered every cycle. Only a real
                    // (DB/CA/PVA) link is fetched here. The per-record init
                    // application lives in each record's `init_record`.
                    if matches!(*dol_parsed, crate::server::record::ParsedLink::Constant(_)) {
                        None
                    } else {
                        Some((dol_parsed, oif))
                    }
                } else {
                    None
                }
            } else {
                None
            };

            // C reads NVL ONLY in `Specified` mode: the `dbGetLink(&nvl,
            // ...)` at `selRecord.c:423` sits inside `if (prec->selm ==
            // selSELM_Specified)` and the all-inputs loop below it never
            // touches the link. So in High/Low/Median a dead NVL processes
            // no PP source and raises no `setLinkAlarm`, and SELN keeps
            // its value.
            let sel_nvl_link =
                if plan.sel_nvl && instance.record.record_type() == "sel" && instance.selm() == 0 {
                    let link = instance.cycle_link(CycleLink::Nvl).clone();
                    (!matches!(*link, crate::server::record::ParsedLink::None)).then_some(link)
                } else {
                    None
                };

            // The pre-input stage's own two asks, under the same guard: C
            // hands a record its `dbCommon` context for free, and the port's
            // hook plus `pre_input_link_actions` were taking an acquisition of
            // their own immediately after this one for a list that is empty on
            // all but compress, histogram, scalcout, sseq and waveform.
            instance.push_process_context();
            if plan
                .hooks
                .has(crate::server::record::CycleHooks::LINK_CHECK)
            {
                self.check_links_in_cycle(name, instance);
            }
            let pre_input_actions = if plan.hooks.has(crate::server::record::CycleHooks::PRE_INPUT)
            {
                // `!dbLinkIsConstant(&prec->dol)`, from the link the put cache
                // already parsed; a type with no DOL link has nothing to fetch.
                let dol_is_constant =
                    crate::server::recgbl::simm::is_constant(instance.cycle_link(CycleLink::Dol));
                let inst = &mut *instance;
                inst.record
                    .pre_input_link_actions(dol_is_constant, &mut inst.dpvt)
            } else {
                crate::server::record::ProcessActions::new()
            };

            // Everything the stage below could read is unset: the answer C's
            // `dbConstGetValue` gives twelve times over, taken once, and
            // taken before INP is cloned out of the guard — the clone is the
            // fetch's to own once the guard is released. The type-static
            // halves come off the plan; the per-instance halves were read
            // under this guard.
            let no_other_reads = dol.is_none()
                && pre_input_actions.is_empty()
                && !plan.string_input
                && !plan.sel_nvl
                && !plan.resolves_subroutine_from_link;
            let only_own_inputs = no_other_reads && !instance.dset_reads_inp();
            if only_own_inputs && input_link_texts.none_set() {
                instance.set_fetch_gate_failed(false);
                return InputStage::none(is_soft, 0);
            }
            // The soft INP of a record with no other read: a DB link to
            // another local record — see `soft_db_inp_stage`.
            if no_other_reads
                && is_soft
                && !wants_source_time
                && input_link_texts.none_set()
                && !instance.inp_is_pn_link()
                && let Some(stage) = self.soft_db_inp_stage(
                    rec,
                    instance,
                    plan.hooks
                        .has(crate::server::record::CycleHooks::INP_NELEMENTS),
                )
            {
                return stage;
            }
            // The cycle whose only reads are the record's own input links,
            // each at its own type — a wired `calc` — is the multi-input
            // loop alone: no INP or DOL to clone out and read, no deferred
            // delivery for the body's hold. It runs below in that shape,
            // under the guard this block holds.
            if only_own_inputs && plan.multi_inputs_read_native && !plan.narrows_input_links {
                Err(is_soft)
            } else {
                // A constant (or unset) INP is no read — C `dbConstGetValue`
                // returns 0 without touching the buffer — nor is one an Async
                // dset refused at `add_record` (`dpvt` NULL), so nothing below
                // asks it: not the soft read, not the source alarm, not a
                // remote time. `None` says so once, instead of each reader
                // finding out.
                let inp = if instance.dset_reads_inp() {
                    if instance.inp_is_pn_link() {
                        return self.async_soft_inp_stage(
                            name,
                            guard,
                            is_soft,
                            wants_source_time,
                            visited,
                        );
                    }
                    Some(instance.parsed_inp.shared().clone())
                } else {
                    None
                };
                // Asked here, under the hold, so the typed conversion below
                // does not lock the reader again just to ask it.
                let inp_request = inp.is_some().then(|| {
                    crate::server::record::InputLinkRequest::for_inp(
                        &*instance.record,
                        instance.common.dtyp.soft(),
                    )
                });
                Ok((
                    inp,
                    inp_request,
                    is_soft,
                    wants_source_time,
                    dol,
                    pre_input_actions,
                    sel_nvl_link,
                ))
            }
        };
        let (
            inp,
            inp_request,
            is_soft,
            wants_source_time,
            dol_info,
            pre_input_actions,
            sel_nvl_link,
        ) = match shape {
            Ok(general) => general,
            Err(is_soft) => {
                let resolved = self.fetch_own_native_inputs(guard, plan, input_link_texts, visited);
                return InputStage::none(is_soft, resolved);
            }
        };
        // The reads between here and the multi-input loop — pre-input
        // actions, INP, DOL, NVL, SUBL — go through the by-name link readers,
        // which take the record's lock themselves; the loop takes the guard
        // back.
        if inp.is_some()
            || dol_info.is_some()
            || plan.sel_nvl
            || plan.resolves_subroutine_from_link
            || !pre_input_actions.is_empty()
        {
            guard.release();
        }

        // 1.1. Pre-input-link actions: actions a record needs the
        // framework to execute BEFORE any input-link fetch this cycle.
        //
        // C `devEpidSoftCallback.c:120-151`: a DB-type readback-trigger
        // (TRIG) link is written with `dbPutLink` — which synchronously
        // processes the triggered source — and only then does
        // `dbGetLink(&pepid->inp, ...)` read CVAL. The trigger write
        // must land before the `INP -> CVAL` fetch, in the same pass.
        // `pre_process_actions` runs too late (after the input-link
        // fetch below), so `pre_input_link_actions` is a strictly
        // earlier hook. The record needs `dtyp` to decide whether the
        // callback DSET is active, so push the process context first.
        //
        // The ReadDbLink actions of this stage go through the reporting owner
        // (`execute_read_db_links`), not the fire-and-forget one: a failed read
        // here is a `dbGetLink` failure like any other, and the record must be
        // able to see it. C `aaoRecord.c::process` (167-168) aborts the whole
        // cycle when its closed-loop DOL fetch fails —
        // `if ((status = fetchValue(prec, 0))) return status;` returns BEFORE
        // `writeValue`, `monitor` and `recGblFwdLink` — which it can only do
        // because `fetchValue`'s `dbGetLink` status reaches it. Discarding the
        // outcome (as this stage did) let a dead DOL write a stale VAL to OUT,
        // post monitors and fire the forward link, every cycle, with no alarm.
        let mut pre_input_resolved: Vec<&'static str> = Vec::new();
        {
            // A `ResolveOutTarget` goes with the reads: epid's TRIG type is one
            // of the things the gate after them decides on.
            let is_read = |a: &crate::server::record::ProcessAction| {
                matches!(
                    a,
                    crate::server::record::ProcessAction::ReadDbLink { .. }
                        | crate::server::record::ProcessAction::ResolveOutTarget { .. }
                )
            };
            let mut pre_input_actions = pre_input_actions;
            if plan
                .hooks
                .has(crate::server::record::CycleHooks::PRE_INPUT_GATE)
            {
                // C `epidRecord.c:189-201`: what the reads delivered decides
                // whether the writes after them happen at all.
                let (reads, mut others): (Vec<_>, Vec<_>) = std::mem::take(&mut pre_input_actions)
                    .into_iter()
                    .partition(is_read);
                if !reads.is_empty() {
                    pre_input_resolved = self.execute_read_db_links(name, rec, &reads, visited);
                }
                let inst = guard.hold();
                match inst
                    .record
                    .gate_after_pre_input_reads(&pre_input_resolved, &mut inst.dpvt)
                {
                    Some(more) => others.extend(more.into_vec()),
                    None => others.clear(),
                }
                if !others.is_empty() {
                    guard.release();
                    self.execute_process_actions_in(name, rec, others, visited);
                }
            }
            if !pre_input_actions.is_empty() && pre_input_actions.iter().all(is_read) {
                // Nothing to split off: the list is its own `reads`.
                pre_input_resolved =
                    self.execute_read_db_links(name, rec, &pre_input_actions, visited);
            } else if !pre_input_actions.is_empty() {
                let (reads, others): (Vec<_>, Vec<_>) =
                    pre_input_actions.into_iter().partition(is_read);
                if !reads.is_empty() {
                    pre_input_resolved = self.execute_read_db_links(name, rec, &reads, visited);
                }
                if !others.is_empty() {
                    self.execute_process_actions_in(name, rec, others, visited);
                }
            }
        }

        // Read INP value, converted to the record's declared `dbrType`
        // request (stringin/lsi ask for `DBR_STRING`/`dbGetLinkLS` —
        // `devSiSoft.c:53`, `devLsiSoft.c:32` — so an ENUM/MENU source
        // delivers its state label, not the index).
        //
        // Value and source alarm come off ONE read (C `dbGetLink` reads once
        // through the link's `dbAddr` and folds the source's severity in the
        // same call). The alarm is the RAW read's: C's `dbDbGetValue` tail
        // gates on the READ's status, and the second read this replaces had no
        // conversion applied to it either.
        // Asked with the guard released (a self-referencing INP resolves
        // through this record), and told before the read, whose failure
        // must still find what the count decided, and which asks that many.
        // A count the record refuses leaves no INP to read
        // (`compressRecord.c:328-331`).
        let mut inp_refused = false;
        let mut inp_request = inp_request;
        let inp = match inp {
            Some(inp_parsed)
                if plan
                    .hooks
                    .has(crate::server::record::CycleHooks::INP_NELEMENTS) =>
            {
                let nelements = self.link_nelements(&inp_parsed);
                let reads = guard.hold().record.set_inp_nelements(nelements);
                guard.release();
                inp_refused = !reads;
                if let (Some(crate::server::record::InputLinkRequest::As(read_as)), Some(n)) = (
                    &mut inp_request,
                    nelements.and_then(|n| usize::try_from(n).ok()),
                ) {
                    *read_as = read_as.asking(n);
                }
                reads.then_some(inp_parsed)
            }
            inp => inp,
        };
        // C `readLocked` (`devAiSoft.c:54-63`) reads the source's time with the
        // value and keeps it only if that read succeeded. The tag is dropped
        // because `dbGetTimeStamp` passes NULL for it (`dbLink.c:413-416`); a
        // `lnkCalc` INP has already copied its own tag in the read.
        let mut inp_time = None;
        let (inp_value, inp_source_alarm) = match inp.as_ref() {
            Some(inp_parsed) => {
                let request = inp_request.expect("INP request is asked with the link");
                let (raw, alarm, render) = self.read_link_value_soft_with_alarm(
                    Some(guard.rec.unframed()),
                    inp_parsed,
                    is_soft,
                    request.renders_at_source(),
                    visited,
                    (is_soft && wants_source_time).then_some(&mut inp_time),
                );
                (
                    raw.and_then(|v| {
                        self.typed_input_value_requested(rec, "INP", inp_parsed, request, v, render)
                    }),
                    alarm,
                )
            }
            None => (None, None),
        };

        let inp_source_time = inp_value.as_ref().and(inp_time).map(|(t, _)| t);

        // epics-base PR #d0cf47c: single-INP MS-class link must also
        // propagate the source record's STAT/SEVR/AMSG just like the
        // multi-input fetch loop below does. Previously the INPA..L
        // path (calc/sub/aSub/sel) propagated alarms but plain single
        // INP (ai/bi/longin/mbbi/stringin) silently dropped them —
        // downstream MSS readers saw NoAlarm even when the source was
        // INVALID. Only fires for soft-channel records: hardware-driver
        // alarms travel through device-support's own last_alarm path.
        //
        // B2: a soft INP that is an external CA / pva link
        // also propagates the lset's alarm. The link string carries
        // no `MonitorSwitch` (the `?sevr=MS` modifier is stripped by
        // the parser before epics-base-rs sees it), so the lset has
        // already applied the MS/NMS/MSI gate — a `Some` LinkAlarm
        // here is one the lset decided to propagate. We fold it in as
        // `MaximizeStatus` so the gated severity AND message both
        // reach `LINK_ALARM`, matching `pvxs/ioc/pvalink_lset.cpp`
        // `recGblSetSevrMsg`.
        let inp_link_alarm: Option<(
            crate::server::record::MonitorSwitch,
            super::links::LinkAlarm,
        )> = if let Some(inp_parsed) = inp.as_ref()
            && is_soft
        {
            self.input_link_inheritance(rec, inp_parsed, inp_source_alarm)
        } else {
            None
        };

        // Read DOL value. Through the input-fetch owner, so C's
        // `dbDbGetValue` inheritance tail runs on it like every other
        // process-time read: `field(DOL,"SRC MS")` on an OMSL=closed_loop
        // ao/bo/dfanout raises the READER to the source's severity
        // (softIoc: SRC in MAJOR -> A1 SEVR MAJOR, STAT LINK). A constant DOL
        // never reaches here (`dol_info` excludes it — the constant is seeded
        // once at init), so the PP-aware fetch is the right one.
        //
        // The three outcomes stay APART here. C's DOL read is a `dbGetLink`
        // whose non-zero status has effects beyond "no value arrived":
        // `setLinkAlarm` raises LINK/INVALID (owned by `db_get_input_link`),
        // and every OMSL record then gates its own body on the status —
        // `if(!status) convert(prec, value)` (aoRecord.c:188,
        // longoutRecord.c:155, int64outRecord.c:146) or `goto CONTINUE`
        // (mbboRecord.c:206, mbboDirectRecord.c:186). Collapsing `Failed` into
        // "no value" with `LinkFetch::value()` dropped BOTH: a dead DOL left
        // the client's last `caput` sitting in VAL, ran the forward convert on
        // it, and drove it to the output with no alarm at all.
        let dol_fetch: Option<crate::server::recgbl::simm::LinkFetch> =
            dol_info.as_ref().map(|(dol_parsed, _oif)| {
                // Converted to the record's declared request: stringout reads
                // DOL with `DBR_STRING` (`stringoutRecord.c:141`), lso via
                // `dbGetLinkLS` (`lsoRecord.c:114`) — an ENUM/MENU DOL source
                // delivers its label, not the index.
                self.db_get_link_in(rec, "DOL", dol_parsed, visited)
            });
        // C's `if (status)` on the closed-loop DOL read, read twice below: once
        // by the record's own failure arm at the DOL-apply site, once by the
        // `goto CONTINUE` decision (mbboRecord.c:204-206).
        let dol_read_failed = matches!(
            dol_fetch,
            Some(crate::server::recgbl::simm::LinkFetch::Failed)
        );

        // 1.45. Sel NVL link: resolve NVL -> SELN BEFORE the input fetch.
        // C `selRecord.c::fetch_values` reads NVL into SELN first, then in
        // `Specified` mode fetches ONLY INP[SELN] (lines 421-432) — the
        // non-selected inputs are never read. Resolving the selector here
        // (rather than after the fetch) lets `select_input_links` restrict
        // the fetch list, so non-selected links raise no monitors and no
        // spurious link-alarm SEVR.
        // A CONSTANT NVL is not a failed read: C `selRecord.c:99` seeds SELN
        // from it once at init (`recGblInitConstantLink(&nvl, DBF_USHORT,
        // &seln)`) and `dbGetLink` then delivers nothing every cycle, so
        // `fetch_values` succeeds and `do_sel` runs on the seeded SELN.
        let mut sel_nvl_read_failed = false;
        let sel_nvl_value: Option<EpicsValue> = if !plan.sel_nvl {
            None
        } else {
            match sel_nvl_link {
                Some(parsed) => {
                    // sel asks for NVL at DBR_USHORT (`selRecord.c:423`), so
                    // the read delivers SELN's own type or fails with
                    // `dbGetLink`'s LINK alarm.
                    match self.db_get_link_in(rec, "NVL", &parsed, visited) {
                        crate::server::recgbl::simm::LinkFetch::Value(v) => Some(v),
                        crate::server::recgbl::simm::LinkFetch::NoData => None,
                        crate::server::recgbl::simm::LinkFetch::Failed => {
                            sel_nvl_read_failed = true;
                            None
                        }
                    }
                }
                None => None,
            }
        };
        // Selector index for `select_input_links`: the freshly-resolved NVL
        // value when present, else `None` (the hook falls back to the
        // record's current SELN).
        let sel_selector: Option<u16> = sel_nvl_value.as_ref().and_then(|v| match v {
            EpicsValue::UShort(n) => Some(*n),
            _ => None,
        });
        // What the cycle applies to SELN (DBF_USHORT, selRecord.dbd.pod:295).
        let sel_seln = sel_selector;

        // aSub LFLG=READ: read the subroutine name from the SUBL link and, if
        // it changed, re-resolve the function. C `aSubRecord.c::fetch_values`
        // does this before A..U (`:256-265`). `None` for everything that is
        // not an aSub in READ mode.
        let asub_dynamic = if plan.resolves_subroutine_from_link {
            self.resolve_asub_dynamic_subroutine(rec, visited)
        } else {
            None
        };

        // 1.5. Multi-input link fetch (calc/calcout/sel/sub)
        // C's `fetch_values` runs inside `process()`, under the record lock
        // it entered with, and each `dbGetLink` writes its result straight
        // into the record (`calcRecord.c:434`). The loop below does the
        // same: it holds the guard across a read whose target is another
        // record — the lock set is shared, so the target's lock is a
        // re-entry — and gives it up only for a read that could reach this
        // record's data again: a self-link, a `PP` source to process first,
        // a link with no local target. Each result is delivered, and its
        // alarm inherited, before the next link is read, as `dbGetLink` does.
        //
        // Link fields whose fetch actually produced a value this cycle —
        // pushed to the record via `set_resolved_input_links` so its
        // `process()` can observe link-fetch success (C
        // `RTN_SUCCESS(dbGetLink(...))`). ONE list per cycle, covering every
        // framework-run input read: the pre-input stage (aao DOL, sseq SELL),
        // the `multi_input_links` fetch, and the pre-process ReadDbLink reads.
        // Built only for a type that reads it.
        let resolved_link_fields = pre_input_resolved;
        let mut fold = FetchFold {
            stopped_before_inputs: sel_nvl_read_failed
                || asub_dynamic.as_ref().is_some_and(|ds| ds.stops_fetch),
            ..FetchFold::default()
        };
        let fetch_values_failed = {
            // The shape questions — what a failed read means
            // (`input_fetch_policy`), whether a constant delivers at process
            // (`printf` alone), and whether the fetch is C's `dbGetLink` —
            // are settled when the type is compiled, so the cycle carries
            // them rather than asking the record.
            let input_fetch_policy = plan.input_fetch_policy;
            // C `fetch_values` returns before this loop when the read that
            // names what it reads or runs failed — sel's NVL, aSub's SUBL or
            // the unregistered name it delivered — so no input is read.
            if !fold.stopped_before_inputs {
                let instance = guard.hold();
                // Restrict to the record's active inputs this cycle (sel
                // `Specified` → only INP[SELN]); `None` = fetch every link, which
                // is every record type but `sel` / `swait` and every pass of them
                // that does not narrow. That unrestricted case is what the cycle
                // pre-read at its top — see `read_input_link_texts` — so it is
                // taken here rather than read a second time. A restriction that
                // selects nothing is still a restriction: the `Option`, not the
                // emptiness, says whether the record narrowed its inputs this
                // pass.
                let restricted: Option<InputLinkTexts> = if plan.narrows_input_links {
                    instance
                        .record
                        .select_input_links(sel_selector)
                        .map(|subset| input_link_texts.read_narrowed(instance, subset))
                } else {
                    None
                };
                let link_texts = restricted.as_ref().unwrap_or(input_link_texts);
                let declared = link_texts.links();
                // The record's cache is indexed by its OWN list; a narrowed list
                // maps each of its slots back by name.
                let own = link_texts.own();
                let own_list = std::ptr::eq(declared, own);
                // Over the set links only: C's loop visits every declared link,
                // but an unset one is a `dbConstGetValue` success with nothing to
                // deliver, so the passes it would make here are no-ops.
                let mut wired = link_texts.wired();
                while wired != 0 {
                    let slot = wired.trailing_zeros() as usize;
                    wired &= wired - 1;
                    let (link_field, val_field) = declared[slot];
                    let cache_slot = if own_list {
                        Some(slot)
                    } else {
                        own.iter().position(|(lf, _)| *lf == link_field)
                    };
                    debug_assert!(
                        cache_slot.is_some(),
                        "select_input_links must narrow to a subset of multi_input_links"
                    );
                    let Some(cache_slot) = cache_slot else {
                        continue;
                    };
                    debug_assert_eq!(
                        own[cache_slot],
                        (link_field, val_field),
                        "a narrowed link is the same pair as its multi_input_links entry"
                    );
                    let Some(outcome) =
                        self.fetch_multi_input(guard, plan, own, cache_slot, visited)
                    else {
                        continue;
                    };
                    if fold.note(
                        input_fetch_policy,
                        cache_slot,
                        slot + 1 == declared.len(),
                        outcome,
                    ) {
                        break;
                    }
                }
            }

            // C `selRecord.c::fetch_values` returns the status of its LAST
            // `dbGetLink` (`:434-437` assigns `status` unguarded every pass),
            // and `process` (`:114-116`) gates `do_sel` on it in EVERY mode.
            // The gate is "the last link read FAILED" — never "a link
            // delivered no value": `dbGetLink` on an unset OR constant link
            // returns success (`dbConstGetValue`), and the field it would have
            // written keeps its init-seeded value, which flows into `do_sel`.
            let fetch_values_failed = fold.failed(input_fetch_policy);

            // The outcome, delivered here under the guard the loop holds: to
            // `Record::set_fetch_gate_failed` for the records that compute in
            // their own `process()` (calc/calcout/scalcout/acalcout/swait/sel)
            // — written on EVERY cycle, `false` included, so the flag cannot
            // outlive the cycle it belongs to — and, for sub/aSub, whose body
            // is the framework-dispatched subroutine, to the one-shot do_sub
            // skip (C `subRecord.c:144-147`,
            // `aSubRecord.c:216-218`: `status = fetch_values(prec); if
            // (status == 0) status = do_sub(prec);`), consumed by the single
            // owner `run_registered_subroutine`.
            let inst = guard.hold();
            inst.set_fetch_gate_failed(fetch_values_failed);
            if fetch_values_failed {
                inst.skip_subroutine_this_cycle();
            }
            fetch_values_failed
        };
        let resolved = fold.resolved;
        // The string-input fetch below reads this record by name through the
        // shared lock, so it runs with the guard released.
        if plan.string_input {
            guard.release();
        }

        // The multi-input fetch delivered everything it read; what is left
        // is the reads whose delivery waits for the body's own hold. A cycle
        // that made none of them — a `calc` with only its inputs wired —
        // hands the body the same nothing a cycle with no links does.
        let deferred = inp.is_some()
            || inp_refused
            || dol_info.is_some()
            || plan.sel_nvl
            || plan.string_input
            || plan.resolves_subroutine_from_link
            || !resolved_link_fields.is_empty()
            || inp_link_alarm.is_some();
        if !deferred {
            return InputStage::none(is_soft, resolved);
        }
        // PR #d0cf47c continued: the INP alarm (if any) goes into the same
        // `link_alarms` list the lock-section iterates over. Order doesn't
        // matter — `rec_gbl_set_sevr_msg` takes the maximum severity across
        // all sources.
        let mut link_alarms = LinkAlarms::new();
        if let Some(alarm) = inp_link_alarm {
            link_alarms.push(alarm);
        }
        // The two fetches only a deferring cycle has, made once the early
        // return is behind them: built before it, their empty results were
        // dropped on the path that never has them.
        // 1.6. String-input link fetch — C `sCalcoutRecord.c::fetch_values`'s
        // SECOND loop (890-942), over INAA..INLL → AA..LL. It is a separate
        // loop here for the same reason it is one in C: it does not feed the
        // fetch gate (`return(0)` at :943, so a failing string link never
        // suppresses sCalcPerform), a failed read writes a diagnostic INTO the
        // value field instead of leaving it alone, and a multi-element
        // DBF_CHAR/DBF_UCHAR source is read as escaped text. It is reached
        // only past the numeric loop's `return(status)` (:886), so a failed
        // numeric input leaves AA..LL as they were. See
        // `Record::string_input_links`.
        let string_input_values: Vec<(String, EpicsValue)> =
            if !plan.string_input || fetch_values_failed {
                Vec::new()
            } else {
                self.fetch_string_inputs(rec, name, visited, &mut link_alarms)
            };

        InputStage {
            is_soft,
            resolved,
            reads: ManuallyDrop::new(Reads::Links(LinkInputs {
                inp_value,
                inp_refused,
                inp_source_time,
                resolved_link_fields,
                sel_seln,
                dol_oif: dol_info.as_ref().map_or(0, |(_, oif)| *oif),
                dol_fetch,
                dol_read_failed,
                link_alarms,
                rare: (!string_input_values.is_empty() || asub_dynamic.is_some()).then(|| {
                    Box::new(RareInputs {
                        string_input_values,
                        asub_dynamic,
                    })
                }),
            })),
        }
    }

    /// The pass a [`ReadStart::Reentered`](crate::server::device_support::ReadStart::Reentered)
    /// completion ran inline, or a [`ProcessNow`](crate::server::record::ProcessAction::ProcessNow)
    /// asks for: C's `prset->process` from inside `queueRequest` or
    /// `processCallback`, under the recursive `dbScanLock` held there — not
    /// `dbProcess`, so no PACT test, breakpoint or cycle claim. Its status is
    /// dropped, as devMcaAsyn's `asynCallback` drops it.
    #[cold]
    #[inline(never)]
    fn run_reentered_pass(&self, name: &[u8], rec: InFrame<'_>, visited: &mut ProcStack) {
        let parked = visited.parked();
        let _ = self
            .process_record_with_links_body::<true>(name, rec, visited, true, false, false, false);
        if visited.parked() > parked {
            let _ = self.drive_hops(parked, visited);
        }
    }

    /// The record process cycle itself — C `dbProcess`'s body
    /// (`dbAccess.c:537-700`), entered with the record's advisory write gate
    /// already held (or deliberately not held, for the recursive /
    /// already-locked entries).
    ///
    /// **This function and everything it calls is synchronous.** That is the
    /// H6 contract: the gate-held region must contain no suspension point,
    /// because the gate is about to become a blocking priority-inheritance
    /// mutex and a suspended task holding it would deadlock the executor.
    /// Where C's `dbProcess`
    /// cannot finish inline it sets `PACT` and RETURNS, releasing
    /// `dbScanLock`, and the device callback re-takes the lock later
    /// (`dbAccess.c:611-628`, `dbNotify.c:252-264`); every deferred step here
    /// does the same — it stages work on a queue or spawns a task and returns.
    #[allow(clippy::too_many_arguments)]
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn process_record_with_links_body<const HOP: bool>(
        &self,
        name: &[u8],
        rec: InFrame<'_>,
        visited: &mut ProcStack,
        is_continuation: bool,
        device_callback: bool,
        traced: bool,
        claimed: bool,
    ) -> CaResult<()> {
        let mut cycle_end = CycleEndGuard::new(self, name, rec, claimed);
        let mut guard = DataGuard::new(rec);

        // 0a. PACT entry guard — C `dbProcess`'s PACT test (dbAccess.c:536,
        // 557-558 at R7.0.10). If the record is currently mid-async, do NOT
        // re-enter the body; hand the refusal to `count_refused_active_entry`,
        // which owns the counting and the alarm for both of the port's
        // "active" tests.
        //
        // Without this guard, FLNK / scan-loop / event scans dispatched onto
        // a record whose first cycle is still pending (async device support,
        // CA put_notify on PUTF) would re-enter `record.process()` while the
        // device's first response is still in flight — corrupting the
        // record's internal state machine and bypassing the C-parity
        // contract that callers see for `dbProcess`. This is where the port
        // decides what an ASYNC-active record does with a foreign process
        // request; `process_one_cp_target` used to pre-empt it with an
        // RPRO-and-skip of its own, which is how a starved CP target got an
        // extra device write instead of C's SCAN_ALARM.
        //
        // Both questions are asked under one guard. C reads the type's `rset`
        // and tests `pact` inside a single `dbScanLock`; the plan is settled
        // at construction and the PACT test is two field reads, so splitting
        // them across two acquisitions cost the record lock twice at the top
        // of every cycle and bought nothing.
        let read_texts;
        let (plan, active, input_link_texts, (cycle_plan, facts)) = {
            let plan = guard.rec.process_plan();
            let instance = guard.hold();
            if instance.is_destroyed() {
                return Err(CaError::ChannelNotFound(
                    String::from_utf8_lossy(name).into_owned(),
                ));
            }
            let active = !is_continuation
                && if rec.unframed().is_processing(instance) {
                    true
                } else {
                    // Not pact: reset lcnt (C `else { precord->lcnt = 0; }`
                    // at dbAccess.c:558) so the next async cycle starts clean.
                    instance.common.lcnt = 0;
                    false
                };
            let input_link_texts = if plan.has_multi_input_links {
                read_texts = Self::read_input_link_texts(instance);
                &read_texts
            } else {
                &InputLinkTexts::READ_NONE
            };
            (
                plan,
                active,
                input_link_texts,
                instance.cycle_plan(plan, is_continuation),
            )
        };
        if active {
            guard.release();
            visited.refused = visited.puts.any();
            self.count_refused_active_entry(rec);
            return Ok(());
        }

        let ctx = CycleCtx {
            name,
            rec,
            is_continuation,
            device_callback,
            traced,
            plan,
            facts,
            input_link_texts,
        };
        use crate::server::record::record_instance::CyclePlan;
        if !HOP {
            // Never written: a frame that is no hop frame runs its tail in
            // place.
            let unused = &mut ManuallyDrop::new(None);
            let mut arm = cycle_plan;
            loop {
                return match arm {
                    CyclePlan::General => self.process_cycle::<false, false, false>(
                        ctx,
                        &mut cycle_end,
                        &mut guard,
                        visited,
                        unused,
                    ),
                    CyclePlan::ConstSoftIn => self.process_cycle::<true, false, false>(
                        ctx,
                        &mut cycle_end,
                        &mut guard,
                        visited,
                        unused,
                    ),
                    CyclePlan::DbSoftIn => self.process_cycle::<true, true, false>(
                        ctx,
                        &mut cycle_end,
                        &mut guard,
                        visited,
                        unused,
                    ),
                    CyclePlan::OwnedSoftIn => {
                        match self.process_owned_cycle(
                            name,
                            traced,
                            &mut cycle_end,
                            &mut guard,
                            visited,
                        ) {
                            Some(result) => result,
                            // The arm replan would have given it.
                            None => {
                                arm = CyclePlan::ConstSoftIn;
                                continue;
                            }
                        }
                    }
                };
            }
        }
        let parked = visited.parked();
        let mut tail = None;
        match cycle_plan {
            CyclePlan::General => self.process_cycle_outlined::<false, false>(
                ctx,
                &mut cycle_end,
                &mut guard,
                visited,
                &mut tail,
            ),
            // A hop frame parks its FLNK: the engine arm the owned one folds.
            CyclePlan::ConstSoftIn | CyclePlan::OwnedSoftIn => self
                .process_cycle_outlined::<true, false>(
                    ctx,
                    &mut cycle_end,
                    &mut guard,
                    visited,
                    &mut tail,
                ),
            CyclePlan::DbSoftIn => self.process_cycle_outlined::<true, true>(
                ctx,
                &mut cycle_end,
                &mut guard,
                visited,
                &mut tail,
            ),
        }?;
        let result = match tail {
            Some(tail) => self.run_cycle_tail(name, tail, &mut cycle_end, &mut guard, visited),
            None => Ok(()),
        };
        if visited.parked() > parked {
            // The continuation drops a guard of its own when it resumes.
            std::mem::forget(guard);
        }
        result
    }

    /// A [`CyclePlan::OwnedSoftIn`](crate::server::record::record_instance::CyclePlan::OwnedSoftIn)
    /// cycle, or `None` with nothing run for a record that no longer answers
    /// [`Record::process_owner`](crate::server::record::Record::process_owner).
    /// SDIS is a constant on this arm, so its disable test reads DISA alone.
    #[inline(never)]
    fn process_owned_cycle(
        &self,
        name: &[u8],
        traced: bool,
        cycle_end: &mut CycleEndGuard<'_>,
        guard: &mut DataGuard<'_>,
        visited: &mut ProcStack,
    ) -> Option<CaResult<()>> {
        let (status, call) = {
            let instance = guard.hold();
            if instance.common.disa == instance.common.disv {
                self.process_disabled(name, guard, traced);
                return Some(Ok(()));
            }
            let mut snapshot = crate::server::record::ProcessSnapshot::new();
            let (status, call, posts) = instance.run_owned_process(&mut snapshot, |name| {
                if traced {
                    trace_dbprocess(format_args!("dbProcess of '{name}'"));
                }
            })?;
            cycle_end.merge_in(instance.pact_exit_without_release());
            publish_cycle(instance, &snapshot, posts);
            (status, call)
        };
        let mut cycle_status = CycleStatus::OK;
        cycle_status.record(status);
        Some(self.run_full_tail(
            name,
            call,
            &crate::server::record::record_instance::ProcessPlan::PLAIN_INPUT,
            false,
            &mut crate::server::record::ProcessActions::new(),
            &cycle_status,
            cycle_end,
            guard,
            visited,
        ))
    }

    /// [`disabled_exit!`] for the owned arm, kept out of its line.
    #[cold]
    #[inline(never)]
    fn process_disabled(&self, name: &[u8], guard: &mut DataGuard<'_>, traced: bool) {
        disabled_exit!(self, name, guard, traced);
    }

    /// [`Self::process_cycle`] in a frame of its own, for a hop frame: the
    /// outlined call and the handed-out tail cost a hop ~75 instructions, so
    /// any other frame keeps it inlined.
    #[inline(never)]
    fn process_cycle_outlined<'c, const PLAIN: bool, const DB_INP: bool>(
        &self,
        ctx: CycleCtx<'c, '_>,
        cycle_end: &mut CycleEndGuard<'_>,
        guard: &mut DataGuard<'_>,
        visited: &mut ProcStack,
        tail_out: &mut Option<CycleTail<'c>>,
    ) -> CaResult<()>
    where
        Arm<DB_INP>: ArmInp,
    {
        self.process_cycle::<PLAIN, DB_INP, true>(ctx, cycle_end, guard, visited, tail_out)
    }

    /// The cycle past the prologue, once per [`CyclePlan`](crate::server::record::record_instance::CyclePlan) arm. `PLAIN` is a
    /// compile-time fact: the arm's gates are folded away, so it is the one
    /// source of the cycle and not a second copy that could drift from it.
    ///
    /// Inlined, like the input fetches it calls, only when optimized: an
    /// unoptimized build shares no stack slot between inlined callees, so the
    /// recursive FLNK frame carried all three arms and their fetches (~120 KB
    /// a hop) and a C-sized chain overflowed a 2 MiB callback stack.
    ///
    /// `HOP`: entered through [`Self::process_cycle_outlined`], so a cycle
    /// that reaches `recGblFwdLink` hands its [`CycleTail`] out through
    /// `tail_out` and the FLNK it takes no longer holds this frame.
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn process_cycle<'c, const PLAIN: bool, const DB_INP: bool, const HOP: bool>(
        &self,
        ctx: CycleCtx<'c, '_>,
        cycle_end: &mut CycleEndGuard<'_>,
        guard: &mut DataGuard<'_>,
        visited: &mut ProcStack,
        tail_out: &mut Option<CycleTail<'c>>,
    ) -> CaResult<()>
    where
        Arm<DB_INP>: ArmInp,
    {
        let CycleCtx {
            name,
            rec,
            is_continuation,
            device_callback,
            traced,
            plan,
            facts,
            input_link_texts,
        } = ctx;
        // The arm's answers are facts of its plan, so every `plan.*` below
        // folds to a constant; see `CyclePlan::ConstSoftIn` for what its
        // stamp and its per-cycle test guarantee.
        let plan = if PLAIN {
            &crate::server::record::record_instance::ProcessPlan::PLAIN_INPUT
        } else {
            plan
        };
        let mut cycle_status = CycleStatus::OK;
        // 0. SDIS disable check — C parity dbAccess.c:562-592.
        //
        // When the SDIS link evaluates to a value equal to DISV, the
        // record is disabled and bails before record support runs. C
        // ALWAYS clears rpro/putf and triggers dbNotifyCompletion at
        // this point — regardless of whether the alarm transition
        // fires — because a disabled record must not leave behind
        // pending reprocess requests or stranded put_notify completion
        // callbacks. Pre-fix the Rust port only reset
        // nsta/nsev and updated the alarm state, leaking rpro/putf
        // into the next cycle and stalling CA WRITE_NOTIFY callers
        // (the put_notify_tx never fired so the CA dispatcher waited
        // until socket disconnect to release the operation).
        //
        // It is `dbProcess`'s test, so a cycle meets it as it starts: a
        // resumed one is C's callback calling `prset->process` itself.
        let no_sim_pact_exit;
        // C `prec->pact` on entry; a device callback can also process an idle
        // record (StreamDevice's I/O Intr output), which starts a cycle.
        let mut resumed = false;
        if !PLAIN && is_continuation {
            cycle_end.resume();
            let instance = guard.hold();
            resumed = instance.holds_pact();
            no_sim_pact_exit = instance.pact_exit_without_release();
        } else {
            // C `dbGetLink(&precord->sdis, DBR_SHORT, &precord->disa, 0, 0)`
            // (`dbAccess.c:566`) reads the SDIS link regardless of its type
            // (DB / CA / PVA / constant) via the lset — so it goes through the
            // one classifier. A CONSTANT SDIS delivers NOTHING
            // (`dbConstGetValue`), and dbCommon has no `recGblInitConstantLink`
            // for SDIS, so DISA keeps its `initial(0)`: `field(SDIS,"3")` with
            // `DISV=3` does NOT disable the record in C (softIoc-verified).
            // Handing back the constant here disabled it forever.
            //
            // Which of the two it is, is asked in the guard that compares DISA
            // with DISV: a record with no SDIS source still honours a DISA a
            // client put there, so the test below stays, but the link clone, the
            // read and the second guard that compares them after it all belong
            // to the sourced case alone. That guard reads DISV anew, as C's
            // `:569` does: the read may process a source that writes it.
            //
            // The same guard answers the cycle's PACT-exit question. C reads
            // DISA/DISV and the record's notify state under the one
            // `dbScanLock`; the port asked for them in two acquisitions with
            // nothing but read-only tests in between.
            let (sdis_link, disabled) = {
                let instance = guard.hold();
                let sourced = !PLAIN && !instance.parsed_sdis.is_constant();
                no_sim_pact_exit = instance.pact_exit_without_release();
                (
                    sourced.then(|| Arc::clone(instance.parsed_sdis.shared())),
                    instance.common.disa == instance.common.disv,
                )
            };

            // `dbProcess` returns this read's status when the record is disabled
            // (`dbAccess.c:566-572`).
            let mut sdis_status = Ok(());
            let disabled = match sdis_link {
                Some(sdis_link) => {
                    guard.release();
                    // C `dbGetLink(&prec->sdis, DBR_SHORT, &prec->disa)`, the
                    // value converted in the read.
                    let fetch = self.db_get_link_requested(
                        rec,
                        "SDIS",
                        &sdis_link,
                        crate::server::record::InputLinkRequest::As(
                            crate::server::record::LinkReadAs::Short,
                        ),
                        visited,
                        None,
                    );
                    if matches!(fetch, crate::server::recgbl::simm::LinkFetch::Failed) {
                        sdis_status = Err(DbStatus::FAILED);
                    }
                    let instance = guard.hold();
                    if let Some(val) = fetch.value() {
                        instance.common.disa = val.to_dbf_i16().unwrap_or(0);
                    }
                    instance.common.disa == instance.common.disv
                }
                None => disabled,
            };
            if disabled {
                disabled_exit!(self, name, guard, traced);
                return sdis_status.map_err(CaError::ProcessStatus);
            }
        }

        // 0.4. The dset gate — the FIRST statement of every C `process()`
        // that needs device support:
        //
        // ```c
        // if( (pdset==NULL) || (pdset->read_ai==NULL) ) {
        //     prec->pact=TRUE;
        //     recGblRecordError(S_dev_missingSup, prec, "read_ai");
        //     return(S_dev_missingSup);
        // }
        // ```
        // (`aiRecord.c:143-147`, and the same four lines in 19 more
        // `<rec>Record.c` files.) It sits here, after `dbProcess`'s PACT test
        // and the SDIS disable bail and before anything of the body, because
        // that is where C's is: `dbProcess` reaches `prset->process` only past
        // those two, and `process` refuses on its first line.
        //
        // This is not a message. The PACT it takes is never released — the
        // only release is a cycle tail this record never reaches — so the
        // record is inert from its first process attempt onward, exactly as it
        // is in C, and every later attempt is turned away by the PACT guard
        // above without a second report. Reporting without taking PACT would
        // have printed C's line over a record that then went on processing:
        // measured against `softIoc` R7.0.10 on `asyn`'s `testErrors` IOC, C
        // leaves `testErrors:AoInt32` at `PACT 1`, `STAT UDF`, `TIME
        // <undefined>` where this port left it `PACT 0`, `STAT NO_ALARM` and
        // stamped.
        //
        // With no device the gate is `dev_sup_process_refusal`, `None` for every
        // record type whose C `process()` has no dset test — `calc`, `sub`,
        // `fanout`, and `calcout`, which refuses only at init.
        if !PLAIN {
            let refusal = {
                let instance = guard.hold();
                match instance.device {
                    DeviceSlot::Here(_) => None,
                    DeviceSlot::Lent(to, _) => {
                        let asked = PassKind::asked(resumed, is_continuation, device_callback);
                        return self.refuse_lent(name, to, asked, cycle_end, guard, visited);
                    }
                    DeviceSlot::Empty
                        if !plan.dset_can_refuse || instance.common.dtyp.is_soft() =>
                    {
                        None
                    }
                    DeviceSlot::Empty => crate::server::recgbl::dev_sup_process_refusal(
                        instance.record.record_type(),
                    ),
                }
            };
            if let Some(message) = refusal {
                let exit = {
                    let instance = guard.hold();
                    cycle_end.hold_pact(instance);
                    // C returns from `process()` without reaching
                    // `recGblFwdLink`, so its `dbNotifyCompletion` never fires
                    // and a put-notify parked on such a record waits for a
                    // cycle that will never come. Releasing the wait-set is
                    // the same thing the SDIS bail above does, and for the
                    // same reason: a CA WRITE_NOTIFY caller must not be held
                    // to a socket timeout by a record that has already decided
                    // not to run.
                    instance.leave_notify()
                };
                guard.release();
                crate::server::recgbl::rec_gbl_record_error(
                    &crate::server::recgbl::DevSupStatus::MissingSup.text(),
                    &String::from_utf8_lossy(name),
                    message,
                );
                self.apply_pact_exit(name, exit);
                return Err(CaError::ProcessStatus(DbStatus::MISSING_SUP));
            }
        }

        if !PLAIN
            && plan
                .hooks
                .has(crate::server::record::CycleHooks::PROCESS_ENTRY)
        {
            guard.hold().record.process_entry();
        }

        // 0.5. An input's `readValue()`: C reads SIML and simulates at the top
        // of `process()`, before the body, so `Simulated` does the SIOL read
        // here and short-circuits to the forward-link / CP / RPRO tail, which
        // still runs — returning early without it would silently break every
        // FLNK / CP chain downstream of any record in SIMM mode. An output's
        // `writeValue()` follows `checkAlarms` and the IVOA test, so its SIML
        // read is further down, at that point.
        //
        // The cycle's simulation state, pushed to the record before the body —
        // the twin of `set_fetch_gate_failed`. Written on EVERY cycle of a record
        // that declares the input-stage shape (`false` included), so the flag
        // cannot outlive the cycle it belongs to.
        let mut sim_input_stage = false;
        // Carried to whichever `recGblFwdLink` tail this cycle ends at, so the
        // put-notify parked on an SDLY window is replayed there (C
        // `dbNotifyCompletion`) instead of being stranded.
        let (sim_outcome, sim_pact_exit) = match plan.simm {
            Some(simm)
                if simm.point == crate::server::record::record_instance::SimmPoint::ReadValue
                    && !facts.not_simulating
                    // `swaitRecord.c:394` returns ahead of the SIMM switch.
                    && !(resumed && plan.substitutes_input_stage_when_simulating) =>
            {
                self.read_value_simulation(guard, rec, &simm, visited)
            }
            _ => (SimOutcome::NotSimulated, no_sim_pact_exit),
        };
        // Every exit below this line owes C's `recGblFwdLink` tail. The guard
        // owns that debt so no path can leave without either paying it or
        // saying, at the site, that it is handing the cycle to someone else.
        cycle_end.merge_in(sim_pact_exit);
        match sim_outcome {
            SimOutcome::NotSimulated => {}
            SimOutcome::Simulated(read) => {
                cycle_end.release_pact(&mut rec.write());
                cycle_status.io(read);
                if HOP {
                    *tail_out = Some(CycleTail::Sim(cycle_status));
                    return Ok(());
                }
                return self.run_sim_tail(name, cycle_status, cycle_end, guard, visited);
            }
            SimOutcome::IllegalMode { siol } => {
                // The `default:` arm's `return -1`. `readValue` precedes the
                // body and IS the body's input, so nothing of the body is left
                // to run. SOFT_ALARM/INVALID is already pending; commit it, post
                // the monitors and fire the forward link — C `process()` runs
                // `checkAlarms`, `monitor()` and `recGblFwdLink()` regardless of
                // the -1.
                cycle_status.io(Err(DbStatus::FAILED));
                let (tsel, siol_stamp) = self.read_sim_stamp(rec, &siol, None, visited);
                {
                    let mut instance = rec.write();
                    sim_process_tail(
                        &mut instance,
                        tsel,
                        siol_stamp,
                        false,
                        rec.process_plan(),
                        rec.rdes(),
                    );
                    cycle_end.release_pact(&mut instance);
                }
                if HOP {
                    *tail_out = Some(CycleTail::Sim(cycle_status));
                    return Ok(());
                }
                return self.run_sim_tail(name, cycle_status, cycle_end, guard, visited);
            }
            SimOutcome::SimulatedInputStage => {
                sim_input_stage = true;
            }
            SimOutcome::DeferRead(delay) => {
                // C `readValue` async path: hold PACT and schedule the SIOL
                // read `SDLY` seconds out. Post nothing this cycle — C
                // `process()` returns 0 on the async-start pass (`if (!pact &&
                // prec->pact) return 0`), so no value, no alarm, no monitor, no
                // forward link. The continuation re-enters via
                // `process_record_continuation` (`is_continuation = true`) and
                // runs the synchronous branch + tail. The PACT hold is gated on
                // the scheduled re-entry that releases it, the same
                // construction-time invariant as the `ReprocessAfter` ODLY
                // defers.
                {
                    let mut instance = rec.write();
                    instance.simpvt = true;
                    cycle_end.hold_pact(&instance);
                }
                self.schedule_delayed_reprocess(name, rec, delay);
                // This arm is reachable only with PACT clear on entry, so nothing
                // can be queued; run the check through the single owner anyway so
                // no path drops a token blind.
                self.apply_pact_exit(name, cycle_end.take());
                return Ok(());
            }
        }
        if plan.substitutes_input_stage_when_simulating {
            guard.hold().record.set_simulation_active(sim_input_stage);
        }

        // 1. The input stage: every link read this cycle performs before it
        //    takes the record's lock to apply what arrived. A record with
        //    nothing to read gets the stage's empty result without the stage
        //    running — see `fetch_input_stage`.
        let mut soft_db = <Arm<DB_INP> as ArmInp>::Slot::default();
        let mut stage = if DB_INP
            && let Some(read) = {
                // The stage's own first act (`fetch_input_stage`); idempotent,
                // so the general fall-through below may repeat it.
                let instance = guard.hold();
                instance.push_process_context();
                // A plain plan's hooks are `PLAIN_INPUT`'s: no INP_NELEMENTS.
                self.soft_db_inp_read::<f64>(rec, instance, (), false)
            } {
            soft_db.set(read);
            InputStage::none(true, 0)
        } else if PLAIN && !DB_INP {
            Self::plain_input_stage(guard)
        } else {
            let resumed_plan;
            let (plan, texts) = if resumed && !plan.hooks.has(CycleHooks::DEVICE_INPUTS) {
                resumed_plan = plan.resumed();
                (&resumed_plan, &InputLinkTexts::READ_NONE)
            } else {
                (plan, input_link_texts)
            };
            self.fetch_input_stage(name, guard, plan, texts, visited)
        };

        // The constant arm's stage is `plain_input_stage`: nothing read, soft,
        // no links resolved. Said once so the reads below fold.
        let stage_known = PLAIN && !DB_INP;
        let stage_is_soft = stage_known || stage.is_soft;

        // 2. Lock record, apply INP/DOL, process, evaluate alarms, build snapshot
        // The epilogue's results, each stored once by the arm that ends it
        // rather than gathered into a tuple and moved out of the block.
        let tail_call;
        let mut tail_actions;
        let tail_defers_output;
        let tail_restamps;
        'epilogue: {
            // One data guard for Segments A–E; each boundary below releases it
            // only across work that may lock another record.
            // Segment A (guarded): apply DOL/INP/multi-input values, run the
            // device read, and collect pre-process ReadDbLink actions. The data
            // guard is released at the segment boundary below so the following
            // link-I/O awaits hold no `!Send` parking_lot guard (the record stays
            // claimed by the `processing` gate meanwhile — the signed-off
            // momentary release, uniform with the async paths that already
            // release the data lock across link I/O here).
            let mut pre_actions;
            let mut deferred_device_actions: Option<Vec<_>>;
            let (is_soft, device_did_compute, read_produced_no_value, device_read_computed) = {
                let mut instance = guard.hold();
                // One discriminant for "this cycle sourced no value", set by
                // either source: a failed soft-INP read, and a device support
                // returning C's negative `read_ai()` status (-1, -2). Both miss
                // C's `if (status == 0)` gate identically, so the UDF re-derive
                // below tests one condition rather than a per-source exception.
                let mut read_produced_no_value = false;
                // C `return 2` specifically: the dset wrote VAL. Kept apart
                // from `device_did_compute`, which the soft-INP branch also
                // sets — there the framework IS the dset (it is the port of
                // `devBiSoft.c::readLocked`) and owns the UDF clear, so the
                // record's dset-owns-UDF rule must not fire for it.
                let mut device_read_computed = false;

                // Apply the closed-loop DOL read (OMSL=CLOSED_LOOP), keeping C's
                // three outcomes apart.
                //
                // `Failed` is C's non-zero `dbGetLink` status: the LINK/INVALID
                // alarm already rode in with the read, and the record's own
                // failure arm — `AoRecord::closed_loop_dol_read_failed` reverting
                // VAL to PVAL, every convert-bearing OMSL record suppressing this
                // cycle's convert — runs here.
                //
                // `NoData` is status 0 with the buffer untouched. A CONSTANT DOL
                // never reaches here at all (`dol_info` excludes it), so this is
                // the reader's own `default:` arm (no declared request for this
                // source class): nothing is attempted and nothing changes.
                // The DB-link arm's stamp excludes the Raw dset, so its
                // `DBR_DOUBLE` reading reaches the record bare.
                let inp = match soft_db.take() {
                    Some(v) => Some(InpRead::Typed(SoftReading::Double(v))),
                    None if stage_known => None,
                    None => stage.take_inp(),
                };
                let links = if stage_known { None } else { stage.links_mut() };
                let dol_fetch = links.as_ref().and_then(|l| l.dol_fetch.as_ref());
                if let Some(crate::server::recgbl::simm::LinkFetch::Failed) = dol_fetch {
                    instance.record.closed_loop_dol_read_failed();
                    cycle_status.dol(Err(DbStatus::FAILED));
                }
                let mut links = links;
                if let Some(crate::server::recgbl::simm::LinkFetch::Value(dol_val)) =
                    links.as_mut().and_then(|l| l.dol_fetch.take())
                {
                    let oif = links.as_ref().map_or(0, |l| l.dol_oif);
                    if oif == 1 {
                        // Incremental: C `fetch_value` (aoRecord.c:447-455) sets
                        // `prec->val = prec->pval` first ("don't allow dbputs to
                        // val field"), then `*pvalue += prec->val`, so the
                        // increment is relative to PVAL — the last actual output —
                        // not the current VAL a client may have just caput. OIF is
                        // an ao-only field, so this branch always carries a PVAL.
                        if let (Some(pval), Some(dol_f)) = (
                            instance.record.get_field("PVAL").and_then(|v| v.to_f64()),
                            dol_val.to_f64(),
                        ) {
                            let _ = instance.record.set_val(EpicsValue::Double(pval + dol_f));
                        }
                    } else {
                        // Full: VAL = DOL value
                        let _ = instance.record.set_val(dol_val);
                    }
                    // The closed-loop DOL read DEFINES the record — C sets UDF from
                    // the value it just fetched, in the DOL branch itself:
                    // `prec->udf = isnan(value)` (aoRecord.c:147, dfanoutRecord.c:121)
                    // / `prec->udf = FALSE` (boRecord.c:162). For ao/bo this repeats
                    // what the per-cycle clear below does; for dfanout — whose
                    // `process()` touches UDF nowhere else — it is the ONLY definer,
                    // which is why dfanout can opt out of the per-cycle clear.
                    instance.common.udf = instance.record.value_is_undefined() as u8;
                }

                // Apply INP value. "Soft Channel" sets VAL directly
                // (C `read_xxx` return 2, skip RVAL→VAL conversion).
                // "Raw Soft Channel" is a DIFFERENT DSET (`devXxxSoftRaw.c`): its
                // `read_xxx` puts the value in RVAL, applies the dset's MASK and
                // returns 0, so the record's own RVAL→VAL convert runs. Whether
                // that dset exists is the record type's answer, given by
                // `Record::raw_soft_input` returning `Some` — the dset table, not a
                // separate boolean that could disagree with it.
                //
                // A typed reading reaches the soft dset bare: neither the
                // DB-link arm nor `soft_db_inp_stage` takes one for the Raw dset,
                // which owns `raw_soft_input(EpicsValue)`.
                let had_inp_value = inp.is_some();
                let mut soft_inp_applied = false;
                let inp_value = match inp {
                    Some(InpRead::Typed(reading)) => {
                        let inst = &mut *instance;
                        let _ = reading.apply(&mut *inst.record, &mut inst.dpvt);
                        soft_inp_applied = true;
                        None
                    }
                    Some(InpRead::Value(value)) => Some(value),
                    None => None,
                };
                if let Some(inp_val) = inp_value {
                    let raw = if instance.common.dtyp.soft()
                        == Some(crate::server::device_support::SoftDtyp::Raw)
                    {
                        instance
                            .record
                            .raw_soft_input(RawSoftEntry::Read, inp_val.clone())
                    } else {
                        None
                    };
                    match raw {
                        // SoftRaw: value landed in RVAL; the record's RVAL->VAL
                        // convert runs in `process()`, so VAL was NOT set here.
                        Some(res) => {
                            let _ = res;
                        }
                        None => {
                            // The soft dset's `read_xxx` body. Only a
                            // soft-channel record has one: a `lnkCalc` INP is
                            // delivered above whatever the DTYP is
                            // (`read_link_value_soft`), and a device record's
                            // own dset has already run its filter.
                            let _ = if stage_is_soft {
                                {
                                    let inst = &mut *instance;
                                    let inp_val = inst.dpvt.callback_read(inp_val);
                                    inst.record.soft_input_read(Some(inp_val), &mut inst.dpvt)
                                }
                            } else {
                                instance.record.set_val(inp_val)
                            };
                            soft_inp_applied = true;
                        }
                    }
                }
                if !had_inp_value
                    && stage_is_soft
                    && instance.common.dtyp.link_refused()
                    && rec.rdes().refused_async_read_keeps_udf(&*instance.record)
                {
                    // `read_xxx` returned 2 with no `udf = FALSE`: no value was
                    // sourced, so the status-gated UDF assignment is skipped.
                    read_produced_no_value = true;
                }
                if !had_inp_value && stage_is_soft && instance.parsed_inp.is_constant() {
                    // C `dbLinkIsConstant(&prec->inp)` at process. The load-once
                    // rule (a constant delivers nothing here — it was loaded at
                    // init) is the default and stays the default; the ONE soft
                    // device support that re-reads its constant INP every process
                    // is `devSASoft.c::read_sa` (subArray), which also re-subsets
                    // on an EMPTY INP. `Record::read_constant_inp` is that
                    // device-support-layer exception: every other record's default
                    // returns false and nothing happens, exactly as before.
                    if instance.read_constant_inp() {
                        soft_inp_applied = true;
                    }
                } else if !had_inp_value
                    && stage_is_soft
                    && !links.as_deref().is_some_and(|l| l.inp_refused)
                    && instance.dset_reads_inp()
                    && matches!(
                        *instance.parsed_inp,
                        crate::server::record::ParsedLink::Db(_)
                            | crate::server::record::ParsedLink::Ca(_)
                            | crate::server::record::ParsedLink::Pva(_)
                            | crate::server::record::ParsedLink::PvaJson(_)
                    )
                {
                    // A soft-channel `read_xxx` is a plain `dbGetLink` on INP
                    // (`devAiSoft.c::read_ai` -> `dbGetLink(&prec->inp, ...)`), so a
                    // failed read runs `setLinkAlarm` (dbLink.c:320) —
                    // `recGblSetSevrMsg(LINK_ALARM, INVALID_ALARM, "field INP")`.
                    // Route it through the `setLinkAlarm` owner so it carries C's
                    // message: raising the severity without the AMSG text left the
                    // operator with an INVALID/LINK record and a blank `.AMSG`.
                    // ParsedLink::None and Constant don't reach this branch — the
                    // former is "no link configured", the latter has its own
                    // None-as-no-value semantics.
                    // The Async twins' first pass read nothing: it started the
                    // notify and set PACT, and C `process()` returns there
                    // (`if (!pact && prec->pact) return 0`, aiRecord.c:149).
                    if !is_continuation && instance.inp_is_pn_link() {
                        self.apply_pact_exit(name, cycle_end.take());
                        return Ok(());
                    }
                    // The Async twins read through `dbChannelGetField`, not
                    // `dbGetLink`: their failure is `recGblSetSevr(READ_ALARM)`
                    // with no message (`devBiSoftCallback.c:179`).
                    if instance.common.dtyp.soft()
                        == Some(crate::server::device_support::SoftDtyp::Async)
                    {
                        crate::server::recgbl::rec_gbl_set_sevr(
                            &mut instance.common,
                            crate::server::recgbl::alarm_status::READ_ALARM,
                            crate::server::record::AlarmSeverity::Invalid,
                        );
                    } else {
                        let inst = &mut *instance;
                        self.get_link_failed(&mut inst.common, &inst.parsed_inp, "INP");
                    }
                    // C's failure arm — `devAiSoft.c:92` drops the dset's
                    // "a read has completed" state so the next good reading is
                    // taken unsmoothed.
                    let inst = &mut *instance;
                    let _ = inst.record.soft_input_read(None, &mut inst.dpvt);
                    // A Raw dset that returns the `dbGetLink` status skips the
                    // record's `if (status == 0) convert()` (`aiRecord.c:158`).
                    if instance.common.dtyp.soft()
                        == Some(crate::server::device_support::SoftDtyp::Raw)
                        && rec
                            .rdes()
                            .raw_soft_read_failure_skips_convert(&*instance.record)
                    {
                        instance.record.set_device_did_compute(true);
                    }
                    // …and tell the record, so "no value was sourced" stops
                    // being indistinguishable from "no link is configured".
                    // C `devSASoft.c::read_sa` (118-120) skips `subset()` on a
                    // non-zero status and `subArrayRecord.c:148` turns that
                    // status into UDF; without the report the record could only
                    // see its own stale buffer and called itself defined.
                    instance.record.soft_input_read_failed();
                    read_produced_no_value = true;
                    cycle_status.soft_failed(
                        DbStatus::FAILED,
                        !self.link_has_dbf_type(&instance.parsed_inp),
                    );
                }

                // Apply multi-input values (INPA..INPL -> A..L).
                //
                // Uses `put_field_internal`, not `put_field`: this is the
                // framework writing a resolved input-link value into a
                // record field, exactly like the `ReadDbLink` apply
                // (`execute_read_db_links` / `execute_process_actions`),
                // which already routes through `put_field_internal`. Some
                // records map an input link to a normally read-only field
                // — e.g. the epid record's `INP -> CVAL` — and `put_field`
                // rejects those with `ReadOnlyField`, silently dropping the
                // value. `put_field_internal` defaults to `put_field`, so
                // records with writable targets (calc/sub `A..L`) are
                // unaffected.
                // An ARRAY-valued link value is offered to the target field whole:
                // C's `fetch_values` hands `dbGetLink` a pointer to the target FIELD,
                // so the field decides how much of the source it takes. An array
                // field takes `nRequest` = its own element count with the tail
                // zero-filled (aCalcoutRecord.c:1097-1102 for INAA..INLL -> AA..LL);
                // a scalar field is a one-element destination, so it takes element 0
                // (`dbGetLink(..., DBR_DOUBLE, pvalue, 0, 0)`, calcRecord.c:434).
                // The numeric view answers None for every array variant, so routing
                // every value through it dropped array-valued links outright —
                // AA..LL never populated and the record calculated on an empty
                // array. The view is `get_convert_f64`, C's DBR_DOUBLE get row,
                // not `to_f64`: the two disagree on an empty DBF_STRING source.
                let string_input_values = links
                    .as_deref_mut()
                    .and_then(|l| l.rare.as_mut())
                    .map(|r| std::mem::take(&mut r.string_input_values));
                if let Some(seln) = links.as_deref().and_then(|l| l.sel_seln) {
                    let _ = instance.record.put_field("SELN", EpicsValue::UShort(seln));
                }

                // Apply the string-input values (scalcout INAA..INLL -> AA..LL),
                // fetched in step 1.6 above. `put_field_internal` is the coercion
                // owner: it converts to the target field's declared `DbFieldType`,
                // which is `String` for every one of these.
                if let Some(string_input_values) = string_input_values {
                    for (val_field, value) in string_input_values {
                        let _ = instance.record.put_field_internal(&val_field, value);
                    }
                }

                // Device support read (input records only, not output records).
                // Shadows the outer `is_soft` on purpose: that one asks "does
                // the framework own this record" (all three soft flavours),
                // this one asks "does the input dset return 2, do-not-convert"
                // — which is Plain and Async but NOT Raw. See
                // `device_support::SoftDtyp`.
                let is_soft = instance.common.dtyp.skips_input_convert();
                let is_output = plan.can_device_write;
                // The actions a device read handed back, if it handed any: a
                // soft record has no device to read and owes no empty list.
                let mut device_actions: Option<Vec<crate::server::record::ProcessAction>> = None;
                // C `devAiSoft.c:65` `read_ai` (and the other soft-channel
                // input `read_xxx`) ALWAYS returns 2 ("don't convert") for a
                // Soft-Channel input record — whether the value arrived via
                // an INP link or the INP link is constant/unset
                // (`dbLinkIsConstant` → `return 2`). Only `aiRecord.c:158`'s
                // `if (status==0) convert(prec)` runs RVAL→VAL conversion, so
                // for a plain Soft-Channel input record `convert()` must be
                // skipped unconditionally. Without this, a soft ai with no
                // INP would run `convert()` and clobber a preset VAL — e.g.
                // a preset NaN would be rewritten to 0.0, then the framework
                // UDF check (`value_is_undefined()`) would see a defined 0.0
                // and wrongly clear UDF. `SoftDtyp::Raw` is excluded above —
                // `devAiSoftRaw` returns 0 and deliberately wants the RVAL→VAL
                // convert.
                //
                // Gated on `soft_channel_skips_convert()` so this only
                // suppresses an `RVAL → VAL` convert step. Records such as
                // `epid` also override `set_device_did_compute` but treat it
                // as "skip the whole built-in compute" (the PID loop); they
                // return `false` here so a Soft-Channel `epid` still runs
                // `do_pid()` in `process()`.
                let soft_input_skips_convert = crate::server::record::input_dset_skips_convert!(
                    is_soft,
                    is_output,
                    plan.soft_channel_skips_convert
                );
                let mut device_did_compute =
                    (soft_inp_applied && is_soft) || soft_input_skips_convert;
                // Input records read every cycle (`!is_output`). An OUTPUT record
                // reads here only on a driver-callback cycle of a device without
                // the readback contract (devMotorAsyn); one with it reads in the
                // OUT stage instead, after the alarm check, as C's readback branch
                // runs inside `write_ao` (devAsynInt32.c:970-994). A
                // put/FLNK/scan cycle (`device_callback == false`) leaves the
                // output untouched here and writes below.
                let callback_readback = device_callback
                    && instance
                        .device
                        .here()
                        .is_some_and(|d| d.output_callback_readback());
                if !is_soft && (!is_output || (device_callback && !callback_readback)) {
                    if let Some(mut dev) = instance.device.lend(LentTo::Call) {
                        // Push framework-owned common state (PHAS/TSE/TSEL/
                        // UDF) so device support's read() can see it — C
                        // device support reads `dbCommon` directly
                        // (`devTimeOfDay.c:122` uses `psi->phas`).
                        dev.set_process_context(&instance.common.process_context());
                        // C devAsyn's `if (!pr->pact) queueRequest` on a canBlock
                        // port (devAsynInt32.c:836-839): a pass may queue the read
                        // and end here, and the pass its completion re-enters is
                        // asked again — C mca queues its data read from there.
                        let mut begun = if facts.device_held {
                            // The borrow is let go around the call, as for a
                            // `Reentered` pass below; the set stays held.
                            let device_done = instance.device_done.clone();
                            let done = if is_continuation {
                                DeviceDoneSource::continuing(&device_done)
                            } else {
                                DeviceDoneSource::new(&device_done)
                            };
                            guard.release();
                            let held = HeldInstance::new(self, guard.rec, visited);
                            let begun = dev.read_begin_held(&held, &done);
                            instance = guard.hold();
                            begun
                        } else {
                            let done = if is_continuation {
                                DeviceDoneSource::continuing(&instance.device_done)
                            } else {
                                DeviceDoneSource::new(&instance.device_done)
                            };
                            dev.read_begin_common(
                                &mut *instance.record,
                                &mut instance.common,
                                &done,
                            )
                        };
                        // C mca's next `send_msg` after one whose callback ran
                        // inline: each runs its own nested pass, siblings in
                        // this one (mcaRecord.c:630, then the status read).
                        // Its `readValue` reads SIML and SIOL between two dset
                        // calls (`:1106`, `:1118`).
                        loop {
                            let sim_read = match begun {
                                Ok(crate::server::device_support::ReadStart::Reentered) => {
                                    instance.enter_pact();
                                    instance.device.give_back(dev);
                                    guard.release();
                                    if rec.callbacks_owed() {
                                        guard.run_owed_callbacks();
                                    }
                                    self.run_reentered_pass(name, guard.rec, visited);
                                    None
                                }
                                Ok(crate::server::device_support::ReadStart::ReadValue) => {
                                    instance.device.give_back(dev);
                                    guard.release();
                                    if rec.callbacks_owed() {
                                        guard.run_owed_callbacks();
                                    }
                                    Some(self.read_value_links(guard.rec, visited))
                                }
                                _ => break,
                            };
                            instance = guard.hold();
                            dev = instance
                                .device
                                .lend(LentTo::Call)
                                .expect("the nested pass puts the device back");
                            let pact = instance.holds_pact();
                            begun = if facts.device_held {
                                let device_done = instance.device_done.clone();
                                let done =
                                    DeviceDoneSource::asked_again(&device_done, pact, sim_read);
                                guard.release();
                                let held = HeldInstance::new(self, guard.rec, visited);
                                let begun = dev.read_begin_held(&held, &done);
                                instance = guard.hold();
                                begun
                            } else {
                                let done = DeviceDoneSource::asked_again(
                                    &instance.device_done,
                                    pact,
                                    sim_read,
                                );
                                dev.read_begin_common(
                                    &mut *instance.record,
                                    &mut instance.common,
                                    &done,
                                )
                            };
                        }
                        if let Ok(crate::server::device_support::ReadStart::Pending) = begun {
                            cycle_end.hold_pact(instance);
                            instance.device.give_back(dev);
                            if rec.callbacks_owed() {
                                guard.run_owed_callbacks();
                                instance = guard.hold();
                            }
                            // A queued read still stamps when the pass asked:
                            // `mcaRecord.c:762-764` ahead of the `return(0)`
                            // at `:778`.
                            if Self::stamp_requested(instance) {
                                guard.release();
                                self.rec_gbl_get_time_stamp_in(guard.rec, visited);
                                guard.rec.write().hand_cycle_stamp();
                            }
                            self.apply_pact_exit(name, cycle_end.take());
                            return Ok(());
                        }
                        let refused = begun.is_err();
                        // A read that errs or was refused sourced no value, as
                        // C's `-1` from `read_ai` misses `if (status==0)
                        // convert` (aiRecord.c:158). C prints nothing for it
                        // (`aiRecord.c:482`, `dbAccess.c:612`).
                        let read_outcome = begun
                            .and_then(|_| {
                                if facts.device_reads_own {
                                    let (record, own) = instance.split_own();
                                    dev.read_own(record, own)
                                } else {
                                    dev.read_common(&mut *instance.record, &mut instance.common)
                                }
                            })
                            .unwrap_or_else(|_| {
                                crate::server::device_support::DeviceReadOutcome::failed()
                            });
                        let status = read_outcome.status;
                        device_did_compute = status.skips_conversion();
                        if status.read_failed() {
                            read_produced_no_value = true;
                            cycle_status.io(Err(DbStatus::FAILED));
                        }
                        device_read_computed = matches!(
                            status,
                            crate::server::device_support::DeviceReadStatus::Computed
                        );
                        // A C dset writes `prec->udf` itself, before
                        // its `return` — `devBiSoft.c::readLocked` and
                        // `devBiDbState.c:67` clear it, `devAsynInt32.c
                        // :902` sets it. Ours cannot reach `dbCommon`
                        // through the `&mut dyn Record` it holds, so the
                        // framework — the single owner of the UDF
                        // transition — applies what the outcome states,
                        // HERE, before the record's own rule below: C's
                        // order is dset first, `process()` second, and
                        // for the record types that re-derive
                        // unconditionally the second write is what wins.
                        use crate::server::device_support::DeviceUdf;
                        match read_outcome.udf() {
                            DeviceUdf::Untouched => {}
                            DeviceUdf::Defined => instance.common.udf = 0,
                            DeviceUdf::Undefined => instance.common.udf = 1,
                        }
                        if !read_outcome.actions.is_empty() {
                            device_actions = Some(read_outcome.actions);
                        }
                        instance.device.give_back(dev);
                        if rec.callbacks_owed() {
                            guard.run_owed_callbacks();
                            instance = guard.hold();
                        }
                        // An input's device raises its alarm in `readValue`,
                        // ahead of the record body.
                        if refused {
                            apply_refused_read_alarm(instance);
                        } else if !plan.output_stage {
                            apply_device_alarm(instance, is_soft);
                        }
                    }
                }

                // Pre-process actions: execute ReadDbLink from device support and
                // record's pre_process_actions() BEFORE process() so the values
                // are immediately available. Matches C dbGetLink() semantics.
                pre_actions = if plan.acts_before_process {
                    instance.record.pre_process_actions()
                } else {
                    crate::server::record::ProcessActions::new()
                };
                // Also collect ReadDbLink from device actions; the rest wait
                // for the record body and join its own actions after it.
                deferred_device_actions = None;
                if let Some(device_actions) = device_actions {
                    for action in device_actions {
                        if matches!(
                            action,
                            crate::server::record::ProcessAction::ReadDbLink { .. }
                        ) {
                            pre_actions.push(action);
                        } else {
                            deferred_device_actions
                                .get_or_insert_with(Vec::new)
                                .push(action);
                        }
                    }
                }
                (
                    is_soft,
                    device_did_compute,
                    read_produced_no_value,
                    device_read_computed,
                )
            };

            // await 1 (guard-free): pre-process ReadDbLink resolution. `name` is
            // the record's resolved canonical name (== `instance.name`).
            if !pre_actions.is_empty() {
                guard.release();
                let pre_resolved = self.execute_read_db_links(name, rec, &pre_actions, visited);
                stage
                    .links_or_none()
                    .resolved_link_fields
                    .extend(pre_resolved);
            }

            // Segment B (guarded): apply resolved inputs, run the subroutine and
            // `process()`, and classify the outcome. The guard is released before
            // the branch-specific async work below (parking_lot guards are
            // `!Send`); each branch re-acquires the data lock as it needs it. The
            // Segment-A mutations were committed under that guard and are visible
            // through this fresh acquisition (same `Arc`).
            let (
                process_result,
                process_actions,
                result_is_defer_output,
                result_is_alarm_only,
                goto_continue,
            ) = {
                let instance = guard.hold();

                // Tell the record which input link fields actually resolved
                // a value this cycle — the union of the multi-input fetch and
                // the pre-process ReadDbLink reads; the framework analogue of
                // C device support inspecting `RTN_SUCCESS(dbGetLink(...))`
                // (`epidRecord.c:191-193`, `motorRecord.cc:3687-3698`).
                let links = if stage_known { None } else { stage.links() };
                instance.set_resolved_input_links(crate::server::record::ResolvedInputLinks::new(
                    input_link_texts.own(),
                    if stage_known { 0 } else { stage.resolved },
                    links.map_or(&[][..], |l| l.resolved_link_fields.as_slice()),
                ));

                // The cycle's single `fetch_values()` outcome reached
                // `set_fetch_gate_failed` (and sub/aSub's
                // `suppress_subroutine_run`) inside the input stage, under the
                // guard its loop held.

                // Note: C EPICS LCNT prevents reentrant processing of the same
                // record within a single processing chain. In Rust, this is handled
                // by the `visited` HashSet (cycle detection) and the `processing`
                // AtomicBool guard. LCNT is not needed as a separate mechanism
                // because async processing with visited sets already prevents
                // the runaway loops that LCNT guards against in C.

                // Tell the record whether device support already computed.
                // Records that override set_device_did_compute() use this to
                // skip their built-in computation (e.g., ai skips RVAL->VAL).
                // Note: field_io.rs may have already called set_device_did_compute(true)
                // for CA puts to VAL. We only set true here, never reset to false.
                // [`Record::has_goto_continue`]. A VAL put and a landed
                // closed-loop DOL read have both cleared UDF by now.
                let goto_continue = plan.has_goto_continue
                    && (instance.common.udf != 0 || links.is_some_and(|l| l.dol_read_failed));
                if device_did_compute || goto_continue {
                    instance.record.set_device_did_compute(true);
                }

                // C `dbAccess.c:608-609`.
                if traced {
                    // `as_str`: the record's address, which `process_and_drain`'s
                    // hooked path takes, is then not computed for this branch
                    // ahead of the test.
                    trace_dbprocess(format_args!("dbProcess of '{}'", instance.name));
                }

                // MS-class alarm propagation from input links. Mirrors C
                // `recGblInheritSevrMsg` (recGbl.c:263-281):
                //
                // * NMS  — do nothing.
                // * MS   — DEST gets `LINK_ALARM` (NOT the source stat),
                //          max-raised sevr, NO amsg propagation.
                // * MSI  — same as MS, but only when source.sevr == INVALID.
                // * MSS  — DEST gets source stat, max-raised sevr, source amsg
                //          (PR d0cf47c is the only branch that propagates msg).
                //
                // Folded BEFORE the record body, not after: C raises the link
                // severity inside `dbGetLink` (recGbl.c `recGblInheritSevr` is
                // called from the link's `getValue`), i.e. during the record's
                // input-fetch phase, so the body already sees it in `prec->nsev`.
                // `transformRecord.c:554` branches on exactly that
                // (`nsev >= INVALID_ALARM && ivla == DO_NOTHING`), and
                // `ProcessContext::nsev` below is that same `common.nsev` — one
                // owner, no second severity accumulator for records to consult.
                // Folding it here also gives C's tie-break: with equal severities
                // the link's LINK_ALARM lands first and `rec_gbl_set_sevr`'s
                // strict-greater test keeps it, exactly as in C where `dbGetLink`
                // precedes the record's own `recGblSetSevr` calls.
                for (ms, alarm) in links.map_or(&[][..], |l| l.link_alarms.as_slice()) {
                    super::links::inherit_sevr_msg(&mut instance.common, *ms, alarm);
                }

                // Tell the record whether this is its own scheduled re-entry
                // (the `ReprocessAfter` timer, a put-notify completion) or a
                // fresh cycle. Only this path can be a continuation; the
                // simulated-read path always runs a fresh `process()`, which is
                // the hook's default.
                instance.set_process_continuation(is_continuation);

                // Apply the aSub LFLG=READ resolution computed above (outside the
                // lock). The single apply owner.
                if let Some(ds) = links
                    .and_then(|l| l.rare.as_ref())
                    .and_then(|r| r.asub_dynamic.as_ref())
                {
                    apply_asub_dynamic_sub(instance, ds);
                }

                // C `subRecord.c:144`+`:147` / `aSubRecord.c:216-218`:
                //     status = fetch_values(prec);
                //     if (status == 0) status = do_sub(prec);
                // A failed input link means the subroutine does not run this cycle
                // — VAL (and aSub's VALA..VALU) freeze, and none of `do_sub`'s
                // alarms (BAD_SUB / SOFT at BRSV) or its `udf = isnan(val)` update
                // happen. Same one-shot flag the aSub bad-SNAM skip arms, consumed
                // Invoke the registered subroutine (sub/aSub SNAM) before the
                // record body. The
                // framework owns the SubroutineFn registry (the record's own
                // process() is a no-op for sub/aSub), so without this the main
                // engine path — SCAN, event, CA-put-to-PP, FLNK — never ran the
                // subroutine and VAL/VALA..VALU/OUTA..OUTU never updated.
                let mut subroutine_pends = false;
                if plan.runs_subroutine {
                    let pending = (!resumed).then_some(&mut subroutine_pends);
                    cycle_status.record(instance.run_registered_subroutine(pending)?);
                }

                // Process, after pushing framework-owned common state
                // (UDF/UDFS/NSEV/PHAS/TSE/TSEL) so the record's process() can
                // see it — C records read `dbCommon` directly
                // (`epidRecord.c:195` checks `pepid->udf`, `timestampRecord.c:90`
                // checks `tse`, `transformRecord.c:554` checks `ptran->nsev`).
                let mut outcome = instance.process_and_drain()?;
                cycle_status.record(outcome.status);
                // Merge deferred device actions into process outcome actions
                if let Some(deferred) = deferred_device_actions {
                    outcome.actions.extend(deferred);
                }
                let process_result = if subroutine_pends {
                    // C `if (!pact && prec->pact) return 0;` (subRecord.c:150)
                    crate::server::record::RecordProcessResult::AsyncPending
                } else {
                    outcome.result
                };
                let process_actions = crate::server::record::ProcessActions::from(outcome.actions);
                // Captured before the `AsyncPendingNotify` `if let` below moves
                // `process_result`; consulted after the monitor epilogue to defer
                // the OUT/OEVT/FLNK tail (swait ODLY — see `CompleteDeferOutput`).
                let result_is_defer_output = matches!(
                    process_result,
                    crate::server::record::RecordProcessResult::CompleteDeferOutput
                );
                // Alarm-epilogue-only cycle (C `transformRecord.c:554-560`): the
                // alarm/timestamp commit below runs, the value side does not. See
                // `RecordProcessResult::CompleteAlarmOnly` and the `'epilogue`
                // break after `apply_timestamp`.
                let result_is_alarm_only = matches!(
                    process_result,
                    crate::server::record::RecordProcessResult::CompleteAlarmOnly
                );

                (
                    process_result,
                    process_actions,
                    result_is_defer_output,
                    result_is_alarm_only,
                    goto_continue,
                )
            };

            // The outcomes that skip the whole epilogue (alarm, timestamp,
            // snapshot, OUT, FLNK) and still run the cycle's process actions:
            // C's `process()` returning before `recGblGetTimeStamp`, either
            // with PACT set for an async wait (`aiRecord.c:153`) or with PACT
            // cleared (`compressRecord.c:365`).
            let async_pending = matches!(
                process_result,
                crate::server::record::RecordProcessResult::AsyncPending
            );
            if async_pending
                || matches!(
                    process_result,
                    crate::server::record::RecordProcessResult::CompleteNoEmit { .. }
                )
            {
                // This path calls `record.process()` directly, so an async wait
                // sets PACT here for the entry guard to refuse the next
                // `dbProcess`.
                if async_pending {
                    cycle_end.hold_pact(guard.hold());
                } else if let crate::server::record::RecordProcessResult::CompleteNoEmit {
                    raise: Some((stat, sevr)),
                } = process_result
                {
                    crate::server::recgbl::rec_gbl_set_sevr(&mut guard.hold().common, stat, sevr);
                }
                // A pass that returns early still stamps when its `process()`
                // asked: `mcaRecord.c:762` stamps ahead of the `return(0)` that
                // waits for the data callback.
                let stamps = rec.process_plan().hooks.has(CycleHooks::STAMP_REQUEST)
                    && Self::stamp_requested(guard.hold());
                guard.release();
                if stamps {
                    self.rec_gbl_get_time_stamp_in(rec, visited);
                    rec.write().hand_cycle_stamp();
                }
                // The `db_post_events` a C `process()` made before such a
                // return (`sscanRecord.c:932-1257`); no FLNK, so not
                // `drain_cycle_marks`.
                if rec.process_plan().hooks.has(CycleHooks::HAND_POSTED) {
                    super::field_io::emit_cycle_posts(&mut rec.write());
                }

                // `ReprocessAfter` for a delayed re-entry, and the record's own
                // `dbPutLink`s made inside `process()`.
                let process_now = match self.run_process_actions(
                    name,
                    rec,
                    process_actions,
                    visited,
                    &mut Ok(()),
                ) {
                    ControlFlow::Continue(now) => now,
                    ControlFlow::Break(e) => {
                        cycle_status.record(Err(e.status));
                        self.return_from_process(name, rec, cycle_end);
                        return cycle_status.frame_result(guard);
                    }
                };
                // A record left idle replays a queued notify straight away; one
                // that went async leaves the queue head where it is, the
                // deferral closed under its own restart.
                self.apply_pact_exit(name, cycle_end.take());
                // `if (!pact && prec->pact) return 0` (aiRecord.c:153).
                if async_pending {
                    if process_now {
                        self.run_reentered_pass(name, rec, visited);
                    }
                    return Ok(());
                }
                debug_assert!(!process_now, "ProcessNow of a pass that is over");
                return cycle_status.frame_result(guard);
            }
            if let crate::server::record::RecordProcessResult::AsyncPendingNotify(fields) =
                process_result
            {
                // The ODLY pass of calcout, scalcout and acalcout: C returns
                // before `writeValue` (calcoutRecord.c:277-282), so no device
                // write here; the continuation writes. The record's link
                // writes still fire before the notify (C `dbPutLink`
                // precedes `monitor()`); the forward link waits for the
                // continuation. The data guard is released before the
                // link-write / notify awaits below (parking_lot guards are
                // `!Send`).
                guard.release();
                let tsel = if rec.process_plan().stamp_point.is_late() {
                    super::TselStamp::Withheld
                } else {
                    self.cycle_tsel(rec, visited)
                };
                let holds_pact_until_continuation = process_actions
                    .iter()
                    .any(|a| matches!(a, crate::server::record::ProcessAction::ReprocessAfter(_)));
                let snapshot = {
                    let mut instance = rec.write();
                    let inst = &mut *instance;
                    if tsel.stamp(&inst.name, &mut inst.common, || false) {
                        inst.hand_cycle_stamp();
                    }
                    if rec.process_plan().hooks.has(CycleHooks::HAND_POSTED) {
                        super::field_io::emit_cycle_posts(&mut instance);
                    }
                    let posts = instance.collect_notify_posts(fields);
                    // C parity (calcoutRecord.c:277-282, sCalcoutRecord.c:400-404):
                    // a record that defers its output by ODLY via a timer
                    // (`callbackRequestProcessCallbackDelayed`) keeps `pact=TRUE`
                    // across the whole delay — it `return 0`s with pact still set,
                    // so the record stays ACTIVE and a concurrent `dbProcess`
                    // bails; the delayed callback re-enters (`pact==TRUE`, `dlya`
                    // branch) and clears pact. Mirror that: when this notify
                    // schedules a `ReprocessAfter` (the continuation that clears
                    // PACT), hold PACT now.
                    //
                    // The gate is the `ReprocessAfter` itself, not a flag: holding
                    // PACT is sound ONLY because a continuation is scheduled to
                    // release it. A notify WITHOUT a `ReprocessAfter` (motor's
                    // DMOV-pulse pass, which completes via its device callback and
                    // returns Complete on later passes — no timer continuation)
                    // gets no PACT-clearing re-entry, so it must NOT hold PACT or
                    // it would stick forever (spurious SCAN_ALARM). Tying the hold
                    // to the presence of its own release keeps the invariant by
                    // construction and leaves motor's path untouched.
                    if holds_pact_until_continuation {
                        cycle_end.hold_pact(&instance);
                    }
                    posts
                };
                // Partition exactly as the synchronous Complete path: link
                // writes fire here (C `dbPutLink` precedes `monitor()`);
                // delayed-reprocess / device-command actions run after the
                // notify (the Complete path runs them after the FLNK tail,
                // which is deferred to async completion on this pending pass).
                let (link_writes, deferred_actions): (Vec<_>, Vec<_>) =
                    process_actions.into_iter().partition(runs_in_link_stage);
                match self.execute_link_writes_in(name, rec, link_writes, visited) {
                    ControlFlow::Continue(status) => cycle_status.record(status),
                    ControlFlow::Break(e) => {
                        cycle_status.record(Err(e.status));
                        self.return_from_process(name, rec, cycle_end);
                        return cycle_status.frame_result(guard);
                    }
                }
                {
                    let inst = rec.read();
                    inst.notify_from_snapshot(&snapshot);
                }
                self.execute_process_actions_in(name, rec, deferred_actions, visited);
                // Same as the `AsyncPending` arm: run the restart check through the
                // single drain owner, which is a no-op if this pass re-took PACT.
                self.apply_pact_exit(name, cycle_end.take());
                // motor's pending pass returns RLNK's status (motorRecord.cc:1495).
                return cycle_status.frame_result(guard);
            }

            // Async-completion PACT clear for the `ReprocessAfter`
            // continuation path. C parity `dbAccess.c:583` —
            // `prset->process(precord)` for a record whose first cycle
            // returned async-pending is the *completion* re-entry; the
            // record support clears `pact` itself inside `process()`
            // (e.g. `aiRecord.c` second pass sets `prec->pact = FALSE`).
            //
            // A record that returns `AsyncPending` AND emits a
            // `ProcessAction::ReprocessAfter` is re-entered here via
            // `process_record_continuation` (`is_continuation == true`,
            // PACT entry guard skipped). Reaching this point means the
            // continuation's `process()` did NOT return async-pending
            // again (both async branches above return early), so the
            // async cycle is genuinely complete. The non-continuation
            // async-device path clears `processing` in
            // `complete_async_record_inner`; the continuation path has
            // no such callback, so without this clear `processing`
            // stays `true` forever — every later foreign
            // `process_record_with_links` then trips the PACT entry
            // guard, counts to MAX_LOCK, and raises a spurious
            // SCAN_ALARM. Clearing here (record still write-locked,
            // before the OUT/FLNK tail) mirrors the C ordering where
            // `pact` is already `FALSE` when `recGblFwdLink` runs.
            //
            // The release is carried to this cycle's `recGblFwdLink` tail below
            // as the `PactExit`, which is where C runs the restart check
            // (`recGbl.c:295` → `dbNotifyCompletion` → `restartCheck`).
            // Restarting at the `pact = FALSE` store instead — before the
            // OUT/FLNK tail — would let the replayed put process the record
            // concurrently with the tail it is still running.
            // dfanout's SELL read sits between `recGblGetTimeStamp` and
            // `checkAlarms` (`dfanoutRecord.c:126-127`), so it must run before
            // Segment C: a failed read is a `setLinkAlarm`, and the line after
            // it is the `nsev < INVALID_ALARM` test that decides between
            // `push_values` and the IVOA branch. Taken outside the write guard
            // below because the read takes its own locks. The owner ignores
            // every record whose C reads SELL elsewhere.
            if plan.reads_sell {
                guard.release();
                self.read_sell_into_seln(rec, super::links::SellPhase::BeforeAlarms, visited);
            }

            // The TSEL half of this cycle's `recGblGetTimeStampSimm`, read here
            // because the store below happens under Segment C's data guard and
            // the link read cannot. It is the record's own input stage —
            // `fetch_values` / `readValue`, both already done — that C lets move
            // the TSEL source before this read, so reading it here and storing
            // it at the stamp point is C's order with the lock split out.
            // `plan`, not the instance: the plain arm folds the test away. An
            // arm that releases the guard takes it back before the merge, so
            // the no-TSEL arm reaches Segment C with its guard and constant.
            // A type that stamps after its link writes reads TSEL there; the
            // alarm-only pass has none and stamps here.
            let tsel = if plan.reads_tsel_out_of_line {
                if plan.stamp_point.is_late() && !result_is_alarm_only {
                    super::TselStamp::Withheld
                } else {
                    guard.release();
                    let tsel = self.cycle_tsel_out_of_line(rec, visited);
                    guard.hold();
                    tsel
                }
            } else {
                self.tsel_under(guard, visited)
            };

            // Segment C (guarded): the alarm / UDF / timestamp epilogue, the IVOA
            // output veto, and the output-time-link read list. Re-acquire the data
            // lock (Segments A/B committed their writes under their own guards).
            // On the alarm-only path this segment `break`s the whole `'epilogue`.
            let (restamps_after, skip_out, out_time_reads) = {
                let instance = guard.hold();
                cycle_end.release_pact(instance);
                // Folded into the guard the moment it is minted, and never
                // threaded onward by value: one carrier, so the exits between
                // here and the tail — the `?` on the device write, the
                // async-output `write_begin` early return, the `break 'epilogue`
                // — all release it without a site of their own.
                cycle_end.merge_in(instance.pact_exit_without_release());

                // NOTE: the MS-class input-link alarm propagation
                // (`inherit_sevr_msg`) already ran BEFORE the record body — see the
                // fold site above `set_process_context`. C raises it inside
                // `dbGetLink`, so the body must be able to read the resulting
                // `nsev` (transform IVLA="Do Nothing").

                // UDF update — C parity (aiRecord.c:285, calcRecord.c
                // checkAlarms, int64inRecord.c:144): clear UDF only when
                // this cycle produced a *defined* value. A NaN computed
                // value (calc divide-by-zero) or a failed link read that
                // left VAL un-updated must keep UDF true so the following
                // `recGblCheckUDF` raises UDF_ALARM at severity UDFS.
                //
                // This MUST run before `evaluate_alarms()` (which calls
                // `rec_gbl_check_udf`): C records set `prec->udf` inside
                // `process()` before `checkAlarms()` runs.
                //
                // The re-derive fires only when a value was actually SOURCED or
                // RECOMPUTED this cycle — the C invariant. Two record classes
                // reach it:
                //   * `clears_udf()` true: records whose C `process()` re-derives
                //     UDF UNCONDITIONALLY every cycle, whatever the read did
                //     (`aiRecord.c:161` `if(status==0) prec->udf = isnan(val)`,
                //     with a soft read's `status==2` folded to 0 — so a constant
                //     INP still re-derives). ai/ao/bi/longin/calc/mbbi… .
                //   * `device_did_compute`: a value was sourced this cycle — a
                //     real soft-channel INP read landed a value, or device
                //     support's `read()` computed one. This is how the
                //     sourced-only records (`clears_udf()` false: stringin, bo,
                //     longout, …) get their UDF cleared on a genuine read, exactly
                //     like C `devSiSoft.c::read_stringin` clears UDF only inside
                //     the `!dbLinkIsConstant` read branch.
                //
                // A cycle that sources nothing — e.g. a `caput UDF x` that drove
                // processing on a Passive record with a constant/empty INP — must
                // NOT re-derive UDF on a sourced-only record: the client's UDF put
                // stands (softIoc-verified: `caput REC.UDF 1` keeps UDF=1 for
                // stringin/lso/bo/longout, unlike ai/longin which re-derive to 0).
                // DOL-sourced output records clear UDF in their own DOL branch
                // above; the subroutine records (aSub) clear it in the subroutine
                // run (C `do_sub`), so neither needs `device_did_compute` here.
                //
                // …and it is gated on the READ STATUS, which is C's own shape:
                // `if (status == 0) prec->udf = <derive>` (aiRecord.c:161,
                // mbbiDirectRecord.c:155-164). A cycle whose soft INP read
                // failed sourced nothing, so it re-derives nothing and UDF
                // stands — that is what leaves `if (prec->udf) recGblSetSevr(
                // prec, UDF_ALARM, ...)` reachable. The array records and
                // compress are the documented exceptions
                // ([`Record::derives_udf_on_read_failure`]).
                //
                // A DEVICE read that produced no value is the same case and
                // takes the same arm: C's `-1`/`-2` returns miss `if(status==0)`
                // just as a failed soft read does, so the gate is one condition
                // over both sources rather than a per-record-type exception at
                // the ai site ([`DeviceReadStatus::read_failed`]).
                let derive_udf = if read_produced_no_value {
                    instance.record.derives_udf_on_read_failure()
                } else if device_read_computed {
                    // C `return 2` from a DEVICE dset. Whether the record
                    // re-derives on top of what the dset already wrote is the
                    // record's own rule and is not uniform: `aiRecord.c:158-161`
                    // folds 2 into 0 first and re-derives, `biRecord.c:136-141`
                    // and its four twins keep the assignment inside
                    // `if (status == 0)` and never reach it.
                    rec.rdes().rederives_udf_on_computed_read(&*instance.record)
                } else {
                    // A `has_goto_continue` record that did not jump had UDF 0
                    // before `process()`: C's `udf = FALSE` is already done.
                    (plan.clears_udf && !plan.has_goto_continue)
                        || (device_did_compute && plan.soft_read_clears_udf)
                };
                if derive_udf {
                    instance.common.udf = instance.record.value_is_undefined() as u8;
                }

                // C stamps before `checkAlarms` (aiRecord.c:156/164,
                // mbbiRecord.c:166/195, aoRecord.c:192/196): the AFTC filter
                // reads this cycle's TIME. `Record::alarms_before_stamp` names
                // the calc-family exception.
                //
                // C `process()` takes `timeLast` before `readValue` writes any
                // device time; here the device time lands just below.
                let begun = instance.common.begin_stamp();

                if !is_soft {
                    Self::take_device_time(instance);
                }

                // The soft-channel half of the same override: for a `Soft
                // Channel` record the dset IS the device, and the timestamp it
                // supplies is the INP source's (`devAiSoft.c:59-60`). `None`
                // unless the read succeeded under C's TSE=-2 + constant-TSEL
                // gate, so a record that is not asking for device time, or
                // whose read failed, keeps whatever `apply_timestamp` gives it.
                let links = if stage_known { None } else { stage.links() };
                if let Some(ts) = links.and_then(|l| l.inp_source_time) {
                    instance.common.time = ts;
                }

                // Apply timestamp based on TSE. BEFORE the output stage: C
                // `aoRecord.c:190` stamps the record before `writeValue` "so it
                // will be up to date if any downstream records fetch it via TSEL".
                //
                // A `restamps_time_after_completion` record (sseq) restamps at the
                // very END of its completion instead — C `sseqRecord.c::asyncFinish`
                // posts VAL (`:474`) and runs `recGblFwdLink` (`:499`) BEFORE
                // `recGblGetTimeStamp` (`:501`). Skip the pre-output restamp here so
                // this cycle's VAL monitor carries the record's pre-update
                // timestamp; the deferred restamp after the forward-link tail
                // advances TIME for the BUSY post and the next cycle.
                //
                // `goto_continue` jumps past this stamp (mbboRecord.c:221). The
                // async completion re-entry still stamps, as C's `if (pact)`
                // re-stamp does (mbboRecord.c:256-258).
                let restamps_after = plan.stamp_point == StampPoint::AfterCompletion;
                // The stamp after `checkAlarms` takes the same `begun`: TIME_LAST
                // was set before the device time landed.
                let stamp_after_alarms = if plan.stamps_before_alarms || result_is_alarm_only {
                    if !goto_continue {
                        instance.stamp_time_begun(begun, tsel);
                    }
                    None
                } else {
                    (plan.stamp_point == StampPoint::AfterAlarms).then_some(begun)
                };

                // Per-record alarm hook — record-type-specific STATE / COS
                // / limit / SOFT alarms (C `checkAlarms()`). Records that
                // have migrated their alarm logic here raise into
                // `nsta`/`nsev`; the rest fall back to the framework's
                // centralised `evaluate_alarms` match below.
                let outputs_first = plan.hooks.has(CycleHooks::OUTPUTS_FIRST);
                if outputs_first {
                    let inst = &mut *instance;
                    inst.record.before_outputs(&mut inst.common);
                }
                if !outputs_first || result_is_alarm_only {
                    let inst = &mut *instance;
                    inst.record.check_alarms(&mut inst.common);

                    // Evaluate alarms (accumulates into nsta/nsev)
                    inst.evaluate_alarms();
                }

                // calcout stamps after `checkAlarms`; it never skips the stamp.
                if let Some(begun) = stamp_after_alarms {
                    instance.stamp_time_begun(begun, tsel);
                }

                // NOTE: UDF was already updated before `evaluate_alarms`
                // above — keyed on `value_is_undefined()` so a NaN result
                // keeps UDF true and UDF_ALARM is raised this cycle. Do
                // NOT clear UDF unconditionally here.

                // C `transformRecord.c:554-560` — the record body asked for the
                // ALARM epilogue only (IVLA="Do Nothing" on an INVALID input):
                // `recGblGetTimeStamp` + `checkAlarms` + `recGblResetAlarms` have
                // now run, and C `return`s here. Everything below is C's
                // `monitor()` + output + `recGblFwdLink()` — none of it happens on
                // that cycle. The SEVR/STAT/AMSG/ACKS posts `recGblResetAlarms`
                // itself makes are the only events the cycle emits; VAL and the
                // value fields are NOT posted and their last-posted trackers stay
                // put (C leaves `LA..LP` un-updated), so the next publishing cycle
                // re-detects the change.
                //
                // This is C's OTHER `recGblResetAlarms` call site — the record
                // body's own, not `monitor()`'s — and the cycle performs no output,
                // so the commit happens here and the path returns.
                if result_is_alarm_only {
                    // This path performs no output — it drops the cycle's
                    // actions by design — so a link-stage store would have
                    // nothing to be ordered against and nothing to run it.
                    debug_assert!(
                        !process_actions.iter().any(|a| matches!(
                            a,
                            crate::server::record::ProcessAction::PutInLinkStage { .. }
                        )),
                        "CompleteAlarmOnly runs no outputs and must carry no link-stage stores"
                    );
                    let alarm_result =
                        crate::server::recgbl::rec_gbl_reset_alarms(&mut instance.common);
                    let alarm_posts = alarm_field_posts(&instance.common, &alarm_result);
                    let snapshot = crate::server::record::ProcessSnapshot::new();
                    publish_cycle(instance, &snapshot, alarm_posts);
                    // No `recGblFwdLink`: the comment above is C's `return`
                    // before it, so no FLNK of either kind, and the PUTF,
                    // RPRO and put-notify it would release stay.
                    tail_call = None;
                    tail_actions = crate::server::record::ProcessActions::new();
                    tail_defers_output = false;
                    tail_restamps = restamps_after;
                    break 'epilogue;
                }

                // **The IVOA owner** — the single site that decides what an INVALID
                // cycle does with its outputs, for EVERY output path of this
                // record: its own OUT, the SIOL redirect, the generic multi-output
                // pairs, and the dfanout `OUTn` push. Each of those consumes the
                // decision (`skip_out`, plus the IVOV the record has by then
                // stored in its own output field); none re-derives it.
                //
                // C makes the decision exactly once, BEFORE any output — at the
                // `writeValue` call (`if (prec->nsev < INVALID_ALARM)`,
                // aoRecord.c:197) and at dfanout's push (`dfanoutRecord.c:128`).
                // An output path that re-reads `nsev` after the writes have begun
                // reads an alarm the writes THEMSELVES raised (a failed put's
                // LINK_ALARM/INVALID, dbLink.c:442-444) and acts on a decision C
                // never made — e.g. overwriting VAL with IVOV on a cycle whose only
                // INVALID came from the failed push.
                //
                // The cycle drives no outputs when the type has no output stage
                // (`ProcessPlan::output_stage`: C `calcRecord.c::process` has no
                // OUT lines), when its only outputs are link pairs and none is
                // wired, or when IVOA vetoes them on an INVALID cycle.
                let nsev = instance.common.nsev;
                let no_output =
                    !plan.output_stage || plan.outputs_are_pairs && !instance.holds_a_pair_output();
                let skip_out = no_output || ivoa_skips_output(instance, nsev, true);
                if skip_out && !no_output {
                    cycle_status.write_skipped();
                }

                // Output-time input links (swait DOL). C
                // `swaitRecord.c::execOutput` (763-772) fetches DOL through
                // `recDynLinkGet` at OUTPUT time — not in the input-fetch phase —
                // and only on a cycle whose output actually fires, so DOLD carries
                // the value the link holds at the moment of the write (ODLY
                // delay-end included) and a non-firing cycle neither refreshes nor
                // posts it. Run here, after the IVOA veto and before the OUT stage
                // composes `out_info`, so the fresh value is the one written and
                // the changed field still reaches this cycle's snapshot.
                //
                // The write lock is released across the read (the link may target
                // another record) and re-taken, the same way the pre-process
                // `ReadDbLink` stage above does it; the record stays claimed by the
                // `processing` guard meanwhile.
                let out_time_reads: Option<
                    Vec<(Arc<crate::server::record::ParsedLink>, &'static str)>,
                > = if skip_out || !plan.reads_links_at_output {
                    debug_assert!(
                        plan.reads_links_at_output
                            || instance.record.output_time_input_links().is_empty()
                    );
                    None
                } else {
                    let out_time_links = instance.record.output_time_input_links();
                    if !out_time_links.is_empty() && instance.should_output() {
                        Some(
                            out_time_links
                                .iter()
                                .enumerate()
                                .filter_map(|(i, (_, value_field))| {
                                    Some((
                                        instance.output_time_link(i, out_time_links)?,
                                        *value_field,
                                    ))
                                })
                                .collect(),
                        )
                    } else {
                        None
                    }
                };

                (restamps_after, skip_out, out_time_reads)
            };

            // An output's `writeValue`: on a cycle IVOA lets write, after
            // `checkAlarms`, it reads SIML (`aoRecord.c:559`,
            // `busyRecord.c:399`) and takes its arm of `switch (prec->simm)`.
            // `sim_output` carries the SIOL redirect (link, RAW flag) to the
            // OUT stage; `sim_write_aborted` is `writeValue` returning before
            // any write.
            let mut sim_output = None;
            let mut sim_write_aborted = false;
            if let Some(simm) = plan.simm
                && simm.point == crate::server::record::record_instance::SimmPoint::WriteValue
                && !skip_out
                && !facts.not_simulating
            {
                let (switch, exit) = self.check_simulation_mode(guard, rec, &simm, visited);
                cycle_end.merge_in(exit);
                match switch {
                    SimSwitch::No => {}
                    SimSwitch::Aborted | SimSwitch::Illegal => {
                        sim_write_aborted = true;
                        cycle_status.io(Err(DbStatus::FAILED));
                    }
                    SimSwitch::Defer { delay, sims } => {
                        // `pact = TRUE` and `process()` returns before
                        // `monitor()`; the delayed pass is the output's
                        // completing pass, as an async device's is.
                        let instance = guard.hold();
                        raise_simm_alarm(&mut instance.common, sims);
                        instance.simpvt = true;
                        instance.enter_pact();
                        instance.device_done.complete_after(delay);
                        cycle_end.hand_off_to_async_completion();
                        return Ok(());
                    }
                    SimSwitch::Simulate(arm) => {
                        let instance = guard.hold();
                        raise_simm_alarm(&mut instance.common, arm.sims);
                        sim_output = Some((arm.siol, arm.raw_mode));
                    }
                }
            }

            // await 2 (guard-free): output-time input-link (swait DOL) reads. The
            // write lock is released across the reads (a link may target another
            // record); the record stays claimed by the `processing` gate.
            let mut out_time_fetched: Option<Vec<(&'static str, EpicsValue)>> = None;
            if out_time_reads.is_some() {
                guard.release();
            }
            if let Some(out_time_reads) = out_time_reads {
                for (link, value_field) in out_time_reads {
                    // A bare read, no `process_passive_db_source`: C's DOL is a
                    // `recDynLink` (CA-style) input, which never process-passives its
                    // source. `NoData` (constant DOL) writes nothing — the value field
                    // keeps what it holds, as in C where a swait DOL that is not a PV
                    // name never registers a recDynLink and so never delivers.
                    if let Some(value) = self
                        .read_link_unprocessed(rec, &link, false, None)
                        .0
                        .value()
                    {
                        out_time_fetched
                            .get_or_insert_with(Vec::new)
                            .push((value_field, dyn_link_element(value)));
                    }
                }
            }

            // Segment D (guarded): apply the output-time reads, queue OEVT, compose
            // the OUT-stage `out_info` plan, and capture the OUT-link source fields.
            // Yields those; the guard then closes so the output-write awaits below
            // hold no `!Send` guard (a self/cyclic OUT link would also dead-lock the
            // non-reentrant gate). The async device-write branch inside the
            // `out_info` match returns straight from the function.
            // The cycle's link-carried writes and reads, split off the record's
            // other actions; empty when it has none, which is the usual cycle.
            let (link_writes, process_actions): (
                crate::server::record::ProcessActions,
                crate::server::record::ProcessActions,
            ) = if process_actions.is_empty() {
                (
                    crate::server::record::ProcessActions::new(),
                    process_actions,
                )
            } else {
                let (writes, rest): (Vec<_>, Vec<_>) =
                    process_actions.into_iter().partition(runs_in_link_stage);
                (writes.into(), rest.into())
            };
            // Whether this cycle has an output stage at all — the one rule that
            // decides both the output segment and the guard release it needs.
            // It is the union of every output kind the segment below can
            // perform; each of its dispatchers is a no-op under the negation,
            // so a cycle without an output (a stock `calc`: no OUT stage, no
            // simulation, no write actions) runs none of them, and reads
            // nothing for a `OutLinkSrc` it would hand to no one.
            let has_output = !skip_out || plan.multi_output_dispatch || !link_writes.is_empty();
            let dispatched = if !has_output {
                super::links::MultiOutDispatch::default()
            } else {
                let (out_value, src_putf, src_notify) = {
                    let mut instance = guard.hold();
                    if let Some(out_time_fetched) = out_time_fetched {
                        for (field, value) in out_time_fetched {
                            let _ = instance.put_declared_field(field, value);
                        }
                    }

                    // OUT stage: soft channel -> link put, non-soft -> device.write()
                    // Must run BEFORE monitor() so MLST is not prematurely
                    // updated for async writes that return early.
                    let out_value = if sim_output.is_some() {
                        // Simulated OUTPUT record: C `writeValue` redirects the output
                        // to SIOL (`dbPutLink(&prec->siol, ..., &prec->oval)`) INSTEAD
                        // of the real device write / soft OUT-link write. The redirect
                        // is applied from the OUT epilogue by `write_simulated_output_siol`
                        // (it reads the post-body OVAL/RVAL), so the normal device/OUT
                        // write is suppressed here.
                        None
                    } else if sim_write_aborted {
                        // C `writeValue` returned before writing — either the
                        // `default:` arm (`recGblSetSevr(SOFT_ALARM, INVALID_ALARM);
                        // status = -1;`) or a failed SIML read. Both return BEFORE the
                        // device write and BEFORE the SIOL redirect, so this cycle
                        // performs no output at all.
                        None
                    } else if skip_out {
                        None
                    } else {
                        let can_dev_write = plan.can_device_write;
                        // Whether this DTYP is a soft output dset; its value (VAL/OVAL for
                        // "Soft Channel", RVAL for "Raw Soft Channel") is built below, only
                        // for a writable OUT link. See `RecordInstance::soft_output_value`.
                        let soft_out = instance.has_soft_output();
                        let record_should_output = instance.should_output();
                        if !can_dev_write {
                            // Non-output records (scalcout, etc.) may still have a
                            // soft OUT link (DB or external CA / pva).
                            // Write OVAL to OUT when the record says should_output().
                            if record_should_output && instance.parsed_out.is_writable_out_link() {
                                super::PutSrc::of_output(rec, instance, false)
                            } else {
                                None
                            }
                        } else if soft_out {
                            if !record_should_output {
                                // epics-base 7.0.8 OOPT: gate the soft OUT-link
                                // write on the record's `should_output()`. For
                                // longout/calcout with OOPT != 0 this lets a
                                // condition-not-met cycle silently skip the link
                                // write without disturbing alarms / monitors.
                                None
                            } else if instance.parsed_out.is_writable_out_link() {
                                if instance.common.dtyp.soft()
                                    == Some(crate::server::device_support::SoftDtyp::Async)
                                {
                                    // C `devAoSoftCallback.c:44-54`:
                                    // `dbPutLinkAsync`, and `dbPutLink` on
                                    // `S_db_noLSET`. The pass its callback runs,
                                    // where the dset writes nothing, is
                                    // `Completion::Put`'s and never this one.
                                    use super::links::AsyncPutStatus;
                                    match visited.stage(Some(rec.unframed()), |chain| {
                                        self.put_out_async(rec, instance, chain)
                                    }) {
                                        AsyncPutStatus::Taken => {
                                            if plan.posts_output_event {
                                                self.post_output_event(instance, visited);
                                            }
                                            // `pact = TRUE`, and `process()`
                                            // returns before `monitor()`; the
                                            // put's callback completes the
                                            // record (`dbCaCallbackProcess`).
                                            if plan.redecides_after_output {
                                                instance.record.after_output_decision();
                                            }
                                            instance.enter_pact_for_output();
                                            cycle_end.hand_off_to_async_completion();
                                            return Ok(());
                                        }
                                        AsyncPutStatus::Done => None,
                                        AsyncPutStatus::Refused => {
                                            cycle_status.io(Err(DbStatus::FAILED));
                                            None
                                        }
                                        AsyncPutStatus::NoLset => {
                                            super::PutSrc::of_output(rec, instance, true)
                                        }
                                    }
                                } else {
                                    // Built only for an OUT link that will take it.
                                    super::PutSrc::of_output(rec, instance, true)
                                }
                            } else {
                                None
                            }
                        } else if !record_should_output {
                            // OOPT gating for hardware outputs (longout DTYP=...):
                            // C `conditional_write` skips `write_longout`, and
                            // with it the callback readback below that runs
                            // inside it (longoutRecord.c:486-487). The record's
                            // val/timestamp/snapshot path still runs.
                            None
                        } else if device_callback
                            && instance
                                .device
                                .here()
                                .is_some_and(|d| d.output_callback_readback())
                        {
                            // Driver-callback (`asyn:READBACK`) cycle on a hardware output
                            // whose device support takes the callback-readback branch: C
                            // `devAsynInt32.c::processBo` takes the `newOutputCallbackValue`
                            // branch in place of the write, setting VAL from the callback
                            // after the record's alarm check — writing would re-assert the
                            // setpoint and re-trigger the driver (the AD `Acquire` loop).
                            // Devices without that contract (`output_callback_readback`
                            // false — devMotorAsyn) run their output stage on callback
                            // cycles like any other C `dbProcess`: the motor record's
                            // retry / backlash / NTM-stop commands are emitted on exactly
                            // these passes.
                            let read_failed = Self::read_callback_value(instance, tsel);
                            if rec.callbacks_owed() {
                                guard.run_owed_callbacks();
                                instance = guard.hold();
                            }
                            if read_failed {
                                cycle_status.io(Err(DbStatus::FAILED));
                            }
                            apply_device_alarm(instance, false);
                            None
                        } else {
                            if let Some(mut dev) = instance.device.lend(LentTo::Call) {
                                // C device support reads `dbCommon` on a write
                                // too (StreamEpics.cc `Stream::process`).
                                dev.set_process_context(&instance.common.process_context());
                                // Try async write_begin() first
                                use crate::server::device_support::WriteStart;
                                let begun = if facts.device_held {
                                    let device_done = instance.device_done.clone();
                                    let done = DeviceDoneSource::new(&device_done);
                                    guard.release();
                                    let held = HeldInstance::new(self, guard.rec, visited);
                                    let begun = dev.write_begin_held(&held, &done);
                                    instance = guard.hold();
                                    begun
                                } else {
                                    let done = DeviceDoneSource::new(&instance.device_done);
                                    dev.write_begin_common(
                                        &mut *instance.record,
                                        &mut instance.common,
                                        &done,
                                    )
                                };
                                if facts.device_posts {
                                    instance.post_device_values(dev.take_device_posts());
                                }
                                let write_failed = match begun {
                                    Ok(WriteStart::Pending) => {
                                        // Async write submitted -- set PACT, return early.
                                        // The device's `DeviceDone` re-enters the record
                                        // on a callback band when the write lands, and
                                        // `complete_async_write` ends the cycle there.
                                        if plan.posts_output_event {
                                            self.post_output_event(instance, visited);
                                        }
                                        instance.enter_pact_for_output();
                                        instance.device.give_back(dev);
                                        if rec.callbacks_owed() {
                                            guard.run_owed_callbacks();
                                        }
                                        // Not an end: `complete_async_record_inner`
                                        // owns this cycle's tail now, and mints its own
                                        // token from the record when the write lands.
                                        cycle_end.hand_off_to_async_completion();
                                        return Ok(());
                                    }
                                    // The value is at the device; the cycle goes on
                                    // as after a synchronous write.
                                    Ok(WriteStart::Completed) => false,
                                    // C prints nothing for a failed `write_ao`
                                    // (`aoRecord.c:565`, `dbAccess.c:612`).
                                    Ok(WriteStart::Synchronous) => {
                                        let failed = dev
                                            .write_common(
                                                &mut *instance.record,
                                                &mut instance.common,
                                            )
                                            .is_err();
                                        if facts.device_posts {
                                            instance.post_device_values(dev.take_device_posts());
                                        }
                                        failed
                                    }
                                    Err(_) => true,
                                };
                                if write_failed {
                                    cycle_status.io(Err(DbStatus::FAILED));
                                }
                                instance.device.give_back(dev);
                                if rec.callbacks_owed() {
                                    guard.run_owed_callbacks();
                                    instance = guard.hold();
                                }
                                apply_device_alarm(instance, false);
                            }
                            None
                        }
                    };

                    // PUTF / put-notify wait-set for every write of this cycle,
                    // captured under the Segment-D guard, which then closes.
                    let src_putf = instance.common.putf;
                    let src_notify = instance.notify_set().cloned();
                    (out_value, src_putf, src_notify)
                };

                // C `writeValue` reaches `conditional_write` — whose epilogue
                // advances PVAL — on every cycle except the three that return
                // before the switch: SIMM simulation (`longoutRecord.c:411-424`
                // redirects to SIOL), a failed SIML read or a bad SIMM
                // (`:400-403`, `:428-430`), and the IVOA Don't_drive veto, which
                // skips the `writeValue` call site altogether (`:169-171`).
                let reached_conditional_write =
                    sim_output.is_none() && !sim_write_aborted && !skip_out;

                let out_info = super::links::OutLinkWrite::capture(
                    out_value,
                    &mut guard.hold().parsed_out,
                    self,
                    rec.set(),
                );

                // C `process()` runs every output of the cycle BEFORE `monitor()`,
                // and `monitor()` is where `recGblResetAlarms` commits the cycle's
                // alarm (aoRecord.c:196-232 → aoRecord.c `monitor`). A failed
                // `dbPutLink` raises LINK_ALARM/INVALID from INSIDE the put
                // (`setLinkAlarm`, dbLink.c:432-446) — so the write alarm must land
                // in THIS cycle's committed SEVR and this cycle's monitor posts,
                // not the next one. Every link-carried output of the cycle
                // therefore runs here, before the commit below:
                //
                //   * the soft OUT link (`out_info`),
                //   * the record's multi-output pairs (scalcout / acalcout OUT),
                //   * the SIMM SIOL redirect,
                //   * the record's own `WriteDbLink` actions (transform OUTn,
                //     scaler COUTP, throttle OUT — C writes them before
                //     `monitor()`/`recGblFwdLink` too).
                //
                // The record's write gate is released across the writes (a
                // self/cyclic OUT link would otherwise dead-lock on the
                // non-reentrant gate, exactly as the FLNK tail already runs
                // unlocked) and re-acquired for the commit. The put owner raises
                // the LINK_ALARM on the record itself, so nothing has to be
                // threaded back here.
                // await 3 (guard-free): the cycle's link-carried outputs run with the
                // data guard released (the put owner raises any LINK_ALARM on the
                // record itself). SEG E re-acquires for the alarm commit.
                // The boundary rule (see `DataGuard`): the guard is released only
                // when this cycle has an output to perform — every kind below may
                // lock another record, or this one through a cyclic link. An
                // un-skipped output stage counts whatever it turns out to write:
                // its dispatchers read the record to decide.
                guard.release();
                let src = super::links::OutLinkSrc {
                    putf: src_putf,
                    notify: super::links::OutNotify::chain(src_notify.as_ref()),
                    field: "OUT",
                };
                if let Some((out, out_val)) = out_info {
                    if HOP {
                        match self.write_out_hop(rec, out, out_val, src, visited) {
                            // The rest of the stage runs once the target has
                            // returned (`resume_out`): an OUT PP chain holds
                            // no frame of this cycle per hop.
                            Ok(Some(hop)) => {
                                let hop = Hop {
                                    to: HopTo::Out(hop),
                                    putf: src_putf,
                                    notify: src_notify.clone(),
                                };
                                let rest = OutRest {
                                    stage: OutStage {
                                        reached_conditional_write,
                                        skip_out,
                                        putf: src_putf,
                                        notify: src_notify,
                                        sim_output,
                                        link_writes,
                                    },
                                    actions: process_actions,
                                    status: cycle_status,
                                    restamps: restamps_after,
                                    defers_output: result_is_defer_output,
                                };
                                visited.park(cycle_end, After::Out(rest), hop);
                                return Ok(());
                            }
                            Ok(None) => {}
                            Err(e) => cycle_status
                                .soft_failed(e, !self.link_has_dbf_type(&rec.read().parsed_out)),
                        }
                    } else if let Err(e) = self.write_out(rec, out, out_val, src, visited) {
                        cycle_status
                            .soft_failed(e, !self.link_has_dbf_type(&rec.read().parsed_out));
                    }
                }
                match self.output_rest(
                    name,
                    rec,
                    plan,
                    reached_conditional_write,
                    skip_out,
                    src,
                    &sim_output,
                    link_writes,
                    &mut cycle_status,
                    cycle_end,
                    guard,
                    visited,
                ) {
                    ControlFlow::Break(result) => return result,
                    ControlFlow::Continue(dispatched) => dispatched,
                }
            };
            match self.monitor_stage(
                name,
                rec,
                plan,
                dispatched,
                process_actions,
                &cycle_status,
                cycle_end,
                guard,
                visited,
            ) {
                ControlFlow::Break(result) => return result,
                ControlFlow::Continue((call, actions)) => {
                    tail_call = call;
                    tail_actions = actions;
                }
            }
            tail_defers_output = result_is_defer_output;
            tail_restamps = restamps_after;
        }

        hold_deferred_pact(guard, tail_defers_output, &tail_actions);

        if HOP {
            *tail_out = Some(CycleTail::Full {
                call: tail_call,
                plan,
                restamps: tail_restamps,
                actions: tail_actions,
                status: cycle_status,
            });
            return Ok(());
        }
        self.run_full_tail(
            name,
            tail_call,
            plan,
            tail_restamps,
            &mut tail_actions,
            &cycle_status,
            cycle_end,
            guard,
            visited,
        )
    }

    /// C `process()` past its OUT put: the cycle's other outputs. A hop cycle
    /// parked at its OUT target resumes here ([`Self::resume_out`]) with what
    /// its [`OutStage`] kept.
    ///
    /// The frame passes the parts where it holds them: moving them into a
    /// stage for the call cost every cycle, outputs or not, their drop flags.
    ///
    /// `Break` ends the cycle with no tail.
    #[allow(clippy::too_many_arguments)]
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn output_rest(
        &self,
        name: &[u8],
        rec: InFrame<'_>,
        plan: &crate::server::record::record_instance::ProcessPlan,
        reached_conditional_write: bool,
        skip_out: bool,
        src: super::links::OutLinkSrc<'_>,
        sim_output: &Option<(Arc<crate::server::record::ParsedLink>, bool)>,
        link_writes: crate::server::record::ProcessActions,
        cycle_status: &mut CycleStatus,
        cycle_end: &mut CycleEndGuard<'_>,
        guard: &mut DataGuard<'_>,
        visited: &mut ProcStack,
    ) -> ControlFlow<CaResult<()>, super::links::MultiOutDispatch> {
        // C `longoutRecord.c:492-493`, OUTSIDE `if (doDevSupWrite)`:
        // the OOPT reference advances on a suppressed cycle too, which
        // is the only reason a transition can ever be detected.
        if reached_conditional_write && plan.redecides_after_output {
            rec.write().record.after_output_decision();
        }
        if !skip_out
            && plan.dispatches_generic_multi_output
            && self.dispatch_multi_output_values(rec, src, skip_out, plan, visited)
        {
            if plan.posts_output_event {
                self.post_output_event(&rec.read(), visited);
            }
            // C `process()` returns on the PACT `writeValue` left set.
            return ControlFlow::Continue(super::links::MultiOutDispatch {
                went_async: true,
                ..Default::default()
            });
        }
        // The multi-output records — dfanout `OUTn`, seq `LNKn`, fanout
        // `LNKn` — dispatch HERE, with the record's other outputs, so
        // the whole output stage sits between `checkAlarms` and the
        // alarm commit exactly as C's does (`dfanoutRecord.c:128-146`
        // push_values → monitor; `seqRecord.c:264` dbPutLink →
        // asyncFinish's `recGblResetAlarms`, :227; `fanoutRecord.c:103-
        // 148` SELL read and dbScanFwdLink → `recGblResetAlarms`). A
        // failed put's LINK_ALARM and a SELN-range SOFT INVALID
        // therefore fold into THIS cycle's committed SEVR, and the SELN
        // the SELL read moved posts in this cycle's monitor.
        let dispatched = if plan.multi_output_dispatch {
            self.dispatch_multi_output(name, rec, skip_out, visited)
        } else {
            super::links::MultiOutDispatch::default()
        };
        if let Some((siol, raw_mode)) = sim_output {
            cycle_status.io(self.write_simulated_output_siol(rec, siol, *raw_mode, src, visited));
        }
        if !link_writes.is_empty() {
            match self.execute_link_writes_in(name, rec, link_writes, visited) {
                ControlFlow::Continue(status) => cycle_status.record(status),
                ControlFlow::Break(e) => {
                    cycle_status.record(Err(e.status));
                    self.return_from_process(name, rec, cycle_end);
                    return ControlFlow::Break(cycle_status.frame_result(guard));
                }
            }
        }
        if plan.posts_output_event && !skip_out {
            self.post_output_event(&rec.read(), visited);
        }
        ControlFlow::Continue(dispatched)
    }

    /// OEVT, for a cycle that puts its output, once it has: C
    /// `calcout`/`sCalcout`/`aCalcout` `execOutput` posts it right after
    /// `writeValue`, whether or not that went PACT. `output_event()` folds in
    /// the record's own OOPT/calc-fail/ODLY output-fire decision.
    #[inline(never)]
    fn post_output_event(
        &self,
        instance: &crate::server::record::RecordInstance,
        visited: &ProcStack,
    ) {
        if let Some(event) = instance.output_event() {
            self.request_event_post(event, visited.puts());
        }
    }

    /// C `process()` past its outputs: `monitor()` with the FLNK resolve.
    ///
    /// `Break` ends the cycle with no tail; `Continue` hands back the FLNK and
    /// the deferred actions.
    #[allow(clippy::too_many_arguments)]
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn monitor_stage(
        &self,
        name: &[u8],
        rec: InFrame<'_>,
        plan: &crate::server::record::record_instance::ProcessPlan,
        dispatched: super::links::MultiOutDispatch,
        mut process_actions: crate::server::record::ProcessActions,
        cycle_status: &CycleStatus,
        cycle_end: &mut CycleEndGuard<'_>,
        guard: &mut DataGuard<'_>,
        visited: &mut ProcStack,
    ) -> ControlFlow<CaResult<()>, (Option<FwdLink>, crate::server::record::ProcessActions)> {
        // The seq record armed its delayed group chain: C `process` has
        // set `pact = TRUE` and returned through `processNextLink`
        // (`seqRecord.c:143`, `:196`), so THIS cycle commits nothing. The
        // alarm/timestamp/monitor/FLNK epilogue is `asyncFinish`'s
        // (`:219-241`), reached from the chain's last hop via
        // `complete_async_record`. Same shape as the `AsyncPending` arm
        // above; PACT was set by the dispatch before it spawned, so the
        // chain cannot complete ahead of it. The WAIT put of scalcout and
        // acalcout ends its cycle here too.
        if dispatched.went_async {
            guard.release();
            if plan.hooks.has(CycleHooks::HAND_POSTED) {
                super::field_io::emit_cycle_posts(&mut rec.write());
            }
            self.execute_process_actions_in(name, rec, process_actions, visited);
            self.apply_pact_exit(name, cycle_end.take());
            return ControlFlow::Break(Ok(()));
        }
        // C raises a bad SELN's alarm in the link walk, ahead of the stamp.
        if let Some((stat, sevr)) = dispatched.alarm {
            crate::server::recgbl::rec_gbl_set_sevr(&mut guard.hold().common, stat, sevr);
        }

        if plan.works_before_monitor {
            // What `process()` marked by hand, its own alarm reset
            // included, posts ahead of the `monitor()` commit below.
            if plan.hooks.has(CycleHooks::HAND_POSTED) {
                guard.release();
                self.drain_cycle_marks(rec, visited);
            }
            let outputs_first = plan.hooks.has(CycleHooks::OUTPUTS_FIRST);
            if outputs_first && guard.hold().after_outputs_and_drain().is_break() {
                return ControlFlow::Break(self.finish_full_tail(
                    name,
                    None,
                    false,
                    &mut process_actions,
                    cycle_status,
                    cycle_end,
                    guard,
                    visited,
                ));
            }
            // Past every put of the cycle, so a return above never stamps.
            if plan.stamp_point == StampPoint::AfterLinkWrites {
                self.stamp_at_late_point(guard, visited);
            }
            if outputs_first {
                let inst = guard.hold();
                inst.record.check_alarms(&mut inst.common);
                inst.evaluate_alarms();
            }
        }

        // Segment E (guarded): commit alarms, build the snapshot, resolve the
        // FLNK target, and store the epilogue's results. Re-acquire the data lock.
        let instance = guard.hold();
        // A pass past the write: C's code after `if (!pact && prec->pact)
        // return`, from the record as it now is. A hand-off above ended
        // the pass there, and its completing pass asks the same.
        if plan.acts_after_write {
            for action in instance.record.after_write_actions() {
                process_actions.push(action);
            }
        }

        // C `monitor()` with its opening `recGblResetAlarms` — AFTER every
        // output of the cycle, so a failed put's LINK_ALARM is committed
        // here and no async write advances MLST/ALST before it returns.
        let mut cycle_snapshot = crate::server::record::ProcessSnapshot::new();
        let cycle_alarm_posts = instance.monitor_cycle(&mut cycle_snapshot);

        // An own-stamp type's FLNK is its `valuePut`'s, fired by the drain
        // above; its `process()` has none (`throttleRecord.c:308`).
        let call = instance.fwd_link();
        let call = if plan.hooks.stamps_at_own_reset() {
            call.map(FwdLink::fired)
        } else {
            call
        };

        // Put-notify completion is NOT fired here. Firing before the
        // OUT/FLNK/process-action tail (below) would report the
        // WRITE_NOTIFY done while the chain it triggers — including
        // an async FLNK target — is still running (C `dbNotify.c`
        // keeps the originating record in the waitList until the
        // chain settles). The originating record instead `leave`s
        // the wait-set at the END of this function, after every PP
        // target it drives has joined. See `end_process_cycle` at the tail.

        // 3. Notify subscribers, still under the segment's own guard.
        publish_cycle(instance, &cycle_snapshot, cycle_alarm_posts);
        ControlFlow::Continue((call, process_actions))
    }

    /// C `recGblFwdLink` and what `process()` runs after it, for the cycle a
    /// hop's [`Self::process_cycle`] handed out as a [`CycleTail`]. A DB FLNK
    /// target is not processed here: the cycle parks on `visited` with what
    /// it owes after the target, so a chain holds no frame of it across the
    /// hop ([`Self::drive_hops`]).
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn run_cycle_tail(
        &self,
        name: &[u8],
        tail: CycleTail<'_>,
        cycle_end: &mut CycleEndGuard<'_>,
        guard: &mut DataGuard<'_>,
        visited: &mut ProcStack,
    ) -> CaResult<()> {
        let rec = guard.rec;
        let (call, plan, after) = match tail {
            CycleTail::Sim(status) => (
                rec.read().fwd_link(),
                rec.process_plan(),
                AfterFlnk::Sim(status),
            ),
            CycleTail::Full {
                call,
                plan,
                restamps,
                actions,
                status,
            } => (
                call,
                plan,
                AfterFlnk::Full {
                    restamps,
                    actions,
                    status,
                },
            ),
        };
        if plan.posts_software_event {
            guard.release();
            self.dispatch_event_record(rec, visited.puts());
        }
        let Some(FwdLink { flnk, rest }) = call else {
            return self.after_flnk(name, after, None, cycle_end, guard, visited);
        };
        if let ForwardTarget::Db {
            target,
            putf,
            notify,
        } = flnk
        {
            guard.release();
            let notify = if notify {
                rec.read().notify_set().cloned()
            } else {
                None
            };
            let hop = Hop {
                to: HopTo::Flnk(target),
                putf,
                notify,
            };
            visited.park(cycle_end, After::Flnk(after, rest), hop);
            return Ok(());
        } else if !matches!(flnk, ForwardTarget::None) {
            guard.release();
            self.scan_forward_target(rec, &flnk, visited);
        }
        self.after_flnk(name, after, Some(rest), cycle_end, guard, visited)
    }

    /// What a cycle owes once its hop's target has returned `target`: past
    /// an OUT put, [`Self::resume_out`]; past the FLNK, whose status C
    /// `dbScanFwdLink` drops, [`Self::after_flnk`].
    fn after_hop(
        &self,
        name: &[u8],
        after: After,
        target: &HopResult,
        cycle_end: &mut CycleEndGuard<'_>,
        guard: &mut DataGuard<'_>,
        visited: &mut ProcStack,
    ) -> CaResult<()> {
        match after {
            After::Out(rest) => self.resume_out(name, rest, target, cycle_end, guard, visited),
            After::Flnk(after, rest) => {
                self.after_flnk(name, after, Some(rest), cycle_end, guard, visited)
            }
        }
    }

    /// [`After::Out`] once the OUT put's target has returned `target`:
    /// `dbDbPutValue` returns `processTarget`'s status (`dbDbLink.c:387-392`)
    /// to `dbPutLink`, then the output stage goes on and the cycle takes its
    /// tail.
    #[allow(clippy::too_many_arguments)]
    #[inline(never)]
    fn resume_out(
        &self,
        name: &[u8],
        rest: OutRest,
        target: &HopResult,
        cycle_end: &mut CycleEndGuard<'_>,
        guard: &mut DataGuard<'_>,
        visited: &mut ProcStack,
    ) -> CaResult<()> {
        let OutRest {
            stage,
            actions,
            mut status,
            restamps,
            defers_output,
        } = rest;
        let rec = guard.rec;
        if let Err(e) = target {
            super::links::set_out_link_alarm(rec, "OUT");
            status.soft_failed(
                DbStatus::of_error(e),
                !self.link_has_dbf_type(&rec.read().parsed_out),
            );
        }
        let plan = rec.process_plan();
        let OutStage {
            reached_conditional_write,
            skip_out,
            putf,
            notify,
            sim_output,
            link_writes,
        } = stage;
        let src = super::links::OutLinkSrc {
            putf,
            notify: super::links::OutNotify::chain(notify.as_ref()),
            field: "OUT",
        };
        let dispatched = match self.output_rest(
            name,
            rec,
            plan,
            reached_conditional_write,
            skip_out,
            src,
            &sim_output,
            link_writes,
            &mut status,
            cycle_end,
            guard,
            visited,
        ) {
            ControlFlow::Break(result) => return result,
            ControlFlow::Continue(dispatched) => dispatched,
        };
        let (call, actions) = match self.monitor_stage(
            name, rec, plan, dispatched, actions, &status, cycle_end, guard, visited,
        ) {
            ControlFlow::Break(result) => return result,
            ControlFlow::Continue(tail) => tail,
        };
        hold_deferred_pact(guard, defers_output, &actions);
        let tail = CycleTail::Full {
            call,
            plan,
            restamps,
            actions,
            status,
        };
        self.run_cycle_tail(name, tail, cycle_end, guard, visited)
    }

    /// What a cycle owes once its FLNK target has returned: the rest of C
    /// `recGblFwdLink`, if the cycle made it, then `process()`'s tail.
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn after_flnk(
        &self,
        name: &[u8],
        after: AfterFlnk,
        rest: Option<FwdLinkRest>,
        cycle_end: &mut CycleEndGuard<'_>,
        guard: &mut DataGuard<'_>,
        visited: &mut ProcStack,
    ) -> CaResult<()> {
        match after {
            AfterFlnk::Sim(status) => {
                let rec = guard.rec;
                if let Some(rest) = rest {
                    // `run_forward_link_tail`'s own guard, dropped as it returns.
                    self.rpro_tail(name, &mut DataGuard::new(rec), rest);
                }
                let exit = cycle_end.take_in(guard);
                self.end_process_cycle(name, guard, exit, rest);
                status.frame_result(guard)
            }
            AfterFlnk::Full {
                restamps,
                mut actions,
                status,
            } => {
                if let Some(rest) = rest {
                    self.rpro_tail(name, guard, rest);
                }
                self.finish_full_tail(
                    name,
                    rest,
                    restamps,
                    &mut actions,
                    &status,
                    cycle_end,
                    guard,
                    visited,
                )
            }
        }
    }

    /// [`CycleTail::Sim`]'s tail, taken in place by a frame that is no hop
    /// frame.
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn run_sim_tail(
        &self,
        name: &[u8],
        status: CycleStatus,
        cycle_end: &mut CycleEndGuard<'_>,
        guard: &mut DataGuard<'_>,
        visited: &mut ProcStack,
    ) -> CaResult<()> {
        let rec = guard.rec;
        let rest = self.run_forward_link_tail(name, rec, visited);
        let exit = cycle_end.take_in(guard);
        self.end_process_cycle(name, guard, exit, rest);
        status.frame_result(guard)
    }

    /// [`CycleTail::Full`]'s tail, taken in place by a frame that is no hop
    /// frame: passed
    /// as borrowed parts, since moving them costs that path ~20 instructions a
    /// cycle.
    #[allow(clippy::too_many_arguments)]
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn run_full_tail(
        &self,
        name: &[u8],
        call: Option<FwdLink>,
        plan: &crate::server::record::record_instance::ProcessPlan,
        restamps: bool,
        actions: &mut crate::server::record::ProcessActions,
        status: &CycleStatus,
        cycle_end: &mut CycleEndGuard<'_>,
        guard: &mut DataGuard<'_>,
        visited: &mut ProcStack,
    ) -> CaResult<()> {
        // 4.5 - 7. Multi-output / event / generic-multi-out / FLNK /
        // CP / RPRO tail. Shared with the simulation-mode path so a
        // simulated record runs the exact same `recGblFwdLink`
        // equivalent (C `aiRecord.c:168`).
        self.run_forward_link_tail_with_putf(name, guard, call, TailCtx { plan }, visited);
        let rest = call.map(|call| call.rest);
        self.finish_full_tail(
            name, rest, restamps, actions, status, cycle_end, guard, visited,
        )
    }

    /// [`Self::run_full_tail`] past `recGblFwdLink`'s RPRO restart.
    #[allow(clippy::too_many_arguments)]
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn finish_full_tail(
        &self,
        name: &[u8],
        rest: Option<FwdLinkRest>,
        restamps: bool,
        actions: &mut crate::server::record::ProcessActions,
        status: &CycleStatus,
        cycle_end: &mut CycleEndGuard<'_>,
        guard: &mut DataGuard<'_>,
        visited: &mut ProcStack,
    ) -> CaResult<()> {
        let rec = guard.rec;
        // Deferred restamp for a `restamps_time_after_completion` record (sseq):
        // C `sseqRecord.c::asyncFinish` calls `recGblGetTimeStamp` (`:501`)
        // AFTER the VAL post (`:474`) and `recGblFwdLink` (`:499`). The VAL
        // monitor + forward link above therefore carried the record's
        // pre-update timestamp; restamp now so TIME advances for the following
        // BUSY post (sseq's out-of-band `post_fields`) and the next cycle. Soft
        // record (no device support), so `apply_timestamp` resolves TSE→TIME
        // the same as the pre-output site it replaces.
        if restamps {
            // A whole `recGblGetTimeStamp` AFTER `recGblFwdLink`, so a `.TIME`
            // TSEL adopts whatever the forward-link chain just did to its
            // source.
            self.stamp_at_late_point(guard, visited);
        }

        if rec.process_plan().hooks.has(CycleHooks::AFTER_FORWARD_LINK) {
            for action in guard.hold().after_forward_link_and_drain() {
                actions.push(action);
            }
        }

        // 8. Execute the deferred ProcessActions after the FLNK tail:
        // `ReprocessAfter` schedules a later reprocess (the current
        // cycle's FLNK must proceed first) and `DeviceCommand` posts its
        // own monitors after this cycle's snapshot. The record's link writes
        // are NOT here — they ran pre-commit with the rest of the cycle's
        // output (C `transformRecord.c:605-621` / `scalerRecord.c:457-480`
        // put before `monitor()` + `recGblFwdLink()`), so a downstream FLNK
        // target still reads the freshly written value.
        if !actions.is_empty() {
            guard.release();
            self.execute_process_actions_in(name, rec, std::mem::take(actions), visited);
        }

        // 9. Taking the token disarms the guard, so the cycle ends once
        // whether it reaches this line or leaves by one of the exits above.
        // The fetch buffers back to the chain, from exactly the cycle that
        // took them — the gates are the same facts the takes were: an input
        // stage exists only past `fetch_input_stage`'s take, and a set-link
        // list has capacity only if `read_into` took the buffer.
        let exit = cycle_end.take_in(guard);
        self.end_process_cycle(name, guard, exit, rest);

        status.frame_result(guard)
    }

    /// The end of a process cycle, and of a `recGblFwdLink` outside one: C's
    /// PUTF clear and put-notify completion (`recGbl.c:295`, `:302`) for a
    /// cycle that made the call, then the restart check.
    ///
    /// `rest` comes only from [`RecordInstance::fwd_link`], so a cycle whose
    /// record withheld the call keeps both for the later one (busy at VAL=1,
    /// swait's put callback, motor's DMOV). It runs after the whole OUT/FLNK/
    /// process-action tail, when every PP target the cycle drove has joined
    /// the wait-set. The RPRO restart between them is [`Self::rpro_tail`].
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn end_process_cycle(
        &self,
        name: &[u8],
        guard: &mut DataGuard<'_>,
        mut exit: PactExit,
        rest: Option<FwdLinkRest>,
    ) {
        if rest.is_some() {
            let inst = guard.hold();
            inst.common.putf = false;
            // The usual cycle has neither, and never enters the frame the
            // leave needs. A [`Self::process_get_notify`] from inside the
            // cycle queues with no set in the slot.
            if inst.notify_set().is_some() || inst.has_notify_restart() {
                exit = exit.merge(Self::complete_put_notify(inst));
            }
        }
        guard.release();
        self.apply_pact_exit(name, exit);
    }

    /// The leave of [`Self::end_process_cycle`]. A record whose device took
    /// the write async
    /// ([`Record::is_put_complete`](crate::server::record::Record::is_put_complete))
    /// stays in the set for the pass that completes it.
    #[inline(never)]
    fn complete_put_notify(inst: &mut RecordInstance) -> PactExit {
        if inst.record.is_put_complete() {
            inst.leave_notify()
        } else {
            inst.pact_exit_without_release()
        }
    }

    /// C `recGblFwdLink(precord)` outside a process, as swait's
    /// `notifyCallback` (`swaitRecord.c:378-386`) and throttle's `valuePut`
    /// (`throttleRecord.c:578`) call it: the forward link, the RPRO restart,
    /// the PUTF clear and the put-notify completion with its restart check.
    fn rec_gbl_fwd_link_in(&self, name: &[u8], rec: InFrame<'_>, visited: &mut ProcStack) {
        let rest = self.run_forward_link_tail(name, rec, visited);
        let exit = rec.read().pact_exit_without_release();
        self.end_process_cycle(name, &mut DataGuard::new(rec), exit, rest);
    }

    /// C `restartCheck` (`dbNotify.c:149-170`), reached from
    /// `dbNotifyCompletion` (`:445-475`) via `recGblFwdLink` (`recGbl.c:295`)
    /// at the tail of the cycle that released the record.
    ///
    /// **The single owner of the restart-list drain.** Every cycle end routes
    /// through it — including cycles that released no PACT, because a notify
    /// queued behind an in-flight wait-set on an idle record is freed by
    /// [`Self::end_process_cycle`]'s leave, not by a PACT release.
    ///
    /// Queued, not recursed — the same `scanOnce` shape as the RPRO restart.
    /// The pop itself happens inside `restart_next_notify_put`, under the
    /// record's advisory write gate, so a client put racing this spawn cannot
    /// take the record between the pop and the replay and thereby overtake a
    /// notify that has been waiting longer.
    #[cfg_attr(not(debug_assertions), inline(always))]
    pub(super) fn apply_pact_exit(&self, name: &[u8], exit: PactExit) {
        // NO record lock here, deliberately. This runs from cycle tails and
        // from a `Drop` that can fire while a `rec.write()` guard is still
        // alive in the same scope; parking_lot is not reentrant, so a read
        // here would deadlock on drop order. The bit was minted under the
        // releasing site's own lock instead — see `PactExit`.
        if exit.restart_pending() {
            self.spawn_notify_restart(name);
        }
    }

    /// C `dbNotifyCancel` past its wait list (`dbNotify.c:411-434`): `restartCheck`
    /// for every record `set` was on. The set holds none of them any more
    /// ([`NotifyWaitSet::is_live`]), so nothing is taken out of a slot here and
    /// no record is locked: any thread may cancel, whatever it holds.
    pub(super) fn cancel_notify(&self, set: &NotifyWaitSet) {
        for name in set.joined_records() {
            self.spawn_notify_restart(&name);
        }
    }

    #[cold]
    #[inline(never)]
    fn spawn_notify_restart(&self, name: &[u8]) {
        let db = self.clone();
        let put_name = RecordName::from(name);
        // C pins every put-notify callback to the low band —
        // `callbackSetPriority(priorityLow, &pnotifyPvt->callback)`
        // (`dbNotify.c:131`) — regardless of the record's PRIO.
        self.spawn_callback(crate::runtime::task::CallbackPriority::Low, async move {
            db.restart_next_notify_put(&put_name).await;
        });
    }

    /// Forward-link / CP / RPRO tail for the simulation-mode path.
    ///
    /// C `aiRecord.c:151-168`: a record in SIMM mode handles the value
    /// inside `readValue()`, then `process()` still runs `monitor` +
    /// `recGblFwdLink(prec)`. The simulation path in
    /// `process_record_with_links_inner` does its own monitor posting,
    /// so this drives the forward-link / CP / RPRO tail that
    /// `recGblFwdLink` would. The call (with its PUTF) is resolved
    /// fresh from the record (a simulated cycle does not change FLNK,
    /// and SIOL reads/writes do not carry a foreign PUTF into the
    /// chain); its rest, if made, is returned for the cycle end.
    fn run_forward_link_tail(
        &self,
        name: &[u8],
        rec: InFrame<'_>,
        visited: &mut ProcStack,
    ) -> Option<FwdLinkRest> {
        let call = rec.read().fwd_link();
        let plan = rec.process_plan();
        let mut guard = DataGuard::new(rec);
        self.run_forward_link_tail_with_putf(name, &mut guard, call, TailCtx { plan }, visited);
        call.map(|call| call.rest)
    }

    /// Steps 4.55 - 7 of the process chain: event-record posting, generic OUTA..OUTP links, FLNK forward
    /// link, and RPRO reprocess. Shared by the
    /// main process path and the simulation-mode path so both run the
    /// identical `recGblFwdLink` equivalent.
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn run_forward_link_tail_with_putf(
        &self,
        name: &[u8],
        guard: &mut DataGuard<'_>,
        call: Option<FwdLink>,
        src: TailCtx<'_>,
        visited: &mut ProcStack,
    ) {
        let rec = guard.rec;
        // 4.55. event record: post the named software event.
        if src.plan.posts_software_event {
            guard.release();
            self.dispatch_event_record(rec, visited.puts());
        }

        // The generic multi-output OUT writes (scalcout / acalcout OUT->OVAL)
        // are NOT part of this tail: C performs a record's output writes inside
        // `process()` BEFORE `monitor()` commits the cycle's alarm, so they run
        // pre-commit in `dispatch_multi_output_values` (see R14-62). This tail
        // is C's `recGblFwdLink` equivalent only, and a record that withheld
        // the call runs none of it.
        let Some(FwdLink { flnk, rest }) = call else {
            return;
        };

        // 5. FLNK — C `dbScanFwdLink` → `dbScanPassive` → `processTarget`,
        // through the single owner that holds the Passive gate.
        // 5b. An external FLNK goes out through the link
        // set's `scanForward` (pvalink `pvaScanForward`) instead — a
        // process-only trigger of the remote target. Both halves come from the
        // one resolution `RecordInstance::fwd_link` made under the
        // monitor segment's guard, so the tail re-reads nothing.
        if !matches!(flnk, ForwardTarget::None) {
            guard.release();
            self.scan_forward_target(rec, &flnk, visited);
        }

        // 7. RPRO: if reprocess requested, clear flag and queue a
        // fresh process pass.
        //
        // C `recGblFwdLink` (recGbl.c:296-300) consumes RPRO via
        // `scanOnce(pdbc)` — the record is QUEUED on the scanOnce ring
        // buffer and reprocessed in a separate pass with a fresh lock
        // cycle AFTER the current process chain fully unwinds. It does
        // NOT recurse inline within the current link chain.
        //
        // Spawning a detached task is the Rust equivalent of the
        // scanOnce queue: the reprocess runs on its own task, so it must
        // carry its own `visited` — the current
        // chain's set is a `&mut` local to that stack and cannot be
        // shared. That is now the ONLY reason for the fresh set. It used
        // to be doing double duty as an escape hatch from the cycle
        // guard, which over-blocked; the guard is frame-scoped now
        // ([`Self::run_process_frame`]), so there is nothing to escape.
        self.rpro_tail(name, guard, rest);
    }

    /// Step 7 of [`Self::run_forward_link_tail_with_putf`]: C `recGblFwdLink`'s
    /// RPRO restart (`recGbl.c:297-300`), for a cycle that made the call.
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn rpro_tail(&self, name: &[u8], guard: &mut DataGuard<'_>, _: FwdLinkRest) {
        let needs_rpro = {
            let instance = guard.hold();
            if instance.common.rpro != 0 {
                instance.common.rpro = 0;
                true
            } else {
                false
            }
        };
        if needs_rpro {
            self.scan_once_for_rpro(name, guard.rec);
        }
    }

    fn scan_once_for_rpro(&self, name: &[u8], rec: InFrame<'_>) {
        let puts = rec.unframed().came_with.puts();
        if let Some((_, cell)) = self.lookup_record(name) {
            self.scan_once_behind(&cell, puts);
        }
    }

    /// C `dbScanFwdLink` on what [`RecordInstance::fwd_link`] resolved.
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn scan_forward_target(
        &self,
        rec: InFrame<'_>,
        flnk: &crate::server::record::record_instance::ForwardTarget,
        visited: &mut ProcStack,
    ) {
        match *flnk {
            crate::server::record::record_instance::ForwardTarget::Db {
                target,
                putf,
                notify,
            } => self.scan_forward_db(rec, target, putf, notify, visited),
            crate::server::record::record_instance::ForwardTarget::External => {
                visited.stage(Some(rec.unframed()), |chain| {
                    self.scan_forward_external(rec, ForwardLink::Flnk, chain)
                });
            }
            crate::server::record::record_instance::ForwardTarget::None => {}
        }
    }

    /// C `dbDbScanFwdLink` → `dbScanPassive` → `processTarget` on a bound
    /// target: the cell comes off the record table, and the source's
    /// wait-set is read here, as `processTarget` reads `psrc->ppn` — a share
    /// of it is taken only by a source that has one.
    pub(super) fn scan_forward_db(
        &self,
        rec: InFrame<'_>,
        target: super::RecordIdx,
        putf: bool,
        notify: bool,
        visited: &mut ProcStack,
    ) {
        let Some(target) = self.record_at(target) else {
            return;
        };
        let notify = if notify {
            rec.read().notify_set().cloned()
        } else {
            None
        };
        // `recGblFwdLink` drops `dbScanFwdLink`'s status.
        let src = super::links::TargetSrc {
            rec: Some(rec.unframed()),
            putf,
            notify: notify.as_ref(),
        };
        let _ = self.process_target_at(
            src,
            target,
            super::links::ProcessTargetGate::ScanPassive,
            None,
            visited,
        );
    }

    /// Fire a non-DB (external) forward link — an FLNK or a
    /// fanout `LNKn`.
    ///
    /// C `recGblFwdLink` → `dbScanFwdLink` (`dbLink.c:473-478`) dispatches
    /// every FLNK uniformly through `plink->lset->scanForward`: a DB lset
    /// runs `scanOnce(target)` — handled directly by the local FLNK §5
    /// path — while the pvalink/calink lset runs `pvaScanForward`, a
    /// process-only trigger of the remote target. The DB-only `flnk_name`
    /// filter at the three `should_fire_forward_link` sites dropped every
    /// external FLNK; this is the single owner that forwards them, so the
    /// dispatch is not open-coded per site (each FLNK tail calls only
    /// this).
    ///
    /// On a non-retry, disconnected link the lset returns `Err`; pvxs
    /// raises `recGblSetSevrMsg(LINK_ALARM, INVALID_ALARM, "Disconn")` on
    /// the owning record (`pvxs/ioc/pvalink_lset.cpp:677-680`). This raises
    /// the same *pending* LINK/INVALID alarm via [`rec_gbl_set_sevr_msg`](crate::server::recgbl::rec_gbl_set_sevr_msg),
    /// promoted by the next `recGblResetAlarms` — exactly as the C late-set
    /// inside `recGblFwdLink` (after the record's own alarm/monitor stage)
    /// is.
    ///
    /// The link is read here, under the frame's shared borrow, and the lset
    /// is called under it: neither lset touches a record, and no parse is
    /// cloned for the dispatch.
    pub(super) fn scan_forward_external(
        &self,
        rec: InFrame<'_>,
        link: ForwardLink,
        chain: &mut Putting<'_>,
    ) {
        let failed = {
            let instance = rec.read();
            let (field, link) = match link {
                ForwardLink::Flnk => ("FLNK", instance.flnk()),
                ForwardLink::Row(i) => (instance.out_row_field(i), &**instance.out_row_link(i)),
            };
            let id = super::LinkId {
                rec: rec.unframed().index(),
                field,
            };
            link.external_forward()
                .is_some_and(|fwd| self.scan_forward_external_pv(id, fwd, chain).is_err())
        };
        if failed {
            let mut instance = rec.write();
            crate::server::recgbl::rec_gbl_set_sevr_msg(
                &mut instance.common,
                crate::server::recgbl::alarm_status::LINK_ALARM,
                crate::server::record::AlarmSeverity::Invalid,
                "Disconn",
            );
        }
    }

    /// One record-declared input link read — the framework's `dbGetLink`.
    ///
    /// The value goes into `target_field`; the return is C's
    /// `RTN_SUCCESS(dbGetLink(...))` and nothing finer, because C's callers have
    /// nothing finer: `dbGetLink` hands back one `long status`, and every reader
    /// of it — `motorRecord.cc:3687`, `epidRecord.c:191`, `aaoRecord.c`'s
    /// `fetchValue` — asks only whether it was zero.
    ///
    /// `true` is that zero, and it covers the reads that delivered NO value as
    /// well as the ones that did: an empty link, a CONSTANT link
    /// (`dbConstGetValue`, `dbConstLink.c:219-225`, sets `*pnRequest = 0` and
    /// returns 0), and the source class the record has no case for (C's
    /// `default:` — `dbGetLink` is never called, so `status` keeps the 0 it was
    /// initialised with). `false` is the non-zero status: a dead DB target, a
    /// disconnected CA link, a value the target field rejects.
    ///
    /// Returning `Option<bool>` here — "nothing attempted" apart from "no
    /// value" — invited [`Self::execute_read_db_links`] to report only
    /// `Some(true)` as resolved, which made a CONSTANT link indistinguishable
    /// from a failed one to every record reading that report. A motor with a
    /// constant `RDBL` stopped its own axis (`motorRecord.cc:3690-3697`) on a
    /// read C calls successful. The multi-input fetch loop, reading the same
    /// links on the same records, always used C's rule.
    ///
    /// On the `false` side C `dbGetLink` (`dbLink.c:316-321`) runs
    /// `setLinkAlarm(plink)`, i.e. `recGblSetSevrMsg(precord, LINK_ALARM,
    /// INVALID_ALARM, "%s", dbLinkFieldName(plink))` — so the failure raises
    /// LINK/INVALID carrying the link's field name as the AMSG, right here, as
    /// an effect of the read itself. Every caller inherits it; none can forget
    /// it.
    ///
    /// A HEALTHY read is the other half of the same C function: `dbDbGetValue`
    /// ends with `recGblInheritSevrMsg` (`dbDbLink.c:228-232`), so an
    /// `field(INP,"SRC MS")` on a compress / aao-DOL / epid link raises the
    /// READER to the source's severity. That inheritance runs here too, through
    /// `input_link_inheritance` — the same owner the multi-input
    /// fetch uses.
    ///
    /// The DBR class of the read is the RECORD's
    /// ([`Record::input_link_request`](crate::server::record::Record::input_link_request), C's `dbGetLink` `dbrType` argument),
    /// resolved from the SOURCE's metadata by the same owner the OUT side uses
    /// ([`Self::resolve_out_target`]): a record that switches on the source's
    /// DBF class (sseq `DOLn`, `sseqRecord.c:640-705`) gets the value C's
    /// `dbGetLink` would deliver — an `ENUM`/`MENU` source's LABEL, a `CHAR`
    /// array's bytes — instead of a native value it would have to guess at.
    /// `None` from the record is C's `default: break`: no read, no alarm.
    fn read_db_link_into_field(
        &self,
        rec: InFrame<'_>,
        link_field: &'static str,
        target_field: &'static str,
        visited: &mut ProcStack,
    ) -> bool {
        let (value, inheritance) = match self.fetch_input_link(rec, link_field, visited) {
            InputFetch::Value(value, inheritance) => (value, inheritance),
            InputFetch::Failed => return false,
            // C `dbConstGetValue`: SUCCESS with nothing written. The target
            // field keeps what it holds (a client's `caput SELN 5` survives a
            // `field(SELL,"3")`), no LINK alarm is raised, and the link did NOT
            // deliver. The constant reached the record once, at init, via
            // `rec_gbl_init_constant_links`. Status 0 all the same, so the
            // record is told the read SUCCEEDED — C's `dbGetLink` on a constant
            // returns 0, and `motorRecord.cc:3690` stops the axis on non-zero.
            InputFetch::Nothing => return true,
        };
        let mut instance = rec.write();
        // A value the target field REJECTS is a failed read, not a
        // silent no-op: C `dbGetLink`'s conversion failure comes back as
        // a non-zero status and takes the `setLinkAlarm` path
        // (`dbLink.c:316-321`) exactly like a dead target. Discarding it
        // left the target field holding its previous value with no
        // alarm to say so.
        let stored = instance
            .record
            .put_field_internal(target_field, value)
            .is_ok();
        if !stored {
            crate::server::recgbl::rec_gbl_set_link_alarm(&mut instance.common, link_field);
            return false;
        }
        if let Some((ms, alarm)) = inheritance {
            super::links::inherit_sevr_msg(&mut instance.common, ms, &alarm);
        }
        // sseq's `processCallback` posts each read as it lands
        // (sseqRecord.c:668-681), under the alarm the record still holds.
        super::field_io::emit_cycle_posts(&mut instance);
        true
    }

    /// The read half of [`Self::read_db_link_into_field`], shared with
    /// [`ProcessAction::GetLink`](crate::server::record::ProcessAction::GetLink).
    fn fetch_input_link(
        &self,
        rec: InFrame<'_>,
        link_field: &'static str,
        visited: &mut ProcStack,
    ) -> InputFetch {
        // The instance's parsed link for this field, parsed once per put.
        // An empty link IS a CONSTANT link in C (`dbConstLink.c`'s lset with a
        // NULL string), and `dbConstGetValue` returns 0 for it.
        let parsed = rec.read().record_link(link_field).clone();
        if matches!(*parsed, crate::server::record::ParsedLink::None) {
            return InputFetch::Nothing;
        }
        // The source's DBF class + element count (C `dbGetLinkDBFtype` /
        // `dbGetNelements` — the same lset accessors the OUT side asks of a
        // destination), resolved with NO record lock held: a self-referencing
        // link would otherwise re-enter this record's own gate.
        // C's `default:` arm — the record's switch has no case for this link,
        // so `dbGetLink` is never called: nothing is attempted, the untouched
        // `status` raises no link alarm, and it is still zero.
        let Some(read_as) = self.input_link_read_as(rec, link_field, &parsed) else {
            return InputFetch::Nothing;
        };
        use crate::server::recgbl::simm::LinkFetch;
        // One read for both halves — see
        // `PvDatabase::read_link_value_and_alarm_at_source`.
        let (fetch, source_alarm, left) = self.read_link_value_as_with_alarm(
            Some(rec),
            &parsed,
            read_as,
            ReadDest::Frame(rec, link_field),
            visited,
        );
        if let Some(left) = left {
            land_failed_read(rec, link_field, *left);
        }
        match fetch {
            LinkFetch::NoData => InputFetch::Nothing,
            // C `dbDbGetValue` tail (dbDbLink.c:228-232): a healthy read
            // folds the SOURCE's committed alarm into the READER per the
            // link's MS class. The source has already been processed above
            // (a PP link), so its alarm is the one this cycle sees.
            LinkFetch::Value(value) => InputFetch::Value(
                value,
                self.input_link_inheritance(rec, &parsed, source_alarm),
            ),
            LinkFetch::Failed => {
                self.db_get_link_failed(rec, link_field, &parsed);
                InputFetch::Failed
            }
        }
    }

    /// Execute one [`ProcessAction::GetLink`](crate::server::record::ProcessAction::GetLink)
    /// or a [`ProcessAction::ReadDbLink`](crate::server::record::ProcessAction::ReadDbLink)
    /// outside the pre-process stage, and hand the record its outcome through
    /// [`Record::link_read_result`](crate::server::record::Record::link_read_result).
    /// Returns the actions the record answered with.
    fn read_link_for_record(
        &self,
        rec: InFrame<'_>,
        link_field: &'static str,
        target_field: Option<&'static str>,
        visited: &mut ProcStack,
    ) -> crate::server::record::ProcessActions {
        use crate::server::record::LinkRead;
        let read = match target_field {
            Some(target_field) => {
                if self.read_db_link_into_field(rec, link_field, target_field, visited) {
                    LinkRead::Succeeded
                } else {
                    LinkRead::Failed
                }
            }
            None => match self.fetch_input_link(rec, link_field, visited) {
                InputFetch::Failed => LinkRead::Failed,
                InputFetch::Nothing => LinkRead::Succeeded,
                InputFetch::Value(value, inheritance) => {
                    if let Some((ms, alarm)) = inheritance {
                        super::links::inherit_sevr_msg(&mut rec.write().common, ms, &alarm);
                    }
                    LinkRead::Value(value)
                }
            },
        };
        let more = rec.write().record.link_read_result(link_field, read);
        // What the record posted deciding on the read (throttle's `VAL`,
        // `throttleRecord.c:637`) goes out as the read's own posts do.
        super::field_io::emit_cycle_posts(&mut rec.write());
        more
    }

    /// What a [`CycleHooks::HAND_POSTED`] `process()` marked, posted ahead of
    /// `monitor()`, and for a [`CycleHooks::HAND_POSTED_OWN_STAMP`] type what
    /// remains of a `valuePut` the cycle ran: `recGblFwdLink` (`:578`), then
    /// the tail (`throttleRecord.c:602-612`).
    #[inline(never)]
    fn drain_cycle_marks(&self, rec: InFrame<'_>, visited: &mut ProcStack) {
        super::field_io::emit_cycle_posts(&mut rec.write());
        if rec.process_plan().hooks.stamps_at_own_reset() {
            let call = rec.read().fwd_link();
            if let Some(call) = call {
                self.scan_forward_target(rec, &call.flnk, visited);
            }
            self.post_value_put_tail(rec, visited);
        }
    }

    /// Execute the ReadDbLink actions of a stage, and report which
    /// `link_field`s C would call a SUCCESSFUL `dbGetLink` — see
    /// [`Self::read_db_link_into_field`], which owns the read (and its
    /// LINK/INVALID alarm on failure).
    ///
    /// One list, one meaning: the multi-input fetch loop feeds the same
    /// `set_resolved_input_links` report on the same predicate
    /// ([`LinkFetch::is_ok`](crate::server::recgbl::simm::LinkFetch::is_ok), C's
    /// `status == 0`), so a record deriving "this link failed" from absence gets
    /// the same answer whichever path read it.
    fn execute_read_db_links(
        &self,
        record_name: &[u8],
        rec: InFrame<'_>,
        actions: &[crate::server::record::ProcessAction],
        visited: &mut ProcStack,
    ) -> Vec<&'static str> {
        use crate::server::record::ProcessAction;
        let mut resolved = Vec::new();
        for action in actions {
            match action {
                ProcessAction::ReadDbLink {
                    link_field,
                    target_field,
                } => {
                    if self.read_db_link_into_field(rec, link_field, target_field, visited) {
                        resolved.push(*link_field);
                    }
                }
                // The OUT-link twin: resolve the target's class and hand it to
                // the record, so its `process()` can branch on it (C's
                // `checkLinks`-cached `lnk_field_type`).
                ProcessAction::ResolveOutTarget { link_field } => {
                    self.resolve_out_target_into_record(rec, link_field);
                }
                ProcessAction::GetLink { link_field } => {
                    let more = self.read_link_for_record(rec, link_field, None, visited);
                    self.execute_process_actions_in(record_name, rec, more, visited);
                }
                _ => {}
            }
        }
        resolved
    }

    /// Resolve one OUT link's TARGET and hand it to the record ahead of
    /// `process()` — [`ProcessAction::ResolveOutTarget`](crate::server::record::ProcessAction::ResolveOutTarget).
    ///
    /// The record's own stored link is the input, so an empty/constant `LNKn`
    /// resolves to [`OutTarget::UNRESOLVED`](crate::server::record::OutTarget::UNRESOLVED) and the record sees "no target",
    /// which is the answer C's `default:` arm acts on.
    fn resolve_out_target_into_record(&self, rec: InFrame<'_>, link_field: &'static str) {
        let parsed = rec.read().stored_link_shared(link_field).cloned();
        let target = self.resolve_out_target(
            parsed
                .as_deref()
                .unwrap_or(&crate::server::record::ParsedLink::None),
        );
        rec.write()
            .record
            .set_resolved_out_target(link_field, target);
    }

    /// A record's `WriteDbLink`, C `dbPutLink` on `link_field`: its status and
    /// the actions the record answers it with, the caller's to run next.
    /// `returned` takes the status on a [`ProcessStatusRule::status_links`]
    /// link. `done` is C `dbCaPutLinkCallback`: the set the put's completion
    /// leaves, in place of the record's put-notify. A `value` of `None` is
    /// the record's to give, by the target's type.
    ///
    /// [`ProcessStatusRule::status_links`]: crate::server::record::ProcessStatusRule::status_links
    fn write_db_link_action(
        &self,
        rec: InFrame<'_>,
        link_field: &'static str,
        value: Option<EpicsValue>,
        done: Option<&Arc<NotifyWaitSet>>,
        visited: &mut ProcStack,
        returned: &mut DbResult,
    ) -> (DbResult, crate::server::record::ProcessActions) {
        let (value, status) = match value {
            Some(value) => {
                let status = self.put_stored_link(rec, link_field, &value, done, visited);
                (value, status)
            }
            None => self.put_stored_link_by_target(rec, link_field, visited),
        };
        // The record-owned half of the put's outcome. The alarm
        // half was already raised by `write_out_link_value`; this
        // is what lets a record keep a C-truthful status field
        // (throttle STS) instead of committing its own intent.
        let more = {
            let mut inst = rec.write();
            let inst = &mut *inst;
            inst.record
                .set_out_link_write_status(link_field, &value, status, &mut inst.dpvt)
        };
        Self::fold_status(rec, link_field, status, returned);
        (status, more)
    }

    /// C `dbPutLink` on the link `link_field` of `rec` stores. `done` is as
    /// [`Self::write_db_link_action`]'s.
    fn put_stored_link(
        &self,
        rec: InFrame<'_>,
        link_field: &'static str,
        value: &EpicsValue,
        done: Option<&Arc<NotifyWaitSet>>,
        visited: &mut ProcStack,
    ) -> DbResult {
        // The stored link and the source PUTF for processTarget propagation.
        let (parsed, src_putf, src_notify) = {
            let instance = rec.read();
            let link = instance
                .stored_link_shared(link_field)
                .filter(|l| !matches!(***l, crate::server::record::ParsedLink::None))
                .cloned();
            debug_assert!(
                instance.stored_link(link_field).is_some(),
                "a put through {link_field}, which is not a link of the record"
            );
            (link, instance.common.putf, instance.notify_set().cloned())
        };
        let Some(parsed) = parsed else {
            // No link, no put to fail: C's is an empty CONSTANT link, whose
            // `dbConstPutValue` answers 0.
            return Ok(());
        };
        // The put goes to a DB *or* an external CA / pva link: a record's
        // OUT-link field (sseq `LNKn`, throttle/scaler `COUTP`, epid
        // `TRIG`/`OUTL`) may resolve to a CA/PVA link, which C `dbPutLink`
        // routes through the link set's `putValue` identically to a DB link
        // (dbLink.c:432-446). The field is a `DBF_OUTLINK`, so its slot
        // carries the OUT modifier mask (`dbStaticLib.c:2382-2387`); a
        // removed one is `S_db_noLSET` with no alarm.
        self.write_out_link_value(
            rec,
            parsed,
            super::PutSrc::Value(value),
            super::links::OutLinkSrc {
                putf: src_putf,
                notify: done.map_or_else(
                    || super::links::OutNotify::chain(src_notify.as_ref()),
                    super::links::OutNotify::Callback,
                ),
                field: link_field,
            },
            visited,
        )
    }

    /// [`Self::put_stored_link`] of what the record gives for the target's
    /// type, and the value to report: 0 when it gives none, which is no put.
    fn put_stored_link_by_target(
        &self,
        rec: InFrame<'_>,
        link_field: &'static str,
        visited: &mut ProcStack,
    ) -> (EpicsValue, DbResult) {
        let (link, putf, notify) = {
            let instance = rec.read();
            (
                instance.stored_link_shared(link_field).cloned(),
                instance.common.putf,
                instance.notify_set().cloned(),
            )
        };
        let Some((link, src)) = link.and_then(|link| {
            let src = self.typed_out_buffer(rec, link_field, &link)?;
            Some((link, src))
        }) else {
            return (EpicsValue::Double(0.0), Ok(()));
        };
        let value = match &src {
            super::PutSrc::ByTarget(forms) => forms.untyped_value(),
            src => src.value().cloned().unwrap_or(EpicsValue::Double(0.0)),
        };
        let out = super::links::OutLinkSrc {
            putf,
            notify: super::links::OutNotify::chain(notify.as_ref()),
            field: link_field,
        };
        let status = self.write_out_link_value(rec, link, src, out, visited);
        (value, status)
    }

    /// A `dbPutLink` whose status C's `process()` keeps to return.
    fn fold_status(
        rec: InFrame<'_>,
        link_field: &'static str,
        put: DbResult,
        returned: &mut DbResult,
    ) {
        // A success is looked up only when it would clear a failure.
        if (put.is_err() || returned.is_err()) && Self::is_status_link(rec, link_field) {
            *returned = put;
        }
    }

    /// [`Self::execute_process_actions_in`] for the actions a record's
    /// `process()` makes before it returns: the status of the record's
    /// last [`ProcessStatusRule::status_links`] put, the one C's `process()`
    /// returns.
    ///
    /// [`ProcessStatusRule::status_links`]: crate::server::record::ProcessStatusRule::status_links
    fn execute_link_writes_in(
        &self,
        record_name: &[u8],
        rec: InFrame<'_>,
        actions: impl IntoIterator<Item = crate::server::record::ProcessAction>,
        visited: &mut ProcStack,
    ) -> ControlFlow<Returned, DbResult> {
        let mut status = Ok(());
        let now = self.run_process_actions(record_name, rec, actions, visited, &mut status)?;
        debug_assert!(!now, "ProcessNow of a pass that is over");
        ControlFlow::Continue(status)
    }

    /// The end of a cycle whose [`ProcessAction::WriteDbLinkOrReturn`] failed.
    /// C's `process()` returned ahead of `recGblFwdLink`: no forward link runs.
    /// Deliberate deviation: the put that drove the cycle is answered, where C
    /// leaves its callback waiting for good.
    ///
    /// [`ProcessAction::WriteDbLinkOrReturn`]: crate::server::record::ProcessAction::WriteDbLinkOrReturn
    #[cold]
    fn return_from_process(
        &self,
        name: &[u8],
        rec: InFrame<'_>,
        cycle_end: &mut CycleEndGuard<'_>,
    ) {
        let exit = cycle_end.take();
        let left = {
            let mut inst = rec.write();
            inst.common.putf = false;
            inst.leave_pact().merge(inst.leave_notify())
        };
        self.apply_pact_exit(name, exit.merge(left));
    }

    #[cold]
    fn is_status_link(rec: InFrame<'_>, link_field: &'static str) -> bool {
        let instance = rec.read();
        rec.rdes()
            .process_status(&*instance.record)
            .status_links
            .contains(&link_field)
    }

    /// Execute ProcessActions returned by a record's process() call.
    ///
    /// Actions are executed in order:
    /// - ReadDbLink: reads a linked PV value and writes it into a record field
    ///   (bypasses read-only checks via put_field_internal)
    /// - GetLink: reads a linked PV value and hands it to the record
    /// - WriteDbLink: writes a value to a linked PV
    /// - ReprocessAfter: schedules a delayed re-process via tokio::spawn
    ///
    /// Where nothing reads `process()`'s return: a failed
    /// [`ProcessAction::WriteDbLinkOrReturn`] still ends the list, as its C
    /// `return` ends the function that put.
    ///
    /// [`ProcessAction::WriteDbLinkOrReturn`]: crate::server::record::ProcessAction::WriteDbLinkOrReturn
    pub(super) fn execute_process_actions_in(
        &self,
        record_name: &[u8],
        rec: InFrame<'_>,
        actions: impl IntoIterator<Item = crate::server::record::ProcessAction>,
        visited: &mut ProcStack,
    ) {
        let done = self.run_process_actions(record_name, rec, actions, visited, &mut Ok(()));
        debug_assert!(
            !matches!(done, ControlFlow::Continue(true)),
            "ProcessNow outside a pass"
        );
    }

    /// [`Self::execute_process_actions_in`] inside a `process()` cycle:
    /// `Break` is a failed [`ProcessAction::WriteDbLinkOrReturn`], whose
    /// status `process()` returned; the actions after it do not run.
    /// `Continue` tells whether the pass owes a `ProcessAction::ProcessNow`.
    ///
    /// What the record answers an action with runs ahead of the rest of the
    /// list, from this frame: a record that makes each put from the answer to
    /// the one before (scanparm, table) costs no stack per put.
    ///
    /// [`ProcessAction::WriteDbLinkOrReturn`]: crate::server::record::ProcessAction::WriteDbLinkOrReturn
    fn run_process_actions(
        &self,
        record_name: &[u8],
        rec: InFrame<'_>,
        actions: impl IntoIterator<Item = crate::server::record::ProcessAction>,
        visited: &mut ProcStack,
        returned: &mut DbResult,
    ) -> ControlFlow<Returned, bool> {
        use crate::server::record::ProcessAction;

        let mut actions = actions.into_iter();
        let mut answers = Answers::default();
        // Set, only what the record answered the failed put with is left.
        let mut returned_from = None;
        let mut process_now = false;
        while let Some(action) = answers.next().or_else(|| match returned_from {
            None => actions.next(),
            Some(_) => None,
        }) {
            match action {
                ProcessAction::ReadDbLink {
                    link_field,
                    target_field,
                } => {
                    // The read (and the LINK/INVALID alarm a failed one raises,
                    // C `dbGetLink` -> `setLinkAlarm`) belongs to ONE owner, so
                    // an input link cannot fail silently on one stage and
                    // loudly on another.
                    answers.push(self.read_link_for_record(
                        rec,
                        link_field,
                        Some(target_field),
                        visited,
                    ));
                }
                ProcessAction::GetLink { link_field } => {
                    answers.push(self.read_link_for_record(rec, link_field, None, visited));
                }
                // A pre-process action (the record asks for the target BEFORE it
                // decides), so it is a no-op if it reaches the post-process
                // stage — the resolve here would be too late to change anything.
                ProcessAction::ResolveOutTarget { .. } => {}
                ProcessAction::WriteDbLink { link_field, value } => {
                    let (_, more) = self.write_db_link_action(
                        rec,
                        link_field,
                        Some(value),
                        None,
                        visited,
                        returned,
                    );
                    answers.push(more);
                }
                ProcessAction::WriteDbLinkByTarget { link_field } => {
                    let (_, more) =
                        self.write_db_link_action(rec, link_field, None, None, visited, returned);
                    answers.push(more);
                }
                ProcessAction::WriteDbLinkOrReturn { link_field, value } => {
                    let value = Some(value);
                    let (put, more) =
                        self.write_db_link_action(rec, link_field, value, None, visited, returned);
                    if let Err(status) = put {
                        returned_from = Some(Returned { status });
                        answers = Answers::default();
                    }
                    answers.push(more);
                }
                ProcessAction::DbPutFields(puts) => {
                    for (addr, value) in puts {
                        let held = HeldInstance::new(self, rec, visited);
                        if let FieldPut::Done(Err(e)) = held.db_put_field(&addr, value) {
                            crate::runtime::log::errlog_printf(&format!(
                                "{}: dbPutField {}.{}: {e}\n",
                                String::from_utf8_lossy(record_name),
                                addr.record,
                                addr.field_part(),
                            ));
                        }
                    }
                    answers.push(rec.write().db_put_fields_done_and_drain());
                }
                ProcessAction::DeviceCommand { command, ref args } => {
                    let _loan = LoanEnd::new(rec.unframed(), LentTo::Call);
                    let mut instance = rec.write();
                    if let Some(mut dev) = instance.device.lend(LentTo::Call) {
                        // `handle_command` runs after the process snapshot
                        // was already built/notified, so any record field
                        // it mutated needs an explicit monitor post. The
                        // returned field names are posted with DBE_VALUE,
                        // mirroring the C record's `db_post_events` calls
                        // from inside `process()` (scalerRecord.c:425-430).
                        let changed = dev
                            .handle_command(&mut *instance.record, command, args)
                            .unwrap_or_default();
                        instance.device.give_back(dev);
                        for field in changed {
                            instance.notify_field(field, crate::server::recgbl::EventMask::VALUE);
                        }
                    }
                }
                ProcessAction::DelayedCallbackAfter(delay, callback) => {
                    // C `callbackRequestDelayed` on one of the record's own
                    // callbacks (bo/busy HIGH, scaler). The body lives in
                    // `delayed_callback_fire`, not in `process()`, so only
                    // this timer can perform it.
                    self.schedule_delayed_callback(record_name, rec, delay, callback);
                }
                ProcessAction::CancelDelayedCallback(callback) => {
                    rec.read().delayed_callbacks().cancel(callback);
                }
                ProcessAction::ValuePutAfter(delay) => {
                    self.schedule_value_put(record_name, rec, delay);
                }
                ProcessAction::ReprocessAfter(delay) => {
                    // Owner-driven delayed re-entry, mirroring C
                    // `callbackRequestDelayed` dispatching to
                    // `(*prset->process)(prec)` directly (callback.c). The
                    // mint-token + delayed-fire is the single
                    // `schedule_delayed_reprocess` owner, shared with the
                    // SDLY async-simulation defer.
                    self.schedule_delayed_reprocess(record_name, rec, delay);
                }
                ProcessAction::ProcessNow => process_now = true,
                ProcessAction::ArmWatchdog => {
                    // C `wdogInit` from `special()` (histogram SDEL,
                    // histogramRecord.c:266-268). A tick that has fired still
                    // runs, and SDEL=0 leaves a pending one to fire once.
                    self.arm_watchdog_in(rec);
                }
                ProcessAction::ScanOnce => {
                    // C `scanOnce(precord)`. The `if (precord->scan)` guard C
                    // writes at every `special()` call site (scalerRecord.c:655,
                    // :667) is owned HERE: a Passive record is already processed
                    // by the put's own `pp(TRUE)` path (dbAccess.c:1265-1268), so
                    // scanning it again would double-process; a non-Passive
                    // record gets no process from the put at all, which is the
                    // whole reason C makes the call — without it the state
                    // change waits for the next periodic scan.
                    let passive = {
                        let instance = rec.read();
                        instance.common.scan == crate::server::record::ScanType::Passive
                    };
                    if !passive {
                        // Queued, not awaited: C's `scanOnce` hands the record
                        // to the scan-once thread, which takes `dbScanLock` —
                        // the process lands after the putting thread leaves
                        // `dbPutField` and releases the record gate this call is
                        // still holding.
                        self.scan_once(record_name);
                    }
                }
                ProcessAction::ConsumeRpro => {
                    let rpro = std::mem::take(&mut rec.write().common.rpro);
                    if rpro != 0 {
                        self.scan_once_for_rpro(record_name, rec);
                    }
                }
                ProcessAction::WriteDbLinkNotify { link_field, value } => {
                    // Minted before the put, which may complete inside it.
                    let token = Self::mint_async_token_in(record_name, rec);
                    let (waitset, completion) = Self::new_put_notify();
                    let (_, more) = self.write_db_link_action(
                        rec,
                        link_field,
                        Some(value),
                        Some(&waitset),
                        visited,
                        returned,
                    );
                    waitset.leave();
                    // A record that waits for nothing is left unarmed: a
                    // re-entry already on its way outruns a cancel.
                    let waits = !more
                        .iter()
                        .any(|a| matches!(a, ProcessAction::CancelReprocess));
                    if waits {
                        self.reprocess_on_notify(token, completion);
                    }
                    answers.push(more);
                }
                ProcessAction::WriteDbLinkCallback {
                    link_field,
                    value,
                    done,
                } => {
                    let done = done.wait_set();
                    let (_, more) = self.write_db_link_action(
                        rec,
                        link_field,
                        Some(value),
                        Some(done),
                        visited,
                        returned,
                    );
                    done.leave();
                    answers.push(more);
                }
                ProcessAction::CancelReprocess => {
                    // C `callbackCancelDelayed` for `sseq` ABORT: advance the
                    // record's re-entry generation so any pending DLYn timer
                    // or WAITn notify re-entry becomes a structural no-op (the
                    // AsyncToken gate), with no runtime is-aborted check on
                    // the re-entry path.
                    rec.read()
                        .reprocess_generation
                        .fetch_add(1, Ordering::AcqRel);
                }
                ProcessAction::CheckLinks => {
                    self.check_links_in_cycle(record_name, &mut rec.write());
                }
                ProcessAction::PostAfterEpilogue(marks) => {
                    super::field_io::post_cycle_marks(&mut rec.write(), marks);
                }
                ProcessAction::PutAfterEpilogue { field, value } => {
                    let mut inst = rec.write();
                    let reset = inst.take_alarm_reset();
                    inst.put_after_epilogue(field, value, reset);
                }
                ProcessAction::PutInLinkStage { field, value, post } => {
                    rec.write().put_in_link_stage(field, value, post);
                }
                ProcessAction::Trace { prefix, suffix } => {
                    crate::stdout_println!(
                        "{prefix}{}{suffix}",
                        String::from_utf8_lossy(record_name)
                    );
                }
            }
        }
        match returned_from {
            Some(returned_from) => ControlFlow::Break(returned_from),
            None => ControlFlow::Continue(process_now),
        }
    }

    /// Complete an asynchronous record's post-process steps.
    /// Call after device support signals completion (clears PACT, runs alarms, snapshot, OUT, FLNK).
    ///
    /// # The completion RE-TAKES the gate
    ///
    /// This is the other half of C's async-device shape. `dbProcess` released
    /// `dbScanLock` when it set `pact` and returned; the completion runs on the
    /// callback task, which takes the record's lock again for the epilogue —
    /// C `callback.c:379-388` `ProcessCallback`:
    ///
    /// ```c
    /// dbScanLock(pRec);
    /// (*pRec->rset->process)(pRec);
    /// dbScanUnlock(pRec);
    /// ```
    ///
    /// So the epilogue below — alarm commit, snapshot, OUT writes, FLNK — runs
    /// under the SAME exclusion as the cycle that started it, and a put that
    /// arrived during the async window has either already been serialised
    /// ahead of it or waits behind it. Every caller reaches this from a
    /// completion task holding no gate (a [`DeviceDone`]'s
    /// callback band, the seq DLYn chain, the tests); nothing calls it with the gate
    /// held, which would dead-lock on the non-reentrant gate.
    pub fn complete_async_record<'a>(
        &'a self,
        name: &'a (impl AsRef<[u8]> + ?Sized),
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = CaResult<()>> + Send + 'a>> {
        let name = name.as_ref();
        Box::pin(async move { self.complete_async_write(name) })
    }

    /// [`Self::complete_async_record`] on the calling thread: a
    /// [`DeviceDone`]'s callback band runs it.
    fn complete_async_write(&self, name: &[u8]) -> CaResult<()> {
        // Alias-aware entry — same pattern as
        // `process_record_with_links_inner`. `name` may arrive as an alias
        // from an async device-support callback that captured the original
        // record name; normalise to canonical so the gate below, the
        // `visited` cycle set, and downstream FLNK/OUT dispatches all see
        // the same canonical name.
        //
        // Resolved HERE and not in the body, because the gate wants the
        // record: `lock_instance` reaches the lock set through the
        // record's own cell, where `lock_record(name)` would repeat this
        // very lookup by hand.
        let (canonical, rec) = match self.lookup_record(name) {
            Some(found) => found,
            // Nothing registered under the name. An alias whose target has
            // gone has always reported the TARGET as missing.
            None => {
                let missing = self.resolve_alias(name).map_or_else(
                    || String::from_utf8_lossy(name).into_owned(),
                    |t| t.to_string(),
                );
                return Err(CaError::ChannelNotFound(missing));
            }
        };
        let record_gate = FrameGate::Taken(self.lock_instance(&rec));
        let mut visited = ProcStack::new();
        self.complete_async_record_inner(canonical, record_gate.frame(&rec), &mut visited)
    }

    /// The pass the callback of a put through OUT runs: the record's
    /// `process()`, on whatever PACT has become since.
    fn complete_async_put(&self, name: &[u8]) {
        let Some((canonical, rec)) = self.lookup_record(name) else {
            return;
        };
        let record_gate = FrameGate::Taken(self.lock_instance(&rec));
        let frame = record_gate.frame(&rec);
        let wait = frame.read().pact_wait();
        let mut visited = ProcStack::new();
        let _ = match wait {
            Some(PactWait::Output) => {
                self.complete_async_record_inner(canonical, frame, &mut visited)
            }
            // C `dbPutFieldLink` cleared PACT with the put out
            // (dbAccess.c:1194), so `process()` starts a cycle.
            None => self.run_process_frame(
                ProcessTarget::Resolved(name, &rec),
                &mut visited,
                false,
                true,
                false,
            ),
            // A cycle begun since then ends by its own wait.
            Some(PactWait::Cycle) => Ok(()),
        };
    }

    /// [`Self::complete_async_record`] for a callback body that holds the
    /// record's frame already — C's `prec->rset->process(prec)` under the
    /// `dbScanLock` that body took (`seqRecord.c:206-209`).
    pub(super) fn complete_async_in(
        &self,
        canonical: RecordName,
        rec: InFrame<'_>,
    ) -> CaResult<()> {
        self.complete_async_record_inner(canonical, rec, &mut ProcStack::new())
    }

    fn complete_async_record_inner(
        &self,
        canonical: RecordName,
        rec: InFrame<'_>,
        visited: &mut ProcStack,
    ) -> CaResult<()> {
        // Seed the cycle guard with this record's own name — mirrors
        // the synchronous main path ([`Self::run_process_frame`] does
        // `visited.insert(name)` before the body). Without this
        // the async-completion FLNK / OUT / CP dispatch can re-enter
        // the just-completed record: an async FLNK chain that loops
        // back (A async -> completes -> FLNK -> B -> FLNK -> A) would
        // re-process A unbounded, because PACT is cleared below before
        // the FLNK dispatch and nothing else blocks the re-entry.
        //
        // This is a frame like any other, so it owes the same unwind at the
        // tail — see the invariant on [`Self::run_process_frame`].
        if !visited.claim(rec.unframed()) {
            return Ok(()); // Already on this stack, skip
        }
        visited.begin_run(rec, true);
        // To the end of the function: C clears `pact` after `recGblFwdLink`,
        // `leave_pact` below runs before it.
        let _in_process = rec.unframed().hold_in_process();
        let name: &[u8] = &canonical;

        // This pass IS C's `process()` re-entry, so it runs the whole
        // `recGblGetTimeStampSimm` again — TSEL read included, before the guard.
        let stamp_point = rec.process_plan().stamp_point;
        let tsel = if stamp_point == StampPoint::AfterLinkWrites {
            super::TselStamp::Withheld
        } else {
            self.cycle_tsel(rec, visited)
        };

        let (call, pact_exit, after_write) = {
            // Phase 1 — first write guard, confined to this scope so the
            // (!Send) parking_lot guard is released before the async OUT
            // writes below. Yields the output work plus the put-notify
            // source fields those writes consume.
            let (
                out_info,
                skip_out,
                device_writes,
                sim_output,
                output_made,
                src_putf,
                src_notify,
                plan,
                stamp_after_outputs,
            ) = {
                let mut instance = rec.write();

                // UDF update before alarm evaluation (C parity — see the
                // sync process path). A NaN/undefined value keeps UDF true
                // so `recGblCheckUDF` raises UDF_ALARM this cycle.
                let plan = rec.process_plan();
                debug_assert_eq!(plan.clears_udf, instance.record.clears_udf());
                if plan.clears_udf && !plan.has_goto_continue {
                    instance.common.udf = instance.record.value_is_undefined() as u8;
                }
                // Any soft flavour: the framework owns the transfer, so there
                // is no device to take an alarm, time stamp or user tag from.
                let is_soft = instance.common.dtyp.is_soft();

                // C `process()` takes `timeLast` before `readValue` writes any
                // device time; here the device time lands just below.
                let begun = instance.common.begin_stamp();

                if !is_soft {
                    Self::take_device_time(&mut instance);
                }

                // Stamped before the alarm hooks, as the sync path is (C
                // aiRecord.c:156/164), and BEFORE the output stage — C
                // `aoRecord.c:190` stamps the record ahead of `writeValue` so a
                // downstream TSEL fetch sees this cycle's time.
                let stamp_late = if matches!(
                    stamp_point,
                    StampPoint::AfterAlarms | StampPoint::AfterLinkWrites
                ) {
                    Some(begun)
                } else {
                    instance.stamp_time_begun(begun, tsel);
                    None
                };

                // Per-record alarm hook (C `checkAlarms()`).
                {
                    let inst = &mut *instance;
                    inst.record.check_alarms(&mut inst.common);
                }

                // Evaluate alarms
                instance.evaluate_alarms();
                let stamp_after_outputs = match stamp_late {
                    Some(begun) if stamp_point == StampPoint::AfterAlarms => {
                        instance.stamp_time_begun(begun, tsel);
                        None
                    }
                    pending => pending,
                };

                // ---- Output stage. C `process()` performs the record's output
                // BEFORE `monitor()`, and `monitor()` is where `recGblResetAlarms`
                // commits the cycle's alarm — the async-completion re-entry runs
                // that same `process()` body. A failed `dbPutLink` raises
                // LINK_ALARM/INVALID inside the put (`setLinkAlarm`,
                // dbLink.c:432-446), so the commit MUST follow the writes for the
                // alarm to land in this cycle's SEVR and monitor posts.

                // IVOA check — on the PENDING severity, which is what C's
                // `writeValue` call site tests (`if (prec->nsev < INVALID_ALARM)`,
                // aoRecord.c:196).
                let nsev = instance.common.nsev;
                let skip_out = ivoa_skips_output(&mut instance, nsev, false);
                // C's second `writeValue`, on a cycle that drives the output:
                // its SIMM switch, then on NO the device's completing call and
                // the alarm it raises there.
                let sim_switch = match rec.process_plan().simm {
                    Some(simm) if simm.pact_pass_simulates && !skip_out => {
                        pact_pass_sim_switch(&mut instance, &simm)
                    }
                    _ => SimSwitch::No,
                };
                let device_writes = !skip_out && matches!(sim_switch, SimSwitch::No);
                if device_writes {
                    let inst = &mut *instance;
                    if let Some(dev) = inst.device.here_mut() {
                        dev.async_write_completed_common(&mut *inst.record, &mut inst.common);
                    }
                    apply_device_alarm(&mut instance, is_soft);
                }
                let sim_output = match sim_switch {
                    SimSwitch::Simulate(arm) => Some((arm.siol, arm.raw_mode)),
                    _ => None,
                };

                // The cycle's write went out before the wait this pass ends,
                // so nothing here puts through OUT again, and C `execOutput`
                // posted OEVT with it (calcoutRecord.c:613-650).
                let output_made = instance.pact_wait() == Some(PactWait::Output);

                let can_dev_write = rec.process_plan().can_device_write;
                // Same single owner of the DTYP -> soft dset mapping as the
                // synchronous OUT stage (`RecordInstance::soft_output_value`).
                let soft_out = instance.has_soft_output();
                let record_should_output = instance.should_output();
                // A `devXxxSoftCallback` write on a PACT pass returns 0 and
                // puts nothing (`devAoSoftCallback.c:44-45`).
                let soft_callback = instance.common.dtyp.soft()
                    == Some(crate::server::device_support::SoftDtyp::Async);
                let out_value = if !device_writes || output_made || soft_callback {
                    None
                } else if !can_dev_write {
                    // Non-output records (scalcout, etc.) with soft OUT link
                    // (DB or external CA / pva).
                    if record_should_output && instance.parsed_out.is_writable_out_link() {
                        super::PutSrc::of_output(rec, &instance, false)
                    } else {
                        None
                    }
                } else if soft_out {
                    if instance.parsed_out.is_writable_out_link() {
                        super::PutSrc::of_output(rec, &instance, true)
                    } else {
                        None
                    }
                } else {
                    // Non-soft output: the async device write already completed
                    // (that's why we're in complete_async_record). Don't re-do
                    // write_begin -- it would start another async cycle.
                    None
                };
                let out_info = super::links::OutLinkWrite::capture(
                    out_value,
                    &mut instance.parsed_out,
                    self,
                    rec.set(),
                );

                // PUTF / put-notify wait-set, captured here and returned so
                // the OUT writes run with NO record guard held (a self /
                // cyclic OUT link would dead-lock on the non-reentrant gate);
                // a fresh guard is re-taken below for the commit.
                let src_putf = instance.common.putf;
                let src_notify = instance.notify_set().cloned();
                (
                    out_info,
                    skip_out,
                    device_writes,
                    sim_output,
                    output_made,
                    src_putf,
                    src_notify,
                    rec.process_plan(),
                    stamp_after_outputs,
                )
            };

            // Phase 2 — async OUT writes, no record guard held.
            let src = super::links::OutLinkSrc {
                putf: src_putf,
                notify: super::links::OutNotify::chain(src_notify.as_ref()),
                field: "OUT",
            };
            // The completing pass's status reaches nobody: the put that started
            // the cycle was answered when the record went PACT.
            if let Some((out, out_val)) = out_info {
                let _ = self.write_out(rec, out, out_val, src, visited);
            }
            if let Some((siol, raw_mode)) = &sim_output {
                let _ = self.write_simulated_output_siol(rec, siol, *raw_mode, src, visited);
            }
            // Same `conditional_write` epilogue as the synchronous stage. C
            // runs it on the async device's first pass as well (the record
            // returns at `longoutRecord.c:187` only AFTER `writeValue`), and
            // the port's first pass returns from `write_begin` before this
            // point — so an async longout latched on no pass at all.
            if device_writes {
                rec.write().record.after_output_decision();
            }
            let waits =
                self.dispatch_multi_output_values(rec, src, skip_out || output_made, plan, visited);
            if plan.posts_output_event && !skip_out && !output_made {
                self.post_output_event(&rec.read(), visited);
            }
            if waits {
                return Ok(());
            }
            let stamp_after_outputs =
                stamp_after_outputs.map(|begun| (begun, self.cycle_tsel(rec, visited)));

            // Phase 3 — fresh write guard for the alarm commit + monitor tail.
            let mut instance = rec.write();
            if let Some((begun, tsel)) = stamp_after_outputs {
                instance.stamp_time_begun(begun, tsel);
            }

            // This pass runs C's code past `writeValue` (`boRecord.c:257`), so
            // the record answers from the VAL it holds now — a put during the
            // PACT window included.
            let after_write = if plan.acts_after_write {
                instance.record.after_write_actions()
            } else {
                crate::server::record::ProcessActions::new()
            };

            // C `monitor()` with its opening `recGblResetAlarms` — after every
            // output.
            let mut cycle_snapshot = crate::server::record::ProcessSnapshot::new();
            let cycle_alarm_posts = instance.monitor_cycle(&mut cycle_snapshot);

            // Clear PACT. The release hands back the put-notify parked on this
            // window; it is carried to the tail below (C `recGblFwdLink` →
            // `dbNotifyCompletion`), never replayed here — the OUT/FLNK chain
            // this cycle still owes has not run yet.
            let pact_exit = instance.leave_pact();

            // Put-notify completion is NOT fired here. The async device
            // round-trip has finished, but the OUT/FLNK/process-action
            // tail it drives (below) may itself reach an async target;
            // firing now would report WRITE_NOTIFY done while that chain
            // still runs. The originating record `leave`s the wait-set at
            // the END of this function, after every PP target it drives
            // has joined. See `end_process_cycle` at the tail.

            let call = instance.fwd_link();

            // Notify subscribers, still under this segment's own guard.
            publish_cycle(&mut instance, &cycle_snapshot, cycle_alarm_posts);

            // The FLNK's PUTF rides in `call` and its put-notify wait-set
            // is read at dispatch (see `ForwardTarget::Db`). On the
            // async-completion path PUTF
            // was set when the put landed on the record; it (and wait-set
            // membership) must propagate through the (now-completing) FLNK
            // chain so an async target reached here also defers
            // WRITE_NOTIFY completion.
            (call, pact_exit, after_write)
        };

        // The record's own OUT link and its generic multi-output pairs were
        // written in the pre-commit output stage above — C `process()` runs
        // `writeValue` before `monitor()`, and a failed `dbPutLink` must be
        // able to raise LINK_ALARM into the alarm this cycle commits
        // (dbLink.c:432-446). Only the fanout/seq dispatch and the FLNK tail
        // remain here.

        let plan = rec.process_plan();
        // event record: post the named software event.
        if plan.posts_software_event {
            self.dispatch_event_record(rec, visited.puts());
        }

        // FLNK — the async-completion tail's copy of the same C path, through
        // the same single owner (C `dbScanFwdLink` → `dbScanPassive` →
        // `processTarget`).
        // Both halves of the FLNK come from the one resolution
        // `RecordInstance::fwd_link` made under the monitor segment's
        // guard, exactly as on the synchronous tail (C `dbScanFwdLink` →
        // `dbScanPassive` for a DB target, → lset `scanForward` for an
        // external one).
        if let Some(call) = call {
            self.scan_forward_target(rec, &call.flnk, visited);
        }

        // After the FLNK, as on the synchronous tail.
        if !after_write.is_empty() {
            self.execute_process_actions_in(name, rec, after_write, visited);
        }

        // The rest of `recGblFwdLink`, on a pass that made the call: the
        // RPRO restart, the PUTF clear and the put-notify leave. The full
        // OUT/FLNK/process-action tail above has run, so every PP target it
        // drove has joined the wait-set; the leave `take`s the membership,
        // so a motor re-entering `complete_async_record_inner` over several
        // device cycles leaves exactly once. A pass that withheld the call
        // (motor short of DMOV, mca still acquiring) keeps all three for the
        // pass that makes it.
        match call {
            Some(FwdLink { rest, .. }) => {
                self.rpro_tail(name, &mut DataGuard::new(rec), rest);
                self.end_process_cycle(name, &mut DataGuard::new(rec), pact_exit, Some(rest));
            }
            None => self.apply_pact_exit(name, pact_exit),
        }

        // The unwind for the seed above: this frame is leaving the stack, so
        // its marker goes with it (C `dbDbLink.c:521-526`).
        visited.end_run(rec);
        visited.release(rec.unframed());
        Ok(())
    }

    /// Process a single CP/CPP target edge, applying the CPP passive gate.
    ///
    /// C's `CA_DBPROCESS` worker (`dbCa.c:1249-1256`) is `dbScanLock` /
    /// `db_process` / `dbScanUnlock` (epics-base a4bc0db6e), so the target
    /// takes `db_process`'s PACT split: RPRO on an active one, PUTF on an
    /// idle one, through [`super::field_io::db_process_claim`].
    fn process_one_cp_target(&self, target: &super::CpTarget, visited: &mut ProcStack) {
        let target_rec = self.lookup_record(&target.record);
        let skip = match &target_rec {
            // CPP gate (`dbCa.c:823-828`, `:958-962`, `:1032-1037`): a CPP link adds
            // `CA_DBPROCESS` only when the link-holder's SCAN is Passive. A
            // non-Passive target is reached by its own periodic/event scan, so
            // it is not dispatched here. A CP link (`passive_only == false`)
            // never takes this branch and always dispatches.
            Some((_, t)) => {
                if visited.holds(t) {
                    return;
                }
                let tg = t.read();
                target.passive_only && tg.common.scan != crate::server::record::ScanType::Passive
            }
            None => false,
        };
        if skip {
            return;
        }
        let Some((name, rec)) = &target_rec else {
            return;
        };
        // `dbScanLock` before `db_process`, given up after it (`dbCa.c:1254-1256`).
        let gate = self.lock_instance(rec);
        if super::field_io::db_process_claim(
            rec,
            gate.set(),
            super::field_io::ProcessDriver::Put(super::field_io::PutSplit::DbPutField),
        ) {
            let _ = self.process_record_with_links_recursive_at(name, rec, visited);
        } else {
            visited.comes_to(rec);
        }
    }

    /// Process the holder of the CP/CPP link `link`, whose channel a link
    /// set serves (a local record's included). Requested by the link's
    /// monitor callback, this is C `dbCa.c eventCallback` adding
    /// `CA_DBPROCESS` for a CP (or Passive CPP) link (`dbCa.c:958-962`) and
    /// the worker running `db_process(prec)` (`dbCa.c:1249-1256`) — the only
    /// trigger a CP holder has. A link removed or no longer CP/CPP processes
    /// nothing, as `dbCaRemoveLink` cancels its pending action; a link whose
    /// edge is not published yet leaves the request to its
    /// [`ExternalCpProcess::join`].
    ///
    /// A fresh `visited` set starts a new process chain —
    /// the monitor event is an independent external trigger, like a scan,
    /// not a continuation of an in-flight local chain. It stays behind the
    /// `ca` puts of the chain that posted a local source's event: `dbCaTask`
    /// has served what was queued before this `CA_DBPROCESS`.
    ///
    /// Private: [`ExternalCpProcess::run_worker`] is the only caller, so a
    /// link callback can request a process but never run one inline; it
    /// runs one only with the [`CaRunGate`]'s word that every local CP link
    /// of the holder has had its first event.
    fn dispatch_external_cp_link(&self, process: &ExternalCpProcess, _: &FirstEventsIn) {
        let target = || {
            self.inner
                .external_cp_links
                .load()
                .link_target(process.link)
                .cloned()
        };
        let Some(target) = target().or_else(|| process.look_joined(target)) else {
            return;
        };
        let puts = process
            .source
            .as_ref()
            .and_then(std::sync::Weak::upgrade)
            .map(|rec| rec.came_with())
            .unwrap_or_default();
        self.process_one_cp_target(&target, &mut ProcStack::behind(puts));
    }

    /// Apply the SIMM-mode OUTPUT redirect (the `writeValue` half of
    /// simulation). C `writeValue` substitutes the device write with
    /// `dbPutLink(&prec->siol, DBR_DOUBLE, &prec->oval, 1)` (aoRecord.c:574,
    /// `DBR_LONG`/`&prec->rval` in SIMM=RAW at :577), so this runs from the OUT
    /// epilogue after the body computed OVAL/RVAL.
    ///
    /// SIOL is a `DBF_OUTLINK` (aoRecord.dbd) driven by the SAME `dbPutLink`
    /// as the record's OUT: it is not a bare field poke. Routing it through
    /// [`Self::write_out_link_value`] — the put owner — is what gives the
    /// simulated write everything C's `dbDbPutValue` (dbDbLink.c:372-393) does
    /// and the old open-coded `put_pv_already_locked` did not: MS-class alarm
    /// inheritance into the SIOL target, `PP`/`.PROC` `processTarget`, PUTF and
    /// put-notify propagation — and the failed-put `LINK_ALARM`/`INVALID`
    /// raised BY the owner rather than by this caller (which violated
    /// `write_out_link_value`'s own single-raise invariant).
    ///
    /// Reached only through `writeValue`'s YES/RAW arm, which a cycle IVOA
    /// vetoes never takes.
    ///
    /// Kept as its own `async fn` so the `EpicsValue` it reads out of the
    /// record never enters `process_record_with_links_inner`'s async state —
    /// that future is polled one frame deeper per FLNK hop, unbounded as in C,
    /// and bloating it overflows the stack sooner (the deep-chain tests).
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn write_simulated_output_siol(
        &self,
        rec: InFrame<'_>,
        siol: &Arc<crate::server::record::ParsedLink>,
        raw_mode: bool,
        src: super::links::OutLinkSrc<'_>,
        visited: &mut ProcStack,
    ) -> crate::error::DbResult {
        // A non-writable SIOL (empty / constant) is C's `dbPutLink` no-op.
        if !siol.is_writable_out_link() {
            return Ok(());
        }
        self.write_siol(rec, siol, raw_mode, src, visited)
    }

    /// [`Self::write_simulated_output_siol`] past its gates, out of line so a
    /// record that is not simulating pays a branch and not this frame.
    fn write_siol(
        &self,
        rec: InFrame<'_>,
        siol: &Arc<crate::server::record::ParsedLink>,
        raw_mode: bool,
        src: super::links::OutLinkSrc<'_>,
        visited: &mut ProcStack,
    ) -> crate::error::DbResult {
        // The record's own OUT value (RAW: RVAL) — matching C `writeValue`
        // (`dbPutLink(&prec->siol, ..., &prec->oval)`), so the SIOL redirect
        // sends exactly what the real OUT link would have.
        let value = {
            let instance = rec.read();
            if raw_mode {
                instance
                    .record
                    .get_field("RVAL")
                    .or_else(|| instance.record.val())
                    .map(super::PutSrc::Owned)
            } else {
                match instance.record.simulated_output_value() {
                    Some(value) => Some(super::PutSrc::Owned(value)),
                    None => super::PutSrc::of_output(rec, &instance, false),
                }
            }
        };
        match value {
            Some(value) => self.write_out_link_value(
                rec,
                Arc::clone(siol),
                value,
                super::links::OutLinkSrc {
                    field: "SIOL",
                    ..src
                },
                visited,
            ),
            None => Ok(()),
        }
    }

    /// **C `dbTryGetLink`** (`dbLink.c:305-313`) — the bare `lset->getValue`
    /// dispatch, classified into the three outcomes C's `(status, buffer)` pair
    /// can carry (see [`crate::server::recgbl::simm::LinkFetch`]) and carrying
    /// the source-alarm tail, but WITHOUT `setLinkAlarm`.
    ///
    /// It reads the source's own type; [`Self::db_try_get_link_requested`]
    /// is the conversion at C's `dbrType` on top, and every process-time read
    /// goes through it or through [`Self::db_get_link_in`], which owns the
    /// failure alarm.
    ///
    /// A raw value read collapses two of them: it hands back the CONSTANT
    /// link's parsed text as if the link had delivered it this cycle, and
    /// `None` both for "constant with nothing to give" and for "the read
    /// failed". C keeps them apart — `dbConstGetValue`
    /// (`dbConstLink.c:219-225`) returns SUCCESS and writes nothing, because a
    /// constant's value was already loaded into the record's buffer at
    /// `init_record`. Every gate downstream (simulation mode, DISA, TSE, SELN)
    /// hangs off that distinction, so every one of them reads through here and
    /// the constant reaches the record only through the init-seed owner
    /// ([`Self::rec_gbl_init_constant_links`] / [`Self::rec_gbl_init_simm`]).
    /// The read CARRIES the source alarm: C's `dbGetLink` on a DB link ends in
    /// `dbDbGetValue`'s inheritance tail (`dbDbLink.c:228-232`), so every link a
    /// record reads at process time — INP, DOL, SDIS, TSEL, SELL, SIML, SIOL —
    /// folds an `MS` source's severity into the reader. That tail runs HERE, in
    /// the read primitive itself, through the single inheritance owner
    /// ([`Self::input_link_inheritance`]): a caller cannot drop it, because a
    /// caller never sees the alarm. Dropping it is exactly how DOL, SIML and
    /// SIOL came to lose MS while INP kept it.
    ///
    /// softIoc (`SRC0` in MAJOR): `SDIS="SRC0 MS"`, `TSEL="SRC0 MS"`,
    /// `SIML="SRC0 MS"`, `SIOL="SRC0 MS"` and `DOL="SRC0 MS"` (closed-loop) all
    /// leave the reader MAJOR/LINK; without `MS`, all leave it NO_ALARM. The
    /// one read C does NOT run the tail on is the `TSEL="SRC.TIME"` form
    /// (`recGbl.c:316-321` calls `dbGetTimeStampTag`, not `dbGetLink`) — and
    /// that branch does not come through here. EVERY other TSEL form falls
    /// through to `dbGetLink` at `recGbl.c:322`, so it does.
    ///
    /// A `PP` DB link processes its source first, as `dbDbGetValue` does for
    /// every caller (`dbDbLink.c:174-179`), and a failed process is the read's
    /// failure.
    ///
    /// The source's `DBR_STRING` part comes back too when `render` asks for it.
    fn db_try_get_link_rendered(
        &self,
        reader: InFrame<'_>,
        link: &crate::server::record::ParsedLink,
        render: bool,
        visited: &mut ProcStack,
        time: super::links::TimeSlot<'_>,
    ) -> (
        crate::server::recgbl::simm::LinkFetch,
        Option<crate::server::record::record_instance::SourceRender>,
    ) {
        if let crate::server::record::ParsedLink::Db(db) = link
            && self
                .process_passive_db_source(Some(reader.unframed()), db, visited)
                .is_err()
        {
            return (crate::server::recgbl::simm::LinkFetch::Failed, None);
        }
        self.read_link_unprocessed(reader, link, render, time)
    }

    /// [`Self::db_try_get_link_rendered`] without the `PP` step, for swait's
    /// `recDynLinkGet` (`swaitRecord.c:767`), a CA-style read that never
    /// processes its source.
    fn read_link_unprocessed(
        &self,
        reader: InFrame<'_>,
        link: &crate::server::record::ParsedLink,
        render: bool,
        time: super::links::TimeSlot<'_>,
    ) -> (
        crate::server::recgbl::simm::LinkFetch,
        Option<crate::server::record::record_instance::SourceRender>,
    ) {
        // A constant or unset link has no source, so this whole read is C's
        // `dbConstGetValue`: status 0, nothing stored, nothing to inherit.
        // Every record carries several — SDIS and TSEL at minimum — and each
        // one otherwise spent the read, a reader-name resolution and two lock
        // acquisitions per cycle to arrive back at `NoData`.
        if crate::server::recgbl::simm::has_const_lset(link) {
            return (crate::server::recgbl::simm::LinkFetch::NoData, None);
        }
        let (fetch, alarm, render) =
            self.read_link_with_alarm(Some(reader.unframed()), link, render, time);
        self.inherit_link_severity(reader, link, alarm);
        (fetch, render)
    }

    /// **C `dbGetLink`** (`dbLink.c:323-340`) — [`Self::db_try_get_link_rendered`] plus the
    /// failure effect C attaches to it, because in C the two are ONE function:
    ///
    /// ```c
    /// status = dbTryGetLink(plink, dbrType, pbuffer, pnRequest);
    /// if (status == S_db_noLSET) return -1;
    /// if (status) setLinkAlarm(plink);
    /// ```
    ///
    /// `setLinkAlarm` is `recGblSetSevrMsg(LINK_ALARM, INVALID_ALARM, "field %s",
    /// dbLinkFieldName(plink))` — unconditional on failure, independent of the
    /// link's `MS` class, and carrying the LINK FIELD's own name as the AMSG. It
    /// is NOT the severity-inheritance tail [`Self::inherit_link_severity`] runs:
    /// that propagates the SOURCE's severity on a SUCCESSFUL read, and a link
    /// with no `MS` inherits nothing at all.
    ///
    /// The alarm lives HERE, in the read, and not in the caller, because that is
    /// where C puts it. Leaving it to each caller is what let SDIS, TSEL, DOL,
    /// NVL, SELL and SUBL go silent on a dead link while SIML, SIOL, INP and the
    /// `ReadDbLink` executor — the callers that happened to remember — did not.
    /// One uniform rule replaces six chances to forget.
    ///
    /// `link_field` is C's `dbLinkFieldName(plink)`: a `struct link` knows its own
    /// field name, a [`ParsedLink`](crate::server::record::ParsedLink) does not, so
    /// the caller spells it.
    ///
    /// Use [`Self::db_try_get_link_requested`] for `recGblGetSimm`'s SIML read
    /// (`dbTryGetLink`, which bypasses `setLinkAlarm` and writes `nsta` itself,
    /// `recGbl.c:453-454`).
    ///
    /// The value is converted here, at the reader's own request for
    /// `link_field` (C's `dbrType` argument), so a source the request cannot
    /// convert is a failed read with the same alarm: converting after the
    /// read is what left `ao` `DOL` and `longin` `SIOL` at `"abc"` silent.
    pub(crate) fn db_get_link_in(
        &self,
        reader: InFrame<'_>,
        link_field: &'static str,
        link: &crate::server::record::ParsedLink,
        visited: &mut ProcStack,
    ) -> crate::server::recgbl::simm::LinkFetch {
        let request = reader.read().record.input_link_request(link_field);
        self.db_get_link_requested(reader, link_field, link, request, visited, None)
    }

    /// [`Self::db_get_link_in`] at a `dbrType` the caller fixes, for the links
    /// `dbAccess.c` and `recGbl.c` read at one type whatever the record: the
    /// record is not asked, because its answer is for its own links (table
    /// answers `DBR_DOUBLE` for all of them).
    pub(crate) fn db_get_link_requested(
        &self,
        reader: InFrame<'_>,
        link_field: &'static str,
        link: &crate::server::record::ParsedLink,
        request: crate::server::record::InputLinkRequest,
        visited: &mut ProcStack,
        time: super::links::TimeSlot<'_>,
    ) -> crate::server::recgbl::simm::LinkFetch {
        let fetch =
            self.db_try_get_link_requested(reader, link_field, link, request, visited, time);
        if matches!(fetch, crate::server::recgbl::simm::LinkFetch::Failed) {
            self.db_get_link_failed(reader, link_field, link);
        }
        fetch
    }

    /// C `dbTryGetLink`: [`Self::db_get_link_requested`] without its
    /// `setLinkAlarm`.
    pub(crate) fn db_try_get_link_requested(
        &self,
        reader: InFrame<'_>,
        link_field: &'static str,
        link: &crate::server::record::ParsedLink,
        request: crate::server::record::InputLinkRequest,
        visited: &mut ProcStack,
        time: super::links::TimeSlot<'_>,
    ) -> crate::server::recgbl::simm::LinkFetch {
        let (mut fetch, render) =
            self.db_try_get_link_rendered(reader, link, request.renders_at_source(), visited, time);
        self.convert_link_fetch_as(
            Reader::Frame(reader),
            link_field,
            super::links::ReadLink::Unresolved(link),
            request,
            &mut fetch,
            render,
        );
        fetch
    }

    /// [`Self::get_link_failed`] on `rec`'s own pending alarm.
    #[cold]
    fn db_get_link_failed(
        &self,
        rec: InFrame<'_>,
        link_field: &'static str,
        link: &crate::server::record::ParsedLink,
    ) {
        let mut instance = rec.write();
        self.get_link_failed(&mut instance.common, link, link_field);
    }

    /// [`Self::execute_process_actions_in`] for a caller holding no frame
    /// (`field_io.rs`): the record's set is taken for the actions.
    ///
    /// With no frame of its own on the chain, the record is claimed for the
    /// actions as C `processTarget` claims its source (`psrc->pact = TRUE`,
    /// `dbDbLink.c:457`), so a link they process that leads back to it finds
    /// it active. The pass the put then starts goes on with their puts.
    pub(super) fn execute_process_actions(
        &self,
        record_name: &[u8],
        rec: &Arc<RecordCell>,
        actions: impl IntoIterator<Item = crate::server::record::ProcessAction>,
        visited: &mut ProcStack,
    ) {
        let claimed = visited.claim(rec);
        let gate = FrameGate::Taken(self.lock_instance(rec));
        self.execute_process_actions_in(record_name, gate.frame(rec), actions, visited);
        if claimed && visited.rest.is_empty() && visited.puts.any() {
            let frame = gate.frame(rec);
            visited.leave_puts(frame);
            visited.end_chain(frame);
        }
        drop(gate);
        if claimed {
            visited.release(rec);
        }
    }

    /// Apply the reader's declared `dbrType` request
    /// ([`Record::input_link_request`](crate::server::record::Record::input_link_request))
    /// to one delivered link value — C's `dbGetLink(plink, dbrType, ...)`
    /// second argument, which the generic fetch paths never passed: they
    /// delivered the source's native value and let the target field coerce
    /// blind, turning a `DBR_STRING` request at an ENUM/MENU source into
    /// index digits (epics-base#183).
    ///
    /// The source is resolved with NO record lock held (the
    /// [`Self::read_db_link_into_field`] rule: a self-referencing link
    /// would otherwise re-enter this record's own gate), and only when the
    /// fetch actually delivered a value. `None` from the record is C's
    /// `default: break` — no read — mapped to `NoData`; a conversion the
    /// source cannot satisfy is a FAILED read (C's non-zero status).
    ///
    /// Returns whether the reader asked for a STRING class: such a value
    /// bypasses the store's `to_f64` funnel, because that funnel IS the
    /// `DBR_DOUBLE` request of the calc-class records (`calcRecord.c:434`), not
    /// a rule of the store. What a failed array convert left in the reader's
    /// buffer is landed in it.
    ///
    /// `request` is the caller's: the multi-input fetch reads it for every set
    /// link under the cycle's entry guard, where C's `fetch_values` has it for
    /// free, instead of taking the record's lock once per link to ask.
    #[inline]
    fn convert_link_fetch_as(
        &self,
        reader: Reader<'_>,
        link_field: &'static str,
        link: super::links::ReadLink<'_>,
        request: crate::server::record::InputLinkRequest,
        fetch: &mut crate::server::recgbl::simm::LinkFetch,
        render: Option<crate::server::record::record_instance::SourceRender>,
    ) -> bool {
        if !link_fetch_converts(request, fetch) {
            if let crate::server::recgbl::simm::LinkFetch::Value(value) = &*fetch
                && self.refuses_native(link, value)
            {
                *fetch = crate::server::recgbl::simm::LinkFetch::Failed;
            }
            return false;
        }
        self.convert_link_value(reader, link_field, link, request, fetch, render)
    }

    /// [`Self::convert_link_fetch_as`] past its gates: `fetch` holds a value
    /// and the request is not native.
    fn convert_link_value(
        &self,
        reader: Reader<'_>,
        link_field: &'static str,
        link: super::links::ReadLink<'_>,
        request: crate::server::record::InputLinkRequest,
        fetch: &mut crate::server::recgbl::simm::LinkFetch,
        render: Option<crate::server::record::record_instance::SourceRender>,
    ) -> bool {
        use crate::server::recgbl::simm::LinkFetch;
        use crate::server::record::LinkReadAs;
        let LinkFetch::Value(value) = std::mem::replace(fetch, LinkFetch::NoData) else {
            unreachable!("gated by convert_link_fetch_as");
        };
        match reader.read_as(self, link_field, link.parsed(), request) {
            None => false,
            Some(LinkReadAs::Array { dbr, n_request })
                if value.is_array()
                    && value.db_field_type() == dbr
                    && dbr != crate::types::DbFieldType::Enum
                    && self.read_link_route(link).is_none() =>
            {
                // The source already holds the request's element type, and
                // `dbGet` takes no route past the convert: a truncate and a
                // move, not a conversion.
                let mut value = value;
                value.truncate(n_request);
                *fetch = LinkFetch::Value(value);
                true
            }
            // A scalar DOUBLE source asked for `DBR_DOUBLE` is already what
            // the request converts to: kept as read, not rebuilt.
            Some(LinkReadAs::Double) if matches!(value, crate::types::EpicsValue::Double(_)) => {
                *fetch = LinkFetch::Value(value);
                false
            }
            Some(read_as) => {
                // A request at a DBR type delivers the value converted at that
                // type; only `Double` and `Enum`'s index are the numeric
                // funnel's.
                let raw = !matches!(read_as, LinkReadAs::Double | LinkReadAs::Enum);
                let (held, dest) = match &reader {
                    Reader::Held(record, held) => (*held, ReadDest::Record(&**record, link_field)),
                    Reader::Frame(rec) => (rec.set(), ReadDest::Frame(*rec, link_field)),
                };
                match self.apply_link_read_as(Some(held), link, read_as, value, render, dest) {
                    Ok(v) => {
                        *fetch = LinkFetch::Value(v);
                        raw
                    }
                    Err(left) => {
                        *fetch = LinkFetch::Failed;
                        if let Some(left) = left {
                            reader.land(link_field, *left);
                        }
                        false
                    }
                }
            }
        }
    }

    /// **C `dbGetLink` for a caller that folds its MS tail in later** —
    /// [`Self::db_get_link_in`] read, converted and alarmed, but with the
    /// source alarm handed back instead of applied.
    ///
    /// The multi-input fetch loops (INPA..INPL and sCalcout's INAA..INLL) read
    /// many links with the record's write lock released and apply their MS
    /// inheritance together at the end, so they cannot use the inline owner.
    /// They can still not be the place the `setLinkAlarm` decision lives: that
    /// is what left `record(calc,"C"){field(INPA,"NOSUCH")}` publishing
    /// NO_ALARM where C publishes INVALID/LINK with AMSG `field INPA`.
    ///
    /// Returns `(fetch, source alarm, reader-asked-for-a-string-class)`.
    fn db_get_link_deferred(
        &self,
        rec: InFrame<'_>,
        link_field: &'static str,
        link: &crate::server::record::ParsedLink,
        target: Option<&crate::server::record::record_instance::ResolvedTarget>,
        request: crate::server::record::InputLinkRequest,
    ) -> (
        crate::server::recgbl::simm::LinkFetch,
        Option<super::links::SourceAlarm>,
        bool,
    ) {
        let (fetch, alarm, store_raw) =
            self.db_try_get_link_deferred(rec, link_field, link, target, request);
        if matches!(fetch, crate::server::recgbl::simm::LinkFetch::Failed) {
            self.db_get_link_failed(rec, link_field, link);
        }
        (fetch, alarm, store_raw)
    }

    /// The `dbTryGetLink` twin of [`Self::db_get_link_deferred`] — same read
    /// and conversion, no `setLinkAlarm`. swait's `fetch_values`
    /// (`swaitRecord.c:702`) reads INAA..INPL with `recDynLinkGet`, which has
    /// no such effect; its failure is answered by `recGblSetSevr(READ_ALARM,
    /// INVALID_ALARM)` at `swaitRecord.c:413`.
    fn db_try_get_link_deferred(
        &self,
        rec: InFrame<'_>,
        link_field: &'static str,
        link: &crate::server::record::ParsedLink,
        target: Option<&crate::server::record::record_instance::ResolvedTarget>,
        request: crate::server::record::InputLinkRequest,
    ) -> (
        crate::server::recgbl::simm::LinkFetch,
        Option<super::links::SourceAlarm>,
        bool,
    ) {
        let (mut fetch, alarm, render) = self.read_link_with_alarm_at(
            Some(rec.unframed()),
            link,
            target,
            request.renders_at_source(),
            None,
        );
        let link = target.map_or(super::links::ReadLink::Unresolved(link), |at| {
            super::links::ReadLink::Resolved(link, at.route)
        });
        let store_raw = self.convert_link_fetch_as(
            Reader::Frame(rec),
            link_field,
            link,
            request,
            &mut fetch,
            render,
        );
        (fetch, alarm, store_raw)
    }

    /// The `Option`-shaped twin of [`Self::convert_link_fetch_as`] for the
    /// single-INP soft path, whose reader deals in `Option<EpicsValue>`:
    /// a conversion (or declaration) miss is `None`, which that path
    /// already classifies as a failed read of a real link (LINK alarm,
    /// VAL untouched — C `read_si` returning `dbGetLink`'s status).
    /// **The one owner of C's `dbGetLink` `dbrType` argument** — the record's
    /// per-link request, with the SOURCE resolved only for the record types
    /// that let the source decide it.
    ///
    /// The source walk (`dbGetLinkDBFtype` / `dbGetNelements`) is a records-map
    /// lookup plus the TARGET record's read lock, and it must run with no
    /// reader lock held — a self-referencing link would otherwise re-enter this
    /// record's own gate — so it cannot be deferred inside the record's answer.
    /// Asking [`Record::input_link_request`](crate::server::record::Record::input_link_request) first is what keeps it off the
    /// cycle of every record type whose C switch is on the link FIELD alone,
    /// which is all of them but `sseq`, `aSub`, `lsi` and `lso`.
    fn input_link_read_as(
        &self,
        rec: InFrame<'_>,
        link_field: &'static str,
        link: &crate::server::record::ParsedLink,
    ) -> Option<crate::server::record::LinkReadAs> {
        let instance = rec.read();
        let request = instance.record.input_link_request(link_field);
        self.link_read_as(link, request, |source| {
            instance
                .record
                .input_link_read_as_from_source(link_field, source)
        })
    }

    /// [`Self::input_link_read_as`] with the record's request already in
    /// hand. Only the `FromSource` arm resolves the source and asks the
    /// record, through `from_source`, for its answer.
    #[inline(always)]
    fn link_read_as(
        &self,
        link: &crate::server::record::ParsedLink,
        request: crate::server::record::InputLinkRequest,
        from_source: impl FnOnce(
            &crate::server::record::OutTarget,
        ) -> Option<crate::server::record::LinkReadAs>,
    ) -> Option<crate::server::record::LinkReadAs> {
        use crate::server::record::InputLinkRequest;
        match request {
            InputLinkRequest::As(read_as) => Some(read_as),
            // C's `default:` arm — the record's switch has no case for this
            // link, so `dbGetLink` is never called.
            InputLinkRequest::NotRead | InputLinkRequest::FromEarlierLinks => None,
            InputLinkRequest::FromSource => from_source(&self.resolve_out_target(link)),
        }
    }

    /// [`Self::typed_input_value`] with the record's request already asked
    /// under a hold the caller had. Only `FromSource` — the source decides
    /// the type — still needs the reader.
    fn typed_input_value_requested(
        &self,
        rec: InFrame<'_>,
        link_field: &'static str,
        link: &crate::server::record::ParsedLink,
        request: crate::server::record::InputLinkRequest,
        value: EpicsValue,
        render: Option<crate::server::record::record_instance::SourceRender>,
    ) -> Option<EpicsValue> {
        use crate::server::record::InputLinkRequest;
        let read = match request {
            InputLinkRequest::As(read_as) => self.apply_link_read_as(
                Some(rec.set()),
                super::links::ReadLink::Unresolved(link),
                read_as,
                value,
                render,
                ReadDest::Frame(rec, link_field),
            ),
            InputLinkRequest::NotRead | InputLinkRequest::FromEarlierLinks => return None,
            InputLinkRequest::FromSource => {
                self.typed_input_value(rec, link_field, link, value, render)
            }
        };
        match read {
            Ok(value) => Some(value),
            Err(left) => {
                if let Some(left) = left {
                    land_failed_read(rec, link_field, *left);
                }
                None
            }
        }
    }

    fn typed_input_value(
        &self,
        rec: InFrame<'_>,
        link_field: &'static str,
        link: &crate::server::record::ParsedLink,
        value: EpicsValue,
        render: Option<crate::server::record::record_instance::SourceRender>,
    ) -> super::links::Converted {
        let Some(read_as) = self.input_link_read_as(rec, link_field, link) else {
            return Err(None);
        };
        let dest = ReadDest::Frame(rec, link_field);
        let link = super::links::ReadLink::Unresolved(link);
        self.apply_link_read_as(Some(rec.set()), link, read_as, value, render, dest)
    }

    /// C `dbDbGetValue`'s tail, applied to the reader: the ONE place a
    /// process-time link read folds its source's alarm in. Computes the
    /// `(MS class, source alarm)` pair through the inheritance owner with no
    /// record lock held, then applies it under a brief write lock.
    fn inherit_link_severity(
        &self,
        reader: InFrame<'_>,
        link: &crate::server::record::ParsedLink,
        alarm: Option<super::links::SourceAlarm>,
    ) {
        if let Some(alarm) = alarm {
            let mut instance = reader.write();
            self.fold_input_link_alarm(&mut instance.common, reader, link, alarm);
        }
    }

    /// C `recGblGetSimm` (`recGbl.c:448-457`) — **the single owner of the
    /// SIMM transition at process time**, and the only site allowed to write
    /// SIMM from SIML.
    ///
    /// ```c
    /// recGblSaveSimm(*psscn, poldsimm, *psimm);
    /// status = dbTryGetLink(psiml, DBR_USHORT, psimm, 0);
    /// if (status && !pcommon->nsev) pcommon->nsta = LINK_ALARM;
    /// recGblCheckSimm(pcommon, psscn, *poldsimm, *psimm);
    /// ```
    ///
    /// Called from `check_simulation_mode` on every `pact == FALSE` entry —
    /// C's `if (!prec->pact)` guard around it (aiRecord.c:475).
    ///
    /// Returns the SIML-read status the record's `readValue`/`writeValue` sees:
    /// `true` when the read FAILED. Only a record that declares
    /// [`Record::aborts_on_failed_siml_read`](crate::server::record::Record::aborts_on_failed_siml_read) (busy) acts on it — see that hook
    /// for why the other two families do not.
    pub(crate) fn rec_gbl_get_simm(
        &self,
        rec: InFrame<'_>,
        siml: &crate::server::record::ParsedLink,
        visited: &mut ProcStack,
    ) -> bool {
        use crate::server::recgbl::simm::LinkFetch;
        // `recGblSaveSimm(*psscn, poldsimm, *psimm)` — latch the outgoing mode
        // BEFORE the SIML read can move SIMM.
        {
            let mut instance = rec.write();
            instance.rec_gbl_save_simm();
        }
        // `dbTryGetLink`: a CONSTANT (or unset) SIML delivers NOTHING here —
        // its value was loaded into SIMM once, at init (`rec_gbl_init_simm`).
        // So a `caput REC.SIMM YES` on a record with a constant SIML STAYS
        // YES; re-reading the constant every cycle (the pre-fix behaviour)
        // would stomp the operator's put back to the constant on the very
        // next process.
        //
        // `recGblGetSimm` reads at `DBR_USHORT` for every record that uses it;
        // the records that read SIML themselves pick their own request.
        let recgbl_simm = rec.read().record.uses_recgbl_simm_helpers();
        let request = if recgbl_simm {
            crate::server::record::InputLinkRequest::As(crate::server::record::LinkReadAs::UShort)
        } else {
            rec.read().record.input_link_request("SIML")
        };
        let fetch = self.db_try_get_link_requested(rec, "SIML", siml, request, visited, None);
        let failed = matches!(fetch, LinkFetch::Failed);
        match fetch {
            LinkFetch::Value(v) => {
                // SIMM's storage here is the i16 carrier.
                let simm = v.to_dbf_i16().unwrap_or(0);
                let mut instance = rec.write();
                let _ = instance
                    .record
                    .put_field_internal("SIMM", EpicsValue::Short(simm));
            }
            // status 0, nothing written — SIMM keeps what init loaded.
            LinkFetch::NoData => {}
            // The read FAILED. Two C shapes, keyed on which SIML reader the
            // record's support uses (`Record::uses_recgbl_simm_helpers`):
            LinkFetch::Failed => {
                let mut instance = rec.write();
                if !recgbl_simm {
                    // `busyRecord.c:399`, `swaitRecord.c:402` and
                    // `mcaRecord.c:1106` read SIML with a plain `dbGetLink`.
                    drop(instance);
                    self.db_get_link_failed(rec, "SIML", siml);
                } else {
                    // `recGblGetSimm` (recGbl.c:453-454):
                    //     if (status && !pcommon->nsev) pcommon->nsta = LINK_ALARM;
                    // `dbTryGetLink` does NOT call `setLinkAlarm`, and this is a
                    // DIRECT write of `nsta` — NOT `recGblSetSevr`. So the record
                    // publishes STAT=LINK_ALARM with SEVR still NO_ALARM. That
                    // asymmetry is C's, quirk and all; reproduce it exactly.
                    // The lset's own message comes first, from inside
                    // `dbTryGetLink`, and leaves `nsev` raised.
                    self.lset_get_failed(&mut instance.common, siml, "SIML");
                    if instance.common.nsev == crate::server::record::AlarmSeverity::NoAlarm {
                        instance.common.nsta = crate::server::recgbl::alarm_status::LINK_ALARM;
                    }
                }
            }
        }
        // `recGblCheckSimm(pcommon, psscn, *poldsimm, *psimm)` — a SIML-driven
        // SIMM transition swaps SCAN with SSCN exactly like a `caput REC.SIMM`
        // does. C runs it even on a FAILED read (recGbl.c:455 is past the
        // LINK_ALARM line), so the swap is not conditional on the status.
        self.apply_simm_scan_swap(rec, visited);
        failed
    }

    /// Run C `recGblCheckSimm` on a record and hand the resulting scan move to
    /// the scan-index owner (`update_scan_index`) — the `scanDelete`/`scanAdd`
    /// pair inside it. The record lock is taken and released here: the
    /// scan-index update re-enters the database.
    pub(crate) fn apply_simm_scan_swap(&self, rec: InFrame<'_>, visited: &mut ProcStack) {
        let (name, moved) = Self::check_simm_under_guard(&mut rec.write());
        let result = self.settle_scan_in(rec, moved, visited);
        self.move_scan_for_simm(name, result);
    }

    /// `rec_gbl_check_simm` under a guard the caller already holds, with the
    /// record name taken only when the scan moves. The name is needed only to
    /// move the scan list, which a SIMM transition does and a steady cycle
    /// never does.
    fn check_simm_under_guard(
        instance: &mut crate::server::record::RecordInstance,
    ) -> (Option<RecordName>, ScanMove) {
        use crate::server::record::CommonFieldPutResult;
        let moved = instance.rec_gbl_check_simm();
        let name = (!matches!(moved, ScanMove::Done(CommonFieldPutResult::NoChange)))
            .then(|| instance.name.clone());
        (name, moved)
    }

    /// Hand a [`Self::check_simm_under_guard`] result to the scan-index owner,
    /// once the record lock is down.
    fn move_scan_for_simm(
        &self,
        name: Option<RecordName>,
        result: crate::server::record::CommonFieldPutResult,
    ) {
        use crate::server::record::CommonFieldPutResult;
        if let (
            Some(name),
            CommonFieldPutResult::ScanChanged {
                old_scan,
                new_scan,
                phas,
            },
        ) = (name, result)
        {
            self.update_scan_index(&name, old_scan, new_scan, phas, phas);
        }
    }

    /// C `scanAdd`'s `get_ioint_info(0)` (dbScan.c:270-280) for a dset that
    /// lends_held, with the record's borrow down and its set held: the
    /// record is lent for the call, as the cycle lends it to `read_begin`.
    /// Whether the dset accepted.
    pub(crate) fn lend_scan_add(&self, rec: InFrame<'_>, visited: &mut ProcStack) -> bool {
        let _loan = LoanEnd::new(rec.unframed(), LentTo::Call);
        let Some(mut dev) = rec.write().device.lend(LentTo::Call) else {
            return false;
        };
        let added = dev.get_ioint_info_add_held(&HeldInstance::new(self, rec, visited));
        let mut instance = rec.write();
        let posts = dev.take_device_posts();
        instance.post_device_values(posts);
        instance.device.give_back(dev);
        super::field_io::emit_cycle_posts(&mut instance);
        added
    }

    /// The owner's half of `RecordInstance::set_scan`, the record's borrow
    /// down: an owed `scanAdd` is called with the record lent, and the move
    /// finished. The scan-index delta, which nothing may post or file before.
    pub(crate) fn settle_scan_in(
        &self,
        rec: InFrame<'_>,
        moved: ScanMove,
        visited: &mut ProcStack,
    ) -> crate::server::record::CommonFieldPutResult {
        match moved {
            ScanMove::Done(result) => result,
            ScanMove::AddOwed { old_scan } => {
                let added = self.lend_scan_add(rec, visited);
                rec.write().settle_owed_add(old_scan, added)
            }
        }
    }

    /// [`Self::settle_scan_in`] for an owner holding `guard`, which is lent
    /// for the call and handed back.
    pub(crate) fn settle_scan<'r>(
        &self,
        rec: &'r Arc<RecordCell>,
        guard: RecordMut<'r>,
        moved: ScanMove,
    ) -> (RecordMut<'r>, crate::server::record::CommonFieldPutResult) {
        match moved {
            ScanMove::Done(result) => (guard, result),
            owed => self.lent(rec, guard, |frame| {
                self.settle_scan_in(frame, owed, &mut ProcStack::new())
            }),
        }
    }

    /// [`Self::settle_scan`] for a device-link put's scan exit: `postScanEvent`
    /// follows the owed `restoreScan`.
    pub(crate) fn settle_link_scan<'r>(
        &self,
        rec: &'r Arc<RecordCell>,
        guard: RecordMut<'r>,
        moved: LinkScanMove,
    ) -> (RecordMut<'r>, crate::server::record::CommonFieldPutResult) {
        match moved {
            LinkScanMove::Done(result) => (guard, result),
            LinkScanMove::RestoreOwed(restore) => {
                let (mut guard, _) = self.settle_scan(rec, guard, restore);
                let result = guard.post_scan_event();
                (guard, result)
            }
        }
    }

    /// [`Self::settle_scan`] for `scanInit`'s `scanAdd`, which moves no SCAN.
    pub(crate) fn settle_scan_add<'r>(
        &self,
        rec: &'r Arc<RecordCell>,
        guard: RecordMut<'r>,
        add: ScanAdd,
    ) -> (RecordMut<'r>, Result<(), Option<&'static str>>) {
        match add {
            ScanAdd::Done(added) => (guard, added),
            ScanAdd::Owed => {
                let (mut guard, added) = self.lent(rec, guard, |frame| {
                    self.lend_scan_add(frame, &mut ProcStack::new())
                });
                let added = guard.scan_add_after(added);
                (guard, added)
            }
        }
    }

    /// `f` with `guard`'s borrow lent out and its set held, then the borrow
    /// taken back.
    fn lent<'r, T>(
        &self,
        rec: &'r Arc<RecordCell>,
        guard: RecordMut<'r>,
        f: impl FnOnce(InFrame<'_>) -> T,
    ) -> (RecordMut<'r>, T) {
        let lent = guard.lend();
        let t = {
            let gate = FrameGate::of_instance(self, rec);
            f(gate.frame(rec))
        };
        (lent.rehold(), t)
    }

    /// C `recGblInitSimm` (`recGbl.c:439-446`) plus the
    /// `recGblInitConstantLink(&prec->siol, …, &prec->sval)` that every
    /// SIML/SIOL-bearing `init_record` pairs with it (longinRecord.c:99-100,
    /// aiRecord.c:103-104, busyRecord.c:138, swaitRecord.c:663-670).
    ///
    /// A CONSTANT link hands its value to the record exactly ONCE, here, via
    /// `dbLoadLink` — at process time `dbGetLink` on a constant delivers
    /// nothing. This is the other half of the rule
    /// `Self::fetch_link` enforces; without it a `field(SIOL, "42")`
    /// would never reach SVAL at all.
    ///
    /// Must be called once per record, after its fields are applied — the
    /// `init_record(1)` sites (`ioc_builder`, `dbLoadRecords`).
    /// C `recGblInitConstantLink(&prec->inp, …, &prec->val)` /
    /// `dbLoadLinkArray(&prec->inp, prec->ftvl, prec->bptr, &nRequest)` — the
    /// ONE place a constant INP reaches a record.
    ///
    /// Every soft-channel INPUT device support runs this in its
    /// `init_record`: `devAiSoft.c:44`, `devLiSoft.c`, `devBiSoft.c`,
    /// `devI64inSoft.c`, `devMbbiSoft.c`, `devSiSoft.c`, `devEventSoft.c`
    /// (scalars, via `recGblInitConstantLink`), and `devAaiSoft.c:57`,
    /// `devWfSoft.c:42`, `devSASoft.c` (arrays, via `dbLoadLinkArray`). The
    /// raw variants (`devAiSoftRaw.c`, `devBiSoftRaw.c`, `devMbbiSoftRaw.c`)
    /// load into RVAL instead and let the record's own RVAL→VAL conversion
    /// run — hence the [`Record::raw_soft_input`](crate::server::record::Record::raw_soft_input) arm, the same sink the
    /// process-time path uses for `Raw Soft Channel`.
    ///
    /// This is the other half of the rule
    /// [`PvDatabase::read_link_value_soft`](super::PvDatabase::read_link_value_soft) enforces (a constant
    /// delivers NOTHING at process): without the init load a `field(INP, "5")`
    /// ai would never see 5 at all; without the process-time skip the constant
    /// would clobber the record's VAL on every scan.
    ///
    /// Gated on soft DTYP because a hardware record's INP is a device ADDRESS,
    /// not a value — C only ever loads it in soft dev support.
    ///
    /// **This is THE init-seed owner**, in two halves at C's two seats. The
    /// record's own `recGblInitConstantLink` table runs in
    /// [`seed_record_constants`], from `init_record(1)`; this half is the
    /// device seat's load above and the tail after it.
    ///
    /// Must be called once per record, after its fields are applied and both
    /// `init_record` passes have run (the record needs its final NELM/FTVL
    /// buffer before an array constant can land in it) — the `init_record(1)`
    /// sites (`ioc_builder`, `dbLoadRecords`). It also runs from
    /// `PvDatabase::add_record`, the creation sink every other path funnels
    /// through, so a record built programmatically (no `IocBuilder`) still has
    /// its constants seeded: in C there is no record in the database that
    /// `init_record` did not touch. Seeding twice is a no-op — both calls
    /// happen before any client can put.
    pub(crate) fn rec_gbl_init_constant_links(&self, rec: &Arc<RecordCell>) {
        let mut instance = rec.write();
        seed_constant_links(&mut instance);
    }
}

/// The record's own seeds: [`Record::constant_init_links`] — calc/calcout/
/// sub/sel/aSub/scalcout/acalcout/transform `INPA..L → A..L`, sel `NVL →
/// SELN`, fanout/dfanout/seq `SELL → SELN`, seq `DOLn → DOn`, aSub `SUBL →
/// SNAM`, the `DOL → VAL` seeds that also clear UDF — and lso's DOL
/// `dbLoadLinkLS`. Every one of those links is dead at process time (the link
/// layer returns `LinkFetch::NoData` for a constant), so this is the only
/// place their values can arrive.
///
/// C makes them inside `init_record` ahead of `pdset->init_record`
/// (`aoRecord.c:112` before `:127`, `lsoRecord.c:82` before `:85`,
/// `aSubRecord.c:126` before the SNAM lookup at `:139`), so a device that
/// reads back at init sees the seed and overwrites it. Only
/// `RecordInstance::init_pass1_tail` calls this, before `init_device_support`.
///
/// [`Record::constant_init_links`]: crate::server::record::Record::constant_init_links
pub(crate) fn seed_record_constants(instance: &mut RecordInstance) {
    if !instance.init_record_reaches_body() {
        return;
    }
    match instance.record.constant_ls_link() {
        Some("DOL") => {
            let text = match instance.record.get_field("DOL") {
                Some(EpicsValue::String(s)) => s,
                _ => crate::types::PvString::new(),
            };
            if let Some(load) = crate::server::record::load_link_ls(&text) {
                instance.record.apply_ls_load(load);
            }
        }
        // lsi's INP load is its soft device support's (devLsiSoft.c:24).
        Some(_) => {}
        None => {
            for seed in instance.record.constant_init_links() {
                let Some(value) =
                    crate::server::record::rec_gbl_init_constant_link(&mut *instance.record, &seed)
                else {
                    continue;
                };
                // C's UDF rule for a successful constant load is per record, and the two
                // shapes differ only in the NaN case:
                //   aoRecord.c:112-113 / dfanoutRecord.c:105-106 — `udf = isnan(val)`
                //   longoutRecord.c:113 / mbboRecord.c:133 / int64outRecord.c:110 —
                //                                            `udf = FALSE`
                // A NaN cannot survive the conversion into an integer target, so the
                // isnan test covers both: the value that reached the field is defined
                // unless it is NaN.
                let is_nan = value.to_f64().is_some_and(f64::is_nan);
                if seed.clears_udf && !is_nan {
                    instance.common.udf = 0;
                }
            }
        }
    }
}

/// The device-seat half of the init-seed owner, over a locked record — shared
/// by [`PvDatabase::rec_gbl_init_constant_links`] and `PvDatabase::add_record`.
pub(crate) fn seed_constant_links(instance: &mut RecordInstance) {
    // The SECOND seat of C's `init_record` body, and so it takes the same
    // opening test: every step below sits BELOW `if (!pdset) { … return
    // S_dev_noDSET; }` in the C source it ports — the soft dset's constant
    // load, the record's own `recGblInitConstantLink` table (`aoRecord.c:112`),
    // and the tail plus tracker seed at `aoRecord.c:156-161`. A record whose
    // dset is NULL reaches none of them, which is why softIoc reads `MLST: 0`
    // on an `ai` whose DTYP nobody registered where the port read its VAL.
    if !instance.init_record_reaches_body() {
        return;
    }

    // 0. The long-string records. lsi's soft device support loads INP with
    //    `dbLoadLinkLS` (devLsiSoft.c:24), a hardware DTYP nothing; lso's DOL
    //    load is the record's own, in `seed_record_constants`.
    if let Some(link_field) = instance.record.constant_ls_link() {
        if link_field == "INP" && instance.common.dtyp.is_soft() {
            if let Some(load) = crate::server::record::load_link_ls(instance.common.text.inp()) {
                instance.record.apply_ls_load(load);
            }
        }
        // C's lso/lsi init tail, below the dset's `if (status) return
        // status;`: `if (prec->len) { … prec->udf = FALSE; }` — LEN as the
        // load or the dset's own init left it (a number load has LEN 1 and an
        // empty VAL).
        let len = match instance.record.val() {
            Some(EpicsValue::CharArray(v)) => v.len(),
            _ => 0,
        };
        if len != 0 && instance.dset_init != crate::server::device_support::DsetInit::Failed {
            instance.common.udf = 0;
        }
        instance.record.init_record_tail(&mut instance.common);
        instance.record.seed_deadband_tracking(instance.dset_init);
        return;
    }

    // 1. The soft-channel device support's INP → VAL/RVAL load. It is DEVICE
    //    SUPPORT's `init_record` (`devAiSoft.c` &c), so it runs only on records
    //    that HAVE a DSET — `Record::input_read_by_device_support`. A record
    //    that reads its own INP (compress) gets no init load in C, and its
    //    constant therefore never reaches the record at all.
    if instance.common.dtyp.is_soft() && instance.record.input_read_by_device_support() {
        let inp = crate::server::record::parse_link_v2(instance.common.text.inp());
        let soft = instance.common.dtyp.soft();
        let raw_dset = soft == Some(crate::server::device_support::SoftDtyp::Raw);
        // An array dset's `dbLoadLinkArray`, the dset's own
        // `recGblInitConstantLink` type, or the link's parsed value for a dset
        // that names none.
        let load = match (
            &inp,
            instance.record.soft_input_array_request(),
            soft.and_then(|s| instance.record.soft_input_load_type(s)),
        ) {
            (crate::server::record::ParsedLink::Constant(constant), Some((ftvl, nreq)), _) => {
                constant
                    .load_array(ftvl, nreq)
                    .ok()
                    .map(crate::types::c_parse::Converted::Stored)
            }
            (crate::server::record::ParsedLink::Constant(constant), None, Some(dbr_type)) => {
                crate::server::record::constant_load_scalar(constant, dbr_type)
            }
            _ => None,
        };
        let mut loaded = false;
        // `cvt_st_UInt32`'s success without a store: the load succeeded and
        // the field keeps its value.
        if matches!(load, Some(crate::types::c_parse::Converted::Unchanged)) {
            loaded = true;
        }
        if let Some(crate::types::c_parse::Converted::Stored(value)) = load {
            // Same sink the per-cycle soft-input apply uses, so the constant
            // lands in the field the link would have written: RVAL for `Raw
            // Soft Channel` (the record converts RVAL→VAL), VAL otherwise.
            // `RawSoftEntry::InitConstant` — the SoftRaw dsets do NOT mask the
            // init load (`devBiSoftRaw.c:57` calls `recGblInitConstantLink`
            // straight into RVAL; only `read_bi` applies MASK).
            let raw = if raw_dset {
                instance
                    .record
                    .raw_soft_input(RawSoftEntry::InitConstant, value.clone())
            } else {
                None
            };
            loaded = match raw {
                Some(res) => res.is_ok(),
                None => instance.record.set_val(value).is_ok(),
            };
        }
        // C: `if (recGblInitConstantLink(...)) prec->udf = FALSE;` — a record
        // whose value came from a constant link is DEFINED. The Raw dsets
        // ignore the answer (`devAiSoftRaw.c:42`): RVAL is not VAL.
        if loaded && !raw_dset {
            instance.common.udf = 0;
        }
        // The FAILURE arm of the same dset `init_record`. `devWfSoft.c:39-51`
        // does not just skip a link it could not load — it ZEROES the element
        // count:
        //
        // ```c
        //     status = dbLoadLinkArray(&prec->inp, prec->ftvl, prec->bptr, &nelm);
        //     if (!status) { prec->nord = nelm; prec->udf = FALSE; }
        //     else          prec->nord = 0;
        // ```
        //
        // so the record's own `nord = (nelm == 1)` seed does not survive a
        // waveform whose INP is a real link or unset. Defaulted no-op.
        instance.record.soft_input_dset_init(loaded);
    }

    // 2. C's `init_record` TAIL, which every record runs immediately AFTER its
    //    `recGblInitConstantLink` calls (`aoRecord.c:156-161`: `oval = pval =
    //    val; mlst = alst = lalm = val; oraw = rval; orbv = rbv`). It re-derives
    //    the record's init-time tracking state from the value the seed just
    //    loaded — a constant DOL of 5 leaves C's ao at OVAL=5, not 0
    //    (softIoc-verified) — so it belongs to the seed owner, not to a caller
    //    that may or may not remember it (the iocsh `dbLoadRecords` path did
    //    not).
    instance.record.init_record_tail(&mut instance.common);
    instance.record.seed_deadband_tracking(instance.dset_init);

    // C's init-time `db_post_events` run during iocInit, before any client can
    // subscribe, so they are observable by nobody. A seed put that made the
    // record MARK a field (sseq: seeding `STRn` re-derives `DOn`) must not leave
    // that mark standing for the first process cycle to emit — that would turn a
    // no-op C post into a real, late event. Drop the init-time marks.
    let _ = instance.record.take_cycle_posted_fields();
    while instance.record.cycle_posts_remain() {
        let _ = instance.record.take_cycle_posted_fields();
    }
}

impl PvDatabase {
    pub(crate) fn rec_gbl_init_simm(&self, rec: &Arc<RecordCell>) {
        // The data guard is released (block close) before the scan-swap await
        // below (parking_lot guards are `!Send`).
        let siml_is_constant = {
            let mut instance = rec.write();
            // No SIMM field -> no simulation block -> nothing to init.
            if instance.resolve_field("SIMM").is_none() {
                return;
            }
            // `dbLoadLink` on a constant link: its `loadScalar` at `dbftype`.
            let load_constant = |link: &crate::server::record::ParsedLink, dbftype| match link {
                crate::server::record::ParsedLink::Constant(c) => {
                    match crate::server::record::constant_load_scalar(c, dbftype)? {
                        crate::types::c_parse::Converted::Stored(v) => Some(v),
                        crate::types::c_parse::Converted::Unchanged => None,
                    }
                }
                _ => None,
            };
            let link_of = |instance: &RecordInstance, field: &str| {
                instance.resolve_field(field).and_then(|v| {
                    if let EpicsValue::String(s) = v {
                        Some(crate::server::record::parse_link_v2(s.as_bytes()))
                    } else {
                        None
                    }
                })
            };
            // C `recGblInitSimm` (`recGbl.c:441-445`) is one `if
            // (dbLinkIsConstant(psiml))` around ALL THREE steps — the
            // `recGblSaveSimm` latch, the `dbLoadLink`, and the
            // `recGblCheckSimm` scan swap. A record whose SIML names a PV gets
            // none of them: OLDSIMM keeps its dbd initial and SCAN is left
            // alone until the first `recGblGetSimm`. Guarding only the load
            // would be worse than guarding nothing — with the latch still
            // taken, `field(SIMM,"YES")` in the `.db` would then read
            // `simm != oldsimm` at the tail and swap a scan C never swaps.
            let siml = link_of(&instance, "SIML");
            let guard = instance.record.sim_seed_guard();
            // An unset SIML is a CONSTANT link (`dbConstLink.c`'s lset with a
            // NULL string), which is what a missing field means here.
            let siml_is_constant = siml
                .as_ref()
                .is_none_or(crate::server::recgbl::simm::is_constant);
            if siml_is_constant {
                instance.rec_gbl_save_simm();
                // `dbLoadLink(psiml, DBF_USHORT, psimm)`.
                if let Some(v) = siml
                    .as_ref()
                    .filter(|l| guard.admits(l))
                    .and_then(|l| load_constant(l, crate::types::DbFieldType::UShort))
                {
                    let _ = instance
                        .record
                        .put_field_internal("SIMM", v.into_type(crate::types::DbFieldType::Enum));
                }
            }
            // `recGblInitConstantLink(&prec->siol, DBF_<sval>, &prec->sval)` — the
            // records with no SVAL (waveform/aai read into `bptr`, lsi into `val`)
            // load nothing here, exactly as their C `init_record` does.
            if instance.record.get_field("SVAL").is_some() {
                if let (Some(siol), Some(load_type), Some(sval_type)) = (
                    link_of(&instance, "SIOL"),
                    instance.record.siol_load_type(),
                    crate::server::record::record_instance::declared_field_type_of(
                        &*instance.record,
                        "SVAL",
                    ),
                ) {
                    if let Some(v) = guard
                        .admits(&siol)
                        .then(|| load_constant(&siol, load_type))
                        .flatten()
                    {
                        let _ = instance
                            .record
                            .put_field_internal("SVAL", v.into_type(sval_type));
                    }
                }
            }
            // `recGblCheckSimm(pcommon, psscn, *poldsimm, *psimm)`: a record loaded
            // with `field(SIML,"1")` starts in simulation, so its SCAN and SSCN are
            // already swapped by the time the IOC reaches runtime.
            siml_is_constant
        };
        if siml_is_constant {
            self.with_frame(rec, |frame| {
                self.apply_simm_scan_swap(frame, &mut ProcStack::new())
            });
        }
    }

    /// C `readValue`/`writeValue` up to the arm of `switch (prec->simm)`: the
    /// `if (!prec->pact)` SIML read (`recGblGetSimm`, or the record's own
    /// `dbGetLink`) and the SDLY test. Each direction's caller takes it at
    /// its own C point and performs the arm.
    ///
    /// The [`PactExit`] it hands back carries the put-notify parked on an SDLY
    /// window. The caller carries it to the cycle's `recGblFwdLink` tail; the
    /// release cannot silently drop it (`#[must_use]`), which is what stranded
    /// it here before.
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn check_simulation_mode(
        &self,
        guard: &mut DataGuard<'_>,
        rec: InFrame<'_>,
        simm: &crate::server::record::record_instance::SimmBlock,
        visited: &mut ProcStack,
    ) -> (SimSwitch, crate::server::record::PactExit) {
        // The steady cycle: SIMM is NO, SIML is no link that must be read
        // (constant, or PACT held), and no SSCN swap is owed — one cell read
        // and the cached SIML parse, nothing else.
        {
            let instance = guard.hold();
            let pact_held = instance.holds_pact();
            if instance.common.sscn.is_unset()
                && instance
                    .record
                    .simm_cells()
                    .is_some_and(|cells| cells.simm == 0)
                && (pact_held || instance.siml_has_const_lset())
            {
                return (SimSwitch::No, instance.pact_exit_without_release());
            }
        }
        self.simulate_or_resolve(guard, rec, simm, visited)
    }

    #[inline(never)]
    fn simulate_or_resolve(
        &self,
        guard: &mut DataGuard<'_>,
        rec: InFrame<'_>,
        simm: &crate::server::record::record_instance::SimmBlock,
        visited: &mut ProcStack,
    ) -> (SimSwitch, crate::server::record::PactExit) {
        // Read SIML, SIMS, SDLY from the record. SIOL is parsed further down,
        // on the paths that read or write it.
        //
        // When no SIML read has to leave the lock — PACT held, or a constant
        // SIML whose C `dbGetLink` delivers nothing — the whole SIMM sequence
        // (`recGblSaveSimm`, the constant read, `recGblCheckSimm`, the mode
        // dispatch) runs under this one guard and comes back as `resolved`.
        let (siml_link, sims, sdly, pact_held, resolved) = {
            // Exclusive, not shared: a SIML/SIOL put emptied the parse slot
            // and it is refilled here, the one stage that reads those links.
            let instance = guard.hold();
            // The entry gate — the record's DECLARATION of SIMM — is the
            // caller's `plan.simm`, and reaching here IS that declaration. C's
            // `readValue`/`writeValue` exists only on a record whose dbd
            // declares SIMM and dispatches on SIMM alone; the SIML/SIOL links
            // are read INSIDE that dispatch, never as a precondition for it.
            // Gating on "SIML and SIOL are both empty" (the pre-fix gate) made
            // `caput REC.SIMM 1` + `caput REC.SVAL 42` — simulate against a
            // constant, the standard idiom — a complete no-op on every record,
            // because an unset SIOL is exactly the case C serves from SVAL
            // (R12-61).
            // C `prec->pact` at process entry — the value every readValue/
            // writeValue simulation guard keys on. The framework holds the
            // `processing` flag across an async wait owned by PACT (the SDLY
            // defer, the ODLY/swait ReprocessAfter), and the entry guard in
            // `process_record_with_links_inner` lets only such a held
            // continuation reach this point with the flag set. A fresh cycle
            // reads `false`; so does a `pact=FALSE` delayed re-trigger that does
            // NOT own PACT (e.g. the bo HIGH one-shot, which re-enters via the
            // same token mechanism but returned `Complete`). So `holds_pact()`
            // is the faithful analog of `prec->pact` — finer than "re-entered via
            // a token" (`is_continuation`), which conflates the PACT-owning
            // continuation with the pact=FALSE re-trigger.
            let pact_held = instance.holds_pact();
            // The two links as C holds them: `prec->siml` / `prec->siol` are
            // `DBLINK`s that `dbInitLink` parsed once and a put re-parses, so
            // `recGblGetSimm` and `readValue`/`writeValue` read a parse, never
            // text: `RecordInstance::sim_link`, the slot a put installs.
            let siml = instance.sim_link(crate::server::record::SimLink::Siml);
            // Carried past the guard only for a SIML that must be read.
            let siml_link = (!pact_held && !crate::server::recgbl::simm::has_const_lset(siml))
                .then(|| siml.clone());
            // SIMS is `DBF_MENU` (`mcaRecord.dbd:391`, `aiRecord.dbd.pod:511`
            // and every other), so read the INDEX and not one chosen carrier:
            // base record types answer `EpicsValue::Short` (`records/ai.rs:310`)
            // while `mca` answers `EpicsValue::Enum`
            // (`mca-rs/src/record/mod.rs:679`). Narrowing on `Short` here read
            // `mca`'s SIMS as the `unwrap_or(0)` default, so a simulated mca
            // raised `SIMM_ALARM` at NO_ALARM whatever the database asked for
            // — silently, since a menu index of 0 is a legal value.
            let cells = instance.record.simm_cells();
            let (sims, sdly) = sims_and_sdly(instance, simm);

            let resolved = siml_link.is_none().then(|| {
                // `recGblSaveSimm` and `recGblCheckSimm` both return on the
                // `*psscn == USHRT_MAX` test, so an unset SSCN owes neither.
                let moved = if pact_held || instance.common.sscn.is_unset() {
                    None
                } else {
                    instance.rec_gbl_save_simm();
                    // A constant SIML delivers nothing: SIMM keeps what it
                    // held, and only `recGblCheckSimm` has work to do.
                    Some(Self::check_simm_under_guard(instance))
                };
                let mode = match cells {
                    Some(cells) => crate::server::recgbl::simm::resolve_sim_mode_at(
                        cells.simm,
                        &*instance.record,
                    ),
                    None => crate::server::recgbl::simm::resolve_sim_mode(&*instance.record),
                };
                (mode, instance.pact_exit_without_release(), moved)
            });

            (siml_link, sims, sdly, pact_held, resolved)
        };
        // A record that is not simulated goes back to the cycle holding the
        // guard it came in with. Everything else below locks the record
        // (or another) itself.
        if !matches!(&resolved, Some((mode, _, None)) if !mode.is_simulated()) {
            guard.release();
        }
        let resolved = resolved.map(|(mode, exit, moved)| {
            if let Some((name, moved)) = moved {
                let result = self.settle_scan_in(rec, moved, visited);
                self.move_scan_for_simm(name, result);
            }
            (mode, exit)
        });

        // Read SIML -> update SIMM, but only when PACT is not held. C resolves
        // the simulation mode in `recGblGetSimm` (`dbGetLink(&prec->siml,
        // DBR_USHORT, &prec->simm, 0, 0)`, reads the SIML link for any type)
        // guarded by `if (!prec->pact)` (aiRecord.c:475 / aoRecord.c:558): SIMM
        // is latched whenever the record re-enters with PACT held and is
        // re-resolved on every `pact=FALSE` entry. Gate the re-read on
        // `!pact_held` to match exactly: on the SDLY async continuation (PACT
        // held) the latch holds, so a SIML source that flips during the delay
        // cannot switch the deferred SIOL round-trip into a real device read;
        // on a `pact=FALSE` delayed re-trigger (the bo HIGH one-shot) the
        // re-resolve runs, matching C's fresh `recGblGetSimm`. The non-held
        // entry persists SIMM via `put_field` below, so a later held
        // continuation reads it back latched. (The pre-fix port only read a
        // `ParsedLink::Db` SIML, ignoring a CA/PVA/constant source.)
        //
        // The read itself goes through the SIMM transition owner
        // (`rec_gbl_get_simm`, C `recGblGetSimm`), which is the ONLY site that
        // writes SIMM.
        if let Some(siml_link) = &siml_link {
            let siml_read_failed = self.rec_gbl_get_simm(rec, siml_link, visited);
            // W10-E5. `busyRecord.c:399-401` returns from `writeValue` on a
            // failed SIML read — BEFORE `write_busy` and before the SIOL
            // `dbPutLink`. So C never reaches the `switch (prec->simm)` below:
            // no device write, no SIOL redirect, no SIMM_ALARM. The LINK_ALARM
            // that `dbGetLink`'s `setLinkAlarm` raised inside `rec_gbl_get_simm`
            // is the cycle's only simulation alarm.
            //
            // Only a record that declares it aborts takes this path — busy. The
            // recGblGetSimm records' equivalent `if (status) return status;` is
            // dead code (recGbl.c:456 always returns 0) and swait never tests
            // the status (swaitRecord.c:402), so both fall through to the switch
            // with SIMM at whatever value it already held.
            if siml_read_failed {
                // Reachable only under `!pact_held`, so no PACT to release —
                // and the exit is read under the same guard as the question,
                // since nothing sits between them.
                let (aborts, exit) = {
                    let instance = rec.read();
                    debug_assert_eq!(
                        simm.aborts_on_failed_siml_read,
                        instance.record.aborts_on_failed_siml_read()
                    );
                    (
                        simm.aborts_on_failed_siml_read,
                        instance.pact_exit_without_release(),
                    )
                };
                if aborts {
                    return (SimSwitch::Aborted, exit);
                }
            }
        }

        // Check SIMM. The dispatch is the record's own C `switch (prec->simm)`,
        // whose legal arms are the choices of ITS SIMM menu — `resolve_sim_mode`
        // is the single owner of that fact.
        let (mode, no_sim_exit) = resolved.unwrap_or_else(|| {
            let instance = rec.read();
            (
                crate::server::recgbl::simm::resolve_sim_mode(&*instance.record),
                instance.pact_exit_without_release(),
            )
        });

        if !mode.is_simulated() {
            return (SimSwitch::No, no_sim_exit); // menuSimmNO
        }

        // C `default:` arm — `recGblSetSevr(prec, SOFT_ALARM, INVALID_ALARM)`
        // and NOTHING else: the device is not substituted, SIOL is never read or
        // written, SIMM_ALARM is not raised and VAL/UDF are untouched. Raise the
        // alarm here (into the PENDING pair, so the body/tail maximizes against
        // it exactly as C does) and tell the caller to suppress the record's I/O
        // stage. This is the arm a `SIMM = 2` (RAW) reaches on the 13 records
        // whose SIMM is `menu(menuYesNo)` — R11-C12 — and the arm ANY
        // out-of-menu SIMM reaches on all of them, since `recGblGetSimm`'s
        // `dbTryGetLink` writes SIMM with no menu validation at all.
        if mode == crate::server::recgbl::simm::SimMode::Illegal {
            let mut instance = rec.write();
            crate::server::recgbl::rec_gbl_set_sevr(
                &mut instance.common,
                crate::server::recgbl::alarm_status::SOFT_ALARM,
                crate::server::record::AlarmSeverity::Invalid,
            );
            return (SimSwitch::Illegal, instance.pact_exit_without_release());
        }

        // The simulated paths below are the only readers of SIOL.
        let siol_link = rec
            .read()
            .sim_link(crate::server::record::SimLink::Siol)
            .clone();

        // epics-base 7.0.7 (SIMM menu):
        //   1 = YES — read/write via SIOL using the cooked VAL
        //   2 = RAW — read/write via SIOL using the raw RVAL when the
        //             record carries one (ai/ao only); falls back to
        //             VAL when no RVAL is present. Mirrors the C
        //             implementation, which treats records lacking
        //             a raw value as "YES" since there's nothing
        //             else to copy.
        let raw_mode = mode == crate::server::recgbl::simm::SimMode::Raw;

        // SDLY async simulation — C `aiRecord.c::readValue` (488) /
        // `aoRecord.c::writeValue` (571): `if (prec->pact || prec->sdly < 0)`
        // takes the synchronous SIOL branch; otherwise (`!pact && sdly >= 0`)
        // it schedules `callbackRequestProcessCallbackDelayed(..., sdly)` and
        // sets `pact = TRUE`. Key the defer on the same `!pact_held && sdly >= 0`
        // as C: a non-held entry (fresh cycle, or a `pact=FALSE` re-trigger)
        // with a non-negative SDLY defers the whole SIOL round-trip (input read
        // OR output write — both C paths share this branch) by `SDLY` seconds
        // and holds PACT; the resulting PACT-held pass takes the synchronous
        // branch, whose caller releases PACT after its SIOL I/O.
        let exit = rec.read().pact_exit_without_release();
        if !pact_held && sdly >= 0.0 {
            return (
                SimSwitch::Defer {
                    delay: crate::runtime::time::duration_from_secs(sdly),
                    sims,
                },
                exit,
            );
        }
        (
            SimSwitch::Simulate(SimArm {
                siol: siol_link,
                sims,
                raw_mode,
            }),
            exit,
        )
    }

    /// C mca `readValue`'s link half (`mcaRecord.c:1106-1129`), for a device
    /// that answered [`ReadStart::ReadValue`]: the SIML read, which no `pact`
    /// guards, the arm of `switch (pmca->simm)` it takes, and that arm's SIOL
    /// read and alarms, SIMM_ALARM after the read.
    ///
    /// [`ReadStart::ReadValue`]: crate::server::device_support::ReadStart::ReadValue
    fn read_value_links(
        &self,
        rec: InFrame<'_>,
        visited: &mut ProcStack,
    ) -> crate::server::device_support::SimRead {
        use crate::server::device_support::SimRead;
        use crate::server::recgbl::simm::SimMode;
        use crate::server::record::SimLink;
        let siml = rec.read().sim_link(SimLink::Siml).clone();
        if !crate::server::recgbl::simm::has_const_lset(&siml)
            && self.rec_gbl_get_simm(rec, &siml, visited)
        {
            return SimRead::Failed;
        }
        let (mode, siol, sims) = {
            let instance = rec.read();
            let sims = rec
                .process_plan()
                .simm
                .map_or(0, |simm| sims_and_sdly(&instance, &simm).0);
            (
                crate::server::recgbl::simm::resolve_sim_mode(&*instance.record),
                instance.sim_link(SimLink::Siol).clone(),
                sims,
            )
        };
        let raise = |stat, sevr| {
            crate::server::recgbl::rec_gbl_set_sevr(&mut rec.write().common, stat, sevr);
        };
        match mode {
            SimMode::No => SimRead::Device,
            SimMode::Illegal => {
                raise(
                    crate::server::recgbl::alarm_status::SOFT_ALARM,
                    crate::server::record::AlarmSeverity::Invalid,
                );
                SimRead::Failed
            }
            SimMode::Yes | SimMode::Raw => {
                let fetch = self.db_get_link_in(rec, "SIOL", &siol, visited);
                raise(
                    crate::server::recgbl::alarm_status::SIMM_ALARM,
                    crate::server::record::AlarmSeverity::from_u16(sims as u16),
                );
                SimRead::Siol {
                    fetch,
                    db_link: siol.link_type_after_init()
                        == crate::server::record::DbLinkType::DbLink,
                }
            }
        }
    }

    /// An input's `readValue` at the top of `process()`: the SIML read and the
    /// arm of `switch (prec->simm)` it takes, with the SIOL read done here when
    /// the arm simulates.
    fn read_value_simulation(
        &self,
        guard: &mut DataGuard<'_>,
        rec: InFrame<'_>,
        simm: &crate::server::record::record_instance::SimmBlock,
        visited: &mut ProcStack,
    ) -> (SimOutcome, crate::server::record::PactExit) {
        let (switch, exit) = self.check_simulation_mode(guard, rec, simm, visited);
        match switch {
            SimSwitch::No => (SimOutcome::NotSimulated, exit),
            // `readValue` returned before any I/O: the `default:` arm, or a
            // failed SIML read on a record whose support aborts on it.
            SimSwitch::Aborted | SimSwitch::Illegal => {
                let siol = rec
                    .read()
                    .sim_link(crate::server::record::SimLink::Siol)
                    .clone();
                (SimOutcome::IllegalMode { siol }, exit)
            }
            SimSwitch::Defer { delay, .. } => (SimOutcome::DeferRead(delay), exit),
            SimSwitch::Simulate(arm) => {
                let (outcome, released) = self.simulate_input(rec, arm, visited);
                (outcome, exit.merge(released))
            }
        }
    }

    /// The YES/RAW arm of an input's `readValue`, on its synchronous branch.
    fn simulate_input(
        &self,
        rec: InFrame<'_>,
        arm: SimArm,
        visited: &mut ProcStack,
    ) -> (SimOutcome, crate::server::record::PactExit) {
        let SimArm {
            siol: siol_link,
            sims,
            raw_mode,
        } = arm;
        // swait: the simulation replaces the record's input STAGE, not its
        // whole cycle. Declared by the record, not by a type-name list — the
        // classification is a property of where C put the SIOL read.
        let input_stage = rec.process_plan().substitutes_input_stage_when_simulating;

        // INPUT-STAGE record (swait). C `swaitRecord.c:415-422`:
        //
        // ```c
        // } else {      /* SIMULATION MODE */
        //     status = dbGetLink(&(pwait->siol),DBR_DOUBLE,&(pwait->sval),0,0);
        //     if (status==0) {
        //         pwait->val=pwait->sval;
        //         pwait->udf=FALSE;
        //     }
        //     recGblSetSevr(pwait,SIMM_ALARM,pwait->sims);
        // }
        // ```
        //
        // The read substitutes `fetch_values()` + `calcPerform()` and nothing
        // else, so this performs exactly those four lines and hands the cycle
        // back: the OOPT switch, `execOutput`, the monitors and the forward link
        // all still come from the record's own `process()`. SIMM_ALARM goes into
        // the PENDING alarm (`rec_gbl_set_sevr` is C's MAXIMIZE) before the body
        // runs, so a body-raised alarm maximizes against it exactly as in C.
        if input_stage {
            // C `swaitRecord.c:416` reads SIOL with a plain `dbGetLink`, so a
            // FAILED read runs `setLinkAlarm` (dbLink.c:320) inside the read —
            // LINK_ALARM/INVALID with AMSG "field SIOL", raised BEFORE the
            // SIMM_ALARM below because that is swait's order (`dbGetLink` at
            // `swaitRecord.c:416`, then `recGblSetSevr(SIMM_ALARM, sims)` at
            // `:421`) — the opposite of the base records. `rec_gbl_set_sevr*` is
            // strict-greater, so with `SIMS = INVALID` the LINK_ALARM raised
            // first WINS the tie here and swait publishes
            // STAT=LINK/AMSG="field SIOL", where a longin publishes STAT=SIMM.
            // Compiled C confirms both.
            let fetch = self.db_get_link_in(rec, "SIOL", &siol_link, visited);
            let mut instance = rec.write();
            // C `:417-420` — `if (status == 0) { val = sval; udf = FALSE; }`.
            // A CONSTANT (or unset) SIOL is `status == 0` with SVAL untouched
            // (`dbConstGetValue`), so it still copies SVAL into VAL; only a
            // FAILED read changes neither VAL nor UDF. The SIMM_ALARM below is
            // unconditional either way.
            if fetch.is_ok() {
                if let crate::server::recgbl::simm::LinkFetch::Value(v) = fetch {
                    let sval = EpicsValue::Double(v.to_f64().unwrap_or(0.0));
                    let _ = instance.record.put_field_internal("SVAL", sval);
                }
                if let Some(sval) = instance.record.get_field("SVAL") {
                    let _ = instance.record.land_simulated_value(sval);
                }
                instance.common.udf = 0;
            }
            let sev = crate::server::record::AlarmSeverity::from_u16(sims as u16);
            crate::server::recgbl::rec_gbl_set_sevr(
                &mut instance.common,
                crate::server::recgbl::alarm_status::SIMM_ALARM,
                sev,
            );
            // swait keeps the cycle going through the uniform body; a held PACT
            // is released at its continuation arm, with its park. Mint the
            // token from the write guard already held — parking_lot is not
            // reentrant, so a fresh `rec.read()` here deadlocks.
            let exit = instance.pact_exit_without_release();
            return (SimOutcome::SimulatedInputStage, exit);
        }

        // SIMM=YES(1) / SIMM=RAW(2): read the SIOL link into VAL/RVAL. C
        // `readValue` for a SIMM-mode INPUT record goes through `dbGetLink`,
        // which dispatches by link type — a local DB target, a CA target (a
        // bare non-local name or an explicit ` CA` link), or a
        // constant. The pre-fix port special-cased a local `ParsedLink::Db`
        // SIOL only, so a non-local or external SIOL never read yet still
        // returned `Simulated` — the record froze with no value and no alarm.
        // Dispatch uniformly through the same link read owner as every other
        // link; the alarm/timestamp/notify tail below now runs for every SIOL
        // link type.
        //
        // `readValue` precedes the body, so the SIOL read + convert are done
        // in place and the caller short-circuits.
        let read_status = {
            // C `readValue` raises the SIMM severity at the TOP of the
            // `case menuYesNoYES:` arm — BEFORE the SIOL read
            // (`longinRecord.c:414` `recGblSetSevr(prec, SIMM_ALARM, prec->sims)`,
            // then `:416` `dbGetLink(&prec->siol, ...)`); likewise ai, mbbi,
            // histogram, waveform. That ORDER is load-bearing, not cosmetic:
            // `recGblSetSevr` is strict-greater, so when the SIOL read fails and
            // raises LINK_ALARM/INVALID (below), an already-pending
            // SIMM_ALARM/INVALID (`SIMS = INVALID`) WINS the tie and the record
            // publishes STAT=SIMM_ALARM — while with the default
            // `SIMS = NO_ALARM` nothing is pending, so LINK_ALARM/INVALID lands
            // and the broken SIOL is reported.
            crate::server::recgbl::rec_gbl_set_sevr(
                &mut rec.write().common,
                crate::server::recgbl::alarm_status::SIMM_ALARM,
                crate::server::record::AlarmSeverity::from_u16(sims as u16),
            );

            // Read from SIOL -> SVAL -> VAL/RVAL. Uniform across Db (with
            // locality fallback) / Ca / Pva / constant via `fetch_link`
            // (C `dbGetLink`), which keeps C's three outcomes apart: a value,
            // a CONSTANT link's "status 0 with the buffer untouched", and a
            // failure. Converted to the record's declared request: stringin
            // reads SIOL with `DBR_STRING` (`stringinRecord.c:208`), lsi via
            // `dbGetLinkLS` (`lsiRecord.c:244`).
            let request = rec.read().record.input_link_request("SIOL");
            let mut siol_time = None;
            let fetch = self.db_get_link_requested(
                rec,
                "SIOL",
                &siol_link,
                request,
                visited,
                Some(&mut siol_time),
            );
            // The read itself raised C's `setLinkAlarm` (dbLink.c:319 ->
            // `recGblSetSevrMsg(LINK_ALARM, INVALID_ALARM, "field SIOL")`) on a
            // FAILED fetch. For a base record that is AFTER the SIMM_ALARM
            // above (`longinRecord.c:414` then `:416`), so with
            // `SIMS = INVALID` the equal-severity LINK_ALARM loses the tie and
            // STAT stays SIMM.
            //
            // The tail's `recGblGetTimeStampSimm` owes its TSEL read here, after
            // the SIOL read that stands in for the device read and before the
            // guard the store runs under.
            let (tsel, siol_stamp) =
                self.read_sim_stamp(rec, &siol_link, fetch.is_ok().then_some(siol_time), visited);
            let mut instance = rec.write();

            // C's SIOL read buffer is `&prec->sval` on every scalar SIML/SIOL
            // record (`longinRecord.c:416` `dbGetLink(&prec->siol, DBR_LONG,
            // &prec->sval)`, then `prec->val = prec->sval`). The records with
            // no SVAL field read straight into the value —
            // `waveform`/`aai` into `bptr` (waveformRecord.c:351), `lsi` into
            // `val` (lsiRecord.c:244) — so for them the fetched value IS the
            // landed value and a constant SIOL lands nothing.
            //
            // Routing the read through SVAL is what makes `caput REC.SIMM 1;
            // caput REC.SVAL 42` work (R12-61): the unset SIOL delivers no
            // data (status 0), and C's `val = sval` then publishes the SVAL
            // the operator wrote.
            let has_sval = instance.record.has_sval();
            let mut fetch_ok = fetch.is_ok();
            // `Some(v)` is a value that goes straight to the landing (no SVAL);
            // `Sval` is one already in SVAL, copied to the landing below.
            enum Fetched {
                Direct(EpicsValue),
                Sval,
                None,
            }
            let landed = match fetch {
                crate::server::recgbl::simm::LinkFetch::Value(v) => {
                    if !has_sval {
                        Fetched::Direct(v)
                    } else if instance.record.put_field_internal("SVAL", v).is_ok() {
                        Fetched::Sval
                    } else {
                        // SVAL's type is C's `dbrType` (mbbiDirect declares its
                        // own), so a value SVAL refuses is the conversion
                        // `dbGetLink` fails inside the read.
                        crate::server::recgbl::rec_gbl_set_link_alarm(&mut instance.common, "SIOL");
                        fetch_ok = false;
                        Fetched::None
                    }
                }
                crate::server::recgbl::simm::LinkFetch::NoData if has_sval => Fetched::Sval,
                crate::server::recgbl::simm::LinkFetch::NoData
                | crate::server::recgbl::simm::LinkFetch::Failed => Fetched::None,
            };

            let target_supports_raw = !matches!(landed, Fetched::None)
                && raw_mode
                && instance.record.get_field("RVAL").is_some();
            let raw_value = match landed {
                Fetched::Direct(v) => Some(v),
                Fetched::Sval if target_supports_raw => instance.record.sval_as_rval(),
                Fetched::Sval => {
                    let _ = instance.record.land_sval();
                    None
                }
                Fetched::None => None,
            };
            if let Some(siol_val) = raw_value {
                if target_supports_raw {
                    // PR #ac92e3e follow-up: SIMM=RAW on records
                    // with RVAL (ai/ao/etc.) writes the raw value
                    // into RVAL and runs the record's own
                    // process() so the LINR / ESLO / EOFF / ASLO
                    // / AOFF conversion chain computes VAL. The
                    // pre-fix path additionally called set_val
                    // here, which overwrote VAL with the raw
                    // count and silently bypassed conversion —
                    // the visible failure mode was "SIMM=RAW
                    // simulation returns counts instead of EGU".
                    //
                    // Coerce to RVAL's native DBR type before
                    // put_field — ai.RVAL is Long, but SIOL on a
                    // soft channel typically yields Double. Without
                    // the coerce step the put_field rejects with
                    // TypeMismatch and leaves RVAL at 0, so
                    // process() computes VAL = 0*ESLO + EOFF
                    // (the offset only), not the intended
                    // RAW*ESLO + EOFF.
                    let rval_type = crate::server::record::record_instance::declared_field_type_of(
                        instance.record.as_ref(),
                        "RVAL",
                    )
                    .unwrap_or(crate::types::DbFieldType::Long);
                    // C parity (aiRecord.c:495): `rval = (long)floor(sval)`.
                    // Rust `convert_to(Long)` truncates toward zero,
                    // diverging for negative bipolar-ADC raw values
                    // (sval=-1.5 → C: -2, Rust as-cast: -1).
                    // Floor explicitly when narrowing a float to
                    // an integer RVAL; `(long)` then `epicsInt32` is
                    // `f64_to_c_long`'s low 32 bits, not a saturation.
                    let coerced = match (&siol_val, rval_type) {
                        (EpicsValue::Double(d), crate::types::DbFieldType::Long) => {
                            EpicsValue::Long(crate::types::c_cast::f64_to_c_long(d.floor()) as i32)
                        }
                        (EpicsValue::Double(d), crate::types::DbFieldType::Int64) => {
                            EpicsValue::Int64(d.floor() as i64)
                        }
                        (EpicsValue::Float(d), crate::types::DbFieldType::Long) => {
                            EpicsValue::Long(crate::types::c_cast::f64_to_c_long(
                                (*d as f64).floor(),
                            ) as i32)
                        }
                        (EpicsValue::Float(d), crate::types::DbFieldType::Int64) => {
                            EpicsValue::Int64((*d as f64).floor() as i64)
                        }
                        _ if siol_val.db_field_type() != rval_type => {
                            siol_val.convert_to(rval_type)
                        }
                        _ => siol_val,
                    };
                    let _ = instance.record.put_field("RVAL", coerced);
                    let _ = instance.process_and_drain();
                } else {
                    // Records without RVAL fall back to SIMM=YES semantics: the
                    // SIOL value lands where C's `readValue` lands it — VAL for
                    // the base records (`longinRecord.c:417` `val = sval`), SGNL
                    // plus the bin increment for `histogram`
                    // (`histogramRecord.c:385` + `:219`). `land_simulated_value`
                    // is the single owner of that assignment; no conversion to
                    // run either way.
                    let _ = instance.record.land_simulated_value(siol_val);
                }
            }

            // Simulation alarm + per-field monitor tail — see
            // `sim_process_tail`. C raises `recGblSetSevr(prec, SIMM_ALARM,
            // prec->sims)` at the TOP of the SIMM branch, BEFORE the SIOL read
            // (longinRecord.c:413-414), and `process()` runs its
            // timestamp/alarm/monitor/forward-link tail whatever the read
            // returned — so the tail is unconditional, not gated on a value
            // having landed (R12-61). UDF is the one part C does gate on the
            // read's status (`if (status == 0) prec->udf = FALSE`), and a
            // constant SIOL is status 0.
            sim_process_tail(
                &mut instance,
                tsel,
                siol_stamp,
                fetch_ok,
                rec.process_plan(),
                rec.rdes(),
            );
            if fetch_ok {
                Ok(())
            } else {
                Err(DbStatus::FAILED)
            }
        };

        let exit = rec.read().pact_exit_without_release();
        (SimOutcome::Simulated(read_status), exit)
    }
}

/// SIMS and SDLY as `readValue`/`writeValue` read them.
fn sims_and_sdly(
    instance: &RecordInstance,
    simm: &crate::server::record::record_instance::SimmBlock,
) -> (i16, f64) {
    match instance.record.simm_cells() {
        Some(cells) => (cells.sims, cells.sdly),
        None => (
            instance
                .resolve_field_upper_at("SIMS", simm.sims)
                .and_then(|v| v.to_menu_index())
                .unwrap_or(0),
            // SDLY ("Sim. Mode Async Delay", DBF_DOUBLE, dbd initial
            // "-1.0"). Absent on record types whose SIMM group Rust
            // does not yet fully model — default to -1.0
            // (synchronous) so the async branch is a no-op there.
            instance
                .resolve_field_upper_at("SDLY", simm.sdly)
                .and_then(|v| v.to_f64())
                .unwrap_or(-1.0),
        ),
    }
}

/// The arm an output's `writeValue` takes on its PACT pass: `if (!prec->pact)`
/// skips `recGblGetSimm`, so `switch (prec->simm)` reads the SIMM the first
/// pass latched (`aoRecord.c:558-580`). Raises the arm's alarm; never
/// [`SimSwitch::Defer`] or [`SimSwitch::Aborted`].
fn pact_pass_sim_switch(
    instance: &mut RecordInstance,
    simm: &crate::server::record::record_instance::SimmBlock,
) -> SimSwitch {
    use crate::server::recgbl::simm::SimMode;
    match crate::server::recgbl::simm::resolve_sim_mode(&*instance.record) {
        SimMode::No => SimSwitch::No,
        SimMode::Illegal => {
            crate::server::recgbl::rec_gbl_set_sevr(
                &mut instance.common,
                crate::server::recgbl::alarm_status::SOFT_ALARM,
                crate::server::record::AlarmSeverity::Invalid,
            );
            SimSwitch::Illegal
        }
        mode => {
            let (sims, _) = sims_and_sdly(instance, simm);
            raise_simm_alarm(&mut instance.common, sims);
            SimSwitch::Simulate(SimArm {
                siol: instance
                    .sim_link(crate::server::record::SimLink::Siol)
                    .clone(),
                sims,
                raw_mode: mode == SimMode::Raw,
            })
        }
    }
}

/// `recGblSetSevr(prec, SIMM_ALARM, prec->sims)`, which the YES/RAW arm of an
/// output's `writeValue` raises first.
fn raise_simm_alarm(common: &mut crate::server::record::CommonFields, sims: i16) {
    crate::server::recgbl::rec_gbl_set_sevr(
        common,
        crate::server::recgbl::alarm_status::SIMM_ALARM,
        crate::server::record::AlarmSeverity::from_u16(sims as u16),
    );
}

/// A record's `TSEL` link, read under its guard for a use after it.
struct TselLink {
    link: Arc<crate::server::record::ParsedLink>,
    /// C `DBLINK_FLAG_TSELisTIME`.
    is_time: bool,
}

/// What `recGblGetTimeStampSimm`'s simulation arm (`recGbl.c:332-346`) stamps a
/// record whose `TSE` is `epicsTimeEventDeviceTime`, read before the data
/// guard because the source's time is another record's.
#[derive(Clone, Copy)]
enum SiolStamp {
    /// A constant SIOL: `epicsTimeGetCurrent`.
    Now,
    /// `dbGetTimeStampTag(siol, &time, &utag)`.
    From(crate::types::WallTime, Option<u64>),
    /// The read failed: C errlogs and leaves `time` alone.
    Keep,
}

impl SiolStamp {
    fn apply(self, common: &mut crate::server::record::CommonFields) {
        match self {
            SiolStamp::Now => common.time = crate::types::WallTime::now(),
            SiolStamp::From(time, utag) => {
                common.time = time;
                if let Some(utag) = utag {
                    common.utag = utag;
                }
            }
            SiolStamp::Keep => {}
        }
    }
}

/// C's IVOA test at an output record's `writeValue` call site
/// (`aoRecord.c:196-217`): whether an INVALID `sev` vetoes the output.
/// `Set output to IVOV` stores IVOV only on a first pass (`if (prec->pact ==
/// FALSE)`), not on the pass that completes an asynchronous write.
#[cfg_attr(not(debug_assertions), inline(always))]
fn ivoa_skips_output(
    instance: &mut RecordInstance,
    sev: crate::server::record::AlarmSeverity,
    first_pass: bool,
) -> bool {
    sev == crate::server::record::AlarmSeverity::Invalid
        && invalid_output_action(instance, first_pass)
}

#[cold]
#[inline(never)]
fn invalid_output_action(instance: &mut RecordInstance, first_pass: bool) -> bool {
    let ivoa = instance
        .record
        .get_field("IVOA")
        .and_then(|v| v.to_menu_index())
        .unwrap_or(0);
    match ivoa {
        1 => true, // Don't drive outputs
        2 => {
            // Set output to IVOV. Each record type knows
            // which field its OUT writeback consumes — see
            // [`Record::apply_invalid_output_value`]. The
            // earlier path special-cased `calcout`
            // (OVAL) and fell back to `set_val` (VAL) for
            // every other record. That hid a real bug:
            // ao/lso/bo/mbbo/busy left their OVAL/RVAL
            // staging field stale, so the OUT writeback —
            // which reads `OVAL.or(VAL)` — sent the
            // pre-IVOA value to the linked record. Per-type
            // overrides now apply IVOV to the field that
            // matches the C convention.
            // C's IVOA=2 arm cannot fail. It is a plain store into the
            // record's own fields — `prec->val = prec->ivov`
            // plus the mask conversion (`boRecord.c:231-238`),
            // `strncpy(prec->val, prec->ivov, sizv-1)` plus
            // `len` (`lsoRecord.c:131-137`) — with C's only
            // failure arm reserved for an ILLEGAL IVOA choice
            // (`boRecord.c:241-244`), which this `match` has
            // already excluded. So an `Err` here is a port bug
            // in the record's `apply_invalid_output_value` /
            // `put_field` pair, never a runtime condition, and
            // discarding it silently is what let lso's arm be a
            // complete no-op for a whole round: `put_field` had
            // no `"OVAL"` case, so the `?` returned
            // `FieldNotFound` before VAL was ever written and
            // the record kept its stale value with no monitor.
            // Loud in test/debug; release behaviour unchanged,
            // because C has no alarm for this case to copy.
            if first_pass && let Some(ivov) = instance.record.get_field("IVOV") {
                let applied = instance.apply_invalid_output_value_and_drain(ivov);
                debug_assert!(
                    applied.is_ok(),
                    "{}: IVOA=Set_output_to_IVOV could not apply IVOV: {:?}",
                    instance.record.record_type(),
                    applied.err()
                );
            }
            false
        }
        _ => false, // Continue normally
    }
}

/// The alarm C's `readValue`/`writeValue` raises through the device's
/// `processXxx` (a PENDING raise that this cycle's `monitor()` commits).
///
/// C's record raises nothing on a failed `read_ai`/`write_ao` (aiRecord.c:482,
/// aoRecord.c:565): the device's own alarm is the failure's, and a device
/// that reports none leaves the record unalarmed.
#[cfg_attr(not(debug_assertions), inline(always))]
fn apply_device_alarm(instance: &mut RecordInstance, is_soft: bool) {
    if !is_soft {
        apply_hard_device_alarm(instance);
    }
}

/// [`apply_device_alarm`] for a device that is not soft, out of line so a
/// soft record pays a branch and not this frame.
fn apply_hard_device_alarm(instance: &mut RecordInstance) {
    let Some(alarm) = instance.device.here().and_then(|d| d.last_alarm()) else {
        return;
    };
    crate::server::recgbl::rec_gbl_set_sevr_msg(
        &mut instance.common,
        alarm.stat,
        crate::server::record::AlarmSeverity::from_u16(alarm.sevr),
        alarm.msg,
    );
}

/// A refused `read_begin`'s alarm: the device's own, with READ_ALARM and
/// INVALID filling what it left unset, as C `processAi` maps a refused
/// `queueRequest` through `asynStatusToEpicsAlarm` (asynEpicsUtils.c:234-266).
fn apply_refused_read_alarm(instance: &mut RecordInstance) {
    use crate::server::recgbl::alarm_status::{NO_ALARM, READ_ALARM};
    use crate::server::record::AlarmSeverity;
    let alarm = instance.device.here().and_then(|d| d.last_alarm());
    let (stat, sevr, msg) = alarm.map_or((NO_ALARM, 0, ""), |a| (a.stat, a.sevr, a.msg));
    let stat = if stat == NO_ALARM { READ_ALARM } else { stat };
    let sevr = match AlarmSeverity::from_u16(sevr) {
        AlarmSeverity::NoAlarm => AlarmSeverity::Invalid,
        sevr => sevr,
    };
    crate::server::recgbl::rec_gbl_set_sevr_msg(&mut instance.common, stat, sevr, msg);
}

/// Shared tail of a simulated (`SIMM` != NO) process cycle — the part of
/// C `process()` that still runs when `readValue`/`writeValue` divert to
/// the SIOL (`aiRecord.c` and every SIML/SIMM-bearing record):
/// `checkAlarms`, `recGblResetAlarms` and `monitor()`, so the simulated value
/// still trips its own limit/state alarms and the alarms the SIMM branch
/// already raised maximize against them.
///
/// The tail raises NO alarm of its own. Every alarm a simulated cycle can
/// raise — SIMM_ALARM at SIMS on the YES/RAW arms, LINK_ALARM on a failed SIOL
/// `dbGetLink`, SOFT_ALARM/INVALID on the `default:` arm — is raised by
/// `check_simulation_mode` at the point C raises it, because
/// `recGblSetSevr` is a strict-greater MAXIMIZE and the ORDER of those calls
/// decides equal-severity ties (W10-E4). Folding the SIMM raise in here instead
/// silently reordered it after the SIOL read.
///
/// The posting masks are per-field, identical to the async-completion
/// path (`complete_async_record`):
///
/// * the deadband-tracked field (default `VAL`) posts the classes that
///   actually fired — MDEL → `DBE_VALUE`, ADEL → `DBE_LOG`, alarm
///   movement → `DBE_ALARM` (C `recGblResetAlarms` `val_mask`); the
///   lsi/lso explicit change gate, MPST/APST always-post override, and
///   binary always-post route through the same hooks as those paths;
/// * `SEVR` posts `DBE_VALUE` only on a sevr change; `STAT`/`AMSG`
///   share a mask carrying `DBE_ALARM` (sevr/amsg moved) and/or
///   `DBE_VALUE` (stat moved); `ACKS` posts `DBE_VALUE` when the reset
///   raised it (recGbl.c:202-222);
/// * subscribed auxiliary fields post on value change with
///   `DBE_VALUE|DBE_LOG` plus the cycle's alarm bits (C change-detected
///   posts in each record's `monitor()`, e.g. ai `oraw != rval`), and
///   `UDF` rides along with the union of the cycle's posted classes.
///
/// The pre-fix tails (duplicated across the input and output SIMM
/// branches) pushed `VAL`/`SEVR`/`STAT` unconditionally with one shared
/// `DBE_VALUE|DBE_ALARM` mask and discarded the `rec_gbl_reset_alarms`
/// result — every simulated cycle re-sent unchanged alarm fields,
/// stamped `DBE_ALARM` on cycles whose alarm state never moved, and
/// bypassed the MDEL/ADEL deadband entirely.
fn sim_process_tail(
    instance: &mut RecordInstance,
    tsel: super::TselStamp,
    siol_stamp: SiolStamp,
    clear_udf: bool,
    plan: &crate::server::record::record_instance::ProcessPlan,
    rdes: &crate::server::record::record_instance::RecordDesc,
) {
    let alarms_first = plan.stamp_point == StampPoint::AfterAlarms;
    // `read_sim_stamp` already returned `Keep` for a `.TIME` TSEL
    // (`recGbl.c:321`) and for any TSE but device time.
    let stamp = |inst: &mut RecordInstance| {
        let stored = tsel.stamp(&inst.name, &mut inst.common, || false);
        siol_stamp.apply(&mut inst.common);
        if stored {
            inst.hand_cycle_stamp();
        }
    };
    if !alarms_first {
        stamp(&mut *instance);
    }
    // C clears UDF only on a `status == 0` SIOL read (`longinRecord.c:418`) —
    // for most records a failed read leaves the record undefined. The array
    // records are the exception: their `process()` clears UDF itself, after
    // `readValue` returns and whatever its status (waveformRecord.c:144,
    // aaiRecord.c:174, aaoRecord.c:165). They declare that with
    // `clears_udf_unconditionally`, which is the record's own C, not a
    // framework choice. ai instead re-derives it from VAL, folding
    // `readValue`'s 2 into 0 first (`aiRecord.c:158-161`), so a NaN SIOL value
    // leaves it undefined: the rule a dset's computed read takes.
    if clear_udf {
        instance.common.udf = if rdes.rederives_udf_on_computed_read(&*instance.record) {
            instance.record.value_is_undefined() as u8
        } else {
            0
        };
    }
    if instance.record.clears_udf_unconditionally() {
        instance.common.udf = 0;
    }

    {
        let inst = &mut *instance;
        inst.record.check_alarms(&mut inst.common);
    }
    instance.evaluate_alarms();
    if alarms_first {
        stamp(&mut *instance);
    }
    let mut cycle_snapshot = crate::server::record::ProcessSnapshot::new();
    let cycle_alarm_posts = instance.monitor_cycle(&mut cycle_snapshot);
    publish_cycle(instance, &cycle_snapshot, cycle_alarm_posts);
}

/// [`DataGuard`]'s drain, out of line so the cycle of every other type carries
/// none of it. A panic is not a cycle that posts.
#[cold]
#[inline(never)]
fn post_hand_marks(guard: &mut DataGuard<'_>) {
    if !std::thread::panicking() {
        super::field_io::emit_cycle_posts(guard.hold());
    }
}

/// What a cycle has yet to do before it ends.
#[derive(Default)]
enum Owes {
    /// Nothing: it has not reached C's `recGblFwdLink` paths, has run its
    /// tail, or another pass will.
    #[default]
    Nothing,
    /// C's `recGblFwdLink` tail.
    Tail(PactExit),
    /// That tail, and `prec->pact = FALSE` before it: a resumed cycle, until
    /// it releases PACT or holds it for the next one.
    Release,
}

/// The single finalizer for a process cycle, for every path that can end one.
///
/// **Invariant:** a cycle that ENDS runs [`PvDatabase::end_process_cycle`]
/// exactly once — C reaches `recGblFwdLink` (`recGbl.c:295-302`) on every path
/// that ends a cycle, and only there does `putf` clear, the wait-set `leave`,
/// and the next queued `processNotify` restart. A non-zero record status does
/// not exempt a cycle: `subRecord.c:145-167` runs the whole tail on any status
/// but the documented async `1`.
///
/// A guard and not a call because the tail sits BELOW fallible exits —
/// `run_registered_subroutine()?` and `record.process()?` — that no explicit
/// site covers. `#[must_use]` on [`PactExit`] cannot stand in for it: that
/// lint fires on an unused *expression*, and each of those paths drops a
/// `let`-bound token, which warns about nothing.
///
/// Declared BEFORE any `rec.write()` in the cycle body, so Rust's
/// reverse-declaration drop order puts the record's DATA lock down first and
/// this second; `end_process_cycle` takes that lock itself, and
/// `parking_lot::RwLock` is not reentrant.
///
/// Two ways to leave without the `Drop` firing, both explicit at the site:
/// [`Self::take`] for a site that ends the cycle its own way, and
/// [`Self::hand_off_to_async_completion`] for the async-output early return,
/// which does not end the cycle at all — `complete_async_record_inner` does,
/// later, from its own token.
///
/// It owns the PACT a resumed cycle comes back under as well ([`Owes`]).
struct CycleEndGuard<'a> {
    db: &'a PvDatabase,
    name: &'a [u8],
    rec: InFrame<'a>,
    owes: Owes,
    /// Whether the frame the cycle runs in claimed `rec` on the chain: what
    /// a cycle that parks hands its continuation to unwind.
    claimed: bool,
    /// The record is inside its `process()` for as long as this guard lives.
    /// A field, so that the mark is put back after [`Self::drop`] has run the
    /// cycle's end.
    in_process: PactHold<'a>,
}

impl<'a> CycleEndGuard<'a> {
    fn new(db: &'a PvDatabase, name: &'a [u8], rec: InFrame<'a>, claimed: bool) -> Self {
        Self {
            db,
            name,
            rec,
            owes: Owes::Nothing,
            claimed,
            in_process: rec.unframed().hold_in_process(),
        }
    }

    /// The guard of a parked cycle ([`Cont`]), from what it parked with.
    fn resumed(
        db: &'a PvDatabase,
        name: &'a [u8],
        rec: InFrame<'a>,
        claimed: bool,
        owes: Owes,
        in_process_was: bool,
    ) -> Self {
        Self {
            db,
            name,
            rec,
            owes,
            claimed,
            in_process: rec.unframed().resume_in_process(in_process_was),
        }
    }

    /// This cycle is one C's callback resumes at `prset->process`: the PACT the
    /// pass before it left is its to release, on every way out.
    fn resume(&mut self) {
        self.owes = Owes::Release;
    }

    /// C `process()`'s `prec->pact = FALSE`, of a resumed cycle.
    fn release_pact(&mut self, instance: &mut RecordInstance) {
        if matches!(self.owes, Owes::Release) {
            self.owes = Owes::Tail(instance.leave_pact());
        }
    }

    /// `prec->pact = TRUE` ahead of a return: the next pass's to release.
    fn hold_pact(&mut self, instance: &RecordInstance) {
        instance.enter_pact();
        if matches!(self.owes, Owes::Release) {
            self.owes = Owes::Nothing;
        }
    }

    /// Fold a release into the cycle's token at the moment it is minted, so the
    /// exits between here and the tail carry it without a site of their own.
    fn merge_in(&mut self, other: PactExit) {
        self.owes = match std::mem::take(&mut self.owes) {
            Owes::Nothing => Owes::Tail(other),
            Owes::Tail(held) => Owes::Tail(held.merge(other)),
            Owes::Release => Owes::Release,
        };
    }

    /// Disarm and hand the token to a site that ends the cycle itself, with the
    /// data guard given up.
    fn take(&mut self) -> PactExit {
        match std::mem::take(&mut self.owes) {
            Owes::Nothing => PactExit::new(false),
            Owes::Tail(exit) => exit,
            Owes::Release => self.rec.write().leave_pact(),
        }
    }

    /// [`Self::take`] with the data guard at hand, held or not.
    fn take_in(&mut self, guard: &mut DataGuard<'_>) -> PactExit {
        if matches!(self.owes, Owes::Release) {
            self.release_pact(guard.hold());
        }
        self.take()
    }

    /// Disarm because this cycle is NOT ending: the async-output `write_begin`
    /// re-entered PACT and spawned the completion, so
    /// `complete_async_record_inner` owns the tail and mints its own token from
    /// the record when the device write lands.
    fn hand_off_to_async_completion(&mut self) {
        self.owes = Owes::Nothing;
    }
}

impl CycleEndGuard<'_> {
    /// A call this cycle lent the device to unwound. A cycle inside another
    /// leaves that to the other, whose loan it may be.
    #[cold]
    #[inline(never)]
    fn end_loan(&self) {
        if !self.in_process.nested() {
            LoanEnd::new(self.rec.unframed(), LentTo::Call).unwound();
        }
    }

    /// The unwind of a cycle that left with its token still armed — every
    /// normal exit disarms it first.
    #[cold]
    #[inline(never)]
    fn end_armed(&mut self) {
        let exit = self.take();
        let rest = self.rec.read().fwd_link().map(|call| call.rest);
        self.db
            .end_process_cycle(self.name, &mut DataGuard::new(self.rec), exit, rest);
    }
}

/// Ends what a [`DeviceSlot`] lent to a call that unwinds, with every borrow
/// of the record down: the slot would answer for a device that is freed.
pub(super) struct LoanEnd<'a> {
    rec: &'a RecordCell,
    to: LentTo,
}

impl<'a> LoanEnd<'a> {
    pub(super) fn new(rec: &'a RecordCell, to: LentTo) -> Self {
        Self { rec, to }
    }

    #[cold]
    #[inline(never)]
    fn unwound(&self) {
        // Another thread may be in the record: an init call does not hold it.
        let _set = self.rec.lock_record().acquire();
        if let Some(mut instance) = self.rec.try_write() {
            instance.device.lose(self.to);
        }
    }
}

impl Drop for LoanEnd<'_> {
    #[inline(always)]
    fn drop(&mut self) {
        if std::thread::panicking() {
            self.unwound();
        }
    }
}

/// Held by what runs a record's init, until the whole of it is over: however
/// it ends, the passes refused while its device had the record are made then,
/// on the `scanOnce` thread, and behind them the put-notifies that wait for it
/// are restarted.
#[must_use]
pub(crate) struct InitEnd {
    db: PvDatabase,
    rec: Arc<RecordCell>,
}

impl InitEnd {
    pub(crate) fn new(db: &PvDatabase, rec: &Arc<RecordCell>) -> Self {
        Self {
            db: db.clone(),
            rec: rec.clone(),
        }
    }

    pub(super) fn rec(&self) -> &Arc<RecordCell> {
        &self.rec
    }
}

impl Drop for InitEnd {
    fn drop(&mut self) {
        let owes = {
            let instance = self.rec.read();
            instance.owes_passes() || instance.has_notify_restart()
        };
        if !owes {
            return;
        }
        let (db, rec) = (self.db.clone(), self.rec.clone());
        let mut unpaid = InitDebt(Some(rec.clone()));
        self.db.scan_control().admit_once(|| {
            Some(Box::new(move || {
                db.run_owed_passes(&rec);
                let low = crate::runtime::task::CallbackPriority::Low;
                db.clone().spawn_callback(low, async move {
                    db.restart_next_notify_put(rec.name()).await;
                    unpaid.0.take();
                });
            }))
        });
    }
}

/// What a record's init owes, until it is paid. The IOC's exit drops it
/// unpaid, and no end of a cycle would answer the put-notifies that wait.
struct InitDebt(Option<Arc<RecordCell>>);

impl Drop for InitDebt {
    fn drop(&mut self) {
        if let Some(rec) = &self.0 {
            let mut instance = rec.write();
            drop(instance.take_owed_passes());
            instance.drop_queued_notifies();
        }
    }
}

impl Drop for CycleEndGuard<'_> {
    #[cfg_attr(not(debug_assertions), inline(always))]
    fn drop(&mut self) {
        if std::thread::panicking() {
            self.end_loan();
        }
        if !matches!(self.owes, Owes::Nothing) {
            self.end_armed();
        }
    }
}

/// C `CA_DBPROCESS` in one link's `pca->link_action` (`dbCa.c:130-159`):
/// link callbacks [`Self::request`] a process of the link's CP/CPP holder,
/// and [`Self::run_worker`], `dbCaTask`'s twin, runs it, taking the request
/// before processing (`dbCa.c:1125-1130`). Requests raised before the worker
/// runs are one process; one raised during it is another.
///
/// The worker is the only path that processes the holder, so a callback
/// cannot run one inline:
///
/// ```compile_fail,E0624
/// use epics_base_rs::server::database::{ExternalCpProcess, LinkRef};
/// use epics_base_rs::server::record::{LinkFieldType, LinkProcessPolicy, OpenLatch};
/// let open = OpenLatch::ca(LinkProcessPolicy::ChannelProcess, LinkFieldType::In);
/// let process = ExternalCpProcess::new(LinkRef::new(b"SRC", &open));
/// process.request();
/// process.run_pending(todo!(), None);
/// ```
pub struct ExternalCpProcess {
    /// The requests and the place on `workList` under one lock, as under
    /// `workListLock` (`dbCa.c:134-155`), so a wake queues the link for the
    /// request it was sent for, and no other. The wake can preempt its
    /// sender, so the lock inherits priority as C's does.
    action: crate::runtime::sync::UnlistedPriorityInheritanceMutex<LinkAction>,
    /// The [`Taken::through`] of the last finished pass: every request up to
    /// it has been served.
    served: std::sync::atomic::AtomicU64,
    /// Signalled after each pass and each event handed in, for `dbCaSync`.
    settled: crate::runtime::sync::Notify,
    /// The `dbCaRun` waits riding on this channel's first event.
    init: parking_lot::Mutex<InitWait>,
    link: super::LinkSerial,
    /// A CP/CPP link: the only kind whose callbacks request a process.
    processes_holder: bool,
    /// A pass found no edge for the link, and [`Self::join`] owes its
    /// request. The pass looks again under this lock, so a join either
    /// sees the miss or precedes a look that finds the edge.
    missed: parking_lot::Mutex<bool>,
    /// The local record the channel is to.
    source: Option<std::sync::Weak<dyn EventSource>>,
}

/// What a link asks of the local record its channel is to. A trait: with the
/// record's own type here, rustc's proof that a server's future is `Send`
/// passes the recursion limit of the crate that spawns it
/// (`epics-bridge-rs/tests/gateway_send_depth.rs`).
trait EventSource: Send + Sync {
    fn came_with(&self) -> ChainPuts;
}

impl EventSource for RecordCell {
    fn came_with(&self) -> ChainPuts {
        self.came_with.puts()
    }
}

/// C `link_action`, and whether the link is on `workList`.
#[derive(Default)]
struct LinkAction {
    /// Requests made: `dbCaSync`'s mark. Those above `taken` are pending.
    requested: u64,
    taken: u64,
    /// C `CA_INIT_READY`: report the link ready after this pass.
    init_ready: bool,
    /// The worker's, while the link is not on the list.
    worker: Option<std::task::Waker>,
}

/// What one pass serves.
struct Taken {
    through: u64,
    process: bool,
    init_ready: bool,
}

impl LinkAction {
    fn queue(&mut self) {
        if let Some(worker) = self.worker.take() {
            worker.wake();
        }
    }

    /// Wait for a request above `mark`, or a link to report ready.
    fn poll_past(&mut self, mark: u64, cx: &std::task::Context<'_>) -> std::task::Poll<()> {
        if self.requested > mark || self.init_ready {
            return std::task::Poll::Ready(());
        }
        self.worker = Some(cx.waker().clone());
        std::task::Poll::Pending
    }

    /// Everything pending, for one pass; what comes after it queues the link.
    fn take(&mut self, cx: &std::task::Context<'_>) -> Option<Taken> {
        self.worker = Some(cx.waker().clone());
        let taken = Taken {
            through: self.requested,
            process: self.requested > self.taken,
            init_ready: std::mem::take(&mut self.init_ready),
        };
        self.taken = self.requested;
        (taken.process || taken.init_ready).then_some(taken)
    }
}

/// Whether a link's first event has been processed, and the opens
/// `dbCaRun` waits on until it is. Never returns to `Waiting`.
enum InitWait {
    Waiting(Vec<CaLinkInit>),
    /// The first event is taken, or the monitor ended without one; its
    /// pass has not run.
    Serviced(Vec<CaLinkInit>),
    Passed,
}

impl ExternalCpProcess {
    /// `link`'s, with no `dbCaRun` waiting on it.
    pub fn new(link: super::LinkRef<'_>) -> Self {
        Self::with_init(link, InitWait::Passed)
    }

    /// A local link's, whose `CA_INIT_READY` pass readies the open held for
    /// it ([`Self::adopt_init`]).
    pub fn awaiting_first_event(link: super::LinkRef<'_>) -> Self {
        Self::with_init(link, InitWait::Waiting(Vec::new()))
    }

    fn with_init(link: super::LinkRef<'_>, init: InitWait) -> Self {
        Self {
            action: crate::runtime::sync::UnlistedPriorityInheritanceMutex::new(
                LinkAction::default(),
            ),
            served: std::sync::atomic::AtomicU64::new(0),
            settled: crate::runtime::sync::Notify::new(),
            init: parking_lot::Mutex::new(init),
            link: link.serial(),
            processes_holder: link.processes_holder(),
            missed: parking_lot::Mutex::new(false),
            source: None,
        }
    }

    /// The link's channel is to a field of `rec`.
    pub(super) fn with_source(mut self, rec: Option<&Arc<RecordCell>>) -> Self {
        self.source = rec.map(|rec| Arc::downgrade(rec) as _);
        self
    }

    /// Whether the link is a CP/CPP link, whose events process its holder.
    pub(crate) fn processes_holder(&self) -> bool {
        self.processes_holder
    }

    /// Request a process. A request made while one is pending merges into
    /// it, as the OR into `link_action` does. Only a CP/CPP link's
    /// callbacks add `CA_DBPROCESS` (`dbCa.c:823-828`, `:958-962`); any
    /// other link's request nothing, and never wake the worker.
    pub fn request(&self) {
        if !self.processes_holder {
            return;
        }
        let mut action = self.action.lock();
        action.requested += 1;
        action.queue();
    }

    /// The link's CP/CPP edge is published: a request a pass took before
    /// the edge existed is made again. C's link has its holder from
    /// `dbCaAddLink` on (`dbCa.c:958-962`), so no event of it is lost to
    /// the order the registry learns of the link.
    pub fn join(&self) {
        if std::mem::take(&mut *self.missed.lock()) {
            self.request();
        }
    }

    /// A pass's second look for its edge, under the join: `None` leaves
    /// the request to [`Self::join`].
    fn look_joined<T>(&self, look: impl FnOnce() -> Option<T>) -> Option<T> {
        let mut missed = self.missed.lock();
        let found = look();
        if found.is_none() {
            *missed = true;
        }
        found
    }

    /// Hold `init` until this link's first event has been processed;
    /// released at once if it already has.
    pub fn adopt_init(&self, init: CaLinkInit) {
        match &mut *self.init.lock() {
            InitWait::Waiting(held) => held.push(init),
            InitWait::Serviced(held) => {
                init.monitor_serviced();
                held.push(init);
            }
            InitWait::Passed => {}
        }
    }

    /// C `CA_INIT_READY`, after a monitored link's first event or an
    /// unmonitored one's connect: once the pass serving the requests made
    /// before this one has run, `dbCaRun` stops waiting for the links held
    /// here. Request the first event's process before this.
    pub fn request_init_ready(&self) {
        self.monitor_serviced();
        let mut action = self.action.lock();
        action.init_ready = true;
        action.queue();
    }

    /// The link's monitor ended with no event: no CP process waits for it
    /// any more, while `dbCaRun` still does, as C's does for a link that
    /// never reports.
    pub(crate) fn monitor_ended(&self) {
        self.monitor_serviced();
    }

    fn monitor_serviced(&self) {
        let mut init = self.init.lock();
        if let InitWait::Waiting(held) = &mut *init {
            let held = std::mem::take(held);
            held.iter().for_each(CaLinkInit::monitor_serviced);
            *init = InitWait::Serviced(held);
        }
    }

    /// The link's worker: wait for a request, then process the holder in
    /// the database `db` names at that moment, from the first its
    /// `CaRunGate` gives its word for (`FirstEventsIn`) on. Never
    /// returns. Run it with [`PvDatabase::spawn_cp_worker`].
    pub async fn run_worker(&self, db: impl Fn() -> Option<PvDatabase>) {
        // The word is for good, so it is asked for only until given.
        let word = loop {
            std::future::poll_fn(|cx| {
                let mut action = self.action.lock();
                let taken = action.taken;
                action.poll_past(taken, cx)
            })
            .await;
            // The wait must not keep the database alive.
            let gate = db().map(|db| db.inner.ca_run.clone());
            if let Some(gate) = gate
                && let Some(word) = gate.first_events_in(self, &db).await
            {
                break word;
            }
            let mut passed = false;
            std::future::poll_fn(|cx| {
                if std::mem::replace(&mut passed, true) {
                    return std::task::Poll::Ready(());
                }
                self.pass(cx, |taken| self.run_pending(taken, None));
                std::task::Poll::Pending
            })
            .await;
        };
        std::future::poll_fn(|cx| {
            self.pass(cx, |taken| {
                self.run_pending(taken, db().as_ref().map(|db| (db, &word)))
            });
            std::task::Poll::Pending
        })
        .await
    }

    /// One pass, if anything is pending. A request made while `run` runs puts
    /// the link behind what the `dbCaLink` thread has queued by then, as
    /// `addAction` does (`dbCa.c:130-159`), so the worker ends its poll here.
    fn pass(&self, cx: &std::task::Context<'_>, run: impl FnOnce(Taken)) {
        let taken = self.action.lock().take(cx);
        if let Some(taken) = taken {
            run(taken);
        }
    }

    /// Release the `dbCaRun` wait held here ahead of the process its first
    /// event requested.
    fn pass_init(&self) {
        if std::mem::take(&mut self.action.lock().init_ready) {
            drop(std::mem::replace(&mut *self.init.lock(), InitWait::Passed));
        }
    }

    /// Process the holder in `db` for what a pass took.
    fn run_pending(&self, taken: Taken, db: Option<(&PvDatabase, &FirstEventsIn)>) {
        self.run_requests(db, &taken);
        self.served.fetch_max(taken.through, Ordering::SeqCst);
        self.settled.notify_waiters();
    }

    /// Wake [`Self::until_settled`] waiters to re-check their condition.
    pub(crate) fn notify_settled(&self) {
        self.settled.notify_waiters();
    }

    /// Wait until `settled()` holds, re-checked after each signal.
    pub(crate) async fn until_settled(&self, settled: impl Fn() -> bool) {
        loop {
            let signal = self.settled.notified();
            let mut signal = std::pin::pin!(signal);
            signal.as_mut().enable();
            if settled() {
                return;
            }
            signal.await;
        }
    }

    /// The `dbCaSync` mark: every request made so far.
    pub(crate) fn request_mark(&self) -> u64 {
        self.action.lock().requested
    }

    /// Whether every request up to `mark` has been served.
    pub(crate) fn served_through(&self, mark: u64) -> bool {
        self.served.load(Ordering::SeqCst) >= mark
    }

    fn run_requests(&self, db: Option<(&PvDatabase, &FirstEventsIn)>, taken: &Taken) {
        let Some((db, word)) = db else { return };
        if taken.process {
            // A holder that panics costs its pass, not the thread that runs
            // every link's.
            run_isolated("dbCaLink", || db.dispatch_external_cp_link(self, word));
        }
        if taken.init_ready {
            let held = std::mem::replace(&mut *self.init.lock(), InitWait::Passed);
            drop(held);
        }
    }
}

/// C `dbCaCtl`'s pause and `initOutstanding` (`dbCa.c:68`, `:370-380` at
/// `ef4829829`).
/// `dbCaTask` services nothing queued before `dbCaRun`, and `dbCaRun`
/// returns once every local link added before it has run its first event's
/// process.
///
/// At `dbCaRun` each link's `CA_CONNECT` re-queues it at the work list's
/// tail for its monitor, and a first event's `CA_DBPROCESS` is queued
/// behind those (`dbCa.c:1209-1236`, `:1249-1256`), so no CP process runs
/// before every local link added by then has its first event, whenever its
/// channel opens: each [`CaLinkInit`]'s monitor half.
///
/// The gate owns one invariant: no CP process of a holder runs until every
/// local CP link it holds has had its first event. A link added before
/// `dbCaRun` holds every CP process until then; a link whose first event
/// waits for its source's edge sweeps, which C does not have, is released
/// from that and from `dbCaRun` and holds its own holder's instead
/// ([`Self::late_link`]). No hold is taken once every CP process is
/// released, as C's links added after `dbCaRun` hold none, so the gate's
/// word for a holder ([`FirstEventsIn`]), which a CP process runs on, is
/// for good.
#[derive(Default)]
pub(crate) struct CaRunGate {
    state: parking_lot::Mutex<GateState>,
    /// `dbCaRun` has been called: `GateState::running`, readable on every
    /// link call without the mutex.
    started: std::sync::atomic::AtomicBool,
    /// [`Self::serviced`], readable on every CP pass without the mutex.
    all_in: std::sync::atomic::AtomicBool,
    notify: crate::runtime::sync::Notify,
    settled: crate::runtime::sync::Notify,
    /// Signalled by `dbCaRun` and when the last `SubscribeClaim` drops.
    subscribed: crate::runtime::sync::Notify,
    /// The late links still without their first event.
    late: parking_lot::Mutex<Vec<super::LinkSerial>>,
    /// `late`'s length, read on every CP pass without the mutex.
    late_count: std::sync::atomic::AtomicUsize,
    /// Signalled whenever a late link has its first event.
    late_done: crate::runtime::sync::Notify,
}

#[derive(Default)]
struct GateState {
    running: bool,
    outstanding: usize,
    /// Local links added before `dbCaRun` still without a first event.
    unsubscribed: usize,
}

impl CaRunGate {
    /// `dbCaRun`.
    pub(crate) async fn run(&self) {
        {
            let mut state = self.state.lock();
            state.running = true;
            if state.unsubscribed == 0 {
                self.all_in.store(true, Ordering::Release);
            }
        }
        self.started
            .store(true, std::sync::atomic::Ordering::Release);
        self.notify.notify_waiters();
        self.subscribed.notify_waiters();
        loop {
            let settled = self.settled.notified();
            let mut settled = std::pin::pin!(settled);
            settled.as_mut().enable();
            if self.state.lock().outstanding == 0 {
                return;
            }
            settled.await;
        }
    }

    /// `dbCaRun` has been called.
    pub(crate) fn has_run(&self) -> bool {
        self.started.load(std::sync::atomic::Ordering::Acquire)
    }

    pub(crate) async fn reached(&self) {
        let notified = self.notify.notified();
        let mut notified = std::pin::pin!(notified);
        notified.as_mut().enable();
        if !self.state.lock().running {
            notified.await;
        }
    }

    /// `initOutstanding++` for a local link added before `dbCaRun`, whose
    /// first event every CP process waits for too; none after it.
    pub(crate) fn register(self: &std::sync::Arc<Self>) -> Option<CaLinkInit> {
        let mut state = self.state.lock();
        if state.running {
            return None;
        }
        state.outstanding += 1;
        state.unsubscribed += 1;
        Some(CaLinkInit {
            claim: std::sync::Arc::new(InitClaim {
                gate: self.clone(),
                serviced: std::sync::atomic::AtomicBool::new(false),
            }),
        })
    }

    fn release(&self) {
        let mut state = self.state.lock();
        state.outstanding -= 1;
        if state.outstanding == 0 {
            self.settled.notify_waiters();
        }
    }

    fn subscribed(&self) {
        let mut state = self.state.lock();
        state.unsubscribed -= 1;
        if state.unsubscribed == 0 {
            if state.running {
                self.all_in.store(true, Ordering::Release);
            }
            self.subscribed.notify_waiters();
        }
    }

    /// `dbCaRun` has been called and every local link added before it has
    /// its first event. Never returns to false.
    pub(crate) fn serviced(&self) -> bool {
        self.all_in.load(Ordering::Acquire)
    }

    /// Wait until [`Self::serviced`].
    pub(crate) async fn monitors_serviced(&self) {
        loop {
            let subscribed = self.subscribed.notified();
            let mut subscribed = std::pin::pin!(subscribed);
            subscribed.as_mut().enable();
            if self.serviced() {
                return;
            }
            subscribed.await;
        }
    }

    /// `process`'s link is late: its first event waits for its source's
    /// edge sweeps. It stops holding `dbCaRun` and every CP process now,
    /// and holds its holder's until the returned claim drops with that
    /// event; `None`, holding nothing, once every CP process is released.
    pub(crate) fn late_link(
        self: &std::sync::Arc<Self>,
        process: &ExternalCpProcess,
    ) -> Option<LateLink> {
        {
            // Under the lock `all_in` is set under: before it, or never.
            let _state = self.state.lock();
            if self.serviced() {
                return None;
            }
            self.late.lock().push(process.link);
            self.late_count.fetch_add(1, Ordering::AcqRel);
        }
        process.request_init_ready();
        Some(LateLink {
            gate: self.clone(),
            link: process.link,
        })
    }

    /// Whether a late link of the holder `link` processes is still
    /// without its first event.
    fn holder_late(&self, db: &PvDatabase, link: super::LinkSerial) -> bool {
        if self.late_count.load(Ordering::Acquire) == 0 {
            return false;
        }
        let cp = db.inner.external_cp_links.load();
        let Some(holder) = cp.link_target(link) else {
            return false;
        };
        self.late.lock().iter().any(|late| {
            cp.link_target(*late)
                .is_some_and(|t| t.record == holder.record)
        })
    }
}

mod first_events {
    use super::{CaRunGate, ExternalCpProcess, PvDatabase};

    /// A [`CaRunGate`]'s word that every local CP link of one holder has
    /// had its first event, for good: what processing that holder for a CP
    /// link takes, and only the gate gives.
    pub(crate) struct FirstEventsIn(());

    impl CaRunGate {
        /// Wait for the word for `process`'s holder in the database `db`
        /// names; `None` once there is none. While only the holder's late
        /// links are owed, `dbCaRun` stops waiting for `process`'s link:
        /// it waits for the link's first event, not for its process.
        pub(super) async fn first_events_in(
            &self,
            process: &ExternalCpProcess,
            db: &impl Fn() -> Option<PvDatabase>,
        ) -> Option<FirstEventsIn> {
            loop {
                let serviced = self.subscribed.notified();
                let mut serviced = std::pin::pin!(serviced);
                serviced.as_mut().enable();
                let settled = self.late_done.notified();
                let mut settled = std::pin::pin!(settled);
                settled.as_mut().enable();
                if !self.serviced() {
                    serviced.await;
                    continue;
                }
                // A request made meanwhile stays pending for the pass after.
                let mark = process.request_mark();
                if !self.holder_late(&db()?, process.link) {
                    return Some(FirstEventsIn(()));
                }
                process.pass_init();
                std::future::poll_fn(|cx| {
                    if settled.as_mut().poll(cx).is_ready() {
                        return std::task::Poll::Ready(());
                    }
                    process.action.lock().poll_past(mark, cx)
                })
                .await;
            }
        }
    }
}

use first_events::FirstEventsIn;

/// A late link's hold on its holder's CP processes ([`CaRunGate::late_link`]).
pub(crate) struct LateLink {
    gate: std::sync::Arc<CaRunGate>,
    link: super::LinkSerial,
}

impl Drop for LateLink {
    fn drop(&mut self) {
        let mut late = self.gate.late.lock();
        if let Some(i) = late.iter().position(|l| *l == self.link) {
            late.swap_remove(i);
        }
        drop(late);
        self.gate.late_count.fetch_sub(1, Ordering::AcqRel);
        self.gate.late_done.notify_waiters();
    }
}

/// One local CA link `dbCaRun` waits for. Only staging the link's open
/// creates one, and the wait ends when the last clone drops — the link's
/// `CA_INIT_READY` — so no report can precede the registration or repeat.
/// The CP processes' wait for its first event ends earlier, when the link's
/// monitor is serviced.
#[derive(Clone)]
pub struct CaLinkInit {
    claim: std::sync::Arc<InitClaim>,
}

impl CaLinkInit {
    fn monitor_serviced(&self) {
        self.claim.monitor_serviced();
    }
}

struct InitClaim {
    gate: std::sync::Arc<CaRunGate>,
    serviced: std::sync::atomic::AtomicBool,
}

impl InitClaim {
    fn monitor_serviced(&self) {
        if !self.serviced.swap(true, Ordering::AcqRel) {
            self.gate.subscribed();
        }
    }
}

impl Drop for InitClaim {
    fn drop(&mut self) {
        self.monitor_serviced();
        self.gate.release();
    }
}

#[cfg(test)]
mod input_link_texts_tests {
    use super::InputLinkTexts;
    use crate::server::record::RecordInstance;
    use crate::server::record::record_instance::ParsedInputLink;
    use crate::server::records::calc::CalcRecord;
    use crate::types::EpicsValue;

    fn calc() -> RecordInstance {
        RecordInstance::new_boxed("C:ONE", Box::new(CalcRecord::default()))
    }

    /// INPB's text through the funnel a slotted link's put takes.
    fn wire_inpb(instance: &mut RecordInstance) {
        put_inpb(instance, "SRC:ONE.VAL");
    }

    fn put_inpb(instance: &mut RecordInstance, text: &str) {
        use crate::server::record::FieldDeclaration as _;
        let text = EpicsValue::String(text.into());
        let link = crate::server::record::PreparedLink::for_put(
            instance.record.field_list(),
            "INPB",
            &text,
        )
        .expect("INPB is a slotted link");
        instance
            .put_link_field(link, text)
            .expect("INPB takes a link string");
    }

    /// The boundaries are READ / NOT READ and SET / UNSET, one case each way.
    /// The pair matters because a sparse list answers both with "absent", and
    /// only the read flag separates them: a reader that confuses them either
    /// re-reads every link on a put path or reports a wired link as unset.
    #[test]
    fn an_unread_list_sends_every_reader_to_the_record() {
        let mut instance = calc();
        wire_inpb(&mut instance);
        let texts = InputLinkTexts::none();
        assert_eq!(
            texts
                .link_at(Some(1), &instance, "INPB")
                .map(|l| pvname(&l)),
            Some("SRC:ONE.VAL".to_string()),
            "slot 1 is INPB, and an unread list must not answer it itself"
        );
        assert!(texts.link_at(Some(0), &instance, "INPA").is_none());
    }

    #[test]
    fn a_read_list_holds_the_set_links_and_only_those() {
        let mut instance = calc();
        wire_inpb(&mut instance);
        let links = instance.record.multi_input_links();
        assert_eq!(links[1].0, "INPB", "slot 1 is INPB");
        let texts = InputLinkTexts::read_own(&instance);

        assert!(texts.is_set(1));
        assert_eq!(
            texts
                .link_at(Some(1), &instance, "INPB")
                .map(|l| pvname(&l)),
            Some("SRC:ONE.VAL".to_string())
        );
        assert!(!texts.is_set(0), "INPA is unwired");
        assert!(!texts.is_set(links.len() - 1), "the last is too");
        assert!(!texts.none_set());
        assert!(InputLinkTexts::read_own(&calc()).none_set());
    }

    /// The boundary the plan flag draws: a type with no multi-input links
    /// reads as "read, none set" without asking the record, and a type with
    /// them is not that.
    #[test]
    fn a_type_with_no_multi_input_links_reads_as_none_set() {
        use crate::server::record::record_instance::ProcessPlan;
        let ai = RecordInstance::new_boxed(
            "AI",
            Box::new(crate::server::records::ai::AiRecord::new(0.0)),
        );
        assert!(ai.record.multi_input_links().is_empty());
        assert!(!ProcessPlan::of(&*ai.record).has_multi_input_links);
        assert!(InputLinkTexts::READ_NONE.none_set());
        assert!(InputLinkTexts::read_own(&ai).none_set());
        assert!(ProcessPlan::of(&*calc().record).has_multi_input_links);
    }

    #[test]
    fn the_parse_follows_the_text_the_record_holds() {
        let mut instance = calc();
        let put = put_inpb;
        let parse = |instance: &mut RecordInstance| {
            let generation = instance.record.input_links_generation();
            ParsedInputLink::validated(
                &mut instance.parsed_inputs,
                &*instance.record,
                &instance.link_slots,
                1,
                instance.record.multi_input_links(),
                generation,
            )
            .map(|entry| entry.parsed().clone())
        };
        put(&mut instance, "SRC:ONE.VAL");
        let first = parse(&mut instance).expect("INPB is set");
        let again = parse(&mut instance).expect("INPB is set");
        assert!(
            std::sync::Arc::ptr_eq(&again, &first),
            "the same text reuses the same parse"
        );
        let texts = InputLinkTexts::read_own(&instance);
        let shared = texts
            .link_at(Some(1), &instance, "INPB")
            .expect("INPB is set");
        assert!(
            std::sync::Arc::ptr_eq(&shared, &first),
            "a shared reader hands out the cached parse"
        );
        put(&mut instance, "SRC:TWO.VAL");
        assert_eq!(
            texts
                .link_at(Some(1), &instance, "INPB")
                .map(|l| pvname(&l)),
            Some("SRC:TWO.VAL".to_string()),
            "a stale cache entry is not handed out"
        );
        assert_eq!(
            parse(&mut instance).map(|l| pvname(&l)),
            Some("SRC:TWO.VAL".to_string())
        );
        put(&mut instance, "");
        assert!(
            parse(&mut instance).is_none(),
            "an emptied link is unset again"
        );
        assert!(
            InputLinkTexts::read_own(&instance)
                .link_at(Some(1), &instance, "INPB")
                .is_none()
        );
    }

    fn pvname(link: &crate::server::record::ParsedLink) -> String {
        match link {
            crate::server::record::ParsedLink::Db(db) => db.pvname().to_string(),
            other => panic!("expected a DB link, got {other:?}"),
        }
    }
}

#[cfg(test)]
mod ls_init_udf_tests {
    use super::{seed_constant_links, seed_record_constants};
    use crate::server::device_support::DsetInit;
    use crate::server::record::RecordInstance;
    use crate::server::records::lso::LsoRecord;
    use crate::types::EpicsValue;

    fn udf_after_seed(dset_init: DsetInit) -> u8 {
        let mut instance = RecordInstance::new_boxed("L:ONE", Box::new(LsoRecord::default()));
        instance
            .record
            .put_field("DOL", EpicsValue::String("5".into()))
            .expect("DOL takes a constant");
        instance.common.udf = 1;
        seed_record_constants(&mut instance);
        instance.dset_init = dset_init;
        seed_constant_links(&mut instance);
        instance.common.udf
    }

    /// lsoRecord.c:84-95 — the DOL load precedes the dset `init_record`, but
    /// `udf = FALSE` sits below its `if (status) return status;`.
    #[test]
    fn lso_udf_clears_only_when_the_dset_init_did_not_fail() {
        assert_eq!(udf_after_seed(DsetInit::Ok), 0);
        assert_eq!(udf_after_seed(DsetInit::Absent), 0);
        assert_eq!(udf_after_seed(DsetInit::Failed), 1);
    }
}

/// The actions `process()` queues that C makes inside `process()` itself —
/// `dbPutLink` and `dbGetLink` — so they run in the cycle's link stage, before
/// `monitor()` commits the alarm a failed one raises (`dbLink.c:316-321`).
fn runs_in_link_stage(a: &crate::server::record::ProcessAction) -> bool {
    matches!(
        a,
        crate::server::record::ProcessAction::WriteDbLink { .. }
            | crate::server::record::ProcessAction::WriteDbLinkByTarget { .. }
            | crate::server::record::ProcessAction::WriteDbLinkOrReturn { .. }
            | crate::server::record::ProcessAction::WriteDbLinkNotify { .. }
            | crate::server::record::ProcessAction::WriteDbLinkCallback { .. }
            | crate::server::record::ProcessAction::DbPutFields(_)
            | crate::server::record::ProcessAction::GetLink { .. }
            | crate::server::record::ProcessAction::ReadDbLink { .. }
            | crate::server::record::ProcessAction::PutInLinkStage { .. }
            | crate::server::record::ProcessAction::Trace { .. }
    )
}

/// The actions a record answered its reads and puts with, still to run: those
/// of the latest answer first.
#[derive(Default)]
struct Answers(Vec<std::vec::IntoIter<crate::server::record::ProcessAction>>);

impl Answers {
    fn push(&mut self, more: crate::server::record::ProcessActions) {
        if !more.is_empty() {
            self.0.push(more.into_iter());
        }
    }

    fn next(&mut self) -> Option<crate::server::record::ProcessAction> {
        let latest = self.0.last_mut()?;
        let action = latest.next();
        // Dropped with its last action, so an answer to that action takes its
        // place instead of piling up on it.
        if latest.as_slice().is_empty() {
            self.0.pop();
        }
        action
    }
}

/// A failed [`ProcessAction::WriteDbLinkOrReturn`]: the status C's
/// `process()` returned.
///
/// [`ProcessAction::WriteDbLinkOrReturn`]: crate::server::record::ProcessAction::WriteDbLinkOrReturn
#[derive(Clone, Copy, Debug)]
struct Returned {
    status: DbStatus,
}

/// [`PvDatabase::fetch_input_link`]'s answer: C `dbGetLink`'s status and what
/// it wrote.
enum InputFetch {
    /// Status 0, nothing written.
    Nothing,
    /// Status 0: the value, and the source alarm a healthy read folds into the
    /// reader.
    Value(
        EpicsValue,
        Option<(
            crate::server::record::MonitorSwitch,
            super::links::LinkAlarm,
        )>,
    ),
    /// Non-zero status, LINK/INVALID raised.
    Failed,
}

/// Which of the record's forward links [`PvDatabase::scan_forward_external`]
/// dispatches.
#[derive(Clone, Copy)]
pub(super) enum ForwardLink {
    Flnk,
    /// Link `i` of the output row (fanout `LNKn`).
    Row(usize),
}

#[cfg(test)]
mod write_done_prio_tests {
    use crate::runtime::task::CallbackPriority;
    use crate::server::database::{PvDatabase, RecordLoad};
    use crate::server::records::ao::AoRecord;
    use crate::types::EpicsValue;

    /// The cell starts on the loaded `PRIO`, and a `PRIO` put reaches it while
    /// another holder has the record lock, as the port thread reads `pr->prio`.
    #[epics_macros_rs::epics_test]
    async fn a_prio_put_is_visible_through_the_write_done_without_the_record_lock() {
        let db = PvDatabase::new();
        let load = RecordLoad::from_common_fields(vec![(
            "PRIO".into(),
            EpicsValue::String("MEDIUM".into()),
        )]);
        db.add_loaded_record("P:AO", Box::new(AoRecord::new(0.0)), load)
            .await
            .unwrap();
        let rec = db.get_record("P:AO").unwrap();
        let cell = rec.read().device_done.clone();
        assert_eq!(cell.priority(), CallbackPriority::Medium);

        db.put_pv("P:AO.PRIO", EpicsValue::String("HIGH".into()))
            .await
            .unwrap();
        let held = rec.write();
        assert_eq!(held.common.prio, 2);
        assert_eq!(cell.priority(), CallbackPriority::High);
    }
}

#[cfg(test)]
mod device_reentry_tests {
    use std::sync::atomic::Ordering;

    use crate::runtime::task::{CallbackPriority, spawn_background};
    use crate::server::database::PvDatabase;
    use crate::server::records::ao::AoRecord;

    #[epics_macros_rs::epics_test]
    async fn a_run_takes_all_the_passes_owed() {
        crate::runtime::task::background_arm();
        let db = PvDatabase::new();
        db.add_record("P:AO", Box::new(AoRecord::new(0.0)))
            .await
            .unwrap();
        db.scan_control().run();
        let done = db.get_record("P:AO").unwrap().read().device_done.clone();
        let band = done.priority();
        let pending = |band: CallbackPriority| {
            let done = done.clone();
            spawn_background(band, async move {
                done.0.body().pending.load(Ordering::Acquire)
            })
        };

        let (started_tx, started) = std::sync::mpsc::channel();
        let (release, held) = std::sync::mpsc::channel::<()>();
        drop(spawn_background(band, async move {
            started_tx.send(()).unwrap();
            let _ = held.recv();
        }));
        started.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
        for _ in 0..51 {
            done.reprocess(band);
        }
        let behind = pending(band);
        drop(release);
        assert_eq!(behind.await.unwrap(), 0);
    }
}

#[cfg(test)]
mod owed_tests {
    use super::Owed;

    /// A pass, by number; `0` stands for a read.
    type Tagged = Owed<u8>;

    fn drain(owed: &mut Tagged) -> Vec<String> {
        std::iter::from_fn(|| owed.pop())
            .map(|n| match n {
                0 => "read".into(),
                n => format!("write {n}"),
            })
            .collect()
    }

    #[test]
    fn an_empty_owed_pops_nothing() {
        assert!(Tagged::default().pop().is_none());
    }

    #[test]
    fn a_single_pass_leaves_nothing_behind_it() {
        let mut owed = Tagged::default();
        owed.push(0);
        assert!(owed.pop().is_some());
        assert!(owed.next.is_none());
        assert!(owed.pop().is_none());
    }

    #[test]
    fn every_pass_is_owed_in_order_however_many_are_outstanding() {
        let mut owed = Tagged::default();
        for n in 1..=64 {
            owed.push(n);
        }
        let want: Vec<String> = (1..=64).map(|n| format!("write {n}")).collect();
        assert_eq!(drain(&mut owed), want);
    }

    #[test]
    fn a_pass_owed_after_a_pop_runs_after_the_ones_before_it() {
        let mut owed = Tagged::default();
        owed.push(1);
        owed.push(0);
        owed.push(2);
        assert!(owed.pop().is_some());
        for n in 3..=6 {
            owed.push(n);
        }
        assert_eq!(
            drain(&mut owed),
            [
                "read", "write 2", "write 3", "write 4", "write 5", "write 6"
            ]
        );
    }
}

impl PvDatabase {
    /// [`AsyncDbHandle::db_get`]'s read of `name`, before the conversion.
    ///
    /// C's `dbGet` reads a record another thread holds without its lock; a
    /// record whose set is held elsewhere is read here by that holder, at its
    /// release ([`super::owe_read`]). While this thread waits it serves the
    /// reads owed to every set it holds ([`super::ReadWait`]), so two holders
    /// each reading the other's records do not wait on each other. A holder
    /// that waits for a set this thread holds can do neither, and the read
    /// fails ([`super::ReadWait::stuck`]).
    /// A `$` name is read as `request` asks.
    pub(crate) fn db_get_snapshot(
        &self,
        name: &[u8],
        request: CharGet,
        own: Option<OwnRecord<'_>>,
    ) -> Option<crate::server::snapshot::Snapshot> {
        let target = self.db_get_target(name)?;
        self.db_get_at(&target, request, own, |pv| Some(pv.snapshot()), snapshot_at)
    }

    /// [`AsyncDbHandle::get_dbr_string`]'s read, taken as
    /// [`Self::db_get_snapshot`] takes its read.
    fn db_get_dbr_string(&self, name: &[u8], own: Option<OwnRecord<'_>>) -> Option<PvString> {
        let request = CharGet {
            dbr: DbFieldType::String,
            count: 1,
        };
        self.db_get_at(
            &self.db_get_target(name)?,
            request,
            own,
            |pv| crate::server::record::record_instance::value_as_dbr_string(&pv.get()),
            dbr_string_at,
        )
    }

    /// [`DbGetAddr::get`] of `target`.
    fn db_get_value(
        &self,
        target: &DbGetTarget,
        dbr: DbFieldType,
        count: usize,
        own: Option<OwnRecord<'_>>,
    ) -> Option<EpicsValue> {
        let request = CharGet { dbr, count };
        let mut value = if dbr == DbFieldType::String {
            // Rendered with the field's precision and labels.
            let snap =
                self.db_get_at(target, request, own, |pv| Some(pv.snapshot()), snapshot_at)?;
            crate::types::codec::snapshot_value_as(&snap, dbr).ok()?
        } else {
            self.db_get_at(target, request, own, |pv| Some(pv.get()), value_at)?
                .get_convert(dbr)
                .ok()?
        };
        value.truncate(count);
        Some(value)
    }

    /// What a `dbGet` of `name` reads now, in [`PvDatabase::get_pv`]'s order: a
    /// simple PV, then a record. Takes no record's lock.
    fn db_get_target(&self, name: &[u8]) -> Option<DbGetTarget> {
        if let Some(pv) = self.simple_pv_bytes(name) {
            return Some(DbGetTarget::SimplePv(pv));
        }
        let parts = super::DbNameParts::of(name);
        let cell = self.get_record(parts.record)?;
        let name = cell.canonical_field(parts.field_or_val()).into_owned();
        self.no_elements(&cell, &name)?;
        if parts.char_view() {
            self.char_addressed(&cell, &name, None)?;
        }
        let field = DbGetField {
            at: crate::server::record::record_instance::FieldAddr::resolve_in(&cell, &name),
            // `getAttrValue` reads the attribute's text with or without `$`, and
            // refuses any request but a string or chars
            // (`dbAccess.c:865-895,950-953`).
            chars: parts.char_view() || self.attribute_field_type(&cell, &name).is_some(),
            name,
        };
        Some(DbGetTarget::Field(cell, field))
    }

    /// `read` of `target`'s field under a hold of its set, or by the set's
    /// holder at its release; `simple` answers a simple PV.
    fn db_get_at<T: Send + 'static>(
        &self,
        target: &DbGetTarget,
        request: CharGet,
        own: Option<OwnRecord<'_>>,
        simple: impl FnOnce(&crate::server::pv::ProcessVariable) -> Option<T>,
        read: FieldRead<T>,
    ) -> Option<T> {
        let (cell, field) = match target {
            DbGetTarget::SimplePv(pv) => return simple(pv),
            DbGetTarget::Field(cell, field) => (cell, field),
        };
        let own = own.and_then(|own| Some((self.get_record(own.name())?, own)));
        let own = own.as_ref().map(|(cell, own)| (&**cell, *own));
        if let Some(got) = self.db_get_held(cell, field, request, own, read) {
            return got;
        }
        let read = Arc::new(OwedDbGet {
            db: Arc::downgrade(&self.inner),
            cell: Arc::clone(cell),
            field: field.clone(),
            request,
            read,
            got: parking_lot::Mutex::new(None),
            reader: std::thread::current(),
        });
        let wait = super::ReadWait::new(read.clone());
        super::owe_read(read.clone());
        loop {
            // Taken, the read stays answered for `OwedRead::answered`.
            if let Some(got) = read.got.lock().as_mut().map(Option::take) {
                return got;
            }
            wait.serve(own);
            // The holder can let the set go between its last look at what it
            // owed and its unlock.
            if let Some(got) = self.db_get_held(cell, field, request, own, read.read) {
                *read.got.lock() = Some(None);
                return got;
            }
            // Neither this thread nor that holder can let go first. C's
            // `dbGet` reads the record unlocked, which no thread here may.
            if wait.stuck() {
                return None;
            }
            std::thread::park_timeout(std::time::Duration::from_millis(1));
        }
    }

    /// `read` of `field` of `cell` under a hold of its set, `None` while
    /// another thread holds it. Held, a read that fails is the field's own
    /// answer.
    fn db_get_held<T>(
        &self,
        cell: &Arc<RecordCell>,
        field: &DbGetField,
        request: CharGet,
        own: Option<(&RecordCell, OwnRecord<'_>)>,
        read: FieldRead<T>,
    ) -> Option<Option<T>> {
        let _held = cell.lock_record().try_acquire()?;
        Some(read(self, cell, field, request, ReadPolicy::NoWait { own }))
    }
}

/// What [`PvDatabase::db_get_at`] reads of a field, its set held:
/// [`DbGetField::chars`] as the [`CharGet`] asks.
type FieldRead<T> =
    fn(&PvDatabase, &Arc<RecordCell>, &DbGetField, CharGet, ReadPolicy<'_>) -> Option<T>;

/// What a `dbGet` by name reads.
#[derive(Clone)]
enum DbGetTarget<P = Arc<crate::server::pv::ProcessVariable>, R = Arc<RecordCell>> {
    SimplePv(P),
    Field(R, DbGetField),
}

type WeakDbGetTarget =
    DbGetTarget<std::sync::Weak<crate::server::pv::ProcessVariable>, std::sync::Weak<RecordCell>>;

impl DbGetTarget {
    fn downgrade(self) -> WeakDbGetTarget {
        match self {
            Self::SimplePv(pv) => DbGetTarget::SimplePv(Arc::downgrade(&pv)),
            Self::Field(cell, field) => DbGetTarget::Field(Arc::downgrade(&cell), field),
        }
    }
}

impl WeakDbGetTarget {
    fn upgrade(self) -> Option<DbGetTarget> {
        Some(match self {
            Self::SimplePv(pv) => DbGetTarget::SimplePv(pv.upgrade()?),
            Self::Field(cell, field) => DbGetTarget::Field(cell.upgrade()?, field),
        })
    }
}

#[derive(Clone)]
struct DbGetField {
    /// As [`RecordCell::canonical_field`] spells it.
    name: String,
    at: crate::server::record::record_instance::FieldAddr,
    /// Read through a `$` address, or an attribute's text.
    chars: bool,
}

impl DbGetField {
    /// `value`, just read from this field of `cell`, as `dbGet` converts it to
    /// `dbr` with an `nRequest`: a long string as its text, and one string
    /// read as `DBR_ENUM` as the state
    /// [`cvt_st_e`](crate::server::record::cvt_st_e) answers, `None` with C's
    /// line printed where it fails.
    #[inline]
    fn dbget_as(
        &self,
        cell: &RecordCell,
        record: &dyn crate::server::record::Record,
        dbr: DbFieldType,
        value: EpicsValue,
    ) -> Option<EpicsValue> {
        if dbr != DbFieldType::Enum {
            return Some(self.at.dbget_source(value));
        }
        let long_string = self.at.is_long_string().then(|| value.count() as usize);
        let value = self.at.dbget_source(value);
        let Some(s) = crate::server::record::cvt_st_e_input(&value, long_string) else {
            return Some(value);
        };
        match crate::server::record::cvt_st_e(record, s) {
            Ok(state) => Some(EpicsValue::Enum(state)),
            Err(report) => {
                report.emit(&cell.name().to_str_lossy(), &self.name);
                None
            }
        }
    }
}

/// `dbGet`'s request type and `nRequest`, which a read through a `$`
/// address, or of an attribute's text, converts in (`CharView::get`).
#[derive(Clone, Copy)]
pub(crate) struct CharGet {
    dbr: DbFieldType,
    count: usize,
}

/// The field's value and metadata: C `dbGet` with options.
fn snapshot_at(
    db: &PvDatabase,
    cell: &Arc<RecordCell>,
    field: &DbGetField,
    get: CharGet,
    policy: ReadPolicy<'_>,
) -> Option<crate::server::snapshot::Snapshot> {
    let mut visited = std::collections::HashSet::new();
    if field.chars {
        let chars = char_get_at(cell, &field.name, get, policy)?;
        let mut snap =
            db.channel_snapshot_for_field_guarded(cell, &field.name, true, &mut visited, policy)?;
        snap.value = chars;
        return Some(snap);
    }
    use crate::server::record::record_instance::FieldReader;
    db.read_link_backed(
        cell,
        &field.name,
        &mut visited,
        policy,
        |reader, backing| {
            let (record, mut snap) = match reader {
                FieldReader::Held(inst) => {
                    let value = held_value_at(db, inst, field)?;
                    let snap = inst.finish_field_snapshot(&field.name, value, backing);
                    (&*inst.record, snap)
                }
                FieldReader::Own(own, _) => {
                    (own.record(), reader.snapshot(&field.name, false, backing)?)
                }
            };
            snap.value = field.dbget_as(cell, record, get.dbr, snap.value)?;
            Some(snap)
        },
    )
}

/// The value [`snapshot_at`] gives, alone.
fn value_at(
    db: &PvDatabase,
    cell: &Arc<RecordCell>,
    field: &DbGetField,
    get: CharGet,
    policy: ReadPolicy<'_>,
) -> Option<EpicsValue> {
    if field.chars {
        return char_get_at(cell, &field.name, get, policy);
    }
    if let Some(own) = policy.own(cell) {
        let value = crate::server::record::record_instance::own_client_value(own, &field.name)?;
        return field.dbget_as(cell, own.record(), get.dbr, value);
    }
    policy
        .read(cell, |inst| {
            let value = held_value_at(db, inst, field)?;
            field.dbget_as(cell, &*inst.record, get.dbr, value)
        })
        .flatten()
}

/// [`crate::server::record::RecordInstance::client_field_value`] by address.
fn held_value_at(
    db: &PvDatabase,
    inst: &crate::server::record::RecordInstance,
    field: &DbGetField,
) -> Option<EpicsValue> {
    let value = db.read_field_at(inst, &field.name, field.at)?;
    Some(inst.project_to_type_of(field.at.desc, &field.name, value))
}

/// The field as C `dbGet(DBR_STRING)` renders it at its source, uncut.
fn dbr_string_at(
    db: &PvDatabase,
    cell: &Arc<RecordCell>,
    field: &DbGetField,
    get: CharGet,
    policy: ReadPolicy<'_>,
) -> Option<PvString> {
    let (name, addr) = (field.name.as_str(), field.at);
    if field.chars {
        return match char_get_at(cell, name, get, policy)? {
            EpicsValue::String(s) => Some(s),
            EpicsValue::StringArray(a) => a.first().cloned(),
            _ => None,
        };
    }
    use crate::server::record::record_instance::FieldReader;
    db.read_link_backed(
        cell,
        name,
        &mut std::collections::HashSet::new(),
        policy,
        |reader, backing| {
            let value = match reader {
                FieldReader::Held(inst) => db.read_field_at(inst, name, addr)?,
                FieldReader::Own(own, _) => own.resolve_field(name)?,
            };
            reader
                .source_render_of(name, &value, backing)
                .dbr_string(value)
        },
    )
}

/// `dbGet` of `get` through `field`'s `$` address or attribute text.
fn char_get_at(
    cell: &RecordCell,
    field: &str,
    get: CharGet,
    policy: ReadPolicy<'_>,
) -> Option<EpicsValue> {
    if let Some(own) = policy.own(cell) {
        return super::char_view::char_view_of(&own, field)?.get(get.dbr, get.count);
    }
    policy
        .read(cell, |inst| {
            super::char_view::char_view(inst, field)?.get(get.dbr, get.count)
        })
        .flatten()
}

/// A [`PvDatabase::db_get_at`] read owed to the set of a record held
/// elsewhere. `got` is `Some` once it is answered, by the set's holder or by
/// the reader itself.
struct OwedDbGet<T> {
    db: std::sync::Weak<super::PvDatabaseInner>,
    cell: Arc<RecordCell>,
    field: DbGetField,
    request: CharGet,
    read: FieldRead<T>,
    got: parking_lot::Mutex<Option<Option<T>>>,
    reader: std::thread::Thread,
}

impl<T: Send> super::OwedRead for OwedDbGet<T> {
    fn cell(&self) -> &RecordCell {
        &self.cell
    }

    fn answered(&self) -> bool {
        self.got.lock().is_some()
    }

    fn claim(&self) -> bool {
        let mut got = self.got.lock();
        if got.is_some() {
            return false;
        }
        *got = Some(None);
        true
    }

    fn serve(&self, own: Option<(&RecordCell, OwnRecord<'_>)>) {
        let mut got = self.got.lock();
        // A record a merge moved off this set is left to the reader's retry.
        if got.is_some() || !self.cell.lock_record().held_by_this_thread() {
            return;
        }
        let Some(inner) = self.db.upgrade() else {
            return;
        };
        *got = Some((self.read)(
            &PvDatabase { inner },
            &self.cell,
            &self.field,
            self.request,
            ReadPolicy::Served { own },
        ));
        self.reader.unpark();
    }
}

/// How a metadata resolve takes the records it reads.
#[derive(Clone, Copy)]
pub(crate) enum ReadPolicy<'a> {
    /// Under each record's lock set, waiting for it.
    Wait,
    /// [`AsyncDbHandle::db_get`]'s: a record whose set is held elsewhere is
    /// not read, and `own`, the record the caller is inside, is read from
    /// itself. A record this thread holds for writing is read only through
    /// that view: the borrow lent no other.
    NoWait {
        own: Option<(&'a RecordCell, OwnRecord<'a>)>,
    },
    /// A read owed to a set, served by its holder for the reader
    /// ([`OwedRead::serve`](super::OwedRead::serve)): a record the holder has borrowed for writing
    /// is refused, `own` aside, since the borrow is the holder's own and the
    /// read is not.
    Served {
        own: Option<(&'a RecordCell, OwnRecord<'a>)>,
    },
}

impl<'a> ReadPolicy<'a> {
    /// `f` on `cell`'s instance; `None` when the policy does not wait and
    /// another thread holds the record, or when a served read finds it
    /// borrowed for writing.
    ///
    /// # Panics
    ///
    /// Under [`Self::NoWait`], if this thread holds the record for writing:
    /// C's `dbGet` reads the live field, which only the borrow's own view
    /// (`own`) reaches, and a `None` here would be a failed read.
    pub(crate) fn read<R>(
        self,
        cell: &RecordCell,
        f: impl FnOnce(&crate::server::record::RecordInstance) -> R,
    ) -> Option<R> {
        match self {
            Self::Wait => Some(f(&cell.read())),
            Self::NoWait { .. } => match cell.try_read() {
                Some(inst) => Some(f(&inst)),
                None => {
                    assert!(
                        !cell.lock_record().held_by_this_thread(),
                        "{} read by a dbGet while this thread holds it for writing \
                         and lent no view of it",
                        cell.name()
                    );
                    None
                }
            },
            Self::Served { .. } => cell.try_read().map(|inst| f(&inst)),
        }
    }

    /// The caller's own record, when `cell` is it.
    pub(crate) fn own(self, cell: &RecordCell) -> Option<OwnRecord<'a>> {
        match self {
            Self::NoWait {
                own: Some((at, own)),
            }
            | Self::Served {
                own: Some((at, own)),
            } if std::ptr::eq(at, cell) => Some(own),
            _ => None,
        }
    }
}

#[cfg(test)]
mod hop_rule_tests {
    use super::{hop_floor, hop_recurses};

    /// The thread's own rule recurses a frame entered high on its stack, the
    /// first time and once its floor is read, and parks one entered below it.
    #[test]
    fn a_frame_above_the_floor_recurses_and_one_below_parks() {
        std::thread::Builder::new()
            .stack_size(1024 * 1024)
            .spawn(|| {
                hop_floor::set(hop_floor::Rule::Os);
                assert!(hop_recurses(), "first read");
                assert!(hop_recurses(), "read floor");
                let here = 0u8;
                let above = std::ptr::addr_of!(here).addr() + 4096;
                hop_floor::set(hop_floor::Rule::Floor(above));
                assert!(!hop_recurses(), "a frame below the floor parks");
            })
            .unwrap()
            .join()
            .unwrap();
    }
}

#[cfg(test)]
mod in_process_tests {
    //! `OwnRecord::pact` is C `prec->pact`: TRUE for a put the record's own
    //! processing makes, by whichever of its paths, and FALSE once `process()`
    //! has returned, however it ended.

    use std::collections::HashMap;
    use std::sync::{Arc, Mutex};
    use std::task::{Context, Poll, Waker};

    use super::hop_floor::{self, Rule};
    use crate::error::{CaError, CaResult};
    use crate::server::database::{ProcStack, PvDatabase};
    use crate::server::ioc_builder::IocBuilder;
    use crate::server::record::{
        CycleHooks, FieldDesc, OwnFrame, ProcessAction, ProcessOutcome, Record,
    };
    use crate::types::{DbFieldType, DbfCode, EpicsValue};

    static FIELDS: &[FieldDesc] = &[
        FieldDesc::new("VAL", DbFieldType::Double, false),
        FieldDesc::new("MARK", DbFieldType::Double, false),
        FieldDesc {
            declared_dbf: DbfCode::Outlink,
            ..FieldDesc::new("OUT", DbFieldType::String, false)
        },
        FieldDesc {
            declared_dbf: DbfCode::Outlink,
            ..FieldDesc::new("OUTX", DbFieldType::String, false)
        },
        FieldDesc::new("MODE", DbFieldType::Double, false),
    ];

    /// `MODE` 1: the first pass goes asynchronous; 2: `process()` fails.
    const ASYNC: f64 = 1.0;
    const FAIL: f64 = 2.0;

    /// Each put into MARK, as (value, PACT seen by `special`).
    type Seen = Arc<Mutex<Vec<(f64, bool)>>>;

    /// Its OUT puts VAL, always 1, and then its OUTX puts 2.
    #[derive(Default)]
    struct Probe {
        seen: Seen,
        mark: f64,
        outx: String,
        mode: f64,
    }

    impl Record for Probe {
        fn record_type(&self) -> &'static str {
            "probe"
        }
        fn process_own(&mut self, _own: OwnFrame<'_>) -> CaResult<ProcessOutcome> {
            match self.mode {
                ASYNC => Ok(ProcessOutcome::async_pending()),
                FAIL => Err(CaError::InvalidValue("told to fail".into())),
                _ => Ok(ProcessOutcome::complete_with(vec![
                    ProcessAction::WriteDbLink {
                        link_field: "OUTX",
                        value: EpicsValue::Double(2.0),
                    },
                ])),
            }
        }
        fn cycle_hooks(&self) -> CycleHooks {
            CycleHooks::ALL.union(CycleHooks::OWN_FRAME)
        }
        fn get_field(&self, name: &str) -> Option<EpicsValue> {
            match name {
                "VAL" => Some(EpicsValue::Double(1.0)),
                "MARK" => Some(EpicsValue::Double(self.mark)),
                "OUTX" => Some(EpicsValue::String(self.outx.clone().into())),
                "MODE" => Some(EpicsValue::Double(self.mode)),
                _ => None,
            }
        }
        fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
            match name {
                "VAL" => {}
                "MARK" => self.mark = value.to_f64().unwrap(),
                "OUTX" => self.outx = value.text_g(),
                "MODE" => self.mode = value.to_f64().unwrap(),
                _ => return Err(CaError::FieldNotFound(name.into())),
            }
            Ok(())
        }
        fn special_own(&mut self, field: &str, after: bool, own: OwnFrame<'_>) -> CaResult<()> {
            if after && field == "MARK" {
                let pact = own.of(self).pact();
                self.seen.lock().unwrap().push((self.mark, pact));
            }
            Ok(())
        }
        fn declared_fields(&self) -> &'static [FieldDesc] {
            FIELDS
        }
    }

    async fn ioc(db: &str) -> (Arc<PvDatabase>, Seen) {
        let seen = Seen::default();
        let log = seen.clone();
        let (db, _) = IocBuilder::new()
            .register_record_type("probe", move || {
                Box::new(Probe {
                    seen: log.clone(),
                    ..Probe::default()
                })
            })
            .register_subroutine("boom", |_| panic!("boom"))
            .db_string(db, &HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        db.ioc_init().await;
        seen.lock().unwrap().clear();
        (db, seen)
    }

    async fn put(db: &PvDatabase, pv: &str, value: f64) {
        db.put_pv(pv, EpicsValue::Double(value)).await.unwrap();
    }

    /// What `special` saw since the last call, and then for a put of 9 from
    /// outside.
    async fn seen(db: &PvDatabase, seen: &Seen) -> (Vec<(f64, bool)>, bool) {
        let cycle = std::mem::take(&mut *seen.lock().unwrap());
        put(db, "P.MARK", 9.0).await;
        let outside = std::mem::take(&mut *seen.lock().unwrap());
        assert_eq!(outside.len(), 1);
        assert_eq!(outside[0].0, 9.0);
        (cycle, outside[0].1)
    }

    /// OUT into the record itself, a further output into it, and one from the
    /// target of its forward link.
    const SELF: &str = r#"
record(probe, "P") { field(OUT, "P.MARK NPP") field(OUTX, "P.MARK NPP") field(FLNK, "W") }
record(calcout, "W") { field(CALC, "3") field(OUT, "P.MARK NPP") }
"#;
    const OWN: [(f64, bool); 3] = [(1.0, true), (2.0, true), (3.0, true)];

    #[epics_macros_rs::epics_test]
    async fn a_put_of_the_records_own_cycle_sees_pact_and_one_from_outside_does_not() {
        for rule in [Rule::Os, Rule::Park] {
            hop_floor::set(rule);
            let (db, log) = ioc(SELF).await;
            assert_eq!(seen(&db, &log).await, (vec![], false));
            db.process_record("P").await.unwrap();
            assert_eq!(seen(&db, &log).await, (OWN.to_vec(), false));
        }
        hop_floor::set(Rule::Os);
    }

    /// The cycle parks at OUT, whose target processes, and makes its second
    /// output when it goes on.
    #[epics_macros_rs::epics_test]
    async fn a_parked_cycle_goes_on_inside_its_process() {
        for rule in [Rule::Os, Rule::Park] {
            hop_floor::set(rule);
            let (db, log) = ioc(r#"
record(probe, "P") { field(OUT, "Q PP") field(OUTX, "P.MARK NPP") field(FLNK, "W") }
record(ao, "Q") { field(OUT, "P.MARK NPP") }
record(calcout, "W") { field(CALC, "3") field(OUT, "P.MARK NPP") }
"#)
            .await;
            db.process_record("P").await.unwrap();
            assert_eq!(seen(&db, &log).await, (OWN.to_vec(), false));
        }
        hop_floor::set(Rule::Os);
    }

    #[epics_macros_rs::epics_test]
    async fn an_asynchronous_cycle_is_inside_its_process_to_the_end_of_its_tail() {
        for rule in [Rule::Os, Rule::Park] {
            hop_floor::set(rule);
            let (db, log) = ioc(SELF).await;
            put(&db, "P.MODE", ASYNC).await;
            db.process_record("P").await.unwrap();
            assert_eq!(seen(&db, &log).await, (vec![], true), "waiting");
            db.complete_async_record("P").await.unwrap();
            assert_eq!(
                seen(&db, &log).await,
                (vec![(1.0, true), (3.0, true)], false)
            );
        }
        hop_floor::set(Rule::Os);
    }

    /// The callback of a put a relink dropped arrives in a cycle begun since.
    #[epics_macros_rs::epics_test]
    async fn a_put_callback_ends_no_wait_but_its_own() {
        let (db, log) = ioc(SELF).await;
        let (_, rec) = db.lookup_record(b"P").unwrap();
        rec.read().enter_pact();
        db.complete_async_put(b"P");
        assert_eq!(seen(&db, &log).await, (vec![], true), "a delay");
        rec.read().enter_pact_for_output();
        db.complete_async_put(b"P");
        assert_eq!(seen(&db, &log).await, (vec![(3.0, true)], false), "a put");
        db.complete_async_put(b"P");
        assert_eq!(seen(&db, &log).await, (OWN.to_vec(), false), "no wait");
    }

    #[epics_macros_rs::epics_test]
    async fn a_cycle_that_fails_ends_its_process() {
        let (db, log) = ioc(SELF).await;
        put(&db, "P.MODE", FAIL).await;
        let _ = db.process_record("P").await;
        assert!(!seen(&db, &log).await.1);
    }

    #[epics_macros_rs::epics_test]
    #[allow(clippy::disallowed_methods, reason = "tests may catch_unwind")]
    async fn a_cycle_that_unwinds_ends_its_process() {
        for rule in [Rule::Os, Rule::Park] {
            hop_floor::set(rule);
            let (db, log) = ioc(r#"
record(probe, "P") { field(OUT, "B PP") }
record(sub, "B") { field(SNAM, "boom") }
"#)
            .await;
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                let mut visited = ProcStack::new();
                let mut cycle = db.process_record_with_links("P", &mut visited);
                match cycle.as_mut().poll(&mut Context::from_waker(Waker::noop())) {
                    Poll::Ready(r) => r,
                    Poll::Pending => panic!("pending"),
                }
            }))
            .expect_err("B panics");
            assert_eq!(seen(&db, &log).await, (vec![], false));
        }
        hop_floor::set(Rule::Os);
    }
}

#[cfg(test)]
mod external_cp_process_tests {
    use std::sync::Arc;
    use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
    use std::task::{Context, Wake};

    use super::{ExternalCpProcess, PvDatabase};
    use crate::server::database::LinkRef;
    use crate::server::record::{LinkFieldType, LinkProcessPolicy, OpenLatch};

    fn cp_link() -> ExternalCpProcess {
        let open = OpenLatch::ca(LinkProcessPolicy::ChannelProcess, LinkFieldType::In);
        ExternalCpProcess::new(LinkRef::new(b"SRC", &open))
    }

    struct Woken(AtomicBool);

    impl Wake for Woken {
        fn wake(self: Arc<Self>) {
            self.0.store(true, Ordering::Relaxed);
        }
    }

    /// Polls `future` once: whether it was woken, during the poll included.
    fn wakes(future: std::pin::Pin<&mut impl Future>) -> bool {
        let woken = Arc::new(Woken(AtomicBool::new(false)));
        let waker = woken.clone().into();
        assert!(future.poll(&mut Context::from_waker(&waker)).is_pending());
        woken.0.load(Ordering::Relaxed)
    }

    async fn running_db() -> PvDatabase {
        let (db, _) = crate::server::ioc_builder::IocBuilder::new()
            .build()
            .await
            .unwrap();
        db.process_cp_links_on_connect().await;
        PvDatabase::clone(&db)
    }

    /// `run_worker` asks for the database once in each pass, after it has
    /// taken the requests, and twice for the word before the first.
    #[epics_macros_rs::epics_test]
    async fn an_endless_source_gets_one_pass_a_poll() {
        for db in [Some(running_db().await), None] {
            let (process, asked) = (cp_link(), AtomicUsize::new(0));
            let mut worker = std::pin::pin!(process.run_worker(|| {
                if asked.fetch_add(1, Ordering::Relaxed) < 1000 {
                    process.request_init_ready();
                }
                db.clone()
            }));
            for poll in 0..5 {
                process.request();
                let before = asked.load(Ordering::Relaxed);
                let woken = wakes(worker.as_mut());
                let asked = asked.load(Ordering::Relaxed) - before;
                let word = if poll == 0 && db.is_some() { 2 } else { 0 };
                assert_eq!(asked, word + 1);
                assert_eq!(woken, db.is_some(), "requested in its pass");
            }
        }
    }

    #[epics_macros_rs::epics_test]
    async fn a_wake_is_for_a_request_no_pass_has_taken() {
        let (db, process) = (running_db().await, cp_link());
        let mut worker = std::pin::pin!(process.run_worker(|| Some(db.clone())));
        process.request();
        assert!(!wakes(worker.as_mut()), "the request before the pass");
        process.request();
        process.request_init_ready();
        assert!(!wakes(worker.as_mut()), "both are one pass");
        assert!(process.served_through(process.request_mark()));
    }

    #[epics_macros_rs::epics_test]
    async fn requests_beside_the_passes_are_all_served() {
        let db = running_db().await;
        let process = Arc::new(cp_link());
        let worker = process.clone();
        let _worker = db
            .inner
            .link_puts
            .spawn_cp_worker(async move { worker.run_worker(|| None).await });
        for _ in 0..1000 {
            let requests = || (0..20).for_each(|_| process.request());
            std::thread::scope(|threads| {
                threads.spawn(requests);
                requests();
            });
            let mark = process.request_mark();
            let served = process.until_settled(|| process.served_through(mark));
            crate::runtime::task::timeout(fact_budget::FACT_BUDGET, served)
                .await
                .expect("a request got no pass");
        }
    }
}
