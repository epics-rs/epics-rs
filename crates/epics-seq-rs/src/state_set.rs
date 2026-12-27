//! `SS_ID` and the calls generated code makes on it (`seqCom.h`,
//! `seq_snc.h`, `seq_if.c`). C's `seq_xxx(ss, ...)` is `ss.xxx(...)` in
//! snake case; snc's defaults for omitted arguments are snc-rs's to fill.
//!
//! Every call runs on the calling state set's thread and blocks it where
//! C's does (a `SYNC` get or put, `pvAssign`), so generated functions are
//! plain synchronous Rust.

use std::ops::DerefMut;
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::time::Instant;

use epics_base_rs::runtime::log::{ErrlogSevEnum, errlog_sev_vprintf};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::types::WallTime;
use epics_libcom_rs::cfmt::CFloat;
use parking_lot::Mutex;

use crate::c::CSrc;
use crate::program::ProgOptions;
use crate::pv::{NO_CONTEXT, NewChannel, PvEventType, PvVar, pv_time_get_current_double};
use crate::pvt::{
    BufSrc, Chan, DbChan, ProgDyn, Program, PvFailure, PvMeta, PvReq, QueueElem, ReqState,
    SeqQueue, Sscb, Told,
};
use crate::sync_sem::SyncCall;
use crate::types::{
    ChId, CharPtr, CompType, EfId, NOEVFLAG, PvSevr, PvStat, bit_clear, bit_set, bit_test,
};
use crate::var::{ProgramVars, SeqVar};

/// A `PVMETA` message from a C string literal.
fn message(s: &str) -> CharPtr {
    CharPtr::from_bytes(s.as_bytes())
}

/// The bytes of a C string argument, a null pointer's as `""`'s: C's
/// `if (!pvName) pvName = "";`.
fn text_or_empty(s: impl CSrc) -> Vec<u8> {
    if s.is_null() {
        Vec::new()
    } else {
        s.to_c_vec()
    }
}

/// `"pvGet"` / `"pvPut"`, as `check_pending` names the call.
fn call_name(ev: PvEventType) -> &'static str {
    match ev {
        PvEventType::Get => "pvGet",
        PvEventType::Put | PvEventType::Monitor => "pvPut",
    }
}

/// `SS_ID`: the state set a generated function runs in.
pub struct StateSet<V: 'static> {
    pub(crate) prog: Arc<Program<V>>,
    pub(crate) index: usize,
}

/// The completion array of `pvPutComplete` / `pvArrayGetComplete`: an
/// integer array variable, one element per channel of the multi-PV array.
pub trait CompleteFlags {
    fn set_flag(&self, index: usize, done: bool);
}

impl<T: From<bool>, const N: usize> CompleteFlags for SeqVar<[T; N]> {
    fn set_flag(&self, index: usize, done: bool) {
        self.modify(|a| a[index] = T::from(done))
    }
}

/// The `seq_if.c` calls other run-time modules make on the program.
impl<V: ProgramVars> Program<V> {
    /// C's `assert(ev_flag > 0 && ev_flag <= sp->numEvFlags)`.
    fn check_ef(&self, ef: EfId) {
        assert!(
            ef.0 > 0 && ef.0 <= self.table.num_ev_flags,
            "event flag {} is not one of 1..={}",
            ef.0,
            self.table.num_ev_flags
        );
    }

    /// `seq_efSet`: takes `dynamic`.
    pub fn ef_set(&self, ef: EfId) {
        let mut d = self.dynamic.lock();
        self.ef_set_locked(&mut d, ef);
    }

    /// `seq_efSet` from a caller that holds `dynamic` (`d`), where C
    /// relocks its recursive `sp->lock`.
    pub fn ef_set_locked(&self, d: &mut ProgDyn, ef: EfId) {
        self.set_flag(d, ef);
        self.ss_wakeup(ef.0);
    }

    /// Set `ef` and wake nobody: whether it was set.
    pub(crate) fn set_flag(&self, d: &mut ProgDyn, ef: EfId) -> bool {
        self.check_ef(ef);
        let was_set = bit_test(&d.ev_flags, ef.0);
        bit_set(&mut d.ev_flags, ef.0);
        was_set
    }

    /// `seq_exit`: set `die` and wake every state set.
    pub fn exit(&self) {
        self.die.store(true, Ordering::SeqCst);
        // Leave even a thread still waiting for the first connect.
        self.ready.signal();
        for ss in &self.ss {
            ss.circuit.signal();
        }
        self.ss_wakeup(0);
    }
}

impl<V: ProgramVars> StateSet<V> {
    /// `optTest(sp, OPT_SAFE)`.
    fn safe(&self) -> bool {
        self.prog.table.vars.safe()
    }

    fn chan(&self, ch: ChId) -> &Chan<V> {
        &self.prog.chans[ch.index()]
    }

    fn sscb(&self) -> &Sscb<V> {
        &self.prog.ss[self.index]
    }

    /// `ch->dbch`, under `dynamic`.
    fn with_dbch<R>(&self, ch: ChId, f: impl FnOnce(Option<&DbChan>) -> R) -> R {
        f(self.prog.dynamic.lock().dbch(ch))
    }

    /// [`Program::meta`] of an assigned channel, `None` if `ch` is not
    /// assigned.
    fn assigned_meta(&self, ch: ChId) -> Option<PvMeta> {
        self.pv_assigned(ch).then(|| self.prog.meta(self.index, ch))
    }

    /// `ch->queue`.
    fn queue(&self, ch: ChId) -> Option<&SeqQueue> {
        let def = self.chan(ch).def;
        (def.queue_size > 0).then(|| &self.prog.queues[def.queue_index as usize])
    }

    fn told(&self, ch: ChId) -> &Mutex<Option<Told>> {
        &self.sscb().told[ch.index()]
    }

    fn req_slot(&self, ev: PvEventType, ch: ChId) -> &Mutex<ReqState> {
        self.sscb().req_slot(ev, ch)
    }

    /// Tell this state set the `failure` of its request; returns its status.
    /// Under `dynamic`, as a `pvAssign` that ends what was told.
    fn tell(&self, _: &ProgDyn, ch: ChId, failure: PvFailure) -> PvStat {
        let status = failure.status;
        let values = self.chan(ch).var_lock.lock().values;
        *self.told(ch).lock() = Some(Told { failure, values });
        status
    }

    /// `check_connected`, under `dynamic` (`d`), for the next request of
    /// kind `next`, which ends here on a channel without a circuit; `None`
    /// for a put without completion.
    fn check_connected(&self, d: &ProgDyn, next: Option<PvEventType>, ch: ChId) -> PvStat {
        if d.dbch(ch).is_some_and(DbChan::connected) {
            return PvStat::Ok;
        }
        let lost = PvFailure::disconnected();
        if let Some(ev) = next {
            *self.req_slot(ev, ch).lock() = ReqState::Failed(lost.clone());
        }
        self.tell(d, ch, lost)
    }

    /// `completion_timeout`. C picks the text with `pvEventGet ? ...`,
    /// which is always "put" since `pvEventGet` is 0; here `ev` picks it.
    fn completion_timeout(ev: PvEventType) -> PvFailure {
        let text = match ev {
            PvEventType::Get => "get completion failure",
            PvEventType::Put | PvEventType::Monitor => "put completion failure",
        };
        PvFailure {
            status: PvStat::Timeout,
            severity: PvSevr::Error,
            message: message(text),
            past: false,
        }
    }

    /// Held until a `comp` request call returns.
    fn sync_call(&self, comp: CompType) -> Option<SyncCall<'_>> {
        (comp == CompType::Sync).then(|| self.sscb().sync_sem.call())
    }

    /// `check_pending`: wait out (`SYNC`) or refuse (`ASYNC`) a request
    /// of this state set still pending on `ch`.
    fn check_pending(&self, ev: PvEventType, ch: ChId, comp: CompType, tmo: f64) -> PvStat {
        let call = call_name(ev);
        let var_name = self.chan(ch).def.var_name;
        // The name of `ch`'s pv while a request of this state set is
        // pending on it.
        let pending = |d: &ProgDyn| {
            d.pending(ch, self.index, ev)?;
            d.dbch(ch).map(|dbch| dbch.db_name.clone())
        };
        match comp {
            CompType::Sync => {
                if tmo <= 0.0 {
                    errlog_sev_vprintf(
                        ErrlogSevEnum::Major,
                        format_args!(
                            "{call}({var_name},SYNC,{:.6}): user error (timeout must be positive)\n",
                            CFloat(tmo)
                        ),
                    );
                    return PvStat::Error;
                }
                let req = {
                    let d = self.prog.dynamic.lock();
                    d.pending(ch, self.index, ev).cloned()
                };
                if let Some(req) = req {
                    let d = self.wait_ended(&req, tmo);
                    let Some(pv) = pending(&d) else {
                        // The end of another call's request is an event.
                        self.sscb().sync_sem.signal();
                        return self.check_connected(&d, Some(ev), ch);
                    };
                    errlog_sev_vprintf(
                        ErrlogSevEnum::Major,
                        format_args!(
                            "{call}(ss {}, var {var_name}, pv {pv}): failed (timeout \
                             waiting for other {call} requests to finish)\n",
                            self.sscb().def.ss_name,
                        ),
                    );
                    return self.tell(&d, ch, Self::completion_timeout(ev));
                }
            }
            CompType::Async => {
                if let Some(pv) = pending(&self.prog.dynamic.lock()) {
                    errlog_sev_vprintf(
                        ErrlogSevEnum::Major,
                        format_args!(
                            "{call}(ss {}, var {var_name}, pv {pv}): user error \
                             (there is already a {call} pending for this channel/\
                             state set combination)\n",
                            self.sscb().def.ss_name,
                        ),
                    );
                    return PvStat::Error;
                }
            }
            CompType::Default => {}
        }
        PvStat::Ok
    }

    /// `ch`'s pv, for a call made without `dynamic`: `None` when it is
    /// unassigned or not created yet.
    fn pvid(&self, ch: ChId) -> Option<Arc<PvVar>> {
        self.with_dbch(ch, |d| d.and_then(|d| d.pvid.clone()))
    }

    /// Make an `ev` pending on `ch`, with the pv it is pending on and whether
    /// it has to wait for the pv's first circuit.
    fn begin_req(
        &self,
        ev: PvEventType,
        ch: ChId,
        comp: CompType,
    ) -> Option<(Arc<PvReq>, Arc<PvVar>, bool)> {
        let mut d = self.prog.dynamic.lock();
        self.sscb().next_req(&d, ev, ch);
        let dbch = d.dbch(ch)?;
        let pvid = dbch.pvid.clone()?;
        let waits = (ev, comp) == (PvEventType::Get, CompType::Sync) && dbch.never_connected();
        let req = d.begin_req(ch, self.index, ev);
        if comp == CompType::Sync {
            // Before the start: an in-process pv answers inside it.
            req.awaited.store(true, Ordering::Relaxed);
            if ev == PvEventType::Put {
                self.sscb().sync_sem.expect_echo(ch);
            }
        }
        Some((req, pvid, waits))
    }

    /// Wait up to `tmo` for the first circuit of the pv `req` is to be sent
    /// to: what is left of `tmo`, or how `req` ended unsent. C waits out
    /// `tmo` with the get unsent, a connect or not.
    fn wait_circuit(&self, req: &Arc<PvReq>, tmo: f64) -> Result<f64, PvStat> {
        let start = Instant::now();
        loop {
            let left = tmo - start.elapsed().as_secs_f64();
            let mut d = self.prog.dynamic.lock();
            let goes_on = d.is_pending(req) && left > 0.0;
            if goes_on && !d.dbch(req.ch).is_some_and(DbChan::never_connected) {
                return Ok(left);
            }
            if !goes_on || self.prog.die.load(Ordering::SeqCst) {
                return Err(self.end_wait(&mut d, req));
            }
            drop(d);
            self.prog.event_wait(self.index, &self.sscb().circuit, left);
        }
    }

    /// Wait up to `tmo` until `req` is pending no more; returns with the
    /// hold of `dynamic` that tells. C waits on `syncSem`, which takes the
    /// events that come meanwhile, a stop's included, from the conditions
    /// tested before the call, and starts `tmo` again after each.
    fn wait_ended(&self, req: &Arc<PvReq>, tmo: f64) -> impl DerefMut<Target = ProgDyn> {
        let d = self.prog.dynamic.lock();
        if !d.is_pending(req) {
            // The answer came inside the call: `syncSem` keeps its signal,
            // whether or not a condition names the variable. A put does not
            // poll: each goes over what others have put.
            self.sscb()
                .sync_sem
                .signal_answer(req.evt == PvEventType::Get);
            return d;
        }
        req.awaited.store(true, Ordering::Relaxed);
        drop(d);
        self.prog.event_wait(self.index, &req.ended, tmo);
        let d = self.prog.dynamic.lock();
        req.awaited.store(false, Ordering::Relaxed);
        d
    }

    /// `wait_complete`: wait until `req` is pending no more.
    fn wait_complete(&self, req: &Arc<PvReq>, tmo: f64) -> PvStat {
        self.end_wait(&mut self.wait_ended(req, tmo), req)
    }

    /// The call that made `req` waits no more: what it returns, a timeout if
    /// `req` is still pending.
    fn end_wait(&self, d: &mut ProgDyn, req: &Arc<PvReq>) -> PvStat {
        if d.end_req(req) {
            *self.req_slot(req.evt, req.ch).lock() =
                ReqState::Failed(Self::completion_timeout(req.evt));
        }
        self.req_status(d, req)
    }

    /// What the call that made `req`, pending no more, returns: its failure,
    /// which it tells unless `ch` has another pv by now.
    fn req_status(&self, d: &ProgDyn, req: &PvReq) -> PvStat {
        let end = self.req_slot(req.evt, req.ch).lock().clone();
        match end {
            ReqState::Failed(failure) => self.tell(d, req.ch, failure),
            ReqState::Replaced(status) => status,
            ReqState::Idle | ReqState::Answered => PvStat::Ok,
        }
    }

    /// `pv_call_failure`: tell `status` and the message of `pvid`, which
    /// refused the call, unless `ch` has another pv by now. Returns the pv's
    /// name and message, and the failure.
    fn pv_call_failure(
        &self,
        d: &ProgDyn,
        ch: ChId,
        pvid: Option<&Arc<PvVar>>,
        status: PvStat,
    ) -> (String, Option<Arc<str>>, PvFailure) {
        let mess = pvid.and_then(|pvid| pvid.message());
        let failure = PvFailure {
            status,
            severity: PvSevr::Error,
            message: mess.as_deref().map_or_else(CharPtr::default, message),
            past: false,
        };
        let dbch = d.dbch(ch);
        if dbch.and_then(|dbch| dbch.pvid.as_ref()).map(Arc::as_ptr) == pvid.map(Arc::as_ptr) {
            self.tell(d, ch, failure.clone());
        }
        let name = match (pvid, dbch) {
            (Some(pvid), _) => pvid.name().to_owned(),
            (None, Some(dbch)) => dbch.db_name.clone(),
            (None, None) => "(null)".into(),
        };
        (name, mess, failure)
    }

    /// [`Self::pv_call_failure`] and its errlog line: `func` refused
    /// `call`'s request.
    fn call_failure(
        &self,
        d: &ProgDyn,
        (call, func): (&str, &str),
        ch: ChId,
        pvid: Option<&Arc<PvVar>>,
        status: PvStat,
    ) -> PvFailure {
        let (name, mess, failure) = self.pv_call_failure(d, ch, pvid, status);
        errlog_sev_vprintf(
            ErrlogSevEnum::Fatal,
            format_args!(
                "{call}(var {}, pv {name}): {func}() failure: {}\n",
                self.chan(ch).def.var_name,
                mess.as_deref().unwrap_or("(null)")
            ),
        );
        failure
    }

    /// Make an `ev` pending on `ch` and `start` it on the channel's pv,
    /// then with `SYNC` wait for its answer.
    fn request(
        &self,
        ev: PvEventType,
        ch: ChId,
        comp: CompType,
        mut tmo: f64,
        start: impl FnOnce(&PvVar, Arc<PvReq>) -> PvStat,
    ) -> PvStat {
        let begun = self.begin_req(ev, ch, comp);
        if let Some((req, _, true)) = &begun {
            match self.wait_circuit(req, tmo) {
                Ok(left) => tmo = left,
                Err(status) => return status,
            }
        }
        let status = match &begun {
            Some((req, pvid, _)) => start(pvid, Arc::clone(req)),
            None => PvStat::Error,
        };
        if status != PvStat::Ok {
            let mut d = self.prog.dynamic.lock();
            if let Some((req, ..)) = &begun
                && !d.end_req(req)
            {
                return self.req_status(&d, req);
            }
            let func = match ev {
                PvEventType::Get => "pvVarGetCallback",
                PvEventType::Put | PvEventType::Monitor => "pvVarPutCallback",
            };
            let pvid = begun.as_ref().map(|(_, pvid, _)| pvid);
            let refused = self.call_failure(&d, (call_name(ev), func), ch, pvid, status);
            *self.req_slot(ev, ch).lock() = ReqState::Failed(refused);
            self.check_connected(&d, Some(ev), ch);
            return status;
        }
        match &begun {
            Some((req, ..)) if comp == CompType::Sync => {
                self.prog.pv_sys.flush();
                self.wait_complete(req, tmo)
            }
            _ => PvStat::Ok,
        }
    }

    /// `seq_pvArrayGetComplete` / `seq_pvArrayPutComplete`.
    fn array_complete(
        &self,
        ev: PvEventType,
        ch: ChId,
        length: u32,
        any: bool,
        complete: Option<&dyn CompleteFlags>,
    ) -> bool {
        let (mut any_done, mut all_done) = (false, true);
        for n in 0..length {
            let ch = ch.offset(n.into());
            let d = self.single_complete(ev, ch);
            any_done |= d;
            all_done &= d;
            match complete {
                Some(c) => c.set_flag(n as usize, d),
                None if any == d => break,
                None => {}
            }
        }
        if any { any_done } else { all_done }
    }

    /// Tell a complete call how `ch`'s last request ended, none being
    /// pending, and copy a get's value in under `+s`. With no request to tell
    /// of it is the channel's state, as in C. Neither leaves the failure told
    /// that is past; one of a request that failed later, or of a refused put
    /// without completion, stays told.
    fn tell_end(&self, d: impl DerefMut<Target = ProgDyn>, ev: PvEventType, ch: ChId) {
        let end = self.req_slot(ev, ch).lock().clone();
        let copy = match end {
            ReqState::Failed(failure) => {
                self.tell(&d, ch, failure);
                false
            }
            ReqState::Answered | ReqState::Idle | ReqState::Replaced(_) => {
                self.told(ch).lock().take_if(|told| told.failure.past);
                let answered = matches!(end, ReqState::Answered);
                let usable = answered || d.dbch(ch).is_some_and(DbChan::connected);
                if !usable {
                    self.tell(&d, ch, PvFailure::disconnected());
                }
                usable
            }
        };
        drop(d);
        if copy && ev == PvEventType::Get && self.safe() {
            self.prog.ss_read_buffer(self.index, ch, false);
        }
    }

    /// A user error for an unassigned channel, which safe mode takes as
    /// anonymous.
    fn not_assigned(&self, sev: ErrlogSevEnum, call: &str, ch: ChId) {
        if !self.safe() {
            errlog_sev_vprintf(
                sev,
                format_args!(
                    "{call}({}): user error (not assigned to a PV)\n",
                    self.chan(ch).def.var_name
                ),
            );
        }
    }

    /// Clear the flag `ch` is synced to, if any, once its queue is empty:
    /// under the hold of `dynamic` that emptied it, or an element put in
    /// between would lose its flag.
    fn clear_emptied_flag(&self, d: &mut ProgDyn, ch: ChId, queue: &SeqQueue) {
        let ef = d.synced_to(ch);
        if ef != NOEVFLAG && queue.is_empty() {
            bit_clear(&mut d.ev_flags, ef.0);
        }
    }

    /// `anonymous_put`: a safe-mode put to an anonymous channel, into its
    /// queue or the shared buffer.
    fn anonymous_put(&self, ch: ChId) {
        let chan = self.chan(ch);
        let mut d = self.prog.dynamic.lock();
        if let Some(queue) = self.queue(ch) {
            // pvGetQ reads an element's meta only once ch is assigned.
            let meta = chan.var_lock.lock();
            let value = (chan.def.var)(self.var()).load(chan.db_count.load(Ordering::Relaxed));
            let full = queue.put(QueueElem {
                value,
                meta: meta.clone(),
            });
            if full {
                errlog_sev_vprintf(
                    ErrlogSevEnum::Minor,
                    format_args!(
                        "pvPut on queued channel '{}' (anonymous): last queue element \
                         overwritten (queue is full)\n",
                        chan.def.var_name
                    ),
                );
            }
        } else {
            let dirtify = chan.monitored.load(Ordering::Relaxed);
            self.prog
                .ss_write_buffer(ch, BufSrc::StateSet(self.index), None, dirtify);
        }
        let ef = d.synced_to(ch);
        if ef != NOEVFLAG {
            self.prog.ef_set_locked(&mut d, ef);
        }
        self.prog.ss_wakeup(chan.def.event_num);
    }

    /// `seq_pvSingleMonitor`.
    fn single_monitor(&self, ch: ChId, turn_on: bool, what: &str) -> PvStat {
        let chan = self.chan(ch);
        let assigned = {
            let d = self.prog.dynamic.lock();
            let assigned = d.dbch(ch).is_some();
            if assigned || self.safe() {
                // C sets it TRUE for an unassigned pvStopMonitor too.
                chan.monitored.store(turn_on, Ordering::Relaxed);
            }
            assigned
        };
        if !assigned {
            if self.safe() {
                return PvStat::Ok;
            }
            errlog_sev_vprintf(
                ErrlogSevEnum::Major,
                format_args!(
                    "{what}({}): user error (not assigned to a PV)\n",
                    chan.def.var_name
                ),
            );
            return PvStat::Error;
        }
        match self.prog.seq_camonitor(ch) {
            Ok(()) => PvStat::Ok,
            Err((status, pvid)) => {
                self.pv_call_failure(&self.prog.dynamic.lock(), ch, Some(&pvid), status);
                status
            }
        }
    }

    /// [`Self::single_monitor`] of each channel, up to the first failure.
    fn array_monitor(&self, ch: ChId, length: u32, turn_on: bool, what: &str) -> PvStat {
        (0..length)
            .map(|n| self.single_monitor(ch.offset(n.into()), turn_on, what))
            .find(|&status| status != PvStat::Ok)
            .unwrap_or(PvStat::Ok)
    }

    /// `seq_pvGetComplete` / `seq_pvSinglePutComplete`. C tells whether the
    /// channel is connected by now, not how the request ended.
    fn single_complete(&self, ev: PvEventType, ch: ChId) -> bool {
        if !self.pv_assigned(ch) {
            let call = match ev {
                PvEventType::Get => "pvGetComplete",
                PvEventType::Put | PvEventType::Monitor => "pvPutComplete",
            };
            self.not_assigned(ErrlogSevEnum::Major, call, ch);
            return true;
        }
        let d = self.prog.dynamic.lock();
        if d.pending(ch, self.index, ev).is_some() {
            return false;
        }
        self.tell_end(d, ev, ch);
        true
    }

    /// The database `seq` started this program on: where a companion makes
    /// what C code makes in its own IOC, such as asynOctetSocket's port.
    pub fn database(&self) -> &PvDatabase {
        &self.prog.db
    }

    /// `seqg_var`: the variables this state set sees — the instance's
    /// block, or its own copy under `+s`.
    pub fn var(&self) -> &V {
        self.prog.ss[self.index]
            .var
            .as_ref()
            .unwrap_or_else(|| self.prog.var())
    }

    /// `seq_efSet`.
    pub fn ef_set(&self, ef: EfId) {
        self.prog.ef_set(ef)
    }

    /// `seq_efTest`. In safe mode it also copies in the channels synced to
    /// the flag.
    pub fn ef_test(&self, ef: EfId) -> bool {
        self.prog.check_ef(ef);
        let d = self.prog.dynamic.lock();
        let is_set = bit_test(&d.ev_flags, ef.0);
        if self.safe() {
            self.prog.ss_read_buffer_selective(&d, self.index, ef);
        }
        is_set
    }

    /// `seq_efClear`: whether the flag was set.
    pub fn ef_clear(&self, ef: EfId) -> bool {
        self.prog.check_ef(ef);
        let mut d = self.prog.dynamic.lock();
        let is_set = bit_test(&d.ev_flags, ef.0);
        bit_clear(&mut d.ev_flags, ef.0);
        self.prog.ss_wakeup(ef.0);
        is_set
    }

    /// `seq_efTestAndClear`.
    pub fn ef_test_and_clear(&self, ef: EfId) -> bool {
        self.prog.check_ef(ef);
        let mut d = self.prog.dynamic.lock();
        let is_set = bit_test(&d.ev_flags, ef.0);
        bit_clear(&mut d.ev_flags, ef.0);
        if self.safe() {
            self.prog.ss_read_buffer_selective(&d, self.index, ef);
        }
        is_set
    }

    /// `seq_pvGet`: [`Self::pv_get_tmo`] with [`crate::DEFAULT_TIMEOUT`].
    pub fn pv_get(&self, ch: ChId, comp: CompType) -> PvStat {
        self.pv_get_tmo(ch, comp, crate::DEFAULT_TIMEOUT)
    }

    /// `seq_pvGetTmo`; `tmo` in seconds.
    pub fn pv_get_tmo(&self, ch: ChId, comp: CompType, tmo: f64) -> PvStat {
        let chan = self.chan(ch);
        if !self.pv_assigned(ch) {
            if self.safe() {
                // An anonymous get completes at once, from the shared buffer.
                self.prog.ss_read_buffer(self.index, ch, false);
                return PvStat::Ok;
            }
            self.not_assigned(ErrlogSevEnum::Major, "pvGet", ch);
            return PvStat::Error;
        }
        let comp = match comp {
            CompType::Default if self.prog.table.options.test(ProgOptions::ASYNC) => {
                CompType::Async
            }
            CompType::Default => CompType::Sync,
            comp => comp,
        };
        let _call = self.sync_call(comp);
        let status = self.check_pending(PvEventType::Get, ch, comp, tmo);
        if status != PvStat::Ok {
            return status;
        }
        let status = self.request(PvEventType::Get, ch, comp, tmo, |pvid, req| {
            let prog = Arc::clone(&self.prog);
            let count = chan.db_count.load(Ordering::Relaxed);
            pvid.get_callback(chan.def.var_type.get_type(), count, move |ev| {
                prog.seq_req_handler(&req, ev)
            })
        });
        if status == PvStat::Ok && comp == CompType::Sync && self.safe() {
            self.prog.ss_read_buffer(self.index, ch, false);
        }
        status
    }

    /// `seq_pvGetQ`: take the oldest queued value into the variable;
    /// false when the queue was empty.
    pub fn pv_get_q(&self, ch: ChId) -> bool {
        let chan = self.chan(ch);
        let Some(queue) = self.queue(ch) else {
            errlog_sev_vprintf(
                ErrlogSevEnum::Major,
                format_args!("pvGetQ({}): user error (not queued)\n", chan.def.var_name),
            );
            return false;
        };
        let mut d = self.prog.dynamic.lock();
        let elem = queue.get();
        if let Some(elem) = &elem {
            // getq_cp: an assigned channel takes the element's alarm and
            // stamp but keeps its message.
            let assigned = d.dbch(ch).is_some();
            let take = |m: &mut PvMeta| {
                if assigned {
                    m.status = elem.meta.status;
                    m.severity = elem.meta.severity;
                    m.timestamp = elem.meta.timestamp;
                }
            };
            let count = chan.db_count.load(Ordering::Relaxed);
            let cell = (chan.def.var)(self.var());
            if self.safe() {
                take(&mut self.sscb().meta[ch.index()].lock());
                *self.told(ch).lock() = None;
                cell.store(&elem.value, count);
            } else {
                // The shared buffer: value and meta under one var_lock hold.
                let mut meta = chan.var_lock.lock();
                take(&mut meta);
                meta.values += 1;
                cell.store(&elem.value, count);
            }
        }
        self.clear_emptied_flag(&mut d, ch, queue);
        elem.is_some()
    }

    /// `seq_pvFlushQ`.
    pub fn pv_flush_q(&self, ch: ChId) {
        let Some(queue) = self.queue(ch) else {
            errlog_sev_vprintf(
                ErrlogSevEnum::Minor,
                format_args!(
                    "pvFlushQ({}): user error (not queued)\n",
                    self.chan(ch).def.var_name
                ),
            );
            return;
        };
        let mut d = self.prog.dynamic.lock();
        queue.flush();
        self.clear_emptied_flag(&mut d, ch, queue);
    }

    /// `seq_pvFreeQ`, which `seqCom.h` defines as `seq_pvFlushQ`.
    pub fn pv_free_q(&self, ch: ChId) {
        self.pv_flush_q(ch)
    }

    /// `seq_pvPut`: [`Self::pv_put_tmo`] with [`crate::DEFAULT_TIMEOUT`].
    pub fn pv_put(&self, ch: ChId, comp: CompType) -> PvStat {
        self.pv_put_tmo(ch, comp, crate::DEFAULT_TIMEOUT)
    }

    /// `seq_pvPutTmo`; `tmo` in seconds.
    pub fn pv_put_tmo(&self, ch: ChId, comp: CompType, tmo: f64) -> PvStat {
        let chan = self.chan(ch);
        if !self.pv_assigned(ch) {
            if self.safe() {
                self.anonymous_put(ch);
                return PvStat::Ok;
            }
            self.not_assigned(ErrlogSevEnum::Major, "pvPut", ch);
            return PvStat::Error;
        }
        let completes = comp != CompType::Default;
        let next = completes.then_some(PvEventType::Put);
        let status = self.check_connected(&self.prog.dynamic.lock(), next, ch);
        if status != PvStat::Ok {
            return status;
        }
        let _call = self.sync_call(comp);
        // +a was never honoured for a put: DEFAULT is fire and forget.
        let status = self.check_pending(PvEventType::Put, ch, comp, tmo);
        if status != PvStat::Ok {
            return status;
        }
        let ty = chan.def.var_type.put_type();
        let cell = (chan.def.var)(self.var());
        let count = || chan.db_count.load(Ordering::Relaxed);
        if !completes {
            let pvid = self.pvid(ch);
            let status = pvid.as_ref().map_or(PvStat::Error, |pvid| {
                let count = count();
                pvid.put_no_block(ty, count, cell.load(count))
            });
            let d = self.prog.dynamic.lock();
            if status != PvStat::Ok {
                self.call_failure(&d, ("pvPut", "pvVarPutNoBlock"), ch, pvid.as_ref(), status);
                return status;
            }
            self.sscb().next_req(&d, PvEventType::Put, ch);
            return PvStat::Ok;
        }
        self.request(PvEventType::Put, ch, comp, tmo, |pvid, req| {
            let prog = Arc::clone(&self.prog);
            let count = count();
            pvid.put_callback(ty, count, cell.load(count), move |ev| {
                prog.seq_req_handler(&req, ev)
            })
        })
    }

    /// `seq_pvGetComplete`. In safe mode a completed get also copies the
    /// value in.
    pub fn pv_get_complete(&self, ch: ChId) -> bool {
        self.pv_array_get_complete(ch, 1, false, None)
    }

    /// `seq_pvPutComplete(ss, ch, length, any, complete)`.
    pub fn pv_put_complete(
        &self,
        ch: ChId,
        length: u32,
        any: bool,
        complete: Option<&dyn CompleteFlags>,
    ) -> bool {
        self.pv_array_put_complete(ch, length, any, complete)
    }

    /// `seq_pvGetCancel`.
    pub fn pv_get_cancel(&self, ch: ChId) {
        self.cancel(PvEventType::Get, ch, "pvGetCancel")
    }

    /// `seq_pvPutCancel`.
    pub fn pv_put_cancel(&self, ch: ChId) {
        self.cancel(PvEventType::Put, ch, "pvPutCancel")
    }

    fn cancel(&self, ev: PvEventType, ch: ChId, call: &str) {
        if !self.pv_assigned(ch) {
            self.not_assigned(ErrlogSevEnum::Minor, call, ch);
            return;
        }
        let mut d = self.prog.dynamic.lock();
        if let Some(req) = d.pending(ch, self.index, ev).cloned() {
            d.end_req(&req);
        }
        *self.req_slot(ev, ch).lock() = ReqState::Idle;
    }

    /// `seq_pvAssignSubst`: `pvAssign` after macro substitution.
    pub fn pv_assign_subst(&self, ch: ChId, name: impl CSrc) -> PvStat {
        let name = text_or_empty(name);
        let name = String::from_utf8_lossy(&name);
        self.pv_assign(ch, &*self.prog.mac_eval(&name, 100))
    }

    /// `seq_pvAssign`; `""` unassigns.
    pub fn pv_assign(&self, ch: ChId, name: impl CSrc) -> PvStat {
        let name = String::from_utf8_lossy(&text_or_empty(name)).into_owned();
        let chan = self.chan(ch);
        // Made with no lock held: it may wait for the CA client.
        let created = (!name.is_empty()).then(|| NewChannel::create(&self.prog.pv_sys, &name));
        let mut d = self.prog.dynamic.lock();
        // The new pv takes the old one's place under one hold, so no other
        // state set finds the variable unassigned. C destroys the old one
        // first and leaves it in the channel meanwhile. The monitor dies
        // with the pv; monitored stays, as the new channel inherits it.
        let old = d.unassign_dbch(ch);
        // The next pv has nothing to tell of a request made before it, which
        // may have been refused for want of a pv.
        for ss in &self.prog.ss {
            for ev in [PvEventType::Get, PvEventType::Put] {
                ss.req_slot(ev, ch).lock().replace_pv();
            }
            *ss.told[ch.index()].lock() = None;
        }
        for req in old.iter().flat_map(DbChan::requests) {
            *self.prog.ss[req.ss].req_slot(req.evt, ch).lock() =
                ReqState::Replaced(PvStat::Disconn);
            self.prog.request_ended(req);
            self.prog.ss[req.ss].circuit.signal();
        }
        let mut status = PvStat::Ok;
        match created {
            None => {}
            Some(Ok(new)) => {
                // C reuses a replaced channel's dbCount and meta data and
                // callocs a new one's.
                if old.is_none() {
                    chan.db_count.store(0, Ordering::Relaxed);
                    let mut meta = chan.var_lock.lock();
                    let values = meta.values;
                    *meta = PvMeta {
                        values,
                        ..PvMeta::zeroed()
                    };
                }
                let binding = d.assign_dbch(ch, name.clone());
                self.prog.pv_var_store(&mut d, ch, &name, new, binding);
            }
            Some(Err(failed)) => {
                // C frees the channel and leaves ch->dbch pointing at it.
                status = failed;
                errlog_sev_vprintf(
                    ErrlogSevEnum::Fatal,
                    format_args!(
                        "pvAssign(var {}, pv {name}): pvVarCreate() failure: {NO_CONTEXT}\n",
                        chan.def.var_name
                    ),
                );
            }
        }
        if d.dbch(ch).is_none() {
            chan.db_count.store(chan.def.count, Ordering::Relaxed);
        }
        drop(d);
        if let Some(pvid) = old.and_then(|old| old.pvid)
            && pvid.destroy() != PvStat::Ok
        {
            errlog_sev_vprintf(
                ErrlogSevEnum::Fatal,
                format_args!(
                    "pvAssign(var {}, pv {}): pvVarDestroy() failure: {}\n",
                    chan.def.var_name,
                    pvid.name(),
                    pvid.message().as_deref().unwrap_or("(null)")
                ),
            );
        }
        status
    }

    /// `seq_pvMonitor`.
    pub fn pv_monitor(&self, ch: ChId) -> PvStat {
        self.single_monitor(ch, true, "pvMonitor")
    }

    /// `seq_pvStopMonitor`.
    pub fn pv_stop_monitor(&self, ch: ChId) -> PvStat {
        self.single_monitor(ch, false, "pvStopMonitor")
    }

    /// `seq_pvSync`; [`crate::NOEVFLAG`] removes the sync.
    pub fn pv_sync(&self, ch: ChId, ef: EfId) {
        self.pv_array_sync(ch, 1, ef)
    }

    /// `seq_pvName`: the name after substitution, null when unassigned.
    pub fn pv_name(&self, ch: ChId) -> CharPtr {
        self.with_dbch(ch, |d| {
            d.map_or_else(CharPtr::default, |d| message(&d.db_name))
        })
    }

    /// `seq_pvCount`.
    pub fn pv_count(&self, ch: ChId) -> u32 {
        self.chan(ch).db_count.load(Ordering::Relaxed)
    }

    /// `seq_pvStatus`: the last event's status, or the failure of a request
    /// of this state set, from the call that told it until the pv's next
    /// value or the state set's next request.
    pub fn pv_status(&self, ch: ChId) -> PvStat {
        self.assigned_meta(ch).map_or(PvStat::Ok, |m| m.status)
    }

    /// `seq_pvSeverity`.
    pub fn pv_severity(&self, ch: ChId) -> PvSevr {
        self.assigned_meta(ch).map_or(PvSevr::OK, |m| m.severity)
    }

    /// `seq_pvTimeStamp`: now, for an unassigned channel.
    pub fn pv_time_stamp(&self, ch: ChId) -> WallTime {
        self.assigned_meta(ch)
            .map_or_else(WallTime::now, |m| m.timestamp)
    }

    /// `seq_pvMessage`: `""` for an unassigned channel.
    pub fn pv_message(&self, ch: ChId) -> CharPtr {
        self.assigned_meta(ch)
            .map_or_else(|| message(""), |m| m.message)
    }

    /// `seq_pvAssigned`.
    pub fn pv_assigned(&self, ch: ChId) -> bool {
        self.with_dbch(ch, |d| d.is_some())
    }

    /// `seq_pvConnected`: in safe mode an anonymous channel counts as
    /// connected.
    pub fn pv_connected(&self, ch: ChId) -> bool {
        self.with_dbch(ch, |d| d.map_or(self.safe(), DbChan::connected))
    }

    /// `seq_pvIndex`: the channel itself.
    pub fn pv_index(&self, ch: ChId) -> ChId {
        ch
    }

    /// `seq_pvFlush`.
    pub fn pv_flush(&self) {
        self.prog.pv_sys.flush();
    }

    /// `seq_delay`: whether `delay` seconds have passed since the state
    /// was entered; arms the wakeup when not.
    pub fn delay(&self, delay: f64) -> bool {
        let now = pv_time_get_current_double();
        let ss = self.sscb();
        let time_expired = *ss.time_entered.lock() + delay;
        let expired = time_expired <= now;
        if !expired {
            let mut wakeup = ss.wakeup_time.lock();
            if time_expired < *wakeup {
                *wakeup = time_expired;
            }
        }
        expired
    }

    /// `seq_macValueGet`: null when the macro is not defined.
    pub fn mac_value_get(&self, name: impl CSrc) -> CharPtr {
        // Every macro name is UTF-8, so other bytes name none.
        let name = text_or_empty(name);
        let value = std::str::from_utf8(&name)
            .ok()
            .and_then(|name| self.prog.macros.value(name));
        value.map_or_else(CharPtr::default, message)
    }

    /// `seq_exit`: stop every state set of the program after this
    /// action.
    pub fn exit(&self) {
        self.prog.exit()
    }

    /// `seq_pvChannelCount`.
    pub fn pv_channel_count(&self) -> u32 {
        self.prog.chans.len() as u32
    }

    /// `seq_pvConnectCount`.
    pub fn pv_connect_count(&self) -> u32 {
        self.prog.dynamic.lock().connect_count()
    }

    /// `seq_pvAssignCount`.
    pub fn pv_assign_count(&self) -> u32 {
        self.prog.dynamic.lock().assign_count()
    }

    /// `seq_optGet`: the option named by the first character of `opt`.
    pub fn opt_get(&self, opt: impl CSrc) -> bool {
        let options = self.prog.table.options;
        match text_or_empty(opt).first() {
            Some(b'a') => options.test(ProgOptions::ASYNC),
            Some(b'c') => options.test(ProgOptions::CONN),
            Some(b'd') => options.test(ProgOptions::DEBUG),
            Some(b'e') => options.test(ProgOptions::NEWEF),
            Some(b'r') => self.prog.table.vars.reentrant(),
            Some(b's') => self.safe(),
            _ => false,
        }
    }

    /// `seq_pvArrayGetComplete`.
    pub fn pv_array_get_complete(
        &self,
        ch: ChId,
        length: u32,
        any: bool,
        complete: Option<&dyn CompleteFlags>,
    ) -> bool {
        self.array_complete(PvEventType::Get, ch, length, any, complete)
    }

    /// `seq_pvArrayPutComplete`.
    pub fn pv_array_put_complete(
        &self,
        ch: ChId,
        length: u32,
        any: bool,
        complete: Option<&dyn CompleteFlags>,
    ) -> bool {
        self.array_complete(PvEventType::Put, ch, length, any, complete)
    }

    /// `seq_pvArrayGetCancel`.
    pub fn pv_array_get_cancel(&self, ch: ChId, length: u32) {
        for n in 0..length {
            self.pv_get_cancel(ch.offset(n.into()));
        }
    }

    /// `seq_pvArrayPutCancel`.
    pub fn pv_array_put_cancel(&self, ch: ChId, length: u32) {
        for n in 0..length {
            self.pv_put_cancel(ch.offset(n.into()));
        }
    }

    /// `seq_pvArrayMonitor`.
    pub fn pv_array_monitor(&self, ch: ChId, length: u32) -> PvStat {
        self.array_monitor(ch, length, true, "pvArrayMonitor")
    }

    /// `seq_pvArrayStopMonitor`.
    pub fn pv_array_stop_monitor(&self, ch: ChId, length: u32) -> PvStat {
        self.array_monitor(ch, length, false, "pvArrayStopMonitor")
    }

    /// `seq_pvArraySync`.
    pub fn pv_array_sync(&self, ch: ChId, length: u32, ef: EfId) {
        assert!(
            ef.0 <= self.prog.table.num_ev_flags,
            "event flag {} is not one of 0..={}",
            ef.0,
            self.prog.table.num_ev_flags
        );
        let mut d = self.prog.dynamic.lock();
        for n in 0..length {
            d.sync(ch.offset(n.into()), ef);
        }
    }

    /// `seq_pvArrayConnected`.
    pub fn pv_array_connected(&self, ch: ChId, length: u32) -> bool {
        (0..length).all(|n| self.pv_connected(ch.offset(n.into())))
    }
}

#[cfg(test)]
mod tests;
