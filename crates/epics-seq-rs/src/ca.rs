//! The program's side of the pv layer (`seq_ca.c`): connecting channels
//! and handling their events.
//!
//! `got_monitor_count` is the number of channels whose `got_monitor` is
//! set: every change of the flag goes through
//! [`ProgDyn::set_got_monitor`]. C
//! decrements the count on each monitor-off whether or not the channel had
//! its first event, so a channel that disconnects before it leaves the
//! count wrapped below zero and a `+c` program waiting in `seq_connect` for
//! good; and a monitor-on clears the flag without the decrement, counting
//! the next event twice.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use epics_base_rs::runtime::log::{ErrlogSevEnum, errlog_sev_vprintf};
use epics_base_rs::server::snapshot::Snapshot;

use crate::pv::{NO_CONTEXT, PvEvent, PvEventType, PvVar, pv_time_get_current_double};
use crate::pvt::{DbChan, ProgDyn, Program, PvFailure, PvMeta, PvReq, QueueElem, ReqState};
use crate::task::BufSrc;
use crate::types::{ChId, CharPtr, NOEVFLAG, PvSevr, PvStat};
use crate::var::ProgramVars;

impl<V: ProgramVars> Program<V> {
    /// `seq_connect`: create every named channel's pv, then with `wait`
    /// block until all are connected and their first monitors are in.
    pub fn seq_connect(self: &Arc<Self>, wait: bool) -> PvStat {
        for (n, chan) in self.chans.iter().enumerate() {
            let ch = ChId(n as u32);
            // Held across the create, so a network pv's connection handler,
            // which runs only after it returns, finds the pv stored.
            let mut d = self.dynamic.lock();
            let named = d.dbch(ch).map(|dbch| (dbch.db_name.clone(), dbch.binding));
            let Some((name, binding)) = named else {
                continue;
            };
            if let Err((_, message)) = self.pv_var_create(&mut d, ch, &name, binding) {
                errlog_sev_vprintf(
                    ErrlogSevEnum::Fatal,
                    format_args!(
                        "seq_connect(var '{}', pv '{name}'): pvVarCreate() failure: {message}\n",
                        chan.def.var_name
                    ),
                );
                d.drop_uncreated_dbch(ch);
            }
        }
        self.pv_sys.flush();
        // No state set runs yet: the first monitors queued at the creates
        // land before the first state does.
        self.pv_sys.deliver();
        if wait {
            self.wait_connected()
        } else {
            PvStat::Ok
        }
    }

    /// `seq_connect`'s wait, reporting the counts at each timeout.
    fn wait_connected(&self) -> PvStat {
        let start = pv_time_get_current_double();
        let mut first = true;
        let mut delay: i32 = 2;
        loop {
            if self.die.load(Ordering::Relaxed) {
                return PvStat::Error;
            }
            let (ac, mc, cc, gmc) = {
                let d = self.dynamic.lock();
                (
                    d.assign_count(),
                    d.monitor_count(),
                    d.connect_count(),
                    d.got_monitor_count(),
                )
            };
            if ac == cc && mc == gmc {
                break;
            }
            if !first {
                // C's `timeNow` is reset at the top of each pass, so it
                // printed "after 0 sec" every time.
                errlog_sev_vprintf(
                    ErrlogSevEnum::Minor,
                    format_args!(
                        "{}[{}](after {} sec): assigned={ac}, connected={cc}, \
                         monitored={mc}, got monitor={gmc}\n",
                        self.table.prog_name,
                        self.instance.load(Ordering::Relaxed),
                        (pv_time_get_current_double() - start) as i32,
                    ),
                );
            }
            first = false;
            self.ready.wait_timeout(f64::from(delay));
            delay = if delay < 3600 {
                (f64::from(delay) * 1.71) as i32
            } else {
                3600
            };
        }
        errlog_sev_vprintf(
            ErrlogSevEnum::Info,
            format_args!(
                "{}[{}]: all channels connected & received 1st monitor\n",
                self.table.prog_name,
                self.instance.load(Ordering::Relaxed)
            ),
        );
        PvStat::Ok
    }

    /// `seq_disconnect`: destroy every channel's pv, with no lock held
    /// across [`PvVar::destroy`].
    pub fn seq_disconnect(&self) {
        for (n, chan) in self.chans.iter().enumerate() {
            let Some((pvid, db_name)) = self
                .dynamic
                .lock()
                .dbch(ChId(n as u32))
                .and_then(|dbch| Some((dbch.pvid.clone()?, dbch.db_name.clone())))
            else {
                continue;
            };
            if pvid.destroy() != PvStat::Ok {
                errlog_sev_vprintf(
                    ErrlogSevEnum::Fatal,
                    format_args!(
                        "seq_disconnect(var '{}', pv '{db_name}'): pvVarDestroy() failure: {}\n",
                        chan.def.var_name,
                        pvid.message().as_deref().unwrap_or("(null)")
                    ),
                );
            }
        }
        self.pv_sys.flush();
    }

    /// `seq_camonitor`: turn channel `ch`'s monitor to
    /// [`Self::monitor_wanted`]. A monitor-off waits for the pv's callback,
    /// which takes `dynamic`, so the caller holds no lock and the call is
    /// made without one. One thread at a time makes the calls: another, or a
    /// connection change, leaves its wish to that one, which looks again
    /// after each call. An error carries the pv that refused.
    pub fn seq_camonitor(self: &Arc<Self>, ch: ChId) -> Result<(), (PvStat, Arc<PvVar>)> {
        loop {
            let Some(turn) = self.monitor_turn(&mut self.dynamic.lock(), ch) else {
                return Ok(());
            };
            let status = self.camonitor_call(ch, &turn);
            let d = &mut *self.dynamic.lock();
            if !d.end_monitor_turn(ch, turn.binding) {
                // The pv that took its place was turned as it connected.
                return Ok(());
            }
            if status != PvStat::Ok {
                self.camonitor_failure(ch, &turn);
                return Err((status, turn.pvid));
            }
            if self.monitor_wanted(d, ch) == turn.on {
                return Ok(());
            }
        }
    }

    /// Whether channel `ch`'s monitor has to be on.
    fn monitor_wanted(&self, d: &ProgDyn, ch: ChId) -> bool {
        d.dbch(ch).is_some_and(DbChan::connected)
            && self.chans[ch.index()].monitored.load(Ordering::Relaxed)
    }

    /// The call that turns channel `ch`'s monitor as wanted, `None` when it
    /// is so or a call is being made. Its [`ProgDyn::end_monitor_turn`] is
    /// the caller's.
    fn monitor_turn(&self, d: &mut ProgDyn, ch: ChId) -> Option<MonitorTurn> {
        let on = self.monitor_wanted(d, ch);
        let dbch = d.dbch(ch).filter(|dbch| !dbch.turning())?;
        let (pvid, binding) = (dbch.pvid.clone()?, dbch.binding);
        (pvid.monitor_is_on() != on).then(|| {
            d.begin_monitor_turn(ch);
            MonitorTurn { pvid, binding, on }
        })
    }

    /// `pvVarMonitorOn` / `pvVarMonitorOff` for `seq_camonitor`.
    fn camonitor_call(self: &Arc<Self>, ch: ChId, turn: &MonitorTurn) -> PvStat {
        if !turn.on {
            return turn.pvid.monitor_off();
        }
        let def = self.chans[ch.index()].def;
        let (prog, binding) = (Arc::downgrade(self), turn.binding);
        let get_type = def.var_type.get_type();
        let pv = turn.pvid.name().to_string();
        let failing = AtomicBool::new(false);
        turn.pvid.monitor_on(get_type, def.count, move |ev| {
            let Some(prog) = prog.upgrade() else { return };
            let fails = ev.value.is_none();
            // C says nothing, and the program sees no value change.
            if !failing.swap(fails, Ordering::Relaxed) && fails {
                errlog_sev_vprintf(
                    ErrlogSevEnum::Minor,
                    format_args!(
                        "monitor event for variable '{}' (pv '{pv}'): {}\n",
                        def.var_name,
                        ev.message.unwrap_or("(null)")
                    ),
                );
            }
            prog.seq_mon_handler(ch, binding, ev)
        })
    }

    fn camonitor_failure(&self, ch: ChId, turn: &MonitorTurn) {
        errlog_sev_vprintf(
            ErrlogSevEnum::Fatal,
            format_args!(
                "seq_camonitor: pvVarMonitor{}(var '{}', pv '{}') failure: {}\n",
                if turn.on { "On" } else { "Off" },
                self.chans[ch.index()].def.var_name,
                turn.pvid.name(),
                turn.pvid.message().as_deref().unwrap_or("(null)")
            ),
        );
    }

    /// `pvVarCreate` of `name` for channel `ch`, assigned as `binding`, with
    /// `seq_conn_handler` as its connection callback: what `seq_connect` and
    /// `pvAssign` call, holding `dynamic` as `d`. An in-process pv is
    /// connected here, under that hold, as `dbChannelIO::initiateConnect`
    /// runs `seq_conn_handler` inside `ca_create_channel` under the
    /// recursive `sp->lock`. A failure carries what C's `pvVarGetMess`
    /// would then return.
    pub fn pv_var_create(
        self: &Arc<Self>,
        d: &mut ProgDyn,
        ch: ChId,
        name: &str,
        binding: u64,
    ) -> Result<(), (PvStat, &'static str)> {
        let prog = Arc::downgrade(self);
        let pvid = PvVar::create(&self.pv_sys, name, move |connect| {
            if let Some(prog) = prog.upgrade() {
                prog.seq_conn_handler(ch, binding, connect)
            }
        })
        .map_err(|status| (status, NO_CONTEXT))?;
        let in_process = pvid.in_process().then(|| pvid.count());
        d.set_pvid(ch, Arc::new(pvid));
        if in_process.is_some() {
            self.conn_change(d, ch, in_process);
            self.ss_wakeup(0);
        }
        Ok(())
    }

    /// `seq_conn_handler` of the pv assigned as `binding`, with the element
    /// count of the connect it reports, `None` for a disconnect.
    pub(crate) fn seq_conn_handler(self: &Arc<Self>, ch: ChId, binding: u64, connect: Option<u32>) {
        let d = &mut *self.dynamic.lock();
        if !d.is_bound(ch, binding) {
            return;
        }
        self.conn_change(d, ch, connect);
        // Every state set: the connect and monitor counts act as monitored
        // anonymous channels in when-conditions.
        self.ss_wakeup(0);
    }

    /// The `sp->lock` half of `seq_conn_handler`.
    fn conn_change(self: &Arc<Self>, d: &mut ProgDyn, ch: ChId, connect: Option<u32>) {
        let connected = connect.is_some();
        let chan = &self.chans[ch.index()];
        let changed = d.set_connected(ch, connected);
        let Some(dbch) = d.dbch(ch) else {
            return;
        };
        if changed == Some(false) {
            let args = if connected {
                format_args!(
                    "seq_conn_handler: var '{}', pv '{}': connect event but already connected\n",
                    chan.def.var_name, dbch.db_name
                )
            } else {
                format_args!(
                    "seq_conn_handler(var '{}', pv '{}'): disconnect event but already disconnected\n",
                    chan.def.var_name, dbch.db_name
                )
            };
            errlog_sev_vprintf(ErrlogSevEnum::Minor, args);
            return;
        }
        if let Some(db_count) = connect {
            self.signal_if_ready(d);
            chan.db_count
                .store(chan.def.count.min(db_count), Ordering::Relaxed);
        }
        // Holding `dynamic`, which the pv layer allows here: it runs no
        // callback inside the call, and a monitor-off waits only for this
        // pv's callback, which is the one calling.
        if let Some(turn) = self.monitor_turn(d, ch) {
            if self.camonitor_call(ch, &turn) != PvStat::Ok {
                self.camonitor_failure(ch, &turn);
            }
            d.end_monitor_turn(ch, turn.binding);
        }
        if !connected {
            d.set_got_monitor(ch, false);
            for ss in &self.ss {
                ss.sync_sem.signal();
            }
        }
    }

    /// Signal `ready` when every channel is connected and every monitored
    /// one has had its first event.
    fn signal_if_ready(&self, d: &ProgDyn) {
        if d.got_monitor_count() == d.monitor_count() && d.connect_count() == d.assign_count() {
            self.ready.signal();
        }
    }

    /// `seq_get_handler` and `seq_put_handler`: `req` completed; ignored
    /// unless it is still pending, seen under the hold that takes the
    /// answer in.
    pub fn seq_req_handler(&self, req: &Arc<PvReq>, ev: PvEvent<'_>) {
        let d = &mut *self.dynamic.lock();
        if d.is_pending(req) {
            self.proc_db_events(d, req.ch, Some(req), &ev);
        }
    }

    /// `seq_mon_handler` of the pv assigned as `binding`, under one hold of
    /// `dynamic` where C takes it twice.
    pub(crate) fn seq_mon_handler(&self, ch: ChId, binding: u64, ev: PvEvent<'_>) {
        let d = &mut *self.dynamic.lock();
        if !d.is_bound(ch, binding) {
            return;
        }
        self.proc_db_events(d, ch, None, &ev);
        if d.set_got_monitor(ch, true) == Some(true) {
            self.signal_if_ready(d);
        }
    }

    /// `proc_db_events`, under `dynamic` (`d`): store the value, then wake
    /// whoever waits for it. `req` is the get or put that completed, `None`
    /// for a monitor.
    fn proc_db_events(
        &self,
        d: &mut ProgDyn,
        ch: ChId,
        req: Option<&Arc<PvReq>>,
        ev: &PvEvent<'_>,
    ) {
        let n = ch.index();
        let Some(dbch) = d.dbch(ch) else {
            return;
        };
        let def = self.chans[n].def;
        let is_monitor = ev.evt == PvEventType::Monitor;
        if let Some(value) = ev.value {
            let mut meta = value_meta(value, CharPtr::default());
            let queued = def.queue_size > 0 && is_monitor;
            if queued {
                let elem = QueueElem {
                    value: value.value.clone(),
                    meta: meta.clone(),
                };
                if self.queues[def.queue_index as usize].put(elem) {
                    errlog_sev_vprintf(
                        ErrlogSevEnum::Minor,
                        format_args!(
                            "monitor event for variable '{}' (pv '{}'): \
                             last queue element overwritten (queue is full)\n",
                            def.var_name, dbch.db_name
                        ),
                    );
                }
            }
            if !queued || dbch.orders_reports() {
                if meta.severity != PvSevr::None {
                    let message = dbch.pvid.as_ref().and_then(|pvid| pvid.message());
                    let message = message.as_deref().unwrap_or("unknown");
                    meta.message = CharPtr::from_bytes(message.as_bytes());
                }
                let mut newest = &value.value;
                if let Some((newer, its)) = d.newer_report(ch, ev.evt, value, &meta) {
                    newest = newer;
                    meta = its.clone();
                }
                if !queued {
                    self.ss_write_buffer(ch, BufSrc::Pv(newest), Some(meta), is_monitor);
                }
            }
        }
        if let Some(req) = req {
            self.request_done(d, req, failure(ev));
        }
        let changes_value = match ev.evt {
            PvEventType::Monitor => true,
            // Under `+s` a get's effect is local to its state set.
            PvEventType::Get => !self.table.vars.safe(),
            PvEventType::Put => false,
        };
        let ef = Some(d.synced_to[n]).filter(|&ef| ef != NOEVFLAG);
        let newly_set = ef.is_some_and(|ef| !self.set_flag(d, ef));
        let awaited = req.filter(|req| req.awaited.load(Ordering::Relaxed));
        for (nss, ss) in self.ss.iter().enumerate() {
            let sees_flag = ef.is_some_and(|ef| ss.waits_for(ef.0));
            if awaited.is_some_and(|req| req.ss == nss) {
                let named = if ev.evt == PvEventType::Get {
                    sees_flag || ss.waits_for(def.event_num)
                } else {
                    newly_set && sees_flag
                };
                if named {
                    ss.sync_sem.signal_answer(false);
                }
            } else if sees_flag || changes_value && ss.waits_for(def.event_num) {
                match ev.evt {
                    PvEventType::Monitor => ss.sync_sem.signal_monitor(ch),
                    PvEventType::Get | PvEventType::Put => ss.sync_sem.signal(),
                }
            }
        }
    }

    /// The pending `req` completed: its state set's slot keeps how.
    fn request_done(&self, d: &mut ProgDyn, req: &Arc<PvReq>, failure: Option<PvFailure>) {
        d.end_req(req);
        *self.ss[req.ss].req_slot(req.evt, req.ch).lock() =
            failure.map_or(ReqState::Answered, ReqState::Failed);
        self.request_ended(req);
    }

    /// `req` was taken out, under the caller's hold of `dynamic`: wake the
    /// `SYNC` call that waits for it, else its state set.
    pub fn request_ended(&self, req: &PvReq) {
        if req.awaited.load(Ordering::Relaxed) {
            req.ended.signal();
        } else {
            self.ss[req.ss].sync_sem.signal();
        }
    }
}

/// What the completion `ev` says of its request, which C does not look at.
/// It may tell of the lost circuit before the connection handler does.
fn failure(ev: &PvEvent<'_>) -> Option<PvFailure> {
    match ev.status {
        PvStat::Ok => None,
        PvStat::Disconn => Some(PvFailure::disconnected()),
        status => Some(PvFailure {
            status,
            severity: ev.severity,
            message: ev
                .message
                .map_or_else(CharPtr::default, |m| CharPtr::from_bytes(m.as_bytes())),
            past: false,
        }),
    }
}

/// A `pvVarMonitorOn` or `pvVarMonitorOff` to make of a channel's pv.
struct MonitorTurn {
    pvid: Arc<PvVar>,
    binding: u64,
    on: bool,
}

/// `pv_stamp`, `pv_status` and `pv_severity` of `value`.
fn value_meta(value: &Snapshot, message: CharPtr) -> PvMeta {
    PvMeta {
        timestamp: value.timestamp,
        status: alarm_status(value.alarm.status),
        severity: alarm_severity(value.alarm.severity),
        message,
        ..PvMeta::zeroed()
    }
}

/// `pvStat` numbers the alarm conditions as `epicsAlarmCondition` does. A
/// value past them, which C passes through as a number, has no `PvStat`
/// and reads as an error.
fn alarm_status(status: u16) -> PvStat {
    const BY_CONDITION: [PvStat; 22] = [
        PvStat::Ok,
        PvStat::Read,
        PvStat::Write,
        PvStat::Hihi,
        PvStat::High,
        PvStat::Lolo,
        PvStat::Low,
        PvStat::State,
        PvStat::Cos,
        PvStat::Comm,
        PvStat::Timeout,
        PvStat::HwLimit,
        PvStat::Calc,
        PvStat::Scan,
        PvStat::Link,
        PvStat::Soft,
        PvStat::BadSub,
        PvStat::Udf,
        PvStat::Disable,
        PvStat::Simm,
        PvStat::ReadAccess,
        PvStat::WriteAccess,
    ];
    BY_CONDITION
        .get(usize::from(status))
        .copied()
        .unwrap_or(PvStat::Error)
}

/// As [`alarm_status`], for `epicsAlarmSeverity`.
fn alarm_severity(severity: u16) -> PvSevr {
    match severity {
        0 => PvSevr::None,
        1 => PvSevr::Minor,
        2 => PvSevr::Major,
        3 => PvSevr::Invalid,
        _ => PvSevr::Error,
    }
}

#[cfg(test)]
mod tests {
    use std::sync::OnceLock;
    use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU32};
    use std::time::Duration;

    use epics_base_rs::runtime::sync::HandOverMutex;
    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::types::{EpicsValue, WallTime};
    use parking_lot::Mutex;

    use super::*;
    use crate::program::{
        ProgOptions, SEQ_MAGIC, SeqChan, SeqProgram, SeqSs, SeqState, StateOptions, VarModel,
    };
    use crate::pv::PvSystem;
    use crate::pvt::{Chan, SeqEvent, SeqMacros, Sscb, SyncSem, VarBlock};
    use crate::queue::SeqQueue;
    use crate::state_set::StateSet;
    use crate::types::{EfId, PrimType, PvType, bit_test};
    use crate::var::{SeqVar, Zeroed};

    #[derive(Clone)]
    struct Vars {
        x: SeqVar<f64>,
    }

    impl ProgramVars for Vars {
        fn zeroed() -> Self {
            Vars {
                x: Zeroed::zeroed(),
            }
        }
    }

    fn event(_: &StateSet<Vars>, _: &mut usize, _: &mut usize) -> bool {
        false
    }

    fn action(_: &StateSet<Vars>, _: usize, _: &mut usize) {}

    fn init(_: &Vars) {}

    static STATES: [SeqState<Vars>; 1] = [SeqState {
        state_name: "s",
        action_func: action,
        event_func: event,
        entry_func: None,
        exit_func: None,
        event_mask: &[0],
        options: StateOptions::new(0),
    }];

    static SS: [SeqSs<Vars>; 2] = [
        SeqSs {
            ss_name: "a",
            states: &STATES,
        },
        SeqSs {
            ss_name: "b",
            states: &STATES,
        },
    ];

    /// Channel `x` on "X" with event 1, synced to `ef_id` and in a queue of
    /// `queue_size` (none for 0), in a program of one event flag.
    fn table(vars: VarModel<Vars>, ef_id: EfId, queue_size: u32) -> &'static SeqProgram<Vars> {
        Box::leak(Box::new(SeqProgram {
            magic: SEQ_MAGIC,
            prog_name: "t",
            chan: Box::leak(Box::new([SeqChan {
                ch_name: Some("X"),
                var: |v: &Vars| &v.x,
                var_name: "x",
                var_type: PrimType::Double,
                count: 1,
                event_num: 1,
                ef_id,
                monitored: true,
                queue_size,
                queue_index: 0,
            }])),
            ss: &SS,
            vars,
            params: "",
            num_ev_flags: 1,
            options: ProgOptions::new(ProgOptions::CONN),
            init_func: init,
            entry_func: None,
            exit_func: None,
            num_queues: queue_size.min(1),
        }))
    }

    fn meta() -> PvMeta {
        PvMeta {
            timestamp: WallTime::from_unix(0, 0),
            status: PvStat::Ok,
            severity: PvSevr::None,
            message: CharPtr::default(),
            ..PvMeta::zeroed()
        }
    }

    /// [`prog_of`] a plain table.
    fn prog(monitored: bool) -> Arc<Program<Vars>> {
        prog_of(table(VarModel::Reentrant, NOEVFLAG, 0), monitored)
    }

    /// `table`'s one channel, assigned to a pv that never connects;
    /// `monitored` as given, with `monitor_count` to match.
    fn prog_of(table: &'static SeqProgram<Vars>, monitored: bool) -> Arc<Program<Vars>> {
        let def = &table.chan[0];
        let mut synced = vec![Vec::new(); 2];
        if def.ef_id != NOEVFLAG {
            synced[def.ef_id.0 as usize].push(X);
        }
        let mut d = ProgDyn::new(1, Box::new([0]), synced.into(), Box::new([def.ef_id]));
        d.init_dbch(X, "X".into(), monitored);
        d.set_pvid(X, Arc::new(PvVar::unconnected("X")));
        let ss = SS.iter().map(|def| Sscb {
            def,
            var: table.vars.safe().then(Vars::zeroed),
            thread_id: OnceLock::new(),
            current_state: AtomicI32::new(0),
            idle_state: AtomicI32::new(-1),
            next_state: AtomicI32::new(0),
            prev_state: AtomicI32::new(-1),
            mask: Mutex::new(&[0]),
            time_entered: Mutex::new(0.0),
            wakeup_time: Mutex::new(0.0),
            sync_sem: SyncSem::default(),
            dead: SeqEvent::default(),
            get_req: Box::new([Mutex::default()]),
            put_req: Box::new([Mutex::default()]),
            told: Box::new([Mutex::default()]),
            meta: Box::new([Mutex::new(meta())]),
            dirty: Box::new([AtomicBool::new(false)]),
        });
        Arc::new(Program {
            table,
            vars: VarBlock::Owned(Box::new(Vars::zeroed())),
            instance: AtomicU32::new(0),
            thread_priority: 0,
            stack_size: 0,
            gate: Arc::default(),
            pv_sys: PvSystem::create(&PvDatabase::new()),
            db: PvDatabase::new(),
            chans: Box::new([Chan {
                def,
                monitored: AtomicBool::new(monitored),
                db_count: AtomicU32::new(1),
                var_lock: Mutex::new(meta()),
            }]),
            queues: (0..table.num_queues)
                .map(|_| SeqQueue::new(def.queue_size as usize).unwrap())
                .collect(),
            ss: ss.collect(),
            macros: SeqMacros::default(),
            dynamic: HandOverMutex::new(Mutex::new(d)),
            die: AtomicBool::new(false),
            ready: SeqEvent::default(),
            dead: SeqEvent::default(),
        })
    }

    const X: ChId = ChId(0);

    /// A connect of `count` elements; `None`, a disconnect.
    fn conn(p: &Arc<Program<Vars>>, count: Option<u32>) {
        p.conn_change(&mut p.dynamic.lock(), X, count);
    }

    fn counts(p: &Program<Vars>) -> (u32, u32) {
        let d = p.dynamic.lock();
        (d.connect_count(), d.got_monitor_count())
    }

    fn pvid(p: &Program<Vars>) -> Arc<PvVar> {
        p.dynamic
            .lock()
            .dbch(X)
            .and_then(|dbch| dbch.pvid.clone())
            .unwrap()
    }

    fn binding(p: &Program<Vars>) -> u64 {
        p.dynamic.lock().dbch(X).unwrap().binding
    }

    fn first_event(p: &Program<Vars>) {
        let d = &mut *p.dynamic.lock();
        d.set_got_monitor(X, true);
        p.signal_if_ready(d);
    }

    fn value(v: f64, severity: u16) -> Snapshot {
        Snapshot::new(
            EpicsValue::Double(v),
            severity,
            severity,
            WallTime::from_unix(1, 0),
        )
    }

    fn pv_event(evt: PvEventType, value: Option<&Snapshot>) -> PvEvent<'_> {
        PvEvent {
            evt,
            ty: PvType::TimeDouble,
            count: 1,
            value,
            status: PvStat::Ok,
            severity: PvSevr::None,
            message: None,
        }
    }

    /// `evt` on `x`: a get or put as state set 0's pending request.
    fn deliver(p: &Program<Vars>, evt: PvEventType, value: Option<&Snapshot>) {
        let ev = pv_event(evt, value);
        if evt == PvEventType::Monitor {
            p.seq_mon_handler(X, binding(p), ev);
        } else {
            let req = p.dynamic.lock().begin_req(X, 0, evt);
            p.seq_req_handler(&req, ev);
        }
    }

    /// `wait_connected` on another thread: still waiting after 200 ms, and
    /// back with `Ok` once `release` has run.
    fn waits_until(p: &Program<Vars>, release: impl FnOnce()) {
        std::thread::scope(|s| {
            let (tx, rx) = std::sync::mpsc::channel();
            s.spawn(move || tx.send(p.wait_connected()).unwrap());
            assert!(
                rx.recv_timeout(Duration::from_millis(200)).is_err(),
                "returned early"
            );
            release();
            assert_eq!(rx.recv_timeout(Duration::from_secs(5)), Ok(PvStat::Ok));
        });
    }

    #[test]
    fn a_connect_counts_once_and_takes_the_smaller_count() {
        let p = prog(false);
        // A pv of no elements.
        conn(&p, Some(0));
        assert_eq!(counts(&p), (1, 0));
        assert!(p.ready.wait_timeout(0.0), "all channels are in");
        assert_eq!(p.chans[0].db_count.load(Ordering::Relaxed), 0);
        conn(&p, Some(0));
        assert_eq!(counts(&p), (1, 0), "a second connect changes nothing");
        assert!(!p.ready.wait_timeout(0.0));

        // A pv of more elements than the variable's one.
        conn(&p, None);
        conn(&p, Some(10));
        assert_eq!(p.chans[0].db_count.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn a_connection_change_of_an_anonymous_channel_wakes_nobody() {
        let p = prog(false);
        let binding = binding(&p);
        drop(p.dynamic.lock().unassign_dbch(X));
        p.seq_conn_handler(X, binding, Some(1));
        p.seq_conn_handler(X, binding, None);
        for ss in &p.ss {
            assert!(!ss.sync_sem.wait_timeout(0.0));
        }
    }

    #[test]
    fn a_disconnect_leaves_the_pending_requests_to_their_circuit() {
        let p = prog(false);
        conn(&p, Some(1));
        p.ready.wait_timeout(0.0);
        let reqs = [(0, PvEventType::Get), (1, PvEventType::Put)]
            .map(|(ss, evt)| p.dynamic.lock().begin_req(X, ss, evt));
        conn(&p, None);
        assert_eq!(counts(&p), (0, 0));
        for (ss, req) in p.ss.iter().zip(&reqs) {
            assert!(p.dynamic.lock().is_pending(req));
            assert!(ss.sync_sem.wait_timeout(0.0));
        }
        conn(&p, None);
        assert_eq!(counts(&p), (0, 0), "a second disconnect changes nothing");
    }

    #[test]
    fn a_monitored_channel_is_ready_after_its_first_event() {
        let p = prog(true);
        conn(&p, Some(1));
        assert!(pvid(&p).monitor_is_on());
        assert!(!p.ready.wait_timeout(0.0), "no monitor yet");
        first_event(&p);
        assert_eq!(counts(&p), (1, 1));
        assert!(p.ready.wait_timeout(0.0));
        conn(&p, None);
        assert!(!pvid(&p).monitor_is_on());
        assert_eq!(counts(&p), (0, 0));
    }

    #[test]
    fn a_disconnect_before_the_first_event_leaves_the_count_at_zero() {
        let p = prog(true);
        conn(&p, Some(1));
        conn(&p, None);
        assert_eq!(counts(&p), (0, 0), "C wraps it below zero here");
        conn(&p, Some(1));
        first_event(&p);
        assert_eq!(counts(&p), (1, 1));
        assert!(p.ready.wait_timeout(0.0));
    }

    fn turn(p: &Arc<Program<Vars>>, on: bool) {
        p.chans[0].monitored.store(on, Ordering::Relaxed);
        assert!(p.seq_camonitor(X).is_ok());
    }

    #[test]
    fn a_monitor_call_turns_the_pv_s_monitor_and_counts_its_first_event_again() {
        let p = prog(true);
        conn(&p, Some(1));
        first_event(&p);
        turn(&p, true);
        assert!(pvid(&p).monitor_is_on());
        assert_eq!(counts(&p), (1, 1), "it is on");
        turn(&p, false);
        assert!(!pvid(&p).monitor_is_on());
        assert_eq!(counts(&p), (1, 0));
        turn(&p, true);
        assert_eq!(counts(&p), (1, 0));
        first_event(&p);
        assert_eq!(counts(&p), (1, 1), "C counts it twice");
    }

    #[test]
    fn a_disconnected_channel_s_monitor_goes_on_at_the_connect() {
        let p = prog(false);
        turn(&p, true);
        assert!(!pvid(&p).monitor_is_on());
        conn(&p, Some(1));
        assert!(pvid(&p).monitor_is_on());
        conn(&p, None);
        assert!(!pvid(&p).monitor_is_on());
        turn(&p, false);
        conn(&p, Some(1));
        assert!(!pvid(&p).monitor_is_on());
    }

    /// Two calls at a time could reach the pv in the wrong order.
    #[test]
    fn one_thread_at_a_time_turns_a_monitor() {
        let p = prog(true);
        p.dynamic.lock().set_connected(X, true);
        let on = p.monitor_turn(&mut p.dynamic.lock(), X).unwrap();
        assert!(on.on);
        turn(&p, false);
        conn(&p, None);
        assert_eq!(p.camonitor_call(X, &on), PvStat::Ok);
        assert!(p.monitor_turn(&mut p.dynamic.lock(), X).is_none());
        assert!(p.dynamic.lock().end_monitor_turn(X, on.binding));
        let off = p.monitor_turn(&mut p.dynamic.lock(), X).unwrap();
        assert!(!off.on);
    }

    #[test]
    fn a_replaced_pv_s_events_are_dropped() {
        let p = prog(false);
        let old = binding(&p);
        drop(p.dynamic.lock().unassign_dbch(X));
        let new = p.dynamic.lock().assign_dbch(X, "X".into());
        let v = value(2.5, 0);
        for (binding, taken) in [(old, false), (new, true)] {
            p.seq_conn_handler(X, binding, Some(1));
            assert_eq!(p.dynamic.lock().connect_count(), taken as u32);
            assert_eq!(p.ss[1].sync_sem.wait_timeout(0.0), taken);
            p.seq_mon_handler(X, binding, pv_event(PvEventType::Monitor, Some(&v)));
            assert_eq!(p.dynamic.lock().got_monitor_count(), taken as u32);
            assert_eq!(p.var().x.get(), if taken { 2.5 } else { 0.0 });
        }
        assert!(p.dynamic.lock().end_monitor_turn(X, new));
        assert!(!p.dynamic.lock().end_monitor_turn(X, old));
    }

    #[test]
    fn a_completion_leaves_its_outcome_in_its_own_slot() {
        for evt in [PvEventType::Get, PvEventType::Put] {
            for status in [PvStat::Ok, PvStat::Disconn, PvStat::WriteAccess] {
                let p = prog(false);
                let req = p.dynamic.lock().begin_req(X, 1, evt);
                let ev = PvEvent {
                    status,
                    ..pv_event(evt, None)
                };
                p.seq_req_handler(&req, ev);
                assert!(!p.dynamic.lock().is_pending(&req));
                let told = match &*p.ss[1].req_slot(evt, X).lock() {
                    ReqState::Answered => PvStat::Ok,
                    ReqState::Failed(failure) => failure.status,
                    ReqState::Idle | ReqState::Replaced(_) => panic!("no outcome"),
                };
                assert_eq!(told, status, "{evt:?}");
                let others = [
                    &p.ss[1].get_req[0],
                    &p.ss[1].put_req[0],
                    &p.ss[0].get_req[0],
                    &p.ss[0].put_req[0],
                ];
                let idle = |s: &&&Mutex<ReqState>| matches!(*s.lock(), ReqState::Idle);
                assert_eq!(others.iter().filter(idle).count(), 3);
            }
        }
    }

    #[test]
    fn a_completion_of_a_request_no_longer_pending_is_dropped() {
        let v = value(2.5, 0);
        for (evt, value) in [(PvEventType::Get, Some(&v)), (PvEventType::Put, None)] {
            let p = prog(false);
            let old = p.dynamic.lock().begin_req(X, 0, evt);
            assert!(p.dynamic.lock().end_req(&old));
            let new = p.dynamic.lock().begin_req(X, 0, evt);
            p.seq_req_handler(&old, pv_event(evt, value));
            assert_eq!(p.var().x.get(), 0.0);
            assert!(!p.ss[0].sync_sem.wait_timeout(0.0));
            assert!(p.dynamic.lock().is_pending(&new));
        }
    }

    #[test]
    fn the_first_monitor_event_makes_the_program_ready() {
        let p = prog(true);
        conn(&p, Some(1));
        assert!(!p.ready.wait_timeout(0.0));
        deliver(&p, PvEventType::Monitor, Some(&value(2.5, 0)));
        assert_eq!(counts(&p), (1, 1));
        assert!(p.ready.wait_timeout(0.0));
    }

    /// Under `+s` a get is its own state set's: it wakes only the requester
    /// and marks nothing dirty, where a monitor wakes every state set waiting
    /// on the channel's event and marks it dirty for each.
    #[test]
    fn a_get_under_safe_wakes_only_its_requester() {
        for (vars, evt, woken, dirty) in [
            (VarModel::Reentrant, PvEventType::Get, [true, true], false),
            (VarModel::Safe, PvEventType::Get, [true, false], false),
            (VarModel::Safe, PvEventType::Monitor, [true, true], true),
        ] {
            let p = prog_of(table(vars, NOEVFLAG, 0), false);
            for ss in &p.ss {
                *ss.mask.lock() = &[1 << 1];
            }
            deliver(&p, evt, Some(&value(2.5, 0)));
            assert_eq!(p.var().x.get(), 2.5);
            for (ss, woken) in p.ss.iter().zip(woken) {
                assert_eq!(ss.sync_sem.wait_timeout(0.0), woken, "{evt:?}");
                assert_eq!(ss.dirty[0].load(Ordering::Relaxed), dirty, "{evt:?}");
            }
        }
    }

    #[test]
    fn every_event_on_a_synced_channel_sets_its_flag() {
        for (evt, v) in [
            (PvEventType::Get, Some(value(1.0, 0))),
            (PvEventType::Put, None),
            (PvEventType::Monitor, Some(value(1.0, 0))),
        ] {
            let p = prog_of(table(VarModel::Reentrant, EfId(1), 0), false);
            deliver(&p, evt, v.as_ref());
            assert!(bit_test(&p.dynamic.lock().ev_flags, 1), "{evt:?}");
        }
    }

    #[test]
    fn an_alarmed_value_carries_the_pvs_message() {
        let p = prog(false);
        let message = || p.chans[0].var_lock.lock().message.clone();
        deliver(&p, PvEventType::Monitor, Some(&value(1.0, 0)));
        assert!(message().is_null());
        deliver(&p, PvEventType::Monitor, Some(&value(1.0, 2)));
        assert_eq!(crate::c::CSrc::to_c_vec(&message()), b"unknown");
        // A refused get leaves its message in the pv.
        pvid(&p).get_callback(PvType::TimeDouble, 1, |_| {});
        let refused = pvid(&p).message().unwrap();
        deliver(&p, PvEventType::Monitor, Some(&value(1.0, 2)));
        assert_eq!(crate::c::CSrc::to_c_vec(&message()), refused.as_bytes());
    }

    #[test]
    fn a_queued_channels_monitor_goes_to_its_queue_not_the_buffer() {
        let p = prog_of(table(VarModel::Reentrant, NOEVFLAG, 1), false);
        deliver(&p, PvEventType::Monitor, Some(&value(1.0, 0)));
        deliver(&p, PvEventType::Monitor, Some(&value(2.0, 0)));
        assert_eq!(p.queues[0].used(), 1);
        assert_eq!(
            p.queues[0].get().unwrap().value,
            EpicsValue::Double(2.0),
            "a full queue's newest is overwritten"
        );
        assert_eq!(p.var().x.get(), 0.0);
    }

    #[test]
    fn a_failed_create_takes_the_channel_and_its_counts() {
        let p = prog(true);
        assert_eq!(p.seq_connect(false), PvStat::Ok);
        let d = p.dynamic.lock();
        assert!(d.dbch(X).is_none());
        assert_eq!((d.assign_count(), d.monitor_count()), (0, 0));
    }

    #[test]
    fn the_connect_wait_lasts_until_each_channel_and_first_monitor_is_in() {
        let p = prog(false);
        waits_until(&p, || conn(&p, Some(1)));
        let p = prog(true);
        conn(&p, Some(1));
        waits_until(&p, || first_event(&p));
    }

    #[test]
    fn disconnect_destroys_the_pv() {
        let p = prog(false);
        let pvid = pvid(&p);
        p.seq_disconnect();
        assert_eq!(
            pvid.get_callback(PvType::TimeDouble, 1, |_| {}),
            PvStat::Error
        );
    }

    #[test]
    fn a_create_without_a_context_fails_with_the_reason() {
        let p = prog(false);
        let binding = binding(&p);
        let created = p.pv_var_create(&mut p.dynamic.lock(), X, "X", binding);
        let Err((status, message)) = created else {
            panic!("created without a reactor");
        };
        assert_eq!((status, message), (PvStat::Error, NO_CONTEXT));
    }

    #[test]
    fn the_alarm_status_and_severity_keep_their_numbers() {
        for n in 0..22u16 {
            assert_eq!(alarm_status(n) as i32, i32::from(n));
        }
        assert_eq!(alarm_status(22), PvStat::Error);
        for n in 0..4u16 {
            assert_eq!(alarm_severity(n) as i32, i32::from(n));
        }
        assert_eq!(alarm_severity(4), PvSevr::Error);
    }
}
