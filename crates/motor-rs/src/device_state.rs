use asyn_rs::interfaces::motor::MotorStatus;
use asyn_rs::trace::TraceMask;
use epics_base_rs::runtime::background::{CallbackBody, CallbackCell};
use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::task::{
    CallbackPriority, StackSizeClass, ThreadPriority, background_arm, spawn_dedicated_thread,
    start_cell_background,
};
use epics_base_rs::server::database::AsyncDbHandle;
use epics_base_rs::server::device_support::{IoIntrAction, IoIntrRun};
use epics_libcom_rs::cfmt::CFloat;
use epics_libcom_rs::runtime::background::facility::contain;
use std::collections::VecDeque;
use std::panic::AssertUnwindSafe;
use std::sync::atomic::{AtomicBool, Ordering::SeqCst};
use std::sync::{Arc, Mutex, OnceLock, Weak};
use std::time::Duration;

use crate::controller_port::WriteValue;
use crate::flags::MotorCommand;
use crate::trace::MotorTrace;

/// Stamped motor status with sequence number for change detection.
#[derive(Debug, Clone)]
pub struct StampedStatus {
    pub seq: u64,
    pub status: MotorStatus,
}

/// The stamps of one address's records list, which its cache and every
/// mailbox bound to it take: no stamp repeats there, whichever axis is at
/// the address.
#[derive(Debug, Clone, Default)]
struct Stamps(Arc<std::sync::atomic::AtomicU64>);

impl Stamps {
    /// The next stamp, past `seen` as well.
    fn after(&self, seen: u64) -> u64 {
        use std::sync::atomic::Ordering::SeqCst;
        let next = |last: u64| last.max(seen) + 1;
        next(self.0.update(SeqCst, SeqCst, next))
    }
}

/// Delay request with unique ID for stale timer prevention.
#[derive(Debug, Clone)]
pub struct DelayRequest {
    pub id: u64,
    pub duration: Duration,
}

/// Atomic bundle of actions from Record → DeviceSupport.
#[derive(Debug, Default)]
pub struct DeviceActions {
    pub commands: Vec<MotorCommand>,
    /// Poll now and post even an unchanged status, for
    /// [`ProcessEffects::request_poll`](crate::flags::ProcessEffects).
    pub force_poll: bool,
    pub schedule_delay: Option<DelayRequest>,
}

impl DeviceActions {
    pub(crate) fn is_empty(&self) -> bool {
        self.commands.is_empty() && !self.force_poll && self.schedule_delay.is_none()
    }

    /// Fold a newer batch into `self` when a previous batch has not yet been
    /// consumed by DeviceSupport.write(). Commands are appended (FIFO order
    /// preserved); a forced poll from either survives; schedule_delay takes
    /// the newer value if present. Prevents a dropped move command when two
    /// process() cycles run without an intervening write().
    pub fn merge_newer(&mut self, newer: DeviceActions) {
        self.commands.extend(newer.commands);
        self.force_poll |= newer.force_poll;
        if newer.schedule_delay.is_some() {
            self.schedule_delay = newer.schedule_delay;
        }
    }
}

/// Shared mailbox between MotorRecord, MotorDeviceSupport, and PollLoop.
///
/// Data flow:
///   PollLoop → [`Callbacks`] → latest_status, expired_delay_id → the
///   record's next pass, whatever processed it, reads
///   (motorRecord.cc:1276)
///   Record.process() → pending_actions → DeviceSupport.write() consumes
#[derive(Debug, Default)]
pub struct MotorDeviceState {
    /// C `pPvt->status` as the record's pass sees it; a new `seq` is
    /// `needUpdate` (devMotorAsyn.c:446).
    pub latest_status: Option<StampedStatus>,
    /// The `seq` [`Self::update_values`] last took: `needUpdate` is
    /// `latest_status` past it.
    consumed_seq: u64,
    /// The last stamp from before the record's latest position load, every
    /// one while that load is queued: what a post up to it counts in is not
    /// what the record counts in now.
    before_load: u64,
    /// `consumed_seq` when motordevCom's last `motor_callback` pass ended: a
    /// post read past it was read off the band, as C's put reads the
    /// callback's copy, and its own pass reads nothing new
    /// (motordevCom.cc:541-556).
    band_consumed: u64,
    /// A `motor_callback` pass under way for a post read off the band, set
    /// and ended in one hold of the record ([`run_motor_callback`]).
    nothing_new: bool,
    /// Where `latest_status` stamps come from: the list the record is bound
    /// to, or its own while bound to none.
    stamps: Stamps,
    pub expired_delay_id: Option<u64>,
    /// The CDIR a model-1 driver left in `mr->cdir` while polling this
    /// record's move ([`Model1Motor::poll_in_motion`]), for the record's next
    /// pass to take.
    ///
    /// [`Model1Motor::poll_in_motion`]: asyn_rs::interfaces::motor::Model1Motor::poll_in_motion
    pub(crate) driver_cdir: Option<bool>,
    /// What the port's queue refused of the record's last commands
    /// ([`Self::take_refused`]).
    refused: Vec<MotorCommand>,

    // Record → DeviceSupport
    pub pending_actions: Option<DeviceActions>,

    pub callbacks: Callbacks,
    /// The record's settle delay, made by its first request.
    settle: Option<SettleDelay>,
    /// The request the record waits out, as its last pass left it.
    settling: Option<u64>,
}

/// devMotorAsyn's per-record callback state (`motorAsynPvt`): the single
/// owner that turns a driver post, a finished move or the settle delay into
/// a record process.
///
/// Every driver callback `dbProcess`es under `dbScanLock`: motordevCom's
/// `motor_callback` on the medium callback band, as motordrvCom queues it
/// (motordrvCom.cc:347, :471), devMotorAsyn's `statusCallback` and
/// `asynCallback` on their controller's `CallbackThread` in the order the
/// driver made them (`Event`). C runs those two on the driver's thread,
/// which holds the port: a record's holder that asks the port meanwhile
/// (asynRecord.c:1249) deadlocks with it. The settle delay and a devMotorSim
/// callback leave their state for the next pass and ask for one on the
/// record's io_intr task (`scanOnce`).
#[derive(Debug, Default)]
pub struct Callbacks {
    /// `pPvt->status`: the last status posted.
    status: MotorStatus,
    /// `pPvt->moveRequestPending`.
    move_request_pending: u32,
    /// devMotorAsyn's `dbScanLockOK`, here its database's `finishDevSup` gate.
    accepting: bool,
    dset: MotorDset,
    /// The record's database, which [`deliver_next`] locks it in.
    db: Option<RecordDb>,
    /// The devMotorAsyn callbacks no pass has run yet.
    events: VecDeque<Event>,
    /// The callback that runs them, made by the first.
    delivery: Option<Delivery>,
    thread: CallbackThread,
    /// motordevCom's `ptrans->initSem` while init_record_com's round waits
    /// for its GET_INFO answer (motordevCom.cc:317-381).
    init_sem: Option<std::sync::mpsc::SyncSender<()>>,
}

/// A callback the driver made for a devMotorAsyn record.
#[derive(Debug)]
enum Event {
    /// `statusCallback` with the post.
    Status(StampedStatus),
    /// `asynCallback` of a finished move-class command.
    MoveDone(MotorCommand),
    /// Commands the port's queue refused, so many of them move-class.
    Refused(Vec<MotorCommand>, u32),
}

struct Delivery(Arc<CallbackCell<Deliver>>);

impl std::fmt::Debug for Delivery {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Delivery")
    }
}

struct Deliver {
    /// Weak: the state holds the cell.
    state: Weak<Mutex<MotorDeviceState>>,
    trace: Arc<MotorTrace>,
    /// On the [`CallbackThread`]'s queue.
    queued: AtomicBool,
}

impl CallbackBody for Deliver {
    fn run(&self) {
        self.queued.store(false, SeqCst);
        let Some(state) = self.state.upgrade() else {
            return;
        };
        // One at a time, for the other records' callbacks, and asked for ahead
        // of the pass, which may panic.
        if (state.lock()).is_ok_and(|ds| ds.callbacks.events.len() > 1) {
            request_delivery(&state);
        }
        deliver_next(&state, self.trace.record());
    }
}

/// The thread a controller's callbacks wait for their records on: C's is the
/// poller, this one holds no port. Each controller has its own, so a held
/// record keeps no other controller's records waiting. A record whose
/// controller has no poller running takes the medium callback band.
#[derive(Clone, Default)]
pub(crate) struct CallbackThread(Arc<OnceLock<Weak<CallbackQueue>>>);

struct CallbackQueue(mpsc::UnboundedSender<Waiting>);

/// A record on the queue, which it keeps open until its pass has run: that
/// pass asks for the next.
struct Waiting {
    record: Arc<CallbackCell<Deliver>>,
    _open: Arc<CallbackQueue>,
}

impl std::fmt::Debug for CallbackThread {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("CallbackThread")
    }
}

impl CallbackThread {
    pub(crate) fn start(&self) -> std::io::Result<StartedCallbacks> {
        let (queue, mut records) = mpsc::unbounded_channel::<Waiting>();
        let thread = spawn_dedicated_thread(
            "motorCallback".into(),
            ThreadPriority::Low,
            StackSizeClass::Medium,
            move || {
                while let Some(waiting) = records.blocking_recv() {
                    let _ = contain(AssertUnwindSafe(|| waiting.record.body().run()));
                }
            },
        )?;
        let queue = Arc::new(CallbackQueue(queue));
        let _ = self.0.set(Arc::downgrade(&queue));
        Ok(StartedCallbacks { queue, thread })
    }

    /// False with no thread to run it.
    fn request(&self, record: &Arc<CallbackCell<Deliver>>) -> bool {
        let Some(queue) = self.0.get().and_then(Weak::upgrade) else {
            return false;
        };
        record.body().queued.swap(true, SeqCst)
            || (queue.0)
                .send(Waiting {
                    record: record.clone(),
                    _open: queue.clone(),
                })
                .is_ok()
    }
}

/// A [`CallbackThread`]'s life, its poller's: dropped, the thread ends once
/// what waits on it has run.
pub(crate) struct StartedCallbacks {
    queue: Arc<CallbackQueue>,
    thread: std::thread::JoinHandle<()>,
}

impl StartedCallbacks {
    /// Waits for records, so no port may be held.
    pub(crate) fn end(self) {
        drop(self.queue);
        let _ = self.thread.join();
    }
}

/// The C device support a record's callbacks run as.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum MotorDset {
    #[default]
    DevMotorAsyn,
    /// Model-1 motordevCom.
    MotordevCom,
    DevMotorSim,
}

impl MotorDset {
    /// motordevCom and devMotorSim: `build_trans` has no COMM_ALARM check
    /// and no pending-move count, and only the driver's callback processes
    /// the record.
    fn is_drvset(self) -> bool {
        self != Self::DevMotorAsyn
    }
}

/// The database a record's callbacks take `dbScanLock(pmr)` in. Held as
/// `dyn` so that proving the record's state `Send` stops here: walking the
/// whole database from `MotorAxis` exceeds the trait solver's depth limit.
#[derive(Clone)]
struct RecordDb(Arc<dyn BoundDatabase>);

trait BoundDatabase: Send + Sync {
    fn handle(&self) -> &AsyncDbHandle;
}

impl BoundDatabase for AsyncDbHandle {
    fn handle(&self) -> &AsyncDbHandle {
        self
    }
}

impl std::ops::Deref for RecordDb {
    type Target = AsyncDbHandle;

    fn deref(&self) -> &AsyncDbHandle {
        self.0.handle()
    }
}

impl std::fmt::Debug for RecordDb {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("RecordDb")
    }
}

/// Take the driver's `event` for the record: once `dbScanLockOK` for its
/// pass on the [`CallbackThread`], before it at once. Waits for no record, so
/// the caller may hold the port.
fn call_back(state: &SharedDeviceState, trace: &Arc<MotorTrace>, event: Event) {
    {
        let Ok(mut ds) = state.lock() else {
            return;
        };
        if ds.callbacks.db.is_none() || !ds.callbacks.accepting {
            return ds.before_init(event);
        }
        ds.callbacks.push(event);
        ds.callbacks.delivery.get_or_insert_with(|| {
            Delivery(CallbackCell::new(Deliver {
                state: Arc::downgrade(state),
                trace: trace.clone(),
                queued: AtomicBool::new(false),
            }))
        });
    }
    request_delivery(state);
}

fn request_delivery(state: &SharedDeviceState) {
    let requested = state.lock().ok().and_then(|ds| {
        let cell = &ds.callbacks.delivery.as_ref()?.0;
        let thread = ds.callbacks.thread.clone();
        Some((ds.callbacks.db.clone()?, thread, cell.clone()))
    });
    let Some((db, thread, cell)) = requested else {
        return;
    };
    if thread.request(&cell) {
        return;
    }
    background_arm();
    if !db.request_callback(CallbackPriority::Medium, &cell)
        && let Ok(mut ds) = state.lock()
    {
        ds.undeliverable();
    }
}

/// Run the next callback [`call_back`] left in a hold of `record`, a
/// [`IoIntrAction::Process`] answer `dbProcess` inside it (devMotorAsyn.c:
/// 717-726, :755-762), and answer whether another waits.
fn deliver_next(state: &SharedDeviceState, record: &str) -> bool {
    let db = state.lock().ok().and_then(|ds| ds.callbacks.db.clone());
    let held = state.clone();
    let run = db.map_or(IoIntrRun::Refused, |db| {
        db.run_io_intr_callback_with(record, move |_| {
            held.lock()
                .map_or(IoIntrAction::Skip, |mut ds| ds.next_event())
        })
    });
    state.lock().is_ok_and(|mut ds| {
        if matches!(run, IoIntrRun::Refused) {
            ds.undeliverable();
        }
        !ds.callbacks.events.is_empty()
    })
}

/// [`deliver_next`] until a hold of `record` finds none waiting, so past the
/// pass another thread took the last one for.
fn deliver_all(state: &SharedDeviceState, record: &str) {
    let done = Arc::new(AtomicBool::new(false));
    while !done.load(SeqCst) {
        while deliver_next(state, record) {}
        let Some(db) = state.lock().ok().and_then(|ds| ds.callbacks.db.clone()) else {
            return;
        };
        let (held, none) = (state.clone(), done.clone());
        let run = db.run_io_intr_callback_with(record, move |_| {
            let left = held.lock().map_or(0, |ds| ds.callbacks.events.len());
            none.store(left == 0, SeqCst);
            IoIntrAction::Skip
        });
        if !matches!(run, IoIntrRun::Ran) {
            return;
        }
    }
}

/// motordevCom's `motor_callback` on the band for the post stamped `seq`:
/// its pass `dbProcess`ed under `dbScanLock(pmr)` (motordevCom.cc:555-557).
/// The pass's mark ends in the same hold, so a pass `dbProcess` does not
/// run leaves none for the next read.
fn run_motor_callback(state: SharedDeviceState, trace: Arc<MotorTrace>, seq: u64) {
    let Some(db) = state.lock().ok().and_then(|ds| ds.callbacks.db.clone()) else {
        return;
    };
    let held_trace = trace.clone();
    db.run_io_intr_callback_with(trace.record(), move |held| {
        let pass = state.lock().is_ok_and(|mut ds| ds.motor_callback(seq));
        if pass {
            let _ = held.db_process(held_trace.record());
            if let Ok(mut ds) = state.lock() {
                ds.nothing_new = false;
                ds.band_consumed = ds.consumed_seq;
            }
        }
        IoIntrAction::Skip
    });
}

/// C `callbackRequestDelayed` on one of the record's callbacks: its expiry's
/// `callbackRequest` through the gate of the database bound by then, so none
/// made after that database's `scanStop` runs. A record bound to no database
/// has no scan to stop.
pub(crate) fn request_callback_after(
    state: &SharedDeviceState,
    priority: epics_base_rs::runtime::task::CallbackPriority,
    delay: Duration,
    task: impl std::future::Future<Output = ()> + Send + 'static,
) {
    let bound =
        |state: &SharedDeviceState| state.lock().ok().and_then(|ds| ds.callbacks.db.clone());
    match bound(state) {
        Some(db) => db.spawn_callback_after(priority, delay, task),
        None => {
            let state = state.clone();
            let expiry = async move {
                match bound(&state) {
                    Some(db) => db.spawn_callback(priority, task),
                    None => task.await,
                }
            };
            drop(epics_base_rs::runtime::task::spawn_background_after(
                priority, delay, expiry,
            ));
        }
    }
}

/// C `dly_callback` (motorRecord.cc:456, :632-634): the record's settle
/// delay, one cell that each request restarts, as `callbackRequestDelayed`
/// restarts the pending timer (timer.cpp:65-126). A wait a later request
/// rescinded leaves nothing pending.
struct SettleDelay {
    cell: Arc<CallbackCell<SettleExpiry>>,
    /// The request the cell was last started for.
    id: u64,
}

impl std::fmt::Debug for SettleDelay {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SettleDelay")
            .field("id", &self.id)
            .finish_non_exhaustive()
    }
}

/// The settle delay's `callbackFunc` (motorRecord.cc:460-480).
struct SettleExpiry {
    /// Weak: the state holds the cell.
    state: std::sync::Weak<Mutex<MotorDeviceState>>,
    io_intr_tx: epics_base_rs::runtime::sync::mpsc::Sender<()>,
}

impl CallbackBody for SettleExpiry {
    /// The expiry's `callbackRequest` is judged against the database bound
    /// by now, so none made after its `scanStop` runs; a record bound to none
    /// has no scan to stop. Judged here rather than in `admits`, since the
    /// database is behind the state's lock, which the timer thread must not
    /// wait for. A full io_intr queue already holds a pass that reads it.
    fn run(&self) {
        let Some(state) = self.state.upgrade() else {
            return;
        };
        let Ok(mut ds) = state.lock() else {
            return;
        };
        let due = ds.settle.as_ref().filter(|s| s.cell.take_due());
        let Some(id) = due.map(|s| s.id) else {
            return;
        };
        let bound = ds.callbacks.db.as_ref();
        if bound.is_some_and(|db| !db.admits_callback_request()) {
            return;
        }
        if ds.delay_expired(id) {
            drop(ds);
            let _ = self.io_intr_tx.try_send(());
        }
    }
}

/// C `callbackRequestDelayed(&pcallback->dly_callback, pmr->dly)`
/// (motorRecord.cc:1437, :1448) for `request`, on `priority`'s band. A
/// record no `iocBuild` ran on arms bands still in `cbInit`, as the
/// database's own timers do, or the expiry would be refused.
pub(crate) fn start_settle_delay(
    state: &SharedDeviceState,
    io_intr_tx: &epics_base_rs::runtime::sync::mpsc::Sender<()>,
    priority: CallbackPriority,
    request: &DelayRequest,
) {
    let cell = {
        let Ok(mut ds) = state.lock() else {
            return;
        };
        let settle = ds.settle.get_or_insert_with(|| SettleDelay {
            cell: CallbackCell::new(SettleExpiry {
                state: Arc::downgrade(state),
                io_intr_tx: io_intr_tx.clone(),
            }),
            id: request.id,
        });
        settle.id = request.id;
        settle.cell.clone()
    };
    // Started once the state unlocks: the expiry it may wake takes that lock.
    background_arm();
    start_cell_background(priority, request.duration, &cell);
}

/// C `asynCallback`'s tail for a finished move-class command
/// (devMotorAsyn.c:717-729). motordevCom has none: only the driver's
/// `motor_callback` processes its record (motordevCom.cc:534-556).
pub(crate) fn async_callback(
    state: &SharedDeviceState,
    trace: &Arc<MotorTrace>,
    command: &MotorCommand,
) {
    if state
        .lock()
        .map_or(true, |ds| ds.callbacks.dset.is_drvset())
    {
        return;
    }
    call_back(state, trace, Event::MoveDone(command.clone()));
}

impl Callbacks {
    /// Of the posts that wait together the first and the last keep their
    /// pass: C's poller waits with the one and polls the other next. A bit
    /// that goes on and off again between the two is dropped, as C never
    /// polled it.
    fn push(&mut self, event: Event) {
        let waiting = self.events.iter().rev();
        let posts = waiting.take_while(|e| matches!(e, Event::Status(_)));
        if matches!(event, Event::Status(_)) && posts.count() > 1 {
            self.events.pop_back();
        }
        self.events.push_back(event);
    }
}

impl MotorDeviceState {
    /// The next callback of the driver, under the record's lock.
    fn next_event(&mut self) -> IoIntrAction {
        match self.callbacks.events.pop_front() {
            Some(Event::Status(status)) => self.status_callback(status),
            Some(Event::MoveDone(_)) => self.move_done(),
            Some(Event::Refused(commands, moves)) => self.commands_refused(commands, moves),
            None => IoIntrAction::Skip,
        }
    }

    /// `event` with no record to hold: before `dbScanLockOK`, or past its
    /// database's end.
    fn before_init(&mut self, event: Event) {
        match event {
            Event::Status(status) => self.copy_post(&status),
            Event::MoveDone(command) => self.move_done_before_init(&command),
            Event::Refused(_, moves) => self.move_ended(moves),
        }
    }

    fn undeliverable(&mut self) {
        while let Some(event) = self.callbacks.events.pop_front() {
            self.before_init(event);
        }
    }

    /// C `statusCallback` (devMotorAsyn.c:755-762) under the record's lock
    /// (`deliver_next`): copy the post, and unless a move is pending process
    /// with `needUpdate`.
    pub fn status_callback(&mut self, status: StampedStatus) -> IoIntrAction {
        self.callbacks.status = status.status.clone();
        if self.callbacks.move_request_pending > 0 {
            return IoIntrAction::Skip;
        }
        self.latest_status = Some(status);
        IoIntrAction::Process
    }

    /// Copy a post with `needUpdate`: `statusCallback` before
    /// `dbScanLockOK` (devMotorAsyn.c:763-766), motordevCom's
    /// `motor_callback` under `ptrans->lock` (motordevCom.cc:541-548).
    pub fn copy_post(&mut self, status: &StampedStatus) {
        self.callbacks.status = status.status.clone();
        self.latest_status = Some(status.clone());
    }

    /// A devMotorSim callback (devMotorSim.c:126-129): copy the post with
    /// `needUpdate`, and past the gate ask for its `scanOnce`. True when the
    /// caller must pulse io_intr.
    fn motor_sim_callback(&mut self, status: &StampedStatus) -> bool {
        self.copy_post(status);
        self.callbacks.accepting && self.need_update()
    }

    /// C `build_trans` queuing a move-class command (devMotorAsyn.c:547,
    /// :565, :582). motordevCom's `motor_end_trans_com` counts nothing.
    pub fn move_queued(&mut self) {
        if !self.callbacks.dset.is_drvset() {
            self.callbacks.move_request_pending += 1;
        }
    }

    /// A position load is queued. motordevCom and devMotorSim copy every
    /// post, one from before the load runs too (motordevCom.cc:541-548,
    /// devMotorSim.c:126-129); devMotorAsyn reads none while a move is
    /// pending.
    pub(crate) fn load_queued(&mut self) {
        if self.callbacks.dset.is_drvset() {
            self.before_load = u64::MAX;
        }
    }

    /// The queued load ran: the next post answers it.
    fn load_ran(&mut self) {
        if self.callbacks.dset.is_drvset() {
            let seen = self.latest_status.as_ref().map_or(0, |s| s.seq);
            self.before_load = self.stamps.after(seen);
        }
    }

    /// C `asynCallback`'s tail for a move-class command, whatever the write
    /// returned, under the record's lock (devMotorAsyn.c:717-726,
    /// `async_callback`): the last move to finish processes the record
    /// with the last status posted.
    pub fn move_done(&mut self) -> IoIntrAction {
        // A move that was taken replaces one that was not, but no position.
        self.refused
            .retain(|c| matches!(c, MotorCommand::SetPosition { .. }));
        self.end_moves(1)
    }

    /// Commands the port's queue refused, `moves` of them move-class: the
    /// pass that ends a move, with what the record is to end unmoved.
    pub(crate) fn commands_refused(
        &mut self,
        commands: Vec<MotorCommand>,
        moves: u32,
    ) -> IoIntrAction {
        if !commands.iter().any(MotorCommand::is_awaited) {
            return IoIntrAction::Skip;
        }
        self.refused.extend(commands);
        self.end_moves(moves)
    }

    /// Which of the record's commands were refused, for its pass on the
    /// status that ends them. `None` with a move still pending: what becomes
    /// of that one decides.
    pub(crate) fn take_refused(&mut self) -> Option<Vec<MotorCommand>> {
        (self.callbacks.move_request_pending == 0).then(|| std::mem::take(&mut self.refused))
    }

    fn end_moves(&mut self, moves: u32) -> IoIntrAction {
        self.move_ended(moves);
        if self.callbacks.move_request_pending > 0 {
            return IoIntrAction::Skip;
        }
        self.latest_status = Some(self.stamp(self.callbacks.status.clone()));
        IoIntrAction::Process
    }

    fn move_ended(&mut self, moves: u32) {
        let pending = &mut self.callbacks.move_request_pending;
        *pending = pending.saturating_sub(moves);
    }

    /// `asynCallback` before `dbScanLockOK` (devMotorAsyn.c:728-729): a
    /// SET_POSITION clears the pending count.
    pub fn move_done_before_init(&mut self, command: &MotorCommand) {
        if matches!(command, MotorCommand::SetPosition { .. }) {
            self.callbacks.move_request_pending = 0;
        }
    }

    /// devMotorSim's GET_INFO (devMotorSim.c build_trans): `needUpdate` on
    /// the status last called back, with no process asked for.
    ///
    /// C defect, not copied: on an idle axis nothing processes the record
    /// for this, so C's next put (after a no-op pass armed motorRecord's
    /// implicit GET_INFO, e.g. SPMG Go) reads it as CALLBACK_DATA with STUP
    /// BUSY, skips do_work (motorRecord.cc:1345, 1487) and the move is
    /// lost with DMOV 0. The record runs do_work on that pass.
    pub fn get_info(&mut self) {
        self.latest_status = Some(self.stamp(self.callbacks.status.clone()));
    }

    /// The GET_INFO behind a position load. True when the caller must pulse
    /// io_intr: no post answered the load.
    ///
    /// C defect, not copied: nothing processes the record for a load that
    /// changes no count, which leaves DMOV 0 (devMotorSim.c:285).
    fn answer_load(&mut self) -> bool {
        let unanswered = self.consumed_seq < self.before_load && !self.need_update();
        self.get_info();
        unanswered && self.callbacks.accepting && self.need_update()
    }

    /// The settle delay expired, for the next pass to read. True when the
    /// caller must pulse io_intr; before the gate the expiry only waits for
    /// the next pass. One the record no longer waits out says nothing.
    pub fn delay_expired(&mut self, id: u64) -> bool {
        if self.settling != Some(id) {
            return false;
        }
        self.expired_delay_id = Some(id);
        self.callbacks.accepting
    }

    /// A pass's `actions`, for `write` to take, and the settle delay it leaves
    /// the record waiting out. One that a move or a home replaced ends here,
    /// with its expiry (C callbackFunc, motorRecord.cc:469).
    pub(crate) fn hand_over(&mut self, actions: DeviceActions, settling: Option<u64>) {
        let pending = match &mut self.pending_actions {
            Some(earlier) => {
                earlier.merge_newer(actions);
                earlier
            }
            none => none.insert(actions),
        };
        let delay = &mut pending.schedule_delay;
        *delay = delay.take().filter(|d| settling == Some(d.id));
        self.expired_delay_id = self.expired_delay_id.filter(|id| settling == Some(*id));
        self.settling = settling;
    }

    /// The C device support the record's callbacks run as.
    pub fn set_dset(&mut self, dset: MotorDset) {
        self.callbacks.dset = dset;
    }

    /// Whether `build_trans` refuses a record whose stat is COMM_ALARM
    /// (devMotorAsyn.c:529-532): it queues nothing, so counts no move pending
    /// either. motordevCom queues regardless.
    pub(crate) fn refuses_in_comm_alarm(&self) -> bool {
        !self.callbacks.dset.is_drvset()
    }

    /// init_record_com's `initSem` and its swap to `motor_init_callback`
    /// (motordevCom.cc:317-321): the next callback signals the receiver.
    pub(crate) fn arm_init_callback(&mut self) -> std::sync::mpsc::Receiver<()> {
        let (sem, wait) = std::sync::mpsc::sync_channel(1);
        self.callbacks.init_sem = Some(sem);
        wait
    }

    /// The swap back to `motor_callback` (motordevCom.cc:382-386).
    pub(crate) fn disarm_init_callback(&mut self) {
        self.callbacks.init_sem = None;
    }

    /// C `motor_init_callback` (motordevCom.cc:563-585) past the post's
    /// copy: signal `initSem`, an event that coalesces repeated signals.
    fn init_callback(&mut self) {
        if let Some(sem) = &self.callbacks.init_sem {
            let _ = sem.try_send(());
        }
    }

    /// `finishDevSup` ran: callbacks process the record from now on.
    pub fn accept(&mut self) {
        self.callbacks.accepting = true;
    }

    /// The record's database, which its callbacks lock it in.
    pub fn bind_database(&mut self, db: AsyncDbHandle) {
        self.callbacks.db = Some(RecordDb(Arc::new(db)));
    }

    /// The axis' cached status, as `readGenericPointer` returns it at bind.
    fn seed(&mut self, status: &StampedStatus) {
        self.latest_status = Some(status.clone());
        self.callbacks.status = status.status.clone();
    }

    /// C `update_values` (devMotorAsyn.c:437-480): the status a pending
    /// `needUpdate` carries, clearing it.
    pub fn update_values(&mut self) -> Option<MotorStatus> {
        if self.nothing_new {
            return None;
        }
        let stamped = self.unread()?;
        let (seq, status) = (stamped.seq, stamped.status.clone());
        self.consumed_seq = seq;
        Some(status)
    }

    /// Whether motordevCom's `motor_callback` for the post stamped `seq`
    /// processes the record (motordevCom.cc:555-556): not for a post an
    /// earlier band pass read, as C's own callback for it would have.
    fn motor_callback(&mut self, seq: u64) -> bool {
        if self.consumed_seq < seq {
            return self.need_update();
        }
        self.nothing_new = self.band_consumed < seq;
        self.nothing_new
    }

    /// The status init_record reads, then takes with motorRecord's
    /// init-time `update_values` (motorRecord.cc:690): the axis' cache, or
    /// C's calloc-zeroed status for a record bound to no axis.
    pub fn init_status(&mut self) -> MotorStatus {
        let stamps = &self.stamps;
        let stamped = self.latest_status.get_or_insert_with(|| StampedStatus {
            seq: stamps.after(0),
            status: MotorStatus::default(),
        });
        self.consumed_seq = stamped.seq;
        stamped.status.clone()
    }

    fn need_update(&self) -> bool {
        self.unread().is_some()
    }

    fn unread(&self) -> Option<&StampedStatus> {
        self.latest_status
            .as_ref()
            .filter(|s| s.seq != self.consumed_seq && s.seq > self.before_load)
    }

    /// `status` under a new stamp from the record's list.
    fn stamp(&self, status: MotorStatus) -> StampedStatus {
        let seen = self.latest_status.as_ref().map_or(0, |s| s.seq);
        let seq = self.stamps.after(seen);
        StampedStatus { seq, status }
    }
}

pub type SharedDeviceState = Arc<Mutex<MotorDeviceState>>;

pub fn new_shared_state() -> SharedDeviceState {
    Arc::new(Mutex::new(MotorDeviceState::default()))
}

/// C `MOTOR_AXIS_NUM_PARAMS` (motor_interface.h:335): the parameters a
/// model-2 driver's paramLib holds, `motorAxisPosition` through
/// `motorAxisMoveToHome`.
const MOTOR_AXIS_NUM_PARAMS: i32 = 28;

/// A model-2 axis's parameter library (C paramLib), by drvMotorAsyn reason:
/// what the driver's `setDouble` / `setInteger` stored last. The axis's
/// poller writes it; the driver's report reads it.
#[derive(Clone, Default)]
pub struct Model2Params(Arc<Mutex<std::collections::HashMap<i32, WriteValue>>>);

impl Model2Params {
    /// C `paramSet`: whether it changed the parameter's type or value
    /// (paramLib.c:112-118, 141-147).
    pub(crate) fn set(&self, reason: i32, value: WriteValue) -> bool {
        let mut params = self.0.lock().unwrap_or_else(|e| e.into_inner());
        params.insert(reason, value) != Some(value)
    }

    /// C `getDouble` / `getInteger`; `None` while undefined.
    pub fn get(&self, reason: i32) -> Option<WriteValue> {
        let params = self.0.lock().unwrap_or_else(|e| e.into_inner());
        params.get(&reason).copied()
    }

    /// C `paramDump` (paramLib.c:299-317).
    pub fn dump(&self, out: &mut dyn std::fmt::Write) {
        use epics_libcom_rs::cfmt::CFloat;
        let params = self.0.lock().unwrap_or_else(|e| e.into_inner());
        let _ = writeln!(out, "Number of parameters is: {MOTOR_AXIS_NUM_PARAMS}");
        for i in 0..MOTOR_AXIS_NUM_PARAMS {
            let _ = match params.get(&i) {
                Some(WriteValue::Float64(v)) => {
                    writeln!(out, "Parameter {i} is a double, value {}", CFloat(*v))
                }
                Some(WriteValue::Int32(v)) => {
                    writeln!(out, "Parameter {i} is an integer, value {v}")
                }
                None => writeln!(out, "Parameter {i} is undefined"),
            };
        }
    }
}

/// A record bound to an axis, by the order it attached.
pub type RecordId = usize;

/// The records bound to one axis, C's `registerInterruptUser` list on its
/// `motorStatus` parameter: every status the poller posts reaches each of
/// them (devMotorAsyn.c:376-387, asynMotorAxis.cpp:316-322).
///
/// C defect, not copied: a `motor_interface.h` axis has one paramLib
/// callback slot (paramLib.c:229), which each devMotorSim init_record
/// retakes (devMotorSim.c:173), drvAsynMotorConfigure's included
/// (drvMotorAsyn.c:412); the records bound before the last never process
/// from the driver again, and a move leaves their DMOV 0.
#[derive(Clone, Default)]
pub struct AxisSubscribers(Arc<Mutex<Subscribed>>);

#[derive(Default)]
struct Subscribed {
    stamps: Stamps,
    /// The axis' parameter cache: what `readGenericPointer` returns to a
    /// record that binds after the poller primed it.
    latest: Option<StampedStatus>,
    /// The axis's status parameters as its poller last set them, posted or
    /// not: what every poll of the axis writes into, on the poller or a
    /// controller port's thread.
    status: MotorStatus,
    records: Vec<Bound>,
    thread: CallbackThread,
}

/// One bound record: its mailbox, its io_intr pulse and the user its
/// `statusCallback` prints through.
struct Bound {
    device_state: SharedDeviceState,
    io_intr: epics_base_rs::runtime::sync::mpsc::Sender<()>,
    trace: Arc<MotorTrace>,
}

/// The io_intr pulses a devMotorSim post owes, one per
/// process.
pub type Pulses = Vec<epics_base_rs::runtime::sync::mpsc::Sender<()>>;

impl Bound {
    /// The record's `statusCallback`, `motor_callback` or devMotorSim
    /// callback with `status`, adding the pulse it asks for to `pulses`.
    fn call_back(&self, status: &StampedStatus, pulses: &mut Pulses) {
        let Ok(mut ds) = self.device_state.lock() else {
            return;
        };
        print_status_callback(&self.trace, &ds, &status.status);
        match ds.callbacks.dset {
            MotorDset::DevMotorAsyn => {
                drop(ds);
                let event = Event::Status(status.clone());
                call_back(&self.device_state, &self.trace, event);
            }
            MotorDset::MotordevCom => {
                // Copied here, not on the band as C copies it (motordevCom.cc:
                // 541-548): a put before the band runs reads the post, and the
                // queued pass then reads nothing new instead of landing it
                // stale after the put.
                ds.copy_post(status);
                if ds.callbacks.init_sem.is_some() || !ds.callbacks.accepting {
                    ds.init_callback();
                    return;
                }
                let Some(db) = ds.callbacks.db.clone() else {
                    return;
                };
                drop(ds);
                let state = self.device_state.clone();
                let trace = self.trace.clone();
                let seq = status.seq;
                db.spawn_callback(
                    epics_base_rs::runtime::task::CallbackPriority::Medium,
                    async move { run_motor_callback(state, trace, seq) },
                );
            }
            MotorDset::DevMotorSim => {
                if ds.motor_sim_callback(status) {
                    pulses.push(self.io_intr.clone());
                }
            }
        }
    }
}

impl AxisSubscribers {
    pub fn new() -> Self {
        Self::default()
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, Subscribed> {
        self.0.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Bind a record: its mailbox starts from the axis' cache, and every
    /// later post reaches its [`Callbacks`].
    pub fn attach(
        &self,
        device_state: SharedDeviceState,
        io_intr: epics_base_rs::runtime::sync::mpsc::Sender<()>,
        trace: Arc<MotorTrace>,
    ) -> RecordId {
        self.bind(device_state, io_intr, trace, true)
    }

    /// Bind a record motor_init_record_com refused: it reads nothing at
    /// init, its `callback_changed` NO until a callback reaches it
    /// (motordevCom.cc:204-247).
    pub(crate) fn attach_refused(
        &self,
        device_state: SharedDeviceState,
        io_intr: epics_base_rs::runtime::sync::mpsc::Sender<()>,
        trace: Arc<MotorTrace>,
    ) -> RecordId {
        self.bind(device_state, io_intr, trace, false)
    }

    fn bind(
        &self,
        device_state: SharedDeviceState,
        io_intr: epics_base_rs::runtime::sync::mpsc::Sender<()>,
        trace: Arc<MotorTrace>,
        seeded: bool,
    ) -> RecordId {
        let mut subscribed = self.lock();
        if let Ok(mut ds) = device_state.lock() {
            ds.stamps = subscribed.stamps.clone();
            ds.callbacks.thread = subscribed.thread.clone();
            if let Some(latest) = subscribed.latest.as_ref().filter(|_| seeded) {
                ds.seed(latest);
            }
        }
        subscribed.records.push(Bound {
            device_state,
            io_intr,
            trace,
        });
        subscribed.records.len() - 1
    }

    /// The records' callbacks run on `thread` once it is started.
    pub(crate) fn call_back_on(&self, thread: &CallbackThread) {
        let mut subscribed = self.lock();
        subscribed.thread = thread.clone();
        for bound in &subscribed.records {
            if let Ok(mut ds) = bound.device_state.lock() {
                ds.callbacks.thread = thread.clone();
            }
        }
    }

    /// [`Self::set_status`]'s last.
    pub(crate) fn status(&self) -> MotorStatus {
        self.lock().status.clone()
    }

    /// Set the axis's status parameters without a callback. Only its
    /// poller's `Axis::stage` and construction set them.
    pub(crate) fn set_status(&self, status: MotorStatus) {
        self.lock().status = status;
    }

    /// How many records are bound; their ids are `0..len`.
    pub fn len(&self) -> usize {
        self.lock().records.len()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Fill the cache alone, the axis status `readGenericPointer` returns
    /// to a record that binds later (asynMotorController.cpp:505-525): what
    /// an axis's constructor set, which calls no record back
    /// (asynMotorAxis.cpp:31-68).
    pub fn store(&self, status: MotorStatus) {
        let mut subscribed = self.lock();
        let seq = subscribed.stamps.after(0);
        subscribed.latest = Some(StampedStatus { seq, status });
    }

    /// Fill the cache and queue every bound record's `statusCallback` or
    /// `motor_callback`; the pulses of the devMotorSim
    /// passes it asked for are owed.
    pub fn post(&self, status: MotorStatus) -> Pulses {
        let mut subscribed = self.lock();
        let seq = subscribed.stamps.after(0);
        let status = StampedStatus { seq, status };
        let mut pulses = Pulses::new();
        for bound in &subscribed.records {
            bound.call_back(&status, &mut pulses);
        }
        subscribed.latest = Some(status);
        pulses
    }

    /// [`Self::post`] to `record` alone: motordrvCom's `callbackRequest`
    /// on the one record whose message it answers (motordrvCom.cc:300-318,
    /// :441-471).
    pub(crate) fn post_to(&self, record: RecordId, status: MotorStatus) -> Pulses {
        let mut subscribed = self.lock();
        let seq = subscribed.stamps.after(0);
        let status = StampedStatus { seq, status };
        let mut pulses = Pulses::new();
        if let Some(bound) = subscribed.records.get(record) {
            bound.call_back(&status, &mut pulses);
        }
        subscribed.latest = Some(status);
        pulses
    }

    /// The stamp of the cache's last fill.
    #[cfg(test)]
    pub(crate) fn stamp(&self) -> u64 {
        self.lock().latest.as_ref().map_or(0, |latest| latest.seq)
    }

    /// The CDIR a model-1 driver wrote into `record` while polling its move.
    pub(crate) fn set_driver_cdir(&self, record: RecordId, cdir: bool) {
        let subscribed = self.lock();
        if let Some(mut ds) = subscribed
            .records
            .get(record)
            .and_then(|bound| bound.device_state.lock().ok())
        {
            ds.driver_cdir = Some(cdir);
        }
    }

    /// `record`'s GET_INFO on a devMotorSim axis ([`MotorDeviceState::get_info`])
    /// and the pulse it owes.
    pub(crate) fn get_info(&self, record: RecordId) -> Pulses {
        let subscribed = self.lock();
        let answers =
            |bound: &&Bound| (bound.device_state.lock()).is_ok_and(|mut ds| ds.answer_load());
        let bound = subscribed.records.get(record).filter(answers);
        bound
            .map(|bound| bound.io_intr.clone())
            .into_iter()
            .collect()
    }

    /// `record`'s position load ran and its post is still to come
    /// ([`MotorDeviceState::load_ran`]).
    pub(crate) fn load_ran(&self, record: RecordId) {
        let subscribed = self.lock();
        if let Some(mut ds) = subscribed
            .records
            .get(record)
            .and_then(|bound| bound.device_state.lock().ok())
        {
            ds.load_ran();
        }
    }

    /// `record`'s move-class command finished: its `asynCallback`, queued
    /// behind the posts before it.
    pub fn move_done(&self, record: RecordId, command: &MotorCommand) {
        if let Some(bound) = self.lock().records.get(record) {
            async_callback(&bound.device_state, &bound.trace, command);
        }
    }

    /// The port's queue refused `commands` of `record`.
    pub(crate) fn refused(&self, record: RecordId, commands: &[MotorCommand]) {
        if let Some(bound) = self.lock().records.get(record) {
            let moves = commands.iter().filter(|c| c.is_move()).count() as u32;
            let event = Event::Refused(commands.to_vec(), moves);
            call_back(&bound.device_state, &bound.trace, event);
        }
    }

    /// Run here what the records' [`Self::post`]s and [`Self::move_done`]s
    /// still have queued, for a harness that steps the driver itself. Waits
    /// for the records, so never from a driver.
    pub fn run_callbacks(&self) {
        let records = |bound: &Bound| (bound.device_state.clone(), bound.trace.clone());
        let bound: Vec<_> = self.lock().records.iter().map(records).collect();
        for (state, trace) in bound {
            deliver_all(&state, trace.record());
        }
    }
}

/// C `statusCallback`'s line (devMotorAsyn.c:750-754), printed before the
/// copy: `N` for a `needUpdate` no pass has taken, `P` for a pending move.
fn print_status_callback(trace: &MotorTrace, ds: &MotorDeviceState, status: &MotorStatus) {
    trace.print(
        TraceMask::IO_DEVICE,
        trace.status_reason(),
        format_args!(
            "{} devMotorAsyn::statusCallback new value=[p:{:.6},e:{:.6},s:{:x}] {}{}\n",
            trace.record(),
            CFloat(status.position()),
            CFloat(status.encoder_position()),
            crate::flags::MstaFlags::from_status(status).bits(),
            if ds.need_update() { 'N' } else { ' ' },
            if ds.callbacks.move_request_pending > 0 {
                'P'
            } else {
                ' '
            },
        ),
    );
}

/// A record in a database past `finishDevSup` for each state a harness
/// binds, to see each `dbProcess` a callback runs and what it read.
#[cfg(test)]
pub(crate) mod passes {
    use super::*;
    use epics_base_rs::error::CaResult;
    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::server::device_support::{
        DeviceReadOutcome, DeviceSlot, DeviceSupport, DeviceUdf,
    };
    use epics_base_rs::server::record::{Record, ScanType};
    use epics_base_rs::server::records::ai::AiRecord;

    type Read = Arc<Mutex<Vec<Option<MotorStatus>>>>;

    /// One record's processes, each with its mailbox's new status, if it
    /// read one. Holds the record's database and that mailbox.
    pub(crate) struct Reads(Read, Arc<PvDatabase>, Option<SharedDeviceState>);

    impl Reads {
        pub(crate) fn take(&self) -> Vec<Option<MotorStatus>> {
            if let Some(state) = &self.2 {
                deliver_all(state, NAME);
            }
            std::mem::take(&mut self.0.lock().unwrap())
        }

        /// [`Self::take`] once `n` processes have run on a callback band,
        /// or after [`fact_budget::FACT_BUDGET`].
        pub(crate) fn take_after(&self, n: usize) -> Vec<Option<MotorStatus>> {
            let deadline =
                epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while self.0.lock().unwrap().len() < n && std::time::Instant::now() < deadline {
                std::thread::sleep(Duration::from_millis(1));
            }
            self.take()
        }

        pub(crate) fn counter(&self) -> impl Fn() -> usize + Send + 'static {
            let reads = self.0.clone();
            move || reads.lock().unwrap().len()
        }

        pub(crate) fn stop(&self) {
            self.1.scan_control().stop();
        }

        /// The record disabled (`DISA == DISV`), so `dbProcess` skips it.
        pub(crate) fn disable(&self, disabled: bool) {
            let rec = self.1.get_record(NAME).unwrap();
            let mut inst = rec.write();
            inst.common.disa = i16::from(disabled) * inst.common.disv;
        }
    }

    /// Takes the mailbox as the motor record's callback pass does.
    struct ReadsMailbox(Option<SharedDeviceState>, Read);

    impl DeviceSupport for ReadsMailbox {
        fn dtyp(&self) -> &str {
            "readsMailbox"
        }
        fn read(&mut self, _: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
            let read = self
                .0
                .as_ref()
                .and_then(|state| state.lock().unwrap().update_values());
            self.1.lock().unwrap().push(read);
            Ok(DeviceReadOutcome::computed(DeviceUdf::Defined))
        }
        fn write(&mut self, _: &mut dyn Record) -> CaResult<()> {
            Ok(())
        }
    }

    const NAME: &str = "R";

    /// Record [`NAME`] reading `mailbox`, past the gate if `finished`.
    fn record(mailbox: Option<SharedDeviceState>, finished: bool) -> Reads {
        let db = Arc::new(PvDatabase::new());
        // A thread of its own, which may block whatever runtime the test runs.
        std::thread::scope(|s| {
            s.spawn(|| {
                epics_base_rs::runtime::task::block_on_sync(
                    db.add_record(NAME, Box::new(AiRecord::new(0.0))),
                )
            })
            .join()
        })
        .unwrap()
        .unwrap()
        .unwrap();
        let read = Read::default();
        {
            let rec = db.get_record(NAME).unwrap();
            let mut inst = rec.write();
            inst.common.dtyp = "readsMailbox".into();
            inst.device = DeviceSlot::Here(Box::new(ReadsMailbox(mailbox.clone(), read.clone())));
        }
        if finished {
            db.scan_control().finish_dev_sup();
        }
        Reads(read, db, mailbox)
    }

    /// `state` past the gate, its callbacks processing a record named into
    /// `trace`.
    pub(crate) fn bind(state: &SharedDeviceState, trace: &MotorTrace) -> Reads {
        let reads = bind_before_init(state, trace);
        reads.1.scan_control().finish_dev_sup();
        state.lock().unwrap().accept();
        reads
    }

    /// [`bind`], before `finishDevSup`.
    pub(crate) fn bind_before_init(state: &SharedDeviceState, trace: &MotorTrace) -> Reads {
        let reads = record(Some(state.clone()), false);
        trace.set_record(NAME);
        assert_eq!(trace.record(), NAME, "one record per trace");
        state.lock().unwrap().bind_database(reads.1.async_handle());
        reads
    }

    /// `support`'s callbacks processing a record that reads `mailbox`.
    pub(crate) fn bind_support(
        support: &mut dyn DeviceSupport,
        mailbox: Option<SharedDeviceState>,
    ) -> Reads {
        let reads = record(mailbox, true);
        support.set_record_info(NAME, ScanType::Passive);
        support.bind_database(reads.1.async_handle());
        reads
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn seq_of(state: &SharedDeviceState) -> Option<u64> {
        state.lock().unwrap().latest_status.as_ref().map(|s| s.seq)
    }

    fn accepting() -> SharedDeviceState {
        let state = new_shared_state();
        state.lock().unwrap().accept();
        state
    }

    fn at(position: f64) -> MotorStatus {
        MotorStatus::default().with_position(position)
    }

    /// A post of `position` from the list `ds` draws its stamps from.
    fn posted(ds: &MotorDeviceState, position: f64) -> StampedStatus {
        StampedStatus {
            seq: ds.stamps.after(0),
            status: at(position),
        }
    }

    /// devMotorAsyn's `statusCallback` with a post of `position`.
    fn post_to(ds: &mut MotorDeviceState, position: f64) -> IoIntrAction {
        let posted = posted(ds, position);
        ds.status_callback(posted)
    }

    /// devMotorSim's `motor_callback` with a post of `position`.
    fn sim_post(ds: &mut MotorDeviceState, position: f64) -> bool {
        let posted = posted(ds, position);
        ds.motor_sim_callback(&posted)
    }

    /// The position the next pass reads, taking it.
    fn read(ds: &mut MotorDeviceState) -> Option<f64> {
        ds.update_values().map(|status| status.position())
    }

    fn move_to() -> MotorCommand {
        MotorCommand::MoveAbsolute {
            position: 1.0,
            min_velocity: 0.0,
            velocity: 1.0,
            acceleration: 1.0,
        }
    }

    #[test]
    fn an_axis_with_no_record_keeps_its_post_for_the_first_to_bind() {
        let axis = AxisSubscribers::new();
        assert!(axis.post(at(1.5)).is_empty());
        let state = accepting();
        let (tx, mut rx) = epics_base_rs::runtime::sync::mpsc::channel(4);
        assert_eq!(axis.attach(state.clone(), tx, Arc::default()), 0);
        assert_eq!(seq_of(&state), Some(1));
        assert!(
            rx.try_recv().is_err(),
            "binding does not process the record"
        );
    }

    #[test]
    fn store_fills_the_cache_alone() {
        let axis = AxisSubscribers::new();
        let bound = accepting();
        let (tx, mut rx) = epics_base_rs::runtime::sync::mpsc::channel(4);
        axis.attach(bound.clone(), tx, Arc::default());
        axis.store(at(2.0));
        assert_eq!(seq_of(&bound), None);
        assert!(rx.try_recv().is_err());
        let later = accepting();
        let (tx, _rx) = epics_base_rs::runtime::sync::mpsc::channel(4);
        axis.attach(later.clone(), tx, Arc::default());
        let latest = later.lock().unwrap().latest_status.clone().unwrap();
        assert_eq!(latest.status.position(), 2.0);
    }

    #[test]
    fn every_queued_record_on_the_axis_gets_one_pass_per_post() {
        let axis = AxisSubscribers::new();
        let (a, b) = (accepting(), accepting());
        a.lock().unwrap().set_dset(MotorDset::DevMotorSim);
        b.lock().unwrap().set_dset(MotorDset::DevMotorSim);
        let (tx_a, _rx_a) = epics_base_rs::runtime::sync::mpsc::channel(1);
        let (tx_b, _rx_b) = epics_base_rs::runtime::sync::mpsc::channel(1);
        assert_eq!(axis.attach(a.clone(), tx_a, Arc::default()), 0);
        assert_eq!(axis.attach(b.clone(), tx_b, Arc::default()), 1);
        assert_eq!(axis.post(at(1.0)).len(), 2);
        assert_eq!(axis.post(at(2.0)).len(), 2);
        // devMotorSim.c:126-129 updates the status in place: the first
        // pass reads the last post, the second nothing.
        for state in [&a, &b] {
            let mut ds = state.lock().unwrap();
            assert_eq!(read(&mut ds), Some(2.0));
            assert_eq!(read(&mut ds), None);
        }
    }

    /// A finished move's needUpdate draws from the record's list, so the
    /// address's next post is still new to the record.
    #[test]
    fn a_post_after_a_finished_move_is_new_to_the_record() {
        let axis = AxisSubscribers::new();
        let state = accepting();
        let (tx, _rx) = epics_base_rs::runtime::sync::mpsc::channel(1);
        axis.attach(state.clone(), tx, Arc::default());
        let read = |state: &SharedDeviceState| read(&mut state.lock().unwrap());
        axis.post(at(1.0));
        assert_eq!(read(&state), Some(1.0));
        {
            let mut ds = state.lock().unwrap();
            ds.move_queued();
            assert_eq!(ds.move_done(), IoIntrAction::Process);
        }
        assert_eq!(read(&state), Some(1.0));
        axis.post(at(3.0));
        assert_eq!(read(&state), Some(3.0));
    }

    #[test]
    fn a_post_before_the_gate_copies_with_need_update_and_asks_no_process() {
        let axis = AxisSubscribers::new();
        let state = new_shared_state();
        let trace = Arc::<MotorTrace>::default();
        let reads = passes::bind_before_init(&state, &trace);
        let (tx, _rx) = epics_base_rs::runtime::sync::mpsc::channel(1);
        axis.attach(state.clone(), tx, trace);
        let mut ds = state.lock().unwrap();
        ds.move_queued();
        drop(ds);
        assert!(axis.post(at(3.0)).is_empty());
        assert!(reads.take().is_empty(), "a post before the gate processed");
        assert_eq!(read(&mut state.lock().unwrap()), Some(3.0));
    }

    #[test]
    fn a_post_past_the_gate_processes_with_it_and_queues_nothing() {
        let state = accepting();
        let mut ds = state.lock().unwrap();
        assert_eq!(post_to(&mut ds, 1.0), IoIntrAction::Process);
        assert_eq!(read(&mut ds), Some(1.0));
    }

    /// devMotorSim.c:126-129, :215-223: the first pass reads the last post,
    /// whatever processed the record.
    #[test]
    fn a_motor_sim_pass_reads_the_last_post() {
        let state = accepting();
        let mut ds = state.lock().unwrap();
        assert!(sim_post(&mut ds, 1.0));
        assert!(sim_post(&mut ds, 2.0));
        assert_eq!(read(&mut ds), Some(2.0));
        assert_eq!(read(&mut ds), None);
    }

    #[test]
    fn a_post_while_one_move_is_pending_waits_for_its_completion() {
        let state = accepting();
        let mut ds = state.lock().unwrap();
        ds.move_queued();
        assert_eq!(post_to(&mut ds, 1.0), IoIntrAction::Skip);
        assert_eq!(post_to(&mut ds, 2.0), IoIntrAction::Skip);
        assert_eq!(read(&mut ds), None, "a copy alone is no needUpdate");
        assert_eq!(ds.move_done(), IoIntrAction::Process);
        assert_eq!(read(&mut ds), Some(2.0));
    }

    #[test]
    fn only_the_last_of_two_pending_moves_processes() {
        let state = accepting();
        let mut ds = state.lock().unwrap();
        ds.move_queued();
        ds.move_queued();
        assert_eq!(ds.move_done(), IoIntrAction::Skip);
        assert_eq!(post_to(&mut ds, 5.0), IoIntrAction::Skip);
        assert_eq!(ds.move_done(), IoIntrAction::Process);
        assert_eq!(read(&mut ds), Some(5.0));
        assert_eq!(
            post_to(&mut ds, 6.0),
            IoIntrAction::Process,
            "nothing pending"
        );
        assert_eq!(read(&mut ds), Some(6.0));
    }

    #[test]
    fn a_post_from_before_a_load_runs_is_not_read() {
        for dset in [MotorDset::MotordevCom, MotorDset::DevMotorSim] {
            let axis = AxisSubscribers::new();
            let state = accepting();
            state.lock().unwrap().set_dset(dset);
            let (tx, _rx) = mpsc::channel(1);
            let record = axis.attach(state.clone(), tx, Arc::default());
            let read = || read(&mut state.lock().unwrap());
            axis.post(at(1.0));
            state.lock().unwrap().load_queued();
            assert_eq!(read(), None, "{dset:?}: posted ahead of the pass");
            assert!(axis.post(at(2.0)).is_empty(), "{dset:?}");
            axis.load_ran(record);
            assert_eq!(read(), None, "{dset:?}: posted ahead of the load");
            axis.post(at(3.0));
            assert_eq!(read(), Some(3.0), "{dset:?}");
        }
    }

    /// A status older than the last move says nothing about it.
    #[test]
    fn what_was_refused_is_known_once_no_move_is_pending() {
        let load = || MotorCommand::SetPosition { position: 1.0 };
        let state = accepting();
        let mut ds = state.lock().unwrap();
        ds.move_queued();
        ds.move_queued();
        assert_eq!(ds.take_refused(), None);
        assert_eq!(ds.commands_refused(vec![load()], 1), IoIntrAction::Skip);
        assert_eq!(ds.take_refused(), None);
        assert_eq!(ds.commands_refused(vec![load()], 1), IoIntrAction::Process);
        assert_eq!(ds.take_refused(), Some(vec![load(), load()]));

        for (refused, stays) in [(load(), vec![load()]), (move_to(), Vec::new())] {
            ds.move_queued();
            ds.move_queued();
            ds.commands_refused(vec![refused, MotorCommand::Poll], 1);
            assert_eq!(ds.move_done(), IoIntrAction::Process);
            assert_eq!(ds.take_refused(), Some(stays));
        }
    }

    // motordevCom: a move processes nothing itself, and every driver
    // callback processes the record on a callback band (motordevCom.cc:
    // 534-556, motordrvCom.cc:347).
    #[test]
    fn a_motordevcom_move_waits_for_the_driver_callback() {
        let axis = AxisSubscribers::new();
        let state = new_shared_state();
        let trace = Arc::<MotorTrace>::default();
        let reads = passes::bind(&state, &trace);
        let mut ds = state.lock().unwrap();
        ds.set_dset(MotorDset::MotordevCom);
        ds.move_queued();
        drop(ds);
        let (tx, mut rx) = epics_base_rs::runtime::sync::mpsc::channel(1);
        let record = axis.attach(state.clone(), tx, trace);
        axis.move_done(record, &move_to());
        assert!(reads.take().is_empty(), "a motordevCom move processed");
        assert!(axis.post(at(1.0)).is_empty());
        let read: Vec<_> = reads
            .take_after(1)
            .into_iter()
            .map(|s| s.map(|s| s.position()))
            .collect();
        assert_eq!(read, [Some(1.0)]);
        assert!(rx.try_recv().is_err(), "a motordevCom callback queued");
    }

    /// The medium band once every job queued on it so far has run.
    fn medium_band_drained() {
        use epics_base_rs::runtime::task::{CallbackPriority, spawn_background};
        let (done, drained) = std::sync::mpsc::channel();
        drop(spawn_background(CallbackPriority::Medium, async move {
            let _ = done.send(());
        }));
        drained.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
    }

    /// The medium band held until the sender is dropped or sent to.
    fn medium_band_held() -> std::sync::mpsc::Sender<()> {
        use epics_base_rs::runtime::task::{CallbackPriority, spawn_background};
        let (release, held) = std::sync::mpsc::channel::<()>();
        drop(spawn_background(CallbackPriority::Medium, async move {
            let _ = held.recv();
        }));
        release
    }

    /// A motordevCom record bound to `axis`, seeded with the axis' cache at
    /// 0 as `readGenericPointer` returns it.
    fn motordevcom_record(axis: &AxisSubscribers) -> (SharedDeviceState, passes::Reads) {
        let state = new_shared_state();
        let trace = Arc::<MotorTrace>::default();
        let reads = passes::bind(&state, &trace);
        state.lock().unwrap().set_dset(MotorDset::MotordevCom);
        axis.store(at(0.0));
        let (tx, _rx) = epics_base_rs::runtime::sync::mpsc::channel(1);
        axis.attach(state.clone(), tx, trace);
        (state, reads)
    }

    fn positions(reads: Vec<Option<MotorStatus>>) -> Vec<Option<f64>> {
        reads.into_iter().map(|s| s.map(|s| s.position())).collect()
    }

    /// Each pass's read of a motordevCom record once the band, held through
    /// `steps`, has run: a step posts its position, or with `None` is a
    /// put's pass reading off the band.
    fn band_reads(steps: &[Option<f64>]) -> (Vec<Option<f64>>, Vec<Option<f64>>) {
        let axis = AxisSubscribers::new();
        let (state, reads) = motordevcom_record(&axis);
        let release = medium_band_held();
        let mut put_reads = Vec::new();
        for step in steps {
            match step {
                Some(position) => assert!(axis.post(at(*position)).is_empty()),
                None => put_reads.push(read(&mut state.lock().unwrap())),
            }
        }
        release.send(()).unwrap();
        medium_band_drained();
        (put_reads, positions(reads.take()))
    }

    // A put that reads a motordevCom post before the band processes it
    // leaves that process nothing new, and motor_callback processes anyway
    // (motordevCom.cc:555-556).
    #[test]
    fn a_motordevcom_post_a_put_read_first_is_processed_with_nothing_new() {
        assert_eq!(
            band_reads(&[Some(1.0), None]),
            (vec![Some(1.0)], vec![None])
        );
    }

    // The pass a put's read owes reads nothing new before the next post's
    // pass reads that post, as C's two callbacks would.
    #[test]
    fn a_motordevcom_post_after_a_put_read_waits_for_the_owed_pass() {
        assert_eq!(
            band_reads(&[Some(1.0), None, Some(2.0)]),
            (vec![Some(1.0)], vec![None, Some(2.0)])
        );
    }

    // A put that reads past two queued posts owes one pass, reading
    // nothing new, as C's put in one callback's window would.
    #[test]
    fn a_put_read_past_two_motordevcom_posts_owes_one_pass() {
        assert_eq!(
            band_reads(&[Some(1.0), Some(2.0), None]),
            (vec![Some(2.0)], vec![None])
        );
    }

    // Two posts queued on the band take one pass: the first's reads the
    // second, whose own pass would read nothing new and ask GET_INFO
    // (motorRecord.cc:2546-2560).
    #[test]
    fn a_motordevcom_post_an_earlier_band_pass_read_is_not_processed_again() {
        assert_eq!(
            band_reads(&[Some(1.0), Some(2.0)]),
            (vec![], vec![Some(2.0)])
        );
    }

    // The bind's cache, read by the startup pass, had no callback: it owes
    // the next post's pass nothing.
    #[test]
    fn a_motordevcom_read_of_the_bind_cache_owes_no_pass() {
        assert_eq!(
            band_reads(&[None, Some(1.0)]),
            (vec![Some(0.0)], vec![Some(1.0)])
        );
    }

    // A callback whose pass `dbProcess` skips leaves nothing on the next
    // read: here a put's, which reads the post after it.
    #[test]
    fn a_motordevcom_pass_the_record_skips_leaves_the_next_read_whole() {
        let axis = AxisSubscribers::new();
        let (state, reads) = motordevcom_record(&axis);
        let release = medium_band_held();
        assert!(axis.post(at(1.0)).is_empty());
        assert_eq!(read(&mut state.lock().unwrap()), Some(1.0));
        reads.disable(true);
        drop(release);
        medium_band_drained();
        reads.disable(false);
        let release = medium_band_held();
        assert!(axis.post(at(2.0)).is_empty());
        assert_eq!(read(&mut state.lock().unwrap()), Some(2.0));
        drop(release);
        medium_band_drained();
        assert_eq!(positions(reads.take()), [None]);
    }

    /// A devMotorAsyn record bound to `axis`.
    fn asyn_record(axis: &AxisSubscribers) -> (SharedDeviceState, passes::Reads, RecordId) {
        let state = new_shared_state();
        let trace = Arc::<MotorTrace>::default();
        let reads = passes::bind(&state, &trace);
        let (tx, _rx) = mpsc::channel(1);
        let record = axis.attach(state.clone(), tx, trace);
        (state, reads, record)
    }

    // The poller waits with the first post and polls the last next
    // (devMotorAsyn.c:755), however many polls came in between.
    #[test]
    fn of_the_posts_that_wait_for_a_record_the_first_and_the_last_process_it() {
        for (posts, passes) in [(1, vec![1.0]), (2, vec![1.0, 2.0]), (4, vec![1.0, 4.0])] {
            let axis = AxisSubscribers::new();
            let (_state, reads, _) = asyn_record(&axis);
            let release = medium_band_held();
            for post in 1..=posts {
                assert!(axis.post(at(f64::from(post))).is_empty());
            }
            drop(release);
            medium_band_drained();
            let passes: Vec<_> = passes.into_iter().map(Some).collect();
            assert_eq!(positions(reads.take()), passes, "{posts} posts");
        }
    }

    // A post is dropped for a later one only if nothing came in between: the
    // end of a move and a refusal keep their place among the posts.
    #[test]
    fn callbacks_that_wait_for_a_record_process_it_in_their_order() {
        let axis = AxisSubscribers::new();
        let (state, reads, record) = asyn_record(&axis);
        {
            let mut ds = state.lock().unwrap();
            ds.move_queued();
            ds.move_queued();
        }
        let release = medium_band_held();
        for position in [1.0, 2.0, 3.0] {
            axis.post(at(position));
        }
        axis.move_done(record, &move_to());
        axis.post(at(4.0));
        axis.refused(record, &[move_to()]);
        axis.post(at(5.0));
        assert_eq!(state.lock().unwrap().callbacks.move_request_pending, 2);
        drop(release);
        medium_band_drained();
        assert_eq!(positions(reads.take()), [Some(4.0), Some(5.0)]);
        let mut ds = state.lock().unwrap();
        assert_eq!(ds.callbacks.move_request_pending, 0);
        assert_eq!(ds.take_refused(), Some(vec![move_to()]));
    }

    // A record with more waiting takes its turns with the band's others.
    #[test]
    fn a_record_with_callbacks_waiting_leaves_the_band_between_two() {
        let axis = AxisSubscribers::new();
        let (_state, reads, record) = asyn_record(&axis);
        let release = medium_band_held();
        axis.post(at(1.0));
        let (turn, other) = std::sync::mpsc::channel();
        let (passes, at_turn) = (reads.counter(), reads.counter());
        drop(epics_base_rs::runtime::task::spawn_background(
            CallbackPriority::Medium,
            async move { turn.send(at_turn()).unwrap() },
        ));
        axis.move_done(record, &move_to());
        axis.post(at(2.0));
        drop(release);
        assert_eq!(other.recv(), Ok(1));
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while passes() < 3 && std::time::Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(1));
        }
        assert_eq!(passes(), 3);
    }

    // Past `callbackStop` nothing processes; what the callbacks say is kept
    // for a pass that still comes.
    #[test]
    fn callbacks_past_the_stop_leave_their_state_and_no_pass() {
        let axis = AxisSubscribers::new();
        let (state, reads, record) = asyn_record(&axis);
        state.lock().unwrap().move_queued();
        let release = medium_band_held();
        axis.post(at(1.0));
        reads.stop();
        axis.post(at(2.0));
        axis.refused(record, &[move_to()]);
        drop(release);
        medium_band_drained();
        assert!(reads.take().is_empty());
        let mut ds = state.lock().unwrap();
        assert!(ds.callbacks.events.is_empty());
        assert_eq!(ds.callbacks.move_request_pending, 0);
        assert_eq!(read(&mut ds), Some(2.0));
    }

    #[test]
    fn before_the_gate_only_a_set_position_clears_the_pending_count() {
        let state = new_shared_state();
        let trace = Arc::new(MotorTrace::default());
        let reads = passes::bind_before_init(&state, &trace);
        let mut ds = state.lock().unwrap();
        ds.move_queued();
        ds.move_queued();
        drop(ds);
        let pending = || state.lock().unwrap().callbacks.move_request_pending;
        async_callback(&state, &trace, &move_to());
        assert_eq!(pending(), 2);
        async_callback(&state, &trace, &MotorCommand::SetPosition { position: 0.0 });
        assert_eq!(pending(), 0);
        assert!(reads.take().is_empty());
    }

    /// C sets MIP_DELAY_ACK beside a pending `needUpdate`
    /// (motorRecord.cc:470-477): the next pass reads both (1276, 1280).
    #[test]
    fn a_replaced_wait_ends_with_its_request_and_its_expiry() {
        let asks = |id| DeviceActions {
            schedule_delay: Some(DelayRequest {
                id,
                duration: std::time::Duration::ZERO,
            }),
            ..Default::default()
        };
        for next in [None, Some(7), Some(8)] {
            let kept = next == Some(7);
            let state = new_shared_state();
            let mut ds = state.lock().unwrap();
            ds.callbacks.accepting = true;
            ds.hand_over(asks(7), Some(7));
            assert!(ds.delay_expired(7));
            ds.hand_over(DeviceActions::default(), next);
            let asked = ds.pending_actions.take().and_then(|a| a.schedule_delay);
            assert_eq!(asked.is_some(), kept, "{next:?}");
            assert_eq!(ds.expired_delay_id.take().is_some(), kept, "{next:?}");
            assert_eq!(ds.delay_expired(7), kept, "{next:?}");
            assert_eq!(ds.expired_delay_id.is_some(), kept, "{next:?}");
        }
    }

    #[test]
    fn a_delay_expiry_and_a_post_before_it_reach_the_next_pass() {
        let state = accepting();
        let mut ds = state.lock().unwrap();
        assert!(sim_post(&mut ds, 1.0));
        ds.hand_over(DeviceActions::default(), Some(7));
        assert!(ds.delay_expired(7));
        assert_eq!(read(&mut ds), Some(1.0));
        assert_eq!(ds.expired_delay_id, Some(7));
    }

    #[test]
    fn merge_newer_appends_commands_fifo() {
        let mut a = DeviceActions {
            commands: vec![MotorCommand::Stop { acceleration: 1.0 }],
            ..Default::default()
        };
        let b = DeviceActions {
            commands: vec![MotorCommand::Poll],
            ..Default::default()
        };
        a.merge_newer(b);
        assert_eq!(a.commands.len(), 2);
        // earlier batch's command stays first
        assert!(matches!(a.commands[0], MotorCommand::Stop { .. }));
        assert!(matches!(a.commands[1], MotorCommand::Poll));
    }

    #[test]
    fn merge_newer_keeps_a_forced_poll_from_either_batch() {
        for (older, newer) in [(true, false), (false, true)] {
            let mut a = DeviceActions {
                force_poll: older,
                ..Default::default()
            };
            a.merge_newer(DeviceActions {
                force_poll: newer,
                ..Default::default()
            });
            assert!(a.force_poll);
        }
    }

    #[test]
    fn merge_newer_takes_newer_delay() {
        let mut a = DeviceActions::default();
        let b = DeviceActions {
            schedule_delay: Some(DelayRequest {
                id: 7,
                duration: Duration::from_millis(5),
            }),
            ..Default::default()
        };
        a.merge_newer(b);
        assert_eq!(a.schedule_delay.as_ref().unwrap().id, 7);
    }

    /// C restarts the one `dly_callback` timer (timer.cpp:65-126): a settle
    /// delay requested again before it expires leaves no superseded expiry
    /// holding the record's state, and the last request is the one that
    /// expires.
    #[tokio::test]
    async fn a_settle_delay_requested_again_keeps_one_pending_expiry() {
        use crate::device_support::MotorDeviceSupport;
        use epics_base_rs::server::device_support::DeviceSupport;
        const REQUESTS: u64 = 1000;
        let state = accepting();
        let (poll_cmd_tx, _poll_cmd_rx) = epics_base_rs::runtime::sync::mpsc::channel(16);
        let (motor_cmd_tx, _motor_cmd_rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let mut dev = MotorDeviceSupport::new(
            Default::default(),
            Duration::from_secs(1),
            poll_cmd_tx,
            motor_cmd_tx,
            state.clone(),
        );
        let mut pulse = dev.io_intr_receiver().unwrap();
        let mut rec = crate::MotorRecord::new();
        let mut request = |id, duration| {
            let actions = DeviceActions {
                schedule_delay: Some(DelayRequest { id, duration }),
                ..Default::default()
            };
            state.lock().unwrap().hand_over(actions, Some(id));
            dev.write(&mut rec).unwrap();
        };
        let held = Arc::strong_count(&state);
        for id in 0..REQUESTS {
            request(id, Duration::from_secs(1000));
        }
        assert_eq!(
            Arc::strong_count(&state),
            held,
            "a superseded request holds the state"
        );
        request(REQUESTS, Duration::from_millis(1));
        tokio::time::timeout(fact_budget::FACT_BUDGET, pulse.recv())
            .await
            .unwrap()
            .unwrap();
        assert_eq!(state.lock().unwrap().expired_delay_id, Some(REQUESTS));
    }
}
