//! Request types for the port actor.

use std::cell::Cell;
use std::collections::HashMap;
use std::future::Future;
use std::sync::Arc;
use std::sync::atomic::{AtomicU8, AtomicU64, Ordering as AtomicOrdering};

use parking_lot::Mutex;
use std::time::SystemTime;

use epics_libcom_rs::SharedArray;

use crate::error::{AsynError, AsynResult, AsynStatus, QueueRefusal};
use crate::param::ParamValue;
use crate::port::{PortDriver, PortDriverBase};

/// A closure a request carries to the actor — [`DriverCall`] or [`PortLockCall`].
///
/// A request is `Clone`, a closure runs once: the clones share one slot and the
/// first to reach the actor takes it. A call with nothing left to run — a second
/// clone — is refused by the actor rather than silently succeeding.
pub struct OnceCall<F: ?Sized>(Arc<Mutex<Option<Box<F>>>>);

/// The closure a [`RequestOp::WithDriver`] or
/// [`RequestOp::WithDriverAfterQueue`] carries.
pub type DriverCall = OnceCall<dyn FnOnce(&mut dyn PortDriver) + Send>;

/// The closure a [`RequestOp::LockPort`] carries.
pub type PortLockCall = OnceCall<dyn FnOnce(&mut dyn PortCalls) + Send>;

impl DriverCall {
    pub fn new(f: impl FnOnce(&mut dyn PortDriver) + Send + 'static) -> Self {
        Self(Arc::new(Mutex::new(Some(Box::new(f)))))
    }
}

impl PortLockCall {
    pub fn new(f: impl FnOnce(&mut dyn PortCalls) + Send + 'static) -> Self {
        Self(Arc::new(Mutex::new(Some(Box::new(f)))))
    }
}

impl<F: ?Sized> OnceCall<F> {
    /// A call with no closure, which the actor refuses.
    pub fn spent() -> Self {
        Self(Arc::new(Mutex::new(None)))
    }

    pub(crate) fn take(&self) -> Option<Box<F>> {
        self.0.lock().take()
    }
}

impl<F: ?Sized> Clone for OnceCall<F> {
    fn clone(&self) -> Self {
        Self(self.0.clone())
    }
}

impl<F: ?Sized> std::fmt::Debug for OnceCall<F> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("OnceCall")
    }
}

/// The port as a [`RequestCell`] body sees it: each call goes straight
/// to the driver, as C's callback calls the interfaces it holds, with no
/// further `queueRequest`. The driver reads `op` and its data in place, as C
/// passes the record's own buffer, so a body keeps one op's buffer from
/// process to process. An octet read takes the buffer its op lends and
/// returns it as the read's data.
pub trait PortCalls {
    fn call(
        &mut self,
        op: &mut RequestOp,
        user: crate::user::AsynUser,
    ) -> AsynResult<RequestResult>;

    /// An octet read on the port, its bytes beside its status.
    fn octet_read(&mut self, op: OctetReadOp, user: crate::user::AsynUser) -> OctetRead {
        octet_outcome(self.call(&mut op.into_op(), user))
    }

    /// [`PortDriver::calls_back_octets`] of the port's driver.
    fn calls_back_octets(&mut self) -> bool {
        false
    }
}

/// Why a queued [`RequestCell`] left its queue without running — the three
/// ways C's `userPvt` is unlinked short of `processUser`.
#[derive(Debug)]
pub enum Unrun {
    /// C `cancelRequest` while `isQueued` (asynManager.c:1663-1668).
    Canceled,
    /// C `queueTimeoutCallback` (asynManager.c:649-703).
    TimedOut,
    /// The port refused it at dequeue, or went away with it queued.
    Refused(AsynError),
}

/// What a [`RequestCell`] runs — C `createAsynUser(processUser, timeoutUser)`,
/// fixed when the cell is made, so a queue carries nothing but the cell.
pub trait CellBody: Send + Sync + 'static {
    /// C `processUser`, on the port's thread, with the port.
    fn process(&self, port: &mut dyn PortCalls);
    /// C `timeoutUser`, or the other ways the request never ran.
    fn unrun(&self, why: Unrun);
    /// Whether C's `createAsynUser` was given a `timeoutUser`. Without one
    /// (`false`) a request on a disconnected device runs [`Self::process`]
    /// (asynManager.c:886), and a queue timeout is refused at queue time
    /// (:1592-1597), so only a cancel or a port shutdown reaches `unrun`.
    fn timeout_user(&self) -> bool {
        true
    }
    /// Runs after each `process` or `unrun` returns. The cell may already be
    /// queued again by then, from inside the callback, as C allows.
    fn done(self: Arc<Self>);
}

/// One preallocated request — C's `asynUser` and its `userPvt`, which
/// `queueRequest` links onto a port queue without allocating
/// (asynManager.c:1605-1628).
///
/// One request per cell is queued, as C's `isQueued` allows one per `asynUser`
/// (asynManager.c:1586-1590). A request leaves the queue before its callback
/// runs, so the callback may queue the cell again (:684 before :689, :895
/// before :905).
pub struct RequestCell {
    queue: Arc<CellQueue>,
    token: CancelToken,
    /// The block identity of every request this cell queues and every call its
    /// body makes — one per cell, as C's is one per `asynUser`.
    block_token: u64,
    slot: Mutex<Slot>,
    /// Signalled as [`Slot::quiet`] counts up.
    went_quiet: parking_lot::Condvar,
    body: Arc<dyn CellBody>,
}

/// The cell's request and its state, which change together.
struct Slot {
    request: CellRequest,
    state: CellState,
    /// How many times the cell's last running callback has returned.
    quiet: u64,
}

/// C's `isQueued` and `state == callbackActive`, as one state. `callbacks`
/// counts the callbacks running, each a `process` or `unrun` and its `done`:
/// one that queued the cell again can still be running when that request
/// leaves the queue too.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CellState {
    Idle,
    Queued,
    Active { callbacks: u32 },
    ActiveQueued { callbacks: u32 },
}

impl CellState {
    fn is_queued(self) -> bool {
        matches!(self, Self::Queued | Self::ActiveQueued { .. })
    }

    fn callbacks(self) -> u32 {
        match self {
            Self::Idle | Self::Queued => 0,
            Self::Active { callbacks } | Self::ActiveQueued { callbacks } => callbacks,
        }
    }

    fn runs_a_callback(self) -> bool {
        self.callbacks() != 0
    }

    /// The request leaves the queue and its callback is about to run.
    fn dequeue(&mut self) {
        *self = match *self {
            Self::Queued => Self::Active { callbacks: 1 },
            Self::ActiveQueued { callbacks } => Self::Active {
                callbacks: callbacks + 1,
            },
            idle => unreachable!("{idle:?} has no request to dequeue"),
        };
    }

    /// A callback starts without the cell leaving a queue — C `queueRequest`
    /// on a synchronous port, which tests no `isQueued` (asynManager.c:1555).
    fn enter_inline(&mut self) {
        *self = match *self {
            Self::Idle => Self::Active { callbacks: 1 },
            Self::Active { callbacks } => Self::Active {
                callbacks: callbacks + 1,
            },
            Self::Queued => Self::ActiveQueued { callbacks: 1 },
            Self::ActiveQueued { callbacks } => Self::ActiveQueued {
                callbacks: callbacks + 1,
            },
        };
    }

    /// A callback [`Self::dequeue`] started has returned.
    fn end_callback(&mut self) {
        *self = match *self {
            Self::Active { callbacks: 1 } => Self::Idle,
            Self::Active { callbacks } => Self::Active {
                callbacks: callbacks - 1,
            },
            Self::ActiveQueued { callbacks: 1 } => Self::Queued,
            Self::ActiveQueued { callbacks } => Self::ActiveQueued {
                callbacks: callbacks - 1,
            },
            idle => unreachable!("{idle:?} has no callback running"),
        };
    }
}

/// What the actor needs of a queued cell: the gate's user and its queue band
/// and order. `seq` is also the request's generation: an actor entry whose
/// `seq` is not the cell's is a request that already left, and decides nothing.
#[derive(Clone, Copy)]
pub(crate) struct CellRequest {
    pub reason: usize,
    pub addr: i32,
    pub priority: crate::port::QueuePriority,
    pub seq: u64,
}

/// What the actor may do with a dequeued cell entry — [`RequestCell::claim`].
pub(crate) enum Claim {
    /// C `callbackActive`: run it.
    Run,
    /// It left the queue and the actor reports it ([`RequestCell::leave`]).
    Left,
    /// It left and was reported, or a later request owns the cell now.
    Gone,
}

impl RequestCell {
    /// C `queueRequest` past its port gate: link the cell and signal the port
    /// thread. Refused, with C's text, only while the cell is queued
    /// (asynManager.c:1586-1590); a callback still running does not refuse it.
    pub fn queue(
        self: &Arc<Self>,
        user: &crate::user::AsynUser,
    ) -> Result<(), QueueRefusal<'static>> {
        // All of it under the lock, as C does under `asynManagerLock`: an exit
        // that finds the cell queued finds its timer and its entry too.
        let mut slot = self.lock();
        let was = slot.state;
        slot.state = match was {
            CellState::Idle => CellState::Queued,
            CellState::Active { callbacks } => CellState::ActiveQueued { callbacks },
            CellState::Queued | CellState::ActiveQueued { .. } => {
                return Err(QueueRefusal::AlreadyQueued);
            }
        };
        if user.queue_timeout.is_some() && !self.body.timeout_user() {
            slot.state = was;
            return Err(QueueRefusal::NoTimeoutUser);
        }
        let seq = crate::port_actor::next_seq();
        slot.request = CellRequest {
            reason: user.reason,
            addr: user.addr,
            priority: user.priority,
            seq,
        };
        self.token.requeue();
        // C starts the timer before it signals the port thread
        // (asynManager.c:1619-1628).
        if let Some(timeout) = user.queue_timeout {
            let at = epics_libcom_rs::runtime::time::deadline_from_now(timeout.get());
            queue_timer().arm(self, seq, at);
        }
        if self.queue.push(self, seq) {
            Ok(())
        } else {
            queue_timer().disarm(self);
            slot.state = was;
            self.token.leave_if_queued();
            Err(QueueRefusal::ShutDown)
        }
    }

    /// C `cancelRequest` (asynManager.c:1632-1692): `true` (C `wasQueued`)
    /// when the cell was still queued, which unlinks it at once, runs its body's
    /// [`Unrun::Canceled`] and `done` here — asynRecord's `special()` reports and
    /// requests its callback inline (asynRecord.c:396-404) — and tells the port
    /// thread, whose entry for it is now gone (`is_gone`).
    ///
    /// It returns once no callback of the cell runs on another thread, as C
    /// waits for `callbackDone` (:1647-1655). Unlike C it waits after removing
    /// a request too, and not for a callback of the cell this thread is in,
    /// which C waits on forever.
    pub fn cancel(&self) -> bool {
        let was_queued = self.unqueue();
        if InCallback::count(self) == 0 {
            let mut slot = self.lock();
            if slot.state.runs_a_callback() {
                let quiet = slot.quiet;
                self.went_quiet
                    .wait_while(&mut slot, |slot| slot.quiet == quiet);
            }
        }
        was_queued
    }

    /// The part of [`Self::cancel`] that waits for nothing.
    pub fn unqueue(&self) -> bool {
        let was_queued = {
            let mut slot = self.lock();
            let was_queued = slot.state.is_queued() && self.token.cancel();
            if was_queued {
                queue_timer().disarm(self);
                self.queue.unlink(self);
                slot.state.dequeue();
            }
            was_queued
        };
        if was_queued {
            self.callback(|| self.body.unrun(Unrun::Canceled));
            self.queue.poke();
        }
        was_queued
    }

    /// Whether a request of the cell waits for its turn: not one that calls
    /// back.
    pub fn is_queued(&self) -> bool {
        self.lock().state.is_queued()
    }

    /// Give back all the cell has on the port, as its drop does: a request
    /// still queued, and every block, which
    /// [`Self::unblock_process_callback`] refuses to end while a request is
    /// queued. It waits for no callback: `false` when one runs on another
    /// thread, which can still queue or block for the cell.
    pub fn give_up(&self) -> bool {
        self.unqueue();
        self.end_blocks();
        self.lock().state.callbacks() == InCallback::count(self)
    }

    fn end_blocks(&self) {
        if self.queue.blocks().lock().release(self.block_token) {
            self.queue.nudge();
        }
    }

    /// C `blockProcessCallback(pasynUser, allDevices)` (asynManager.c:1694-1725)
    /// on this cell's block identity, from any thread. The block holds once
    /// this cell's next callback returns, or the one running now.
    pub fn block_process_callback(&self, all_devices: bool) -> AsynResult<()> {
        if !self.queue.can_block {
            return Err(block_error(
                "asynManager::blockProcessCallback blockProcessCallback \
                 not supported because port is synchronous",
            ));
        }
        let slot = self.lock();
        if slot.state.is_queued() {
            return Err(block_error("asynManager::blockProcessCallback is queued"));
        }
        self.queue
            .blocks()
            .lock()
            .block(self.block_token, all_devices);
        Ok(())
    }

    /// C `unblockProcessCallback(pasynUser, allDevices)`
    /// (asynManager.c:1727-1786), from any thread — the port thread inside this
    /// cell's own callback included. Releasing the holder wakes the actor.
    pub fn unblock_process_callback(&self, all_devices: bool) -> AsynResult<()> {
        let slot = self.lock();
        let mut blocks = self.queue.blocks().lock();
        if blocks.count(self.block_token, all_devices) == 0 {
            return Err(block_error(
                "asynManager::unblockProcessCallback but not locked",
            ));
        }
        if slot.state.is_queued() {
            return Err(block_error("asynManager::unblockProcessCallback is queued"));
        }
        let dp = crate::port_actor::DpKey::of(self.queue.multi_device, slot.request.addr);
        let was_owner = blocks
            .unblock(self.block_token, dp, all_devices)
            .map_err(block_error)?;
        drop(blocks);
        drop(slot);
        if was_owner {
            self.queue.nudge();
        }
        Ok(())
    }

    /// [`CellBody::timeout_user`].
    pub(crate) fn timeout_user(&self) -> bool {
        self.body.timeout_user()
    }

    pub(crate) fn queues_on(&self, queue: &Arc<CellQueue>) -> bool {
        Arc::ptr_eq(&self.queue, queue)
    }

    /// Whether it rides C's `asynQueuePriorityConnect` queue.
    pub fn connect_queue(&self) -> bool {
        self.request().priority == crate::port::QueuePriority::Connect
    }

    /// C `isQueued`, or a callback still running.
    #[cfg(feature = "epics")]
    pub(crate) fn is_outstanding(&self) -> bool {
        self.lock().state != CellState::Idle
    }

    pub(crate) fn token(&self) -> &CancelToken {
        &self.token
    }

    pub(crate) fn request(&self) -> CellRequest {
        self.lock().request
    }

    pub(crate) fn block_token(&self) -> u64 {
        self.block_token
    }

    fn lock(&self) -> parking_lot::MutexGuard<'_, Slot> {
        self.slot.lock()
    }

    /// The port thread's dequeue of the entry queued as `seq` (C
    /// asynManager.c:894-895, and the timer cancel at :908).
    pub(crate) fn claim(&self, seq: u64) -> Claim {
        let mut slot = self.lock();
        if self.left(&slot, seq) {
            Claim::Gone
        } else if self.token.begin_running() {
            queue_timer().disarm(self);
            slot.state.dequeue();
            Claim::Run
        } else {
            Claim::Left
        }
    }

    /// On the port's thread, once [`Self::claim`] said [`Claim::Run`]; the
    /// callback lasts until [`Self::end`].
    pub(crate) fn run(&self, port: &mut dyn PortCalls) -> InCallback {
        let here = InCallback::enter(self);
        self.body.process(port);
        self.token.finish();
        here
    }

    /// The end of what [`Self::run`] began, once the work `process` left to
    /// other threads is done ([`AnswerHold`]), on whichever thread that is.
    pub(crate) fn end(&self, here: InCallback) {
        Arc::clone(&self.body).done();
        drop(here);
        let mut slot = self.lock();
        slot.state.end_callback();
        if !slot.state.runs_a_callback() {
            slot.quiet += 1;
            self.went_quiet.notify_all();
        }
    }

    /// A request [`Self::claim`] took whose port stopped before running it.
    pub(crate) fn abandon(&self, e: AsynError) {
        self.callback(|| {
            self.body.unrun(Unrun::Refused(e));
            self.token.finish();
        });
    }

    /// C `processUser` run by `queueRequest` itself, on a port without
    /// `ASYN_CANBLOCK` ([`crate::port_handle::PortHandle::queue_request`]).
    pub(crate) fn run_inline(&self, port: &mut dyn PortCalls) {
        self.lock().state.enter_inline();
        self.callback(|| self.body.process(port));
    }

    /// The actor takes the entry queued as `seq` off its queue without running
    /// it, for `e`: reported once, by whichever exit wins the token, and not at
    /// all for an entry a later request has replaced.
    pub(crate) fn leave(&self, seq: u64, e: AsynError) {
        {
            let mut slot = self.lock();
            // A later request owns the cell, or the canceller or the timer
            // reported this one.
            if self.left(&slot, seq) || !self.token.leave_if_queued() {
                return;
            }
            queue_timer().disarm(self);
            slot.state.dequeue();
        }
        let why = if matches!(e, AsynError::QueueTimeout { .. }) {
            Unrun::TimedOut
        } else {
            Unrun::Refused(e)
        };
        self.callback(|| self.body.unrun(why));
    }

    /// C `queueTimeoutCallback` (asynManager.c:649-703), on the timer thread:
    /// the request queued as `seq` leaves the queue while the port thread may be
    /// inside the driver, its timeout callback runs, and the port thread is
    /// told (:702).
    fn expire(&self, seq: u64) {
        {
            let mut slot = self.lock();
            // :657-663 `if(!puserPvt->isQueued) return;`
            if self.left(&slot, seq) || !self.token.time_out_if_queued() {
                return;
            }
            // :664-674 unlinks it and :684 clears `isQueued` before :689 calls
            // `timeoutUser`; one entry the actor already took is its to drop.
            self.queue.unlink(self);
            slot.state.dequeue();
        }
        self.callback(|| self.body.unrun(Unrun::TimedOut));
        self.queue.poke();
    }

    /// Whether the actor's entry queued as `seq` is one it can drop unseen: a
    /// later request owns the cell, or a cancel or the timer took this one.
    pub(crate) fn is_gone(&self, seq: u64) -> bool {
        self.left(&self.lock(), seq)
    }

    /// [`Self::is_gone`] under the lock.
    fn left(&self, slot: &Slot, seq: u64) -> bool {
        slot.request.seq != seq || !slot.state.is_queued()
    }

    /// One callback its caller counted in the state: `f`'s `process` or
    /// `unrun`, then `done`, which ends it as C's `processUser` ends before
    /// `callbackIdle` (asynManager.c:935-937).
    fn callback(&self, f: impl FnOnce()) {
        let here = InCallback::enter(self);
        f();
        self.end(here);
    }
}

thread_local! {
    /// The cells whose callback this thread is inside, innermost last.
    static IN_CALLBACK: std::cell::RefCell<Vec<usize>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// This thread is inside a callback of one cell until it drops.
#[must_use]
pub(crate) struct InCallback;

impl InCallback {
    pub(crate) fn enter(cell: &RequestCell) -> Self {
        IN_CALLBACK.with(|cells| cells.borrow_mut().push(Self::key(cell)));
        Self
    }

    /// How many callbacks of `cell` this thread is inside.
    fn count(cell: &RequestCell) -> u32 {
        let key = Self::key(cell);
        IN_CALLBACK.with(|cells| cells.borrow().iter().filter(|c| **c == key).count() as u32)
    }

    fn key(cell: &RequestCell) -> usize {
        std::ptr::from_ref(cell) as usize
    }
}

impl Drop for InCallback {
    fn drop(&mut self) {
        IN_CALLBACK.with(|cells| {
            cells.borrow_mut().pop();
        });
    }
}

impl Drop for RequestCell {
    /// A block this cell still counts or holds ends with it. C does not:
    /// ~AsynDriverInterface's cancelRequest (AsynDriverInterface.cc:308)
    /// leaves the counts (asynManager.c:1632-1690), its disconnect refuses
    /// while `blockProcessCallback is active` (:1377-1380) and its
    /// freeAsynUser (AsynDriverInterface.cc:315-316) fails with it
    /// (:1245-1246), so the asynUser leaks and the port stays blocked for
    /// good, a `streamReload` included. That defect is not copied.
    fn drop(&mut self) {
        self.end_blocks();
        self.queue.unregister();
    }
}

impl std::fmt::Debug for RequestCell {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("RequestCell")
    }
}

fn block_error(message: &str) -> AsynError {
    AsynError::Status {
        status: AsynStatus::Error,
        message: message.into(),
    }
}

/// A port's queue of [`RequestCell`]s as the queueing side sees it: a push
/// into capacity every registered cell reserved, and a wake of the actor —
/// C's `ellAdd` and `epicsEventSignal(notifyPortThread)`
/// (asynManager.c:1615, :1628).
#[derive(Default)]
pub(crate) struct CellQueue {
    inner: Mutex<CellQueueInner>,
    wake: tokio::sync::Notify,
    /// A request left the queue on someone else's clock — the timer's or a
    /// waiter's — and the actor still holds its entry.
    left: std::sync::atomic::AtomicBool,
    /// The port's block state, under the lock C keeps it under
    /// (`asynManagerLock`), so a block is counted and released from any
    /// thread.
    blocks: crate::port_actor::Blocks,
    /// `ASYN_CANBLOCK`: C refuses a block on a synchronous port (:1708-1713).
    can_block: bool,
    multi_device: bool,
}

#[derive(Default)]
struct CellQueueInner {
    /// Each entry with the `seq` it was queued as.
    cells: std::collections::VecDeque<(Arc<RequestCell>, u64)>,
    registered: usize,
    closed: bool,
}

impl CellQueue {
    pub(crate) fn for_port(can_block: bool, multi_device: bool) -> Self {
        Self {
            can_block,
            multi_device,
            ..Self::default()
        }
    }

    pub(crate) fn blocks(&self) -> &crate::port_actor::Blocks {
        &self.blocks
    }

    /// A cell for this queue. Each cell reserves its own slot, so queueing one
    /// never grows the queue.
    pub(crate) fn new_cell(self: &Arc<Self>, body: Arc<dyn CellBody>) -> Arc<RequestCell> {
        {
            let mut inner = self.inner.lock();
            inner.registered += 1;
            let spare = inner.registered - inner.cells.len();
            inner.cells.reserve(spare);
        }
        queue_timer().register();
        Arc::new(RequestCell {
            queue: Arc::clone(self),
            token: CancelToken::new(),
            block_token: crate::user::next_block_token(),
            slot: Mutex::new(Slot {
                request: CellRequest {
                    reason: 0,
                    addr: -1,
                    priority: crate::port::QueuePriority::default(),
                    seq: 0,
                },
                state: CellState::Idle,
                quiet: 0,
            }),
            went_quiet: parking_lot::Condvar::new(),
            body,
        })
    }

    fn unregister(&self) {
        let mut inner = self.inner.lock();
        inner.registered -= 1;
        drop(inner);
        queue_timer().unregister();
    }

    fn push(&self, cell: &Arc<RequestCell>, seq: u64) -> bool {
        {
            let mut inner = self.inner.lock();
            if inner.closed {
                return false;
            }
            inner.cells.push_back((Arc::clone(cell), seq));
        }
        self.wake.notify_one();
        true
    }

    fn unlink(&self, cell: &RequestCell) {
        let mut inner = self.inner.lock();
        inner
            .cells
            .retain(|(queued, _)| !std::ptr::eq(Arc::as_ptr(queued), cell));
    }

    pub(crate) fn pop(&self) -> Option<(Arc<RequestCell>, u64)> {
        self.inner.lock().cells.pop_front()
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.inner.lock().cells.is_empty()
    }

    /// Wake the actor with nothing queued — for a store it owes announces for.
    pub(crate) fn nudge(&self) {
        self.wake.notify_one();
    }

    /// Resolves at the next push or poke since the last wait.
    pub(crate) async fn pushed(&self) {
        self.wake.notified().await
    }

    /// C `queueTimeoutCallback`'s `epicsEventSignal(pport->notifyPortThread)`
    /// (asynManager.c:702): a request left the queue off the port thread.
    pub(crate) fn poke(&self) {
        self.left.store(true, std::sync::atomic::Ordering::Release);
        self.wake.notify_one();
    }

    /// Whether a request left since the last call.
    pub(crate) fn take_left(&self) -> bool {
        self.left.swap(false, std::sync::atomic::Ordering::AcqRel)
    }

    /// The actor is gone: refuse what is queued and everything queued later.
    pub(crate) fn close(&self) {
        let cells = {
            let mut inner = self.inner.lock();
            inner.closed = true;
            std::mem::take(&mut inner.cells)
        };
        for (cell, seq) in cells {
            cell.leave(
                seq,
                AsynError::QueueRefused {
                    status: AsynStatus::Error,
                    message: "port shut down before the request ran".into(),
                },
            );
        }
    }
}

/// C `pasynBase->timerQueue` (asynManager.c:501-502): the one queue whose
/// thread fires every queued [`RequestCell`]'s queue-wait timer, so a request
/// times out while its port's thread is inside the driver.
///
/// Each cell holds one slot from creation on, as C's `userPvt` holds its
/// `epicsTimer` (:1189-1190), so arming one never allocates.
struct QueueTimer {
    slots: epics_libcom_rs::runtime::sync::PriorityInheritanceMutex<TimerSlots>,
    wake: epics_libcom_rs::runtime::sync::Event,
}

#[derive(Default)]
struct TimerSlots {
    armed: Vec<Armed>,
    registered: usize,
    /// The deadline the thread is parked until, while it is parked on one: an
    /// arm at or after it needs no wake.
    parked_until: Option<std::time::Instant>,
}

struct Armed {
    at: std::time::Instant,
    seq: u64,
    cell: Arc<RequestCell>,
}

/// Holds the queue timer's lock on another thread for `hold`, returning once
/// it is held: an arm in that window waits on the lock.
#[cfg(all(test, feature = "epics"))]
pub(crate) fn hold_queue_timer_for_test(hold: std::time::Duration) -> std::thread::JoinHandle<()> {
    let (held_tx, held_rx) = std::sync::mpsc::channel();
    let holder = std::thread::spawn(move || {
        let _slots = queue_timer().slots.lock();
        held_tx.send(()).unwrap();
        std::thread::sleep(hold);
    });
    held_rx.recv().unwrap();
    holder
}

fn queue_timer() -> &'static QueueTimer {
    static TIMER: std::sync::OnceLock<QueueTimer> = std::sync::OnceLock::new();
    TIMER.get_or_init(|| {
        use epics_libcom_rs::runtime::task::{MandatoryThread, StackSizeClass, ThreadPriority};
        // C: `epicsTimerQueueAllocate(1, epicsThreadPriorityScanLow)`. The
        // thread blocks in `get_or_init` until this returns.
        MandatoryThread::new(
            "asynTimerQueue",
            ThreadPriority::ScanLow,
            StackSizeClass::Medium,
        )
        .spawn(|| queue_timer().run());
        QueueTimer {
            slots: epics_libcom_rs::runtime::sync::PriorityInheritanceMutex::new(
                TimerSlots::default(),
                epics_libcom_rs::runtime::sync::CMutex::TimerQueue,
            ),
            wake: epics_libcom_rs::runtime::sync::Event::new(),
        }
    })
}

impl QueueTimer {
    fn register(&self) {
        let mut slots = self.slots.lock();
        slots.registered += 1;
        let spare = slots.registered - slots.armed.len();
        slots.armed.reserve(spare);
    }

    fn unregister(&self) {
        self.slots.lock().registered -= 1;
    }

    /// C `epicsTimerStartDelay`: one timer per cell, so a re-arm replaces it.
    fn arm(&self, cell: &Arc<RequestCell>, seq: u64, at: std::time::Instant) {
        let wake = {
            let mut slots = self.slots.lock();
            let entry = Armed {
                at,
                seq,
                cell: Arc::clone(cell),
            };
            match slots.armed.iter_mut().find(|a| Arc::ptr_eq(&a.cell, cell)) {
                Some(slot) => *slot = entry,
                None => slots.armed.push(entry),
            }
            slots.parked_until.is_none_or(|parked| at < parked)
        };
        if wake {
            self.wake.signal();
        }
    }

    /// C `epicsTimerCancel`.
    fn disarm(&self, cell: &RequestCell) {
        let gone = {
            let mut slots = self.slots.lock();
            let at = slots
                .armed
                .iter()
                .position(|a| std::ptr::eq(Arc::as_ptr(&a.cell), cell));
            at.map(|at| slots.armed.swap_remove(at))
        };
        // The cell's last reference may be this one; it drops unlocked.
        drop(gone);
    }

    fn run(&self) {
        let waiter = self.wake.waiter();
        loop {
            let now = std::time::Instant::now();
            let (due, earliest) = {
                let mut slots = self.slots.lock();
                match slots.armed.iter().position(|a| a.at <= now) {
                    Some(at) => (Some(slots.armed.swap_remove(at)), None),
                    None => {
                        let earliest = slots.armed.iter().map(|a| a.at).min();
                        slots.parked_until = earliest;
                        (None, earliest)
                    }
                }
            };
            if let Some(due) = due {
                due.cell.expire(due.seq);
                continue;
            }
            let nearer = || {
                let slots = self.slots.lock();
                slots.armed.iter().map(|a| a.at).min() != earliest
            };
            match earliest {
                Some(at) => {
                    waiter.wait_until_deadline(at, nearer);
                }
                None => waiter.wait_until(nearer),
            }
            self.slots.lock().parked_until = None;
        }
    }
}

/// Which params the port's writes have set, for a thread that decides its own
/// sets under a lock the writes take too and hands them over after it. C
/// holds the port lock across both, so the set of the later section is the
/// one that stays; here a write can come between, and an [`AsOf`] set from
/// before it is dropped where the port would store it. Written on the port's
/// thread only: of sets still in its queue, each is to reach the clients.
#[derive(Debug, Default)]
pub struct ParamWrites {
    writes: Mutex<Writes>,
    /// The latest section that recorded a write, stored with `writes` held.
    latest: AtomicU64,
}

#[derive(Debug, Default)]
struct Writes {
    /// Sections dated so far.
    count: u64,
    /// `(reason, addr)` to the section of the last write that set it.
    written: HashMap<(usize, i32), u64>,
}

impl ParamWrites {
    /// The date of the locked section the caller is in, later than every date
    /// before.
    pub fn as_of(self: &Arc<Self>) -> AsOf {
        let mut writes = self.writes.lock();
        writes.count += 1;
        AsOf {
            at: writes.count,
            recorded: false,
            writes: Arc::clone(self),
        }
    }
}

/// When a set was decided, against the writes of its [`ParamWrites`].
#[derive(Debug, Clone)]
pub struct AsOf {
    writes: Arc<ParamWrites>,
    at: u64,
    recorded: bool,
}

impl AsOf {
    /// Which of its [`ParamWrites`]' sections it is, counted up from 1.
    pub fn section(&self) -> u64 {
        self.at
    }

    /// The same date for sets that are writes themselves: the port records
    /// each as it stores it.
    pub fn recorded(self) -> Self {
        Self {
            recorded: true,
            ..self
        }
    }

    /// Whether the port, which asks as it comes to a set of this date, stores
    /// it.
    pub fn stores(&self, reason: usize, addr: i32) -> bool {
        let stands = self.stands(reason, addr);
        if stands && self.recorded {
            self.record_write([(reason, addr)]);
        }
        stands
    }

    /// A write set `params`, `(reason, addr)` each, in this section.
    pub fn record_write(&self, params: impl IntoIterator<Item = (usize, i32)>) {
        let ParamWrites { writes, latest } = &*self.writes;
        let mut writes = writes.lock();
        latest.fetch_max(self.at, AtomicOrdering::Release);
        for param in params {
            let last = writes.written.entry(param).or_default();
            *last = self.at.max(*last);
        }
    }

    /// Whether no write has set the param since.
    pub fn stands(&self, reason: usize, addr: i32) -> bool {
        let ParamWrites { writes, latest } = &*self.writes;
        let since = |last: &u64| *last > self.at;
        !since(&latest.load(AtomicOrdering::Acquire))
            || !writes
                .lock()
                .written
                .get(&(reason, addr))
                .is_some_and(since)
    }
}

/// A param value to set directly in the store (no writeInt32/on_param_change).
/// Mirrors C ADCore's setIntegerParam/setDoubleParam.
///
/// The value is a [`ParamValue`], not one variant per type: this carrier used to
/// enumerate its own subset of the parameter types (Int32/Float64/Octet/
/// Int32Array/Float64Array/UInt32Digital), so a driver thread pushing any other
/// supported type — `Int64`, `Int8Array`, `Int16Array`, `Int64Array`,
/// `Float32Array`, `Enum`, `GenericPointer` — simply had no variant to put it in.
/// Carrying the store's own value type means the two type sets cannot drift
/// apart again: the actor applies it through the single `ParamList::set_value`
/// dispatch, whose exhaustive match makes a new `ParamValue` variant a compile
/// error rather than an update that never arrives.
#[derive(Debug, Clone)]
pub enum ParamSetValue {
    /// Set a parameter of any type (C `setIntegerParam` / `setDoubleParam` /
    /// `setStringParam` …).
    Value {
        reason: usize,
        addr: i32,
        value: ParamValue,
    },
    /// [`Self::Value`], dropped if a write has set the param since `as_of`.
    ValueAsOf {
        reason: usize,
        addr: i32,
        value: ParamValue,
        as_of: AsOf,
    },
    /// asynUInt32Digital masked set — C `setUIntDigitalParam(reason, value,
    /// mask, interruptMask)`, whose write mask and forced-callback mask a plain
    /// [`Self::Value`] has no room for.
    UInt32Digital {
        reason: usize,
        addr: i32,
        value: u32,
        mask: u32,
        /// Bits to force into the I/O Intr callback mask even when the
        /// stored value is unchanged (C `setUIntDigitalParam(..,
        /// interruptMask)`); `0` for a plain value set.
        interrupt_mask: u32,
    },
    /// C `setParamStatus` from a background thread — the alarm-push half of
    /// the C pattern `lock(); setParamStatus(..); callParamCallbacks();
    /// unlock()`. The value is untouched; a status transition alone marks
    /// the param changed so the flush delivers it (paramVal.cpp:71-78), and
    /// the devEpics fill-in maps a non-Success `status` to the EPICS alarm
    /// (asynDisconnected → COMM/INVALID) while the alarm pair is 0
    /// (asynEpicsUtils.c:238-265).
    Status {
        reason: usize,
        addr: i32,
        status: AsynStatus,
    },
    /// C `setParamAlarmStatus` (paramVal.cpp:84-91).
    AlarmStatus {
        reason: usize,
        addr: i32,
        alarm_status: u16,
    },
    /// C `setParamAlarmSeverity` (paramVal.cpp:97-104).
    AlarmSeverity {
        reason: usize,
        addr: i32,
        alarm_severity: u16,
    },
    /// C `doCallbacksXxxArray` ([`PortDriverBase::do_callbacks_array`]),
    /// posted where it stands in the batch and stored in no list.
    ///
    /// [`PortDriverBase::do_callbacks_array`]: crate::port::PortDriverBase::do_callbacks_array
    Array {
        reason: usize,
        addr: i32,
        value: ParamValue,
    },
    /// [`Self::Array`], dropped if a write has set the param since `as_of`.
    ArrayAsOf {
        reason: usize,
        addr: i32,
        value: ParamValue,
        as_of: AsOf,
    },
    /// C `callParamCallbacks(addr)` where it stands in the batch.
    Callbacks { addr: i32 },
}

impl ParamSetValue {
    /// Set `reason` at `addr` to `value` — any parameter type.
    pub fn new(reason: usize, addr: i32, value: ParamValue) -> Self {
        Self::Value {
            reason,
            addr,
            value,
        }
    }

    /// C `setUIntDigitalParam`: store `value & mask`, and force `interrupt_mask`
    /// bits into the callback mask even when the stored value is unchanged.
    pub fn uint32_digital(
        reason: usize,
        addr: i32,
        value: u32,
        mask: u32,
        interrupt_mask: u32,
    ) -> Self {
        Self::UInt32Digital {
            reason,
            addr,
            value,
            mask,
            interrupt_mask,
        }
    }

    /// C `setParamStatus(list, index, status)`: the transport status alone,
    /// value untouched.
    pub fn status(reason: usize, addr: i32, status: AsynStatus) -> Self {
        Self::Status {
            reason,
            addr,
            status,
        }
    }

    /// C `setParamAlarmStatus(list, index, alarmStatus)`.
    pub fn alarm_status(reason: usize, addr: i32, alarm_status: u16) -> Self {
        Self::AlarmStatus {
            reason,
            addr,
            alarm_status,
        }
    }

    /// C `setParamAlarmSeverity(list, index, alarmSeverity)`.
    pub fn alarm_severity(reason: usize, addr: i32, alarm_severity: u16) -> Self {
        Self::AlarmSeverity {
            reason,
            addr,
            alarm_severity,
        }
    }

    /// C `doCallbacksXxxArray(value, reason, addr)`.
    pub fn array(reason: usize, addr: i32, value: ParamValue) -> Self {
        Self::Array {
            reason,
            addr,
            value,
        }
    }

    /// C `callParamCallbacks(addr)`.
    pub fn callbacks(addr: i32) -> Self {
        Self::Callbacks { addr }
    }

    /// The address this entry names.
    pub fn addr(&self) -> i32 {
        match self {
            Self::Value { addr, .. }
            | Self::ValueAsOf { addr, .. }
            | Self::UInt32Digital { addr, .. }
            | Self::Status { addr, .. }
            | Self::AlarmStatus { addr, .. }
            | Self::AlarmSeverity { addr, .. }
            | Self::Array { addr, .. }
            | Self::ArrayAsOf { addr, .. }
            | Self::Callbacks { addr } => *addr,
        }
    }

    /// The address list this entry marks changed — the list a later
    /// `callParamCallbacks` has to consume for it to reach a record. An
    /// [`Self::Array`] or [`Self::Callbacks`] posts where it stands and marks
    /// none.
    pub fn list(&self) -> Option<i32> {
        match self {
            Self::Value { addr, .. }
            | Self::ValueAsOf { addr, .. }
            | Self::UInt32Digital { addr, .. }
            | Self::Status { addr, .. }
            | Self::AlarmStatus { addr, .. }
            | Self::AlarmSeverity { addr, .. } => Some(*addr),
            Self::Array { .. } | Self::ArrayAsOf { .. } | Self::Callbacks { .. } => None,
        }
    }
}

/// The octet read ops' proof of origin: only asyn-rs builds one, so an octet
/// read reaches a port only through [`OctetReadOp`] and the entry points that
/// answer it with an [`OctetRead`]. A generic `submit` replies with
/// `AsynResult<RequestResult>`, where a `?` on a timeout would drop the bytes C
/// hands back beside it.
///
/// It also carries the caller's read buffer, which the port reads into in
/// place, as C passes the record's own buffer, and returns as the read's data.
/// The buffer is scratch the read zeroes, so a clone lends none.
pub struct ReadEntry(Vec<u8>);

impl Clone for ReadEntry {
    fn clone(&self) -> Self {
        Self::new()
    }
}

impl ReadEntry {
    pub(crate) fn new() -> Self {
        Self(Vec::new())
    }

    /// An entry lending `buf`, whatever its contents, to the read.
    #[cfg(feature = "epics")]
    pub(crate) fn with(buf: Vec<u8>) -> Self {
        Self(buf)
    }

    pub(crate) fn take(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.0)
    }
}

impl std::fmt::Debug for ReadEntry {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("ReadEntry")
    }
}

/// An octet read as a caller asks for it — C `asynOctet::read`, asynRecord's
/// binary read, and `asynOctetSyncIO::writeRead`.
#[derive(Debug, Clone)]
pub enum OctetReadOp {
    Read {
        buf_size: usize,
    },
    /// See [`RequestOp::OctetReadBinary`].
    ReadBinary {
        buf_size: usize,
    },
    /// `asynOctetSyncIO::writeRead`: flush, write, read, as one request
    /// ([`RequestOp::OctetWriteRead`] with `flush`).
    WriteRead {
        data: Vec<u8>,
        buf_size: usize,
    },
}

impl OctetReadOp {
    /// Crate-only: a submitted octet read op is answered only through
    /// [`octet_outcome`].
    pub(crate) fn into_op(self) -> RequestOp {
        let entry = ReadEntry::new();
        match self {
            OctetReadOp::Read { buf_size } => RequestOp::OctetRead { buf_size, entry },
            OctetReadOp::ReadBinary { buf_size } => RequestOp::OctetReadBinary { buf_size, entry },
            OctetReadOp::WriteRead { data, buf_size } => RequestOp::OctetWriteRead {
                data,
                buf_size,
                flush: true,
                entry,
            },
        }
    }
}

/// C `asynOctet::read`'s whole outcome: the bytes and the eom reason it writes
/// out, and the status it returns beside them. C gives `*nbytesTransferred`
/// whatever the status (asynInterposeEos.c:255-257) and drivers publish those
/// bytes on a timeout (mar345.cpp:262-268), so the bytes come only out of
/// [`Self::into_parts`], next to the status.
#[must_use = "an octet read hands back its bytes even when it fails"]
#[derive(Debug)]
pub struct OctetRead {
    data: Vec<u8>,
    eom: crate::interpose::EomReason,
    taken_back: usize,
    status: AsynResult<()>,
}

impl OctetRead {
    pub fn new(data: Vec<u8>, eom: crate::interpose::EomReason, status: AsynResult<()>) -> Self {
        Self {
            data,
            eom,
            taken_back: 0,
            status,
        }
    }

    /// A read that moved nothing: it never ran, or failed before the read.
    pub fn failed(e: AsynError) -> Self {
        Self::new(Vec::new(), crate::interpose::EomReason::empty(), Err(e))
    }

    /// The chain's outcome, `buf` cut to the bytes it transferred.
    pub(crate) fn from_chain(mut buf: Vec<u8>, r: crate::interpose::OctetReadResult) -> Self {
        buf.truncate(r.nbytes_transferred);
        Self {
            data: buf,
            eom: r.eom_reason,
            taken_back: r.taken_back,
            status: r.status,
        }
    }

    pub(crate) fn data(&self) -> &[u8] {
        &self.data
    }

    pub fn status(&self) -> &AsynResult<()> {
        &self.status
    }

    /// The bytes and the status, together.
    pub fn into_parts(self) -> (Vec<u8>, AsynResult<()>) {
        (self.data, self.status)
    }

    pub fn eom(&self) -> crate::interpose::EomReason {
        self.eom
    }

    /// Whether this read took something out of the port. The next would give
    /// the same after one that did not. Without a word of the driver it is C's
    /// rule, the count.
    pub fn took_input(&self) -> bool {
        use crate::interpose::EomReason;
        self.eom.contains(EomReason::TOOK_EMPTY)
            || !(self.data.is_empty() || self.eom.contains(EomReason::LEFT_IN_PORT))
    }

    /// See [`crate::interpose::OctetReadResult::taken_back`].
    pub fn taken_back(&self) -> usize {
        self.taken_back
    }

    /// C `*nbytesTransferred`, before [`Self::taken_back`].
    pub fn nbytes_transferred(&self) -> usize {
        self.data.len()
    }

    /// This read, failed with `e` — the bytes, eom and take-back it made kept.
    pub(crate) fn failing(mut self, e: AsynError) -> Self {
        self.status = Err(e);
        self
    }

    /// Tag a failure with the octet step it came from.
    pub(crate) fn in_octet_step(mut self, step: crate::error::OctetStep) -> Self {
        self.status = self.status.map_err(|e| e.in_octet_step(step));
        self
    }
}

/// The [`OctetRead`] a submitted octet read op answered: the actor's, or an
/// empty failure for a request that never reached the read. Only devAsynOctet's
/// unflushed write-read skips the read (on a short write), and it reads the
/// result itself.
pub(crate) fn octet_outcome(ran: AsynResult<RequestResult>) -> OctetRead {
    match ran {
        Ok(RequestResult {
            octet: Some(read), ..
        }) => read,
        Ok(_) => OctetRead::failed(AsynError::Status {
            status: AsynStatus::Error,
            message: "octet request made no read".into(),
        }),
        Err(e) => OctetRead::failed(e),
    }
}

/// Operation the worker thread will dispatch to the port driver.
///
/// A byte tag: a niche in a field (`updates`' capacity, once a smaller
/// `seq` left the gate's tag too narrow) costs every match on the op two
/// more instructions.
#[derive(Debug, Clone)]
#[repr(u8)]
pub enum RequestOp {
    OctetWrite {
        data: Vec<u8>,
    },
    OctetRead {
        buf_size: usize,
        entry: ReadEntry,
    },
    OctetWriteRead {
        /// Whether to drain the driver's input buffer before the write.
        /// `true` = `asynOctetSyncIO::writeRead` (flush → write → read), the
        /// StreamDevice/asynRecord pattern that discards stale warm-line bytes.
        /// `false` = `devAsynOctet` raw write-then-read (no flush) — the
        /// command-response dset (`callbackSiCmdResponse`) returns whatever the
        /// device sends, including bytes already in the buffer.
        ///
        /// First, beside the byte tag: after the two `Vec`s it would pad the
        /// op past 64 bytes.
        flush: bool,
        data: Vec<u8>,
        buf_size: usize,
        entry: ReadEntry,
    },
    /// Binary octet write: writes `data` raw with the driver's output EOS
    /// temporarily suppressed. C parity: asynRecord binary output
    /// (`asynRecord.c:1528-1541`) saves the current output EOS, sets it to
    /// NULL for the write, and restores it. The actor performs the
    /// save/clear/restore atomically under its serial ownership so the EOS
    /// is restored on every exit path.
    OctetWriteBinary {
        data: Vec<u8>,
    },
    /// Binary octet read: reads with the driver's input EOS temporarily
    /// suppressed. C parity: asynRecord binary input
    /// (`asynRecord.c:1564-1577`) saves the current input EOS, sets it to
    /// NULL for the read, and restores it. The actor brackets the read so
    /// the EOS is restored on every exit path.
    OctetReadBinary {
        buf_size: usize,
        entry: ReadEntry,
    },
    Int32Write {
        value: i32,
    },
    Int32Read,
    Int64Write {
        value: i64,
    },
    Int64Read,
    Float64Write {
        value: f64,
    },
    Float64Read,
    UInt32DigitalWrite {
        value: u32,
        mask: u32,
    },
    UInt32DigitalRead {
        mask: u32,
    },
    Flush,
    /// A queued request that performs no transfer — C `asynCallbackProcess`
    /// (asynRecord.c:808-831) reached with `tmod == asynTMOD_NoIO` and no
    /// pending UCMD/ACMD: it resets ERRS, sets the user's timeout, and calls
    /// nothing.
    ///
    /// The point is the queue entry itself. `process()` queues without consulting
    /// TMOD (`:342-353`), so a NoI/O cycle still wakes the port thread — as
    /// the reconnect-nudge idiom pokes auto-connect — and still meets the queue
    /// gate, so a disconnected port answers it with the refusal the record turns
    /// into ERRS and STATE/MINOR.
    NoIo,
    /// Connect to the port (bypass enabled/connected checks).
    Connect,
    /// Disconnect from the port (bypass enabled/connected checks).
    Disconnect,
    /// Permanently shut down a `ASYN_DESTRUCTIBLE` port. C parity:
    /// `asynManager.c::shutdownPort` (lines 2251-2308). Marks the
    /// port defunct so every subsequent request short-circuits;
    /// idempotent; broadcasts `AsynException::Shutdown`.
    ShutdownPort,
    /// Connect a specific device address (multi-device ports).
    ConnectAddr,
    /// Disconnect a specific device address (multi-device ports).
    DisconnectAddr,
    /// Bind a user to the device its addr names — the port-side half of C
    /// `pasynManager->connectDevice` (asynManager.c:1349-1352), which is
    /// `locateDevice(pport, addr, TRUE)`: on an `ASYN_MULTIDEVICE` port the
    /// device's dpCommon is created at connect time, so it exists for
    /// `asynReport`'s `nDevices` count and per-device block before anything
    /// I/Os on it. A direct manager call under `asynManagerLock`: no queue,
    /// no enabled/connected gate.
    ConnectUser,
    /// Enable / disable — C `pasynManager->enable(pasynUser, enable)`
    /// (`asynManager.c::enable` :2224-2251, fired by asynRecord `ENBL` writes
    /// at `asynRecord.c:484-486`).
    ///
    /// One op for both scopes, as C has one call: `findDpCommon(puserPvt)`
    /// (:538-545) hands `enable` the DEVICE's `dpCommon` when the port is
    /// multi-device and the user names an address, the PORT's otherwise. The
    /// addr rides on the request's own [`crate::user::AsynUser`], so the
    /// resolution happens once, at the owner.
    SetEnable {
        yes: bool,
    },
    /// C `pasynManager->exceptionDisconnect(pasynUser)` (asynManager.c:2165-2190):
    /// mark the user's `dpCommon` down and announce it, without calling the
    /// driver's `disconnect`. A layered driver calls it on its own port when the
    /// port under it drops (drvLove.c:663-687).
    ExceptionDisconnect,
    /// C `pasynManager->exceptionConnect(pasynUser)` (asynManager.c:2142-2163):
    /// mark the user's `dpCommon` up and announce it, without calling the
    /// driver's `connect`.
    ExceptionConnect,
    /// Enable / disable auto-connect — C
    /// `pasynManager->autoConnect(pasynUser, autoConnect)`
    /// (`asynManager.c::autoConnectAsyn` :2312-2329, fired by asynRecord `AUCT`
    /// writes at `asynRecord.c:481-482`). `asynExceptionAutoConnect` is emitted
    /// unconditionally on every call. Same one-op-two-scopes resolution as
    /// [`RequestOp::SetEnable`].
    SetAutoConnect {
        yes: bool,
    },
    /// Query int32 bounds (low, high).
    GetBoundsInt32,
    /// Query int64 bounds (low, high).
    GetBoundsInt64,
    /// Query whether the port is currently enabled. C parity:
    /// `pasynManager->isEnabled` (`asynManager.c`).
    GetEnable,
    /// Query whether auto-connect is enabled for the port. C parity:
    /// `pasynManager->isAutoConnect` (`asynManager.c`).
    GetAutoConnect,
    /// C `pasynManager->blockProcessCallback(pasynUser, allDevices)`
    /// (asynManager.c:1694-1725). `all_devices` is C's own argument, and it
    /// picks which of the **two** holders this block takes: the port-wide
    /// `pport->pblockProcessHolder`, or the `pblockProcessHolder` of the one
    /// `dpCommon` the user's own `addr` resolves to (`findDpCommon`, :1766).
    /// devGpib takes the device form for an SRQ transaction
    /// (devSupportGpib.c:1216), which must not stall the port's other
    /// addresses.
    BlockProcess {
        all_devices: bool,
    },
    /// C `pasynManager->unblockProcessCallback(pasynUser, allDevices)`
    /// (asynManager.c:1727-1776) — releases the holder at the same scope.
    UnblockProcess {
        all_devices: bool,
    },
    /// Resolve a record's bind request to a parameter reason index. Carries the
    /// full [`DrvUserRequest`](crate::port::DrvUserRequest) — drvInfo, asyn `addr`, and the record's asyn
    /// interface — so an on-demand driver can create the parameter with the type
    /// the record will read it as.
    DrvUserCreate(crate::port::DrvUserRequest),
    /// Read an enum value (index + string choices).
    EnumRead,
    /// Write an enum index.
    EnumWrite {
        index: usize,
    },
    /// Read an i32 array.
    Int32ArrayRead {
        /// The caller's buffer, read in place as C passes the record's
        /// `bptr` (devAsynXXXArray.cpp:352): the driver sees its contents.
        buf: SharedArray<i32>,
        max_elements: usize,
    },
    /// Write an i32 array.
    Int32ArrayWrite {
        data: Vec<i32>,
    },
    /// Read an f64 array.
    Float64ArrayRead {
        /// The caller's buffer, read in place as C passes the record's
        /// `bptr` (devAsynXXXArray.cpp:352): the driver sees its contents.
        buf: SharedArray<f64>,
        max_elements: usize,
    },
    /// Write an f64 array.
    Float64ArrayWrite {
        data: Vec<f64>,
    },
    /// Read an i8 array.
    Int8ArrayRead {
        /// The caller's buffer, read in place as C passes the record's
        /// `bptr` (devAsynXXXArray.cpp:352): the driver sees its contents.
        buf: SharedArray<i8>,
        max_elements: usize,
    },
    /// Write an i8 array.
    Int8ArrayWrite {
        data: Vec<i8>,
    },
    /// Read an i16 array.
    Int16ArrayRead {
        /// The caller's buffer, read in place as C passes the record's
        /// `bptr` (devAsynXXXArray.cpp:352): the driver sees its contents.
        buf: SharedArray<i16>,
        max_elements: usize,
    },
    /// Write an i16 array.
    Int16ArrayWrite {
        data: Vec<i16>,
    },
    /// Read an i64 array.
    Int64ArrayRead {
        /// The caller's buffer, read in place as C passes the record's
        /// `bptr` (devAsynXXXArray.cpp:352): the driver sees its contents.
        buf: SharedArray<i64>,
        max_elements: usize,
    },
    /// Write an i64 array.
    Int64ArrayWrite {
        data: Vec<i64>,
    },
    /// Read an f32 array.
    Float32ArrayRead {
        /// The caller's buffer, read in place as C passes the record's
        /// `bptr` (devAsynXXXArray.cpp:352): the driver sees its contents.
        buf: SharedArray<f32>,
        max_elements: usize,
    },
    /// Write an f32 array.
    Float32ArrayWrite {
        data: Vec<f32>,
    },
    /// Set params directly in the store (like C setIntegerParam/setDoubleParam)
    /// and then fire interrupt notifications (callParamCallbacks).
    /// Does NOT trigger writeInt32/on_param_change — avoids re-entrancy.
    CallParamCallbacks {
        addr: i32,
        /// Param updates to apply before firing callbacks.
        /// Empty = just fire callbacks for previously changed params.
        updates: Vec<ParamSetValue>,
        /// C `setTimeStamp` ahead of the sets, as NDPluginDriver's
        /// `beginProcessCallbacks` stamps the port with the frame's epicsTS
        /// (NDPluginDriver.cpp:232); `None` keeps the port's timestamp.
        time_stamp: Option<std::time::SystemTime>,
        /// `Some`: the callbacks wait for the end of a section of the
        /// caller's that follows the sets; `None` fires them at once.
        gate: Option<SectionCallbacks>,
    },
    /// C `setIntegerParam`/`setDoubleParam` alone: the values land in the
    /// store and are marked changed, and only a later `CallParamCallbacks`
    /// on their list posts them (asynPortDriver.cpp:1785-1794).
    SetParams {
        updates: Vec<ParamSetValue>,
    },
    /// Get a port/driver option by key.
    GetOption {
        key: String,
    },
    /// Set a port/driver option by key.
    SetOption {
        key: String,
        value: String,
    },
    /// Print a driver report (matches C `asynManager->report` /
    /// iocsh `asynReport`). The actor calls
    /// [`crate::port::PortDriver::report`] which writes to stderr
    /// at the requested verbosity. Carried by the actor so the
    /// driver is observed from its own thread (consistent with C
    /// asyn's `pport->lock` invariant for `report`).
    Report {
        level: i32,
        /// C's `synchronousLock` try-lock (asynManager.c:1053). `PortHandle`
        /// stamps it as the request is sent; a caller's value is replaced.
        sync_locked: bool,
    },
    /// Run caller code against the driver from the actor — what C driver
    /// threads do between `lock()` and `unlock()` (asynPortDriver.cpp:3858).
    /// Built by [`crate::port_handle::PortHandle::with_driver`].
    WithDriver(DriverCall),
    /// [`Self::WithDriver`] run behind every request queued before it rather
    /// than ahead of them: on an `ASYN_CANBLOCK` port it takes its place in the
    /// Low band, and is otherwise the same direct call — no gate, no block
    /// holder, never parked. It is C `callbackThread::run`'s sweep at the
    /// interrupt edge (asynPortDriver.cpp:923-937), which finds the `PINI`
    /// writes already run.
    WithDriverAfterQueue(DriverCall),
    /// C `pasynManager->lockPort` … `unlockPort` (asynManager.c:1778-1808): the
    /// closure calls the port's interfaces with no `queueRequest`, so neither
    /// the enabled nor the connected check runs and no autoconnect is tried —
    /// a down link answers with the driver's own error. Only a shut-down port
    /// refuses. Built by [`crate::port_handle::PortHandle::lock_port_blocking`].
    LockPort(PortLockCall),
    /// A preallocated request the port thread runs — C `queueRequest` of a
    /// user that carries its own callbacks; see [`RequestCell`].
    Cell(Arc<RequestCell>),
    /// The same cell on a port without `ASYN_CANBLOCK`: C `queueRequest`'s
    /// synchronous branch, its refusals and then `processUser` under
    /// `synchronousLock` (asynManager.c:1555-1584), as one step of the actor,
    /// whose serial ownership of the driver is that lock. A waiter, not a
    /// queue entry. Built by [`crate::port_handle::PortHandle::queue_request`].
    CellInline(Arc<RequestCell>),
    /// Set the port's input EOS bytes — C `pasynOctet->setInputEos`.
    /// Drives the same `PortDriver::set_input_eos(&[u8])` hook the EOS
    /// interpose layer reads, so asynRecord IEOS writes survive a
    /// round trip through the actor (previously routed through the
    /// generic option HashMap which no driver consumes).
    SetInputEos {
        eos: Vec<u8>,
    },
    /// Set the port's output EOS bytes — C `pasynOctet->setOutputEos`.
    SetOutputEos {
        eos: Vec<u8>,
    },
    /// Read back the port's input EOS bytes — C `pasynOctet->getInputEos`.
    /// asynRecord's `getEos` (asynRecord.c:1987-2025) calls it after every
    /// IEOS/OEOS put so the record shows what the driver actually holds, not
    /// what was requested. Returns the bytes in [`RequestResult::data`].
    GetInputEos,
    /// Read back the port's output EOS bytes — C `pasynOctet->getOutputEos`.
    GetOutputEos,
    /// Query whether the port's *transport* is connected. C parity:
    /// `pasynManager->isConnected` — the state the driver publishes through
    /// `exceptionConnect`/`exceptionDisconnect`, not "is a record bound to
    /// this port". `asynRecord` reads it in `monitorStatus` (asynRecord.c:
    /// 1090-1094) to refresh CNCT, and gates its `callbackConnect` on it
    /// (:858-888) so a CNCT put never re-connects an already-connected port.
    GetConnected,
    /// Install the echo interpose on top of the port's octet stack. C parity:
    /// `asynInterposeEcho(portName, addr)`
    /// (`asynInterposeEcho.c:165-186`), the iocsh command a startup script
    /// runs *after* the port is configured.
    ///
    /// It is a request rather than a direct `install_interpose` because the actor
    /// owns the driver once the port is registered — the same reason
    /// `SetOption` / `SetInputEos` are requests. Installing from the shell
    /// thread would race every in-flight transfer.
    PushEchoInterpose,
    /// Install the delay interpose on top of the port's octet stack. C parity:
    /// `asynInterposeDelay(portName, addr, delay)`
    /// (`asynInterposeDelay.c:176-215`), registered with iocsh at
    /// `asynInterposeDelay.c:215-237`. Same actor-ownership reason as
    /// [`RequestOp::PushEchoInterpose`].
    PushDelayInterpose {
        delay: std::time::Duration,
    },
    /// Install the EOS interpose on the addressed device's octet stack. C
    /// parity: `asynInterposeEosConfig(portName, addr, processEosIn,
    /// processEosOut)` (`asynInterposeEos.c:84-140`), registered with iocsh at
    /// :394-411. The two flags select which half of the layer is live.
    PushEosInterpose {
        process_in: bool,
        process_out: bool,
    },
    /// Set (or clear) the port's time-stamp source by NAME. C parity:
    /// `asynRegisterTimeStampSource(portName, functionName)` /
    /// `asynUnregisterTimeStampSource(portName)` (asynShellCommands.c:1181-1223)
    /// — C resolves the name through `registryFunctionFind` and hands the
    /// function to `pasynManager->registerTimeStampSource`. The NAME travels,
    /// not the function: that is what makes it resolvable on the far side of a
    /// remote port, exactly as C resolves it in the IOC's own registry.
    /// `None` = unregister (back to the driver's default clock).
    SetTimeStampSource {
        name: Option<String>,
    },
    /// Install the flush-timeout interpose on the addressed device's octet
    /// stack. C parity: `asynInterposeFlushConfig(portName, addr, timeout)`
    /// (`asynInterposeFlush.c:66-91`); C's shell argument is in milliseconds
    /// and `<= 0` means 1 ms (:78-79), so the conversion happens at the shell
    /// and the op carries a real duration.
    PushFlushInterpose {
        flush_timeout: std::time::Duration,
    },
    /// Send a GPIB universal command byte — C `asynGpib::universalCmd`
    /// (asynGpib.c:480-484). asynRecord's UCMD dispatch
    /// (`gpibUniversalCmd`, asynRecord.c:1638-1679).
    GpibUniversalCmd {
        cmd: u8,
    },
    /// Send a GPIB addressed-command frame — C `asynGpib::addressedCmd`
    /// (asynGpib.c:472-478). asynRecord's ACMD dispatch builds the frame
    /// (`gpibAddressedCmd`, asynRecord.c:1681-1756).
    GpibAddressedCmd {
        data: Vec<u8>,
    },
    /// Assert Interface Clear — C `asynGpib::ifc` (asynGpib.c:486-490).
    GpibIfc,
    /// Set the Remote Enable line — C `asynGpib::ren` (asynGpib.c:492-496).
    GpibRen {
        enable: bool,
    },
}

impl RequestOp {
    /// The interface whose method this op calls, or `None` for a manager op.
    /// `asynCommon`'s ops are `None` too: every port registers it.
    pub(crate) fn interface(&self) -> Option<crate::interfaces::InterfaceType> {
        use crate::interfaces::InterfaceType as I;
        Some(match self {
            Self::OctetWrite { .. }
            | Self::OctetRead { .. }
            | Self::OctetWriteRead { .. }
            | Self::OctetWriteBinary { .. }
            | Self::OctetReadBinary { .. }
            | Self::Flush
            | Self::SetInputEos { .. }
            | Self::SetOutputEos { .. }
            | Self::GetInputEos
            | Self::GetOutputEos => I::Octet,
            Self::Int32Write { .. } | Self::Int32Read | Self::GetBoundsInt32 => I::Int32,
            Self::Int64Write { .. } | Self::Int64Read | Self::GetBoundsInt64 => I::Int64,
            Self::Float64Write { .. } | Self::Float64Read => I::Float64,
            Self::UInt32DigitalWrite { .. } | Self::UInt32DigitalRead { .. } => I::UInt32Digital,
            Self::EnumRead | Self::EnumWrite { .. } => I::Enum,
            Self::Int8ArrayRead { .. } | Self::Int8ArrayWrite { .. } => I::Int8Array,
            Self::Int16ArrayRead { .. } | Self::Int16ArrayWrite { .. } => I::Int16Array,
            Self::Int32ArrayRead { .. } | Self::Int32ArrayWrite { .. } => I::Int32Array,
            Self::Int64ArrayRead { .. } | Self::Int64ArrayWrite { .. } => I::Int64Array,
            Self::Float32ArrayRead { .. } | Self::Float32ArrayWrite { .. } => I::Float32Array,
            Self::Float64ArrayRead { .. } | Self::Float64ArrayWrite { .. } => I::Float64Array,
            Self::GetOption { .. } | Self::SetOption { .. } => I::Option,
            Self::DrvUserCreate(_) => I::DrvUser,
            Self::GpibUniversalCmd { .. }
            | Self::GpibAddressedCmd { .. }
            | Self::GpibIfc
            | Self::GpibRen { .. } => I::Gpib,
            Self::NoIo
            | Self::Connect
            | Self::Disconnect
            | Self::ShutdownPort
            | Self::ConnectAddr
            | Self::DisconnectAddr
            | Self::ConnectUser
            | Self::SetEnable { .. }
            | Self::ExceptionDisconnect
            | Self::ExceptionConnect
            | Self::SetAutoConnect { .. }
            | Self::GetEnable
            | Self::GetAutoConnect
            | Self::BlockProcess { .. }
            | Self::UnblockProcess { .. }
            | Self::CallParamCallbacks { .. }
            | Self::SetParams { .. }
            | Self::Report { .. }
            | Self::WithDriver(_)
            | Self::WithDriverAfterQueue(_)
            | Self::LockPort(_)
            | Self::Cell(_)
            | Self::CellInline(_)
            | Self::GetConnected
            | Self::PushEchoInterpose
            | Self::PushDelayInterpose { .. }
            | Self::PushEosInterpose { .. }
            | Self::SetTimeStampSource { .. }
            | Self::PushFlushInterpose { .. } => return None,
        })
    }
}

/// Result returned by the worker after executing a request.
#[derive(Debug)]
pub struct RequestResult {
    pub status: AsynStatus,
    pub message: String,
    /// Bytes an octet write moved: the write, or a write-read's write half.
    pub nbytes: usize,
    pub data: Option<Vec<u8>>,
    /// An octet read op's outcome, bytes and status together. `None` on an
    /// unflushed write-read whose write came up short, which reads nothing.
    pub(crate) octet: Option<OctetRead>,
    pub int_val: Option<i32>,
    pub int64_val: Option<i64>,
    pub float_val: Option<f64>,
    pub uint_val: Option<u32>,
    /// Reason index (from DrvUserCreate).
    pub reason: Option<usize>,
    /// Per-record octet length cap (from DrvUserCreate; C `modbusDrvUser_t.len`).
    /// `None` when the drvInfo carried no cap.
    pub max_octet_len: Option<usize>,
    /// The drvUser (from DrvUserCreate).
    pub drv_user: Option<crate::port::DrvUser>,
    /// Enum index (from EnumRead).
    pub enum_index: Option<usize>,
    /// Driver enum string/value/severity table (from EnumRead). C asyn
    /// device support reads this via `asynEnum->read` and pushes it onto
    /// the record's state fields (ZRST/ZRVL/ZRSV…, ZNAM/ONAM…) at init —
    /// see `devAsynInt32.c::initCommon` (298-324) / `setEnums` (415-435).
    pub enum_entries: Option<Arc<[crate::param::EnumEntry]>>,
    /// i32 array data (from Int32ArrayRead).
    pub int32_array: Option<SharedArray<i32>>,
    /// f64 array data (from Float64ArrayRead).
    pub float64_array: Option<SharedArray<f64>>,
    /// i8 array data (from Int8ArrayRead).
    pub int8_array: Option<SharedArray<i8>>,
    /// i16 array data (from Int16ArrayRead).
    pub int16_array: Option<SharedArray<i16>>,
    /// i64 array data (from Int64ArrayRead).
    pub int64_array: Option<SharedArray<i64>>,
    /// f32 array data (from Float32ArrayRead).
    pub float32_array: Option<SharedArray<f32>>,
    /// Alarm status from the driver param store (populated on reads).
    pub alarm_status: u16,
    /// Alarm severity from the driver param store (populated on reads).
    pub alarm_severity: u16,
    /// Timestamp from the driver param store (populated on reads).
    pub timestamp: Option<SystemTime>,
    /// Option value string (from GetOption).
    pub option_value: Option<String>,
    /// Int64 bounds (from GetBoundsInt32/Int64).
    pub bounds: Option<(i64, i64)>,
    /// The bound `dpCommon`'s cells (from ConnectUser).
    pub dp: Option<crate::port::DpCells>,
}

impl RequestResult {
    fn base() -> Self {
        Self {
            status: AsynStatus::Success,
            message: String::new(),
            nbytes: 0,
            data: None,
            octet: None,
            int_val: None,
            int64_val: None,
            float_val: None,
            uint_val: None,
            reason: None,
            max_octet_len: None,
            drv_user: None,
            enum_index: None,
            enum_entries: None,
            int32_array: None,
            float64_array: None,
            int8_array: None,
            int16_array: None,
            int64_array: None,
            float32_array: None,
            alarm_status: 0,
            alarm_severity: 0,
            timestamp: None,
            option_value: None,
            bounds: None,
            dp: None,
        }
    }

    pub fn write_ok() -> Self {
        Self::base()
    }

    /// Octet write result carrying the number of bytes transferred
    /// (C `asynOctet::write`'s `*nbytesTransferred`). Used by
    /// `PortHandle::write_octet` / `SyncIO::write_octet` to report how
    /// many bytes the driver actually wrote on success.
    pub fn write_n(nbytes: usize) -> Self {
        Self {
            nbytes,
            ..Self::base()
        }
    }

    /// An octet read op's reply: `nbytes` is its write half's count.
    pub fn octet_read(read: OctetRead, nbytes: usize) -> Self {
        Self {
            nbytes,
            octet: Some(read),
            ..Self::base()
        }
    }

    /// A `GetInputEos`/`GetOutputEos` reply: the terminator in `data`.
    pub fn eos_read(eos: Vec<u8>) -> Self {
        Self {
            nbytes: eos.len(),
            data: Some(eos),
            ..Self::base()
        }
    }

    /// The octet read a test's reply must carry.
    #[cfg(test)]
    pub(crate) fn into_read(self) -> OctetRead {
        self.octet.expect("the reply carries an octet read")
    }

    /// The failure of the octet read this reply carries.
    pub fn octet_error(&self) -> Option<&AsynError> {
        self.octet.as_ref()?.status().as_ref().err()
    }

    /// The octet read this reply carries, if the op made one.
    pub fn octet(&self) -> Option<&OctetRead> {
        self.octet.as_ref()
    }

    pub fn int32_read(value: i32) -> Self {
        Self {
            int_val: Some(value),
            ..Self::base()
        }
    }

    pub fn int64_read(value: i64) -> Self {
        Self {
            int64_val: Some(value),
            ..Self::base()
        }
    }

    pub fn float64_read(value: f64) -> Self {
        Self {
            float_val: Some(value),
            ..Self::base()
        }
    }

    pub fn uint32_read(value: u32) -> Self {
        Self {
            uint_val: Some(value),
            ..Self::base()
        }
    }

    pub fn drv_user_create(info: crate::port::DrvUserInfo) -> Self {
        Self {
            reason: Some(info.reason),
            max_octet_len: info.max_octet_len,
            drv_user: info.drv_user,
            ..Self::base()
        }
    }

    pub fn enum_read(index: usize) -> Self {
        Self {
            enum_index: Some(index),
            ..Self::base()
        }
    }

    /// [`Self::enum_read`] carrying the driver's full enum table so the
    /// device-support init path can propagate it to the record's state
    /// fields (C `setEnums`). The index is the current selection.
    pub fn enum_read_with_entries(index: usize, entries: Arc<[crate::param::EnumEntry]>) -> Self {
        Self {
            enum_index: Some(index),
            enum_entries: Some(entries),
            ..Self::base()
        }
    }

    pub fn int32_array_read(data: impl Into<SharedArray<i32>>) -> Self {
        Self {
            int32_array: Some(data.into()),
            ..Self::base()
        }
    }

    pub fn float64_array_read(data: impl Into<SharedArray<f64>>) -> Self {
        Self {
            float64_array: Some(data.into()),
            ..Self::base()
        }
    }

    pub fn int8_array_read(data: impl Into<SharedArray<i8>>) -> Self {
        Self {
            int8_array: Some(data.into()),
            ..Self::base()
        }
    }

    pub fn int16_array_read(data: impl Into<SharedArray<i16>>) -> Self {
        Self {
            int16_array: Some(data.into()),
            ..Self::base()
        }
    }

    pub fn int64_array_read(data: impl Into<SharedArray<i64>>) -> Self {
        Self {
            int64_array: Some(data.into()),
            ..Self::base()
        }
    }

    pub fn float32_array_read(data: impl Into<SharedArray<f32>>) -> Self {
        Self {
            float32_array: Some(data.into()),
            ..Self::base()
        }
    }

    pub fn option_read(value: String) -> Self {
        Self {
            option_value: Some(value),
            ..Self::base()
        }
    }

    pub fn bounds_read(low: i64, high: i64) -> Self {
        Self {
            bounds: Some((low, high)),
            ..Self::base()
        }
    }

    /// Attach alarm/timestamp metadata to this result.
    pub fn with_alarm(
        mut self,
        alarm_status: u16,
        alarm_severity: u16,
        timestamp: Option<SystemTime>,
    ) -> Self {
        self.alarm_status = alarm_status;
        self.alarm_severity = alarm_severity;
        self.timestamp = timestamp;
        self
    }
}

/// Lifecycle of a queued request, mirroring C `asynManager` queue/callback
/// state so that `AQR` cancellation reproduces the `cancelRequest` `wasQueued`
/// split (asynManager.c:1632-1692) by construction rather than by a runtime
/// guard.
///
/// `cancelRequest` removes the request and reports `wasQueued==1` ONLY while it
/// is still on the queue (asynManager.c:1663-1668); once the port thread has
/// dequeued it and is running the callback (`callbackActive`) or it has already
/// finished, `wasQueued==0` and the I/O runs to completion and is reported
/// normally (asynManager.c:1647-1661). `Queued` is the only state a cancel can
/// win from; the executor's `Queued -> Running` transition closes that window.
///
/// The queue-wait timeout (C `queueTimeoutCallback`, asynManager.c:649-703) is
/// the second way a request can leave the queue without running, and it obeys
/// the same rule: the timer callback returns immediately when `!isQueued`
/// (:657-663), so a request the port thread has already dequeued always
/// completes. `TimedOut` is therefore a sibling of `Cancelled` — a terminal
/// state reachable only from `Queued` — and the two together are the complete
/// set of "this request never ran" outcomes. Which one won is what tells the
/// caller *which* C callback to report ("I/O request canceled" vs "process
/// queueRequest timeout"), so they are distinct states rather than one flag.
const STATE_QUEUED: u8 = 0;
const STATE_RUNNING: u8 = 1;
const STATE_DONE: u8 = 2;
const STATE_CANCELLED: u8 = 3;
const STATE_TIMED_OUT: u8 = 4;

/// Token tracking the queue/execution lifecycle of an off-thread request.
///
/// The state machine makes the C `wasQueued` semantics hold by construction:
/// `cancel()` succeeds only from `Queued`, the executor claims the request with
/// `begin_running()` (refused once cancelled) and releases it with `finish()`,
/// so a cancel that arrives after execution started cannot transition the token
/// and is a no-op — the I/O completes and applies normally.
#[derive(Clone, Debug)]
pub struct CancelToken(pub Arc<AtomicU8>);

impl CancelToken {
    pub fn new() -> Self {
        Self(Arc::new(AtomicU8::new(STATE_QUEUED)))
    }

    /// `AQR` / C `cancelRequest`: cancel the request iff it is still queued.
    ///
    /// Returns the C `wasQueued` flag — `true` when the request was removed
    /// from the queue (the caller must report "I/O request canceled",
    /// asynRecord.c:397-404); `false` when it had already been dequeued and was
    /// running or had completed, in which case the I/O runs to completion and
    /// reports normally (asynManager.c:1647-1661).
    pub fn cancel(&self) -> bool {
        self.0
            .compare_exchange(
                STATE_QUEUED,
                STATE_CANCELLED,
                AtomicOrdering::AcqRel,
                AtomicOrdering::Acquire,
            )
            .is_ok()
    }

    /// C `queueTimeoutCallback` (asynManager.c:649-703): the queue-wait deadline
    /// expired. Removes the request from the queue iff it is still queued —
    /// C's `if(!puserPvt->isQueued) { ...; return; }` guard (:657-663) — and
    /// returns whether it won.
    ///
    /// `false` means the port thread had already dequeued the request: the timer
    /// fired too late, the I/O runs to completion and reports normally, and the
    /// caller must keep waiting for it. This is the same `isQueued` gate
    /// [`Self::cancel`] answers for `AQR`, so a cancel and a timeout racing the
    /// same request cannot both win.
    pub fn time_out_if_queued(&self) -> bool {
        self.0
            .compare_exchange(
                STATE_QUEUED,
                STATE_TIMED_OUT,
                AtomicOrdering::AcqRel,
                AtomicOrdering::Acquire,
            )
            .is_ok()
    }

    /// The port thread takes the request off the queue without running it — a
    /// refusal at dequeue. `false` when it had already left.
    pub fn leave_if_queued(&self) -> bool {
        self.0
            .compare_exchange(
                STATE_QUEUED,
                STATE_DONE,
                AtomicOrdering::AcqRel,
                AtomicOrdering::Acquire,
            )
            .is_ok()
    }

    /// Executor at dequeue: claim the request for execution (C dequeue under
    /// `asynManagerLock`, asynManager.c:1663-1668 is the cancel counterpart).
    ///
    /// Returns `false` iff the request left the queue without running — it was
    /// cancelled (`AQR`) or its queue-wait deadline expired — in which case the
    /// executor must drop it and report that outcome. Otherwise the token enters
    /// `Running`. A multi-phase plan re-claims the same token for its next phase
    /// from `Done`, so this transitions from either `Queued` or `Done`;
    /// `Cancelled` and `TimedOut` are terminal.
    pub fn begin_running(&self) -> bool {
        let mut cur = self.0.load(AtomicOrdering::Acquire);
        loop {
            if cur == STATE_CANCELLED || cur == STATE_TIMED_OUT {
                return false;
            }
            match self.0.compare_exchange_weak(
                cur,
                STATE_RUNNING,
                AtomicOrdering::AcqRel,
                AtomicOrdering::Acquire,
            ) {
                Ok(_) => return true,
                Err(actual) => cur = actual,
            }
        }
    }

    /// Executor at completion: mark the running request finished so a later
    /// cancel is a no-op (the C `wasQueued==0` window). Idempotent and a no-op
    /// from any state other than `Running`.
    pub fn finish(&self) {
        let _ = self.0.compare_exchange(
            STATE_RUNNING,
            STATE_DONE,
            AtomicOrdering::AcqRel,
            AtomicOrdering::Acquire,
        );
    }

    /// A [`RequestCell`] queued again: its previous request has run or left.
    pub(crate) fn requeue(&self) {
        self.0.store(STATE_QUEUED, AtomicOrdering::Release);
    }

    /// True iff the request was cancelled while still queued — the C
    /// `wasQueued==true` outcome. A cancel that lost the race (the executor had
    /// already begun running) leaves the state `Running`/`Done`, so this stays
    /// `false` and the completed I/O applies normally.
    pub fn is_cancelled(&self) -> bool {
        self.0.load(AtomicOrdering::Acquire) == STATE_CANCELLED
    }

    /// True iff the request was removed from the queue by its queue-wait
    /// deadline — the C `queueTimeoutCallback` outcome. Mutually exclusive with
    /// [`Self::is_cancelled`]: both transition out of `Queued`, so exactly one
    /// can win.
    pub fn is_timed_out(&self) -> bool {
        self.0.load(AtomicOrdering::Acquire) == STATE_TIMED_OUT
    }
}

impl Default for CancelToken {
    fn default() -> Self {
        Self::new()
    }
}

/// What a [`RequestOp::CallParamCallbacks`] owes a section of its caller's
/// that runs between the sets and the callbacks, as C runs the sets, the
/// section and `callParamCallbacks` under one lock (NDPluginDriver.cpp:332,
/// :539).
#[derive(Debug)]
pub struct SectionCallbacks {
    sections: Arc<Sections>,
    /// The section's number. It wraps, safely: the actor trails its caller
    /// only by the sections queued between them. A u32 keeps [`RequestOp`]
    /// at 64 bytes.
    seq: u32,
    owes: Owes,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Owes {
    /// The section's sets, and its callbacks unless it is open still: then
    /// the actor holds them, and runs only requests from its scope meanwhile.
    Sets,
    /// The callbacks the actor holds, from the section's end.
    Callbacks,
    /// The section's end owes the rest.
    Nothing,
}

/// The last request that owes a section something has run, or never will:
/// what the caller kept for the section goes.
impl Drop for SectionCallbacks {
    fn drop(&mut self) {
        if self.owes != Owes::Nothing {
            self.sections.kept.let_go(self.seq);
        }
    }
}

/// One request owes a section's callbacks, so a copy of it owes nothing.
impl Clone for SectionCallbacks {
    fn clone(&self) -> Self {
        Self::new(&self.sections, self.seq, Owes::Nothing)
    }
}

impl SectionCallbacks {
    fn new(sections: &Arc<Sections>, seq: u32, owes: Owes) -> Self {
        Self {
            sections: sections.clone(),
            seq,
            owes,
        }
    }

    /// For the request with section `seq`'s sets.
    pub(crate) fn of_sets(sections: &Arc<Sections>, seq: u32) -> Self {
        Self::new(sections, seq, Owes::Sets)
    }

    /// For the request of section `seq`'s end, whose callbacks the actor
    /// holds.
    pub(crate) fn of_end(sections: &Arc<Sections>, seq: u32) -> Self {
        Self::new(sections, seq, Owes::Callbacks)
    }

    pub(crate) fn is_end(&self) -> bool {
        self.owes == Owes::Callbacks
    }

    /// The actor, sets done: record each list the request owes, the
    /// request's first; the scope of the open section that holds them, else
    /// they [`Self::fire`] now.
    pub(crate) fn owe(&mut self, addr: i32, updates: &[ParamSetValue]) -> Option<SectionScope> {
        if self.owes != Owes::Sets {
            return None;
        }
        let mut lists = self.sections.held.lock();
        lists.push(addr);
        push_further_lists(addr, updates, &mut lists);
        let held = self.sections.hold(self.seq);
        if held.is_some() {
            self.owes = Owes::Nothing;
        }
        held
    }

    /// The actor: post each list owed; the first error. Only the actor takes
    /// this lock, so firing under it waits on no one.
    pub(crate) fn fire(&self, base: &mut PortDriverBase) -> Option<AsynError> {
        let mut failed = None;
        for list in self.sections.held.lock().drain(..) {
            if let Err(e) = base.call_param_callbacks(list) {
                failed.get_or_insert(e);
            }
        }
        failed
    }

    /// The actor, sets done: a section's `updates` go back to its caller's
    /// gate.
    pub(crate) fn give_back(&self, updates: Vec<ParamSetValue>) {
        if !self.is_end() {
            self.sections.give_back(updates);
        }
    }
}

/// One caller's sections, one open at a time. Whichever of the actor (sets
/// done) and the caller (section ended) comes second fires the callbacks, so
/// a section that ends before the actor reaches its sets costs no further
/// request.
#[derive(Debug)]
pub struct Sections {
    /// The open section's number, shifted left once; the low bit is set while
    /// the actor holds its callbacks.
    word: AtomicU64,
    /// The open section's [`SectionScope`].
    scope: AtomicU64,
    /// The lists whose callbacks the actor holds.
    held: Mutex<Vec<i32>>,
    /// The `updates` of sections the actor has run, cleared, for the
    /// caller's next ones.
    spare: Mutex<Spares>,
    /// What the caller keeps until a section's callbacks have fired.
    kept: Arc<dyn LetGo>,
}

/// What one caller keeps for its sections, each until that section's
/// callbacks have fired.
pub(crate) struct Kept<T>(Mutex<KeptList<T>>);

struct KeptList<T> {
    /// The first section whose callbacks have not fired. It wraps with
    /// [`SectionCallbacks`]' number.
    next: u32,
    list: std::collections::VecDeque<(u32, T)>,
}

impl<T> Default for Kept<T> {
    fn default() -> Self {
        Self(Mutex::new(KeptList {
            next: 0,
            list: Default::default(),
        }))
    }
}

impl<T> Kept<T> {
    /// The caller, before it ends section `seq`: `it` goes with the
    /// section's callbacks, at once if the port is gone and took them along.
    pub(crate) fn keep(&self, seq: u32, it: T) {
        let mut kept = self.0.lock();
        if before(seq, kept.next) {
            drop(kept);
            drop(it);
        } else {
            kept.list.push_back((seq, it));
        }
    }

    /// Room for what `n` sections keep.
    pub(crate) fn reserve(&self, n: usize) {
        let mut kept = self.0.lock();
        let more = n.saturating_sub(kept.list.len());
        kept.list.reserve(more);
    }
}

/// Whether section `seq` comes before `next`.
fn before(seq: u32, next: u32) -> bool {
    (seq.wrapping_sub(next) as i32) < 0
}

/// [`Kept`] without its type: what a request can name.
trait LetGo: Send + Sync {
    /// Section `seq` and all before it are over.
    fn let_go(&self, seq: u32);
}

impl std::fmt::Debug for dyn LetGo {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Kept")
    }
}

impl<T: Send> LetGo for Kept<T> {
    fn let_go(&self, seq: u32) {
        let mut kept = self.0.lock();
        if !before(seq, kept.next) {
            kept.next = seq.wrapping_add(1);
        }
        while let Some(&(first, _)) = kept.list.front()
            && before(first, kept.next)
        {
            let gone = kept.list.pop_front();
            parking_lot::MutexGuard::unlocked(&mut kept, || drop(gone));
        }
    }
}

/// Every spare is kept, so the list holds as many as the actor has ever
/// trailed by, or as the caller asked for, and a backlog that deep again
/// allocates none. They are taken in the order they came back, so each one
/// carries sections in turn, and each is grown to the most sets a section
/// has carried when taken: none is first grown when the caller's pattern
/// first leans on it.
#[derive(Debug, Default)]
struct Spares {
    list: std::collections::VecDeque<Vec<ParamSetValue>>,
    sets: usize,
}

impl Sections {
    pub(crate) fn keeping<T: Send + 'static>(kept: Arc<Kept<T>>) -> Self {
        Self {
            word: AtomicU64::default(),
            scope: AtomicU64::default(),
            held: Mutex::default(),
            spare: Mutex::default(),
            kept,
        }
    }

    /// The actor: the scope of section `seq` while it is open, which leaves
    /// its callbacks to its end. A later section open means `seq` ended.
    fn hold(&self, seq: u32) -> Option<SectionScope> {
        // Read first: a later section's scope is stored after `seq` ends, so
        // reading it fails the exchange.
        let scope = SectionScope(self.scope.load(AtomicOrdering::Acquire));
        self.word
            .compare_exchange(
                u64::from(seq) << 1,
                u64::from(seq) << 1 | 1,
                AtomicOrdering::AcqRel,
                AtomicOrdering::Acquire,
            )
            .is_ok()
            .then_some(scope)
    }

    /// The caller, before it queues a section's sets: the scope it runs in.
    pub(crate) fn open(&self, scope: SectionScope) {
        self.scope.store(scope.0, AtomicOrdering::Release);
    }

    /// The caller, section `seq` ended: `true` when the actor holds its
    /// callbacks, which this end then owes.
    pub(crate) fn end(&self, seq: u32) -> bool {
        self.word
            .swap(u64::from(seq.wrapping_add(1)) << 1, AtomicOrdering::AcqRel)
            & 1
            == 1
    }

    /// The caller: an empty `updates` for its next section, one the actor
    /// handed back when there is one.
    pub(crate) fn updates(&self) -> Vec<ParamSetValue> {
        let mut spares = self.spare.lock();
        let mut updates = spares.list.pop_front().unwrap_or_default();
        updates.reserve(spares.sets);
        updates
    }

    /// The caller: spares until there are `n` in all, before its sections
    /// start.
    pub(crate) fn keep(&self, n: usize) {
        let mut spares = self.spare.lock();
        let more = n.saturating_sub(spares.list.len());
        spares
            .list
            .extend(std::iter::repeat_with(Vec::new).take(more));
    }

    fn give_back(&self, mut updates: Vec<ParamSetValue>) {
        let mut spares = self.spare.lock();
        spares.sets = spares.sets.max(updates.len());
        updates.clear();
        spares.list.push_back(updates);
    }
}

/// The answer of the request a driver call runs for, held back by work the
/// call leaves to another thread: it goes out once the last copy is dropped,
/// as C does that work inside the call (NDPluginDriver.cpp:750-762). A caller
/// in a [`SectionScope`] is not held, since the work may wait for it. From
/// [`crate::port::PortDriverBase::hold_answer`].
#[derive(Clone)]
pub struct AnswerHold(Arc<HeldAnswer>);

struct HeldAnswer(Mutex<Option<Box<dyn FnOnce() + Send>>>);

impl AnswerHold {
    pub(crate) fn new() -> Self {
        Self(Arc::new(HeldAnswer(Mutex::new(None))))
    }

    /// Give up this copy; `answer` runs with the drop of the last one.
    pub(crate) fn then(self, answer: impl FnOnce() + Send + 'static) {
        *self.0.0.lock() = Some(Box::new(answer));
    }
}

impl std::fmt::Debug for AnswerHold {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("AnswerHold")
    }
}

impl Drop for HeldAnswer {
    fn drop(&mut self) {
        if let Some(answer) = self.0.get_mut().take() {
            answer();
        }
    }
}

/// The thread of control a request comes from. C's port lock is recursive:
/// while a section holds it from the sets to its `callParamCallbacks`
/// (NDPluginDriver.cpp:332, :539), the section's own thread gets in, and so
/// does every blocking consumer, which its callbacks run on that thread
/// (:435-436); every other thread waits. A section's scope is the one it
/// opens in, else a new one, and a delivery carries it to the consumer's
/// threads, which [`Self::enter`] or [`Self::run`] it. A thread that does a
/// port's work ([`crate::port_handle::Serving`]) is in one of its own, and
/// does a request in the one it came from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SectionScope(u64);

thread_local! {
    /// This thread's scope; 0 outside every section.
    static SCOPE: Cell<u64> = const { Cell::new(0) };
}

impl SectionScope {
    /// The scope this thread is in.
    pub fn current() -> Self {
        Self(SCOPE.with(Cell::get))
    }

    /// A scope no other thread is in.
    pub(crate) fn unique() -> Self {
        Self::for_section(Self::default())
    }

    /// The scope of a section opened from `within`: that one, so a section
    /// of a consumer's admits its delivery's requests, else a new one.
    pub(crate) fn for_section(within: Self) -> Self {
        static NEXT: AtomicU64 = AtomicU64::new(1);
        match within {
            Self(0) => Self(NEXT.fetch_add(1, AtomicOrdering::Relaxed)),
            inside => inside,
        }
    }

    /// Put this thread in `self` until the guard drops; the default, outside
    /// every section, leaves it in its own.
    pub fn enter(self) -> ScopeGuard {
        ScopeGuard(SCOPE.with(|scope| match self {
            Self(0) => scope.get(),
            inside => scope.replace(inside.0),
        }))
    }

    /// Poll `fut` in `self`, on whichever thread polls it.
    pub async fn run<F: Future>(self, fut: F) -> F::Output {
        let mut fut = std::pin::pin!(fut);
        std::future::poll_fn(|cx| {
            let _in = self.enter();
            fut.as_mut().poll(cx)
        })
        .await
    }
}

/// [`SectionScope::enter`]: puts the thread back in the scope it was in.
#[must_use = "the thread leaves the scope when the guard drops"]
pub struct ScopeGuard(u64);

impl Drop for ScopeGuard {
    fn drop(&mut self) {
        SCOPE.with(|scope| scope.set(self.0));
    }
}

/// Push every list `updates` writes besides `addr` and those `lists` has, in
/// the order they first write it: what a bundled set-then-flush owes a flush
/// beyond the request's own.
pub(crate) fn push_further_lists(addr: i32, updates: &[ParamSetValue], lists: &mut Vec<i32>) {
    for list in updates.iter().filter_map(ParamSetValue::list) {
        if list != addr && !lists.contains(&list) {
            lists.push(list);
        }
    }
}

#[cfg(test)]
mod tests {
    /// The count tells it (C's rule) unless the driver does; both flags at once
    /// read as taken, which gives no old value.
    #[test]
    fn a_read_took_input_by_its_count_or_by_its_driver() {
        use crate::interpose::EomReason;
        let (left, empty) = (EomReason::LEFT_IN_PORT, EomReason::TOOK_EMPTY);
        for (data, eom, took) in [
            (&b""[..], EomReason::empty(), false),
            (b"", left, false),
            (b"", empty, true),
            (b"", left | empty, true),
            (b"1", EomReason::empty(), true),
            (b"1", left, false),
            (b"1", empty, true),
            (b"1", left | empty, true),
        ] {
            // C's reasons have no say in it.
            for c in [EomReason::empty(), EomReason::EOS, EomReason::END] {
                let read = super::OctetRead::new(data.to_vec(), eom | c, Ok(()));
                assert_eq!(read.took_input(), took, "{data:?} {:?}", eom | c);
            }
        }
    }

    fn sections() -> super::Sections {
        super::Sections::keeping(std::sync::Arc::<super::Kept<()>>::default())
    }

    /// Exactly one of the actor and the caller fires a section's callbacks:
    /// the end after a hold, the actor after an end — and a section the
    /// caller has moved past is ended, never held for the next one.
    #[test]
    fn whichever_of_the_actor_and_the_caller_comes_second_fires() {
        let sections = sections();
        let open = super::SectionScope(7);
        sections.open(open);
        assert_eq!(sections.hold(0), Some(open), "held in its scope");
        assert!(sections.end(0));
        assert!(!sections.end(1));
        assert_eq!(sections.hold(1), None);
        assert!(!sections.end(2));
        assert_eq!(sections.hold(2), None, "held for section 3");
        assert!(sections.hold(3).is_some());
        assert!(sections.end(3));
    }

    /// The section after number `u32::MAX` is 0.
    #[test]
    fn a_section_number_wraps() {
        let sections = sections();
        assert!(!sections.end(u32::MAX - 1));
        assert!(sections.hold(u32::MAX).is_some());
        assert!(sections.end(u32::MAX));
        assert!(sections.hold(0).is_some(), "held after the wrap");
        assert!(sections.end(0));
    }

    /// What is kept goes at its section's number, over the wrap too, and at
    /// once for a section already let go; an earlier number moves nothing.
    #[test]
    fn what_is_kept_goes_at_its_number() {
        use super::LetGo;
        let it = std::sync::Arc::new(());
        let left = || std::sync::Arc::strong_count(&it) - 1;
        let kept = super::Kept::default();
        kept.let_go(i32::MAX as u32 - 1);
        kept.let_go(u32::MAX - 2);
        for seq in [u32::MAX - 1, u32::MAX, 0, 1] {
            kept.keep(seq, it.clone());
        }
        for (seq, still) in [
            (u32::MAX - 2, 4),
            (u32::MAX - 1, 3),
            (0, 1),
            (u32::MAX, 1),
            (1, 0),
        ] {
            kept.let_go(seq);
            assert_eq!(left(), still, "after section {seq}");
        }
        kept.keep(1, it.clone());
        assert_eq!(left(), 0, "kept for a section that is over");
    }

    /// A future run in a scope is in it at every poll, and the thread is
    /// back in its own scope between those polls and after them.
    #[test]
    fn a_scope_follows_its_future_and_only_its_future() {
        use std::future::Future;
        use std::task::{Context, Poll, Waker};
        let outer = super::SectionScope::for_section(super::SectionScope::default());
        let _outer = outer.enter();
        let inner = super::SectionScope(outer.0 + 1);
        let mut yielded = false;
        let mut fut = std::pin::pin!(inner.run(async {
            let before = super::SectionScope::current();
            std::future::poll_fn(|_| {
                if std::mem::replace(&mut yielded, true) {
                    Poll::Ready(())
                } else {
                    Poll::Pending
                }
            })
            .await;
            (before, super::SectionScope::current())
        }));
        let mut cx = Context::from_waker(Waker::noop());
        assert!(fut.as_mut().poll(&mut cx).is_pending());
        assert_eq!(super::SectionScope::current(), outer);
        assert_eq!(fut.as_mut().poll(&mut cx), Poll::Ready((inner, inner)));
        assert_eq!(super::SectionScope::current(), outer);
        assert_eq!(
            super::SectionScope::for_section(super::SectionScope::current()),
            outer,
            "nested"
        );
    }

    /// bab72deef: the entry the actor still holds for a request the timer took
    /// (C unlinks it, asynManager.c:664-674) must not claim the cell's next
    /// request — `begin_running` from `Done` would run that one twice.
    #[test]
    fn a_timed_out_entry_does_not_claim_the_next_request() {
        struct Nothing;
        impl CellBody for Nothing {
            fn process(&self, _: &mut dyn PortCalls) {}
            fn unrun(&self, _: Unrun) {}
            fn done(self: Arc<Self>) {}
        }
        let queue = Arc::new(CellQueue::default());
        let cell = queue.new_cell(Arc::new(Nothing));
        let user = crate::user::AsynUser::new(0);
        cell.queue(&user).unwrap();
        // The actor took the entry, then the timer expired the request.
        let (_, stale) = queue.pop().unwrap();
        cell.expire(stale);
        cell.queue(&user).unwrap();
        let (_, next) = queue.pop().unwrap();
        assert!(matches!(cell.claim(stale), Claim::Gone));
        assert!(matches!(cell.claim(next), Claim::Run));
    }

    /// A body whose `process` waits in the middle until the test lets it go,
    /// after queueing its cell again if asked to, and logs every callback.
    #[derive(Default)]
    struct Parked {
        cell: std::sync::OnceLock<std::sync::Weak<RequestCell>>,
        requeue: bool,
        cancel_itself: bool,
        log: Mutex<Vec<&'static str>>,
        let_go: (Mutex<bool>, parking_lot::Condvar),
    }

    impl Parked {
        fn let_go(&self) {
            *self.let_go.0.lock() = true;
            self.let_go.1.notify_all();
        }
    }

    impl CellBody for Parked {
        fn process(&self, _: &mut dyn PortCalls) {
            let cell = self.cell.get().unwrap().upgrade().unwrap();
            if self.requeue {
                cell.queue(&crate::user::AsynUser::new(0)).unwrap();
            }
            self.log.lock().push("process");
            if self.cancel_itself {
                assert!(!cell.cancel());
                assert!(cell.give_up());
            } else {
                let mut let_go = self.let_go.0.lock();
                self.let_go.1.wait_while(&mut let_go, |go| !*go);
            }
        }
        fn unrun(&self, _: Unrun) {
            self.log.lock().push("canceled");
        }
        fn done(self: Arc<Self>) {
            self.log.lock().push("done");
        }
    }

    /// The cell's request, claimed and running on a thread of its own, parked
    /// in `process` unless it cancels itself there.
    fn running(body: Parked) -> (Arc<Parked>, Arc<RequestCell>, std::thread::JoinHandle<()>) {
        let body = Arc::new(body);
        let queue = Arc::new(CellQueue::default());
        let cell = queue.new_cell(Arc::clone(&body) as Arc<dyn CellBody>);
        body.cell.set(Arc::downgrade(&cell)).unwrap();
        cell.queue(&crate::user::AsynUser::new(0)).unwrap();
        let (_, seq) = queue.pop().unwrap();
        assert!(matches!(cell.claim(seq), Claim::Run));
        let runner = std::thread::spawn({
            let cell = Arc::clone(&cell);
            move || {
                let here = cell.run(&mut NoPort);
                cell.end(here);
            }
        });
        while body.log.lock().is_empty() {
            std::thread::yield_now();
        }
        (body, cell, runner)
    }

    /// What a cancel from another thread returned, and the log as it returned,
    /// with the parked `process` let go only after the cancel has logged
    /// `begun`.
    fn cancel_while_parked(
        body: &Arc<Parked>,
        cell: &Arc<RequestCell>,
        runner: std::thread::JoinHandle<()>,
        begun: Option<&'static str>,
    ) -> (bool, Vec<&'static str>) {
        let canceler = std::thread::spawn({
            let (body, cell) = (Arc::clone(body), Arc::clone(cell));
            move || (cell.cancel(), body.log.lock().clone())
        });
        while begun.is_some_and(|what| !body.log.lock().contains(&what)) {
            std::thread::yield_now();
        }
        // absence-window: a cancel that does not wait returns before the let-go.
        std::thread::sleep(std::time::Duration::from_millis(100));
        body.let_go();
        runner.join().unwrap();
        canceler.join().unwrap()
    }

    /// C `cancelRequest` on a request whose callback is active waits for
    /// `callbackDone` (asynManager.c:1647-1655): the caller may then reuse
    /// what the callback was using.
    #[test]
    fn a_cancel_returns_after_the_running_callback_and_its_done() {
        let (body, cell, runner) = running(Parked::default());
        let (was_queued, log) = cancel_while_parked(&body, &cell, runner, None);
        assert!(!was_queued);
        assert_eq!(log, ["process", "done"]);
    }

    /// A cancel that removes a request queued from inside a callback still
    /// running waits for that callback too.
    #[test]
    fn a_cancel_that_removes_a_request_waits_for_the_callback_still_running() {
        let (body, cell, runner) = running(Parked {
            requeue: true,
            ..Parked::default()
        });
        let (was_queued, log) = cancel_while_parked(&body, &cell, runner, Some("canceled"));
        assert!(was_queued);
        assert_eq!(log, ["process", "canceled", "done", "done"]);
    }

    /// A callback cancelling its own cell does not wait for itself.
    #[test]
    fn a_cancel_from_inside_its_own_callback_returns() {
        let (body, _cell, runner) = running(Parked {
            cancel_itself: true,
            ..Parked::default()
        });
        runner.join().unwrap();
        assert_eq!(*body.log.lock(), ["process", "done"]);
    }

    /// The request queued beside a block goes with it, and a callback on
    /// another thread is not waited for.
    #[test]
    fn a_give_up_beside_a_running_callback() {
        let (body, cell, runner) = running(Parked {
            requeue: true,
            ..Parked::default()
        });
        let blocks = || cell.queue.blocks().lock().count(cell.block_token, false);
        cell.queue.blocks().lock().block(cell.block_token, false);
        assert!(!cell.give_up());
        assert_eq!(*body.log.lock(), ["process", "canceled", "done"]);
        assert_eq!(blocks(), 0);
        body.let_go();
        runner.join().unwrap();
        assert!(cell.give_up());
    }

    /// What a [`Probe`] saw: the callback, the cell's state inside it, and the
    /// refusal of the requeue it made there, if it made one.
    type Seen = (
        &'static str,
        CellState,
        Option<Result<(), QueueRefusal<'static>>>,
    );

    /// A body that queues its own cell again from inside its callback, and
    /// optionally claims that request there too, as the port thread could.
    #[derive(Default)]
    struct Probe {
        cell: std::sync::OnceLock<std::sync::Weak<RequestCell>>,
        requeue: bool,
        claim: std::sync::atomic::AtomicBool,
        seen: Mutex<Vec<Seen>>,
    }

    impl Probe {
        fn cell(&self) -> Arc<RequestCell> {
            self.cell.get().unwrap().upgrade().unwrap()
        }

        fn callback(&self, what: &'static str) {
            let cell = self.cell();
            let requeued = self
                .requeue
                .then(|| cell.queue(&crate::user::AsynUser::new(0)));
            if self.claim.swap(false, AtomicOrdering::Relaxed) {
                let (_, seq) = cell.queue.pop().unwrap();
                assert!(matches!(cell.claim(seq), Claim::Run));
            }
            let state = cell.lock().state;
            self.seen.lock().push((what, state, requeued));
        }

        fn seen(&self) -> Vec<Seen> {
            std::mem::take(&mut *self.seen.lock())
        }
    }

    impl CellBody for Probe {
        fn process(&self, _: &mut dyn PortCalls) {
            self.callback("process");
        }
        fn unrun(&self, why: Unrun) {
            self.callback(match why {
                Unrun::Canceled => "canceled",
                Unrun::TimedOut => "timed out",
                Unrun::Refused(_) => "refused",
            });
        }
        fn done(self: Arc<Self>) {
            let state = self.cell().lock().state;
            self.seen.lock().push(("done", state, None));
        }
    }

    struct NoPort;
    impl PortCalls for NoPort {
        fn call(
            &mut self,
            _: &mut RequestOp,
            _: crate::user::AsynUser,
        ) -> AsynResult<RequestResult> {
            unreachable!("a probe calls no port")
        }
    }

    fn probe(requeue: bool) -> (Arc<CellQueue>, Arc<Probe>, Arc<RequestCell>) {
        let queue = Arc::new(CellQueue::default());
        let body = Arc::new(Probe {
            requeue,
            ..Probe::default()
        });
        let cell = queue.new_cell(body.clone());
        body.cell.set(Arc::downgrade(&cell)).unwrap();
        (queue, body, cell)
    }

    const ACTIVE_QUEUED: CellState = CellState::ActiveQueued { callbacks: 1 };

    /// C clears `isQueued` before `timeoutUser` (asynManager.c:684, :689), so
    /// `queueRequest` from inside it is accepted (:1586-1590) — for each of
    /// the three ways a queued request leaves without running.
    #[test]
    fn a_requeue_from_inside_unrun_is_accepted() {
        fn cancel(cell: &RequestCell, _: u64) {
            assert!(cell.cancel());
        }
        fn leave(cell: &RequestCell, seq: u64) {
            // The actor took the entry and refuses it.
            assert_eq!(cell.queue.pop().unwrap().1, seq);
            let port = String::new();
            cell.leave(seq, AsynError::QueueTimeout { port });
        }
        type Exit = fn(&RequestCell, u64);
        let exits: [(&str, Exit); 3] = [
            ("canceled", cancel),
            ("timed out", RequestCell::expire),
            ("timed out", leave),
        ];
        for (what, exit) in exits {
            let (queue, body, cell) = probe(true);
            cell.queue(&crate::user::AsynUser::new(0)).unwrap();
            let seq = cell.request().seq;
            exit(&cell, seq);
            assert_eq!(
                body.seen(),
                [
                    (what, ACTIVE_QUEUED, Some(Ok(()))),
                    ("done", ACTIVE_QUEUED, None)
                ],
            );
            assert_eq!(cell.lock().state, CellState::Queued);
            // The left entry is unlinked, or was the actor's (`leave`); only
            // the requeued one is on the queue, and it is the one that runs.
            let (_, next) = queue.pop().unwrap();
            assert!(queue.pop().is_none());
            assert_ne!(next, seq);
            assert!(cell.is_gone(seq));
            assert!(matches!(cell.claim(next), Claim::Run));
        }
    }

    /// The refusal is `isQueued` only: queued, or queued again while a
    /// callback runs.
    #[test]
    fn a_queued_cell_refuses_a_second_request() {
        let user = crate::user::AsynUser::new(0);
        let (queue, _body, cell) = probe(false);
        cell.queue(&user).unwrap();
        assert_eq!(cell.queue(&user), Err(QueueRefusal::AlreadyQueued));
        let (_, seq) = queue.pop().unwrap();
        assert!(matches!(cell.claim(seq), Claim::Run));
        cell.queue(&user).unwrap();
        assert_eq!(cell.lock().state, ACTIVE_QUEUED);
        assert_eq!(cell.queue(&user), Err(QueueRefusal::AlreadyQueued));
    }

    /// A queue deadline past `Instant`'s range never fires; arming it must
    /// not overflow `Instant::now() + timeout`.
    #[test]
    fn an_unrepresentable_queue_deadline_arms_without_panicking() {
        let (queue, _body, cell) = probe(false);
        let user = crate::user::AsynUser::new(0).with_queue_timeout(std::time::Duration::MAX);
        cell.queue(&user).unwrap();
        assert!(cell.cancel());
        assert!(queue.pop().is_none());
    }

    /// asynManager.c:1592-1597: a queue timeout needs a timeout callback.
    #[test]
    fn a_queue_timeout_without_a_timeout_user_is_refused() {
        struct NoTimeoutUser;
        impl CellBody for NoTimeoutUser {
            fn process(&self, _: &mut dyn PortCalls) {}
            fn unrun(&self, _: Unrun) {}
            fn done(self: Arc<Self>) {}
            fn timeout_user(&self) -> bool {
                false
            }
        }
        let queue = Arc::new(CellQueue::default());
        let cell = queue.new_cell(Arc::new(NoTimeoutUser));
        let timed =
            crate::user::AsynUser::new(0).with_queue_timeout(std::time::Duration::from_secs(1));
        assert_eq!(cell.queue(&timed), Err(QueueRefusal::NoTimeoutUser));
        assert_eq!(cell.lock().state, CellState::Idle);
        cell.queue(&crate::user::AsynUser::new(0)).unwrap();
    }

    /// C `state == callbackActive` with `isQueued` clear: the callback may
    /// queue the cell again, and `done` is the last of the callback, as C's
    /// `processUser` returns before `callbackIdle` (asynManager.c:935-937).
    #[test]
    fn done_ends_a_callback_that_was_active() {
        let (queue, body, cell) = probe(true);
        cell.queue(&crate::user::AsynUser::new(0)).unwrap();
        let (_, seq) = queue.pop().unwrap();
        assert!(matches!(cell.claim(seq), Claim::Run));
        assert_eq!(cell.lock().state, CellState::Active { callbacks: 1 });
        let here = cell.run(&mut NoPort);
        cell.end(here);
        assert_eq!(
            body.seen(),
            [
                ("process", ACTIVE_QUEUED, Some(Ok(()))),
                ("done", ACTIVE_QUEUED, None)
            ],
        );
        assert_eq!(cell.lock().state, CellState::Queued);
        // Without a requeue the callback's end leaves the cell idle.
        let (queue, body, cell) = probe(false);
        cell.queue(&crate::user::AsynUser::new(0)).unwrap();
        let (_, seq) = queue.pop().unwrap();
        assert!(matches!(cell.claim(seq), Claim::Run));
        let here = cell.run(&mut NoPort);
        cell.end(here);
        assert_eq!(
            body.seen(),
            [
                ("process", CellState::Active { callbacks: 1 }, None),
                ("done", CellState::Active { callbacks: 1 }, None)
            ],
        );
        assert_eq!(cell.lock().state, CellState::Idle);
    }

    /// The request an `unrun` queued is claimed by the port thread before
    /// that `unrun` returns: callback-active ends with the second callback.
    #[test]
    fn overlapping_callbacks_end_one_at_a_time() {
        let (_queue, body, cell) = probe(true);
        body.claim.store(true, AtomicOrdering::Relaxed);
        cell.queue(&crate::user::AsynUser::new(0)).unwrap();
        cell.expire(cell.request().seq);
        assert_eq!(
            body.seen(),
            [
                (
                    "timed out",
                    CellState::Active { callbacks: 2 },
                    Some(Ok(()))
                ),
                ("done", CellState::Active { callbacks: 2 }, None)
            ],
        );
        assert_eq!(cell.lock().state, CellState::Active { callbacks: 1 });
        // The claimed request's `process` queues once more as it ends.
        let here = cell.run(&mut NoPort);
        cell.end(here);
        assert_eq!(
            body.seen(),
            [
                ("process", ACTIVE_QUEUED, Some(Ok(()))),
                ("done", ACTIVE_QUEUED, None)
            ],
        );
        assert_eq!(cell.lock().state, CellState::Queued);
    }

    /// A request the closed queue refused was never queued: nothing can
    /// cancel it, and a requeue from the shutdown's `unrun` is refused for the
    /// shutdown, not as already queued.
    #[test]
    fn a_shut_down_refusal_leaves_nothing_queued() {
        let user = crate::user::AsynUser::new(0);
        let (queue, body, cell) = probe(true);
        cell.queue(&user).unwrap();
        queue.close();
        assert_eq!(
            body.seen(),
            [
                (
                    "refused",
                    CellState::Active { callbacks: 1 },
                    Some(Err(QueueRefusal::ShutDown))
                ),
                ("done", CellState::Active { callbacks: 1 }, None)
            ],
        );
        assert_eq!(cell.queue(&user), Err(QueueRefusal::ShutDown));
        assert_eq!(cell.lock().state, CellState::Idle);
        assert!(!cell.cancel());
        assert!(body.seen().is_empty());
    }

    use super::*;

    #[test]
    fn cancel_succeeds_only_while_queued() {
        // C `wasQueued==1`: a still-queued request is cancelled and removed.
        let token = CancelToken::new();
        assert!(!token.is_cancelled());
        assert!(token.cancel(), "a queued request reports wasQueued==true");
        assert!(token.is_cancelled());
        // The executor then refuses to run it (it was removed from the queue).
        assert!(
            !token.begin_running(),
            "a cancelled request is not claimed for execution"
        );
    }

    #[test]
    fn cancel_after_begin_running_is_noop() {
        // C `wasQueued==0` while `callbackActive`: the I/O runs to completion.
        let token = CancelToken::new();
        assert!(
            token.begin_running(),
            "the executor claims a queued request"
        );
        assert!(
            !token.cancel(),
            "a cancel during execution reports wasQueued==false"
        );
        assert!(
            !token.is_cancelled(),
            "the running I/O is not treated as cancelled"
        );
        token.finish();
        assert!(!token.is_cancelled(), "the completed I/O applies normally");
    }

    #[test]
    fn cancel_after_finish_is_noop() {
        // C `wasQueued==0` after the callback finished: nothing to cancel.
        let token = CancelToken::new();
        assert!(token.begin_running());
        token.finish();
        assert!(
            !token.cancel(),
            "a cancel after completion reports wasQueued==false"
        );
        assert!(!token.is_cancelled());
    }

    #[test]
    fn begin_running_reclaims_token_for_next_phase() {
        // A WriteRead plan threads one token through two phases; the read phase
        // re-claims the token the write phase finished.
        let token = CancelToken::new();
        assert!(token.begin_running(), "write phase claims the queued token");
        token.finish();
        assert!(
            token.begin_running(),
            "read phase re-claims the finished token"
        );
        token.finish();
        assert!(!token.is_cancelled());
    }

    #[test]
    fn cancel_is_terminal_across_phases() {
        // Once cancelled while queued, no later phase may run.
        let token = CancelToken::new();
        assert!(token.cancel());
        assert!(!token.begin_running(), "cancelled is terminal");
        assert!(token.is_cancelled());
    }

    #[test]
    fn octet_read_chain_keeps_the_taken_back_byte() {
        use crate::interpose::{EomReason, OctetReadResult};
        let r = OctetRead::from_chain(
            vec![0; 4],
            OctetReadResult {
                nbytes_transferred: 0,
                eom_reason: EomReason::EOS,
                taken_back: 1,
                status: Ok(()),
            },
        );
        assert_eq!(
            (r.nbytes_transferred(), r.taken_back(), r.eom()),
            (0, 1, EomReason::EOS)
        );
    }

    /// The bytes ride beside a failing status, so a timeout after a partial
    /// line still hands them over (asynInterposeEos.c:255-257).
    #[test]
    fn a_failed_read_keeps_its_bytes() {
        use crate::interpose::{EomReason, OctetReadResult};
        let r = OctetRead::from_chain(
            b"abcxx".to_vec(),
            OctetReadResult {
                nbytes_transferred: 3,
                eom_reason: EomReason::empty(),
                taken_back: 0,
                status: Err(AsynError::Status {
                    status: AsynStatus::Timeout,
                    message: "timeout".into(),
                }),
            },
        );
        let (data, status) = r.into_parts();
        assert_eq!(data, b"abc");
        assert_eq!(status.unwrap_err().status(), AsynStatus::Timeout);
    }
}
