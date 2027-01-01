//! Async-friendly handle for submitting requests to a port actor.
//!
//! [`PortHandle`] is a lightweight, cloneable handle that sends requests to the
//! actor via an mpsc channel and receives replies via oneshot channels.

// RTEMS-EXEC-MODEL-ALLOW(9): checked, not waived — all 9 ran and passed
// on the exec backend (measured on this tree:
// `EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run -p asyn-rs
// --all-features`, 1266/1266). asyn-rs became a census subject when its
// `build.rs` began deriving `tokio_backend`; nothing here builds a CA
// server, and the reactor these obtain comes from `#[tokio::test]`
// itself, which the backend does not remove.

use epics_libcom_rs::SharedArray;
use epics_libcom_rs::runtime::task::run_blocking;
use epics_libcom_rs::runtime::time::deadline_from_now;

use crate::param::ParamValue;
use std::any::Any;
use std::cell::Cell;
use std::future::Future;
use std::pin::pin;
use std::sync::{Arc, Mutex};
use std::task::{Context, Poll, Wake, Waker};
use std::time::{Duration, Instant, SystemTime};

use epics_libcom_rs::runtime::sync::mpsc;
use tokio::sync::oneshot;

use crate::error::{AsynError, AsynResult, AsynStatus};
use crate::interfaces::{InterfaceType, Registered};
use crate::interrupt::InterruptManager;
use crate::port::QueueGate;
use crate::port::{DrvUserInfo, DrvUserRequest, PortDriver};
use crate::port_actor::{ActorId, ActorLink, ActorMessage, Claimed, Lend};
use crate::request::{
    AnswerHold, CancelToken, DriverCall, PortCalls, PortLockCall, RequestOp, RequestResult,
    ScopeGuard, SectionCallbacks, SectionScope,
};
use crate::trace::TraceManager;
use crate::user::{AsynUser, QueueDeadline};

/// Park the calling thread until `fut` resolves or `deadline` passes, from
/// *any* context.
///
/// `deadline` is what makes a blocking wait bounded, and it is taken here
/// rather than layered above because this parking executor drives no reactor:
/// there is no timer to race the future against, so the bound has to live in
/// the park itself (`park_timeout`). A `None` deadline parks until the future
/// resolves and is only correct where something *else* already bounds it —
/// [`PortHandle::blocking`] names the one such caller and why.
///
/// Deliberately not one of tokio's blocking shims. Every one of them vetoes
/// some context this framework actually runs in:
///
/// - `Handle::block_on`, `mpsc::blocking_send` and `oneshot::blocking_recv`
///   panic when called from inside a runtime;
/// - `task::block_in_place` panics unless the runtime is *multi-threaded* —
///   and the framework's own runtimes are not. Both `PortActor` (port_actor.rs)
///   and `ad_core_rs::runtime::run_thread_named` build `new_current_thread`
///   runtimes, so every blocking device-I/O call made from a driver's own task
///   panicked that thread. It panics on a multi-threaded one too, inside a
///   `LocalSet` on its `block_on` thread ([`run_blocking`] knows both).
///
/// The futures driven here are `tokio::sync` primitives (an mpsc send and a
/// oneshot receive), which are documented as runtime-agnostic: polling them
/// needs no reactor and no timer, so a bare parking executor is both sufficient
/// and incapable of panicking on a runtime-flavour check.
///
/// The future runs outside the enclosing tokio task's coop budget. Inside a
/// task, a `tokio::sync` poll past the budget returns `Pending` and hands its
/// waker to the scheduler, and the scheduler never runs while this thread is
/// parked, so the wait would never end.
fn park_on<F: Future>(fut: F, deadline: Option<Instant>) -> Option<F::Output> {
    let mut fut = pin!(tokio::task::unconstrained(fut));
    let drive = crate::runtime::task::ThreadDrive::enter();
    let mut cx = Context::from_waker(drive.waker());
    loop {
        // Polled before the deadline is consulted, so a reply that landed
        // exactly at the deadline is delivered rather than discarded.
        match fut.as_mut().poll(&mut cx) {
            Poll::Ready(value) => return Some(value),
            // A spurious unpark just re-polls, which is always sound.
            Poll::Pending => {
                if deadline.is_some_and(|deadline| Instant::now() >= deadline) {
                    return None;
                }
                drive.park(deadline);
            }
        }
    }
}

/// Block the calling thread on a reply that only the port actor can produce.
///
/// The actor runs on its own OS thread, so the reply arrives no matter what the
/// caller's runtime is doing — parking the caller can stall the caller's own
/// runtime, but never the thread that owes us the answer. The one context where
/// that reasoning fails (the caller *is* the actor) is refused up front by
/// [`guard_reentrant`], never reached here.
fn block_on_reply<F: Future>(fut: F, deadline: Option<Instant>) -> Option<F::Output> {
    run_blocking(|| park_on(fut, deadline))
}

/// Block until `fut` resolves or `deadline` passes; `None` means it passed.
///
/// The bound is a parameter, not an option, so a caller cannot reach an
/// unbounded wait by leaving something out — the only way to park without a
/// deadline is to name [`block_on_prebounded_reply`] and satisfy its
/// precondition.
fn block_on_reply_until<F: Future>(fut: F, deadline: Instant) -> Option<F::Output> {
    block_on_reply(fut, Some(deadline))
}

/// Block until `fut` resolves, with no deadline of our own.
///
/// Precondition, which the name exists to make the caller state out loud:
/// `fut` must already resolve on its own bound: a request's reply does at its
/// `AsynUser::queue_timeout`, so a deadline here would be a second, competing
/// bound on the same wait, and an [`AnswerHold`] when the work it waits for
/// ends, however it does.
pub(crate) fn block_on_prebounded_reply<F: Future>(fut: F) -> F::Output {
    // Not a guard against an impossible state: `park_on` returns `None` only
    // for a `Some` deadline, and this function is the sole `None` site.
    block_on_reply(fut, None).expect("a park with no deadline cannot expire")
}

/// Refuse a blocking wait the calling thread could never be woken from.
///
/// **Invariant:** a blocking call MUST NOT park a thread whose progress the
/// reply depends on. Exactly one thread produces the reply — port `port_name`'s
/// actor — so the question is not *"am I inside a runtime?"* (the old, wrong
/// predicate: it is neither necessary nor sufficient) but *"am I this port's
/// actor?"*. If it is us, the request we would block on is the request we would
/// have to run, and no amount of waiting can resolve that.
///
/// This is reported as an error rather than being made unrepresentable by the
/// type system: a `PortHandle` reaches a driver through shared state
/// (registries, `Arc`s, callbacks set up long after the port is built), so
/// "this handle points at me" is not knowable at any call site the compiler can
/// see. The error names the fix.
///
/// Says whether the thread holds another port.
fn guard_reentrant(actor: ActorId, port_name: &str, what: &str) -> AsynResult<bool> {
    if FORBIDDEN.with(|ports| ports.borrow().iter().any(|p| p == port_name)) {
        let message = format!(
            "{what} called on port {port_name} by a thread inside a ForbidBlocking \
             scope for it: the scope's owner applies the step itself once the scope ends"
        );
        // A step that waits on its own port's owner deadlocks only on some
        // interleavings; fail every time where a test can see it.
        if cfg!(debug_assertions) {
            panic!("{message}");
        }
        return Err(AsynError::Status {
            status: AsynStatus::Error,
            message,
        });
    }
    let holds = HELD.with(|held| {
        let held = held.borrow();
        (!held.is_empty()).then(|| held.contains(&actor))
    });
    if holds == Some(true) {
        return Err(AsynError::Status {
            status: AsynStatus::Error,
            message: format!(
                "{what} called on port {port_name} by a thread holding its driver: the \
                 request would wait for its own release. Run the step through \
                 DriverHold::run instead."
            ),
        });
    }
    if crate::port_actor::current_actor() == Some(actor) {
        return Err(AsynError::Status {
            status: AsynStatus::Error,
            message: format!(
                "{what} called on port {port_name} from that port's own actor thread: \
                 a driver cannot make a blocking request to itself — the actor would \
                 have to service the very request it is blocked on. Call the driver \
                 method directly instead of going back through the port, or submit \
                 the request from another thread or task."
            ),
        });
    }
    Ok(holds.is_some())
}

thread_local! {
    /// The ports whose driver this thread holds through a [`DriverHold`].
    static HELD: std::cell::RefCell<Vec<ActorId>> = const { std::cell::RefCell::new(Vec::new()) };
    /// The ports that wait for the work this thread does [`off_port`].
    static LEFT: std::cell::RefCell<Vec<ActorId>> = const { std::cell::RefCell::new(Vec::new()) };
    /// The port this thread is [`Serving`].
    static SERVES: Cell<Option<ActorId>> = const { Cell::new(None) };
    /// The ports this thread is inside a [`ForbidBlocking`] scope for.
    static FORBIDDEN: std::cell::RefCell<Vec<String>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// Marks this thread as one that does a port's work until it drops: the
/// port's own thread, or one the port keeps for its frames
/// ([`PortHandle::serve`]). No other port's section keeps its requests back,
/// since that section's callbacks may be waiting for this port.
#[must_use]
pub struct Serving {
    outer: Option<ActorId>,
    _own: ScopeGuard,
}

impl Serving {
    pub(crate) fn enter(port: ActorId) -> Self {
        Self::of(port, SectionScope::unique())
    }

    /// The thread does `port`'s work for a request of `scope`.
    pub(crate) fn of(port: ActorId, scope: SectionScope) -> Self {
        Self {
            outer: SERVES.with(|serves| serves.replace(Some(port))),
            _own: scope.enter(),
        }
    }
}

impl Drop for Serving {
    fn drop(&mut self) {
        SERVES.with(|serves| serves.set(self.outer));
    }
}

/// Whether the port of `actor` cannot end before this thread returns: its own
/// thread, one that holds it, or one in work it left and has yet to end.
pub(crate) fn waits_for_this_thread(actor: ActorId) -> bool {
    crate::port_actor::current_actor() == Some(actor)
        || HELD.with(|held| held.borrow().contains(&actor))
        || LEFT.with(|left| left.borrow().contains(&actor))
}

/// Counts its port in [`LEFT`] while alive.
struct Left;

impl Left {
    fn enter(port: ActorId) -> Self {
        LEFT.with(|left| left.borrow_mut().push(port));
        Self
    }
}

impl Drop for Left {
    fn drop(&mut self) {
        LEFT.with(|left| left.borrow_mut().pop());
    }
}

/// The port whose work this thread does: the one it holds, else the one it
/// serves.
pub(crate) fn served_port() -> Option<ActorId> {
    HELD.with(|held| held.borrow().last().copied())
        .or_else(|| SERVES.with(Cell::get))
}

/// The scope this thread's requests come from. One of its own while it holds
/// a port, which the work an answer waits for ([`AnswerHold`]) may need.
fn caller_scope() -> SectionScope {
    scope_of_caller(HELD.with(|held| !held.borrow().is_empty()))
}

fn scope_of_caller(holds_a_port: bool) -> SectionScope {
    let scope = SectionScope::current();
    if holds_a_port && scope == SectionScope::default() {
        return SectionScope::unique();
    }
    scope
}

/// While alive, a blocking request from this thread to the port named
/// `port` is a bug: it panics under `debug_assertions` and is refused
/// otherwise. For a lock whose holder the port's own thread can wait on,
/// such as a motor axis lock that the controller port's writes take.
#[must_use]
pub struct ForbidBlocking(());

/// Open a [`ForbidBlocking`] scope for `port`.
pub fn forbid_blocking(port: &str) -> ForbidBlocking {
    FORBIDDEN.with(|ports| ports.borrow_mut().push(port.to_owned()));
    ForbidBlocking(())
}

impl Drop for ForbidBlocking {
    fn drop(&mut self) {
        FORBIDDEN.with(|ports| {
            ports.borrow_mut().pop();
        });
    }
}

/// One count of C's recursive port lock on this thread: the port the actor
/// lent it ([`Lend`]) is given back when the last count drops — C
/// `unlockPort`, the `synchronousLock` release after `processUser`
/// (asynManager.c:1581-1583), a driver's `unlock()`. The thread then waits for
/// the work its requests left to others ([`AnswerHold`]).
pub(crate) struct Holding {
    lend: Arc<Lend>,
    actor: ActorId,
}

impl Holding {
    pub(crate) fn enter(lend: &Arc<Lend>, actor: ActorId) -> Self {
        HELD.with(|held| held.borrow_mut().push(actor));
        Self {
            lend: Arc::clone(lend),
            actor,
        }
    }
}

impl Drop for Holding {
    fn drop(&mut self) {
        let last =
            HELD.with(|held| held.borrow().iter().filter(|a| **a == self.actor).count() == 1);
        // Still counted while given back: the pass's tail `give_back` runs on
        // an actor taken idle reaches the driver, and a call from there into
        // its own port is refused as one from inside a driver call is.
        let answer = if last { self.lend.give_back() } else { None };
        uncount(self.actor);
        wait_for_answer(answer);
    }
}

fn uncount(actor: ActorId) {
    HELD.with(|held| {
        let mut held = held.borrow_mut();
        if let Some(at) = held.iter().rposition(|a| *a == actor) {
            held.remove(at);
        }
    });
}

fn wait_for_answer(answer: Option<AnswerHold>) {
    if let Some(answer) = answer
        && caller_scope() == SectionScope::default()
    {
        let (done_tx, done) = oneshot::channel::<()>();
        answer.then(move || drop(done_tx));
        let _ = block_on_prebounded_reply(done);
    }
}

/// The port lock [`SyncIOHandle::queue_lock_port`] took; dropping it is C's
/// `queueUnlockPort`. Tied to the thread that took it: only that thread's
/// requests run inside the lock.
///
/// [`SyncIOHandle::queue_lock_port`]: crate::sync_io::SyncIOHandle::queue_lock_port
#[must_use = "dropping it unlocks the port"]
pub struct PortLock {
    _holding: Holding,
    _thread: std::marker::PhantomData<*const ()>,
}

/// Run `work` with the port this thread holds through `lend` let go, then hold
/// it again. A thread that holds it more than once keeps it, as C's one
/// `unlock()` of a recursive lock does. Meanwhile the thread does the port's
/// work in a scope of its own, or in the one its request came from: what it
/// asks of the port gets in, and so does its return.
pub(crate) fn off_port<R>(lend: &Lend, work: impl FnOnce() -> R) -> AsynResult<R> {
    let port = lend.with(|actor| actor.id())?;
    let (at, holds) = HELD.with(|held| {
        let held = held.borrow();
        let holds = held.iter().filter(|a| **a == port).count();
        (held.iter().rposition(|a| *a == port), holds)
    });
    let Some(at) = at.filter(|_| holds == 1) else {
        return Ok(work());
    };
    let answer = lend.leave()?;
    HELD.with(|held| held.borrow_mut().remove(at));
    let scope = scope_of_caller(true);
    let _serving = Serving::of(served_port().unwrap_or(port), scope);
    let _left = Left::enter(port);
    let done = work();
    lend.take_again(scope, answer)?;
    HELD.with(|held| held.borrow_mut().insert(at, port));
    Ok(done)
}

/// The driver lock [`PortHandle::hold_driver_blocking`] took; dropping it is
/// C's `unlock()`. Tied to the thread that took it, as a C mutex is.
pub struct DriverHold<D: PortDriver> {
    port: PortHandle,
    /// This hold's count of the port lent to this thread. `None` while
    /// [`Self::unlocked`] waits.
    _holding: Option<Locked>,
    /// Set once a re-take after [`Self::unlocked`] found the port gone.
    ended: bool,
    _driver: std::marker::PhantomData<fn(&mut D)>,
    _thread: std::marker::PhantomData<*const ()>,
}

/// The driver's `lock()` on a port this thread holds: `drvUserCreate` waits
/// for it too, which a `lockPort` does not keep out.
struct Locked(Holding);

impl Locked {
    fn enter(holding: Holding) -> Self {
        holding.lend.lock_driver();
        Self(holding)
    }
}

impl Drop for Locked {
    fn drop(&mut self) {
        self.0.lend.unlock_driver();
    }
}

impl<D: PortDriver> DriverHold<D> {
    /// Run `f` on the driver inside the hold and return what it returns.
    pub fn run<R: Send + 'static>(
        &mut self,
        f: impl FnOnce(&mut D) -> R + Send + 'static,
    ) -> AsynResult<R> {
        if self.ended {
            return Err(AsynError::Status {
                status: AsynStatus::Error,
                message: format!("port {}: the driver hold ended", self.port.port_name),
            });
        }
        self.port
            .lend
            .with_driver::<D, R>(f)?
            .ok_or_else(|| self.port.wrong_driver::<D>())
    }

    /// C `unlock()` … `lock()` around `wait`. A port gone by the re-take
    /// leaves the hold ended: every later [`Self::run`] errors.
    pub fn unlocked<R>(&mut self, wait: impl FnOnce() -> R) -> R {
        self._holding = None;
        let r = wait();
        match Self::enter(&self.port) {
            Ok(holding) => self._holding = Some(holding),
            Err(_) => self.ended = true,
        }
        r
    }

    fn enter(port: &PortHandle) -> AsynResult<Locked> {
        let holding = Locked::enter(port.hold("hold_driver_blocking")?);
        port.lend
            .with_driver::<D, _>(|_| ())?
            .ok_or_else(|| port.wrong_driver::<D>())?;
        Ok(holding)
    }
}

/// Async completion handle returned by [`PortHandle::try_submit`].
///
/// Implements `Future` for async waiting, plus `wait_blocking()` for sync callers.
pub struct AsyncCompletionHandle {
    rx: oneshot::Receiver<AsynResult<RequestResult>>,
    /// The actor that owes this reply — see [`guard_reentrant`].
    actor: ActorId,
    port_name: Arc<str>,
}

impl AsyncCompletionHandle {
    /// Block the current thread until the result arrives or `timeout` expires.
    ///
    /// `timeout` bounds the wait, not the request: a request the actor has
    /// already begun keeps running, exactly as C's `queueTimeoutCallback`
    /// (`asynManager.c:649-703`) leaves a dequeued request alone — it returns
    /// at once on `!puserPvt->isQueued` (`:657-663`). What expiry
    /// buys the caller is an `asynTimeout` to report instead of a thread
    /// parked for good.
    ///
    /// Dropping the reply receiver on expiry is safe: the actor sends its
    /// reply with `let _ = reply.send(..)` and does not care that nobody is
    /// listening.
    ///
    /// Errors instead of deadlocking if called from the port's own actor
    /// thread — that actor is the thread that would have to produce the reply.
    pub fn wait_blocking(self, timeout: Duration) -> AsynResult<RequestResult> {
        guard_reentrant(self.actor, &self.port_name, "wait_blocking")?;
        let port_name = self.port_name.clone();
        block_on_reply_until(self, deadline_from_now(timeout)).unwrap_or_else(|| {
            Err(AsynError::Status {
                status: AsynStatus::Timeout,
                message: format!(
                    "wait_blocking timed out after {timeout:?} waiting for port {port_name} \
                     to complete the request"
                ),
            })
        })
    }
}

impl std::future::Future for AsyncCompletionHandle {
    type Output = AsynResult<RequestResult>;

    fn poll(
        mut self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<Self::Output> {
        match std::pin::Pin::new(&mut self.rx).poll(cx) {
            std::task::Poll::Ready(Ok(result)) => std::task::Poll::Ready(result),
            std::task::Poll::Ready(Err(_)) => std::task::Poll::Ready(Err(AsynError::Status {
                status: AsynStatus::Error,
                message: "actor dropped reply channel".into(),
            })),
            std::task::Poll::Pending => std::task::Poll::Pending,
        }
    }
}

/// How [`PortHandle::submit_message`]'s request waits in the port's queue.
type NewMessage = fn(
    RequestOp,
    AsynUser,
    CancelToken,
    oneshot::Sender<AsynResult<RequestResult>>,
    SectionScope,
) -> ActorMessage;

/// Cloneable async handle to a port actor.
///
/// All methods construct the appropriate [`RequestOp`], send it to the actor,
/// and return a completion handle.
#[derive(Clone)]
pub struct PortHandle {
    tx: mpsc::UnboundedSender<ActorMessage>,
    port_name: Arc<str>,
    /// Identity of the actor on the receiving end of `tx`. Every blocking entry
    /// point compares it against the calling thread — see [`guard_reentrant`].
    actor: ActorId,
    /// The actor's [`crate::request::RequestCell`] queue — see [`Self::new_cell`].
    cells: Arc<crate::request::CellQueue>,
    /// The port-level half of C `queueRequest`'s gate, over the actor's own
    /// cells — see `queue_gate` (feature `epics`).
    gate: QueueGate,
    /// The port's device list, which C's `connectDevice` reaches on the
    /// binding thread — see [`Self::connect_device`].
    devices: crate::port::DeviceTable,
    interrupts: Arc<InterruptManager>,
    can_block: bool,
    /// See [`crate::port::PortDriverBase::callback_thread`].
    callback_thread: bool,
    multi_device: bool,
    max_addr: i32,
    get_address: crate::port::GetAddress,
    /// The port's interface registry — the driver's
    /// [`crate::port::PortDriverBase::interface_mask`], taken from the actor's
    /// link. C's asynManager keeps the same thing as the list of
    /// `registerInterface` calls the driver made, and clients ask for it with
    /// `findInterface` (asynManager.c:1470-1514); asynRecord uses it to fill
    /// OCTETIV / I32IV / UI32IV / F64IV / OPTIONIV / GPIBIV
    /// (asynRecord.c:1177-1240).
    interfaces: Registered,
    /// The trace manager the port's driver was bound to
    /// (`PortServices::bind` at `create_port_runtime`) — C's per-port
    /// `tracePvt`, reached through the port. The registry publishes this one
    /// for `asynSetTraceMask` / asynRecord `TMSK`, so a mask set by name lands
    /// in the manager the driver's `trace_print` reads; handing the registry
    /// a second manager at registration is what made those masks silent.
    trace: Arc<TraceManager>,
    sync_lock: crate::port_actor::SyncLock,
    input_eos: crate::port_actor::InputEos,
    /// Where the actor lends itself to a thread C runs the request on.
    lend: Arc<Lend>,
}

/// A [`PortHandle`] that does not keep its port alive: the actor ends once
/// every `PortHandle` is gone, as it would without this one. For a port's own
/// helper thread, which C holds as `this` and so never keeps the port up.
#[derive(Clone)]
pub struct WeakPortHandle {
    tx: mpsc::WeakUnboundedSender<ActorMessage>,
    port_name: Arc<str>,
    actor: ActorId,
    cells: Arc<crate::request::CellQueue>,
    gate: QueueGate,
    devices: crate::port::DeviceTable,
    interrupts: Arc<InterruptManager>,
    can_block: bool,
    /// See [`crate::port::PortDriverBase::callback_thread`].
    callback_thread: bool,
    multi_device: bool,
    max_addr: i32,
    get_address: crate::port::GetAddress,
    interfaces: Registered,
    trace: Arc<TraceManager>,
    sync_lock: crate::port_actor::SyncLock,
    input_eos: crate::port_actor::InputEos,
    /// Where the actor lends itself to a thread C runs the request on.
    lend: Arc<Lend>,
}

impl WeakPortHandle {
    /// Wake the actor with nothing queued, so it publishes a connection edge
    /// the link's owner moved off the port thread
    /// ([`crate::port::PortDriverBase::sync_connection_edge`]).
    pub(crate) fn wake(&self) {
        self.cells.nudge();
    }

    /// Whether the port cannot end before this thread returns: the port's own
    /// thread, or one that is in a request of it.
    pub fn waits_for_this_thread(&self) -> bool {
        waits_for_this_thread(self.actor)
    }

    /// The handle, or `None` once the last [`PortHandle`] has dropped.
    pub fn upgrade(&self) -> Option<PortHandle> {
        Some(PortHandle {
            tx: self.tx.upgrade()?,
            port_name: self.port_name.clone(),
            actor: self.actor,
            cells: self.cells.clone(),
            gate: self.gate.clone(),
            devices: self.devices.clone(),
            interrupts: self.interrupts.clone(),
            can_block: self.can_block,
            callback_thread: self.callback_thread,
            multi_device: self.multi_device,
            max_addr: self.max_addr,
            get_address: self.get_address,
            interfaces: self.interfaces.clone(),
            trace: self.trace.clone(),
            sync_lock: self.sync_lock.clone(),
            input_eos: self.input_eos.clone(),
            lend: self.lend.clone(),
        })
    }
}

/// What [`PortHandle::queue_request`] did with the cell.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum QueueOutcome {
    /// Linked on the port's queue; its body runs on the port thread.
    Queued,
    /// The port cannot block: the body already ran.
    Ran,
}

impl PortHandle {
    /// `actor` must be the link of the actor owning `tx`'s receiving end
    /// (`PortActor::link`), so that a blocking caller can recognise a
    /// re-entrant call from that actor's own thread and a queueing caller reads
    /// that port's gate.
    pub(crate) fn new(
        tx: mpsc::UnboundedSender<ActorMessage>,
        port_name: String,
        interrupts: Arc<InterruptManager>,
        actor: ActorLink,
        trace: Arc<TraceManager>,
    ) -> Self {
        // The one place a port meets the trace it reads, so its trace
        // exceptions reach its exception users from the moment it exists.
        trace.bind_announcer(&port_name, actor.devices.announcer());
        Self {
            tx,
            port_name: port_name.into(),
            actor: actor.id,
            cells: actor.cells,
            gate: actor.gate,
            devices: actor.devices,
            interrupts,
            can_block: false,
            callback_thread: false,
            multi_device: false,
            max_addr: 1,
            get_address: crate::port::port_get_address,
            interfaces: actor.interfaces,
            trace,
            sync_lock: actor.sync_lock,
            input_eos: actor.input_eos,
            lend: actor.lend,
        }
    }

    /// A handle that does not keep the port alive — see [`WeakPortHandle`].
    pub fn downgrade(&self) -> WeakPortHandle {
        WeakPortHandle {
            tx: self.tx.downgrade(),
            port_name: self.port_name.clone(),
            actor: self.actor,
            cells: self.cells.clone(),
            gate: self.gate.clone(),
            devices: self.devices.clone(),
            interrupts: self.interrupts.clone(),
            can_block: self.can_block,
            callback_thread: self.callback_thread,
            multi_device: self.multi_device,
            max_addr: self.max_addr,
            get_address: self.get_address,
            interfaces: self.interfaces.clone(),
            trace: self.trace.clone(),
            sync_lock: self.sync_lock.clone(),
            input_eos: self.input_eos.clone(),
            lend: self.lend.clone(),
        }
    }

    /// The port's trace manager — see the field.
    pub fn trace(&self) -> &Arc<TraceManager> {
        &self.trace
    }

    /// The trace linkage a user connected to this port carries — what
    /// `PortActor` stamps on every request it runs, made
    /// available to a layer that prints on the port's behalf without a
    /// request in flight (device support, C `pPvt->pasynUser`).
    pub fn user_trace(&self) -> crate::user::UserTrace {
        crate::user::UserTrace {
            manager: self.trace.clone(),
            port: self.port_name.clone(),
        }
    }

    /// Does the port implement this interface? The port's `findInterface`
    /// (asynManager.c:1470-1514).
    pub fn has_interface(&self, iface: InterfaceType) -> bool {
        self.interfaces.mask().has(iface)
    }

    /// Set whether this port can perform blocking I/O.
    pub fn set_can_block(&mut self, can_block: bool) {
        self.can_block = can_block;
    }

    /// Whether this port can perform blocking I/O.
    pub fn can_block(&self) -> bool {
        self.can_block
    }

    /// Record the driver's [`crate::port::PortDriverBase::callback_thread`].
    pub(crate) fn set_callback_thread(&mut self, callback_thread: bool) {
        self.callback_thread = callback_thread;
    }

    /// Whether the port is swept at the interrupt edge — see
    /// [`crate::port::PortDriverBase::callback_thread`].
    pub(crate) fn has_callback_thread(&self) -> bool {
        self.callback_thread
    }

    /// Record the port's multi-device capability, address count and
    /// `getAddress`. Called by the runtime layer at handle construction so
    /// they reflect the driver's `PortFlags::multi_device`,
    /// `PortDriverBase::max_addr` and [`crate::port::PortDriverBase::get_address_rule`].
    pub fn set_capabilities(
        &mut self,
        multi_device: bool,
        max_addr: i32,
        get_address: crate::port::GetAddress,
    ) {
        self.multi_device = multi_device;
        self.max_addr = max_addr.max(1);
        self.get_address = get_address;
    }

    /// Whether this port is multi-device. C parity:
    /// `pasynManager::isMultiDevice` (`asynManager.c::isMultiDevice`)
    /// — used by clients to decide whether to address sub-units
    /// individually or always pass `addr=0`.
    pub fn is_multi_device(&self) -> bool {
        self.multi_device
    }

    /// C `findDpCommon` (asynManager.c:538-545) as a key: which `dpCommon` an
    /// operation carrying `addr` lands on — `Some(addr)` for a device of a
    /// multi-device port, `None` for the port's own slot.
    ///
    /// Callers that need the distinction (an `asynRecord` deciding whether its
    /// trace writes address a device) ask here rather than re-deriving it from
    /// [`Self::is_multi_device`]; the ops themselves need not ask at all, since
    /// the actor resolves the addr they carry.
    pub fn dp_addr(&self, addr: i32) -> Option<i32> {
        crate::port::dp_common_key(self.multi_device, addr)
    }

    /// The parameter list a client at `addr` reads: the driver's
    /// [`crate::port::GetAddress`]. C's interrupt match ignores its status
    /// and compares the address it left (asynPortDriver.cpp:627-630).
    pub fn param_list(&self, addr: i32) -> i32 {
        let space = crate::port::AddressSpace {
            multi_device: self.multi_device,
            max_addr: self.max_addr as usize,
        };
        (self.get_address)(space, addr).unwrap_or_else(|address| address)
    }

    /// Maximum sub-device address (exclusive upper bound).
    /// Mirrors C `pport->numAddr` / the `maxAddr` constructor
    /// argument of `asynPortDriver`. Always at least 1.
    pub fn max_addr(&self) -> i32 {
        self.max_addr
    }

    /// C `queueRequest(pasynUser, priority, …)`'s refusals
    /// (asynManager.c:1538-1554) for `user`, at the priority it carries,
    /// answered on the calling thread from the port's own state as C answers
    /// them under `asynManagerLock` before anything is queued. The refusal is
    /// an [`AsynError::QueueRefused`], as the actor's.
    #[cfg(feature = "epics")]
    pub(crate) fn queue_gate(&self, user: &AsynUser) -> Result<(), crate::error::QueueRefusal<'_>> {
        self.gate.check(user.connect_check(self.multi_device))
    }

    /// A preallocated request on this port that runs `body` — C
    /// `createAsynUser(processUser, timeoutUser)` + `connectDevice`. Queueing it
    /// ([`crate::request::RequestCell::queue`]) allocates nothing.
    pub fn new_cell(
        &self,
        body: Arc<dyn crate::request::CellBody>,
    ) -> Arc<crate::request::RequestCell> {
        self.cells.new_cell(body)
    }

    /// C `pasynManager->queueRequest` for a cell from [`Self::new_cell`]: the
    /// port's enabled/connected refusals on the calling thread, then
    /// [`crate::request::RequestCell::queue`]. A dset whose `processUser` makes
    /// several calls under one queue entry (devDigitelPump, devVacSen) queues
    /// through this and ends its record's cycle from the cell's body.
    ///
    /// On a port without `ASYN_CANBLOCK` the body has run, with nothing else
    /// on the port in between, when this returns [`QueueOutcome::Ran`]
    /// (asynManager.c:1555-1584; see [`RequestOp::CellInline`]); a refusal of
    /// that branch is returned here, as C's `queueRequest` returns it.
    pub fn queue_request(
        &self,
        cell: &Arc<crate::request::RequestCell>,
        user: &AsynUser,
    ) -> AsynResult<QueueOutcome> {
        self.gate.check(user.connect_check(self.multi_device))?;
        if !self.can_block {
            self.run_cell(cell, user)?;
            return Ok(QueueOutcome::Ran);
        }
        cell.queue(user)?;
        Ok(QueueOutcome::Queued)
    }

    /// `cell`'s body run to completion before this returns, as one request:
    /// one gate, then every call the body makes straight to the driver — C
    /// `queueRequest`'s synchronous branch (asynManager.c:1555-1584). On a
    /// blocking port it waits its turn in the queue; that is for a caller with
    /// no completion to re-enter.
    pub(crate) fn run_cell(
        &self,
        cell: &Arc<crate::request::RequestCell>,
        user: &AsynUser,
    ) -> AsynResult<()> {
        let mut user = AsynUser::new(user.reason)
            .with_addr(user.addr)
            .with_priority(user.priority);
        user.block_token = Some(cell.block_token());
        self.submit_blocking(RequestOp::CellInline(Arc::clone(cell)), user)
            .map(drop)
    }

    /// Whether `cell` queues on this port.
    pub fn owns_cell(&self, cell: &crate::request::RequestCell) -> bool {
        cell.queues_on(&self.cells)
    }

    /// Port name this handle is connected to.
    pub fn port_name(&self) -> &str {
        &self.port_name
    }

    /// Whether the port actor is gone — its receiver has been dropped, so no
    /// further request can ever complete.
    ///
    /// A driver's background task (a periodic poller) uses this as its
    /// shutdown signal: the C analogue is the `modbusExiting_` /
    /// `pasynManager->shutdown` flag a driver thread tests to leave its loop
    /// (`drvModbusAsyn.cpp:1637`). It is the *only* condition that ends such a
    /// loop — a failing request is a device error, not a shutdown.
    pub fn is_closed(&self) -> bool {
        self.tx.is_closed()
    }

    /// What C `getInputEos` answers `user`, the terminator or the status the
    /// driver or its EOS layer refuses with, without waiting for the port:
    /// C's callers call it on their own thread with no queued request
    /// (AsynDriverInterface.cc:450-457), and an interrupt callback inside the
    /// driver's read asks while the port thread holds it.
    pub fn get_input_eos(&self, user: &AsynUser) -> AsynResult<Vec<u8>> {
        let addr = crate::port::eos_device_key(self.multi_device, user.addr);
        let mut asker = AsynUser::new(user.reason).with_addr(addr);
        asker.trace = Some(self.user_trace());
        self.input_eos.get(&asker)
    }

    /// The input terminator `user`'s device has when nobody holds the port,
    /// or the status it is refused with. [`Self::get_input_eos`] answers a
    /// callback inside a read with the terminator that read may have set for
    /// itself.
    pub fn own_input_eos(&self, user: &AsynUser) -> AsynResult<Vec<u8>> {
        self.input_eos.own(user.addr)
    }

    /// Access the interrupt manager for subscribing to interrupt callbacks.
    pub fn interrupts(&self) -> &Arc<InterruptManager> {
        &self.interrupts
    }

    /// Submit a request and return an async completion handle (non-blocking submission).
    pub fn try_submit(&self, op: RequestOp, user: AsynUser) -> AsynResult<AsyncCompletionHandle> {
        let cancel = CancelToken::new();
        self.try_submit_cancellable(op, user, cancel)
    }

    /// Submit a cancellable request and return an async completion handle.
    pub fn try_submit_cancellable(
        &self,
        op: RequestOp,
        user: AsynUser,
        cancel: CancelToken,
    ) -> AsynResult<AsyncCompletionHandle> {
        crate::port_actor::queue_request_gate(&self.gate, &op, &user, self.multi_device)?;
        let (reply_tx, reply_rx) = oneshot::channel();
        self.send(ActorMessage::new(
            op,
            user,
            cancel,
            reply_tx,
            caller_scope(),
        ))?;
        Ok(AsyncCompletionHandle {
            rx: reply_rx,
            actor: self.actor,
            port_name: self.port_name.clone(),
        })
    }

    /// [`Self::try_submit`] for a request whose outcome nobody reads: C
    /// `queueRequest` with no `timeoutUser`. It carries no reply channel and
    /// no cancel token.
    pub fn submit_unanswered(&self, op: RequestOp, user: AsynUser) -> AsynResult<()> {
        self.submit_unanswered_in(op, user, SectionScope::current())
    }

    /// [`Self::submit_unanswered`] from a caller in `scope`.
    fn submit_unanswered_in(
        &self,
        op: RequestOp,
        user: AsynUser,
        scope: SectionScope,
    ) -> AsynResult<()> {
        crate::port_actor::queue_request_gate(&self.gate, &op, &user, self.multi_device)?;
        self.send(ActorMessage::unanswered(op, user, scope))
    }

    /// The one gate every blocking entry point on this handle passes through.
    ///
    /// Refuses a re-entrant call from the port's own actor thread (which could
    /// never complete), and otherwise parks the calling thread on the actor's
    /// reply — correctly from a plain thread, from a current-thread runtime, or
    /// from a multi-threaded worker.
    /// `fut` gets the scope the thread's request comes from.
    fn blocking<T, F: Future<Output = AsynResult<T>>>(
        &self,
        what: &str,
        fut: impl FnOnce(SectionScope) -> F,
    ) -> AsynResult<T> {
        let scope = scope_of_caller(self.may_wait(what)?);
        // `fut` is `submit_in`, which already resolves at the
        // request's own `AsynUser::queue_timeout` — `await_reply` arms that
        // deadline on this thread like any other. That satisfies the
        // precondition; see the function's doc.
        block_on_prebounded_reply(fut(scope))
    }

    /// Whether this thread may park on the actor's reply, and whether it does
    /// so holding another port ([`guard_reentrant`]).
    fn may_wait(&self, what: &str) -> AsynResult<bool> {
        let holds_a_port = guard_reentrant(self.actor, &self.port_name, what)?;
        // A blocking port's actor answers only after the driver call it is in,
        // so waiting under a record's hold holds the record for that call — a
        // read's whole timeout. C waits there on a synchronous port's
        // `synchronousLock` (asynManager.c:1555-1584), and in a synchronous
        // port's driver call that drives a can-block port through SyncIO
        // (drvScaler974 under devScalerAsyn) — the `sync_driver_wait` callers.
        #[cfg(all(feature = "epics", debug_assertions))]
        assert!(
            !(self.can_block
                && epics_base_rs::server::database::scan_lock_held() == Some(true)
                && !epics_base_rs::server::database::in_sync_driver_wait()),
            "{what} on port {} under a record's hold",
            self.port_name
        );
        Ok(holds_a_port)
    }

    /// Whether C runs `op`'s driver calls on the calling thread: every
    /// request on a port without `ASYN_CANBLOCK` (asynManager.c:1555-1584),
    /// and on any port `lockPort`, `queueLockPort` (:1778-1808, :1858-1914),
    /// a driver's `lock()` (asynPortDriver.cpp:3858) and the `pasynManager`
    /// direct calls.
    fn lends(&self, op: &RequestOp, user: &AsynUser) -> bool {
        !self.can_block || crate::port_actor::runs_on_caller(op) || user.lock_port.is_some()
    }

    /// `op` run on this thread with the actor lent to it ([`Lend`]): the
    /// actor reaches it in its queue, parks, and the caller runs it, holding
    /// the port until the returned [`Holding`] drops. A synchronous port's
    /// idle actor is taken straight from where it waits, as C's caller takes
    /// `synchronousLock` (asynManager.c:1579-1581). A thread that already
    /// holds the port runs it in place under one more count of it, as C's
    /// recursive `synchronousLock` and `queueLockPort` count do
    /// (:1579-1581, :1872-1876). The outer error is a request that never
    /// ran; the inner one is the request's own.
    fn lend_request(
        &self,
        what: &str,
        op: RequestOp,
        user: AsynUser,
    ) -> AsynResult<(Holding, AsynResult<RequestResult>)> {
        let lock_port = user.lock_port == Some(crate::user::LockPort::Queued);
        let through = |e: AsynError| {
            if lock_port {
                e.through_queue_lock_port()
            } else {
                e
            }
        };
        crate::port_actor::queue_request_gate(&self.gate, &op, &user, self.multi_device)
            .map_err(through)?;
        if HELD.with(|held| held.borrow().contains(&self.actor)) {
            let holding = Holding::enter(&self.lend, self.actor);
            let ran = crate::port_actor::run_lent(&self.lend, Claimed::in_place(op, user));
            return Ok((holding, ran.map_err(through)));
        }
        let scope = scope_of_caller(self.may_wait(what)?);
        if self.lend.take_idle(&op, scope) {
            let holding = Holding::enter(&self.lend, self.actor);
            let ran = crate::port_actor::run_lent(&self.lend, Claimed::in_place(op, user));
            return Ok((holding, ran.map_err(through)));
        }
        let cancel = CancelToken::new();
        let queue_timeout = user.queue_timeout;
        let (reply_tx, reply_rx) = oneshot::channel();
        self.send(ActorMessage::lending(
            op,
            user,
            cancel.clone(),
            reply_tx,
            scope,
        ))?;
        let claimed = block_on_prebounded_reply(self.await_reply(reply_rx, cancel, queue_timeout))
            .map_err(through)?;
        self.lend.take();
        let holding = Holding::enter(&self.lend, self.actor);
        let ran = crate::port_actor::run_lent(&self.lend, claimed);
        Ok((holding, ran.map_err(through)))
    }

    /// Mark this thread as one that does the port's work, as a plugin's data
    /// loop does.
    pub fn serve(&self) -> Serving {
        Serving::enter(self.actor)
    }

    /// [`Lend::create`], this thread counted as one that holds the port: a
    /// call the driver makes back into it is refused.
    fn create(&self, op: RequestOp, user: AsynUser) -> AsynResult<RequestResult> {
        struct Inside(ActorId);
        impl Drop for Inside {
            fn drop(&mut self) {
                uncount(self.0);
            }
        }
        let scope = scope_of_caller(self.may_wait("drv_user_create_blocking")?);
        // before this port is the one the thread holds
        let serves = served_port();
        let (result, answer) = run_blocking(|| {
            HELD.with(|held| held.borrow_mut().push(self.actor));
            let _inside = Inside(self.actor);
            self.lend.create(op, user, scope, serves)
        })?;
        wait_for_answer(answer);
        result
    }

    /// This thread's hold of the port: a request that does nothing, lent.
    fn hold(&self, what: &str) -> AsynResult<Holding> {
        let (holding, ran) = self.lend_request(
            what,
            RequestOp::WithDriver(DriverCall::new(|_| {})),
            AsynUser::default(),
        )?;
        ran?;
        Ok(holding)
    }

    /// C `queueLockPort`: `user`'s place in the port's queue, kept.
    pub(crate) fn queue_lock_port(&self, user: AsynUser) -> AsynResult<PortLock> {
        let (holding, ran) = self.lend_request("queue_lock_port", RequestOp::NoIo, user)?;
        ran?;
        Ok(PortLock {
            _holding: holding,
            _thread: std::marker::PhantomData,
        })
    }

    /// Submit a request and block until completion (for sync callers).
    ///
    /// Valid from a plain thread, from a current-thread runtime (an `ad-core`
    /// driver task), and from a multi-threaded worker (device support under
    /// `#[epics_main]`).
    ///
    /// Returns an error, rather than deadlocking, when called from the port's
    /// own actor thread — i.e. when a `PortDriver` method calls back into its
    /// own port. The actor cannot service a request it is itself blocked on.
    ///
    /// The request goes through [`Self::submit_cancellable`], so an
    /// [`field@AsynUser::queue_timeout`] deadline is enforced on every path: the
    /// reply wait wakes at the deadline and takes a request still queued off
    /// the queue, replying [`AsynError::QueueTimeout`].
    pub fn submit_blocking(&self, op: RequestOp, user: AsynUser) -> AsynResult<RequestResult> {
        if self.lends(&op, &user) {
            let (_holding, ran) = self.lend_request("submit_blocking", op, user)?;
            return ran;
        }
        self.blocking("submit_blocking", |scope| {
            self.submit_in(scope, op, user, CancelToken::new())
        })
    }

    /// Whether a request at `addr` would run now rather than be refused or
    /// wait for an enable: the port enabled and connected, the device enabled
    /// (asynManager.c:1543-1554, :877). Read here, with no request queued.
    pub fn check_enabled(&self, addr: i32) -> AsynResult<()> {
        self.gate
            .check(crate::user::ConnectCheck::Required)
            .map_err(AsynError::from)?;
        self.devices
            .check_device_enabled(addr)
            .map_err(AsynError::into_queue_refusal)
    }

    /// [`Self::submit_blocking`] for a thread that serves more than the
    /// device at `addr`: where that would wait until the port or device is
    /// enabled again (asynManager.c:808-810, :877), this returns
    /// [`AsynError::QueueRefused`] and the request never runs. A device that
    /// is only disconnected does not stop it, as in C for a user with no
    /// `timeoutUser` (:886).
    pub fn submit_blocking_or_refuse(
        &self,
        reason: usize,
        addr: i32,
        op: RequestOp,
    ) -> AsynResult<RequestResult> {
        let user = AsynUser::new(reason).with_addr(addr);
        if self.lends(&op, &user) {
            return self.submit_blocking(op, user);
        }
        self.blocking("submit_blocking_or_refuse", |scope| {
            self.submit_message(
                scope,
                op,
                user,
                CancelToken::new(),
                ActorMessage::never_parked,
            )
        })
    }

    /// [`Self::submit_blocking`] with `held` run on the outcome before the
    /// port is released, where C SyncIO prints its TRACEIO_DEVICE line
    /// (asynOctetSyncIO.c:194-200).
    pub(crate) fn submit_blocking_held(
        &self,
        op: RequestOp,
        user: AsynUser,
        held: impl FnOnce(&AsynResult<RequestResult>),
    ) -> AsynResult<RequestResult> {
        if self.lends(&op, &user) {
            let (_holding, ran) = self.lend_request("submit_blocking", op, user)?;
            held(&ran);
            return ran;
        }
        let ran = self.submit_blocking(op, user);
        held(&ran);
        ran
    }

    /// Submit a request and await completion (reliable, for async callers).
    ///
    /// Waits for channel space and returns the
    /// actor's reply. Use this for operations where delivery must be guaranteed.
    pub async fn submit_async(&self, op: RequestOp, user: AsynUser) -> AsynResult<RequestResult> {
        self.submit_cancellable(op, user, CancelToken::new()).await
    }

    /// Submit a cancellable request and await completion, threading a
    /// caller-owned [`CancelToken`].
    ///
    /// C parity: `asynManager::queueRequest` (`asynManager.c:1516`) enqueues
    /// the request on the port thread and the caller's callback runs later;
    /// `asynManager::cancelRequest` (`asynManager.c:1632`) removes a request
    /// that is still queued. A caller that may need to abort the request
    /// (asynRecord `AQR`, `asynRecord.c:393-408`) keeps the token and calls
    /// [`CancelToken::cancel`]; the actor drops a still-queued message at its
    /// cancel check. Unlike [`Self::submit_async`] (which mints a throwaway
    /// token) the token belongs to the caller, so the same token both arms
    /// and later cancels the request.
    pub async fn submit_cancellable(
        &self,
        op: RequestOp,
        user: AsynUser,
        cancel: CancelToken,
    ) -> AsynResult<RequestResult> {
        self.submit_in(caller_scope(), op, user, cancel).await
    }

    /// [`Self::submit_cancellable`] from a caller in `scope`.
    async fn submit_in(
        &self,
        scope: SectionScope,
        op: RequestOp,
        user: AsynUser,
        cancel: CancelToken,
    ) -> AsynResult<RequestResult> {
        self.submit_message(scope, op, user, cancel, ActorMessage::new)
            .await
    }

    async fn submit_message(
        &self,
        scope: SectionScope,
        op: RequestOp,
        user: AsynUser,
        cancel: CancelToken,
        message: NewMessage,
    ) -> AsynResult<RequestResult> {
        let lock_port = user.lock_port == Some(crate::user::LockPort::Queued);
        let result = async {
            crate::port_actor::queue_request_gate(&self.gate, &op, &user, self.multi_device)?;
            let queue_timeout = user.queue_timeout;
            let (reply_tx, reply_rx) = oneshot::channel();
            self.send(message(op, user, cancel.clone(), reply_tx, scope))?;
            self.await_reply(reply_rx, cancel, queue_timeout).await
        }
        .await;
        if lock_port {
            result.map_err(AsynError::through_queue_lock_port)
        } else {
            result
        }
    }

    /// Wait for the actor's reply, honouring the request's queue-wait deadline —
    /// C's `epicsTimer` armed by `queueRequest` (asynManager.c:1619-1625).
    ///
    /// The timer is the caller's, as it is in C: `queueTimeoutCallback` runs the
    /// *user's* `timeoutUser`, so the deadline is only worth waking for where the
    /// caller has something to do at it — asynRecord's `pact` process request,
    /// which reports "process queueRequest timeout" and forces the record's
    /// completion 10 s after queueing, whatever the port is doing
    /// (asynRecord.c:919-927).
    ///
    /// Whether the deadline is honoured is not this timer's call: it hands the
    /// question to [`CancelToken::time_out_if_queued`], C's `if(!isQueued)`
    /// guard. A request the actor has already begun is *never* aborted — the
    /// wait simply resumes — so this timer cannot cut a transfer short, only a
    /// wait. The actor reads no deadline: a request with no waiter is timed
    /// by `RequestCell`'s queue timer instead.
    async fn await_reply<T>(
        &self,
        mut reply_rx: oneshot::Receiver<AsynResult<T>>,
        cancel: CancelToken,
        queue_timeout: Option<QueueDeadline>,
    ) -> AsynResult<T> {
        let dropped = || AsynError::Status {
            status: AsynStatus::Error,
            message: "actor dropped reply channel".into(),
        };
        // No gate on whether a timer exists here: the seam's `timeout` arms
        // one the calling thread can reach, so `queue_timeout` means the same
        // thing on every path. It did not always — this used to ask
        // `Handle::try_current()`, which answers "is tokio the timer here" and
        // so dropped the deadline for every caller on `exec_backend` (no tokio
        // runtime exists in that process at all) and for plain-thread
        // `submit_blocking` on the hosted one. C arms the timer in
        // `queueRequest` regardless of what the caller is, and so does this.
        if let Some(limit) = queue_timeout {
            match epics_libcom_rs::runtime::task::timeout(limit.get(), &mut reply_rx).await {
                Ok(reply) => return reply.map_err(|_| dropped())?,
                Err(_elapsed) => {
                    if cancel.time_out_if_queued() {
                        // C's timer signals the port thread (asynManager.c:702)
                        // so the request's entry leaves the queue now.
                        self.cells.poke();
                        return Err(AsynError::QueueTimeout {
                            port: self.port_name.to_string(),
                        });
                    }
                    // Already running (C `!isQueued`): the timer fired too late.
                }
            }
        }
        reply_rx.await.map_err(|_| dropped())?
    }

    // --- Typed convenience methods ---

    pub async fn read_int32(&self, reason: usize, addr: i32) -> AsynResult<i32> {
        let user = AsynUser::new(reason).with_addr(addr);
        let result = self.submit_async(RequestOp::Int32Read, user).await?;
        result.int_val.ok_or_else(|| AsynError::Status {
            status: AsynStatus::Error,
            message: "int32 read returned no value".into(),
        })
    }

    pub async fn write_int32(&self, reason: usize, addr: i32, value: i32) -> AsynResult<()> {
        let user = AsynUser::new(reason).with_addr(addr);
        self.submit_async(RequestOp::Int32Write { value }, user)
            .await?;
        Ok(())
    }

    pub async fn read_int64(&self, reason: usize, addr: i32) -> AsynResult<i64> {
        let user = AsynUser::new(reason).with_addr(addr);
        let result = self.submit_async(RequestOp::Int64Read, user).await?;
        result.int64_val.ok_or_else(|| AsynError::Status {
            status: AsynStatus::Error,
            message: "int64 read returned no value".into(),
        })
    }

    pub async fn write_int64(&self, reason: usize, addr: i32, value: i64) -> AsynResult<()> {
        let user = AsynUser::new(reason).with_addr(addr);
        self.submit_async(RequestOp::Int64Write { value }, user)
            .await?;
        Ok(())
    }

    pub async fn read_float64(&self, reason: usize, addr: i32) -> AsynResult<f64> {
        let user = AsynUser::new(reason).with_addr(addr);
        let result = self.submit_async(RequestOp::Float64Read, user).await?;
        result.float_val.ok_or_else(|| AsynError::Status {
            status: AsynStatus::Error,
            message: "float64 read returned no value".into(),
        })
    }

    pub async fn write_float64(&self, reason: usize, addr: i32, value: f64) -> AsynResult<()> {
        let user = AsynUser::new(reason).with_addr(addr);
        self.submit_async(RequestOp::Float64Write { value }, user)
            .await?;
        Ok(())
    }

    /// Submit an octet read and take its whole outcome: the bytes it
    /// transferred and the status beside them (C `asynOctet::read`).
    pub async fn submit_octet_read(
        &self,
        op: crate::request::OctetReadOp,
        user: AsynUser,
    ) -> crate::request::OctetRead {
        crate::request::octet_outcome(self.submit_async(op.into_op(), user).await)
    }

    /// Blocking [`Self::submit_octet_read`].
    pub fn submit_octet_read_blocking(
        &self,
        op: crate::request::OctetReadOp,
        user: AsynUser,
    ) -> crate::request::OctetRead {
        crate::request::octet_outcome(self.submit_blocking(op.into_op(), user))
    }

    pub async fn read_octet(
        &self,
        reason: usize,
        addr: i32,
        buf_size: usize,
    ) -> crate::request::OctetRead {
        let user = AsynUser::new(reason).with_addr(addr);
        self.submit_octet_read(crate::request::OctetReadOp::Read { buf_size }, user)
            .await
    }

    /// One locked, flush-first write/read pair — C
    /// `asynOctetSyncIO.c:231-276` `writeRead`.
    ///
    /// C brackets the whole exchange in `queueLockPort` (:246) …
    /// `queueUnlockPort` (:271), flushes INSIDE that lock and BEFORE the
    /// write (:250), and unlocks on every exit path via `goto bad`. All
    /// three properties hold here by construction: the pair is a single
    /// [`RequestOp::OctetWriteRead`], so the port actor — which owns the
    /// driver and runs one op to completion — is the lock, the flush is
    /// the op's own first step, and there is no exit path that can leave
    /// the port half-owned because ownership ends when the op returns.
    ///
    /// This is the primitive a protocol driver must use for a
    /// request/response transaction. Submitting `OctetWrite` and then
    /// `OctetRead` separately is NOT equivalent: another client of the same
    /// port can be served between the two, and a reply that arrived late
    /// from the previous exchange is still in the buffer.
    pub async fn write_read(
        &self,
        reason: usize,
        addr: i32,
        data: &[u8],
        buf_size: usize,
    ) -> crate::request::OctetRead {
        let user = AsynUser::new(reason).with_addr(addr).locking_port(self);
        self.submit_octet_read(
            crate::request::OctetReadOp::WriteRead {
                data: data.to_vec(),
                buf_size,
            },
            user,
        )
        .await
    }

    /// Returns the number of bytes transferred (C `asynOctet::write`'s
    /// `*nbytesTransferred`).
    pub async fn write_octet(&self, reason: usize, addr: i32, data: Vec<u8>) -> AsynResult<usize> {
        let user = AsynUser::new(reason).with_addr(addr);
        let result = self
            .submit_async(RequestOp::OctetWrite { data }, user)
            .await?;
        Ok(result.nbytes)
    }

    pub async fn read_uint32_digital(
        &self,
        reason: usize,
        addr: i32,
        mask: u32,
    ) -> AsynResult<u32> {
        let user = AsynUser::new(reason).with_addr(addr);
        let result = self
            .submit_async(RequestOp::UInt32DigitalRead { mask }, user)
            .await?;
        result.uint_val.ok_or_else(|| AsynError::Status {
            status: AsynStatus::Error,
            message: "uint32 read returned no value".into(),
        })
    }

    pub async fn write_uint32_digital(
        &self,
        reason: usize,
        addr: i32,
        value: u32,
        mask: u32,
    ) -> AsynResult<()> {
        let user = AsynUser::new(reason).with_addr(addr);
        self.submit_async(RequestOp::UInt32DigitalWrite { value, mask }, user)
            .await?;
        Ok(())
    }

    pub async fn flush(&self, reason: usize, addr: i32) -> AsynResult<()> {
        let user = AsynUser::new(reason).with_addr(addr);
        self.submit_async(RequestOp::Flush, user).await?;
        Ok(())
    }

    /// Resolve a bind request ([`DrvUserRequest`]) to its shared reason index. The
    /// async port-handle path needs only the reason; the per-record [`DrvUserInfo`]
    /// (string-length cap etc.) is surfaced on the record-binding blocking path
    /// [`drv_user_create_blocking`](Self::drv_user_create_blocking).
    pub async fn drv_user_create(&self, req: &DrvUserRequest) -> AsynResult<usize> {
        let user = AsynUser::default().with_addr(req.addr);
        let result = self
            .submit_async(RequestOp::DrvUserCreate(req.clone()), user)
            .await?;
        result.reason.ok_or_else(|| AsynError::Status {
            status: AsynStatus::Error,
            message: "drv_user_create returned no reason".into(),
        })
    }

    pub async fn read_enum(&self, reason: usize, addr: i32) -> AsynResult<usize> {
        let user = AsynUser::new(reason).with_addr(addr);
        let result = self.submit_async(RequestOp::EnumRead, user).await?;
        result.enum_index.ok_or_else(|| AsynError::Status {
            status: AsynStatus::Error,
            message: "enum read returned no index".into(),
        })
    }

    pub async fn write_enum(&self, reason: usize, addr: i32, index: usize) -> AsynResult<()> {
        let user = AsynUser::new(reason).with_addr(addr);
        self.submit_async(RequestOp::EnumWrite { index }, user)
            .await?;
        Ok(())
    }

    pub async fn read_int32_array(
        &self,
        reason: usize,
        addr: i32,
        max_elements: usize,
    ) -> AsynResult<SharedArray<i32>> {
        let user = AsynUser::new(reason).with_addr(addr);
        let result = self
            .submit_async(
                RequestOp::Int32ArrayRead {
                    buf: SharedArray::default(),
                    max_elements,
                },
                user,
            )
            .await?;
        result.int32_array.ok_or_else(|| AsynError::Status {
            status: AsynStatus::Error,
            message: "int32 array read returned no data".into(),
        })
    }

    pub async fn write_int32_array(
        &self,
        reason: usize,
        addr: i32,
        data: Vec<i32>,
    ) -> AsynResult<()> {
        let user = AsynUser::new(reason).with_addr(addr);
        self.submit_async(RequestOp::Int32ArrayWrite { data }, user)
            .await?;
        Ok(())
    }

    pub async fn read_float64_array(
        &self,
        reason: usize,
        addr: i32,
        max_elements: usize,
    ) -> AsynResult<SharedArray<f64>> {
        let user = AsynUser::new(reason).with_addr(addr);
        let result = self
            .submit_async(
                RequestOp::Float64ArrayRead {
                    buf: SharedArray::default(),
                    max_elements,
                },
                user,
            )
            .await?;
        result.float64_array.ok_or_else(|| AsynError::Status {
            status: AsynStatus::Error,
            message: "float64 array read returned no data".into(),
        })
    }

    pub async fn write_float64_array(
        &self,
        reason: usize,
        addr: i32,
        data: Vec<f64>,
    ) -> AsynResult<()> {
        let user = AsynUser::new(reason).with_addr(addr);
        self.submit_async(RequestOp::Float64ArrayWrite { data }, user)
            .await?;
        Ok(())
    }

    /// Flush changed parameters as interrupt notifications (async).
    pub async fn call_param_callbacks(&self, addr: i32) -> AsynResult<()> {
        let user = AsynUser::new(0).with_addr(addr);
        self.submit_async(
            RequestOp::CallParamCallbacks {
                addr,
                updates: vec![],
                time_stamp: None,
                gate: None,
            },
            user,
        )
        .await?;
        Ok(())
    }

    // --- Sync convenience methods ---

    /// asynRecord's DRVINFO resolution on a PORT/ADDR/DRVINFO/PCNCT put, under
    /// the record's hold as C's `pasynDrvUser->create` is (asynRecord.c:1249):
    /// it waits for the driver call the port is in, as there, and for no
    /// record.
    #[cfg(feature = "epics")]
    pub(crate) fn drv_user_create_on_put(&self, req: &DrvUserRequest) -> AsynResult<DrvUserInfo> {
        epics_base_rs::server::database::sync_driver_wait(|| self.drv_user_create_blocking(req))
    }

    pub fn drv_user_create_blocking(&self, req: &DrvUserRequest) -> AsynResult<DrvUserInfo> {
        let user = AsynUser::default().with_addr(req.addr);
        let op = RequestOp::DrvUserCreate(req.clone());
        // C calls it on this thread, past the queue. A port that cannot block
        // runs every request there, and so does a thread that holds the port.
        let result = if self.can_block && !HELD.with(|held| held.borrow().contains(&self.actor)) {
            self.create(op, user)
        } else {
            self.submit_blocking(op, user)
        }?;
        let reason = result.reason.ok_or_else(|| AsynError::Status {
            status: AsynStatus::Error,
            message: "drv_user_create returned no reason".into(),
        })?;
        Ok(DrvUserInfo {
            reason,
            max_octet_len: result.max_octet_len,
            drv_user: result.drv_user,
        })
    }

    pub fn read_int32_blocking(&self, reason: usize, addr: i32) -> AsynResult<i32> {
        let user = AsynUser::new(reason).with_addr(addr);
        let result = self.submit_blocking(RequestOp::Int32Read, user)?;
        result.int_val.ok_or_else(|| AsynError::Status {
            status: AsynStatus::Error,
            message: "int32 read returned no value".into(),
        })
    }

    pub fn write_int32_blocking(&self, reason: usize, addr: i32, value: i32) -> AsynResult<()> {
        let user = AsynUser::new(reason).with_addr(addr);
        self.submit_blocking(RequestOp::Int32Write { value }, user)?;
        Ok(())
    }

    pub fn read_float64_blocking(&self, reason: usize, addr: i32) -> AsynResult<f64> {
        let user = AsynUser::new(reason).with_addr(addr);
        let result = self.submit_blocking(RequestOp::Float64Read, user)?;
        result.float_val.ok_or_else(|| AsynError::Status {
            status: AsynStatus::Error,
            message: "float64 read returned no value".into(),
        })
    }

    pub fn write_float64_blocking(&self, reason: usize, addr: i32, value: f64) -> AsynResult<()> {
        let user = AsynUser::new(reason).with_addr(addr);
        self.submit_blocking(RequestOp::Float64Write { value }, user)?;
        Ok(())
    }

    /// The flush when interrupts open: C `callbackThread::run`
    /// (asynPortDriver.cpp:923-937), a bare `callParamCallbacks` of every
    /// address under one hold of the driver's lock, which in C finds the
    /// `PINI` writes queued before the edge already run. A synchronous port
    /// is swept before this returns; an `ASYN_CANBLOCK` one only has the
    /// sweep queued behind those writes, since C's `iocRun` never waits for
    /// it (iocInit.c:259-260). Either is counted on the port's
    /// [`InterruptManager::edge_sweeps`] until it has run or is dropped
    /// unrun. The state arrays a closed gate dropped are posted in the same
    /// hold, after the sweep ([`crate::port::PortDriverBase::do_callbacks_array`]),
    /// and then [`PortDriver::interrupts_opened`] runs.
    pub(crate) fn boot_param_callbacks(&self) -> AsynResult<()> {
        // C sweeps `addr` in `0..maxAddr`; a single-device port is `maxAddr == 1`.
        let max_addr = self.max_addr.max(1);
        let owed = self.interrupts.edge_sweeps().claim();
        let call = DriverCall::new(move |driver| {
            let base = driver.base_mut();
            for addr in 0..max_addr {
                let _ = base.call_param_callbacks(addr);
            }
            base.post_owed_arrays();
            #[allow(deprecated)]
            driver.interrupts_opened();
            drop(owed);
        });
        let op = RequestOp::WithDriverAfterQueue(call);
        if self.can_block {
            self.submit_unanswered(op, AsynUser::default())?;
        } else {
            self.submit_blocking(op, AsynUser::default())?;
        }
        Ok(())
    }

    /// Flush changed parameters as interrupt notifications (blocking).
    pub fn call_param_callbacks_blocking(&self, addr: i32) -> AsynResult<()> {
        let user = AsynUser::new(0).with_addr(addr);
        self.submit_blocking(
            RequestOp::CallParamCallbacks {
                addr,
                updates: vec![],
                time_stamp: None,
                gate: None,
            },
            user,
        )?;
        Ok(())
    }

    /// Set parameters directly and fire callbacks atomically (reliable, blocking).
    ///
    /// This is the correct way for **background/acquisition threads** to update
    /// parameters. It mirrors the C ADCore pattern of:
    /// ```c
    /// setIntegerParam(reason, value);
    /// setDoubleParam(reason, value);
    /// callParamCallbacks();
    /// ```
    ///
    /// Delivery to the actor inbox is guaranteed (waits if channel is full).
    /// The actor processes messages in FIFO order, but for what runs while a
    /// [`CallbacksGate`] section holds, as [`Self::set_params_blocking`].
    ///
    /// `addr` names the address list to flush; a batch that writes further
    /// lists gets those flushed too, in the order it first wrote them, so a
    /// multi-device driver can publish every address in one call.
    ///
    /// # Example
    /// ```ignore
    /// port_handle.set_params_and_notify(0, vec![
    ///     ParamSetValue::new(acquire_busy, 0, ParamValue::Int32(0)),
    ///     ParamSetValue::new(status, 0, ParamValue::Int32(ADStatus::Idle as i32)),
    /// ]).await?;
    /// ```
    ///
    /// Guarantees inbox enqueue (`send().await`). Does NOT wait for actor
    /// processing — returns as soon as the message is in the channel.
    /// Use `_blocking` variant from non-async contexts (std threads).
    pub async fn set_params_and_notify(
        &self,
        addr: i32,
        updates: Vec<crate::request::ParamSetValue>,
    ) -> AsynResult<()> {
        self.enqueue(
            RequestOp::CallParamCallbacks {
                addr,
                updates,
                time_stamp: None,
                gate: None,
            },
            addr,
        )
        .await
    }

    /// [`Self::set_params_and_notify`] after C `setTimeStamp(ts)`, under the
    /// same lock: every callback of the batch, and every later one until the
    /// next update, carries `ts`.
    pub async fn set_time_stamp_params_and_notify(
        &self,
        addr: i32,
        ts: std::time::SystemTime,
        updates: Vec<crate::request::ParamSetValue>,
    ) -> AsynResult<()> {
        self.enqueue(
            RequestOp::CallParamCallbacks {
                addr,
                updates,
                time_stamp: Some(ts),
                gate: None,
            },
            addr,
        )
        .await
    }

    /// A [`CallbacksGate`] on this port, for one caller to reuse section
    /// after section.
    pub fn callbacks_gate(&self) -> CallbacksGate {
        self.callbacks_gate_keeping()
    }

    /// A [`Self::callbacks_gate`] whose caller keeps a `T` until a section's
    /// callbacks have fired ([`CallbacksAfter::end_keeping`]).
    pub fn callbacks_gate_keeping<T: Send + 'static>(&self) -> CallbacksGate<T> {
        let kept = Arc::<crate::request::Kept<T>>::default();
        CallbacksGate {
            port: self.clone(),
            sections: Arc::new(crate::request::Sections::keeping(kept.clone())),
            kept,
            seq: 0,
        }
    }

    /// Sync version of [`set_params_and_notify`](Self::set_params_and_notify)
    /// for non-async contexts (std threads, acquisition tasks).
    ///
    /// Blocks only until the update is accepted into the actor's inbox. Valid
    /// from a plain thread, from a current-thread runtime, and from a
    /// multi-threaded worker; errors, rather than deadlocking, when called from
    /// the port's own actor thread (a full inbox could only be drained by the
    /// actor we would be blocking).
    pub fn set_params_and_notify_blocking(
        &self,
        addr: i32,
        updates: Vec<crate::request::ParamSetValue>,
    ) -> AsynResult<()> {
        self.blocking("set_params_and_notify_blocking", |_| {
            self.enqueue(
                RequestOp::CallParamCallbacks {
                    addr,
                    updates,
                    time_stamp: None,
                    gate: None,
                },
                addr,
            )
        })
    }

    /// C `setXxxParam` of each update without the `callParamCallbacks`: the
    /// values are marked changed until a
    /// [`Self::call_param_callbacks_blocking`] on their list posts them. A
    /// request queued after this one finds them stored, but for one in the
    /// [`CallbacksAfter::scope`] of a section that holds: the sets wait for
    /// the section's end, as C's writer waits on the lock its thread holds.
    /// Blocks only until the inbox accepts it, as
    /// [`Self::set_params_and_notify_blocking`].
    pub fn set_params_blocking(
        &self,
        addr: i32,
        updates: Vec<crate::request::ParamSetValue>,
    ) -> AsynResult<()> {
        self.blocking("set_params_blocking", |_| {
            self.enqueue(RequestOp::SetParams { updates }, addr)
        })
    }

    /// Enqueue-only async helper: guaranteed delivery, no reply wait.
    async fn enqueue(&self, op: RequestOp, addr: i32) -> AsynResult<()> {
        self.enqueue_now(op, addr)
    }

    fn enqueue_now(&self, op: RequestOp, addr: i32) -> AsynResult<()> {
        self.submit_unanswered(op, AsynUser::new(0).with_addr(addr))
    }

    /// C `queueRequest`'s `ellAdd` + `epicsEventSignal` (asynManager.c:1615,
    /// :1628): the queue has no capacity to refuse on, so only a gone actor does.
    fn send(&self, mut msg: ActorMessage) -> AsynResult<()> {
        // The actor cannot answer while it holds the lock, so the try-lock is
        // taken here, on the submitting thread, for every route to a report.
        if let RequestOp::Report { sync_locked, .. } = &mut msg.op {
            *sync_locked = self.sync_lock.is_held();
        }
        self.tx.send(msg).map_err(|_| AsynError::Status {
            status: AsynStatus::Error,
            message: format!("actor channel closed for port {}", self.port_name),
        })
    }

    // --- Driver access ---

    /// Run `f` against this port's driver, on the actor, and return what it
    /// returns — the analog of a C driver thread's `lock()` … `unlock()`
    /// (asynPortDriver.cpp:3858). `D` is the driver's concrete type; a port
    /// whose driver is some other type is an error, not a panic.
    pub async fn with_driver<D, R>(
        &self,
        f: impl FnOnce(&mut D) -> R + Send + 'static,
    ) -> AsynResult<R>
    where
        D: PortDriver,
        R: Send + 'static,
    {
        let (call, result) = self.driver_call(f);
        self.submit_async(RequestOp::WithDriver(call), AsynUser::default())
            .await?;
        self.driver_result::<D, R>(result)
    }

    /// [`Self::with_driver`] for sync callers; refuses the port's own actor
    /// thread like every blocking entry point.
    pub fn with_driver_blocking<D, R>(
        &self,
        f: impl FnOnce(&mut D) -> R + Send + 'static,
    ) -> AsynResult<R>
    where
        D: PortDriver,
        R: Send + 'static,
    {
        let (call, result) = self.driver_call(f);
        self.submit_blocking(RequestOp::WithDriver(call), AsynUser::default())?;
        self.driver_result::<D, R>(result)
    }

    /// C `lock()`, `f`, `unlock()` from a thread that is not the port's:
    /// `f` runs here with the actor lent to this thread, so it may borrow
    /// from its caller and is neither boxed nor sent. Refuses the port's own
    /// actor thread like every blocking entry point.
    pub fn lent_driver_blocking<R>(
        &self,
        f: impl FnOnce(&mut dyn PortDriver) -> R,
    ) -> AsynResult<R> {
        let _holding = self.hold("lent_driver_blocking")?;
        self.lend.with_port_driver(f)
    }

    /// A driver thread's C `lock()`, held across several steps until the
    /// returned [`DriverHold`] drops (`unlock()`): the actor stays inside one
    /// request running the steps [`DriverHold::run`] sends, so a client
    /// request issued meanwhile lands after the release. Returns once the
    /// lock is taken.
    pub fn hold_driver_blocking<D: PortDriver>(&self) -> AsynResult<DriverHold<D>> {
        Ok(DriverHold {
            _holding: Some(DriverHold::<D>::enter(self)?),
            ended: false,
            port: self.clone(),
            _driver: std::marker::PhantomData,
            _thread: std::marker::PhantomData,
        })
    }

    /// C `updateTimeStamp` from a driver's own task: refresh the port's
    /// timestamp through its source, on the actor, and return it.
    pub async fn update_time_stamp(&self) -> AsynResult<SystemTime> {
        let result = Arc::new(Mutex::new(None));
        let slot = result.clone();
        let call = DriverCall::new(move |driver| {
            *slot.lock().unwrap_or_else(|e| e.into_inner()) =
                Some(driver.base_mut().update_time_stamp());
        });
        self.submit_async(RequestOp::WithDriver(call), AsynUser::default())
            .await?;
        let stamp = result.lock().unwrap_or_else(|e| e.into_inner()).take();
        stamp.ok_or_else(|| AsynError::Status {
            status: AsynStatus::Error,
            message: format!("port {}: the timestamp update did not run", self.port_name),
        })
    }

    /// C `doCallbacks*Array` from a driver's own task: post `value` on its
    /// array interface, on the actor, storing nothing and flushing no other
    /// param ([`crate::port::PortDriverBase::do_callbacks_array`]).
    pub async fn do_callbacks_array(
        &self,
        reason: usize,
        addr: i32,
        value: ParamValue,
    ) -> AsynResult<()> {
        let (call, result) = array_call(reason, addr, value);
        self.submit_async(RequestOp::WithDriver(call), AsynUser::default())
            .await?;
        self.array_result(result)
    }

    /// [`Self::do_callbacks_array`] for sync callers.
    pub fn do_callbacks_array_blocking(
        &self,
        reason: usize,
        addr: i32,
        value: ParamValue,
    ) -> AsynResult<()> {
        let (call, result) = array_call(reason, addr, value);
        self.submit_blocking(RequestOp::WithDriver(call), AsynUser::default())?;
        self.array_result(result)
    }

    fn array_result(&self, result: ArraySlot) -> AsynResult<()> {
        let posted = result.lock().unwrap_or_else(|e| e.into_inner()).take();
        posted.unwrap_or_else(|| {
            Err(AsynError::Status {
                status: AsynStatus::Error,
                message: format!("port {}: the array callback did not run", self.port_name),
            })
        })
    }

    /// C `pasynManager->lockPort` … `unlockPort`: run `f` on the actor, where
    /// each [`PortCalls::call`] goes straight to the port's interfaces (through
    /// its interpose stack) with no queue gate and no autoconnect — so a read on
    /// a down link returns the driver's own error, as a C driver thread's
    /// `pasynOctet->read` between the two does. Several calls in one `f` run with
    /// nothing in between. A shut-down port refuses with C's `asynDisabled`.
    /// The lockPort/unlockPort trace lines print as `user`, C's
    /// `lockPort(pasynUser)` (asynManager.c:1789, :1820).
    pub fn lock_port_blocking<R>(
        &self,
        user: AsynUser,
        f: impl FnOnce(&mut dyn PortCalls) -> R + Send + 'static,
    ) -> AsynResult<R>
    where
        R: Send + 'static,
    {
        let result = Arc::new(Mutex::new(None));
        let slot = result.clone();
        let call = PortLockCall::new(move |calls| {
            *slot.lock().unwrap_or_else(|e| e.into_inner()) = Some(f(calls));
        });
        self.submit_blocking(RequestOp::LockPort(call), user)?;
        let value = result.lock().unwrap_or_else(|e| e.into_inner()).take();
        value.ok_or_else(|| AsynError::Status {
            status: AsynStatus::Error,
            message: format!("port {}: port lock call did not run", self.port_name),
        })
    }

    /// C `getStringParam(list, index, maxChars, value)` from a driver's own
    /// thread (asynPortDriver.cpp:543-553): the stored text up to its first
    /// NUL and at most `max_chars - 1` bytes, read on the actor. Not
    /// `readOctet`, whose count includes the NUL it appends.
    pub async fn get_string_param(
        &self,
        reason: usize,
        addr: i32,
        max_chars: usize,
    ) -> AsynResult<Vec<u8>> {
        let (call, result) = string_param_call(reason, addr, max_chars);
        self.submit_async(RequestOp::WithDriver(call), AsynUser::default())
            .await?;
        string_param_result(&result)
    }

    /// [`Self::get_string_param`] for sync callers.
    pub fn get_string_param_blocking(
        &self,
        reason: usize,
        addr: i32,
        max_chars: usize,
    ) -> AsynResult<Vec<u8>> {
        let (call, result) = string_param_call(reason, addr, max_chars);
        self.submit_blocking(RequestOp::WithDriver(call), AsynUser::default())?;
        string_param_result(&result)
    }

    fn driver_call<D, R>(
        &self,
        f: impl FnOnce(&mut D) -> R + Send + 'static,
    ) -> (DriverCall, Arc<Mutex<Option<R>>>)
    where
        D: PortDriver,
        R: Send + 'static,
    {
        let result = Arc::new(Mutex::new(None));
        let slot = result.clone();
        let call = DriverCall::new(move |driver| {
            let driver: &mut dyn Any = driver;
            if let Some(driver) = driver.downcast_mut::<D>() {
                *slot.lock().unwrap_or_else(|e| e.into_inner()) = Some(f(driver));
            }
        });
        (call, result)
    }

    fn driver_result<D, R>(&self, result: Arc<Mutex<Option<R>>>) -> AsynResult<R> {
        let value = result.lock().unwrap_or_else(|e| e.into_inner()).take();
        value.ok_or_else(|| self.wrong_driver::<D>())
    }

    fn wrong_driver<D>(&self) -> AsynError {
        AsynError::Status {
            status: AsynStatus::Error,
            message: format!(
                "port {}: driver is not a {}",
                self.port_name,
                std::any::type_name::<D>()
            ),
        }
    }

    // --- Option convenience methods ---

    /// C `asynOption::getOption`, run under the caller's `AsynUser` for the same
    /// reason [`Self::set_option_blocking`] is: in C the read happens *inside*
    /// the caller's queued request (asynRecord's `callbackGetOption`,
    /// asynRecord.c:845-849), so it inherits that request's addr, its I/O timeout
    /// and its queue-wait deadline. A default user here would silently give the
    /// record's option readbacks a different (and unbounded) queue wait from the
    /// `setOption` they follow.
    pub fn get_option_blocking(&self, user: AsynUser, key: &str) -> AsynResult<String> {
        let result = self.submit_blocking(
            RequestOp::GetOption {
                key: key.to_string(),
            },
            user,
        )?;
        result.option_value.ok_or_else(|| AsynError::Status {
            status: AsynStatus::Error,
            message: "get_option returned no value".into(),
        })
    }

    /// C `asynOption::setOption` — the caller supplies the `AsynUser`, because in
    /// C the caller's `pasynUser` is what the option write runs under: its `addr`
    /// selects the device and its `timeout` bounds any wire traffic the write
    /// causes (an RFC 2217 negotiation on a COM port, `asynInterposeCom.c:488`).
    /// asynRecord passes the record's user (TMOT); iocsh `asynSetOption` passes
    /// its own, at 2 s (`asynShellCommands.c:119`). There is no default here to
    /// paper over the difference.
    pub fn set_option_blocking(&self, user: AsynUser, key: &str, value: &str) -> AsynResult<()> {
        self.submit_blocking(
            RequestOp::SetOption {
                key: key.to_string(),
                value: value.to_string(),
            },
            user,
        )?;
        Ok(())
    }

    /// The port's `reportPrintPort` text (asynManager.c:1020-1124): the
    /// manager block, then the driver's `report(level)`, run on the actor
    /// thread. The caller picks the stream, as C's caller passes `fp`.
    pub fn report_blocking(&self, level: i32) -> AsynResult<String> {
        let user = AsynUser::default();
        let op = RequestOp::Report {
            level,
            sync_locked: false,
        };
        let result = self.submit_blocking(op, user)?;
        Ok(String::from_utf8_lossy(result.data.as_deref().unwrap_or_default()).into_owned())
    }

    /// Apply input EOS bytes to the port through the actor — C
    /// `pasynOctet->setInputEos`. asynRecord IEOS writes (and any
    /// other caller that wants to change the in-driver EOS) MUST
    /// reach the driver via this path; the previous option-key
    /// route only wrote to `PortDriverBase::options` which no
    /// driver consumes.
    ///
    /// Takes the caller's `AsynUser` for the reason
    /// [`Self::get_option_blocking`] does: C runs the EOS write inside the
    /// caller's queued request (`callbackSetEos`, asynRecord.c:851-854).
    pub fn set_input_eos_blocking(&self, user: AsynUser, eos: &[u8]) -> AsynResult<()> {
        self.submit_blocking(RequestOp::SetInputEos { eos: eos.to_vec() }, user)?;
        Ok(())
    }

    /// Apply output EOS bytes — C `pasynOctet->setOutputEos`.
    pub fn set_output_eos_blocking(&self, user: AsynUser, eos: &[u8]) -> AsynResult<()> {
        self.submit_blocking(RequestOp::SetOutputEos { eos: eos.to_vec() }, user)?;
        Ok(())
    }

    /// Read back the driver's input EOS bytes — C `pasynOctet->getInputEos`,
    /// the read half asynRecord's `getEos` (asynRecord.c:1987-2025) runs after
    /// every IEOS/OEOS put.
    pub fn get_input_eos_blocking(&self, user: AsynUser) -> AsynResult<Vec<u8>> {
        let result = self.submit_blocking(RequestOp::GetInputEos, user)?;
        Ok(result.data.unwrap_or_default())
    }

    /// Read back the driver's output EOS bytes — C `pasynOctet->getOutputEos`.
    pub fn get_output_eos_blocking(&self, user: AsynUser) -> AsynResult<Vec<u8>> {
        let result = self.submit_blocking(RequestOp::GetOutputEos, user)?;
        Ok(result.data.unwrap_or_default())
    }

    pub async fn get_option(&self, user: AsynUser, key: &str) -> AsynResult<String> {
        let result = self
            .submit_async(
                RequestOp::GetOption {
                    key: key.to_string(),
                },
                user,
            )
            .await?;
        result.option_value.ok_or_else(|| AsynError::Status {
            status: AsynStatus::Error,
            message: "get_option returned no value".into(),
        })
    }

    /// Async [`Self::set_option_blocking`] — same rule: the caller owns the
    /// `AsynUser` that bounds the write.
    pub async fn set_option(&self, user: AsynUser, key: &str, value: &str) -> AsynResult<()> {
        self.submit_async(
            RequestOp::SetOption {
                key: key.to_string(),
                value: value.to_string(),
            },
            user,
        )
        .await?;
        Ok(())
    }

    // --- Multi-device convenience methods ---

    /// The port-side half of C `pasynManager->connectDevice(pasynUser, port,
    /// addr)` (asynManager.c:1324-1357): create the device's dpCommon on a
    /// multi-device port (`locateDevice(..., TRUE)`) so it is counted and
    /// reported from the moment a user binds to it. Every user bind — a
    /// record's device support at init, `asynRecord`'s PORT/ADDR connect —
    /// goes through here; it is not the transport `connect` of
    /// [`Self::connect_addr_blocking`]. C does it on the caller's thread under
    /// `asynManagerLock`, so this takes the port's device-list lock and asks
    /// nothing of the actor: `asynRecord` binds under the record's lock.
    /// Answers the cells of the `dpCommon` the user is bound to (see
    /// [`crate::port::DpCells`]), with the device's trace slot.
    pub fn connect_device(&self, addr: i32) -> crate::port::DpCells {
        self.devices.connect_user(addr)
    }

    /// The port's announcement owner, which its exception lists hang off.
    #[cfg(feature = "epics")]
    pub(crate) fn announcer(&self) -> crate::port::ExceptionAnnouncer {
        self.devices.announcer()
    }

    /// C `exceptionCallbackAdd` (asynManager.c:1364-1382) for a user bound to
    /// `addr`; dropping the guard is `exceptionCallbackRemove`. The callback
    /// runs on the announcing thread — this port's actor, mid-transition — so
    /// it may read [`Self::connect_device`]'s cells but must not wait on this
    /// port.
    pub fn exception_callback_add<F>(
        &self,
        addr: i32,
        callback: F,
    ) -> crate::exception::ExceptionCallbackGuard
    where
        F: Fn(&crate::exception::ExceptionEvent<'_>) + Send + Sync + 'static,
    {
        self.devices.exception_callback_add(addr, callback)
    }

    /// C `exceptionDisconnect` (asynManager.c:2165-2190) for a user bound to
    /// `addr`. Queued without waiting: its caller is typically another port's
    /// exception callback, running on that port's actor, and C's callers
    /// ignore the status (drvLove.c:686).
    pub fn exception_disconnect(&self, addr: i32) -> AsynResult<()> {
        self.submit_unanswered(
            RequestOp::ExceptionDisconnect,
            AsynUser::default().with_addr(addr),
        )
    }

    /// [`Self::exception_disconnect`] waiting for C's status: an already-down
    /// `dpCommon` answers `asynError` with C's errorMessage (asynManager.c:2176-2181).
    pub fn exception_disconnect_blocking(&self, addr: i32) -> AsynResult<()> {
        self.submit_blocking(
            RequestOp::ExceptionDisconnect,
            AsynUser::default().with_addr(addr),
        )
        .map(drop)
    }

    /// C `exceptionConnect` (asynManager.c:2142-2163) for a user bound to
    /// `addr`: an already-up `dpCommon` answers `asynError` with C's
    /// errorMessage.
    pub fn exception_connect_blocking(&self, addr: i32) -> AsynResult<()> {
        self.submit_blocking(
            RequestOp::ExceptionConnect,
            AsynUser::default().with_addr(addr),
        )
        .map(drop)
    }

    /// Was the port shut down? See [`crate::port::DeviceTable::is_defunct`].
    pub(crate) fn is_defunct(&self) -> bool {
        self.devices.is_defunct()
    }

    pub fn connect_addr_blocking(&self, addr: i32) -> AsynResult<()> {
        let user = AsynUser::new(0).with_addr(addr);
        self.submit_blocking(RequestOp::ConnectAddr, user)?;
        Ok(())
    }

    pub fn disconnect_addr_blocking(&self, addr: i32) -> AsynResult<()> {
        let user = AsynUser::new(0).with_addr(addr);
        self.submit_blocking(RequestOp::DisconnectAddr, user)?;
        Ok(())
    }

    /// The port's C `queueLockPortTimeout`: every SyncIO call queues with at
    /// least this deadline — see [`AsynUser::locking_port`].
    pub fn queue_lock_port_timeout(&self) -> Duration {
        self.devices.queue_lock_port_timeout()
    }

    /// C `pasynManager->setQueueLockPortTimeout` (asynManager.c:2393-2406),
    /// behind the iocsh `asynSetQueueLockPortTimeout`.
    pub fn set_queue_lock_port_timeout(&self, timeout: Duration) {
        self.devices.set_queue_lock_port_timeout(timeout);
    }

    /// C `pasynManager->enable(pasynUser, enable)` (asynManager.c:2224-2251),
    /// fired by `asynRecord` `ENBL` field writes (`asynRecord.c:484-486`).
    ///
    /// `addr` is the address of the caller's user, not a scope switch: C has
    /// one `enable`, and `findDpCommon` (:538-545) makes it land on the DEVICE's
    /// `dpCommon` for a multi-device port the caller addressed, on the port's
    /// own otherwise. `-1` names the port explicitly.
    ///
    /// C stores under `asynManagerLock` on the caller's thread and raises the
    /// exception there after unlocking, so asynRecord's `exceptCallback` runs
    /// inside `special()`, once per put (asynRecord.c:905-917). The actor is
    /// woken as `announceExceptionOccurred`'s `notifyPortThread` wakes it.
    pub fn set_enable(&self, addr: i32, enable: bool) -> AsynResult<()> {
        self.devices.enable(addr, enable)?;
        self.cells.nudge();
        Ok(())
    }

    /// C `pasynManager->autoConnect(pasynUser, autoConnect)`
    /// (asynManager.c:2312-2329), fired by `asynRecord` `AUCT` field writes
    /// (`asynRecord.c:481-482`). Emits `asynExceptionAutoConnect`
    /// unconditionally; `addr` resolves as in [`Self::set_enable`].
    /// Stored and announced here, as [`Self::set_enable`]; the connect timer it
    /// owes is the actor's.
    pub fn set_auto_connect(&self, addr: i32, yes: bool) -> AsynResult<()> {
        self.devices.auto_connect(addr, yes);
        self.cells.nudge();
        Ok(())
    }

    // --- Bounds convenience methods ---

    pub fn get_bounds_int32_blocking(&self, reason: usize, addr: i32) -> AsynResult<(i64, i64)> {
        let user = AsynUser::new(reason).with_addr(addr);
        let result = self.submit_blocking(RequestOp::GetBoundsInt32, user)?;
        result.bounds.ok_or_else(|| AsynError::Status {
            status: AsynStatus::Error,
            message: "get_bounds returned no bounds".into(),
        })
    }

    pub fn get_bounds_int64_blocking(&self, reason: usize, addr: i32) -> AsynResult<(i64, i64)> {
        let user = AsynUser::new(reason).with_addr(addr);
        let result = self.submit_blocking(RequestOp::GetBoundsInt64, user)?;
        result.bounds.ok_or_else(|| AsynError::Status {
            status: AsynStatus::Error,
            message: "get_bounds returned no bounds".into(),
        })
    }

    // --- Port-state query convenience methods ---

    /// C `pasynManager->isEnabled` (asynManager.c:2345-2359): the `enabled`
    /// flag of the `dpCommon` this port resolves `addr` to.
    ///
    /// The address is not decoration. `findDpCommon` hands back the DEVICE's
    /// slot on an `ASYN_MULTIDEVICE` port whenever the user names one
    /// (:538-546), so a per-device `asynEnable P 1 0` is invisible at addr 0
    /// and at the port. `-1` asks the port's own slot — the answer for every
    /// single-device port, whatever addr is passed.
    pub fn is_enabled_blocking(&self, addr: i32) -> AsynResult<bool> {
        let result =
            self.submit_blocking(RequestOp::GetEnable, AsynUser::new(0).with_addr(addr))?;
        Ok(result.int_val.unwrap_or(0) != 0)
    }

    /// C `pasynManager->isAutoConnect` (asynManager.c:2361-2373) — same
    /// per-address resolution as [`Self::is_enabled_blocking`].
    pub fn is_auto_connect_blocking(&self, addr: i32) -> AsynResult<bool> {
        let result =
            self.submit_blocking(RequestOp::GetAutoConnect, AsynUser::new(0).with_addr(addr))?;
        Ok(result.int_val.unwrap_or(0) != 0)
    }

    /// C `pasynManager->isConnected` (asynManager.c:2331-2343) — same
    /// per-address resolution as [`Self::is_enabled_blocking`].
    pub fn is_connected_blocking(&self, addr: i32) -> AsynResult<bool> {
        let result =
            self.submit_blocking(RequestOp::GetConnected, AsynUser::new(0).with_addr(addr))?;
        Ok(result.int_val.unwrap_or(0) != 0)
    }

    /// Async twins of the three port-state queries above. An `asynRecord`
    /// exception callback runs on the *port actor thread* (the driver announces
    /// the exception from inside its own op), so it cannot use the `_blocking`
    /// forms — a round trip to the actor from the actor would deadlock. The
    /// callback spawns the refresh onto the runtime instead and awaits these.
    pub async fn is_enabled(&self, addr: i32) -> AsynResult<bool> {
        let result = self
            .submit_async(RequestOp::GetEnable, AsynUser::new(0).with_addr(addr))
            .await?;
        Ok(result.int_val.unwrap_or(0) != 0)
    }

    /// Async twin of [`Self::is_auto_connect_blocking`].
    pub async fn is_auto_connect(&self, addr: i32) -> AsynResult<bool> {
        let result = self
            .submit_async(RequestOp::GetAutoConnect, AsynUser::new(0).with_addr(addr))
            .await?;
        Ok(result.int_val.unwrap_or(0) != 0)
    }

    /// Async twin of [`Self::is_connected_blocking`].
    pub async fn is_connected(&self, addr: i32) -> AsynResult<bool> {
        let result = self
            .submit_async(RequestOp::GetConnected, AsynUser::new(0).with_addr(addr))
            .await?;
        Ok(result.int_val.unwrap_or(0) != 0)
    }

    /// Connect the port's transport (blocking) — C `pasynCommon->connect`
    /// reached through a PORT-level user (`connectDevice(port, -1)`), so the
    /// Connect-queue waiver applies (asynManager.c:1538-1540) and the request
    /// runs on a disconnected port — this is the route that brings a down
    /// line up. A device-addressed connect (asynRecord CNCT at the record's
    /// ADDR) goes through [`Self::submit_blocking`] with the caller's own
    /// user, which a disconnected multi-device port refuses, as C does.
    pub fn connect_blocking(&self) -> AsynResult<()> {
        self.submit_blocking(RequestOp::Connect, AsynUser::new(0).with_addr(-1))?;
        Ok(())
    }

    /// Disconnect the port's transport (blocking) — C `pasynCommon->disconnect`
    /// through a PORT-level user; see [`Self::connect_blocking`].
    pub fn disconnect_blocking(&self) -> AsynResult<()> {
        self.submit_blocking(RequestOp::Disconnect, AsynUser::new(0).with_addr(-1))?;
        Ok(())
    }

    /// Install the echo interpose on the device `addr` names (blocking) — C
    /// `asynInterposeEcho(portName, addr)`, whose `addr` reaches
    /// `interposeInterface` unchanged (asynInterposeEcho.c:176). The user carries
    /// it, as it does in C: `interposeInterface` resolves the device from it.
    pub fn push_echo_interpose_blocking(&self, addr: i32) -> AsynResult<()> {
        self.submit_blocking(
            RequestOp::PushEchoInterpose,
            AsynUser::new(0).with_addr(addr),
        )?;
        Ok(())
    }

    /// Install the delay interpose on the device `addr` names (blocking) — C
    /// `asynInterposeDelay(portName, addr, delay)` (asynInterposeDelay.c:187,200).
    pub fn push_delay_interpose_blocking(
        &self,
        addr: i32,
        delay: std::time::Duration,
    ) -> AsynResult<()> {
        self.submit_blocking(
            RequestOp::PushDelayInterpose { delay },
            AsynUser::new(0).with_addr(addr),
        )?;
        Ok(())
    }

    /// Install the EOS interpose on `addr`'s octet stack — C
    /// `asynInterposeEosConfig(portName, addr, processEosIn, processEosOut)`.
    pub fn push_eos_interpose_blocking(
        &self,
        addr: i32,
        process_in: bool,
        process_out: bool,
    ) -> AsynResult<()> {
        self.submit_blocking(
            RequestOp::PushEosInterpose {
                process_in,
                process_out,
            },
            AsynUser::new(0).with_addr(addr),
        )?;
        Ok(())
    }

    /// Install the flush-timeout interpose on `addr`'s octet stack — C
    /// `asynInterposeFlushConfig(portName, addr, timeout)`.
    pub fn push_flush_interpose_blocking(
        &self,
        addr: i32,
        flush_timeout: std::time::Duration,
    ) -> AsynResult<()> {
        self.submit_blocking(
            RequestOp::PushFlushInterpose { flush_timeout },
            AsynUser::new(0).with_addr(addr),
        )?;
        Ok(())
    }

    /// Set the port's time-stamp source to the named one, or clear it with
    /// `None` — C `asynRegisterTimeStampSource` /
    /// `asynUnregisterTimeStampSource`. The name must have been published with
    /// [`crate::timestamp::register_time_stamp_source`], C's
    /// `registryFunctionAdd`.
    pub fn set_time_stamp_source_blocking(&self, name: Option<&str>) -> AsynResult<()> {
        self.submit_blocking(
            RequestOp::SetTimeStampSource {
                name: name.map(str::to_string),
            },
            AsynUser::default(),
        )?;
        Ok(())
    }

    // --- asynGpib convenience methods ---
    //
    // C's `pasynGpib` is a global vtable a gpib-aware user calls after
    // `findInterface(asynGpibType)` (asynGpibDriver.h:45-62); each method is
    // passed straight to the driver (asynGpib.c:472-496). Here the handle *is*
    // that vtable — ask [`Self::has_interface`] first (the `findInterface`), then
    // call. Each takes the caller's `AsynUser` because in C the caller's
    // `pasynUser` is what the command runs under: its `addr` selects the GPIB
    // device (`vxiAddressedCmd` reads it with `getAddr`, drvVxi11.c:1372) and its
    // `timeout` bounds the bus traffic.

    /// C `pasynGpib->universalCmd` — send one universal command byte
    /// (asynGpib.c:480-484). The byte comes from
    /// [`crate::interfaces::gpib::universal_cmd_byte`].
    pub fn gpib_universal_cmd_blocking(&self, user: AsynUser, cmd: u8) -> AsynResult<()> {
        self.submit_blocking(RequestOp::GpibUniversalCmd { cmd }, user)?;
        Ok(())
    }

    /// C `pasynGpib->addressedCmd` — send an addressed-command frame
    /// (asynGpib.c:472-478). The frame comes from
    /// [`crate::interfaces::gpib::addressed_request`].
    pub fn gpib_addressed_cmd_blocking(&self, user: AsynUser, data: Vec<u8>) -> AsynResult<()> {
        self.submit_blocking(RequestOp::GpibAddressedCmd { data }, user)?;
        Ok(())
    }

    /// C `pasynGpib->ifc` — assert Interface Clear (asynGpib.c:486-490).
    pub fn gpib_ifc_blocking(&self, user: AsynUser) -> AsynResult<()> {
        self.submit_blocking(RequestOp::GpibIfc, user)?;
        Ok(())
    }

    /// C `pasynGpib->ren` — set the Remote Enable line (asynGpib.c:492-496).
    pub fn gpib_ren_blocking(&self, user: AsynUser, enable: bool) -> AsynResult<()> {
        self.submit_blocking(RequestOp::GpibRen { enable }, user)?;
        Ok(())
    }
}

type StringParamSlot = Arc<Mutex<Option<AsynResult<Vec<u8>>>>>;

fn string_param_call(reason: usize, addr: i32, max_chars: usize) -> (DriverCall, StringParamSlot) {
    let result: StringParamSlot = Arc::new(Mutex::new(None));
    let slot = result.clone();
    let call = DriverCall::new(move |driver| {
        let value = driver.base().get_string_param(reason, addr).map(|bytes| {
            let text = &bytes[..bytes.iter().position(|&c| c == 0).unwrap_or(bytes.len())];
            text[..text.len().min(max_chars.saturating_sub(1))].to_vec()
        });
        *slot.lock().unwrap_or_else(|e| e.into_inner()) = Some(value);
    });
    (call, result)
}

fn string_param_result(result: &StringParamSlot) -> AsynResult<Vec<u8>> {
    result
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .take()
        .unwrap_or_else(|| {
            Err(AsynError::Status {
                status: AsynStatus::Error,
                message: "getStringParam did not run".into(),
            })
        })
}

/// [`PortHandle::set_params_and_notify`] around sections of the caller's, as
/// C runs the sets, a section and `callParamCallbacks` under one lock
/// (NDPluginDriver.cpp:332, :539). One per caller, reused: a section
/// allocates nothing of its own.
pub struct CallbacksGate<T = ()> {
    port: PortHandle,
    sections: Arc<crate::request::Sections>,
    kept: Arc<crate::request::Kept<T>>,
    /// The next section's number.
    seq: u32,
}

impl<T> CallbacksGate<T> {
    /// An empty `updates` for [`Self::open`]: the one an earlier section
    /// left once the actor has run it, so a section's sets allocate nothing.
    pub fn updates(&self) -> Vec<crate::request::ParamSetValue> {
        self.sections.updates()
    }

    /// Make spare `updates` for a caller whose steady pattern has up to `n`
    /// sections the actor has not run yet, before its first section: they
    /// carry sections from the start, so the pattern's peak takes them all
    /// from spares however late it first comes. There is room for what `n`
    /// sections keep, too.
    pub fn keep_spares(&self, n: usize) {
        self.sections.keep(n);
        self.kept.reserve(n);
    }

    /// Queue the sets ahead of anything the section causes; the callbacks
    /// fire once the returned [`CallbacksAfter`] ends. Until then the port
    /// runs only requests made in [`CallbacksAfter::scope`]: `within`, the
    /// caller's, else a new one.
    pub fn open(
        &mut self,
        addr: i32,
        time_stamp: Option<SystemTime>,
        updates: Vec<crate::request::ParamSetValue>,
        within: SectionScope,
    ) -> AsynResult<CallbacksAfter<'_, T>> {
        let scope = SectionScope::for_section(within);
        self.sections.open(scope);
        self.port.submit_unanswered_in(
            RequestOp::CallParamCallbacks {
                addr,
                updates,
                time_stamp,
                gate: Some(SectionCallbacks::of_sets(&self.sections, self.seq)),
            },
            AsynUser::new(0).with_addr(addr),
            within,
        )?;
        Ok(CallbacksAfter {
            gate: self,
            addr,
            scope,
        })
    }
}

/// The callbacks a [`CallbacksGate::open`] section owes at its end:
/// [`Self::end`], or the drop of one never ended.
#[must_use = "the callbacks fire when the section ends"]
pub struct CallbacksAfter<'a, T = ()> {
    gate: &'a mut CallbacksGate<T>,
    addr: i32,
    scope: SectionScope,
}

impl<T> CallbacksAfter<'_, T> {
    /// The scope whose requests the port runs while it holds the callbacks.
    pub fn scope(&self) -> SectionScope {
        self.scope
    }

    /// End the section. The callbacks fire on the actor, from this end when
    /// the actor holds them, else as soon as it reaches the sets.
    pub fn end(self) -> AsynResult<()> {
        std::mem::ManuallyDrop::new(self).finish()
    }

    /// [`Self::end`], dropping `kept` once the callbacks have fired, or will
    /// not because the port is gone.
    pub fn end_keeping(self, kept: T) -> AsynResult<()> {
        self.gate.kept.keep(self.gate.seq, kept);
        self.end()
    }

    fn finish(&mut self) -> AsynResult<()> {
        let gate = &mut *self.gate;
        let seq = gate.seq;
        gate.seq = seq.wrapping_add(1);
        if !gate.sections.end(seq) {
            return Ok(());
        }
        gate.port.submit_unanswered_in(
            RequestOp::CallParamCallbacks {
                addr: self.addr,
                updates: Vec::new(),
                time_stamp: None,
                gate: Some(SectionCallbacks::of_end(&gate.sections, seq)),
            },
            AsynUser::new(0).with_addr(self.addr),
            self.scope,
        )
    }
}

impl<T> Drop for CallbacksAfter<'_, T> {
    fn drop(&mut self) {
        // A gone actor has nothing to post.
        let _ = self.finish();
    }
}

type ArraySlot = Arc<Mutex<Option<AsynResult<()>>>>;

fn array_call(reason: usize, addr: i32, value: ParamValue) -> (DriverCall, ArraySlot) {
    let result = Arc::new(Mutex::new(None));
    let slot = result.clone();
    let call = DriverCall::new(move |driver| {
        *slot.lock().unwrap_or_else(|e| e.into_inner()) =
            Some(driver.base().do_callbacks_array(reason, addr, value));
    });
    (call, result)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::param::ParamType;
    use crate::port::InterfaceMask;
    use crate::port::{PortDriver, PortDriverBase, PortFlags};
    use crate::port_actor::PortActor;

    struct TestDriver {
        base: PortDriverBase,
    }

    impl TestDriver {
        fn new() -> Self {
            let mut base = PortDriverBase::new(
                "handle_test",
                1,
                PortFlags::default(),
                InterfaceMask::INT32 | InterfaceMask::FLOAT64 | InterfaceMask::OCTET,
                InterfaceMask::NONE,
            );
            base.create_param("VAL", ParamType::Int32).unwrap();
            base.create_param("F64", ParamType::Float64).unwrap();
            base.create_param("MSG", ParamType::Octet).unwrap();
            Self { base }
        }
    }

    impl PortDriver for TestDriver {
        fn base(&self) -> &PortDriverBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut PortDriverBase {
            &mut self.base
        }
    }

    fn make_handle(driver: impl PortDriver) -> PortHandle {
        let interrupts = Arc::new(InterruptManager::new());
        let (tx, rx) = mpsc::unbounded_channel();
        let actor = PortActor::new(Box::new(driver), rx);
        let actor_link = actor.link();
        std::thread::Builder::new()
            .name("test-handle-actor".into())
            .spawn(actor.registered())
            .unwrap();
        PortHandle::new(
            tx,
            "handle_test".into(),
            interrupts,
            actor_link,
            Arc::new(TraceManager::new()),
        )
    }

    /// A handle on `driver`'s actor parked idle, with no thread to run it.
    fn make_parked_handle(driver: impl PortDriver) -> PortHandle {
        let (tx, rx) = mpsc::unbounded_channel();
        let actor = PortActor::new(Box::new(driver), rx);
        let actor_link = actor.link();
        actor.parked();
        PortHandle::new(
            tx,
            "handle_test".into(),
            Arc::new(InterruptManager::new()),
            actor_link,
            Arc::new(TraceManager::new()),
        )
    }

    /// C's caller runs a synchronous port's request under `synchronousLock`
    /// with no thread in between (asynManager.c:1579-1581): a request on an
    /// idle port runs with the port's thread not running at all.
    #[test]
    fn a_synchronous_request_on_an_idle_port_needs_no_port_thread() {
        let handle = make_parked_handle(TestDriver::new());
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let read = handle
                .write_int32_blocking(0, 0, 7)
                .and_then(|()| handle.read_int32_blocking(0, 0));
            let _ = done_tx.send((read, handle.lend.state()));
        });
        let (read, state) = done_rx
            .recv_timeout(Duration::from_secs(5))
            .expect("the request waited for a port thread");
        assert_eq!(read.unwrap(), 7);
        assert_eq!(state, "idle");
    }

    /// A caller finding the idle port held queues as before, and the holder's
    /// release hands the actor home to run it.
    #[test]
    fn a_request_behind_the_holder_of_an_idle_port_runs_at_its_release() {
        let handle = make_handle(TestDriver::new());
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(5));
        while handle.lend.state() != "idle" {
            assert!(Instant::now() < deadline, "the actor never went idle");
            std::thread::yield_now();
        }
        let hold = handle.hold_driver_blocking::<TestDriver>().unwrap();
        assert_eq!(handle.lend.state(), "held idle");

        let behind = handle.clone();
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let _ = done_tx.send(behind.write_int32_blocking(0, 0, 3));
        });
        assert!(
            done_rx.recv_timeout(Duration::from_millis(100)).is_err(),
            "ran while the port was held"
        );
        drop(hold);
        done_rx
            .recv_timeout(Duration::from_secs(5))
            .expect("the queued request never ran")
            .unwrap();
        assert_eq!(handle.read_int32_blocking(0, 0).unwrap(), 3);
    }

    /// A step a driver defers from inside a hold runs before that hold's
    /// step returns, as it does after a queued request's driver call.
    #[test]
    fn a_step_deferred_inside_a_hold_runs_before_the_step_returns() {
        let handle = make_handle(TestDriver::new());
        let ran = Arc::new(Mutex::new(Vec::new()));
        let mut hold = handle.hold_driver_blocking::<TestDriver>().unwrap();
        let r = Arc::clone(&ran);
        hold.run(move |d| {
            d.base_mut()
                .defer_to_driver(move |_| r.lock().unwrap().push("run"))
        })
        .unwrap();
        assert_eq!(*ran.lock().unwrap(), ["run"]);
        let r = Arc::clone(&ran);
        drop(hold);
        handle
            .lent_driver_blocking(move |d| {
                d.base_mut()
                    .defer_to_driver(move |_| r.lock().unwrap().push("lent"))
            })
            .unwrap();
        assert_eq!(*ran.lock().unwrap(), ["run", "lent"]);
    }

    #[test]
    fn a_blocking_request_outside_a_forbid_scope_runs() {
        let handle = make_handle(TestDriver::new());
        drop(forbid_blocking(handle.port_name()));
        let _other = forbid_blocking("another_port");
        handle.write_int32_blocking(0, 0, 1).unwrap();
    }

    #[cfg(debug_assertions)]
    #[test]
    #[should_panic(expected = "ForbidBlocking")]
    fn a_blocking_request_inside_a_forbid_scope_panics() {
        let handle = make_handle(TestDriver::new());
        let _forbid = forbid_blocking(handle.port_name());
        let _ = handle.set_params_blocking(0, Vec::new());
    }

    /// C `queueRequest` refuses a disconnected port before queueing
    /// (asynManager.c:1549-1552), and a queued cell's body runs on the port.
    #[test]
    fn queue_request_gates_then_runs_the_cell() {
        use crate::request::{CellBody, Unrun};
        use std::sync::mpsc as std_mpsc;

        struct Ran(std_mpsc::SyncSender<()>);
        impl CellBody for Ran {
            fn process(&self, port: &mut dyn PortCalls) {
                let _ = port.call(&mut RequestOp::Int32Read, AsynUser::new(0));
                self.0.send(()).unwrap();
            }
            fn unrun(&self, why: Unrun) {
                panic!("the queued request did not run: {why:?}");
            }
            fn done(self: Arc<Self>) {}
        }

        // Down from the start (asynManager.c:523), and nothing connects it.
        let mut down = TestDriver::new();
        down.base.init_auto_connect(false);
        let handle = make_handle(down);
        let (tx, _rx) = std_mpsc::sync_channel(1);
        let cell = handle.new_cell(Arc::new(Ran(tx)));
        let e = handle.queue_request(&cell, &AsynUser::new(0)).unwrap_err();
        assert_eq!(e.status(), AsynStatus::Disconnected);
        assert_eq!(e.message(), "port handle_test not connected");

        let handle = make_handle(TestDriver::new());
        let (tx, rx) = std_mpsc::sync_channel(1);
        let cell = handle.new_cell(Arc::new(Ran(tx)));
        handle.queue_request(&cell, &AsynUser::new(0)).unwrap();
        rx.recv_timeout(Duration::from_secs(5)).unwrap();
    }

    /// C's block holder is the `asynUser` (asynManager.c:1709-1712), and the
    /// drain loop admits that user's next `queueRequest` while it holds
    /// (:889-892): a cell that blocked runs again ahead of another user's
    /// request, which waits for the unblock.
    #[test]
    fn a_cell_that_blocked_is_admitted_while_another_user_is_held() {
        use crate::request::{CellBody, Unrun};
        use std::sync::atomic::{AtomicU32, Ordering};
        use std::sync::mpsc as std_mpsc;

        struct Holder {
            runs: AtomicU32,
            tx: std_mpsc::Sender<&'static str>,
        }
        impl CellBody for Holder {
            fn process(&self, port: &mut dyn PortCalls) {
                let (mut op, said) = match self.runs.fetch_add(1, Ordering::SeqCst) {
                    0 => (RequestOp::BlockProcess { all_devices: true }, "blocked"),
                    _ => (RequestOp::UnblockProcess { all_devices: true }, "unblocked"),
                };
                port.call(&mut op, AsynUser::new(0)).unwrap();
                self.tx.send(said).unwrap();
            }
            fn unrun(&self, why: Unrun) {
                panic!("the holder did not run: {why:?}");
            }
            fn done(self: Arc<Self>) {}
        }

        let mut driver = TestDriver::new();
        driver.base.flags.can_block = true;
        driver.base.params.set_int32(0, 0, 5).unwrap();
        let mut handle = make_handle(driver);
        handle.set_can_block(true);
        let (tx, rx) = std_mpsc::channel();
        let cell = handle.new_cell(Arc::new(Holder {
            runs: AtomicU32::new(0),
            tx: tx.clone(),
        }));
        handle.queue_request(&cell, &AsynUser::new(0)).unwrap();
        assert_eq!(rx.recv_timeout(Duration::from_secs(5)), Ok("blocked"));

        let other = handle.clone();
        std::thread::spawn(move || {
            other
                .submit_blocking(RequestOp::Int32Read, AsynUser::new(0))
                .unwrap();
            tx.send("other").unwrap();
        });
        assert!(
            rx.recv_timeout(Duration::from_millis(200)).is_err(),
            "another user's request ran while the cell held the block"
        );

        handle.queue_request(&cell, &AsynUser::new(0)).unwrap();
        assert_eq!(
            rx.recv_timeout(Duration::from_secs(5)),
            Ok("unblocked"),
            "the holder's own next request was not admitted"
        );
        assert_eq!(rx.recv_timeout(Duration::from_secs(5)), Ok("other"));
    }

    /// A cell whose body blocks the whole port on its first run and, on its
    /// second, unblocks it from inside the body when `unblock_in_body`.
    struct SelfBlocker {
        cell: std::sync::OnceLock<std::sync::Weak<crate::request::RequestCell>>,
        runs: std::sync::atomic::AtomicU32,
        tx: std::sync::mpsc::Sender<&'static str>,
    }

    impl crate::request::CellBody for SelfBlocker {
        fn process(&self, _port: &mut dyn PortCalls) {
            let cell = self.cell.get().unwrap().upgrade().unwrap();
            match self.runs.fetch_add(1, std::sync::atomic::Ordering::SeqCst) {
                0 => {
                    cell.block_process_callback(true).unwrap();
                    self.tx.send("blocked").unwrap();
                }
                _ => {
                    cell.unblock_process_callback(true).unwrap();
                    self.tx.send("unblocked").unwrap();
                }
            }
        }
        fn unrun(&self, why: crate::request::Unrun) {
            panic!("the blocker did not run: {why:?}");
        }
        fn done(self: Arc<Self>) {}
    }

    /// A blocking port whose cell has blocked it, with another user's
    /// `Int32Read` held behind the block; that user says "other" once it ran.
    fn blocked_port() -> (
        PortHandle,
        Arc<crate::request::RequestCell>,
        std::sync::mpsc::Receiver<&'static str>,
    ) {
        let mut driver = TestDriver::new();
        driver.base.flags.can_block = true;
        driver.base.params.set_int32(0, 0, 5).unwrap();
        let mut handle = make_handle(driver);
        handle.set_can_block(true);
        let (tx, rx) = std::sync::mpsc::channel();
        let body = Arc::new(SelfBlocker {
            cell: std::sync::OnceLock::new(),
            runs: std::sync::atomic::AtomicU32::new(0),
            tx: tx.clone(),
        });
        let cell = handle.new_cell(body.clone());
        body.cell.set(Arc::downgrade(&cell)).unwrap();
        handle.queue_request(&cell, &AsynUser::new(0)).unwrap();
        assert_eq!(rx.recv_timeout(Duration::from_secs(5)), Ok("blocked"));

        let other = handle
            .try_submit(RequestOp::Int32Read, AsynUser::new(0))
            .unwrap();
        std::thread::spawn(move || {
            other.wait_blocking(fact_budget::FACT_BUDGET).unwrap();
            tx.send("other").unwrap();
        });
        assert!(
            rx.recv_timeout(Duration::from_millis(200)).is_err(),
            "another user's request ran while the cell held the block"
        );
        (handle, cell, rx)
    }

    /// C `unblockProcessCallback` from the port thread, inside the holder's
    /// own callback (asynManager.c:1727-1786): the release lands when the
    /// body returns, and the held user runs.
    #[test]
    fn unblocking_inside_the_body_releases_the_held_user() {
        let (handle, cell, rx) = blocked_port();
        handle.queue_request(&cell, &AsynUser::new(0)).unwrap();
        assert_eq!(rx.recv_timeout(Duration::from_secs(5)), Ok("unblocked"));
        assert_eq!(rx.recv_timeout(Duration::from_secs(5)), Ok("other"));
    }

    /// C `unblockProcessCallback` from any thread signals the port thread
    /// (:1786), which then runs what the holder held back.
    #[test]
    fn unblocking_from_another_thread_wakes_the_port() {
        let (_handle, cell, rx) = blocked_port();
        std::thread::spawn(move || cell.unblock_process_callback(true).unwrap())
            .join()
            .unwrap();
        assert_eq!(rx.recv_timeout(Duration::from_secs(5)), Ok("other"));
    }

    /// A port-wide holder dropped with its block still held releases it;
    /// C leaks it (see `RequestCell`'s drop).
    #[test]
    fn dropping_a_holding_cell_wakes_the_port() {
        let (_handle, cell, rx) = blocked_port();
        drop(cell);
        assert_eq!(rx.recv_timeout(Duration::from_secs(5)), Ok("other"));
    }

    /// C's refusals, in C's order and text (:1694-1758).
    #[test]
    fn block_refusals_carry_c_text() {
        use crate::request::{CellBody, Unrun};
        use std::sync::mpsc as std_mpsc;

        fn text(e: AsynError) -> String {
            e.message()
        }

        // Nothing blocked.
        let (handle, cell, _rx) = blocked_port();
        let idle = handle.new_cell(Arc::new(SelfBlocker {
            cell: std::sync::OnceLock::new(),
            runs: std::sync::atomic::AtomicU32::new(0),
            tx: std_mpsc::channel().0,
        }));
        assert_eq!(
            text(idle.unblock_process_callback(true).unwrap_err()),
            "asynManager::unblockProcessCallback but not locked"
        );
        assert_eq!(
            text(cell.unblock_process_callback(false).unwrap_err()),
            "asynManager::unblockProcessCallback but not locked"
        );
        let mut tokened = AsynUser::new(0);
        tokened.block_token = Some(crate::user::next_block_token());
        assert_eq!(
            text(
                handle
                    .submit_blocking(RequestOp::UnblockProcess { all_devices: true }, tokened)
                    .unwrap_err()
            ),
            "asynManager::unblockProcessCallback but not locked"
        );

        // A synchronous port, through the cell and through the op.
        let sync = make_handle(TestDriver::new());
        let sync_cell = sync.new_cell(Arc::new(SelfBlocker {
            cell: std::sync::OnceLock::new(),
            runs: std::sync::atomic::AtomicU32::new(0),
            tx: std_mpsc::channel().0,
        }));
        let synchronous = "asynManager::blockProcessCallback blockProcessCallback \
                           not supported because port is synchronous";
        assert_eq!(
            text(sync_cell.block_process_callback(true).unwrap_err()),
            synchronous
        );
        let mut tokened = AsynUser::new(0);
        tokened.block_token = Some(crate::user::next_block_token());
        assert_eq!(
            text(
                sync.submit_blocking(RequestOp::BlockProcess { all_devices: true }, tokened)
                    .unwrap_err()
            ),
            synchronous
        );

        // Queued: a cell queued behind a body that holds the port thread.
        struct Stall(parking_lot::Mutex<std_mpsc::Receiver<()>>);
        impl CellBody for Stall {
            fn process(&self, _port: &mut dyn PortCalls) {
                self.0.lock().recv_timeout(Duration::from_secs(5)).unwrap();
            }
            fn unrun(&self, why: Unrun) {
                panic!("the stall did not run: {why:?}");
            }
            fn done(self: Arc<Self>) {}
        }
        let mut driver = TestDriver::new();
        driver.base.flags.can_block = true;
        let mut port = make_handle(driver);
        port.set_can_block(true);
        let (go, wait) = std_mpsc::channel();
        let stall = port.new_cell(Arc::new(Stall(parking_lot::Mutex::new(wait))));
        let queued = port.new_cell(Arc::new(SelfBlocker {
            cell: std::sync::OnceLock::new(),
            runs: std::sync::atomic::AtomicU32::new(1),
            tx: std_mpsc::channel().0,
        }));
        port.queue_request(&stall, &AsynUser::new(0)).unwrap();
        port.queue_request(&queued, &AsynUser::new(0)).unwrap();
        assert_eq!(
            text(queued.block_process_callback(true).unwrap_err()),
            "asynManager::blockProcessCallback is queued"
        );
        go.send(()).unwrap();
        drop(cell);
    }

    /// The op path's `isQueued` (:1712-1716, :1745-1750): a user whose own
    /// request waits behind another user's block can neither block nor
    /// unblock until that request has run.
    #[test]
    fn a_user_with_a_queued_request_cannot_block_or_unblock() {
        let (handle, cell, rx) = blocked_port();
        let as_t = |t: u64| {
            let mut user = AsynUser::new(0).with_timeout(Duration::from_secs(5));
            user.block_token = Some(t);
            user
        };
        let t = crate::user::next_block_token();
        // T counts a block it never holds: no callback of T has run since.
        handle
            .submit_blocking(RequestOp::BlockProcess { all_devices: true }, as_t(t))
            .unwrap();
        let read = handle.try_submit(RequestOp::Int32Read, as_t(t)).unwrap();
        assert_eq!(
            handle
                .submit_blocking(RequestOp::BlockProcess { all_devices: true }, as_t(t))
                .unwrap_err()
                .message(),
            "asynManager::blockProcessCallback is queued"
        );
        assert_eq!(
            handle
                .submit_blocking(RequestOp::UnblockProcess { all_devices: true }, as_t(t))
                .unwrap_err()
                .message(),
            "asynManager::unblockProcessCallback is queued"
        );
        // Released, both run in queue order; T's read leaves T the holder.
        cell.unblock_process_callback(true).unwrap();
        assert_eq!(rx.recv_timeout(Duration::from_secs(5)), Ok("other"));
        read.wait_blocking(fact_budget::FACT_BUDGET).unwrap();
        handle
            .submit_blocking(RequestOp::UnblockProcess { all_devices: true }, as_t(t))
            .unwrap();
    }

    /// No block identity falls back to `reason` (reviewer5 B3): a user without
    /// a `block_token` can neither block nor release, nor is it admitted as
    /// the holder whose token equals its reason.
    #[test]
    fn a_user_without_a_block_identity_is_not_its_reason() {
        let mut driver = TestDriver::new();
        driver.base.flags.can_block = true;
        driver.base.params.set_int32(0, 0, 5).unwrap();
        let handle = make_handle(driver);
        let tokenless = || AsynUser::new(0).with_timeout(Duration::from_secs(5));
        assert!(
            handle
                .submit_blocking(RequestOp::BlockProcess { all_devices: true }, tokenless())
                .is_err()
        );

        let as_zero = || {
            let mut user = tokenless();
            user.block_token = Some(0);
            user
        };
        handle
            .submit_blocking(RequestOp::BlockProcess { all_devices: true }, as_zero())
            .unwrap();
        handle
            .submit_blocking(RequestOp::Int32Read, as_zero())
            .unwrap();
        assert!(
            handle
                .submit_blocking(RequestOp::UnblockProcess { all_devices: true }, tokenless())
                .is_err()
        );
        let other = handle.clone();
        let (tx, ran) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            other
                .submit_blocking(RequestOp::Int32Read, tokenless())
                .unwrap();
            tx.send(()).unwrap();
        });
        assert!(
            ran.recv_timeout(Duration::from_millis(200)).is_err(),
            "a tokenless user with reason 0 was admitted past holder 0"
        );
        handle
            .submit_blocking(RequestOp::UnblockProcess { all_devices: true }, as_zero())
            .unwrap();
        ran.recv_timeout(Duration::from_secs(5)).unwrap();
    }

    /// The synchronous-port inline path runs the body as the cell (reviewer5
    /// B4): every call the body makes carries the cell's block identity.
    #[test]
    fn a_synchronous_cell_body_calls_as_the_cell() {
        use crate::request::{CellBody, Unrun};

        struct Tokens {
            base: PortDriverBase,
            seen: Arc<parking_lot::Mutex<Vec<Option<u64>>>>,
        }
        impl PortDriver for Tokens {
            fn base(&self) -> &PortDriverBase {
                &self.base
            }
            fn base_mut(&mut self) -> &mut PortDriverBase {
                &mut self.base
            }
            fn read_int32(&mut self, user: &AsynUser) -> AsynResult<i32> {
                self.seen.lock().push(user.block_token);
                Ok(0)
            }
        }
        struct Read;
        impl CellBody for Read {
            fn process(&self, port: &mut dyn PortCalls) {
                port.call(&mut RequestOp::Int32Read, AsynUser::new(0))
                    .unwrap();
            }
            fn unrun(&self, why: Unrun) {
                panic!("the read did not run: {why:?}");
            }
            fn done(self: Arc<Self>) {}
        }

        let seen = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let handle = make_handle(Tokens {
            base: PortDriverBase::new(
                "sync_token",
                1,
                PortFlags::default(),
                InterfaceMask::INT32,
                InterfaceMask::NONE,
            ),
            seen: seen.clone(),
        });
        let cell = handle.new_cell(Arc::new(Read));
        assert_eq!(
            handle.queue_request(&cell, &AsynUser::new(0)).unwrap(),
            QueueOutcome::Ran
        );
        assert_eq!(*seen.lock(), [Some(cell.block_token())]);
    }

    /// C `queueRequest` runs `processUser` on its caller on a port without
    /// `ASYN_CANBLOCK` (asynManager.c:1555-1584) and queues it for the port
    /// thread on one with.
    #[test]
    fn queue_request_runs_the_cell_inline_only_on_a_port_that_cannot_block() {
        use crate::request::{CellBody, Unrun};
        use std::sync::mpsc as std_mpsc;

        struct Where(std_mpsc::SyncSender<Option<String>>);
        impl CellBody for Where {
            fn process(&self, port: &mut dyn PortCalls) {
                let _ = port.call(&mut RequestOp::Int32Read, AsynUser::new(0));
                let name = std::thread::current().name().map(str::to_owned);
                self.0.send(name).unwrap();
            }
            fn unrun(&self, why: Unrun) {
                panic!("the request did not run: {why:?}");
            }
            fn done(self: Arc<Self>) {}
        }

        let mut handle = make_handle(TestDriver::new());
        let (tx, rx) = std_mpsc::sync_channel(2);
        let cell = handle.new_cell(Arc::new(Where(tx)));
        let ran = handle.queue_request(&cell, &AsynUser::new(0)).unwrap();
        assert_eq!(ran, QueueOutcome::Ran);
        assert_eq!(
            rx.try_recv().unwrap(),
            std::thread::current().name().map(str::to_owned),
            "ran on the caller before queue_request returned"
        );
        #[cfg(feature = "epics")]
        assert!(!cell.is_outstanding());

        handle.set_can_block(true);
        let queued = handle.queue_request(&cell, &AsynUser::new(0)).unwrap();
        assert_eq!(queued, QueueOutcome::Queued);
        let on = rx.recv_timeout(Duration::from_secs(5)).unwrap();
        assert_eq!(on.as_deref(), Some("test-handle-actor"));
    }

    /// C runs a synchronous port's `processUser` on the thread that called
    /// `queueRequest` (asynManager.c:1579-1581), so a body takes a lock its
    /// caller already holds — stream's `lockCallback` re-entering the record
    /// the processing thread holds (AsynDriverInterface.cc:543-556). Run on
    /// the port's own thread, the body waited for that lock and the caller
    /// for the body.
    #[test]
    fn a_synchronous_cell_body_runs_on_its_caller_under_the_callers_locks() {
        use crate::request::{CellBody, Unrun};
        use std::sync::atomic::{AtomicBool, Ordering};

        type RecordLock = Arc<parking_lot::ReentrantMutex<()>>;
        struct TakesRecord {
            record: RecordLock,
            took: Arc<AtomicBool>,
        }
        impl CellBody for TakesRecord {
            fn process(&self, _port: &mut dyn PortCalls) {
                let held = self.record.try_lock_for(Duration::from_secs(2));
                self.took.store(held.is_some(), Ordering::SeqCst);
            }
            fn unrun(&self, why: Unrun) {
                panic!("the body did not run: {why:?}");
            }
            fn done(self: Arc<Self>) {}
        }

        let handle = make_handle(TestDriver::new());
        let record: RecordLock = Arc::new(parking_lot::ReentrantMutex::new(()));
        let took = Arc::new(AtomicBool::new(false));
        let cell = handle.new_cell(Arc::new(TakesRecord {
            record: record.clone(),
            took: took.clone(),
        }));
        let _held = record.lock();
        assert_eq!(
            handle.queue_request(&cell, &AsynUser::new(0)).unwrap(),
            QueueOutcome::Ran
        );
        assert!(
            took.load(Ordering::SeqCst),
            "the body waited for its caller"
        );
    }

    /// C's `synchronousLock` is recursive (asynManager.c:1579-1581): a body
    /// that queues another request on its own synchronous port runs it in
    /// place, between its own calls.
    #[test]
    fn a_nested_queue_request_on_a_synchronous_port_runs_in_place() {
        use crate::request::{CellBody, RequestCell, Unrun};

        struct Log {
            base: PortDriverBase,
            log: Arc<parking_lot::Mutex<Vec<usize>>>,
        }
        impl PortDriver for Log {
            fn base(&self) -> &PortDriverBase {
                &self.base
            }
            fn base_mut(&mut self) -> &mut PortDriverBase {
                &mut self.base
            }
            fn read_int32(&mut self, user: &AsynUser) -> AsynResult<i32> {
                self.log.lock().push(user.reason);
                Ok(0)
            }
        }
        struct Read(usize);
        impl CellBody for Read {
            fn process(&self, port: &mut dyn PortCalls) {
                port.call(&mut RequestOp::Int32Read, AsynUser::new(self.0))
                    .unwrap();
            }
            fn unrun(&self, why: Unrun) {
                panic!("the inner body did not run: {why:?}");
            }
            fn done(self: Arc<Self>) {}
        }
        type Inner = Arc<std::sync::OnceLock<(WeakPortHandle, Arc<RequestCell>)>>;
        struct Outer {
            inner: Inner,
            nested: Arc<parking_lot::Mutex<Option<AsynResult<QueueOutcome>>>>,
        }
        impl CellBody for Outer {
            fn process(&self, port: &mut dyn PortCalls) {
                port.call(&mut RequestOp::Int32Read, AsynUser::new(1))
                    .unwrap();
                let (handle, cell) = self.inner.get().unwrap();
                let handle = handle.upgrade().unwrap();
                *self.nested.lock() = Some(handle.queue_request(cell, &AsynUser::new(0)));
                port.call(&mut RequestOp::Int32Read, AsynUser::new(3))
                    .unwrap();
            }
            fn unrun(&self, why: Unrun) {
                panic!("the outer body did not run: {why:?}");
            }
            fn done(self: Arc<Self>) {}
        }

        let log = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let handle = make_handle(Log {
            base: PortDriverBase::new(
                "sync_nested",
                1,
                PortFlags::default(),
                InterfaceMask::INT32,
                InterfaceMask::NONE,
            ),
            log: log.clone(),
        });
        let inner: Inner = Arc::default();
        let nested = Arc::new(parking_lot::Mutex::new(None));
        let outer = handle.new_cell(Arc::new(Outer {
            inner: inner.clone(),
            nested: nested.clone(),
        }));
        let _ = inner.set((handle.downgrade(), handle.new_cell(Arc::new(Read(2)))));
        assert_eq!(
            handle.queue_request(&outer, &AsynUser::new(0)).unwrap(),
            QueueOutcome::Ran
        );
        assert_eq!(nested.lock().take().unwrap().unwrap(), QueueOutcome::Ran);
        assert_eq!(*log.lock(), [1, 2, 3]);
    }

    /// The requests C runs on their caller on a blocking port: `lockPort`
    /// (asynManager.c:1778-1808), a SyncIO call's `queueLockPort`, whose port
    /// thread waits in the callback while the caller calls the driver
    /// (:1858-1914), and a driver's `lock()` (asynPortDriver.cpp:3858). A
    /// queued read is the port thread's.
    #[test]
    fn a_blocking_ports_caller_runs_lock_port_queue_lock_port_and_lock() {
        type Seen = Arc<parking_lot::Mutex<Vec<Option<String>>>>;
        struct Where {
            base: PortDriverBase,
            seen: Seen,
        }
        impl PortDriver for Where {
            fn base(&self) -> &PortDriverBase {
                &self.base
            }
            fn base_mut(&mut self) -> &mut PortDriverBase {
                &mut self.base
            }
            fn read_int32(&mut self, _user: &AsynUser) -> AsynResult<i32> {
                let name = std::thread::current().name().map(str::to_owned);
                self.seen.lock().push(name);
                Ok(0)
            }
        }
        let here = || std::thread::current().name().map(str::to_owned);
        let actor = Some("test-handle-actor".to_owned());

        let seen: Seen = Arc::default();
        let mut base = PortDriverBase::new(
            "block_lend",
            1,
            PortFlags {
                can_block: true,
                ..PortFlags::default()
            },
            InterfaceMask::INT32,
            InterfaceMask::NONE,
        );
        base.create_param("VAL", ParamType::Int32).unwrap();
        let mut handle = make_handle(Where {
            base,
            seen: seen.clone(),
        });
        handle.set_can_block(true);

        handle
            .lock_port_blocking(AsynUser::default(), |calls| {
                calls
                    .call(&mut RequestOp::Int32Read, AsynUser::new(0))
                    .unwrap();
            })
            .unwrap();
        let user = AsynUser::new(0).locking_port(&handle);
        handle.submit_blocking(RequestOp::Int32Read, user).unwrap();
        let on = handle
            .with_driver_blocking(|_: &mut Where| std::thread::current().name().map(str::to_owned))
            .unwrap();
        assert_eq!(on, here());
        let mut hold = handle.hold_driver_blocking::<Where>().unwrap();
        let on = hold
            .run(|_| std::thread::current().name().map(str::to_owned))
            .unwrap();
        assert_eq!(on, here());
        drop(hold);
        handle.read_int32_blocking(0, 0).unwrap();
        assert_eq!(*seen.lock(), [here(), here(), actor]);
    }

    /// C runs a synchronous port's `processUser` under `synchronousLock`
    /// (asynManager.c:1579-1581): a request made while the body is between
    /// its calls runs after the body, and a refusal of the synchronous
    /// branch is `queue_request`'s answer, with the body never run.
    #[test]
    fn a_synchronous_cell_body_holds_the_port_and_a_refusal_is_returned() {
        use crate::request::{CellBody, Unrun};
        use std::sync::mpsc as std_mpsc;

        struct Log {
            base: PortDriverBase,
            log: Arc<parking_lot::Mutex<Vec<usize>>>,
        }
        impl PortDriver for Log {
            fn base(&self) -> &PortDriverBase {
                &self.base
            }
            fn base_mut(&mut self) -> &mut PortDriverBase {
                &mut self.base
            }
            fn read_int32(&mut self, user: &AsynUser) -> AsynResult<i32> {
                self.log.lock().push(user.reason);
                Ok(0)
            }
        }
        struct TwoCalls(std_mpsc::SyncSender<()>);
        impl CellBody for TwoCalls {
            fn process(&self, port: &mut dyn PortCalls) {
                port.call(&mut RequestOp::Int32Read, AsynUser::new(1))
                    .unwrap();
                self.0.send(()).unwrap();
                std::thread::sleep(Duration::from_millis(100));
                port.call(&mut RequestOp::Int32Read, AsynUser::new(2))
                    .unwrap();
            }
            fn unrun(&self, why: Unrun) {
                panic!("a synchronous port runs or refuses, never unruns: {why:?}");
            }
            fn done(self: Arc<Self>) {}
        }

        let log = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let mut base = PortDriverBase::new(
            "sync_hold",
            2,
            PortFlags {
                multi_device: true,
                ..PortFlags::default()
            },
            InterfaceMask::INT32,
            InterfaceMask::NONE,
        );
        base.set_addr_enabled(1, false).unwrap();
        let handle = make_handle(Log {
            base,
            log: log.clone(),
        });
        let (tx, between) = std_mpsc::sync_channel(1);
        let cell = handle.new_cell(Arc::new(TwoCalls(tx)));

        let other = handle.clone();
        let jam = std::thread::spawn(move || {
            between.recv().unwrap();
            other
                .submit_blocking(RequestOp::Int32Read, AsynUser::new(3))
                .unwrap();
        });
        assert_eq!(
            handle.queue_request(&cell, &AsynUser::new(0)).unwrap(),
            QueueOutcome::Ran
        );
        jam.join().unwrap();
        assert_eq!(*log.lock(), [1, 2, 3]);

        let e = handle
            .queue_request(&cell, &AsynUser::new(0).with_addr(1))
            .unwrap_err();
        assert_eq!(e.status(), AsynStatus::Disabled);
        assert_eq!(e.message(), "port sync_hold  or device 1 not enabled");
        assert_eq!(log.lock().len(), 3, "the refused body never ran");
    }

    /// asynManager.c:886: a request on a disconnected device goes to its
    /// `timeoutUser` only when it has one; without one, `processUser` runs.
    #[test]
    fn a_disconnected_device_runs_a_cell_without_a_timeout_user() {
        use crate::request::{CellBody, Unrun};
        use std::sync::mpsc as std_mpsc;

        struct Body {
            tx: std_mpsc::SyncSender<&'static str>,
            timeout_user: bool,
        }
        impl CellBody for Body {
            fn process(&self, _: &mut dyn PortCalls) {
                self.tx.send("process").unwrap();
            }
            fn unrun(&self, _: Unrun) {
                self.tx.send("unrun").unwrap();
            }
            fn done(self: Arc<Self>) {}
            fn timeout_user(&self) -> bool {
                self.timeout_user
            }
        }

        for (timeout_user, ran) in [(false, "process"), (true, "unrun")] {
            let mut base = PortDriverBase::new(
                "dev_down",
                2,
                PortFlags {
                    multi_device: true,
                    can_block: true,
                    ..PortFlags::default()
                },
                InterfaceMask::NONE,
                InterfaceMask::NONE,
            );
            base.set_auto_connect_addr(1, false);
            base.set_addr_connected(1, false);
            let mut handle = make_handle(TestDriver { base });
            handle.set_can_block(true);
            let (tx, rx) = std_mpsc::sync_channel(1);
            let cell = handle.new_cell(Arc::new(Body { tx, timeout_user }));
            handle
                .queue_request(&cell, &AsynUser::new(0).with_addr(1))
                .unwrap();
            assert_eq!(rx.recv_timeout(Duration::from_secs(5)).unwrap(), ran);
        }
    }

    /// C `queueRequest`'s synchronous branch (asynManager.c:1570-1577) refuses
    /// a down device, after its auto-connect, only below Connect priority and
    /// only without `ASYN_REASON_QUEUE_EVEN_IF_NOT_CONNECTED`.
    #[test]
    fn a_synchronous_port_refuses_a_down_device_only_below_connect_priority() {
        let port = || {
            let mut base = PortDriverBase::new(
                "sync_dev",
                2,
                PortFlags {
                    multi_device: true,
                    ..PortFlags::default()
                },
                InterfaceMask::NONE,
                InterfaceMask::NONE,
            );
            base.create_param("VAL", ParamType::Int32).unwrap();
            base.set_auto_connect_addr(1, false);
            base.set_addr_connected(1, false);
            make_handle(TestDriver { base })
        };
        let device = |reason| AsynUser::new(reason).with_addr(1);

        let handle = port();
        let e = handle
            .submit_blocking(RequestOp::Int32Read, device(0))
            .unwrap_err();
        assert_eq!(e.status(), AsynStatus::Disconnected);
        assert_eq!(e.message(), "port sync_dev or device 1 not connected");

        handle
            .submit_blocking(RequestOp::ConnectAddr, device(0))
            .expect("a Connect-priority request runs on a down device");
        handle
            .submit_blocking(RequestOp::NoIo, device(0))
            .expect("the device it connected passes the gate");

        let handle = port();
        handle
            .submit_blocking(
                RequestOp::NoIo,
                device(crate::user::ASYN_REASON_QUEUE_EVEN_IF_NOT_CONNECTED),
            )
            .expect("the reason waives the device refusal below Connect priority");
    }

    /// `Duration::MAX` is a wait that never expires, not an `Instant` overflow.
    #[test]
    fn wait_blocking_takes_duration_max() {
        let (handle, _reads) = slow_port(Duration::ZERO);
        let read = handle
            .try_submit(RequestOp::Int32Read, AsynUser::new(0))
            .unwrap();
        assert_eq!(read.wait_blocking(Duration::MAX).unwrap().int_val, Some(7));
    }

    /// A synchronous port has no queue to park a request on: one whose port
    /// went down behind the request ahead of it is refused, not left waiting
    /// with its caller blocked.
    #[test]
    fn a_synchronous_port_refuses_rather_than_parks() {
        let (handle, reads) = slow_port(Duration::from_millis(200));
        let jam = jam(&handle, &reads);
        let _disable = handle
            .try_submit(RequestOp::SetEnable { yes: false }, AsynUser::default())
            .unwrap();
        let read = handle
            .try_submit(RequestOp::Int32Read, AsynUser::new(0))
            .unwrap();
        let e = read.wait_blocking(Duration::from_secs(5)).unwrap_err();
        assert_eq!(e.status(), AsynStatus::Disabled, "{e}");
        jam.join().unwrap();
    }

    #[test]
    fn a_weak_handle_fails_to_upgrade_after_the_last_handle_drops() {
        let handle = make_handle(TestDriver::new());
        let weak = handle.downgrade();
        let again = weak.upgrade().expect("a live handle upgrades");
        drop(handle);
        assert!(weak.upgrade().is_some(), "one handle is still alive");
        drop(again);
        assert!(weak.upgrade().is_none());
    }

    /// C `connectDevice` runs on the caller's thread under `asynManagerLock`
    /// (asynManager.c:1324-1356): it binds on a port whose actor is not running,
    /// and the device it created is the one the actor reports.
    #[test]
    fn connect_device_binds_without_the_actor() {
        use std::sync::mpsc as std_mpsc;

        let mut driver = TestDriver::new();
        driver.base.flags.multi_device = true;
        let (tx, rx) = mpsc::unbounded_channel();
        let actor = PortActor::new(Box::new(driver), rx);
        let handle = PortHandle::new(
            tx,
            "cd_noactor".into(),
            Arc::new(InterruptManager::new()),
            actor.link(),
            Arc::new(TraceManager::new()),
        );
        let (done_tx, done) = std_mpsc::channel();
        std::thread::spawn(move || {
            let dp = handle.connect_device(3);
            done_tx.send((handle, dp.enabled())).unwrap();
        });
        let (handle, enabled) = done
            .recv_timeout(Duration::from_secs(5))
            .expect("connectDevice waited on the actor");
        assert!(enabled, "a new device is seeded from the port's dpCommon");

        std::thread::spawn(actor.registered());
        let devices = handle
            .with_driver_blocking(|d: &mut TestDriver| {
                d.base
                    .devices()
                    .into_iter()
                    .map(|(addr, _)| addr)
                    .collect::<Vec<_>>()
            })
            .unwrap();
        assert_eq!(devices, vec![3]);
    }

    /// C `connectDevice` creates the device's dpCommon with `tracePvtInit`'s
    /// ERROR mask (asynManager.c:456); a port-scoped `setTraceMask` reaches
    /// only the devices that already exist (:2806-2813).
    #[test]
    fn a_device_bound_after_a_port_trace_mask_starts_at_error() {
        let trace = Arc::new(TraceManager::new());
        trace.register_port("handle_test", true);
        let mut driver = TestDriver::new();
        driver.base.flags.multi_device = true;
        driver.base.trace = trace.clone();
        let (tx, rx) = mpsc::unbounded_channel();
        let actor = PortActor::new(Box::new(driver), rx);
        let handle = PortHandle::new(
            tx,
            "handle_test".into(),
            Arc::new(InterruptManager::new()),
            actor.link(),
            trace.clone(),
        );
        handle.connect_device(1);
        trace.set_trace_mask(
            Some("handle_test"),
            crate::trace::TraceMask::ERROR | crate::trace::TraceMask::FLOW,
        );
        handle.connect_device(2);
        let flow =
            |addr| trace.is_enabled_device("handle_test", addr, crate::trace::TraceMask::FLOW);
        assert!(flow(1), "an existing device takes the port's mask");
        assert!(!flow(2), "a new device starts at ASYN_TRACE_ERROR");
        assert!(trace.is_enabled_device("handle_test", 2, crate::trace::TraceMask::ERROR));
    }

    /// A device the actor's ConnectUser binds starts at `tracePvtInit`'s
    /// ERROR mask too.
    #[test]
    fn a_device_connect_user_binds_starts_at_error() {
        use crate::trace::TraceMask;
        let trace = Arc::new(TraceManager::new());
        trace.register_port("handle_test", true);
        let mut driver = TestDriver::new();
        driver.base.flags.multi_device = true;
        driver.base.trace = trace.clone();
        let handle = make_handle(driver);
        trace.set_trace_mask(Some("handle_test"), TraceMask::ERROR | TraceMask::FLOW);
        handle
            .submit_blocking(RequestOp::ConnectUser, AsynUser::new(0).with_addr(2))
            .unwrap();
        assert!(!trace.is_enabled_device("handle_test", 2, TraceMask::FLOW));
        assert!(trace.is_enabled_device("handle_test", 2, TraceMask::ERROR));
    }

    /// C `enable` and `autoConnectAsyn` store on the caller's thread
    /// (asynManager.c:2224-2250, :2312-2329) and asynRecord calls them under the
    /// record's lock: both land on a port whose actor is not running, on the
    /// device's dpCommon, and each announces before it returns.
    #[test]
    fn enable_and_auto_connect_store_without_the_actor() {
        use crate::exception::{AsynException, ExceptionManager};
        use std::sync::atomic::{AtomicUsize, Ordering};
        use std::sync::mpsc as std_mpsc;

        let mut driver = TestDriver::new();
        driver.base.flags.multi_device = true;
        let exc_mgr = Arc::new(ExceptionManager::new());
        driver.base.bind_exception_sink(exc_mgr.clone());
        let hits = Arc::new(AtomicUsize::new(0));
        let hits2 = hits.clone();
        exc_mgr.add_callback(move |event| {
            if event.addr == 2
                && matches!(
                    event.exception,
                    AsynException::Enable | AsynException::AutoConnect
                )
            {
                hits2.fetch_add(1, Ordering::Relaxed);
            }
        });
        let (tx, rx) = mpsc::unbounded_channel();
        let actor = PortActor::new(Box::new(driver), rx);
        let handle = PortHandle::new(
            tx,
            "enbl_noactor".into(),
            Arc::new(InterruptManager::new()),
            actor.link(),
            Arc::new(TraceManager::new()),
        );
        let (done_tx, done) = std_mpsc::channel();
        std::thread::spawn(move || {
            handle.set_enable(2, false).unwrap();
            handle.set_auto_connect(2, false).unwrap();
            done_tx.send(handle).unwrap();
        });
        let handle = done
            .recv_timeout(Duration::from_secs(5))
            .expect("enable/autoConnect waited on the actor");
        let dp = handle.connect_device(2);
        assert!(!dp.enabled() && !dp.auto_connect());
        assert!(
            handle.connect_device(-1).enabled(),
            "the port's own is untouched"
        );
        assert_eq!(hits.load(Ordering::Relaxed), 2, "announced by the caller");
        drop(actor);
    }

    /// C `queueRequest` appends to an unbounded list (asynManager.c:1610-1617):
    /// however many requests arrive while the port thread is inside the driver,
    /// none is refused, and each runs once it comes out.
    #[test]
    fn a_port_busy_in_its_driver_refuses_no_request() {
        use std::sync::mpsc as std_mpsc;

        struct Busy {
            base: PortDriverBase,
            entered: std_mpsc::SyncSender<()>,
            release: std::sync::Mutex<std_mpsc::Receiver<()>>,
        }
        impl PortDriver for Busy {
            fn base(&self) -> &PortDriverBase {
                &self.base
            }
            fn base_mut(&mut self) -> &mut PortDriverBase {
                &mut self.base
            }
            fn read_int32(&mut self, user: &AsynUser) -> AsynResult<i32> {
                if user.reason == 1 {
                    self.entered.send(()).unwrap();
                    self.release.lock().unwrap().recv().unwrap();
                }
                Ok(7)
            }
        }

        let (entered_tx, entered) = std_mpsc::sync_channel(1);
        let (release, release_rx) = std_mpsc::channel();
        let (runtime, _jh) = crate::runtime::create_port_runtime_unclaimed(
            Busy {
                base: PortDriverBase::new(
                    "busy",
                    1,
                    PortFlags {
                        can_block: true,
                        ..PortFlags::default()
                    },
                    InterfaceMask::INT32,
                    InterfaceMask::NONE,
                ),
                entered: entered_tx,
                release: std::sync::Mutex::new(release_rx),
            },
            crate::runtime::RuntimeConfig::default(),
        )
        .unwrap();
        let handle = runtime.port_handle();
        let jam = handle
            .try_submit(RequestOp::Int32Read, AsynUser::new(1))
            .unwrap();
        entered.recv().unwrap();
        let queued: Vec<_> = (0..1500)
            .map(|i| {
                handle
                    .try_submit(RequestOp::Int32Read, AsynUser::new(0))
                    .unwrap_or_else(|e| panic!("request {i} refused: {e}"))
            })
            .collect();
        release.send(()).unwrap();
        jam.wait_blocking(Duration::from_secs(5)).unwrap();
        for done in queued {
            assert_eq!(
                done.wait_blocking(Duration::from_secs(5)).unwrap().int_val,
                Some(7)
            );
        }
    }

    /// A waiter's request queued just before its port went down stays queued,
    /// as C `portThread` leaves it (asynManager.c:808-810, :858-863): it times
    /// out on its own queue timer, or runs once the port is back. Only one
    /// submitted while the port is down is refused, by `queueRequest`
    /// (:1549-1552).
    #[test]
    fn a_request_queued_before_its_port_went_down_stays_queued() {
        use std::sync::atomic::{AtomicBool, Ordering};
        use std::sync::mpsc as std_mpsc;

        struct Drops {
            base: PortDriverBase,
            entered: std_mpsc::SyncSender<()>,
            release: std::sync::Mutex<std_mpsc::Receiver<()>>,
            line_up: Arc<AtomicBool>,
        }
        impl PortDriver for Drops {
            fn base(&self) -> &PortDriverBase {
                &self.base
            }
            fn base_mut(&mut self) -> &mut PortDriverBase {
                &mut self.base
            }
            fn read_int32(&mut self, user: &AsynUser) -> AsynResult<i32> {
                if user.reason == 1 {
                    self.entered.send(()).unwrap();
                    self.release.lock().unwrap().recv().unwrap();
                    // The line drops while the port thread is in the driver.
                    self.base.set_connected(false);
                }
                Ok(7)
            }
            fn connect(&mut self, _user: &AsynUser) -> AsynResult<()> {
                if !self.line_up.load(Ordering::SeqCst) {
                    return Err(AsynError::Status {
                        status: AsynStatus::Error,
                        message: "line down".into(),
                    });
                }
                self.base.set_connected(true);
                Ok(())
            }
        }

        let (entered_tx, entered) = std_mpsc::sync_channel(1);
        let (release, release_rx) = std_mpsc::channel();
        let line_up = Arc::new(AtomicBool::new(false));
        // `portThread`'s parking: a CANBLOCK port.
        let mut base = PortDriverBase::new(
            "park_waiter",
            1,
            PortFlags {
                can_block: true,
                ..PortFlags::default()
            },
            InterfaceMask::INT32,
            InterfaceMask::NONE,
        );
        // The port comes back on its own retry timer (asynManager.c:3283-3314).
        base.seconds_between_port_connect = Duration::from_millis(20);
        // The handle queues into `queued`; the test hands each request on to
        // the actor, so it knows when one is queued.
        let (tx, mut queued) = mpsc::unbounded_channel();
        let (relay, rx) = mpsc::unbounded_channel();
        let mut hand_on = || relay.send(queued.blocking_recv().unwrap()).unwrap();
        let mut actor = PortActor::new(
            Box::new(Drops {
                base,
                entered: entered_tx,
                release: std::sync::Mutex::new(release_rx),
                line_up: line_up.clone(),
            }),
            rx,
        );
        // The line is up at registration and stays down once it drops.
        line_up.store(true, Ordering::SeqCst);
        actor.register();
        line_up.store(false, Ordering::SeqCst);
        let link = actor.link();
        // The production loop: the test loop runs no connect-retry timer.
        let (_shutdown, shutdown_rx) = epics_libcom_rs::runtime::sync::mpsc::channel(1);
        std::thread::spawn(move || actor.run_with_shutdown(shutdown_rx));
        let mut handle = PortHandle::new(
            tx,
            "park_waiter".into(),
            Arc::new(InterruptManager::new()),
            link,
            Arc::new(TraceManager::new()),
        );
        handle.set_can_block(true);

        let submit = |user: AsynUser| {
            let handle = handle.clone();
            std::thread::spawn(move || handle.submit_blocking(RequestOp::Int32Read, user))
        };
        let jam = submit(AsynUser::new(1));
        hand_on();
        entered.recv().unwrap();
        let timed = submit(AsynUser::new(0).with_queue_timeout(Duration::from_millis(100)));
        let waits = submit(AsynUser::new(0));
        // Both are queued — the actor, inside the driver, has not taken them —
        // before the line drops.
        hand_on();
        hand_on();
        release.send(()).unwrap();
        jam.join().unwrap().unwrap();

        let err = timed.join().unwrap().unwrap_err();
        assert!(
            matches!(err, AsynError::QueueTimeout { .. }),
            "queued until its timer, not refused: {err:?}"
        );
        assert!(!waits.is_finished(), "still queued");

        let down = AsynUser::new(0).with_queue_timeout(Duration::from_secs(1));
        let err = handle
            .submit_blocking(RequestOp::Int32Read, down)
            .unwrap_err();
        assert!(err.is_queue_refused(), "queueRequest refuses: {err:?}");
        assert_eq!(err.status(), AsynStatus::Disconnected);

        line_up.store(true, Ordering::SeqCst);
        let r = waits.join().unwrap().expect("runs once the port is back");
        assert_eq!(r.int_val, Some(7));
    }

    /// C `updateTimeStamp` from a task: the source runs on the actor, its
    /// answer is the port's stamp, and the next read carries it.
    #[test]
    fn update_time_stamp_refreshes_the_port_stamp() {
        let fixed = SystemTime::UNIX_EPOCH + Duration::from_secs(4_242_424);
        let mut drv = TestDriver::new();
        drv.base.register_timestamp_source(move || fixed);
        drv.base.set_int32_param(0, 0, 1).unwrap();
        let handle = make_handle(drv);

        let stamp = epics_libcom_rs::runtime::task::block_on_sync(handle.update_time_stamp())
            .unwrap()
            .unwrap();
        assert_eq!(stamp, fixed);
        let read = handle
            .submit_blocking(RequestOp::Int32Read, AsynUser::new(0))
            .unwrap();
        assert_eq!(read.timestamp, Some(fixed));
    }

    /// A task's array post goes out typed, alone and unstored, as C
    /// `doCallbacksArray` (asynPortDriver.cpp:1829-1866).
    #[test]
    fn do_callbacks_array_posts_the_array_alone() {
        let mut drv = TestDriver::new();
        let wave = drv
            .base
            .create_param("WAVE", ParamType::Float64Array)
            .unwrap();
        drv.base
            .own_interrupts(epics_libcom_rs::runtime::interrupt_accept::InterruptGate::opened());
        drv.base.set_int32_param(0, 0, 3).unwrap();
        let mut rx = drv.base.interrupts.subscribe_async(16, 64);
        let handle = make_handle(drv);

        handle
            .do_callbacks_array_blocking(wave, 0, ParamValue::Float64Array(vec![1.5].into()))
            .unwrap();
        let v = rx.try_recv().unwrap();
        assert_eq!(
            (v.reason, v.iface),
            (wave, Some(InterfaceType::Float64Array))
        );
        assert!(rx.try_recv().is_err(), "VAL went out with the array");
        let stored = handle
            .with_driver_blocking(move |d: &mut TestDriver| {
                d.base.params.get_float64_array(wave, 0)
            })
            .unwrap()
            .unwrap();
        assert!(stored.is_empty(), "the array was stored");
        assert!(
            handle
                .do_callbacks_array_blocking(0, 0, ParamValue::Int32(1))
                .is_err()
        );
    }

    /// `with_driver` hands the closure the driver's concrete type, runs it on
    /// the actor (a param set there is visible to the next queued read), and
    /// returns the closure's value.
    #[test]
    fn with_driver_runs_the_closure_on_the_concrete_driver() {
        let handle = make_handle(TestDriver::new());
        let name = handle
            .with_driver_blocking(|d: &mut TestDriver| {
                d.base.set_int32_param(0, 0, 41).unwrap();
                d.base.port_name.clone()
            })
            .unwrap();
        assert_eq!(&*name, "handle_test");
        assert_eq!(handle.read_int32_blocking(0, 0).unwrap(), 41);
    }

    /// Boundary: the port's driver is some other type — an error naming the
    /// type, and the closure never runs.
    #[test]
    fn with_driver_refuses_a_driver_of_another_type() {
        struct Other(PortDriverBase);
        impl PortDriver for Other {
            fn base(&self) -> &PortDriverBase {
                &self.0
            }
            fn base_mut(&mut self) -> &mut PortDriverBase {
                &mut self.0
            }
        }
        let handle = make_handle(TestDriver::new());
        let err = handle
            .with_driver_blocking(|_: &mut Other| unreachable!())
            .unwrap_err();
        assert!(err.to_string().contains("Other"), "{err}");
    }

    /// A client write issued between two steps of a held span lands after
    /// the release, as one queued behind a C driver thread's `lock()` does.
    #[test]
    fn a_write_issued_during_a_held_span_lands_after_it() {
        let handle = make_handle(TestDriver::new());
        let mut hold = handle.hold_driver_blocking::<TestDriver>().unwrap();
        hold.run(|d| d.base.set_int32_param(0, 0, 5).unwrap())
            .unwrap();
        let writer = {
            let handle = handle.clone();
            std::thread::spawn(move || handle.write_int32_blocking(0, 0, 7))
        };
        std::thread::sleep(Duration::from_millis(100));
        let seen = hold.run(|d| d.base.get_int32_param(0, 0).unwrap()).unwrap();
        assert_eq!(seen, 5, "the write reached the driver inside the span");
        assert!(!writer.is_finished());
        drop(hold);
        writer.join().unwrap().unwrap();
        assert_eq!(handle.read_int32_blocking(0, 0).unwrap(), 7);
    }

    /// Boundary: a hold nested in one this thread has counts as C's
    /// recursive `lock()` does: releasing or unlocking the outer one while the
    /// inner lives keeps the port, and the last release gives it back.
    #[test]
    fn a_nested_hold_keeps_the_port_until_the_last_release() {
        let handle = make_handle(TestDriver::new());
        let write = |value| {
            let handle = handle.clone();
            std::thread::spawn(move || handle.write_int32_blocking(0, 0, value))
        };
        let mut outer = handle.hold_driver_blocking::<TestDriver>().unwrap();
        outer
            .run(|d| d.base.set_int32_param(0, 0, 5).unwrap())
            .unwrap();
        let mut inner = handle.hold_driver_blocking::<TestDriver>().unwrap();
        drop(outer);
        let writer = write(7);
        std::thread::sleep(Duration::from_millis(100));
        assert!(
            !writer.is_finished(),
            "the outer release gave the port back"
        );
        let seen = inner
            .run(|d| d.base.get_int32_param(0, 0).unwrap())
            .unwrap();
        assert_eq!(seen, 5);
        drop(inner);
        writer.join().unwrap().unwrap();

        let mut outer = handle.hold_driver_blocking::<TestDriver>().unwrap();
        let inner = handle.hold_driver_blocking::<TestDriver>().unwrap();
        let writer = write(9);
        let landed = outer.unlocked(|| {
            std::thread::sleep(Duration::from_millis(100));
            writer.is_finished()
        });
        assert!(!landed, "the outer unlock gave the port back");
        drop(inner);
        drop(outer);
        writer.join().unwrap().unwrap();
        assert_eq!(handle.read_int32_blocking(0, 0).unwrap(), 9);
    }

    /// `unlocked` is C's `unlock()` … `lock()`: a write queued in the window
    /// lands before the span resumes.
    #[test]
    fn a_write_lands_while_the_hold_is_unlocked() {
        let handle = make_handle(TestDriver::new());
        let mut hold = handle.hold_driver_blocking::<TestDriver>().unwrap();
        let writer = {
            let handle = handle.clone();
            std::thread::spawn(move || handle.write_int32_blocking(0, 0, 7))
        };
        hold.unlocked(|| writer.join().unwrap().unwrap());
        let seen = hold.run(|d| d.base.get_int32_param(0, 0).unwrap()).unwrap();
        assert_eq!(seen, 7);
    }

    /// A request queued while a blocking port is held runs before any lend
    /// sent after the hold gives the port back: C's port thread has dequeued
    /// it and waits at the lock (asynManager.c:894-910), so specsAnalyser's
    /// unlock, callParamCallbacks, lock (specsAnalyser.cpp:617-619) lets it in.
    #[test]
    fn a_request_queued_under_a_hold_runs_before_a_lend_sent_after_the_release() {
        let mut driver = TestDriver::new();
        driver.base.flags.can_block = true;
        let mut handle = make_handle(driver);
        handle.set_can_block(true);
        for round in 0..20 {
            let mut hold = handle.hold_driver_blocking::<TestDriver>().unwrap();
            hold.run(|d| d.base.set_int32_param(0, 0, 1).unwrap())
                .unwrap();
            let write = handle
                .try_submit(RequestOp::Int32Write { value: 0 }, AsynUser::new(0))
                .unwrap();
            hold.unlocked(|| handle.call_param_callbacks_blocking(0).unwrap());
            let seen = hold.run(|d| d.base.get_int32_param(0, 0).unwrap()).unwrap();
            drop(hold);
            write.wait_blocking(Duration::from_secs(5)).unwrap();
            assert_eq!(seen, 0, "round {round}: the write did not get in");
        }
    }

    /// The request the port takes at the release is the first one C's scan
    /// would run: a disabled device's request queued ahead of it stays queued
    /// (asynManager.c:877), and the request behind it still gets in.
    #[test]
    fn a_disabled_devices_request_does_not_take_the_release_from_one_behind_it() {
        let mut base = PortDriverBase::new(
            "release_scan",
            2,
            PortFlags {
                multi_device: true,
                can_block: true,
                ..PortFlags::default()
            },
            InterfaceMask::INT32,
            InterfaceMask::NONE,
        );
        base.create_param("VAL", ParamType::Int32).unwrap();
        base.params.set_int32(0, 1, 7).unwrap();
        let mut handle = make_handle(TestDriver { base });
        handle.set_can_block(true);
        handle.set_capabilities(true, 2, crate::port::port_get_address);
        let dev = |addr| AsynUser::new(0).with_addr(addr);
        // A device connect is the port thread's, never the release's.
        handle
            .submit_blocking(RequestOp::ConnectAddr, dev(0))
            .unwrap();
        handle
            .submit_blocking(RequestOp::SetEnable { yes: false }, dev(1))
            .unwrap();
        let mut skipped = Vec::new();
        for round in 0..20 {
            let mut hold = handle.hold_driver_blocking::<TestDriver>().unwrap();
            hold.run(|d| d.base.set_int32_param(0, 0, 1).unwrap())
                .unwrap();
            skipped.push(handle.try_submit(RequestOp::Int32Read, dev(1)).unwrap());
            let write = handle
                .try_submit(RequestOp::Int32Write { value: 0 }, dev(0))
                .unwrap();
            hold.unlocked(|| ());
            let seen = hold.run(|d| d.base.get_int32_param(0, 0).unwrap()).unwrap();
            drop(hold);
            write.wait_blocking(fact_budget::FACT_BUDGET).unwrap();
            assert_eq!(seen, 0, "round {round}: the write did not get in");
        }
        handle
            .submit_blocking(RequestOp::SetEnable { yes: true }, dev(1))
            .unwrap();
        for read in skipped {
            let r = read.wait_blocking(fact_budget::FACT_BUDGET).unwrap();
            assert_eq!(r.int_val, Some(7), "the skipped read stayed queued");
        }
    }

    /// The re-take waits for the one request the port takes at the release, as
    /// C's holder waits only for the callback its port thread already dequeued
    /// (asynManager.c:894-910) — not for an older Low request that a stream of
    /// High ones keeps behind them.
    #[test]
    fn a_re_take_under_a_high_stream_does_not_wait_for_an_older_low_request() {
        use crate::port::QueuePriority;
        use std::sync::atomic::{AtomicBool, Ordering};
        use std::sync::mpsc as std_mpsc;
        let (handle, _) = blocking_slow_port(Duration::from_millis(1));
        let mut hold = handle.hold_driver_blocking::<SlowDriver>().unwrap();
        let low = AsynUser::new(0).with_priority(QueuePriority::Low);
        let older = handle.try_submit(RequestOp::Int32Read, low).unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let stream: Vec<_> = (0..4)
            .map(|_| {
                let (handle, stop) = (handle.clone(), stop.clone());
                std::thread::spawn(move || {
                    while !stop.load(Ordering::SeqCst) {
                        let high = AsynUser::new(0).with_priority(QueuePriority::High);
                        let _ = handle.submit_blocking(RequestOp::Int32Read, high);
                    }
                })
            })
            .collect();
        // The stream ends at the latest with the budget, and with it any wait
        // on the Low request.
        let (done, ended) = std_mpsc::channel::<()>();
        let bound = {
            let stop = stop.clone();
            std::thread::spawn(move || {
                let _ = ended.recv_timeout(fact_budget::FACT_BUDGET);
                stop.store(true, Ordering::SeqCst);
            })
        };
        std::thread::sleep(Duration::from_millis(50));
        hold.unlocked(|| ());
        let stream_ended = stop.load(Ordering::SeqCst);
        drop(hold);
        drop(done);
        bound.join().unwrap();
        for t in stream {
            t.join().unwrap();
        }
        older.wait_blocking(fact_budget::FACT_BUDGET).unwrap();
        assert!(!stream_ended, "the re-take waited for the stream's end");
    }

    /// A driver that panics in a lent step unwinds its caller, and the step
    /// puts the actor back as it unwinds, so the port serves the next request.
    #[test]
    fn a_driver_panic_in_a_lent_step_leaves_the_port_serving() {
        use std::sync::atomic::{AtomicBool, Ordering};
        struct Panics {
            base: PortDriverBase,
            armed: Arc<AtomicBool>,
        }
        impl PortDriver for Panics {
            fn base(&self) -> &PortDriverBase {
                &self.base
            }
            fn base_mut(&mut self) -> &mut PortDriverBase {
                &mut self.base
            }
            fn read_int32(&mut self, _user: &AsynUser) -> AsynResult<i32> {
                assert!(!self.armed.load(Ordering::SeqCst), "the driver panics");
                Ok(5)
            }
        }
        let armed = Arc::new(AtomicBool::new(true));
        let handle = make_handle(Panics {
            base: TestDriver::new().base,
            armed: armed.clone(),
        });
        let caught = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            handle.read_int32_blocking(0, 0)
        }));
        assert!(caught.is_err(), "the panic reaches the caller");
        armed.store(false, Ordering::SeqCst);
        assert_eq!(handle.read_int32_blocking(0, 0).unwrap(), 5);
        let queued = handle
            .try_submit(RequestOp::Int32Read, AsynUser::new(0))
            .unwrap()
            .wait_blocking(Duration::from_secs(5))
            .unwrap();
        assert_eq!(queued.int_val, Some(5));
    }

    /// A driver the actor runs on its own thread, an async request on a
    /// synchronous port, that calls back into its port is refused rather
    /// than left waiting for itself.
    #[test]
    fn a_driver_on_the_actor_thread_calling_its_own_port_is_refused() {
        type Inner = Arc<parking_lot::Mutex<Option<AsynResult<()>>>>;
        struct Reenter {
            base: PortDriverBase,
            me: Arc<std::sync::OnceLock<WeakPortHandle>>,
            inner: Inner,
        }
        impl PortDriver for Reenter {
            fn base(&self) -> &PortDriverBase {
                &self.base
            }
            fn base_mut(&mut self) -> &mut PortDriverBase {
                &mut self.base
            }
            fn read_int32(&mut self, _user: &AsynUser) -> AsynResult<i32> {
                let me = self.me.get().unwrap().upgrade().unwrap();
                *self.inner.lock() = Some(me.write_int32_blocking(0, 0, 1));
                Ok(1)
            }
        }
        let me = Arc::new(std::sync::OnceLock::new());
        let inner: Inner = Arc::default();
        let handle = make_handle(Reenter {
            base: TestDriver::new().base,
            me: me.clone(),
            inner: inner.clone(),
        });
        let _ = me.set(handle.downgrade());
        let outer = handle
            .try_submit(RequestOp::Int32Read, AsynUser::new(0))
            .unwrap()
            .wait_blocking(Duration::from_secs(5));
        assert!(outer.is_ok(), "the outer request never answered: {outer:?}");
        let err = inner.lock().take().unwrap().unwrap_err();
        assert!(err.to_string().contains("own actor thread"), "{err}");
    }

    /// Boundary: the holder's own request on a synchronous port runs in
    /// place, as C's recursive `lock()` lets its `readInt32` through; on a
    /// blocking port it would wait for the port thread its own hold stops —
    /// refused, not deadlocked — and after the release it runs.
    #[test]
    fn a_holders_own_blocking_request_runs_in_place_only_on_a_synchronous_port() {
        let handle = make_handle(TestDriver::new());
        let mut hold = handle.hold_driver_blocking::<TestDriver>().unwrap();
        handle.write_int32_blocking(0, 0, 3).unwrap();
        assert_eq!(handle.read_int32_blocking(0, 0).unwrap(), 3);
        let seen = hold.run(|d| d.base.get_int32_param(0, 0).unwrap()).unwrap();
        assert_eq!(seen, 3);
        drop(hold);

        let mut driver = TestDriver::new();
        driver.base.flags.can_block = true;
        let mut handle = make_handle(driver);
        handle.set_can_block(true);
        let hold = handle.hold_driver_blocking::<TestDriver>().unwrap();
        let err = handle.read_int32_blocking(0, 0).unwrap_err();
        assert!(err.to_string().contains("holding its driver"), "{err}");
        drop(hold);
        handle.write_int32_blocking(0, 0, 3).unwrap();
    }

    /// Boundary: a holder's in-place request on a synchronous port still meets
    /// C queueRequest's device checks (asynManager.c:1563-1567), as the same
    /// request from a free thread does.
    #[test]
    fn a_holders_in_place_request_meets_the_device_gate() {
        let mut base = PortDriverBase::new(
            "inplace_gate",
            2,
            PortFlags {
                multi_device: true,
                ..PortFlags::default()
            },
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        );
        base.create_param("VAL", ParamType::Int32).unwrap();
        let handle = make_handle(TestDriver { base });
        let dev1 = || AsynUser::new(0).with_addr(1);
        handle
            .submit_blocking(RequestOp::SetEnable { yes: false }, dev1())
            .unwrap();
        let write = || handle.submit_blocking(RequestOp::Int32Write { value: 1 }, dev1());
        assert_eq!(
            write().unwrap_err().status(),
            AsynStatus::Disabled,
            "control: from a free thread"
        );
        let hold = handle.hold_driver_blocking::<TestDriver>().unwrap();
        assert_eq!(write().unwrap_err().status(), AsynStatus::Disabled);
        drop(hold);
    }

    /// `get_input_eos` answers each device its own published terminator: the
    /// multi-device addresses from the start, an address beyond them once a
    /// set there republished, and any other address the port's, as C
    /// `findInterface` falls back to the port (asynManager.c:1494-1502).
    #[test]
    fn get_input_eos_answers_each_published_device_and_the_port_otherwise() {
        struct PerAddr(PortDriverBase);
        impl PortDriver for PerAddr {
            fn base(&self) -> &PortDriverBase {
                &self.0
            }
            fn base_mut(&mut self) -> &mut PortDriverBase {
                &mut self.0
            }
            fn set_input_eos(&mut self, _user: &AsynUser, _eos: &[u8]) -> AsynResult<()> {
                Ok(())
            }
            fn get_input_eos(&self, user: &AsynUser) -> AsynResult<Vec<u8>> {
                Ok(vec![(i32::from(b'b') + user.addr) as u8])
            }
        }
        let mut handle = make_handle(PerAddr(PortDriverBase::new(
            "eos_per_addr",
            2,
            PortFlags {
                multi_device: true,
                ..PortFlags::default()
            },
            InterfaceMask::OCTET,
            InterfaceMask::NONE,
        )));
        handle.set_capabilities(true, 2, crate::port::port_get_address);
        let at = |addr| handle.get_input_eos(&AsynUser::new(0).with_addr(addr));
        assert_eq!(at(1).unwrap(), b"c", "a device below max_addr");
        assert_eq!(
            at(5).unwrap(),
            b"a",
            "an unpublished address gets the port's"
        );
        handle
            .set_input_eos_blocking(AsynUser::new(0).with_addr(7), b"\n")
            .unwrap();
        assert_eq!(
            at(7).unwrap(),
            b"i",
            "republished by the set at its address"
        );
    }

    /// Boundary: a hold of another driver type errors and leaves the port
    /// free.
    #[test]
    fn a_hold_of_another_driver_type_is_refused() {
        struct Other(PortDriverBase);
        impl PortDriver for Other {
            fn base(&self) -> &PortDriverBase {
                &self.0
            }
            fn base_mut(&mut self) -> &mut PortDriverBase {
                &mut self.0
            }
        }
        let handle = make_handle(TestDriver::new());
        let err = handle.hold_driver_blocking::<Other>().err().unwrap();
        assert!(err.to_string().contains("Other"), "{err}");
        handle.write_int32_blocking(0, 0, 3).unwrap();
    }

    /// A two-device port whose requests queue for its thread, and that
    /// thread's hold until the sender drops.
    fn queueing_handle() -> PortHandle {
        let mut driver = TestDriver::new();
        driver.base = PortDriverBase::new(
            "handle_test",
            2,
            PortFlags {
                multi_device: true,
                can_block: true,
                ..PortFlags::default()
            },
            InterfaceMask::INT32,
            InterfaceMask::NONE,
        );
        driver.base.create_param("VAL", ParamType::Int32).unwrap();
        let mut handle = make_handle(driver);
        handle.set_can_block(true);
        handle
    }

    fn write_or_refuse(handle: &PortHandle, addr: i32) -> AsynResult<()> {
        let write = RequestOp::Int32Write { value: 1 };
        handle.submit_blocking_or_refuse(0, addr, write).map(|_| ())
    }

    /// The device's own address and the port's (-1) stop it; another
    /// device's, or an address the port never saw, does not.
    #[test]
    fn a_write_to_a_disabled_device_is_refused_at_once() {
        for (disabled, addr, message) in [
            (1, 1, Some("port handle_test  or device 1 not enabled")),
            (-1, 1, Some("port handle_test disabled")),
            (0, 1, None),
        ] {
            let handle = queueing_handle();
            handle.set_enable(disabled, false).unwrap();
            for result in [handle.check_enabled(addr), write_or_refuse(&handle, addr)] {
                let refused =
                    result.map_err(|e| (e.is_queue_refused(), e.message_display().to_string()));
                match message {
                    Some(message) => assert_eq!(refused, Err((true, message.to_owned()))),
                    None => assert_eq!(refused, Ok(())),
                }
            }
            handle.set_enable(disabled, true).unwrap();
            handle.check_enabled(addr).unwrap();
            write_or_refuse(&handle, addr).unwrap();
        }
    }

    /// Disabled between the caller's question and the port thread's turn; the
    /// request behind it keeps its place, as C's does.
    #[test]
    fn a_queued_write_is_refused_when_its_device_is_disabled_first() {
        for disabled in [1, -1] {
            let handle = queueing_handle();
            let (free, held) = std::sync::mpsc::channel::<()>();
            let (entered, in_call) = std::sync::mpsc::channel();
            let hold = DriverCall::new(move |_| {
                entered.send(()).unwrap();
                let _ = held.recv();
            });
            handle
                .submit_unanswered(RequestOp::WithDriver(hold), AsynUser::default())
                .unwrap();
            in_call.recv().unwrap();
            let mut context = Context::from_waker(Waker::noop());
            let mut queue = |value, message: NewMessage| {
                let write = RequestOp::Int32Write { value };
                let user = AsynUser::new(0).with_addr(1);
                let mut written = Box::pin(handle.submit_message(
                    caller_scope(),
                    write,
                    user,
                    CancelToken::new(),
                    message,
                ));
                assert!(written.as_mut().poll(&mut context).is_pending());
                written
            };
            let refused = queue(1, ActorMessage::never_parked);
            let mut parked = queue(5, ActorMessage::new);
            handle.set_enable(disabled, false).unwrap();
            drop(free);
            let error = block_on_prebounded_reply(refused).unwrap_err();
            assert!(error.is_queue_refused(), "{disabled}: {error}");
            assert!(parked.as_mut().poll(&mut context).is_pending());
            handle.set_enable(disabled, true).unwrap();
            block_on_prebounded_reply(parked).unwrap();
        }
    }

    /// Boundary: a call with no closure — the second clone of a request — is
    /// refused rather than reported done.
    #[test]
    fn a_spent_driver_call_is_refused() {
        let handle = make_handle(TestDriver::new());
        let op = RequestOp::WithDriver(DriverCall::new(|_| {}));
        handle
            .submit_blocking(op.clone(), AsynUser::default())
            .unwrap();
        assert!(handle.submit_blocking(op, AsynUser::default()).is_err());
    }

    /// C `lockPort` boundaries: a down link answers a locked read with the
    /// driver's own error and no connect attempt, a live one serves several
    /// calls in one hold, and a shut-down port refuses (asynManager.c:1778-1808).
    #[test]
    fn lock_port_reads_past_the_connect_gate() {
        use std::sync::atomic::{AtomicUsize, Ordering};

        struct Line {
            base: PortDriverBase,
            connects: Arc<AtomicUsize>,
        }
        impl PortDriver for Line {
            fn base(&self) -> &PortDriverBase {
                &self.base
            }
            fn base_mut(&mut self) -> &mut PortDriverBase {
                &mut self.base
            }
            fn connect(&mut self, _user: &AsynUser) -> AsynResult<()> {
                self.connects.fetch_add(1, Ordering::SeqCst);
                Err(AsynError::Status {
                    status: AsynStatus::Error,
                    message: "line down".into(),
                })
            }
            fn io_read_octet(
                &mut self,
                _user: &AsynUser,
                buf: &mut [u8],
            ) -> crate::interpose::OctetReadResult {
                if !self.base.is_connected() {
                    return crate::interpose::OctetReadResult::failed(AsynError::Status {
                        status: AsynStatus::Error,
                        message: "disconnected:".into(),
                    });
                }
                buf[0] = b'x';
                crate::interpose::OctetReadResult::ok(1, crate::interpose::EomReason::empty())
            }
        }

        let read = |calls: &mut dyn PortCalls| {
            calls
                .octet_read(
                    crate::request::OctetReadOp::Read { buf_size: 4 },
                    AsynUser::new(0),
                )
                .into_parts()
        };
        let connects = Arc::new(AtomicUsize::new(0));
        let flags = PortFlags {
            destructible: true,
            ..PortFlags::default()
        };
        let base = PortDriverBase::new(
            "lock_port",
            1,
            flags,
            InterfaceMask::OCTET,
            InterfaceMask::NONE,
        );
        let dir = tempfile::tempdir().expect("fixture root");
        let trace_path = dir.path().join("lock_port_trace.txt");
        base.trace
            .set_trace_mask(Some("lock_port"), crate::trace::TraceMask::FLOW);
        base.trace.set_trace_file(
            Some("lock_port"),
            crate::trace::TraceFile::File(Arc::new(std::sync::Mutex::new(
                std::fs::File::create(&trace_path).unwrap(),
            ))),
        );
        let handle = make_handle(Line {
            base,
            connects: connects.clone(),
        });
        // Registration's attempt (asynManager.c:2134); a synchronous port has
        // no port thread to make a second.
        let registered = connects.load(Ordering::SeqCst);
        assert_eq!(registered, 1);

        // Down: the driver's error, not the gate's asynDisconnected.
        match handle
            .lock_port_blocking(AsynUser::default(), read)
            .unwrap()
            .1
        {
            Err(AsynError::Status { status, message }) => {
                assert_eq!(status, AsynStatus::Error);
                assert_eq!(message, "disconnected:");
            }
            other => panic!("expected the driver's error, got {other:?}"),
        }
        assert_eq!(
            connects.load(Ordering::SeqCst),
            registered,
            "lockPort never autoconnects"
        );

        // Up: two reads in one hold.
        handle
            .with_driver_blocking(|d: &mut Line| d.base.set_connected(true))
            .unwrap();
        let (a, b) = handle
            .lock_port_blocking(AsynUser::default(), move |calls| (read(calls), read(calls)))
            .unwrap();
        for (data, status) in [a, b] {
            status.unwrap();
            assert_eq!(data, b"x");
        }
        // asynManager.c:1789/:1817, one pair per hold.
        let trace = std::fs::read_to_string(&trace_path).unwrap();
        assert_eq!(trace.matches("lock_port lockPort\n").count(), 2);
        assert_eq!(trace.matches("lock_port unlockPort\n").count(), 2);

        // Shut down: C's asynDisabled.
        handle
            .submit_blocking(RequestOp::ShutdownPort, AsynUser::default())
            .unwrap();
        match handle.lock_port_blocking(AsynUser::default(), |_| ()) {
            Err(AsynError::Status { status, message }) => {
                assert_eq!(status, AsynStatus::Disabled);
                assert_eq!(message, "asynManager:lockPort: port has been shut down");
            }
            other => panic!("expected the shutdown refusal, got {other:?}"),
        }
    }

    /// C traces `lockPort`/`unlockPort` with `asynPrint(pasynUser, ...)`
    /// (asynManager.c:1789, :1820): the caller's dpCommon and its addr in the
    /// prefix, and the source line under `ASYN_TRACEINFO_SOURCE`. A lock user
    /// at addr -1 on a multi-device port traces through the port, not device 0.
    #[test]
    fn lock_port_traces_as_its_caller() {
        let flags = PortFlags {
            multi_device: true,
            ..PortFlags::default()
        };
        let base = PortDriverBase::new("lpt", 2, flags, InterfaceMask::NONE, InterfaceMask::NONE);
        let trace = base.trace.clone();
        trace.register_port("lpt", true);
        let dir = tempfile::tempdir().expect("fixture root");
        let path = dir.path().join("lpt.txt");
        trace.set_trace_file(
            Some("lpt"),
            crate::trace::TraceFile::File(Arc::new(std::sync::Mutex::new(
                std::fs::File::create(&path).unwrap(),
            ))),
        );
        trace.set_trace_info_mask(
            Some("lpt"),
            crate::trace::TraceInfoMask::PORT | crate::trace::TraceInfoMask::SOURCE,
        );
        trace.set_trace_mask(Some("lpt"), crate::trace::TraceMask::FLOW);
        trace.set_device_trace_mask("lpt", 0, crate::trace::TraceMask::empty());
        let handle = make_handle(TestDriver { base });

        let lock_lines = || {
            let out = std::fs::read_to_string(&path).unwrap();
            out.lines()
                .filter(|l| l.ends_with("lpt lockPort") || l.ends_with("lpt unlockPort"))
                .map(|l| l.split_once(" [port_actor.rs:").unwrap().0.to_owned())
                .collect::<Vec<_>>()
        };
        handle
            .lock_port_blocking(AsynUser::default(), |_| ())
            .unwrap();
        assert_eq!(lock_lines(), ["[lpt,-1,0]", "[lpt,-1,0]"]);

        // A device user traces through its own device: silent on device 0,
        // which masks FLOW off, and under its addr and reason on device 1.
        handle
            .lock_port_blocking(AsynUser::new(3).with_addr(0), |_| ())
            .unwrap();
        handle
            .lock_port_blocking(AsynUser::new(3).with_addr(1), |_| ())
            .unwrap();
        assert_eq!(
            lock_lines(),
            ["[lpt,-1,0]", "[lpt,-1,0]", "[lpt,1,3]", "[lpt,1,3]"]
        );
    }

    #[test]
    fn handle_blocking_int32() {
        let handle = make_handle(TestDriver::new());
        handle.write_int32_blocking(0, 0, 42).unwrap();
        assert_eq!(handle.read_int32_blocking(0, 0).unwrap(), 42);
    }

    /// The blocking API must work from inside a **current-thread** runtime —
    /// the flavour the framework builds for the port actor itself
    /// (`PortActor::run_with_shutdown`) and for every `ad-core` driver thread
    /// (`ad_core_rs::runtime::run_thread_named`). `#[tokio::test]` is
    /// current-thread by default, so this test *is* that context.
    ///
    /// The old implementation reached for `tokio::task::block_in_place`, which
    /// panics here: "can call blocking only when running on the multi-threaded
    /// runtime".
    #[tokio::test]
    async fn handle_blocking_works_inside_current_thread_runtime() {
        let handle = make_handle(TestDriver::new());
        handle.write_int32_blocking(0, 0, 21).unwrap();
        assert_eq!(handle.read_int32_blocking(0, 0).unwrap(), 21);
        handle.call_param_callbacks_blocking(0).unwrap();
        // Enqueue-only path: previously refused outright inside any runtime.
        handle.set_params_and_notify_blocking(0, vec![]).unwrap();
    }

    /// A driver task makes many blocking requests without ever yielding to its
    /// runtime. Past tokio's per-task coop budget (128) the reply wait parked
    /// forever: the exhausted budget hands the waker to the scheduler, which
    /// never runs again because this task is parked.
    #[test]
    fn blocking_requests_outlast_the_tasks_coop_budget() {
        let (done_tx, done) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let rt = tokio::runtime::Builder::new_current_thread()
                .build()
                .unwrap();
            rt.block_on(async {
                let handle = make_handle(TestDriver::new());
                for i in 0..300 {
                    handle.write_int32_blocking(0, 0, i).unwrap();
                    let user = AsynUser::new(0).with_timeout(Duration::from_secs(1));
                    let read = handle
                        .try_submit(RequestOp::Int32Read, user)
                        .unwrap()
                        .wait_blocking(Duration::from_secs(1))
                        .unwrap();
                    assert_eq!(read.int_val, Some(i));
                }
            });
            done_tx.send(()).unwrap();
        });
        done.recv_timeout(Duration::from_secs(10))
            .expect("a blocking request past the coop budget never completed");
    }

    /// The multi-threaded path (device support under `#[epics_main]`) keeps
    /// working — `block_in_place` still yields the worker before we park it.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn handle_blocking_works_inside_multi_thread_runtime() {
        let handle = make_handle(TestDriver::new());
        handle.write_int32_blocking(0, 0, 84).unwrap();
        assert_eq!(handle.read_int32_blocking(0, 0).unwrap(), 84);
    }

    /// `try_submit` + `wait_blocking` is the same blocking wait by another
    /// route: it too used a tokio shim (`oneshot::blocking_recv`) that panics
    /// inside a runtime.
    #[tokio::test]
    async fn wait_blocking_works_inside_current_thread_runtime() {
        let handle = make_handle(TestDriver::new());
        let user = AsynUser::new(0).with_timeout(Duration::from_secs(1));
        handle
            .try_submit(RequestOp::Int32Write { value: 63 }, user)
            .unwrap()
            .wait_blocking(Duration::from_secs(1))
            .unwrap();

        let user = AsynUser::new(0).with_timeout(Duration::from_secs(1));
        let result = handle
            .try_submit(RequestOp::Int32Read, user)
            .unwrap()
            .wait_blocking(Duration::from_secs(1))
            .unwrap();
        assert_eq!(result.int_val, Some(63));
    }

    #[test]
    fn handle_blocking_float64() {
        let handle = make_handle(TestDriver::new());
        handle.write_float64_blocking(1, 0, 2.718).unwrap();
        assert!((handle.read_float64_blocking(1, 0).unwrap() - 2.718).abs() < 1e-10);
    }

    #[tokio::test]
    async fn handle_async_int32() {
        let handle = make_handle(TestDriver::new());
        handle.write_int32(0, 0, 100).await.unwrap();
        assert_eq!(handle.read_int32(0, 0).await.unwrap(), 100);
    }

    #[tokio::test]
    async fn handle_async_float64() {
        let handle = make_handle(TestDriver::new());
        handle.write_float64(1, 0, 1.23).await.unwrap();
        assert!((handle.read_float64(1, 0).await.unwrap() - 1.23).abs() < 1e-10);
    }

    /// The actor refuses an op on an interface outside the port's mask, so a
    /// caller that never asked `has_interface` still cannot reach the driver.
    #[test]
    fn an_op_outside_the_interface_mask_is_refused() {
        let handle = make_handle(TestDriver::new());
        fn refusal<T: std::fmt::Debug>(r: AsynResult<T>) -> String {
            r.unwrap_err().message().to_string()
        }
        let op = |op| handle.submit_blocking(op, AsynUser::new(0));
        assert_eq!(
            refusal(op(RequestOp::Int64Read)),
            "port does not implement interface asynInt64"
        );
        assert_eq!(
            refusal(op(RequestOp::UInt32DigitalWrite { value: 1, mask: 1 })),
            "asynUInt32Digital interface not supported"
        );
        assert_eq!(
            refusal(op(RequestOp::Float64ArrayRead {
                buf: SharedArray::default(),
                max_elements: 4,
            })),
            "interface asynFloat64Array is not supported by port"
        );
        assert_eq!(
            refusal(handle.get_option_blocking(AsynUser::new(0), "baud")),
            "port does not implement interface asynOption"
        );
        let syncio = crate::sync_io::SyncIOHandle::from_handle(
            handle.clone(),
            0,
            std::time::Duration::from_secs(1),
            InterfaceType::Common,
        )
        .unwrap();
        assert_eq!(
            refusal(syncio.read_enum(0)),
            "port does not implement interface asynEnum"
        );

        handle.write_int32_blocking(0, 0, 5).unwrap();
        assert_eq!(syncio.read_int32(0).unwrap(), 5, "an op in the mask runs");
    }

    #[tokio::test]
    async fn handle_async_octet() {
        let handle = make_handle(TestDriver::new());
        handle.write_octet(2, 0, b"test".to_vec()).await.unwrap();
        let (data, status) = handle.read_octet(2, 0, 256).await.into_parts();
        status.unwrap();
        assert_eq!(&data[..4], b"test");
    }

    #[test]
    fn handle_try_submit() {
        let handle = make_handle(TestDriver::new());
        let user = AsynUser::new(0).with_timeout(Duration::from_secs(1));
        let completion = handle
            .try_submit(RequestOp::Int32Write { value: 55 }, user)
            .unwrap();
        completion.wait_blocking(Duration::from_secs(1)).unwrap();

        let user = AsynUser::new(0).with_timeout(Duration::from_secs(1));
        let completion = handle.try_submit(RequestOp::Int32Read, user).unwrap();
        let result = completion.wait_blocking(Duration::from_secs(1)).unwrap();
        assert_eq!(result.int_val, Some(55));
    }

    #[test]
    fn handle_clone_works() {
        let handle = make_handle(TestDriver::new());
        let h2 = handle.clone();

        handle.write_int32_blocking(0, 0, 77).unwrap();
        assert_eq!(h2.read_int32_blocking(0, 0).unwrap(), 77);
    }

    #[test]
    fn handle_port_name() {
        let handle = make_handle(TestDriver::new());
        assert_eq!(handle.port_name(), "handle_test");
    }

    /// C parity: `pasynManager::isMultiDevice` reads back the
    /// port-level flag set at registration. The Rust handle must
    /// expose the same so clients can decide whether to issue
    /// addr-scoped requests or always use `addr=0`.
    #[test]
    fn handle_exposes_multi_device_and_max_addr() {
        let mut handle = make_handle(TestDriver::new());
        // Defaults — single-device, max_addr=1.
        assert!(!handle.is_multi_device());
        assert_eq!(handle.max_addr(), 1);

        handle.set_capabilities(true, 8, crate::port::port_get_address);
        assert!(handle.is_multi_device());
        assert_eq!(handle.max_addr(), 8);

        // Floor guard: a degenerate `set_capabilities(_, 0)` must
        // still report at least 1 (C asyn enforces the same in
        // `paramList` constructor).
        handle.set_capabilities(false, 0, crate::port::port_get_address);
        assert!(!handle.is_multi_device());
        assert_eq!(handle.max_addr(), 1);
    }

    /// C parity: `asynRecord` ENBL field writes call
    /// `pasynManager->enable(...)`, which in turn flips the
    /// per-port `enabled` flag and emits `asynExceptionEnable`.
    /// C `enable` and `autoConnectAsyn` raise their exception inline, one
    /// call at a time (asynManager.c:2224-2250, :2312-2329), so the callbacks
    /// see the calls' order, whatever dpCommon each was made on.
    #[test]
    fn enable_and_auto_connect_announce_in_call_order() {
        use crate::exception::{AsynException, ExceptionManager};
        let mut driver = TestDriver::new();
        driver.base.flags.multi_device = true;
        let exc_mgr = Arc::new(ExceptionManager::new());
        driver.base.bind_exception_sink(exc_mgr.clone());
        let seen = Arc::new(std::sync::Mutex::new(Vec::new()));
        let seen2 = seen.clone();
        exc_mgr.add_callback(move |event| {
            if matches!(
                event.exception,
                AsynException::Enable | AsynException::AutoConnect
            ) {
                seen2.lock().unwrap().push((event.addr, event.exception));
            }
        });
        let (tx, rx) = mpsc::unbounded_channel();
        let actor = PortActor::new(Box::new(driver), rx);
        let handle = PortHandle::new(
            tx,
            "announce_order".into(),
            Arc::new(InterruptManager::new()),
            actor.link(),
            Arc::new(TraceManager::new()),
        );
        handle.set_auto_connect(2, false).unwrap();
        handle.set_enable(2, false).unwrap();
        handle.set_enable(-1, true).unwrap();
        std::thread::spawn(actor.registered());
        handle
            .with_driver_blocking(|_: &mut TestDriver| ())
            .unwrap();
        assert_eq!(
            *seen.lock().unwrap(),
            [
                (2, AsynException::AutoConnect),
                (2, AsynException::Enable),
                (-1, AsynException::Enable)
            ]
        );
    }

    #[test]
    fn handle_set_enable_propagates_to_driver() {
        use crate::exception::{AsynException, ExceptionManager};
        use std::sync::Arc;
        use std::sync::atomic::{AtomicUsize, Ordering};

        let mut base = PortDriverBase::new(
            "enbl_prop",
            1,
            PortFlags::default(),
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        );
        base.create_param("VAL", ParamType::Int32).unwrap();
        let exc_mgr = Arc::new(ExceptionManager::new());
        base.bind_exception_sink(exc_mgr.clone());
        let hits = Arc::new(AtomicUsize::new(0));
        let hits2 = hits.clone();
        exc_mgr.add_callback(move |event| {
            if event.exception == AsynException::Enable {
                hits2.fetch_add(1, Ordering::Relaxed);
            }
        });

        struct Drv {
            base: PortDriverBase,
        }
        impl PortDriver for Drv {
            fn base(&self) -> &PortDriverBase {
                &self.base
            }
            fn base_mut(&mut self) -> &mut PortDriverBase {
                &mut self.base
            }
        }

        let handle = make_handle(Drv { base });
        // C `enable` fires on every call, before it returns.
        for yes in [false, true] {
            handle.set_enable(-1, yes).unwrap();
        }
        assert_eq!(hits.load(Ordering::Relaxed), 2);
    }

    /// R10-55. The handle is the `pasynGpib` vtable: each of C's four command
    /// methods (asynGpibDriver.h:47-51) reaches the driver through the actor,
    /// carrying the caller's `AsynUser` (C passes the caller's `pasynUser`
    /// straight through, asynGpib.c:472-496).
    #[test]
    fn gpib_commands_reach_the_driver_through_the_actor() {
        use crate::interfaces::gpib::IBDCL;
        use std::sync::Mutex as StdMutex;

        static CALLS: StdMutex<Vec<String>> = StdMutex::new(Vec::new());

        struct GpibDrv(PortDriverBase);
        impl PortDriver for GpibDrv {
            fn base(&self) -> &PortDriverBase {
                &self.0
            }
            fn base_mut(&mut self) -> &mut PortDriverBase {
                &mut self.0
            }
            fn gpib_universal_cmd(&mut self, user: &mut AsynUser, cmd: u8) -> AsynResult<()> {
                CALLS
                    .lock()
                    .unwrap()
                    .push(format!("universal {cmd:#04x} addr {}", user.addr));
                Ok(())
            }
            fn gpib_addressed_cmd(&mut self, _user: &mut AsynUser, data: &[u8]) -> AsynResult<()> {
                CALLS.lock().unwrap().push(format!("addressed {data:02x?}"));
                Ok(())
            }
            fn gpib_ifc(&mut self, _user: &mut AsynUser) -> AsynResult<()> {
                CALLS.lock().unwrap().push("ifc".into());
                Ok(())
            }
            fn gpib_ren(&mut self, _user: &mut AsynUser, enable: bool) -> AsynResult<()> {
                CALLS.lock().unwrap().push(format!("ren {enable}"));
                Ok(())
            }
        }

        // A GPIB link is multi-device; a single-device port hands -1 (getAddr).
        let handle = make_handle(GpibDrv(PortDriverBase::new(
            "gpib_vtable",
            32,
            PortFlags::default(),
            InterfaceMask::GPIB | InterfaceMask::OCTET,
            InterfaceMask::NONE,
        )));
        assert!(handle.has_interface(InterfaceType::Gpib), "findInterface");

        handle
            .gpib_universal_cmd_blocking(AsynUser::new(0).with_addr(7), IBDCL)
            .unwrap();
        handle
            .gpib_addressed_cmd_blocking(AsynUser::new(0), vec![0x5f, 0x3f, 0x27, 0x08])
            .unwrap();
        handle.gpib_ifc_blocking(AsynUser::new(0)).unwrap();
        handle.gpib_ren_blocking(AsynUser::new(0), true).unwrap();

        assert_eq!(
            CALLS.lock().unwrap().as_slice(),
            [
                "universal 0x14 addr 7",
                "addressed [5f, 3f, 27, 08]",
                "ifc",
                "ren true",
            ]
        );
    }

    /// A port that does not implement the interface refuses every GPIB command:
    /// in C there is no `asynGpib` interface to find at all, so the caller has
    /// nothing to call (asynRecord checks GPIBIV first, asynRecord.c:1647).
    #[test]
    fn a_port_without_the_gpib_interface_refuses_the_commands() {
        let handle = make_handle(TestDriver::new());
        assert!(!handle.has_interface(InterfaceType::Gpib));

        let err = handle
            .gpib_universal_cmd_blocking(AsynUser::new(0), 0x14)
            .unwrap_err();
        assert_eq!(err.message(), "interface asynGpib is not supported by port");
        assert!(handle.gpib_ifc_blocking(AsynUser::new(0)).is_err());
    }

    /// C parity: `asynRecord` AUCT writes call
    /// `pasynManager->autoConnect(...)`, which always emits
    /// `asynExceptionAutoConnect` — even on no-op (same-value)
    /// writes, before it returns.
    #[test]
    fn handle_set_auto_connect_propagates_to_driver() {
        use crate::exception::{AsynException, ExceptionManager};
        use std::sync::Arc;
        use std::sync::atomic::{AtomicUsize, Ordering};

        let mut base = PortDriverBase::new(
            "auct_prop",
            1,
            PortFlags::default(),
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        );
        base.create_param("VAL", ParamType::Int32).unwrap();
        let exc_mgr = Arc::new(ExceptionManager::new());
        base.bind_exception_sink(exc_mgr.clone());
        let hits = Arc::new(AtomicUsize::new(0));
        let hits2 = hits.clone();
        exc_mgr.add_callback(move |event| {
            if event.exception == AsynException::AutoConnect {
                hits2.fetch_add(1, Ordering::Relaxed);
            }
        });

        struct Drv {
            base: PortDriverBase,
        }
        impl PortDriver for Drv {
            fn base(&self) -> &PortDriverBase {
                &self.base
            }
            fn base_mut(&mut self) -> &mut PortDriverBase {
                &mut self.base
            }
        }

        let handle = make_handle(Drv { base });
        // Both true→true and true→false fire (C unconditional).
        for yes in [true, false, false] {
            handle.set_auto_connect(-1, yes).unwrap();
        }
        assert_eq!(hits.load(Ordering::Relaxed), 3);
    }

    // ===== R10-49: the queue-wait deadline (C queueRequest's `timeout` arg) =====

    /// A port whose reads hold it for `delay`, or until [`Reads::release`],
    /// and are counted, so "the request ran" is observable.
    struct SlowDriver {
        base: PortDriverBase,
        delay: Duration,
        reads: Arc<Reads>,
    }

    impl PortDriver for SlowDriver {
        fn base(&self) -> &PortDriverBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut PortDriverBase {
            &mut self.base
        }
        fn read_int32(&mut self, _user: &AsynUser) -> AsynResult<i32> {
            self.reads.hold(self.delay);
            Ok(7)
        }
    }

    /// The [`SlowDriver`] reads: how many reached the driver, how many
    /// returned, and whether the test has let them go.
    #[derive(Default)]
    struct Reads {
        counts: Mutex<ReadCounts>,
        changed: std::sync::Condvar,
    }

    #[derive(Default)]
    struct ReadCounts {
        entered: usize,
        done: usize,
        released: bool,
    }

    impl Reads {
        fn hold(&self, delay: Duration) {
            let mut counts = self.counts.lock().unwrap();
            counts.entered += 1;
            self.changed.notify_all();
            let (mut counts, _) = self
                .changed
                .wait_timeout_while(counts, delay, |c| !c.released)
                .unwrap();
            counts.done += 1;
        }

        fn entered(&self) -> usize {
            self.counts.lock().unwrap().entered
        }

        /// The reads that returned: the requests that ran.
        fn done(&self) -> usize {
            self.counts.lock().unwrap().done
        }

        /// Every read, held or still to come, returns at once.
        fn release(&self) {
            self.counts.lock().unwrap().released = true;
            self.changed.notify_all();
        }

        fn wait_entered(&self) {
            let counts = self.counts.lock().unwrap();
            let (counts, _) = self
                .changed
                .wait_timeout_while(counts, fact_budget::FACT_BUDGET, |c| c.entered == 0)
                .unwrap();
            assert!(counts.entered > 0, "the jam never reached the driver");
        }
    }

    /// Jam the port with a read that carries no queue deadline (C's
    /// `queueRequest(..., 0.0)` — device support), returning once the driver
    /// is running it: whatever the test queues next waits behind it.
    fn jam(handle: &PortHandle, reads: &Reads) -> std::thread::JoinHandle<RequestResult> {
        let jammer = handle.clone();
        let jam = std::thread::spawn(move || {
            jammer
                .submit_blocking(RequestOp::Int32Read, AsynUser::new(0))
                .unwrap()
        });
        reads.wait_entered();
        jam
    }

    fn slow_port(delay: Duration) -> (PortHandle, Arc<Reads>) {
        let reads = Arc::<Reads>::default();
        let handle = make_handle(SlowDriver {
            base: PortDriverBase::new(
                "handle_test",
                1,
                PortFlags::default(),
                InterfaceMask::INT32,
                InterfaceMask::NONE,
            ),
            delay,
            reads: reads.clone(),
        });
        (handle, reads)
    }

    /// [`slow_port`] with `ASYN_CANBLOCK`, where a SyncIO call queues.
    fn blocking_slow_port(delay: Duration) -> (PortHandle, Arc<Reads>) {
        let reads = Arc::<Reads>::default();
        let flags = PortFlags {
            can_block: true,
            ..PortFlags::default()
        };
        let mut handle = make_handle(SlowDriver {
            base: PortDriverBase::new(
                "handle_test",
                1,
                flags,
                InterfaceMask::INT32,
                InterfaceMask::NONE,
            ),
            delay,
            reads: reads.clone(),
        });
        handle.set_can_block(true);
        (handle, reads)
    }

    /// A SyncIO call on a CANBLOCK port is C `queueLockPort`'s queued half
    /// (asynManager.c:1858-1912), which answers its caller in its own words:
    /// the `queueRequest` refusal behind its prefix, the queue deadline as
    /// `asynTimeout`, and a disabled port with the bare refusal it makes itself
    /// before queueing.
    #[test]
    fn a_syncio_call_that_never_ran_reports_as_queue_lock_port() {
        let sync = |handle: &PortHandle| {
            crate::sync_io::SyncIOHandle::from_handle(
                handle.clone(),
                0,
                Duration::from_millis(10),
                InterfaceType::Int32,
            )
            .unwrap()
            .read_int32(0)
            .expect_err("the call never ran")
        };

        // Not connected, no autoconnect: queueRequest refuses.
        let flags = PortFlags {
            can_block: true,
            ..PortFlags::default()
        };
        let mut base =
            PortDriverBase::new("qlp", 1, flags, InterfaceMask::INT32, InterfaceMask::NONE);
        base.init_connected(false);
        base.init_auto_connect(false);
        let mut handle = make_handle(SlowDriver {
            base,
            delay: Duration::ZERO,
            reads: Arc::default(),
        });
        handle.set_can_block(true);
        let err = sync(&handle);
        assert_eq!(err.status(), AsynStatus::Disconnected);
        assert_eq!(
            err.message(),
            "asynManager::queueLockPort queueRequest failed: port qlp not connected"
        );
        assert!(err.never_ran());
        // A plain queueRequest keeps the bare text.
        let plain = handle
            .submit_blocking(RequestOp::Int32Read, AsynUser::new(0))
            .expect_err("refused");
        assert_eq!(plain.message(), "port qlp not connected");

        // Disabled: queueLockPort's own refusal, unprefixed.
        handle
            .submit_blocking(RequestOp::SetEnable { yes: false }, AsynUser::default())
            .unwrap();
        let err = sync(&handle);
        assert_eq!(err.status(), AsynStatus::Disabled);
        assert_eq!(err.message(), "port qlp disabled");

        // The queue deadline: asynTimeout, never ran.
        let (handle, reads) = blocking_slow_port(fact_budget::FACT_BUDGET);
        handle.set_queue_lock_port_timeout(Duration::from_millis(10));
        let jam = jam(&handle, &reads);
        let err = sync(&handle);
        assert_eq!(err.status(), AsynStatus::Timeout);
        assert_eq!(
            err.message(),
            "asynManager::queueLockPort queueRequest timed out"
        );
        assert!(err.is_queue_timeout());
        reads.release();
        jam.join().unwrap();
        assert_eq!(reads.done(), 1);
    }

    /// C `queueLockPort` on a synchronous port refuses only a disabled port
    /// (asynManager.c:1851-1856) and then takes `synchronousLock`: a SyncIO
    /// call on a port that is down still reaches the driver.
    #[test]
    fn a_syncio_call_on_a_synchronous_port_skips_the_connect_gate() {
        let mut base = PortDriverBase::new(
            "qlp",
            1,
            PortFlags::default(),
            InterfaceMask::INT32,
            InterfaceMask::NONE,
        );
        base.init_connected(false);
        base.init_auto_connect(false);
        let reads = Arc::<Reads>::default();
        let handle = make_handle(SlowDriver {
            base,
            delay: Duration::ZERO,
            reads: reads.clone(),
        });
        let syncio = crate::sync_io::SyncIOHandle::from_handle(
            handle.clone(),
            0,
            Duration::from_millis(10),
            InterfaceType::Int32,
        )
        .unwrap();
        assert_eq!(syncio.read_int32(0).unwrap(), 7);
        assert_eq!(reads.done(), 1);

        handle
            .submit_blocking(RequestOp::SetEnable { yes: false }, AsynUser::default())
            .unwrap();
        let err = syncio.read_int32(0).expect_err("disabled");
        assert_eq!(err.status(), AsynStatus::Disabled);
        assert_eq!(err.message(), "port qlp disabled");
        assert_eq!(reads.done(), 1);
    }

    /// On a synchronous port C `queueLockPort` only takes `synchronousLock`
    /// (asynManager.c:1913-1916): no queue deadline, so a SyncIO call behind
    /// a long request waits it out instead of timing out.
    #[test]
    fn a_syncio_call_on_a_synchronous_port_has_no_queue_deadline() {
        let (handle, reads) = slow_port(Duration::from_millis(300));
        handle.set_queue_lock_port_timeout(Duration::from_millis(10));
        let syncio = crate::sync_io::SyncIOHandle::from_handle(
            handle.clone(),
            0,
            Duration::from_millis(10),
            InterfaceType::Int32,
        )
        .unwrap();
        assert_eq!(syncio.user(0).queue_timeout(), None);
        let jam = jam(&handle, &reads);
        assert_eq!(syncio.read_int32(0).unwrap(), 7);
        jam.join().unwrap();
    }

    /// R10-49. C `queueRequest(pasynUser, priority, timeout)` arms a timer
    /// (asynManager.c:1619-1625) whose callback unlinks a still-queued request
    /// (:649-703) and runs the caller's `timeoutUser` **instead of** its
    /// `processUser`. The port had no queue-wait deadline at all: a request
    /// behind a slow one waited as long as it took, whatever `queueRequest` was
    /// given.
    #[test]
    fn a_request_that_waited_past_its_queue_deadline_never_runs() {
        let (handle, reads) = slow_port(fact_budget::FACT_BUDGET);
        let jam = jam(&handle, &reads);

        // Queued behind it, with a deadline it cannot possibly meet.
        let err = handle
            .submit_blocking(
                RequestOp::Int32Read,
                AsynUser::new(0).with_queue_timeout(Duration::from_millis(10)),
            )
            .expect_err("the queue wait outlived the deadline");
        assert!(err.is_queue_timeout(), "got {err:?}");
        // *When* it learns is the point, and it is the same answer on both
        // backends and on a thread with no runtime at all: the seam's
        // `timeout` arms a timer this thread can reach. Without it the actor's
        // dequeue re-check reported the timeout once the jam cleared.
        assert_eq!(
            reads.done(),
            0,
            "the caller wakes at its own deadline, not when the jam clears"
        );

        reads.release();
        jam.join().unwrap();
        assert_eq!(
            reads.done(),
            1,
            "C removes the request from the queue — the driver never sees it"
        );
    }

    /// Negative control: the same jam, the same wait, no deadline asked for.
    /// C arms no timer at all for `queueRequest(..., 0.0)`, so the request waits
    /// its turn and runs.
    #[test]
    fn a_request_with_no_queue_deadline_waits_its_turn_and_runs() {
        let (handle, reads) = slow_port(Duration::from_millis(300));
        let jam = jam(&handle, &reads);

        let res = handle
            .submit_blocking(RequestOp::Int32Read, AsynUser::new(0))
            .expect("no deadline: the request waits and runs");
        assert_eq!(res.int_val, Some(7));

        jam.join().unwrap();
        assert_eq!(reads.done(), 2);
    }

    /// R10-49. The deadline bounds the *queue wait*, never the transfer: C's
    /// timer callback returns immediately when `!puserPvt->isQueued`
    /// (asynManager.c:657-663), and the port thread cancels the timer as it
    /// dequeues (:908). A request whose driver call outlives the deadline
    /// therefore completes normally — the previous behaviour this guards against
    /// is an I/O timeout masquerading as a queue timeout.
    #[test]
    fn a_running_request_is_never_aborted_by_its_queue_deadline() {
        let deadline = Duration::from_millis(500);
        let (handle, reads) = slow_port(deadline + Duration::from_millis(200));

        // One the port thread got no CPU for in time is asked again.
        let res = loop {
            let res = handle.submit_blocking(
                RequestOp::Int32Read,
                AsynUser::new(0).with_queue_timeout(deadline),
            );
            if reads.entered() > 0 {
                break res;
            }
            assert!(res.is_err_and(|e| e.is_queue_timeout()));
        };
        let res = res.expect("dequeued: the deadline no longer applies");
        assert_eq!(res.int_val, Some(7));
        assert_eq!(reads.done(), 1);
    }

    /// A SyncIO read queued behind a read that holds the port for `hold`, or
    /// until this one returns, on a port whose SyncIO floor is `port_floor`:
    /// its result, with a queue deadline of `at`.
    fn syncio_behind_a_jam(
        port_floor: Duration,
        user_timeout: Duration,
        hold: Duration,
        at: Option<Duration>,
    ) -> AsynResult<i32> {
        let (handle, reads) = blocking_slow_port(hold);
        handle.set_queue_lock_port_timeout(port_floor);
        let jam = jam(&handle, &reads);
        let syncio = crate::sync_io::SyncIOHandle::from_handle(
            handle,
            0,
            user_timeout,
            InterfaceType::Int32,
        )
        .unwrap();
        assert_eq!(syncio.user(0).queue_timeout(), at);
        let started = Instant::now();
        let read = syncio.read_int32(0);
        let waited = started.elapsed();
        let jammed = reads.done() == 0;
        reads.release();
        jam.join().unwrap();
        if let Some(at) = at {
            assert!(waited >= at, "waited {waited:?}, deadline {at:?}");
            assert!(jammed, "told when the port came free");
        }
        read
    }

    fn assert_queue_timeout(read: AsynResult<i32>) {
        assert!(
            read.as_ref().is_err_and(|e| e.is_queue_timeout()),
            "got {read:?}"
        );
    }

    /// C `queueLockPort` queues with `max(queueLockPortTimeout, timeout)`
    /// (asynManager.c:1894-1896) and `queueRequest` arms a timer only for a
    /// positive one (:1619-1626). With both at zero there is no deadline: the
    /// call waits its turn instead of failing the moment it queues.
    #[test]
    fn a_zero_floor_and_zero_timeout_syncio_call_waits_without_a_deadline() {
        let hold = Duration::from_millis(400);
        let read = syncio_behind_a_jam(Duration::ZERO, Duration::ZERO, hold, None);
        assert_eq!(read.unwrap(), 7);
    }

    #[test]
    fn a_zero_floor_syncio_call_times_out_at_its_own_timeout() {
        let read = syncio_behind_a_jam(
            Duration::ZERO,
            Duration::from_secs(1),
            fact_budget::FACT_BUDGET,
            Some(Duration::from_secs(1)),
        );
        assert_queue_timeout(read);
    }

    #[test]
    fn a_zero_timeout_syncio_call_times_out_at_the_port_floor() {
        let read = syncio_behind_a_jam(
            Duration::from_secs(2),
            Duration::ZERO,
            fact_budget::FACT_BUDGET,
            Some(Duration::from_secs(2)),
        );
        assert_queue_timeout(read);
    }

    #[test]
    fn a_syncio_timeout_above_the_port_floor_sets_the_deadline() {
        let read = syncio_behind_a_jam(
            Duration::from_secs(2),
            Duration::from_secs(5),
            fact_budget::FACT_BUDGET,
            Some(Duration::from_secs(5)),
        );
        assert_queue_timeout(read);
    }

    /// R10-49, the async waiter. C's `queueTimeoutCallback` fires on its own
    /// timer queue, so the caller learns of the timeout **at the deadline** — not
    /// when the port next comes free. That is what lets
    /// `queueTimeoutCallbackProcess` complete a record stuck at `pact = TRUE` 10 s
    /// after queueing (asynRecord.c:919-927), whatever the port is doing.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn the_async_waiter_reports_the_queue_timeout_at_the_deadline() {
        let (handle, reads) = slow_port(fact_budget::FACT_BUDGET);
        let jam = jam(&handle, &reads);

        let err = handle
            .submit_async(
                RequestOp::Int32Read,
                AsynUser::new(0).with_queue_timeout(Duration::from_millis(30)),
            )
            .await
            .expect_err("the queue wait outlived the deadline");
        assert!(err.is_queue_timeout(), "got {err:?}");
        assert_eq!(
            reads.done(),
            0,
            "the waiter woke at its own deadline, not when the port came free"
        );

        reads.release();
        jam.join().unwrap();
        assert_eq!(
            reads.done(),
            1,
            "and the timed-out request is still never executed"
        );
    }

    /// The same claim, asked of whichever backend this build compiled rather
    /// than of tokio. The test above pins itself to a tokio runtime, so it
    /// could not see that `await_reply` armed its deadline only when tokio was
    /// the timer: on `exec_backend` — where no tokio runtime exists anywhere in
    /// the process — every caller's deadline was dropped and the timeout was
    /// reported at 550 ms of a 30 ms deadline, when the port came free.
    #[epics_macros_rs::epics_test]
    async fn the_deadline_is_armed_from_the_backend_s_own_timer() {
        let (handle, reads) = slow_port(fact_budget::FACT_BUDGET);
        let jam = jam(&handle, &reads);

        let err = handle
            .submit_async(
                RequestOp::Int32Read,
                AsynUser::new(0).with_queue_timeout(Duration::from_millis(30)),
            )
            .await
            .expect_err("the queue wait outlived the deadline");
        assert!(err.is_queue_timeout(), "got {err:?}");
        assert_eq!(
            reads.done(),
            0,
            "the waiter woke at its own deadline, not when the port came free"
        );

        reads.release();
        jam.join().unwrap();
        assert_eq!(reads.done(), 1);
    }

    /// Every parameter type the store supports must survive the actor path.
    ///
    /// `ParamSetValue` used to enumerate its own subset (Int32/Float64/Octet/
    /// Int32Array/Float64Array/UInt32Digital), so a driver's background thread
    /// pushing an `Int64`, `Int8Array`, `Int16Array`, `Int64Array`,
    /// `Float32Array` or `Enum` — all of which `ParamList` stores and records
    /// bind — had no variant to carry it, and the update was simply lost. The
    /// carrier now holds a `ParamValue`, so the store's type set *is* the
    /// request's type set.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn actor_path_carries_every_settable_param_type() {
        use crate::param::{EnumEntry, ParamValue};
        use crate::request::ParamSetValue;

        struct TypedDriver {
            base: PortDriverBase,
        }
        impl PortDriver for TypedDriver {
            fn base(&self) -> &PortDriverBase {
                &self.base
            }
            fn base_mut(&mut self) -> &mut PortDriverBase {
                &mut self.base
            }
            // Serve the array reasons from the parameter cache, as a real driver
            // does — this is what a bound waveform record reads.
            fn read_int8_array(&mut self, user: &AsynUser, buf: &mut [i8]) -> AsynResult<usize> {
                let a = self.base.params.get_int8_array(user.reason, user.addr)?;
                let n = a.len().min(buf.len());
                buf[..n].copy_from_slice(&a[..n]);
                Ok(n)
            }
            fn read_int16_array(&mut self, user: &AsynUser, buf: &mut [i16]) -> AsynResult<usize> {
                let a = self.base.params.get_int16_array(user.reason, user.addr)?;
                let n = a.len().min(buf.len());
                buf[..n].copy_from_slice(&a[..n]);
                Ok(n)
            }
            fn read_int64_array(&mut self, user: &AsynUser, buf: &mut [i64]) -> AsynResult<usize> {
                let a = self.base.params.get_int64_array(user.reason, user.addr)?;
                let n = a.len().min(buf.len());
                buf[..n].copy_from_slice(&a[..n]);
                Ok(n)
            }
            fn read_float32_array(
                &mut self,
                user: &AsynUser,
                buf: &mut [f32],
            ) -> AsynResult<usize> {
                let a = self.base.params.get_float32_array(user.reason, user.addr)?;
                let n = a.len().min(buf.len());
                buf[..n].copy_from_slice(&a[..n]);
                Ok(n)
            }
            fn read_enum(&mut self, user: &AsynUser) -> AsynResult<(usize, Arc<[EnumEntry]>)> {
                self.base.params.get_enum(user.reason, user.addr)
            }
        }
        let mut base = PortDriverBase::new(
            "handle_test",
            1,
            PortFlags::default(),
            InterfaceMask::INT8_ARRAY
                | InterfaceMask::INT16_ARRAY
                | InterfaceMask::FLOAT32_ARRAY
                | InterfaceMask::ENUM
                | InterfaceMask::INT64
                | InterfaceMask::INT64_ARRAY,
            InterfaceMask::NONE,
        );
        // reason 0..=5, in the order pushed below.
        base.create_param("I64", ParamType::Int64).unwrap();
        base.create_param("I8A", ParamType::Int8Array).unwrap();
        base.create_param("I16A", ParamType::Int16Array).unwrap();
        base.create_param("I64A", ParamType::Int64Array).unwrap();
        base.create_param("F32A", ParamType::Float32Array).unwrap();
        base.create_param("ENUM", ParamType::Enum).unwrap();
        let handle = make_handle(TypedDriver { base });

        handle
            .set_params_and_notify(
                0,
                vec![
                    ParamSetValue::new(0, 0, ParamValue::Int64(-9_000_000_000)),
                    ParamSetValue::new(1, 0, ParamValue::Int8Array(vec![-1i8, 2].into())),
                    ParamSetValue::new(2, 0, ParamValue::Int16Array(vec![7i16, -8].into())),
                    ParamSetValue::new(3, 0, ParamValue::Int64Array(vec![1i64 << 40].into())),
                    ParamSetValue::new(4, 0, ParamValue::Float32Array(vec![1.5f32].into())),
                    ParamSetValue::new(
                        5,
                        0,
                        ParamValue::Enum {
                            index: 1,
                            choices: vec![
                                EnumEntry {
                                    string: "Off".into(),
                                    value: 0,
                                    severity: 0,
                                },
                                EnumEntry {
                                    string: "On".into(),
                                    value: 1,
                                    severity: 0,
                                },
                            ]
                            .into(),
                        },
                    ),
                ],
            )
            .await
            .unwrap();

        // Int64 lands in the store (read back through the actor, FIFO-ordered
        // behind the update).
        assert_eq!(
            handle.read_int64(0, 0).await.unwrap(),
            -9_000_000_000,
            "an Int64 pushed through the actor path must reach the store"
        );
        // Enum lands too.
        assert_eq!(handle.read_enum(5, 0).await.unwrap(), 1);

        // The four array types land in the store — read each back through the
        // actor, exactly as a bound waveform record would.
        let rd = |op, reason| {
            let h = handle.clone();
            async move {
                h.submit_async(op, AsynUser::new(reason).with_addr(0))
                    .await
                    .unwrap()
            }
        };
        assert_eq!(
            rd(
                RequestOp::Int8ArrayRead {
                    buf: Default::default(),
                    max_elements: 8
                },
                1
            )
            .await
            .int8_array
            .unwrap(),
            vec![-1i8, 2]
        );
        assert_eq!(
            rd(
                RequestOp::Int16ArrayRead {
                    buf: Default::default(),
                    max_elements: 8
                },
                2
            )
            .await
            .int16_array
            .unwrap(),
            vec![7i16, -8]
        );
        assert_eq!(
            rd(
                RequestOp::Int64ArrayRead {
                    buf: Default::default(),
                    max_elements: 8
                },
                3
            )
            .await
            .int64_array
            .unwrap(),
            vec![1i64 << 40]
        );
        assert_eq!(
            rd(
                RequestOp::Float32ArrayRead {
                    buf: Default::default(),
                    max_elements: 8
                },
                4
            )
            .await
            .float32_array
            .unwrap(),
            vec![1.5f32]
        );
    }

    /// A param set that FAILS must be reported, not swallowed. The actor used to
    /// apply every update as `let _ = base.set_xxx_param(..)`, so pushing a value
    /// the parameter cannot hold (here: an Int32 into a Float64 parameter)
    /// returned success while the value went nowhere.
    ///
    /// The failing update is reported (C `setIntegerParam` asynPrints the
    /// paramList error at ASYN_TRACE_ERROR and returns the status); the other
    /// updates in the batch still land and the callbacks still fire.
    #[test]
    fn failed_param_set_is_reported_not_swallowed() {
        use crate::param::ParamValue;
        use crate::request::ParamSetValue;

        let handle = make_handle(TestDriver::new());
        // TestDriver: reason 0 = VAL (Int32), 1 = F64 (Float64), 2 = MSG (Octet).
        let err = handle
            .submit_blocking(
                RequestOp::CallParamCallbacks {
                    addr: 0,
                    time_stamp: None,
                    updates: vec![
                        // Int32 into a Float64 param: the store cannot hold it.
                        ParamSetValue::new(1, 0, ParamValue::Int32(7)),
                        // A good update in the same batch must still land.
                        ParamSetValue::new(0, 0, ParamValue::Int32(42)),
                    ],
                    gate: None,
                },
                AsynUser::new(0),
            )
            .unwrap_err();
        assert!(
            matches!(err, AsynError::TypeMismatch { .. }),
            "a set the parameter cannot hold must surface, got {err:?}"
        );
        assert_eq!(
            handle.read_int32_blocking(0, 0).unwrap(),
            42,
            "the good update in the batch still lands"
        );
        assert!(
            matches!(
                handle
                    .read_float64_blocking(1, 0)
                    .as_ref()
                    .map_err(AsynError::param_failure),
                Err(AsynError::ParamUndefined(1))
            ),
            "the failed update stored nothing: the Float64 param is still undefined"
        );
    }

    type Posts = Arc<parking_lot::Mutex<Vec<(i32, i32)>>>;

    /// A handle on a two-address driver, and each VAL post its actor fires
    /// as `(addr, value)`.
    fn gated_handle() -> (
        PortHandle,
        Posts,
        crate::interrupt::SyncCallbackSubscription,
    ) {
        let mut base = PortDriverBase::new(
            "gated",
            2,
            PortFlags::default(),
            InterfaceMask::INT32 | InterfaceMask::DRV_USER,
            InterfaceMask::NONE,
        );
        let val = base.create_param("VAL", ParamType::Int32).unwrap();
        base.own_interrupts(epics_libcom_rs::runtime::interrupt_accept::InterruptGate::opened());
        let posts = Posts::default();
        let recorder = posts.clone();
        let sub = base
            .interrupts
            .register_sync_callback(
                crate::interrupt::InterruptFilter {
                    reason: Some(val),
                    ..Default::default()
                },
                move |iv| {
                    let ParamValue::Int32(v) = iv.value else {
                        panic!("VAL posted {:?}", iv.value)
                    };
                    recorder.lock().push((iv.addr, v));
                },
            )
            .unwrap();
        (make_handle(TestDriver { base }), posts, sub)
    }

    fn set_val(addr: i32, v: i32) -> crate::request::ParamSetValue {
        crate::request::ParamSetValue::new(0, addr, ParamValue::Int32(v))
    }

    /// A `callParamCallbacks(addr)` that stores nothing.
    fn bare_post(addr: i32) -> RequestOp {
        RequestOp::CallParamCallbacks {
            addr,
            updates: vec![],
            time_stamp: None,
            gate: None,
        }
    }

    /// A read by `section`'s own thread, which C's recursive lock lets in.
    fn read_in<T>(
        handle: &PortHandle,
        section: &CallbacksAfter<'_, T>,
        addr: i32,
    ) -> AsynResult<i32> {
        let _in = section.scope().enter();
        handle.read_int32_blocking(0, addr)
    }

    type ActorHold = (
        std::sync::mpsc::Sender<()>,
        std::thread::JoinHandle<AsynResult<()>>,
    );

    /// Hold `handle`'s actor, from the caller's scope, until the returned
    /// sender sends.
    fn hold_actor(handle: &PortHandle) -> ActorHold {
        let (started_tx, started_rx) = std::sync::mpsc::channel();
        let (go_tx, go_rx) = std::sync::mpsc::channel::<()>();
        let busy = handle.clone();
        let scope = SectionScope::current();
        let hold = std::thread::spawn(move || {
            let _in = scope.enter();
            busy.with_driver_blocking(move |_: &mut TestDriver| {
                started_tx.send(()).unwrap();
                go_rx.recv().unwrap();
            })
        });
        started_rx.recv().unwrap();
        (go_tx, hold)
    }

    /// C runs the sets, the caller's section and `callParamCallbacks` under
    /// one lock (NDPluginDriver.cpp:332, :539): a read inside the section
    /// sees the sets, and nothing posts before its end — then every list
    /// the sets wrote, the request's first.
    #[test]
    fn an_open_section_holds_the_callbacks_until_it_ends() {
        let (handle, posts, _sub) = gated_handle();
        let mut gate = handle.callbacks_gate();
        let section = gate
            .open(
                0,
                None,
                vec![set_val(1, 11), set_val(0, 10)],
                SectionScope::default(),
            )
            .unwrap();
        assert_eq!(read_in(&handle, &section, 0).unwrap(), 10);
        assert_eq!(read_in(&handle, &section, 1).unwrap(), 11);
        assert!(posts.lock().is_empty(), "posted inside the section");
        section.end().unwrap();
        handle.read_int32_blocking(0, 0).unwrap();
        assert_eq!(*posts.lock(), [(0, 10), (1, 11)]);
    }

    /// C's lock keeps another thread's `callParamCallbacks` out of a section:
    /// a bare one, and one carrying sets of its own, wait, sets and all, for
    /// the section's end.
    #[test]
    fn a_post_inside_a_section_leaves_the_sections_sets_to_its_end() {
        let (handle, posts, _sub) = gated_handle();
        let mut gate = handle.callbacks_gate();
        let section = gate
            .open(0, None, vec![set_val(0, 60)], SectionScope::default())
            .unwrap();
        handle
            .submit_unanswered(bare_post(0), AsynUser::new(0).with_addr(0))
            .unwrap();
        handle
            .submit_unanswered(
                RequestOp::CallParamCallbacks {
                    addr: 1,
                    updates: vec![set_val(1, 61)],
                    time_stamp: None,
                    gate: None,
                },
                AsynUser::new(0).with_addr(1),
            )
            .unwrap();
        assert_eq!(
            read_in(&handle, &section, 1).ok(),
            None,
            "stored inside the section"
        );
        assert!(posts.lock().is_empty(), "posted inside the section");
        section.end().unwrap();
        handle.read_int32_blocking(0, 0).unwrap();
        assert_eq!(*posts.lock(), [(0, 60), (1, 61)]);
    }

    /// A set the section stores unchanged raised no flag, so its end posts
    /// nothing for it, and a flag a set ahead of the section left unposted
    /// waits for the section's end like the section's own.
    #[test]
    fn a_section_posts_only_what_is_changed_at_its_end() {
        let (handle, posts, _sub) = gated_handle();
        handle
            .set_params_and_notify_blocking(0, vec![set_val(0, 70)])
            .unwrap();
        handle.set_params_blocking(1, vec![set_val(1, 71)]).unwrap();
        let mut gate = handle.callbacks_gate();
        let section = gate
            .open(
                0,
                None,
                vec![set_val(0, 70), set_val(1, 71)],
                SectionScope::default(),
            )
            .unwrap();
        handle
            .submit_unanswered(bare_post(1), AsynUser::new(0).with_addr(1))
            .unwrap();
        read_in(&handle, &section, 0).unwrap();
        assert_eq!(*posts.lock(), [(0, 70)]);
        section.end().unwrap();
        handle.read_int32_blocking(0, 0).unwrap();
        assert_eq!(*posts.lock(), [(0, 70), (1, 71)]);
    }

    /// C's lock keeps a writer out of a section until its
    /// `callParamCallbacks` has run (NDPluginDriver.cpp:466, :539): a write
    /// to a param the section stored waits for the section's end, so the
    /// section's value posts once and the writer's once after it.
    #[test]
    fn a_write_inside_a_section_posts_after_the_sections_value() {
        let (handle, posts, _sub) = gated_handle();
        let mut gate = handle.callbacks_gate();
        let section = gate
            .open(0, None, vec![set_val(0, 90)], SectionScope::default())
            .unwrap();
        handle
            .submit_unanswered(RequestOp::Int32Write { value: 91 }, AsynUser::new(0))
            .unwrap();
        // The actor held the write back before it ran this read.
        assert_eq!(read_in(&handle, &section, 0).unwrap(), 90);
        assert!(posts.lock().is_empty(), "posted inside the section");
        section.end().unwrap();
        handle.read_int32_blocking(0, 0).unwrap();
        assert_eq!(*posts.lock(), [(0, 90), (0, 91)]);
    }

    /// C's lock holds another thread's read as it holds its store, in the
    /// order they were queued: a read behind a store inside a section reads
    /// the store once the section ends, not the section's value.
    #[test]
    fn a_read_behind_a_store_inside_a_section_reads_the_store() {
        let (handle, _posts, _sub) = gated_handle();
        let mut gate = handle.callbacks_gate();
        let section = gate
            .open(0, None, vec![set_val(0, 90)], SectionScope::default())
            .unwrap();
        assert_eq!(read_in(&handle, &section, 0).unwrap(), 90);
        handle
            .submit_unanswered(RequestOp::Int32Write { value: 91 }, AsynUser::new(0))
            .unwrap();
        let read = handle
            .try_submit(RequestOp::Int32Read, AsynUser::new(0))
            .unwrap();
        assert_eq!(read_in(&handle, &section, 0).unwrap(), 90, "held both");
        section.end().unwrap();
        let read = read.wait_blocking(Duration::from_secs(5)).unwrap();
        assert_eq!(read.int_val, Some(91));
    }

    /// The section's callbacks may wait for another port, so whatever does
    /// that port's work gets in: its own thread, one it keeps, one that holds
    /// it. A thread of the section's own port, or of none, waits.
    #[test]
    fn a_section_admits_what_does_another_ports_work() {
        let (handle, _posts, _sub) = gated_handle();
        let other = make_handle(TestDriver::new());
        let mut gate = handle.callbacks_gate();
        let section = gate
            .open(0, None, vec![set_val(0, 70)], SectionScope::default())
            .unwrap();

        let asks = |of: &PortHandle| of.try_submit(RequestOp::Int32Read, AsynUser::new(0));
        let outside = asks(&handle).unwrap();
        let own = {
            let _serving = handle.serve();
            asks(&handle).unwrap()
        };

        let (tx, answers) = std::sync::mpsc::channel();
        let reads = || {
            let (tx, handle) = (tx.clone(), handle.clone());
            move || tx.send(handle.read_int32_blocking(0, 0)).unwrap()
        };
        let (serves, read) = (other.clone(), reads());
        std::thread::spawn(move || {
            let _serving = serves.serve();
            read();
        });
        let (holds, read) = (other.clone(), reads());
        std::thread::spawn(move || holds.lent_driver_blocking(|_| read()).unwrap());
        let read = reads();
        other
            .submit_unanswered(
                RequestOp::WithDriver(DriverCall::new(move |_| read())),
                AsynUser::new(0),
            )
            .unwrap();
        let (serves, lends) = (other.clone(), handle.clone());
        let lent = tx.clone();
        std::thread::spawn(move || {
            let _serving = serves.serve();
            let driver = lends.hold_driver_blocking::<TestDriver>();
            lent.send(driver.map(|_| 70)).unwrap();
        });
        for _ in 0..4 {
            let answer = answers.recv_timeout(fact_budget::FACT_BUDGET);
            assert_eq!(answer.expect("kept back").unwrap(), 70);
        }
        // The answers above show the section open: a creator that came before
        // it would be let in whatever port it does the work of.
        let mut creates = handle.clone();
        creates.set_can_block(true);
        std::thread::spawn(move || {
            let _serving = other.serve();
            let made = creates.drv_user_create_blocking(&DrvUserRequest::new("VAL", 0));
            tx.send(made.map(|_| 70)).unwrap();
        });
        let made = answers.recv_timeout(fact_budget::FACT_BUDGET);
        made.expect("the creator is kept back").unwrap();

        let mut waits = [outside, own];
        for wait in &mut waits {
            assert!(
                std::pin::Pin::new(wait)
                    .poll(&mut Context::from_waker(Waker::noop()))
                    .is_pending()
            );
        }
        section.end().unwrap();
        for wait in waits {
            let read = wait.wait_blocking(fact_budget::FACT_BUDGET).unwrap();
            assert_eq!(read.int_val, Some(70));
        }
    }

    /// A section that ends before the actor reaches the sets leaves the
    /// callbacks to the actor, in the same order.
    #[test]
    fn a_section_ended_first_leaves_the_callbacks_to_the_actor() {
        let (handle, posts, _sub) = gated_handle();
        let mut gate = handle.callbacks_gate();
        let (go, hold) = hold_actor(&handle);
        gate.open(
            0,
            None,
            vec![set_val(1, 21), set_val(0, 20)],
            SectionScope::default(),
        )
        .unwrap()
        .end()
        .unwrap();
        go.send(()).unwrap();
        hold.join().unwrap().unwrap();
        handle.read_int32_blocking(0, 0).unwrap();
        assert_eq!(*posts.lock(), [(0, 20), (1, 21)]);
    }

    /// The gate is reused: an actor that reaches a section's sets after the
    /// caller has opened the next one fires them, not holds them for it.
    #[test]
    fn a_section_the_caller_has_moved_past_is_not_held() {
        let (handle, posts, _sub) = gated_handle();
        let mut gate = handle.callbacks_gate();
        let (go, hold) = hold_actor(&handle);
        gate.open(0, None, vec![set_val(0, 40)], SectionScope::default())
            .unwrap()
            .end()
            .unwrap();
        let second = gate
            .open(0, None, vec![set_val(0, 41)], SectionScope::default())
            .unwrap();
        go.send(()).unwrap();
        hold.join().unwrap().unwrap();
        read_in(&handle, &second, 0).unwrap();
        assert_eq!(*posts.lock(), [(0, 40)], "held the first for the second");
        second.end().unwrap();
        handle.read_int32_blocking(0, 0).unwrap();
        assert_eq!(*posts.lock(), [(0, 40), (0, 41)]);
    }

    /// Logs its drop beside the posts, as `(-1, n)`.
    struct Goes(Posts, i32);

    impl Drop for Goes {
        fn drop(&mut self) {
            self.0.lock().push((-1, self.1));
        }
    }

    /// What a caller keeps for a section goes once its callbacks have fired,
    /// not when it ends: with them held to the end, left to the actor by an
    /// end that came first, and with nothing to post.
    #[test]
    fn what_a_section_keeps_goes_after_its_callbacks() {
        let (handle, posts, _sub) = gated_handle();
        let mut gate = handle.callbacks_gate_keeping::<Goes>();
        for (n, held, value) in [(1, true, 10), (2, false, 20), (3, true, 20), (4, false, 20)] {
            posts.lock().clear();
            let sets = vec![set_val(0, value)];
            let run = |section: CallbacksAfter<'_, Goes>, (go, hold): ActorHold| {
                section.end_keeping(Goes(posts.clone(), n)).unwrap();
                assert!(posts.lock().is_empty(), "went before the actor ran");
                go.send(()).unwrap();
                hold.join().unwrap().unwrap();
            };
            if held {
                let section = gate.open(0, None, sets, SectionScope::default()).unwrap();
                assert_eq!(read_in(&handle, &section, 0).unwrap(), value);
                let hold = {
                    let _in = section.scope().enter();
                    hold_actor(&handle)
                };
                run(section, hold);
            } else {
                let hold = hold_actor(&handle);
                let section = gate.open(0, None, sets, SectionScope::default()).unwrap();
                run(section, hold);
            }
            handle.read_int32_blocking(0, 0).unwrap();
            let want: &[_] = match n {
                1 => &[(0, 10), (-1, 1)],
                2 => &[(0, 20), (-1, 2)],
                _ => &[(-1, n)],
            };
            assert_eq!(*posts.lock(), want);
        }
    }

    /// A port that is gone fires nothing, and what a section keeps goes with
    /// it: the section it had not reached yet, and the one it held, which
    /// ends after it.
    #[test]
    fn what_a_section_keeps_goes_with_the_port() {
        let (tx, rx) = mpsc::unbounded_channel();
        let mut actor = PortActor::new(Box::new(TestDriver::new()), rx);
        actor.register();
        let handle = PortHandle::new(
            tx,
            "gone".into(),
            Arc::new(InterruptManager::new()),
            actor.link(),
            Arc::new(TraceManager::new()),
        );
        let (stop, stopped) = epics_libcom_rs::runtime::sync::mpsc::channel(1);
        let port = std::thread::spawn(move || actor.run_with_shutdown(stopped));
        let gone = Posts::default();
        let mut gates = [(); 2].map(|()| handle.callbacks_gate_keeping::<Goes>());
        let [holds, waits] = &mut gates;
        let sets = || vec![set_val(0, 1)];
        let held = holds
            .open(0, None, sets(), SectionScope::default())
            .unwrap();
        read_in(&handle, &held, 0).unwrap();
        waits
            .open(0, None, sets(), SectionScope::default())
            .unwrap()
            .end_keeping(Goes(gone.clone(), 1))
            .unwrap();
        read_in(&handle, &held, 0).unwrap();
        assert!(gone.lock().is_empty(), "went while the port was held");
        stop.blocking_send(()).unwrap();
        port.join().unwrap();
        assert_eq!(*gone.lock(), [(-1, 1)]);
        assert!(held.end_keeping(Goes(gone.clone(), 2)).is_err());
        assert_eq!(*gone.lock(), [(-1, 1), (-1, 2)]);
    }

    /// Held sections back to back: the next section's sets queue behind the
    /// last one's end, which fires only what that section held.
    #[test]
    fn a_held_section_fires_before_the_next_one_holds() {
        let (handle, posts, _sub) = gated_handle();
        let mut gate = handle.callbacks_gate();
        let first = gate
            .open(
                0,
                None,
                vec![set_val(1, 51), set_val(0, 50)],
                SectionScope::default(),
            )
            .unwrap();
        read_in(&handle, &first, 0).unwrap();
        first.end().unwrap();
        let second = gate
            .open(0, None, vec![set_val(0, 52)], SectionScope::default())
            .unwrap();
        read_in(&handle, &second, 0).unwrap();
        assert_eq!(*posts.lock(), [(0, 50), (1, 51)]);
        second.end().unwrap();
        handle.read_int32_blocking(0, 0).unwrap();
        assert_eq!(*posts.lock(), [(0, 50), (1, 51), (0, 52)]);
    }

    /// A section in a held one's scope, a blocking consumer's on the same
    /// port, holds too, inside C's recursive lock: its end leaves the held
    /// one holding, so another thread's write still waits for that end.
    #[test]
    fn a_nested_sections_end_leaves_the_outer_one_holding() {
        let (handle, posts, _sub) = gated_handle();
        let mut outer_gate = handle.callbacks_gate();
        let mut inner_gate = handle.callbacks_gate();
        let outer = outer_gate
            .open(0, None, vec![set_val(0, 80)], SectionScope::default())
            .unwrap();
        read_in(&handle, &outer, 0).unwrap();
        let inner = inner_gate
            .open(1, None, vec![set_val(1, 81)], outer.scope())
            .unwrap();
        read_in(&handle, &inner, 1).unwrap();
        inner.end().unwrap();
        handle
            .submit_unanswered(RequestOp::Int32Write { value: 82 }, AsynUser::new(0))
            .unwrap();
        assert_eq!(read_in(&handle, &outer, 0).unwrap(), 80, "wrote inside");
        assert_eq!(*posts.lock(), [(1, 81)]);
        outer.end().unwrap();
        handle.read_int32_blocking(0, 0).unwrap();
        assert_eq!(*posts.lock(), [(1, 81), (0, 80), (0, 82)]);
    }

    /// A section in a held one's scope that ends before the actor reaches
    /// its sets holds nothing, and leaves the held one holding.
    #[test]
    fn a_section_ended_first_inside_a_held_one_leaves_it_holding() {
        let (handle, posts, _sub) = gated_handle();
        let mut outer_gate = handle.callbacks_gate();
        let mut inner_gate = handle.callbacks_gate();
        let outer = outer_gate
            .open(0, None, vec![set_val(0, 80)], SectionScope::default())
            .unwrap();
        read_in(&handle, &outer, 0).unwrap();
        let (go, hold) = {
            let _in = outer.scope().enter();
            hold_actor(&handle)
        };
        inner_gate
            .open(1, None, vec![set_val(1, 81)], outer.scope())
            .unwrap()
            .end()
            .unwrap();
        handle
            .submit_unanswered(RequestOp::Int32Write { value: 82 }, AsynUser::new(0))
            .unwrap();
        go.send(()).unwrap();
        hold.join().unwrap().unwrap();
        assert_eq!(read_in(&handle, &outer, 0).unwrap(), 80, "wrote inside");
        assert_eq!(*posts.lock(), [(1, 81)]);
        outer.end().unwrap();
        handle.read_int32_blocking(0, 0).unwrap();
        assert_eq!(*posts.lock(), [(1, 81), (0, 80), (0, 82)]);
    }

    /// What a port does for a request is in that request's scope, as C does it
    /// on one thread: the callbacks fired at a section's end or with its sets,
    /// and the driver call of a write. Whatever the scope, that work gets into
    /// another port a section holds; a thread that does no port's work waits
    /// ([`PortActor::section_admits`]).
    #[test]
    fn a_ports_work_runs_in_its_requests_scope() {
        let upstream = make_handle(TestDriver::new());
        let mut base = PortDriverBase::new(
            "downstream",
            1,
            PortFlags::default(),
            InterfaceMask::INT32,
            InterfaceMask::NONE,
        );
        base.create_param("VAL", ParamType::Int32).unwrap();
        base.own_interrupts(epics_libcom_rs::runtime::interrupt_accept::InterruptGate::opened());
        let (read_tx, read) = std::sync::mpsc::channel();
        let reads = {
            let upstream = upstream.clone();
            move || {
                let read = upstream.read_int32_blocking(0, 0).unwrap();
                read_tx.send((SectionScope::current(), read)).unwrap();
            }
        };
        let _sub = base
            .interrupts
            .register_sync_callback(crate::interrupt::InterruptFilter::default(), {
                let reads = reads.clone();
                move |_| reads()
            })
            .unwrap();
        let downstream = make_handle(TestDriver { base });
        let next = |what: &str| {
            read.recv_timeout(fact_budget::FACT_BUDGET)
                .unwrap_or_else(|e| panic!("{what}: {e}"))
        };

        let mut upstream_gate = upstream.callbacks_gate();
        let mut gate = downstream.callbacks_gate();
        let held = upstream_gate
            .open(0, None, vec![set_val(0, 1)], SectionScope::default())
            .unwrap();
        assert_eq!(read_in(&upstream, &held, 0).unwrap(), 1);

        let section = gate
            .open(0, None, vec![set_val(0, 1)], held.scope())
            .unwrap();
        read_in(&downstream, &section, 0).unwrap();
        section.end().unwrap();
        assert_eq!(next("fired at the end"), (held.scope(), 1));

        let (go, hold) = hold_actor(&downstream);
        gate.open(0, None, vec![set_val(0, 2)], held.scope())
            .unwrap()
            .end()
            .unwrap();
        go.send(()).unwrap();
        hold.join().unwrap().unwrap();
        assert_eq!(next("fired with the sets"), (held.scope(), 1));

        {
            let _in = held.scope().enter();
            downstream
                .submit_unanswered(
                    RequestOp::WithDriver(DriverCall::new(move |_| reads())),
                    AsynUser::new(0),
                )
                .unwrap();
        }
        assert_eq!(next("a driver call"), (held.scope(), 1));

        gate.open(0, None, vec![set_val(0, 3)], SectionScope::default())
            .unwrap()
            .end()
            .unwrap();
        let (scope, read) = next("fired for another section");
        assert_ne!(scope, held.scope());
        assert_eq!(read, 1);

        let mut outside = upstream
            .try_submit(RequestOp::Int32Read, AsynUser::new(0))
            .unwrap();
        {
            let _in = held.scope().enter();
            upstream.write_int32_blocking(0, 0, 2).unwrap();
        }
        assert!(
            std::pin::Pin::new(&mut outside)
                .poll(&mut Context::from_waker(Waker::noop()))
                .is_pending()
        );
        held.end().unwrap();
        let read = outside.wait_blocking(fact_budget::FACT_BUDGET).unwrap();
        assert_eq!(read.int_val, Some(2));
    }

    /// A section dropped without its end still ends it.
    #[test]
    fn a_dropped_section_still_fires_the_callbacks() {
        let (handle, posts, _sub) = gated_handle();
        let mut gate = handle.callbacks_gate();
        let section = gate
            .open(0, None, vec![set_val(0, 30)], SectionScope::default())
            .unwrap();
        read_in(&handle, &section, 0).unwrap();
        drop(section);
        handle.read_int32_blocking(0, 0).unwrap();
        assert_eq!(*posts.lock(), [(0, 30)]);
    }

    /// A handle whose actor never answers. `ActorId::new()` mints an id that
    /// is published on no thread, so `guard_reentrant` treats this caller as
    /// a foreign thread — exactly the shape of a record's device support
    /// waiting on a port whose device has gone away.
    fn stuck_handle(
        port_name: &str,
    ) -> (
        oneshot::Sender<AsynResult<RequestResult>>,
        AsyncCompletionHandle,
    ) {
        let (tx, rx) = oneshot::channel();
        (
            tx,
            AsyncCompletionHandle {
                rx,
                actor: ActorId::new(),
                port_name: port_name.into(),
            },
        )
    }

    /// F2 regression: `wait_blocking` used to underscore its `timeout` and
    /// park forever, leaving the record in PACT and leaking the thread.
    ///
    /// The wait runs on its own thread and reports through a channel, so an
    /// unbounded park fails this test in seconds instead of hanging it.
    #[test]
    fn wait_blocking_expires_when_the_actor_never_replies() {
        // Held for the whole test: dropping it would close the oneshot and
        // resolve the wait for the wrong reason.
        let (_tx, handle) = stuck_handle("F2_STUCK");

        let (done_tx, done_rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let started = Instant::now();
            let result = handle.wait_blocking(Duration::from_millis(200));
            let _ = done_tx.send((started.elapsed(), result));
        });

        let (elapsed, result) = done_rx
            .recv_timeout(Duration::from_secs(5))
            .expect("wait_blocking never returned: its timeout argument is being discarded");

        assert!(
            elapsed >= Duration::from_millis(200),
            "returned before the deadline it was given: {elapsed:?}"
        );
        match result {
            Err(AsynError::Status {
                status: AsynStatus::Timeout,
                message,
            }) => assert!(
                message.contains("F2_STUCK"),
                "the timeout must name the port that owes the reply, got {message:?}"
            ),
            other => panic!("expected an asynTimeout, got {other:?}"),
        }
    }

    /// The other side of the same boundary: a reply that beats the deadline
    /// is delivered, so the bound cannot be satisfied by simply timing out.
    /// This is also what proves `park_timeout` still wakes on `unpark`.
    #[test]
    fn wait_blocking_returns_a_reply_that_beats_the_deadline() {
        let (tx, handle) = stuck_handle("F2_PROMPT");
        std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(50));
            let _ = tx.send(Ok(RequestResult::write_n(7)));
        });

        let result = handle
            .wait_blocking(Duration::from_secs(30))
            .expect("the reply arrived well inside the deadline");
        assert_eq!(result.nbytes, 7);
    }

    /// An already-expired budget is still one honest attempt at the reply,
    /// not an error the caller cannot distinguish from a real timeout.
    #[test]
    fn wait_blocking_with_a_zero_timeout_still_takes_a_reply_that_is_already_there() {
        let (tx, handle) = stuck_handle("F2_ZERO");
        tx.send(Ok(RequestResult::write_n(3))).unwrap();

        let result = handle
            .wait_blocking(Duration::ZERO)
            .expect("the reply was already queued");
        assert_eq!(result.nbytes, 3);
    }

    /// A down-counting driver for the exception-callback tests: C
    /// `exceptionDisconnect` must not reach the driver's `disconnect`.
    struct Counted {
        base: PortDriverBase,
        disconnects: Arc<std::sync::atomic::AtomicUsize>,
    }

    impl PortDriver for Counted {
        fn base(&self) -> &PortDriverBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut PortDriverBase {
            &mut self.base
        }
        fn disconnect(&mut self, user: &AsynUser) -> AsynResult<()> {
            self.disconnects
                .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            self.base_mut().set_addr_connected(user.addr, false);
            Ok(())
        }
    }

    fn counted_port(
        name: &str,
        max_addr: usize,
    ) -> (PortHandle, Arc<std::sync::atomic::AtomicUsize>) {
        let disconnects = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let handle = make_handle(Counted {
            base: PortDriverBase::new(
                name,
                max_addr,
                PortFlags::default(),
                InterfaceMask::NONE,
                InterfaceMask::NONE,
            ),
            disconnects: disconnects.clone(),
        });
        handle.connect_blocking().unwrap();
        (handle, disconnects)
    }

    type Events = Arc<parking_lot::Mutex<Vec<(crate::exception::AsynException, i32)>>>;

    fn recorder(
        events: &Events,
    ) -> impl Fn(&crate::exception::ExceptionEvent<'_>) + Send + Sync + 'static {
        let events = events.clone();
        move |e| events.lock().push((e.exception, e.addr))
    }

    /// The answer of a direct op queued behind `exception_disconnect`, which
    /// does not wait for its own.
    fn connected_after(handle: &PortHandle, addr: i32) -> bool {
        let r = handle
            .submit_blocking(RequestOp::GetConnected, AsynUser::default().with_addr(addr))
            .unwrap();
        r.int_val == Some(1)
    }

    /// C keeps one `exceptionUserList` per `dpCommon` (asynManager.c:1364-1382)
    /// and `announceExceptionOccurred` walks the list of the one that changed
    /// (:613-639): a port user hears the port, a device user its device.
    #[test]
    fn an_exception_callback_hears_only_its_own_dp_common() {
        use crate::exception::AsynException;
        let (handle, _) = counted_port("exc_dp", 4);
        handle.connect_addr_blocking(1).unwrap();
        handle.connect_addr_blocking(2).unwrap();
        let port = Events::default();
        let dev1 = Events::default();
        let _p = handle.exception_callback_add(-1, recorder(&port));
        let _d = handle.exception_callback_add(1, recorder(&dev1));

        handle.exception_disconnect(2).unwrap();
        handle.exception_disconnect(1).unwrap();
        assert!(!connected_after(&handle, 1));
        assert_eq!(*dev1.lock(), [(AsynException::Connect, 1)]);
        assert!(port.lock().is_empty(), "{:?}", port.lock());

        handle.disconnect_blocking().unwrap();
        assert_eq!(*port.lock(), [(AsynException::Connect, -1)]);
        assert_eq!(dev1.lock().len(), 1);
    }

    /// Dropping the guard is C `exceptionCallbackRemove` (asynManager.c:1384-1408),
    /// and `asynReport`'s `exceptionUsers` counts the list of the `dpCommon` it
    /// prints (:1070-1074, :1098).
    #[test]
    fn dropping_the_guard_removes_the_callback_from_its_dp_common() {
        let (handle, _) = counted_port("exc_drop", 4);
        handle.connect_addr_blocking(1).unwrap();
        let events = Events::default();
        let guard = handle.exception_callback_add(1, recorder(&events));
        let report = handle.report_blocking(1).unwrap();
        assert!(
            report.contains("exceptionActive:No exceptionUsers 0 exceptionNotifys 0"),
            "{report}"
        );
        assert!(
            report.contains("exceptionActive No exceptionUsers 1 exceptionNotifys 0"),
            "{report}"
        );

        drop(guard);
        handle.exception_disconnect(1).unwrap();
        assert!(!connected_after(&handle, 1));
        assert!(events.lock().is_empty(), "{:?}", events.lock());
        let report = handle.report_blocking(1).unwrap();
        assert!(!report.contains("exceptionUsers 1"), "{report}");
    }

    /// The report's lock line, sampled as `reportPrintPort`'s own thread
    /// try-locks `synchronousLock` (asynManager.c:1053) while `span` is inside
    /// the actor. `span` runs on another thread; it signals `entered` from
    /// inside the actor and stays there until `release` fires.
    fn lock_line_during(
        handle: &PortHandle,
        span: impl FnOnce(PortHandle, Box<dyn FnOnce() + Send>) + Send + 'static,
    ) -> String {
        let (entered_tx, entered) = std::sync::mpsc::channel();
        let (release, release_rx) = std::sync::mpsc::channel::<()>();
        let inside: Box<dyn FnOnce() + Send> = Box::new(move || {
            entered_tx.send(()).unwrap();
            let _ = release_rx.recv();
        });
        let other = handle.clone();
        let worker = std::thread::spawn(move || span(other, inside));
        entered.recv_timeout(Duration::from_secs(5)).unwrap();
        let report = RequestOp::Report {
            level: 1,
            sync_locked: false,
        };
        let pending = handle.try_submit(report, AsynUser::default()).unwrap();
        release.send(()).unwrap();
        worker.join().unwrap();
        let r = pending.wait_blocking(Duration::from_secs(5)).unwrap();
        let text = String::from_utf8_lossy(r.data.as_deref().unwrap_or_default()).into_owned();
        text.lines()
            .find(|l| l.contains("synchronousLock"))
            .unwrap()
            .to_string()
    }

    /// C's port thread holds `synchronousLock` across a `lockPort` span and a
    /// queued callback (asynManager.c:909, :1581, :1800), so a report taken
    /// meanwhile prints Yes; an idle port, and a driver's own `lock()`
    /// (asynPortDriver.cpp:3858, a different mutex), print No.
    #[test]
    fn report_shows_synchronous_lock_held_only_inside_a_port_lock_or_callback() {
        use crate::request::{CellBody, Unrun};
        const NO: &str = "    asynManagerLock:No synchronousLock:No";
        const YES: &str = "    asynManagerLock:No synchronousLock:Yes";
        let (handle, _) = counted_port("sync_rep", 1);
        let idle = handle.report_blocking(1).unwrap();
        assert!(idle.contains(&format!("{NO}\n")), "{idle}");

        let lock_port = lock_line_during(&handle, |h, inside| {
            h.lock_port_blocking(AsynUser::default(), move |_| inside())
                .unwrap();
        });
        assert_eq!(lock_port, YES);

        struct Body(parking_lot::Mutex<Option<Box<dyn FnOnce() + Send>>>);
        impl CellBody for Body {
            fn process(&self, _: &mut dyn PortCalls) {
                (self.0.lock().take().unwrap())();
            }
            fn unrun(&self, why: Unrun) {
                panic!("the callback did not run: {why:?}");
            }
            fn done(self: Arc<Self>) {}
        }
        let callback = lock_line_during(&handle, |h, inside| {
            let cell = h.new_cell(Arc::new(Body(parking_lot::Mutex::new(Some(inside)))));
            h.queue_request(&cell, &AsynUser::new(0)).unwrap();
        });
        assert_eq!(callback, YES);

        let driver_lock = lock_line_during(&handle, |h, inside| {
            h.with_driver_blocking::<Counted, _>(move |_| inside())
                .unwrap();
        });
        assert_eq!(driver_lock, NO);

        let after = handle.report_blocking(1).unwrap();
        assert!(after.contains(&format!("{NO}\n")), "{after}");
    }

    /// C `exceptionDisconnect` (asynManager.c:2165-2190) marks the `dpCommon`
    /// down and announces it without the driver's `disconnect`, and refuses a
    /// `dpCommon` that is already down.
    #[test]
    fn exception_disconnect_downs_the_port_without_the_driver() {
        use crate::exception::AsynException;
        let (handle, disconnects) = counted_port("exc_down", 1);
        let events = Events::default();
        let _g = handle.exception_callback_add(0, recorder(&events));

        handle.exception_disconnect_blocking(-1).unwrap();
        assert!(!connected_after(&handle, -1));
        assert_eq!(*events.lock(), [(AsynException::Connect, -1)]);
        assert_eq!(disconnects.load(std::sync::atomic::Ordering::Relaxed), 0);

        let e = handle.exception_disconnect_blocking(-1).unwrap_err();
        assert_eq!(
            e.message(),
            "exc_down addr -1 asynManager:exceptionDisconnect but not connected"
        );
        assert_eq!(events.lock().len(), 1);
    }

    /// C `exceptionConnect` (asynManager.c:2142-2163) marks the `dpCommon` up,
    /// counts the connect and announces it without the driver's `connect`, and
    /// refuses a `dpCommon` that is already up.
    #[test]
    fn exception_connect_ups_the_port_without_the_driver() {
        use crate::exception::AsynException;
        let (handle, _) = counted_port("exc_up", 1);
        let e = handle.exception_connect_blocking(-1).unwrap_err();
        assert_eq!(
            e.message(),
            "exc_up addr -1 asynManager:exceptionConnect already connected"
        );
        handle.exception_disconnect_blocking(-1).unwrap();
        let before = handle.report_blocking(1).unwrap();
        let events = Events::default();
        let _g = handle.exception_callback_add(-1, recorder(&events));

        handle.exception_connect_blocking(-1).unwrap();
        assert!(connected_after(&handle, -1));
        assert_eq!(*events.lock(), [(AsynException::Connect, -1)]);
        let after = handle.report_blocking(1).unwrap();
        let connects = |r: &str| {
            r.split("numberConnects ")
                .nth(1)
                .unwrap()
                .split_whitespace()
                .next()
                .unwrap()
                .parse::<u64>()
                .unwrap()
        };
        assert_eq!(connects(&after), connects(&before) + 1, "{after}");
    }

    /// A device user's exceptionConnect raises its device, and its refusal names
    /// the addr (asynManager.c:2153-2156).
    #[test]
    fn exception_connect_of_a_device_raises_only_the_device() {
        let (handle, _) = counted_port("exc_devup", 4);
        handle.connect_addr_blocking(2).unwrap();
        let e = handle.exception_connect_blocking(2).unwrap_err();
        assert_eq!(
            e.message(),
            "exc_devup addr 2 asynManager:exceptionConnect already connected"
        );
        handle.exception_disconnect_blocking(2).unwrap();
        handle.exception_connect_blocking(2).unwrap();
        assert!(connected_after(&handle, 2));
    }

    /// The refusal names the device a device user is bound to
    /// (asynManager.c:2178-2179).
    #[test]
    fn exception_disconnect_of_a_downed_device_names_its_addr() {
        let (handle, _) = counted_port("exc_dev", 4);
        handle.connect_addr_blocking(2).unwrap();
        handle.exception_disconnect_blocking(2).unwrap();
        let e = handle.exception_disconnect_blocking(2).unwrap_err();
        assert_eq!(
            e.message(),
            "exc_dev addr 2 asynManager:exceptionDisconnect but not connected"
        );
    }

    /// drvLove.c:663-687: a layered port's callback on the serial port under it
    /// takes the layered port down when the serial port drops — from the serial
    /// port's actor, which must not wait on the layered one.
    #[test]
    fn a_layered_port_goes_down_when_the_port_under_it_drops() {
        let (serial, _) = counted_port("exc_s0", 1);
        let (layer, layer_disconnects) = counted_port("exc_l0", 1);
        let under = serial.connect_device(-1);
        let over = layer.connect_device(-1);
        let on_layer = layer.clone();
        let _g = serial.exception_callback_add(-1, move |_| {
            if !under.connected() && over.connected() {
                on_layer.exception_disconnect(-1).unwrap();
            }
        });

        assert!(connected_after(&layer, -1));
        serial.disconnect_blocking().unwrap();
        assert!(!connected_after(&layer, -1));
        assert_eq!(
            layer_disconnects.load(std::sync::atomic::Ordering::Relaxed),
            0
        );
    }

    type HoldSlot = Arc<parking_lot::Mutex<Option<AnswerHold>>>;

    /// Leaves the work of a VAL write to whoever empties `left`, and refuses a
    /// negative one.
    struct LeavesWork {
        inner: TestDriver,
        left: HoldSlot,
    }

    impl PortDriver for LeavesWork {
        fn base(&self) -> &PortDriverBase {
            &self.inner.base
        }
        fn base_mut(&mut self) -> &mut PortDriverBase {
            &mut self.inner.base
        }
        fn write_int32(&mut self, user: &mut AsynUser, value: i32) -> AsynResult<()> {
            let held = self.inner.base.hold_answer();
            if value < 0 {
                return Err(AsynError::Status {
                    status: AsynStatus::Error,
                    message: "refused".into(),
                });
            }
            *self.left.lock() = Some(held);
            self.inner.base.params.set_int32(user.reason, 0, value)
        }
    }

    fn leaves_work(can_block: bool) -> (PortHandle, HoldSlot) {
        let mut inner = TestDriver::new();
        inner.base.flags.can_block = can_block;
        let left = HoldSlot::default();
        let mut handle = make_handle(LeavesWork {
            inner,
            left: left.clone(),
        });
        handle.set_can_block(can_block);
        (handle, left)
    }

    fn work_left(left: &HoldSlot) {
        while left.lock().is_none() {
            std::thread::yield_now();
        }
    }

    /// `write` on its own thread, and whether `released` was set when it
    /// returned.
    fn answered_after(
        released: &Arc<std::sync::atomic::AtomicBool>,
        write: impl FnOnce() -> AsynResult<()> + Send + 'static,
    ) -> std::sync::mpsc::Receiver<(AsynResult<()>, bool)> {
        let (tx, rx) = std::sync::mpsc::channel();
        let released = released.clone();
        std::thread::spawn(move || {
            let answer = write();
            tx.send((answer, released.load(std::sync::atomic::Ordering::SeqCst)))
        });
        rx
    }

    /// C does such work inside the write (NDPluginDriver.cpp:750-762); here
    /// the port serves others until the write is answered.
    #[test]
    fn a_write_is_answered_when_the_work_it_left_is_done() {
        for can_block in [false, true] {
            let (handle, left) = leaves_work(can_block);
            let released = Arc::default();
            let writer = handle.clone();
            let answer = answered_after(&released, move || writer.write_int32_blocking(0, 0, 7));
            work_left(&left);
            for _ in 0..100 {
                assert_eq!(handle.read_int32_blocking(0, 0).unwrap(), 7);
            }
            released.store(true, std::sync::atomic::Ordering::SeqCst);
            drop(left.lock().take());
            let (answer, after) = answer.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
            assert_eq!(
                (answer.is_ok(), after),
                (true, true),
                "can_block {can_block}"
            );
        }
    }

    #[test]
    fn a_refused_write_is_answered_at_once() {
        for can_block in [false, true] {
            let (handle, _left) = leaves_work(can_block);
            let e = handle.write_int32_blocking(0, 0, -1).unwrap_err();
            assert_eq!(e.message(), "refused");
        }
    }

    /// Two writes whose work is still out: each is answered by its own.
    #[test]
    fn a_second_write_has_its_own_answer() {
        for can_block in [false, true] {
            let (handle, left) = leaves_work(can_block);
            let released = Arc::default();
            let mut works = Vec::new();
            let mut answers = Vec::new();
            for value in [1, 2] {
                let writer = handle.clone();
                answers.push(answered_after(&released, move || {
                    writer.write_int32_blocking(0, 0, value)
                }));
                work_left(&left);
                works.push(left.lock().take());
            }
            released.store(true, std::sync::atomic::Ordering::SeqCst);
            for (work, answer) in works.into_iter().zip(answers).rev() {
                drop(work);
                let (answer, after) = answer.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
                assert_eq!(
                    (answer.is_ok(), after),
                    (true, true),
                    "can_block {can_block}"
                );
            }
        }
    }

    /// The work may wait for a thread inside a section, for one that holds a
    /// port, or for another port's own thread, so none of them waits for it.
    #[test]
    fn a_caller_the_work_may_need_is_answered_at_once() {
        for can_block in [false, true] {
            let (handle, left) = leaves_work(can_block);
            let write = move |handle: PortHandle, value| {
                handle.write_int32_blocking(0, 0, value).unwrap();
                handle.read_int32_blocking(0, 0).unwrap()
            };

            let inside = handle.clone();
            let in_section = answered_after(&Arc::default(), move || {
                let _scope = SectionScope::unique().enter();
                assert_eq!(write(inside, 1), 1);
                Ok(())
            });
            in_section
                .recv_timeout(fact_budget::FACT_BUDGET)
                .unwrap()
                .0
                .unwrap();
            assert!(left.lock().take().is_some());

            let inside = handle.clone();
            let holding = answered_after(&Arc::default(), move || {
                let other = make_handle(TestDriver::new());
                other.lent_driver_blocking(|_| assert_eq!(write(inside, 2), 2))
            });
            holding
                .recv_timeout(fact_budget::FACT_BUDGET)
                .unwrap()
                .0
                .unwrap();
            assert!(left.lock().take().is_some());

            // A sync write from another port's thread, queued to it as a cell.
            struct Writes(PortHandle, std::sync::mpsc::Sender<AsynResult<()>>);
            impl crate::request::CellBody for Writes {
                fn process(&self, _port: &mut dyn PortCalls) {
                    self.1.send(self.0.write_int32_blocking(0, 0, 3)).unwrap();
                }
                fn unrun(&self, why: crate::request::Unrun) {
                    panic!("the write did not run: {why:?}");
                }
                fn done(self: Arc<Self>) {}
            }
            let mut driver = TestDriver::new();
            driver.base.flags.can_block = true;
            let mut other = make_handle(driver);
            other.set_can_block(true);
            let (tx, rx) = std::sync::mpsc::channel();
            let cell = other.new_cell(Arc::new(Writes(handle.clone(), tx)));
            other.queue_request(&cell, &AsynUser::new(0)).unwrap();
            rx.recv_timeout(fact_budget::FACT_BUDGET).unwrap().unwrap();
            assert!(left.lock().take().is_some());
        }
    }

    /// `callback` ends the request a queued cell made once its work is done.
    #[test]
    fn a_queued_cell_is_done_when_the_work_it_left_is_done() {
        struct Writes(std::sync::mpsc::Sender<()>);
        impl crate::request::CellBody for Writes {
            fn process(&self, port: &mut dyn PortCalls) {
                port.call(&mut RequestOp::Int32Write { value: 7 }, AsynUser::new(0))
                    .unwrap();
            }
            fn unrun(&self, why: crate::request::Unrun) {
                panic!("the write did not run: {why:?}");
            }
            fn done(self: Arc<Self>) {
                self.0.send(()).unwrap();
            }
        }
        let (handle, left) = leaves_work(true);
        let (tx, done) = std::sync::mpsc::channel();
        let cell = handle.new_cell(Arc::new(Writes(tx)));
        handle.queue_request(&cell, &AsynUser::new(0)).unwrap();
        // The port's thread is past the cell once it answers this.
        work_left(&left);
        assert_eq!(handle.read_int32_blocking(0, 0).unwrap(), 7);
        assert!(done.try_recv().is_err(), "done before its work");
        drop(left.lock().take());
        done.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
    }

    /// One callback makes two such writes, and ends with the later work.
    #[test]
    fn a_queued_cell_is_done_when_all_its_work_is_done() {
        struct WritesTwice(HoldSlot, std::sync::mpsc::Sender<Option<AnswerHold>>);
        impl crate::request::CellBody for WritesTwice {
            fn process(&self, port: &mut dyn PortCalls) {
                for value in [7, 8] {
                    port.call(&mut RequestOp::Int32Write { value }, AsynUser::new(0))
                        .unwrap();
                    self.1.send(self.0.lock().take()).unwrap();
                }
            }
            fn unrun(&self, why: crate::request::Unrun) {
                panic!("the writes did not run: {why:?}");
            }
            fn done(self: Arc<Self>) {
                self.1.send(None).unwrap();
            }
        }
        for later in [0, 1] {
            let (handle, left) = leaves_work(true);
            let (tx, seen) = std::sync::mpsc::channel();
            let cell = handle.new_cell(Arc::new(WritesTwice(left, tx)));
            handle.queue_request(&cell, &AsynUser::new(0)).unwrap();
            let next = || seen.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
            let mut works = [next(), next()];
            assert!(works.iter().all(Option::is_some));
            works[1 - later] = None;
            assert_eq!(handle.read_int32_blocking(0, 0).unwrap(), 8);
            assert!(seen.try_recv().is_err(), "done before the work of {later}");
            works[later] = None;
            assert!(next().is_none());
        }
    }

    /// `queueRequest`'s timeout bounds the wait in the queue only
    /// (asynManager.c:1619-1625): a write already run is not given up.
    #[test]
    fn a_held_answer_outlasts_the_queue_timeout() {
        let (handle, left) = leaves_work(true);
        let released = Arc::default();
        let answer = loop {
            // not-a-wait: the queue timeout under test.
            let user = AsynUser::new(0).with_queue_timeout(Duration::from_millis(1));
            let writer = handle.clone();
            let answer = answered_after(&released, move || {
                writer
                    .submit_blocking(RequestOp::Int32Write { value: 7 }, user)
                    .map(drop)
            });
            // Answered already: it timed out in the queue and never ran.
            while left.lock().is_none() && answer.try_recv().is_err() {
                std::thread::yield_now();
            }
            if left.lock().is_some() {
                break answer;
            }
        };
        // not-a-wait: a deadline of the same length, armed after the writer's.
        let after = deadline_from_now(Duration::from_millis(1));
        assert!(block_on_reply_until(std::future::pending::<()>(), after).is_none());
        assert_eq!(handle.read_int32_blocking(0, 0).unwrap(), 7);
        released.store(true, std::sync::atomic::Ordering::SeqCst);
        drop(left.lock().take());
        let (answer, after) = answer.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
        assert_eq!((answer.is_ok(), after), (true, true));
    }

    /// A caller that stops waiting leaves the port and the work alone.
    #[test]
    fn a_held_answer_whose_caller_is_gone_is_dropped() {
        let (handle, left) = leaves_work(true);
        let mut write = Box::pin(handle.write_int32(0, 0, 7));
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        assert!(write.as_mut().poll(&mut cx).is_pending());
        work_left(&left);
        assert_eq!(handle.read_int32_blocking(0, 0).unwrap(), 7);
        assert!(write.as_mut().poll(&mut cx).is_pending(), "answered early");
        drop(write);
        drop(left.lock().take());
        assert_eq!(handle.read_int32_blocking(0, 0).unwrap(), 7);
    }

    /// A port that stops drops the work it holds, and answers.
    #[test]
    fn a_write_held_by_a_port_that_stops_is_answered() {
        struct KeepsWork(TestDriver, Option<AnswerHold>);
        impl PortDriver for KeepsWork {
            fn base(&self) -> &PortDriverBase {
                &self.0.base
            }
            fn base_mut(&mut self) -> &mut PortDriverBase {
                &mut self.0.base
            }
            fn write_int32(&mut self, _user: &mut AsynUser, _value: i32) -> AsynResult<()> {
                self.1 = Some(self.0.base.hold_answer());
                Ok(())
            }
        }
        let mut inner = TestDriver::new();
        inner.base.flags.can_block = true;
        let (tx, rx) = mpsc::unbounded_channel();
        let actor = PortActor::new(Box::new(KeepsWork(inner, None)), rx);
        let link = actor.link();
        let (stop, stopped) = epics_libcom_rs::runtime::sync::mpsc::channel(1);
        let port = std::thread::spawn(move || actor.run_with_shutdown(stopped));
        let mut handle = PortHandle::new(
            tx,
            "stops".into(),
            Arc::new(InterruptManager::new()),
            link,
            Arc::new(TraceManager::new()),
        );
        handle.set_can_block(true);
        let ran = |h: &PortHandle| {
            h.with_driver_blocking(|d: &mut KeepsWork| d.1.is_some())
                .unwrap()
        };
        assert!(!ran(&handle), "answered once the port has connected");
        let released = Arc::default();
        let writer = handle.clone();
        let answer = answered_after(&released, move || writer.write_int32_blocking(0, 0, 7));
        while !ran(&handle) {
            std::thread::yield_now();
        }
        released.store(true, std::sync::atomic::Ordering::SeqCst);
        stop.blocking_send(()).unwrap();
        let (answer, after) = answer.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
        assert_eq!((answer.is_ok(), after), (true, true));
        port.join().unwrap();
    }

    type Calls = Arc<Mutex<Vec<&'static str>>>;
    type During = Arc<Mutex<Vec<Box<dyn FnOnce() + Send>>>>;

    /// A blocking port that keeps the order of its calls and runs what is in
    /// `during` inside a read, one for each.
    struct Calling {
        base: PortDriverBase,
        calls: Calls,
        during: During,
    }

    impl PortDriver for Calling {
        fn base(&self) -> &PortDriverBase {
            &self.base
        }
        fn base_mut(&mut self) -> &mut PortDriverBase {
            &mut self.base
        }
        fn read_int32(&mut self, user: &AsynUser) -> AsynResult<i32> {
            self.calls.lock().unwrap().push("read");
            let during = self.during.lock().unwrap().pop();
            if let Some(during) = during {
                during();
            }
            self.base.read_int32_param(user)
        }
        fn drv_user_create(&mut self, req: &DrvUserRequest) -> AsynResult<DrvUserInfo> {
            self.calls.lock().unwrap().push("create");
            self.base.drv_user_create(req)
        }
    }

    fn calling() -> (PortHandle, Calls, During) {
        let mut base = PortDriverBase::new(
            "calling",
            1,
            PortFlags {
                can_block: true,
                ..PortFlags::default()
            },
            InterfaceMask::INT32 | InterfaceMask::DRV_USER,
            InterfaceMask::NONE,
        );
        let val = base.create_param("VAL", ParamType::Int32).unwrap();
        base.set_int32_param(val, 0, 1).unwrap();
        let (calls, during) = (Calls::default(), During::default());
        let mut handle = make_handle(Calling {
            base,
            calls: Arc::clone(&calls),
            during: Arc::clone(&during),
        });
        handle.set_can_block(true);
        (handle, calls, during)
    }

    type Created = std::sync::mpsc::Receiver<AsynResult<DrvUserInfo>>;

    /// `drvUserCreate` from a thread of its own, which waits when this
    /// returns.
    fn creator_waits(handle: &PortHandle) -> Created {
        let before = handle.lend.creators();
        let created = creator(handle);
        let deadline = deadline_from_now(fact_budget::FACT_BUDGET);
        while handle.lend.creators() == before {
            assert!(Instant::now() < deadline, "the creator did not wait");
            std::thread::yield_now();
        }
        created
    }

    fn creator(handle: &PortHandle) -> Created {
        let (tx, created) = std::sync::mpsc::channel();
        let handle = handle.clone();
        std::thread::spawn(move || {
            let _ = tx.send(handle.drv_user_create_blocking(&DrvUserRequest::new("VAL", 0)));
        });
        created
    }

    fn is_made(created: &Created) -> bool {
        let created = created.recv_timeout(fact_budget::FACT_BUDGET);
        created.expect("the creator still waits").is_ok()
    }

    /// Runs `0` as a request of the port's own thread.
    struct OnThePort<F>(F, std::sync::mpsc::Sender<()>);

    impl<F: Fn(&mut dyn PortCalls) + Send + Sync + 'static> crate::request::CellBody for OnThePort<F> {
        fn process(&self, calls: &mut dyn PortCalls) {
            (self.0)(calls);
        }
        fn unrun(&self, why: crate::request::Unrun) {
            panic!("{why:?}");
        }
        fn done(self: Arc<Self>) {
            let _ = self.1.send(());
        }
    }

    fn on_the_port(
        handle: &PortHandle,
        run: impl Fn(&mut dyn PortCalls) + Send + Sync + 'static,
    ) -> std::sync::mpsc::Receiver<()> {
        let (tx, done) = std::sync::mpsc::channel();
        let cell = handle.new_cell(Arc::new(OnThePort(run, tx)));
        handle.queue_request(&cell, &AsynUser::new(0)).unwrap();
        done
    }

    fn reads_three_times(calls: &mut dyn PortCalls) {
        for _ in 0..3 {
            let read = calls.call(&mut RequestOp::Int32Read, AsynUser::new(0));
            assert_eq!(read.unwrap().int_val, Some(1));
        }
    }

    /// C's creator waits for the driver's lock, which each call of a run takes
    /// anew (asynPortDriver.cpp:3547-3549): it comes before the next call, on
    /// the port's own thread and under a `lockPort`.
    #[test]
    fn a_creator_that_waits_for_a_call_comes_before_the_next() {
        for locked in [false, true] {
            let (handle, calls, during) = calling();
            let (tx, creators) = std::sync::mpsc::channel();
            let waits = handle.clone();
            during.lock().unwrap().push(Box::new(move || {
                let _ = tx.send([creator_waits(&waits), creator_waits(&waits)]);
            }));
            if locked {
                handle
                    .lock_port_blocking(AsynUser::default(), reads_three_times)
                    .unwrap();
            } else {
                let done = on_the_port(&handle, reads_three_times);
                done.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
            }
            assert!(creators.recv().unwrap().iter().all(is_made));
            let order = ["read", "create", "create", "read", "read"];
            assert_eq!(*calls.lock().unwrap(), order, "locked: {locked}");
        }
    }

    /// C's driver `lock()` is the lock `drvUserCreate` takes.
    #[test]
    fn a_creator_waits_for_the_driver_s_unlock() {
        let (handle, calls, _) = calling();
        let mut hold = handle.hold_driver_blocking::<Calling>().unwrap();
        let read = |driver: &mut Calling| driver.read_int32(&AsynUser::new(0)).unwrap();
        hold.run(read).unwrap();
        let created = creator_waits(&handle);
        hold.run(read).unwrap();
        assert_eq!(*calls.lock().unwrap(), ["read", "read"]);
        assert!(hold.unlocked(|| is_made(&created)));

        let created = creator_waits(&handle);
        hold.run(read).unwrap();
        drop(hold);
        assert!(is_made(&created));
        let order = ["read", "read", "create", "read", "create"];
        assert_eq!(*calls.lock().unwrap(), order);
    }

    /// C's plugin keeps the driver's lock from its sets to the callbacks
    /// (NDPluginDriver.cpp:332, :539).
    #[test]
    fn a_creator_waits_for_a_section_s_end_but_for_the_section_s_own() {
        let (handle, calls, _) = calling();
        let mut gate = handle.callbacks_gate();
        let section = gate
            .open(0, None, Vec::new(), SectionScope::default())
            .unwrap();
        read_in(&handle, &section, 0).unwrap();
        let created = creator_waits(&handle);
        {
            let _scope = section.scope().enter();
            let own = handle.drv_user_create_blocking(&DrvUserRequest::new("VAL", 0));
            assert_eq!(own.unwrap().reason, 0);
        }
        read_in(&handle, &section, 0).unwrap();
        assert_eq!(*calls.lock().unwrap(), ["read", "create", "read"]);
        section.end().unwrap();
        assert!(is_made(&created));
    }

    /// A driver that waited there for its own port would wait for itself.
    #[test]
    fn a_driver_call_that_creates_on_its_own_port_is_refused() {
        let (handle, calls, during) = calling();
        let (tx, created) = std::sync::mpsc::channel();
        let own = handle.clone();
        during.lock().unwrap().push(Box::new(move || {
            let _ = tx.send(own.drv_user_create_blocking(&DrvUserRequest::new("VAL", 0)));
        }));
        assert_eq!(handle.read_int32_blocking(0, 0).unwrap(), 1);
        assert!(!is_made(&created));
        assert_eq!(*calls.lock().unwrap(), ["read"]);
    }

    #[test]
    fn a_driver_call_that_panics_answers_the_creator_that_waits() {
        let (handle, _, during) = calling();
        let (tx, creators) = std::sync::mpsc::channel();
        let waits = handle.clone();
        during.lock().unwrap().push(Box::new(move || {
            let _ = tx.send(creator_waits(&waits));
            panic!("the driver panics");
        }));
        let _done = on_the_port(&handle, reads_three_times);
        assert!(is_made(&creators.recv().unwrap()));
        // The port goes with its thread.
        assert!(handle.read_int32_blocking(0, 0).is_err());
    }

    #[test]
    fn the_port_s_end_refuses_the_creator_that_waits() {
        let (tx, rx) = mpsc::unbounded_channel();
        let mut driver = TestDriver::new();
        driver.base.flags.can_block = true;
        // With no thread to put it down, the actor lies nowhere.
        let actor = PortActor::new(Box::new(driver), rx);
        let mut handle = PortHandle::new(
            tx,
            "handle_test".into(),
            Arc::new(InterruptManager::new()),
            actor.link(),
            Arc::new(TraceManager::new()),
        );
        handle.set_can_block(true);
        let created = creator_waits(&handle);
        drop(actor);
        assert!(!is_made(&created));
        assert!(!is_made(&creator(&handle)));
    }
}
