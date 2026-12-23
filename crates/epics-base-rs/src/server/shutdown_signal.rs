//! SIGTERM and SIGINT: the one place an IOC waits for them, and how the
//! process leaves on one.
//!
//! C installs no handler for either, so softIoc dies at the default
//! disposition and its parent sees it killed by the signal (status 143 or
//! 130). The port catches them so it can stop its servers and run the exit
//! callbacks, then re-raises at the default disposition, so the status is
//! C's. The exit callbacks running are the one difference from C left (user
//! decision 2026-10-17).
//!
//! One owner answers each signal: the [`Application`] while there is one, as
//! an [`IocApplication`] is from its beginning to its end, and otherwise the
//! server run alone ([`RunAlone`]). A SIGTERM drain, when configured, takes
//! SIGTERM from either through a [`TerminateClaim`]. A handler of tokio's stays
//! when its run has been dropped, so the signals such a run ended the process
//! by end it from then on, whenever none of these answers them.
//!
//! Each arrival is answered once. A process may answer one and go on, so
//! [`received`] is for a `main` that waits as long as its process runs. Whoever
//! begins to wait begins at what has been answered: an arrival that nobody has
//! answered is the next one's, whether an application's or a server's.
//!
//! [`IocApplication`]: crate::server::ioc_app::IocApplication

use crate::runtime::sync::Notify;
use crate::runtime::time::deadline_from_now;
use std::future::{Future, ready};
use std::sync::atomic::{AtomicI32, AtomicUsize, Ordering};
use std::sync::{LazyLock, Mutex, OnceLock, PoisonError};
use std::time::{Duration, Instant};
use tokio::sync::watch;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ShutdownSignal {
    Terminate,
    Interrupt,
}

impl ShutdownSignal {
    pub const BOTH: &[Self] = &[ShutdownSignal::Terminate, ShutdownSignal::Interrupt];

    /// The POSIX number, which is also what the exit status encodes.
    pub const fn number(self) -> i32 {
        match self {
            ShutdownSignal::Terminate => 15,
            ShutdownSignal::Interrupt => 2,
        }
    }

    /// This one, as a set.
    const fn alone(self) -> &'static [Self] {
        match self {
            ShutdownSignal::Terminate => &[ShutdownSignal::Terminate],
            ShutdownSignal::Interrupt => &[ShutdownSignal::Interrupt],
        }
    }

    fn from_number(n: i32) -> Option<Self> {
        match n {
            15 => Some(ShutdownSignal::Terminate),
            2 => Some(ShutdownSignal::Interrupt),
            _ => None,
        }
    }
}

/// The signal [`recv`] returned for, 0 before one arrives.
static RECEIVED: AtomicI32 = AtomicI32::new(0);

/// The shutdown signal this process has received, if any.
pub fn received() -> Option<ShutdownSignal> {
    ShutdownSignal::from_number(RECEIVED.load(Ordering::Acquire))
}

/// Whether this process has an [`Application`].
enum Held {
    No,
    Now,
    /// It has one, whose run is over or was told to stop by a signal.
    Ending,
}

impl Held {
    fn is_held(&self) -> bool {
        matches!(self, Held::Now | Held::Ending)
    }
}

/// How often SIGTERM and SIGINT had been answered when an [`Application`]
/// began.
type Before = [usize; 2];

static HELD: LazyLock<watch::Sender<Held>> = LazyLock::new(|| watch::Sender::new(Held::No));

/// The one application of this process, for as long as this is held: it
/// answers SIGTERM and SIGINT for every server in the process, with [`recv`]
/// and then [`exit_if_received`], and what else is the process's is its to end.
#[must_use = "dropped at once, it is no application"]
pub struct Application(Before);

impl Application {
    /// `None` while the process has one.
    pub fn begin() -> Option<Self> {
        let mut begun = None;
        HELD.send_if_modified(|held| {
            if !held.is_held() {
                let before = [ShutdownSignal::Terminate, ShutdownSignal::Interrupt]
                    .map(|sig| answered(sig).load(Ordering::Acquire));
                *held = Held::Now;
                begun = Some(Application(before));
            }
            begun.is_some()
        });
        begun
    }
}

/// Mark the process's [`Application`] as ending.
pub(crate) fn application_ends() {
    HELD.send_if_modified(|held| {
        let ends = matches!(held, Held::Now);
        if ends {
            *held = Held::Ending;
        }
        ends
    });
}

impl Drop for Application {
    fn drop(&mut self) {
        HELD.send_replace(Held::No);
    }
}

/// Whether an [`Application`] answers SIGTERM and SIGINT now, so that a server
/// must leave them to it.
pub fn application_owns() -> bool {
    HELD.borrow().is_held()
}

/// Wait while the process's [`Application`] is ending: who returns to `main`
/// meanwhile would cut its exit callbacks short.
pub(crate) async fn unless_application_ends() {
    let _ = HELD
        .subscribe()
        .wait_for(|held| !matches!(held, Held::Ending))
        .await;
}

/// The signal an application that began at `before` was given: one answered
/// since, or taken by a drain.
fn since([terminate, interrupt]: Before) -> Option<ShutdownSignal> {
    let more = |count: &AtomicUsize, before| count.load(Ordering::Acquire) > before;
    if more(answered(ShutdownSignal::Terminate), terminate) || more(&CLAIMED, terminate) {
        Some(ShutdownSignal::Terminate)
    } else if more(answered(ShutdownSignal::Interrupt), interrupt) {
        Some(ShutdownSignal::Interrupt)
    } else {
        None
    }
}

/// Give both signals their default action back, so that the next one ends the
/// process at once. One that is ignored stays so. Does nothing on a target
/// without POSIX signals.
pub fn restore_default_action() {
    #[cfg(all(unix, tokio_backend))]
    for sig in [ShutdownSignal::Terminate, ShutdownSignal::Interrupt] {
        let _own = super::key_signals::own_action(sig.number());
        // SAFETY: a query into a local, and a disposition that runs no code
        // of ours.
        unsafe {
            let mut now: libc::sigaction = std::mem::zeroed();
            if libc::sigaction(sig.number(), std::ptr::null(), &mut now) == 0
                && now.sa_sigaction != libc::SIG_IGN
            {
                libc::signal(sig.number(), libc::SIG_DFL);
            }
        }
    }
}

/// How many arrivals of a signal [`recv`] has returned for, its waits under way
/// together each counting the same one.
fn answered(sig: ShutdownSignal) -> &'static AtomicUsize {
    static TERMINATE: AtomicUsize = AtomicUsize::new(0);
    static INTERRUPT: AtomicUsize = AtomicUsize::new(0);
    match sig {
        ShutdownSignal::Terminate => &TERMINATE,
        ShutdownSignal::Interrupt => &INTERRUPT,
    }
}

static CLAIMS: AtomicUsize = AtomicUsize::new(0);
/// Which arrival of SIGTERM [`recv_claimed`] last returned for.
static CLAIMED: AtomicUsize = AtomicUsize::new(0);
/// Notified when the last claim is dropped.
static UNCLAIMED: Notify = Notify::const_new();

/// SIGTERM is a drain's while this is held: [`recv`] does not return for it,
/// and the holder waits with [`recv_claimed`] instead. Made on a tokio
/// runtime, it catches SIGTERM from here on, before the first wait.
pub struct TerminateClaim {
    /// [`answered`], of this claim's waits.
    answered: AtomicUsize,
}

impl TerminateClaim {
    pub fn new() -> Self {
        CLAIMS.fetch_add(1, Ordering::AcqRel);
        catch(ShutdownSignal::Terminate);
        TerminateClaim {
            answered: AtomicUsize::new(answered(ShutdownSignal::Terminate).load(Ordering::Acquire)),
        }
    }
}

impl Default for TerminateClaim {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for TerminateClaim {
    fn drop(&mut self) {
        if CLAIMS.fetch_sub(1, Ordering::AcqRel) == 1 {
            UNCLAIMED.notify_waiters();
        }
    }
}

/// On a tokio runtime, keep a `sig` that arrives from here on for [`recv`].
pub(crate) fn catch(sig: ShutdownSignal) {
    #[cfg(tokio_backend)]
    if tokio::runtime::Handle::try_current().is_ok() {
        caught::install(sig);
    }
    #[cfg(not(tokio_backend))]
    let _ = sig;
}

/// Wait while a [`TerminateClaim`] keeps `sig` from [`recv`].
async fn unclaimed(sig: ShutdownSignal) {
    loop {
        let freed = UNCLAIMED.notified();
        if sig != ShutdownSignal::Terminate || CLAIMS.load(Ordering::Acquire) == 0 {
            return;
        }
        freed.await;
    }
}

/// Wait for `sig`, then record it for [`received`]. A SIGTERM is not this
/// wait's while a [`TerminateClaim`] is held; one the claim leaves without
/// ending the process is.
///
/// A signal that arrives once it is caught ends the waits under way or, with
/// none, the next one, and no wait begun after that: each asks for one end. A
/// wait dropped before it returns leaves its signal to the next. Several that
/// arrive between two looks at them are one, as signals pending are.
///
/// Never returns on a build without a tokio reactor: `tokio::signal` panics
/// with none entered rather than reporting an error, and an `exec_backend`
/// IOC is polled on the park loop or a callback worker, neither of which
/// enters one. Such a build installs no handler, which is C's disposition.
///
/// Never returns, installing nothing, for a signal the process started with
/// ignored: a C IOC keeps the inherited `SIG_IGN`, which is how a background
/// job survives the terminal's SIGINT.
pub async fn recv(sig: ShutdownSignal) {
    let _answering = UnderWay::begin(sig.alone(), &[]);
    let before = answered(sig).load(Ordering::Acquire);
    caught::install(sig);
    answer(sig, before, ready(())).await;
}

/// Wait for the arrival of `sig` that follows the first `before`, for the
/// claims on it to go, and then for `turn`, in which one may be made.
async fn answer(sig: ShutdownSignal, before: usize, turn: impl Future<Output = ()>) {
    caught::arrived(sig, before).await;
    unclaimed(sig).await;
    turn.await;
    unclaimed(sig).await;
    take(sig, before);
}

/// Answer the arrival of `sig` that follows the first `before`.
fn take(sig: ShutdownSignal, before: usize) {
    answered(sig).fetch_max(before + 1, Ordering::AcqRel);
    RECEIVED.store(sig.number(), Ordering::Release);
}

/// [`recv`] for SIGTERM, for the holder of `claim`: one this returns for is
/// still [`recv`]'s and every other claim's.
pub async fn recv_claimed(claim: &TerminateClaim) {
    let before = claim.answered.load(Ordering::Acquire);
    caught::install(ShutdownSignal::Terminate);
    caught::arrived(ShutdownSignal::Terminate, before).await;
    claim.answered.fetch_max(before + 1, Ordering::AcqRel);
    CLAIMED.fetch_max(before + 1, Ordering::AcqRel);
    application_ends();
    RECEIVED.store(ShutdownSignal::Terminate.number(), Ordering::Release);
}

/// Who answers the signals while there is no [`Application`], by
/// [`ShutdownSignal`].
struct Runs {
    /// How many waits and runs under way answer each.
    answering: [usize; 2],
    /// How many there are that answer it, or leave it to nobody else than one
    /// that does.
    under_way: [usize; 2],
    /// Whether it ends the process when nobody answers it: set by the first
    /// run dropped that did both, for good.
    ends: [bool; 2],
    /// What the process ends by, and when, as the run that began it has gone.
    ending: Option<(ShutdownSignal, Instant)>,
}

static RUNS: LazyLock<watch::Sender<Runs>> = LazyLock::new(|| {
    watch::Sender::new(Runs {
        answering: [0; 2],
        under_way: [0; 2],
        ends: [false; 2],
        ending: None,
    })
});

/// One wait or run in [`RUNS`].
struct UnderWay {
    answers: &'static [ShutdownSignal],
    ends: &'static [ShutdownSignal],
}

impl UnderWay {
    fn begin(answers: &'static [ShutdownSignal], ends: &'static [ShutdownSignal]) -> Self {
        let this = UnderWay { answers, ends };
        this.count(|n| *n += 1);
        this
    }

    fn count(&self, count: impl Fn(&mut usize)) {
        RUNS.send_modify(|runs| {
            for &sig in ShutdownSignal::BOTH {
                if self.answers.contains(&sig) {
                    count(&mut runs.answering[sig as usize]);
                }
                if self.answers.contains(&sig) || self.ends.contains(&sig) {
                    count(&mut runs.under_way[sig as usize]);
                }
            }
        });
    }
}

impl Drop for UnderWay {
    fn drop(&mut self) {
        self.count(|n| *n -= 1);
        #[cfg(all(unix, tokio_backend))]
        nobodys::begin_if_owed(&RUNS.borrow());
    }
}

/// A server run alone, for as long as this is held: while there is no
/// [`Application`] it answers SIGTERM and SIGINT itself.
///
/// Dropped, it leaves the signals that have arrived to its caller, which may
/// have dropped it for one, unless [`Self::over`], [`Self::failed`] or
/// [`Self::ends_by`] says otherwise.
pub struct RunAlone {
    run: UnderWay,
    /// Whether it began with no [`Application`] there.
    began_alone: bool,
    leaves: Mutex<Leaves>,
}

/// What a [`RunAlone`] leaves behind.
enum Leaves {
    /// The signals that have arrived, to its caller.
    ToCaller,
    /// Those it has not answered, to the next that does.
    ToNext,
    /// The same, but none ends the process by this run.
    Failed,
    /// The end of the process by this signal, then.
    End(ShutdownSignal, Instant),
}

impl RunAlone {
    /// Of a server that answers `answers`. Those of `ends` that something else
    /// has caught and nobody answers end the process while it runs, and those
    /// in both once it has been dropped too.
    pub fn begin(answers: &'static [ShutdownSignal], ends: &'static [ShutdownSignal]) -> Self {
        RunAlone {
            run: UnderWay::begin(answers, ends),
            began_alone: !application_owns(),
            leaves: Mutex::new(Leaves::ToCaller),
        }
    }

    /// Catch what this answers from here on, before the first wait.
    pub fn catch(&self) {
        if !application_owns() {
            for &sig in self.run.answers {
                caught::install(sig);
            }
        }
    }

    /// [`recv`] of a signal this answers, or of one that ends the process and
    /// that nobody answers. A caller that waits for it in the same task, by any
    /// means, can drop this first.
    pub async fn signal(&self) -> ShutdownSignal {
        alone(|sig| async move {
            if self.run.answers.contains(&sig) {
                caught::install(sig);
                let before = answered(sig).load(Ordering::Acquire);
                answer(sig, before, callers_turn()).await;
            } else if self.run.ends.contains(&sig) {
                nobody_answers(sig, |runs| runs.answering[sig as usize] == 0).await;
            } else {
                std::future::pending().await
            }
        })
        .await
    }

    /// The process ends by `by` once `grace` has passed, even if this is
    /// dropped before that.
    pub fn ends_by(&self, by: ShutdownSignal, grace: Duration) {
        self.leave(Leaves::End(by, deadline_from_now(grace)));
    }

    /// Wait for the end of a drain that `by` began, `grace` from here. The
    /// caller has its turn as in [`Self::signal`].
    pub async fn drained(&self, by: ShutdownSignal, grace: Duration) {
        callers_turn().await;
        self.ends_by(by, grace);
        crate::runtime::task::sleep(grace).await;
    }

    /// The run was told to end, and none of the signals that have arrived is
    /// its caller's yet.
    pub fn over(&self) {
        self.leave(Leaves::ToNext);
    }

    /// The run failed: [`Self::over`], and the signals are the program's.
    pub fn failed(&self) {
        self.leave(Leaves::Failed);
    }

    fn leave(&self, leaves: Leaves) {
        *self.leaves.lock().unwrap_or_else(PoisonError::into_inner) = leaves;
    }

    /// [`exit_by`], off the calling task: the exit callbacks may need its
    /// runtime to run. Returns if they cannot.
    pub async fn exit_by(&self, by: ShutdownSignal) -> std::io::Error {
        self.ends_by(by, Duration::ZERO);
        #[cfg(unix)]
        match crate::runtime::task::spawn_blocking(move || exit_by(by)).await {
            Ok(never) => never,
            Err(e) => std::io::Error::other(format!("exit callbacks failed: {e}")),
        }
        #[cfg(not(unix))]
        std::future::pending().await
    }
}

impl Drop for RunAlone {
    fn drop(&mut self) {
        let leaves = self
            .leaves
            .get_mut()
            .unwrap_or_else(PoisonError::into_inner);
        if matches!(leaves, Leaves::Failed) {
            return;
        }
        if self.began_alone {
            RUNS.send_modify(|runs| {
                for &sig in self.run.answers {
                    runs.ends[sig as usize] |= self.run.ends.contains(&sig);
                }
            });
        }
        // Borrowed to the end: an application that begins meanwhile would take
        // what is answered here for its own.
        let held = HELD.borrow();
        if held.is_held() || matches!(leaves, Leaves::ToNext) {
            return;
        }
        #[cfg(all(unix, tokio_backend))]
        for &sig in ShutdownSignal::BOTH {
            if self.run.answers.contains(&sig) || self.run.ends.contains(&sig) {
                answered(sig).fetch_max(caught::arrivals(sig), Ordering::AcqRel);
            }
        }
        if let Leaves::End(by, at) = *leaves {
            RUNS.send_modify(|runs| runs.ending = Some((by, at)));
        }
    }
}

/// The turn of a caller that waits for a signal itself, beside a server's run,
/// and drops that run: tokio tells every listener of a signal before it fires
/// the next timer, and the yield lets the caller look.
async fn callers_turn() {
    #[cfg(tokio_backend)]
    tokio::time::sleep(Duration::from_millis(1)).await;
    crate::runtime::task::yield_now().await;
}

/// The first of both signals that `answer` returns for while there is no
/// [`Application`].
async fn alone<A: Future<Output = ()>>(answer: impl Fn(ShutdownSignal) -> A) -> ShutdownSignal {
    let mut held = HELD.subscribe();
    loop {
        // Its sender is a static.
        let _ = held.wait_for(|held| !held.is_held()).await;
        return tokio::select! {
            biased;
            _ = held.wait_for(Held::is_held) => continue,
            () = answer(ShutdownSignal::Terminate) => ShutdownSignal::Terminate,
            () = answer(ShutdownSignal::Interrupt) => ShutdownSignal::Interrupt,
        };
    }
}

/// Wait for an arrival of `sig` that is there while `nobody` answers it, and
/// answer that.
async fn nobody_answers(sig: ShutdownSignal, nobody: impl Fn(&Runs) -> bool) {
    let mut runs = RUNS.subscribe();
    loop {
        let before = answered(sig).load(Ordering::Acquire);
        caught::arrived(sig, before).await;
        let _ = runs.wait_for(&nobody).await;
        callers_turn().await;
        unclaimed(sig).await;
        if nobody(&RUNS.borrow()) && answered(sig).load(Ordering::Acquire) == before {
            return take(sig, before);
        }
    }
}

/// The process's own answer, on a thread and a runtime no server's end takes
/// along.
#[cfg(all(unix, tokio_backend))]
mod nobodys {
    use super::*;
    use crate::runtime::task::{MandatoryThread, StackSizeClass, ThreadPriority};
    use std::sync::Once;

    pub(super) static BEGUN: Once = Once::new();

    /// Once there is something it alone would answer.
    pub(super) fn begin_if_owed(runs: &Runs) {
        let its = |&sig: &ShutdownSignal| {
            runs.ends[sig as usize] && runs.under_way[sig as usize] == 0 && caught::is_caught(sig)
        };
        if runs.ending.is_none() && !ShutdownSignal::BOTH.iter().any(its) {
            return;
        }
        BEGUN.call_once(|| {
            let thread = MandatoryThread::new("signals", ThreadPriority::Low, StackSizeClass::Big);
            if thread.try_spawn(answer).is_err() {
                restore_default_action();
            }
        });
    }

    fn answer() {
        let Ok(runtime) = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
        else {
            return restore_default_action();
        };
        let _ = caught::LASTING.set(runtime.handle().clone());
        let by = runtime.block_on(async {
            let nobodys = alone(|sig| async move {
                nobody_answers(sig, |runs| {
                    runs.ends[sig as usize] && runs.under_way[sig as usize] == 0
                })
                .await
            });
            tokio::select! {
                by = ending() => by,
                by = nobodys => by,
            }
        });
        // Outside the runtime, which an exit callback could not block in.
        exit_by(by)
    }

    async fn ending() -> ShutdownSignal {
        let mut runs = RUNS.subscribe();
        // Its sender is a static.
        let _ = runs.wait_for(|runs| runs.ending.is_some()).await;
        let Some((by, at)) = runs.borrow().ending else {
            return std::future::pending().await;
        };
        tokio::time::sleep_until(at.into()).await;
        by
    }
}

/// The SIGTERM and SIGINT one [`IocApplication`] goes by: those not answered
/// when it begins, whoever else in the process answers them too.
///
/// [`IocApplication`]: crate::server::ioc_app::IocApplication
pub(crate) struct ApplicationSignals {
    before: Before,
    told: OnceLock<ShutdownSignal>,
}

impl ApplicationSignals {
    pub(crate) fn of(application: &Application) -> Self {
        ApplicationSignals {
            before: application.0,
            told: OnceLock::new(),
        }
    }

    /// [`recv`] for either signal, which installs nothing: one that nothing in
    /// this process catches ends it, as it ends a C IOC.
    pub(crate) async fn told(&self) -> ShutdownSignal {
        let [terminate, interrupt] = self.before;
        let sig = tokio::select! {
            biased;
            () = answer(ShutdownSignal::Interrupt, interrupt, ready(())) => ShutdownSignal::Interrupt,
            () = answer(ShutdownSignal::Terminate, terminate, ready(())) => ShutdownSignal::Terminate,
        };
        application_ends();
        *self.told.get_or_init(|| sig)
    }

    /// The signal the application ends by, once [`Self::told`] or a wait of
    /// its runner's has answered one or a drain has taken it. A claim that goes
    /// without ending the process leaves it to [`Self::told`].
    pub(crate) fn ends_by(&self) -> Option<ShutdownSignal> {
        self.told.get().copied().or_else(|| since(self.before))
    }
}

#[cfg(all(unix, tokio_backend))]
mod caught {
    use super::ShutdownSignal;
    use crate::runtime::sync::Notify;
    use std::future::Future;
    use std::pin::pin;
    use std::sync::{Arc, Mutex, MutexGuard, OnceLock, PoisonError};
    use std::task::{Context, Wake, Waker};
    use tokio::runtime::Handle;
    use tokio::signal::unix::{Signal, SignalKind, signal};

    /// What this process does with one signal.
    enum Catch {
        /// Nothing is installed; the disposition is the one it started with.
        Untouched,
        /// Started with `SIG_IGN`, and left so.
        Ignored,
        /// Caught, each arrival counted once.
        Installed {
            /// What the next look is at. It has not been looked at in vain:
            /// tokio may tell a stream that has of an arrival after others.
            fresh: Option<Signal>,
            /// The one last looked at in vain, for its waker, and for the next
            /// look when no fresh one could be opened.
            parked: Option<Signal>,
            arrivals: usize,
            /// Where it was installed, to open more there.
            runtime: Handle,
        },
    }

    static TERMINATE: Mutex<Catch> = Mutex::new(Catch::Untouched);
    static INTERRUPT: Mutex<Catch> = Mutex::new(Catch::Untouched);

    fn catch(sig: ShutdownSignal) -> MutexGuard<'static, Catch> {
        match sig {
            ShutdownSignal::Terminate => &TERMINATE,
            ShutdownSignal::Interrupt => &INTERRUPT,
        }
        .lock()
        .unwrap_or_else(PoisonError::into_inner)
    }

    fn open(sig: ShutdownSignal) -> std::io::Result<Signal> {
        let kind = match sig {
            ShutdownSignal::Terminate => SignalKind::terminate(),
            ShutdownSignal::Interrupt => SignalKind::interrupt(),
        };
        signal(kind)
    }

    /// The runtime that lasts as long as the process, once there is one.
    pub(super) static LASTING: OnceLock<Handle> = OnceLock::new();

    /// Catch `sig` from here on, unless the process started with it ignored.
    pub(super) fn install(sig: ShutdownSignal) {
        let mut state = catch(sig);
        if let Catch::Untouched = *state {
            let _own = crate::server::key_signals::own_action(sig.number());
            if super::disposition(sig.number()) == Some(libc::SIG_IGN) {
                *state = Catch::Ignored;
            } else if let Ok(stream) = open(sig).inspect_err(
                |e| tracing::warn!(error = %e, ?sig, "cannot install the signal handler"),
            ) {
                *state = Catch::Installed {
                    fresh: Some(stream),
                    parked: None,
                    arrivals: 0,
                    runtime: Handle::current(),
                };
                ARRIVED.notify_waiters();
            }
        }
    }

    pub(super) fn is_caught(sig: ShutdownSignal) -> bool {
        matches!(*catch(sig), Catch::Installed { .. })
    }

    /// Notified when a stream is there to look at, or may have an arrival to
    /// count.
    static ARRIVED: Notify = Notify::const_new();

    /// Wakes every wait: a stream keeps the waker of its last look only.
    struct WakeAll;

    impl Wake for WakeAll {
        fn wake(self: Arc<Self>) {
            ARRIVED.notify_waiters();
        }
    }

    /// How often `sig` has arrived since it was first caught, with every
    /// arrival any listener has been told of, and [`ARRIVED`] is notified when
    /// that goes up.
    pub(super) fn arrivals(sig: ShutdownSignal) -> usize {
        let mut state = catch(sig);
        let Catch::Installed {
            fresh,
            parked,
            arrivals,
            runtime,
        } = &mut *state
        else {
            return 0;
        };
        let waker = Waker::from(Arc::new(WakeAll));
        let mut look = Context::from_waker(&waker);
        loop {
            // Opened before the look, so that neither misses an arrival. After
            // a parked one, which may be behind it, it could.
            let next = fresh.as_ref().and_then(|_| {
                let _entered = LASTING.get().unwrap_or(runtime).enter();
                open(sig).ok()
            });
            let Some(mut stream) = fresh.take().or_else(|| parked.take()) else {
                return *arrivals;
            };
            // A task out of budget is told nothing has arrived.
            if pin!(tokio::task::unconstrained(stream.recv()))
                .poll(&mut look)
                .is_pending()
            {
                (*fresh, *parked) = (next, Some(stream));
                return *arrivals;
            }
            *fresh = Some(stream);
            *arrivals += 1;
        }
    }

    /// Return once `sig` has arrived more than `before` times since it was
    /// first caught, which this leaves to [`install`].
    pub(super) async fn arrived(sig: ShutdownSignal, before: usize) {
        loop {
            let more = ARRIVED.notified();
            if arrivals(sig) > before {
                return;
            }
            more.await;
        }
    }
}

/// `signo`'s handler, `SIG_DFL` or `SIG_IGN`; `None` if it cannot be read.
#[cfg(all(unix, not(epics_embedded_target)))]
fn disposition(signo: i32) -> Option<libc::sighandler_t> {
    // SAFETY: a query only (null new action) into a local.
    unsafe {
        let mut old: libc::sigaction = std::mem::zeroed();
        (libc::sigaction(signo, std::ptr::null(), &mut old) == 0).then_some(old.sa_sigaction)
    }
}

/// C `epicsSignalInstallSigHupIgnore` (`osi/os/posix/osdSignal.cpp`), which
/// `iocBuild` calls: an IOC outlives its terminal. A handler the program
/// installed stays.
pub(crate) fn ignore_hangup() {
    #[cfg(all(unix, not(epics_embedded_target)))]
    if disposition(libc::SIGHUP) == Some(libc::SIG_DFL) {
        // SAFETY: `SIG_IGN` runs no code of ours.
        unsafe { libc::signal(libc::SIGHUP, libc::SIG_IGN) };
    }
}

/// Ctrl-C alone, and each wait sees the ones after it began only.
#[cfg(all(not(unix), tokio_backend))]
mod caught {
    use super::ShutdownSignal;
    use tokio::sync::Semaphore;

    /// Closed once Ctrl-C is caught.
    static LEFT_ALONE: Semaphore = Semaphore::const_new(0);

    pub(super) fn install(sig: ShutdownSignal) {
        if sig == ShutdownSignal::Interrupt {
            LEFT_ALONE.close();
        }
    }

    pub(super) async fn arrived(sig: ShutdownSignal, _before: usize) {
        if sig == ShutdownSignal::Interrupt {
            let _ = LEFT_ALONE.acquire().await;
            if tokio::signal::ctrl_c().await.is_ok() {
                return;
            }
        }
        std::future::pending().await
    }
}

#[cfg(not(tokio_backend))]
mod caught {
    use super::ShutdownSignal;

    pub(super) fn install(_sig: ShutdownSignal) {}

    pub(super) async fn arrived(_sig: ShutdownSignal, _before: usize) {
        std::future::pending().await
    }
}

/// Leave the process as [`received`]'s signal would have, once the exit
/// callbacks have run; returns at once when no signal arrived, or on a
/// target without POSIX signals.
pub fn exit_if_received() {
    #[cfg(unix)]
    if let Some(sig) = received() {
        exit_by(sig);
    }
}

/// Run the exit callbacks, then end the process as `sig` does a C IOC.
#[cfg(unix)]
pub fn exit_by(sig: ShutdownSignal) -> ! {
    crate::runtime::exit::exit_by_signal(sig.number())
}

/// Each boundary of "a SIGTERM has one owner, and is kept for it": the signal
/// before the claim, between the claim and its first wait, and with a claim
/// that goes without serving it. And of "it ends the present wait or the next,
/// once": before a wait, between two, during several, and a second signal. And
/// of "whoever begins to wait begins at what has been answered": an application
/// after a signal answered or not, one whose signal its runner or a claim takes,
/// and a server run alone before, beside and after an application.
#[cfg(all(test, unix, tokio_backend))]
mod tests {
    use super::ShutdownSignal::Terminate;
    use super::*;
    use fact_budget::FACT_BUDGET;
    use std::future::Future;
    use std::pin::{Pin, pin};
    use std::task::Poll;

    /// One poll, as the runtime gives a wait it has just reached.
    async fn is_waiting(wait: &mut Pin<&mut impl Future<Output = ()>>) -> bool {
        std::future::poll_fn(|cx| Poll::Ready(wait.as_mut().poll(cx).is_pending())).await
    }

    async fn ends(wait: impl Future<Output = ()>, whose: &str) {
        tokio::time::timeout(FACT_BUDGET, wait)
            .await
            .unwrap_or_else(|_| panic!("the SIGTERM never reached {whose}"));
        assert_eq!(received(), Some(Terminate));
    }

    fn sigterm() {
        // SAFETY: a signal this process catches, on this thread: it has been
        // when this returns.
        assert_eq!(unsafe { libc::raise(libc::SIGTERM) }, 0);
    }

    /// A server run alone that catches both and ends nothing.
    fn server() -> RunAlone {
        RunAlone::begin(ShutdownSignal::BOTH, &[])
    }

    /// Returns once a SIGTERM raised before the call has been handed out.
    async fn delivered() {
        use tokio::signal::unix::{SignalKind, signal};
        // Of several signals tokio hands out the lowest number first.
        let mut later = signal(SignalKind::window_change()).unwrap();
        // SAFETY: as in `sigterm`.
        assert_eq!(unsafe { libc::raise(libc::SIGWINCH) }, 0);
        later.recv().await;
    }

    #[epics_macros_rs::epics_test]
    async fn a_sigterm_after_the_claim_waits_for_its_first_wait() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let mut application = pin!(recv(Terminate));
        assert!(is_waiting(&mut application).await);
        let claim = TerminateClaim::new();
        sigterm();
        delivered().await;
        assert!(is_waiting(&mut application).await, "the claim's, not ours");
        ends(recv_claimed(&claim), "the claim").await;
        assert!(
            is_waiting(&mut application).await,
            "the claim is still held"
        );
        drop(claim);
        ends(application, "the application").await;
    }

    #[epics_macros_rs::epics_test]
    async fn a_claim_alone_catches_sigterm_before_its_first_wait() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let claim = TerminateClaim::new();
        sigterm();
        delivered().await;
        ends(recv_claimed(&claim), "the claim").await;
    }

    #[epics_macros_rs::epics_test]
    async fn a_sigterm_nobody_answered_yet_is_a_new_claims() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let mut application = pin!(recv(Terminate));
        assert!(is_waiting(&mut application).await);
        sigterm();
        delivered().await;
        let claim = TerminateClaim::new();
        assert!(is_waiting(&mut application).await, "the claim is held");
        ends(recv_claimed(&claim), "the claim").await;
    }

    #[epics_macros_rs::epics_test]
    async fn a_claim_dropped_unserved_leaves_the_sigterm_to_the_application() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let claim = TerminateClaim::new();
        sigterm();
        delivered().await;
        drop(claim);
        // The first wait comes after the claim has gone: a script's server
        // may end before the application waits at all.
        ends(recv(Terminate), "the application").await;
    }

    /// Two servers' drains: the last claim's end is the one that counts.
    #[epics_macros_rs::epics_test]
    async fn the_application_waits_for_every_claim() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let claims = [TerminateClaim::new(), TerminateClaim::new()];
        let mut application = pin!(recv(Terminate));
        sigterm();
        for claim in claims {
            assert!(is_waiting(&mut application).await, "a claim is held");
            ends(recv_claimed(&claim), "the claim").await;
        }
        ends(application, "the application").await;
    }

    #[epics_macros_rs::epics_test]
    async fn a_wait_dropped_leaves_the_sigterm_to_the_next() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        assert!(is_waiting(&mut pin!(recv(Terminate))).await);
        sigterm();
        delivered().await;
        {
            let _claim = TerminateClaim::new();
            // This one has seen the signal when it is dropped.
            assert!(is_waiting(&mut pin!(recv(Terminate))).await);
        }
        ends(recv(Terminate), "the next wait").await;
    }

    #[epics_macros_rs::epics_test]
    async fn a_sigterm_ends_the_waits_under_way_and_none_begun_after() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (mut first, mut second) = (pin!(recv(Terminate)), pin!(recv(Terminate)));
        assert!(is_waiting(&mut first).await && is_waiting(&mut second).await);
        sigterm();
        delivered().await;
        ends(first, "the first wait").await;
        let mut third = pin!(recv(Terminate));
        assert!(is_waiting(&mut third).await, "answered already");
        ends(second, "the second wait").await;
        assert!(is_waiting(&mut third).await, "answered already");
        sigterm();
        ends(third, "the third wait").await;
        assert!(is_waiting(&mut pin!(recv(Terminate))).await);
    }

    /// The second arrives before every wait of the first has returned.
    #[epics_macros_rs::epics_test]
    async fn a_second_sigterm_is_the_next_waits() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (mut first, mut second) = (pin!(recv(Terminate)), pin!(recv(Terminate)));
        assert!(is_waiting(&mut first).await && is_waiting(&mut second).await);
        sigterm();
        delivered().await;
        ends(first, "the first wait").await;
        sigterm();
        delivered().await;
        ends(second, "the second wait").await;
        ends(recv(Terminate), "the next wait").await;
        assert!(is_waiting(&mut pin!(recv(Terminate))).await);
    }

    #[epics_macros_rs::epics_test]
    async fn a_claims_next_wait_is_for_a_second_sigterm() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let claim = TerminateClaim::new();
        sigterm();
        ends(recv_claimed(&claim), "the claim").await;
        let mut again = pin!(recv_claimed(&claim));
        assert!(is_waiting(&mut again).await, "answered already");
        sigterm();
        ends(again, "the claim's second wait").await;
    }

    #[epics_macros_rs::epics_test]
    async fn a_sigterm_is_seen_by_a_task_out_of_budget() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let mut wait = pin!(recv(Terminate));
        assert!(is_waiting(&mut wait).await);
        sigterm();
        delivered().await;
        while !is_waiting(&mut pin!(tokio::task::consume_budget())).await {}
        assert!(!is_waiting(&mut wait).await, "looked at without a budget");
    }

    #[epics_macros_rs::epics_test]
    async fn an_application_ends_by_the_first_sigterm_nobody_has_answered() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        catch(Terminate);
        for answered in [true, false] {
            sigterm();
            delivered().await;
            if answered {
                ends(recv(Terminate), "a server's wait").await;
            }
            let application = Application::begin().unwrap();
            let signals = ApplicationSignals::of(&application);
            let mut told = pin!(async { _ = signals.told().await });
            assert_eq!(signals.ends_by(), None, "nobody has looked");
            assert_eq!(is_waiting(&mut told).await, answered);
            if answered {
                assert_eq!(signals.ends_by(), None, "the server's");
                sigterm();
                ends(told, "the application").await;
            }
            assert_eq!(signals.ends_by(), Some(Terminate));
            assert!(is_waiting(&mut pin!(recv(Terminate))).await, "answered");
        }
    }

    #[epics_macros_rs::epics_test]
    async fn an_application_ends_by_the_sigterm_a_claim_takes_from_it() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        for before_it in [true, false] {
            let claim = TerminateClaim::new();
            if before_it {
                sigterm();
                delivered().await;
            }
            let application = Application::begin().unwrap();
            let signals = ApplicationSignals::of(&application);
            let mut told = pin!(async { _ = signals.told().await });
            if !before_it {
                sigterm();
                delivered().await;
            }
            assert!(is_waiting(&mut told).await, "the claim is held");
            assert_eq!(signals.ends_by(), None, "nobody has taken it");
            ends(recv_claimed(&claim), "the claim").await;
            assert_eq!(signals.ends_by(), Some(Terminate));
            assert!(is_waiting(&mut told).await, "the claim is held");
            drop(claim);
            ends(told, "the application").await;
        }
    }

    #[epics_macros_rs::epics_test]
    async fn an_application_ends_by_the_signal_its_runner_waits_for() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        for sig in [Terminate, ShutdownSignal::Interrupt] {
            catch(sig);
            let application = Application::begin().unwrap();
            let signals = ApplicationSignals::of(&application);
            // SAFETY: as in `sigterm`.
            assert_eq!(unsafe { libc::raise(sig.number()) }, 0);
            assert!(tokio::time::timeout(FACT_BUDGET, recv(sig)).await.is_ok());
            assert_eq!(signals.ends_by(), Some(sig));
        }
    }

    #[epics_macros_rs::epics_test]
    async fn a_process_has_one_application_at_a_time() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        for _ in 0..2 {
            assert!(!application_owns());
            let application = Application::begin().unwrap();
            assert!(Application::begin().is_none() && application_owns());
            drop(application);
        }
        let panics = std::panic::catch_unwind(|| {
            let _application = Application::begin().unwrap();
            panic!("as a runner may");
        });
        assert!(panics.is_err() && !application_owns());
    }

    #[epics_macros_rs::epics_test]
    async fn a_server_alone_leaves_the_sigterm_to_an_application_there_is() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let alone = server();
        let mut server = pin!(async { assert_eq!(alone.signal().await, Terminate) });
        assert!(is_waiting(&mut server).await);
        assert_ne!(disposition(libc::SIGTERM), Some(libc::SIG_DFL));
        let application = Application::begin().unwrap();
        sigterm();
        delivered().await;
        assert!(is_waiting(&mut server).await, "the application's");
        let signals = ApplicationSignals::of(&application);
        ends(async { _ = signals.told().await }, "the application").await;
        assert!(is_waiting(&mut server).await, "the application's");
        drop(application);
        assert!(is_waiting(&mut server).await, "answered already");
        sigterm();
        ends(server, "the server").await;
    }

    #[epics_macros_rs::epics_test]
    async fn a_sigterm_an_application_left_ends_the_server_alone_after_it() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let alone = RunAlone::begin(&[], ShutdownSignal::BOTH);
        let mut server = pin!(async { assert_eq!(alone.signal().await, Terminate) });
        assert!(is_waiting(&mut server).await);
        let application = Application::begin().unwrap();
        assert!(is_waiting(&mut server).await);
        assert_eq!(disposition(libc::SIGTERM), Some(libc::SIG_DFL));
        catch(Terminate);
        sigterm();
        delivered().await;
        assert!(is_waiting(&mut server).await, "the application's");
        drop(application);
        ends(server, "the server").await;
    }

    #[epics_macros_rs::epics_test]
    async fn a_caller_that_waits_beside_a_server_alone_takes_its_signal() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use tokio::signal::unix::{SignalKind, signal};
        let mut own = signal(SignalKind::terminate()).unwrap();
        {
            let alone = server();
            let mut server = pin!(async { _ = alone.signal().await });
            assert!(is_waiting(&mut server).await);
            sigterm();
            tokio::select! {
                biased;
                () = server => unreachable!("the server took it"),
                _ = own.recv() => {}
            }
        }
        assert!(is_waiting(&mut pin!(recv(Terminate))).await, "the caller's");
    }

    /// The count is not behind any listener's, whenever that is told.
    #[epics_macros_rs::epics_test]
    async fn an_arrival_any_listener_has_been_told_of_is_counted() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use tokio::signal::unix::{SignalKind, signal};
        struct Look(AtomicUsize);
        impl std::task::Wake for Look {
            fn wake(self: std::sync::Arc<Self>) {
                self.0
                    .fetch_min(caught::arrivals(Terminate), Ordering::AcqRel);
            }
        }
        catch(Terminate);
        let mut others: Vec<_> = (0..64)
            .map(|_| signal(SignalKind::terminate()).unwrap())
            .collect();
        for arrival in 1..=8 {
            assert_eq!(caught::arrivals(Terminate), arrival - 1);
            let least = std::sync::Arc::new(Look(AtomicUsize::new(usize::MAX)));
            let waker = least.clone().into();
            for other in &mut others {
                let mut told = pin!(tokio::task::unconstrained(other.recv()));
                let mut cx = std::task::Context::from_waker(&waker);
                assert!(told.as_mut().poll(&mut cx).is_pending());
            }
            sigterm();
            delivered().await;
            assert_eq!(least.0.load(Ordering::Acquire), arrival);
            for other in &mut others {
                other.recv().await;
            }
        }
    }

    #[epics_macros_rs::epics_test]
    async fn a_server_that_ended_by_itself_leaves_the_sigterm_to_the_next() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let alone = server();
        alone.catch();
        sigterm();
        delivered().await;
        alone.over();
        drop(alone);
        ends(recv(Terminate), "the next wait").await;
    }

    /// The process answers what a run dropped alone answered and ended it by,
    /// and nothing else.
    #[epics_macros_rs::epics_test]
    async fn the_process_answers_after_a_run_dropped_alone_only() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let ours = || RunAlone::begin(ShutdownSignal::BOTH, ShutdownSignal::BOTH);
        let begun = || nobodys::BEGUN.is_completed();
        let application = Application::begin().unwrap();
        let under_it = ours();
        drop(application);
        under_it.catch();
        drop(under_it);
        assert!(!begun(), "an application was there first");
        assert!(is_waiting(&mut pin!(recv(Terminate))).await);
        drop(server());
        drop(RunAlone::begin(&[ShutdownSignal::Interrupt], &[Terminate]));
        assert!(!begun(), "none that ends the process by what it answers");
        let failed = ours();
        failed.catch();
        failed.failed();
        drop(failed);
        assert!(!begun(), "it failed");
        let (first, last) = (ours(), ours());
        first.over();
        drop(first);
        assert!(!begun(), "another is under way");
        drop(last);
        assert!(begun());
    }

    #[epics_macros_rs::epics_test]
    async fn nothing_answers_a_signal_nobody_caught() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        drop(RunAlone::begin(ShutdownSignal::BOTH, ShutdownSignal::BOTH));
        assert!(!nobodys::BEGUN.is_completed());
        assert_eq!(disposition(libc::SIGTERM), Some(libc::SIG_DFL));
    }

    /// One that ends the process by a signal, and leaves it to nobody but one
    /// that answers it.
    #[epics_macros_rs::epics_test]
    async fn a_server_that_catches_nothing_leaves_the_sigterm_to_one_that_does() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (alone, other) = (RunAlone::begin(&[], &[Terminate]), server());
        let mut server = pin!(async { _ = alone.signal().await });
        assert!(is_waiting(&mut server).await);
        other.catch();
        sigterm();
        delivered().await;
        assert!(is_waiting(&mut server).await);
        callers_turn().await;
        assert!(is_waiting(&mut server).await, "the other's");
        ends(async { _ = other.signal().await }, "the other").await;
        drop(other);
        callers_turn().await;
        assert!(is_waiting(&mut server).await, "answered already");
        sigterm();
        ends(server, "the server").await;
    }

    #[epics_macros_rs::epics_test]
    async fn the_callers_turn_comes_after_a_claim_and_leaves_the_sigterm_to_a_new_one() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let first = TerminateClaim::new();
        sigterm();
        recv_claimed(&first).await;
        let (made, mut making) = tokio::sync::oneshot::channel();
        let turn = async { assert!(made.send(TerminateClaim::new()).is_ok()) };
        let mut server = pin!(answer(Terminate, 0, turn));
        assert!(is_waiting(&mut server).await);
        assert!(making.try_recv().is_err(), "a turn while the drain has it");
        drop(first);
        assert!(is_waiting(&mut server).await, "the new claim's");
        let second = making.await.unwrap();
        ends(recv_claimed(&second), "the new claim").await;
        assert!(is_waiting(&mut server).await, "the new claim's");
        drop(second);
        ends(server, "the server").await;
    }

    #[epics_macros_rs::epics_test]
    async fn an_application_catches_nothing_by_waiting() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let application = Application::begin().unwrap();
        let signals = ApplicationSignals::of(&application);
        let mut told = pin!(async { _ = signals.told().await });
        assert!(is_waiting(&mut told).await);
        assert_eq!(disposition(libc::SIGTERM), Some(libc::SIG_DFL));
        let sigterm_once_caught = async {
            catch(Terminate);
            sigterm();
        };
        tokio::join!(ends(told, "the application"), sigterm_once_caught);
    }

    #[epics_macros_rs::epics_test]
    async fn a_claim_leaves_an_inherited_sig_ign() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        // SAFETY: `SIG_IGN` runs no code of ours.
        unsafe { libc::signal(libc::SIGTERM, libc::SIG_IGN) };
        let claim = TerminateClaim::new();
        sigterm();
        delivered().await;
        assert!(is_waiting(&mut pin!(recv_claimed(&claim))).await);
        assert_eq!(disposition(libc::SIGTERM), Some(libc::SIG_IGN));
    }
}
