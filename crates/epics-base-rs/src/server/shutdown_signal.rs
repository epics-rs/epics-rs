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
//! SIGTERM from either through a [`TerminateClaim`]. A run answers when it is
//! polled, and a caller that waits for the signal beside it can drop it before
//! it ends anything; for one that is held and not polled, a task of its own ends
//! the process, [`TAKES_UP`] after the signal. A handler of tokio's stays
//! when its run has gone, so the signals such a run ended the process by end it
//! from then on whenever none of these answers them, for as long as the runtime
//! lives that the run was on.
//!
//! What waits here for a signal is on `own_runtime`: a device call that does
//! not return may hold every worker of the program's. Once the way out has
//! taken [`exit::CALL_LIMIT`], the signal after the first has its default
//! action, as in C.
//!
//! Each arrival is answered once. A process may answer one and go on, so
//! [`received`] is for a `main` that waits as long as its process runs. Whoever
//! begins to wait begins at what has been answered: an arrival that nobody has
//! answered is the next one's, whether an application's or a server's.
//!
//! [`IocApplication`]: crate::server::ioc_app::IocApplication

use crate::runtime::exit;
use crate::runtime::sync::{Notify, oneshot};
#[cfg(all(unix, tokio_backend))]
use crate::runtime::task::own_runtime;
use crate::runtime::task::{Reactor, sleep, sleep_background};
use crate::runtime::time::{deadline_after, deadline_from_now};
use std::convert::Infallible;
use std::future::{Future, pending, ready};
use std::sync::atomic::{AtomicI32, AtomicUsize, Ordering};
use std::sync::{Arc, LazyLock, OnceLock};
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
    /// The same, and the run's caller has its turn, the last before the end.
    CallersTurn,
}

impl Held {
    fn is_held(&self) -> bool {
        !matches!(self, Held::No)
    }

    fn is_ending(&self) -> bool {
        matches!(self, Held::Ending | Held::CallersTurn)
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
        HELD.send_modify(|held| {
            if matches!(held, Held::CallersTurn) {
                // Its caller has dropped the run for them.
                arrived_are_answered(ShutdownSignal::BOTH);
            }
            *held = Held::No;
        });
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
    let _ = HELD.subscribe().wait_for(|held| !held.is_ending()).await;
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
        let _own = crate::runtime::key_signals::own_action(sig.number());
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
        if !is_claimed(sig) {
            return;
        }
        freed.await;
    }
}

fn is_claimed(sig: ShutdownSignal) -> bool {
    sig == ShutdownSignal::Terminate && CLAIMS.load(Ordering::Acquire) != 0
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

fn arrived_are_answered(signals: &[ShutdownSignal]) {
    #[cfg(all(unix, tokio_backend))]
    for &sig in signals {
        answered(sig).fetch_max(caught::arrivals_so_far(sig), Ordering::AcqRel);
    }
    #[cfg(not(all(unix, tokio_backend)))]
    let _ = signals;
}

/// A listener of the program's own has taken the signals that have arrived,
/// unless there is an [`Application`], whose they are. A run it still holds
/// ends the process all the same, [`TAKES_UP`] after the signal.
pub fn taken_by_the_program() {
    // Borrowed to the end, as in `RunAlone::drop`.
    let held = HELD.borrow();
    if !held.is_held() {
        arrived_are_answered(ShutdownSignal::BOTH);
    }
}

/// [`recv`] for SIGTERM, for the holder of `claim`: one this returns for is
/// still [`recv`]'s and every other claim's.
pub async fn recv_claimed(claim: &TerminateClaim) {
    let before = claim.answered.load(Ordering::Acquire);
    caught::install(ShutdownSignal::Terminate);
    caught::arrived(ShutdownSignal::Terminate, before).await;
    claim.answered.fetch_max(before + 1, Ordering::AcqRel);
    take_claimed(before);
}

/// Give a drain the arrival of SIGTERM that follows the first `before`.
fn take_claimed(before: usize) {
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
}

static RUNS: LazyLock<watch::Sender<Runs>> = LazyLock::new(|| {
    watch::Sender::new(Runs {
        answering: [0; 2],
        under_way: [0; 2],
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
    }
}

/// How long a run may take to take up what it is told. Whether a caller that
/// holds one without polling it is busy or is done with it shows in no state.
/// Longer than the turn of a caller on a loaded machine, and short enough that
/// the exit callbacks may wait as long again within the 10 s that
/// `docker stop` gives.
pub const TAKES_UP: Duration = Duration::from_secs(3);

/// Signals this close together are one request: `timeout` signals its child
/// and then the child's group. `turn` has it for another reason, as a bound.
pub const ONE_REQUEST: Duration = Duration::from_secs(1);

/// A server run alone, for as long as this is held: while there is no
/// [`Application`] it answers SIGTERM and SIGINT itself.
///
/// Dropped, it leaves the signals that have arrived to its caller, which may
/// have dropped it for one, unless [`Self::over`] says otherwise or the end of
/// the process has begun. A caller that waits for a signal itself is in time to
/// drop it if it waits in the task that polls [`Self::signal`], no poll there
/// takes [`TAKES_UP`], and within [`ONE_REQUEST`] of the signal the thread that
/// tells of it is free and the caller comes to its wait: with a queue that is
/// never empty ahead of the wait, a `select!` that is `biased` never does.
pub struct RunAlone {
    run: Arc<Run>,
    _under_way: UnderWay,
    claim: Option<TerminateClaim>,
}

/// What a [`RunAlone`] and the task that watches it go by.
struct Run {
    answers: &'static [ShutdownSignal],
    ends: &'static [ShutdownSignal],
    /// Whether it began with no [`Application`] there.
    began_alone: bool,
    drain: Option<Drain>,
    state: watch::Sender<State>,
}

struct State {
    leaves: Leaves,
    /// Whether the [`RunAlone`] has been dropped.
    gone: bool,
}

/// What a run leaves behind.
#[derive(Clone, Copy)]
enum Leaves {
    /// The signals that have arrived, to its caller.
    ToCaller,
    /// Those it has not answered, to the next that does.
    ToNext,
    /// The end of the process by this signal, then.
    End(ShutdownSignal, Instant),
}

/// See [`RunAlone::begin_draining`].
struct Drain {
    /// [`answered`], when it was configured.
    before: usize,
    grace: Duration,
    begins: Box<dyn Fn() + Send + Sync>,
}

impl RunAlone {
    /// Of a server that answers `answers`. Those of `ends` that something else
    /// has caught and nobody answers end the process while it runs. Those in
    /// both do so as long as the runtime lives that this is called on: after
    /// the run, and [`TAKES_UP`] after the signal when the run is still there.
    pub fn begin(answers: &'static [ShutdownSignal], ends: &'static [ShutdownSignal]) -> Self {
        Self::of(answers, ends, None)
    }

    /// Of a server that answers `signals` and ends the process by them, but by
    /// SIGTERM, under an [`Application`] too, `grace` after it: `begins` is
    /// called once, when the drain begins.
    pub fn begin_draining(
        signals: &'static [ShutdownSignal],
        grace: Duration,
        begins: impl Fn() + Send + Sync + 'static,
    ) -> Self {
        let claim = TerminateClaim::new();
        let drain = Drain {
            before: claim.answered.load(Ordering::Acquire),
            grace,
            begins: Box::new(begins),
        };
        Self::of(signals, signals, Some((claim, drain)))
    }

    fn of(
        answers: &'static [ShutdownSignal],
        ends: &'static [ShutdownSignal],
        drain: Option<(TerminateClaim, Drain)>,
    ) -> Self {
        let _under_way = UnderWay::begin(answers, ends);
        let (claim, drain) = drain.unzip();
        let run = Arc::new(Run {
            answers,
            ends,
            began_alone: !application_owns(),
            drain,
            state: watch::Sender::new(State {
                leaves: Leaves::ToCaller,
                gone: false,
            }),
        });
        // Elsewhere nothing is caught that would need an answer.
        if cfg!(all(unix, tokio_backend))
            && (!ends.is_empty() || run.drain.is_some())
            && let Some(reactor) = Reactor::current()
        {
            // Goes with its runtime, or when the watch does.
            let (mut there, gone) = oneshot::channel();
            reactor.spawn(async move { there.closed().await });
            spawn_beside(run.clone().watch(gone));
        }
        RunAlone {
            run,
            _under_way,
            claim,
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
    /// that nobody answers, or the end of the drain.
    pub async fn signal(&self) -> ShutdownSignal {
        let run = &*self.run;
        let drained = async {
            let (Some(claim), Some(drain)) = (&self.claim, &run.drain) else {
                return pending().await;
            };
            recv_claimed(claim).await;
            let at = deadline_from_now(drain.grace);
            callers_turn(ShutdownSignal::Terminate).await;
            run.begin_drain(drain, at);
            let by = run.end(Duration::ZERO).await;
            tracing::info!("drain grace expired; exiting");
            by
        };
        let signalled = first_while(false, |sig| async move {
            if run.answers.contains(&sig) {
                caught::install(sig);
                let before = answered(sig).load(Ordering::Acquire);
                answer(sig, before, callers_turn(sig)).await;
            } else if run.ends.contains(&sig) {
                nobody_answers(sig, |runs| runs.answering[sig as usize] == 0, CALLERS_TURN).await;
            } else {
                pending().await
            }
        });
        tokio::select! {
            by = drained => by,
            by = signalled => by,
        }
    }

    /// The run ends the process by `by` from here on, dropped before it has or
    /// held too.
    pub fn ends_by(&self, by: ShutdownSignal) {
        self.leave(Leaves::End(by, Instant::now()));
    }

    /// The run has ended by itself or was told to, and none of the signals that
    /// have arrived is its caller's yet.
    pub fn over(&self) {
        self.leave(Leaves::ToNext);
    }

    fn leave(&self, leaves: Leaves) {
        self.run.state.send_modify(|state| state.leaves = leaves);
    }

    /// [`exit_by`], off the calling task: the exit callbacks may need its
    /// runtime to run. Returns if they cannot.
    pub async fn exit_by(&self, by: ShutdownSignal) -> std::io::Error {
        self.ends_by(by);
        exit_off_task(by).await
    }
}

impl Drop for RunAlone {
    fn drop(&mut self) {
        // Borrowed to the end: an application that begins meanwhile would take
        // what is answered here for its own.
        let held = HELD.borrow();
        self.run.state.send_modify(|state| {
            if held.is_held() {
                state.leaves = Leaves::ToNext;
            }
            if !matches!(state.leaves, Leaves::ToNext) {
                arrived_are_answered(self.run.answers);
                arrived_are_answered(self.run.ends);
            }
            state.gone = true;
        });
    }
}

impl Run {
    /// End the process when the run does not, while it is there and after it,
    /// until its runtime has `gone`.
    async fn watch(self: Arc<Self>, gone: oneshot::Receiver<Infallible>) {
        let by = tokio::select! {
            biased;
            _ = gone => None,
            by = self.not_ended() => by,
        };
        if let Some(by) = by {
            exit_off_task(by).await;
        }
    }

    /// Wait for a signal that ends the process and that the run does not end
    /// it by. `None` when it has left none to.
    async fn not_ended(&self) -> Option<ShutdownSignal> {
        let mut state = self.state.subscribe();
        let there = tokio::select! {
            biased;
            _ = state.wait_for(|state| state.gone) => None,
            by = self.end(TAKES_UP) => Some(by),
            by = first_while(false, |sig| self.not_taken_up(sig)) => Some(by),
            never = self.drain_not_taken_up() => match never {},
        };
        if there.is_some() {
            return there;
        }
        let ends = matches!(state.borrow().leaves, Leaves::End(..));
        if !ends && !ShutdownSignal::BOTH.iter().any(|&sig| self.outlives(sig)) {
            return None;
        }
        Some(tokio::select! {
            by = self.end(Duration::ZERO) => by,
            by = first_while(false, |sig| self.left(sig)) => by,
        })
    }

    /// Wait until the end of the process that the run has begun is `late`.
    async fn end(&self, late: Duration) -> ShutdownSignal {
        let mut state = self.state.subscribe();
        loop {
            let leaves = state.borrow_and_update().leaves;
            let end = async {
                let Leaves::End(by, at) = leaves else {
                    return pending().await;
                };
                let at = deadline_after(at, late);
                crate::runtime::task::sleep(at.saturating_duration_since(Instant::now())).await;
                by
            };
            tokio::select! {
                biased;
                Ok(()) = state.changed() => {}
                by = end => return by,
            }
        }
    }

    /// Whether `sig` ends the process whether the run takes it up or not.
    fn is_its_end(&self, sig: ShutdownSignal) -> bool {
        self.answers.contains(&sig) && self.ends.contains(&sig)
    }

    /// Whether it does after the run too.
    fn outlives(&self, sig: ShutdownSignal) -> bool {
        self.began_alone && self.is_its_end(sig)
    }

    /// Wait for a `sig` that the run, which is there, does not take up.
    async fn not_taken_up(&self, sig: ShutdownSignal) {
        if !self.is_its_end(sig) {
            pending::<()>().await;
        }
        let before = answered(sig).load(Ordering::Acquire);
        answer(sig, before, turn(sig, TAKES_UP, &OnceLock::new(), sleep)).await;
    }

    /// Wait for a `sig` after the run that nobody else answers, or that those
    /// who should do not.
    async fn left(&self, sig: ShutdownSignal) {
        if !self.outlives(sig) {
            pending::<()>().await;
        }
        tokio::select! {
            () = nobody_answers(sig, |runs| runs.under_way[sig as usize] == 0, CALLERS_TURN) => {}
            () = nobody_answers(sig, |_| true, TAKES_UP) => {}
        }
    }

    /// Begin the drain if the run does not.
    async fn drain_not_taken_up(&self) -> Infallible {
        if let Some(drain) = &self.drain {
            caught::arrived(ShutdownSignal::Terminate, drain.before).await;
            let at = deadline_from_now(drain.grace);
            turn(ShutdownSignal::Terminate, TAKES_UP, &OnceLock::new(), sleep).await;
            if self.begin_drain(drain, at) {
                take_claimed(drain.before);
            }
        }
        pending().await
    }

    /// Have `drain` end the process `at` that time, unless it or another end
    /// has begun.
    fn begin_drain(&self, drain: &Drain, at: Instant) -> bool {
        let begins = self.state.send_if_modified(|state| {
            let begins = matches!(state.leaves, Leaves::ToCaller);
            if begins {
                state.leaves = Leaves::End(ShutdownSignal::Terminate, at);
            }
            begins
        });
        if begins {
            let grace_secs = drain.grace.as_secs();
            tracing::info!(grace_secs, "SIGTERM received; entering drain mode");
            (drain.begins)();
        }
        begins
    }
}

async fn exit_off_task(by: ShutdownSignal) -> std::io::Error {
    #[cfg(unix)]
    match crate::runtime::task::spawn_blocking(move || exit_by(by)).await {
        Ok(never) => never,
        Err(e) => std::io::Error::other(format!("exit callbacks failed: {e}")),
    }
    #[cfg(not(unix))]
    {
        let _ = by;
        std::future::pending().await
    }
}

/// Where a wait for a signal goes on beside the program's calls: without a
/// descriptor for `own_runtime`, only where the caller is.
#[cfg(all(unix, tokio_backend))]
fn beside() -> Option<tokio::runtime::Handle> {
    let own = own_runtime().map(|own| own.handle().clone());
    own.or_else(|_| tokio::runtime::Handle::try_current()).ok()
}

/// Run `task` `beside` the program. Elsewhere nothing is caught that would
/// need it.
fn spawn_beside(task: impl Future<Output = ()> + Send + 'static) {
    #[cfg(all(unix, tokio_backend))]
    if let Some(beside) = beside() {
        beside.spawn(task);
    }
    #[cfg(not(all(unix, tokio_backend)))]
    drop(task);
}

/// The turn of a caller that waits for `sig` itself, beside the run of a server
/// or an IOC, and drops that run. The run ends the process only after the
/// runtime that told it of the signal has told every other listener too, and
/// the caller's task has then had its turn.
async fn callers_turn(sig: ShutdownSignal) {
    turn(sig, CALLERS_TURN, &OnceLock::new(), sleep).await;
}

const CALLERS_TURN: Duration = Duration::from_millis(1);

/// How often the caller goes through its `select!` before the end. It draws the
/// branch it begins with, and one with `k` others beside the run, its wait and a
/// queue that is never empty misses the wait each time by `(k + 1) / (k + 2)`.
const CALLERS_PASSES: usize = 64;

/// At least `within`, and for the runtime that tells and the passes together
/// at most [`ONE_REQUEST`] from when the first with this `began`.
async fn turn<S: Future<Output = ()>>(
    sig: ShutdownSignal,
    within: Duration,
    began: &OnceLock<Instant>,
    sleep: fn(Duration) -> S,
) {
    let began = began.get_or_init(Instant::now);
    #[cfg(tokio_backend)]
    {
        // On the heap: a run has several, and a debug build copies the run about
        // on the stack of its caller.
        Box::pin(async move {
            // Together with the exit callbacks' `CALL_LIMIT` within the 10 s
            // that `docker stop` gives, and over before the watcher's
            // [`TAKES_UP`].
            let told = async {
                tokio::select! {
                    () = caught::told_to_all(sig) => {}
                    () = sleep(ONE_REQUEST.saturating_sub(began.elapsed())) => {}
                }
            };
            tokio::join!(sleep(within), told);
        })
        .await;
    }
    #[cfg(not(tokio_backend))]
    let _ = (sig, within, sleep);
    for pass in 0..CALLERS_PASSES {
        // Two: the caller may have looked before it was told in the poll of its
        // task that this resumes in, and the next may come here first.
        if pass >= 2 && began.elapsed() >= ONE_REQUEST {
            break;
        }
        crate::runtime::task::yield_now().await;
    }
}

/// The first of both signals that `answer` returns for while there is an
/// `application`, or while there is none.
async fn first_while<A: Future<Output = ()>>(
    application: bool,
    answer: impl Fn(ShutdownSignal) -> A,
) -> ShutdownSignal {
    let mut held = HELD.subscribe();
    loop {
        // Its sender is a static.
        let _ = held.wait_for(|held| held.is_held() == application).await;
        return tokio::select! {
            biased;
            _ = held.wait_for(|held| held.is_held() != application) => continue,
            () = answer(ShutdownSignal::Terminate) => ShutdownSignal::Terminate,
            () = answer(ShutdownSignal::Interrupt) => ShutdownSignal::Interrupt,
        };
    }
}

/// Wait for an arrival of `sig` that no claim is held on and that `nobody`
/// answers within a turn of `within`, and answer that.
async fn nobody_answers(sig: ShutdownSignal, nobody: impl Fn(&Runs) -> bool, within: Duration) {
    let mut runs = RUNS.subscribe();
    loop {
        let before = answered(sig).load(Ordering::Acquire);
        caught::arrived(sig, before).await;
        unclaimed(sig).await;
        let _ = runs.wait_for(&nobody).await;
        turn(sig, within, &OnceLock::new(), sleep).await;
        if !is_claimed(sig)
            && nobody(&RUNS.borrow())
            && answered(sig).load(Ordering::Acquire) == before
        {
            return take(sig, before);
        }
    }
}

/// Returns once the process is on its way out, the caller's turn before it
/// being part of that, or, not `is`, once it is not.
#[cfg(all(unix, tokio_backend))]
async fn ending(is: bool) {
    let callers_turn = |held: &Held| matches!(held, Held::CallersTurn);
    let mut held = HELD.subscribe();
    if is {
        tokio::select! {
            () = exit::turns_to(exit::under_way) => {}
            _ = held.wait_for(callers_turn) => {}
        }
    } else {
        let _ = held.wait_for(|held| !callers_turn(held)).await;
        exit::turns_to(|| !exit::under_way()).await;
    }
}

/// Returns once that has taken `long`, what `main` does in between not counted.
#[cfg(all(unix, tokio_backend))]
async fn ending_for(mut long: Duration) {
    use tokio::time::Instant;
    loop {
        ending(true).await;
        let began = Instant::now();
        tokio::select! {
            () = tokio::time::sleep(long) => return,
            () = ending(false) => long = long.saturating_sub(began.elapsed()),
        }
    }
}

/// Once a signal has come and the process is on its way out, or its
/// [`Application`] does not take the signal up, leave the next one its default
/// action: what is waited for may never end. The way out has
/// [`exit::CALL_LIMIT`] first, for a callback or a save that does end; one that
/// comes in that time, a second or more after the first, ends it then.
#[cfg(all(unix, tokio_backend))]
async fn leave_the_next_its_default_action() {
    use crate::runtime::task::{StackSizeClass, ThreadPriority, spawn_dedicated_thread};
    use tokio::time::sleep;
    const SIGNALS: [ShutdownSignal; 2] = [ShutdownSignal::Terminate, ShutdownSignal::Interrupt];
    let arrivals = || SIGNALS.map(caught::arrivals_so_far);
    // Until the way out has begun, a console that nobody reads holds the
    // thread that writes to it.
    let say = |when: String| {
        let line = move || {
            crate::stderr_println!(
                "exit: a second SIGINT or SIGTERM ends the process {when}, \
                 and what is not saved or closed by then is lost"
            );
        };
        let (low, small) = (ThreadPriority::Low, StackSizeClass::Small);
        let _ = spawn_dedicated_thread("exitNotice".into(), low, small, line);
    };
    let before = loop {
        let iocs = exit::iocs_before();
        let second = async {
            ending(true).await;
            // Else the first is the one that told the process to end.
            if received().is_none() {
                let [terminate, interrupt] =
                    SIGNALS.map(|sig| answered(sig).load(Ordering::Acquire));
                tokio::select! {
                    () = caught::arrived(ShutdownSignal::Terminate, terminate) => {}
                    () = caught::arrived(ShutdownSignal::Interrupt, interrupt) => {}
                }
            }
            // One sent twice at once is one.
            sleep(ONE_REQUEST).await;
            let before = arrivals();
            ending(true).await;
            say(format!("within {} s", exit::CALL_LIMIT.as_secs()));
            before
        };
        let limit = async { tokio::join!(second, ending_for(exit::CALL_LIMIT)).0 };
        let not_taken_up = async {
            loop {
                ending(false).await;
                tokio::select! {
                    biased;
                    () = ending(true) => {}
                    _ = first_while(true, |sig| nobody_answers(sig, |_| true, TAKES_UP)) => break,
                }
            }
            sleep(ONE_REQUEST).await;
            let before = arrivals();
            ending(false).await;
            say("at once".into());
            before
        };
        tokio::select! {
            before = limit => break before,
            before = not_taken_up => break before,
            () = exit::turns_to(|| exit::iocs_before() != iocs) => {}
        }
    };
    restore_default_action();
    for (sig, before) in SIGNALS.into_iter().zip(before) {
        if caught::arrivals_so_far(sig) > before {
            // SAFETY: a signal to ourselves.
            unsafe { libc::kill(libc::getpid(), sig.number()) };
        }
    }
}

/// The SIGTERM and SIGINT one [`IocApplication`] goes by: those not answered
/// when it begins, whoever else in the process answers them too.
///
/// [`IocApplication`]: crate::server::ioc_app::IocApplication
pub(crate) struct ApplicationSignals {
    before: Before,
    told: OnceLock<ShutdownSignal>,
    /// When the first [`Self::callers_turn`] began.
    turn: OnceLock<Instant>,
}

impl ApplicationSignals {
    pub(crate) fn of(application: &Application) -> Self {
        ApplicationSignals {
            before: application.0,
            told: OnceLock::new(),
            turn: OnceLock::new(),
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

    /// [`callers_turn`] beside the application's run, if a signal ends it: while
    /// its shells are held by [`Self::ends_by`], and before anything else ends:
    /// a run dropped later would leave the exit callbacks out. All of them
    /// together wait for the runtime that tells as long as one. The caller's
    /// runtime may have no timers.
    pub(crate) async fn callers_turn(&self) {
        let Some(sig) = self.ends_by().filter(|_| !exit::under_way()) else {
            return;
        };
        HELD.send_if_modified(|held| {
            let first = matches!(held, Held::Ending);
            if first {
                *held = Held::CallersTurn;
            }
            first
        });
        turn(sig, CALLERS_TURN, &self.turn, sleep_background).await;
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
    use super::{ShutdownSignal, beside};
    use crate::runtime::signal::{self, Seen};
    use crate::runtime::sync::Notify;
    use std::future::Future;
    use std::pin::pin;
    use std::sync::{Arc, Mutex, MutexGuard, Once, PoisonError};
    use std::task::{Context, Wake, Waker};
    use tokio::net::UnixStream;
    use tokio::runtime::Handle;
    use tokio::signal::unix::{Signal, SignalKind};
    use tokio::sync::watch;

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
            parked: Option<(Signal, watch::Receiver<()>)>,
            /// Those parked when an arrival was counted, for tokio to wake if it
            /// has yet to, each until its [`Teller`] is gone.
            telling: Vec<(Signal, watch::Receiver<()>)>,
            seen: Seen,
            arrivals: usize,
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

    fn kind(sig: ShutdownSignal) -> SignalKind {
        match sig {
            ShutdownSignal::Terminate => SignalKind::terminate(),
            ShutdownSignal::Interrupt => SignalKind::interrupt(),
        }
    }

    fn open(sig: ShutdownSignal) -> std::io::Result<Signal> {
        // tokio panics where there is no runtime.
        let beside = beside().ok_or_else(|| std::io::Error::other("no runtime to listen on"))?;
        let _entered = beside.enter();
        signal::listen(kind(sig))
    }

    /// Catch `sig` from here on, unless the process started with it ignored.
    pub(super) fn install(sig: ShutdownSignal) {
        let mut state = catch(sig);
        if let Catch::Untouched = *state {
            let mut seen = Seen::new(kind(sig), signal::arrivals(kind(sig)));
            let ignored = {
                let _own = crate::runtime::key_signals::own_action(sig.number());
                super::disposition(sig.number()) == Some(libc::SIG_IGN)
            };
            if ignored {
                *state = Catch::Ignored;
            } else if let Ok(stream) = open(sig).inspect_err(
                |e| tracing::warn!(error = %e, ?sig, "cannot install the signal handler"),
            ) {
                *state = Catch::Installed {
                    fresh: Some(stream),
                    parked: None,
                    telling: Vec::new(),
                    // One that came first may find no stream.
                    arrivals: usize::from(seen.more()),
                    seen,
                };
                // No waker runs under the lock: it may look itself.
                drop(state);
                ARRIVED.notify_waiters();
                // Parks one, which the next arrival has its teller from.
                arrivals(sig);
                static FIRST: Once = Once::new();
                FIRST.call_once(|| {
                    super::spawn_beside(super::leave_the_next_its_default_action());
                });
            }
        }
    }

    /// Notified when a stream is there to look at, may have an arrival to
    /// count, or was found to have one.
    static ARRIVED: Notify = Notify::const_new();

    /// Wakes every wait: a stream keeps the waker of its last look only. Gone
    /// once the runtime whose driver woke it has told all the listeners.
    struct Teller {
        sig: ShutdownSignal,
        _telling: watch::Sender<()>,
    }

    impl Wake for Teller {
        fn wake(self: Arc<Self>) {
            // Parks another: this one tells no second time.
            arrivals(self.sig);
            ARRIVED.notify_waiters();
            if let Ok(tells) = Handle::try_current() {
                tells.spawn(async move {
                    another_turn().await;
                    drop(self);
                });
            }
        }
    }

    /// The driver of the runtime sees the other end closed in a turn after the
    /// one it tells in; timers it need not have. With no descriptor left, the
    /// task alone still waits out the turn of a runtime with one thread.
    async fn another_turn() {
        if let Ok(end) = UnixStream::pair().map(|(end, _)| end) {
            let _ = end.readable().await;
        }
    }

    /// Return once every listener has been told of each arrival of `sig`
    /// counted, or the runtime that tells is gone. Never, if nothing drives it.
    pub(super) async fn told_to_all(sig: ShutdownSignal) {
        let telling: Vec<_> = match &*catch(sig) {
            Catch::Installed { telling, .. } => telling.iter().map(|(_, it)| it.clone()).collect(),
            _ => Vec::new(),
        };
        for mut it in telling {
            // Nothing is sent: it has closed.
            let _ = it.changed().await;
        }
        // Of an arrival from before the first look, this may be what tells.
        if let Some(beside) = beside() {
            let _ = beside.spawn(another_turn()).await;
        }
    }

    /// How often `sig` has arrived since it was first caught, with every
    /// arrival any listener of tokio's has been told of, and [`ARRIVED`] is
    /// notified when that goes up.
    pub(super) fn arrivals(sig: ShutdownSignal) -> usize {
        told(sig, |_| false)
    }

    /// [`arrivals`], and one that tokio has yet to tell of: a listener of
    /// [`signal`]'s may have gone by the count alone. No wait ends by it before
    /// tokio does tell.
    pub(super) fn arrivals_so_far(sig: ShutdownSignal) -> usize {
        told(sig, Seen::more)
    }

    fn told(sig: ShutdownSignal, untold: fn(&mut Seen) -> bool) -> usize {
        let mut state = catch(sig);
        let Catch::Installed {
            fresh,
            parked,
            telling,
            seen,
            arrivals,
        } = &mut *state
        else {
            return 0;
        };
        if untold(seen) {
            *arrivals += 1;
            // Who tells of it wakes this one, and the loop parks the next.
            if fresh.is_some() {
                telling.extend(parked.take());
            }
        }
        let mut found = false;
        loop {
            // Opened before the look, so that neither misses an arrival. After
            // a parked one, which may be behind it, it could.
            let next = fresh.as_ref().and_then(|_| open(sig).ok());
            let Some(mut stream) = fresh.take().or_else(|| Some(parked.take()?.0)) else {
                break;
            };
            let (_telling, it) = watch::channel(());
            let waker = Waker::from(Arc::new(Teller { sig, _telling }));
            // A task out of budget is told nothing has arrived.
            if pin!(tokio::task::unconstrained(stream.recv()))
                .poll(&mut Context::from_waker(&waker))
                .is_pending()
            {
                (*fresh, *parked) = (next, Some((stream, it)));
                break;
            }
            telling.extend(parked.take());
            *fresh = Some(stream);
            *arrivals += usize::from(seen.is_new());
            found = true;
        }
        telling.retain(|(_, it)| it.has_changed().is_ok());
        let arrivals = *arrivals;
        drop(state);
        if found {
            // tokio may have yet to wake the one that was parked.
            ARRIVED.notify_waiters();
        }
        arrivals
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

    pub(super) async fn told_to_all(_sig: ShutdownSignal) {}

    pub(super) async fn arrived(sig: ShutdownSignal, _before: usize) {
        if sig == ShutdownSignal::Interrupt {
            let _ = LEFT_ALONE.acquire().await;
            if crate::runtime::signal::ctrl_c().await.is_ok() {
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
    use crate::server::db_server::announce_serving;
    use crate::server::ioc_app::IocApplication;
    use crate::server::iocsh::registry::{CommandDef, CommandOutcome};
    use fact_budget::FACT_BUDGET;
    use std::future::Future;
    use std::pin::{Pin, pin};
    use std::process::Stdio;
    use std::sync::{Arc, Mutex, atomic::AtomicBool, mpsc};
    use std::task::{Context, Poll, Waker};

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
        // Another runtime may still be handing it out.
        beside().unwrap().spawn(ready(())).await.unwrap();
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

    /// The drain serves on for its clients. What the caller of the drained run
    /// drops it for in its turn is no later wait's.
    #[epics_macros_rs::epics_test]
    async fn a_second_sigterm_ends_no_drain_and_the_caller_of_the_run_takes_both() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let application = Application::begin().unwrap();
        let signals = ApplicationSignals::of(&application);
        let claim = TerminateClaim::new();
        sigterm();
        ends(recv_claimed(&claim), "the claim").await;
        // absence-window: on the way out the default action is back in it.
        tokio::time::sleep(ONE_REQUEST * 3 / 2).await;
        sigterm();
        delivered().await;
        drop(claim);
        signals.callers_turn().await;
        drop(application);
        assert!(is_waiting(&mut pin!(recv(Terminate))).await);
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

    /// Whoever wakes it stops there while the other end of `go` is held.
    struct StopsTokio {
        stops: mpsc::Sender<()>,
        go: Mutex<mpsc::Receiver<Infallible>>,
    }

    impl std::task::Wake for StopsTokio {
        fn wake(self: Arc<Self>) {
            let _ = self.stops.send(());
            let _ = self.go.lock().unwrap().recv();
        }
    }

    struct Woken(AtomicBool);

    impl std::task::Wake for Woken {
        /// Looks from within the look that wakes it.
        fn wake(self: Arc<Self>) {
            let _ = caught::arrivals(Terminate);
            self.0.store(true, Ordering::Release);
        }
    }

    /// tokio, on `own_runtime` alone here, stops at the first listener it wakes.
    /// It keeps them in eight lists, each listener in one by lot. A round can
    /// lose the wait only where ours is still to wake and the listener that takes
    /// its place comes into a list already done; hence many rounds.
    #[test]
    fn a_wait_begun_while_tokio_wakes_the_listeners_leaves_none_asleep() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use tokio::signal::unix::{SignalKind, signal};
        let own = beside().unwrap();
        let _entered = own.enter();
        catch(Terminate);
        let mut others: Vec<_> = (0..64)
            .map(|_| signal(SignalKind::terminate()).unwrap())
            .collect();
        for round in 0..100 {
            for counted_before_tokio_tells in [false, true] {
                let (stops, stopped) = mpsc::channel();
                let is_stopped = || stopped.recv_timeout(FACT_BUDGET).expect("tokio to stop");
                let (goes_on, go) = mpsc::channel();
                let stop = Waker::from(Arc::new(StopsTokio {
                    stops: stops.clone(),
                    go: Mutex::new(go),
                }));
                for other in &mut others {
                    while other.poll_recv(&mut Context::from_waker(&stop)).is_ready() {}
                }
                let woken = Arc::new(Woken(AtomicBool::new(false)));
                let waker = Waker::from(woken.clone());
                let mut under_way = pin!(recv(Terminate));
                let mut poll = || under_way.as_mut().poll(&mut Context::from_waker(&waker));
                assert!(poll().is_pending());

                if counted_before_tokio_tells {
                    let (tells, tell) = mpsc::channel::<Infallible>();
                    own.spawn(async move {
                        let _ = stops.send(());
                        let _ = tell.recv();
                    });
                    is_stopped();
                    sigterm();
                    taken_by_the_program();
                    drop(tells);
                } else {
                    sigterm();
                }
                is_stopped();
                let begun = pin!(recv(Terminate)).poll(&mut Context::from_waker(Waker::noop()));
                assert_eq!(begun.is_pending(), counted_before_tokio_tells);
                drop(goes_on);
                own.block_on(delivered());
                assert!(
                    woken.0.load(Ordering::Acquire) && poll().is_ready(),
                    "round {round}, counted before: {counted_before_tokio_tells}"
                );
            }
        }
    }

    /// `own_runtime`, whose one thread this takes, tells of no signal until what
    /// this returns is dropped.
    fn hold_own_runtime() -> mpsc::Sender<Infallible> {
        let (frees, freed) = mpsc::channel();
        let (holds, held) = mpsc::channel();
        beside().unwrap().spawn(async move {
            let _ = holds.send(());
            let _ = freed.recv();
        });
        held.recv_timeout(FACT_BUDGET).expect("own_runtime");
        frees
    }

    fn callers_runtime() -> tokio::runtime::Runtime {
        let mut builder = tokio::runtime::Builder::new_current_thread();
        builder.enable_all().build().unwrap()
    }

    /// The program's own listeners, which a runtime is slow to tell.
    struct Slow {
        listeners: Mutex<Vec<tokio::signal::unix::Signal>>,
        told: AtomicUsize,
        tells: tokio::sync::Notify,
        begins: mpsc::Sender<()>,
        /// The last is told once the other end is gone.
        last: Mutex<mpsc::Receiver<Infallible>>,
    }

    impl std::task::Wake for Slow {
        fn wake(self: Arc<Self>) {
            let _ = self.begins.send(());
            // absence-window: a run that does not wait for the rest ends in it.
            std::thread::sleep(Duration::from_millis(2));
            if self.told() == Self::ALL - 1 {
                let _ = self.last.lock().unwrap().recv();
            }
            self.told.fetch_add(1, Ordering::AcqRel);
            self.tells.notify_one();
            // As a task there that listens.
            if let Ok(tells) = tokio::runtime::Handle::try_current() {
                tells.spawn(ready(()));
            }
        }
    }

    impl Slow {
        const ALL: usize = 32;

        fn told(&self) -> usize {
            self.told.load(Ordering::Acquire)
        }

        async fn has_told(&self, listeners: usize) {
            while self.told() < listeners {
                self.tells.notified().await;
            }
        }

        /// With what hears of the first told, and what holds the last.
        fn listen() -> (Arc<Self>, mpsc::Receiver<()>, mpsc::Sender<Infallible>) {
            use tokio::signal::unix::{SignalKind, signal};
            let (begins, begun) = mpsc::channel();
            let (holds, last) = mpsc::channel();
            let listeners = (0..Self::ALL).map(|_| signal(SignalKind::terminate()).unwrap());
            let this = Arc::new(Slow {
                listeners: Mutex::new(listeners.collect()),
                told: AtomicUsize::new(0),
                tells: tokio::sync::Notify::new(),
                begins,
                last: Mutex::new(last),
            });
            let waker = Waker::from(this.clone());
            for listener in &mut *this.listeners.lock().unwrap() {
                assert!(
                    listener
                        .poll_recv(&mut Context::from_waker(&waker))
                        .is_pending()
                );
            }
            (this, begun, holds)
        }

        /// Raise a SIGTERM that only a third runtime can tell of, and return
        /// once it has begun to.
        fn sigterm() -> (Arc<Self>, mpsc::Sender<Infallible>) {
            let (this, begun, holds) = Self::listen();
            let _held = hold_own_runtime();
            sigterm();
            begun.recv_timeout(FACT_BUDGET).expect("a third runtime");
            (this, holds)
        }
    }

    /// It tells with one of its threads and has another to spare, and no timers.
    fn a_third_runtime() -> tokio::runtime::Runtime {
        let mut builder = tokio::runtime::Builder::new_multi_thread();
        builder.worker_threads(2).enable_io().build().unwrap()
    }

    #[test]
    fn a_run_ends_once_the_runtime_that_told_it_has_told_all() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        callers_runtime().block_on(async {
            let alone = server();
            alone.catch();
            for begun_meanwhile in [false, true] {
                let third = a_third_runtime();
                // Neither of its threads sleeps while the other tells.
                for _ in 0..2 {
                    third.spawn(async {
                        loop {
                            tokio::task::yield_now().await;
                        }
                    });
                }
                let mut run = pin!(async { _ = alone.signal().await });
                if !begun_meanwhile {
                    assert!(is_waiting(&mut run).await);
                }
                let (slow, _) = Slow::sigterm();
                let at = Instant::now();
                assert!(is_waiting(&mut run).await);
                ends(run, "the server").await;
                if at.elapsed() < ONE_REQUEST {
                    assert_eq!(slow.told(), Slow::ALL, "{begun_meanwhile}");
                }
                // Its threads tell of no later one.
                std::thread::spawn(|| drop(third)).join().unwrap();
            }
        });
    }

    /// Two polls of the caller's task: one looks at its own listener, computes
    /// until that has been told, and comes to the run; the next comes to the run
    /// first.
    #[test]
    fn a_caller_told_while_it_computes_has_its_turn_before_the_run_ends() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let _third = a_third_runtime();
        callers_runtime().block_on(async {
            let alone = server();
            let mut run = pin!(async { _ = alone.signal().await });
            assert!(is_waiting(&mut run).await);
            let (slow, holds_last) = Slow::sigterm();
            let at = Instant::now();
            let mut waits = async || {
                let waits = is_waiting(&mut run).await;
                assert!(waits || at.elapsed() >= ONE_REQUEST, "{}", slow.told());
                waits
            };
            // The run's is the first of an eighth of the listeners, at least.
            while slow.told() < Slow::ALL - 1 {
                if !waits().await {
                    return;
                }
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
            drop(holds_last);
            while slow.told() < Slow::ALL {
                std::hint::spin_loop();
            }
            // absence-window: the runtime that told goes on in it.
            std::thread::sleep(Duration::from_millis(50));
            // The caller looks in the second, at the latest.
            if waits().await && waits().await {
                ends(run, "the server").await;
            }
        });
    }

    #[test]
    fn a_run_ends_when_the_runtime_that_told_it_is_gone_or_stands() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use tokio::signal::unix::{SignalKind, signal};
        callers_runtime().block_on(async {
            let alone = server();
            for stands in [false, true] {
                let mut run = pin!(async { _ = alone.signal().await });
                assert!(is_waiting(&mut run).await);
                let held = hold_own_runtime();
                let (says, said) = mpsc::channel();
                let (frees, freed) = mpsc::channel::<Infallible>();
                let third = std::thread::spawn(move || {
                    let third = callers_runtime();
                    third.block_on(async {
                        let mut told = signal(SignalKind::terminate()).unwrap();
                        says.send(()).unwrap();
                        told.recv().await;
                    });
                    let third = stands.then_some(third);
                    says.send(()).unwrap();
                    let _ = freed.recv();
                    drop(third);
                });
                said.recv_timeout(FACT_BUDGET).unwrap();
                sigterm();
                said.recv_timeout(FACT_BUDGET).expect("the third runtime");
                drop(held);
                let told = Instant::now();
                ends(run, "the server").await;
                assert!(!stands || told.elapsed() >= ONE_REQUEST);
                drop(frees);
                third.join().unwrap();
            }
        });
    }

    #[test]
    fn a_run_waits_one_request_for_a_thread_that_is_held_while_it_tells() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use tokio::signal::unix::{SignalKind, signal};
        let _third = a_third_runtime();
        callers_runtime().block_on(async {
            let alone = server();
            for long in [ONE_REQUEST * 9 / 10, FACT_BUDGET] {
                let mut run = pin!(async { _ = alone.signal().await });
                assert!(is_waiting(&mut run).await);
                let (stops, stopped) = mpsc::channel();
                let (goes, go) = mpsc::channel();
                let stop = Waker::from(Arc::new(StopsTokio {
                    stops,
                    go: Mutex::new(go),
                }));
                let mut own = signal(SignalKind::terminate()).unwrap();
                assert!(own.poll_recv(&mut Context::from_waker(&stop)).is_pending());
                let _held = hold_own_runtime();
                sigterm();
                stopped.recv_timeout(FACT_BUDGET).expect("a third runtime");
                // It may have stopped before it told us.
                let _ = caught::arrivals(Terminate);
                let begun = Instant::now();
                let (over, is_over) = mpsc::channel::<Infallible>();
                let holds = std::thread::spawn(move || {
                    let _ = is_over.recv_timeout(long);
                    drop(goes);
                });
                ends(run, "the server").await;
                let took = begun.elapsed();
                assert!(took >= long.min(ONE_REQUEST), "{took:?}");
                drop(over);
                holds.join().unwrap();
            }
        });
    }

    #[test]
    fn a_run_waits_for_the_runtime_that_told_it_with_no_descriptor_left() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let third = callers_runtime();
        std::thread::spawn(move || third.block_on(std::future::pending::<()>()));
        callers_runtime().block_on(async {
            let alone = server();
            let mut run = pin!(async { _ = alone.signal().await });
            assert!(is_waiting(&mut run).await);
            let none = libc::rlimit {
                rlim_cur: 0,
                rlim_max: 0,
            };
            // SAFETY: reads `none`.
            assert_eq!(unsafe { libc::setrlimit(libc::RLIMIT_NOFILE, &none) }, 0);
            let (slow, _) = Slow::sigterm();
            let at = Instant::now();
            ends(run, "the server").await;
            if at.elapsed() < ONE_REQUEST {
                assert_eq!(slow.told(), Slow::ALL);
            }
        });
    }

    /// The handler has counted it, and tokio tells of it later.
    #[test]
    fn a_run_that_goes_by_the_count_ends_once_all_have_been_told() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        callers_runtime().block_on(async {
            let alone = server();
            alone.catch();
            let (slow, begun, _) = Slow::listen();
            let held = hold_own_runtime();
            sigterm();
            assert_eq!(caught::arrivals_so_far(Terminate), 1);
            let mut run = pin!(async { _ = alone.signal().await });
            let at = Instant::now();
            assert!(is_waiting(&mut run).await);
            let third = a_third_runtime();
            begun.recv_timeout(FACT_BUDGET).expect("a third runtime");
            drop(held);
            ends(run, "the server").await;
            if at.elapsed() < ONE_REQUEST {
                assert_eq!(slow.told(), Slow::ALL);
            }
            third.shutdown_background();
        });
    }

    /// One is held while it tells of the first SIGTERM, the caller's tells of
    /// the next.
    #[test]
    fn a_run_waits_for_each_of_two_runtimes_that_tell() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use tokio::signal::unix::{SignalKind, signal};
        callers_runtime().block_on(async {
            let alone = server();
            alone.catch();
            // tokio tells in no fixed order: until one has told us and is held.
            for _ in 0..64 {
                let third = a_third_runtime();
                arrived_are_answered(&[Terminate]);
                let mut run = pin!(async { _ = alone.signal().await });
                let told_us = Arc::new(Woken(AtomicBool::new(false)));
                let waker = Waker::from(told_us.clone());
                let mut under_way = Context::from_waker(&waker);
                assert!(run.as_mut().poll(&mut under_way).is_pending());
                let (stops, stopped) = mpsc::channel();
                let (goes, go) = mpsc::channel();
                let stop = Waker::from(Arc::new(StopsTokio {
                    stops,
                    go: Mutex::new(go),
                }));
                let mut held = signal(SignalKind::terminate()).unwrap();
                assert!(held.poll_recv(&mut Context::from_waker(&stop)).is_pending());
                let own = hold_own_runtime();
                sigterm();
                stopped.recv_timeout(FACT_BUDGET).expect("a third runtime");
                let told_us = told_us.0.load(Ordering::Acquire);
                let mut next = signal(SignalKind::terminate()).unwrap();
                sigterm();
                next.recv().await;
                drop(own);
                let at = Instant::now();
                // absence-window: a run that goes by the last alone ends in it.
                let ended = tokio::time::timeout(Duration::from_millis(50), &mut run).await;
                let waits = ended.is_err();
                assert!(waits || !told_us || at.elapsed() >= ONE_REQUEST);
                drop(goes);
                if waits {
                    ends(run, "the server").await;
                }
                // It tells the next round of nothing.
                std::thread::spawn(|| drop(third)).join().unwrap();
                if told_us {
                    return;
                }
            }
            panic!("the third runtime told us last each time");
        });
    }

    #[epics_macros_rs::epics_test]
    async fn a_caller_whose_passes_take_long_has_no_more_after_one_request() {
        let began = OnceLock::from(Instant::now().checked_sub(ONE_REQUEST).unwrap());
        let mut turn = pin!(turn(Terminate, Duration::ZERO, &began, |_| ready(())));
        let mut passes = 0;
        std::future::poll_fn(|cx| {
            passes += 1;
            turn.as_mut().poll(cx)
        })
        .await;
        assert!(passes < CALLERS_PASSES, "{passes}");
    }

    #[epics_macros_rs::epics_test]
    async fn a_caller_with_a_queue_that_is_never_empty_comes_to_its_wait() {
        for draw in 0..2000 {
            let began = OnceLock::new();
            let mut turn = pin!(turn(Terminate, Duration::ZERO, &began, |_| ready(())));
            loop {
                tokio::select! {
                    () = &mut turn => panic!("no turn in draw {draw}"),
                    () = ready(()) => {} // the queue
                    () = ready(()) => break, // the wait
                    () = pending() => {}
                    () = pending() => {}
                }
            }
        }
    }

    #[test]
    fn own_runtime_is_waited_for_when_nobody_knows_what_told() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        callers_runtime().block_on(async {
            let held = hold_own_runtime();
            let at = Instant::now();
            let mut turn = pin!(callers_turn(Terminate));
            let mut waits = async || is_waiting(&mut turn).await || at.elapsed() >= ONE_REQUEST;
            assert!(waits().await);
            // absence-window: a turn of the time alone ends in it.
            tokio::time::sleep(CALLERS_TURN * 5).await;
            assert!(waits().await, "own_runtime has yet to tell");
            drop(held);
            // absence-window: own_runtime goes on in it, as if the caller, which
            // has looked, computed. It looks again in the second, at the latest.
            std::thread::sleep(Duration::from_millis(50));
            assert!(waits().await, "first");
            assert!(waits().await, "second");
        });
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

    #[epics_macros_rs::epics_test]
    async fn a_server_begun_under_an_application_leaves_a_later_sigterm_to_the_next() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        server().catch();
        let application = Application::begin();
        drop(RunAlone::begin(ShutdownSignal::BOTH, ShutdownSignal::BOTH));
        drop(application);
        sigterm();
        // absence-window: the process would end by it a few ms after.
        tokio::time::sleep(Duration::from_millis(100)).await;
        ends(async { _ = server().signal().await }, "the next").await;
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
        callers_turn(Terminate).await;
        assert!(is_waiting(&mut server).await, "the other's");
        ends(async { _ = other.signal().await }, "the other").await;
        drop(other);
        callers_turn(Terminate).await;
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
    async fn the_turn_of_those_that_are_there_comes_after_a_claim_too() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let claim = TerminateClaim::new();
        let mut left = pin!(nobody_answers(Terminate, |_| true, CALLERS_TURN));
        sigterm();
        delivered().await;
        // A turn that began before the claim went has ended by the last.
        for _ in 0..3 {
            assert!(is_waiting(&mut left).await, "the claim's");
            callers_turn(Terminate).await;
        }
        drop(claim);
        assert!(is_waiting(&mut left).await, "no turn after the claim");
        ends(left, "the one left").await;
    }

    #[epics_macros_rs::epics_test]
    async fn a_sigterm_from_before_it_was_caught_ends_no_wait() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use crate::runtime::signal::signal;
        let mut the_program_s = signal(tokio::signal::unix::SignalKind::terminate()).unwrap();
        sigterm();
        the_program_s.recv().await;
        let mut wait = pin!(recv(Terminate));
        assert!(is_waiting(&mut wait).await);
        sigterm();
        ends(wait, "the wait").await;
    }

    /// A listener may be told by the count, before tokio tells anybody.
    #[epics_macros_rs::epics_test]
    async fn a_sigterm_the_program_took_before_tokio_told_ends_no_wait() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use crate::runtime::signal::{arrivals, signal_after};
        let kind = tokio::signal::unix::SignalKind::terminate();
        catch(Terminate);
        for _ in 0..50 {
            let before = arrivals(kind);
            sigterm();
            signal_after(kind, before).unwrap().recv().await;
            taken_by_the_program();
            delivered().await;
            let mut wait = pin!(recv(Terminate));
            assert!(is_waiting(&mut wait).await, "the program took it");
        }
    }

    /// Another action stood over tokio's handler when it was caught, and who
    /// had saved that has put it back.
    #[epics_macros_rs::epics_test]
    async fn a_sigterm_only_tokio_hears_of_ends_one_wait() {
        use tokio::signal::unix::{SignalKind, signal};
        const OVER: &str = "SHUTDOWN_SIGNAL_OVER";
        extern "C" fn theirs(_: libc::c_int) {}
        for over in ["default", "handler"] {
            if !own_process::rerun_with_env(&[(OVER, over)]) {
                break;
            }
        }
        if !own_process::is_child() {
            return;
        }
        let over = match std::env::var(OVER).unwrap().as_str() {
            "default" => libc::SIG_DFL,
            _ => theirs as *const () as libc::sighandler_t,
        };
        let mut the_program_s = signal(SignalKind::terminate()).unwrap();
        // SAFETY: a zeroed `sigaction` to fill, and handlers that fit it.
        let saved = unsafe {
            let mut saved: libc::sigaction = std::mem::zeroed();
            assert_eq!(
                libc::sigaction(libc::SIGTERM, std::ptr::null(), &mut saved),
                0
            );
            libc::signal(libc::SIGTERM, over);
            saved
        };
        let mut wait = Box::pin(recv(Terminate));
        assert!(is_waiting(&mut wait.as_mut()).await);
        // SAFETY: the action it had.
        unsafe { libc::sigaction(libc::SIGTERM, &saved, std::ptr::null_mut()) };
        for _ in 0..3 {
            sigterm();
            ends(wait, "the wait").await;
            delivered().await;
            wait = Box::pin(recv(Terminate));
            assert!(is_waiting(&mut wait.as_mut()).await, "it ended two");
        }
        drop(wait);
        the_program_s.recv().await;
        sigterm();
        the_program_s.recv().await;
        taken_by_the_program();
        delivered().await;
        assert!(
            is_waiting(&mut pin!(recv(Terminate))).await,
            "the program took it"
        );
    }

    /// The process had no descriptor left for a runtime of its own.
    #[test]
    fn a_run_can_end_where_there_is_no_runtime() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let the_program_s = tokio::runtime::Runtime::new().unwrap();
        let none = libc::rlimit {
            rlim_cur: 0,
            rlim_max: 0,
        };
        // SAFETY: a plain call; the descriptors there are stay open.
        assert_eq!(unsafe { libc::setrlimit(libc::RLIMIT_NOFILE, &none) }, 0);
        let run = server();
        the_program_s.block_on(async { run.catch() });
        assert!(beside().is_none());
        sigterm();
        drop(run);
        let wait = async { is_waiting(&mut pin!(recv(Terminate))).await };
        assert!(the_program_s.block_on(wait), "the run's");
    }

    /// A server that begins to serve, and one that is done, while the startup
    /// script runs a command.
    #[epics_macros_rs::epics_test]
    async fn a_run_that_begins_or_ends_under_a_command_has_the_keys_after_it() {
        use crate::runtime::key_signals::Command;
        use libc::SIGINT;
        use std::os::unix::process::ExitStatusExt;

        // SAFETY: sends to this thread; its handlers are tokio's and `absorb`.
        let interrupt = || assert_eq!(unsafe { libc::raise(SIGINT) }, 0);
        let child = own_process::Child::of_this_test();
        if own_process::is_child() {
            let command = Command::begin();
            let mut run = std::pin::pin!(recv(ShutdownSignal::Interrupt));
            std::future::poll_fn(|cx| Poll::Ready(run.as_mut().poll(cx).is_pending())).await;
            interrupt();
            // absence-window: what the command had shows nothing to wait for.
            let told = tokio::time::timeout(Duration::from_millis(200), &mut run).await;
            assert!(told.is_err(), "the run had the command's");
            drop(command);
            interrupt();
            run.await;

            let command = Command::begin();
            restore_default_action();
            interrupt();
            drop(command);
            println!("alive");
            interrupt();
            unreachable!("SIGINT ends it again");
        }
        let ended = child.output();
        assert_eq!(ended.stdout, b"alive\n", "{ended:?}");
        assert_eq!(ended.status.signal(), Some(SIGINT), "{ended:?}");
    }

    const CASE: &str = "SHUTDOWN_SIGNAL_CASE";

    /// This test in a process of its own for `case` ends by `signal`, and of
    /// `lines` it has written `expected`, in that order.
    #[track_caller]
    fn case_of_this_test(
        case: &str,
        script: &[u8],
        lines: &[&str],
        (signal, expected): (Option<i32>, &[&str]),
    ) {
        use std::io::Write as _;
        use std::os::unix::process::ExitStatusExt as _;
        let mut child = own_process::Child::of_this_test();
        child.command().env(CASE, case).stdin(Stdio::piped());
        let mut child = child.spawn();
        let mut typed = child.process().stdin.take().unwrap();
        typed.write_all(script).unwrap();
        let ended = child.wait_with_output();
        drop(typed);
        let written = String::from_utf8_lossy(&ended.stdout);
        let mut lines = lines.to_vec();
        lines.retain(|line| written.contains(line));
        lines.sort_by_key(|line| written.find(line));
        let ends = (ended.status.signal(), &lines[..]);
        assert_eq!(ends, (signal, expected), "{case}: {ended:?}");
    }

    const ITS_TURN: &str = "its turn";
    const NEXT: &str = "the next serves";
    const CALLBACKS: &str = "the exit callbacks";

    /// The case, in a process that says when its exit callbacks run.
    fn case() -> String {
        crate::runtime::exit::at_exit("says so", || {
            use std::io::Write as _;
            let _ = writeln!(std::io::stdout(), "{CALLBACKS}");
        });
        std::env::var(CASE).unwrap()
    }

    /// Of a runner that the IOC stops, and of one that ends by the signal before
    /// the IOC has answered it. The run dropped has begun nothing.
    #[test]
    fn a_future_beside_an_ioc_has_its_turn_before_the_ioc_ends() {
        if !own_process::is_child() {
            for case in ["is stopped", "ends by it"] {
                let lines = [ITS_TURN, NEXT, CALLBACKS];
                case_of_this_test(case, b"", &lines, (Some(libc::SIGTERM), &lines));
            }
            return;
        }
        let ends_by_it = case() == "ends by it";
        let _third = a_third_runtime();
        callers_runtime().block_on(async {
            let (serves, serving) = oneshot::channel();
            let mut run = Box::pin(IocApplication::new().port(0).run(move |_| async move {
                let claim = ends_by_it.then(TerminateClaim::new);
                announce_serving("probe");
                let _ = serves.send(());
                match &claim {
                    Some(claim) => recv_claimed(claim).await,
                    None => std::future::pending().await,
                }
                Ok(())
            }));
            let beside = async {
                serving.await.unwrap();
                let (slow, holds_last) = Slow::sigterm();
                let told = async {
                    slow.has_told(Slow::ALL - 1).await;
                    // absence-window: a run that leaves the last untold ends in it.
                    tokio::time::sleep(Duration::from_millis(50)).await;
                    drop(holds_last);
                    slow.has_told(Slow::ALL).await;
                };
                // The run may end after it.
                let _ = tokio::time::timeout(ONE_REQUEST, told).await;
            };
            tokio::select! {
                biased;
                () = beside => println!("{ITS_TURN}"),
                ended = &mut run => panic!("the run ended first: {ended:?}"),
            }
            drop(run);
            assert!(!exit::under_way() && !application_owns());
            let next = RunAlone::begin(ShutdownSignal::BOTH, ShutdownSignal::BOTH);
            println!("{NEXT}");
            sigterm();
            let by = next.signal().await;
            panic!("the next did not end it: {}", next.exit_by(by).await);
        });
    }

    /// But not the exit callbacks', and all on a runtime with no timers.
    #[test]
    fn a_signal_from_before_an_ioc_is_first_the_future_beside_its() {
        if !own_process::is_child() {
            for (case, by, line) in [
                ("beside", None, ITS_TURN),
                ("too late", Some(libc::SIGTERM), CALLBACKS),
                ("alone", Some(libc::SIGTERM), CALLBACKS),
            ] {
                case_of_this_test(case, b"", &[ITS_TURN, CALLBACKS], (by, &[line]));
            }
            return;
        }
        let case = case();
        let mut callers = tokio::runtime::Builder::new_current_thread();
        callers.enable_io().build().unwrap().block_on(async {
            use tokio::signal::unix::{SignalKind, signal};
            catch(Terminate);
            let mut own = signal(SignalKind::terminate()).unwrap();
            sigterm();
            delivered().await;
            let mut app = IocApplication::new().port(0);
            if case == "too late" {
                // Servers would be waited for between the two.
                app = app
                    .register_startup_command(CommandDef::new(
                        "held",
                        Vec::new(),
                        "",
                        |_: &[_], _: &_| loop {
                            std::thread::park();
                        },
                    ))
                    .startup_line("held");
            }
            let run = app.run(|_| std::future::pending());
            tokio::select! {
                biased;
                ended = run => panic!("the run ended first: {ended:?}"),
                _ = own.recv(), if case == "beside" => println!("{ITS_TURN}"),
                () = exit::turns_to(exit::under_way), if case == "too late" => println!("{ITS_TURN}"),
            }
        });
    }

    /// One that polls the run no more, as while it saves.
    #[test]
    fn a_second_signal_ends_a_program_that_holds_an_ioc_told_of_one() {
        if !own_process::is_child() {
            case_of_this_test("held", b"", &[CALLBACKS], (Some(libc::SIGTERM), &[]));
            return;
        }
        case();
        callers_runtime().block_on(async {
            catch(Terminate);
            sigterm();
            delivered().await;
            let app = IocApplication::new().port(0);
            let mut run = pin!(app.run(|_| std::future::pending()));
            std::future::poll_fn(|cx| {
                assert!(run.as_mut().poll(cx).is_pending());
                received().map_or(Poll::Pending, |_| Poll::Ready(()))
            })
            .await;
            let until = deadline_from_now(FACT_BUDGET);
            while disposition(libc::SIGTERM) != Some(libc::SIG_DFL) {
                assert!(Instant::now() < until, "a second one is only counted");
                std::thread::sleep(Duration::from_millis(5));
            }
            sigterm();
        });
    }

    /// On a clock that goes on by itself. An [`Application`] that does not take
    /// the signals up is not to end the way out sooner; none is held once `main`
    /// goes on.
    #[test]
    fn the_way_out_has_its_limit_before_a_second_signal_ends_it() {
        const KEPT: &str = "it is caught";
        const GIVEN: &str = "it has its default action";
        const ENDS: &str = "the process goes on";
        #[derive(Clone, Copy, PartialEq)]
        enum Step {
            Signal,
            Taken,
            TheProgramsOwn,
            CallersTurn,
            Begins,
            MainGoesOn,
            AnotherIoc,
            Ms(u64),
        }
        use Step::*;
        let one = &[Signal, Begins, Ms(1500)][..];
        let early = &[Signal, Begins, Ms(1500), Signal][..];
        let cases = [
            ("one", one, None, &[KEPT, GIVEN, ENDS][..]),
            (
                "a doubled one",
                &[Signal, Begins, Ms(500), Signal, Ms(1000)],
                None,
                &[KEPT, GIVEN, ENDS],
            ),
            ("early", early, Some(libc::SIGTERM), &[KEPT]),
            (
                "in the caller's turn, nobody reads",
                &[Signal, CallersTurn, Ms(1500), Signal],
                Some(libc::SIGTERM),
                &[KEPT],
            ),
            ("late", one, Some(libc::SIGTERM), &[KEPT, GIVEN]),
            (
                "typed first",
                &[Begins, Ms(4000), Signal, Ms(1500)],
                None,
                &[KEPT, GIVEN, ENDS],
            ),
            (
                "taken up late",
                &[Signal, Ms(3500), Begins, Ms(1500)],
                None,
                &[KEPT, GIVEN, ENDS],
            ),
            (
                "taken up late, early, main goes on",
                &[
                    Signal,
                    Ms(3500),
                    Begins,
                    Ms(1500),
                    Signal,
                    MainGoesOn,
                    Ms(1),
                ],
                Some(libc::SIGTERM),
                &[],
            ),
            (
                "one before was the program's",
                &[Signal, TheProgramsOwn, Ms(9000), Signal, Begins, Ms(1500)],
                None,
                &[KEPT, GIVEN, ENDS],
            ),
            (
                "early, main goes on",
                &[Signal, Begins, Ms(1500), Signal, MainGoesOn, Ms(9000)],
                Some(libc::SIGTERM),
                &[KEPT],
            ),
            (
                "main goes on after the limit",
                &[Begins, Ms(9000), MainGoesOn, Signal, Ms(2000)],
                None,
                &[KEPT, GIVEN, ENDS],
            ),
            (
                "early, another IOC",
                &[
                    Signal,
                    Begins,
                    Ms(1500),
                    Signal,
                    MainGoesOn,
                    AnotherIoc,
                    Ms(9000),
                    Signal,
                    Begins,
                ],
                None,
                &[KEPT, GIVEN, ENDS],
            ),
            (
                "early, another IOC ends by the one before it",
                &[
                    Begins,
                    Ms(100),
                    MainGoesOn,
                    Signal,
                    AnotherIoc,
                    Taken,
                    Begins,
                    Ms(1500),
                    Signal,
                ],
                Some(libc::SIGTERM),
                &[KEPT],
            ),
        ];
        if !own_process::is_child() {
            for (case, _, by, expected) in cases {
                case_of_this_test(case, b"", &[KEPT, GIVEN, ENDS], (by, expected));
            }
            return;
        }
        let case = case();
        let (_, steps, ..) = cases.into_iter().find(|(name, ..)| *name == case).unwrap();
        if case.ends_with("nobody reads") {
            stderr_that_nobody_reads();
        }
        let taken_up_late = case.starts_with("taken up late");
        let _application =
            (taken_up_late || !steps.contains(&MainGoesOn)).then(|| Application::begin().unwrap());
        let mut clock = tokio::runtime::Builder::new_current_thread();
        let clock = clock.enable_all().start_paused(true).build().unwrap();
        clock.block_on(async {
            // not-a-wait: the paused clock goes on by it.
            let pass = |by| tokio::time::sleep(by);
            let is_default = || disposition(libc::SIGTERM) == Some(libc::SIG_DFL);
            catch(Terminate);
            let meanwhile = async {
                let (mut out, mut left) = (false, exit::CALL_LIMIT);
                for step in steps {
                    match *step {
                        Signal => {
                            sigterm();
                            // The clock stands still in it.
                            let seen = || beside().unwrap().block_on(delivered());
                            tokio::task::spawn_blocking(seen).await.unwrap();
                        }
                        Taken => take(Terminate, answered(Terminate).load(Ordering::Acquire)),
                        TheProgramsOwn => arrived_are_answered(ShutdownSignal::BOTH),
                        CallersTurn => {
                            HELD.send_replace(Held::CallersTurn);
                            out = true;
                        }
                        Begins => {
                            exit::begin();
                            out = true;
                        }
                        MainGoesOn => {
                            exit::call_at_exits();
                            out = false;
                        }
                        AnotherIoc => {
                            exit::at_exit("another's", || {});
                            left = exit::CALL_LIMIT;
                        }
                        Ms(ms) => {
                            let by = Duration::from_millis(ms);
                            pass(by).await;
                            left = left.saturating_sub(if out { by } else { Duration::ZERO });
                        }
                    }
                }
                if !left.is_zero() {
                    exit::begin();
                    pass(left - Duration::from_millis(1)).await;
                }
                assert!(!is_default());
                // How the process ends is not theirs.
                let taken = taken_up_late || steps.contains(&Taken);
                assert_eq!(received().is_some(), taken);
                println!("{KEPT}");
                exit::begin();
                pass(ONE_REQUEST).await;
                assert!(is_default());
                println!("{GIVEN}");
                if case == "late" {
                    sigterm();
                }
                println!("{ENDS}");
            };
            tokio::join!(leave_the_next_its_default_action(), meanwhile);
        });
    }

    /// As a terminal stopped by Ctrl-S.
    fn stderr_that_nobody_reads() {
        let mut ends = [0; 2];
        // SAFETY: `ends` has room for both; they stay open to the end.
        unsafe {
            assert_eq!(libc::pipe(ends.as_mut_ptr()), 0);
            let [_, full] = ends;
            let flags = libc::fcntl(full, libc::F_GETFL);
            libc::fcntl(full, libc::F_SETFL, flags | libc::O_NONBLOCK);
            while libc::write(full, [0u8; 4096].as_ptr().cast(), 4096) > 0 {}
            libc::fcntl(full, libc::F_SETFL, flags);
            assert_eq!(libc::dup2(full, 2), 2);
        }
    }

    /// While the caller has its turn, with a listener that is never told. A
    /// second signal changes nothing of how the process ends.
    #[test]
    fn no_line_runs_in_the_callers_turn() {
        const FURTHER: &str = "a further line ran";
        let (held, further) = ("held", "further");
        if !own_process::is_child() {
            let lines = format!("{held}\n{further}\n");
            let dir = tempfile::tempdir().unwrap();
            let script = dir.path().join("st.cmd");
            std::fs::write(&script, &lines).unwrap();
            for case in [script.to_str().unwrap(), "0", "2", "15"] {
                let ends = (Some(libc::SIGTERM), &[CALLBACKS][..]);
                case_of_this_test(case, lines.as_bytes(), &[FURTHER, CALLBACKS], ends);
            }
            return;
        }
        let case = case();
        let second = case.parse().ok();
        let third = a_third_runtime();
        let looks = Arc::new(AtomicUsize::new(0));
        let looked = looks.clone();
        let tells = third.handle().clone();
        let held = CommandDef::new(held, Vec::new(), "", move |_: &[_], _: &_| {
            let _entered = tells.enter();
            let (_, holds_last) = Slow::sigterm();
            std::mem::forget(holds_last);
            // Whoever sees it here first tells the run.
            assert_eq!(caught::arrivals(Terminate), 1);
            let before = looked.load(Ordering::Acquire);
            while looked.load(Ordering::Acquire) < before + 2 {
                std::thread::yield_now();
            }
            if let Some(second @ 1..) = second {
                // SAFETY: both are caught.
                assert_eq!(unsafe { libc::raise(second) }, 0);
            }
            Ok(CommandOutcome::Continue)
        });
        let further = CommandDef::new(further, Vec::new(), "", |_: &[_], _: &_| {
            println!("{FURTHER}");
            Ok(CommandOutcome::Continue)
        });
        let app = IocApplication::new().port(0);
        let app = match second {
            None => app
                .startup_script(&case)
                .register_startup_command(held)
                .register_startup_command(further),
            Some(_) => app
                .register_shell_command(held)
                .register_shell_command(further),
        };
        // It tells nobody of a signal.
        let mut callers = tokio::runtime::Builder::new_current_thread();
        callers.enable_time().build().unwrap().block_on(async {
            // As a server in the process does.
            catch(Terminate);
            let run = app.run(|config| {
                announce_serving("probe");
                config.run_shell(Vec::new())
            });
            let looks = async {
                loop {
                    looks.fetch_add(1, Ordering::AcqRel);
                    tokio::time::sleep(Duration::from_millis(1)).await;
                }
            };
            tokio::select! {
                biased;
                ended = run => panic!("the run returned: {ended:?}"),
                () = looks => {}
            }
        });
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
