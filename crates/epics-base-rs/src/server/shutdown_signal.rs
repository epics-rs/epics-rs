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
//! One owner answers each signal. An [`IocApplication`] answers both, as does
//! a program that calls [`set_application_owns`]; a server run without either
//! answers them itself ([`application_owns`]). A
//! SIGTERM drain, when configured, takes SIGTERM from either through a
//! [`TerminateClaim`].
//!
//! A process may answer one signal and go on, so [`received`] is for a `main`
//! that waits as long as its process runs. An [`IocApplication`] goes by the
//! signals that arrive once it has begun.
//!
//! [`IocApplication`]: crate::server::ioc_app::IocApplication

use crate::runtime::sync::Notify;
use std::sync::OnceLock;
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicUsize, Ordering};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ShutdownSignal {
    Terminate,
    Interrupt,
}

impl ShutdownSignal {
    /// The POSIX number, which is also what the exit status encodes.
    pub const fn number(self) -> i32 {
        match self {
            ShutdownSignal::Terminate => 15,
            ShutdownSignal::Interrupt => 2,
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

static APPLICATION: AtomicBool = AtomicBool::new(false);

/// Whether the application is answering SIGTERM and SIGINT, so a server it
/// runs must install nothing for them.
pub fn application_owns() -> bool {
    APPLICATION.load(Ordering::Acquire)
}

/// Answer SIGTERM and SIGINT in the application from here on, with [`recv`]
/// and then [`exit_if_received`].
pub fn set_application_owns() {
    APPLICATION.store(true, Ordering::Release);
}

/// Give both signals their default action back, so that the next one ends the
/// process at once. One that is ignored stays so. Does nothing on a target
/// without POSIX signals.
pub fn restore_default_action() {
    #[cfg(all(unix, tokio_backend))]
    for sig in [ShutdownSignal::Terminate, ShutdownSignal::Interrupt] {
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

async fn unclaimed() {
    loop {
        let freed = UNCLAIMED.notified();
        if CLAIMS.load(Ordering::Acquire) == 0 {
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
    let before = answered(sig).load(Ordering::Acquire);
    caught::install(sig);
    answer(sig, before).await;
}

/// Wait for the arrival of `sig` that follows the first `before`, and for the
/// claims on it to go.
async fn answer(sig: ShutdownSignal, before: usize) {
    caught::arrived(sig, before).await;
    if sig == ShutdownSignal::Terminate {
        unclaimed().await;
    }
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
    RECEIVED.store(ShutdownSignal::Terminate.number(), Ordering::Release);
}

/// The SIGTERM and SIGINT one [`IocApplication`] goes by: those that arrive
/// once it has begun, whoever else in the process answers them too.
///
/// [`IocApplication`]: crate::server::ioc_app::IocApplication
pub(crate) struct ApplicationSignals {
    /// How often SIGTERM and SIGINT had arrived when it began.
    before: [usize; 2],
    told: OnceLock<ShutdownSignal>,
}

impl ApplicationSignals {
    /// The application begins. A signal that nobody has answered by now is
    /// over as well, for it and for the servers it starts.
    pub(crate) fn begin() -> Self {
        set_application_owns();
        let before = [ShutdownSignal::Terminate, ShutdownSignal::Interrupt].map(|sig| {
            let before = caught::arrivals(sig);
            answered(sig).fetch_max(before, Ordering::AcqRel);
            before
        });
        ApplicationSignals {
            before,
            told: OnceLock::new(),
        }
    }

    /// [`recv`] for either signal, which installs nothing: one that nothing in
    /// this process catches ends it, as it ends a C IOC.
    pub(crate) async fn told(&self) -> ShutdownSignal {
        let [terminate, interrupt] = self.before;
        let sig = tokio::select! {
            biased;
            () = answer(ShutdownSignal::Interrupt, interrupt) => ShutdownSignal::Interrupt,
            () = answer(ShutdownSignal::Terminate, terminate) => ShutdownSignal::Terminate,
        };
        *self.told.get_or_init(|| sig)
    }

    /// The signal the application ends by, once [`Self::told`] has returned
    /// for it or a drain has taken it. A claim that goes without ending the
    /// process leaves it to [`Self::told`].
    pub(crate) fn ends_by(&self) -> Option<ShutdownSignal> {
        let [terminate, _] = self.before;
        let drains = CLAIMED.load(Ordering::Acquire) > terminate;
        let told = self.told.get().copied();
        told.or(drains.then_some(ShutdownSignal::Terminate))
    }
}

#[cfg(all(unix, tokio_backend))]
mod caught {
    use super::ShutdownSignal;
    use crate::runtime::sync::Notify;
    use std::future::Future;
    use std::pin::pin;
    use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
    use std::task::{Context, Wake, Waker};
    use tokio::signal::unix::{Signal, SignalKind, signal};

    /// What this process does with one signal.
    enum Catch {
        /// Nothing is installed; the disposition is the one it started with.
        Untouched,
        /// Started with `SIG_IGN`, and left so.
        Ignored,
        /// Caught by the one stream that sees its arrivals, so that each is
        /// counted once.
        Installed { stream: Signal, arrivals: usize },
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

    fn open(sig: ShutdownSignal) -> Option<Signal> {
        let kind = match sig {
            ShutdownSignal::Terminate => SignalKind::terminate(),
            ShutdownSignal::Interrupt => SignalKind::interrupt(),
        };
        signal(kind)
            .inspect_err(|e| tracing::warn!(error = %e, ?sig, "cannot install the signal handler"))
            .ok()
    }

    /// Catch `sig` from here on, unless the process started with it ignored.
    pub(super) fn install(sig: ShutdownSignal) {
        let mut state = catch(sig);
        if let Catch::Untouched = *state {
            if super::disposition(sig.number()) == Some(libc::SIG_IGN) {
                *state = Catch::Ignored;
            } else if let Some(stream) = open(sig) {
                *state = Catch::Installed {
                    stream,
                    arrivals: 0,
                };
                ARRIVED.notify_waiters();
            }
        }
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

    /// How often `sig` has arrived since it was first caught, and
    /// [`ARRIVED`] is notified when that goes up.
    pub(super) fn arrivals(sig: ShutdownSignal) -> usize {
        let mut state = catch(sig);
        let Catch::Installed { stream, arrivals } = &mut *state else {
            return 0;
        };
        let waker = Waker::from(Arc::new(WakeAll));
        let mut look = Context::from_waker(&waker);
        // A task out of budget is told nothing has arrived.
        while pin!(tokio::task::unconstrained(stream.recv()))
            .poll(&mut look)
            .is_ready()
        {
            *arrivals += 1;
        }
        *arrivals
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

    pub(super) fn arrivals(_sig: ShutdownSignal) -> usize {
        0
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

    pub(super) fn arrivals(_sig: ShutdownSignal) -> usize {
        0
    }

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
/// of "an application goes by the signals after its beginning": one answered or
/// not before it, and one that a claim takes, serves or leaves.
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
        // SAFETY: a signal to this process, which catches it.
        assert_eq!(unsafe { libc::kill(libc::getpid(), libc::SIGTERM) }, 0);
    }

    /// Returns once a SIGTERM raised before the call has been handed out.
    async fn delivered() {
        use tokio::signal::unix::{SignalKind, signal};
        let mut later = signal(SignalKind::user_defined1()).unwrap();
        // SAFETY: as in `sigterm`.
        assert_eq!(unsafe { libc::kill(libc::getpid(), libc::SIGUSR1) }, 0);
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
    async fn an_application_goes_by_no_sigterm_from_before_it() {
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
            let application = ApplicationSignals::begin();
            let mut told = pin!(async { _ = application.told().await });
            assert!(is_waiting(&mut told).await, "answered: {answered}");
            assert_eq!(application.ends_by(), None, "answered: {answered}");
            assert!(is_waiting(&mut pin!(recv(Terminate))).await);
            sigterm();
            ends(told, "the application").await;
            assert_eq!(application.ends_by(), Some(Terminate));
        }
    }

    #[epics_macros_rs::epics_test]
    async fn an_application_ends_by_the_sigterm_a_claim_takes_from_it() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let earlier = TerminateClaim::new();
        sigterm();
        delivered().await;
        let application = ApplicationSignals::begin();
        ends(recv_claimed(&earlier), "the earlier claim").await;
        assert_eq!(application.ends_by(), None, "one from before it");
        let claim = TerminateClaim::new();
        let mut told = pin!(async { _ = application.told().await });
        sigterm();
        delivered().await;
        assert!(is_waiting(&mut told).await, "the claims are held");
        assert_eq!(application.ends_by(), None, "nobody has taken it");
        ends(recv_claimed(&claim), "the claim").await;
        assert_eq!(application.ends_by(), Some(Terminate));
        assert!(is_waiting(&mut told).await, "the claims are held");
        drop((earlier, claim));
        ends(told, "the application").await;
    }

    #[epics_macros_rs::epics_test]
    async fn an_application_catches_nothing_by_waiting() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let application = ApplicationSignals::begin();
        let mut told = pin!(async { _ = application.told().await });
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
