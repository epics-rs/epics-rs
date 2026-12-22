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
//! [`IocApplication`]: crate::server::ioc_app::IocApplication

use crate::runtime::sync::Notify;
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

static CLAIMS: AtomicUsize = AtomicUsize::new(0);
/// Notified when the last claim is dropped.
static UNCLAIMED: Notify = Notify::const_new();

/// SIGTERM is a drain's while this is held: [`recv`] does not return for it,
/// and the holder waits with [`recv_claimed`] instead. Made on a tokio
/// runtime, it catches SIGTERM from here on, before the first wait.
pub struct TerminateClaim(());

impl TerminateClaim {
    pub fn new() -> Self {
        CLAIMS.fetch_add(1, Ordering::AcqRel);
        catch(ShutdownSignal::Terminate);
        TerminateClaim(())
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
    #[cfg(all(unix, tokio_backend))]
    if tokio::runtime::Handle::try_current().is_ok() {
        caught::install(sig);
    }
    #[cfg(not(all(unix, tokio_backend)))]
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
/// A signal caught once stays arrived, so every wait for it returns, also one
/// begun later: it asks for the process's end, which it can do only once.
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
    arrived(sig).await;
    if sig == ShutdownSignal::Terminate {
        unclaimed().await;
    }
    RECEIVED.store(sig.number(), Ordering::Release);
}

/// [`recv`] for SIGTERM, for the holder of `_claim`.
pub async fn recv_claimed(_claim: &TerminateClaim) {
    arrived(ShutdownSignal::Terminate).await;
    RECEIVED.store(ShutdownSignal::Terminate.number(), Ordering::Release);
}

#[cfg(all(unix, tokio_backend))]
use caught::arrived;

#[cfg(all(unix, tokio_backend))]
mod caught {
    use super::ShutdownSignal;
    use std::sync::{Mutex, MutexGuard, PoisonError};
    use std::task::{Context, Waker};
    use tokio::signal::unix::{Signal, SignalKind, signal};

    /// What this process does with one signal.
    enum Catch {
        /// Nothing is installed; the disposition is the one it started with.
        Untouched,
        /// Started with `SIG_IGN`, and left so.
        Ignored,
        /// Caught by this stream, which holds an arrival nobody waited for.
        Installed(Signal),
        Arrived,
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
                *state = Catch::Installed(stream);
            }
        }
    }

    /// Return once `sig` has arrived since it was first caught; at once if it
    /// already has.
    pub(super) async fn arrived(sig: ShutdownSignal) {
        install(sig);
        let woken = {
            let mut state = catch(sig);
            match &mut *state {
                Catch::Arrived => return,
                Catch::Untouched | Catch::Ignored => None,
                Catch::Installed(stream) => {
                    // Opened before the look at the kept stream, so an arrival
                    // is seen by one of the two.
                    let own = open(sig);
                    let mut look = Context::from_waker(Waker::noop());
                    if stream.poll_recv(&mut look).is_ready() {
                        *state = Catch::Arrived;
                        return;
                    }
                    own
                }
            }
        };
        match woken {
            Some(mut own) => {
                own.recv().await;
            }
            None => std::future::pending().await,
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

#[cfg(all(not(unix), tokio_backend))]
async fn arrived(sig: ShutdownSignal) {
    match sig {
        ShutdownSignal::Interrupt => {
            if tokio::signal::ctrl_c().await.is_err() {
                std::future::pending::<()>().await;
            }
        }
        ShutdownSignal::Terminate => std::future::pending::<()>().await,
    }
}

#[cfg(not(tokio_backend))]
async fn arrived(_sig: ShutdownSignal) {
    std::future::pending::<()>().await;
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
/// that goes without serving it.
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
