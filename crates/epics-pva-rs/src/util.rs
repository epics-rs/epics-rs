//! Small utility types — Rust-idiom analogues of the pvxs `util.h`
//! helpers. Most are thin convenience wrappers rather than
//! load-bearing infrastructure.
//!
//! `pvxs::ServerGUID`, `pvxs::Escaper`, `pvxs::Indented`,
//! `pvxs::Detailed`, `pvxs::SigInt`, `pvxs::Timer`, `pvxs::MPMCFIFO`
//! have named analogues here. Several are deliberately simplified
//! rather than 1:1 — `Detailed` is a bool not a level, `Timer` is
//! periodic-only, `Indented` is value-passing not an RAII stream
//! guard, `ServerGuid` is a plain alias not a distinct type; see each
//! type's docs. The existing internal [`epics_base_rs::runtime::sync::mpsc`] /
//! [`tokio::time`] facilities cover the "MPMCFIFO" and timer roles for
//! production code paths.
//!
//! These types are intentionally minimal — they exist for code
//! authored against pvxs whose `using namespace pvxs;` translation
//! to Rust expects them to be present. None of them are used on the
//! hot path of the client or server; if you want raw concurrency
//! primitives, prefer `epics_base_rs::runtime::sync::mpsc` / `parking_lot::Mutex`
//! directly.

#[cfg(tokio_backend)]
use epics_base_rs::server::shutdown_signal::{self, RunAlone, ShutdownSignal};
use std::fmt;

/// Server identity emitted in BEACON / SEARCH_RESPONSE frames.
/// 12-byte opaque token chosen per server-instance. A plain alias, not
/// a distinct type — pvxs `ServerGUID` is a `struct` with its own
/// formatting `operator<<`; the rest of this crate uses bare `[u8; 12]`.
pub type ServerGuid = [u8; 12];

/// `<<` adapter that escapes a C-style string for safe logging.
/// Mirrors `pvxs::Escaper` (`util.cpp` `operator<<`): C short escapes
/// for `\a \b \f \n \r \t \v \\ \' \"`, printable bytes (`0x20..=0x7e`)
/// verbatim, everything else as `\xNN` (lowercase hex).
pub struct Escaper<'a>(pub &'a [u8]);

impl fmt::Display for Escaper<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for &b in self.0 {
            match b {
                0x07 => f.write_str("\\a")?, // bell
                0x08 => f.write_str("\\b")?, // backspace
                0x0c => f.write_str("\\f")?, // form feed
                b'\n' => f.write_str("\\n")?,
                b'\r' => f.write_str("\\r")?,
                b'\t' => f.write_str("\\t")?,
                0x0b => f.write_str("\\v")?, // vertical tab
                b'\\' => f.write_str("\\\\")?,
                b'\'' => f.write_str("\\'")?,
                b'"' => f.write_str("\\\"")?,
                0x20..=0x7e => fmt::Write::write_char(f, b as char)?,
                _ => write!(f, "\\x{b:02x}")?,
            }
        }
        Ok(())
    }
}

/// Indent-prefix helper for nested `format()` / `report()` output.
/// Its `Display` writes the leading indent (`level * spaces_per_level`
/// spaces) once — it does **not** see the content, so it cannot
/// reindent interior newlines; emit it at the start of each line
/// yourself (or via [`Indented::prefix`]).
///
/// Use is "stateful inside a single closure" — track the current
/// indent yourself and pass to nested formatters. The pvxs original
/// is an RAII guard that pushes/pops thread-local stream state, which
/// doesn't translate cleanly to Rust's borrow model; this is the
/// value-passing variant.
pub struct Indented {
    pub level: usize,
    pub spaces_per_level: usize,
}

impl Indented {
    pub fn new(level: usize) -> Self {
        Self {
            level,
            spaces_per_level: 2,
        }
    }

    pub fn deeper(&self) -> Self {
        Self {
            level: self.level + 1,
            spaces_per_level: self.spaces_per_level,
        }
    }

    pub fn prefix(&self) -> String {
        " ".repeat(self.level * self.spaces_per_level)
    }
}

impl fmt::Display for Indented {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for _ in 0..(self.level * self.spaces_per_level) {
            f.write_str(" ")?;
        }
        Ok(())
    }
}

/// Toggle "show every sub-field" mode for stream-insertion display.
/// A simplified analogue of `pvxs::Detailed`, which carries an integer
/// detail *level* (`Detailed::level(strm)`); this collapses that to an
/// on/off bool and cannot express graded verbosity. `Display` impls
/// that vary on it should take it as an explicit parameter rather than
/// relying on thread-local state (Rust idiom).
#[derive(Debug, Default, Clone, Copy)]
pub struct Detailed(pub bool);

/// Catches SIGINT and SIGTERM from its creation, as pvxs `SigInt` does, so
/// callers can `await` the first of them.
///
/// Unlike pvxs's, dropping it does not restore the previous disposition:
/// the handlers stay, so that neither a later SIGTERM nor a later SIGINT
/// does anything unless the program answers it. The run of a CA server or a
/// gateway that the program still holds ends the process by either signal, so
/// drop it before work that takes longer than a few seconds.
///
/// `tokio_backend`, and structurally rather than by doc comment:
/// [`SigInt::new`] spawns a task, so calling it with no reactor panics
/// (standard `tokio::spawn` precondition). That is true of a host
/// `exec_backend` build as much as of RTEMS, which is why the predicate is the
/// backend and not the target — the embedded reason (tokio is built there
/// without the `signal` feature; it pulls signal-hook-registry, which newlib
/// cannot compile, design doc §8.1) is a strictly narrower case of it.
#[cfg(tokio_backend)]
pub struct SigInt {
    triggered: tokio_util::sync::CancellationToken,
    task: tokio::task::JoinHandle<()>,
    _alone: RunAlone,
}

#[cfg(tokio_backend)]
impl SigInt {
    pub fn new() -> std::sync::Arc<Self> {
        use futures_util::FutureExt as _;

        let triggered = tokio_util::sync::CancellationToken::new();
        let trigger = triggered.clone();
        let alone = RunAlone::begin(ShutdownSignal::BOTH, &[]);
        let trap = trap_signals(move || {
            shutdown_signal::taken_by_the_program();
            trigger.cancel();
        });
        // Before the trap: one the process started with ignored is known by it.
        alone.catch();
        let mut trap = Box::pin(trap.fuse());
        // The first poll sets the handlers.
        let _ = trap.as_mut().now_or_never();
        let task = tokio::spawn(trap);
        std::sync::Arc::new(Self {
            triggered,
            task,
            _alone: alone,
        })
    }

    /// Block until SIGINT or SIGTERM (Ctrl-C on Windows) is received; at
    /// once when it already was.
    pub async fn wait(&self) {
        self.triggered.cancelled().await;
    }
}

#[cfg(tokio_backend)]
impl Drop for SigInt {
    fn drop(&mut self) {
        self.task.abort();
    }
}

/// Calls `told` for each SIGINT and SIGTERM, one the process inherited ignored
/// too: pvxs traps both whatever their disposition was, so a tool that a script
/// put in the background still ends on SIGINT. The call begins it, whoever
/// catches them before the first poll sets the handlers.
#[cfg(all(unix, tokio_backend))]
fn trap_signals(told: impl Fn()) -> impl Future<Output = ()> {
    use epics_base_rs::runtime::signal::{arrivals, signal_after};
    use tokio::signal::unix::SignalKind;
    let from =
        [SignalKind::interrupt(), SignalKind::terminate()].map(|kind| (kind, arrivals(kind)));
    async move {
        let [interrupt, terminate] = from.map(|(kind, before)| signal_after(kind, before));
        let (Ok(mut interrupt), Ok(mut terminate)) = (interrupt, terminate) else {
            return;
        };
        loop {
            tokio::select! {
                Some(()) = interrupt.recv() => {}
                Some(()) = terminate.recv() => {}
                else => return,
            }
            told();
        }
    }
}

#[cfg(all(not(unix), tokio_backend))]
async fn trap_signals(told: impl Fn()) {
    while epics_base_rs::runtime::signal::ctrl_c().await.is_ok() {
        told();
    }
}

/// Periodic timer — a thin wrapper over the seam's
/// [`Interval`](epics_base_rs::runtime::task::Interval).
/// Unlike pvxs `Timer` it offers only the periodic role: there is no
/// one-shot constructor and no `cancel()` (drop the `Timer` to stop
/// ticking). Prefer `runtime::task::interval` / `sleep` directly in new
/// code; this exists to give the public surface a named type.
pub struct Timer {
    interval: epics_base_rs::runtime::task::Interval,
}

impl Timer {
    pub fn periodic(period: epics_base_rs::runtime::task::Period) -> Self {
        Self {
            interval: epics_base_rs::runtime::task::interval(period),
        }
    }

    pub async fn tick(&mut self) {
        self.interval.tick().await;
    }
}

/// Multi-producer / multi-consumer FIFO. pvxs's
/// `MPMCFIFO` is essentially what `epics_base_rs::runtime::sync::mpsc` already
/// provides; this newtype is a clarifying re-export rather than
/// a re-implementation.
pub use epics_base_rs::runtime::sync::mpsc::{
    UnboundedReceiver as MpmcReceiver, UnboundedSender as MpmcSender,
    unbounded_channel as mpmc_fifo,
};

#[cfg(test)]
mod tests {
    use super::*;

    /// A plain `std::thread` with no runtime entered still ticks.
    #[test]
    fn a_timer_on_a_thread_with_no_runtime_ticks() {
        std::thread::spawn(|| {
            epics_base_rs::runtime::task::block_on_sync(async {
                let mut timer = Timer::periodic(epics_base_rs::runtime::task::Period::from_millis(
                    std::num::NonZeroU64::new(5).unwrap(),
                ));
                timer.tick().await;
                timer.tick().await;
            })
            .expect("no runtime is entered on this thread")
        })
        .join()
        .expect("a Timer needs no runtime");
    }

    #[test]
    fn escaper_roundtrips_printable() {
        let s = Escaper(b"hello world").to_string();
        assert_eq!(s, "hello world");
    }

    #[test]
    fn escaper_escapes_nonprintable() {
        let s = Escaper(b"a\xfb\nb").to_string();
        assert_eq!(s, "a\\xfb\\nb");
    }

    #[test]
    fn escaper_escapes_quote_and_backslash() {
        let s = Escaper(b"\"\\").to_string();
        assert_eq!(s, "\\\"\\\\");
    }

    #[test]
    fn escaper_uses_c_short_escapes_like_pvxs() {
        // pvxs util.cpp emits short escapes for these control bytes
        // (not \xNN) and escapes the single quote.
        assert_eq!(Escaper(b"\x07\x08\x0c\x0b").to_string(), "\\a\\b\\f\\v");
        assert_eq!(Escaper(b"'").to_string(), "\\'");
    }

    #[test]
    fn indented_prefix_uses_two_spaces_default() {
        let i = Indented::new(2);
        assert_eq!(i.prefix(), "    ");
    }

    #[test]
    fn indented_deeper_increments_level() {
        let i = Indented::new(1);
        let d = i.deeper();
        assert_eq!(d.level, 2);
        assert_eq!(d.spaces_per_level, i.spaces_per_level);
    }

    #[test]
    fn detailed_default_is_false() {
        let d = Detailed::default();
        assert!(!d.0);
    }

    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn sigint_waits_without_spurious_fire_and_drops_clean() {
        let sig = SigInt::new();
        // No Ctrl-C arrives, so wait() must not complete in the window.
        let r = tokio::time::timeout(std::time::Duration::from_millis(50), sig.wait()).await;
        assert!(r.is_err(), "wait() must not fire without a signal");
        // RAII: dropping aborts the background task, must not panic.
        drop(sig);
    }

    #[cfg(all(unix, tokio_backend))]
    #[tokio::test]
    async fn a_signal_before_the_wait_ends_it() {
        if own_process::rerun_on_loopback() {
            return;
        }
        // SAFETY: this process runs this test alone. A script's background
        // job starts with SIGINT ignored.
        unsafe {
            libc::signal(libc::SIGINT, libc::SIG_IGN);
            libc::signal(libc::SIGTERM, libc::SIG_DFL);
        }
        for signal in [libc::SIGINT, libc::SIGTERM] {
            let trap = SigInt::new();
            // SAFETY: `raise` has no preconditions.
            assert_eq!(unsafe { libc::raise(signal) }, 0);
            let ended = tokio::time::timeout(fact_budget::FACT_BUDGET, trap.wait()).await;
            ended.expect("still waiting");
        }
    }

    /// Between [`RunAlone::catch`] and the first poll, as in [`SigInt::new`].
    #[cfg(all(unix, tokio_backend))]
    #[tokio::test]
    async fn a_signal_before_the_first_poll_of_the_trap_is_told() {
        use futures_util::FutureExt as _;
        if own_process::rerun_on_loopback() {
            return;
        }
        let alone = RunAlone::begin(ShutdownSignal::BOTH, &[]);
        for signal in [libc::SIGINT, libc::SIGTERM] {
            // SAFETY: this process runs this test alone.
            unsafe { libc::signal(signal, libc::SIG_DFL) };
        }
        let told = std::cell::Cell::new(0);
        let traps =
            [libc::SIGINT, libc::SIGTERM].map(|_| trap_signals(|| told.set(told.get() + 1)));
        alone.catch();
        for (signal, trap) in [libc::SIGINT, libc::SIGTERM].into_iter().zip(traps) {
            told.set(0);
            // SAFETY: `raise` has no preconditions.
            assert_eq!(unsafe { libc::raise(signal) }, 0);
            assert!(trap.now_or_never().is_none());
            assert!(told.get() > 0, "{signal}");
        }
    }

    #[cfg(all(unix, tokio_backend))]
    #[tokio::test]
    async fn the_signals_after_a_server_run_alone_are_its_callers() {
        if own_process::rerun_on_loopback() {
            return;
        }
        drop(RunAlone::begin(ShutdownSignal::BOTH, ShutdownSignal::BOTH));
        let trap = SigInt::new();
        for signal in [libc::SIGTERM, libc::SIGINT] {
            // SAFETY: `raise` has no preconditions, and this process runs this
            // test alone.
            assert_eq!(unsafe { libc::raise(signal) }, 0);
            let ended = tokio::time::timeout(fact_budget::FACT_BUDGET, trap.wait()).await;
            ended.expect("still waiting");
        }
        // absence-window: a save, longer than a run may take over a signal.
        tokio::time::sleep(shutdown_signal::TAKES_UP + std::time::Duration::from_secs(1)).await;
    }
}
