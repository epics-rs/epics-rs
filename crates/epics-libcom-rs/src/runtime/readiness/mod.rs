//! Socket readiness for the targets with no mio selector — a poll thread, an
//! armed set, and an `AsyncRead`/`AsyncWrite` adapter over a non-blocking fd.
//!
//! # Why this exists at all
//!
//! `mio` has no selector for the embedded triple. Measured against mio 1.2.3
//! with `-Zbuild-std`: `armv7-rtems-eabihf` fails at `error[E0583]: file not
//! found for module 'selector'`, because `mio/src/sys/unix/mod.rs` maps
//! `target_os` to a selector file and RTEMS appears in none of its lists.
//! Forcing mio's own escape hatches (`mio_unsupported_force_poll_poll`,
//! `mio_unsupported_force_waker_pipe`) gets it down to 8 errors, all of them
//! missing `libc` items — so the path through mio is a set of PRs across three
//! upstream crates, not a build flag. Until those land this module is the
//! readiness layer.
//!
//! It is deliberately **not** a mio clone. It carries exactly what a PVA
//! server connection needs: level-triggered read/write readiness on sockets,
//! one waker per direction, and nothing else — no edge triggering, no
//! `Interest` bitsets, no cross-thread registration of foreign event sources.
//!
//! # The armed set is owned by the poll thread, and nothing else
//!
//! > **MUST** an armed interest is one-shot: the poll thread removes
//! > `(fd, direction)` from the armed set *before* it wakes that direction's
//! > waker, and only the task that then observed `WouldBlock` may arm it
//! > again.
//! > **MUST NOT** any path remove an fd from the armed set other than
//! > `Inner::let_go` (`StreamInner`'s `Drop`, [`ReadyStream::detach`]) and
//! > the one-shot removal above — and no fd may be closed while the kernel is
//! > still watching it, which is why the poll thread is the one that closes
//! > it, or hands it back.
//!
//! The first half is what keeps the poll thread from spinning: a
//! level-triggered backend reports a readable socket on every wait until the
//! bytes are consumed, so an interest that survived its own wake-up would
//! re-report immediately and burn the CPU that a reactor exists to save. The
//! second half is what keeps it correct: an fd left in a `select` set past
//! `close(2)` is `EBADF` from the next call — at entry on Linux, on every
//! rescan under the BSD `kern_select` libbsd carries — and a number the kernel
//! may since have handed to a different socket. So dropping the last handle to
//! a stream does not close its socket. It hands the socket to the poll thread,
//! which closes it in the same `wait` that takes the fd out of the kernel's
//! sets — after the removal and before it blocks — and a socket the kernel was
//! never told about is closed on the spot, there being nothing to remove
//! first. The order holds by construction rather than by convention: nothing
//! else holds the socket once the last handle is gone, and the delete and the
//! close travel in one changelist.
//!
//! The other paths that take an fd out are each one of those two.
//! `Inner::wake_parked`, after a wait that failed in a way that can clear,
//! is the one-shot removal for every direction at once. `Inner::refuse` is
//! the one-shot removal of an arm the kernel refused, and so never watched,
//! and the end of the `let_go` of a socket behind one, whose delete has
//! nothing left to remove. `Inner::retire`, run as the poll thread stops, is
//! both for every fd: it wakes each parked task, and closes each socket a
//! `let_go` left for a delete, now that no wait is left to watch it.
//!
//! One-shot arming is also what makes registering *after* a `WouldBlock` race-
//! free. Between the failed read and the arm, the peer may have sent the byte
//! that would have woken us; a level-triggered backend still reports the
//! socket ready on the very next wait, so the wake-up cannot be lost. An
//! edge-triggered backend would need the arm to precede the read attempt, and
//! that is the ordering this module does not use. `EV_CLEAR` is therefore
//! banned for socket interests in the kqueue backend; the one place it appears
//! there is the `EVFILT_USER` wake, which carries no readiness to lose.
//!
//! # Waiting is (changes in, ready set out)
//!
//! This is libevent's `eventop` split — `add` and `del` accumulate, `dispatch`
//! submits — which is what pvxs runs under on every platform it supports, and
//! what this module now follows. `Backend::wait` takes the changes since the
//! last call rather than the armed set, so a registration placed once stays in
//! the kernel until this module deletes it and a wait with nothing to change
//! submits an empty changelist. The cost of a wait is then the number of
//! *transitions*, where the whole-set resubmission it replaces charged the
//! number of armed fds on every call whether or not any of them had moved. On
//! `armv7-rtems-eabihf` that is worth 3.7x to `kqueue` at 112 held
//! connections and nothing at all to `select`, which re-registers every
//! watched fd inside the kernel on every call because `select(2)` has nowhere
//! to remember one between calls — a cost no changelist can reach. The kqueue
//! backend's doc carries the table.
//!
//! The one-shot rule above is what produces most of those transitions:
//! delivering `(fd, direction)` queues that direction's delete, and the task's
//! re-arm after its next `WouldBlock` queues the add. Two changes per
//! readiness event, and on a busy connection the only two.
//!
//! `Change`es accumulate under the same lock as the armed set, so the kernel
//! hears about a transition in the order the armed set recorded it. That is
//! what makes the awkward case — an fd closed and handed straight back out to
//! the next connection — fall out of the design rather than need handling, and
//! it is why both of libevent's `changelist` rules come along:
//!
//! - An add over a pending delete stays an add and never collapses to a
//!   no-op, because that delete may name an fd that has since closed and come
//!   back as a different socket under the same number.
//! - A delete of an interest the kernel was never told about *is* a no-op.
//!   `Direction::registered` is what tells the two apart, and dropping the
//!   pair is what keeps kqueue from reporting a spurious event for an
//!   add-then-delete that never left this process.
//!
//! A delete that misses in the kernel is ordinary rather than exceptional on
//! `kqueue`: that backend closes the socket before the `kevent` call carrying
//! the delete, because the same call also blocks and a close after it would
//! wait for the next wake-up; `close(2)` drops the knotes itself, so the
//! delete then finds nothing, and the backend ignores that. A socket handed
//! back to [`ReadyStream::detach`] is not closed, so it leaves after the
//! `kevent` that deletes its knotes, and that call does not block. `select`
//! closes after clearing the bits and before blocking, which is the order its
//! kernel-side scan needs.
//!
//! New registrations arriving while the thread is blocked in the syscall are
//! what `Backend::interrupt` is for; it is the only reason this module needs
//! a self-pipe (`select`, `poll`) or a user event (`kqueue`).

// RTEMS-EXEC-MODEL-ALLOW(10): the ten poller tests park a `tokio::spawn`ed
// task on a `ReadyStream` half or a `ReadyDatagram`, so the property under test is that the poller
// wakes a tokio task — the tokio flavor is the subject, not an accident. They
// run on the driver `#[tokio::test]` builds and pass in the exec-backend suite
// (measured: `EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run
// -p epics-libcom-rs -E 'test(/runtime::readiness::/)'`, 34/34).

use std::collections::HashMap;
use std::io;
use std::mem::ManuallyDrop;
use std::net::TcpStream;
use std::os::fd::{AsRawFd, OwnedFd, RawFd};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::task::Waker;

#[cfg(target_os = "rtems")]
mod kqueue;
#[cfg(not(target_os = "rtems"))]
mod poll;
#[cfg(any(target_os = "rtems", test))]
mod select;
mod wake_pipe;

/// Which backend a poller waits on, decided once at construction.
///
/// Both arms are compiled on RTEMS rather than `cfg`-ed apart, so a type error
/// in either fails the RTEMS gate; the choice between them is a runtime one
/// because the fact it turns on — the BSP's own RTEMS version — is only
/// knowable at runtime. See `rtems_kqueue_usable`.
enum ActiveBackend {
    #[cfg(target_os = "rtems")]
    Select(select::SelectBackend),
    #[cfg(target_os = "rtems")]
    Kqueue(kqueue::KqueueBackend),
    #[cfg(not(target_os = "rtems"))]
    Poll(poll::PollBackend),
}

impl ActiveBackend {
    /// Choose, open, and say which — on RTEMS, where there is a choice.
    ///
    /// The line is an `eprintln!` from the construction path because the
    /// RTEMS target has no iocsh to ask afterwards, and a
    /// diagnostic that reports which guarantee the process got must not
    /// itself depend on a `tracing` subscriber being installed and unfiltered.
    /// It is printed after the backend opened, so it never names one that
    /// failed.
    ///
    /// Reporting the *reason* beside the choice is what makes the line
    /// actionable — "select (RTEMS 6.0, EPICS_RTEMS_KQUEUE unset)" names the
    /// variable to set — and [`rtems_kqueue_usable`] returns both from one
    /// call so the reason cannot drift from the rule that was applied.
    #[cfg(target_os = "rtems")]
    fn new(poller: &str) -> io::Result<Self> {
        let (usable, why) = rtems_kqueue_usable();
        let (backend, name) = if usable {
            (Self::Kqueue(kqueue::KqueueBackend::new(poller)?), "kqueue")
        } else {
            (Self::Select(select::SelectBackend::new(poller)?), "select")
        };
        crate::stderr_println!("epics-rs: readiness poller {poller}: {name} backend ({why})");
        Ok(backend)
    }

    /// No choice to report: `poll` is the only backend off RTEMS.
    #[cfg(not(target_os = "rtems"))]
    fn new(poller: &str) -> io::Result<Self> {
        Ok(Self::Poll(poll::PollBackend::new(poller)?))
    }
}

impl Backend for ActiveBackend {
    fn wait(
        &self,
        changes: &[Change],
        closing: &mut Vec<Leaving>,
        ready: &mut Vec<(RawFd, Interest)>,
        refused: &mut Vec<(Change, io::Error)>,
    ) -> io::Result<()> {
        match self {
            #[cfg(target_os = "rtems")]
            Self::Select(b) => b.wait(changes, closing, ready, refused),
            #[cfg(target_os = "rtems")]
            Self::Kqueue(b) => b.wait(changes, closing, ready, refused),
            #[cfg(not(target_os = "rtems"))]
            Self::Poll(b) => b.wait(changes, closing, ready, refused),
        }
    }

    fn interrupt(&self) {
        match self {
            #[cfg(target_os = "rtems")]
            Self::Select(b) => b.interrupt(),
            #[cfg(target_os = "rtems")]
            Self::Kqueue(b) => b.interrupt(),
            #[cfg(not(target_os = "rtems"))]
            Self::Poll(b) => b.interrupt(),
        }
    }
}

#[cfg(target_os = "rtems")]
unsafe extern "C" {
    /// `rtems/version.h:90,97`. Defined in `librtemscpu.a` on both prefixes
    /// `scripts/rtems-bsp.sh` builds (`nm --defined-only`: `T
    /// rtems_version_major`), and absent from `libc`.
    fn rtems_version_major() -> libc::c_int;
    fn rtems_version_minor() -> libc::c_int;
}

/// pvxs's rule, applied to the BSP this image actually booted on.
///
/// pvxs gates kqueue at RTEMS 6.3 (`> 6.2`) — epics-base/pvxs#197 — because
/// the RTEMS 5-era workaround below that version steers libevent onto a `poll`
/// backend that never blocks on this BSP. The version is read at runtime, not
/// at build time, because a branch build reports its series' development
/// version (7.0.0 on main, 6.0.0 on the 6 branch) and only the running system
/// knows which one it is.
///
/// `EPICS_RTEMS_KQUEUE` overrides the rule in both directions. A series-6
/// prefix built by `scripts/rtems-bsp.sh` carries the libbsd and kernel fixes
/// the rule is a proxy for — the script asserts they are in the tree it builds
/// — yet reports 6.0.0, so that prefix's `epics-rs-env.sh` sets
/// `EPICS_RTEMS_KQUEUE=1` for exactly that case. It is read here in the
/// *target* process, so what carries it is the boot command line
/// (`epics_rtems_boot::boot_args`); `scripts/embedded-image.sh` bakes the
/// build environment's value into the image for that reason.
///
/// Returns the reason beside the answer so the line
/// [`ActiveBackend::new`] prints names the rule that was actually applied.
#[cfg(target_os = "rtems")]
fn rtems_kqueue_usable() -> (bool, String) {
    if let Some(raw) = super::env::get_lossy("EPICS_RTEMS_KQUEUE") {
        if let Some(forced) = parse_override(&raw) {
            return (forced, format!("EPICS_RTEMS_KQUEUE={}", raw.trim()));
        }
        // Not a third answer (see `parse_override`), but the operator set
        // something and is owed the reason it did nothing.
        crate::stderr_println!(
            "epics-rs: EPICS_RTEMS_KQUEUE={} is neither 1/yes/true nor 0/no/false; \
             the RTEMS version rule decides",
            raw.trim()
        );
    }
    // SAFETY: both are argument-free integer returns from librtemscpu.
    let (major, minor) = unsafe { (rtems_version_major(), rtems_version_minor()) };
    let usable = major > 6 || (major == 6 && minor > 2);
    (
        usable,
        format!("RTEMS {major}.{minor}, EPICS_RTEMS_KQUEUE unset"),
    )
}

/// The override's spellings. `scripts/rtems-bsp.sh` writes `1`; a value that
/// is none of these is not a third answer, so it falls through to the version
/// rule rather than being read as one direction or the other.
#[cfg(target_os = "rtems")]
fn parse_override(raw: &str) -> Option<bool> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "1" | "yes" | "true" => Some(true),
        "0" | "no" | "false" => Some(false),
        _ => None,
    }
}

/// The direction a task is waiting on. One waker per direction per fd — a PVA
/// connection has one reader and one writer, and they are different tasks.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Interest {
    Read,
    Write,
}

/// The largest fd the RTEMS backends can wait on, as a bit index into the
/// `select` fd set; the hosts' `poll` backend has no such bound.
///
/// `select` addresses fds by bit position, so the cost of a high fd is a larger
/// bitmap and nothing else. 4096 covers the embedded triple with room: RTEMS
/// sizes its own set from `CONFIGURE_MAXIMUM_FILE_DESCRIPTORS`. An fd at or
/// above this is refused at registration rather than silently dropped,
/// because a dropped interest is a connection that hangs forever.
pub const FD_CAPACITY: usize = 4096;

/// One thing to tell the kernel about one direction on one fd — libevent's
/// `EV_CHANGE_ADD` / `EV_CHANGE_DEL`, narrowed to the one direction it names.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Change {
    fd: RawFd,
    interest: Interest,
    action: Action,
}

/// Which way a [`Change`] goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Action {
    /// Start watching `(fd, interest)`, or re-affirm a watch already placed.
    Arm,
    /// Stop watching it.
    Disarm,
}

/// Refuse an fd this module cannot address, rather than dropping it silently.
///
/// Shared by both RTEMS backends because both have the same limit for the
/// same reason: [`FD_CAPACITY`] is the `select` bitmap's width, and a poller
/// whose two backends disagreed about which fds it accepts would fail
/// differently depending on which one the target picked.
#[cfg(any(target_os = "rtems", test))]
fn check_fd(fd: RawFd) -> io::Result<()> {
    if fd < 0 || (fd as usize) >= FD_CAPACITY {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            format!("fd {fd} is beyond the readiness poller's {FD_CAPACITY}-fd capacity"),
        ));
    }
    Ok(())
}

/// Refuse at registration an fd the backend could not wait on, so the
/// refusal reaches that socket's owner instead of failing the poll thread's
/// next wait.
#[cfg(target_os = "rtems")]
fn admit(fd: RawFd) -> io::Result<()> {
    check_fd(fd)
}

/// The hosts' `poll` waits on any fd a socket can have.
#[cfg(not(target_os = "rtems"))]
fn admit(_fd: RawFd) -> io::Result<()> {
    Ok(())
}

/// What a backend must do. Two calls, both from the poll thread except
/// [`Backend::interrupt`], which is called from whichever thread arms an
/// interest.
trait Backend: Send + Sync + 'static {
    /// Apply `changes`, drop every [`Leaving`] in `closing` (closing its
    /// socket or handing it back), then wait until at least one watched
    /// interest is ready, for at most [`WAIT_BOUND`], and push the ready ones
    /// into `ready`. Returns without error and with an empty `ready` when only
    /// [`Backend::interrupt`] fired or the bound passed.
    ///
    /// > **MUST** a change the backend cannot apply goes into `refused` with
    /// > its error, and the others are applied: an `Err` is the wait's own
    /// > failure, never one change's, and the refusals stand whatever it
    /// > returns. A call that refused one does not block, because the refusal
    /// > is news for a handle that is waiting.
    /// > **MUST** a change already applied is a no-op when handed again, and
    /// > a [`Leaving`] left in `closing` on return is one whose deletes the
    /// > kernel may not have applied.
    ///
    /// A wait that fails may have applied none of `changes`: libbsd refuses a
    /// whole `kevent` with `ENOMEM` when it cannot allocate the calling
    /// thread's `struct thread` (`rtems-bsd-syscall-api.c:496-497`). So
    /// [`Inner::turn`] hands the same `changes` and what is left in `closing`
    /// again after a failure that can clear, and stops the poller after any
    /// other.
    ///
    /// The sockets in `closing` are the ones whose deletes are in `changes`.
    /// `select` closes them after the bits are cleared, which is the order its
    /// scan needs; `kqueue` closes them before the `kevent` that carries the
    /// deletes, which then miss harmlessly, because that call is also the one
    /// that blocks, and hands a detached one back after a call that does not.
    fn wait(
        &self,
        changes: &[Change],
        closing: &mut Vec<Leaving>,
        ready: &mut Vec<(RawFd, Interest)>,
        refused: &mut Vec<(Change, io::Error)>,
    ) -> io::Result<()>;

    /// Break a concurrent [`Backend::wait`] out of its syscall, if it can. A
    /// wake that does not go out fails nobody, as libevent's `event_add`
    /// ignores a failed `evthread_notify_base` (pvxs
    /// `bundle/libevent/event.c:2822-2823`): the change behind it waits in the
    /// armed set for the poll thread's next turn, at most [`WAIT_BOUND`] away,
    /// and [`WakeFailures`] reports it.
    fn interrupt(&self);
}

/// One direction on one fd: who to wake, what the kernel has been told, and
/// what it has yet to be told.
#[derive(Default)]
struct Direction {
    waker: Option<Waker>,
    /// Whether the kernel is currently watching this direction — libevent's
    /// `event_change::old_events`. It is the field that makes deleting
    /// something never added a no-op instead of a syscall that fails.
    registered: bool,
    /// The change no backend has been handed yet.
    pending: Option<Action>,
    /// Why the backend refused this direction's arm: every later arm returns
    /// it, until the socket leaves.
    refused: Option<io::Error>,
}

impl Direction {
    /// Nobody to wake, nothing in the kernel, nothing left to say.
    fn is_idle(&self) -> bool {
        self.waker.is_none() && !self.registered && self.pending.is_none() && self.refused.is_none()
    }
}

#[derive(Default)]
struct Slot {
    read: Direction,
    write: Direction,
    /// The socket, once its last handle is dropped or detached, held until
    /// the delete the kernel is owed for it goes out — see [`Inner::let_go`].
    closing: Option<Leaving>,
}

/// A socket leaving the poller. Dropping it is its last act there, and the
/// backends drop it once the kernel no longer watches it: it closes the
/// socket, or hands it back to [`ReadyStream::detach`] — whose caller, if it
/// has gone, gets it closed after all.
struct Leaving {
    socket: ManuallyDrop<OwnedFd>,
    back: Option<tokio::sync::oneshot::Sender<OwnedFd>>,
}

impl Leaving {
    fn close(socket: OwnedFd) -> Self {
        Self {
            socket: ManuallyDrop::new(socket),
            back: None,
        }
    }

    fn fd(&self) -> RawFd {
        self.socket.as_raw_fd()
    }
}

impl Drop for Leaving {
    fn drop(&mut self) {
        // SAFETY: taken exactly once, here, and `self.socket` is never read
        // again — `drop` is the last code to see `self`.
        let socket = unsafe { ManuallyDrop::take(&mut self.socket) };
        if let Some(back) = self.back.take() {
            // A refused send returns the socket, and dropping it closes it.
            let _ = back.send(socket);
        }
    }
}

impl Slot {
    fn direction(&mut self, interest: Interest) -> &mut Direction {
        match interest {
            Interest::Read => &mut self.read,
            Interest::Write => &mut self.write,
        }
    }

    fn has_waker(&self) -> bool {
        self.read.waker.is_some() || self.write.waker.is_some()
    }

    fn is_dirty(&self) -> bool {
        self.read.pending.is_some() || self.write.pending.is_some()
    }

    fn is_idle(&self) -> bool {
        self.read.is_idle() && self.write.is_idle() && self.closing.is_none()
    }
}

/// The armed set and the changes the kernel has not been told about yet, under
/// one lock so the two cannot disagree about the order of a transition.
#[derive(Default)]
struct Armed {
    slots: HashMap<RawFd, Slot>,
    /// The fds carrying at least one pending change, in the order they came to
    /// carry one. An fd is pushed on the clean-to-dirty edge, so it lands here
    /// once per drain rather than once per change; an entry left behind by a
    /// slot that went idle before the drain is skipped there, which is cheaper
    /// than searching this vector to remove it.
    dirty: Vec<RawFd>,
    /// When the poll thread stopped, set by [`Inner::retire`] alone: no poll
    /// thread will drain this set again, so nothing may be armed in it or
    /// left in it.
    stopped: Option<std::time::Instant>,
}

struct Inner {
    armed: Mutex<Armed>,
    /// Asked by [`Poller::shutdown`]: the poll loop stops at its next turn.
    shutdown: AtomicBool,
    backend: ActiveBackend,
    /// The errno the next wait fails with after the backend's call, 0 for
    /// none.
    #[cfg(test)]
    failing_after_backend: std::sync::atomic::AtomicI32,
    /// How many of the next waits fail with `ENOMEM` before reaching the
    /// backend, which is the failure that applies nothing.
    #[cfg(test)]
    failing_waits: std::sync::atomic::AtomicUsize,
    /// Panic the poll thread's next drain, with the armed set's lock held.
    #[cfg(test)]
    panic_in_drain: AtomicBool,
}

/// What the poll thread carries from one wait to the next.
#[derive(Default)]
struct Turn {
    /// The changes the kernel is owed: drained from the armed set, and kept
    /// until a wait returns `Ok`.
    changes: Vec<Change>,
    /// The sockets whose deletes are in `changes`, until the backend drops
    /// them.
    closing: Vec<Leaving>,
    ready: Vec<(RawFd, Interest)>,
    refused: Vec<(Change, io::Error)>,
}

/// What one turn of the poll thread came to.
enum Turned {
    /// It waited, or was interrupted.
    Waited,
    /// The wait failed in a way that can clear: the same batch goes again.
    Retry(io::Error),
    /// The wait failed in a way no retry clears, and no change caused.
    Broken(io::Error),
}

/// The pause after a wait that failed in a way that can clear: what such a
/// failure costs each parked task in latency, and the poll thread in wake-ups.
const WAIT_RETRY: std::time::Duration = std::time::Duration::from_millis(100);

/// The longest one wait blocks, so the poll thread turns at least this often:
/// an arm whose wake did not go out ([`Backend::interrupt`]) is taken within
/// it, at the cost of an idle poll thread waking this often.
const WAIT_BOUND: std::time::Duration = std::time::Duration::from_secs(1);

/// How often a run of wakes that do not go out is reported while it lasts.
const WAKE_FAILURE_REPEAT: std::time::Duration = std::time::Duration::from_secs(60);

/// The report of wakes that did not go out ([`Backend::interrupt`]), each of
/// which costs the poller's I/O up to [`WAIT_BOUND`]: the first of a run, then
/// at most one per [`WAKE_FAILURE_REPEAT`] while the run goes on.
struct WakeFailures {
    poller: String,
    since: std::time::Instant,
    /// When the current run was last reported, in whole seconds after
    /// `since`, plus one; 0 while wakes go out.
    reported: std::sync::atomic::AtomicU64,
}

impl WakeFailures {
    fn new(poller: &str) -> Self {
        Self {
            poller: poller.to_owned(),
            since: std::time::Instant::now(),
            reported: std::sync::atomic::AtomicU64::new(0),
        }
    }

    /// The wake went out, which ends a run.
    fn went_out(&self) {
        if self.reported.load(Ordering::Relaxed) != 0 {
            self.reported.store(0, Ordering::Relaxed);
        }
    }

    fn failed(&self, e: &io::Error) {
        if self.report_at(self.since.elapsed().as_secs() + 1) {
            crate::stderr_println!(
                "epics-rs: readiness poller {} cannot wake its thread, so its I/O \
                 waits up to {WAIT_BOUND:?} a turn: {e}",
                self.poller
            );
        }
    }

    /// Whether a failure at `now`, in [`WakeFailures::reported`]'s seconds, is
    /// reported.
    fn report_at(&self, now: u64) -> bool {
        let last = self.reported.load(Ordering::Relaxed);
        // Another thread's report can be newer than this failure's `now`.
        let due = last == 0 || now.saturating_sub(last) >= WAKE_FAILURE_REPEAT.as_secs();
        due && self
            .reported
            .compare_exchange(last, now, Ordering::Relaxed, Ordering::Relaxed)
            .is_ok()
    }
}

impl Inner {
    /// The armed set, whether or not a panic poisoned its lock: after one,
    /// [`Inner::retire`] still has to sweep it, and every handle still has to
    /// be refused rather than panic.
    fn armed(&self) -> std::sync::MutexGuard<'_, Armed> {
        self.armed
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    /// Run `op` on `fd` for one unit of the turn, parking on `interest` while
    /// it reports `WouldBlock`.
    fn poll_io<T>(
        &self,
        fd: RawFd,
        interest: Interest,
        cx: &mut std::task::Context<'_>,
        op: impl FnOnce() -> io::Result<T>,
    ) -> std::task::Poll<io::Result<T>> {
        crate::runtime::turn::poll(cx, |cx| match op() {
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                match self.arm(fd, interest, cx.waker()) {
                    Ok(()) => std::task::Poll::Pending,
                    Err(e) => std::task::Poll::Ready(Err(e)),
                }
            }
            done => std::task::Poll::Ready(done),
        })
    }

    /// Arm `(fd, interest)` with `waker`, replacing whatever waker that
    /// direction held.
    fn arm(&self, fd: RawFd, interest: Interest, waker: &Waker) -> io::Result<()> {
        {
            let mut armed = self.armed();
            // Under the lock, so a waker stored here is one `retire` sweeps.
            if armed.stopped.is_some() || self.shutdown.load(Ordering::Acquire) {
                return Err(io::Error::new(
                    io::ErrorKind::Other,
                    "readiness poller is shut down",
                ));
            }
            let Armed { slots, dirty, .. } = &mut *armed;
            let slot = slots.entry(fd).or_default();
            let was_dirty = slot.is_dirty();
            let cell = slot.direction(interest);
            if let Some(refused) = &cell.refused {
                return Err(match refused.raw_os_error() {
                    Some(code) => io::Error::from_raw_os_error(code),
                    None => io::Error::new(refused.kind(), refused.to_string()),
                });
            }
            match &cell.waker {
                // `will_wake` is the common case on a re-poll of the same
                // task: keep the waker we have rather than cloning again.
                Some(existing) if existing.will_wake(waker) => {}
                _ => cell.waker = Some(waker.clone()),
            }
            // An add replaces a pending delete and is never cancelled into a
            // no-op, which is libevent's rule and for libevent's reason: that
            // delete may have named an fd this number no longer stands for,
            // and the kernel dropped the registration with the `close`.
            cell.pending = Some(Action::Arm);
            if !was_dirty {
                dirty.push(fd);
            }
        }
        self.backend.interrupt();
        Ok(())
    }

    /// [`Inner::let_go`] for a socket that is closed.
    fn disarm_all(&self, socket: OwnedFd) {
        self.let_go(Leaving::close(socket));
    }

    /// Take a socket back: drop every interest on it and drop the [`Leaving`]
    /// — close the socket or hand it back — once the kernel is no longer
    /// watching it. The one path that removes an fd besides the one-shot
    /// removal in the poll loop — see the module invariant.
    ///
    /// The drop is the poll thread's when the kernel holds a registration for
    /// the fd — the socket rides in the slot until the delete goes out — and
    /// immediate when it does not: an fd the kernel was never told about, or
    /// one on a poller whose thread is gone. `stopped` is read under the lock
    /// [`Inner::retire`] sets it under, so the two cannot both miss the
    /// socket.
    fn let_go(&self, socket: Leaving) {
        let fd = socket.fd();
        let close_now = {
            let mut armed = self.armed();
            if armed.stopped.is_some() {
                Some(socket)
            } else {
                let Armed { slots, dirty, .. } = &mut *armed;
                match slots.get_mut(&fd) {
                    None => Some(socket),
                    Some(slot) => {
                        let was_dirty = slot.is_dirty();
                        for interest in [Interest::Read, Interest::Write] {
                            let cell = slot.direction(interest);
                            cell.waker = None;
                            // The socket's, so it leaves with it: kept, it
                            // would fail the next socket to take this fd.
                            cell.refused = None;
                            cell.pending = cell.registered.then_some(Action::Disarm);
                        }
                        if slot.is_dirty() {
                            slot.closing = Some(socket);
                            if !was_dirty {
                                dirty.push(fd);
                            }
                            None
                        } else {
                            // Nothing registered — an add the poll thread
                            // never drained was cancelled just above — so
                            // there is nothing to remove before the close.
                            slots.remove(&fd);
                            Some(socket)
                        }
                    }
                }
            }
        };
        drop(close_now);
        // The armed set is no longer rebuilt from scratch on every wait, so
        // this delete — and the close behind it — reaches the kernel only
        // when the poll thread next drains. Waking it now is what holds that
        // window to the wait already in flight rather than to whenever some
        // other fd is next armed.
        self.backend.interrupt();
    }

    /// Take the waker for one ready interest and stop watching that direction
    /// — the one-shot half of the module invariant, kernel side included.
    fn take_ready(&self, fd: RawFd, interest: Interest) -> Option<Waker> {
        let mut armed = self.armed();
        let Armed { slots, dirty, .. } = &mut *armed;
        let slot = slots.get_mut(&fd)?;
        let was_dirty = slot.is_dirty();
        let cell = slot.direction(interest);
        let waker = cell.waker.take();
        cell.pending = cell.registered.then_some(Action::Disarm);
        if slot.is_idle() {
            slots.remove(&fd);
        } else if slot.is_dirty() && !was_dirty {
            dirty.push(fd);
        }
        waker
    }

    /// How many fds hold at least one waker. See [`Poller::armed_fds`].
    fn armed_fds(&self) -> usize {
        self.armed()
            .slots
            .values()
            .filter(|slot| slot.has_waker())
            .count()
    }

    /// Move the pending changes into `out`, the sockets whose deletes they
    /// carry into `closing`, and record that the kernel is about to be told
    /// about them.
    ///
    /// `registered` is committed here rather than after the syscall: a wait
    /// that fails hands the same changes again until one succeeds
    /// ([`Inner::turn`]), so the kernel comes to hold what this records.
    fn drain_changes(&self, out: &mut Vec<Change>, closing: &mut Vec<Leaving>) {
        out.clear();
        debug_assert!(
            closing.is_empty(),
            "Inner::turn drains only once the last batch's sockets are dropped"
        );
        let mut armed = self.armed();
        #[cfg(test)]
        if self.panic_in_drain.swap(false, Ordering::AcqRel) {
            panic!("the test's panic in the poll loop");
        }
        let Armed { slots, dirty, .. } = &mut *armed;
        for fd in dirty.drain(..) {
            let Some(slot) = slots.get_mut(&fd) else {
                continue;
            };
            for interest in [Interest::Read, Interest::Write] {
                let cell = slot.direction(interest);
                let Some(action) = cell.pending.take() else {
                    continue;
                };
                cell.registered = action == Action::Arm;
                out.push(Change {
                    fd,
                    interest,
                    action,
                });
            }
            // Both directions' deletes are in `out` now — `disarm_all` queued
            // them together with the socket — so the socket goes with them.
            if let Some(socket) = slot.closing.take() {
                closing.push(socket);
            }
            if slot.is_idle() {
                slots.remove(&fd);
            }
        }
    }

    /// One wait of the poll thread, and the wakes and refusals it delivers.
    ///
    /// A wait that failed in a way that can clear — `ENOMEM`, `EAGAIN`,
    /// `EINTR` — hands its batch again, alone, before anything newer is
    /// drained, so the kernel is never owed more than one batch. Other than
    /// `EINTR` it also wakes every parked task, so each one's own call on its
    /// socket goes on while the waits fail. A change the backend refused is
    /// its handle's failure alone ([`Inner::refuse`]); any other failure is
    /// the poller's.
    fn turn(&self, turn: &mut Turn) -> Turned {
        if turn.changes.is_empty() && turn.closing.is_empty() {
            self.drain_changes(&mut turn.changes, &mut turn.closing);
        }
        turn.ready.clear();
        let waited = self.wait(
            &turn.changes,
            &mut turn.closing,
            &mut turn.ready,
            &mut turn.refused,
        );
        self.refuse(&mut turn.refused);
        match waited {
            Ok(()) => turn.changes.clear(),
            Err(e) if e.kind() == io::ErrorKind::Interrupted => return Turned::Waited,
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::OutOfMemory | io::ErrorKind::WouldBlock
                ) =>
            {
                self.wake_parked();
                return Turned::Retry(e);
            }
            Err(e) => return Turned::Broken(e),
        }
        for &(fd, interest) in &turn.ready {
            if let Some(waker) = self.take_ready(fd, interest) {
                waker.wake();
            }
        }
        Turned::Waited
    }

    /// Fail the handles behind the arms the backend refused: each is woken,
    /// and its next arm returns the refusal. The kernel watches none of them,
    /// so a socket let go behind one leaves now.
    fn refuse(&self, refused: &mut Vec<(Change, io::Error)>) {
        if refused.is_empty() {
            return;
        }
        let mut woken = Vec::new();
        let mut leaving = Vec::new();
        {
            let mut armed = self.armed();
            for (change, error) in refused.drain(..) {
                let Some(slot) = armed.slots.get_mut(&change.fd) else {
                    continue;
                };
                // A socket let go has no handle left to fail.
                let let_go = slot.closing.is_some();
                let cell = slot.direction(change.interest);
                cell.registered = false;
                if change.action == Action::Arm {
                    cell.pending = None;
                    woken.extend(cell.waker.take());
                    if !let_go {
                        cell.refused = Some(error);
                    }
                }
                if slot.closing.is_some() && !slot.is_dirty() {
                    leaving.extend(armed.slots.remove(&change.fd).and_then(|s| s.closing));
                }
            }
        }
        drop(leaving);
        for waker in woken {
            waker.wake();
        }
    }

    fn wait(
        &self,
        changes: &[Change],
        closing: &mut Vec<Leaving>,
        ready: &mut Vec<(RawFd, Interest)>,
        refused: &mut Vec<(Change, io::Error)>,
    ) -> io::Result<()> {
        #[cfg(test)]
        if self
            .failing_waits
            .try_update(Ordering::AcqRel, Ordering::Acquire, |n| n.checked_sub(1))
            .is_ok()
        {
            return Err(io::Error::from_raw_os_error(libc::ENOMEM));
        }
        let waited = self.backend.wait(changes, closing, ready, refused);
        #[cfg(test)]
        match self.failing_after_backend.swap(0, Ordering::AcqRel) {
            0 => {}
            errno => return Err(io::Error::from_raw_os_error(errno)),
        }
        waited
    }

    /// Take every parked task's waker, as [`Inner::take_ready`] takes one,
    /// and wake it.
    fn wake_parked(&self) {
        let woken: Vec<Waker> = {
            let mut armed = self.armed();
            let Armed { slots, dirty, .. } = &mut *armed;
            let mut woken = Vec::new();
            slots.retain(|&fd, slot| {
                let was_dirty = slot.is_dirty();
                for interest in [Interest::Read, Interest::Write] {
                    let cell = slot.direction(interest);
                    if let Some(waker) = cell.waker.take() {
                        cell.pending = cell.registered.then_some(Action::Disarm);
                        woken.push(waker);
                    }
                }
                if slot.is_dirty() && !was_dirty {
                    dirty.push(fd);
                }
                !slot.is_idle()
            });
            woken
        };
        for waker in woken {
            waker.wake();
        }
    }

    /// The poll thread's finalizer, run on its every exit, shutdown or
    /// unwind ([`poll_loop`]): mark the poller stopped, close every socket held
    /// for a delete that will now never go out — the kernel stops watching
    /// when the thread stops waiting — and wake every parked task.
    ///
    /// `stopped` is set under the armed lock, so a concurrent [`Inner::arm`] or
    /// [`Inner::let_go`] either sees it, or left its waker or socket in a
    /// slot this sweep takes. A task woken here re-polls its socket, sees
    /// `WouldBlock` and re-arms, and the refused re-arm is the error it
    /// unwinds on.
    fn retire(&self) {
        let woken: Vec<Waker> = {
            let mut armed = self.armed();
            armed.stopped.get_or_insert_with(std::time::Instant::now);
            let Armed { slots, dirty, .. } = &mut *armed;
            dirty.clear();
            let mut woken = Vec::new();
            for (_, slot) in slots.drain() {
                let Slot {
                    read,
                    write,
                    closing,
                } = slot;
                woken.extend(read.waker);
                woken.extend(write.waker);
                drop(closing);
            }
            woken
        };
        for waker in woken {
            waker.wake();
        }
    }
}

/// A readiness poller and the thread that owns its armed set.
///
/// One per server. [`Poller::shutdown`] stops the thread; dropping the last
/// handle does the same.
pub struct Poller {
    inner: Arc<Inner>,
}

impl Poller {
    /// Start a poller and its thread.
    ///
    /// `name` is the thread name, which is what an `epicsThreadShowAll`
    /// equivalent prints; keep it short.
    ///
    /// `priority` is the caller's, not this module's: the poll thread is the
    /// reactor of whatever server owns it, and a server's band is set against
    /// the *other* servers in the IOC — pvxs runs its TCP reactor at
    /// `CAServerLow-2`, CA's rsrv its own ladder from `caservertask.c`. A
    /// constant here would put every server's reactor in one band and silently
    /// undo that ordering.
    pub fn new(
        name: &str,
        priority: crate::runtime::task::ThreadPriority,
    ) -> io::Result<Arc<Self>> {
        let inner = Arc::new(Inner {
            armed: Mutex::new(Armed::default()),
            shutdown: AtomicBool::new(false),
            backend: ActiveBackend::new(name)?,
            #[cfg(test)]
            failing_after_backend: std::sync::atomic::AtomicI32::new(0),
            #[cfg(test)]
            failing_waits: std::sync::atomic::AtomicUsize::new(0),
            #[cfg(test)]
            panic_in_drain: AtomicBool::new(false),
        });
        let thread_inner = Arc::clone(&inner);
        crate::runtime::task::spawn_dedicated_thread(
            name.to_string(),
            priority,
            crate::runtime::task::StackSizeClass::Small,
            move || poll_loop(&thread_inner),
        )?;
        Ok(Arc::new(Self { inner }))
    }

    /// Wrap an accepted socket so the protocol code can read and write it
    /// through this poller.
    pub fn stream(self: &Arc<Self>, stream: std::net::TcpStream) -> io::Result<ReadyStream> {
        stream.set_nonblocking(true)?;
        admit(stream.as_raw_fd())?;
        Ok(ReadyStream {
            inner: Arc::new(StreamInner {
                poller: Arc::clone(self),
                stream: ManuallyDrop::new(stream),
            }),
        })
    }

    /// Connect to `remote` through this poller, as pvxs connects on its loop
    /// with libevent's `bufferevent_socket_connect` (clientconn.cpp:74): a
    /// non-blocking `connect()`, a wait for the socket to turn writable, then
    /// its `SO_ERROR`. No thread waits on the connect, and dropping the future
    /// closes the socket, which abandons it. A bound sooner than the OS's is
    /// the caller's: pvxs's write timeout (clientconn.cpp:71-72), none in
    /// libca (tcpiiu.cpp:606-661). A socket this poller refuses, or an arm
    /// refused because it stopped, is a [`ConnectError::Local`].
    ///
    /// [`ConnectError::Local`]: crate::runtime::socket::ConnectError::Local
    pub async fn connect(
        self: &Arc<Self>,
        remote: std::net::SocketAddr,
    ) -> Result<ReadyStream, crate::runtime::socket::ConnectError> {
        use crate::runtime::socket::{ConnectError, TcpConnectError};
        let socket =
            crate::runtime::socket::tcp_connect_nonblocking(remote).map_err(|e| match e {
                TcpConnectError::Setup(e) => ConnectError::Local(e.error),
                TcpConnectError::Connect(e) | TcpConnectError::Deferred { cause: e, .. } => {
                    ConnectError::of_connect(e)
                }
            })?;
        let stream = self
            .stream(socket)
            .map_err(crate::runtime::socket::ConnectError::Local)?;
        std::future::poll_fn(|cx| stream.inner.poll_connected(cx)).await?;
        Ok(stream)
    }

    /// Wrap a datagram socket so its owner can receive and send on it through
    /// this poller, with no thread of its own.
    pub fn datagram(self: &Arc<Self>, socket: std::net::UdpSocket) -> io::Result<ReadyDatagram> {
        socket.set_nonblocking(true)?;
        admit(socket.as_raw_fd())?;
        Ok(ReadyDatagram {
            poller: Arc::clone(self),
            socket: ManuallyDrop::new(socket),
        })
    }

    /// When the poll thread stopped — shut down, a wait no retry clears, or a
    /// panic — after which every arm on this poller fails.
    pub fn stopped(&self) -> Option<std::time::Instant> {
        self.inner.armed().stopped
    }

    /// Stop the poll thread. Idempotent.
    pub fn shutdown(&self) {
        self.inner.shutdown.store(true, Ordering::Release);
        self.inner.backend.interrupt();
    }

    /// How many fds currently hold at least one armed interest. Test and
    /// report surface; not a control input.
    ///
    /// An fd whose last waker has been taken but whose kernel registration is
    /// still queued for deletion is not one of them. The count is of tasks
    /// parked here, which is the question a report is asking.
    pub fn armed_fds(&self) -> usize {
        self.inner.armed_fds()
    }
}

impl Drop for Poller {
    fn drop(&mut self) {
        self.shutdown();
    }
}

/// The poller a client's or a server's sockets share, started on first use
/// and replaced when it stops, at most once per
/// [`RestartPause`](crate::runtime::restart::RestartPause). A [`get`](Self::get) in
/// the pause waits for it to end, so the pause slows its callers and fails
/// none of them.
pub struct PollerSlot {
    name: &'static str,
    priority: crate::runtime::task::ThreadPriority,
    state: Mutex<SlotState>,
}

struct SlotState {
    pause: crate::runtime::restart::RestartPause,
    held: Held,
}

enum Held {
    /// No start yet, or the last one failed.
    Nothing,
    Poller(Arc<Poller>),
    /// [`PollerSlot::close`]d: no poller starts again.
    Closed,
}

impl PollerSlot {
    pub const fn new(name: &'static str, priority: crate::runtime::task::ThreadPriority) -> Self {
        Self {
            name,
            priority,
            state: Mutex::new(SlotState {
                pause: crate::runtime::restart::RestartPause::new(),
                held: Held::Nothing,
            }),
        }
    }

    /// A slot whose first poller is started now, so that one that will not
    /// start is the caller's error.
    pub fn started(
        name: &'static str,
        priority: crate::runtime::task::ThreadPriority,
    ) -> io::Result<Self> {
        let mut slot = Self::new(name, priority);
        let state = slot
            .state
            .get_mut()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        state.pause.start(None);
        state.held = Held::Poller(Poller::new(name, priority)?);
        Ok(slot)
    }

    /// Stop the poller, and start none again: a [`get`](Self::get) from now
    /// on fails.
    pub fn close(&self) {
        let mut state = self
            .state
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        if let Held::Poller(poller) = std::mem::replace(&mut state.held, Held::Closed) {
            poller.shutdown();
        }
    }

    /// The running poller, or a new one. In the pause after one that stopped
    /// or would not start, this waits for the pause to end; the caller's own
    /// timeout is what bounds that wait. An error is a start that failed, or
    /// the slot [`close`](Self::close)d.
    pub async fn get(&self) -> io::Result<Arc<Poller>> {
        loop {
            match self.running_or_start() {
                Ok(got) => return got,
                Err(left) => crate::runtime::task::sleep(left).await,
            }
        }
    }

    /// The running poller or the start of a new one, else how long the pause
    /// before that start still lasts.
    fn running_or_start(&self) -> Result<io::Result<Arc<Poller>>, std::time::Duration> {
        let mut state = self
            .state
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let ran = match &state.held {
            Held::Poller(poller) => match poller.stopped() {
                None => return Ok(Ok(Arc::clone(poller))),
                Some(stopped) => state.pause.started_at().map(|at| {
                    crate::runtime::task::Instant::from(stopped).saturating_duration_since(at)
                }),
            },
            Held::Nothing => None,
            Held::Closed => {
                return Ok(Err(io::Error::other("readiness poller slot is closed")));
            }
        };
        let left = state.pause.left();
        if !left.is_zero() {
            return Err(left);
        }
        let pause = state.pause.start(ran);
        let started = Poller::new(self.name, self.priority);
        state.held = match &started {
            Ok(poller) => Held::Poller(Arc::clone(poller)),
            Err(_) => Held::Nothing,
        };
        match (&started, ran) {
            (Err(e), _) => crate::stderr_println!(
                "epics-rs: readiness poller {} cannot start: {e}; the next try no sooner \
                 than {pause:?} after this one",
                self.name
            ),
            (Ok(_), Some(ran)) => crate::stderr_println!(
                "epics-rs: readiness poller {} stopped after {ran:?}; started another, \
                 the next no sooner than {pause:?} after it",
                self.name
            ),
            (Ok(_), None) => {}
        }
        Ok(started)
    }
}

/// The poll thread. It serves its sockets until [`Poller::shutdown`], a wait
/// no retry clears ([`Turned::Broken`]), or a panic unwinds it.
fn poll_loop(inner: &Arc<Inner>) {
    /// [`Inner::retire`] on every exit, the unwinding one included.
    struct Retire<'a>(&'a Inner);
    impl Drop for Retire<'_> {
        fn drop(&mut self) {
            self.0.retire();
        }
    }

    let mut turn = Turn::default();
    // Declared after `turn`, so it runs first: a socket a failed wait left in
    // `turn.closing` closes after the sweep, when the kernel is watching
    // nothing.
    let _retire = Retire(inner);
    let mut failing = false;
    while !inner.shutdown.load(Ordering::Acquire) {
        match inner.turn(&mut turn) {
            Turned::Waited => {
                if std::mem::take(&mut failing) {
                    crate::stderr_println!("epics-rs: readiness poller waits again");
                }
            }
            Turned::Broken(e) => {
                crate::stderr_println!("epics-rs: readiness poller cannot wait, stopping: {e}");
                break;
            }
            Turned::Retry(e) => {
                // `eprintln!` for the reason `ActiveBackend::new` uses it.
                if !std::mem::replace(&mut failing, true) {
                    crate::stderr_println!("epics-rs: readiness poller cannot wait, retrying: {e}");
                }
                std::thread::sleep(WAIT_RETRY);
            }
        }
    }
}

/// The socket and the poller it is registered with — the state every handle
/// to one connection shares.
///
/// Dropping the last handle does not close the socket. It hands the socket to
/// the poller ([`Inner::disarm_all`]), which closes it once the kernel is no
/// longer watching the fd — the module invariant, held by construction rather
/// than by field order.
struct StreamInner {
    poller: Arc<Poller>,
    /// Taken in `Drop`, once, to hand to the poller.
    stream: ManuallyDrop<TcpStream>,
}

impl Drop for StreamInner {
    fn drop(&mut self) {
        // SAFETY: taken exactly once, here, and `self.stream` is never read
        // again — `drop` is the last code to see `self`.
        let socket = unsafe { ManuallyDrop::take(&mut self.stream) };
        self.poller.inner.disarm_all(socket.into());
    }
}

impl StreamInner {
    /// The poller and the socket, without the hand-off `Drop` would make.
    fn into_parts(self) -> (Arc<Poller>, TcpStream) {
        let mut this = ManuallyDrop::new(self);
        // SAFETY: `this` is never dropped, and each field is moved out of it
        // exactly once, here.
        unsafe {
            (
                std::ptr::read(&this.poller),
                ManuallyDrop::take(&mut this.stream),
            )
        }
    }

    fn arm(&self, interest: Interest, waker: &Waker) -> io::Result<()> {
        self.poller
            .inner
            .arm(self.stream.as_raw_fd(), interest, waker)
    }

    fn poll_read(
        &self,
        cx: &mut std::task::Context<'_>,
        buf: &mut tokio::io::ReadBuf<'_>,
    ) -> std::task::Poll<io::Result<()>> {
        let fd = self.stream.as_raw_fd();
        self.poller.inner.poll_io(fd, Interest::Read, cx, || {
            // Straight into the unfilled tail, never zeroed first: a caller
            // offers all the capacity a frame may grow to on every read, so
            // zeroing it would cost the buffer on each poll rather than the
            // bytes read.
            //
            // SAFETY: `recv` only writes, at most `dst.len()` bytes, and
            // nothing de-initialises `dst`; only the `n` bytes it reports are
            // marked initialised.
            let dst = unsafe { buf.unfilled_mut() };
            let got = unsafe { libc::recv(fd, dst.as_mut_ptr().cast(), dst.len(), 0) };
            let n = usize::try_from(got).map_err(|_| io::Error::last_os_error())?;
            // SAFETY: `recv` wrote these `n` bytes.
            unsafe { buf.assume_init(n) };
            buf.advance(n);
            Ok(())
        })
    }

    fn try_write(&self, src: &[u8]) -> io::Result<usize> {
        use std::io::Write;
        (&*self.stream).write(src)
    }

    fn poll_write(
        &self,
        cx: &mut std::task::Context<'_>,
        src: &[u8],
    ) -> std::task::Poll<io::Result<usize>> {
        self.poller
            .inner
            .poll_io(self.stream.as_raw_fd(), Interest::Write, cx, || {
                self.try_write(src)
            })
    }

    /// Ready once the connect [`Poller::connect`] began has ended. A wake
    /// alone proves neither end: the poller's retirement wakes every parked
    /// task.
    fn poll_connected(
        &self,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<Result<(), crate::runtime::socket::ConnectError>> {
        self.poll_ended(cx, || self.has_peer(), || self.stream.take_error())
    }

    /// The peer is asked first. An end that comes after its `ENOTCONN` is
    /// still there for `SO_ERROR` or, later than that, for the arm, which
    /// wakes on a socket already writable. Asked last, it would have the final
    /// word on a connect that failed since `SO_ERROR` was read, and Darwin's is
    /// `EINVAL` for any failure.
    fn poll_ended(
        &self,
        cx: &mut std::task::Context<'_>,
        has_peer: impl FnOnce() -> io::Result<()>,
        so_error: impl FnOnce() -> io::Result<Option<io::Error>>,
    ) -> std::task::Poll<Result<(), crate::runtime::socket::ConnectError>> {
        use crate::runtime::socket::ConnectError;
        use std::task::Poll;
        let Err(no_peer) = has_peer() else {
            return Poll::Ready(Ok(()));
        };
        match so_error() {
            Ok(Some(e)) => Poll::Ready(Err(ConnectError::of_deferred(e))),
            Err(e) => Poll::Ready(Err(ConnectError::Local(e))),
            Ok(None) if no_peer.raw_os_error() != Some(libc::ENOTCONN) => {
                Poll::Ready(Err(ConnectError::of_deferred(no_peer)))
            }
            Ok(None) => match self.arm(Interest::Write, cx.waker()) {
                Ok(()) => Poll::Pending,
                Err(e) => Poll::Ready(Err(ConnectError::Local(e))),
            },
        }
    }

    /// `Ok` when `getpeername` knows a peer.
    fn has_peer(&self) -> io::Result<()> {
        // SAFETY: `sockaddr_storage` is plain-old-data, for which all-zero is
        // a valid value.
        let mut peer: libc::sockaddr_storage = unsafe { std::mem::zeroed() };
        let mut len = std::mem::size_of::<libc::sockaddr_storage>() as libc::socklen_t;
        // SAFETY: `peer` and `len` outlive the call, and `len` is `peer`'s
        // size. The address is not read: only whether there is one.
        let rc = unsafe {
            libc::getpeername(
                self.stream.as_raw_fd(),
                std::ptr::addr_of_mut!(peer).cast(),
                &mut len,
            )
        };
        if rc == 0 {
            Ok(())
        } else {
            Err(io::Error::last_os_error())
        }
    }

    fn poll_shutdown(&self) -> std::task::Poll<io::Result<()>> {
        match self.stream.shutdown(std::net::Shutdown::Write) {
            Ok(()) => std::task::Poll::Ready(Ok(())),
            // The peer closing first makes our half-close a no-op, not a
            // failure the connection loop should report.
            Err(e) if e.kind() == io::ErrorKind::NotConnected => std::task::Poll::Ready(Ok(())),
            Err(e) => std::task::Poll::Ready(Err(e)),
        }
    }
}

/// A non-blocking `TcpStream` that reads and writes through a [`Poller`].
pub struct ReadyStream {
    inner: Arc<StreamInner>,
}

impl ReadyStream {
    /// Two handles to the one socket, as a connection protocol takes them: a
    /// reader and a writer that are polled by different tasks.
    ///
    /// Splitting costs nothing at the poller: read and write are already
    /// separate interests on the same fd, each with its own waker, so the two
    /// halves park independently on the one registration they share. There is
    /// no lock between them either — the halves call `read`/`write` through
    /// `&TcpStream`, and the kernel already serialises those per direction.
    pub fn split(self) -> (ReadHalf, WriteHalf) {
        (
            ReadHalf {
                inner: Arc::clone(&self.inner),
            },
            WriteHalf { inner: self.inner },
        )
    }

    /// The wrapped socket, for the options a driver sets after accept
    /// (`SO_SNDBUF`, keepalive).
    pub fn socket(&self) -> &TcpStream {
        &self.inner.stream
    }

    /// The socket back from the poller, blocking again, for a transport that
    /// drives it from threads of its own after [`Poller::connect`] made it.
    ///
    /// It comes back once the kernel no longer watches it, so its new owner
    /// may close it at once; dropping this future before then closes it.
    pub async fn detach(self) -> io::Result<TcpStream> {
        let (poller, socket) = Arc::into_inner(self.inner)
            .expect("an unsplit ReadyStream is its socket's only handle")
            .into_parts();
        let (back, returned) = tokio::sync::oneshot::channel();
        poller.inner.let_go(Leaving {
            socket: ManuallyDrop::new(socket.into()),
            back: Some(back),
        });
        let socket = TcpStream::from(returned.await.map_err(|_| {
            io::Error::other("the readiness poller dropped a socket it was handing back")
        })?);
        socket.set_nonblocking(false)?;
        Ok(socket)
    }
}

/// The read half of a split [`ReadyStream`].
pub struct ReadHalf {
    inner: Arc<StreamInner>,
}

/// The write half of a split [`ReadyStream`].
pub struct WriteHalf {
    inner: Arc<StreamInner>,
}

impl WriteHalf {
    /// What the socket takes of `src` now, or `WouldBlock`, without arming
    /// the poller: a caller that polls this half afterwards arms it then.
    pub fn try_write(&self, src: &[u8]) -> io::Result<usize> {
        self.inner.try_write(src)
    }

    /// [`Self::try_write`] over `bufs` in order, in one write.
    pub fn try_write_vectored(&self, bufs: &[io::IoSlice<'_>]) -> io::Result<usize> {
        use std::io::Write;
        (&*self.inner.stream).write_vectored(bufs)
    }
}

impl tokio::io::AsyncRead for ReadyStream {
    fn poll_read(
        self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
        buf: &mut tokio::io::ReadBuf<'_>,
    ) -> std::task::Poll<io::Result<()>> {
        self.inner.poll_read(cx, buf)
    }
}

impl tokio::io::AsyncRead for ReadHalf {
    fn poll_read(
        self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
        buf: &mut tokio::io::ReadBuf<'_>,
    ) -> std::task::Poll<io::Result<()>> {
        self.inner.poll_read(cx, buf)
    }
}

impl tokio::io::AsyncWrite for ReadyStream {
    fn poll_write(
        self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
        src: &[u8],
    ) -> std::task::Poll<io::Result<usize>> {
        self.inner.poll_write(cx, src)
    }

    fn poll_flush(
        self: std::pin::Pin<&mut Self>,
        _cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<io::Result<()>> {
        // A TCP socket has no userspace buffer of ours to flush: every
        // accepted byte is already in the kernel's send buffer.
        std::task::Poll::Ready(Ok(()))
    }

    fn poll_shutdown(
        self: std::pin::Pin<&mut Self>,
        _cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<io::Result<()>> {
        self.inner.poll_shutdown()
    }
}

impl tokio::io::AsyncWrite for WriteHalf {
    fn poll_write(
        self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
        src: &[u8],
    ) -> std::task::Poll<io::Result<usize>> {
        self.inner.poll_write(cx, src)
    }

    fn poll_flush(
        self: std::pin::Pin<&mut Self>,
        _cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<io::Result<()>> {
        std::task::Poll::Ready(Ok(()))
    }

    fn poll_shutdown(
        self: std::pin::Pin<&mut Self>,
        _cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<io::Result<()>> {
        self.inner.poll_shutdown()
    }
}

/// A non-blocking `UdpSocket` that parks on a [`Poller`] instead of a thread.
///
/// One waker per direction, as for a stream, so each direction has one task
/// waiting on it at a time: a second concurrent receiver would take the
/// first's place and leave it parked.
pub struct ReadyDatagram {
    poller: Arc<Poller>,
    /// Taken in `Drop`, once, to hand to the poller.
    socket: ManuallyDrop<std::net::UdpSocket>,
}

impl ReadyDatagram {
    /// The wrapped socket, for its options. A send goes through [`Self::io`]
    /// on [`Interest::Write`]: a full send buffer reports `WouldBlock`.
    pub fn socket(&self) -> &std::net::UdpSocket {
        &self.socket
    }

    /// Run `op` on the socket, parking on `interest` while it reports
    /// `WouldBlock`.
    pub async fn io<T>(
        &self,
        interest: Interest,
        mut op: impl FnMut(&std::net::UdpSocket) -> io::Result<T>,
    ) -> io::Result<T> {
        let fd = self.socket.as_raw_fd();
        std::future::poll_fn(|cx| {
            self.poller
                .inner
                .poll_io(fd, interest, cx, || op(&self.socket))
        })
        .await
    }
}

impl Drop for ReadyDatagram {
    fn drop(&mut self) {
        // SAFETY: taken exactly once, here, and never read again.
        let socket = unsafe { ManuallyDrop::take(&mut self.socket) };
        self.poller.inner.disarm_all(socket.into());
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::runtime::task::ThreadPriority;
    use std::io::{Read, Write};
    use std::net::{TcpListener, TcpStream};
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    /// A connected pair over loopback: (accepted server side, client side).
    fn pair() -> (TcpStream, TcpStream) {
        let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind");
        let addr = listener.local_addr().expect("local_addr");
        let client = TcpStream::connect(addr).expect("connect");
        let (server, _) = listener.accept().expect("accept");
        (server, client)
    }

    /// Blocks until `fd` has bytes to read. Loopback TCP is delivered late on
    /// Darwin, so a peer's byte need not be readable when its `write`
    /// returns; a test whose wait does not block for it waits here first.
    pub(super) fn wait_readable(fd: RawFd) {
        let mut pfd = libc::pollfd {
            fd,
            events: libc::POLLIN,
            revents: 0,
        };
        let ms = i32::try_from(fact_budget::FACT_BUDGET.as_millis()).unwrap_or(i32::MAX);
        // SAFETY: `pfd` backs the pointer for the whole call.
        let n = unsafe { libc::poll(&mut pfd, 1, ms) };
        assert_eq!(n, 1, "fd {fd} never became readable");
    }

    /// A socket by its inode as well as its fd number: once closed, the
    /// number goes to the process's next `socket` or `accept`, under `cargo
    /// test` often another test's.
    #[derive(Clone, Copy)]
    pub(super) struct SocketId {
        fd: RawFd,
        inode: (libc::dev_t, libc::ino_t),
    }

    impl SocketId {
        pub(super) fn of(socket: &impl AsRawFd) -> Self {
            let fd = socket.as_raw_fd();
            let inode = inode(fd).expect("fstat an open socket");
            SocketId { fd, inode }
        }

        /// Whether this socket, not merely its number, is still open.
        pub(super) fn is_open(self) -> bool {
            inode(self.fd) == Some(self.inode)
        }
    }

    fn inode(fd: RawFd) -> Option<(libc::dev_t, libc::ino_t)> {
        let mut st = std::mem::MaybeUninit::<libc::stat>::uninit();
        // SAFETY: `st` has room for one `stat`.
        if unsafe { libc::fstat(fd, st.as_mut_ptr()) } != 0 {
            return None;
        }
        // SAFETY: `fstat` succeeded, so it filled `st`.
        let st = unsafe { st.assume_init() };
        Some((st.st_dev, st.st_ino))
    }

    /// Two connections, or two sockets, on one worker: the one that always has
    /// something to read or room to write gives way to the other.
    #[test]
    fn a_socket_that_is_always_ready_does_not_keep_its_worker() {
        use crate::runtime::turn::{
            UNITS,
            tests::{WORKERS, done_when_the_next_task_runs},
        };
        use std::sync::atomic::Ordering;
        const WORK: usize = 5 * UNITS as usize;
        let poller = Poller::new("RDTa", ThreadPriority::CaServerHigh).expect("poller");

        for &worker in WORKERS {
            let (server, mut peer) = pair();
            peer.write_all(&[7; WORK]).expect("peer write");
            wait_readable(server.as_raw_fd());
            let mut stream = poller.stream(server).expect("stream");
            let read = done_when_the_next_task_runs(worker, |done| async move {
                for _ in 0..WORK {
                    stream.read_exact(&mut [0]).await.expect("read");
                    done.fetch_add(1, Ordering::Relaxed);
                }
            });
            assert_eq!(read, UNITS as usize, "reads, {worker:?}");

            let (server, _peer) = pair();
            let mut stream = poller.stream(server).expect("stream");
            let written = done_when_the_next_task_runs(worker, |done| async move {
                for _ in 0..WORK {
                    stream.write_all(&[7]).await.expect("write");
                    done.fetch_add(1, Ordering::Relaxed);
                }
            });
            assert_eq!(written, UNITS as usize, "writes, {worker:?}");

            let socket = std::net::UdpSocket::bind(("127.0.0.1", 0)).expect("bind");
            let to = socket.local_addr().expect("local_addr");
            let datagram = poller.datagram(socket).expect("datagram");
            let received = done_when_the_next_task_runs(worker, |done| async move {
                for _ in 0..WORK {
                    datagram.socket().send_to(&[7], to).expect("send");
                    datagram
                        .io(Interest::Read, |s| s.recv_from(&mut [0]))
                        .await
                        .expect("receive");
                    done.fetch_add(1, Ordering::Relaxed);
                }
            });
            assert!(
                received <= UNITS as usize,
                "{received} datagrams, {worker:?}"
            );
        }
    }

    /// Two round trips, not one: the second is what fails if the delete the
    /// first delivery queued outlives the re-arm that follows it, or if the
    /// re-arm is skipped because the kernel is thought to hold a registration
    /// it no longer has.
    #[tokio::test]
    async fn a_read_parks_until_the_peer_writes_and_then_delivers() {
        let poller = Poller::new("RDT1", ThreadPriority::CaServerHigh).expect("poller");
        let (server, mut client) = pair();
        let mut stream = poller.stream(server).expect("stream");

        let read = tokio::spawn(async move {
            let mut both = [0u8; 10];
            // Deliberately started before any byte exists: this must park in
            // the poller, not spin or return zero.
            stream.read_exact(&mut both[..5]).await.expect("first");
            stream.read_exact(&mut both[5..]).await.expect("second");
            both
        });

        for payload in [b"hello", b"again"] {
            tokio::time::sleep(std::time::Duration::from_millis(50)).await;
            client.write_all(payload).expect("peer write");
        }

        let got = tokio::time::timeout(std::time::Duration::from_secs(5), read)
            .await
            .expect("read completed")
            .expect("join");
        assert_eq!(&got, b"helloagain");
    }

    /// A caller's spare capacity costs nothing until bytes land in it: a
    /// receive buffer growing toward a large frame is offered whole on every
    /// read, so a read that zeroed it would cost the buffer, not the bytes.
    #[test]
    fn r_a_read_initialises_only_the_bytes_it_reads() {
        let poller = Poller::new("RDT9", ThreadPriority::CaServerHigh).expect("poller");
        let (server, mut client) = pair();
        let mut stream = poller.stream(server).expect("stream");
        let mut spare = vec![std::mem::MaybeUninit::<u8>::uninit(); 1 << 20];
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        let mut read = |buf: &mut tokio::io::ReadBuf<'_>| {
            tokio::io::AsyncRead::poll_read(std::pin::Pin::new(&mut stream), &mut cx, buf)
        };

        let mut buf = tokio::io::ReadBuf::uninit(&mut spare);
        assert!(read(&mut buf).is_pending(), "nothing was sent yet");
        assert_eq!(
            buf.initialized().len(),
            0,
            "a read that parks writes nothing"
        );

        client.write_all(b"0123456789").expect("peer write");
        let mut buf = tokio::io::ReadBuf::uninit(&mut spare);
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while read(&mut buf).map(|r| r.expect("read")).is_pending() {
            assert!(std::time::Instant::now() < deadline, "the bytes never came");
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        assert_eq!(buf.filled(), b"0123456789");
        assert_eq!(
            buf.initialized().len(),
            10,
            "only the bytes read are written"
        );
    }

    #[tokio::test]
    async fn b_write_parks_when_the_send_buffer_fills_and_resumes_when_it_drains() {
        const BYTES: usize = 32 * 1024 * 1024;
        let poller = Poller::new("RDT2", ThreadPriority::CaServerHigh).expect("poller");
        let (server, mut client) = pair();
        let mut stream = poller.stream(server).expect("stream");

        // Past any auto-tuned SO_SNDBUF plus the peer's receive buffer, so the
        // write cannot finish while nobody reads.
        let payload = vec![0x5au8; BYTES];
        let write = tokio::spawn(async move {
            stream.write_all(&payload).await.expect("write_all");
            stream.flush().await.expect("flush");
        });

        tokio::time::sleep(std::time::Duration::from_millis(200)).await;
        assert!(
            !write.is_finished(),
            "the write must park on the poller while the peer reads nothing"
        );

        let drained = tokio::task::spawn_blocking(move || {
            let mut sink = vec![0u8; 64 * 1024];
            let mut total = 0usize;
            while total < BYTES {
                match client.read(&mut sink) {
                    Ok(0) => break,
                    Ok(n) => total += n,
                    Err(e) => panic!("peer read: {e}"),
                }
            }
            total
        });

        tokio::time::timeout(std::time::Duration::from_secs(30), write)
            .await
            .expect("write completed once the peer drained")
            .expect("join");
        assert_eq!(drained.await.expect("join"), BYTES);
    }

    /// The invariant end to end: the drop takes the fd out of the armed set
    /// at once, and the socket closes only once the poll thread has drained
    /// the delete — so the close is the poll thread's, never the dropping
    /// task's.
    #[tokio::test]
    async fn c_dropping_the_stream_disarms_the_fd_and_the_poll_thread_closes_it() {
        let poller = Poller::new("RDT3", ThreadPriority::CaServerHigh).expect("poller");
        let (server, _client) = pair();
        let mut stream = poller.stream(server).expect("stream");
        let socket = SocketId::of(stream.socket());

        // Park a read so the fd is genuinely armed.
        let mut buf = [0u8; 1];
        let armed =
            tokio::time::timeout(std::time::Duration::from_millis(100), stream.read(&mut buf))
                .await;
        assert!(armed.is_err(), "read must park with no byte available");
        assert_eq!(poller.armed_fds(), 1);

        drop(stream);
        assert_eq!(
            poller.armed_fds(),
            0,
            "StreamInner::drop must clear the armed set at once"
        );
        let deadline = crate::runtime::time::deadline_from_now(std::time::Duration::from_secs(2));
        while socket.is_open() {
            assert!(
                std::time::Instant::now() < deadline,
                "the poll thread must close the socket once its delete is out"
            );
            tokio::time::sleep(std::time::Duration::from_millis(5)).await;
        }
    }

    /// A datagram receive parks with nothing queued, wakes on arrival, and
    /// the socket closes on the poll thread once the last handle is dropped.
    #[tokio::test]
    async fn q_a_datagram_receive_parks_until_one_arrives_and_its_drop_closes_it() {
        let poller = Poller::new("RDT9", ThreadPriority::CaServerHigh).expect("poller");
        let socket = std::net::UdpSocket::bind(("127.0.0.1", 0)).expect("bind");
        let addr = socket.local_addr().expect("local_addr");
        let datagram = Arc::new(poller.datagram(socket).expect("datagram"));
        let id = SocketId::of(datagram.socket());

        let recv = tokio::spawn({
            let datagram = Arc::clone(&datagram);
            async move {
                let mut buf = [0u8; 16];
                let (n, _) = datagram
                    .io(Interest::Read, |s| s.recv_from(&mut buf))
                    .await
                    .expect("recv");
                buf[..n].to_vec()
            }
        });
        // A receive that left its waker found nothing, and with nothing sent
        // it cannot finish.
        #[derive(Debug)]
        enum Recv {
            Finished,
            Running,
            Parked,
        }
        fact_budget::barrier::until_async(
            "the receive must park with nothing queued",
            |r| matches!(r, Recv::Finished),
            |r| matches!(r, Recv::Parked),
            async |_| {
                tokio::task::yield_now().await;
                Some(if recv.is_finished() {
                    Recv::Finished
                } else if poller.armed_fds() == 1 {
                    Recv::Parked
                } else {
                    Recv::Running
                })
            },
        )
        .await;

        let peer = std::net::UdpSocket::bind(("127.0.0.1", 0)).expect("peer");
        peer.send_to(b"beacon", addr).expect("send");
        let got = tokio::time::timeout(fact_budget::FACT_BUDGET, recv)
            .await
            .expect("receive completed")
            .expect("join");
        assert_eq!(got, b"beacon");

        drop(datagram);
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while id.is_open() {
            assert!(
                std::time::Instant::now() < deadline,
                "the poll thread must close the socket once its last handle is gone"
            );
            tokio::time::sleep(std::time::Duration::from_millis(5)).await;
        }
    }

    /// `fd`'s socket moved to the lowest free number at or above `floor`,
    /// raising the soft fd limit to reach it.
    fn moved_above<S: std::os::fd::IntoRawFd + std::os::fd::FromRawFd>(fd: S, floor: RawFd) -> S {
        let mut lim = libc::rlimit {
            rlim_cur: 0,
            rlim_max: 0,
        };
        // SAFETY: `lim` backs the pointer for the whole call.
        assert_eq!(unsafe { libc::getrlimit(libc::RLIMIT_NOFILE, &mut lim) }, 0);
        let want = floor as libc::rlim_t + 64;
        if lim.rlim_cur < want {
            assert!(lim.rlim_max >= want, "the hard fd limit is below {want}");
            lim.rlim_cur = want;
            // SAFETY: as above.
            assert_eq!(unsafe { libc::setrlimit(libc::RLIMIT_NOFILE, &lim) }, 0);
        }
        let low = fd.into_raw_fd();
        // SAFETY: `low` is an open fd this function owns; the duplicate is
        // owned by the value returned, and `low` is closed here.
        unsafe {
            let high = libc::fcntl(low, libc::F_DUPFD_CLOEXEC, floor);
            assert!(high >= floor, "{}", io::Error::last_os_error());
            libc::close(low);
            S::from_raw_fd(high)
        }
    }

    /// A process holding [`FD_CAPACITY`] fds still gets its connections and
    /// datagram sockets served: an fd past the `select` bitmap's width is
    /// admitted and its parked reads wake.
    #[tokio::test]
    async fn d_an_fd_past_the_select_width_is_served() {
        let poller = Poller::new("RDT4", ThreadPriority::CaServerHigh).expect("poller");
        let floor = FD_CAPACITY as RawFd + 8;

        let (server, mut client) = pair();
        let mut stream = poller
            .stream(moved_above(server, floor))
            .expect("a stream past the select width is admitted");
        let read = tokio::spawn(async move {
            let mut buf = [0u8; 4];
            stream.read_exact(&mut buf).await.map(|_| buf)
        });

        let udp = std::net::UdpSocket::bind(("127.0.0.1", 0)).expect("bind");
        let addr = udp.local_addr().expect("addr");
        let datagram = poller
            .datagram(moved_above(udp, floor))
            .expect("a datagram socket past the select width is admitted");
        let recv = tokio::spawn(async move {
            let mut buf = [0u8; 8];
            datagram
                .io(Interest::Read, |s| s.recv(&mut buf))
                .await
                .map(|n| buf[..n].to_vec())
        });

        client.write_all(b"ping").expect("peer write");
        std::net::UdpSocket::bind(("127.0.0.1", 0))
            .expect("peer bind")
            .send_to(b"beacon", addr)
            .expect("peer send");
        let got = tokio::time::timeout(fact_budget::FACT_BUDGET, read)
            .await
            .expect("the parked read wakes")
            .expect("join")
            .expect("read");
        assert_eq!(&got, b"ping");
        let got = tokio::time::timeout(fact_budget::FACT_BUDGET, recv)
            .await
            .expect("the parked receive wakes")
            .expect("join")
            .expect("recv");
        assert_eq!(got, b"beacon");
    }

    #[tokio::test]
    async fn f_the_two_halves_share_one_registration_until_the_last_drops() {
        let poller = Poller::new("RDT6", ThreadPriority::CaServerHigh).expect("poller");
        let (server, mut client) = pair();
        let (mut read_half, mut write_half) = poller.stream(server).expect("stream").split();

        // Park the read half; the fd is armed for read from here on.
        let mut buf = [0u8; 5];
        let parked = tokio::time::timeout(
            std::time::Duration::from_millis(100),
            read_half.read(&mut buf),
        )
        .await;
        assert!(parked.is_err(), "the read half must park with no byte");
        assert_eq!(poller.armed_fds(), 1);

        // The write half drives the same fd while that read is parked — the
        // two directions are independent interests, not a shared lock.
        write_half.write_all(b"ping").await.expect("write half");
        let mut echo = [0u8; 4];
        client.read_exact(&mut echo).expect("peer read");
        assert_eq!(&echo, b"ping");

        // The registration belongs to neither half alone: only the last one
        // out may take the fd out of the armed set, because only then is the
        // socket about to close.
        drop(write_half);
        assert_eq!(
            poller.armed_fds(),
            1,
            "the surviving half still holds the registration"
        );
        drop(read_half);
        assert_eq!(
            poller.armed_fds(),
            0,
            "the last half dropping disarms the fd before the close"
        );
    }

    #[tokio::test]
    async fn e_shutdown_stops_the_poll_thread_and_further_arming_fails() {
        let poller = Poller::new("RDT5", ThreadPriority::CaServerHigh).expect("poller");
        let (server, _client) = pair();
        let stream = poller.stream(server).expect("stream");
        poller.shutdown();

        let err = stream
            .inner
            .arm(Interest::Read, std::task::Waker::noop())
            .expect_err("arming a shut-down poller must fail");
        assert_eq!(err.kind(), io::ErrorKind::Other);
    }

    /// Parks a read of two bytes on `poller` and returns it once the poller
    /// holds its waker.
    async fn parked_read(
        poller: &Arc<Poller>,
        server: TcpStream,
    ) -> tokio::task::JoinHandle<io::Result<[u8; 2]>> {
        let mut stream = poller.stream(server).expect("stream");
        let read = tokio::spawn(async move {
            let mut buf = [0u8; 2];
            stream.read_exact(&mut buf).await.map(|_| buf)
        });
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while poller.armed_fds() != 1 {
            assert!(
                std::time::Instant::now() < deadline,
                "the read never parked"
            );
            tokio::time::sleep(std::time::Duration::from_millis(5)).await;
        }
        read
    }

    /// Failed waits end no service: a read parked across them completes when
    /// its bytes come, and a connect begun after them completes. The failures
    /// apply none of their changes, as libbsd's `ENOMEM` applies none.
    #[tokio::test]
    async fn l_waits_that_fail_end_no_service() {
        let poller = Poller::new("RDT7", ThreadPriority::CaServerHigh).expect("poller");
        let (server, mut client) = pair();
        let read = parked_read(&poller, server).await;

        poller.inner.failing_waits.store(3, Ordering::Release);
        poller.inner.backend.interrupt();
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while poller.inner.failing_waits.load(Ordering::Acquire) > 0 {
            assert!(
                std::time::Instant::now() < deadline,
                "the poll thread stopped waiting"
            );
            tokio::time::sleep(std::time::Duration::from_millis(5)).await;
        }

        client.write_all(b"hi").expect("peer write");
        let got = tokio::time::timeout(fact_budget::FACT_BUDGET, read)
            .await
            .expect("the parked read completes")
            .expect("join")
            .expect("read");
        assert_eq!(&got, b"hi");

        let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind");
        let addr = listener.local_addr().expect("local_addr");
        tokio::time::timeout(fact_budget::FACT_BUDGET, poller.connect(addr))
            .await
            .expect("the connect resolves")
            .expect("a connect after the failures completes");
    }

    /// While every wait fails, each parked task is woken to try its own
    /// socket, so a read whose bytes arrive meanwhile completes.
    #[tokio::test]
    async fn m_a_parked_read_completes_while_every_wait_fails() {
        let poller = Poller::new("RDTD", ThreadPriority::CaServerHigh).expect("poller");
        let (server, mut client) = pair();
        let read = parked_read(&poller, server).await;

        poller
            .inner
            .failing_waits
            .store(usize::MAX, Ordering::Release);
        poller.inner.backend.interrupt();
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while poller.inner.failing_waits.load(Ordering::Acquire) == usize::MAX {
            assert!(
                std::time::Instant::now() < deadline,
                "the poll thread never failed"
            );
            tokio::time::sleep(std::time::Duration::from_millis(5)).await;
        }

        client.write_all(b"hi").expect("peer write");
        let got = tokio::time::timeout(fact_budget::FACT_BUDGET, read)
            .await
            .expect("the parked read completes")
            .expect("join")
            .expect("read");
        assert_eq!(&got, b"hi");
    }

    /// The poll thread's exit is one finalizer on every path: a panic in the
    /// loop, here with the armed set's lock held, fails the read parked on
    /// the poller, and a registration made after it is refused at its first
    /// poll.
    #[tokio::test]
    async fn v_a_poll_thread_that_panics_fails_the_parked_and_the_new() {
        let poller = Poller::new("RDTE", ThreadPriority::CaServerHigh).expect("poller");
        let (server, _client) = pair();
        let read = parked_read(&poller, server).await;

        poller.inner.panic_in_drain.store(true, Ordering::Release);
        poller.inner.backend.interrupt();
        let err = tokio::time::timeout(fact_budget::FACT_BUDGET, read)
            .await
            .expect("the parked read resolves")
            .expect("join")
            .expect_err("a read parked on a dead poller fails");
        assert_eq!(err.kind(), io::ErrorKind::Other, "{err}");

        let (server, _client) = pair();
        let mut stream = poller.stream(server).expect("stream");
        let mut byte = [0u8; 1];
        let mut read = std::pin::pin!(stream.read(&mut byte));
        match std::future::poll_fn(|cx| std::task::Poll::Ready(read.as_mut().poll(cx))).await {
            std::task::Poll::Ready(Err(e)) => assert_eq!(e.kind(), io::ErrorKind::Other, "{e}"),
            other => panic!("a read on a dead poller did not fail at once: {other:?}"),
        }
    }

    /// The armed set and its changelist, without a poll thread to race the
    /// assertions. `Inner::drain_changes` is the poll thread's first act on
    /// every turn, so calling it by hand is calling the same code.
    fn bare_inner() -> Arc<Inner> {
        Arc::new(Inner {
            armed: Mutex::new(Armed::default()),
            shutdown: AtomicBool::new(false),
            backend: ActiveBackend::new("RDTC").expect("backend"),
            failing_after_backend: std::sync::atomic::AtomicI32::new(0),
            failing_waits: std::sync::atomic::AtomicUsize::new(0),
            panic_in_drain: AtomicBool::new(false),
        })
    }

    fn arm(inner: &Inner, fd: RawFd, interest: Interest) {
        inner
            .arm(fd, interest, std::task::Waker::noop())
            .expect("arm");
    }

    fn change(fd: RawFd, interest: Interest, action: Action) -> Change {
        Change {
            fd,
            interest,
            action,
        }
    }

    /// A run of wakes that do not go out is reported at its first failure,
    /// then once per [`WAKE_FAILURE_REPEAT`] while it lasts; a wake that goes
    /// out ends the run.
    #[test]
    fn a_run_of_failed_wakes_is_reported_first_then_once_a_minute() {
        let failures = WakeFailures::new("test");
        let repeat = WAKE_FAILURE_REPEAT.as_secs();
        assert!(failures.report_at(1), "the first of a run");
        assert!(!failures.report_at(2));
        assert!(!failures.report_at(repeat));
        assert!(failures.report_at(1 + repeat), "a period on");
        assert!(!failures.report_at(2 + repeat));
        failures.went_out();
        assert!(failures.report_at(3 + repeat), "the first of the next run");
    }

    /// A failure timed before another thread's report, which it sees, is
    /// inside that report's period.
    #[test]
    fn a_failure_older_than_the_last_report_is_not_reported() {
        let failures = WakeFailures::new("test");
        assert!(failures.report_at(5));
        assert!(!failures.report_at(4));
    }

    /// A refusal leaves with its socket though the socket's other direction
    /// was still registered, whether it came before the socket was let go or
    /// while its arm was in flight after: the next socket on that fd arms.
    #[test]
    fn a_refusal_leaves_with_its_socket() {
        for refused_after_let_go in [false, true] {
            let inner = bare_inner();
            let (server, _client) = pair();
            let fd = server.as_raw_fd();
            let (mut changes, mut closing) = (Vec::new(), Vec::new());
            arm(&inner, fd, Interest::Read);
            arm(&inner, fd, Interest::Write);
            inner.drain_changes(&mut changes, &mut closing);
            let refusal = || {
                vec![(
                    change(fd, Interest::Write, Action::Arm),
                    io::Error::from_raw_os_error(libc::ENOMEM),
                )]
            };
            if !refused_after_let_go {
                inner.refuse(&mut refusal());
            }
            inner.disarm_all(OwnedFd::from(server));
            if refused_after_let_go {
                inner.refuse(&mut refusal());
            }
            inner.drain_changes(&mut changes, &mut closing);
            assert_eq!(closing.len(), 1, "the socket leaves with its delete");
            closing.clear();
            inner
                .arm(fd, Interest::Write, std::task::Waker::noop())
                .unwrap_or_else(|e| {
                    panic!("refused after let_go {refused_after_let_go}: the next socket: {e}")
                });
        }
    }

    /// libevent's first changelist rule, and the one that matters under fd
    /// reuse: the add wins over the pending delete, and it is still an add.
    #[test]
    fn g_an_add_over_a_pending_delete_stays_an_add() {
        let inner = bare_inner();
        let mut out = Vec::new();

        let mut closing = Vec::new();

        arm(&inner, 7, Interest::Read);
        inner.drain_changes(&mut out, &mut closing);
        assert_eq!(out, [change(7, Interest::Read, Action::Arm)]);

        // Delivery queues the one-shot delete; the task re-arms before the
        // poll thread gets back round to draining it.
        assert!(inner.take_ready(7, Interest::Read).is_some());
        arm(&inner, 7, Interest::Read);
        inner.drain_changes(&mut out, &mut closing);
        assert_eq!(
            out,
            [change(7, Interest::Read, Action::Arm)],
            "the re-arm replaces the delete, and does not cancel itself with it"
        );
    }

    /// libevent's second rule: a delete of something the kernel was never told
    /// about is dropped rather than submitted — and with nothing to remove
    /// first, the socket closes on the spot.
    #[test]
    fn h_a_delete_of_an_unregistered_interest_is_cancelled() {
        let inner = bare_inner();
        let mut out = Vec::new();
        let mut closing = Vec::new();
        let (server, _client) = pair();
        let fd = server.as_raw_fd();
        let socket = SocketId::of(&server);

        arm(&inner, fd, Interest::Read);
        // The connection died before the poll thread ever drained the add.
        inner.disarm_all(server.into());
        assert!(
            !socket.is_open(),
            "nothing in the kernel to remove: closed at once"
        );
        inner.drain_changes(&mut out, &mut closing);
        assert!(out.is_empty(), "nothing to undo in the kernel: {out:?}");
        assert!(
            closing.is_empty(),
            "nothing left for the poll thread to close"
        );
        assert_eq!(inner.armed.lock().expect("armed").slots.len(), 0);
    }

    /// The other side of that rule, and the one-shot invariant's kernel half:
    /// what the kernel does hold is deleted, exactly once — and the socket
    /// stays open until that delete is out, riding in the same drain.
    #[test]
    fn i_a_delete_of_a_registered_interest_is_emitted_once() {
        let inner = bare_inner();
        let mut out = Vec::new();
        let mut closing = Vec::new();
        let (server, _client) = pair();
        let fd = server.as_raw_fd();
        let socket = SocketId::of(&server);

        arm(&inner, fd, Interest::Write);
        inner.drain_changes(&mut out, &mut closing);
        inner.disarm_all(server.into());
        assert!(
            socket.is_open(),
            "registered: the close waits for the delete"
        );
        inner.drain_changes(&mut out, &mut closing);
        assert_eq!(out, [change(fd, Interest::Write, Action::Disarm)]);
        assert_eq!(closing.len(), 1, "the socket rides with its delete");
        assert!(
            socket.is_open(),
            "and is still open until the backend takes it"
        );
        // What a backend does once the delete is applied.
        closing.clear();
        assert!(!socket.is_open());

        inner.drain_changes(&mut out, &mut closing);
        assert!(
            out.is_empty(),
            "a drained change is not re-emitted: {out:?}"
        );
        assert_eq!(inner.armed.lock().expect("armed").slots.len(), 0);
    }

    /// Boundary: the poller is already shut down when the socket comes back.
    /// No poll thread will ever drain the delete, so the close is immediate,
    /// and the slot does not keep a socket nobody will take.
    #[test]
    fn o_a_socket_given_back_to_a_shut_down_poller_closes_at_once() {
        let inner = bare_inner();
        let mut out = Vec::new();
        let mut closing = Vec::new();
        let (server, _client) = pair();
        let fd = server.as_raw_fd();
        let socket = SocketId::of(&server);

        arm(&inner, fd, Interest::Read);
        inner.drain_changes(&mut out, &mut closing);
        inner.retire();
        inner.disarm_all(server.into());
        assert!(!socket.is_open(), "no thread left to close it later");
        assert_eq!(inner.armed.lock().expect("armed").slots.len(), 0);
    }

    /// A change a failed wait carried reaches the kernel with the next wait.
    /// Lost, this delete would leave a readable socket reported on every wait
    /// with no task to take it.
    #[test]
    fn n_a_change_a_failed_wait_carried_goes_out_with_the_next() {
        let inner = bare_inner();
        let mut turn = Turn::default();
        let (server, mut client) = pair();
        let fd = server.as_raw_fd();
        client.write_all(b"x").expect("peer write");

        arm(&inner, fd, Interest::Read);
        assert!(matches!(inner.turn(&mut turn), Turned::Waited));
        assert_eq!(turn.ready, [(fd, Interest::Read)]);

        // The delivery queued the one-shot delete; this wait carries it and
        // applies nothing.
        inner.failing_waits.store(1, Ordering::Release);
        assert!(matches!(inner.turn(&mut turn), Turned::Retry(_)));

        inner.backend.interrupt();
        assert!(matches!(inner.turn(&mut turn), Turned::Waited));
        assert!(
            turn.ready.is_empty(),
            "the delete never reached the kernel: {:?}",
            turn.ready
        );
    }

    /// A waker that reports each wake on a channel.
    fn signal() -> (Waker, std::sync::mpsc::Receiver<()>) {
        struct Signal(std::sync::mpsc::Sender<()>);
        impl std::task::Wake for Signal {
            fn wake(self: Arc<Self>) {
                let _ = self.0.send(());
            }
        }
        let (tx, rx) = std::sync::mpsc::channel();
        (Waker::from(Arc::new(Signal(tx))), rx)
    }

    fn stop(poller: &Poller) {
        poller.shutdown();
        wait_stopped(poller);
    }

    fn wait_stopped(poller: &Poller) {
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while poller.stopped().is_none() {
            assert!(
                std::time::Instant::now() < deadline,
                "the poller never stopped"
            );
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
    }

    use crate::runtime::restart::{RESTART_PAUSE_MAX, RESTART_PAUSE_MIN};

    /// `d` passes: the last start and its poller's stop move `d` into the
    /// past, so how long the poller ran is unchanged.
    fn elapse(slot: &PollerSlot, d: std::time::Duration) {
        let mut state = slot.state.lock().expect("slot");
        let state = &mut *state;
        let start = state.pause.last_mut().expect("a start");
        start.at = start.at.checked_sub(d).expect("rewind");
        if let Held::Poller(poller) = &state.held {
            let mut armed = poller.inner.armed();
            armed.stopped = armed.stopped.map(|at| at.checked_sub(d).expect("rewind"));
        }
    }

    /// The poller ran for `d` before it stopped.
    fn ran_for(slot: &PollerSlot, d: std::time::Duration) {
        let mut state = slot.state.lock().expect("slot");
        let start = state.pause.last_mut().expect("a start");
        start.at = start.at.checked_sub(d).expect("rewind");
    }

    /// What `get` gives on its first poll, `None` while it waits.
    fn get_now(slot: &PollerSlot) -> Option<io::Result<Arc<Poller>>> {
        let mut get = std::pin::pin!(slot.get());
        match get
            .as_mut()
            .poll(&mut std::task::Context::from_waker(Waker::noop()))
        {
            std::task::Poll::Ready(got) => Some(got),
            std::task::Poll::Pending => None,
        }
    }

    fn started_at(slot: &PollerSlot) -> crate::runtime::task::Instant {
        slot.state
            .lock()
            .expect("slot")
            .pause
            .started_at()
            .expect("a start")
    }

    fn pause(slot: &PollerSlot) -> std::time::Duration {
        slot.state
            .lock()
            .expect("slot")
            .pause
            .last_mut()
            .expect("a start")
            .pause
    }

    /// A stopped poller is replaced at once the first time. One that stops
    /// at once again is replaced only after its pause, which doubles to the
    /// longest and holds there, and one that ran for the longest pause
    /// starts the doubling again.
    #[test]
    fn z_a_poller_that_keeps_stopping_is_replaced_at_most_once_per_pause() {
        let slot = PollerSlot::new("RDTZ", ThreadPriority::CaServerHigh);
        let first = get_now(&slot).expect("no pause").expect("first");
        let running = get_now(&slot).expect("no pause").expect("running");
        assert!(Arc::ptr_eq(&first, &running));
        stop(&first);
        let mut poller = get_now(&slot)
            .expect("the first stop is replaced at once")
            .expect("replaced");
        assert!(!Arc::ptr_eq(&first, &poller));
        assert_eq!(pause(&slot), RESTART_PAUSE_MIN);

        let mut expected = RESTART_PAUSE_MIN;
        for _ in 0..8 {
            stop(&poller);
            assert!(get_now(&slot).is_none(), "a get in the pause waits");
            elapse(&slot, pause(&slot));
            poller = get_now(&slot)
                .expect("a start after the pause")
                .expect("started");
            expected = (expected * 2).min(RESTART_PAUSE_MAX);
            assert_eq!(pause(&slot), expected);
        }
        assert_eq!(
            expected, RESTART_PAUSE_MAX,
            "the loop reached the longest pause"
        );

        stop(&poller);
        ran_for(&slot, RESTART_PAUSE_MAX);
        get_now(&slot)
            .expect("a start after a poller that ran the longest pause")
            .expect("started");
        assert_eq!(pause(&slot), RESTART_PAUSE_MIN);
    }

    /// A get in the pause resolves by itself once the pause ends, with the
    /// one poller the pause allows: concurrent waiters share it.
    #[test]
    fn zb_a_get_in_the_pause_waits_for_it_to_end() {
        let slot = PollerSlot::new("RDTZB", ThreadPriority::CaServerHigh);
        for _ in 0..2 {
            stop(&get_now(&slot).expect("no pause").expect("started"));
        }
        assert!(get_now(&slot).is_none(), "the second stop starts a pause");
        let pause_ends = started_at(&slot)
            .checked_add(pause(&slot))
            .expect("pause end");
        let [a, b] = crate::runtime::task::test_block_on(crate::runtime::task::timeout(
            fact_budget::FACT_BUDGET,
            async { tokio::join!(slot.get(), slot.get()) },
        ))
        .map(|got| [got.0, got.1])
        .expect("a get in the pause resolves")
        .map(|got| got.expect("started after the pause"));
        assert!(Arc::ptr_eq(&a, &b), "one start for both waiters");
        assert!(
            started_at(&slot) >= pause_ends,
            "the start waited for the pause"
        );
    }

    /// A slot started at construction hands out that poller, and a closed
    /// one stops it and starts no other, however long after.
    #[test]
    fn zc_a_closed_slot_starts_no_poller() {
        let slot = PollerSlot::started("RDTZC", ThreadPriority::CaServerHigh).expect("started");
        let first = get_now(&slot).expect("no pause").expect("the first poller");
        slot.close();
        wait_stopped(&first);
        elapse(&slot, RESTART_PAUSE_MAX);
        get_now(&slot)
            .expect("a closed slot does not wait")
            .err()
            .expect("a closed slot starts nothing");
    }

    /// A start that fails is an attempt: the one after it waits its pause.
    #[test]
    fn za_a_failed_start_waits_its_pause() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let slot = PollerSlot::new("RDTF", ThreadPriority::CaServerHigh);
        // Every fd below the lowest free one is open, so a limit at it fails
        // the next fd made.
        let lowest = std::fs::File::open("/dev/null").expect("open").as_raw_fd();
        // SAFETY: plain-old-data out-parameter and argument.
        let saved = unsafe {
            let mut limit: libc::rlimit = std::mem::zeroed();
            assert_eq!(libc::getrlimit(libc::RLIMIT_NOFILE, &mut limit), 0);
            let saved = limit;
            limit.rlim_cur = lowest as libc::rlim_t;
            assert_eq!(libc::setrlimit(libc::RLIMIT_NOFILE, &limit), 0);
            saved
        };
        for attempt in ["the first start", "the retry a first failure allows"] {
            let failed = get_now(&slot)
                .expect(attempt)
                .err()
                .expect("the start fails");
            assert_eq!(failed.raw_os_error(), Some(libc::EMFILE), "{attempt}");
        }
        assert!(get_now(&slot).is_none(), "no start inside the pause");
        // SAFETY: as above.
        unsafe {
            assert_eq!(libc::setrlimit(libc::RLIMIT_NOFILE, &saved), 0);
        }
        elapse(&slot, RESTART_PAUSE_MIN);
        get_now(&slot)
            .expect("a start after the pause")
            .expect("started");
    }

    /// A refusal a wait recorded reaches its handle whatever the wait then
    /// returned: the select backend records a closed fd's and retries, and
    /// the retry can fail.
    #[test]
    fn y_a_refusal_is_delivered_whatever_the_wait_returns() {
        for (errno, retried) in [
            (libc::EINTR, false),
            (libc::ENOMEM, true),
            (libc::EINVAL, false),
        ] {
            let inner = bare_inner();
            let mut turn = Turn::default();
            let (refused, refused_rx) = signal();
            inner
                .arm(-1, Interest::Read, &refused)
                .expect("the arm is queued");
            inner.failing_after_backend.store(errno, Ordering::Release);
            let turned = inner.turn(&mut turn);
            assert_eq!(matches!(turned, Turned::Retry(_)), retried, "errno {errno}");
            refused_rx
                .try_recv()
                .unwrap_or_else(|_| panic!("errno {errno}: the refused handle is not woken"));
            let again = inner
                .arm(-1, Interest::Read, &refused)
                .expect_err("the refusal sticks");
            assert_eq!(again.kind(), io::ErrorKind::InvalidInput, "errno {errno}");
        }
    }

    /// A change the backend refuses is its handle's failure alone: that
    /// handle is woken and its next arm returns the refusal, and the poller
    /// goes on serving the others. Every host backend refuses a negative fd,
    /// which `Inner::arm` does not check.
    #[test]
    fn w_a_refused_change_fails_only_its_own_handle() {
        let poller = Poller::new("RDTW", ThreadPriority::CaServerHigh).expect("poller");
        let (server, mut client) = pair();
        let stream = poller.stream(server).expect("stream");
        let (parked, parked_rx) = signal();
        let mut cx = std::task::Context::from_waker(&parked);
        let mut byte = [0u8; 1];
        let mut buf = tokio::io::ReadBuf::new(&mut byte);
        assert!(stream.inner.poll_read(&mut cx, &mut buf).is_pending());

        let (refused, refused_rx) = signal();
        poller
            .inner
            .arm(-1, Interest::Read, &refused)
            .expect("the armed set takes it; the backend is what refuses");
        refused_rx
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the refused handle is woken");
        let err = poller
            .inner
            .arm(-1, Interest::Read, &refused)
            .expect_err("its next arm is the refusal");
        assert_eq!(err.kind(), io::ErrorKind::InvalidInput, "{err}");

        client.write_all(b"x").expect("peer write");
        parked_rx
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the parked read is still served");
        assert!(matches!(
            stream.inner.poll_read(&mut cx, &mut buf),
            std::task::Poll::Ready(Ok(()))
        ));
        assert_eq!(buf.filled(), b"x");
    }

    /// A wait that fails in a way no retry clears, and that no change caused,
    /// stops the poller: the parked read is woken and fails, where retrying
    /// would park it for good. `poll` refuses more entries than
    /// `RLIMIT_NOFILE` with `EINVAL`. The limit is the process's, so this runs
    /// in a process of its own.
    #[cfg(target_os = "linux")]
    #[test]
    fn x_a_wait_no_retry_clears_stops_the_poller() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let poller = Poller::new("RDTX", ThreadPriority::CaServerHigh).expect("poller");
        let (server, _client) = pair();
        let stream = poller.stream(server).expect("stream");
        let (parked, parked_rx) = signal();
        let mut cx = std::task::Context::from_waker(&parked);
        let mut byte = [0u8; 1];
        let mut buf = tokio::io::ReadBuf::new(&mut byte);
        assert!(stream.inner.poll_read(&mut cx, &mut buf).is_pending());

        // SAFETY: plain-old-data out-parameter and argument.
        unsafe {
            let mut limit: libc::rlimit = std::mem::zeroed();
            assert_eq!(libc::getrlimit(libc::RLIMIT_NOFILE, &mut limit), 0);
            // The wake pipe and the socket are two entries.
            limit.rlim_cur = 1;
            assert_eq!(libc::setrlimit(libc::RLIMIT_NOFILE, &limit), 0);
        }
        poller.inner.backend.interrupt();
        parked_rx
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the parked read is woken");
        match stream.inner.poll_read(&mut cx, &mut buf) {
            std::task::Poll::Ready(Err(e)) => assert_eq!(e.kind(), io::ErrorKind::Other, "{e}"),
            other => panic!("the read on a stopped poller did not fail: {other:?}"),
        }
    }

    /// A wake that does not go out fails no arm: the arm waits in the set
    /// for the poll thread's next turn, which the next interrupt still brings.
    #[cfg(not(target_os = "rtems"))]
    #[test]
    fn an_arm_whose_wake_fails_is_taken_on_the_next_turn() {
        let inner = bare_inner();
        let ActiveBackend::Poll(backend) = &inner.backend;
        let wait_broken = || {
            let mut pfd = libc::pollfd {
                fd: backend.wake().read_fd(),
                events: libc::POLLIN,
                revents: 0,
            };
            // SAFETY: `pfd` backs the pointer for the whole call.
            unsafe { libc::poll(&mut pfd, 1, 0) > 0 }
        };
        let (server, mut client) = pair();
        let (parked, parked_rx) = signal();

        backend.wake().fail_writes(1);
        inner
            .arm(server.as_raw_fd(), Interest::Read, &parked)
            .expect("an arm whose wake failed is still an arm");
        assert!(!wait_broken());
        inner.backend.interrupt();
        assert!(wait_broken(), "the next interrupt breaks the wait");

        client.write_all(b"x").expect("write");
        wait_readable(server.as_raw_fd());
        assert!(matches!(inner.turn(&mut Turn::default()), Turned::Waited));
        parked_rx
            .try_recv()
            .expect("the turn takes the arm and wakes its task");
        inner.disarm_all(server.into());
    }

    /// An arm whose wake failed, on an idle poller whose thread is already
    /// waiting, is taken all the same: no event ends that wait, so the
    /// [`WAIT_BOUND`] it was started with must.
    #[cfg(target_os = "linux")]
    #[test]
    fn an_idle_poller_takes_an_arm_whose_wake_failed() {
        let poller = Poller::new("RDTI", ThreadPriority::CaServerHigh).expect("poller");
        let (server, mut client) = pair();
        let stream = poller.stream(server).expect("stream");
        let poll = wait_syscall(ActiveBackend::new("RDTR").expect("backend"));
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !waiting_in("RDTI", poll) {
            assert!(
                std::time::Instant::now() < deadline,
                "the poll thread never waited"
            );
            std::thread::yield_now();
        }

        let ActiveBackend::Poll(backend) = &poller.inner.backend;
        backend.wake().fail_writes(1);
        let (parked, parked_rx) = signal();
        let mut cx = std::task::Context::from_waker(&parked);
        let mut byte = [0u8; 1];
        let mut buf = tokio::io::ReadBuf::new(&mut byte);
        assert!(stream.inner.poll_read(&mut cx, &mut buf).is_pending());
        client.write_all(b"x").expect("write");
        parked_rx
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the bound ends the wait the failed wake could not");
    }

    /// Whether this process's thread named `name` sleeps in syscall `nr`.
    #[cfg(target_os = "linux")]
    fn waiting_in(name: &str, nr: libc::c_long) -> bool {
        std::fs::read_dir("/proc/self/task")
            .expect("/proc/self/task")
            .filter_map(Result::ok)
            .filter(|task| {
                std::fs::read_to_string(task.path().join("comm"))
                    .is_ok_and(|comm| comm.trim_end() == name)
            })
            .any(|task| {
                task.file_name()
                    .to_str()
                    .and_then(|tid| tid.parse().ok())
                    .and_then(blocked_in)
                    == Some(nr)
            })
    }

    /// The syscall a thread blocked in `backend`'s wait sleeps in, which the
    /// arch and libc pick (`poll`, `ppoll`, `ppoll_time64`; `select`,
    /// `pselect6`): read off a thread blocked in a wait of its own.
    #[cfg(target_os = "linux")]
    pub(super) fn wait_syscall<B: Backend + Send + Sync + 'static>(backend: B) -> libc::c_long {
        let backend = Arc::new(backend);
        let stop = Arc::new(AtomicBool::new(false));
        let (tid_tx, tid_rx) = std::sync::mpsc::channel();
        let waiter = {
            let (backend, stop) = (Arc::clone(&backend), Arc::clone(&stop));
            std::thread::spawn(move || {
                tid_tx.send(this_thread()).expect("send");
                while !stop.load(Ordering::Acquire) {
                    backend
                        .wait(&[], &mut Vec::new(), &mut Vec::new(), &mut Vec::new())
                        .expect("wait");
                }
            })
        };
        let tid = tid_rx.recv().expect("the waiter's tid");
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        let nr = loop {
            if let Some(nr) = blocked_in(tid) {
                break nr;
            }
            assert!(
                std::time::Instant::now() < deadline,
                "the reference waiter never blocked"
            );
            std::thread::yield_now();
        };
        stop.store(true, Ordering::Release);
        backend.interrupt();
        waiter.join().expect("join");
        nr
    }

    #[cfg(target_os = "linux")]
    pub(super) fn this_thread() -> libc::pid_t {
        // SAFETY: `gettid` takes no arguments and cannot fail.
        unsafe { libc::syscall(libc::SYS_gettid) as libc::pid_t }
    }

    /// The syscall thread `tid` of this process sleeps in, if it sleeps.
    #[cfg(target_os = "linux")]
    pub(super) fn blocked_in(tid: libc::pid_t) -> Option<libc::c_long> {
        std::fs::read_to_string(format!("/proc/self/task/{tid}/syscall"))
            .ok()?
            .split_whitespace()
            .next()?
            .parse()
            .ok()
            .filter(|&nr| nr >= 0)
    }

    /// The poll thread's exit sweep: a parked task is woken, its next arm is
    /// refused, and a socket held for a delete that will never go out is
    /// closed.
    #[test]
    fn p_retire_wakes_the_parked_and_closes_what_it_holds() {
        struct Flag(AtomicBool);
        impl std::task::Wake for Flag {
            fn wake(self: Arc<Self>) {
                self.0.store(true, Ordering::Release);
            }
        }
        let inner = bare_inner();
        let mut out = Vec::new();
        let mut closing = Vec::new();
        let (parked, _c1) = pair();
        let parked_fd = parked.as_raw_fd();
        let parked_socket = SocketId::of(&parked);
        let (dropped, _c2) = pair();
        let dropped_fd = dropped.as_raw_fd();
        let dropped_socket = SocketId::of(&dropped);

        let woken = Arc::new(Flag(AtomicBool::new(false)));
        let waker = Waker::from(Arc::clone(&woken));
        inner.arm(parked_fd, Interest::Read, &waker).expect("arm");
        arm(&inner, dropped_fd, Interest::Read);
        inner.drain_changes(&mut out, &mut closing);
        inner.disarm_all(dropped.into());
        assert!(
            dropped_socket.is_open(),
            "held for a delete the thread now never sends"
        );

        inner.retire();
        assert!(woken.0.load(Ordering::Acquire), "the parked task is woken");
        assert!(
            !dropped_socket.is_open(),
            "the held socket is closed by the sweep"
        );
        assert!(
            parked_socket.is_open(),
            "a socket still owned by a task is not"
        );
        assert!(
            inner.arm(parked_fd, Interest::Read, &waker).is_err(),
            "the woken task's re-arm is refused, which is its error"
        );
        inner.disarm_all(parked.into());
        assert!(!parked_socket.is_open(), "and its own drop closes at once");
    }

    /// The whole point of the changelist: holding connections costs nothing
    /// per wait once they are registered. This is the assertion the old
    /// whole-armed-set design could not have made.
    #[test]
    fn j_a_quiet_armed_set_submits_no_changes() {
        let inner = bare_inner();
        let mut out = Vec::new();

        let mut closing = Vec::new();

        for fd in 3..11 {
            arm(&inner, fd, Interest::Read);
        }
        inner.drain_changes(&mut out, &mut closing);
        assert_eq!(out.len(), 8, "eight arms, eight changes: {out:?}");

        inner.drain_changes(&mut out, &mut closing);
        assert!(
            out.is_empty(),
            "eight registrations already placed cost nothing to keep: {out:?}"
        );
        assert_eq!(inner.armed_fds(), 8);
    }

    /// Both directions of one fd are one entry in the dirty list and two
    /// changes out of it — the boundary the per-fd change record exists to
    /// get right.
    #[test]
    fn k_both_directions_of_one_fd_drain_together() {
        let inner = bare_inner();
        let mut out = Vec::new();

        let mut closing = Vec::new();
        let (server, _client) = pair();
        let fd = server.as_raw_fd();

        arm(&inner, fd, Interest::Read);
        arm(&inner, fd, Interest::Write);
        assert_eq!(inner.armed.lock().expect("armed").dirty, [fd]);
        inner.drain_changes(&mut out, &mut closing);
        out.sort_by_key(|c| c.interest == Interest::Write);
        assert_eq!(
            out,
            [
                change(fd, Interest::Read, Action::Arm),
                change(fd, Interest::Write, Action::Arm)
            ]
        );

        inner.disarm_all(server.into());
        inner.drain_changes(&mut out, &mut closing);
        out.sort_by_key(|c| c.interest == Interest::Write);
        assert_eq!(
            out,
            [
                change(fd, Interest::Read, Action::Disarm),
                change(fd, Interest::Write, Action::Disarm)
            ]
        );
        assert_eq!(closing.len(), 1, "one socket behind the two deletes");
    }

    // RTEMS-EXEC-MODEL-ALLOW(3): checked - the connect and detach tests park a
    // tokio task on the poller as the eight above do, and pass in the
    // exec-backend suite.
    /// A connect parks on the poller and the stream it yields carries bytes.
    #[tokio::test]
    async fn s_a_connect_completes_on_the_poller_and_carries_bytes() {
        let poller = Poller::new("RDTA", ThreadPriority::CaServerHigh).expect("poller");
        let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind");
        let addr = listener.local_addr().expect("local_addr");
        let mut stream = tokio::time::timeout(fact_budget::FACT_BUDGET, poller.connect(addr))
            .await
            .expect("the connect resolves")
            .expect("a listener answers");
        let (mut server, _) = listener.accept().expect("accept");
        stream.write_all(b"hi").await.expect("write");
        let mut got = [0u8; 2];
        server.read_exact(&mut got).expect("read");
        assert_eq!(&got, b"hi");
    }

    /// A refusal is the connect's error, the remote end's, whether
    /// `connect()` returns it or `SO_ERROR` does after the wait.
    #[tokio::test]
    async fn t_a_refused_connect_fails_with_the_refusal() {
        let poller = Poller::new("RDTB", ThreadPriority::CaServerHigh).expect("poller");
        // Bound, never listening: connect's autobind skips a number bind()
        // took, so the dial cannot land on it and reach itself.
        let hold = socket2::Socket::new(socket2::Domain::IPV4, socket2::Type::STREAM, None)
            .expect("socket");
        hold.bind(&std::net::SocketAddr::from(([127, 0, 0, 1], 0)).into())
            .expect("bind");
        let addr = hold
            .local_addr()
            .expect("local_addr")
            .as_socket()
            .expect("inet");
        // Darwin and the BSDs drop a SYN to a bound, unconnected socket; a
        // connected hold is skipped, so the dial is refused.
        let _peer = (!cfg!(target_os = "linux")).then(|| {
            let peer = TcpListener::bind(("127.0.0.1", 0)).expect("bind the peer");
            hold.connect(&peer.local_addr().expect("local_addr").into())
                .expect("connect the hold");
            peer
        });
        let got = tokio::time::timeout(fact_budget::FACT_BUDGET, poller.connect(addr))
            .await
            .expect("the connect resolves");
        assert!(
            matches!(
                &got,
                Err(crate::runtime::socket::ConnectError::Remote(e))
                    if e.kind() == io::ErrorKind::ConnectionRefused
            ),
            "{:?}",
            got.err()
        );
    }

    /// A connect that cannot open its socket is this process's failure.
    #[test]
    fn ta_a_connect_with_no_socket_left_is_local() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let poller = Poller::new("RDTTA", ThreadPriority::CaServerHigh).expect("poller");
        let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind");
        let addr = listener.local_addr().expect("local_addr");
        // The socket is made on the first poll, which then has its answer.
        let got = {
            let _held = own_process::NoFdLeft::hold();
            let mut connect = std::pin::pin!(poller.connect(addr));
            connect
                .as_mut()
                .poll(&mut std::task::Context::from_waker(Waker::noop()))
        };
        let std::task::Poll::Ready(got) = got else {
            panic!("a connect with no fd left waits");
        };
        assert!(
            matches!(
                &got,
                Err(crate::runtime::socket::ConnectError::Local(e))
                    if e.raw_os_error() == Some(libc::EMFILE)
            ),
            "{:?}",
            got.err()
        );
    }

    /// A connect may end before, between or after the two questions: it is
    /// told as it ended, and one that ended before the arm still wakes. Each
    /// refusal is also asked as Darwin answers, whose `getpeername` gives
    /// `EINVAL` after it.
    #[test]
    fn tb_a_connect_that_ends_between_two_questions_is_told_as_it_ended() {
        use crate::runtime::socket::{ConnectError, Readiness, poll_ready};
        let poller = Poller::new("RDTTB", ThreadPriority::CaServerHigh).expect("poller");
        let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind");
        let closed = named_port::HeldPort::closed_tcp();
        let answered = listener.local_addr().expect("local_addr");
        let refused = std::net::SocketAddr::from(([127, 0, 0, 1], closed.port));
        for (remote, darwin) in [(answered, false), (refused, false), (refused, true)] {
            for ends_at in 0..3 {
                let case = format!("{remote} darwin {darwin} ends at {ends_at}");
                // Before its `connect()` a socket answers both questions as
                // one whose connect is under way.
                let socket =
                    socket2::Socket::new(socket2::Domain::IPV4, socket2::Type::STREAM, None)
                        .expect("socket");
                let stream = poller.stream(socket.into()).expect("stream");
                let stream = &*stream.inner;
                let ended = std::cell::Cell::new(false);
                let end_at = |point| {
                    if point != ends_at || ended.replace(true) {
                        return;
                    }
                    if let Err(e) = socket2::SockRef::from(&*stream.stream).connect(&remote.into())
                    {
                        assert_eq!(e.raw_os_error(), Some(libc::EINPROGRESS), "{case}");
                    }
                    let over = poll_ready(
                        &*stream.stream,
                        Readiness::Writable,
                        Some(fact_budget::FACT_BUDGET),
                    );
                    assert!(over.expect("poll"), "{case}: the connect ends");
                };
                let (waker, woken) = signal();
                let mut cx = std::task::Context::from_waker(&waker);
                let got = loop {
                    let polled = stream.poll_ended(
                        &mut cx,
                        || {
                            end_at(0);
                            match stream.has_peer() {
                                Err(_) if darwin && ended.get() => {
                                    Err(io::Error::from_raw_os_error(libc::EINVAL))
                                }
                                peer => peer,
                            }
                        },
                        || {
                            end_at(1);
                            let error = stream.stream.take_error();
                            end_at(2);
                            error
                        },
                    );
                    if let std::task::Poll::Ready(got) = polled {
                        break got;
                    }
                    woken
                        .recv_timeout(fact_budget::FACT_BUDGET)
                        .unwrap_or_else(|e| panic!("{case}: never woken: {e}"));
                };
                match got {
                    Ok(()) => assert_eq!(remote, answered, "{case}"),
                    Err(ConnectError::Remote(e)) => assert_eq!(
                        (remote, e.kind()),
                        (refused, io::ErrorKind::ConnectionRefused),
                        "{case}"
                    ),
                    Err(e) => panic!("{case}: {e:?}"),
                }
            }
        }
    }

    /// A detach owes the kernel the delete of an interest it holds, and the
    /// socket comes back only after it went out — blocking again.
    #[tokio::test]
    async fn u_a_detach_returns_the_socket_blocking_once_the_poller_let_go() {
        let poller = Poller::new("RDTC", ThreadPriority::CaServerHigh).expect("poller");
        let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind");
        let addr = listener.local_addr().expect("local_addr");
        let mut stream = tokio::time::timeout(fact_budget::FACT_BUDGET, poller.connect(addr))
            .await
            .expect("the connect resolves")
            .expect("a listener answers");
        let (mut server, _) = listener.accept().expect("accept");
        let fd = stream.socket().as_raw_fd();
        let registered = || {
            let armed = poller.inner.armed.lock().unwrap();
            armed
                .slots
                .get(&fd)
                .is_some_and(|slot| slot.read.registered)
        };
        {
            let mut byte = [0u8; 1];
            let mut read = std::pin::pin!(stream.read(&mut byte));
            let first = std::future::poll_fn(|cx| std::task::Poll::Ready(read.as_mut().poll(cx)));
            assert!(first.await.is_pending(), "nothing was sent");
            let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while !registered() {
                assert!(
                    std::time::Instant::now() < deadline,
                    "the read never registered"
                );
                tokio::time::sleep(std::time::Duration::from_millis(5)).await;
            }
        }

        let mut socket = stream.detach().await.expect("detach");
        assert!(
            !poller.inner.armed.lock().unwrap().slots.contains_key(&fd),
            "the socket came back with its delete still owed"
        );
        assert!(
            !socket2::SockRef::from(&socket)
                .nonblocking()
                .expect("O_NONBLOCK"),
            "the socket came back non-blocking"
        );
        server.write_all(b"hi").expect("write");
        let mut got = [0u8; 2];
        socket.read_exact(&mut got).expect("read");
        assert_eq!(&got, b"hi");
    }
}
