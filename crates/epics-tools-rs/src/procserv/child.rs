//! PTY-based child process management.
//!
//! Wraps `forkpty(3)` (via `nix::pty::forkpty`) to launch the
//! supervised child with its stdin/stdout/stderr connected to a
//! pseudo-terminal. The supervisor owns the master fd; we read its
//! output asynchronously via `tokio::io::unix::AsyncFd` and write
//! to it (filtered through `ignore_chars`) when forwarding party-line
//! input to the child stdin.
//!
//! Mirrors C `processClass` / `processFactory` (`processFactory.cc`):
//! - `forkpty` + `execvp`
//! - `setsid()` so signals to `-pid` reach the whole process group
//! - per-line PTY-master read with EIO/EOF → child-died detection
//! - `kill(-pid, sig)` for signal forwarding to the entire group, with a
//!   bare-pid fallback C lacks (see [`ChildHandle::signal`])
//! - reaping on SIGCHLD, without a thread that the system could refuse

use std::ffi::{CString, OsString};
use std::io;
use std::os::fd::{AsRawFd, OwnedFd, RawFd};
use std::path::{Path, PathBuf};
use std::sync::{Arc, LazyLock, Mutex, MutexGuard, PoisonError};

use epics_base_rs::runtime::crt_errno::errno_text;
use epics_base_rs::runtime::sync::mpsc;
use nix::errno::Errno;
use nix::pty::ForkptyResult;
use nix::sys::resource::{Resource, getrlimit, setrlimit};
use nix::sys::signal::{SigSet, Signal, kill};
use nix::sys::wait::{WaitStatus, waitpid};
use nix::unistd::Pid;
use tokio::task::JoinHandle;

use crate::procserv::error::{ProcServError, ProcServResult};
use crate::procserv::messages::program_name;

use pty_master::PtyMaster;

/// Faithful child-exit classification, mirroring C procServ's
/// `WIFEXITED` / `WIFSIGNALED` split in the SIGCHLD reaper
/// (`procServ.cc:794-805`). A signal death must NOT be collapsed into a
/// `128 + signo` exit code: C reports "killed by signal N" distinctly
/// from "Normal exit status = N", and `main` returns the `WEXITSTATUS`
/// (not `128+sig`) as procServ's own exit status (`procServ.cc:798,701`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChildExit {
    /// `WIFEXITED` — child exited normally with this status code.
    Exited(i32),
    /// `WIFSIGNALED` — child was terminated by this signal number.
    Signaled(i32),
    /// `waitpid` failed or returned an unhandled status (stopped/continued).
    Unknown,
}

/// Lifecycle event emitted by [`ChildHandle`] over its event channel.
#[derive(Debug)]
pub enum ChildEvent {
    /// PTY produced a chunk of output (child stdout/stderr).
    Output(Vec<u8>),
    /// Child process terminated. The supervisor consults the restart
    /// policy and either re-spawns or exits.
    Exited { exit: ChildExit },
}

/// Configuration for one child launch. Mirrors the subset of
/// [`crate::procserv::config::ChildConfig`] this module needs.
#[derive(Debug, Clone)]
pub struct ChildSpec {
    /// As [`crate::procserv::config::ChildConfig::program`].
    pub program: PathBuf,
    pub args: Vec<OsString>,
    pub cwd: Option<PathBuf>,
    pub ignore_chars: Vec<u8>,
    /// `RLIMIT_CORE` soft limit to set in the child before `exec`
    /// (`--coresize`). `None` ⇒ leave the inherited limit untouched.
    pub core_size: Option<u64>,
    /// As [`crate::procserv::config::ChildConfig::child_exec`].
    pub child_exec: Option<PathBuf>,
}

impl ChildSpec {
    /// The file executed, which the child also gets as its `argv[0]`.
    pub(crate) fn argv0(&self) -> &Path {
        self.child_exec.as_deref().unwrap_or(&self.program)
    }
}

/// Handle to a running child process. Cloning is cheap (Arcs inside).
#[derive(Clone)]
pub struct ChildHandle {
    tree: Arc<ProcessTree>,
    master: Arc<PtyMaster>,
    /// Filter applied to outbound bytes (matches C `--ignore` flag).
    ignore_chars: Arc<Vec<u8>>,
}

impl std::fmt::Debug for ChildHandle {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ChildHandle")
            .field("pid", &self.pid())
            .field("alive", &self.is_alive())
            .finish()
    }
}

impl ChildHandle {
    /// Spawn a new child via `forkpty` + `execvp`, returning the
    /// handle plus the receiver for [`ChildEvent`]s. The receiver is
    /// closed when the child exits and its PTY drains.
    ///
    /// One task per child owns the event stream, so `Exited` is its last
    /// event and comes after everything the child wrote; see `spawn_pump`.
    pub fn spawn(spec: &ChildSpec) -> ProcServResult<(Self, mpsc::Receiver<ChildEvent>)> {
        // Everything the child needs after the fork — CStrings, the
        // argv pointer vector, failure messages — is allocated here,
        // BEFORE forkpty (epics-base#211 fork-safety class; see
        // `ChildExecImage`).
        let image = ChildExecImage::prepare(spec)?;
        let child_ends = child_ends().map_err(ProcServError::Io)?;
        // SAFETY: forkpty is unsafe because between fork and exec we
        // may only call async-signal-safe functions. The child arm
        // calls exactly those: close, signal/pthread_sigmask, setrlimit,
        // chdir, execvp, write, _exit — no malloc, no stdio locks
        // (`in_child_setup_and_exec`).
        let result = unsafe { nix::pty::forkpty(None, None) }
            .map_err(|e| ProcServError::Forkpty(e.to_string()))?;

        match result {
            ForkptyResult::Parent { child, master } => Self::over(
                ProcessTree::new(child),
                child_ends,
                master,
                &spec.ignore_chars,
            ),
            ForkptyResult::Child => {
                // We're in the child. Exec the target program.
                // `in_child_setup_and_exec` returns `!` — either
                // execvp succeeds (we never return) or it reports via
                // raw `write(2)` and `_exit`s.
                in_child_setup_and_exec(spec, &image);
            }
        }
    }

    /// The handle of the child just forked, which is gone if there is none.
    fn over(
        tree: ProcessTree,
        child_ends: ChildEnds,
        master: OwnedFd,
        ignore_chars: &[u8],
    ) -> ProcServResult<(Self, mpsc::Receiver<ChildEvent>)> {
        let master = set_nonblocking(&master)
            .and_then(|()| PtyMaster::register(master))
            .map_err(|e| {
                let _ = tree.signal(Signal::SIGKILL);
                let _ = waitpid(tree.leader, None);
                ProcServError::Forkpty(format!("pty of the child: {e}"))
            })?;
        let (tree, master) = (Arc::new(tree), Arc::new(master));
        let (tx, rx) = mpsc::channel::<ChildEvent>(64);
        spawn_pump(tree.clone(), child_ends, master.clone(), tx);
        let handle = Self {
            tree,
            master,
            ignore_chars: Arc::new(ignore_chars.to_vec()),
        };
        Ok((handle, rx))
    }

    /// Write bytes to the child's stdin (PTY-master write). Called
    /// by the supervisor when a non-readonly client's input is
    /// being forwarded to the child via the party-line.
    ///
    /// `ignore_chars` from [`ChildSpec`] are filtered out before the
    /// write — matches C procServ's `--ignore` flag handled in
    /// `processClass::Send`.
    pub async fn write_stdin(&self, bytes: &[u8]) -> ProcServResult<()> {
        self.feed(&mut self.accepted(bytes).collect()).await
    }

    /// `bytes` without those the child is never sent.
    pub(crate) fn accepted(&self, bytes: &[u8]) -> impl Iterator<Item = u8> {
        bytes
            .iter()
            .copied()
            .filter(|b| !self.ignore_chars.contains(b))
    }

    /// Write `input` to the child, taking out what is written: a call that is
    /// dropped and made again goes on where it was. Nothing is left of what a
    /// child cannot be sent.
    pub(crate) async fn feed(&self, input: &mut Vec<u8>) -> ProcServResult<()> {
        let fed = self.write_out(input).await;
        if fed.is_err() {
            input.clear();
        }
        fed
    }

    async fn write_out(&self, input: &mut Vec<u8>) -> ProcServResult<()> {
        while !input.is_empty() {
            if !self.is_alive() {
                return Err(ProcServError::ChildExited(None));
            }
            let mut guard = self.master.writable().await.map_err(ProcServError::Io)?;
            let written = guard.try_io(|master| {
                // SAFETY: `input` is readable for its length and `master` keeps
                // its descriptor open.
                let n =
                    unsafe { libc::write(master.as_raw_fd(), input.as_ptr().cast(), input.len()) };
                usize::try_from(n).map_err(|_| io::Error::last_os_error())
            });
            if let Ok(written) = written {
                input.drain(..written.map_err(ProcServError::Io)?);
            }
        }
        Ok(())
    }

    /// Send a signal to the child's process tree, while the child is not
    /// reaped: `ESRCH` after that. What the child leaves behind is killed as
    /// it is reaped, so there is nobody to signal then.
    ///
    /// Falling back to the bare pid on `ESRCH` is the one place this port
    /// diverges from C. `forkpty` returns in the parent the moment `fork`
    /// does, but the child becomes a group leader only when it reaches
    /// `setsid` inside `login_tty`; a signal sent in that window addresses a
    /// group of nobody, and the busier the run queue the wider the window. C
    /// has the identical race — `kill(-_pid, signal)`
    /// (`processFactory.cc:284`) against `setsid()` in the forked child
    /// (`processFactory.cc:204`) — and ignores the return, so an operator's
    /// `^X` there is simply lost. A child that has not reached `setsid` has
    /// not `exec`ed either, so it can have no grandchildren: signalling it
    /// directly reaches exactly the set the group would have.
    pub fn signal(&self, signo: i32) -> ProcServResult<()> {
        let sig = Signal::try_from(signo)
            .map_err(|e| ProcServError::Config(format!("invalid signal {signo}: {e}")))?;
        self.tree
            .signal(sig)
            .map_err(|e| ProcServError::Io(io::Error::other(e.to_string())))?;
        Ok(())
    }

    /// Whether the child is currently alive. The menu-key dispatch
    /// (`Action::evaluate(child_alive=…)`) consults this each
    /// keystroke.
    pub fn is_alive(&self) -> bool {
        !*self.tree.reaped()
    }

    /// PID of the child (for info-file rendering).
    pub fn pid(&self) -> i32 {
        self.tree.leader.as_raw()
    }
}

/// The process group of a child, and the one owner of the signals to it.
///
/// Until the child is reaped its pid is its own, and so is the group of that
/// number; from then on both can be another process's. The lock makes the check
/// and the signal one step for [`Self::reap`].
struct ProcessTree {
    leader: Pid,
    reaped: Mutex<bool>,
}

impl ProcessTree {
    fn new(leader: Pid) -> Self {
        Self {
            leader,
            reaped: Mutex::new(false),
        }
    }

    fn reaped(&self) -> MutexGuard<'_, bool> {
        self.reaped.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn group(&self) -> Pid {
        Pid::from_raw(-self.leader.as_raw())
    }

    /// Signal the group if there is one yet, otherwise the child itself.
    fn signal(&self, sig: Signal) -> nix::Result<()> {
        let reaped = self.reaped();
        if *reaped {
            return Err(Errno::ESRCH);
        }
        match kill(self.group(), sig) {
            Err(Errno::ESRCH) => kill(self.leader, sig),
            other => other,
        }
    }

    /// If the child has ended, kill what it leaves behind as C
    /// `~processClass` does (`processFactory.cc:117`), and reap it.
    fn reap(&self) -> nix::Result<Option<WaitStatus>> {
        let mut reaped = self.reaped();
        let ended = has_ended(self.leader);
        if ended == Ok(false) {
            return Ok(None);
        }
        *reaped = true;
        ended?;
        let _ = kill(self.group(), Signal::SIGKILL);
        waitpid(self.leader, None).map(Some)
    }

    /// Reap the child when it ends, of which `child_ends` tells.
    async fn reaped_at_end(&self, mut child_ends: ChildEnds) -> nix::Result<WaitStatus> {
        loop {
            if let Some(status) = self.reap()? {
                return Ok(status);
            }
            child_ends.recv().await;
        }
    }
}

type ChildEnds = epics_base_rs::runtime::signal::Signal;

/// The `SIGCHLD`s from here on, also in a process that was started with that
/// signal ignored or blocked.
fn child_ends() -> io::Result<ChildEnds> {
    let mut sigchld = SigSet::empty();
    sigchld.add(Signal::SIGCHLD);
    sigchld.thread_unblock()?;
    epics_base_rs::runtime::signal::signal(tokio::signal::unix::SignalKind::child())
}

/// Whether the child `pid` has ended. It is left to be reaped.
fn has_ended(pid: Pid) -> nix::Result<bool> {
    // SAFETY: an all-zero `siginfo_t` is a valid one for `waitid` to fill.
    let (result, info) = unsafe {
        let mut info: libc::siginfo_t = std::mem::zeroed();
        let result = libc::waitid(
            libc::P_PID,
            pid.as_raw() as libc::id_t,
            &mut info,
            libc::WEXITED | libc::WNOWAIT | libc::WNOHANG,
        );
        (result, info)
    };
    Errno::result(result).map(|_| info.si_signo != 0)
}

/// Exit status of a child that could not be launched.
///
/// C `processFactory.cc:211-221`: a failed `chdir` falls through the
/// `else`, a failed `execvp` returns, and both land on the single
/// `exit( -1 )` — wait status 255. procServ then broadcasts
/// `@@@ Received a sigChild ... Normal exit status = 255`, which is the
/// number wrappers, systemd units, and log scrapers key on for a launch
/// failure. Shell conventions (126 = not executable, 127 = not found)
/// are NOT what procServ reports, so every setup/exec failure in this
/// function exits with this one status.
const CHILD_LAUNCH_FAILURE_EXIT: i32 = 255;

/// The three signals C's supervisor blocks in `main` and never unblocks —
/// `sigprocmask(SIG_BLOCK, {SIGPIPE, SIGTERM, SIGHUP})` (`procServ.cc:490-494`,
/// so `pselect` can unblock them atomically). The child branch of
/// `processFactory.cc:196-215` restores neither the mask nor the dispositions
/// before `execvp`, and POSIX preserves the signal mask across `execve` — so a
/// C-launched child runs with exactly these three blocked.
const C_CHILD_BLOCKED_SIGNALS: [Signal; 3] = [Signal::SIGPIPE, Signal::SIGTERM, Signal::SIGHUP];

/// Give the child the signal environment a C procServ child gets, replacing the
/// one it would otherwise inherit from the Rust supervisor (R6-75).
///
/// Two halves, both from C, and they only make sense together:
///
/// * **Dispositions → `SIG_DFL`.** C installs *handlers* for SIGPIPE/SIGTERM/
///   SIGHUP (`OnSigPipe`/`OnSigTerm`/`OnSigHup`, `procServ.cc:496-501`), and
///   `execve` resets handled signals to the default. The Rust supervisor instead
///   sets `SIGPIPE = SIG_IGN` (`daemon.rs`, and the Rust runtime does it at
///   startup regardless) — and an *ignored* disposition survives `execve`, so the
///   child, its grandchildren, and everything below inherited a permanently
///   ignored SIGPIPE that no C child has.
/// * **Mask → the three blocked.** With the dispositions defaulted but the mask
///   left empty, the child would *die* on a broken pipe — which no C child does
///   either, because C leaks its `pselect` block mask into it. Copying only half
///   of C's state would produce a child that matches neither.
///
/// Consequence, faithful to C: a child cannot be killed with SIGTERM or SIGHUP
/// (blocked → pending, never delivered). C's default `killSig` is SIGKILL
/// (`procServ.cc:71`) which is unblockable, and `--killsig 2` (SIGINT, the common
/// site override) is not in the blocked set, so both real kill paths still work —
/// exactly as they do, and don't, under C.
///
/// SIGINT/SIGQUIT/SIGXFSZ are deliberately untouched: C sets them to `SIG_IGN`
/// in the parent (`procServ.cc:502-508`; SIGINT/SIGQUIT only in foreground mode,
/// SIGXFSZ always) and an ignored disposition is inherited through `execvp`,
/// which is already what the port's child sees now that
/// [`super::daemon::install_signal_handlers`] owns the parent dispositions.
///
/// Async-signal-safe (`sigaction`/`pthread_sigmask` only), as required between
/// `fork` and `exec`. Failures are unreportable here and non-fatal — the child
/// still execs, as it would in C, where none of these calls are checked either.
fn restore_c_child_signal_environment() {
    for sig in C_CHILD_BLOCKED_SIGNALS {
        // SAFETY: disposition-only (SIG_DFL), no userspace handler installed;
        // `sigaction` is async-signal-safe.
        unsafe {
            let _ = nix::sys::signal::signal(sig, nix::sys::signal::SigHandler::SigDfl);
        }
    }
    let mut blocked = nix::sys::signal::SigSet::empty();
    for sig in C_CHILD_BLOCKED_SIGNALS {
        blocked.add(sig);
    }
    let _ = blocked.thread_block();
}

/// Everything the post-fork child path needs, built in the parent
/// BEFORE `forkpty` (upstream fork-safety class, epics-base#211).
/// Other threads run in the process that forks, so at fork time one of
/// them can hold the malloc arena or the stdio lock; a child-side
/// `CString::new` or `eprintln!` can then deadlock before ever reaching
/// `execvp`. `argv_ptrs` is the NULL-terminated `execvp` vector; it borrows
/// `_argv`'s heap buffers, which stay put when the struct moves.
struct ChildExecImage {
    cwd: Option<CString>,
    exec: CString,
    _argv: Vec<CString>,
    argv_ptrs: Vec<*const libc::c_char>,
    /// The two lines of a failure (`processFactory.cc:211-220`), up to the
    /// text of the errno.
    chdir_fail: Vec<u8>,
    exec_fail: Vec<u8>,
    /// `strerror` by errno, which may allocate and take a lock itself.
    errno_text: &'static [String],
    /// The child closes these before anything else: until then an abstract
    /// socket of the server is in use, whatever the server does.
    closed_by_exec: Vec<RawFd>,
}

impl ChildExecImage {
    fn prepare(spec: &ChildSpec) -> ProcServResult<Self> {
        let cstr = |bytes: &[u8], what: &str| {
            CString::new(bytes).map_err(|_| ProcServError::Config(format!("{what} contains NUL")))
        };
        let cwd = match &spec.cwd {
            Some(p) => Some(cstr(p.as_os_str().as_encoded_bytes(), "chdir path")?),
            None => None,
        };
        let exec = cstr(spec.argv0().as_os_str().as_encoded_bytes(), "executable")?;
        let mut argv: Vec<CString> = Vec::with_capacity(2 + spec.args.len());
        argv.push(exec.clone());
        if spec.child_exec.is_some() {
            argv.push(cstr(
                spec.program.as_os_str().as_encoded_bytes(),
                "command",
            )?);
        }
        for a in &spec.args {
            argv.push(cstr(a.as_encoded_bytes(), "argument")?);
        }
        let mut argv_ptrs: Vec<*const libc::c_char> = argv.iter().map(|c| c.as_ptr()).collect();
        argv_ptrs.push(std::ptr::null());

        static ERRNO_TEXT: LazyLock<Vec<String>> =
            LazyLock::new(|| (0..256).map(errno_text).collect());
        let name = program_name();
        let chdir_fail = spec.cwd.as_ref().map_or_else(String::new, |p| {
            format!("{name}: child could not chdir to {}, ", p.display())
        });
        let exec_fail = format!(
            "{name}: child could not execute: {}, ",
            spec.argv0().display()
        );

        Ok(Self {
            cwd,
            exec,
            _argv: argv,
            argv_ptrs,
            chdir_fail: chdir_fail.into_bytes(),
            exec_fail: exec_fail.into_bytes(),
            errno_text: &ERRNO_TEXT,
            closed_by_exec: closed_by_exec(),
        })
    }

    /// Async-signal-safe: no allocation, no stdio lock.
    fn write_failure(&self, line: &[u8], errno: i32) {
        let text = usize::try_from(errno)
            .ok()
            .and_then(|errno| self.errno_text.get(errno))
            .map_or("Unknown error", String::as_str);
        for part in [line, text.as_bytes(), b"\n"] {
            let _ = unsafe { libc::write(2, part.as_ptr().cast(), part.len()) };
        }
    }
}

/// None where there is no `/proc`, nor an abstract socket.
pub(crate) fn closed_by_exec() -> Vec<RawFd> {
    let open = std::fs::read_dir("/proc/self/fd").into_iter().flatten();
    open.flatten()
        .filter_map(|fd| fd.file_name().to_str()?.parse().ok())
        // SAFETY: the call reads a flag, also of a number that is not open.
        .filter(|&fd| fd > 2 && unsafe { libc::fcntl(fd, libc::F_GETFD) } == libc::FD_CLOEXEC)
        .collect()
}

/// In-child path of `forkpty` — optional chdir, then `execvp` the
/// target program. Never returns on success; on failure reports via raw
/// `write(2)` (back through the PTY to the parent) and `_exit`s with
/// [`CHILD_LAUNCH_FAILURE_EXIT`].
///
/// Everything here must be async-signal-safe: another thread of the
/// supervisor can hold the malloc arena or the stdio lock at the fork, and
/// the child inherits it held. All allocation and formatting happened in
/// [`ChildExecImage::prepare`] before the fork; this path is limited to
/// `close(2)`, signal/sigmask restoration, `setrlimit`, `chdir(2)`, `execvp(3)`
/// (whose PATH walk uses stack buffers in modern glibc/musl — the same
/// post-fork call C procServ makes), `write(2)`, and `_exit(2)`.
///
/// Note: `forkpty(3)` already calls `setsid()` internally and
/// connects the slave fd as the controlling terminal, so we MUST
/// NOT call `setsid` here again — it would return `EPERM` because
/// we're already a session leader.
fn in_child_setup_and_exec(spec: &ChildSpec, image: &ChildExecImage) -> ! {
    for &fd in &image.closed_by_exec {
        unsafe { libc::close(fd) };
    }
    // R6-75: hand the child C's signal environment, not the Rust runtime's.
    restore_c_child_signal_environment();

    // Apply the core-dump rlimit before chdir/exec, matching C's order
    // (processFactory.cc:206-210): `getrlimit` to keep the hard limit,
    // set only the soft limit (`rlim_cur`) to `coreSize`. Best-effort —
    // C ignores the setrlimit return too. getrlimit/setrlimit are
    // async-signal-safe, so this is safe in the post-forkpty child.
    if let Some(core) = spec.core_size
        && let Ok((_, hard)) = getrlimit(Resource::RLIMIT_CORE)
    {
        let _ = setrlimit(Resource::RLIMIT_CORE, core, hard);
    }

    let there = image
        .cwd
        .as_ref()
        .is_none_or(|cwd| unsafe { libc::chdir(cwd.as_ptr()) } == 0);
    if there {
        unsafe { libc::execvp(image.exec.as_ptr(), image.argv_ptrs.as_ptr()) };
    }
    let errno = Errno::last_raw();
    if !there {
        image.write_failure(&image.chdir_fail, errno);
    }
    image.write_failure(&image.exec_fail, errno);
    unsafe { libc::_exit(CHILD_LAUNCH_FAILURE_EXIT) }
}

/// Set `O_NONBLOCK` on a borrowed fd. Required before wrapping in
/// `AsyncFd` — otherwise `try_io`'s read syscall blocks indefinitely
/// on no-data instead of returning `EAGAIN` for the runtime to wait.
fn set_nonblocking(fd: &OwnedFd) -> io::Result<()> {
    let raw = fd.as_raw_fd();
    let flags = unsafe { libc::fcntl(raw, libc::F_GETFL) };
    if flags < 0 {
        return Err(io::Error::last_os_error());
    }
    if unsafe { libc::fcntl(raw, libc::F_SETFL, flags | libc::O_NONBLOCK) } < 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

/// More than a tty holds for its master (64 KiB of flip buffers and a line
/// buffer of 4 KiB). What a dead child wrote is within that many bytes, whatever
/// a grandchild goes on writing.
const PTY_CAPACITY: usize = 128 * 1024;

/// The child's event stream: its output, then its exit.
fn spawn_pump(
    tree: Arc<ProcessTree>,
    child_ends: ChildEnds,
    master: Arc<PtyMaster>,
    tx: mpsc::Sender<ChildEvent>,
) -> JoinHandle<()> {
    tokio::spawn(async move {
        let mut reaped = std::pin::pin!(tree.reaped_at_end(child_ends));
        let mut buf = vec![0u8; 4096];
        let mut open = true;
        let status = loop {
            tokio::select! {
                status = &mut reaped => break status,
                read = read_when_ready(&master, &mut buf), if open => match read {
                    Ok(n) if n > 0 => {
                        if tx.send(ChildEvent::Output(buf[..n].to_vec())).await.is_err() {
                            drop(master);
                            let _ = reaped.await;
                            return;
                        }
                    }
                    // The child closed its terminal (EIO on Linux); it may
                    // go on running without one.
                    end => {
                        tracing::debug!(?end, "procserv child PTY closed");
                        open = false;
                    }
                },
            }
        };
        // Preserve C's WIFEXITED/WIFSIGNALED distinction (procServ.cc:794-805):
        // a signal death is reported as such, never folded into 128+sig.
        let exit = match status {
            Ok(WaitStatus::Exited(_, code)) => ChildExit::Exited(code),
            Ok(WaitStatus::Signaled(_, sig, _)) => ChildExit::Signaled(sig as i32),
            _ => ChildExit::Unknown,
        };
        let mut left = PTY_CAPACITY;
        while open && left > 0 {
            match read_now(&master, &mut buf) {
                Ok(n) if n > 0 => {
                    left = left.saturating_sub(n);
                    if tx
                        .send(ChildEvent::Output(buf[..n].to_vec()))
                        .await
                        .is_err()
                    {
                        return;
                    }
                }
                _ => open = false,
            }
        }
        let _ = tx.send(ChildEvent::Exited { exit }).await;
    })
}

fn read_now(master: &PtyMaster, buf: &mut [u8]) -> io::Result<usize> {
    loop {
        // SAFETY: `buf` is writable for `buf.len()` bytes and `master` keeps
        // its descriptor open.
        let n = unsafe { libc::read(master.as_raw_fd(), buf.as_mut_ptr().cast(), buf.len()) };
        if n >= 0 {
            return Ok(n as usize);
        }
        let e = io::Error::last_os_error();
        if e.kind() != io::ErrorKind::Interrupted {
            return Err(e);
        }
    }
}

async fn read_when_ready(master: &PtyMaster, buf: &mut [u8]) -> io::Result<usize> {
    loop {
        let mut guard = master.readable().await?;
        if let Ok(read) = guard.try_io(|_| read_now(master, buf)) {
            return read;
        }
    }
}

mod pty_master {
    use std::io;
    use std::os::fd::{AsRawFd, OwnedFd, RawFd};

    use tokio::io::unix::{AsyncFd, AsyncFdReadyGuard};

    /// The PTY master registered with the tokio reactor.
    ///
    /// `AsyncFd::register` needs the fd open, and the same fd, for the
    /// registration's whole life. The `AsyncFd` owns the `OwnedFd`, and this
    /// module hands out only `&self` access to it, so nothing can reach
    /// `AsyncFd::get_mut` or `into_inner` to close or swap it while registered.
    pub(super) struct PtyMaster(AsyncFd<OwnedFd>);

    impl PtyMaster {
        pub(super) fn register(master: OwnedFd) -> io::Result<Self> {
            // SAFETY: `master` is open and owned by the `AsyncFd` from here on;
            // see the type's invariant for why it stays so until drop.
            let fd = unsafe { AsyncFd::register(master) }?;
            Ok(Self(fd))
        }

        pub(super) async fn readable(&self) -> io::Result<AsyncFdReadyGuard<'_, OwnedFd>> {
            self.0.readable().await
        }

        pub(super) async fn writable(&self) -> io::Result<AsyncFdReadyGuard<'_, OwnedFd>> {
            self.0.writable().await
        }
    }

    impl AsRawFd for PtyMaster {
        fn as_raw_fd(&self) -> RawFd {
            self.0.as_raw_fd()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use tokio::time::{Duration, sleep};

    /// Drain `rx` until the channel closes or `deadline` elapses,
    /// collecting all output.
    async fn drain_until_closed(
        rx: &mut mpsc::Receiver<ChildEvent>,
        deadline: epics_base_rs::runtime::task::Instant,
    ) -> (Vec<u8>, bool) {
        let mut output = Vec::new();
        let mut exited = false;
        while epics_base_rs::runtime::task::Instant::now() < deadline {
            tokio::select! {
                ev = rx.recv() => match ev {
                    Some(ChildEvent::Output(b)) => output.extend_from_slice(&b),
                    Some(ChildEvent::Exited { .. }) => exited = true,
                    None => break,
                },
                _ = sleep(Duration::from_millis(50)) => {}
            }
        }
        (output, exited)
    }

    /// The name of an abstract socket is free although the child cannot run its
    /// program yet, which another process has a lease on.
    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn a_child_gives_up_the_servers_sockets_before_the_exec() {
        use std::os::linux::net::SocketAddrExt;
        use std::os::unix::net::{SocketAddr, UnixListener};

        let dir = tempfile::tempdir().unwrap();
        let program = dir.path().join("program");
        std::fs::copy("/bin/true", &program).unwrap();
        let leased = std::fs::File::open(&program).unwrap();
        // SAFETY: calls on a signal nothing here uses and on an open descriptor.
        unsafe {
            libc::signal(libc::SIGIO, libc::SIG_IGN);
            let lease = libc::fcntl(leased.as_raw_fd(), libc::F_SETLEASE, libc::F_WRLCK);
            assert_eq!(lease, 0, "{}", io::Error::last_os_error());
        }

        let name = SocketAddr::from_abstract_name(dir.path().as_os_str().as_encoded_bytes());
        let name = name.unwrap();
        let listener = UnixListener::bind_addr(&name).unwrap();
        let spec = ChildSpec {
            program,
            args: Vec::new(),
            cwd: None,
            ignore_chars: Vec::new(),
            core_size: None,
            child_exec: None,
        };
        let (handle, mut rx) = ChildHandle::spawn(&spec).unwrap();
        drop(listener);
        let start = std::time::Instant::now();
        while let Err(e) = UnixListener::bind_addr(&name) {
            assert!(start.elapsed() < fact_budget::FACT_BUDGET, "{e}");
            tokio::task::yield_now().await;
        }
        let runs = std::fs::read_link(format!("/proc/{}/exe", handle.pid()));
        assert_eq!(runs.ok(), std::env::current_exe().ok());

        drop(leased);
        while let Some(event) = rx.recv().await {
            if let ChildEvent::Exited { exit } = event {
                assert_eq!(exit, ChildExit::Exited(0));
            }
        }
    }

    /// `Exited` is the last event, after all that the child wrote, even when
    /// the child was dead before the first read.
    #[tokio::test]
    async fn the_exit_comes_after_the_last_output() {
        const LEN: usize = 3000;
        let spec = ChildSpec {
            program: PathBuf::from("/bin/sh"),
            args: vec![
                "-c".into(),
                format!("printf '%0{LEN}d'; echo the end").into(),
            ],
            cwd: None,
            ignore_chars: Vec::new(),
            core_size: None,
            child_exec: None,
        };
        for _ in 0..20 {
            let (_handle, mut rx) = ChildHandle::spawn(&spec).expect("spawn");
            let mut events = Vec::new();
            while let Some(event) = rx.recv().await {
                events.push(event);
            }
            assert!(
                matches!(events.pop(), Some(ChildEvent::Exited { .. })),
                "the stream ends with the exit"
            );
            let output: Vec<u8> = events
                .into_iter()
                .flat_map(|event| match event {
                    ChildEvent::Output(bytes) => bytes,
                    ChildEvent::Exited { .. } => panic!("two exits"),
                })
                .collect();
            assert!(output.ends_with(b"the end\r\n") && output.len() > LEN);
        }
    }

    #[tokio::test]
    async fn a_child_whose_terminal_cannot_be_watched_is_gone() {
        let mut child = std::process::Command::new("/bin/sleep")
            .arg("600")
            .spawn()
            .unwrap();
        let tree = ProcessTree::new(Pid::from_raw(child.id() as i32));
        // A kqueue watches a file, but no directory.
        let not_a_terminal = std::fs::File::open("/").unwrap().into();
        let refused = ChildHandle::over(tree, child_ends().unwrap(), not_a_terminal, &[]);
        assert!(matches!(refused, Err(ProcServError::Forkpty(_))));
        let left = child.try_wait().unwrap_err();
        assert_eq!(left.raw_os_error(), Some(libc::ECHILD));
    }

    #[tokio::test]
    #[cfg_attr(
        target_os = "macos",
        ignore = "the kernel drops the output of a child that has ended when the server closes its side of the terminal"
    )]
    async fn spawn_echo_child_yields_output_and_exits() {
        let spec = ChildSpec {
            program: PathBuf::from("/bin/echo"),
            args: vec!["hello procserv".into()],
            cwd: None,
            ignore_chars: Vec::new(),
            core_size: None,
            child_exec: None,
        };
        let (handle, mut rx) = ChildHandle::spawn(&spec).expect("spawn");
        let deadline = epics_base_rs::runtime::task::deadline_from_now(Duration::from_secs(3));
        let (output, exited) = drain_until_closed(&mut rx, deadline).await;

        assert!(exited, "child should have exited");
        assert!(!handle.is_alive(), "alive flag should flip false");
        let text = String::from_utf8_lossy(&output);
        assert!(text.contains("hello procserv"), "got: {text:?}");
    }

    #[tokio::test]
    #[cfg_attr(
        target_os = "macos",
        ignore = "the kernel drops the output of a child that has ended when the server closes its side of the terminal"
    )]
    async fn child_gets_an_argument_that_is_not_utf8_byte_for_byte() {
        use std::os::unix::ffi::OsStringExt;
        let spec = ChildSpec {
            program: PathBuf::from("/bin/echo"),
            args: vec![OsString::from_vec(b"caf\xe9".to_vec())],
            cwd: None,
            ignore_chars: Vec::new(),
            core_size: None,
            child_exec: None,
        };
        let (_handle, mut rx) = ChildHandle::spawn(&spec).expect("spawn");
        let deadline = epics_base_rs::runtime::task::deadline_from_now(fact_budget::FACT_BUDGET);
        let (output, _exited) = drain_until_closed(&mut rx, deadline).await;
        assert_eq!(output, b"caf\xe9\r\n");
    }

    /// Drain until the channel closes, returning the final exit
    /// classification (the last `Exited` seen). Mirrors
    /// [`drain_until_closed`] but keeps the [`ChildExit`] value.
    async fn drain_for_exit(
        rx: &mut mpsc::Receiver<ChildEvent>,
        deadline: epics_base_rs::runtime::task::Instant,
    ) -> Option<ChildExit> {
        let mut exit = None;
        while epics_base_rs::runtime::task::Instant::now() < deadline {
            tokio::select! {
                ev = rx.recv() => match ev {
                    Some(ChildEvent::Output(_)) => {}
                    Some(ChildEvent::Exited { exit: e }) => exit = Some(e),
                    None => break,
                },
                _ = sleep(Duration::from_millis(50)) => {}
            }
        }
        exit
    }

    /// R6-75: the exec'd child must see C's signal state, read back from the
    /// kernel (`/proc/self/status`) rather than from our own bookkeeping.
    ///
    /// * `SigIgn` must NOT contain SIGPIPE. The Rust runtime ignores SIGPIPE and
    ///   an ignored disposition survives `execve`, so without the fix every
    ///   child — and every grandchild — inherited it. C's parent installs a
    ///   *handler* (`procServ.cc:496-497`), which `execve` resets to SIG_DFL.
    /// * `SigBlk` must contain SIGHUP, SIGPIPE and SIGTERM — C's `pselect` block
    ///   mask (`procServ.cc:490-494`), never restored before `execvp`
    ///   (`processFactory.cc:196-215`) and preserved across it by POSIX.
    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn child_signal_state_matches_a_c_procserv_child() {
        // `cat` touches no signals of its own, so what it reports is exactly
        // what execvp handed it.
        let spec = ChildSpec {
            program: PathBuf::from("/bin/cat"),
            args: vec!["/proc/self/status".into()],
            cwd: None,
            ignore_chars: Vec::new(),
            core_size: None,
            child_exec: None,
        };
        let (_handle, mut rx) = ChildHandle::spawn(&spec).expect("spawn");
        let deadline = epics_base_rs::runtime::task::deadline_from_now(Duration::from_secs(3));
        let (output, _exited) = drain_until_closed(&mut rx, deadline).await;
        let text = String::from_utf8_lossy(&output);

        let field = |name: &str| -> u64 {
            let line = text
                .lines()
                .find(|l| l.starts_with(name))
                .unwrap_or_else(|| panic!("no {name} in /proc/self/status:\n{text}"));
            let hex = line.split_whitespace().nth(1).expect("value");
            u64::from_str_radix(hex, 16).expect("hex mask")
        };
        // /proc bit N-1 corresponds to signal N.
        let bit = |signo: i32| 1_u64 << (signo - 1);

        let ignored = field("SigIgn:");
        assert_eq!(
            ignored & bit(libc::SIGPIPE),
            0,
            "SIGPIPE must not reach the child ignored (SigIgn={ignored:#x})"
        );

        let blocked = field("SigBlk:");
        for sig in [libc::SIGHUP, libc::SIGPIPE, libc::SIGTERM] {
            assert_ne!(
                blocked & bit(sig),
                0,
                "signal {sig} must be blocked as C's sigprocmask leaves it (SigBlk={blocked:#x})"
            );
        }
        // SIGINT is not in C's block set — a `--killsig 2` must still land.
        assert_eq!(
            blocked & bit(libc::SIGINT),
            0,
            "SIGINT must stay deliverable (SigBlk={blocked:#x})"
        );
    }

    /// The pre-`setsid` window: a child that is not (yet) its own process
    /// group leader must still be reachable.
    ///
    /// `std::process::Command` gives us that state deterministically — its
    /// child inherits our process group, so it is a group member and not a
    /// leader, exactly as a `forkpty` child is between `fork` returning in
    /// the parent and `setsid` running in the child. `kill(-pid)` alone
    /// therefore fails with `ESRCH` and the signal is lost, which is how an
    /// operator's `^X` went missing under load; `ProcessTree::signal` must
    /// deliver it.
    #[test]
    fn signal_reaches_a_child_that_is_not_yet_a_group_leader() {
        let mut child = std::process::Command::new("/bin/sleep")
            .arg("30")
            .spawn()
            .expect("spawn");
        let pid = Pid::from_raw(child.id() as i32);

        // Precondition: no such process group, so the group-only signal that
        // C sends (`kill(-_pid, sig)`, processFactory.cc:284) is dropped.
        assert_eq!(
            nix::sys::signal::kill(Pid::from_raw(-pid.as_raw()), Signal::SIGKILL),
            Err(Errno::ESRCH),
            "a Command child must not be a process-group leader"
        );

        ProcessTree::new(pid)
            .signal(Signal::SIGKILL)
            .expect("signal must reach the child");

        let status = child.wait().expect("wait");
        assert_eq!(
            std::os::unix::process::ExitStatusExt::signal(&status),
            Some(9),
            "the child must have died of the signal we sent, got: {status:?}"
        );
    }

    /// The process here stands for the next one with the pid of a reaped child.
    #[test]
    fn a_reaped_child_is_not_signalled_by_its_pid() {
        let mut other = std::process::Command::new("/bin/sleep")
            .arg("30")
            .spawn()
            .expect("spawn");
        let tree = ProcessTree::new(Pid::from_raw(other.id() as i32));
        *tree.reaped() = true;
        assert_eq!(tree.signal(Signal::SIGTERM), Err(Errno::ESRCH));

        other.kill().expect("kill");
        let status = other.wait().expect("wait");
        assert_eq!(
            std::os::unix::process::ExitStatusExt::signal(&status),
            Some(9),
            "{status:?}"
        );
    }

    /// A normal exit is classified `Exited(code)` carrying the real
    /// status code — `/bin/sh -c 'exit 3'` reports `Exited(3)`, never
    /// a signal (C WIFEXITED, procServ.cc:794-798).
    #[tokio::test]
    async fn normal_exit_reports_exit_code() {
        let spec = ChildSpec {
            program: PathBuf::from("/bin/sh"),
            args: vec!["-c".into(), "exit 3".into()],
            cwd: None,
            ignore_chars: Vec::new(),
            core_size: None,
            child_exec: None,
        };
        let (_handle, mut rx) = ChildHandle::spawn(&spec).expect("spawn");
        let deadline = epics_base_rs::runtime::task::deadline_from_now(Duration::from_secs(3));
        let exit = drain_for_exit(&mut rx, deadline).await;
        assert_eq!(exit, Some(ChildExit::Exited(3)), "got: {exit:?}");
    }

    /// A child of this process that tokio waits for, by the same signal where
    /// it has no pidfd, with tokio's handler set before ours or after.
    async fn beside_a_child_of_tokio(theirs_first: bool) {
        if own_process::rerun_on_loopback() {
            return;
        }
        #[expect(clippy::disallowed_methods, reason = "a listener not ours")]
        let listen =
            || tokio::signal::unix::signal(tokio::signal::unix::SignalKind::child()).unwrap();
        let before = theirs_first.then(listen);
        let spec = ChildSpec {
            program: PathBuf::from("/bin/sh"),
            args: vec!["-c".into(), "exit 3".into()],
            cwd: None,
            ignore_chars: Vec::new(),
            core_size: None,
            child_exec: None,
        };
        let mut ends = child_ends().unwrap();
        let mut theirs = before.unwrap_or_else(listen);
        let mut child = tokio::process::Command::new("true").spawn().unwrap();
        let told = async { tokio::join!(theirs.recv(), ends.recv(), child.wait()) };
        let (.., ended) = tokio::time::timeout(fact_budget::FACT_BUDGET, told)
            .await
            .expect("not told of tokio's child");
        assert!(ended.unwrap().success());

        let (_handle, mut rx) = ChildHandle::spawn(&spec).expect("spawn");
        let deadline = epics_base_rs::runtime::task::deadline_from_now(fact_budget::FACT_BUDGET);
        let exit = drain_for_exit(&mut rx, deadline).await;
        assert_eq!(exit, Some(ChildExit::Exited(3)));
        tokio::time::timeout(fact_budget::FACT_BUDGET, theirs.recv())
            .await
            .expect("tokio's listener is not told of ours");
    }

    #[tokio::test]
    async fn a_child_ends_beside_one_of_tokio_from_before() {
        beside_a_child_of_tokio(true).await;
    }

    #[tokio::test]
    async fn a_child_ends_beside_one_of_tokio_from_after() {
        beside_a_child_of_tokio(false).await;
    }

    /// A signal death is classified `Signaled(sig)` — NOT folded into a
    /// `128 + sig` exit code (C WIFSIGNALED, procServ.cc:801-805).
    /// SIGKILL (9) a `sleep` and confirm the reaper reports `Signaled(9)`.
    #[tokio::test]
    async fn signal_death_reports_signal_not_128_plus_sig() {
        let spec = ChildSpec {
            program: PathBuf::from("/bin/sleep"),
            args: vec!["30".into()],
            cwd: None,
            ignore_chars: Vec::new(),
            core_size: None,
            child_exec: None,
        };
        let (handle, mut rx) = ChildHandle::spawn(&spec).expect("spawn");
        // Let the child reach its sleep, then SIGKILL its group.
        sleep(Duration::from_millis(150)).await;
        handle.signal(9).expect("signal");
        let deadline = epics_base_rs::runtime::task::deadline_from_now(Duration::from_secs(3));
        let exit = drain_for_exit(&mut rx, deadline).await;
        assert_eq!(exit, Some(ChildExit::Signaled(9)), "got: {exit:?}");
    }

    #[tokio::test]
    async fn write_stdin_filters_ignore_chars() {
        // `cat` echoes stdin to stdout; we'll feed it bytes and
        // verify the ignore filter strips them before the write.
        let spec = ChildSpec {
            program: PathBuf::from("/bin/cat"),
            args: vec![],
            cwd: None,
            ignore_chars: vec![b'X'],
            core_size: None,
            child_exec: None,
        };
        let (handle, mut rx) = ChildHandle::spawn(&spec).expect("spawn");

        // Wait briefly for the PTY to settle and for cat to be in
        // its read loop. Without this, the first write can race the
        // exec.
        sleep(Duration::from_millis(150)).await;
        handle.write_stdin(b"abXXcd\n").await.expect("write");
        // Give cat a moment to echo before sending EOF.
        sleep(Duration::from_millis(150)).await;
        // Send EOF (Ctrl-D = 0x04) so cat exits cleanly.
        handle.write_stdin(&[0x04]).await.ok();

        let deadline = epics_base_rs::runtime::task::deadline_from_now(Duration::from_secs(3));
        let (output, _) = drain_until_closed(&mut rx, deadline).await;

        let text = String::from_utf8_lossy(&output);
        assert!(text.contains("abcd"), "filter stripped X's, got: {text:?}");
        assert!(
            !text.contains('X'),
            "X bytes should not appear, got: {text:?}"
        );
    }

    /// `core_size` must set the child's `RLIMIT_CORE` soft limit before
    /// exec (C `setCoreSize`, processFactory.cc:206-210). Verify via
    /// `ulimit -c`, which prints the soft limit in 512- or 1024-byte
    /// blocks (platform-dependent). When the inherited hard limit allows
    /// a distinctive 1 MiB soft cap, assert the reported block count
    /// matches; otherwise just assert the child still execs with the
    /// limit applied (no clean distinctive value is settable).
    #[tokio::test]
    #[cfg_attr(
        target_os = "macos",
        ignore = "the kernel drops the output of a child that has ended when the server closes its side of the terminal"
    )]
    async fn core_size_applies_rlimit_core_to_child() {
        let (_soft, hard) = getrlimit(Resource::RLIMIT_CORE).expect("getrlimit");
        let one_mib: u64 = 1024 * 1024;
        let strong = hard >= one_mib; // can set a clean, distinctive cap
        let target = if strong { one_mib } else { hard };

        let spec = ChildSpec {
            program: PathBuf::from("/bin/sh"),
            args: vec!["-c".into(), "ulimit -c".into()],
            cwd: None,
            ignore_chars: Vec::new(),
            core_size: Some(target),
            child_exec: None,
        };
        let (_handle, mut rx) = ChildHandle::spawn(&spec).expect("spawn");
        let deadline = epics_base_rs::runtime::task::deadline_from_now(Duration::from_secs(3));
        let (output, _exited) = drain_until_closed(&mut rx, deadline).await;
        let text = String::from_utf8_lossy(&output);
        let reported = text
            .lines()
            .map(|l| l.trim())
            .find(|l| !l.is_empty())
            .unwrap_or("");

        if strong {
            // 1 MiB ÷ 512 = 2048 blocks; ÷ 1024 = 1024 blocks.
            let blocks_512 = (target / 512).to_string();
            let blocks_1024 = (target / 1024).to_string();
            assert!(
                reported == blocks_512 || reported == blocks_1024,
                "child ulimit -c should reflect the 1 MiB core_size \
                 ({blocks_512} or {blocks_1024} blocks); got {reported:?}"
            );
        } else {
            // Hard limit too small for a distinctive cap — just prove the
            // child execed and produced ulimit output with the limit set.
            assert!(
                !reported.is_empty(),
                "child should exec and report its core limit; got {text:?}"
            );
        }
    }

    /// `--exec /bin/sh st.cmd a` runs `/bin/sh st.cmd a`: the command is the
    /// executable's first argument (C procServ.cc:458-462).
    #[tokio::test]
    #[cfg_attr(
        target_os = "macos",
        ignore = "the kernel drops the output of a child that has ended when the server closes its side of the terminal"
    )]
    async fn child_exec_gets_the_command_as_its_first_argument() {
        let dir = tempfile::tempdir().unwrap();
        let script = dir.path().join("st.cmd");
        std::fs::write(&script, "echo \"script=${0##*/} arg=$1\"\n").unwrap();
        let spec = ChildSpec {
            program: script,
            args: vec!["a".into()],
            cwd: None,
            ignore_chars: Vec::new(),
            core_size: None,
            child_exec: Some(PathBuf::from("/bin/sh")),
        };
        let (_handle, mut rx) = ChildHandle::spawn(&spec).expect("spawn");
        let deadline = epics_base_rs::runtime::task::deadline_from_now(Duration::from_secs(3));
        let (output, _exited) = drain_until_closed(&mut rx, deadline).await;
        let text = String::from_utf8_lossy(&output);
        assert!(
            text.contains("script=st.cmd arg=a"),
            "/bin/sh must run the command as its script; got {text:?}"
        );
    }

    /// Every launch failure exits 255, not the shell conventions
    /// (127 = not found, 126 = not executable). C `processFactory.cc:221`
    /// reaches a single `exit(-1)` from both the failed-`chdir` and the
    /// returned-`execvp` paths, and procServ broadcasts that number to
    /// every client as `Normal exit status = 255`.
    async fn launch_failure_status(spec: &ChildSpec) -> ChildExit {
        let (_handle, mut rx) = ChildHandle::spawn(spec).expect("fork succeeds; the exec fails");
        let deadline = epics_base_rs::runtime::task::deadline_from_now(Duration::from_secs(3));
        let mut exit = ChildExit::Unknown;
        while epics_base_rs::runtime::task::Instant::now() < deadline {
            tokio::select! {
                ev = rx.recv() => match ev {
                    Some(ChildEvent::Exited { exit: e }) => { exit = e; break }
                    Some(_) => {}
                    None => break,
                },
                _ = sleep(Duration::from_millis(50)) => {}
            }
        }
        exit
    }

    /// `execvp` cannot find the binary — the common misconfiguration.
    #[tokio::test]
    async fn missing_child_binary_exits_255_not_127() {
        let exit = launch_failure_status(&ChildSpec {
            program: PathBuf::from("/nonexistent/procserv-rs-no-such-binary"),
            args: Vec::new(),
            cwd: None,
            ignore_chars: Vec::new(),
            core_size: None,
            child_exec: None,
        })
        .await;
        assert_eq!(
            exit,
            ChildExit::Exited(255),
            "a failed execvp must exit 255 (C processFactory.cc:221), not 127"
        );
    }

    /// The `chdir` leg of the same `exit(-1)`: C prints "child could not
    /// chdir", skips the `execvp`, and falls into the identical exit.
    #[tokio::test]
    async fn failed_chdir_exits_255_not_126() {
        let exit = launch_failure_status(&ChildSpec {
            program: PathBuf::from("/bin/echo"),
            args: vec!["never runs".into()],
            cwd: Some(PathBuf::from("/nonexistent/procserv-rs-no-such-dir")),
            ignore_chars: Vec::new(),
            core_size: None,
            child_exec: None,
        })
        .await;
        assert_eq!(
            exit,
            ChildExit::Exited(255),
            "a failed chdir must exit 255 (C processFactory.cc:211-221), not 126"
        );
    }
}
