//! Side-car file management — log file, info file, pid file, env vars.
//!
//! Mirrors C `openLogFile()`, `writeInfoFile()`, `writePidFile()`,
//! and `setEnvVar()` from `procServ.cc`. These exist to support the
//! `procServUtils/manage-procs` tooling, which inspects pid + info
//! files in a known directory to enumerate / attach / restart
//! procserv instances.
//!
//! The info file and the `PROCSERV_INFO` env var use the two distinct
//! formats `manage-procs` parses (`manage.py:38-44`), NOT a shared
//! `KEY=value` form:
//!
//! - info file (`writeInfoFile`, `procServ.cc:935-941`):
//!   `pid:<supervisor-pid>\n` followed by one `tcp:<ip>:<port>\n` /
//!   `unix:<path>\n` line per listener (`writeAddress`,
//!   `acceptFactory.cc:45-49,80-85`).
//! - `PROCSERV_INFO` env (`setEnvVar`, `procServ.cc:943-953`):
//!   `PID=<supervisor-pid>;CTL=tcp:<ip>:<port>;LOG=tcp:<ip>:<port>` with
//!   `CTL=`/`LOG=` per listener (`writeAddressEnv`,
//!   `acceptFactory.cc:52-61,88-98`) and the trailing `;` stripped.

use std::fs::{File, TryLockError};
use std::io::{self, Write};
use std::os::unix::fs::{MetadataExt, OpenOptionsExt};
use std::path::{Path, PathBuf};
use std::sync::{Arc, mpsc};
use std::time::{Duration, Instant, SystemTime};

use tokio::sync::oneshot;

use crate::procserv::config::LoggingConfig;
use crate::procserv::error::{ProcServError, ProcServResult};
use crate::procserv::listener::{BoundAddr, PreboundListener};
use crate::procserv::messages::{format_time, log_without_thread, program_name};
use crate::procserv::outlet::say;

/// Prefix every new line in `chunk` with `stamp`, tracking mid-line
/// state across calls via `in_line`. This is the one stamp-at-newline
/// algorithm C applies in two places — the log file write
/// (`procServ.cc:732-744`) and each logger client's stream
/// (`clientItem::Send`, `clientFactory.cc:264-276`) — each with its own
/// `_log_stamp_sent` flag. A stamp is emitted only at the start of a
/// line, so a chunk that does not end in `\n` leaves `*in_line == true`
/// and the next chunk continues the line without a fresh stamp.
pub(crate) fn stamp_lines(chunk: &[u8], stamp: &[u8], in_line: &mut bool) -> Vec<u8> {
    let mut buf: Vec<u8> = Vec::with_capacity(chunk.len() + stamp.len());
    let mut prev = 0usize;
    for (i, &b) in chunk.iter().enumerate() {
        if !*in_line {
            buf.extend_from_slice(stamp);
            *in_line = true;
        }
        if b == b'\n' {
            buf.extend_from_slice(&chunk[prev..=i]);
            prev = i + 1;
            *in_line = false;
        }
    }
    if prev < chunk.len() {
        buf.extend_from_slice(&chunk[prev..]);
    }
    buf
}

/// Destination for the supervisor log: a real file, or stdout (fd 1)
/// when the operator passes `--logfile -`. C `openLogFile`
/// (`procServ.cc:920-922`) special-cases `logFile == "-"` to
/// `logFileFD = 1` and otherwise `open()`s the path; this enum is the
/// port of that fork.
enum LogSink {
    /// Regular append-mode log file; `None` if it did not open.
    File {
        handle: Option<Arc<File>>,
        path: PathBuf,
    },
    /// `--logfile -` → fd 1. In daemon mode fd 1 is `/dev/null`
    /// (`daemon::fork_and_go`), in foreground it is the terminal — the
    /// same as C, which writes to whatever fd 1 points at.
    Stdout,
}

impl LogSink {
    /// What appends `bytes`, on whichever thread it runs.
    fn write(&self, bytes: Vec<u8>) -> impl FnOnce() -> io::Result<()> + Send + 'static {
        let file = match self {
            LogSink::File { handle, .. } => handle.clone(),
            LogSink::Stdout => None,
        };
        let to_stdout = matches!(self, LogSink::Stdout);
        move || match file {
            Some(file) => {
                (&*file).write_all(&bytes)?;
                // C `fsync(logFileFD)` after every log write
                // (procServ.cc:748): a power loss must not lose lines the
                // server already accepted.
                file.sync_all()
            }
            None if to_stdout => {
                let mut stdout = io::stdout().lock();
                stdout.write_all(&bytes)?;
                stdout.flush()
            }
            None => Ok(()),
        }
    }
}

type Job = Box<dyn FnOnce() + Send>;

/// Runs the writes in their order on one thread, away from the event loop: a
/// terminal can stop reading for ever. A system that refuses the thread has
/// them run where they are given, as in C, until it allows one.
#[derive(Default)]
enum LogThread {
    #[default]
    NotStarted,
    Refused,
    Running(mpsc::Sender<Job>),
}

impl LogThread {
    /// The reason, the first time that the thread is refused.
    fn run(&mut self, job: Job) -> Option<io::Error> {
        let mut refusal = None;
        if !matches!(self, Self::Running(_)) {
            let (jobs, given) = mpsc::channel::<Job>();
            let started = std::thread::Builder::new()
                .name("procserv-log".into())
                .spawn(move || given.into_iter().for_each(|job| job()));
            *self = match started {
                Ok(_) => Self::Running(jobs),
                Err(e) => {
                    refusal = matches!(self, Self::NotStarted).then_some(e);
                    Self::Refused
                }
            };
        }
        match self {
            Self::Running(jobs) => jobs.send(job).expect("no write panics"),
            _ => job(),
        }
        refusal
    }
}

/// Per-line writer to the supervisor log. Wraps a `LogSink` with
/// timestamp prefixing — every line emitted by the child PTY is
/// prefixed with the configured timestamp format.
pub struct LogFile {
    sink: LogSink,
    /// Whether to prefix each line with a timestamp. C `stampLog`
    /// (`procServ.cc:82`), default off: when `false` the chunk is written
    /// verbatim (`procServ.cc:744`) and [`Self::stamp_format`] is unused.
    stamp_log: bool,
    /// Per-line stamp format, applied RAW (C `stampFormat`,
    /// `procServ.cc:721`) when [`Self::stamp_log`] is set. Any
    /// bracketing/separator is part of this string, not added here — C's
    /// default `"[" + timeFormat + "] "` is just the default value,
    /// overridable verbatim.
    stamp_format: String,
    /// Tracks whether we're mid-line (no newline since last write).
    /// Matches the C `_log_stamp_sent` per-connection flag at
    /// procServ.h:138 — a stamp only fires at the start of
    /// each new line, even when the PTY writes partial chunks.
    in_line: bool,
    /// What was not given to `thread` yet.
    owed: Vec<u8>,
    thread: LogThread,
    /// The result of what was given to `thread` last.
    writing: Option<oneshot::Receiver<io::Result<()>>>,
}

impl LogFile {
    /// The log that `config` asks for, opened as [`Self::reopen`] does.
    ///
    /// The path `-` is stdout (fd 1), matching C `openLogFile`
    /// (`procServ.cc:920-922`, help text "'-' logs to stdout").
    pub fn new(config: &LoggingConfig) -> Option<Self> {
        let path = config.log_path.clone()?;
        let sink = if path.as_os_str() == "-" {
            LogSink::Stdout
        } else {
            LogSink::File { handle: None, path }
        };
        let mut log = Self {
            sink,
            stamp_log: config.stamp_log,
            stamp_format: config.stamp_format.clone(),
            in_line: false,
            owed: Vec::new(),
            thread: LogThread::default(),
            writing: None,
        };
        log.reopen();
        Some(log)
    }

    /// Open the file at its path, in append mode; again on SIGHUP, when
    /// logrotate has moved the open one away (C `openLogFile`,
    /// `procServ.cc:641-645`, `915-933`).
    ///
    /// A failure is told on stderr and stops nothing ("Don't stop here -
    /// just go without", `procServ.cc:925`): the next SIGHUP tries again,
    /// and until then the output goes to the file that was open, if any.
    pub fn reopen(&mut self) {
        let LogSink::File { handle, path } = &mut self.sink else {
            return;
        };
        let file = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            // C opens the log 0644 (S_IRUSR|S_IWUSR|S_IRGRP|S_IROTH,
            // procServ.cc:924) — owner rw, group/other read-only. The
            // platform default (0666 & ~umask) leaves it group/other
            // writable under a permissive umask, where C's does not.
            // `mode()` applies only when the file is created, exactly like
            // the mode arg to C's `open()`.
            .mode(0o644)
            .open(&*path);
        match file {
            Ok(file) => {
                *handle = Some(Arc::new(file));
                // The new file starts with a stamp.
                self.in_line = false;
            }
            Err(_) => cannot_open("log", path),
        }
    }

    /// Whether there is a file, or stdout, to write to.
    pub fn is_open(&self) -> bool {
        !matches!(self.sink, LogSink::File { handle: None, .. })
    }

    /// Append a chunk of PTY output to the log, prefixing each new
    /// line with a timestamp. The chunk may contain zero or more
    /// `\n`s; partial lines are appended without a stamp until the
    /// next newline.
    pub async fn write_chunk(&mut self, chunk: &[u8]) -> ProcServResult<()> {
        self.queue(chunk);
        self.deliver().await
    }

    /// The first half of [`Self::write_chunk`]: [`Self::deliver`] writes it.
    pub(crate) fn queue(&mut self, chunk: &[u8]) {
        // C default `stampLog == false`: write the child's bytes verbatim,
        // no per-line timestamp (`procServ.cc:744`). The log is then
        // byte-identical to the child output.
        if self.stamp_log {
            let stamp = self.format_stamp();
            let stamped = stamp_lines(chunk, stamp.as_bytes(), &mut self.in_line);
            self.owed.extend(stamped);
        } else {
            self.owed.extend_from_slice(chunk);
        }
    }

    /// Write what was queued. Dropped and called again, it goes on where it
    /// was; what fails is not tried again.
    pub(crate) async fn deliver(&mut self) -> ProcServResult<()> {
        let mut result = Ok(());
        loop {
            if let Some(writing) = &mut self.writing {
                let written = writing.await.expect("no write panics");
                self.writing = None;
                result = result.and(written);
            }
            if self.owed.is_empty() {
                return result.map_err(ProcServError::Io);
            }
            let write = self.sink.write(std::mem::take(&mut self.owed));
            let (written, writing) = oneshot::channel();
            self.writing = Some(writing);
            let refusal = self.thread.run(Box::new(move || {
                let _ = written.send(write());
            }));
            if let Some(reason) = refusal {
                self.queue(log_without_thread(&reason).as_bytes());
            }
        }
    }

    fn format_stamp(&self) -> String {
        // Apply the stamp format RAW — C writes `strftime(stampFormat)`
        // verbatim (procServ.cc:721). The default `stamp_format` already
        // carries its own `"[" … "] "` bracketing (C procServ.cc:464-468),
        // so the writer must not add any of its own or a caller-supplied
        // un-bracketed format could never be honored.
        format_time(SystemTime::now(), &self.stamp_format)
    }

    /// True when the log was opened against `--logfile -` (fd 1).
    #[cfg(test)]
    fn logs_to_stdout(&self) -> bool {
        matches!(self.sink, LogSink::Stdout)
    }
}

/// The pid or the info file of a server. Dropped, it is removed if it still
/// says what this server wrote: the next server uses the same path.
pub(crate) struct SideFile {
    what: &'static str,
    path: PathBuf,
    text: String,
}

impl SideFile {
    /// The pid file of this process.
    pub(crate) fn pid(path: &Path) -> Self {
        Self {
            what: "PID",
            path: path.to_path_buf(),
            text: format!("{}\n", std::process::id()),
        }
    }

    pub(crate) fn info(path: &Path, info: &InfoSnapshot) -> Self {
        Self {
            what: "info",
            path: path.to_path_buf(),
            text: render_info_file(info),
        }
    }

    /// `false` if it cannot be written; the server runs without it.
    pub(crate) fn publish(&self) -> bool {
        write_sidecar(&self.path, &self.text).is_ok()
    }

    /// C's word for a file it goes on without (`procServ.cc:131-136`).
    pub(crate) fn say_not_open(&self) {
        cannot_open(self.what, &self.path);
    }

    fn is_ours(&self) -> bool {
        std::fs::metadata(&self.path)
            .is_ok_and(|m| m.is_file() && m.len() == self.text.len() as u64)
            && std::fs::read(&self.path).is_ok_and(|now| now == self.text.as_bytes())
    }
}

impl Drop for SideFile {
    fn drop(&mut self) {
        remove_alone_in_dir_of(&self.path, || {
            if self.is_ours() {
                remove_sidecar(&self.path, self.what);
            }
        });
    }
}

/// C's word for a side-car file it goes on without (`procServ.cc:131-136`,
/// `:925-929`).
pub(crate) fn cannot_open(what: &str, path: &Path) {
    say(format_args!(
        "{}: unable to open {what} file {}",
        program_name(),
        path.display()
    ));
}

/// Write the supervisor's pid to the configured pid file.
pub fn write_pid_file(path: &Path, pid: i32) -> ProcServResult<()> {
    write_sidecar(path, &format!("{pid}\n"))
}

fn dir_of(path: &Path) -> &Path {
    path.parent()
        .filter(|dir| !dir.as_os_str().is_empty())
        .unwrap_or(Path::new("."))
}

/// How long another program that has a lock on the directory is waited for.
const LOCK_WAIT: Duration = Duration::from_millis(100);

/// The lock on the directory of `path`, or `None` where there is none to be
/// had: on NFS, or in a directory that this server may not read. An error if
/// another program has it for longer than [`LOCK_WAIT`].
fn lock_dir_of(path: &Path) -> Result<Option<File>, TryLockError> {
    let start = Instant::now();
    let Ok(dir) = File::open(dir_of(path)) else {
        return Ok(None);
    };
    loop {
        match dir.try_lock() {
            Ok(()) => return Ok(Some(dir)),
            Err(TryLockError::Error(_)) => return Ok(None),
            Err(taken) if start.elapsed() >= LOCK_WAIT => return Err(taken),
            Err(_) => std::thread::sleep(Duration::from_micros(100)),
        }
    }
}

/// `change` what `path` names while no other procserv-rs does: between the look
/// at whose it is and its removal, another server would put its own there.
///
/// Without the lock if another program keeps it: the server starts all the same.
pub(crate) fn alone_in_dir_of<T>(path: &Path, change: impl FnOnce() -> T) -> T {
    let _locked = lock_dir_of(path);
    change()
}

/// `remove` what `path` names, as [`alone_in_dir_of`], but not if another
/// program keeps the lock: that can be the next server, whose file would go.
/// It replaces the one that is left.
pub(crate) fn remove_alone_in_dir_of(path: &Path, remove: impl FnOnce()) {
    if let Ok(_locked) = lock_dir_of(path) {
        remove();
    }
}

/// A new file that has `text` from the moment it has its name. Nothing if
/// `path` is there already, or if the filesystem has no nameless files (NFS).
#[cfg(target_os = "linux")]
fn create_whole(path: &Path, text: &str) {
    use nix::{fcntl::AtFlags, unistd::linkat};
    use std::os::fd::AsRawFd;

    let create = || -> std::io::Result<()> {
        let mut file = std::fs::OpenOptions::new()
            .write(true)
            .custom_flags(libc::O_TMPFILE)
            .open(dir_of(path))?;
        file.write_all(text.as_bytes())?;
        let nameless = format!("/proc/self/fd/{}", file.as_raw_fd());
        let follow = AtFlags::AT_SYMLINK_FOLLOW;
        Ok(linkat(None, Path::new(&nameless), None, path, follow)?)
    };
    let _ = create();
}

#[cfg(not(target_os = "linux"))]
fn create_whole(_: &Path, _: &str) {}

/// Into the file that `path` names, also through a link, as C's
/// `fopen(path, "w")`: that takes no right to write to the directory.
///
/// The end of a longer text is written over with newlines and then cut off: a
/// reader finds a file that was there never empty, and between the two steps
/// nothing of the old text. A new one is empty for a moment, as with C, where
/// [`create_whole`] cannot make it; where it can, the text is written again by
/// name, for who watches that name for a write (`inotifywait -e close_write`).
fn write_sidecar(path: &Path, text: &str) -> ProcServResult<()> {
    alone_in_dir_of(path, || write_unlocked(path, text))
}

fn write_unlocked(path: &Path, text: &str) -> ProcServResult<()> {
    create_whole(path, text);
    let write = || -> std::io::Result<bool> {
        let mut options = std::fs::OpenOptions::new();
        let mut file = options
            .write(true)
            .create(true)
            .truncate(false)
            .open(path)?;
        let old = file.metadata()?;
        let mut over = text.as_bytes().to_vec();
        over.resize(text.len().max(old.len().min(4096) as usize), b'\n');
        file.write_all(&over)?;
        if old.len() > text.len() as u64 {
            file.set_len(text.len() as u64)?;
        }
        Ok(std::fs::metadata(path)
            .is_ok_and(|now| (now.dev(), now.ino()) == (old.dev(), old.ino())))
    };
    // The server before this one may have removed the file since it was opened.
    if !write()? {
        write()?;
    }
    Ok(())
}

/// Best-effort delete of a side-car file on graceful shutdown. A file that
/// is not there was never written, or is gone already.
fn remove_sidecar(path: &Path, what: &str) {
    if let Err(e) = std::fs::remove_file(path)
        && e.kind() != std::io::ErrorKind::NotFound
    {
        tracing::warn!(path = %path.display(), error = %e, "procserv-rs: failed to remove the {what} file");
    }
}

/// Unlink the pid file. C `main` unlinks it after the main loop
/// (`procServ.cc:698-699`).
pub fn remove_pid_file(path: &Path) {
    remove_sidecar(path, "PID");
}

/// Unlink the info file. C `main` unlinks it after the main loop, before the
/// pid file (`procServ.cc:696-697`) — the file's presence is how
/// `manage-procs` tracks a live procServ, so a stale one left behind names a
/// dead pid and a control endpoint nobody is listening on.
pub fn remove_info_file(path: &Path) {
    remove_sidecar(path, "info");
}

/// Status info file (C `writeInfoFile`, `procServ.cc:935-941`), the form
/// `manage-procs` parses (`manage.py:38-44`):
///
/// ```text
/// pid:NNNN
/// tcp:127.0.0.1:5000
/// unix:/run/ioc.sock
/// ```
pub fn write_info_file(path: &Path, info: &InfoSnapshot) -> ProcServResult<()> {
    write_sidecar(path, &render_info_file(info))
}

/// One listening endpoint, as procServ writes it (`writeAddress` /
/// `writeAddressEnv`, `acceptFactory.cc:45-99`).
#[derive(Debug, Clone)]
pub struct ListenAddress {
    /// `true` ⇒ read-only log/viewer port (env prefix `LOG=`); `false` ⇒
    /// control port (`CTL=`). The info file does not distinguish them.
    pub readonly: bool,
    /// Address token: `tcp:<ip>:<port>` or `unix:<path>` / `unix:@<abstract>`.
    pub addr: String,
}

impl ListenAddress {
    /// Format one *bound* listener as C's `writeAddress` / `writeAddressEnv`
    /// token (`acceptFactory.cc:45-99`): `tcp:<ip>:<port>` (bare, no `[]`),
    /// `unix:<path>` for a filesystem socket, or `unix:@<name>` for an
    /// abstract socket. The TCP address is the one the kernel reported at
    /// bind time (C `getsockname`, `acceptFactory.cc:222`), so a config
    /// that asked for port `0` publishes the real assigned port here.
    pub fn from_bound(pl: &PreboundListener) -> Self {
        let addr = match pl.bound_addr() {
            BoundAddr::Tcp(a) => format!("tcp:{}:{}", a.ip(), a.port()),
            BoundAddr::Unix(u) if u.abstract_socket => format!("unix:@{}", u.name.display()),
            BoundAddr::Unix(u) => format!("unix:{}", u.name.display()),
        };
        Self {
            readonly: pl.readonly(),
            addr,
        }
    }
}

/// Snapshot of supervisor identity + listening addresses, serialized into
/// the info file and the `PROCSERV_INFO` env var. Both are fixed for the
/// supervisor's lifetime (procServ writes them once at startup,
/// `procServ.cc:560-563`).
#[derive(Debug, Clone)]
pub struct InfoSnapshot {
    /// procServ supervisor pid — C `getpid()` (`procServ.cc:938,946`), the
    /// pid `manage-procs` probes for liveness, NOT the child IOC pid.
    pub procserv_pid: i32,
    /// Listening endpoints, in C `connectionItem::head` iteration order.
    pub addresses: Vec<ListenAddress>,
}

/// Render the info-file body (C `writeInfoFile`, `procServ.cc:935-941`):
/// `pid:` line then one address line per listener.
pub fn render_info_file(info: &InfoSnapshot) -> String {
    let mut out = format!("pid:{}\n", info.procserv_pid);
    for a in &info.addresses {
        out.push_str(&a.addr);
        out.push('\n');
    }
    out
}

/// Render the `PROCSERV_INFO` env value (C `setEnvVar`,
/// `procServ.cc:943-953`): `PID=<pid>;` then `CTL=`/`LOG=` per listener,
/// with the trailing `;` stripped.
pub fn render_procserv_info_env(info: &InfoSnapshot) -> String {
    let mut out = format!("PID={};", info.procserv_pid);
    for a in &info.addresses {
        out.push_str(if a.readonly { "LOG=" } else { "CTL=" });
        out.push_str(&a.addr);
        out.push(';');
    }
    // C `env_str.substr(0, env_str.size()-1)` strips the final ';'.
    if out.ends_with(';') {
        out.pop();
    }
    out
}

/// Build the published address list from the *bound* listeners, in C
/// `connectionItem::head` iteration order. C prepends each acceptItem on
/// creation (`procServ.cc:824-832`) and creates the control listeners
/// before the log listener (`procServ.cc:515-534`), so head order is the
/// reverse of creation order: the log endpoint first, then the control
/// endpoints in reverse of their `ctlSpecs` order.
/// [`super::listener::bind_endpoints`]
/// binds in creation order (controls, then log), so reverse iteration
/// reproduces head order exactly. `manage-procs` is order-independent
/// (`manage.py:68` joins all ports), so this ordering is functional parity
/// for any combination and byte-exact for the common control-only /
/// control+log cases.
///
/// Deriving from the bound listeners rather than the config is itself the
/// C behavior: every acceptItem refreshes its address from the kernel
/// after binding (`getsockname`, `acceptFactory.cc:222`), so with port `0`
/// C's info file carries the real assigned port — a config-derived render
/// would publish the unusable `:0` placeholder instead.
pub fn bound_addresses(listeners: &[PreboundListener]) -> Vec<ListenAddress> {
    listeners
        .iter()
        .rev()
        .map(ListenAddress::from_bound)
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stamp_lines_prefixes_each_new_line_and_tracks_continuation() {
        // The shared stamp-at-newline helper (C's loop, procServ.cc:732-744
        // / clientFactory.cc:264-276). Boundaries: full lines, a partial
        // chunk that leaves the line open, and the continuation that
        // completes it without a fresh stamp.
        let mut in_line = false;
        let a = stamp_lines(b"line1\nline2\n", b"S> ", &mut in_line);
        assert_eq!(a, b"S> line1\nS> line2\n");
        assert!(!in_line, "a trailing newline closes the line");

        // Partial chunk: stamped at the start, no newline → stays open.
        let b = stamp_lines(b"partial", b"S> ", &mut in_line);
        assert_eq!(b, b"S> partial");
        assert!(in_line, "no newline ⟹ line still open");

        // Continuation: NO new stamp until the next newline.
        let c = stamp_lines(b" continued\n", b"S> ", &mut in_line);
        assert_eq!(c, b" continued\n");
        assert!(!in_line);
    }

    #[test]
    fn info_file_matches_manage_procs_format() {
        // C writeInfoFile (procServ.cc:935-941): pid: line then a tcp:/unix:
        // line per listener, in connectionItem::head order (log first).
        let info = InfoSnapshot {
            procserv_pid: 1234,
            addresses: vec![
                ListenAddress {
                    readonly: true,
                    addr: "tcp:0.0.0.0:7001".into(),
                },
                ListenAddress {
                    readonly: false,
                    addr: "tcp:127.0.0.1:7000".into(),
                },
            ],
        };
        assert_eq!(
            render_info_file(&info),
            "pid:1234\ntcp:0.0.0.0:7001\ntcp:127.0.0.1:7000\n"
        );
    }

    #[test]
    fn procserv_info_env_uses_pid_ctl_log_form() {
        // C setEnvVar (procServ.cc:943-953): PID=<pid>; then CTL=/LOG= per
        // listener, trailing ';' stripped.
        let info = InfoSnapshot {
            procserv_pid: 1234,
            addresses: vec![
                ListenAddress {
                    readonly: true,
                    addr: "tcp:0.0.0.0:7001".into(),
                },
                ListenAddress {
                    readonly: false,
                    addr: "tcp:127.0.0.1:7000".into(),
                },
            ],
        };
        assert_eq!(
            render_procserv_info_env(&info),
            "PID=1234;LOG=tcp:0.0.0.0:7001;CTL=tcp:127.0.0.1:7000"
        );
    }

    #[test]
    fn procserv_info_env_strips_trailing_semicolon_with_no_listeners() {
        let info = InfoSnapshot {
            procserv_pid: 42,
            addresses: vec![],
        };
        assert_eq!(render_procserv_info_env(&info), "PID=42");
        assert_eq!(render_info_file(&info), "pid:42\n");
    }

    #[tokio::test]
    async fn bound_addresses_order_log_first_then_control_reversed_with_real_ports() {
        use crate::procserv::config::ListenConfig;
        use crate::procserv::endpoint::{Endpoint, UnixEndpoint};
        use crate::procserv::listener::bind_endpoints;
        // Control specs in CLI order: a TCP `:0` then a UNIX socket; the
        // log endpoint is another TCP `:0`. C head order is log first,
        // then control reversed — and every TCP token must carry the
        // kernel-assigned port (C getsockname, acceptFactory.cc:222),
        // never the `:0` placeholder from the config.
        let dir = tempfile::tempdir().unwrap();
        let sock = dir.path().join("ioc.sock");
        let listen = ListenConfig {
            control: vec![
                Endpoint::Tcp("127.0.0.1:0".parse().unwrap()),
                Endpoint::Unix(UnixEndpoint::filesystem(sock.clone())),
            ],
            log: Some(Endpoint::Tcp("127.0.0.1:0".parse().unwrap())),
        };
        let listeners = bind_endpoints(&listen).expect("all three endpoints bind");
        let ctl_port = listeners[0].local_addr().unwrap().port();
        let log_port = listeners[2].local_addr().unwrap().port();
        assert_ne!(ctl_port, 0, "kernel must have assigned a control port");
        assert_ne!(log_port, 0, "kernel must have assigned a log port");

        let addrs = bound_addresses(&listeners);
        let tokens: Vec<(String, bool)> =
            addrs.iter().map(|a| (a.addr.clone(), a.readonly)).collect();
        assert_eq!(
            tokens,
            vec![
                (format!("tcp:127.0.0.1:{log_port}"), true),
                (format!("unix:{}", sock.display()), false),
                (format!("tcp:127.0.0.1:{ctl_port}"), false),
            ]
        );
    }

    // Abstract-namespace sockets are a Linux-only feature (bind_one's
    // platform fork errors on other targets), so the render test can
    // only bind one there.
    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn abstract_unix_address_uses_the_at_prefix() {
        use crate::procserv::config::ListenConfig;
        use crate::procserv::endpoint::{Endpoint, UnixEndpoint};
        use crate::procserv::listener::bind_endpoints;
        // Abstract names live in a process-independent global namespace, so
        // key it on the pid to keep parallel test runs from colliding.
        let name = format!("procserv-rs-test-{}", std::process::id());
        let listen = ListenConfig {
            control: vec![Endpoint::Unix(UnixEndpoint {
                name: PathBuf::from(&name),
                abstract_socket: true,
                uid: None,
                gid: None,
                perms: 0o666,
            })],
            log: None,
        };
        let listeners = bind_endpoints(&listen).expect("abstract socket binds");
        assert_eq!(
            ListenAddress::from_bound(&listeners[0]).addr,
            format!("unix:@{name}")
        );
    }

    /// The log at `path`, each line stamped by `stamp`.
    fn open_log(path: &Path, stamp: Option<&str>) -> LogFile {
        LogFile::new(&LoggingConfig {
            log_path: Some(path.into()),
            stamp_log: stamp.is_some(),
            stamp_format: stamp.unwrap_or("[%Y] ").into(),
            ..LoggingConfig::default()
        })
        .unwrap()
    }

    #[tokio::test]
    async fn a_log_that_does_not_open_is_tried_again() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("logs/ioc.log");
        let mut log = open_log(&path, None);
        assert!(!log.is_open());
        log.write_chunk(b"lost\n").await.unwrap();

        std::fs::create_dir(path.parent().unwrap()).unwrap();
        log.reopen();
        assert!(log.is_open());
        log.write_chunk(b"kept\n").await.unwrap();
        assert_eq!(std::fs::read(&path).unwrap(), b"kept\n");
    }

    #[tokio::test]
    async fn log_file_prefixes_each_line_with_timestamp() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("test.log");
        // The bracketing is part of the stamp format string (C's default
        // stampFormat shape), applied raw — not added by the writer.
        let mut log = open_log(&path, Some("[%Y-%m-%dT%H:%M:%S] "));

        log.write_chunk(b"line1\nline2\n").await.unwrap();
        log.write_chunk(b"partial").await.unwrap();
        log.write_chunk(b" continued\n").await.unwrap();

        let content = std::fs::read_to_string(&path).unwrap();
        let lines: Vec<&str> = content.lines().collect();
        assert_eq!(lines.len(), 3);
        for line in &lines {
            // Every line begins with the `[...]` stamp from the format.
            assert!(line.starts_with('['), "no stamp on: {line}");
        }
        assert!(lines[0].ends_with("line1"));
        assert!(lines[1].ends_with("line2"));
        assert!(lines[2].ends_with("partial continued"));
    }

    #[tokio::test]
    async fn log_stamp_is_applied_raw_without_added_brackets() {
        // An un-bracketed stamp format must be honored verbatim — the
        // writer adds no `[..]` of its own (C applies stampFormat raw,
        // procServ.cc:721; only the *default* stampFormat is bracketed).
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("raw.log");
        let mut log = open_log(&path, Some("RAWSTAMP "));

        log.write_chunk(b"hello\n").await.unwrap();

        let content = std::fs::read_to_string(&path).unwrap();
        let line = content.lines().next().unwrap();
        assert!(
            line.starts_with("RAWSTAMP "),
            "stamp format must be applied raw, got: {line}"
        );
        assert!(!line.contains('['), "writer must not add brackets: {line}");
        assert!(line.ends_with("hello"));
    }

    #[tokio::test]
    async fn unstamped_log_is_byte_identical_to_child_output() {
        // C default `stampLog == false` writes the child's bytes verbatim
        // (procServ.cc:82,744). Even with a stamp_format configured, no
        // prefix is added when stamping is off, across multiple chunks and
        // a mid-line partial write.
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("plain.log");
        let mut log = open_log(&path, None);

        log.write_chunk(b"line1\nline2\n").await.unwrap();
        log.write_chunk(b"partial").await.unwrap();
        log.write_chunk(b" continued\n").await.unwrap();

        let content = std::fs::read(&path).unwrap();
        assert_eq!(content, b"line1\nline2\npartial continued\n");
    }

    #[tokio::test]
    async fn log_file_is_created_mode_0644() {
        // PS-31: C opens the log 0644 (S_IRUSR|S_IWUSR|S_IRGRP|S_IROTH,
        // procServ.cc:924). The platform default 0666 would be
        // group/other-writable under a permissive umask, where C's is not.
        // Clear the umask so the requested creation mode is observed
        // exactly — nextest runs each test in its own process, so this
        // global change is isolated.
        use std::os::unix::fs::PermissionsExt;
        let prev = unsafe { libc::umask(0) };
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("mode.log");
        let mut log = open_log(&path, None);
        log.write_chunk(b"x\n").await.unwrap();
        let mode = std::fs::metadata(&path).unwrap().permissions().mode() & 0o777;
        unsafe { libc::umask(prev) };
        assert_eq!(mode, 0o644, "log file must be created rw-r--r-- (0644)");
    }

    #[tokio::test]
    async fn reopen_writes_to_a_fresh_file_after_rotation() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("rot.log");
        let mut log = open_log(&path, Some("%Y-%m-%dT%H:%M:%S"));

        log.write_chunk(b"before\n").await.unwrap();

        // Simulate logrotate: move the live file aside. The old handle
        // still points at the renamed inode.
        let rotated = dir.path().join("rot.log.1");
        std::fs::rename(&path, &rotated).unwrap();

        // SIGHUP → reopen: subsequent writes must land in a brand-new
        // file at the original path, not the rotated inode.
        log.reopen();
        log.write_chunk(b"after\n").await.unwrap();

        let fresh = std::fs::read_to_string(&path).unwrap();
        assert!(
            fresh.contains("after"),
            "new file should hold post-reopen line"
        );
        assert!(
            !fresh.contains("before"),
            "new file must not contain pre-rotation content"
        );

        let old = std::fs::read_to_string(&rotated).unwrap();
        assert!(
            old.contains("before"),
            "rotated file keeps pre-rotation line"
        );
        assert!(
            !old.contains("after"),
            "rotated file must not gain new writes"
        );
    }

    #[tokio::test]
    async fn logfile_dash_logs_to_stdout_not_a_file_named_dash() {
        // C `openLogFile` (procServ.cc:920-922): `--logfile -` → fd 1, not
        // a regular file named "-". The sink must be Stdout, no file is
        // created, write succeeds, and reopen (logrotate) is a no-op that
        // never tries to open "-".
        let mut log = open_log(Path::new("-"), None);
        assert!(log.logs_to_stdout(), "`-` must map to stdout");
        // Writing to stdout succeeds and creates no file.
        log.write_chunk(b"to stdout\n").await.unwrap();
        // Reopen is a no-op for stdout; must not error trying to open "-".
        log.reopen();
        assert!(
            !Path::new("-").exists(),
            "`--logfile -` must not create a file named `-`"
        );
    }

    #[test]
    fn a_pid_file_is_written_where_it_is() {
        use std::os::unix::fs::PermissionsExt;

        let dir = tempfile::tempdir().unwrap();
        let (file, link) = (dir.path().join("file"), dir.path().join("link"));
        std::os::unix::fs::symlink("file", &link).unwrap();
        for pid in [12345, 7, 123456] {
            write_pid_file(&link, pid).unwrap();
            assert_eq!(std::fs::read_to_string(&file).unwrap(), format!("{pid}\n"));
            assert!(link.is_symlink());
            let mode = |mode| std::fs::set_permissions(dir.path(), PermissionsExt::from_mode(mode));
            mode(0o500).unwrap();
            write_pid_file(&link, pid + 1).unwrap();
            mode(0o700).unwrap();
            let now = std::fs::read_to_string(&file).unwrap();
            assert_eq!(now, format!("{}\n", pid + 1));
            std::fs::set_permissions(&file, PermissionsExt::from_mode(0o640)).unwrap();
        }
        assert_eq!(file.metadata().unwrap().mode() & 0o777, 0o640);
        assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 2);
    }

    fn read_while(path: &Path, write: impl Fn() + Sync) {
        std::thread::scope(|threads| {
            let writer = threads.spawn(|| (0..2000).for_each(|_| write()));
            while !writer.is_finished() {
                assert!(std::fs::read(path).map_or(true, |pid| !pid.is_empty()));
            }
        });
    }

    #[test]
    fn a_reader_never_finds_a_pid_file_empty() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("pid");
        write_pid_file(&path, 1234567).unwrap();
        read_while(&path, || {
            write_pid_file(&path, 89).unwrap();
            write_pid_file(&path, 1234567).unwrap();
        });
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn a_reader_never_finds_a_new_pid_file_empty() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("pid");
        read_while(&path, || {
            write_pid_file(&path, 89).unwrap();
            remove_pid_file(&path);
        });
        assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 0);
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn who_watches_for_a_written_pid_file_is_told_its_name() {
        use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
        use std::os::unix::ffi::OsStrExt;

        let dir = tempfile::tempdir().unwrap();
        let name = std::ffi::CString::new(dir.path().as_os_str().as_bytes()).unwrap();
        // SAFETY: the descriptor is new and has no other owner; `name` ends in
        // a NUL and outlives the call.
        let watch = unsafe {
            let watch = OwnedFd::from_raw_fd(libc::inotify_init1(libc::IN_NONBLOCK));
            let added =
                libc::inotify_add_watch(watch.as_raw_fd(), name.as_ptr(), libc::IN_CLOSE_WRITE);
            assert_ne!(added, -1);
            watch
        };
        for _new_then_there in 0..2 {
            write_pid_file(&dir.path().join("pid"), 89).unwrap();
            let mut events = [0; 4096];
            let n = nix::unistd::read(watch.as_raw_fd(), &mut events).unwrap();
            assert!(events[..n].windows(5).any(|name| name == b"\0pid\0"));
        }
    }

    #[test]
    fn a_server_that_ends_leaves_the_file_of_the_next() {
        let dir = tempfile::tempdir().unwrap();
        let of = |pid: u32| {
            let file = SideFile {
                what: "PID",
                path: dir.path().join("pid"),
                text: format!("{pid}\n"),
            };
            assert!(file.publish());
            file
        };
        for spins in (0..1000).map(|i| i * 41 % 1000) {
            let old = of(1);
            let start = Instant::now();
            let both = std::sync::Barrier::new(2);
            let next = std::thread::scope(|threads| {
                threads.spawn(|| {
                    both.wait();
                    (0..spins).for_each(|_| std::hint::spin_loop());
                    drop(old);
                });
                both.wait();
                of(2)
            });
            // In a longer round the next may have gone on without the lock, while
            // the old one was between its look and the removal.
            assert!(next.is_ours() || start.elapsed() >= LOCK_WAIT);
        }
    }

    #[test]
    fn a_locked_directory_stops_no_server() {
        let dir = tempfile::tempdir().unwrap();
        let locked = std::fs::File::open(dir.path()).unwrap();
        locked.lock().unwrap();
        let file = |text: &str| SideFile {
            what: "PID",
            path: dir.path().join("pid"),
            text: text.to_string(),
        };
        let old = file("123456\n");
        assert!(old.publish() && old.is_ours());
        drop(old);
        assert!(file("123456\n").is_ours());
        let next = file("89\n");
        assert!(next.publish() && next.is_ours());
        drop(locked);
        drop(next);
        assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 0);
    }

    #[test]
    fn a_server_removes_its_file_where_there_is_no_lock() {
        use std::os::unix::fs::PermissionsExt;

        let dir = tempfile::tempdir().unwrap();
        let mode = |mode| std::fs::set_permissions(dir.path(), PermissionsExt::from_mode(mode));
        let file = SideFile::pid(&dir.path().join("pid"));
        mode(0o300).unwrap();
        assert!(file.publish() && file.is_ours());
        drop(file);
        mode(0o700).unwrap();
        assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 0);
    }

    #[test]
    fn a_link_to_nothing_gets_its_file() {
        let dir = tempfile::tempdir().unwrap();
        let (file, link) = (dir.path().join("file"), dir.path().join("link"));
        std::os::unix::fs::symlink("file", &link).unwrap();
        write_pid_file(&link, 89).unwrap();
        assert!(link.is_symlink());
        assert_eq!(std::fs::read_to_string(&file).unwrap(), "89\n");
    }
}
