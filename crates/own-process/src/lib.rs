//! A test whose subject reads the process environment gets that environment
//! in a process of its own, never in one another test shares.
//!
//! The tests of every lib, bin and test target start on [`LOOPBACK`]: a
//! `#[ctor::ctor]` in its root calls [`install_loopback_env`] before `main`,
//! so no test reads the shell's EPICS network settings or broadcasts to the
//! LAN by default. The hook also gives each test program a folder of its own
//! for its temporary files. Doctests have no hook, since rustdoc builds them
//! without `cfg(test)`. A test that needs other values gets them in a process
//! of its own, as follows.
//!
//! C reads `EPICS_CAS_*` once per IOC process (`rsrv/caservertask.c:491-535`),
//! and the server here reads them from the process environment too. A test
//! that sets one with `set_var` changes it for every later test in its
//! process: under `cargo test`, which runs a whole binary in one process, the
//! subscription cap one test set was still in force for the next test in name
//! order. A restore guard does not close that, since parallel tests read the
//! one environment while it is set.
//!
//! [`rerun_with_env`] makes such a test its own process under `cargo test` as
//! under nextest: the test binary runs again for that one test with the
//! variables applied to the child, and the test returns in the parent. The
//! child inherits no `EPICS_*` variable from the shell but [`KEPT`]: it
//! starts on [`LOOPBACK`], and what the test names goes over that, so neither
//! the shell's settings nor the default broadcast on every NIC decides the
//! outcome. A value
//! only the child can know, such as the address of a socket it bound, the
//! child sets with [`set_in_own_process`], which refuses any other process.
//! A helper that changes or counts what every test of a process shares, such
//! as its fds 1 and 2, refuses one with [`assert_alone`].
//!
//! A test whose parent judges what the child printed or how it ended runs it
//! as a [`Child`] instead. Either way the child's test proves it ran by
//! calling [`is_child`] first: libtest exits 0 when its filter matches no
//! test, so a test renamed away from the name its parent gives would pass.
//!
//! A binary the test spawns reads the environment too, and inherits what the
//! shell exported and any test of the process set. [`command`] starts it on
//! [`LOOPBACK`] too, with no other `EPICS_*` variable but [`KEPT`] and those
//! the test sets on it.
//!
//! Fds 1 and 2 are the process's too. On unix, [`FdRedirect`] points one at
//! another descriptor and [`FdCapture`] at a temp file, each until it drops,
//! and both refuse any process but the child. So is the fd limit:
//! [`NoFdLeft`] holds it where the next descriptor made fails `EMFILE`.

use std::ffi::{OsStr, OsString};
use std::io::Write as _;
use std::process::{Command, Stdio};
use std::sync::{Mutex, PoisonError};
use std::thread;

#[cfg(unix)]
mod fd;
#[cfg(unix)]
pub use fd::{FdCapture, FdRedirect, NoFdLeft};
mod temp;

/// Set on the child to the name of the one test it runs.
const CHILD: &str = "OWN_PROCESS_TEST";

/// Set on the child to a file it adds a line of its pid to when its test
/// calls [`is_child`]: the parent's proof that the test ran there, which
/// libtest's stdout cannot be once a thread of the test prints into it. A
/// process the child starts the same way inherits it and adds its own line.
const RAN: &str = "OWN_PROCESS_RAN";

/// Runs `f`, which opens a socket or starts a program, while no other thread
/// is in here; [`Child::spawn`] is. macOS makes a socket close-on-exec by a
/// second call: a program started between the two keeps a copy, and with it
/// the socket's port, until it ends. The lock does not nest: `f` starts no
/// [`Child`] and draws no port itself.
pub fn between_spawns<T>(f: impl FnOnce() -> T) -> T {
    static SPAWN: Mutex<()> = Mutex::new(());
    let _spawn = SPAWN.lock().unwrap_or_else(PoisonError::into_inner);
    f()
}

/// One test of this binary run alone in a child process on [`LOOPBACK`], as
/// [`rerun_with_env`] runs one, for a test whose parent judges what the child
/// printed or how it ended. The child's test calls [`is_child`] first;
/// [`Child::output`] and [`Running::wait_with_output`] panic with the child's
/// output when it did not, whatever its exit status. The stdout they return,
/// and the one [`Running::stdout`] reads, is what the test wrote, without the
/// lines libtest writes around it.
pub struct Child {
    name: String,
    cmd: Command,
    captured: bool,
    marks: tempfile::NamedTempFile,
}

impl Child {
    /// The test `name`, its path in this binary as libtest names it
    /// (`module::test`), with no stdin and both streams piped.
    pub fn new(name: &str) -> Self {
        Self::at(
            std::env::current_exe().expect("the test binary's path"),
            name,
        )
    }

    /// [`Child::new`] for a copy of this binary at `program`, such as one
    /// linked into a directory the test made.
    pub fn at(program: impl AsRef<OsStr>, name: &str) -> Self {
        let marks = tempfile::NamedTempFile::new().expect("a file for the run mark");
        let mut cmd = on_loopback(program);
        cmd.args(["--exact", name, "--include-ignored", "--test-threads=1"])
            .env(CHILD, name)
            .env(RAN, marks.path())
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        Self {
            name: name.to_owned(),
            cmd,
            captured: false,
            marks,
        }
    }

    /// Leaves libtest's capture on: what the test writes with `print!` and
    /// `eprint!` comes back in libtest's report, on the child's stdout.
    pub fn captured(mut self) -> Self {
        self.captured = true;
        self
    }

    /// The calling test, by the name libtest gives the thread it runs on.
    pub fn of_this_test() -> Self {
        Self::new(&this_test())
    }

    /// The child's command, to set its environment, arguments or streams.
    pub fn command(&mut self) -> &mut Command {
        &mut self.cmd
    }

    /// Runs the child to its end and returns its output.
    pub fn output(self) -> std::process::Output {
        self.spawn().wait_with_output()
    }

    /// Starts the child, for a test that writes to it or signals it. A
    /// stream left piped that the test does not read stops the child once
    /// the pipe is full: read it, or set it to inherit or null first.
    pub fn spawn(mut self) -> Running {
        // `--nocapture`: the parent holds the child's streams already, and a test
        // that reads its own fds 1 and 2 needs `print!` to reach them.
        self.cmd.arg(if self.captured {
            "--show-output"
        } else {
            "--nocapture"
        });
        let temp = temp::Folder::new().expect("a folder for the child's temporary files");
        self.cmd.env(temp::GIVEN, temp.path());
        let process = between_spawns(|| self.cmd.spawn())
            .unwrap_or_else(|e| panic!("spawn the child for {}: {e}", self.name));
        Running {
            name: self.name,
            process: Some(process),
            marks: self.marks,
            _temp: temp,
        }
    }
}

/// A [`Child`] that [`Child::spawn`] started. Dropped before
/// [`Running::wait_with_output`], it kills and reaps the child, and panics
/// unless the child's test had called [`is_child`] or the test is already
/// panicking.
pub struct Running {
    name: String,
    process: Option<std::process::Child>,
    marks: tempfile::NamedTempFile,
    _temp: temp::Folder,
}

impl Running {
    /// The process, to write its stdin, read a stream or signal it.
    pub fn process(&mut self) -> &mut std::process::Child {
        self.process
            .as_mut()
            .expect("the child stays here until it is waited on")
    }

    /// Waits for the child's end and returns its output.
    pub fn wait_with_output(mut self) -> std::process::Output {
        let (mut out, ran) = self.finish();
        assert!(ran, "{}", report(&self.name, &out, ran));
        out.stdout = test_stdout(&self.name, &out.stdout, out.status.code());
        out
    }

    /// The child's piped stdout, to read while it runs, from the first byte
    /// its test wrote. What libtest writes once the test returns follows it.
    pub fn stdout(&mut self) -> TestStdout {
        let pipe = self
            .process
            .as_mut()
            .and_then(|process| process.stdout.take())
            .expect("the child's stdout, piped and not taken yet");
        TestStdout {
            pipe,
            head: Some(self.name.clone()),
            pending: Vec::new(),
            at: 0,
        }
    }

    fn finish(&mut self) -> (std::process::Output, bool) {
        let process = self
            .process
            .take()
            .expect("the child stays here until it is waited on");
        let pid = process.id();
        let out = process
            .wait_with_output()
            .unwrap_or_else(|e| panic!("wait for the child for {}: {e}", self.name));
        (out, self.ran(pid))
    }

    fn ran(&self, pid: u32) -> bool {
        let pid = pid.to_string();
        std::fs::read_to_string(self.marks.path())
            .is_ok_and(|marks| marks.lines().any(|line| line == pid))
    }
}

/// [`Running::stdout`].
pub struct TestStdout {
    pipe: std::process::ChildStdout,
    /// The test's name, until libtest's head has been read past.
    head: Option<String>,
    pending: Vec<u8>,
    at: usize,
}

impl std::io::Read for TestStdout {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        if let Some(name) = self.head.take() {
            let mut chunk = [0; 512];
            let len = loop {
                match libtest_head(&name, &self.pending) {
                    Head::Read { len, .. } => break len,
                    Head::Not => break 0,
                    Head::More => {}
                }
                match self.pipe.read(&mut chunk) {
                    Ok(0) => break 0,
                    Ok(n) => self.pending.extend_from_slice(&chunk[..n]),
                    Err(e) => {
                        self.head = Some(name);
                        return Err(e);
                    }
                }
            };
            self.pending.drain(..len);
        }
        if self.at < self.pending.len() {
            let n = (&self.pending[self.at..]).read(buf)?;
            self.at += n;
            return Ok(n);
        }
        self.pipe.read(buf)
    }
}

/// What libtest writes before the one test `--exact NAME --test-threads=1`
/// runs, `\nrunning 1 test\ntest NAME ... `, or `test NAME - should panic
/// ... ` for a should_panic test, read off the start of its stdout.
/// Serially libtest writes no "has been running for over 60 seconds" line.
enum Head {
    /// The bytes so far could still grow into it.
    More,
    /// They do not start with it.
    Not,
    Read {
        len: usize,
        should_panic: bool,
    },
}

fn libtest_head(name: &str, bytes: &[u8]) -> Head {
    let mut more = false;
    for should_panic in [false, true] {
        let mode = if should_panic { " - should panic" } else { "" };
        let head = format!("\nrunning 1 test\ntest {name}{mode} ... ");
        if bytes.starts_with(head.as_bytes()) {
            return Head::Read {
                len: head.len(),
                should_panic,
            };
        }
        more |= head.as_bytes().starts_with(bytes);
    }
    if more { Head::More } else { Head::Not }
}

/// What the child's test wrote to `raw`, its whole stdout, for a child that
/// exited with `code`: without what libtest writes before the test, nor its
/// closing writes after it. A child that ended inside its test has nothing
/// after it; what one printed after the summary, while it exited, is kept.
/// The closing writes are taken out only as the ones libtest writes for this
/// test, its mode and the outcome `code` says (0 a pass, 101 a failure),
/// byte for byte, around the last `test result: ` in `raw`, which must
/// start their summary of that outcome; anything else leaves everything
/// after the head as it is. A late write that still
/// reads as such a run (a late `zok`) moves its bytes around libtest's. No
/// byte of the test's is dropped, short of a test that writes libtest's
/// closing lines itself, last.
fn test_stdout(name: &str, raw: &[u8], code: Option<i32>) -> Vec<u8> {
    let Head::Read { len, should_panic } = libtest_head(name, raw) else {
        return raw.to_vec();
    };
    let body = &raw[len..];
    let passed = match code {
        Some(0) => true,
        Some(101) => false,
        _ => return body.to_vec(),
    };
    // Libtest writes `test result: ` whole, so the last one in `body` is its
    // own or one the test wrote after it; any other summary-like line, such
    // as one in a nested run the test printed, comes before it.
    let closed = rfind(body, b"test result: ").and_then(|at| {
        let before = body[..at].strip_suffix(b"\n")?;
        let line = &body[at..];
        let close = find(line, b"\n")?;
        (summary_verdict(&line[..close]) == Some(passed)).then_some(())?;
        let test = without_closing(name, should_panic, passed, before)?;
        Some([test, line[close + 1..].strip_prefix(b"\n")?].concat())
    });
    closed.unwrap_or_else(|| body.to_vec())
}

/// `before`, all of a child's stdout after libtest's head up to its summary
/// line, without what libtest writes there: `ok\n` for a pass; for a
/// failure `FAILED\n`, `\nfailures:\n`, the stdout section libtest keeps for
/// a should_panic test, and only for one (under `--nocapture` a note alone),
/// then `\nfailures:\n` and `    NAME\n`.
fn without_closing<'a>(
    name: &str,
    should_panic: bool,
    passed: bool,
    before: &'a [u8],
) -> Option<&'a [u8]> {
    if passed {
        return before.strip_suffix(b"ok\n");
    }
    let rest = before.strip_suffix(format!("\nfailures:\n    {name}\n").as_bytes())?;
    if !should_panic {
        return rest.strip_suffix(b"FAILED\n\nfailures:\n");
    }
    let opening = b"FAILED\n\nfailures:\n\n";
    let section = format!("---- {name} stdout ----\nnote: ");
    let at = rfind(rest, &[&opening[..], section.as_bytes()].concat())?;
    let written = &rest[at + opening.len()..];
    (written.len() <= PIPE_BUF && is_libtest_note(&written[section.len()..])).then_some(&rest[..at])
}

/// The most one write to a pipe carries whole while another writer writes to
/// it: `PIPE_BUF` in `limits.h`, 4096 on Linux, 512 on macOS and the BSDs.
const PIPE_BUF: usize = if cfg!(any(target_os = "linux", target_os = "android")) {
    4096
} else {
    512
};

/// Whether `note` is one of the notes libtest writes for a should_panic test
/// that failed in process (`test_result::calc_result`), and its newline.
fn is_libtest_note(note: &[u8]) -> bool {
    let Some(note) = note.strip_suffix(b"\n") else {
        return false;
    };
    let lines: Vec<&[u8]> = note.split(|&b| b == b'\n').collect();
    match lines[..] {
        [line] => line.starts_with(b"test did not panic as expected"),
        [first, second, third] => {
            (first == b"panic did not contain expected string"
                && second.starts_with(b"      panic message: ")
                && third.starts_with(b" expected substring: "))
                || (first == b"expected panic with string value,"
                    && second.starts_with(b" found non-string value: `")
                    && third.starts_with(b"     expected substring: "))
        }
        _ => false,
    }
}

/// Whether `line` is libtest's summary of the one test passing or of it
/// failing, `test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured;
/// 41 filtered out; finished in 0.01s`, or `None` when it is neither, byte
/// for byte.
fn summary_verdict(line: &[u8]) -> Option<bool> {
    let (passed, rest) = if let Some(rest) =
        line.strip_prefix(b"test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; ")
    {
        (true, rest)
    } else {
        let failed = b"test result: FAILED. 0 passed; 1 failed; 0 ignored; 0 measured; ";
        (false, line.strip_prefix(failed)?)
    };
    let rest = digits(rest)?.strip_prefix(b" filtered out; finished in ")?;
    (digits(digits(rest)?.strip_prefix(b".")?)? == b"s").then_some(passed)
}

/// `bytes` after the decimal digits at its start, at least one.
fn digits(bytes: &[u8]) -> Option<&[u8]> {
    let n = bytes.iter().take_while(|b| b.is_ascii_digit()).count();
    (n > 0).then(|| &bytes[n..])
}

fn find(haystack: &[u8], needle: &[u8]) -> Option<usize> {
    haystack.windows(needle.len()).position(|w| w == needle)
}

fn rfind(haystack: &[u8], needle: &[u8]) -> Option<usize> {
    haystack.windows(needle.len()).rposition(|w| w == needle)
}

impl Drop for Running {
    fn drop(&mut self) {
        let Some(mut process) = self.process.take() else {
            return;
        };
        let _ = process.kill();
        // Not `wait_with_output`: a process the child started may still hold
        // its pipes open.
        let status = process.wait();
        if !self.ran(process.id()) && !thread::panicking() {
            panic!(
                "{} in its own process, killed unwaited ({status:?}){NO_MARK}",
                self.name
            );
        }
    }
}

/// Whether this process is a child a [`Child`] or [`rerun_with_env`] started
/// for the calling test, which runs that test alone. In one it leaves the
/// mark its parent takes as proof that the test ran, so the test calls it
/// first.
#[must_use = "the child's test runs its body when this is true"]
pub fn is_child() -> bool {
    if !in_own_process() {
        return false;
    }
    if let Some(ran) = std::env::var_os(RAN) {
        mark_run(&ran, std::process::id());
    }
    true
}

/// Runs the calling test again, alone, in a child process of the test binary
/// whose environment is this one with its `EPICS_*` variables but [`KEPT`]
/// replaced by [`LOOPBACK`], and `vars` applied over that: `Some(value)` sets
/// a variable, `None` removes it, so a test of a default names what it needs
/// unset. Returns `true` in the parent once the child passed, and `false` in
/// the child, where the test goes on with its body.
/// Panics with the child's output when it failed or ran no test.
///
/// Call it first, on the test's own thread: libtest names that thread after
/// the test, and the name is what the child is filtered by.
#[must_use = "the test returns when this is true: its body already ran in the child"]
pub fn rerun_with_env<'a, V>(vars: &[(&str, V)]) -> bool
where
    V: Copy + Into<Option<&'a str>>,
{
    rerun(|name| {
        let vars: Vec<_> = vars
            .iter()
            .map(|&(key, value)| (OsStr::new(key), value.into().map(OsStr::new)))
            .collect();
        run_child(name, &vars)
    })
}

/// The EPICS network every process this crate starts begins with: servers
/// bind and beacon on 127.0.0.1 only, and clients search only 127.0.0.1:1,
/// where nothing listens, so a client finds no server but one its test names.
/// A search to 127.0.0.1's default port reaches whichever concurrent test's
/// server answers first; an empty list instead makes the PVA client print
/// pvxs's "no search destinations" error into consoles tests compare with C.
pub const LOOPBACK: [(&str, &str); 10] = [
    ("EPICS_CA_AUTO_ADDR_LIST", "NO"),
    ("EPICS_CA_ADDR_LIST", "127.0.0.1:1"),
    ("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1"),
    ("EPICS_CAS_AUTO_BEACON_ADDR_LIST", "NO"),
    ("EPICS_CAS_BEACON_ADDR_LIST", "127.0.0.1"),
    ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
    ("EPICS_PVA_ADDR_LIST", "127.0.0.1:1"),
    ("EPICS_PVAS_INTF_ADDR_LIST", "127.0.0.1"),
    ("EPICS_PVAS_AUTO_BEACON_ADDR_LIST", "NO"),
    ("EPICS_PVAS_BEACON_ADDR_LIST", "127.0.0.1"),
];

/// What points a CA client's search at `ports` on 127.0.0.1 alone: their
/// `EPICS_CA_ADDR_LIST`, and the first as `EPICS_CA_SERVER_PORT`, the port
/// a reply from a server older than CA 4.5 is dialled on.
pub fn ca_search<const N: usize>(ports: [u16; N]) -> Vec<(&'static str, String)> {
    let list: Vec<_> = ports
        .iter()
        .map(|port| format!("127.0.0.1:{port}"))
        .collect();
    let mut vars = vec![("EPICS_CA_ADDR_LIST", list.join(" "))];
    if let Some(first) = ports.first() {
        vars.push(("EPICS_CA_SERVER_PORT", first.to_string()));
    }
    vars
}

/// What points a CA client at `ports` on 127.0.0.1 alone as TCP name
/// servers: their `EPICS_CA_NAME_SERVERS`, with an empty
/// `EPICS_CA_ADDR_LIST` so it sends no UDP search.
pub fn ca_name_servers<const N: usize>(ports: [u16; N]) -> Vec<(&'static str, String)> {
    let list: Vec<_> = ports
        .iter()
        .map(|port| format!("127.0.0.1:{port}"))
        .collect();
    vec![
        ("EPICS_CA_NAME_SERVERS", list.join(" ")),
        ("EPICS_CA_ADDR_LIST", String::new()),
    ]
}

/// What points a PVA client at `ports` on 127.0.0.1 alone as TCP name
/// servers: their `EPICS_PVA_NAME_SERVERS`, with an empty
/// `EPICS_PVA_ADDR_LIST` so it sends no UDP search.
pub fn pva_name_servers<const N: usize>(ports: [u16; N]) -> Vec<(&'static str, String)> {
    let list: Vec<_> = ports
        .iter()
        .map(|port| format!("127.0.0.1:{port}"))
        .collect();
    vec![
        ("EPICS_PVA_NAME_SERVERS", list.join(" ")),
        ("EPICS_PVA_ADDR_LIST", String::new()),
    ]
}

/// The `EPICS_*` variables a test reads from the shell on purpose, which
/// every process this crate sets up keeps: the reference and C trees, the
/// oracle's IOCs and port claims, and the backend the build scripts of a
/// cargo that a test runs read.
pub const KEPT: [&str; 10] = [
    "EPICS_BASE",
    "EPICS_MODULES",
    "EPICS_HOST_ARCH",
    "EPICS_BASE_BIN",
    "EPICS_ORACLE_IOC_BIN",
    "EPICS_ORACLE_DBD",
    "EPICS_ORACLE_SCALER_IOC_BIN",
    "EPICS_ORACLE_PVX_IOC_BIN",
    "EPICS_ORACLE_PORT_DIR",
    "EPICS_RS_BUILD_EXEC_BACKEND",
];

/// Set by [`install_loopback_env`] and inherited by every process the test
/// program starts, so a test program a test runs keeps what the test gave it.
const INSTALLED: &str = "OWN_PROCESS_LOOPBACK_ENV";

/// Replaces this process's `EPICS_*` variables but [`KEPT`] with
/// [`LOOPBACK`], unless the process that started it already did, and has
/// `tempfile` make this process's files in a folder of its own.
///
/// # Safety
///
/// No other thread may exist: call it from a `#[ctor::ctor]`, which runs
/// before `main`.
pub unsafe fn install_loopback_env() {
    // SAFETY: the caller's.
    unsafe { temp::draw_in_own_dir() };
    if std::env::var_os(INSTALLED).is_some() {
        return;
    }
    for key in replaced_by_loopback() {
        // SAFETY: the caller's.
        unsafe { std::env::remove_var(key) };
    }
    for (key, value) in LOOPBACK.into_iter().chain([(INSTALLED, "1")]) {
        // SAFETY: the caller's.
        unsafe { std::env::set_var(key, value) };
    }
}

/// Set by [`end_what_this_process_starts`] and inherited by every process the
/// test program starts, to a value of that test program alone.
#[cfg(target_os = "linux")]
const STARTED_BY: &str = "OWN_PROCESS_STARTED_BY";

/// Kills what this process has started, and what that has started in turn,
/// once this process is gone. No guard does that for a test that gets SIGKILL,
/// nor for the child of a server that a guard kills.
///
/// # Safety
///
/// As for [`install_loopback_env`].
#[cfg(target_os = "linux")]
pub unsafe fn end_what_this_process_starts() {
    use std::os::unix::process::CommandExt;

    // `read` ends when this process does. `sleep` is for one that is slow to die.
    const WATCH: &str = r#"read x
        while left=$(grep -lszxF -- "$0" /proc/[0-9]*/environ); [ "$left" ]; do
            for p in $left; do p=${p#/proc/}; kill -9 "${p%/environ}"; done
            sleep 1
        done"#;
    let now = std::time::UNIX_EPOCH.elapsed().unwrap().as_nanos();
    let this = format!("{}-{now}", std::process::id());
    let watch = Command::new("/bin/sh")
        .args(["-c", WATCH, &format!("{STARTED_BY}={this}")])
        .env_remove(STARTED_BY)
        .process_group(0)
        .stdin(Stdio::piped())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .expect("start /bin/sh");
    // Its stdin stays open.
    std::mem::forget(watch);
    // SAFETY: the caller's.
    unsafe { std::env::set_var(STARTED_BY, this) };
}

/// [`rerun_with_env`] with no variable of its own: the child's EPICS network
/// is [`LOOPBACK`] alone.
#[must_use = "the test returns when this is true: its body already ran in the child"]
pub fn rerun_on_loopback() -> bool {
    rerun_with_env::<&str>(&[])
}

/// [`rerun_with_env`] with variables only the parent works out, such as the
/// number of a port it holds for a server the child binds: `hold` runs in
/// the parent alone, and what it returns besides them stays held until the
/// child is done.
#[must_use = "the test returns when this is true: its body already ran in the child"]
pub fn rerun_holding<H>(hold: impl FnOnce() -> (H, Vec<(&'static str, String)>)) -> bool {
    rerun(|name| {
        let (_held, vars) = hold();
        let vars: Vec<_> = vars
            .iter()
            .map(|(key, value)| (OsStr::new(*key), Some(OsStr::new(value))))
            .collect();
        run_child(name, &vars)
    })
}

/// [`rerun_holding`] for a child that works in a directory of its own named
/// by `var`, such as a load's `EPICS_DB_INCLUDE_PATH`: the parent makes the
/// directory and removes it once the child is done. `Some(dir)` in the
/// child, `None` in the parent.
#[must_use = "the test returns on None: its body already ran in the child"]
pub fn rerun_in_temp_dir(var: &'static str) -> Option<std::path::PathBuf> {
    if rerun_holding(|| {
        let dir = tempfile::tempdir().expect("a temporary directory");
        let path = dir.path().to_str().expect("a UTF-8 temporary path");
        let vars = vec![(var, path.to_string())];
        (dir, vars)
    }) {
        return None;
    }
    Some(
        std::env::var_os(var)
            .expect("the parent names the directory")
            .into(),
    )
}

fn rerun(run: impl FnOnce(&str) -> Result<(), String>) -> bool {
    if is_child() {
        return false;
    }
    run(&this_test()).unwrap_or_else(|why| panic!("{why}"));
    true
}

fn this_test() -> String {
    thread::current()
        .name()
        .expect("libtest runs each test on a thread named after it")
        .to_owned()
}

/// Sets `key` to `value` in this process, which must be the child
/// [`rerun_with_env`] started for the calling test; any thread of it may
/// call this. Panics in any other process, where the variable would outlive
/// the test.
///
/// # Safety
///
/// No other thread of the process may read the environment meanwhile except
/// through `std::env`, whose lock orders those reads with this write.
pub unsafe fn set_in_own_process(key: impl AsRef<OsStr>, value: impl AsRef<OsStr>) {
    let key = key.as_ref();
    assert!(
        in_own_process(),
        "{} set outside a process of its own: call rerun_with_env first",
        key.display()
    );
    // SAFETY: the caller's.
    unsafe { std::env::set_var(key, value) };
}

/// Panics unless this process is a child [`rerun_with_env`] started, which
/// runs one test and nothing else. `what` names the caller in the message.
pub fn assert_alone(what: &str) {
    assert!(
        in_own_process(),
        "{what} in a process other tests share: call rerun_with_env first"
    );
}

/// A [`Command`] for `program` whose `EPICS_*` variables are [`KEPT`],
/// [`LOOPBACK`] and what the caller sets over it, without the mark of a
/// [`rerun_with_env`] child.
pub fn command(program: impl AsRef<OsStr>) -> Command {
    let mut cmd = on_loopback(program);
    cmd.env_remove(CHILD).env_remove(RAN);
    cmd
}

/// Whether our way out prints `line` for a wait past one second. On a loaded
/// machine any program of ours may print it, so a test that compares all a
/// program prints leaves it out. What the way out gives up on it says in
/// another line.
pub fn is_exit_wait(line: &str) -> bool {
    line.starts_with("exit: waiting for ")
}

/// `text` without its lines that are [`is_exit_wait`].
pub fn without_exit_waits(text: &str) -> String {
    let lines = text.split_inclusive('\n');
    lines.filter(|line| !is_exit_wait(line)).collect()
}

fn on_loopback(program: impl AsRef<OsStr>) -> Command {
    let mut cmd = Command::new(program);
    for key in replaced_by_loopback() {
        cmd.env_remove(key);
    }
    cmd.envs(LOOPBACK);
    cmd
}

/// This process's `EPICS_*` variables but [`KEPT`]: what every process this
/// crate sets up drops before it takes [`LOOPBACK`].
fn replaced_by_loopback() -> impl Iterator<Item = OsString> {
    std::env::vars_os().map(|(key, _)| key).filter(|key| {
        key.as_encoded_bytes().starts_with(b"EPICS_") && !KEPT.iter().any(|kept| key == *kept)
    })
}

/// Whether this process is a child [`rerun_with_env`] started. The child runs
/// that one test alone, so every thread in it is the test's, including one
/// the test spawned. The argument check refuses a process that only
/// inherited [`CHILD`] from one.
fn in_own_process() -> bool {
    let Some(test) = std::env::var_os(CHILD) else {
        return false;
    };
    let mut args = std::env::args_os();
    args.any(|a| a == "--exact") && args.next() == Some(test)
}

fn mark_run(ran: &OsStr, pid: u32) {
    let mut mark = std::fs::OpenOptions::new()
        .append(true)
        .open(ran)
        .expect("open the run mark");
    writeln!(mark, "{pid}").expect("mark the test as run");
}

fn run_child(name: &str, vars: &[(&OsStr, Option<&OsStr>)]) -> Result<(), String> {
    let mut child = Child::new(name);
    for &(key, value) in vars {
        match value {
            Some(value) => child.cmd.env(key, value),
            None => child.cmd.env_remove(key),
        };
    }
    let (out, ran) = child.spawn().finish();
    if out.status.success() && ran {
        // Seen where the runner shows what a passing test prints, as nextest
        // does under `success-output`.
        print!("{}", String::from_utf8_lossy(&out.stdout));
        return Ok(());
    }
    Err(report(name, &out, ran))
}

const NO_MARK: &str = ", without the mark is_child leaves in the child";

fn report(name: &str, out: &std::process::Output, ran: bool) -> String {
    format!(
        "{name} in its own process: {}{}\n--- stdout\n{}\n--- stderr\n{}",
        out.status,
        if ran { "" } else { NO_MARK },
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    const PROBE: &str = "OWN_PROCESS_PROBE";

    #[test]
    fn only_the_child_sees_what_was_set_and_removed() {
        if rerun_with_env(&[(PROBE, Some("set")), ("PATH", None)]) {
            assert!(
                std::env::var_os(PROBE).is_none(),
                "the parent's env changed"
            );
            return;
        }
        assert_eq!(std::env::var(PROBE).as_deref(), Ok("set"));
        assert!(std::env::var_os("PATH").is_none(), "PATH was not removed");
    }

    #[test]
    fn the_child_sets_what_only_it_knows() {
        if rerun_with_env::<&str>(&[]) {
            assert!(
                std::env::var_os(PROBE).is_none(),
                "the parent's env changed"
            );
            return;
        }
        // SAFETY: no other thread of the child reads the environment.
        unsafe { set_in_own_process(PROBE, "known in the child") };
        assert_eq!(std::env::var(PROBE).as_deref(), Ok("known in the child"));
    }

    #[test]
    fn what_the_parent_holds_stays_held_for_the_child() {
        if rerun_holding(|| {
            let held = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
            let port = held.local_addr().unwrap().port().to_string();
            (held, vec![(PROBE, port)])
        }) {
            return;
        }
        let port: u16 = std::env::var(PROBE).unwrap().parse().unwrap();
        let again = std::net::UdpSocket::bind(("127.0.0.1", port));
        assert_eq!(
            again.map(|_| ()).unwrap_err().kind(),
            std::io::ErrorKind::AddrInUse
        );
    }

    #[test]
    fn a_thread_the_child_spawned_sets_too() {
        if rerun_with_env::<&str>(&[]) {
            assert!(
                std::env::var_os(PROBE).is_none(),
                "the parent's env changed"
            );
            return;
        }
        thread::spawn(|| {
            // SAFETY: the test thread waits in `join` and reads nothing.
            unsafe { set_in_own_process(PROBE, "from a spawned thread") };
        })
        .join()
        .expect("a thread of the child may set");
        assert_eq!(std::env::var(PROBE).as_deref(), Ok("from a spawned thread"));
    }

    #[test]
    #[should_panic(expected = "set outside a process of its own")]
    fn a_shared_process_is_refused() {
        // SAFETY: the call panics before it sets anything.
        unsafe { set_in_own_process(PROBE, "leaked") };
    }

    #[test]
    #[should_panic(expected = "probe in a process other tests share")]
    fn a_shared_process_is_not_alone() {
        assert_alone("probe");
    }

    #[test]
    fn the_child_is_alone() {
        if rerun_with_env::<&str>(&[]) {
            return;
        }
        assert_alone("probe");
    }

    const VERDICT: &str = "OWN_PROCESS_VERDICT";

    /// What [`a_process_that_only_inherited_the_marker_is_refused`] runs: it
    /// writes whether it is in a process of its own to the file [`VERDICT`]
    /// names.
    #[test]
    fn writes_whether_it_is_in_its_own_process() {
        if let Some(path) = std::env::var_os(VERDICT) {
            std::fs::write(path, in_own_process().to_string()).unwrap();
        }
    }

    #[test]
    fn a_process_that_only_inherited_the_marker_is_refused() {
        let probe = "tests::writes_whether_it_is_in_its_own_process";
        let verdict = tempfile::NamedTempFile::new().unwrap();
        let out = Command::new(std::env::current_exe().unwrap())
            .args([probe, "--test-threads=1"])
            .env(CHILD, probe)
            .env(VERDICT, verdict.path())
            .output()
            .unwrap();
        assert!(out.status.success(), "{out:?}");
        assert_eq!(std::fs::read_to_string(verdict.path()).unwrap(), "false");
    }

    /// What [`a_command_starts_on_loopback_and_what_it_sets`] reads from its
    /// child.
    #[test]
    fn prints_what_it_inherited() {
        let mut epics: Vec<_> = std::env::vars_os()
            .map(|(key, _)| key)
            .filter(|key| key.as_encoded_bytes().starts_with(b"EPICS_"))
            .collect();
        epics.sort();
        println!("inherited {epics:?} {:?}", std::env::var_os(CHILD));
    }

    #[test]
    fn a_command_starts_on_loopback_and_what_it_sets() {
        if rerun_with_env(&[
            ("EPICS_OWN_PROCESS_PROBE", "exported"),
            ("EPICS_BASE_BIN", "/kept"),
        ]) {
            return;
        }
        let out = command(std::env::current_exe().unwrap())
            .args(["--exact", "tests::prints_what_it_inherited", "--nocapture"])
            .env("EPICS_OWN_PROCESS_SET", "set")
            .output()
            .unwrap();
        let stdout = String::from_utf8_lossy(&out.stdout);
        let mut want: Vec<_> = LOOPBACK.iter().map(|(key, _)| *key).collect();
        want.push("EPICS_OWN_PROCESS_SET");
        want.extend(KEPT.iter().filter(|key| std::env::var_os(key).is_some()));
        want.sort();
        assert!(
            stdout.contains(&format!("inherited {want:?} None")),
            "{stdout}"
        );
    }

    /// What [`a_rerun_child_keeps_the_kept_variables`] runs as its child.
    #[test]
    fn sees_the_kept_variable_on_loopback() {
        if !in_own_process() || rerun_on_loopback() {
            return;
        }
        assert_eq!(std::env::var("EPICS_BASE_BIN").as_deref(), Ok("/kept"));
        assert!(std::env::var_os("EPICS_OWN_PROCESS_PROBE").is_none());
        let loopback = LOOPBACK.iter().find(|(k, _)| *k == "EPICS_CA_ADDR_LIST");
        assert_eq!(
            std::env::var("EPICS_CA_ADDR_LIST").ok().as_deref(),
            loopback.map(|(_, v)| *v)
        );
    }

    #[test]
    fn a_rerun_child_keeps_the_kept_variables() {
        if rerun_with_env(&[
            ("EPICS_BASE_BIN", "/kept"),
            ("EPICS_OWN_PROCESS_PROBE", "exported"),
            ("EPICS_CA_ADDR_LIST", "192.0.2.1"),
        ]) {
            return;
        }
        run_child("tests::sees_the_kept_variable_on_loopback", &[])
            .unwrap_or_else(|why| panic!("{why}"));
    }

    #[test]
    fn what_a_test_names_goes_over_loopback() {
        if rerun_with_env(&[
            ("EPICS_CA_ADDR_LIST", Some("192.0.2.1")),
            ("EPICS_PVA_AUTO_ADDR_LIST", None),
        ]) {
            return;
        }
        assert_eq!(
            std::env::var("EPICS_CA_ADDR_LIST").as_deref(),
            Ok("192.0.2.1")
        );
        assert!(std::env::var_os("EPICS_PVA_AUTO_ADDR_LIST").is_none());
        assert_eq!(
            std::env::var("EPICS_PVAS_INTF_ADDR_LIST").as_deref(),
            Ok("127.0.0.1")
        );
    }

    #[test]
    fn a_loopback_child_gets_the_loopback_network() {
        if rerun_on_loopback() {
            return;
        }
        for (key, value) in LOOPBACK {
            assert_eq!(std::env::var(key).as_deref(), Ok(value), "{key}");
        }
    }

    /// What [`epics_env_of_a_test_program`] reads from its child.
    #[test]
    fn prints_its_epics_env() {
        for (key, value) in std::env::vars() {
            if key.starts_with("EPICS_") {
                println!("env {key}={value}");
            }
        }
    }

    /// The `EPICS_*` variables a test program sees when started with a
    /// shell's, as the program a test started when `started_by_a_test`.
    fn epics_env_of_a_test_program(started_by_a_test: bool) -> Vec<String> {
        let mut program = Command::new(std::env::current_exe().unwrap());
        program
            .args(["--exact", "tests::prints_its_epics_env", "--nocapture"])
            .env("EPICS_CA_ADDR_LIST", "192.0.2.1")
            .env("EPICS_BASE_BIN", "/kept")
            .env("EPICS_OWN_PROCESS_PROBE", "shell");
        if !started_by_a_test {
            program.env_remove(INSTALLED);
        }
        let out = program.output().unwrap();
        String::from_utf8_lossy(&out.stdout)
            .lines()
            .filter_map(|line| line.strip_prefix("env "))
            .map(str::to_owned)
            .collect()
    }

    #[test]
    fn a_test_program_started_from_a_shell_starts_on_loopback() {
        let env = epics_env_of_a_test_program(false);
        let mut want: Vec<_> = LOOPBACK.iter().map(|(k, v)| format!("{k}={v}")).collect();
        want.push("EPICS_BASE_BIN=/kept".into());
        for var in want {
            assert!(env.contains(&var), "{var} missing from {env:?}");
        }
        assert!(
            !env.iter()
                .any(|var| var.starts_with("EPICS_OWN_PROCESS_PROBE=")),
            "{env:?}"
        );
    }

    #[test]
    fn a_test_program_a_test_started_keeps_what_it_was_given() {
        let env = epics_env_of_a_test_program(true);
        for var in [
            "EPICS_CA_ADDR_LIST=192.0.2.1",
            "EPICS_OWN_PROCESS_PROBE=shell",
        ] {
            assert!(env.contains(&var.to_owned()), "{var} missing from {env:?}");
        }
    }

    /// Passes when run as itself, fails when run as a child.
    #[test]
    fn fails_only_as_a_child() {
        if !in_own_process() || rerun_on_loopback() {
            return;
        }
        panic!("the child's own failure");
    }

    #[test]
    fn a_failing_child_is_reported_with_its_output() {
        let why = run_child("tests::fails_only_as_a_child", &[]).unwrap_err();
        assert!(why.contains("the child's own failure"), "{why}");
        assert!(!why.contains(NO_MARK), "{why}");
    }

    /// What [`a_mark_only_another_process_left_is_no_run`] runs as its
    /// child: a mark as a process it started leaves, and none of its own.
    #[test]
    fn marks_only_as_another_process() {
        if in_own_process() {
            mark_run(&std::env::var_os(RAN).unwrap(), 0);
        }
    }

    #[test]
    fn a_mark_only_another_process_left_is_no_run() {
        let why = run_child("tests::marks_only_as_another_process", &[]).unwrap_err();
        assert!(why.contains(NO_MARK), "{why}");
    }

    /// What [`a_mark_another_process_adds_keeps_the_run`] runs as its child.
    #[test]
    fn marks_as_itself_and_another_process() {
        if !in_own_process() || rerun_on_loopback() {
            return;
        }
        mark_run(&std::env::var_os(RAN).unwrap(), 0);
    }

    #[test]
    fn a_mark_another_process_adds_keeps_the_run() {
        run_child("tests::marks_as_itself_and_another_process", &[])
            .unwrap_or_else(|why| panic!("{why}"));
    }

    /// libtest writes its result line after the test returns, so a thread the
    /// test left running can print into it. This one relays fd 1 and prints
    /// a `*` right after `test result: `.
    #[cfg(unix)]
    #[test]
    fn a_child_printing_across_its_result_line_passes() {
        use std::io::{Read, Write};
        use std::os::fd::AsFd;

        if rerun_on_loopback() {
            return;
        }
        const LINE: &[u8] = b"test result: ";
        let (mut from_libtest, to_relay) = std::io::pipe().unwrap();
        let mut stdout =
            std::fs::File::from(std::io::stdout().as_fd().try_clone_to_owned().unwrap());
        let redirect = FdRedirect::new(1, &to_relay);
        drop(to_relay);
        thread::spawn(move || {
            let _redirect = redirect;
            let mut seen = Vec::new();
            let mut buf = [0; 4096];
            while let Ok(n @ 1..) = from_libtest.read(&mut buf) {
                let start = seen.len();
                seen.extend_from_slice(&buf[..n]);
                let split = seen
                    .windows(LINE.len())
                    .position(|w| w == LINE)
                    .map(|at| at + LINE.len())
                    .filter(|&end| end > start);
                match split {
                    Some(end) => {
                        stdout.write_all(&seen[start..end]).unwrap();
                        stdout.write_all(b"*").unwrap();
                        stdout.write_all(&seen[end..]).unwrap();
                    }
                    None => stdout.write_all(&seen[start..]).unwrap(),
                }
            }
        });
    }

    /// What [`a_child_reads_none_of_its_parents_stdin`] runs with a line on
    /// its stdin: it writes `passed` to the file [`VERDICT`] names once its
    /// child read none of it.
    #[test]
    fn reads_no_stdin_in_the_child() {
        if rerun_on_loopback() {
            if let Some(path) = std::env::var_os(VERDICT) {
                std::fs::write(path, "passed").unwrap();
            }
            return;
        }
        let mut line = String::new();
        assert_eq!(std::io::stdin().read_line(&mut line).unwrap(), 0, "{line}");
    }

    #[test]
    fn a_child_reads_none_of_its_parents_stdin() {
        let verdict = tempfile::NamedTempFile::new().unwrap();
        let stdin = tempfile::NamedTempFile::new().unwrap();
        std::fs::write(stdin.path(), "a line\n").unwrap();
        let out = command(std::env::current_exe().unwrap())
            .args(["--exact", "tests::reads_no_stdin_in_the_child"])
            .env(VERDICT, verdict.path())
            .stdin(stdin.reopen().unwrap())
            .output()
            .unwrap();
        assert!(out.status.success(), "{out:?}");
        assert_eq!(std::fs::read_to_string(verdict.path()).unwrap(), "passed");
    }

    #[test]
    fn a_child_that_ran_no_test_is_a_failure() {
        let why = run_child("tests::no_such_test", &[]).unwrap_err();
        assert!(why.contains(NO_MARK), "{why}");
    }

    /// What [`the_output_of_a_child_that_ran_is_returned`] runs as its child.
    #[test]
    fn prints_and_exits_as_a_child() {
        if !is_child() {
            return;
        }
        println!("printed by the child");
        std::process::exit(3);
    }

    #[test]
    fn the_output_of_a_child_that_ran_is_returned() {
        let out = Child::new("tests::prints_and_exits_as_a_child").output();
        assert_eq!(out.status.code(), Some(3), "{out:?}");
        assert_eq!(
            String::from_utf8_lossy(&out.stdout),
            "printed by the child\n"
        );
    }

    /// What [`a_passing_child_s_stdout_is_what_its_test_wrote`] runs.
    #[test]
    fn prints_a_last_line_without_a_newline_as_a_child() {
        if is_child() {
            print!("ok\nlast");
        }
    }

    #[test]
    fn a_passing_child_s_stdout_is_what_its_test_wrote() {
        let out = Child::new("tests::prints_a_last_line_without_a_newline_as_a_child").output();
        assert!(out.status.success(), "{out:?}");
        assert_eq!(String::from_utf8_lossy(&out.stdout), "ok\nlast");
    }

    /// What [`a_failing_child_s_stdout_is_what_its_test_wrote`] runs.
    #[test]
    fn prints_and_fails_as_a_child() {
        if is_child() {
            println!("before the failure");
            panic!("the child fails");
        }
    }

    #[test]
    fn a_failing_child_s_stdout_is_what_its_test_wrote() {
        let out = Child::new("tests::prints_and_fails_as_a_child").output();
        assert!(!out.status.success(), "{out:?}");
        assert_eq!(String::from_utf8_lossy(&out.stdout), "before the failure\n");
        assert!(String::from_utf8_lossy(&out.stderr).contains("the child fails"));
    }

    #[test]
    fn stdout_libtest_did_not_frame_is_kept_whole() {
        let name = "tests::x";
        for raw in [
            &b"no frame at all\n"[..],
            b"\nrunning 0 tests\n\ntest result: ok.\n\n",
        ] {
            assert_eq!(test_stdout(name, raw, Some(0)), raw);
        }
        let ended = b"\nrunning 1 test\ntest tests::x ... killed mid-test\n";
        assert_eq!(test_stdout(name, ended, None), b"killed mid-test\n");
    }

    #[test]
    fn libtest_s_head_is_read_to_its_end_and_no_further() {
        let name = "tests::x";
        let read = |bytes: &[u8]| match libtest_head(name, bytes) {
            Head::Read { len, should_panic } => Some(Some((len, should_panic))),
            Head::More => Some(None),
            Head::Not => None,
        };
        let head = b"\nrunning 1 test\ntest tests::x ... ";
        assert_eq!(read(head), Some(Some((head.len(), false))));
        let mode = b"\nrunning 1 test\ntest tests::x - should panic ... out";
        assert_eq!(read(mode), Some(Some((mode.len() - 3, true))));
        for partial in [
            &head[..5],
            &head[..head.len() - 2],
            &mode[..30],
            &mode[..mode.len() - 4],
        ] {
            assert_eq!(read(partial), Some(None), "{partial:?}");
        }
        for other in [
            &b"printed first\n"[..],
            b"\nrunning 1 test\ntest tests::xy ... ",
            b"\nrunning 1 test\ntest tests::x - compile fail ... ",
        ] {
            assert_eq!(read(other), None, "{other:?}");
        }
    }

    /// What [`a_should_panic_child_s_stdout_is_what_its_test_wrote`] runs.
    #[test]
    #[should_panic(expected = "the child panics")]
    fn panics_as_a_child() {
        if is_child() {
            println!("before the panic");
        }
        panic!("the child panics");
    }

    #[test]
    fn a_should_panic_child_s_stdout_is_what_its_test_wrote() {
        let out = Child::new("tests::panics_as_a_child").output();
        assert!(out.status.success(), "{out:?}");
        assert_eq!(String::from_utf8_lossy(&out.stdout), "before the panic\n");
    }

    /// What [`a_failing_child_whose_name_ends_in_ok_is_read_as_failed`] runs.
    #[test]
    fn fails_as_a_child_named_ok() {
        if is_child() {
            println!("before the failure");
            panic!("the child fails");
        }
    }

    #[test]
    fn a_failing_child_whose_name_ends_in_ok_is_read_as_failed() {
        let out = Child::new("tests::fails_as_a_child_named_ok").output();
        assert!(!out.status.success(), "{out:?}");
        assert_eq!(String::from_utf8_lossy(&out.stdout), "before the failure\n");
    }

    const FAILED_SUMMARY: &str = "\ntest result: FAILED. 0 passed; 1 failed; 0 ignored; \
        0 measured; 9 filtered out; finished in 0.00s\n\n";

    #[test]
    fn a_line_printed_inside_libtest_s_failure_block_is_kept() {
        let raw = format!(
            "\nrunning 1 test\ntest tests::x ... x\nFAILED\n\nfailures:\nlate\n\
             \nfailures:\n    tests::x\n{FAILED_SUMMARY}"
        );
        let out = test_stdout("tests::x", raw.as_bytes(), Some(101));
        assert!(out.starts_with(b"x\n") && find(&out, b"late\n").is_some());
    }

    #[test]
    fn libtest_s_failure_block_with_a_note_is_left_out() {
        let raw = format!(
            "\nrunning 1 test\ntest tests::x - should panic ... x\nFAILED\n\nfailures:\n\n\
             ---- tests::x stdout ----\nnote: test did not panic as expected\n\
             \nfailures:\n    tests::x\n{FAILED_SUMMARY}"
        );
        assert_eq!(test_stdout("tests::x", raw.as_bytes(), Some(101)), b"x\n");
    }

    /// What [`a_should_panic_child_that_did_not_panic_is_read_whole`] runs.
    #[test]
    #[should_panic(expected = "not a child")]
    fn does_not_panic_as_a_child() {
        if is_child() {
            println!("no panic here");
            return;
        }
        panic!("not a child");
    }

    #[test]
    fn a_should_panic_child_that_did_not_panic_is_read_whole() {
        let out = Child::new("tests::does_not_panic_as_a_child").output();
        assert!(!out.status.success(), "{out:?}");
        assert_eq!(String::from_utf8_lossy(&out.stdout), "no panic here\n");
    }

    /// libtest's writes for a test that ran, from the formatter's calls one
    /// by one: a thread of the test can print between any two of them.
    fn libtest_tail(name: &str, passed: bool, note: Option<&str>) -> Vec<String> {
        let counts = if passed {
            "1 passed; 0 failed"
        } else {
            "0 passed; 1 failed"
        };
        let verdict = if passed { "ok" } else { "FAILED" };
        let mut tail = vec![verdict.to_owned(), "\n".to_owned()];
        if !passed {
            tail.push("\nfailures:\n".to_owned());
            if let Some(note) = note {
                tail.push("\n".to_owned());
                tail.push(format!("---- {name} stdout ----\nnote: {note}\n"));
            }
            tail.push("\nfailures:\n".to_owned());
            tail.push(format!("    {name}\n"));
        }
        tail.extend([
            // Line buffering sends the newline on its own, the rest at the flush.
            "\n".to_owned(),
            "test result: ".to_owned(),
            verdict.to_owned(),
            format!(". {counts}; 0 ignored; 0 measured; 41 filtered out"),
            "; finished in 0.01s".to_owned(),
            "\n\n".to_owned(),
        ]);
        tail
    }

    /// Every child output, under every head and tail libtest writes, with a
    /// late write between any two of libtest's writes to fd 1: what comes
    /// back is the stdout after the head untouched, or the child's bytes
    /// with libtest's all gone: in their order, unless the late write ends
    /// in what libtest wrote just before it landed, so that the bytes also
    /// read as a run with nothing late. No byte is dropped or added.
    #[test]
    fn a_child_s_bytes_are_kept_wherever_a_late_write_lands() {
        let name = "tests::x";
        let children = [
            "",
            "x\n",
            "no newline",
            "ok\n",
            "ok",
            "FAILED\n",
            "\n\n",
            "test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out\n\n",
            "\nfailures:\n    tests::x\n",
            "test tests::x ... ok\n",
            NESTED,
        ];
        let lates = [
            "late\n",
            "ok",
            "\n",
            "ok\n",
            "zok\n",
            "zok",
            "zFAILED\n",
            "; finished in 0.00s",
            "FAILED\n\nfailures:\n",
            "\n---- tests::x stdout ----\nnote: test did not panic as expected\n",
            "ok\n\ntest result: ok. 7 passed; 3 failed; 0 ignored; 0 measured; 0 filtered out; \
             finished in 0.00s\n\n",
            "at exit\ntest result: n/a\n",
            "zFAILED\n\nfailures:\n",
            "zFAILED\n\nfailures:\n\n",
        ];
        let sorted = |bytes: &[u8]| {
            let mut bytes = bytes.to_vec();
            bytes.sort_unstable();
            bytes
        };
        let (mut cases, mut reordered) = (0, 0);
        let mismatch = "panic did not contain expected string\n      panic message: \"y\"\n \
            expected substring: \"x\"";
        let did_not = "test did not panic as expected at src/lib.rs:1:1";
        // Each head with the outcomes libtest can write for it in process: a
        // test without a mode fails with no note, a should_panic one with one.
        for (head, passed, note) in [
            ("test tests::x ... ", true, None),
            ("test tests::x ... ", false, None),
            ("test tests::x - should panic ... ", true, None),
            ("test tests::x - should panic ... ", false, Some(did_not)),
            ("test tests::x - should panic ... ", false, Some(mismatch)),
        ] {
            let tail = libtest_tail(name, passed, note);
            let code = Some(if passed { 0 } else { 101 });
            for child in children {
                let body = format!("{child}{}", tail.concat());
                let raw = format!("\nrunning 1 test\n{head}{body}");
                assert_eq!(
                    test_stdout(name, raw.as_bytes(), code),
                    child.as_bytes(),
                    "{raw:?}"
                );
                for late in lates {
                    for at in 0..=tail.len() {
                        let (front, back) = tail.split_at(at);
                        let body = format!("{child}{}{late}{}", front.concat(), back.concat());
                        let raw = format!("\nrunning 1 test\n{head}{body}");
                        let out = test_stdout(name, raw.as_bytes(), code);
                        let own = format!("{child}{late}");
                        if at == 0 || at == tail.len() && !late.contains("test result: ") {
                            assert_eq!(out, own.as_bytes(), "{raw:?}");
                        } else {
                            assert!(
                                out == body.as_bytes() || sorted(&out) == sorted(own.as_bytes()),
                                "{raw:?} gave {:?}",
                                String::from_utf8_lossy(&out)
                            );
                            if out != own.as_bytes() && out != body.as_bytes() {
                                reordered += 1;
                            }
                        }
                        cases += 1;
                    }
                }
            }
        }
        assert!(cases > 2000, "{cases}");
        assert!(reordered > 0, "no late write read as a clean run");
    }

    /// What [`a_should_panic_child_with_the_wrong_panic_is_read_whole`] runs.
    #[test]
    #[should_panic(expected = "the expected panic")]
    fn panics_with_another_message_as_a_child() {
        if is_child() {
            println!("before the other panic");
            panic!("another panic");
        }
        panic!("the expected panic");
    }

    #[test]
    fn a_should_panic_child_with_the_wrong_panic_is_read_whole() {
        let out = Child::new("tests::panics_with_another_message_as_a_child").output();
        assert!(!out.status.success(), "{out:?}");
        assert_eq!(
            String::from_utf8_lossy(&out.stdout),
            "before the other panic\n"
        );
    }

    /// What a test prints when it shows another one-test run's stdout.
    const NESTED: &str = "test other ... ok\n\ntest result: ok. 1 passed; 0 failed; \
        0 ignored; 0 measured; 3 filtered out; finished in 0.00s\n\n";

    #[test]
    fn a_nested_run_before_a_late_write_is_kept() {
        let raw = format!(
            "\nrunning 1 test\ntest tests::x ... {NESTED}oklate\n\n\
             test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 41 filtered out; \
             finished in 0.01s\n\n"
        );
        let body = &raw.as_bytes()[b"\nrunning 1 test\ntest tests::x ... ".len()..];
        assert_eq!(test_stdout("tests::x", raw.as_bytes(), Some(0)), body);
    }

    #[test]
    fn a_child_that_exits_inside_its_test_keeps_a_nested_run() {
        // As named-port's holder, a run of this same test, which failed.
        let same = "test tests::x ... FAILED\n\nfailures:\n\nfailures:\n    tests::x\n\n\
            test result: FAILED. 0 passed; 1 failed; 0 ignored; 0 measured; 41 filtered out; \
            finished in 0.01s\n\n";
        for nested in [NESTED, same] {
            let raw = format!("\nrunning 1 test\ntest tests::x ... {nested}");
            for code in [Some(3), None] {
                assert_eq!(
                    test_stdout("tests::x", raw.as_bytes(), code),
                    nested.as_bytes(),
                    "{code:?}"
                );
            }
        }
    }

    #[test]
    fn closing_writes_of_the_other_outcome_are_kept() {
        let pass = "\nrunning 1 test\ntest tests::x ... x\nok\n\ntest result: ok. 1 passed; \
            0 failed; 0 ignored; 0 measured; 41 filtered out; finished in 0.01s\n\n";
        let body = &pass.as_bytes()[b"\nrunning 1 test\ntest tests::x ... ".len()..];
        assert_eq!(test_stdout("tests::x", pass.as_bytes(), Some(101)), body);
        assert_eq!(test_stdout("tests::x", pass.as_bytes(), Some(0)), b"x\n");
    }

    /// What [`a_long_note_within_pipe_buf_is_left_out`] runs.
    #[test]
    #[should_panic(expected = "x")]
    fn panics_long_as_a_child() {
        if is_child() {
            println!("a");
            assert_eq!(vec![0u8; 100], vec![1u8; 100]);
        }
        panic!("x");
    }

    #[cfg(any(target_os = "linux", target_os = "android"))]
    #[test]
    fn a_long_note_within_pipe_buf_is_left_out() {
        let out = Child::new("tests::panics_long_as_a_child").output();
        assert!(!out.status.success(), "{out:?}");
        assert_eq!(String::from_utf8_lossy(&out.stdout), "a\n");
    }

    #[test]
    fn a_note_past_pipe_buf_is_kept_with_libtest_s_lines() {
        let note = format!(
            "panic did not contain expected string\n      panic message: \"{}\"\n \
             expected substring: \"x\"",
            "y".repeat(PIPE_BUF)
        );
        let raw = format!(
            "\nrunning 1 test\ntest tests::x - should panic ... a\nFAILED\n\nfailures:\n\n\
             ---- tests::x stdout ----\nnote: {note}\n\nfailures:\n    tests::x\n{FAILED_SUMMARY}"
        );
        let body = &raw.as_bytes()[b"\nrunning 1 test\ntest tests::x - should panic ... ".len()..];
        assert_eq!(test_stdout("tests::x", raw.as_bytes(), Some(101)), body);
    }

    #[test]
    fn what_a_child_prints_after_the_summary_is_its_own() {
        let raw = b"\nrunning 1 test\ntest tests::x ... in the test\nok\n\n\
            test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 9 filtered out; \
            finished in 0.00s\n\nat exit\n";
        assert_eq!(
            test_stdout("tests::x", raw, Some(0)),
            b"in the test\nat exit\n"
        );
    }

    /// What [`a_child_s_exit_time_print_is_kept`] runs as its child.
    #[cfg(unix)]
    #[test]
    fn prints_at_exit_as_a_child() {
        extern "C" fn at_exit() {
            let line = b"at exit\n";
            // SAFETY: a valid buffer of `line.len()` bytes.
            unsafe { libc::write(1, line.as_ptr().cast(), line.len()) };
        }
        if is_child() {
            println!("in the test");
            // SAFETY: `at_exit` is an `extern "C" fn()` that only writes.
            assert_eq!(unsafe { libc::atexit(at_exit) }, 0);
        }
    }

    #[cfg(unix)]
    #[test]
    fn a_child_s_exit_time_print_is_kept() {
        let out = Child::new("tests::prints_at_exit_as_a_child").output();
        assert!(out.status.success(), "{out:?}");
        assert_eq!(
            String::from_utf8_lossy(&out.stdout),
            "in the test\nat exit\n"
        );
    }

    #[test]
    fn a_streamed_child_s_first_line_is_what_its_test_wrote() {
        use std::io::BufRead;

        if is_child() {
            println!("first line");
            return;
        }
        let mut running = Child::of_this_test().spawn();
        let first = std::io::BufReader::new(running.stdout()).lines().next();
        assert_eq!(first.unwrap().unwrap(), "first line");
        running.wait_with_output();
    }

    #[test]
    #[cfg(target_os = "linux")]
    fn what_a_process_started_ends_with_it() {
        use std::io::{BufRead, Read};

        if is_child() {
            let script = "(trap '' TERM HUP; echo started; sleep 60; echo stayed) & wait";
            let mut shell = Command::new("/bin/sh");
            shell.args(["-c", script]).status().unwrap();
            return;
        }
        let mut running = Child::of_this_test().spawn();
        let mut stdout = std::io::BufReader::new(running.stdout());
        let mut said = String::new();
        stdout.read_line(&mut said).unwrap();
        assert_eq!(said, "started\n");
        running.process().kill().unwrap();
        // To the end of the last process that has it open.
        stdout.read_to_string(&mut said).unwrap();
        assert_eq!(said, "started\n");
    }

    #[test]
    #[should_panic(expected = "without the mark is_child leaves in the child")]
    fn the_output_of_a_child_that_ran_no_test_is_refused() {
        let _ = Child::new("tests::no_such_test").output();
    }

    /// What [`a_child_that_did_not_say_it_is_one_is_refused`] runs: a test
    /// that passes without calling [`is_child`].
    #[test]
    fn passes_without_saying_it_is_a_child() {}

    #[test]
    #[should_panic(expected = "without the mark is_child leaves in the child")]
    fn a_child_that_did_not_say_it_is_one_is_refused() {
        let _ = Child::new("tests::passes_without_saying_it_is_a_child").output();
    }

    /// What [`an_unwaited_child_is_killed_and_reaped`] runs as its child:
    /// it waits for its stdin to close, which only its parent's end closes.
    #[test]
    fn waits_on_its_stdin_as_a_child() {
        if is_child() {
            println!("waiting");
            std::io::Read::read_to_end(&mut std::io::stdin(), &mut Vec::new()).unwrap();
        }
    }

    #[cfg(unix)]
    #[test]
    fn an_unwaited_child_is_killed_and_reaped() {
        use std::io::BufRead;

        let mut child = Child::new("tests::waits_on_its_stdin_as_a_child");
        child.command().stdin(Stdio::piped());
        let mut running = child.spawn();
        let pid = running.process().id() as libc::pid_t;
        let stdout = running.process().stdout.take().unwrap();
        let waiting = std::io::BufReader::new(stdout)
            .lines()
            .map_while(Result::ok)
            .any(|line| line.contains("waiting"));
        assert!(waiting, "the child never said it was waiting");
        drop(running);
        // SAFETY: signal 0 only asks whether `pid` exists.
        assert_eq!(unsafe { libc::kill(pid, 0) }, -1, "{pid} was left behind");
    }

    #[test]
    #[should_panic(expected = "killed unwaited")]
    fn an_unwaited_child_that_ran_no_test_is_refused() {
        drop(Child::new("tests::no_such_test").spawn());
    }

    #[test]
    fn a_spawned_child_reads_what_its_test_writes() {
        if is_child() {
            let mut line = String::new();
            std::io::stdin().read_line(&mut line).unwrap();
            print!("read {line}");
            return;
        }
        let mut child = Child::of_this_test();
        child.command().stdin(Stdio::piped());
        let mut running = child.spawn();
        let mut stdin = running.process().stdin.take().unwrap();
        std::io::Write::write_all(&mut stdin, b"a line\n").unwrap();
        drop(stdin);
        let out = running.wait_with_output();
        assert!(out.status.success(), "{out:?}");
        assert_eq!(String::from_utf8_lossy(&out.stdout), "read a line\n");
    }
}

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { install_loopback_env() }
    #[cfg(target_os = "linux")]
    unsafe {
        end_what_this_process_starts()
    }
}
