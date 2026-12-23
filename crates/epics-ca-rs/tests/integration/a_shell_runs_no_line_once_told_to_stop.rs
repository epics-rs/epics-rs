//! A signal kills C's IOC, so no line of its script or prompt runs after it.
//! Ours stops its servers and runs its exit callbacks first, and in that time
//! the shell must take no further line either.
#![cfg(all(target_os = "linux", tokio_backend))]

use crate::softioc_outlives_its_terminal::{Ioc, start_on_a_terminal, terminal};
use crate::softioc_shows_its_warnings::VERSION_AND_ECHO;

use epics_base_rs::server::ioc_app::{IocApplication, IocInitDecision};
use fact_budget::FACT_BUDGET;
use std::fs::File;
use std::io::{Read, Write};
use std::net::TcpStream;
use std::os::fd::AsRawFd;
use std::os::unix::process::ExitStatusExt;
use std::path::{Path, PathBuf};
use std::process::Stdio;
use std::time::Duration;

const SIGNALS: [i32; 2] = [libc::SIGTERM, libc::SIGINT];
const PASTE_ON: &str = "\x1b[?2004h";
const PASTE_OFF: &str = "\x1b[?2004l";
/// What a terminal puts around a paste once [`PASTE_ON`] was written to it.
pub(crate) const PASTED: [&str; 2] = ["\x1b[200~", "\x1b[201~"];
const DIR: &str = "TOLD_TO_STOP_DIR";
const SCRIPT: &str = "TOLD_TO_STOP_SCRIPT";

/// What a script writes and the test looks for.
pub(crate) struct Files(tempfile::TempDir);

impl Files {
    pub(crate) fn new() -> Self {
        let files = Self(tempfile::tempdir().unwrap());
        std::fs::write(files.path("x.db"), "record(ai, \"X\") {}\n").unwrap();
        for fifo in ["begun", "go", "ending", "end"] {
            let path = std::ffi::CString::new(files.name(fifo)).unwrap();
            // SAFETY: a NUL-terminated path.
            assert_eq!(unsafe { libc::mkfifo(path.as_ptr(), 0o600) }, 0);
        }
        files
    }

    pub(crate) fn path(&self, name: &str) -> PathBuf {
        self.0.path().join(name)
    }

    pub(crate) fn name(&self, name: &str) -> String {
        self.path(name).to_str().unwrap().to_owned()
    }

    /// A line under way from the test's open of `begun` to that of `go`: the
    /// shell opens one redirection after the other, and each waits for its
    /// reader.
    pub(crate) fn under_way(&self) -> String {
        let (begun, go) = (self.name("begun"), self.name("go"));
        format!("dbgf X > {begun} 2> {go}")
    }

    fn further(&self) -> String {
        format!("dbgf X > {}", self.name("further"))
    }

    pub(crate) fn open(&self, fifo: &str) -> File {
        let path = self.path(fifo);
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || tx.send(File::open(path)));
        let opened = rx.recv_timeout(FACT_BUDGET);
        opened.unwrap_or_else(|_| panic!("never: {fifo}")).unwrap()
    }

    fn write(&self, name: &str, lines: &[&str]) -> String {
        std::fs::write(self.path(name), lines.join("\n") + "\n").unwrap();
        self.name(name)
    }

    fn assert_not_run_on(&self, case: &str) {
        assert!(!self.path("further").exists(), "{case}: a further line ran");
    }
}

fn dir() -> PathBuf {
    std::env::var_os(DIR).unwrap().into()
}

/// libtest names a test's thread after it.
fn this_test() -> String {
    std::thread::current().name().unwrap().to_owned()
}

fn child(test: &str, files: &Files) -> own_process::Child {
    let mut child = own_process::Child::new(test);
    child
        .command()
        .env(DIR, files.0.path())
        .stdin(Stdio::piped());
    child
}

fn kill(ioc: &mut own_process::Running, sig: i32) {
    // SAFETY: a signal to our own child's pid.
    assert_eq!(unsafe { libc::kill(ioc.process().id() as i32, sig) }, 0);
}

/// An IOC as softioc-rs runs one, whose end the test holds: from its open of
/// `ending`, when every other exit callback has run, to that of `end`.
fn ioc_that_ends_when_let() {
    epics_base_rs::runtime::exit::at_exit("the test", || {
        for fifo in ["ending", "end"] {
            File::create(dir().join(fifo)).unwrap();
        }
    });
    let mut ioc = IocApplication::new()
        .port(0)
        .startup_line(&format!("dbLoadRecords {}", dir().join("x.db").display()))
        .before_ioc_init(|| IocInitDecision::run(true));
    if let Ok(script) = std::env::var(SCRIPT) {
        ioc = ioc.startup_script(&script);
    }
    let workers = tokio::runtime::Runtime::new().unwrap();
    let ended = workers.block_on(epics_ca_rs::server::run_ca_ioc_app(ioc));
    unreachable!("the signal ends it: {ended:?}");
}

/// Give a shell that is not held the time to run on, then let the IOC end.
fn let_end(files: &Files, ioc: &mut own_process::Running, case: &str) {
    // absence-window: a shell that is held shows nothing to wait for.
    std::thread::sleep(Duration::from_millis(300));
    assert_eq!(ioc.process().try_wait().unwrap(), None, "{case}");
    files.open("end");
}

fn signal(ioc: &Ioc, signal: i32) {
    // SAFETY: the pid is of a child that has not been waited for.
    assert_eq!(unsafe { libc::kill(ioc.process.id() as i32, signal) }, 0);
}

pub(crate) fn until(what: &str, mut holds: impl FnMut() -> bool) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    while !holds() {
        assert!(std::time::Instant::now() < deadline, "never: {what}");
        std::thread::sleep(Duration::from_millis(5));
    }
}

fn ended(mut ioc: own_process::Running) -> std::process::ExitStatus {
    until("it ends", || ioc.process().try_wait().unwrap().is_some());
    ioc.wait_with_output().status
}

/// A drain closes a new circuit that a server would answer.
fn drains(ioc: &Ioc) {
    until("it drains", || {
        let mut circuit = TcpStream::connect(("127.0.0.1", ioc.port)).unwrap();
        circuit.set_read_timeout(Some(FACT_BUDGET)).unwrap();
        // Refused as well when the server has closed it already.
        let _ = circuit.write_all(&VERSION_AND_ECHO);
        !matches!(circuit.read(&mut [0; 16]), Ok(1..))
    });
}

/// softioc-rs reading `stdin`, once a line of `files` is under way.
fn softioc(files: &Files, args: &[String], stdin: Stdio, drain: Option<&str>) -> (Ioc, File) {
    let mut command = own_process::command(env!("CARGO_BIN_EXE_softioc-rs"));
    let repeater = named_port::HeldPort::udp();
    command.env("EPICS_CA_REPEATER_PORT", repeater.port.to_string());
    if let Some(grace) = drain {
        command.env("EPICS_CAS_DRAIN_GRACE_SECS", grace);
    }
    command.args(["--port", "0", "-d", &files.name("x.db")]);
    let err = File::create(files.path("stderr")).unwrap();
    command.args(args).stdin(stdin).stderr(err);
    let process = command.spawn().unwrap();
    let mut ioc = Ioc::new(process, repeater);
    let begun = files.open("begun");
    until("it says its port", || {
        let err = std::fs::read_to_string(files.path("stderr")).unwrap();
        let port = err.split_once("TCP on port ").map(|(_, port)| port);
        let port = port.and_then(|port| port.split_once(','));
        port.inspect(|port| ioc.port = port.0.parse().unwrap())
            .is_some()
    });
    (ioc, begun)
}

/// Let the line under way end, as it does without a signal.
fn end_the_line(files: &Files, mut begun: File, case: &str) {
    let _go = files.open("go");
    let mut wrote = String::new();
    begun.read_to_string(&mut wrote).unwrap();
    assert!(wrote.starts_with("DBF_DOUBLE:"), "{case}: {wrote:?}");
}

/// The IOC of `test` told to stop by `sig` in the line that is under way.
fn check(
    test: &str,
    case: &str,
    sig: i32,
    script: Option<&dyn Fn(&Files) -> String>,
    cmds: &[&str],
) {
    let case = format!("{case}, signal {sig}");
    let files = Files::new();
    let mut child = child(test, &files);
    if let Some(script) = script {
        child.command().env(SCRIPT, script(&files));
    }
    let (under_way, further) = (files.under_way(), files.further());
    let cmds: Vec<_> = cmds
        .iter()
        .map(|cmd| match *cmd {
            "under way" => &under_way[..],
            "further" => &further,
            other => other,
        })
        .collect();
    let stdin = File::open(files.write("cmds", &cmds)).unwrap();
    child.command().stdin(stdin);
    let mut ioc = child.spawn();
    let begun = files.open("begun");
    kill(&mut ioc, sig);
    files.open("ending");
    end_the_line(&files, begun, &case);
    let_end(&files, &mut ioc, &case);
    let ended = ended(ioc);
    assert_eq!(ended.signal(), Some(sig), "{case}: {ended:?}");
    files.assert_not_run_on(&case);
}

/// Writes a startup script and names it.
type Script<'a> = &'a (dyn Fn(&Files) -> String + Sync);

fn check_scripts(cases: &[(&str, Script)]) {
    if own_process::is_child() {
        ioc_that_ends_when_let();
    }
    let test = &this_test();
    std::thread::scope(|all| {
        for (case, script) in cases {
            for sig in SIGNALS {
                all.spawn(move || check(test, case, sig, Some(script), &["further"]));
            }
        }
    });
}

#[test]
fn of_a_script() {
    check_scripts(&[
        ("st.cmd", &|files| {
            files.write("st.cmd", &["iocInit", &files.under_way(), &files.further()])
        }),
        ("an included script", &|files| {
            let inner = files.write("inner", &[&files.under_way(), &files.further()]);
            files.write(
                "st.cmd",
                &["iocInit", &format!("< {inner}"), &files.further()],
            )
        }),
        ("the end of an included script", &|files| {
            let inner = files.write("inner", &[&files.under_way()]);
            files.write(
                "st.cmd",
                &["iocInit", &format!("< {inner}"), &files.further()],
            )
        }),
        ("iocshLoad", &|files| {
            let inner = files.write("inner", &[&files.under_way(), &files.further()]);
            let load = format!("iocshLoad {inner}");
            files.write("st.cmd", &["iocInit", &load, &files.further()])
        }),
    ]);
}

/// SIGINT is the command's: `system_leaves_the_keys_to_its_command`.
#[test]
fn of_a_script_that_waits_for_a_command() {
    if own_process::is_child() {
        ioc_that_ends_when_let();
    }
    let script = |files: &Files| {
        let [begun, go] = ["begun", "go"].map(|fifo| files.name(fifo));
        let command = format!("system \"echo DBF_DOUBLE: > {begun}; : > {go}\"");
        files.write("st.cmd", &["iocInit", &command, &files.further()])
    };
    let test = &this_test();
    check(test, "system", libc::SIGTERM, Some(&script), &["further"]);
}

#[test]
fn of_what_was_queued_for_after_ioc_running() {
    fn queued(files: &Files) -> [String; 2] {
        [files.under_way(), files.further()].map(|line| format!("afterIocRunning \"{line}\""))
    }
    check_scripts(&[
        ("a script's iocInit", &|files| {
            let [under_way, further] = queued(files);
            files.write("st.cmd", &[&under_way, &further, "iocInit"])
        }),
        ("the line after a script's iocInit", &|files| {
            let [under_way, _] = queued(files);
            files.write("st.cmd", &[&under_way, "iocInit", &files.further()])
        }),
        ("the iocInit after a script", &|files| {
            let [under_way, further] = queued(files);
            files.write("st.cmd", &[&under_way, &further])
        }),
    ]);
}

/// `softioc-rs < cmds`.
#[test]
fn of_its_standard_input() {
    if own_process::is_child() {
        ioc_that_ends_when_let();
    }
    let test = &this_test();
    std::thread::scope(|all| {
        for sig in SIGNALS {
            all.spawn(move || check(test, "cmds", sig, None, &["under way", "further"]));
            all.spawn(move || check(test, "the end of cmds", sig, None, &["under way"]));
        }
    });
}

/// A drain serves on for its clients, and the script waits it out.
#[test]
fn while_it_drains_and_a_second_signal_ends_it_at_once() {
    let files = Files::new();
    let lines = ["iocInit", &files.under_way(), &files.further()];
    let args = [files.write("st.cmd", &lines)];
    let (mut ioc, begun) = softioc(&files, &args, Stdio::piped(), Some("86400"));
    signal(&ioc, libc::SIGTERM);
    drains(&ioc);
    end_the_line(&files, begun, "a drain");
    // absence-window: a shell that is held shows nothing to wait for.
    assert_eq!(ioc.ended(Duration::from_millis(300)), None);
    signal(&ioc, libc::SIGINT);
    let ended = ioc.ended(FACT_BUDGET).expect("the drain goes on");
    assert_eq!(ended.signal(), Some(libc::SIGINT), "{ended:?}");
    files.assert_not_run_on("a drain");
}

/// Not told to stop, a script and a prompt end as before: `exit` ends the
/// script, which goes on to the prompt, and the end of input the IOC.
#[test]
fn but_exit_ends_the_script_that_says_it() {
    let files = Files::new();
    let lines = ["iocInit", &files.under_way(), "exit", &files.further()];
    let args = [files.write("st.cmd", &lines)];
    let prompt = format!("dbgf X > {}", files.name("prompt"));
    let stdin = File::open(files.write("cmds", &[&prompt])).unwrap();
    let (mut ioc, begun) = softioc(&files, &args, stdin.into(), None);
    end_the_line(&files, begun, "exit");
    let ended = ioc.ended(FACT_BUDGET).expect("it runs on at end of input");
    assert_eq!(ended.code(), Some(0), "{ended:?}");
    files.assert_not_run_on("exit");
    assert!(files.path("prompt").exists(), "no prompt after the script");
}

fn mode(terminal: &File) -> [libc::tcflag_t; 4] {
    let mut mode = std::mem::MaybeUninit::<libc::termios>::uninit();
    // SAFETY: tcgetattr fills `mode` when it returns 0.
    let mode = unsafe {
        assert_eq!(libc::tcgetattr(terminal.as_raw_fd(), mode.as_mut_ptr()), 0);
        mode.assume_init()
    };
    [mode.c_iflag, mode.c_oflag, mode.c_cflag, mode.c_lflag]
}

/// Read on until what was read holds `parts`, one after the other.
pub(crate) fn read_until(from: &mut impl Read, parts: &[&str]) {
    let mut read = Vec::new();
    let holds = |read: &[u8]| {
        let text = String::from_utf8_lossy(read);
        let mut rest = Some(&*text);
        for part in parts {
            rest = rest.and_then(|rest| Some(rest.split_once(part)?.1));
        }
        rest.is_some()
    };
    while !holds(&read) {
        let mut some = [0; 4096];
        let n = from.read(&mut some).unwrap();
        assert_ne!(n, 0, "{:?}", String::from_utf8_lossy(&read));
        read.extend_from_slice(&some[..n]);
    }
}

pub(crate) fn prompt_reads(terminal: &File) {
    until("the prompt reads", || mode(terminal)[3] & libc::ICANON == 0);
}

fn half_typed(terminal: &mut File, line: &str) {
    prompt_reads(terminal);
    terminal.write_all(line.as_bytes()).unwrap();
    read_until(terminal, &[line]);
}

/// The pty reports EIO once nothing holds its other end.
fn assert_given_back(case: &str, mut terminal: File) {
    let mut rest = Vec::new();
    let _ = terminal.read_to_end(&mut rest);
    let fresh = mode(&self::terminal().0);
    assert_eq!(mode(&terminal), fresh, "{case}: the terminal stays raw");
    let rest = String::from_utf8_lossy(&rest);
    assert!(rest.contains(PASTE_OFF), "{case}: {rest:?}");
}

/// The line stays unrun whether or not Enter is typed while the IOC ends, and
/// the terminal is as it was found.
#[test]
fn half_typed_at_the_prompt() {
    if own_process::is_child() {
        ioc_that_ends_when_let();
    }
    let test = &this_test();
    std::thread::scope(|all| {
        for sig in SIGNALS {
            for enter in [true, false] {
                all.spawn(move || {
                    let case = format!("signal {sig}, Enter: {enter}");
                    let files = Files::new();
                    let (mut terminal, slave) = terminal();
                    let mut child = child(test, &files);
                    let stream = || slave.try_clone().unwrap();
                    let command = child.command().env("TERM", "xterm");
                    command.stdin(stream()).stdout(stream()).stderr(slave);
                    let mut ioc = child.spawn();
                    half_typed(&mut terminal, &files.further());
                    kill(&mut ioc, sig);
                    files.open("ending");
                    if enter {
                        terminal.write_all(b"\r").unwrap();
                    }
                    let_end(&files, &mut ioc, &case);
                    assert_given_back(&case, terminal);
                    let ended = ended(ioc);
                    assert_eq!(ended.signal(), Some(sig), "{case}: {ended:?}");
                    files.assert_not_run_on(&case);
                });
            }
        }
    });
}

/// The line after the one under way was typed, or pasted, with it.
#[test]
fn typed_ahead_at_the_prompt() {
    if own_process::is_child() {
        ioc_that_ends_when_let();
    }
    let test = &this_test();
    std::thread::scope(|all| {
        for sig in SIGNALS {
            for [start, end] in [["", ""], PASTED] {
                all.spawn(move || {
                    let case = format!("signal {sig}, {start:?}");
                    let files = Files::new();
                    let (mut terminal, slave) = terminal();
                    let mut child = child(test, &files);
                    let stream = || slave.try_clone().unwrap();
                    let command = child.command().env("TERM", "xterm");
                    command.stdin(stream()).stdout(stream()).stderr(slave);
                    let mut ioc = child.spawn();
                    prompt_reads(&terminal);
                    let lines = [files.under_way(), files.further()].join("\r");
                    write!(terminal, "{start}{lines}{end}\r").unwrap();
                    let begun = files.open("begun");
                    kill(&mut ioc, sig);
                    files.open("ending");
                    end_the_line(&files, begun, &case);
                    let_end(&files, &mut ioc, &case);
                    let ended = ended(ioc);
                    assert_eq!(ended.signal(), Some(sig), "{case}: {ended:?}");
                    files.assert_not_run_on(&case);
                });
            }
        }
    });
}

#[test]
fn half_typed_before_any_ioc_init() {
    for sig in SIGNALS {
        let files = Files::new();
        let (mut ioc, mut terminal) = start_on_a_terminal(&[]);
        half_typed(&mut terminal, &files.further());
        signal(&ioc, sig);
        assert_given_back(&format!("signal {sig}"), terminal);
        let ended = ioc.ended(FACT_BUDGET).expect("it outlives the signal");
        assert_eq!(ended.signal(), Some(sig), "{ended:?}");
        files.assert_not_run_on("no iocInit");
    }
}

mod of_its_own {
    use super::*;

    use epics_base_rs::runtime::task::BlockingBridge;
    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::server::iocsh::IocShell;
    use epics_base_rs::server::shutdown_signal::{ShutdownSignal, recv};
    use std::sync::Arc;

    fn child(test: &str, files: &Files) -> own_process::Child {
        let test = format!("a_shell_runs_no_line_once_told_to_stop::of_its_own::{test}");
        super::child(&test, files)
    }

    /// The prompt of a shell the program opens by itself.
    fn prompt() -> epics_base_rs::runtime::sync::oneshot::Receiver<Result<(), String>> {
        let bridge = BlockingBridge::capture();
        epics_base_rs::runtime::task::run_on_main_thread(move || {
            IocShell::new(Arc::new(PvDatabase::new()), bridge).run_main_prompt()
        })
        .unwrap()
    }

    /// A script an exit callback runs is not the IOC's startup.
    #[epics_base_rs::epics_test]
    async fn an_exit_callback_runs_its_whole_script() {
        const TEST: &str = "an_exit_callback_runs_its_whole_script";
        if own_process::is_child() {
            let bridge = BlockingBridge::capture();
            epics_base_rs::runtime::exit::at_exit("a script", move || {
                let shell = IocShell::new(Arc::new(PvDatabase::new()), bridge);
                let script = dir().join("at_exit");
                shell.execute_script(script.to_str().unwrap()).unwrap();
            });
            let script = dir().join("st.cmd");
            let ioc = IocApplication::new()
                .port(0)
                .startup_script(script.to_str().unwrap());
            epics_ca_rs::server::run_ca_ioc_app(ioc).await.unwrap();
            unreachable!("the IOC never stops");
        }
        let files = Files::new();
        let load = format!("dbLoadRecords {}", files.name("x.db"));
        let lines = [&load, "iocInit", &files.under_way(), &files.further()];
        files.write("st.cmd", &lines);
        let [one, two] = ["one", "two"].map(|to| format!("epicsEnvShow HOME > {}", files.name(to)));
        files.write("at_exit", &[&one, &two]);
        let mut ioc = child(TEST, &files).spawn();
        let _begun = files.open("begun");
        kill(&mut ioc, libc::SIGTERM);
        // The line under way is never let go: nothing waits for it.
        let ended = ioc.wait_with_output().status;
        assert_eq!(ended.signal(), Some(libc::SIGTERM), "{ended:?}");
        for ran in ["one", "two"] {
            assert!(files.path(ran).exists(), "the callback's line {ran}");
        }
        files.assert_not_run_on("an exit callback");
    }

    /// The build that a typed `iocInit` is in when the signal comes may go on
    /// as long as the exit callbacks take, but no server starts after it.
    #[test]
    fn a_build_under_way_at_the_prompt_starts_no_runner() {
        const TEST: &str = "a_build_under_way_at_the_prompt_starts_no_runner";
        if own_process::is_child() {
            struct LeavesA(&'static str);
            impl Drop for LeavesA {
                fn drop(&mut self) {
                    std::fs::write(dir().join(self.0), "").unwrap();
                }
            }
            epics_base_rs::runtime::exit::at_exit("a slow end", || {
                let _go = File::open(dir().join("go")).unwrap();
                until("the runner has started or been given up", || {
                    ["started", "given up"].map(|f| dir().join(f).exists()) != [false, false]
                });
            });
            let script = dir().join("st.cmd");
            let ioc = IocApplication::new()
                .startup_script(script.to_str().unwrap())
                .register_after_init_database(|_| async {
                    for fifo in ["begun", "go"] {
                        File::create(dir().join(fifo)).unwrap();
                    }
                });
            let given_up = LeavesA("given up");
            let runner = move |_| {
                std::fs::write(dir().join("started"), "").unwrap();
                async move {
                    let _given_up = given_up;
                    std::future::pending().await
                }
            };
            let workers = tokio::runtime::Runtime::new().unwrap();
            workers.block_on(ioc.run(runner)).unwrap();
            unreachable!("nothing ends the prompt");
        }
        for sig in SIGNALS {
            let files = Files::new();
            files.write("st.cmd", &["# no iocInit"]);
            let mut ioc = child(TEST, &files).spawn();
            let mut stdin = ioc.process().stdin.take().unwrap();
            stdin.write_all(b"iocInit\n").unwrap();
            let _begun = files.open("begun");
            kill(&mut ioc, sig);
            let ended = ioc.wait_with_output().status;
            assert_eq!(ended.signal(), Some(sig), "{ended:?}");
            let started = files.path("started").exists();
            assert!(!started, "signal {sig}: the runner started");
            assert!(files.path("given up").exists(), "signal {sig}");
        }
    }

    /// A runner may open its sockets in the call itself, and wait there.
    #[test]
    fn a_runner_still_in_its_call_keeps_no_signal() {
        const TEST: &str = "a_runner_still_in_its_call_keeps_no_signal";
        if own_process::is_child() {
            epics_base_rs::runtime::exit::at_exit("a callback", || {
                std::fs::write(dir().join("called back"), "").unwrap()
            });
            let script = dir().join("st.cmd");
            let ioc = IocApplication::new().startup_script(script.to_str().unwrap());
            let runner = |_| {
                File::create(dir().join("begun")).unwrap();
                File::create(dir().join("go")).unwrap();
                std::future::pending()
            };
            let workers = tokio::runtime::Runtime::new().unwrap();
            workers.block_on(ioc.run(runner)).unwrap();
            unreachable!("the runner's call does not return");
        }
        for (script, typed) in [("iocInit", ""), ("# no iocInit", "iocInit\n")] {
            for sig in SIGNALS {
                let files = Files::new();
                files.write("st.cmd", &[script]);
                let mut ioc = child(TEST, &files).spawn();
                let mut stdin = ioc.process().stdin.take().unwrap();
                stdin.write_all(typed.as_bytes()).unwrap();
                let _begun = files.open("begun");
                kill(&mut ioc, sig);
                until(&format!("signal {sig} ends it, script {script:?}"), || {
                    ioc.process().try_wait().unwrap().is_some()
                });
                let ended = ioc.wait_with_output().status;
                assert_eq!(ended.signal(), Some(sig), "{script}: {ended:?}");
                assert!(files.path("called back").exists(), "{script}: {sig}");
            }
        }
    }

    /// A program that opens a shell by itself answers its signals itself.
    #[epics_base_rs::epics_test]
    async fn a_program_s_shell_runs_on() {
        const TEST: &str = "a_program_s_shell_runs_on";
        if own_process::is_child() {
            let prompt = prompt();
            let told = recv(ShutdownSignal::Interrupt);
            std::fs::write(dir().join("ready"), "").unwrap();
            told.await;
            std::fs::write(dir().join("told"), "").unwrap();
            return prompt.await.unwrap().unwrap();
        }
        let files = Files::new();
        let mut program = child(TEST, &files).spawn();
        until("it is ready", || {
            files.path("ready").exists() && catches_sigint(program.process().id())
        });
        kill(&mut program, libc::SIGINT);
        until("it is told", || files.path("told").exists());
        let mut stdin = program.process().stdin.take().unwrap();
        let further = format!("epicsEnvShow HOME > {}\n", files.name("further"));
        stdin.write_all(further.as_bytes()).unwrap();
        until("its line runs", || files.path("further").exists());
        drop(stdin);
        let ended = program.wait_with_output().status;
        assert_eq!(ended.code(), Some(0), "{ended:?}");
    }

    /// As under `ioc < cmds | head`: C ignores what its prompt cannot write.
    #[epics_base_rs::epics_test]
    async fn a_piped_shell_reads_on_once_its_stdout_is_gone() {
        const TEST: &str = "a_piped_shell_reads_on_once_its_stdout_is_gone";
        if own_process::is_child() {
            prompt().await.unwrap().unwrap();
            epics_base_rs::runtime::exit::exit(0)
        }
        let files = Files::new();
        let mut program = child(TEST, &files).spawn();
        let mut out = program.stdout();
        read_until(&mut out, &["epics> "]);
        drop(out);
        let mut stdin = program.process().stdin.take().unwrap();
        // More prompts than std's stdout buffers before it says they fail.
        stdin.write_all("#\n".repeat(1000).as_bytes()).unwrap();
        writeln!(stdin, "epicsEnvShow HOME > {}", files.name("further")).unwrap();
        drop(stdin);
        let ended = program.wait_with_output().status;
        assert_eq!(ended.code(), Some(0), "{ended:?}");
        assert!(files.path("further").exists(), "its last line");
    }

    /// The same for `ioc st.cmd | head` typed at a terminal, from the next line
    /// end on, as its error says.
    #[epics_base_rs::epics_test]
    async fn a_shell_at_a_terminal_reads_on_once_its_stdout_is_gone() {
        const TEST: &str = "a_shell_at_a_terminal_reads_on_once_its_stdout_is_gone";
        if own_process::is_child() {
            prompt().await.unwrap().unwrap();
            epics_base_rs::runtime::exit::exit(0)
        }
        let files = Files::new();
        let (mut terminal, slave) = terminal();
        let fresh = mode(&terminal);
        let mut child = child(TEST, &files);
        child.command().stdin(slave).env("TERM", "xterm");
        let mut program = child.spawn();
        let mut out = program.stdout();
        read_until(&mut out, &[PASTE_ON, "epics> "]);
        drop(out);
        terminal.write_all(b"\r").unwrap();
        until("the editor gives up", || mode(&terminal) == fresh);
        let further = format!("\nepicsEnvShow HOME > {}\n\x04", files.name("further"));
        terminal.write_all(further.as_bytes()).unwrap();
        let ended = program.wait_with_output().status;
        assert_eq!(ended.code(), Some(0), "{ended:?}");
        assert!(files.path("further").exists(), "the line after it");
    }

    /// `#dbpf X 1` must not put 1 because the editor kept the `#`.
    #[epics_base_rs::epics_test]
    async fn what_is_left_of_a_line_the_editor_lost_is_not_run() {
        const TEST: &str = "what_is_left_of_a_line_the_editor_lost_is_not_run";
        if own_process::is_child() {
            prompt().await.unwrap().unwrap();
            epics_base_rs::runtime::exit::exit(0)
        }
        for (begun, edits_on) in [(&b"#"[..], false), (b"# 5 \xb5", true)] {
            let files = Files::new();
            let (mut terminal, slave) = terminal();
            let fresh = mode(&terminal);
            let mut child = child(TEST, &files);
            child.command().stdin(slave).env("TERM", "xterm");
            let mut program = child.spawn();
            let mut out = Some(program.stdout());
            // With the last thing the editor writes before it reads.
            read_until(out.as_mut().unwrap(), &[PASTE_ON, "epics> ", "\x1b[?2026l"]);
            if !edits_on {
                out = None;
            }
            terminal.write_all(begun).unwrap();
            match &mut out {
                Some(out) => read_until(out, &[PASTE_ON, "epics> "]),
                None => until("the editor gives up", || mode(&terminal) == fresh),
            }
            // One line for each prompt: the editor drops what it read past one.
            for to in ["rest", "further"].map(|to| files.name(to)) {
                let line = format!("epicsEnvShow HOME > {to}\r");
                terminal.write_all(line.as_bytes()).unwrap();
                if let Some(out) = &mut out {
                    read_until(out, &[PASTE_ON, "epics> "]);
                }
            }
            terminal.write_all(b"exit\r").unwrap();
            let ended = program.wait_with_output().status;
            assert_eq!(ended.code(), Some(0), "{ended:?}");
            assert!(!files.path("rest").exists(), "the rest of the line ran");
            assert!(files.path("further").exists(), "the line after it");
        }
    }

    /// The same when it fails between two lines of a paste that the terminal
    /// did not mark, for it had read on into the second.
    #[epics_base_rs::epics_test]
    async fn what_is_left_of_a_paste_the_editor_lost_is_not_run() {
        const TEST: &str = "what_is_left_of_a_paste_the_editor_lost_is_not_run";
        if own_process::is_child() {
            prompt().await.unwrap().unwrap();
            epics_base_rs::runtime::exit::exit(0)
        }
        let files = Files::new();
        let (mut terminal, slave) = terminal();
        let mut child = child(TEST, &files);
        child.command().stdin(slave).env("TERM", "xterm");
        let mut program = child.spawn();
        let mut out = program.stdout();
        read_until(&mut out, &[PASTE_ON, "epics> ", "\x1b[?2026l"]);
        let [rest, further] =
            ["rest", "further"].map(|to| format!("epicsEnvShow HOME > {}", files.name(to)));
        // The editor reads 1 KiB at once, which ends in the blanks.
        let (under_way, blanks) = (files.under_way(), " ".repeat(2000));
        write!(terminal, "{under_way}\r#{blanks}{rest}\r").unwrap();
        read_until(&mut out, &[&under_way]);
        let _begun = files.open("begun");
        drop(out);
        let _go = files.open("go");
        write!(terminal, "\n{further}\nexit\n").unwrap();
        let ended = program.wait_with_output().status;
        assert_eq!(ended.code(), Some(0), "{ended:?}");
        assert!(!files.path("rest").exists(), "the rest of the line ran");
        assert!(files.path("further").exists(), "the line after it");
    }

    fn catches_sigint(pid: u32) -> bool {
        let status =
            std::fs::read_to_string(Path::new("/proc").join(pid.to_string()).join("status"));
        let status = status.unwrap();
        let caught = status.lines().find_map(|line| line.strip_prefix("SigCgt:"));
        let caught = u64::from_str_radix(caught.unwrap().trim(), 16).unwrap();
        caught & (1 << (libc::SIGINT - 1)) != 0
    }

    /// As C's `rlExit`, whoever ends the process under the prompt.
    #[epics_base_rs::epics_test]
    async fn an_exit_under_the_prompt_gives_the_terminal_back() {
        const TEST: &str = "an_exit_under_the_prompt_gives_the_terminal_back";
        if own_process::is_child() {
            std::thread::spawn(|| {
                until("the test has seen the prompt", || {
                    dir().join("go on").exists()
                });
                epics_base_rs::runtime::exit::exit(3)
            });
            prompt().await.unwrap().unwrap();
            unreachable!("nothing is typed");
        }
        for (term, raw) in [
            ("xterm", false),
            ("xterm", true),
            ("dumb", false),
            ("dumb", true),
        ] {
            let case = format!("TERM={term}, raw before: {raw}");
            let files = Files::new();
            let (terminal, slave) = terminal();
            if raw {
                make_raw(&terminal);
            }
            let own = mode(&terminal);
            let mut child = child(TEST, &files);
            child.command().stdin(slave).env("TERM", term);
            let mut program = child.spawn();
            // Piped, as under `ioc | tee log`, which writes both sequences to
            // the terminal behind it.
            let mut out = program.stdout();
            let edits = term != "dumb";
            let shown = if edits { PASTE_ON } else { "" };
            read_until(&mut out, &[shown, "epics> "]);
            std::fs::write(files.path("go on"), "").unwrap();
            let mut rest = String::new();
            out.read_to_string(&mut rest).unwrap();
            let ended = program.wait_with_output().status;
            assert_eq!(ended.code(), Some(3), "{case}: {ended:?}");
            assert_eq!(mode(&terminal), own, "{case}: not given back");
            assert_eq!(rest.contains(PASTE_OFF), edits, "{case}: {rest:?}");
        }
    }

    /// No editor reads there, so a line is bytes, as from a pipe.
    #[epics_base_rs::epics_test]
    async fn a_dumb_terminal_s_shell_takes_a_line_that_is_not_utf_8() {
        const TEST: &str = "a_dumb_terminal_s_shell_takes_a_line_that_is_not_utf_8";
        if own_process::is_child() {
            return prompt().await.unwrap().unwrap();
        }
        let files = Files::new();
        let (mut terminal, slave) = terminal();
        let mut child = child(TEST, &files);
        child.command().stdin(slave).env("TERM", "dumb");
        let mut program = child.spawn();
        terminal
            .write_all(b"epicsEnvSet UNIT \xb5m\nepicsEnvShow UNIT\n\x04")
            .unwrap();
        let mut out = Vec::new();
        program.stdout().read_to_end(&mut out).unwrap();
        assert_eq!(program.wait_with_output().status.code(), Some(0));
        let shown = b"UNIT=\xb5m\n";
        let shown = out.windows(shown.len()).any(|out| out == shown);
        assert!(shown, "{:?}", String::from_utf8_lossy(&out));
        assert!(!out.contains(&0x1b), "{:?}", String::from_utf8_lossy(&out));
    }

    /// A terminal whose erase key is DEL hands `^H` on as it is.
    #[epics_base_rs::epics_test]
    async fn a_terminal_read_without_the_editor_erases_at_a_backspace() {
        const TEST: &str = "a_terminal_read_without_the_editor_erases_at_a_backspace";
        if own_process::is_child() {
            return prompt().await.unwrap().unwrap();
        }
        // A character of two bytes, a byte that is none, one too many and the
        // line's last.
        let typed = b"xx\x08\x08\x08epicsEnvSet UNIT m\xc3\xa9\x08\xb5\x08mx\x08\n\
                      epicsEnvShow UNIT\n";
        for (at_a_terminal, shown) in [
            (true, &b"UNIT=mm\n"[..]),
            (false, b"UNIT=m\xc3\xa9\x08\xb5\x08mx\x08\n"),
        ] {
            let files = Files::new();
            let mut child = child(TEST, &files);
            child.command().env("TERM", "dumb");
            let (terminal, mut program);
            if at_a_terminal {
                let slave;
                (terminal, slave) = self::terminal();
                child.command().stdin(slave);
                program = child.spawn();
                (&terminal).write_all(typed).unwrap();
                (&terminal).write_all(b"\x04").unwrap();
            } else {
                child.command().stdin(Stdio::piped());
                program = child.spawn();
                let mut stdin = program.process().stdin.take().unwrap();
                stdin.write_all(&typed[5..]).unwrap();
            }
            let mut out = Vec::new();
            program.stdout().read_to_end(&mut out).unwrap();
            assert_eq!(program.wait_with_output().status.code(), Some(0));
            let found = out.windows(shown.len()).any(|out| out == shown);
            assert!(found, "{:?}", String::from_utf8_lossy(&out));
        }
    }

    fn make_raw(terminal: &File) {
        let mut mode = std::mem::MaybeUninit::<libc::termios>::uninit();
        // SAFETY: tcgetattr fills `mode` when it returns 0.
        unsafe {
            assert_eq!(libc::tcgetattr(terminal.as_raw_fd(), mode.as_mut_ptr()), 0);
            let mut mode = mode.assume_init();
            libc::cfmakeraw(&mut mode);
            assert_eq!(
                libc::tcsetattr(terminal.as_raw_fd(), libc::TCSANOW, &mode),
                0
            );
        }
    }

    /// A program may run the exit callbacks and go on. Its prompt then takes
    /// the terminal again, and `main` returns without another callback.
    #[epics_base_rs::epics_test]
    async fn a_main_that_returns_under_the_prompt_gives_the_terminal_back() {
        const TEST: &str = "a_main_that_returns_under_the_prompt_gives_the_terminal_back";
        if own_process::is_child() {
            let _prompt = prompt();
            until("the test has seen the prompt", || {
                dir().join("go on").exists()
            });
            epics_base_rs::runtime::exit::call_at_exits();
            until("the next prompt reads", || dir().join("return").exists());
            return;
        }
        let files = Files::new();
        let (mut terminal, slave) = terminal();
        let fresh = mode(&terminal);
        let mut child = child(TEST, &files);
        child.command().stdin(slave).env("TERM", "xterm");
        let mut program = child.spawn();
        let mut out = program.stdout();
        read_until(&mut out, &[PASTE_ON, "epics> "]);
        std::fs::write(files.path("go on"), "").unwrap();
        until("it is given back", || mode(&terminal) == fresh);
        terminal.write_all(b"\r").unwrap();
        read_until(&mut out, &[PASTE_ON, "epics> "]);
        std::fs::write(files.path("return"), "").unwrap();
        let mut rest = String::new();
        out.read_to_string(&mut rest).unwrap();
        let ended = program.wait_with_output().status;
        assert_eq!(ended.code(), Some(0), "{ended:?}");
        assert_eq!(mode(&terminal), fresh, "the terminal stays raw");
        assert!(rest.contains(PASTE_OFF), "{rest:?}");
    }

    /// The shell reads on while the exit callbacks run, but takes the terminal
    /// out of its own mode no more.
    #[epics_base_rs::epics_test]
    async fn a_line_typed_during_an_exit_leaves_the_terminal_given_back() {
        const TEST: &str = "a_line_typed_during_an_exit_leaves_the_terminal_given_back";
        if own_process::is_child() {
            // Older than the terminal's callback, so it runs after that.
            epics_base_rs::runtime::exit::at_exit("a slow end", || {
                until("the test is done", || dir().join("done").exists())
            });
            std::thread::spawn(|| {
                until("the test has seen the prompt", || {
                    dir().join("go on").exists()
                });
                epics_base_rs::runtime::exit::exit(3)
            });
            prompt().await.unwrap().unwrap();
            unreachable!("the shell is not told to exit");
        }
        let files = Files::new();
        let (mut terminal, slave) = terminal();
        let fresh = mode(&terminal);
        let mut child = child(TEST, &files);
        child.command().stdin(slave).env("SHOWN", "by the line");
        let mut program = child.spawn();
        until("the prompt reads", || mode(&terminal) != fresh);
        std::fs::write(files.path("go on"), "").unwrap();
        until("it is given back", || mode(&terminal) == fresh);
        // The first line ends the editor's read, the second is not UTF-8.
        let lines = b"# done\r# 5 \xb5m\repicsEnvShow SHOWN\r";
        terminal.write_all(lines).unwrap();
        read_until(&mut program.stdout(), &["SHOWN=by the line", "epics> "]);
        assert_eq!(mode(&terminal), fresh, "the next read takes it");
        std::fs::write(files.path("done"), "").unwrap();
        let ended = program.wait_with_output().status;
        assert_eq!(ended.code(), Some(3), "{ended:?}");
    }
}
