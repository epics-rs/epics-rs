//! An IOC told to stop by SIGTERM or SIGINT ends killed by that signal, as
//! C softIoc does (status 143 / 130 to a shell), after the exit callbacks
//! have run.
//!
//! The exit callbacks are the port's: C installs no handler and runs none.
//! A reactor-free build installs no handler either, so there the signal's
//! default action ends the process with no callbacks, which is C exactly.
//!
//! Linux only: whether the child has a handler yet is read from
//! `/proc/<pid>/status`.
#![cfg(target_os = "linux")]

use std::io::{BufRead, BufReader, Write};
use std::os::unix::process::ExitStatusExt;
use std::process::{ExitStatus, Stdio};
use std::time::{Duration, Instant};

use epics_base_rs::server::ioc_app::IocApplication;

const READY: &str = "iocRun: All initialization complete";
const AT_EXIT: &str = "ioc-signal-exit: at exit";

/// The child IOC, killed when dropped so a failed assertion does not leave
/// it running. `running` is taken once the child has ended.
struct Ioc {
    pid: u32,
    running: Option<own_process::Running>,
}

impl Ioc {
    fn of(child: own_process::Child) -> Self {
        let mut running = child.spawn();
        Ioc {
            pid: running.process().id(),
            running: Some(running),
        }
    }

    fn process(&mut self) -> &mut std::process::Child {
        self.running.as_mut().expect("the child IOC runs").process()
    }
}

impl Drop for Ioc {
    fn drop(&mut self) {
        if let Some(running) = &mut self.running {
            let _ = running.process().kill();
            let _ = running.process().wait();
        }
    }
}

/// This test run again as a child IOC. `ignore` names a signal the child
/// starts with at `SIG_IGN`, as a background job starts with SIGINT.
fn spawn_child(test: &str, ignore: Option<i32>) -> Ioc {
    let mut child = own_process::Child::new(test);
    // Held open: at EOF the shell ends and the IOC exits, as C's does.
    let cmd = child.command().stdin(Stdio::piped());
    if let Some(sig) = ignore {
        use std::os::unix::process::CommandExt;
        // SAFETY: `signal` is async-signal-safe.
        unsafe {
            cmd.pre_exec(move || {
                libc::signal(sig, libc::SIG_IGN);
                Ok(())
            });
        }
    }
    Ioc::of(child)
}

/// The child's stdout and stderr lines after the first that has `wanted`.
fn wait_line(child: &mut Ioc, wanted: &str) -> std::sync::mpsc::Receiver<String> {
    let rx = lines(child);
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    loop {
        let line = rx
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))
            .unwrap_or_else(|e| panic!("the child IOC never said {wanted:?}: {e}"));
        if line.contains(wanted) {
            return rx;
        }
    }
}

fn lines(child: &mut Ioc) -> std::sync::mpsc::Receiver<String> {
    let (tx, rx) = std::sync::mpsc::channel();
    fn forward(out: impl std::io::Read + Send + 'static, tx: std::sync::mpsc::Sender<String>) {
        std::thread::spawn(move || {
            for line in BufReader::new(out).lines().map_while(Result::ok) {
                let _ = tx.send(line);
            }
        });
    }
    forward(child.process().stdout.take().unwrap(), tx.clone());
    forward(child.process().stderr.take().unwrap(), tx);
    rx
}

/// Its lines once iocInit is done.
fn wait_ready(child: &mut Ioc) -> std::sync::mpsc::Receiver<String> {
    wait_line(child, READY)
}

/// `sig`'s bit in the child's `field` line (`SigCgt`, `SigIgn`).
fn sig_bit(child: &Ioc, field: &str, sig: i32) -> bool {
    let status = std::fs::read_to_string(format!("/proc/{}/status", child.pid)).unwrap();
    let mask = status
        .lines()
        .find_map(|l| l.strip_prefix(field)?.strip_prefix(':'))
        .unwrap();
    u64::from_str_radix(mask.trim(), 16).unwrap() & (1 << (sig - 1)) != 0
}

/// Wait until the child catches `sig`: the handler is installed when the
/// post-init wait first polls, after iocInit has reported.
fn wait_caught(child: &Ioc, sig: i32) {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !sig_bit(child, "SigCgt", sig) {
        assert!(Instant::now() < deadline, "the child never caught {sig}");
        std::thread::sleep(Duration::from_millis(10));
    }
}

fn kill(child: &Ioc, sig: i32) {
    // SAFETY: a signal to our own child's pid.
    assert_eq!(unsafe { libc::kill(child.pid as i32, sig) }, 0);
}

/// The child's status if it ends within `within`.
fn ended(child: &mut Ioc, within: Duration) -> Option<ExitStatus> {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(within);
    while Instant::now() < deadline {
        if child.process().try_wait().unwrap().is_some() {
            let running = child.running.take().expect("the child IOC runs");
            return Some(running.wait_with_output().status);
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    None
}

/// The child: an IOC whose server never stops, with one exit callback.
async fn child_ioc() {
    epics_base_rs::runtime::exit::at_exit("ioc_signal_exit", || println!("{AT_EXIT}"));
    IocApplication::new()
        .port(0)
        .run(|_config| async move {
            // As a server's `rsrv_run` would: iocInit waits for it.
            epics_base_rs::server::db_server::announce_serving("probe");
            // Waits on a waker someone holds, as a server's socket does; the
            // exec backend cancels a task nothing can wake.
            let (keep, never) = epics_base_rs::runtime::sync::oneshot::channel::<()>();
            std::mem::forget(keep);
            let _ = never.await;
            Ok(())
        })
        .await
        .unwrap();
    unreachable!("the runner never returns");
}

/// Stop a child IOC with `sig` and check it ends killed by it.
fn stopped_by(test: &str, sig: i32) {
    let mut child = spawn_child(test, None);
    let rx = wait_ready(&mut child);
    if cfg!(tokio_backend) {
        wait_caught(&child, sig);
    }
    kill(&child, sig);
    let st = ended(&mut child, fact_budget::FACT_BUDGET).expect("the IOC outlived the signal");
    assert_eq!(st.signal(), Some(sig), "{st:?}");
    // Both readers of the ended child stop at its EOF, and with them `rx`.
    let ran = rx.iter().any(|l| l.contains(AT_EXIT));
    assert_eq!(ran, cfg!(tokio_backend), "exit callbacks ran: {ran}");
}

#[epics_base_rs::epics_test]
async fn sigterm_ends_the_ioc_killed_by_sigterm() {
    if own_process::is_child() {
        return child_ioc().await;
    }
    stopped_by(
        "ioc_signal_exit::sigterm_ends_the_ioc_killed_by_sigterm",
        libc::SIGTERM,
    );
}

#[epics_base_rs::epics_test]
async fn sigint_ends_the_ioc_killed_by_sigint() {
    if own_process::is_child() {
        return child_ioc().await;
    }
    stopped_by(
        "ioc_signal_exit::sigint_ends_the_ioc_killed_by_sigint",
        libc::SIGINT,
    );
}

/// A signal at each step of its handlers being set, by a `sigaction` of ours in
/// front of the C library's.
#[cfg(all(tokio_backend, target_env = "gnu"))]
mod while_it_is_set_up {
    use super::*;
    use std::sync::atomic::{AtomicI32, AtomicUsize, Ordering};

    const SIG: &str = "IOC_SIGNAL_EXIT_SIG";
    const AFTER: &str = "IOC_SIGNAL_EXIT_AFTER";

    /// The signal still to come, else 0.
    static TO_COME: AtomicI32 = AtomicI32::new(0);
    /// How many handlers have been set for it when it comes.
    static WHEN_SET: AtomicUsize = AtomicUsize::new(0);
    static SET: AtomicUsize = AtomicUsize::new(0);

    unsafe extern "C" {
        fn __sigaction(
            signo: libc::c_int,
            new: *const libc::sigaction,
            old: *mut libc::sigaction,
        ) -> libc::c_int;
    }

    fn comes(signo: libc::c_int, set: usize) {
        if set == WHEN_SET.load(Ordering::Relaxed) && TO_COME.swap(0, Ordering::Relaxed) == signo {
            // SAFETY: `raise` has no preconditions.
            unsafe { libc::raise(signo) };
        }
    }

    /// # Safety
    ///
    /// The C library's.
    #[unsafe(no_mangle)]
    pub unsafe extern "C" fn sigaction(
        signo: libc::c_int,
        new: *const libc::sigaction,
        old: *mut libc::sigaction,
    ) -> libc::c_int {
        // SAFETY: the caller's.
        unsafe {
            let handler = new.as_ref().map_or(libc::SIG_DFL, |new| new.sa_sigaction);
            if signo != TO_COME.load(Ordering::Relaxed)
                || [libc::SIG_DFL, libc::SIG_IGN].contains(&handler)
            {
                return __sigaction(signo, new, old);
            }
            comes(signo, SET.load(Ordering::Relaxed));
            let rc = __sigaction(signo, new, old);
            comes(signo, SET.fetch_add(1, Ordering::Relaxed) + 1);
            rc
        }
    }

    fn number(name: &str) -> i32 {
        std::env::var(name).unwrap().parse().unwrap()
    }

    /// `signo` comes once [`AFTER`] handlers have been set for it.
    fn comes_after(signo: libc::c_int) {
        WHEN_SET.store(number(AFTER) as usize, Ordering::Relaxed);
        TO_COME.store(signo, Ordering::Relaxed);
    }

    async fn child() {
        comes_after(number(SIG));
        child_ioc().await;
    }

    /// Before the first handler the signal has its default action; from there on,
    /// before tokio's, between that and our second, and after, it ends the IOC
    /// as a later one does.
    fn ends_the_ioc(test: &str, sig: i32) {
        for after in 0..=3 {
            let mut child = own_process::Child::new(test);
            child
                .command()
                .stdin(Stdio::piped())
                .env(SIG, sig.to_string())
                .env(AFTER, after.to_string());
            let mut child = Ioc::of(child);
            let rx = lines(&mut child);
            let st = ended(&mut child, fact_budget::FACT_BUDGET)
                .unwrap_or_else(|| panic!("lost after {after} handlers"));
            assert_eq!(st.signal(), Some(sig), "after {after} handlers: {st:?}");
            let ran = rx.iter().any(|l| l.contains(AT_EXIT));
            assert_eq!(ran, after > 0, "after {after} handlers: exit callbacks ran");
        }
    }

    #[epics_base_rs::epics_test]
    async fn a_sigterm_ends_the_ioc() {
        if own_process::is_child() {
            return child().await;
        }
        ends_the_ioc(
            "ioc_signal_exit::while_it_is_set_up::a_sigterm_ends_the_ioc",
            libc::SIGTERM,
        );
    }

    #[epics_base_rs::epics_test]
    async fn a_sigint_ends_the_ioc() {
        if own_process::is_child() {
            return child().await;
        }
        ends_the_ioc(
            "ioc_signal_exit::while_it_is_set_up::a_sigint_ends_the_ioc",
            libc::SIGINT,
        );
    }

    /// The one that came while it was tried has the default action after all.
    #[test]
    fn a_listener_that_cannot_be_set_up_takes_no_signal() {
        let mut child = own_process::Child::of_this_test();
        if own_process::is_child() {
            comes_after(libc::SIGTERM);
            let without_io = tokio::runtime::Builder::new_current_thread()
                .build()
                .unwrap();
            let _in = without_io.enter();
            let _ = epics_base_rs::runtime::signal::listen(
                tokio::signal::unix::SignalKind::terminate(),
            );
            unreachable!("tokio panics");
        }
        child.command().env(AFTER, "1");
        let ended = child.output();
        assert_eq!(ended.status.signal(), Some(libc::SIGTERM), "{ended:?}");
    }

    /// tokio tells of the last of them once it is counted.
    #[epics_base_rs::epics_test]
    async fn one_signal_ends_one_wait() {
        use epics_base_rs::runtime::signal::signal;
        use epics_base_rs::server::shutdown_signal::{ShutdownSignal::Terminate, recv};
        use tokio::signal::unix::SignalKind;
        if !own_process::is_child() {
            for after in ["1", "2", "3"] {
                assert!(own_process::rerun_with_env(&[(AFTER, after)]));
            }
            return;
        }
        comes_after(libc::SIGTERM);
        tokio::time::timeout(fact_budget::FACT_BUDGET, recv(Terminate))
            .await
            .expect("lost");
        // Of several signals tokio hands out the lowest number first.
        let mut later = signal(SignalKind::window_change()).unwrap();
        // SAFETY: `raise` has no preconditions.
        assert_eq!(unsafe { libc::raise(libc::SIGWINCH) }, 0);
        later.recv().await;
        tokio::select! {
            biased;
            () = recv(Terminate) => panic!("it ended two"),
            () = std::future::ready(()) => {}
        }
    }
}

/// Start a child IOC with `ignored` at `SIG_IGN`: it keeps ignoring it, as
/// C does, and `other` still ends it.
fn ignores_inherited(test: &str, ignored: i32, other: i32) {
    let mut child = spawn_child(test, Some(ignored));
    let _rx = wait_ready(&mut child);
    if cfg!(tokio_backend) {
        wait_caught(&child, other);
    }
    assert!(
        !sig_bit(&child, "SigCgt", ignored),
        "a handler replaced SIG_IGN"
    );
    assert!(sig_bit(&child, "SigIgn", ignored));
    kill(&child, ignored);
    assert_eq!(ended(&mut child, Duration::from_millis(500)), None);
    kill(&child, other);
    let st = ended(&mut child, fact_budget::FACT_BUDGET).expect("the IOC outlived the signal");
    assert_eq!(st.signal(), Some(other), "{st:?}");
}

#[epics_base_rs::epics_test]
async fn an_inherited_sig_ign_sigint_is_kept() {
    if own_process::is_child() {
        return child_ioc().await;
    }
    ignores_inherited(
        "ioc_signal_exit::an_inherited_sig_ign_sigint_is_kept",
        libc::SIGINT,
        libc::SIGTERM,
    );
}

#[epics_base_rs::epics_test]
async fn an_inherited_sig_ign_sigterm_is_kept() {
    if own_process::is_child() {
        return child_ioc().await;
    }
    ignores_inherited(
        "ioc_signal_exit::an_inherited_sig_ign_sigterm_is_kept",
        libc::SIGTERM,
        libc::SIGINT,
    );
}

/// The signals an application goes by are those nobody has answered when it
/// begins: one that a server run before it in the process has answered is over,
/// and the next one ends the IOC wherever its script is, before or after
/// `iocInit`.
/// A server leaves its handler behind, so only the application can end it then.
mod after_one_a_server_answered {
    use super::*;

    use epics_base_rs::server::ioc_app::IocInitDecision;
    use epics_base_rs::server::iocsh::registry::{
        ArgDesc, ArgType, ArgValue, CommandDef, CommandOutcome,
    };
    use std::future::Future as _;
    use std::path::{Path, PathBuf};

    const DIR: &str = "IOC_SIGNAL_EXIT_DIR";
    /// The signal answered before the IOC; none if absent.
    const ANSWERED: &str = "IOC_SIGNAL_EXIT_ANSWERED";
    /// What softMain does after a script that has no `iocInit`.
    const TAIL: &str = "IOC_SIGNAL_EXIT_TAIL";

    /// `name FILE`: makes FILE, then does `then` with the directory.
    fn command(dir: &Path, name: &str, then: impl Fn(&Path) + Send + Sync + 'static) -> CommandDef {
        let dir = dir.to_path_buf();
        let file = ArgDesc {
            name: "file",
            arg_type: ArgType::String,
        };
        CommandDef::new(name, vec![file], "", move |args: &[ArgValue], _ctx: &_| {
            let ArgValue::String(file) = &args[0] else {
                panic!("one string argument");
            };
            let file = dir.join(String::from_utf8_lossy(file.as_ref()).as_ref());
            std::fs::write(file, "").unwrap();
            then(&dir);
            Ok(CommandOutcome::Continue)
        })
    }

    fn until(what: &str, mut holds: impl FnMut() -> bool) {
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !holds() {
            assert!(Instant::now() < deadline, "never: {what}");
            std::thread::sleep(Duration::from_millis(10));
        }
    }

    /// A server's `run`, as far as a signal goes: it ends by `sig` and the
    /// process goes on.
    async fn a_server_ends_by(sig: i32) {
        use epics_base_rs::server::shutdown_signal::{ShutdownSignal, recv};
        let sig = [ShutdownSignal::Terminate, ShutdownSignal::Interrupt]
            .into_iter()
            .find(|known| known.number() == sig)
            .unwrap();
        let mut run = std::pin::pin!(recv(sig));
        std::future::poll_fn(|cx| {
            assert!(run.as_mut().poll(cx).is_pending(), "no signal yet");
            std::task::Poll::Ready(())
        })
        .await;
        // SAFETY: `raise` has no preconditions.
        assert_eq!(unsafe { libc::raise(sig.number()) }, 0);
        run.await;
    }

    fn ioc(dir: &Path) -> IocApplication {
        let script = dir.join("st.cmd");
        IocApplication::new()
            .port(0)
            .startup_script(script.to_str().unwrap())
            .register_startup_command(command(dir, "make", |_| {}))
            .register_startup_command(command(dir, "makeAndHold", |dir| {
                until("the exit callbacks let the line go", || {
                    dir.join("go").exists()
                })
            }))
    }

    async fn answer_the_first() {
        if let Ok(sig) = std::env::var(ANSWERED) {
            a_server_ends_by(sig.parse().unwrap()).await;
        }
    }

    fn child(test: &str, dir: &Path, script: &[&str], answered: Option<i32>) -> own_process::Child {
        std::fs::write(dir.join("st.cmd"), script.join("\n") + "\n").unwrap();
        let name = format!("ioc_signal_exit::after_one_a_server_answered::{test}");
        let mut child = own_process::Child::new(&name);
        let command = child.command().env(DIR, dir).stdin(Stdio::piped());
        if let Some(sig) = answered {
            command.env(ANSWERED, sig.to_string());
        }
        child
    }

    #[epics_base_rs::epics_test]
    async fn an_ioc_runs_its_script_and_ends_by_the_next() {
        const TEST: &str = "an_ioc_runs_its_script_and_ends_by_the_next";
        if own_process::is_child() {
            let dir = PathBuf::from(std::env::var_os(DIR).unwrap());
            answer_the_first().await;
            let last = dir.clone();
            epics_base_rs::runtime::exit::at_exit("the line under way ends", move || {
                std::fs::write(last.join("go"), "").unwrap();
                // absence-window: a shell that is held shows nothing to wait for.
                std::thread::sleep(Duration::from_millis(300));
            });
            let ioc = ioc(&dir);
            let ioc = match std::env::var(TAIL) {
                Ok(tail) => ioc.before_ioc_init(move || IocInitDecision::skip(tail == "prompt")),
                Err(_) => ioc,
            };
            ioc.run(|_config| async {
                epics_base_rs::server::db_server::announce_serving("probe");
                std::future::pending().await
            })
            .await
            .unwrap();
            unreachable!("nothing ends the runner or the prompt");
        }
        let after_ioc_init = &["iocInit", "make ran", "makeAndHold begun", "make further"][..];
        let before_ioc_init = &["make ran", "makeAndHold begun", "make further", "iocInit"];
        let no_ioc_init = &["make ran", "make begun"];
        std::thread::scope(|all| {
            for sig in [libc::SIGTERM, libc::SIGINT] {
                for answered in [None, Some(sig)] {
                    if answered.is_some() && !cfg!(tokio_backend) {
                        continue;
                    }
                    for (script, tail) in [
                        (after_ioc_init, None),
                        (before_ioc_init, None),
                        (no_ioc_init, Some("prompt")),
                        (no_ioc_init, Some("spin")),
                    ] {
                        all.spawn(move || {
                            let case = format!("{sig} after {answered:?}, {script:?}, {tail:?}");
                            let dir = tempfile::tempdir().unwrap();
                            let made = |file: &str| dir.path().join(file).exists();
                            let mut child = child(TEST, dir.path(), script, answered);
                            if let Some(tail) = tail {
                                child.command().env(TAIL, tail);
                            }
                            let mut ioc = Ioc::of(child);
                            until(&format!("{case}: the script runs"), || made("begun"));
                            assert!(made("ran"), "{case}");
                            kill(&ioc, sig);
                            let ended = ended(&mut ioc, fact_budget::FACT_BUDGET)
                                .unwrap_or_else(|| panic!("{case}: the IOC outlived it"));
                            assert_eq!(ended.signal(), Some(sig), "{case}: {ended:?}");
                            assert!(!made("further"), "{case}: a line ran after it");
                        });
                    }
                }
            }
        });
    }

    #[cfg(tokio_backend)]
    #[epics_base_rs::epics_test]
    async fn an_ioc_that_ends_by_itself_returns() {
        const TEST: &str = "an_ioc_that_ends_by_itself_returns";
        if own_process::is_child() {
            let dir = PathBuf::from(std::env::var_os(DIR).unwrap());
            answer_the_first().await;
            ioc(&dir)
                .run(|_config| async {
                    epics_base_rs::server::db_server::announce_serving("probe");
                    Ok(())
                })
                .await
                .unwrap();
            return std::fs::write(dir.join("returned"), "").unwrap();
        }
        for sig in [libc::SIGTERM, libc::SIGINT] {
            let dir = tempfile::tempdir().unwrap();
            let mut ioc = Ioc::of(child(TEST, dir.path(), &["iocInit", "make ran"], Some(sig)));
            let ended = ended(&mut ioc, fact_budget::FACT_BUDGET).expect("the IOC never ended");
            assert_eq!(ended.code(), Some(0), "after {sig}: {ended:?}");
            for file in ["ran", "returned"] {
                assert!(dir.path().join(file).exists(), "after {sig}: {file}");
            }
        }
    }
}

/// One IOC of a process that runs more than one, or a server after it.
mod with_another_run {
    use super::*;

    use epics_base_rs::error::CaError;
    use epics_base_rs::server::shutdown_signal::{RunAlone, ShutdownSignal, application_owns};
    use std::sync::atomic::{AtomicBool, Ordering};

    const SIGNAL: &str = "IOC_SIGNAL_EXIT_SIGNAL";
    const ENDS: &str = "IOC_SIGNAL_EXIT_ENDS";
    const THEN: &str = "IOC_SIGNAL_EXIT_THEN";
    const RETURNED: &str = "ioc-signal-exit: the first returned";
    const REFUSED: &str = "ioc-signal-exit: refused";

    fn raise(sig: i32) {
        // SAFETY: `raise` has no preconditions.
        assert_eq!(unsafe { libc::raise(sig) }, 0);
    }

    /// An IOC that ends in the way named.
    async fn ends(how: &str) {
        let how = how.to_string();
        let failed = how == "by an error";
        let ended = IocApplication::new().port(0).run(|config| async move {
            epics_base_rs::server::db_server::announce_serving("probe");
            match how.as_str() {
                "by itself" => Ok(()),
                "by an error" => Err(CaError::InvalidValue("as asked".into())),
                _ => config.run_shell(Vec::new()).await,
            }
        });
        assert_eq!(ended.await.is_err(), failed);
        println!("{RETURNED}");
    }

    async fn runs_until_signalled(then: &str) {
        if then == "an IOC" {
            child_ioc().await;
        }
        assert!(!application_owns());
        // As a server run alone does.
        let alone = RunAlone::begin(ShutdownSignal::BOTH, ShutdownSignal::BOTH);
        let by = alone.signal().await;
        panic!("{}", alone.exit_by(by).await);
    }

    /// A signal that comes too late for the first IOC, in its exit callbacks,
    /// is the next one's, and one that comes later is as well.
    #[epics_base_rs::epics_test]
    async fn a_signal_the_first_left_ends_the_next() {
        const TEST: &str = "a_signal_the_first_left_ends_the_next";
        if own_process::is_child() {
            let [sig, how, then] = [SIGNAL, ENDS, THEN].map(|name| std::env::var(name).unwrap());
            if let Some(sig) = sig.strip_prefix('-') {
                let sig = sig.parse().unwrap();
                epics_base_rs::runtime::exit::at_exit("too late", move || raise(sig));
            }
            ends(&how).await;
            return runs_until_signalled(&then).await;
        }
        std::thread::scope(|all| {
            for sig in [libc::SIGTERM, libc::SIGINT] {
                for how in ["by itself", "by exit", "by an error"] {
                    for then in ["an IOC", "a server"] {
                        for in_the_callbacks in [true, false] {
                            all.spawn(move || {
                                let case = format!("{sig}, {how}, {then}, {in_the_callbacks}");
                                let sent = if in_the_callbacks { -sig } else { sig };
                                let name = format!("ioc_signal_exit::with_another_run::{TEST}");
                                let mut child = own_process::Child::new(&name);
                                child
                                    .command()
                                    .stdin(Stdio::piped())
                                    .env(SIGNAL, sent.to_string())
                                    .env(ENDS, how)
                                    .env(THEN, then);
                                let mut ioc = Ioc::of(child);
                                let mut typed = ioc.process().stdin.take().unwrap();
                                if how == "by exit" {
                                    typed.write_all(b"exit\n").unwrap();
                                }
                                if !in_the_callbacks {
                                    let out = ioc.process().stdout.take().unwrap();
                                    let mut lines = BufReader::new(out).lines();
                                    lines
                                        .find(|line| line.as_ref().unwrap().contains(RETURNED))
                                        .unwrap_or_else(|| panic!("{case}: never returned"))
                                        .unwrap();
                                    kill(&ioc, sig);
                                }
                                let ended = ended(&mut ioc, fact_budget::FACT_BUDGET)
                                    .unwrap_or_else(|| panic!("{case}: outlived it"));
                                assert_eq!(ended.signal(), Some(sig), "{case}: {ended:?}");
                            });
                        }
                    }
                }
            }
        });
    }

    /// The one that has the process goes on as if the other had not been.
    #[epics_base_rs::epics_test]
    async fn an_ioc_beside_a_running_one_is_refused_and_ends_nothing() {
        if own_process::is_child() {
            static ENDED: AtomicBool = AtomicBool::new(false);
            epics_base_rs::runtime::exit::at_exit("ends the first", || {
                ENDED.store(true, Ordering::Release);
                println!("{AT_EXIT}");
            });
            let first = IocApplication::new().port(0).run(|_config| async {
                epics_base_rs::server::db_server::announce_serving("probe");
                let second = IocApplication::new().port(0);
                let refused = second.run(|_config| async { panic!("the second runs") });
                assert!(matches!(refused.await, Err(CaError::InvalidValue(_))));
                assert!(!ENDED.load(Ordering::Acquire), "the exit callbacks ran");
                assert!(application_owns());
                println!("{REFUSED}");
                std::future::pending().await
            });
            first.await.unwrap();
            unreachable!("the runner never returns");
        }
        let name = "an_ioc_beside_a_running_one_is_refused_and_ends_nothing";
        let mut ioc = spawn_child(&format!("ioc_signal_exit::with_another_run::{name}"), None);
        // iocInit's last line, on the other stream, comes before or after it.
        let rx = wait_line(&mut ioc, REFUSED);
        if cfg!(tokio_backend) {
            wait_caught(&ioc, libc::SIGTERM);
        }
        kill(&ioc, libc::SIGTERM);
        let ended = ended(&mut ioc, fact_budget::FACT_BUDGET).expect("the first outlived it");
        assert_eq!(ended.signal(), Some(libc::SIGTERM), "{ended:?}");
        assert_eq!(
            rx.iter().any(|line| line.contains(AT_EXIT)),
            cfg!(tokio_backend)
        );
    }

    /// Whether `run` ends at its next poll.
    #[cfg(tokio_backend)]
    async fn is_over<F: Future + Unpin>(run: &mut F) -> bool {
        let mut run = std::pin::Pin::new(run);
        std::future::poll_fn(|cx| std::task::Poll::Ready(run.as_mut().poll(cx).is_ready())).await
    }

    /// Runs what it holds when it is dropped.
    #[cfg(tokio_backend)]
    struct AtDrop<F: FnMut()>(F);

    #[cfg(tokio_backend)]
    impl<F: FnMut()> Drop for AtDrop<F> {
        fn drop(&mut self) {
            (self.0)();
        }
    }

    /// An IOC refused while the first ends by a signal, its runner stopping or
    /// its exit callbacks running, does not return: `main` would go on to its
    /// own end, and cut that one short.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 3)]
    async fn an_ioc_refused_while_another_ends_does_not_return() {
        const TEST: &str = "an_ioc_refused_while_another_ends_does_not_return";
        if own_process::is_child() {
            let sig: i32 = std::env::var(SIGNAL).unwrap().parse().unwrap();
            let in_the_callbacks = std::env::var(ENDS).unwrap() == "in the callbacks";
            let (ends, ending) = std::sync::mpsc::channel();
            let (refused, was_refused) = std::sync::mpsc::channel();
            let until_refused = move || {
                ends.send(()).unwrap();
                if was_refused.recv().is_ok() {
                    println!("{AT_EXIT}");
                }
            };
            let mut stopping = None;
            if in_the_callbacks {
                epics_base_rs::runtime::exit::at_exit("ends", until_refused);
            } else {
                stopping = Some(AtDrop(until_refused));
            }
            tokio::spawn(
                IocApplication::new()
                    .port(0)
                    .run(move |_config| async move {
                        let _stopping = stopping;
                        epics_base_rs::server::db_server::announce_serving("probe");
                        raise(sig);
                        std::future::pending().await
                    }),
            );
            epics_base_rs::runtime::task::spawn_blocking(move || ending.recv().unwrap())
                .await
                .unwrap();
            let second = IocApplication::new().port(0);
            let mut second = Box::pin(second.run(|_config| async { Ok(()) }));
            if is_over(&mut second).await {
                std::process::exit(1);
            }
            refused.send(()).unwrap();
            second.await.unwrap();
            unreachable!("the first ends the process");
        }
        std::thread::scope(|all| {
            for sig in [libc::SIGTERM, libc::SIGINT] {
                for ending in ["as its runner stops", "in the callbacks"] {
                    all.spawn(move || {
                        let name = format!("ioc_signal_exit::with_another_run::{TEST}");
                        let mut child = own_process::Child::new(&name);
                        child
                            .command()
                            .env(SIGNAL, sig.to_string())
                            .env(ENDS, ending);
                        let ended = child.output();
                        assert_eq!(ended.status.signal(), Some(sig), "{ending}: {ended:?}");
                        let said = String::from_utf8_lossy(&ended.stdout);
                        assert!(said.contains(AT_EXIT), "{ending}: {said}");
                    });
                }
            }
        });
    }

    #[cfg(tokio_backend)]
    fn second() -> std::pin::Pin<Box<impl Future<Output = Result<(), CaError>>>> {
        Box::pin(
            IocApplication::new()
                .port(0)
                .run(|_config| async { Ok(()) }),
        )
    }

    /// One refused while the first ends returns once that is gone without
    /// ending the process: dropped as its runner stops, or ended by itself,
    /// which it is after its exit callbacks.
    #[cfg(tokio_backend)]
    #[epics_base_rs::epics_test]
    async fn an_ioc_refused_by_an_ending_one_that_is_dropped_returns() {
        const TEST: &str = "an_ioc_refused_by_an_ending_one_that_is_dropped_returns";
        if own_process::is_child() {
            let (serves, mut serving) = tokio::sync::oneshot::channel();
            let mut first = Box::pin(IocApplication::new().port(0).run(|_config| async {
                epics_base_rs::server::db_server::announce_serving("probe");
                serves.send(()).unwrap();
                std::future::pending().await
            }));
            tokio::select! {
                _ = &mut first => unreachable!("nothing ends it"),
                _ = &mut serving => {}
            }
            assert!(is_over(&mut second()).await, "the first goes on");
            raise(libc::SIGTERM);
            // This thread alone polls the runner, which the first waits for.
            let refused = loop {
                assert!(!is_over(&mut first).await);
                let mut refused = second();
                if !is_over(&mut refused).await {
                    break refused;
                }
                tokio::task::yield_now().await;
            };
            drop(first);
            assert!(matches!(refused.await, Err(CaError::InvalidValue(_))));
            return;
        }
        let name = format!("ioc_signal_exit::with_another_run::{TEST}");
        let ended = own_process::Child::new(&name).output();
        assert!(ended.status.success(), "{ended:?}");
    }

    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 3)]
    async fn an_ioc_refused_in_the_callbacks_of_one_that_ends_by_itself_waits_for_them() {
        const TEST: &str =
            "an_ioc_refused_in_the_callbacks_of_one_that_ends_by_itself_waits_for_them";
        if own_process::is_child() {
            let (ends, ending) = std::sync::mpsc::channel();
            let (goes_on, may_go_on) = std::sync::mpsc::channel::<()>();
            epics_base_rs::runtime::exit::at_exit("ends", move || {
                ends.send(()).unwrap();
                may_go_on.recv().unwrap();
                println!("{AT_EXIT}");
            });
            tokio::spawn(IocApplication::new().port(0).run(|_config| async {
                epics_base_rs::server::db_server::announce_serving("probe");
                Ok(())
            }));
            epics_base_rs::runtime::task::spawn_blocking(move || ending.recv().unwrap())
                .await
                .unwrap();
            let mut refused = second();
            assert!(!is_over(&mut refused).await);
            goes_on.send(()).unwrap();
            assert!(matches!(refused.await, Err(CaError::InvalidValue(_))));
            // The end of `main`, with the first's callbacks run.
            std::process::exit(0);
        }
        let name = format!("ioc_signal_exit::with_another_run::{TEST}");
        let ended = own_process::Child::new(&name).output();
        assert!(ended.status.success(), "{ended:?}");
        let said = String::from_utf8_lossy(&ended.stdout);
        assert!(said.contains(AT_EXIT), "{said}");
    }

    #[cfg(tokio_backend)]
    #[epics_base_rs::epics_test]
    async fn an_ioc_refused_in_the_drain_of_another_waits_for_it() {
        use epics_base_rs::server::shutdown_signal::{TerminateClaim, recv_claimed};
        const TEST: &str = "an_ioc_refused_in_the_drain_of_another_waits_for_it";
        if own_process::is_child() {
            let (drains, mut draining) = tokio::sync::oneshot::channel();
            let (drained, may_end) = tokio::sync::oneshot::channel::<()>();
            let mut first = Box::pin(IocApplication::new().port(0).run(|_config| async {
                let claim = TerminateClaim::new();
                epics_base_rs::server::db_server::announce_serving("probe");
                raise(libc::SIGTERM);
                recv_claimed(&claim).await;
                drains.send(()).unwrap();
                may_end.await.unwrap();
                Ok(())
            }));
            tokio::select! {
                _ = &mut first => unreachable!("it drains"),
                _ = &mut draining => {}
            }
            let mut refused = second();
            assert!(!is_over(&mut refused).await, "the first drains");
            drained.send(()).unwrap();
            let ended = tokio::join!(first, refused);
            unreachable!("the SIGTERM ends the first: {:?}", ended.1);
        }
        let name = format!("ioc_signal_exit::with_another_run::{TEST}");
        let ended = own_process::Child::new(&name).output();
        assert_eq!(ended.status.signal(), Some(libc::SIGTERM), "{ended:?}");
    }

    /// A signal the application answered and outlived is no end of it, for
    /// which one refused would wait for good.
    #[cfg(tokio_backend)]
    #[epics_base_rs::epics_test]
    async fn an_ioc_refused_by_one_that_answered_a_signal_and_goes_on_returns() {
        use epics_base_rs::server::shutdown_signal::{
            Application, ShutdownSignal::Terminate, recv,
        };
        const TEST: &str = "an_ioc_refused_by_one_that_answered_a_signal_and_goes_on_returns";
        if own_process::is_child() {
            let _first = Application::begin().unwrap();
            let mut caught = Box::pin(recv(Terminate));
            assert!(!is_over(&mut caught).await);
            raise(libc::SIGTERM);
            caught.await;
            assert!(is_over(&mut second()).await);
            return;
        }
        let name = format!("ioc_signal_exit::with_another_run::{TEST}");
        let ended = own_process::Child::new(&name).output();
        assert!(ended.status.success(), "{ended:?}");
    }
}
