//! `PvaServer::run` ends on `interrupt`, whichever of the two came first, and
//! on SIGINT, as pvxs `Server::run` does (`server.cpp:205-235`,
//! `util.cpp:289-345`). Unlike pvxs's, it leaves SIGTERM to end the process.

#![cfg(test)]
#![cfg(tokio_backend)]

use std::sync::Arc;

use epics_pva_rs::server_native::{PvaServer, SharedSource};
use fact_budget::FACT_BUDGET;
use futures_util::FutureExt as _;

fn server() -> PvaServer {
    PvaServer::isolated(Arc::new(SharedSource::new())).expect("server start")
}

#[tokio::test]
async fn an_interrupt_before_run_ends_it() {
    let server = server();
    server.interrupt();
    let ended = tokio::time::timeout(FACT_BUDGET, server.run()).await;
    ended.expect("still running").expect("run");
}

#[tokio::test]
async fn an_interrupter_ends_a_running_server() {
    let server = server();
    let interrupter = server.interrupter();
    let run = server.run();
    tokio::pin!(run);
    assert!(run.as_mut().now_or_never().is_none(), "run ended by itself");
    interrupter.interrupt();
    let ended = tokio::time::timeout(FACT_BUDGET, run).await;
    ended.expect("still running").expect("run");
}

#[cfg(unix)]
#[tokio::test]
async fn sigint_ends_a_running_server() {
    if own_process::rerun_on_loopback() {
        return;
    }
    // SAFETY: this process runs this test alone. It may have inherited the
    // signal ignored, which `run` leaves ignored.
    unsafe { libc::signal(libc::SIGINT, libc::SIG_DFL) };
    let run = server().run();
    tokio::pin!(run);
    assert!(run.as_mut().now_or_never().is_none(), "run ended by itself");
    // SAFETY: `raise` has no preconditions.
    assert_eq!(unsafe { libc::raise(libc::SIGINT) }, 0);
    let ended = tokio::time::timeout(FACT_BUDGET, run).await;
    ended.expect("still running").expect("run");
}

/// SIGTERM is no signal of the server's, and ends the process also where
/// something else has caught it and nobody answers it: a drain or an
/// application that has gone.
#[cfg(unix)]
#[expect(clippy::disallowed_methods, reason = "a program's own listener")]
mod a_sigterm {
    use super::*;

    use epics_base_rs::server::shutdown_signal::{
        Application, ShutdownSignal, TerminateClaim, received, recv, recv_claimed,
    };
    use std::os::unix::process::ExitStatusExt as _;
    use tokio::signal::unix::{SignalKind, signal};

    const ANSWERED: &str = "a-running-server: answered";
    const STOPPED: &str = "a-running-server: its port is free";

    fn raise(sig: libc::c_int) {
        // SAFETY: `raise` has no preconditions.
        assert_eq!(unsafe { libc::raise(sig) }, 0);
    }

    fn child(test: &str) -> std::process::Output {
        let name = format!("a_running_server_ends_when_asked::a_sigterm::{test}");
        own_process::Child::new(&name).output()
    }

    /// `test` in a child, killed by SIGTERM after it said `lines`.
    fn ends(test: &str, lines: &[&str]) {
        let ended = child(test);
        assert_eq!(ended.status.signal(), Some(libc::SIGTERM), "{ended:?}");
        let said = String::from_utf8_lossy(&ended.stdout);
        assert_eq!(said.lines().collect::<Vec<_>>(), lines);
    }

    /// A server whose run is under way on its own task, and whose port the exit
    /// callbacks look at.
    async fn spawned() -> tokio::task::JoinHandle<epics_pva_rs::error::PvaResult<()>> {
        let server = server();
        let at = server.tcp_addr();
        epics_base_rs::runtime::exit::at_exit("a running server", move || {
            std::net::TcpListener::bind(at).expect("a port that is free");
            println!("{STOPPED}");
        });
        let run = tokio::spawn(server.run());
        tokio::task::yield_now().await;
        assert!(!run.is_finished(), "run ended by itself");
        run
    }

    #[tokio::test]
    async fn ends_the_process_beside_a_program_that_waits_for_ctrl_c() {
        if own_process::is_child() {
            let _run = spawned().await;
            tokio::select! {
                biased;
                _ = tokio::signal::ctrl_c() => unreachable!("no SIGINT"),
                () = async { raise(libc::SIGTERM) } => {}
            }
            return std::future::pending().await;
        }
        let test = "ends_the_process_beside_a_program_that_waits_for_ctrl_c";
        ends(test, &[]);
    }

    /// A CA server's drain keeps SIGTERM to itself while it holds the claim,
    /// and a PVA server beside it keeps running for its clients.
    #[tokio::test]
    async fn that_a_drain_claimed_ends_nothing() {
        if own_process::is_child() {
            let claim = TerminateClaim::new();
            let run = spawned().await;
            {
                let drain = recv_claimed(&claim);
                tokio::pin!(drain);
                assert!(drain.as_mut().now_or_never().is_none(), "no signal yet");
                raise(libc::SIGTERM);
                let drained = tokio::time::timeout(FACT_BUDGET, drain).await;
                drained.expect("the drain saw no SIGTERM");
            }
            tokio::task::yield_now().await;
            assert!(!run.is_finished(), "the drain's SIGTERM");
            println!("{ANSWERED}");
            drop(claim);
            return std::future::pending().await;
        }
        ends("that_a_drain_claimed_ends_nothing", &[ANSWERED, STOPPED]);
    }

    #[tokio::test]
    async fn ends_the_process_once_the_application_has_ended() {
        if own_process::is_child() {
            let application = Application::begin().expect("the only one");
            let run = spawned().await;
            {
                let answers = recv(ShutdownSignal::Terminate);
                tokio::pin!(answers);
                assert!(answers.as_mut().now_or_never().is_none(), "no signal yet");
                raise(libc::SIGTERM);
                let answered = tokio::time::timeout(FACT_BUDGET, answers).await;
                answered.expect("the application saw no SIGTERM");
            }
            drop(application);
            tokio::task::yield_now().await;
            assert!(!run.is_finished(), "the application's");
            println!("{ANSWERED}");
            raise(libc::SIGTERM);
            return std::future::pending().await;
        }
        let test = "ends_the_process_once_the_application_has_ended";
        ends(test, &[ANSWERED, STOPPED]);
    }

    #[tokio::test]
    async fn that_stops_the_server_ends_the_process_also_when_the_run_is_dropped() {
        if own_process::is_child() {
            drop(TerminateClaim::new());
            let mut run = Box::pin(server().run());
            assert!(run.as_mut().now_or_never().is_none(), "run ended by itself");
            raise(libc::SIGTERM);
            let stopping = std::future::poll_fn(|_| match received() {
                Some(_) => std::task::Poll::Ready(()),
                None => std::task::Poll::Pending,
            });
            tokio::select! {
                biased;
                ended = run => unreachable!("it was dropped before: {ended:?}"),
                () = stopping => println!("{ANSWERED}"),
            }
            return std::future::pending().await;
        }
        let test = "that_stops_the_server_ends_the_process_also_when_the_run_is_dropped";
        ends(test, &[ANSWERED]);
    }

    /// One that waits for the signal itself, beside the server, ends as it
    /// likes.
    #[tokio::test]
    async fn is_the_programs_that_takes_it() {
        if own_process::is_child() {
            drop(TerminateClaim::new());
            let mut terminate = signal(SignalKind::terminate()).unwrap();
            raise(libc::SIGTERM);
            tokio::select! {
                biased;
                ended = server().run() => unreachable!("the server took it: {ended:?}"),
                _ = terminate.recv() => {}
            }
            // An exit the server began is under way after this, and the
            // runtime's end waits for it.
            return tokio::task::spawn_blocking(|| ()).await.unwrap();
        }
        let ended = child("is_the_programs_that_takes_it");
        assert!(ended.status.success(), "{ended:?}");
    }
}

/// The database server leaves both signals to their default action, which an
/// application that has ended has taken from them for good.
#[cfg(unix)]
#[tokio::test]
async fn a_signal_ends_a_database_server_after_an_ioc() {
    use epics_base_rs::server::{db_server::announce_serving, ioc_app::IocApplication};
    use std::io::{BufRead as _, BufReader};
    use std::os::unix::process::ExitStatusExt as _;

    const RETURNED: &str = "a-running-server: the IOC returned";
    const AT_EXIT: &str = "a-running-server: at exit";

    if own_process::is_child() {
        let ended = IocApplication::new().port(0).run(|_config| async {
            announce_serving("probe");
            Ok(())
        });
        ended.await.unwrap();
        epics_base_rs::runtime::exit::at_exit("a running server", || println!("{AT_EXIT}"));
        println!("{RETURNED}");
        let server = epics_pva_rs::server::PvaServer::builder().port(0);
        server.build().await.unwrap().run().await.unwrap();
        unreachable!("nothing ends the server");
    }
    for signal in [libc::SIGTERM, libc::SIGINT] {
        let mut child = own_process::Child::new(
            "a_running_server_ends_when_asked::a_signal_ends_a_database_server_after_an_ioc",
        )
        .spawn();
        let out = child.process().stdout.take().unwrap();
        let mut lines = BufReader::new(out).lines().map(Result::unwrap);
        assert!(lines.any(|line| line.contains(RETURNED)), "never returned");
        // SAFETY: a signal to our own child's pid.
        assert_eq!(
            unsafe { libc::kill(child.process().id() as i32, signal) },
            0
        );
        assert!(lines.any(|line| line.contains(AT_EXIT)), "no exit callback");
        let ended = child.process().wait().unwrap();
        assert_eq!(ended.signal(), Some(signal), "{ended:?}");
    }
}

/// One that waits for the signal itself, beside the server, ends as it likes.
#[cfg(unix)]
#[tokio::test]
#[expect(clippy::disallowed_methods, reason = "a program's own listener")]
async fn a_program_that_takes_the_signal_is_not_ended_by_its_database_server() {
    use epics_base_rs::server::{db_server::announce_serving, ioc_app::IocApplication};
    use tokio::signal::unix::{SignalKind, signal};

    if own_process::is_child() {
        let ended = IocApplication::new().port(0).run(|_config| async {
            announce_serving("probe");
            Ok(())
        });
        ended.await.unwrap();
        let server = epics_pva_rs::server::PvaServer::builder().port(0);
        let server = server.build().await.unwrap();
        let mut interrupt = signal(SignalKind::interrupt()).unwrap();
        // SAFETY: `raise` has no preconditions.
        assert_eq!(unsafe { libc::raise(libc::SIGINT) }, 0);
        tokio::select! {
            biased;
            ended = server.run() => unreachable!("the server took it: {ended:?}"),
            _ = interrupt.recv() => {}
        }
        // An exit the server began is under way after this, and the runtime's
        // end waits for it.
        return tokio::task::spawn_blocking(|| ()).await.unwrap();
    }
    let test = "a_program_that_takes_the_signal_is_not_ended_by_its_database_server";
    let child = own_process::Child::new(&format!("a_running_server_ends_when_asked::{test}"));
    let ended = child.output();
    assert!(ended.status.success(), "{ended:?}");
}

/// Once the run has gone SIGINT is the program's alone, and SIGTERM ends the
/// process unless the caller dropped the run for it.
#[cfg(unix)]
#[expect(clippy::disallowed_methods, reason = "a program's own listener")]
mod once_the_run_has_gone {
    use super::*;

    use std::io::{BufRead as _, BufReader, Write as _};
    use std::os::unix::process::ExitStatusExt as _;
    use std::process::{ChildStdout, Stdio};
    use tokio::signal::unix::{SignalKind, signal};

    const GONE: &str = "a-running-server: the run has gone";
    const TAKEN: &str = "a-running-server: the program took it";
    const HOW: &str = "A_RUNNING_SERVER_HOW";

    type Lines = std::io::Lines<BufReader<ChildStdout>>;

    /// This module's `test` as a child, once its run has gone.
    fn gone(test: &str, how: &str) -> (own_process::Running, Lines) {
        let name = format!("a_running_server_ends_when_asked::once_the_run_has_gone::{test}");
        let mut child = own_process::Child::new(&name);
        child.command().env(HOW, how).stdin(Stdio::piped());
        let mut child = child.spawn();
        let out = child.process().stdout.take().unwrap();
        let mut lines = BufReader::new(out).lines();
        says(&mut lines, GONE);
        (child, lines)
    }

    fn says(lines: &mut Lines, what: &str) {
        let mut lines = lines.map(Result::unwrap);
        assert!(lines.any(|line| line.contains(what)), "never: {what}");
    }

    fn kill(child: &mut own_process::Running, signal: i32) {
        let pid = child.process().id() as i32;
        // SAFETY: a signal to our own child's pid.
        assert_eq!(unsafe { libc::kill(pid, signal) }, 0);
    }

    /// `run` as it is once it has been polled, and waits.
    async fn begun(run: &mut (impl Future + Unpin)) {
        assert!(run.now_or_never().is_none(), "run ended by itself");
    }

    #[tokio::test]
    async fn a_sigterm_ends_the_process_and_a_sigint_does_not() {
        const TEST: &str = "a_sigterm_ends_the_process_and_a_sigint_does_not";
        if own_process::is_child() {
            let mut interrupt = signal(SignalKind::interrupt()).unwrap();
            let server = server();
            let interrupter = server.interrupter();
            let mut run = Box::pin(server.run());
            match std::env::var(HOW).unwrap().as_str() {
                "dropped" => {
                    begun(&mut run).await;
                    drop(run);
                }
                "aborted" => {
                    let run = tokio::spawn(run);
                    tokio::task::yield_now().await;
                    assert!(!run.is_finished(), "run ended by itself");
                    run.abort();
                    assert!(run.await.unwrap_err().is_cancelled());
                }
                "returned" => {
                    begun(&mut run).await;
                    interrupter.interrupt();
                    run.await.unwrap();
                }
                how => unreachable!("{how}"),
            }
            println!("{GONE}");
            loop {
                interrupt.recv().await;
                println!("{TAKEN}");
            }
        }
        std::thread::scope(|all| {
            for how in ["dropped", "aborted", "returned"] {
                all.spawn(move || {
                    let (mut child, mut lines) = gone(TEST, how);
                    for _ in 0..3 {
                        kill(&mut child, libc::SIGINT);
                        says(&mut lines, TAKEN);
                    }
                    kill(&mut child, libc::SIGTERM);
                    let ended = child.process().wait().unwrap();
                    assert_eq!(ended.signal(), Some(libc::SIGTERM), "{how}: {ended:?}");
                });
            }
        });
    }

    #[tokio::test]
    async fn the_signal_a_caller_dropped_it_for_is_the_callers() {
        const TEST: &str = "the_signal_a_caller_dropped_it_for_is_the_callers";
        if own_process::is_child() {
            let kind = std::env::var(HOW).unwrap().parse().unwrap();
            let mut own = signal(SignalKind::from_raw(kind)).unwrap();
            // SAFETY: `raise` has no preconditions.
            let raise = || assert_eq!(unsafe { libc::raise(kind) }, 0);
            {
                let mut run = Box::pin(server().run());
                begun(&mut run).await;
                raise();
                tokio::select! {
                    ended = &mut run => panic!("{ended:?}"),
                    _ = own.recv() => {}
                }
            }
            println!("{GONE}");
            let line = || std::io::stdin().read_line(&mut String::new()).unwrap();
            tokio::task::spawn_blocking(line).await.unwrap();
            println!("{TAKEN}");
            return;
        }
        for signal in [libc::SIGTERM, libc::SIGINT] {
            let (mut child, mut lines) = gone(TEST, &signal.to_string());
            // absence-window: a save, longer than any turn of ours.
            std::thread::sleep(std::time::Duration::from_millis(300));
            writeln!(child.process().stdin.as_mut().unwrap()).unwrap();
            says(&mut lines, TAKEN);
            let ended = child.process().wait().unwrap();
            assert!(ended.success(), "{signal}: {ended:?}");
        }
    }
}
