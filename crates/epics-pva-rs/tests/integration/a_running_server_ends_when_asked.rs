//! `PvaServer::run` ends on `interrupt`, whichever of the two came first, and
//! on SIGINT and SIGTERM, as pvxs `Server::run` does (`server.cpp:205-235`,
//! `util.cpp:289-345`).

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
async fn run_ends_on(signal: libc::c_int) {
    // SAFETY: this process runs this test alone. It may have inherited the
    // signal ignored, which `run` leaves ignored.
    unsafe { libc::signal(signal, libc::SIG_DFL) };
    let run = server().run();
    tokio::pin!(run);
    assert!(run.as_mut().now_or_never().is_none(), "run ended by itself");
    // SAFETY: `raise` has no preconditions.
    assert_eq!(unsafe { libc::raise(signal) }, 0);
    let ended = tokio::time::timeout(FACT_BUDGET, run).await;
    ended.expect("still running").expect("run");
}

#[cfg(unix)]
#[tokio::test]
async fn sigint_ends_a_running_server() {
    if own_process::rerun_on_loopback() {
        return;
    }
    run_ends_on(libc::SIGINT).await;
}

#[cfg(unix)]
#[tokio::test]
async fn sigterm_ends_a_running_server() {
    if own_process::rerun_on_loopback() {
        return;
    }
    run_ends_on(libc::SIGTERM).await;
}

/// A CA server's drain keeps SIGTERM to itself while it holds the claim, and
/// a PVA server beside it keeps running for its clients.
#[cfg(unix)]
#[tokio::test]
async fn a_sigterm_that_a_drain_claimed_ends_no_server() {
    use epics_base_rs::server::shutdown_signal::{TerminateClaim, recv_claimed};

    if own_process::rerun_on_loopback() {
        return;
    }
    // SAFETY: as in `run_ends_on`.
    unsafe { libc::signal(libc::SIGTERM, libc::SIG_DFL) };
    let claim = TerminateClaim::new();
    let run = server().run();
    tokio::pin!(run);
    assert!(run.as_mut().now_or_never().is_none(), "run ended by itself");
    {
        let drain = recv_claimed(&claim);
        tokio::pin!(drain);
        assert!(drain.as_mut().now_or_never().is_none(), "no signal yet");
        // SAFETY: `raise` has no preconditions.
        assert_eq!(unsafe { libc::raise(libc::SIGTERM) }, 0);
        let drained = tokio::time::timeout(FACT_BUDGET, drain).await;
        drained.expect("the drain saw no SIGTERM");
    }
    assert!(run.as_mut().now_or_never().is_none(), "the drain's SIGTERM");
    drop(claim);
    // SAFETY: as above.
    assert_eq!(unsafe { libc::raise(libc::SIGTERM) }, 0);
    let ended = tokio::time::timeout(FACT_BUDGET, run).await;
    ended.expect("still running").expect("run");
}

/// Under an application the signals are that one's, and once it has ended
/// they are the server's again.
#[cfg(unix)]
#[tokio::test]
async fn a_sigterm_ends_a_server_once_the_application_has_ended() {
    use epics_base_rs::server::shutdown_signal::{Application, ShutdownSignal, recv};

    if own_process::rerun_on_loopback() {
        return;
    }
    // SAFETY: as in `run_ends_on`.
    unsafe { libc::signal(libc::SIGTERM, libc::SIG_DFL) };
    let application = Application::begin().expect("the only one");
    let run = server().run();
    tokio::pin!(run);
    assert!(run.as_mut().now_or_never().is_none(), "run ended by itself");
    {
        let answers = recv(ShutdownSignal::Terminate);
        tokio::pin!(answers);
        assert!(answers.as_mut().now_or_never().is_none(), "no signal yet");
        // SAFETY: `raise` has no preconditions.
        assert_eq!(unsafe { libc::raise(libc::SIGTERM) }, 0);
        let answered = tokio::time::timeout(FACT_BUDGET, answers).await;
        answered.expect("the application saw no SIGTERM");
    }
    drop(application);
    assert!(run.as_mut().now_or_never().is_none(), "the application's");
    // SAFETY: as above.
    assert_eq!(unsafe { libc::raise(libc::SIGTERM) }, 0);
    let ended = tokio::time::timeout(FACT_BUDGET, run).await;
    ended.expect("still running").expect("run");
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
