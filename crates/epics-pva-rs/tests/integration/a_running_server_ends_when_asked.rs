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
