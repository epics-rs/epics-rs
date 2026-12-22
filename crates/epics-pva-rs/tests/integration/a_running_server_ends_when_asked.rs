//! `PvaServer::run` ends on `interrupt`, whichever of the two came first, as
//! pvxs `Server::run` does (`server.cpp:205-235`).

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
