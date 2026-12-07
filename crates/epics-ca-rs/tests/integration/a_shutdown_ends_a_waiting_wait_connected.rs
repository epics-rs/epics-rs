//! A `wait_connected` still waiting for a name no server has fails with
//! `Shutdown` when its client shuts down, rather than waiting out its
//! timeout.

#![cfg(feature = "client-core")]

use std::future::Future;
use std::time::Duration;

use epics_ca_rs::CaError;
use epics_ca_rs::client::CaClient;

#[epics_macros_rs::epics_test]
async fn a_shutdown_ends_a_waiting_wait_connected() {
    if own_process::rerun_with_env(&[
        ("EPICS_CA_AUTO_ADDR_LIST", Some("NO")),
        ("EPICS_CA_ADDR_LIST", Some("127.0.0.1:1")),
        ("EPICS_CA_NAME_SERVERS", None),
    ]) {
        return;
    }
    let client = CaClient::new().await.expect("CA client");
    let ch = client.create_channel("NOBODY:SERVES:THIS");
    // not-a-wait: past any run, so only the shutdown can end this wait.
    let mut waiting = Box::pin(ch.wait_connected(Duration::from_secs(3600)));
    let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
    assert!(waiting.as_mut().poll(&mut cx).is_pending());
    // The coordinator answers in order, so the wait is registered now.
    client.ioc_connection_count().await;
    client.shutdown().await;
    let ended = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, waiting)
        .await
        .expect("still waiting after the shutdown");
    assert!(matches!(ended, Err(CaError::Shutdown)), "{ended:?}");
}
