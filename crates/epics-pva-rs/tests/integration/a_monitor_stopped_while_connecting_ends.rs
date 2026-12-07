//! A subscription stopped before its channel connects ends at the stop, as
//! pvxs `_cancel` ends an op in any state (`clientmon.cpp:305-330`).
//!
//! The scripted server accepts the circuit and never validates it, and the
//! client's TCP timeout outlasts the test's budget, so only the stop can end
//! the session's wait for its channel.

#![cfg(test)]
#![cfg(feature = "client")]

#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_monitor_stopped_while_connecting_ends() {
    use epics_pva_rs::client_native::context::PvaClient;
    use fact_budget::FACT_BUDGET;

    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let (accepted_tx, accepted) = tokio::sync::oneshot::channel();
    let server = tokio::spawn(async move {
        let (sock, _) = listener.accept().await.expect("accept the circuit");
        let _ = accepted_tx.send(());
        std::future::pending::<()>().await;
        drop(sock);
    });
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET * 2)
        .tcp_timeout(FACT_BUDGET * 2)
        .build();
    let handle = client
        .pvmonitor_handle("MON:PV", |_, _| {}, |_| {})
        .await
        .expect("subscribe");
    tokio::time::timeout(FACT_BUDGET, accepted)
        .await
        .expect("the subscription never dialled the server")
        .expect("the scripted server stopped");
    tokio::time::timeout(FACT_BUDGET, handle.stop_sync())
        .await
        .expect("stop_sync waited on the unvalidated circuit instead of ending the session");
    server.abort();
    drop(client);
}
