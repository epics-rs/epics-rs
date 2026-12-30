//! A server dies with the task that runs it. `PvaServer::wait` moves the
//! listener handles into its own future, so aborting a `run` task must
//! still release the TCP listener and the UDP responder.

#![cfg(tokio_backend)]

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::types::EpicsValue;
use epics_pva_rs::server::PvaServer;
use named_port::{HeldPort, tcp_port_is_held, udp_port_is_held};
use std::sync::Arc;
use std::time::{Duration, Instant};
use tokio::sync::watch;

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn an_aborted_run_task_releases_both_ports() {
    // Leased: a number port 0 gives on 127.0.0.1 may be another program's on
    // another address, and reads held below for as long as that runs.
    let Some([tcp, udp]) =
        named_port::rerun_holding_ports([HeldPort::tcp, HeldPort::udp], |[tcp, udp]| {
            vec![
                ("EPICS_PVAS_SERVER_PORT", tcp.to_string()),
                ("EPICS_PVAS_BROADCAST_PORT", udp.to_string()),
            ]
        })
    else {
        return;
    };
    let db = Arc::new(PvDatabase::new());
    db.add_pv("LIFE:X", EpicsValue::Double(1.0)).await.unwrap();
    let server = PvaServer::from_parts(db, None, None, None);
    let (tx, mut rx) = watch::channel(None);
    let run = tokio::spawn(async move { server.run_reporting(Some(tx)).await });
    let report = loop {
        if let Some(h) = rx.borrow_and_update().clone() {
            break h.report();
        }
        rx.changed().await.expect("server reports its ports");
    };
    assert_eq!((report.tcp_port, report.udp_port), (tcp, udp));
    assert!(tcp_port_is_held(tcp), "listener not bound");
    assert!(udp_port_is_held(udp), "responder not bound");

    run.abort();
    let _ = run.await;
    // The listener tasks are cancelled at their next poll, not inside
    // `abort`; give them a bounded time to drop their sockets.
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(5));
    while tcp_port_is_held(tcp) || udp_port_is_held(udp) {
        assert!(
            Instant::now() < deadline,
            "ports {tcp}/{udp} still bound after the run task was aborted"
        );
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
}
