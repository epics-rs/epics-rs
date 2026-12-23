//! `CaServer::run_with_shell` returns the error of a server that ends before
//! it serves, where it opened a prompt on an IOC no client could reach.
#![cfg(all(tokio_backend, target_os = "linux"))]

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use epics_ca_rs::server::CaServer;

#[tokio::test]
async fn a_server_that_cannot_start_opens_no_prompt() {
    if own_process::rerun_on_loopback() {
        return;
    }
    let server = CaServer::builder()
        .port(0)
        .tcp_port(0)
        .build()
        .await
        .expect("bind an ephemeral server");
    // Nothing is left for the beacon socket, which `run` opens.
    let none = libc::rlimit {
        rlim_cur: 0,
        rlim_max: 0,
    };
    // SAFETY: a plain syscall on a live struct, in this test's own process.
    assert_eq!(unsafe { libc::setrlimit(libc::RLIMIT_NOFILE, &none) }, 0);

    let opened = Arc::new(AtomicBool::new(false));
    let shell = opened.clone();
    let failed = server
        .run_with_shell(move |_| shell.store(true, Ordering::Relaxed))
        .await
        .expect_err("the server's own error");
    assert!(failed.to_string().contains("os error 24"), "{failed}");
    assert!(!opened.load(Ordering::Relaxed), "a prompt was opened");
}
