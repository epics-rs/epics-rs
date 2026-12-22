//! `ca-soak --duration` ends the run when it is over, not at the first report
//! after that.

#![cfg(tokio_backend)]

use epics_base_rs::server::records::ai::AiRecord;
use epics_ca_rs::server::CaServer;
use tokio::process::Command;

#[tokio::test(flavor = "multi_thread")]
async fn the_run_ends_at_its_duration_between_two_reports() {
    let server = CaServer::builder()
        .port(0)
        .record("SOAK:AI", AiRecord::new(1.0))
        .build()
        .await
        .expect("build CA server");
    let port = server.udp_port();
    tokio::spawn(async move { server.run().await });

    let run = Command::from(own_process::command(env!("CARGO_BIN_EXE_ca-soak")))
        .args(["--pv", "SOAK:AI", "--duration", "1"])
        .args(["--report-interval", "86400"])
        .env("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{port}"))
        .env("EPICS_CA_AUTO_ADDR_LIST", "NO")
        .env("EPICS_CA_SERVER_PORT", port.to_string())
        .kill_on_drop(true)
        .output();
    let out = tokio::time::timeout(fact_budget::FACT_BUDGET, run)
        .await
        .expect("ca-soak runs on past its duration")
        .expect("run ca-soak");
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(stdout.contains("=== Soak summary ==="), "{stdout}");
    assert_eq!(out.status.code(), Some(0));
}
