//! A tool whose stdout has lost its reader (`caget PV | true`) goes on quietly
//! to the exit code it would have had; `camonitor` has nothing left to do and
//! ends.

#![cfg(tokio_backend)]

use std::process::Stdio;

use epics_base_rs::server::records::ao::AoRecord;
use epics_ca_rs::server::CaServer;
use serial_test::serial;

const PV: &str = "CLOSED:AO";

/// (stderr, exit code) of a tool run with a closed pipe as its stdout.
async fn run(port: u16, bin: &'static str, args: &'static [&'static str]) -> (String, Option<i32>) {
    tokio::task::spawn_blocking(move || {
        let (reader, writer) = std::io::pipe().expect("pipe");
        drop(reader);
        let out = own_process::command(bin)
            .args(args)
            .env("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{port}"))
            .env("EPICS_CA_AUTO_ADDR_LIST", "NO")
            .env("EPICS_CA_SERVER_PORT", port.to_string())
            .env(
                "EPICS_CLI_TIMEOUT",
                fact_budget::FACT_BUDGET.as_secs().to_string(),
            )
            .stdout(writer)
            .stderr(Stdio::piped())
            .output()
            .expect("run the tool");
        (
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    })
    .await
    .expect("child joined")
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
#[serial]
async fn a_closed_stdout_ends_a_tool_quietly() {
    let server = CaServer::builder()
        .port(0)
        .record(PV, AoRecord::new(5.0))
        .build()
        .await
        .expect("build CA server");
    let port = server.udp_port();
    tokio::spawn(async move { server.run().await });

    let caget = env!("CARGO_BIN_EXE_caget-rs");
    let cainfo = env!("CARGO_BIN_EXE_cainfo-rs");
    let caput = env!("CARGO_BIN_EXE_caput-rs");
    let camonitor = env!("CARGO_BIN_EXE_camonitor-rs");
    for (bin, args) in [
        (caget, &["-V"][..]),
        (caget, &[PV]),
        (caget, &["-t", PV]),
        (caget, &["-a", PV]),
        (caget, &["-d", "CTRL_DOUBLE", PV]),
        (cainfo, &[PV]),
        (cainfo, &["-s", "1"]),
        (caput, &[PV, "6"]),
        (caput, &["-t", PV, "7"]),
        (camonitor, &[PV]),
    ] {
        let ended = run(port, bin, args).await;
        assert_eq!(ended, (String::new(), Some(0)), "{bin} {args:?}");
    }
}
