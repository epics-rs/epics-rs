//! A tool whose stdout has lost its reader (`pvget PV | true`) goes on quietly
//! to the exit code it would have had; `pvmonitor` has nothing left to do and
//! ends.
#![cfg(all(feature = "client", tokio_backend))]

use std::net::SocketAddr;
use std::process::Stdio;
use std::sync::Arc;

use epics_pva_rs::nt::NTScalar;
use epics_pva_rs::pvdata::ScalarType;
use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};

const PV: &str = "CLOSED:X";

/// (stderr, exit code) of a tool run with a closed pipe as its stdout.
fn run(server: SocketAddr, bin: &str, args: &[&str]) -> (String, Option<i32>) {
    let (reader, writer) = std::io::pipe().expect("pipe");
    drop(reader);
    let out = own_process::command(bin)
        .args(args)
        .env("EPICS_PVA_NAME_SERVERS", server.to_string())
        .env("EPICS_PVA_ADDR_LIST", "")
        .env("EPICS_PVA_AUTO_ADDR_LIST", "NO")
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
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_closed_stdout_ends_a_tool_quietly() {
    let nt = NTScalar::new(ScalarType::Double);
    let pv = SharedPV::build_mailbox();
    pv.open(nt.build(), nt.create()).unwrap();
    let source = SharedSource::new();
    source.add(PV, pv);
    let server = PvaServer::isolated(Arc::new(source)).expect("isolated test server must start");
    let addr = server.tcp_addr();
    tokio::task::spawn_blocking(move || {
        let pvget = env!("CARGO_BIN_EXE_pvget-rs");
        for (bin, args) in [
            (pvget, &["-V"][..]),
            (pvget, &[PV]),
            (env!("CARGO_BIN_EXE_pvinfo-rs"), &[PV]),
            (env!("CARGO_BIN_EXE_pvput-rs"), &["--read-back", PV, "1"]),
            (env!("CARGO_BIN_EXE_pvlist-rs"), &[&addr.to_string()]),
        ] {
            let ended = run(addr, bin, args);
            assert_eq!(ended, (String::new(), Some(0)), "{bin} {args:?}");
        }
        // pvmonitor-rs names the connection on stderr.
        let (stderr, code) = run(addr, env!("CARGO_BIN_EXE_pvmonitor-rs"), &[PV]);
        assert_eq!(code, Some(0), "{stderr}");
        assert_eq!(stderr, format!("{PV} Connected to {addr}\n"));
    })
    .await
    .expect("the tools ran");
}
