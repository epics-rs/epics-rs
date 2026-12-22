//! An output mode the PVA tools do not know is reported on stderr and read as
//! `raw`, with the exit code of a run that worked (`pvget.cpp:312-315`).
#![cfg(all(feature = "client", tokio_backend))]

use std::io::{BufRead, BufReader, Read};
use std::net::SocketAddr;
use std::process::{Command, Stdio};
use std::sync::Arc;

use epics_pva_rs::nt::NTScalar;
use epics_pva_rs::pvdata::ScalarType;
use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};

const REPORT: &str = "Unknown output mode 'bogus'";

fn tool(bin: &str, server: SocketAddr, mode: &str) -> Command {
    let mut cmd = own_process::command(bin);
    cmd.args(["-w", &fact_budget::FACT_BUDGET.as_secs().to_string()])
        .args(["-M", mode])
        .env("EPICS_PVA_NAME_SERVERS", server.to_string())
        .env("EPICS_PVA_ADDR_LIST", "")
        .env("EPICS_PVA_AUTO_ADDR_LIST", "NO");
    cmd
}

fn run(mut cmd: Command) -> (String, String, Option<i32>) {
    let out = cmd.output().expect("run the tool");
    (
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
        out.status.code(),
    )
}

fn modes(server: SocketAddr) {
    let get = |mode| {
        let mut cmd = tool(env!("CARGO_BIN_EXE_pvget-rs"), server, mode);
        cmd.arg("MODE:X");
        run(cmd)
    };
    let raw = get("raw");
    assert_ne!(raw.0, get("nt").0);
    assert_eq!(
        get("bogus"),
        (raw.0.clone(), format!("{REPORT}\n"), Some(0))
    );

    let mut put = tool(env!("CARGO_BIN_EXE_pvput-rs"), server, "bogus");
    put.args(["--read-back", "MODE:X", "1"]);
    let (stdout, stderr, code) = run(put);
    assert_eq!((stderr, code), (format!("{REPORT}\n"), Some(0)));
    assert!(stdout.contains("epics:nt/NTScalar:1.0"), "{stdout}");

    let mut monitor = tool(env!("CARGO_BIN_EXE_pvmonitor-rs"), server, "bogus")
        .arg("MODE:X")
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("start pvmonitor-rs");
    let mut first = String::new();
    BufReader::new(monitor.stdout.take().expect("piped"))
        .read_line(&mut first)
        .expect("read the first update");
    let _ = monitor.kill();
    let mut stderr = String::new();
    let mut pipe = monitor.stderr.take().expect("piped");
    pipe.read_to_string(&mut stderr).expect("read stderr");
    let _ = monitor.wait();
    assert_eq!(Some(first.trim_end_matches('\n')), raw.0.lines().next());
    assert_eq!(stderr.lines().next(), Some(REPORT));
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_unknown_output_mode_is_reported_and_read_as_raw() {
    let nt = NTScalar::new(ScalarType::Double);
    let pv = SharedPV::build_mailbox();
    pv.open(nt.build(), nt.create()).unwrap();
    let source = SharedSource::new();
    source.add("MODE:X", pv);
    let server = PvaServer::isolated(Arc::new(source)).expect("isolated test server must start");
    let addr = server.tcp_addr();
    tokio::task::spawn_blocking(move || modes(addr))
        .await
        .expect("the tools ran");
}
