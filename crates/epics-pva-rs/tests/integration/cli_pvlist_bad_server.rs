//! `pvlist-rs <server>...` reports an argument that names no server and
//! still queries the others, exiting 0 as `pvxlist` does (list.cpp:158-205).

#![cfg(all(feature = "client", tokio_backend))]

use std::io::{BufRead, BufReader, ErrorKind};
use std::process::{Command, Output, Stdio};
use std::sync::Arc;

use epics_pva_rs::pvdata::{FieldDesc, PvField, ScalarType, ScalarValue};
use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};

fn pvlist_command(servers: &[&str]) -> Command {
    let mut command = Command::new(env!("CARGO_BIN_EXE_pvlist-rs"));
    command
        .args(["-w", "10"])
        .args(servers)
        .env("EPICS_PVA_AUTO_ADDR_LIST", "NO")
        .env("EPICS_PVA_ADDR_LIST", "")
        .env_remove("EPICS_PVA_NAME_SERVERS");
    command
}

fn pvlist(servers: &[&str]) -> Output {
    pvlist_command(servers).output().expect("run pvlist-rs")
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_bad_address_does_not_hide_the_good_server() {
    let pv = SharedPV::build_mailbox();
    pv.open(
        FieldDesc::Scalar(ScalarType::Int),
        PvField::Scalar(ScalarValue::Int(1)),
    )
    .unwrap();
    let source = SharedSource::new();
    source.add("TST:LISTED", pv);
    let server = PvaServer::isolated(Arc::new(source)).expect("isolated test server must start");
    let good = server.tcp_addr().to_string();

    let out = tokio::task::spawn_blocking(move || pvlist(&["[not-an-ip]", &good]))
        .await
        .unwrap();
    let (stdout, stderr) = (
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr),
    );
    assert_eq!(out.status.code(), Some(0), "stderr: {stderr}");
    assert!(stdout.lines().any(|l| l == "TST:LISTED"), "{stdout:?}");
    assert!(stderr.contains("from [not-an-ip]: "), "{stderr:?}");
}

#[test]
fn only_bad_addresses_still_exit_zero() {
    let out = pvlist(&["[not-an-ip]", "127.0.0.1:port"]);
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(), Some(0), "stderr: {stderr}");
    assert!(stderr.contains("from [not-an-ip]: "), "{stderr:?}");
    assert!(stderr.contains("from 127.0.0.1:port: "), "{stderr:?}");
}

/// The full stderr pipe holds `pvlist-rs` among the bad arguments, as a slow
/// name lookup would, so a connection seen then was made too early.
#[test]
fn no_server_is_queried_before_every_argument_is_resolved() {
    const BAD: usize = 4000;
    let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let first = listener.local_addr().unwrap().to_string();
    let mut servers = vec![first.as_str()];
    servers.resize(1 + BAD, "[x]");
    let mut child = pvlist_command(&servers)
        .stdout(Stdio::null())
        .stderr(Stdio::piped())
        .spawn()
        .expect("run pvlist-rs");

    let mut stderr = BufReader::new(child.stderr.take().unwrap());
    let mut line = String::new();
    for _ in 0..BAD / 4 {
        line.clear();
        stderr.read_line(&mut line).unwrap();
        assert!(line.contains("from [x]: "), "{line:?}");
    }
    listener.set_nonblocking(true).unwrap();
    let early = listener.accept().map(|(_, peer)| peer);

    child.kill().unwrap();
    child.wait().unwrap();
    assert_eq!(early.unwrap_err().kind(), ErrorKind::WouldBlock);
}
