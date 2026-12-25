//! `run_ca_ioc_app` serves the same IOC on both backends: its records over
//! CA, a `CA`-modified input link through the runner's `ca` link set, and a
//! `casr` that names the server on the console.
//!
//! The IOC runs in a child (this binary re-run on [`ioc_child`]) because the
//! runner ends in the iocsh REPL; the parent drives it through a piped stdin.
#![cfg(all(feature = "client", unix))]

use std::io::Write;
use std::path::Path;
use std::process::Stdio;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::test_block_on;
use epics_base_rs::types::EpicsValue;

const CHILD: &str = "RUN_CA_IOC_CHILD_ST_CMD";

const DB: &str = "\
record(ai, \"E2E:X\") { field(VAL, \"4.5\") }
record(ai, \"E2E:Y\") { field(INP, \"E2E:X CA\") field(SCAN, \".1 second\") }
";

/// The child half; a no-op but in the child. A failed run panics with the
/// error's Display, as softioc-rs prints it: the Debug form hides a stolen
/// port from the parent's verdict.
#[test]
fn ioc_child() {
    if !own_process::is_child() {
        return;
    }
    let st_cmd = std::env::var(CHILD).expect(CHILD);
    if let Err(e) = test_block_on(epics_ca_rs::server::run_ca_ioc_app(
        epics_base_rs::server::ioc_app::IocApplication::new().startup_script(&st_cmd),
    )) {
        panic!("run_ca_ioc_app: {e}");
    }
}

/// A search port somebody else holds reads as that: the child reports the
/// error as softioc-rs does, in the text
/// [`named_port::verdict::rs_ioc_port_was_taken`] reads.
#[test]
fn a_held_search_port_reads_as_taken() {
    let dir = tempfile::tempdir().unwrap();
    let held = named_port::HeldPort::closed_udp();
    let out = ioc_child_on(dir.path(), "", held.port).output();
    let log = format!(
        "stdout: {}\nstderr: {}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    assert!(
        named_port::verdict::rs_ioc_port_was_taken(&log, held.port),
        "{log}"
    );
}

#[test]
fn run_ca_ioc_serves_records_links_and_casr() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp_and_udp], |[port]| {
            client_env(port)
        })
    else {
        return;
    };
    let dir = tempfile::tempdir().unwrap();
    serves_on(ioc_child_on(dir.path(), "", port), port);
}

/// C reads both halves' settings inside `iocInit` (`caservertask.c:491-499`,
/// `dbCa.c:1162`), so the `st.cmd` ahead of it names the server's port and the
/// address and port its `ca` links search.
#[test]
fn the_script_s_environment_reaches_the_server_and_its_links() {
    let Some([early, port]) = named_port::rerun_holding_ports(
        [named_port::HeldPort::tcp_and_udp; 2],
        |[_early, port]| client_env(port),
    ) else {
        return;
    };
    let dir = tempfile::tempdir().unwrap();
    let lines = ca_env(port).map(|(name, value)| format!("epicsEnvSet(\"{name}\", \"{value}\")\n"));
    let mut child = ioc_child_on(dir.path(), &lines.concat(), early);
    child.command().env("EPICS_CA_ADDR_LIST", "127.0.0.2");
    serves_on(child, port);
}

/// `pv` once it reads 4.5, or `None` past `deadline`.
async fn read(client: &epics_ca_rs::client::CaClient, pv: &str, deadline: Instant) -> Option<f64> {
    loop {
        if let Ok((_, EpicsValue::Double(v))) = client.caget(pv).await
            && v == 4.5
        {
            return Some(v);
        }
        if Instant::now() > deadline {
            return None;
        }
        epics_base_rs::runtime::task::sleep(Duration::from_millis(100)).await;
    }
}

/// The client and the server on `port`, on loopback only.
fn ca_env(port: u16) -> [(&'static str, String); 5] {
    [
        ("EPICS_CA_SERVER_PORT", port.to_string()),
        ("EPICS_CAS_SERVER_PORT", port.to_string()),
        ("EPICS_CA_ADDR_LIST", "127.0.0.1".to_string()),
        ("EPICS_CA_AUTO_ADDR_LIST", "NO".to_string()),
        ("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1".to_string()),
    ]
}

/// [`ca_env`]'s client half.
fn client_env(port: u16) -> Vec<(&'static str, String)> {
    let client = ca_env(port).into_iter();
    client
        .filter(|(k, _)| !k.starts_with("EPICS_CAS_"))
        .collect()
}

/// [`ioc_child`] serving [`DB`] out of `dir`, started with `port` in its
/// environment and `lines` ahead of its `st.cmd`'s `iocInit`.
fn ioc_child_on(dir: &Path, lines: &str, port: u16) -> own_process::Child {
    let (db, st_cmd) = (dir.join("e2e.db"), dir.join("st.cmd"));
    std::fs::write(&db, DB).unwrap();
    let load = format!("{lines}dbLoadRecords(\"{}\")\niocInit\n", db.display());
    std::fs::write(&st_cmd, load).unwrap();
    let mut child = own_process::Child::new("run_ca_ioc_serves::ioc_child");
    child.command().env(CHILD, st_cmd).envs(ca_env(port));
    child
}

/// One run of `child`, which is to serve on the held `port` that
/// [`client_env`] names.
fn serves_on(mut child: own_process::Child, port: u16) {
    child.command().stdin(Stdio::piped());
    let mut child = child.spawn();
    let mut stdin = child.process().stdin.take().unwrap();

    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(30));
    let got = test_block_on(async {
        let client = epics_ca_rs::client::CaClient::new()
            .await
            .expect("CA client");
        [
            read(&client, "E2E:X", deadline).await,
            read(&client, "E2E:Y", deadline).await,
        ]
    });

    let _ = stdin.write_all(b"casr 1\nexit\n");
    drop(stdin);
    let status = loop {
        if let Some(s) = child.process().try_wait().unwrap() {
            break Some(s);
        }
        if Instant::now() > deadline {
            let _ = child.process().kill();
            let _ = child.process().wait();
            break None;
        }
        std::thread::sleep(Duration::from_millis(50));
    };
    let out = child.wait_with_output();
    let log = format!(
        "stdout: {}\nstderr: {}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    assert!(
        !named_port::verdict::rs_ioc_port_was_taken(&log, port),
        "the IOC lost the held port\n{log}"
    );
    assert_eq!(
        got,
        [Some(4.5), Some(4.5)],
        "X by CA, Y by its ca link\n{log}"
    );
    assert!(
        status.is_some_and(|s| s.success()),
        "the REPL did not end on `exit`: {status:?}\n{log}"
    );
    assert!(
        log.contains(&format!("CAS-TCP server on 127.0.0.1:{port} with")),
        "casr did not name the served port\n{log}"
    );
}
