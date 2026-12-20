//! `run_pva_ioc` serves on the pvxs server ports, not the CA port it is handed:
//! softIocPVX 1.5.3 with `EPICS_PVAS_SERVER_PORT=5281
//! EPICS_PVAS_BROADCAST_PORT=5287` listens on TCP 5281 and UDP 5287
//! (`config.cpp:402-415`).
//!
//! The IOC runs in a child (this binary re-run on [`ioc_child`]) because
//! `run_pva_ioc` ends in the iocsh REPL; the parent drives that REPL through a
//! piped stdin and ends it with `exit`.
//!
//! On both backends: the child serves through whichever server its build
//! has, and the parent is only the client that reads it.
#![cfg(all(feature = "client", unix))]

use std::io::Write;
use std::net::{Ipv4Addr, SocketAddr};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

const CHILD: &str = "RUN_PVA_IOC_CHILD_DB";

/// The child half; a no-op unless the parent set [`CHILD`].
#[test]
fn ioc_child() {
    let Ok(db) = std::env::var(CHILD) else {
        return;
    };
    epics_base_rs::runtime::task::test_block_on(epics_pva_rs::server::run_pva_ioc_app(
        epics_base_rs::server::ioc_app::IocApplication::new()
            .startup_line(&format!("dbLoadRecords(\"{db}\")")),
    ))
    .expect("run_pva_ioc");
}

#[test]
fn run_pva_ioc_serves_on_the_pvas_env_ports() {
    if own_process::rerun_with_env(&[("EPICS_PVA_NAME_SERVERS", None::<&str>)]) {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let db = dir.path().join("e2e.db");
    std::fs::write(&db, "record(ai, \"E2E:X\") { field(VAL, \"4.5\") }\n").unwrap();
    named_port::on_a_named_port(|tcp| serves_on_the_env_ports(&db, tcp));
}

/// One run with `tcp` as the PVA server port and a fresh UDP search port;
/// `None` when it failed and the kernel says one of them is held.
fn serves_on_the_env_ports(db: &std::path::Path, tcp: u16) -> Option<()> {
    let held = (
        named_port::HeldPort::udp(),
        named_port::HeldPort::tcp_and_udp(),
    );
    let (udp, cas) = (held.0.port, held.1.port);
    let mut child = Command::new(std::env::current_exe().unwrap())
        .args(["run_pva_ioc_env_ports::ioc_child", "--exact", "--nocapture"])
        .env(CHILD, db)
        .env("EPICS_PVAS_SERVER_PORT", tcp.to_string())
        .env("EPICS_PVAS_BROADCAST_PORT", udp.to_string())
        // `IocRunConfig::port`, the port `run_pva_ioc` used to bind.
        .env("EPICS_CAS_SERVER_PORT", cas.to_string())
        .env("EPICS_PVAS_INTF_ADDR_LIST", "127.0.0.1")
        .env("EPICS_PVAS_AUTO_BEACON_ADDR_LIST", "NO")
        .env("EPICS_PVAS_BEACON_ADDR_LIST", "")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn the IOC child");
    // The one process this test started; every exit path below ends it by
    // this handle (its pid), never by name.
    let mut stdin = child.stdin.take().unwrap();

    // SAFETY: no other thread of the child reads the environment; the client
    // config reads these at build.
    unsafe {
        own_process::set_in_own_process("EPICS_PVA_ADDR_LIST", "127.0.0.1");
        own_process::set_in_own_process("EPICS_PVA_AUTO_ADDR_LIST", "NO");
        own_process::set_in_own_process("EPICS_PVA_BROADCAST_PORT", udp.to_string());
    }
    // RTEMS-EXEC-MODEL-ALLOW(1): the client side, which is tokio's on both
    // backends; checked to pass under EPICS_RS_BUILD_EXEC_BACKEND=thread.
    let rt = tokio::runtime::Runtime::new().unwrap();
    let by_tcp = epics_pva_rs::client::PvaClient::builder()
        .timeout(Duration::from_secs(2))
        .server_addr(SocketAddr::from((Ipv4Addr::LOCALHOST, tcp)))
        .build();
    let by_search = epics_pva_rs::client::PvaClient::builder()
        .timeout(Duration::from_secs(2))
        .build();
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(30));
    let mut got = Vec::new();
    for client in [&by_tcp, &by_search] {
        let v = loop {
            match rt.block_on(client.pvget("E2E:X")) {
                Ok(v) => break Some(v),
                Err(_) if Instant::now() < deadline && child.try_wait().unwrap().is_none() => {
                    std::thread::sleep(Duration::from_millis(100))
                }
                Err(_) => break None,
            }
        };
        got.push(v.map(|v| v.to_string()));
    }
    drop((by_tcp, by_search));

    // The console names the server it runs, on either backend.
    let _ = stdin.write_all(b"pvxsr\nexit\n");
    drop(stdin);
    let status = loop {
        if let Some(s) = child.try_wait().unwrap() {
            break Some(s);
        }
        if Instant::now() > deadline {
            let _ = child.kill();
            let _ = child.wait();
            break None;
        }
        std::thread::sleep(Duration::from_millis(50));
    };
    let out = child.wait_with_output().unwrap();
    let log = format!(
        "stdout: {}\nstderr: {}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    let served = got
        .iter()
        .all(|v| v.as_deref().is_some_and(|v| v.contains("4.5")))
        && status.is_some_and(|s| s.success());
    // The child is gone, so a port still held belongs to someone else. The
    // child prints nothing about a failed bind (no tracing subscriber), so
    // its console cannot be the evidence.
    if !served && (named_port::tcp_port_is_held(tcp) || named_port::udp_port_is_held(udp)) {
        return None;
    }
    for v in &got {
        assert!(
            v.as_deref().is_some_and(|v| v.contains("4.5")),
            "{got:?}\n{log}"
        );
    }
    assert!(
        status.is_some_and(|s| s.success()),
        "the REPL did not end on `exit`: {status:?}\n{log}"
    );
    assert!(
        log.contains(&format!("EPICS_PVAS_SERVER_PORT={tcp}\n")),
        "pvxsr did not report the served port\n{log}"
    );
    Some(())
}

/// A search port that cannot be bound stops the PVA server, not the IOC:
/// pvxs `pvxsBaseRegistrar` catches the `Server(conf)` exception and prints
/// `Error in pvxsBaseRegistrar : <what>` (`ioc/iochooks.cpp:508-509`, pvxs 1.5.3), and the
/// shell keeps running. The silent version of this was a stuck IOC.
#[test]
fn a_held_search_port_is_printed_and_the_shell_survives() {
    let dir = tempfile::tempdir().unwrap();
    let db = dir.path().join("held.db");
    std::fs::write(&db, "record(ai, \"HELD:X\") { field(VAL, \"1\") }\n").unwrap();
    let held = std::net::UdpSocket::bind("0.0.0.0:0").unwrap();
    let udp = held.local_addr().unwrap().port();
    let mut child = Command::new(std::env::current_exe().unwrap())
        .args(["run_pva_ioc_env_ports::ioc_child", "--exact", "--nocapture"])
        .env(CHILD, &db)
        .env("EPICS_PVAS_SERVER_PORT", "0")
        .env("EPICS_PVAS_BROADCAST_PORT", udp.to_string())
        .env("EPICS_PVAS_INTF_ADDR_LIST", "127.0.0.1")
        .env("EPICS_PVAS_AUTO_BEACON_ADDR_LIST", "NO")
        .env("EPICS_PVAS_BEACON_ADDR_LIST", "")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn the IOC child");
    let mut stdin = child.stdin.take().unwrap();
    // Long enough for the server task to try its bind and fail.
    std::thread::sleep(Duration::from_secs(2));
    let alive = child.try_wait().unwrap().is_none();
    let _ = stdin.write_all(b"exit\n");
    drop(stdin);
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(30));
    let status = loop {
        if let Some(s) = child.try_wait().unwrap() {
            break Some(s);
        }
        if Instant::now() > deadline {
            let _ = child.kill();
            let _ = child.wait();
            break None;
        }
        std::thread::sleep(Duration::from_millis(50));
    };
    let out = child.wait_with_output().unwrap();
    let stderr = String::from_utf8_lossy(&out.stderr);
    drop(held);
    assert!(alive, "the IOC left before `exit`\n{stderr}");
    assert!(
        stderr.contains("Error in pvxsBaseRegistrar : Address already in use\n"),
        "a search port that could not be bound was not reported\n{stderr}"
    );
    assert!(
        status.is_some_and(|s| s.success()),
        "the shell did not survive: {status:?}\n{stderr}"
    );
}

/// `pvxsr` typed before the server has bound still reports it: the prompt
/// comes after the bind, as C's `iocsh` comes after `iocInit` started the
/// servers, so the `config()` lines carry the bound port and not the `0`
/// asked for.
#[test]
fn pvxsr_at_the_first_prompt_reports_the_bound_server() {
    let dir = tempfile::tempdir().unwrap();
    let db = dir.path().join("first.db");
    std::fs::write(&db, "record(ai, \"FIRST:X\") { field(VAL, \"1\") }\n").unwrap();
    let mut child = Command::new(std::env::current_exe().unwrap())
        .args(["run_pva_ioc_env_ports::ioc_child", "--exact", "--nocapture"])
        .env(CHILD, &db)
        .env("EPICS_PVAS_SERVER_PORT", "0")
        .env("EPICS_PVAS_BROADCAST_PORT", "0")
        .env("EPICS_PVAS_INTF_ADDR_LIST", "127.0.0.1")
        .env("EPICS_PVAS_AUTO_BEACON_ADDR_LIST", "NO")
        .env("EPICS_PVAS_BEACON_ADDR_LIST", "")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn the IOC child");
    let mut stdin = child.stdin.take().unwrap();
    let _ = stdin.write_all(b"pvxsr\nexit\n");
    drop(stdin);
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(30));
    let status = loop {
        if let Some(s) = child.try_wait().unwrap() {
            break Some(s);
        }
        if Instant::now() > deadline {
            let _ = child.kill();
            let _ = child.wait();
            break None;
        }
        std::thread::sleep(Duration::from_millis(50));
    };
    let out = child.wait_with_output().unwrap();
    let log = format!(
        "stdout: {}\nstderr: {}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    assert!(
        status.is_some_and(|s| s.success()),
        "the REPL did not end on `exit`: {status:?}\n{log}"
    );
    assert!(
        log.contains("Source: __server prio=-1") && !log.contains("EPICS_PVAS_SERVER_PORT=0\n"),
        "pvxsr at the first prompt did not report the bound server\n{log}"
    );
}
