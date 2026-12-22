//! **A put is in the audit log that `EPICS_CAS_AUDIT_FILE` names, or the
//! console says it is not.**
//!
//! The file was opened once: after a `logrotate` run every line went to the
//! file it had moved, and on a full disk lines were dropped without a word.

#![cfg(tokio_backend)]

use std::path::Path;
use std::time::Duration;

use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::CA_PROTO_WRITE_NOTIFY;
use epics_ca_rs::server::CaServer;

/// Run a server on this process's environment and put `values` to it, one by
/// one, with `after` run behind each reply.
fn put(values: &[f64], mut after: impl FnMut(f64)) {
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .unwrap();
    let server = rt
        .block_on(async {
            CaServer::builder()
                .port(0)
                .tcp_port(0)
                .pv("LOG:PV", EpicsValue::Double(0.0))
                .build()
                .await
        })
        .unwrap();
    let port = server.tcp_port();
    rt.spawn(async move { server.run().await });
    let mut client = raw_ca::connect_and_handshake(([127, 0, 0, 1], port).into());
    let sid = raw_ca::create_channel(&mut client, 1, "LOG:PV");
    for &value in values {
        client.send(&raw_ca::write_frame(CA_PROTO_WRITE_NOTIFY, sid, 7, value));
        client.expect(CA_PROTO_WRITE_NOTIFY, "the put's reply");
        after(value);
    }
}

fn until(what: &str, met: impl Fn() -> bool) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !met() {
        assert!(std::time::Instant::now() < deadline, "{what}");
        std::thread::sleep(Duration::from_millis(5));
    }
}

fn has_put(log: &Path, value: f64) -> bool {
    std::fs::read_to_string(log).is_ok_and(|log| {
        log.lines()
            .any(|l| l.contains("caput") && l.contains(&format!("\"value\":\"{value}\"")))
    })
}

#[test]
fn a_put_after_a_rotation_is_in_the_new_file() {
    // The parent's directory outlives the child, which reads its name.
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("audit.log");
    if own_process::rerun_with_env(&[
        ("EPICS_CAS_AUDIT_FILE", path.to_str()),
        ("EPICS_CAS_INTF_ADDR_LIST", Some("127.0.0.1")),
    ]) {
        return;
    }
    let log = std::env::var_os("EPICS_CAS_AUDIT_FILE").unwrap();
    let log = Path::new(&log);
    let old = log.with_extension("log.1");
    put(&[1.0, 2.0], |value| {
        until("the put is in the audit log", || has_put(log, value));
        if value == 1.0 {
            std::fs::rename(log, &old).unwrap();
        }
    });
    assert!(has_put(&old, 1.0) && !has_put(&old, 2.0));
}

#[test]
#[cfg(target_os = "linux")]
fn a_full_disk_is_said_on_the_console() {
    use epics_base_rs::runtime::log::errlog_add_listener;
    use std::sync::{Arc, Mutex};
    if own_process::rerun_with_env(&[
        ("EPICS_CAS_AUDIT_FILE", Some("/dev/full")),
        ("EPICS_CAS_INTF_ADDR_LIST", Some("127.0.0.1")),
    ]) {
        return;
    }
    let said = Arc::new(Mutex::new(String::new()));
    let to = said.clone();
    let _listener = errlog_add_listener(move |line: &str| to.lock().unwrap().push_str(line));
    put(&[1.0], |_| {
        until("the console says the audit log lost a line", || {
            said.lock().unwrap().contains(
                "audit log /dev/full: No space left on device (os error 28); records are lost\n",
            )
        })
    });
}
