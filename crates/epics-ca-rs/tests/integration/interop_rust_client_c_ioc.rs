//! Rust CA client ↔ C softIoc interop.
//!
//! These tests spawn a real `softIoc` (EPICS base reference IOC) and
//! exercise the Rust client against it. Skipped when softIoc is not
//! available (e.g. CI without EPICS install).
//!
//! Run with: `cargo test -p epics-ca-rs --test integration
//! interop_rust_client_c_ioc::`
//!
//! Both backends: the "no reactor running" this file used to record came from
//! the CA stack minting its spawn capability from the seam `Reactor` on a
//! build whose listeners are tokio's, not from anything the C `softIoc` side
//! does.

#![allow(clippy::disallowed_macros, reason = "tests may keep eprintln!")]
#![cfg(feature = "client-core")]

// RTEMS-EXEC-MODEL-ALLOW(10): measured, not argued — every case here is
// `#[ignore]`d, and all ten pass under `EPICS_RS_BUILD_EXEC_BACKEND=thread
// cargo nextest run --profile interop -p epics-ca-rs --run-ignored all`.

use std::time::Duration;

use c_ca_tools::{require_tool, spawn_softioc_on, spawn_softioc_with_acf_on};
use epics_base_rs::types::EpicsValue;

const TEST_DB: &str = "
record(ai, \"TEST:AI\") {
    field(VAL, \"42.0\")
    field(EGU, \"V\")
    field(PREC, \"3\")
}
record(stringin, \"TEST:STR\") {
    field(VAL, \"hello\")
}
record(longout, \"TEST:LOUT\") {
    field(VAL, \"0\")
}
record(waveform, \"TEST:WAV\") {
    field(NELM, \"10\")
    field(FTVL, \"DOUBLE\")
}
";

/// The port of the child's softIoc, which the parent holds for it, with the
/// child's client pointed there and `vars` beside; `None` in the parent.
fn rerun_on_held_ioc_port(vars: &[(&'static str, &str)]) -> Option<u16> {
    let [port] = named_port::rerun_holding_ports([named_port::HeldPort::tcp_and_udp], |ports| {
        let mut all = own_process::ca_search(ports);
        all.extend(vars.iter().map(|&(key, value)| (key, value.to_string())));
        all
    })?;
    Some(port)
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "spawns external libca softIoc; run with --include-ignored"]
async fn rust_client_can_caget_from_softioc() {
    let Some(port) = rerun_on_held_ioc_port(&[]) else {
        return;
    };
    require_tool("softIoc");
    let _ioc = spawn_softioc_on(TEST_DB, port);

    let client = epics_ca_rs::client::CaClient::new()
        .await
        .expect("CaClient");
    let ch = client.create_channel("TEST:AI");
    ch.wait_connected(fact_budget::FACT_BUDGET)
        .await
        .expect("connect");
    let (_, value) = ch
        .get_with_timeout(fact_budget::FACT_BUDGET)
        .await
        .expect("caget");
    let v = value.to_f64().expect("scalar");
    assert!((v - 42.0).abs() < 0.001, "got {v}, expected 42.0");
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "spawns external libca softIoc; run with --include-ignored"]
async fn rust_client_can_caput_to_softioc() {
    let Some(port) = rerun_on_held_ioc_port(&[]) else {
        return;
    };
    require_tool("softIoc");
    let _ioc = spawn_softioc_on(TEST_DB, port);

    let client = epics_ca_rs::client::CaClient::new()
        .await
        .expect("CaClient");
    let ch = client.create_channel("TEST:LOUT");
    ch.wait_connected(fact_budget::FACT_BUDGET)
        .await
        .expect("connect");
    eprintln!("test: connected, calling put");
    let put_res = ch
        .put_with_timeout(&EpicsValue::Long(1234), fact_budget::FACT_BUDGET)
        .await;
    eprintln!("test: put returned {:?}", put_res);
    put_res.expect("put");

    // Read back via Rust client to verify the IOC accepted the value.
    let (_, value) = ch
        .get_with_timeout(fact_budget::FACT_BUDGET)
        .await
        .expect("readback");
    assert_eq!(value.to_f64().unwrap_or(0.0) as i64, 1234);
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "spawns external libca softIoc; run with --include-ignored"]
async fn rust_client_monitors_softioc_changes() {
    let Some(port) = rerun_on_held_ioc_port(&[]) else {
        return;
    };
    require_tool("softIoc");
    let ioc = spawn_softioc_on(TEST_DB, port);

    let client = epics_ca_rs::client::CaClient::new()
        .await
        .expect("CaClient");
    let ch = client.create_channel("TEST:LOUT");
    ch.wait_connected(fact_budget::FACT_BUDGET)
        .await
        .expect("connect");

    let mut monitor = ch.subscribe().await.expect("subscribe");

    // Drain the initial snapshot (libca-style first-event).
    let _ = tokio::time::timeout(Duration::from_secs(2), monitor.recv()).await;

    // Drive value changes from a separate caput task.
    let addr_list = ioc.ca_addr_list();
    let server_port = ioc.udp_port;
    tokio::task::spawn_blocking(move || {
        for v in [10, 20, 30] {
            let _ = c_ca_tools::run_caput(&addr_list, server_port, "TEST:LOUT", &v.to_string());
            std::thread::sleep(Duration::from_millis(150));
        }
    });

    let mut last_seen = 0;
    let deadline = epics_libcom_rs::runtime::task::deadline_from_now(fact_budget::FACT_BUDGET);
    while epics_libcom_rs::runtime::task::Instant::now() < deadline {
        match tokio::time::timeout(Duration::from_millis(500), monitor.recv()).await {
            Ok(Some(Ok(snap))) => {
                last_seen = snap.value.to_f64().unwrap_or(0.0) as i64;
                if last_seen == 30 {
                    break;
                }
            }
            _ => continue,
        }
    }
    assert_eq!(last_seen, 30, "monitor never converged on final value");
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "spawns external libca softIoc; run with --include-ignored"]
async fn rust_client_handles_softioc_restart() {
    // Held across both IOCs: released between them, the number is any
    // socket's, and the second IOC loses it.
    let Some(port) = rerun_on_held_ioc_port(&[]) else {
        return;
    };
    require_tool("softIoc");

    let ioc1 = spawn_softioc_on(TEST_DB, port);

    let client = epics_ca_rs::client::CaClient::new()
        .await
        .expect("CaClient");
    let ch = client.create_channel("TEST:AI");
    ch.wait_connected(fact_budget::FACT_BUDGET)
        .await
        .expect("first connect");

    // Bring down the IOC, then immediately stand up a new one on the
    // same UDP port. The client should re-search and reconnect via
    // beacon-anomaly + reconnect logic.
    drop(ioc1);

    // Spawning a *new* IOC on the same port simulates a process restart, so
    // the number IS the subject here and a fresh candidate would be a
    // different test. `spawn_softioc_on` therefore fails on a steal rather
    // than retrying — and it waits for the IOC's own "up" line, where this
    // used to hand the reconnect budget a child that might never have bound.
    let ioc2 = spawn_softioc_on(TEST_DB, port);

    // Reconnection should complete within ~10s (reconnect lane backoff).
    let result = tokio::time::timeout(fact_budget::FACT_BUDGET, async {
        loop {
            if let Ok((_, value)) = ch.get_with_timeout(Duration::from_secs(2)).await
                && (value.to_f64().unwrap_or(0.0) - 42.0).abs() < 0.001
            {
                return;
            }
            tokio::time::sleep(Duration::from_millis(500)).await;
        }
    })
    .await;

    let console = ioc2.console();
    drop(ioc2);

    assert!(
        result.is_ok(),
        "did not reconnect after IOC restart; the second IOC said:\n{console}"
    );
}

/// A monitor lives across an IOC restart: the first IOC's death reaches it
/// as `Disconnected`, the error a get or put gives, and the second IOC's
/// value follows, as libca calls the subscription's handler with ECA_DISCONN
/// and keeps it installed (`cac.cpp:676-696`).
#[epics_macros_rs::epics_test]
#[ignore = "spawns external libca softIoc; run with --include-ignored"]
async fn rust_client_monitor_survives_softioc_restart() {
    let Some(port) = rerun_on_held_ioc_port(&[]) else {
        return;
    };
    require_tool("softIoc");
    let ioc1 = spawn_softioc_on(TEST_DB, port);

    let client = epics_ca_rs::client::CaClient::new()
        .await
        .expect("CaClient");
    let ch = client.create_channel("TEST:AI");
    ch.wait_connected(fact_budget::FACT_BUDGET)
        .await
        .expect("first connect");
    let mut monitor = ch.subscribe().await.expect("subscribe");
    let mut next = async || {
        epics_libcom_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, monitor.recv())
            .await
            .expect("a monitor event inside the budget")
            .expect("the subscription outlives the restart")
    };

    let first = next().await.map(|s| s.value);
    drop(ioc1);
    let lost = next().await.map(|s| s.value);
    let ioc2 = spawn_softioc_on(TEST_DB, port);
    let back = next().await.map(|s| s.value);

    let console = ioc2.console();
    drop((monitor, ch));
    client.shutdown().await;
    drop(ioc2);

    let is_42 =
        |v: &epics_ca_rs::CaResult<EpicsValue>| matches!(v, Ok(v) if v.to_f64() == Some(42.0));
    assert!(is_42(&first), "the first IOC's value: {first:?}");
    assert!(
        matches!(lost, Err(epics_ca_rs::CaError::Disconnected)),
        "the first IOC's death: {lost:?}"
    );
    assert!(
        is_42(&back),
        "the second IOC's value: {back:?}; the second IOC said:\n{console}"
    );
}

/// Stop or continue the IOC process; a stopped softIoc keeps its socket and
/// answers nothing, which is the echo-timeout path, not a circuit close.
fn signal(pid: u32, sig: &str) {
    let ok = own_process::command("kill")
        .args([sig, &pid.to_string()])
        .status()
        .expect("run kill")
        .success();
    assert!(ok, "kill {sig} {pid} failed");
}

/// One unresponsive → responsive cycle against a softIoc granting `acf`'s
/// rights. libca keeps the permits on an unresponsive circuit (only
/// `setServerAddressUnknown`, `nciu.cpp:184-195`, clears them, and
/// `tcpiiu::unresponsiveCircuitNotify` never calls it), so the rights
/// softIoc granted at connect are what the receiver is told before
/// `Connected` on recovery. Through the outage the channel answers the
/// no-rights its down edge reported, which deliberately differs from libca's
/// `ca_read_access` and `ca_write_access`: those answer the kept permits, and
/// the client's polled rights agree with its last event.
async fn rights_survive_an_unresponsive_circuit(port: u16, acf: &str) {
    use epics_ca_rs::client::ConnectionEvent;
    require_tool("softIoc");
    let ioc = spawn_softioc_with_acf_on("record(ao, \"RIGHTS:PV\") {}\n", acf, port);
    let client = epics_ca_rs::client::CaClient::new()
        .await
        .expect("CaClient");
    let (ch, mut rx) = client.create_channel_with_events("RIGHTS:PV", 0);
    // Every recv is bounded; the echo timeout is CONN_TMO + 5 s.
    let mut next = async || {
        tokio::time::timeout(fact_budget::FACT_BUDGET, rx.recv())
            .await
            .expect("connection event inside the budget")
            .expect("receiver open, not lagged")
    };
    let granted = match next().await {
        ConnectionEvent::AccessRightsChanged { read, write } => (read, write),
        other => panic!("softIoc's rights precede Connected, got {other:?}"),
    };
    assert_eq!(next().await, ConnectionEvent::Connected);

    signal(ioc.pid(), "-STOP");
    let down = (next().await, next().await);
    let rights = async || {
        ch.info()
            .await
            .ok()
            .map(|i| (i.access_rights.read, i.access_rights.write))
    };
    let outage = rights().await;
    signal(ioc.pid(), "-CONT");
    assert_eq!(
        down,
        (
            ConnectionEvent::Disconnected,
            ConnectionEvent::AccessRightsChanged {
                read: false,
                write: false
            }
        ),
        "C: disconnectNotify then accessRightsNotify(noRights), nciu.cpp:170-177"
    );
    assert_eq!(
        outage,
        Some((false, false)),
        "the rights read in the outage are the down edge's"
    );

    assert_eq!(
        next().await,
        ConnectionEvent::AccessRightsChanged {
            read: granted.0,
            write: granted.1
        },
        "recovery reports the rights softIoc granted, not the outage's no-rights"
    );
    assert_eq!(next().await, ConnectionEvent::Connected);
    assert_eq!(rights().await, Some(granted));
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "spawns external libca softIoc; run with --include-ignored"]
async fn a_write_right_held_across_an_unresponsive_circuit() {
    // The echo watchdog arms after EPICS_CA_CONN_TMO of silence.
    let Some(port) = rerun_on_held_ioc_port(&[("EPICS_CA_CONN_TMO", "1")]) else {
        return;
    };
    rights_survive_an_unresponsive_circuit(port, "ASG(DEFAULT) { RULE(1, WRITE) }").await;
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "spawns external libca softIoc; run with --include-ignored"]
async fn a_read_only_right_held_across_an_unresponsive_circuit() {
    // The echo watchdog arms after EPICS_CA_CONN_TMO of silence.
    let Some(port) = rerun_on_held_ioc_port(&[("EPICS_CA_CONN_TMO", "1")]) else {
        return;
    };
    rights_survive_an_unresponsive_circuit(port, "ASG(DEFAULT) { RULE(1, READ) }").await;
}

/// Subscribe before or during one unresponsive window, then caput after
/// recovery: the update must arrive. libca installs a subscription on an
/// unresponsive circuit at once (`isInstalledInServer` includes
/// `cs_unrespCircuit`, `nciu.h:370-377`), so softIoc answers the EVENT_ADD
/// it read on SIGCONT; nothing re-adds it at recovery.
async fn a_monitor_spans_an_unresponsive_window(port: u16, subscribe_during: bool) {
    use epics_ca_rs::client::ConnectionEvent;
    require_tool("softIoc");
    let ioc = spawn_softioc_on(TEST_DB, port);
    let client = epics_ca_rs::client::CaClient::new()
        .await
        .expect("CaClient");
    let (ch, mut rx) = client.create_channel_with_events("TEST:LOUT", 0);
    let mut next = async || {
        tokio::time::timeout(fact_budget::FACT_BUDGET, rx.recv())
            .await
            .expect("connection event inside the budget")
            .expect("receiver open, not lagged")
    };
    assert!(matches!(
        next().await,
        ConnectionEvent::AccessRightsChanged { .. }
    ));
    assert_eq!(next().await, ConnectionEvent::Connected);

    let mut monitor = None;
    if !subscribe_during {
        monitor = Some(ch.subscribe().await.expect("subscribe"));
    }
    signal(ioc.pid(), "-STOP");
    assert_eq!(next().await, ConnectionEvent::Disconnected);
    assert!(matches!(
        next().await,
        ConnectionEvent::AccessRightsChanged { .. }
    ));
    if subscribe_during {
        monitor = Some(ch.subscribe().await.expect("subscribe while unresponsive"));
    }
    signal(ioc.pid(), "-CONT");
    assert!(matches!(
        next().await,
        ConnectionEvent::AccessRightsChanged { .. }
    ));
    assert_eq!(next().await, ConnectionEvent::Connected);

    let (addr_list, port) = (ioc.ca_addr_list(), ioc.udp_port);
    let put = tokio::task::spawn_blocking(move || {
        c_ca_tools::run_caput(&addr_list, port, "TEST:LOUT", "77")
    });
    assert!(put.await.expect("caput task"), "caput after recovery");
    let mut monitor = monitor.expect("subscribed");
    let deadline = epics_libcom_rs::runtime::task::deadline_from_now(fact_budget::FACT_BUDGET);
    loop {
        let snap = epics_libcom_rs::runtime::task::timeout_at(deadline, monitor.recv())
            .await
            .expect("the post-recovery caput reaches the monitor")
            .expect("monitor open");
        if let Ok(snap) = snap
            && snap.value.to_f64() == Some(77.0)
        {
            break;
        }
    }
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "spawns external libca softIoc; run with --include-ignored"]
async fn a_monitor_made_before_an_unresponsive_window_sees_updates_after_it() {
    // The echo watchdog arms after EPICS_CA_CONN_TMO of silence.
    let Some(port) = rerun_on_held_ioc_port(&[("EPICS_CA_CONN_TMO", "1")]) else {
        return;
    };
    a_monitor_spans_an_unresponsive_window(port, false).await;
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "spawns external libca softIoc; run with --include-ignored"]
async fn a_monitor_made_inside_an_unresponsive_window_sees_updates_after_it() {
    // The echo watchdog arms after EPICS_CA_CONN_TMO of silence.
    let Some(port) = rerun_on_held_ioc_port(&[("EPICS_CA_CONN_TMO", "1")]) else {
        return;
    };
    a_monitor_spans_an_unresponsive_window(port, true).await;
}

/// `wait_connected` begun before the first connect, then again inside an
/// unresponsive window: both return at the next `Connected`. The second
/// must not return while softIoc is stopped, and must return at recovery —
/// the window keeps the circuit, so no `ChannelCreated` follows.
#[tokio::test(flavor = "multi_thread")]
#[ignore = "spawns external libca softIoc; run with --include-ignored"]
async fn wait_connected_inside_an_unresponsive_window_returns_at_recovery() {
    // The echo watchdog arms after EPICS_CA_CONN_TMO of silence.
    let Some(port) = rerun_on_held_ioc_port(&[("EPICS_CA_CONN_TMO", "1")]) else {
        return;
    };
    use epics_ca_rs::client::ConnectionEvent;
    require_tool("softIoc");
    let ioc = spawn_softioc_on(TEST_DB, port);
    let client = epics_ca_rs::client::CaClient::new()
        .await
        .expect("CaClient");
    let (ch, mut rx) = client.create_channel_with_events("TEST:LOUT", 0);
    ch.wait_connected(fact_budget::FACT_BUDGET)
        .await
        .expect("a waiter from before the first connect returns at it");
    let mut next = async || {
        tokio::time::timeout(fact_budget::FACT_BUDGET, rx.recv())
            .await
            .expect("connection event inside the budget")
            .expect("receiver open, not lagged")
    };
    assert!(matches!(
        next().await,
        ConnectionEvent::AccessRightsChanged { .. }
    ));
    assert_eq!(next().await, ConnectionEvent::Connected);

    signal(ioc.pid(), "-STOP");
    assert_eq!(next().await, ConnectionEvent::Disconnected);
    assert!(matches!(
        next().await,
        ConnectionEvent::AccessRightsChanged { .. }
    ));
    let waiter = {
        let ch = ch.clone();
        tokio::spawn(async move { ch.wait_connected(fact_budget::FACT_BUDGET).await })
    };
    tokio::time::sleep(Duration::from_millis(200)).await;
    let early = waiter.is_finished();
    signal(ioc.pid(), "-CONT");
    assert!(
        !early,
        "wait_connected returned while the circuit was unresponsive"
    );
    assert!(matches!(
        next().await,
        ConnectionEvent::AccessRightsChanged { .. }
    ));
    assert_eq!(next().await, ConnectionEvent::Connected);
    waiter
        .await
        .expect("waiter task")
        .expect("a waiter from inside the window returns at recovery");
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "spawns external libca softIoc; run with --include-ignored"]
async fn a_put_stores_its_number_or_fails_on_softioc() {
    let Some(port) = rerun_on_held_ioc_port(&[]) else {
        return;
    };
    require_tool("softIoc");
    let _ioc = spawn_softioc_on(&crate::a_put_stores_its_number_or_fails::db(), port);
    let client = epics_ca_rs::client::CaClient::new()
        .await
        .expect("CaClient");
    crate::a_put_stores_its_number_or_fails::check(&client).await;
    crate::a_put_stores_its_number_or_fails::check_many(&client, false).await;
}
