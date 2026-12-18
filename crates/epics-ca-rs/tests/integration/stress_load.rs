//! Load and failure-mode tests against a real C softIoc.
//!
//! These exercise the Rust client under conditions that would expose
//! state-machine / queue / lifecycle bugs:
//!
//! - Many concurrent channels
//! - Rapid create/clear cycles
//! - Burst of writes
//! - Slow consumer behind monitor coalescing
//!
//! Skipped when softIoc is unavailable.

#![cfg(feature = "client-core")]

// RTEMS-EXEC-MODEL-ALLOW(4): not run by the default nextest profile (default-filter excludes it).

use std::time::Duration;

use c_ca_tools::{require_tool, spawn_softioc_on};
use epics_base_rs::types::EpicsValue;

const STRESS_DB: &str = "
record(longout, \"S:0\") { field(VAL, \"0\") }
record(longout, \"S:1\") { field(VAL, \"0\") }
record(longout, \"S:2\") { field(VAL, \"0\") }
record(longout, \"S:3\") { field(VAL, \"0\") }
record(longout, \"S:4\") { field(VAL, \"0\") }
record(longout, \"S:5\") { field(VAL, \"0\") }
record(longout, \"S:6\") { field(VAL, \"0\") }
record(longout, \"S:7\") { field(VAL, \"0\") }
record(longout, \"S:8\") { field(VAL, \"0\") }
record(longout, \"S:9\") { field(VAL, \"0\") }
record(ai, \"COUNTER\") { field(VAL, \"0\") }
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
async fn many_concurrent_channels_connect() {
    let Some(port) = rerun_on_held_ioc_port(&[]) else {
        return;
    };
    require_tool("softIoc");
    let _ioc = spawn_softioc_on(STRESS_DB, port);

    let client = epics_ca_rs::client::CaClient::new()
        .await
        .expect("CaClient");

    // Open all 10 stress PVs concurrently.
    let channels: Vec<_> = (0..10)
        .map(|i| client.create_channel(format!("S:{i}")))
        .collect();

    // Wait for every one to connect.
    let mut connected = 0;
    for ch in &channels {
        if ch.wait_connected(fact_budget::FACT_BUDGET).await.is_ok() {
            connected += 1;
        }
    }
    assert_eq!(connected, 10, "not all channels connected");
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "spawns external libca softIoc; run with --include-ignored"]
async fn rapid_create_drop_cycles() {
    let Some(port) = rerun_on_held_ioc_port(&[]) else {
        return;
    };
    require_tool("softIoc");
    let _ioc = spawn_softioc_on(STRESS_DB, port);

    let client = epics_ca_rs::client::CaClient::new()
        .await
        .expect("CaClient");

    // Cycle: create channel, wait_connected, drop. 50 rounds.
    // Verifies no leak in coordinator state and that ClearChannel is
    // sent reliably.
    for round in 0..50 {
        let pv = format!("S:{}", round % 10);
        let ch = client.create_channel(&pv);
        ch.wait_connected(fact_budget::FACT_BUDGET)
            .await
            .unwrap_or_else(|e| panic!("round {round}: {e:?}"));
        drop(ch);
    }
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "spawns external libca softIoc; run with --include-ignored"]
async fn burst_of_writes_completes() {
    let Some(port) = rerun_on_held_ioc_port(&[]) else {
        return;
    };
    require_tool("softIoc");
    let _ioc = spawn_softioc_on(STRESS_DB, port);

    let client = epics_ca_rs::client::CaClient::new()
        .await
        .expect("CaClient");
    let ch = client.create_channel("S:0");
    ch.wait_connected(fact_budget::FACT_BUDGET)
        .await
        .expect("connect");

    // Fire 100 writes in tight succession.
    for i in 0..100i32 {
        ch.put_with_timeout(&EpicsValue::Long(i), fact_budget::FACT_BUDGET)
            .await
            .expect("put");
    }

    // Final readback should match the last written value.
    let (_, value) = ch
        .get_with_timeout(fact_budget::FACT_BUDGET)
        .await
        .expect("readback");
    assert_eq!(value.to_f64().unwrap_or(0.0) as i64, 99);
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "spawns external libca softIoc; run with --include-ignored"]
async fn monitor_keeps_up_with_high_update_rate() {
    let Some(port) = rerun_on_held_ioc_port(&[]) else {
        return;
    };
    require_tool("softIoc");
    let _ioc = spawn_softioc_on(STRESS_DB, port);

    let client = epics_ca_rs::client::CaClient::new()
        .await
        .expect("CaClient");
    let ch = client.create_channel("S:0");
    ch.wait_connected(fact_budget::FACT_BUDGET)
        .await
        .expect("connect");

    let mut monitor = ch.subscribe().await.expect("subscribe");

    // Drive 200 updates as fast as the IOC will accept.
    let writer_ch = client.create_channel("S:0");
    writer_ch
        .wait_connected(fact_budget::FACT_BUDGET)
        .await
        .expect("writer connect");

    let writer = tokio::spawn(async move {
        for v in 0..200i32 {
            let _ = writer_ch
                .put_with_timeout(&EpicsValue::Long(v), fact_budget::FACT_BUDGET)
                .await;
        }
    });

    // Drain monitor until we see the final value or timeout.
    let mut last: i64 = -1;
    let deadline = epics_libcom_rs::runtime::task::deadline_from_now(fact_budget::FACT_BUDGET);
    while epics_libcom_rs::runtime::task::Instant::now() < deadline {
        match tokio::time::timeout(Duration::from_millis(500), monitor.recv()).await {
            Ok(Some(Ok(snap))) => {
                last = snap.value.to_f64().unwrap_or(0.0) as i64;
                if last >= 199 {
                    break;
                }
            }
            _ => continue,
        }
    }
    let _ = writer.await;
    // Coalescing can drop intermediate values, but the LAST value must arrive.
    assert!(
        last >= 199,
        "monitor did not converge on final value (last={last})"
    );
}
