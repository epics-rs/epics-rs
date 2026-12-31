//! Regression test (W10-B5): `cainfo`'s `Host:` line is the reverse-resolved
//! host name, not the dotted IP.
//!
//! C prints `ca_host_name(chid)` (`cainfo.c:101`), which reads the circuit's
//! `hostNameCache` — libcom's `ipAddrToA` (`osiSock.c:92-113`): `getnameinfo`
//! with `NI_NAMEREQD`, then `:<port>` appended, and the dotted IP only when the
//! address has no PTR record. Head-to-head against a softIoc on the loopback:
//!
//! ```text
//! C : Host:             localhost:5064
//! RS: Host:             127.0.0.1:5064        (pre-fix)
//! ```
//!
//! The port was printing the raw peer `SocketAddr`, so every `cainfo` on a
//! resolvable IOC differed from C on the field operators grep most.

#![cfg(tokio_backend)]
// …and `client`, because the reverse-resolved name IS the `hostname` module
// (`lib.rs`, `#[cfg(feature = "client")]`). `client-core` naming a peer by its
// dotted address is that feature's stated behaviour, not a regression, so this
// file asserts something only the full client claims.
#![cfg(feature = "client")]

use epics_base_rs::server::records::longout::LongoutRecord;
use epics_ca_rs::server::CaServer;
use fact_budget::FACT_BUDGET;
use serial_test::serial;
use std::time::{Duration, Instant};

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
#[serial]
async fn cainfo_prints_the_resolved_host_name() {
    // The server TAKES its port by binding it (`.port(0)` → read back
    // `udp_port()`); nothing probes a port and hands the number on.
    let server = CaServer::builder()
        .port(0)
        .record("TST:INFO", LongoutRecord::new(7))
        .record("TST:INFO2", LongoutRecord::new(8))
        .build()
        .await
        .expect("build CA server");
    let port = server.udp_port();
    // `Host:` names the CIRCUIT peer, so it carries the TCP port — a separate
    // ephemeral from the search port when the server binds `.port(0)`.
    let tcp_port = server.tcp_port();
    tokio::spawn(async move { server.run().await });

    // It waits 1 s for the name, which the resolver of a loaded machine can
    // take longer over: only a run that waited so long may show the address.
    let address = format!("127.0.0.1:{tcp_port}");
    let asked_from = Instant::now();
    let (stdout, hosts) = loop {
        let started = Instant::now();
        let out = tokio::task::spawn_blocking(move || {
            own_process::command(env!("CARGO_BIN_EXE_cainfo-rs"))
                .arg("-w")
                .arg(FACT_BUDGET.as_secs().to_string())
                .args(["TST:INFO", "TST:INFO2"])
                .env("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{port}"))
                .env("EPICS_CA_AUTO_ADDR_LIST", "NO")
                .env("EPICS_CA_SERVER_PORT", port.to_string())
                .output()
                .expect("spawn cainfo-rs")
        })
        .await
        .expect("cainfo-rs child joined");
        let ran = started.elapsed();

        let stdout = String::from_utf8_lossy(&out.stdout).into_owned();
        let hosts: Vec<String> = stdout
            .lines()
            .filter_map(|l| l.trim().strip_prefix("Host:"))
            .map(|host| host.trim().to_string())
            .collect();
        let waited = ran >= Duration::from_secs(1) && asked_from.elapsed() < FACT_BUDGET;
        if !(waited && hosts.contains(&address)) {
            break (stdout, hosts);
        }
    };
    let [host, other] = hosts.as_slice() else {
        panic!("not one `Host:` line for each PV: {stdout:?}");
    };
    assert_eq!(host, other, "one circuit, one name");

    // The port is still there — `ipAddrToA` appends `:%hu` to the NAME.
    let (name, p) = host.rsplit_once(':').expect("`<host>:<port>`");
    assert_eq!(p, tcp_port.to_string(), "{stdout:?}");
    // …and what precedes it is the name the resolver gave for 127.0.0.1, which
    // is the whole finding. Not pinned to the literal `localhost`: the PTR for
    // the loopback comes from the machine's own `/etc/hosts`.
    assert_ne!(
        name, "127.0.0.1",
        "C prints ca_host_name(chid), a reverse-resolved name (cainfo.c:101): {stdout:?}"
    );
    assert!(!name.is_empty(), "{stdout:?}");
}
