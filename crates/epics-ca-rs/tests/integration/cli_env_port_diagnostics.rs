//! Regression tests (R17-16): `EPICS_CA_SERVER_PORT` /
//! `EPICS_CA_REPEATER_PORT` resolve through C `envGetInetPortConfigParam`
//! (`envSubr.c:397-424` on top of `envGetLongConfigParam`, `envSubr.c:303`)
//! — not `parse::<u16>()`.
//!
//! Transcript of the compiled C `caget` (epics-base bin/linux-x86_64),
//! `EPICS_CA_ADDR_LIST=127.0.0.1 EPICS_CA_AUTO_ADDR_LIST=NO caget -w 0.3 pv`:
//!
//! ```text
//! $ EPICS_CA_SERVER_PORT=3000 caget …          # also 70000, -1, 0
//! EPICS Environment "EPICS_CA_SERVER_PORT" out of range
//! Setting "EPICS_CA_SERVER_PORT" = 5064
//!
//! $ EPICS_CA_SERVER_PORT=abc caget …
//! Unable to find an integer in EPICS_CA_SERVER_PORT=abc
//! EPICS Environment "EPICS_CA_SERVER_PORT" integer fetch failed
//! setting "EPICS_CA_SERVER_PORT" = 5064
//!
//! $ EPICS_CA_SERVER_PORT= caget …              # empty: no "Unable to find" line
//! EPICS Environment "EPICS_CA_SERVER_PORT" integer fetch failed
//! setting "EPICS_CA_SERVER_PORT" = 5064
//!
//! $ EPICS_CA_SERVER_PORT='  5065' caget …      # sscanf leniency: silent
//! $ EPICS_CA_SERVER_PORT=5070x caget …         # sscanf leniency: silent
//! ```
//!
//! Pre-fix Rust took all of `3000`, `70000` (as a parse failure), `-1`, `0`
//! silently — a port below `IPPORT_USERRESERVED` was *honoured* — and
//! rejected the two lenient forms C accepts. Nothing was ever printed.
//!
//! The effective port is observed by pointing `EPICS_CA_ADDR_LIST` at a
//! bare `127.0.0.1` (so the resolved default port is what the SEARCH is
//! addressed to) and watching a UDP probe socket on that port. Never bind
//! 5064 here: a rejected port is proven by the SEARCH reaching a second,
//! spelled-out destination and not the probe.

use std::net::UdpSocket;
use std::process::Stdio;

const PV: &str = "R17-16:NO-SUCH-PV";

/// UDP probe on an ephemeral port.
fn probe() -> (UdpSocket, u16) {
    let sock = UdpSocket::bind("127.0.0.1:0").expect("bind probe socket");
    let port = sock.local_addr().unwrap().port();
    // The kernel's ephemeral range is well above IPPORT_USERRESERVED (5000),
    // so the probe port is always a legal EPICS port.
    assert!(port > 5000, "ephemeral probe port {port} must be > 5000");
    (sock, port)
}

/// Run `caget-rs` for a PV nobody serves, with `EPICS_CA_SERVER_PORT=value`,
/// and return its stderr. The SEARCH goes to `127.0.0.1:<resolved port>`.
fn caget_stderr(var: &str, value: &str) -> String {
    let out = own_process::command(env!("CARGO_BIN_EXE_caget-rs"))
        .args(["-w", "0.5", PV])
        .env(var, value)
        .env("EPICS_CA_AUTO_ADDR_LIST", "NO")
        .env("EPICS_CA_ADDR_LIST", "127.0.0.1")
        .output()
        .expect("spawn caget-rs");
    String::from_utf8_lossy(&out.stderr).into_owned()
}

/// The next datagram at `sock` that searches for `pv`. Others come too: a
/// server of another test still sends its beacons to a port `sock` got after
/// that test's sink.
pub(crate) fn next_search(sock: &UdpSocket, pv: &str) -> std::io::Result<()> {
    let mut buf = [0u8; 1024];
    loop {
        let n = sock.recv(&mut buf)?;
        if buf[..n].windows(pv.len()).any(|w| w == pv.as_bytes()) {
            return Ok(());
        }
    }
}

/// Run `caget-rs` until `probe` has had `searches` SEARCHes, and return its
/// stderr. The test ends the wait, not `-w`: `caget-rs` opens its search
/// socket inside that window, so a slow interface lookup can use up a short
/// one before the first SEARCH.
fn caget_until_searched(
    value: &str,
    addr_list: &str,
    probe: &UdpSocket,
    searches: usize,
) -> String {
    probe
        .set_read_timeout(Some(fact_budget::FACT_BUDGET))
        .unwrap();
    let mut caget = own_process::command(env!("CARGO_BIN_EXE_caget-rs"))
        .args(["-w", &fact_budget::FACT_BUDGET.as_secs().to_string(), PV])
        .env("EPICS_CA_SERVER_PORT", value)
        .env("EPICS_CA_AUTO_ADDR_LIST", "NO")
        .env("EPICS_CA_ADDR_LIST", addr_list)
        .stdout(Stdio::null())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn caget-rs");
    let seen = (0..searches).try_for_each(|_| next_search(probe, PV));
    caget.kill().expect("end caget-rs");
    let out = caget.wait_with_output().expect("collect caget-rs");
    let err = String::from_utf8_lossy(&out.stderr).into_owned();
    if let Err(e) = seen {
        panic!(
            "EPICS_CA_SERVER_PORT={value:?}: no SEARCH at {}: {e}, stderr:\n{err}",
            probe.local_addr().unwrap()
        );
    }
    err
}

#[test]
fn out_of_range_server_port_prints_cs_two_lines_and_defaults() {
    // 3000 (below the 5000 floor), 70000 (above USHRT_MAX), -1 and 0.
    for bad in ["3000", "70000", "-1", "0"] {
        let err = caget_stderr("EPICS_CA_SERVER_PORT", bad);
        for line in [
            "EPICS Environment \"EPICS_CA_SERVER_PORT\" out of range",
            "Setting \"EPICS_CA_SERVER_PORT\" = 5064",
        ] {
            assert!(
                err.contains(line),
                "EPICS_CA_SERVER_PORT={bad}: missing {line:?} in stderr:\n{err}"
            );
        }
    }
}

#[test]
fn non_numeric_server_port_prints_cs_three_lines() {
    let err = caget_stderr("EPICS_CA_SERVER_PORT", "abc");
    for line in [
        "Unable to find an integer in EPICS_CA_SERVER_PORT=abc",
        "EPICS Environment \"EPICS_CA_SERVER_PORT\" integer fetch failed",
        "setting \"EPICS_CA_SERVER_PORT\" = 5064",
    ] {
        assert!(err.contains(line), "missing {line:?} in stderr:\n{err}");
    }
}

/// An empty value is NULL to `envGetConfigParamPtr`, so C skips the
/// "Unable to find an integer" line and prints only the fetch-failed pair.
#[test]
fn empty_server_port_skips_the_unable_to_find_line() {
    let err = caget_stderr("EPICS_CA_SERVER_PORT", "");
    assert!(
        !err.contains("Unable to find an integer"),
        "empty value must not print the sscanf line:\n{err}"
    );
    for line in [
        "EPICS Environment \"EPICS_CA_SERVER_PORT\" integer fetch failed",
        "setting \"EPICS_CA_SERVER_PORT\" = 5064",
    ] {
        assert!(err.contains(line), "missing {line:?} in stderr:\n{err}");
    }
}

/// C `udpiiu` resolves the repeater port once, in its constructor
/// (`udpiiu.cpp:168`), and every registration retry sends to the stored
/// `this->repeaterPort` — so a client prints the diagnostics exactly once,
/// not once per registration attempt.
///
/// `feature = "client"` only, unlike its `EPICS_CA_SERVER_PORT` siblings above,
/// and that is the whole condition: `CaClient::new_with_config` resolves the
/// repeater port under the feature alone, so an `exec_backend` client prints
/// this pair exactly as a `tokio_backend` one does — measured directly, not
/// inferred. `client-core` is the build that really has no repeater port to
/// resolve, because it binds no UDP socket for a repeater to fan beacons into,
/// and it still builds `caget-rs` and this file.
///
/// The gate read `ca_beacon_monitor` while the resolution was gated that way.
/// That cfg also asserts `tokio_backend`, which is a statement about the
/// executor rather than about whether an operator configured a repeater port,
/// so it silently excused the one target where a rejected value is hardest to
/// notice. Per-test rather than per-file: the server-port cases here hold on
/// every build.
#[cfg(feature = "client")]
#[test]
fn out_of_range_repeater_port_prints_cs_two_lines_once() {
    let err = caget_stderr("EPICS_CA_REPEATER_PORT", "3000");
    for line in [
        "EPICS Environment \"EPICS_CA_REPEATER_PORT\" out of range",
        "Setting \"EPICS_CA_REPEATER_PORT\" = 5065",
    ] {
        assert!(err.contains(line), "missing {line:?} in stderr:\n{err}");
        assert_eq!(
            err.matches(line).count(),
            1,
            "one resolution per client process, C prints {line:?} once:\n{err}"
        );
    }
}

/// `sscanf("%ld")` leniency: leading whitespace and a trailing garbage
/// suffix are accepted silently, and the port they yield is the one the
/// SEARCH is actually addressed to.
#[test]
fn lenient_values_are_silent_and_take_effect() {
    for spell in [
        |port: u16| port.to_string(),
        |port: u16| format!("  {port}"),
        |port: u16| format!("{port}x"),
    ] {
        let (sock, port) = probe();
        let value = spell(port);
        let err = caget_until_searched(&value, "127.0.0.1", &sock, 1);
        assert!(
            !err.contains("out of range") && !err.contains("integer fetch failed"),
            "EPICS_CA_SERVER_PORT={value:?} must resolve silently, stderr:\n{err}"
        );
    }
}

/// The rejected values do not reach the wire: the SEARCH is addressed to
/// the compiled default (5064), not to the rejected port.
#[test]
fn rejected_values_do_not_reach_the_probe_port() {
    let (rejected, port) = (1024..=5000)
        .rev()
        .find_map(|port| Some((UdpSocket::bind(("127.0.0.1", port)).ok()?, port)))
        .expect("a free UDP port at or below IPPORT_USERRESERVED");
    let (witness, witness_port) = probe();

    // Each round goes to the whole list in order, so the second SEARCH at the
    // witness comes after a complete round to the default port.
    let err = caget_until_searched(
        &port.to_string(),
        &format!("127.0.0.1 127.0.0.1:{witness_port}"),
        &witness,
        2,
    );
    assert!(
        err.contains("out of range"),
        "EPICS_CA_SERVER_PORT={port} must be diagnosed, stderr:\n{err}"
    );
    rejected.set_nonblocking(true).unwrap();
    assert!(
        next_search(&rejected, PV).is_err(),
        "EPICS_CA_SERVER_PORT={port} must not address the SEARCH to the rejected port"
    );
}
