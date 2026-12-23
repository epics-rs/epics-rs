//! The `mdns` token of `EPICS_CA_DISCOVERY` gets one warning, and the client
//! starts with the tokens beside it.

// Only a `client` on the tokio backend reads the variable.
#![cfg(all(feature = "client", tokio_backend))]

use std::net::UdpSocket;
use std::process::Stdio;

use fact_budget::FACT_BUDGET;

#[test]
fn an_mdns_token_warns_once_and_leaves_the_others_in_force() {
    let listed = UdpSocket::bind("127.0.0.1:0").unwrap();
    listed.set_read_timeout(Some(FACT_BUDGET)).unwrap();
    let addr = listed.local_addr().unwrap();

    let mut caget = own_process::command(env!("CARGO_BIN_EXE_caget-rs"))
        .args(["-w", &FACT_BUDGET.as_secs().to_string(), "DISC:TOKENS"])
        .env("EPICS_CA_ADDR_LIST", "")
        .env("EPICS_CA_AUTO_ADDR_LIST", "NO")
        .env("EPICS_CA_DISCOVERY", format!("mdns static:{addr} mdns"))
        .stderr(Stdio::piped())
        .spawn()
        .expect("run caget-rs");
    let mut datagram = [0; 2048];
    let searched = listed.recv(&mut datagram);
    caget.kill().unwrap();
    let out = caget.wait_with_output().unwrap();

    let stderr = String::from_utf8_lossy(&out.stderr);
    let search = &datagram[..searched.unwrap_or_else(|e| panic!("no SEARCH: {e}; {stderr}"))];
    assert!(search.windows(11).any(|w| w == b"DISC:TOKENS"));
    assert_eq!(stderr.lines().count(), 1, "{stderr}");
    for told in [
        "\"mdns\"",
        "0.39.0",
        "EPICS_CA_ADDR_LIST",
        "EPICS_CA_NAME_SERVERS",
        "dnssd:",
    ] {
        assert!(stderr.contains(told), "{told} missing: {stderr}");
    }
}
