//! `camonitor` prints one ordered stream: a reader that stalls while the IOC
//! dies finds each PV's `*** disconnected` after all of its values, since C
//! prints from both handlers on one thread (`camonitor.c:108-190`).

#![cfg(feature = "client")]
// `softioc-rs` serves through the async CA front-end, so it refuses to start
// on `exec_backend`.
#![cfg(tokio_backend)]

use std::io::{BufRead, BufReader};
use std::process::Stdio;

use c_ca_tools::{LineCollector, Reaped};

const PVS: [&str; 3] = ["STALL:A", "STALL:B", "STALL:C"];

/// `PVS` post a value of more than 4 kB ten times a second, and `STALL:N`
/// counts the scans.
fn start_ioc(dir: &std::path::Path) -> (Reaped, u16) {
    let zeros = vec!["0"; 2000].join(",");
    let mut db = String::from(
        "record(calc, \"STALL:N\") { field(SCAN, \".1 second\") field(CALC, \"VAL+1\") }\n",
    );
    for pv in PVS {
        db += &format!(
            "record(waveform, \"{pv}\") {{ field(SCAN, \".1 second\") field(FTVL, \"CHAR\") \
             field(NELM, \"2000\") field(INP, [{zeros}]) }}\n"
        );
    }
    let path = dir.join("stall.db");
    std::fs::write(&path, db).expect("write stall.db");
    let mut ioc = Reaped(
        own_process::command(env!("CARGO_BIN_EXE_softioc-rs"))
            .args(["-S", "--port", "0", "-d"])
            .arg(&path)
            .env("EPICS_CAS_BEACON_ADDR_LIST", "127.0.0.1:1")
            .stdout(Stdio::null())
            .stderr(Stdio::piped())
            .spawn()
            .expect("spawn softioc-rs"),
    );
    let mut reader = BufReader::new(ioc.0.stderr.take().expect("piped stderr"));
    let mut line = String::new();
    loop {
        line.clear();
        let n = reader.read_line(&mut line).expect("read softioc-rs banner");
        assert!(n > 0, "softioc-rs exited before announcing a port");
        if let Some((_, rest)) = line.split_once("UDP search on port ") {
            let digits: String = rest.chars().take_while(char::is_ascii_digit).collect();
            return (ioc, digits.parse().expect("a port"));
        }
    }
}

fn camonitor(port: u16, pvs: &[&str]) -> Reaped {
    Reaped(
        own_process::command(env!("CARGO_BIN_EXE_camonitor-rs"))
            .arg("-w")
            .arg(fact_budget::FACT_BUDGET.as_secs().to_string())
            .args(pvs)
            .env("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{port}"))
            .env("EPICS_CA_AUTO_ADDR_LIST", "NO")
            .env("EPICS_CA_SERVER_PORT", port.to_string())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .expect("spawn camonitor-rs"),
    )
}

#[test]
fn a_stalled_reader_finds_each_disconnect_after_the_values() {
    let dir = tempfile::tempdir().expect("tempdir");
    let (mut ioc, port) = start_ioc(dir.path());

    let mut stalled = camonitor(port, &PVS);
    let mut stdout = BufReader::new(stalled.0.stdout.take().expect("piped stdout"));
    let stderr = LineCollector::spawn(stalled.0.stderr.take().expect("piped stderr"));
    let mut text = String::new();
    while !PVS.iter().all(|pv| text.contains(pv)) {
        assert!(stdout.read_line(&mut text).expect("read a value") > 0);
    }

    // Nothing reads `stdout` now. 30 scans are over 360 kB, more than a pipe
    // holds, so values wait in camonitor-rs when the IOC dies.
    let mut counter = camonitor(port, &["STALL:N"]);
    let scans = LineCollector::spawn(counter.0.stdout.take().expect("piped stdout"));
    assert!(
        scans.wait_for(fact_budget::FACT_BUDGET, |t| t.lines().count() > 30),
        "the IOC never scanned 30 times: {:?}",
        scans.text()
    );
    ioc.0.kill().expect("kill softioc-rs");
    let _ = ioc.0.wait();
    assert!(
        stderr.wait_for(fact_budget::FACT_BUDGET, |t| t.contains("Source File:")),
        "camonitor-rs never saw the disconnect: {:?}",
        stderr.text()
    );

    let rest = LineCollector::spawn(stdout);
    assert!(
        rest.wait_for(fact_budget::FACT_BUDGET, |t| {
            t.matches("*** disconnected").count() == PVS.len()
        }),
        "a disconnect was never printed"
    );
    stalled.0.kill().expect("kill camonitor-rs");
    let _ = stalled.0.wait();
    let rest = rest.into_text();
    for pv in PVS {
        let last = rest
            .lines()
            .rfind(|line| line.starts_with(pv))
            .expect("a line of this PV");
        assert!(
            last.ends_with("*** disconnected"),
            "a value of {pv} was printed after its disconnect: {:.80}",
            last
        );
    }
}
