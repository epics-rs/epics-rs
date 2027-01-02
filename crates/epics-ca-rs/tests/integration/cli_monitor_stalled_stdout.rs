//! `camonitor` prints one ordered stream: a reader that stalls while the IOC
//! dies finds each PV's `*** disconnected` after all of its values, since C
//! prints from both handlers on one thread (`camonitor.c:108-190`). On that
//! thread too, the lines of different PVs stand in the order the IOC sent.

#![cfg(feature = "client")]
// `softioc-rs` serves through the async CA front-end, so it refuses to start
// on `exec_backend`.
#![cfg(tokio_backend)]

use std::io::{BufRead, BufReader, Read, Write};
use std::net::{Ipv4Addr, TcpListener, TcpStream};
use std::process::{Command, Stdio};

use c_ca_tools::{LineCollector, Reaped};
use epics_base_rs::types::DBR_TIME_DOUBLE;
use epics_ca_rs::DbFieldType;
use epics_ca_rs::protocol::{
    CA_PROTO_ACCESS_RIGHTS, CA_PROTO_CREATE_CHAN, CA_PROTO_ECHO, CA_PROTO_EVENT_ADD,
    CA_PROTO_SEARCH, CA_PROTO_VERSION, CaHeader, ECA_NORMAL,
};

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

fn camonitor_command(port: u16) -> Command {
    let mut command = own_process::command(env!("CARGO_BIN_EXE_camonitor-rs"));
    command
        .arg("-w")
        .arg(fact_budget::FACT_BUDGET.as_secs().to_string())
        .env("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{port}"))
        .env("EPICS_CA_AUTO_ADDR_LIST", "NO")
        .env("EPICS_CA_SERVER_PORT", port.to_string())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    command
}

fn camonitor(port: u16, pvs: &[&str]) -> Reaped {
    Reaped(
        camonitor_command(port)
            .args(pvs)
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

const CHAIN: [&str; 3] = ["CHAIN:A", "CHAIN:B", "CHAIN:C"];

/// A name server and IOC in one. Once `CHAIN` is monitored, each of its PVs in
/// turn gets the next of the numbers 1 to `last`, however slow the client is: an
/// IOC would merge values in place, ahead of older ones of other PVs.
fn serve_chain(mut circuit: TcpStream, last: u32) {
    let port = circuit.local_addr().expect("an address").port();
    let mut monitors = Vec::new();
    let mut head = [0u8; CaHeader::SIZE];
    while circuit.read_exact(&mut head).is_ok() {
        let req = CaHeader::from_bytes(&head).expect("a request header");
        let mut body = vec![0u8; req.postsize.into()];
        circuit.read_exact(&mut body).expect("the request's body");
        let mut reply = CaHeader::new(req.cmmd);
        let mut frames = Vec::new();
        match req.cmmd {
            CA_PROTO_VERSION => reply.count = 13,
            CA_PROTO_ECHO => {}
            CA_PROTO_SEARCH => {
                reply.data_type = port;
                reply.cid = u32::MAX;
                reply.available = req.available;
            }
            CA_PROTO_CREATE_CHAN => {
                let name = std::str::from_utf8(&body).expect("a name");
                let place = CHAIN
                    .iter()
                    .position(|pv| *pv == name.trim_end_matches('\0'));
                let mut rights = CaHeader::new(CA_PROTO_ACCESS_RIGHTS);
                rights.cid = req.cid;
                rights.available = 3;
                frames.extend_from_slice(&rights.to_bytes());
                reply.data_type = DbFieldType::Double as u16;
                reply.count = 1;
                reply.cid = req.cid;
                reply.available = place.expect("a PV of the chain") as u32;
            }
            CA_PROTO_EVENT_ADD => {
                assert_eq!(req.data_type, DBR_TIME_DOUBLE);
                monitors.push(req);
                if monitors.len() < CHAIN.len() {
                    continue;
                }
                monitors.sort_by_key(|monitor| monitor.cid);
                for (number, monitor) in (1..=last).zip(monitors.iter().cycle()) {
                    let mut event = *monitor;
                    event.cid = ECA_NORMAL;
                    event.count = 1;
                    event.postsize = 24;
                    frames.extend_from_slice(&event.to_bytes());
                    frames.extend_from_slice(&[0; 16]);
                    frames.extend_from_slice(&f64::from(number).to_be_bytes());
                }
                if circuit.write_all(&frames).is_err() {
                    return;
                }
                continue;
            }
            _ => continue,
        }
        frames.extend_from_slice(&reply.to_bytes());
        if circuit.write_all(&frames).is_err() {
            return;
        }
    }
}

#[test]
fn lines_of_several_pvs_stand_in_the_order_the_ioc_sent() {
    const LAST: u32 = 90;
    let server = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).expect("bind the server");
    let port = server.local_addr().expect("an address").port();
    std::thread::spawn(move || {
        for circuit in server.incoming() {
            let circuit = circuit.expect("a circuit");
            std::thread::spawn(move || serve_chain(circuit, LAST));
        }
    });
    let mut monitor = Reaped(
        camonitor_command(port)
            .env("EPICS_CA_NAME_SERVERS", format!("127.0.0.1:{port}"))
            .args(["-t", "n"])
            .args(CHAIN)
            .spawn()
            .expect("spawn camonitor-rs"),
    );
    let stdout = LineCollector::spawn(monitor.0.stdout.take().expect("piped stdout"));
    let number = |line: &str| line.split_whitespace().nth(1)?.parse::<u32>().ok();
    assert!(
        stdout.wait_for(fact_budget::FACT_BUDGET, |t| {
            t.lines().any(|line| number(line) == Some(LAST))
        }),
        "the last value never came: {:?}",
        stdout.text()
    );
    monitor.0.kill().expect("kill camonitor-rs");
    let _ = monitor.0.wait();

    let text = stdout.into_text();
    let mut before = 0;
    for line in text.lines() {
        let number = number(line).expect("a number");
        assert_eq!(number, before + 1, "{text}");
        assert!(
            line.starts_with(CHAIN[(number as usize - 1) % CHAIN.len()]),
            "{text}"
        );
        before = number;
    }
}
