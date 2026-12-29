//! softioc-rs shows what its server warns of, on stderr alone, and a client
//! cannot fill that stream.
#![cfg(tokio_backend)]

use fact_budget::FACT_BUDGET;
use std::io::{ErrorKind, Read, Write};
use std::net::TcpStream;
use std::path::Path;
use std::process::{Child, Stdio};
use std::time::{Duration, Instant};

struct Killed(Child);

impl Drop for Killed {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

struct Said {
    out: String,
    err: String,
}

/// What softioc-rs prints from its start to its shell's `exit`, `clients` run
/// against its TCP port in between.
fn said(args: &[&str], env: &[(&str, &str)], clients: impl FnOnce(u16)) -> Said {
    said_until(args, env, clients, |ioc, _| exit(ioc))
}

fn exit(ioc: &mut Child) {
    ioc.stdin.take().unwrap().write_all(b"exit\n").unwrap();
}

/// [`said`], ended by `end`, which is given the file with stderr.
fn said_until(
    args: &[&str],
    env: &[(&str, &str)],
    clients: impl FnOnce(u16),
    end: impl FnOnce(&mut Child, &Path),
) -> Said {
    let dir = tempfile::tempdir().unwrap();
    let path = |name: &str| dir.path().join(name);
    let text = |name: &str| std::fs::read_to_string(path(name)).unwrap();
    std::fs::write(path("x.db"), "record(ai, \"X\") {}\n").unwrap();
    let repeater = named_port::HeldPort::udp();
    let mut ioc = own_process::command(env!("CARGO_BIN_EXE_softioc-rs"));
    ioc.args(["--port", "0"])
        .args(args)
        .arg("-d")
        .arg(path("x.db"))
        .env("EPICS_CA_REPEATER_PORT", repeater.port.to_string())
        .env("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1")
        .env("EPICS_CA_AUTO_ADDR_LIST", "NO")
        .env("EPICS_CA_ADDR_LIST", "127.0.0.1")
        .envs(env.iter().copied())
        .stdin(Stdio::piped())
        .stdout(std::fs::File::create(path("out")).unwrap())
        .stderr(std::fs::File::create(path("err")).unwrap());
    let mut ioc = Killed(own_process::between_spawns(|| ioc.spawn()).unwrap());
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    let port = loop {
        let err = text("err");
        let port = err.lines().find_map(|line| {
            let (_, port) = line.split_once("TCP on port ")?;
            port.split_once(',')?.0.parse().ok()
        });
        if let (Some(port), true) = (port, err.contains("iocRun: All initialization complete\n")) {
            break port;
        }
        assert!(Instant::now() < deadline, "no start: {err}");
        std::thread::sleep(Duration::from_millis(5));
    };
    clients(port);
    end(&mut ioc.0, &path("err"));
    while ioc.0.try_wait().unwrap().is_none() {
        assert!(Instant::now() < deadline, "no end: {}", text("err"));
        std::thread::sleep(Duration::from_millis(5));
    }
    Said {
        out: text("out"),
        err: text("err"),
    }
}

/// The address, none of `known`, of a client that sends `bytes` and is refused. The
/// port of a client that is gone may come again, so it is held then.
pub(crate) fn refused(port: u16, bytes: &[u8], known: &[String]) -> std::io::Result<String> {
    let mut held = Vec::new();
    let (mut circuit, address) = loop {
        let circuit = TcpStream::connect(("127.0.0.1", port))?;
        let address = circuit.local_addr()?.to_string();
        if !known.contains(&address) {
            break (circuit, address);
        }
        held.push(circuit);
    };
    circuit.set_read_timeout(Some(FACT_BUDGET))?;
    circuit.write_all(bytes)?;
    match circuit.read_to_end(&mut Vec::new()) {
        Err(e) if e.kind() != ErrorKind::ConnectionReset => Err(e),
        _ => Ok(address),
    }
}

#[test]
fn a_warning_is_on_stderr_and_a_client_that_only_leaves_is_not() {
    let leave = |port| {
        let mut circuit = TcpStream::connect(("127.0.0.1", port)).unwrap();
        circuit.write_all(&VERSION_AND_ECHO).unwrap();
        circuit.set_read_timeout(Some(FACT_BUDGET)).unwrap();
        let mut answer = [0; 32];
        circuit.read_exact(&mut answer).unwrap();
        assert_eq!(answer[17], VERSION_AND_ECHO[17]);
    };
    let without_ports = |text: &str| text.replace(|c: char| c.is_ascii_digit(), "");
    let quiet = said(&[], &[], leave);
    let missing = tempfile::tempdir().unwrap().path().join("audit.log");
    let missing = missing.to_str().unwrap();
    let warned = said(&[], &[("EPICS_CAS_AUDIT_FILE", missing)], leave);

    let (warnings, rest): (Vec<_>, Vec<_>) = warned
        .err
        .split_inclusive('\n')
        .partition(|line| line.starts_with("WARN  "));
    assert_eq!(warnings.len(), 1, "{}", warned.err);
    assert!(
        warnings[0].contains("EPICS_CAS_AUDIT_FILE: failed to open; audit disabled")
            && warnings[0].contains(missing),
        "{}",
        warned.err
    );
    let [rest, quiet_err] =
        [&rest.concat(), &quiet.err].map(|err| own_process::without_exit_waits(err));
    assert_eq!(without_ports(&rest), without_ports(&quiet_err));
    assert_eq!(warned.out, quiet.out);
    for level in ["INFO", "WARN", "ERROR"] {
        assert!(!quiet.err.contains(level), "{}", quiet.err);
    }
}

/// A DNS server that hangs or is gone is told of once for each thing that
/// failed, whichever way the process ends.
#[cfg(all(target_os = "linux", feature = "discovery-dns-update"))]
#[test]
fn a_failed_dns_registration_and_withdrawal_are_each_said_once() {
    use crate::ca_signal_exit::registered_in_dns::{Answer, Dns, is_an_add};

    type End = fn(&mut Child);

    fn signalled(ioc: &Child, signal: i32) {
        // SAFETY: the pid is of a child that has not been waited for.
        assert_eq!(unsafe { libc::kill(ioc.id() as i32, signal) }, 0);
    }
    /// What is said of DNS by an IOC that ends once `begun` returns.
    fn of_dns(server: &str, begun: impl FnOnce(&Path), end: End) -> Vec<String> {
        let options = [
            "--dns-update-server",
            server,
            "--dns-update-zone",
            "test.local.",
            "--dns-update-instance",
            "motor-ioc",
            "--dns-update-host",
            "ioc.test.local.",
        ];
        let said = said_until(
            &options,
            &[],
            |_| {},
            |ioc, err| {
                begun(err);
                end(ioc);
            },
        );
        let lines = said.err.lines().filter(|line| line.contains("DNS"));
        lines.map(str::to_owned).collect()
    }
    let failed = |line: &str, why| {
        let of = "DNS registration of \"motor-ioc\" in test.local. failed: ";
        line.contains(of) && line.contains(why)
    };
    let left = |line: &str, why| {
        let of = "DNS registration of \"motor-ioc\" in test.local. may still be in the zone: ";
        line.contains(of) && line.contains(why)
    };
    let ends: [(&str, End); 4] = [
        ("exit", exit),
        ("end of input", |ioc| drop(ioc.stdin.take())),
        ("SIGTERM", |ioc| signalled(ioc, libc::SIGTERM)),
        ("SIGINT", |ioc| signalled(ioc, libc::SIGINT)),
    ];

    std::thread::scope(|all| {
        for (way, end) in ends {
            // Longer than a process lives after its exit callbacks.
            const LATE: Duration = Duration::from_millis(400);
            for (answer, why) in [
                (Answer::Never, " in time"),
                (Answer::RefusedAfter(LATE), "Refused"),
                (Answer::ClosedAfter(LATE), "closed"),
            ] {
                all.spawn(move || {
                    let dns = Dns::start(move |message| match is_an_add(message) {
                        true => Answer::After(Duration::ZERO),
                        false => answer,
                    });
                    let said = of_dns(&dns.addr.to_string(), |_| dns.wait_for_an_add(), end);
                    let (last, earlier) = said.split_last().expect("nothing is said");
                    // Its look for an earlier run's record may fail before it ends.
                    let stale = "cannot delete the SRV record of an earlier run";
                    assert!(
                        earlier.len() <= 1
                            && earlier.iter().all(|line| line.contains(stale))
                            && left(last, why),
                        "{way}, registered, then {why}: {said:#?}"
                    );
                });
                all.spawn(move || {
                    let dns = Dns::start(move |_| answer);
                    let said = of_dns(&dns.addr.to_string(), |_| dns.wait_for_an_add(), end);
                    let (last, earlier) = said.split_last().expect("nothing is said");
                    // A signal comes before the first attempt has failed.
                    assert!(
                        earlier.len() <= 1
                            && earlier.iter().all(|line| failed(line, why))
                            && left(last, why),
                        "{way}, always {why}: {said:#?}"
                    );
                });
            }
            all.spawn(move || {
                let gone = named_port::HeldPort::tcp();
                let told = |err: &Path| {
                    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
                    while !std::fs::read_to_string(err).unwrap().contains(" failed: ") {
                        assert!(Instant::now() < deadline, "{way}: no failure is said");
                        std::thread::sleep(Duration::from_millis(5));
                    }
                };
                let said = of_dns(&format!("127.0.0.1:{}", gone.port), told, end);
                assert!(
                    matches!(&said[..], [first, last]
                        if failed(first, "refused") && left(last, "refused")),
                    "{way}, refused: {said:#?}"
                );
            });
        }
    });
}

/// CA_PROTO_VERSION at minor version 13 and CA_PROTO_ECHO.
pub(crate) const VERSION_AND_ECHO: [u8; 32] = {
    let mut requests = [0; 32];
    requests[7] = 13;
    requests[17] = 23;
    requests
};

/// CA_PROTO_VERSION with a priority over 99 ends its circuit
/// (`camessage.c:371-373`).
pub(crate) const BAD_VERSION: [u8; 16] = [0, 0, 0, 0, 0, 100, 0, 13, 0, 0, 0, 0, 0, 0, 0, 0];

#[test]
fn a_flood_of_bad_clients_ends_at_a_line_a_second() {
    let started = Instant::now();
    let said = said(&[], &[], |port| {
        let mut known = Vec::new();
        (0..300).for_each(|_| known.push(refused(port, &BAD_VERSION, &known).unwrap()));
    });
    assert_flood(&said, "VERSION priority 100", 300, started.elapsed());
}

#[cfg(feature = "experimental-rust-tls")]
#[test]
fn a_flood_of_failed_tls_handshakes_ends_at_a_line_a_second() {
    let made = rcgen::generate_simple_self_signed(vec!["ca-rs-test".into()]).unwrap();
    let dir = tempfile::tempdir().unwrap();
    let file = |name: &str, text: String| {
        let path = dir.path().join(name);
        std::fs::write(&path, text).unwrap();
        path.to_str().unwrap().to_owned()
    };
    let cert = file("cert.pem", made.cert.pem());
    let key = file("key.pem", made.key_pair.serialize_pem());
    let mut known = Vec::new();
    let started = Instant::now();
    let said = said(&["--tls-cert", &cert, "--tls-key", &key], &[], |port| {
        let circuit = TcpStream::connect(("127.0.0.1", port)).unwrap();
        known.push(circuit.local_addr().unwrap().to_string());
        drop(circuit);
        (0..300).for_each(|_| known.push(refused(port, &[0; 16], &known).unwrap()));
    });
    assert_flood(&said, "TLS handshake failed", 300, started.elapsed());
    let probe = &known[0];
    assert!(!said.err.contains(probe), "a probe is told: {}", said.err);
}

/// Of `count` failures the first 200 are said, each on one line, then at most
/// one a second within `took`.
fn assert_flood(said: &Said, what: &str, count: usize, took: Duration) {
    let warnings: Vec<_> = said
        .err
        .lines()
        .filter(|line| line.starts_with("WARN  epics_ca_rs::server::tcp: "))
        .collect();
    assert!(warnings.iter().all(|l| l.contains(what)), "{}", said.err);
    let most = 200 + took.as_secs() as usize + 1;
    assert!(
        (200..=most.min(count)).contains(&warnings.len()),
        "{} lines in {took:?}: {}",
        warnings.len(),
        said.err
    );
    let peers: std::collections::HashSet<_> = warnings
        .iter()
        .map(|line| line.split_once(" peer=").unwrap().1)
        .map(|line| line.split(' ').next().unwrap())
        .collect();
    assert_eq!(peers.len(), warnings.len(), "a peer is told twice");
    if warnings.len() < count {
        let notice = "WARN  more from epics_ca_rs::server::tcp held back (tcp.rs:";
        assert!(said.err.contains(notice), "{}", said.err);
    }
}
