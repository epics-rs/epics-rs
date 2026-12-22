//! C's gateway parent forks the next child after a `quitFlag` and is killed
//! by a `quitServerFlag` (`gateServer.cc:362-393`, `gateway.cc:1506-1560`).
#![cfg(all(feature = "ca-gateway-bin", tokio_backend, unix))]

use std::io::{BufRead, BufReader};
use std::net::{SocketAddr, TcpStream};
use std::os::unix::process::ExitStatusExt;
use std::process::{Child, ExitStatus, Stdio};
use std::sync::mpsc::{Receiver, channel};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::time::deadline_from_now;
use epics_ca_rs::protocol::CA_PROTO_WRITE;
use fact_budget::FACT_BUDGET;

struct Gateway {
    child: Child,
    console: Receiver<String>,
    seen: Vec<String>,
    port: named_port::HeldPort,
    _dir: tempfile::TempDir,
}

impl Gateway {
    fn supervised(restart_delay: &str) -> Self {
        let dir = tempfile::tempdir().unwrap();
        std::fs::write(
            dir.path().join("gateway.pvlist"),
            "EVALUATION ORDER ALLOW, DENY\ngw:.* ALLOW Operators 1\n",
        )
        .unwrap();
        std::fs::write(
            dir.path().join("gateway.access"),
            "ASG(DEFAULT) { RULE(1,READ) }\nASG(Operators) { RULE(1,WRITE) }\n",
        )
        .unwrap();
        let port = named_port::HeldPort::tcp_and_udp();
        let mut child = own_process::command(env!("CARGO_BIN_EXE_ca-gateway-rs"))
            .current_dir(dir.path())
            .env("RUST_LOG", "info")
            .env("NO_COLOR", "1")
            .args(["--port", &port.port.to_string()])
            .args(["--stats-prefix", "gw", "--workers", "2", "--no-report"])
            .args(["--supervised", "--restart-delay", restart_delay])
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn ca-gateway-rs");
        let (line, console) = channel();
        let stdout = BufReader::new(child.stdout.take().unwrap());
        std::thread::spawn(move || {
            for text in stdout.lines().map_while(Result::ok) {
                if line.send(text).is_err() {
                    return;
                }
            }
        });
        Self {
            child,
            console,
            seen: Vec::new(),
            port,
            _dir: dir,
        }
    }

    fn until_printed(&mut self, what: &str) {
        loop {
            let line = self.console.recv_timeout(FACT_BUDGET).unwrap_or_else(|e| {
                panic!("no {what:?} ({e}) after:\n{}", self.seen.join("\n"));
            });
            self.seen.push(line);
            if self.seen.last().unwrap().contains(what) {
                return;
            }
        }
    }

    /// Puts 1 to `flag` of the gateway that printed its start last.
    fn put(&mut self, flag: &str) {
        self.until_printed("ca-gateway-rs: starting");
        let addr = SocketAddr::from(([127, 0, 0, 1], self.port.port));
        let deadline = deadline_from_now(FACT_BUDGET);
        while let Err(e) = TcpStream::connect(addr) {
            assert!(Instant::now() < deadline, "nothing listens on {addr}: {e}");
            std::thread::sleep(Duration::from_millis(20));
        }
        let mut circuit = raw_ca::connect_and_handshake(addr);
        let sid = raw_ca::create_channel(&mut circuit, 1, flag);
        circuit.send(&raw_ca::write_frame(CA_PROTO_WRITE, sid, 1, 1.0));
        circuit.expect_closed("the gateway quits");
    }

    fn end(&mut self) -> ExitStatus {
        let deadline = deadline_from_now(FACT_BUDGET);
        loop {
            if let Some(status) = self.child.try_wait().unwrap() {
                return status;
            }
            assert!(Instant::now() < deadline, "ca-gateway-rs is still running");
            std::thread::sleep(Duration::from_millis(20));
        }
    }
}

impl Drop for Gateway {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

#[test]
fn quit_flag_starts_the_next_supervised_gateway_and_quit_server_flag_ends_them() {
    let mut gateway = Gateway::supervised("0");
    gateway.put("gw:quitFlag");
    gateway.put("gw:quitFlag");
    gateway.put("gw:quitServerFlag");
    assert!(gateway.end().success());
}

#[test]
fn a_supervisor_waiting_to_restart_ends_by_sigterm() {
    let mut gateway = Gateway::supervised("3600");
    gateway.put("gw:quitFlag");
    gateway.until_printed("supervise: scheduling restart");
    // SAFETY: the pid is this test's own child, not yet waited for.
    let sent = unsafe { libc::kill(gateway.child.id() as libc::pid_t, libc::SIGTERM) };
    assert_eq!(sent, 0);
    assert_eq!(gateway.end().signal(), Some(libc::SIGTERM));
}
