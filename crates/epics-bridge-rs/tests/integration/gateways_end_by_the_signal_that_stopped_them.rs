//! SIGTERM stops a gateway as Ctrl-C does, through its own shutdown, and the
//! process then ends killed by it: status 143, as p4p's gateway. Ctrl-C alone
//! still ends with 0. A CA drain keeps the dual gateway's PVA half serving
//! until it is over.
//!
//! Linux only: whether the child has a handler yet is read from
//! `/proc/<pid>/status`.
#![cfg(all(feature = "dual-gateway-bin", tokio_backend, target_os = "linux"))]

use std::io::{BufRead, BufReader, Read};
use std::net::TcpStream;
use std::os::unix::process::ExitStatusExt;
use std::process::{Child, ExitStatus, Stdio};
use std::sync::mpsc::{self, Receiver};
use std::time::{Duration, Instant};

use fact_budget::FACT_BUDGET;

const PVA_GATEWAY: &str = env!("CARGO_BIN_EXE_pva-gateway-rs");
const DUAL_GATEWAY: &str = env!("CARGO_BIN_EXE_dual-gateway-rs");

const FLAGS: &[&str] = &[
    "-v",
    "--bind",
    "127.0.0.1",
    "--tcp-port",
    "0",
    "--udp-port",
    "0",
];
const DUAL_PVA: &[&str] = &[
    "-v",
    "--pva-bind",
    "127.0.0.1",
    "--pva-tcp-port",
    "0",
    "--pva-udp-port",
    "0",
];

struct Gateway {
    /// The working directory, where the CA half looks for its default files.
    _dir: tempfile::TempDir,
    child: Child,
    lines: Receiver<String>,
    seen: String,
}

impl Drop for Gateway {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

impl Gateway {
    fn start(exe: &str, args: &[&str], env: &[(&str, &str)]) -> Self {
        let dir = tempfile::tempdir().unwrap();
        let (console, out) = std::io::pipe().unwrap();
        let mut command = own_process::command(exe);
        command
            .args(args)
            .current_dir(&dir)
            .env("NO_COLOR", "1")
            .envs(env.iter().copied())
            .stdin(Stdio::null())
            .stdout(out.try_clone().unwrap())
            .stderr(out);
        let child = command.spawn().unwrap();
        drop(command);
        let (tx, lines) = mpsc::channel();
        std::thread::spawn(move || {
            for line in BufReader::new(console).lines() {
                let _ = tx.send(line.unwrap());
            }
        });
        Gateway {
            _dir: dir,
            child,
            lines,
            seen: String::new(),
        }
    }

    /// The first line holding `what`, printed already or not.
    fn line(&mut self, what: &str) -> String {
        loop {
            if let Some(line) = self.seen.lines().find(|l| l.contains(what)) {
                return line.to_string();
            }
            let line = self
                .lines
                .recv_timeout(FACT_BUDGET)
                .unwrap_or_else(|e| panic!("no {what:?} ({e}):\n{}", self.seen));
            self.seen += &line;
            self.seen.push('\n');
        }
    }

    fn catches(&self, sig: i32) -> bool {
        let status = std::fs::read_to_string(format!("/proc/{}/status", self.child.id())).unwrap();
        let mask = status
            .lines()
            .find_map(|l| l.strip_prefix("SigCgt:"))
            .unwrap();
        u64::from_str_radix(mask.trim(), 16).unwrap() & (1 << (sig - 1)) != 0
    }

    fn signal(&self, sig: i32) {
        let deadline = epics_base_rs::runtime::task::deadline_from_now(FACT_BUDGET).into_std();
        while !self.catches(sig) {
            assert!(Instant::now() < deadline, "no handler for {sig}");
            std::thread::sleep(Duration::from_millis(5));
        }
        // SAFETY: a signal to our own child, which has not been waited on.
        assert_eq!(unsafe { libc::kill(self.child.id() as i32, sig) }, 0);
    }

    /// How the gateway ended, and everything it printed.
    fn end(mut self) -> (ExitStatus, String) {
        loop {
            match self.lines.recv_timeout(FACT_BUDGET) {
                Ok(line) => {
                    self.seen += &line;
                    self.seen.push('\n');
                }
                Err(mpsc::RecvTimeoutError::Disconnected) => break,
                Err(e) => panic!("the gateway outlived the signal ({e}):\n{}", self.seen),
            }
        }
        (self.child.wait().unwrap(), std::mem::take(&mut self.seen))
    }
}

#[test]
fn a_gateway_shuts_down_on_sigterm_as_on_ctrl_c() {
    let dir = tempfile::tempdir().unwrap();
    let config = dir.path().join("gw.json");
    std::fs::write(
        &config,
        r#"{"version":1,"clients":[{"name":"c","provider":"pva"}],
            "servers":[{"name":"s","clients":["c"],"interface":"127.0.0.1",
                        "serverport":0,"bcastport":0}]}"#,
    )
    .unwrap();
    let json = ["-v", config.to_str().unwrap()];
    let dual_pva_only = [&["--no-ca"], DUAL_PVA].concat();

    for (exe, args, ready) in [
        (PVA_GATEWAY, FLAGS, "pva-gateway-rs listening tcp/"),
        (PVA_GATEWAY, &json, "1 downstream server(s)"),
        (DUAL_GATEWAY, &dual_pva_only, "PVA listener up"),
    ] {
        for sig in [libc::SIGTERM, libc::SIGINT] {
            let mut gateway = Gateway::start(exe, args, &[]);
            gateway.line(ready);
            gateway.signal(sig);
            let (status, console) = gateway.end();
            if sig == libc::SIGTERM {
                assert_eq!(status.signal(), Some(sig), "{exe} {args:?}: {console}");
                assert!(console.contains("SIGTERM received"), "{exe}: {console}");
            } else {
                assert_eq!(status.code(), Some(0), "{exe} {args:?}: {console}");
            }
        }
    }
}

#[test]
fn a_ca_drain_keeps_the_dual_gateways_pva_half_serving() {
    let args = [&["--ca-port", "0", "--ca-no-report"], DUAL_PVA].concat();
    let grace = Duration::from_secs(1);
    let mut gateway = Gateway::start(
        DUAL_GATEWAY,
        &args,
        &[
            ("EPICS_CAS_DRAIN_GRACE_SECS", "1"),
            ("EPICS_CAS_INTROSPECTION_ADDR", "127.0.0.1:0"),
        ],
    );
    let up = gateway.line("PVA listener up");
    let port: u16 = up
        .split_whitespace()
        .find_map(|w| w.strip_prefix("tcp="))
        .unwrap()
        .parse()
        .unwrap();
    let mut peer = TcpStream::connect(("127.0.0.1", port)).unwrap();
    peer.set_read_timeout(Some(FACT_BUDGET)).unwrap();
    // The CA server starts this one after its drain has claimed SIGTERM.
    gateway.line("introspection HTTP server listening");

    let sent = Instant::now();
    gateway.signal(libc::SIGTERM);
    let _ = peer.read_to_end(&mut Vec::new());
    let served = sent.elapsed();
    let (status, console) = gateway.end();
    assert!(served >= grace, "closed after {served:?}: {console}");
    assert_eq!(status.signal(), Some(libc::SIGTERM), "{console}");
    assert!(!console.contains("tearing down"), "{console}");
}
