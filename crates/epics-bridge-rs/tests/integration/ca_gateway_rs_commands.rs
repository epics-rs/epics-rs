//! What `ca-gateway-rs` does as a process on its control flags and signals,
//! and on the default files of its working directory, as `dual-gateway-rs` too.
#![cfg(all(feature = "ca-gateway-bin", tokio_backend, unix))]

use std::io::{BufRead, BufReader, Read};
use std::net::{SocketAddr, TcpStream};
use std::os::unix::fs::PermissionsExt;
use std::os::unix::process::{CommandExt, ExitStatusExt};
use std::process::{Child, Command, ExitStatus, Stdio};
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
    dir: tempfile::TempDir,
    /// Files its options name.
    named: Option<tempfile::TempDir>,
}

const CA_GATEWAY: &str = env!("CARGO_BIN_EXE_ca-gateway-rs");

impl Gateway {
    fn supervised(restart_delay: &str) -> Self {
        Self::started(&["--supervised", "--restart-delay", restart_delay], &[])
    }

    /// Started with `args` in a directory holding `files`.
    fn started(args: &[&str], files: &[(&str, &str)]) -> Self {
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
        for (name, content) in files {
            std::fs::write(dir.path().join(name), content).unwrap();
        }
        let port = named_port::HeldPort::tcp_and_udp();
        let mut program = own_process::command(CA_GATEWAY);
        program
            .args(["--port", &port.port.to_string()])
            .args(["--stats-prefix", "gw", "--workers", "2", "--no-report"])
            .args(args);
        Self::spawned(program, dir, port)
    }

    /// `program` started in `dir`, to serve on `port`.
    fn spawned(mut program: Command, dir: tempfile::TempDir, port: named_port::HeldPort) -> Self {
        let mut child = program
            .current_dir(dir.path())
            .env("RUST_LOG", "info")
            .env("NO_COLOR", "1")
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn the gateway");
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
            dir,
            named: None,
        }
    }

    /// The gateway `program`, the CA options of which start with `--{prefix}`,
    /// serving from a directory it cannot search, with the files of the
    /// `named` options elsewhere.
    fn unsearchable(program: &str, prefix: &str, args: &[&str], named: &[&str]) -> Self {
        let dir = tempfile::tempdir().unwrap();
        let files = tempfile::tempdir().unwrap();
        let port = named_port::HeldPort::tcp_and_udp();
        let mut program = own_process::command(program);
        program
            .args([format!("--{prefix}port"), port.port.to_string()])
            .args([format!("--{prefix}stats-prefix"), "gw".to_string()])
            .arg(format!("--{prefix}no-report"))
            .args(args);
        for name in named {
            let file = files.path().join(name);
            let content = match *name {
                "pvlist" => "gw:.* ALLOW\n",
                "access" => "ASG(DEFAULT) { RULE(1,WRITE) }\n",
                _ => "",
            };
            std::fs::write(&file, content).unwrap();
            program.arg(format!("--{prefix}{name}")).arg(file);
        }
        // SAFETY: chmod is async-signal-safe. It runs in the child, already
        // in its working directory.
        unsafe {
            program.pre_exec(|| match libc::chmod(c".".as_ptr(), 0) {
                0 => Ok(()),
                _ => Err(std::io::Error::last_os_error()),
            });
        }
        let mut gateway = Self::spawned(program, dir, port);
        gateway.named = Some(files);
        gateway.starts_unsearched(named);
        gateway
    }

    /// The start under way ends in a gateway that serves, after one warning
    /// of the directory and the default files the options do not name, if any.
    fn starts_unsearched(&mut self, named: &[&str]) {
        let before = self.seen.len();
        self.until_printed("ca-gateway-rs: configuration files");
        let warned: Vec<_> = self.seen[before..]
            .iter()
            .filter(|line| line.contains("cannot be searched"))
            .collect();
        let unnamed: Vec<_> = ["pvlist", "access", "command"]
            .into_iter()
            .filter(|name| !named.contains(name))
            .map(|name| format!("gateway.{name}"))
            .collect();
        if unnamed.is_empty() {
            assert!(warned.is_empty(), "{warned:?}");
        } else {
            assert_eq!(warned.len(), 1, "{warned:?}");
            let dir = self.dir.path().canonicalize().unwrap();
            assert!(warned[0].contains(&format!("dir={} ", dir.display())));
            let files = format!("files=\"{}\"", unnamed.join(", "));
            assert!(warned[0].contains(&files), "{warned:?} not {files}");
        }
        drop(self.connected());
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

    /// A connection to the gateway once it listens.
    fn connected(&mut self) -> TcpStream {
        let addr = SocketAddr::from(([127, 0, 0, 1], self.port.port));
        let deadline = deadline_from_now(FACT_BUDGET);
        loop {
            let e = match TcpStream::connect(addr) {
                Ok(connection) => return connection,
                Err(e) => e,
            };
            let ended = self.child.try_wait().unwrap();
            assert_eq!(ended, None, "nothing listens on {addr}: {e}");
            assert!(Instant::now() < deadline, "nothing listens on {addr}: {e}");
            std::thread::sleep(Duration::from_millis(20));
        }
    }

    /// Puts 1 to `flag` of the gateway that printed its start last.
    fn put(&mut self, flag: &str) {
        self.until_printed("ca-gateway-rs: starting");
        self.put_to_the_serving(flag);
    }

    /// Puts 1 to `flag` of the gateway serving now.
    fn put_to_the_serving(&mut self, flag: &str) {
        let addr = self.connected().peer_addr().unwrap();
        let mut circuit = raw_ca::connect_and_handshake(addr);
        let sid = raw_ca::create_channel(&mut circuit, 1, flag);
        circuit.send(&raw_ca::write_frame(CA_PROTO_WRITE, sid, 1, 1.0));
        let closed = circuit.stream().read_to_end(&mut Vec::new());
        closed.expect("the gateway quits");
    }

    fn signal(&self, signal: libc::c_int) {
        // SAFETY: the pid is this test's own child, not yet waited for.
        let sent = unsafe { libc::kill(self.child.id() as libc::pid_t, signal) };
        assert_eq!(sent, 0);
    }

    fn end(&mut self) -> ExitStatus {
        let deadline = deadline_from_now(FACT_BUDGET);
        loop {
            if let Some(status) = self.child.try_wait().unwrap() {
                return status;
            }
            assert!(Instant::now() < deadline, "the gateway is still running");
            std::thread::sleep(Duration::from_millis(20));
        }
    }
}

impl Drop for Gateway {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
        // An unsearchable directory cannot be removed.
        let mode = std::fs::Permissions::from_mode(0o700);
        let _ = std::fs::set_permissions(self.dir.path(), mode);
    }
}

/// C's gateway parent forks the next child after a `quitFlag` and is killed
/// by a `quitServerFlag` (`gateServer.cc:362-393`, `gateway.cc:1506-1560`).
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
    gateway.signal(libc::SIGTERM);
    assert_eq!(gateway.end().signal(), Some(libc::SIGTERM));
}

/// A gateway whose preload waits on an upstream that never answers runs its
/// command file on a SIGUSR1 and its report on a SIGUSR2 (C catches both from
/// the start of `gateServer::mainLoop`, gateServer.cc:230).
#[test]
fn a_gateway_still_preloading_runs_the_commands_of_its_signals() {
    let mut gateway = Gateway::started(
        &["--preload", "preload", "--connect-timeout", "3600"],
        &[("preload", "gw:absent\n"), ("gateway.command", "AS\n")],
    );
    gateway.until_printed("SIGUSR1/SIGUSR2 handlers armed");
    gateway.signal(libc::SIGUSR1);
    gateway.until_printed("ca-gateway-rs: command output");
    gateway.signal(libc::SIGUSR2);
    gateway.until_printed("ca-gateway-rs: R2 report");
    assert!(
        !gateway.seen.iter().any(|l| l.contains("preloaded")),
        "the preload ended:\n{}",
        gateway.seen.join("\n")
    );
}

/// The options naming files a gateway is started with: none, some and all.
const NAMED: [&[&str]; 3] = [&[], &["access"], &["pvlist", "access", "command"]];

/// Root searches every directory.
fn skipped_as_root() -> bool {
    // SAFETY: geteuid cannot fail.
    let root = unsafe { libc::geteuid() } == 0;
    if root {
        epics_base_rs::stderr_println!("SKIPPED: directory modes do not bind root");
    }
    root
}

#[test]
fn a_gateway_starts_in_a_directory_it_cannot_search() {
    if skipped_as_root() {
        return;
    }
    for named in NAMED {
        Gateway::unsearchable(CA_GATEWAY, "", &[], named);
    }
}

#[test]
fn a_supervised_gateway_starts_and_restarts_in_a_directory_it_cannot_search() {
    if skipped_as_root() {
        return;
    }
    for named in NAMED {
        let args = ["--supervised", "--restart-delay", "0"];
        let mut gateway = Gateway::unsearchable(CA_GATEWAY, "", &args, named);
        // Without an access file every put is refused.
        if named.contains(&"access") {
            gateway.put_to_the_serving("gw:quitFlag");
            gateway.starts_unsearched(named);
        }
    }
}

#[cfg(feature = "dual-gateway-bin")]
#[test]
fn a_dual_gateway_starts_in_a_directory_it_cannot_search() {
    if skipped_as_root() {
        return;
    }
    let program = env!("CARGO_BIN_EXE_dual-gateway-rs");
    let args = [
        "--pva-bind=127.0.0.1",
        "--pva-tcp-port=0",
        "--pva-udp-port=0",
    ];
    for named in NAMED {
        Gateway::unsearchable(program, "ca-", &args, named);
    }
}

/// A FIFO nobody writes to ends the start, which an open of it would hold.
#[test]
fn a_fifo_for_a_default_file_ends_the_start() {
    for name in ["gateway.pvlist", "gateway.access", "gateway.command"] {
        let dir = tempfile::tempdir().unwrap();
        let fifo = std::ffi::CString::new(dir.path().join(name).to_str().unwrap()).unwrap();
        // SAFETY: `fifo` is a NUL-terminated path.
        assert_eq!(unsafe { libc::mkfifo(fifo.as_ptr(), 0o600) }, 0);
        let port = named_port::HeldPort::tcp_and_udp();
        let mut program = own_process::command(CA_GATEWAY);
        program.args(["--port", &port.port.to_string(), "--no-report"]);
        let mut gateway = Gateway::spawned(program, dir, port);
        gateway.until_printed(&format!("{name}: not a regular file"));
        assert_eq!(gateway.end().code(), Some(1));
    }
}
