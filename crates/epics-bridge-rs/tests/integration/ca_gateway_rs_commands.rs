//! What `ca-gateway-rs` does as a process on its control flags and signals,
//! and on the default files of its working directory, as `dual-gateway-rs` too.
#![cfg(all(feature = "ca-gateway-bin", tokio_backend, unix))]

use std::io::{BufRead, BufReader, Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::os::unix::fs::PermissionsExt;
use std::os::unix::process::{CommandExt, ExitStatusExt};
use std::process::{Child, Command, ExitStatus, Stdio};
use std::sync::mpsc::{Receiver, channel};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::time::deadline_from_now;
use epics_base_rs::server::pv::{PvWrite, forward_at_once};
use epics_base_rs::types::EpicsValue;
#[cfg(target_os = "linux")]
use epics_ca_rs::protocol::{CA_DONT_REPLY, CA_PROTO_READ_NOTIFY, CA_PROTO_SEARCH};
use epics_ca_rs::protocol::{
    CA_MINOR_VERSION, CA_PROTO_ECHO, CA_PROTO_WRITE, CA_PROTO_WRITE_NOTIFY, CaHeader,
};
use epics_ca_rs::server::CaServer;
use epics_ca_rs::server::tcp::ServerConnectionEvent;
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
        Self::started_under(&[], args, files)
    }

    /// [`Self::started`] with `env` set.
    fn started_under(env: &[(&str, &str)], args: &[&str], files: &[(&str, &str)]) -> Self {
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
            .args(args)
            .envs(env.iter().copied());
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
            // macOS names its directory only to a process that can read it.
            let dir = match cfg!(target_vendor = "apple") {
                true => ".".into(),
                false => self.dir.path().canonicalize().unwrap(),
            };
            let dir = format!("dir={} ", dir.display());
            assert!(warned[0].contains(&dir), "{warned:?} not {dir}");
            let files = format!("files=\"{}\"", unnamed.join(", "));
            assert!(warned[0].contains(&files), "{warned:?} not {files}");
        }
        drop(self.connected());
    }

    fn until_printed(&mut self, what: &str) {
        let deadline = deadline_from_now(FACT_BUDGET);
        loop {
            let left = deadline.saturating_duration_since(Instant::now());
            let line = self.console.recv_timeout(left).unwrap_or_else(|e| {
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

/// A name whose searcher has left is looked up to its end, so what each holds
/// times how many there may be is what one client that asks for absent names,
/// closes its circuit and connects again can make a gateway take.
#[cfg(target_os = "linux")]
#[test]
fn absent_names_of_a_client_that_left_hold_little_memory() {
    const ROUNDS: u32 = 4;
    const NAMES: u32 = 1000;
    let mut gateway =
        Gateway::started(&["--connect-timeout", "3600", "--stats-interval", "1"], &[]);
    let status = format!("/proc/{}/status", gateway.child.id());
    let resident_kb = || -> u32 {
        let status = std::fs::read_to_string(&status).unwrap();
        let line = status.lines().find_map(|l| l.strip_prefix("VmRSS:"));
        let kb = line.unwrap().trim().trim_end_matches(" kB");
        kb.parse().unwrap()
    };
    let addr = gateway.connected().peer_addr().unwrap();
    let mut watch = raw_ca::connect_and_handshake(addr);
    let connecting = raw_ca::create_channel(&mut watch, 1, "gw:connecting");
    let before = resident_kb();
    for round in 0..ROUNDS {
        let mut circuit = raw_ca::connect_and_handshake(addr);
        let searches = (0..NAMES).flat_map(|cid| search(cid, &format!("gw:absent{round}.{cid}")));
        circuit.send(&searches.collect::<Vec<u8>>());
        let deadline = deadline_from_now(FACT_BUDGET);
        let mut looked_up = 0.0;
        while looked_up < f64::from((round + 1) * NAMES) {
            assert!(Instant::now() < deadline, "{looked_up} names looked up");
            std::thread::sleep(Duration::from_millis(100));
            watch.send(&raw_ca::read_notify_frame(connecting, 1));
            looked_up = raw_ca::payload_double(&watch.expect(CA_PROTO_READ_NOTIFY, "their number"));
        }
    }
    let each = (resident_kb() - before) as f64 / f64::from(ROUNDS * NAMES);
    assert!(each <= 14.0, "{each:.1} kB a name");
}

#[cfg(target_os = "linux")]
fn search(cid: u32, pv: &str) -> Vec<u8> {
    let mut name = pv.as_bytes().to_vec();
    name.resize((name.len() + 8) & !7, 0);
    let mut header = CaHeader::new(CA_PROTO_SEARCH);
    header.postsize = name.len() as u16;
    header.data_type = CA_DONT_REPLY;
    header.count = CA_MINOR_VERSION;
    header.cid = cid;
    header.available = cid;
    [&header.to_bytes()[..], &name].concat()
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

/// A FIFO nobody writes to, at `path`.
fn make_fifo(path: &std::path::Path) {
    let path = std::ffi::CString::new(path.to_str().unwrap()).unwrap();
    // SAFETY: `path` is NUL-terminated.
    assert_eq!(unsafe { libc::mkfifo(path.as_ptr(), 0o600) }, 0);
}

/// A FIFO nobody writes to ends the start, which an open of it would hold.
#[test]
fn a_fifo_for_a_default_file_ends_the_start() {
    for name in ["gateway.pvlist", "gateway.access", "gateway.command"] {
        let dir = tempfile::tempdir().unwrap();
        make_fifo(&dir.path().join(name));
        let port = named_port::HeldPort::tcp_and_udp();
        let mut program = own_process::command(CA_GATEWAY);
        program.args(["--port", &port.port.to_string(), "--no-report"]);
        let mut gateway = Gateway::spawned(program, dir, port);
        gateway.until_printed(&format!("{name}: not a regular file"));
        assert_eq!(gateway.end().code(), Some(1));
    }
}

/// The elements of `gw:held`: with 16 kB a put, a server that reads none has
/// the kernel's buffers full after some hundred.
const HELD_LEN: usize = 2000;

/// An upstream server whose array `gw:held` takes no put before
/// [`Self::release`].
struct HeldUpstream {
    port: u16,
    gate: Arc<tokio::sync::Semaphore>,
    /// The first element of each put it took.
    taken: Arc<Mutex<Vec<f64>>>,
    events: tokio::sync::broadcast::Receiver<ServerConnectionEvent>,
}

impl HeldUpstream {
    async fn started() -> Self {
        let mut server = CaServer::builder()
            .port(0)
            .pv(
                "gw:held",
                EpicsValue::DoubleArray(vec![0.0; HELD_LEN].into()),
            )
            .build()
            .await
            .expect("CA server");
        let gate = Arc::new(tokio::sync::Semaphore::new(0));
        let taken = Arc::new(Mutex::new(Vec::new()));
        let held = server.database().find_pv("gw:held").expect("its PV");
        held.set_write_hook({
            let (gate, taken) = (gate.clone(), taken.clone());
            Arc::new(move |put, _| {
                let (gate, taken) = (gate.clone(), taken.clone());
                Box::pin(async move {
                    drop(gate.acquire().await.expect("the gate is not closed"));
                    let PvWrite::Value(EpicsValue::DoubleArray(value)) = put else {
                        panic!("{put:?} put to gw:held");
                    };
                    taken.lock().unwrap().push(value[0]);
                    Ok(forward_at_once(|done| {
                        drop(done);
                        Ok(())
                    }))
                })
            })
        });
        let (port, events) = (server.udp_port(), server.connection_events());
        tokio::spawn(async move { server.run().await });
        Self {
            port,
            gate,
            taken,
            events,
        }
    }

    fn release(&self) {
        self.gate.add_permits(1);
    }

    /// The puts taken by the time the gateway's circuit has ended.
    async fn all_taken(mut self) -> Vec<f64> {
        let ended = async {
            while !matches!(
                self.events.recv().await.expect("the server runs"),
                ServerConnectionEvent::Disconnected(_)
            ) {}
        };
        tokio::time::timeout(FACT_BUDGET, ended)
            .await
            .expect("the gateway's circuit ends");
        std::mem::take(&mut self.taken.lock().unwrap())
    }
}

/// A put to `gw:held` with `value` first.
fn held_put(cmmd: u16, sid: u32, ioid: u32, value: f64) -> Vec<u8> {
    let mut header = CaHeader::new(cmmd);
    header.data_type = raw_ca::DBR_DOUBLE;
    header.count = HELD_LEN as u16;
    header.cid = sid;
    header.available = ioid;
    header
        .set_payload_size(8 * HELD_LEN, HELD_LEN as u32, CA_MINOR_VERSION)
        .unwrap();
    let mut frame = header.to_bytes().to_vec();
    frame.extend(value.to_be_bytes());
    frame.resize(frame.len() + 8 * (HELD_LEN - 1), 0);
    frame
}

/// A gateway to `upstream` logging every put, started with `args` too under
/// `env`, and a circuit to it with the id of its `gw:held`.
fn logging_puts(
    upstream: &HeldUpstream,
    env: &[(&str, &str)],
    args: &[&str],
) -> (Gateway, raw_ca::Circuit, u32) {
    let server = format!("127.0.0.1:{}", upstream.port);
    let mut all = vec!["--cip", &server, "--preload", "preload"];
    // The preload tries its name once.
    all.extend(["--connect-timeout", "3600"]);
    all.extend(["--putlog", "puts", "--putlog-all"]);
    all.extend(args);
    let mut gateway = Gateway::started_under(env, &all, &[("preload", "gw:held\n")]);
    gateway.until_printed("preloaded upstream PVs preloaded=1");
    let addr = gateway.connected().peer_addr().unwrap();
    let mut circuit = raw_ca::connect_and_handshake(addr);
    let sid = raw_ca::create_channel(&mut circuit, 1, "gw:held");
    (gateway, circuit, sid)
}

/// Puts to `gw:held`, the first elements counting up from 0, until the
/// gateway takes no more.
fn put_until_refused(circuit: &raw_ca::Circuit, sid: u32) {
    // not-a-wait: how long a put is refused before the gateway counts as
    // full; one that is not yet only makes the stop easier.
    let refused = Some(Duration::from_secs(1));
    circuit.stream().set_write_timeout(refused).unwrap();
    let mut sent = 0;
    while circuit
        .stream()
        .write_all(&held_put(CA_PROTO_WRITE, sid, 0, f64::from(sent)))
        .is_ok()
    {
        sent += 1;
        assert!(sent < 100_000, "the gateway goes on reading");
    }
}

/// The first element of each put with an outcome among `outcomes` in the
/// gateway's put log, in order of it.
fn logged(gateway: &Gateway, outcomes: &[&str]) -> Vec<f64> {
    let log = std::fs::read_to_string(gateway.dir.path().join("puts")).unwrap();
    let mut puts: Vec<f64> = log
        .lines()
        .filter(|line| outcomes.iter().any(|outcome| line.ends_with(outcome)))
        .map(|line| {
            let (_, value) = line.split_once(" gw:held [").expect(line);
            value.split(',').next().unwrap().parse().expect(line)
        })
        .collect();
    puts.sort_by(f64::total_cmp);
    puts
}

/// Every put a gateway forwarded reaches an upstream that reads again only
/// after the signal, and the put log.
async fn a_signal_loses_no_put(args: &[&str]) {
    for signal in [libc::SIGTERM, libc::SIGINT] {
        let upstream = HeldUpstream::started().await;
        let (mut gateway, circuit, sid) = logging_puts(&upstream, &[], args);
        put_until_refused(&circuit, sid);
        // As `timeout` does, which signals its child and then its group.
        gateway.signal(signal);
        gateway.signal(signal);
        gateway.until_printed("shutting down");
        upstream.release();
        assert_eq!(gateway.end().signal(), Some(signal));

        let taken = upstream.all_taken().await;
        let expected: Vec<_> = (0..taken.len()).map(|i| i as f64).collect();
        assert_eq!(taken, expected);
        assert_eq!(logged(&gateway, &["OK"]), taken);
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_signal_to_a_gateway_loses_no_put() {
    a_signal_loses_no_put(&[]).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_signal_to_a_supervised_gateway_loses_no_put() {
    a_signal_loses_no_put(&["--supervised"]).await;
}

/// The put callbacks an upstream never answers are in the put log as failed.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_signal_logs_the_put_callbacks_under_way() {
    const PUTS: u32 = 50;
    let env = [("EPICS_CA_CONN_TMO", "1")];
    for signal in [libc::SIGTERM, libc::SIGINT] {
        let upstream = HeldUpstream::started().await;
        let (mut gateway, mut circuit, sid) = logging_puts(&upstream, &env, &[]);
        for put in 0..PUTS {
            circuit.send(&held_put(CA_PROTO_WRITE_NOTIFY, sid, put, f64::from(put)));
        }
        circuit.send(&CaHeader::new(CA_PROTO_ECHO).to_bytes());
        circuit.expect(CA_PROTO_ECHO, "the gateway has read the puts");
        gateway.signal(signal);
        assert_eq!(gateway.end().signal(), Some(signal));

        let sent: Vec<_> = (0..PUTS).map(f64::from).collect();
        assert_eq!(logged(&gateway, &["FAILED"]), sent);
    }
}

/// A gateway that is stopping, held up by an upstream that takes no more puts,
/// ends at once by a second signal, `quitServerFlag` counting as none.
async fn a_second_signal_ends_the_stop(args: &[&str]) {
    for (first, second, drain) in [
        (Some(libc::SIGTERM), libc::SIGTERM, None),
        (Some(libc::SIGINT), libc::SIGTERM, None),
        (None, libc::SIGINT, None),
        (Some(libc::SIGTERM), libc::SIGTERM, Some("1")),
    ] {
        let upstream = HeldUpstream::started().await;
        let mut env = vec![("EPICS_CA_CONN_TMO", "3600")];
        env.extend(drain.map(|grace| ("EPICS_CAS_DRAIN_GRACE_SECS", grace)));
        let (mut gateway, circuit, sid) = logging_puts(&upstream, &env, args);
        put_until_refused(&circuit, sid);
        if let Some(first) = first {
            gateway.signal(first);
            gateway.until_printed("shutting down");
        } else {
            let addr = gateway.connected().peer_addr().unwrap();
            let mut circuit = raw_ca::connect_and_handshake(addr);
            let quit = raw_ca::create_channel(&mut circuit, 1, "gw:quitServerFlag");
            circuit.send(&raw_ca::write_frame(CA_PROTO_WRITE, quit, 1, 1.0));
            gateway.until_printed("quit_server=true");
        }
        let deadline = deadline_from_now(FACT_BUDGET);
        let status = loop {
            if let Some(status) = gateway.child.try_wait().unwrap() {
                break status;
            }
            assert!(Instant::now() < deadline, "the gateway is still running");
            gateway.signal(second);
            std::thread::sleep(Duration::from_millis(50));
        };
        assert_eq!(status.signal(), Some(second), "{first:?} {drain:?}");
    }
}

/// The FIFO at `path`, opened to write once a reader has it open.
fn until_read(path: &std::path::Path) -> std::fs::File {
    use std::os::unix::fs::OpenOptionsExt;
    let deadline = deadline_from_now(FACT_BUDGET);
    loop {
        let mut options = std::fs::OpenOptions::new();
        match options
            .write(true)
            .custom_flags(libc::O_NONBLOCK)
            .open(path)
        {
            Ok(writer) => return writer,
            Err(e) => {
                assert_eq!(e.raw_os_error(), Some(libc::ENXIO), "{e}");
                assert!(Instant::now() < deadline, "nobody reads {path:?}");
                std::thread::sleep(Duration::from_millis(20));
            }
        }
    }
}

/// The build waits for a pvlist nobody writes.
#[test]
fn a_signal_ends_a_gateway_still_being_built() {
    for args in [&[][..], &["--supervised"]] {
        for signal in [libc::SIGTERM, libc::SIGINT] {
            let dir = tempfile::tempdir().unwrap();
            let fifo = dir.path().join("fifo");
            make_fifo(&fifo);
            let args = [args, &["--pvlist", fifo.to_str().unwrap()]].concat();
            let mut gateway = Gateway::started(&args, &[]);
            let _writer = until_read(&fifo);
            gateway.signal(signal);
            assert_eq!(gateway.end().signal(), Some(signal), "{args:?}");
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_second_signal_ends_a_stopping_gateway() {
    a_second_signal_ends_the_stop(&[]).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_second_signal_ends_a_stopping_supervised_gateway() {
    a_second_signal_ends_the_stop(&["--supervised"]).await;
}
