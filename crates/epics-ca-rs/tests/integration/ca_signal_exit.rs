//! SIGTERM/SIGINT end a CA IOC killed by the signal, as they end C softIoc,
//! once the exit callbacks have run. The rust-only SIGTERM drain runs only
//! when `EPICS_CAS_DRAIN_GRACE_SECS` is set.
//!
//! One case per boundary: a server run alone or under `IocApplication`,
//! drain set or unset, SIGTERM or SIGINT, and an inherited `SIG_IGN`.
//!
//! Linux only: whether the child has a handler yet is read from
//! `/proc/<pid>/status`. The CA server is `tokio_backend` only.
#![cfg(all(target_os = "linux", tokio_backend))]

use std::io::{BufRead, BufReader};
use std::os::unix::process::ExitStatusExt;
use std::process::{ExitStatus, Stdio};
use std::sync::mpsc::Receiver;
use std::time::{Duration, Instant};

const DRAIN: &str = "EPICS_CAS_DRAIN_GRACE_SECS";
const AT_EXIT: &str = "ca-signal-exit: at exit";

/// The child IOC, killed when dropped so a failed assertion does not leave
/// it running.
struct Ioc(own_process::Running);

impl Drop for Ioc {
    fn drop(&mut self) {
        let _ = self.0.process().kill();
        let _ = self.0.process().wait();
    }
}

/// This test run again as the child, with the drain grace `drain` and
/// `ignore` at `SIG_IGN`.
fn spawn_child(test: &str, drain: Option<&str>, ignore: Option<i32>) -> (Ioc, Receiver<String>) {
    spawn_child_with(test, drain, ignore, &[])
}

/// [`spawn_child`] with `vars` set as well.
fn spawn_child_with(
    test: &str,
    drain: Option<&str>,
    ignore: Option<i32>,
    vars: &[(&str, String)],
) -> (Ioc, Receiver<String>) {
    let mut child = own_process::Child::new(test);
    let cmd = child.command();
    cmd.envs(vars.iter().map(|(k, v)| (k, v)));
    // Held open: at EOF the shell ends and the IOC exits, as C's does.
    cmd.stdin(Stdio::piped());
    if let Some(grace) = drain {
        cmd.env(DRAIN, grace);
    }
    if let Some(sig) = ignore {
        use std::os::unix::process::CommandExt;
        // SAFETY: `signal` is async-signal-safe.
        unsafe {
            cmd.pre_exec(move || {
                libc::signal(sig, libc::SIG_IGN);
                Ok(())
            });
        }
    }
    let mut child = Ioc(child.spawn());
    let (tx, rx) = std::sync::mpsc::channel();
    fn forward(out: impl std::io::Read + Send + 'static, tx: std::sync::mpsc::Sender<String>) {
        std::thread::spawn(move || {
            for line in BufReader::new(out).lines().map_while(Result::ok) {
                let _ = tx.send(line);
            }
        });
    }
    forward(child.0.process().stdout.take().unwrap(), tx.clone());
    forward(child.0.process().stderr.take().unwrap(), tx);
    (child, rx)
}

/// `sig`'s bit in the child's `field` line (`SigCgt`, `SigIgn`).
fn sig_bit(child: &mut Ioc, field: &str, sig: i32) -> bool {
    let status =
        std::fs::read_to_string(format!("/proc/{}/status", child.0.process().id())).unwrap();
    let mask = status
        .lines()
        .find_map(|l| l.strip_prefix(field)?.strip_prefix(':'))
        .unwrap();
    u64::from_str_radix(mask.trim(), 16).unwrap() & (1 << (sig - 1)) != 0
}

/// Wait until the child catches `sig`.
fn wait_caught(child: &mut Ioc, sig: i32) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(30));
    while !sig_bit(child, "SigCgt", sig) {
        assert!(Instant::now() < deadline, "the child never caught {sig}");
        std::thread::sleep(Duration::from_millis(10));
    }
}

fn kill(child: &mut Ioc, sig: i32) {
    // SAFETY: a signal to our own child's pid.
    assert_eq!(unsafe { libc::kill(child.0.process().id() as i32, sig) }, 0);
}

/// The child's status if it ends within `within`.
fn ended(child: &mut Ioc, within: Duration) -> Option<ExitStatus> {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(within);
    while Instant::now() < deadline {
        if let Some(st) = child.0.process().try_wait().unwrap() {
            return Some(st);
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    None
}

/// Check the child ends killed by `sig` within `within`, having run its
/// exit callbacks.
fn killed_by(mut child: Ioc, rx: &Receiver<String>, sig: i32, within: Duration) {
    let st = ended(&mut child, within).expect("the IOC outlived the signal");
    assert_eq!(st.signal(), Some(sig), "{st:?}");
    std::thread::sleep(Duration::from_millis(100));
    assert!(
        rx.try_iter().any(|l| l.contains(AT_EXIT)),
        "the exit callbacks did not run"
    );
}

fn at_exit() {
    epics_base_rs::runtime::exit::at_exit("ca_signal_exit", || println!("{AT_EXIT}"));
}

/// The child: a CA server run alone.
async fn standalone() {
    at_exit();
    let server = epics_ca_rs::server::CaServer::builder()
        .port(0)
        .tcp_port(0)
        .build()
        .await
        .unwrap();
    let _ = server.run().await;
    unreachable!("the server never stops");
}

/// A server alone, drain unset: `sig` ends it at once.
fn standalone_stopped_by(test: &str, sig: i32) {
    let (mut child, rx) = spawn_child(test, None, None);
    wait_caught(&mut child, sig);
    kill(&mut child, sig);
    killed_by(child, &rx, sig, Duration::from_secs(5));
}

#[epics_base_rs::epics_test]
async fn standalone_sigterm_without_drain_ends_at_once() {
    if own_process::is_child() {
        return standalone().await;
    }
    standalone_stopped_by(
        "ca_signal_exit::standalone_sigterm_without_drain_ends_at_once",
        libc::SIGTERM,
    );
}

/// An empty variable is an unset one, not a value that does not parse.
#[epics_base_rs::epics_test]
async fn standalone_sigterm_with_an_empty_drain_ends_at_once() {
    if own_process::is_child() {
        return standalone().await;
    }
    let (mut child, rx) = spawn_child(
        "ca_signal_exit::standalone_sigterm_with_an_empty_drain_ends_at_once",
        Some(""),
        None,
    );
    wait_caught(&mut child, libc::SIGTERM);
    kill(&mut child, libc::SIGTERM);
    killed_by(child, &rx, libc::SIGTERM, Duration::from_secs(5));
}

#[epics_base_rs::epics_test]
async fn standalone_sigint_ends_at_once() {
    if own_process::is_child() {
        return standalone().await;
    }
    standalone_stopped_by(
        "ca_signal_exit::standalone_sigint_ends_at_once",
        libc::SIGINT,
    );
}

/// Drain set to 1 s: the server outlives the SIGTERM for the grace, then
/// ends killed by it.
fn drains_then_ends(child: Ioc, rx: Receiver<String>) {
    let mut child = child;
    wait_caught(&mut child, libc::SIGTERM);
    kill(&mut child, libc::SIGTERM);
    assert_eq!(ended(&mut child, Duration::from_millis(400)), None);
    killed_by(child, &rx, libc::SIGTERM, Duration::from_secs(10));
}

#[epics_base_rs::epics_test]
async fn standalone_sigterm_with_drain_waits_the_grace() {
    if own_process::is_child() {
        return standalone().await;
    }
    let (child, rx) = spawn_child(
        "ca_signal_exit::standalone_sigterm_with_drain_waits_the_grace",
        Some("1"),
        None,
    );
    drains_then_ends(child, rx);
}

#[epics_base_rs::epics_test]
async fn standalone_sigint_with_drain_ends_at_once() {
    if own_process::is_child() {
        return standalone().await;
    }
    let (mut child, rx) = spawn_child(
        "ca_signal_exit::standalone_sigint_with_drain_ends_at_once",
        Some("30"),
        None,
    );
    wait_caught(&mut child, libc::SIGINT);
    kill(&mut child, libc::SIGINT);
    killed_by(child, &rx, libc::SIGINT, Duration::from_secs(5));
}

#[epics_base_rs::epics_test]
async fn standalone_keeps_an_inherited_sig_ign() {
    if own_process::is_child() {
        return standalone().await;
    }
    let (mut child, rx) = spawn_child(
        "ca_signal_exit::standalone_keeps_an_inherited_sig_ign",
        None,
        Some(libc::SIGINT),
    );
    wait_caught(&mut child, libc::SIGTERM);
    assert!(!sig_bit(&mut child, "SigCgt", libc::SIGINT));
    kill(&mut child, libc::SIGINT);
    assert_eq!(ended(&mut child, Duration::from_millis(500)), None);
    kill(&mut child, libc::SIGTERM);
    killed_by(child, &rx, libc::SIGTERM, Duration::from_secs(5));
}

/// The child: a CA IOC under `IocApplication`.
async fn ioc() {
    at_exit();
    epics_ca_rs::server::run_ca_ioc_app(
        epics_base_rs::server::ioc_app::IocApplication::new().port(0),
    )
    .await
    .unwrap();
    unreachable!("the IOC never stops");
}

#[epics_base_rs::epics_test]
async fn ioc_sigterm_without_drain_ends_at_once() {
    if own_process::is_child() {
        return ioc().await;
    }
    let (mut child, rx) = spawn_child(
        "ca_signal_exit::ioc_sigterm_without_drain_ends_at_once",
        None,
        None,
    );
    wait_caught(&mut child, libc::SIGTERM);
    kill(&mut child, libc::SIGTERM);
    killed_by(child, &rx, libc::SIGTERM, Duration::from_secs(5));
}

#[epics_base_rs::epics_test]
async fn ioc_sigterm_with_drain_waits_the_grace() {
    if own_process::is_child() {
        return ioc().await;
    }
    let (child, rx) = spawn_child(
        "ca_signal_exit::ioc_sigterm_with_drain_waits_the_grace",
        Some("1"),
        None,
    );
    drains_then_ends(child, rx);
}

#[epics_base_rs::epics_test]
async fn ioc_sigint_with_drain_ends_at_once() {
    if own_process::is_child() {
        return ioc().await;
    }
    let (mut child, rx) = spawn_child(
        "ca_signal_exit::ioc_sigint_with_drain_ends_at_once",
        Some("30"),
        None,
    );
    wait_caught(&mut child, libc::SIGINT);
    kill(&mut child, libc::SIGINT);
    killed_by(child, &rx, libc::SIGINT, Duration::from_secs(5));
}

/// A server that leaves on a signal takes back the DNS records it registered,
/// as one that is dropped does.
#[cfg(feature = "discovery-dns-update")]
mod registered_in_dns {
    use super::*;

    use std::io::{Read, Write};
    use std::net::{SocketAddr, TcpListener, TcpStream};
    use std::sync::mpsc::Sender;

    use epics_base_rs::server::db_server::{serving_mark, serving_or_ended};
    use epics_base_rs::server::ioc_app::IocApplication;
    use epics_ca_rs::server::{CaServer, CaServerBuilder, RSRV_SERVER};
    use hickory_proto::op::{Message, ResponseCode};
    use hickory_proto::rr::{DNSClass, RecordType};

    const DNS: &str = "CA_SIGNAL_EXIT_DNS";
    const SERVING: &str = "ca-signal-exit: serving";

    /// A DNS server that accepts every UPDATE, and the records each deletes
    /// by value.
    fn dns() -> (SocketAddr, Receiver<Vec<RecordType>>) {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            for conn in listener.incoming().map_while(Result::ok) {
                let tx = tx.clone();
                std::thread::spawn(move || accept_updates(conn, tx));
            }
        });
        (addr, rx)
    }

    fn accept_updates(mut conn: TcpStream, deleted: Sender<Vec<RecordType>>) {
        let mut len = [0; 2];
        while conn.read_exact(&mut len).is_ok() {
            let mut update = vec![0; usize::from(u16::from_be_bytes(len))];
            conn.read_exact(&mut update).unwrap();
            let update = Message::from_vec(&update).unwrap();
            let types = update
                .name_servers()
                .iter()
                .filter(|record| record.dns_class() == DNSClass::NONE)
                .map(|record| record.record_type())
                .collect();
            let _ = deleted.send(types);
            let accepted = Message::error_msg(update.id(), update.op_code(), ResponseCode::NoError)
                .to_vec()
                .unwrap();
            let len = u16::try_from(accepted.len()).unwrap().to_be_bytes();
            conn.write_all(&[&len[..], &accepted].concat()).unwrap();
        }
    }

    /// The child: `server`, registered with the parent's DNS server, and once
    /// it serves `then` on the task that runs it. Its exit callback ends when
    /// the parent says so.
    async fn serve_registered(
        server: CaServerBuilder,
        then: impl FnOnce(),
    ) -> epics_base_rs::error::CaResult<()> {
        epics_base_rs::runtime::exit::at_exit("ca_signal_exit", || {
            let _ = std::io::stdin().read_line(&mut String::new());
            println!("{AT_EXIT}");
        });
        let server = server
            .register_dns_update(epics_ca_rs::discovery::DnsRegistration {
                server: std::env::var(DNS).unwrap().parse().unwrap(),
                zone: "test.local.".into(),
                instance: "ca-signal-exit".into(),
                ..Default::default()
            })
            .build()
            .await?;
        let mark = serving_mark([RSRV_SERVER]);
        let mut run = std::pin::pin!(server.run());
        if let Some(ended) = serving_or_ended(&mark, &mut run).await {
            return ended;
        }
        println!("{SERVING}");
        then();
        run.await
    }

    /// `end` the child, letting its exit callback end only once the records
    /// are deleted.
    fn unregistered(
        test: &str,
        drain: Option<&str>,
        end: impl FnOnce(&mut Ioc),
    ) -> (Ioc, Receiver<String>) {
        let (dns, deleted) = dns();
        let (mut child, rx) = spawn_child_with(test, drain, None, &[(DNS, dns.to_string())]);
        loop {
            let line = rx
                .recv_timeout(fact_budget::FACT_BUDGET)
                .expect("the server never served");
            if line.contains(SERVING) {
                break;
            }
        }
        end(&mut child);

        let mut left = vec![RecordType::SRV, RecordType::TXT, RecordType::PTR];
        while !left.is_empty() {
            let types = deleted
                .recv_timeout(fact_budget::FACT_BUDGET)
                .unwrap_or_else(|_| panic!("still registered after the end: {left:?}"));
            left.retain(|t| !types.contains(t));
        }
        let stdin = child.0.process().stdin.as_mut().unwrap();
        writeln!(stdin).unwrap();
        (child, rx)
    }

    fn stopped_by_sigterm(test: &str, drain: Option<&str>) {
        let (child, rx) = unregistered(test, drain, |child| kill(child, libc::SIGTERM));
        killed_by(child, &rx, libc::SIGTERM, Duration::from_secs(5));
    }

    #[epics_base_rs::epics_test]
    async fn a_server_run_alone_unregisters() {
        if own_process::is_child() {
            serve_registered(CaServer::builder().port(0).tcp_port(0), || ())
                .await
                .unwrap();
            unreachable!("the server never stops");
        }
        stopped_by_sigterm(
            "ca_signal_exit::registered_in_dns::a_server_run_alone_unregisters",
            None,
        );
    }

    #[test]
    fn a_server_whose_own_task_exits_unregisters() {
        if own_process::is_child() {
            with_a_write_open::child(async {
                serve_registered(CaServer::builder().port(0).tcp_port(0), || {
                    epics_base_rs::runtime::exit::exit(3)
                })
                .await
                .unwrap();
            });
        }
        let (mut child, _rx) = unregistered(
            "ca_signal_exit::registered_in_dns::a_server_whose_own_task_exits_unregisters",
            None,
            |_| (),
        );
        let status = ended(&mut child, fact_budget::FACT_BUDGET).expect("the IOC outlived its end");
        assert_eq!(status.code(), Some(3), "{status:?}");
    }

    #[epics_base_rs::epics_test]
    async fn a_drained_ioc_unregisters() {
        if own_process::is_child() {
            IocApplication::new()
                .port(0)
                .run(|config| async move {
                    let server = CaServerBuilder::serving(
                        config.db,
                        config.autosave_config,
                        config.autosave_manager,
                    );
                    serve_registered(server.port(0).tcp_port(0), || ()).await
                })
                .await
                .unwrap();
            unreachable!("the IOC never stops");
        }
        stopped_by_sigterm(
            "ca_signal_exit::registered_in_dns::a_drained_ioc_unregisters",
            Some("0"),
        );
    }
}

/// Whatever ends the process, the audit log says first what the server knows
/// of the writes it leaves behind.
mod with_a_write_open {
    use super::*;

    use std::io::Write;
    use std::net::SocketAddr;
    use std::sync::Arc;

    use epics_base_rs::runtime::exit;
    use epics_base_rs::runtime::task::Reactor;
    use epics_base_rs::server::ioc_app::IocApplication;
    use epics_base_rs::server::pv::{ProcessVariable, forward_at_once};
    use epics_base_rs::types::EpicsValue;
    use epics_ca_rs::audit::{AuditLogger, AuditSink, AuditWriter};
    use epics_ca_rs::protocol::CA_PROTO_WRITE_NOTIFY;
    use epics_ca_rs::server::{CaServer, CaServerBuilder};
    use fact_budget::FACT_BUDGET;

    const PV: &str = "LEFT:OPEN";
    const PORT: &str = "ca-signal-exit: port ";

    /// An audit log on a slow disk: a line that nobody waits for is lost with
    /// the process.
    struct SlowDisk;

    #[async_trait::async_trait]
    impl AuditWriter for SlowDisk {
        async fn write_line(&self, line: &str) {
            // not-a-wait: the time the disk takes
            tokio::time::sleep(Duration::from_millis(300)).await;
            println!("{line}");
        }
    }

    /// The child: an IOC whose `main` is `serve`.
    pub(super) fn child<F: Future<Output = ()>>(serve: F) -> ! {
        #[tokio::main]
        async fn ioc_main(serve: impl Future<Output = ()>) {
            serve.await
        }
        at_exit();
        ioc_main(serve);
        std::process::exit(0)
    }

    /// [`child`] on a runtime of `workers` threads.
    pub(super) fn child_on<F: Future<Output = ()>>(workers: usize, serve: F) -> ! {
        at_exit();
        tokio::runtime::Builder::new_multi_thread()
            .worker_threads(workers)
            .enable_all()
            .build()
            .unwrap()
            .block_on(serve);
        std::process::exit(0)
    }

    /// [`child`] on a runtime of the one thread that runs `serve`.
    pub(super) fn child_on_its_only_thread<F: Future<Output = ()>>(serve: F) -> ! {
        at_exit();
        tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap()
            .block_on(serve);
        std::process::exit(0)
    }

    /// Run `server` until a line comes in, and end the process from the task
    /// that runs it.
    pub(super) async fn exit_from_the_task_of(server: CaServer) {
        // `select!` drops a run it owns before it exits.
        let mut run = std::pin::pin!(server.run());
        tokio::select! {
            ended = &mut run => panic!("{ended:?}"),
            () = a_line_comes_in() => exit::exit(3),
        }
    }

    pub(super) async fn a_line_comes_in() {
        let line = || std::io::stdin().read_line(&mut String::new());
        let _ = tokio::task::spawn_blocking(line).await;
    }

    /// `server` with a PV that never gets ready, so it holds every write.
    async fn auditing(server: CaServerBuilder) -> CaServer {
        let log = AuditSink::Custom(Box::new(SlowDisk));
        let server = server
            .port(0)
            .tcp_port(0)
            .audit(AuditLogger::new(&Reactor::current().unwrap(), log))
            .build()
            .await
            .unwrap();
        let pv = ProcessVariable::new(PV, EpicsValue::Double(0.0)).pending();
        // Without a hook the PV itself takes the value, ready or not.
        pv.set_write_hook(Arc::new(|_value, _ctx| {
            Box::pin(async { Ok(forward_at_once(|_| Ok(()))) })
        }));
        server.database().add_simple_pv(pv).unwrap();
        println!("{PORT}{}", server.tcp_port());
        server
    }

    fn line_with(rx: &Receiver<String>, what: &str) -> String {
        loop {
            let line = rx
                .recv_timeout(FACT_BUDGET)
                .unwrap_or_else(|e| panic!("no line with {what:?}: {e}"));
            if line.contains(what) {
                return line;
            }
        }
    }

    /// Leave the child with a write open, `end` it, and check how it ended and
    /// that its audit log tells of the write.
    fn check(test: &str, end: fn(&mut Ioc), ended_by: fn(ExitStatus) -> bool) {
        let rest = ended_with_a_write_open(test, end, ended_by);
        let puts: Vec<_> = rest
            .iter()
            .filter(|line| line.contains("\"ev\":\"caput\""))
            .collect();
        assert!(
            matches!(&puts[..], [put] if put.contains("\"result\":\"unknown\"")),
            "{rest:?}"
        );
    }

    /// What the child printed from its `end` on.
    fn ended_with_a_write_open(
        test: &str,
        end: fn(&mut Ioc),
        ended_by: fn(ExitStatus) -> bool,
    ) -> Vec<String> {
        let (mut child, rx) = spawn_child(test, None, None);
        let port = line_with(&rx, PORT);
        let (_, port) = port.split_once(PORT).unwrap();
        let addr = SocketAddr::from(([127, 0, 0, 1], port.parse().unwrap()));
        let mut c = raw_ca::connect_and_handshake(addr);
        let sid = raw_ca::create_channel(&mut c, 1, PV);
        c.send(&raw_ca::write_frame(CA_PROTO_WRITE_NOTIFY, sid, 7, 1.0));
        // Answered behind the write, so the server holds it.
        raw_ca::create_channel(&mut c, 2, PV);
        for _ in 0..2 {
            line_with(&rx, "\"ev\":\"create_chan\"");
        }

        end(&mut child);
        let status = ended_within_the_budget(&mut child);
        assert!(ended_by(status), "{status:?}");
        let rest: Vec<String> = rx.iter().collect();
        assert!(rest.iter().any(|line| line.contains(AT_EXIT)), "{rest:?}");
        rest
    }

    pub(super) fn ended_within_the_budget(child: &mut Ioc) -> ExitStatus {
        ended(child, FACT_BUDGET).expect("the IOC outlived its end")
    }

    pub(super) fn sigterm(child: &mut Ioc) {
        wait_caught(child, libc::SIGTERM);
        kill(child, libc::SIGTERM);
    }

    pub(super) fn by_sigterm(status: ExitStatus) -> bool {
        status.signal() == Some(libc::SIGTERM)
    }

    #[test]
    fn sigterm_ends_a_server_run_alone() {
        if own_process::is_child() {
            child(async {
                let server = auditing(CaServer::builder()).await;
                server.run().await.unwrap();
            });
        }
        check(
            "ca_signal_exit::with_a_write_open::sigterm_ends_a_server_run_alone",
            sigterm,
            by_sigterm,
        );
    }

    #[test]
    fn sigterm_ends_an_ioc() {
        if own_process::is_child() {
            child(async {
                let ioc = IocApplication::new().port(0).run(|config| async move {
                    let server = CaServerBuilder::serving(
                        config.db,
                        config.autosave_config,
                        config.autosave_manager,
                    );
                    auditing(server).await.run().await
                });
                ioc.await.unwrap();
            });
        }
        check(
            "ca_signal_exit::with_a_write_open::sigterm_ends_an_ioc",
            sigterm,
            by_sigterm,
        );
    }

    #[test]
    fn the_shell_ends() {
        if own_process::is_child() {
            child(async {
                let server = auditing(CaServer::builder()).await;
                server.run_with_shell(|_| {}).await.unwrap();
                exit::call_at_exits();
            });
        }
        check(
            "ca_signal_exit::with_a_write_open::the_shell_ends",
            |child| drop(child.0.process().stdin.take()),
            |status| status.code() == Some(0),
        );
    }

    pub(super) fn exit_on_a_line() -> ! {
        let _ = std::io::stdin().read_line(&mut String::new());
        exit::exit(3)
    }

    pub(super) fn a_line(child: &mut Ioc) {
        writeln!(child.0.process().stdin.as_mut().unwrap()).unwrap();
    }

    /// The caller's status, not that of a `main` that returns because its
    /// server stopped.
    pub(super) fn by_exit(status: ExitStatus) -> bool {
        status.code() == Some(3)
    }

    #[test]
    fn a_thread_exits_the_process() {
        if own_process::is_child() {
            child(async {
                let server = auditing(CaServer::builder()).await;
                std::thread::spawn(|| exit_on_a_line());
                server.run().await.unwrap();
            });
        }
        check(
            "ca_signal_exit::with_a_write_open::a_thread_exits_the_process",
            a_line,
            by_exit,
        );
    }

    #[test]
    fn the_only_worker_exits_the_process() {
        if own_process::is_child() {
            child_on(1, async {
                let server = auditing(CaServer::builder()).await;
                tokio::spawn(async {
                    a_line_comes_in().await;
                    exit::exit(3)
                });
                server.run().await.unwrap();
            });
        }
        check(
            "ca_signal_exit::with_a_write_open::the_only_worker_exits_the_process",
            a_line,
            by_exit,
        );
    }

    #[test]
    fn the_task_of_the_server_exits_the_process() {
        if own_process::is_child() {
            child(async {
                exit_from_the_task_of(auditing(CaServer::builder()).await).await;
            });
        }
        check(
            "ca_signal_exit::with_a_write_open::the_task_of_the_server_exits_the_process",
            a_line,
            by_exit,
        );
    }

    /// `block_in_place`, which lets a worker wait, panics there.
    #[test]
    fn a_local_set_exits_the_process() {
        if own_process::is_child() {
            child(async {
                let server = auditing(CaServer::builder()).await;
                tokio::task::LocalSet::new()
                    .run_until(exit_from_the_task_of(server))
                    .await;
            });
        }
        check(
            "ca_signal_exit::with_a_write_open::a_local_set_exits_the_process",
            a_line,
            by_exit,
        );
    }

    #[test]
    fn a_local_task_exits_the_process() {
        if own_process::is_child() {
            child(async {
                let server = auditing(CaServer::builder()).await;
                let exits = async {
                    let run = tokio::task::spawn_local(exit_from_the_task_of(server));
                    run.await.unwrap();
                };
                tokio::task::LocalSet::new().run_until(exits).await;
            });
        }
        check(
            "ca_signal_exit::with_a_write_open::a_local_task_exits_the_process",
            a_line,
            by_exit,
        );
    }

    #[test]
    fn a_blocking_task_beside_the_only_thread_exits_the_process() {
        if own_process::is_child() {
            child_on_its_only_thread(async {
                let server = auditing(CaServer::builder()).await;
                tokio::task::spawn_blocking(|| exit_on_a_line());
                server.run().await.unwrap();
            });
        }
        check(
            "ca_signal_exit::with_a_write_open::\
             a_blocking_task_beside_the_only_thread_exits_the_process",
            a_line,
            by_exit,
        );
    }

    /// Nothing can write the audit log then, but the process does end.
    #[test]
    fn the_only_thread_exits_the_process() {
        if own_process::is_child() {
            child_on_its_only_thread(async {
                exit_from_the_task_of(auditing(CaServer::builder()).await).await;
            });
        }
        ended_with_a_write_open(
            "ca_signal_exit::with_a_write_open::the_only_thread_exits_the_process",
            a_line,
            by_exit,
        );
    }
}

/// Whatever ends the process, the save under way is finished first.
mod with_a_save_under_way {
    use super::with_a_write_open::{
        a_line, a_line_comes_in, by_exit, by_sigterm, child, child_on, child_on_its_only_thread,
        ended_within_the_budget, exit_from_the_task_of, exit_on_a_line, sigterm,
    };
    use super::*;

    use std::collections::HashMap;
    use std::fs::OpenOptions;
    use std::io::Write;
    use std::os::fd::AsRawFd;
    use std::os::unix::ffi::OsStrExt;
    use std::os::unix::fs::OpenOptionsExt;
    use std::path::{Path, PathBuf};
    use std::sync::{Arc, Mutex};

    use epics_base_rs::runtime::exit;
    use epics_base_rs::server::autosave::backup::BackupConfig;
    use epics_base_rs::server::autosave::{AutosaveStartupConfig, SaveSetConfig, SaveStrategy};
    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::server::ioc_app::IocApplication;
    use epics_base_rs::server::records::ao::AoRecord;
    use epics_ca_rs::server::{CaServer, CaServerBuilder};
    use fact_budget::FACT_BUDGET;

    const DIR: &str = "CA_SIGNAL_EXIT_SAVE_DIR";

    /// A file server that does not answer: the save reads its backup from a
    /// FIFO, which nobody has written yet.
    struct DeadDisk(PathBuf);

    impl DeadDisk {
        fn new(dir: &Path) -> Self {
            let backup = dir.join("x.savB");
            let path = std::ffi::CString::new(backup.as_os_str().as_bytes()).unwrap();
            // SAFETY: a NUL-terminated path.
            assert_eq!(unsafe { libc::mkfifo(path.as_ptr(), 0o600) }, 0);
            Self(backup)
        }

        /// Wait until the save reads its backup.
        fn holds_the_save(&self) -> std::fs::File {
            let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
            loop {
                // A FIFO opens for a writer that does not block once it has
                // a reader.
                match OpenOptions::new()
                    .write(true)
                    .custom_flags(libc::O_NONBLOCK)
                    .open(&self.0)
                {
                    Ok(writer) => return writer,
                    Err(e) => assert_eq!(e.raw_os_error(), Some(libc::ENXIO), "{e}"),
                }
                assert!(Instant::now() < deadline, "no save read its backup");
                std::thread::sleep(Duration::from_millis(5));
            }
        }

        /// Give the reader a byte, then the end of the file. `held` stays
        /// open until it has read the byte, for the save opens the file twice.
        fn answers(&self, held: std::fs::File) {
            let mut both = OpenOptions::new()
                .read(true)
                .write(true)
                .open(&self.0)
                .unwrap();
            both.write_all(b"x").unwrap();
            let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
            let mut unread: libc::c_int = 1;
            while unread > 0 {
                assert!(Instant::now() < deadline, "the save stopped reading");
                std::thread::sleep(Duration::from_millis(5));
                // SAFETY: FIONREAD writes one int.
                let rc = unsafe { libc::ioctl(both.as_raw_fd(), libc::FIONREAD, &mut unread) };
                assert_eq!(rc, 0);
            }
            drop((both, held));
        }
    }

    /// `end` the child with its one set's first save under way.
    fn check(test: &str, end: fn(&mut Ioc), ended_by: fn(ExitStatus) -> bool) {
        let dir = tempfile::tempdir().unwrap();
        let disk = DeadDisk::new(dir.path());
        let vars = [(DIR, dir.path().to_str().unwrap().to_owned())];
        let (mut child, _rx) = spawn_child_with(test, None, None, &vars);
        let held = disk.holds_the_save();

        end(&mut child);
        // absence-window: an IOC that does not wait for the save ends at once
        assert_eq!(ended(&mut child, Duration::from_millis(500)), None);
        disk.answers(held);
        let status = ended_within_the_budget(&mut child);
        assert!(ended_by(status), "{status:?}");
        let saved = std::fs::read_to_string(dir.path().join("x.sav")).unwrap();
        assert!(saved.lines().any(|line| line == "X 1"), "{saved:?}");
        assert!(saved.ends_with("<END>\n"), "{saved:?}");
    }

    fn eof(child: &mut Ioc) {
        drop(child.0.process().stdin.take());
    }

    fn dir() -> PathBuf {
        std::env::var_os(DIR).unwrap().into()
    }

    /// A set that is saved once when it is made.
    fn set_in(dir: &Path) -> (SaveSetConfig, SaveStrategy) {
        let set = SaveSetConfig {
            name: "x".into(),
            save_path: dir.join("x.sav"),
            request_file: None,
            request_pvs: vec!["X".into()],
            backup: BackupConfig::default(),
            macros: HashMap::new(),
            macro_string: None,
            search_paths: Vec::new(),
        };
        let trigger_pv = "X".into();
        (set, SaveStrategy::Triggered { trigger_pv })
    }

    async fn saving() -> CaServer {
        let db = Arc::new(PvDatabase::new());
        db.add_record("X", Box::new(AoRecord::new(1.0)))
            .await
            .unwrap();
        serving(CaServerBuilder::serving(db, Some(set_in(&dir())), None)).await
    }

    async fn serving(server: CaServerBuilder) -> CaServer {
        server.port(0).tcp_port(0).build().await.unwrap()
    }

    /// An IOC whose startup script makes the set.
    async fn scripted() {
        let dir = dir();
        let d = dir.display();
        std::fs::write(dir.join("x.req"), "X\n").unwrap();
        let script = format!(
            "set_requestfile_path(\"{d}\")\n\
             set_savefile_path(\"{d}\")\n\
             iocInit\n\
             create_triggered_set(\"x.req\", \"X\")\n"
        );
        std::fs::write(dir.join("st.cmd"), script).unwrap();
        IocApplication::new()
            .port(0)
            .record("X", AoRecord::new(1.0))
            .autosave_startup(Arc::new(Mutex::new(AutosaveStartupConfig::new())))
            .startup_script(dir.join("st.cmd").to_str().unwrap())
            .run(|config| async move {
                let server = CaServerBuilder::serving(
                    config.db,
                    config.autosave_config,
                    config.autosave_manager,
                );
                serving(server).await.run().await
            })
            .await
            .unwrap();
    }

    #[test]
    fn sigterm_ends_a_server_run_alone() {
        if own_process::is_child() {
            child(async { saving().await.run().await.unwrap() });
        }
        check(
            "ca_signal_exit::with_a_save_under_way::sigterm_ends_a_server_run_alone",
            sigterm,
            by_sigterm,
        );
    }

    #[test]
    fn sigterm_ends_an_ioc() {
        if own_process::is_child() {
            child(async {
                let (set, method) = set_in(&dir());
                IocApplication::new()
                    .port(0)
                    .record("X", AoRecord::new(1.0))
                    .autosave(set, method)
                    .run(|config| async move {
                        let server = CaServerBuilder::serving(
                            config.db,
                            config.autosave_config,
                            config.autosave_manager,
                        );
                        serving(server).await.run().await
                    })
                    .await
                    .unwrap();
            });
        }
        check(
            "ca_signal_exit::with_a_save_under_way::sigterm_ends_an_ioc",
            sigterm,
            by_sigterm,
        );
    }

    #[test]
    fn sigterm_ends_a_scripted_ioc() {
        if own_process::is_child() {
            child(scripted());
        }
        check(
            "ca_signal_exit::with_a_save_under_way::sigterm_ends_a_scripted_ioc",
            sigterm,
            by_sigterm,
        );
    }

    #[test]
    fn the_shell_ends() {
        if own_process::is_child() {
            child(async { saving().await.run_with_shell(|_| {}).await.unwrap() });
        }
        check(
            "ca_signal_exit::with_a_save_under_way::the_shell_ends",
            eof,
            |status| status.code() == Some(0),
        );
    }

    #[test]
    fn a_thread_exits_the_process() {
        if own_process::is_child() {
            child(async {
                std::thread::spawn(|| exit_on_a_line());
                saving().await.run().await.unwrap();
            });
        }
        check(
            "ca_signal_exit::with_a_save_under_way::a_thread_exits_the_process",
            a_line,
            by_exit,
        );
    }

    /// The wait for the save needs no thread, for there may be none to be had.
    #[test]
    fn a_process_out_of_threads_exits() {
        if own_process::is_child() {
            child(async {
                std::thread::spawn(|| {
                    let _ = std::io::stdin().read_line(&mut String::new());
                    let none = libc::rlimit {
                        rlim_cur: 0,
                        rlim_max: 0,
                    };
                    // SAFETY: `none` outlives the call.
                    let rc = unsafe { libc::setrlimit(libc::RLIMIT_NPROC, &none) };
                    assert_eq!(rc, 0);
                    exit::exit(3)
                });
                saving().await.run().await.unwrap();
            });
        }
        check(
            "ca_signal_exit::with_a_save_under_way::a_process_out_of_threads_exits",
            a_line,
            by_exit,
        );
    }

    /// The tail an IOC's own runner may end with, `IocRunConfig::run_shell`.
    #[test]
    fn the_prompt_of_an_ioc_ends() {
        if own_process::is_child() {
            child(async {
                let (set, method) = set_in(&dir());
                IocApplication::new()
                    .port(0)
                    .record("X", AoRecord::new(1.0))
                    .autosave(set, method)
                    .run(|config| async move {
                        epics_base_rs::server::db_server::announce_serving("probe");
                        config.run_shell(Vec::new()).await
                    })
                    .await
                    .unwrap();
            });
        }
        check(
            "ca_signal_exit::with_a_save_under_way::the_prompt_of_an_ioc_ends",
            eof,
            |status| status.code() == Some(0),
        );
    }

    #[test]
    fn a_thread_exits_a_scripted_ioc() {
        if own_process::is_child() {
            child(async {
                std::thread::spawn(|| exit_on_a_line());
                scripted().await;
            });
        }
        check(
            "ca_signal_exit::with_a_save_under_way::a_thread_exits_a_scripted_ioc",
            a_line,
            by_exit,
        );
    }

    /// Run `server` until a line comes in.
    async fn dropped_on_a_line(server: CaServer) {
        tokio::select! {
            ended = server.run() => panic!("{ended:?}"),
            () = a_line_comes_in() => {}
        }
    }

    fn by_main(status: ExitStatus) -> bool {
        status.code() == Some(0)
    }

    /// `main` gives up on its server and returns: no exit callback runs.
    #[test]
    fn main_drops_its_run() {
        if own_process::is_child() {
            child(async { dropped_on_a_line(saving().await).await });
        }
        check(
            "ca_signal_exit::with_a_save_under_way::main_drops_its_run",
            a_line,
            by_main,
        );
    }

    #[test]
    fn a_local_set_drops_its_run() {
        if own_process::is_child() {
            child(async {
                tokio::task::LocalSet::new()
                    .run_until(dropped_on_a_line(saving().await))
                    .await;
            });
        }
        check(
            "ca_signal_exit::with_a_save_under_way::a_local_set_drops_its_run",
            a_line,
            by_main,
        );
    }

    #[test]
    fn an_only_thread_drops_its_run() {
        if own_process::is_child() {
            child_on_its_only_thread(async { dropped_on_a_line(saving().await).await });
        }
        check(
            "ca_signal_exit::with_a_save_under_way::an_only_thread_drops_its_run",
            a_line,
            by_main,
        );
    }

    /// `main` returns, and its runtime drops the IOC with its other tasks.
    #[test]
    fn a_runtime_drops_a_scripted_ioc() {
        if own_process::is_child() {
            child(async {
                tokio::spawn(scripted());
                a_line_comes_in().await;
            });
        }
        check(
            "ca_signal_exit::with_a_save_under_way::a_runtime_drops_a_scripted_ioc",
            a_line,
            by_main,
        );
    }

    /// Unlike C's, the wait has a bound: a dead file server does not keep the
    /// process for ever. `end` the child with one, and check it waited for it
    /// once and said what it left.
    fn check_left(test: &str, end: fn(&mut Ioc), ended_by: fn(ExitStatus) -> bool) {
        let dir = tempfile::tempdir().unwrap();
        let disk = DeadDisk::new(dir.path());
        let vars = [(DIR, dir.path().to_str().unwrap().to_owned())];
        let (mut child, rx) = spawn_child_with(test, None, None, &vars);
        let _held = disk.holds_the_save();

        let ending = Instant::now();
        end(&mut child);
        let status = ended_within_the_budget(&mut child);
        assert!(ended_by(status), "{status:?}");
        let waited = ending.elapsed().as_secs();
        assert!((10..20).contains(&waited), "waited {waited} s");
        let rest: Vec<String> = rx.iter().collect();
        let left: Vec<_> = rest
            .iter()
            .filter(|l| l.contains("not waiting for it"))
            .collect();
        let sav = dir.path().join("x.sav");
        assert_eq!(
            left,
            [&format!(
                "save_restore: the save of '{}' has not finished within 10 s, not waiting for it",
                sav.display()
            )],
            "{rest:?}"
        );
    }

    #[test]
    fn that_never_ends_is_left_after_ten_seconds() {
        if own_process::is_child() {
            child(async { saving().await.run_with_shell(|_| {}).await.unwrap() });
        }
        check_left(
            "ca_signal_exit::with_a_save_under_way::that_never_ends_is_left_after_ten_seconds",
            eof,
            |status| status.code() == Some(0),
        );
    }

    /// The bound needs nothing of the runtime, whose one worker waits.
    #[test]
    fn that_never_ends_is_left_by_an_only_worker() {
        if own_process::is_child() {
            child_on(1, async {
                let ioc = tokio::spawn(async { exit_from_the_task_of(saving().await).await });
                ioc.await.unwrap();
            });
        }
        check_left(
            "ca_signal_exit::with_a_save_under_way::that_never_ends_is_left_by_an_only_worker",
            a_line,
            by_exit,
        );
    }

    /// The drop and the exit callbacks wait for it together.
    #[test]
    fn that_never_ends_is_left_by_a_dropped_run() {
        if own_process::is_child() {
            child(async {
                dropped_on_a_line(saving().await).await;
                exit::call_at_exits();
            });
        }
        check_left(
            "ca_signal_exit::with_a_save_under_way::that_never_ends_is_left_by_a_dropped_run",
            a_line,
            by_main,
        );
    }
}

/// A program that runs the exit callbacks and goes on, as `call_at_exits`
/// lets it, still ends by a signal.
mod after_the_exit_callbacks {
    use super::with_a_write_open::{a_line, a_line_comes_in, child};
    use super::*;

    use epics_base_rs::runtime::{exit, task};
    use epics_ca_rs::server::CaServer;

    const GONE_ON: &str = "ca-signal-exit: gone on";

    async fn goes_on() {
        let server = CaServer::builder().port(0).tcp_port(0);
        let server = server.build().await.unwrap();
        let callbacks = async {
            a_line_comes_in().await;
            task::spawn_blocking(exit::call_at_exits).await.unwrap();
            println!("{GONE_ON}");
        };
        let _ = tokio::join!(server.run(), callbacks);
        unreachable!("the run returns to no main");
    }

    /// `asks_to_end` before or after the callbacks have run.
    fn check(test: &str, drain: Option<&str>, asks_to_end: fn(&mut Ioc, &dyn Fn()), sig: i32) {
        let (mut child, rx) = spawn_child(test, drain, None);
        wait_caught(&mut child, sig);
        asks_to_end(&mut child, &|| {
            while !rx.recv().expect("the child ended").contains(GONE_ON) {}
        });
        let st = ended(&mut child, Duration::from_secs(10)).expect("the program outlived it");
        assert_eq!(st.signal(), Some(sig), "{st:?}");
    }

    #[test]
    fn a_sigterm_ends_the_program() {
        if own_process::is_child() {
            child(goes_on());
        }
        check(
            "ca_signal_exit::after_the_exit_callbacks::a_sigterm_ends_the_program",
            None,
            |child, gone_on| {
                a_line(child);
                gone_on();
                kill(child, libc::SIGTERM);
            },
            libc::SIGTERM,
        );
    }

    #[test]
    fn a_sigint_ends_the_program() {
        if own_process::is_child() {
            child(goes_on());
        }
        check(
            "ca_signal_exit::after_the_exit_callbacks::a_sigint_ends_the_program",
            None,
            |child, gone_on| {
                a_line(child);
                gone_on();
                kill(child, libc::SIGINT);
            },
            libc::SIGINT,
        );
    }

    /// The callbacks run while the server drains.
    #[test]
    fn a_drain_still_ends_the_program() {
        if own_process::is_child() {
            child(goes_on());
        }
        check(
            "ca_signal_exit::after_the_exit_callbacks::a_drain_still_ends_the_program",
            Some("1"),
            |child, gone_on| {
                kill(child, libc::SIGTERM);
                a_line(child);
                gone_on();
            },
            libc::SIGTERM,
        );
    }
}

/// `main` cannot end the process while another thread is ending it.
mod while_the_exit_callbacks_run {
    use super::with_a_write_open::{by_exit, by_sigterm, child, ended_within_the_budget};
    use super::*;

    use std::convert::Infallible;
    use std::io::Write;

    use epics_base_rs::runtime::exit;
    use epics_base_rs::server::ioc_app::IocApplication;
    use epics_base_rs::server::iocsh::registry::{
        ArgValue, CommandContext, CommandDef, CommandOutcome,
    };
    use epics_base_rs::server::records::sub_record::SubRecord;
    use epics_base_rs::server::shutdown_signal::{self, ShutdownSignal};
    use epics_ca_rs::server::CaServer;
    use fact_budget::FACT_BUDGET;
    use tokio::runtime::Handle;

    const BEGUN: &str = "ca-signal-exit: callbacks begun";
    const DONE: &str = "ca-signal-exit: callback done";
    const RETURNED: &str = "ca-signal-exit: returned to main";

    /// An exit callback that is still at work when the shell reads its EOF.
    fn slow_at_exit() {
        exit::at_exit("ca_signal_exit slow", || {
            println!("{BEGUN}");
            // absence-window: nothing else ends the process in this time
            std::thread::sleep(Duration::from_millis(500));
            println!("{DONE}");
        });
    }

    /// Whether the slow callback runs before the server's own or after it.
    #[derive(PartialEq)]
    enum Slow {
        First,
        Last,
    }

    /// The child: a server at its prompt, where `leave` does as told.
    fn prompt(slow: Slow, leave: fn(&Handle)) -> ! {
        child(async move {
            if slow == Slow::Last {
                slow_at_exit();
            }
            let server = CaServer::builder().port(0).tcp_port(0).build().await;
            let runtime = Handle::current();
            let ended = server.unwrap().run_with_shell(move |shell| {
                if slow == Slow::First {
                    slow_at_exit();
                }
                let leave = move |_: &[ArgValue], _: &CommandContext| {
                    leave(&runtime);
                    Ok(CommandOutcome::Continue)
                };
                shell.register(CommandDef::new("leave", vec![], "leave", leave));
            });
            ended.await.unwrap();
            println!("{RETURNED}");
        })
    }

    fn wait_begun(rx: &Receiver<String>) {
        let next = || rx.recv_timeout(FACT_BUDGET).expect("no callback begins");
        while !next().contains(BEGUN) {}
    }

    /// Have the child's shell run `command`, end its input once the exit
    /// callbacks have begun, and return its status and what it printed since.
    fn ended_at_eof(test: &str, command: &str) -> (ExitStatus, Vec<String>) {
        let (mut child, rx) = spawn_child(test, None, None);
        let mut stdin = child.0.process().stdin.take().unwrap();
        writeln!(stdin, "{command}").unwrap();
        wait_begun(&rx);
        drop(stdin);
        let status = ended_within_the_budget(&mut child);
        (status, rx.iter().collect())
    }

    fn has(lines: &[String], what: &str) -> bool {
        lines.iter().any(|line| line.contains(what))
    }

    fn check(test: &str, command: &str, ended_by: fn(ExitStatus) -> bool) {
        let (status, rest) = ended_at_eof(test, command);
        assert!(ended_by(status), "{status:?}: {rest:?}");
        assert!(has(&rest, DONE) && has(&rest, AT_EXIT), "{rest:?}");
        assert!(!has(&rest, RETURNED), "{rest:?}");
    }

    fn from_a_thread(_: &Handle) {
        std::thread::spawn(|| exit::exit(3));
    }

    #[test]
    fn a_shell_ends_before_the_server_does() {
        if own_process::is_child() {
            prompt(Slow::First, from_a_thread);
        }
        check(
            "ca_signal_exit::while_the_exit_callbacks_run::a_shell_ends_before_the_server_does",
            "leave",
            by_exit,
        );
    }

    #[test]
    fn a_shell_ends_after_the_server_did() {
        if own_process::is_child() {
            prompt(Slow::Last, from_a_thread);
        }
        check(
            "ca_signal_exit::while_the_exit_callbacks_run::a_shell_ends_after_the_server_did",
            "leave",
            by_exit,
        );
    }

    #[test]
    fn a_task_exits_the_process() {
        if own_process::is_child() {
            prompt(Slow::First, |runtime| {
                runtime.spawn(async { exit::exit(3) });
            });
        }
        check(
            "ca_signal_exit::while_the_exit_callbacks_run::a_task_exits_the_process",
            "leave",
            by_exit,
        );
    }

    #[test]
    fn the_shell_exits_the_process() {
        if own_process::is_child() {
            prompt(Slow::First, |_| exit::exit(3));
        }
        check(
            "ca_signal_exit::while_the_exit_callbacks_run::the_shell_exits_the_process",
            "leave",
            by_exit,
        );
    }

    #[test]
    fn a_thread_ends_the_process_by_a_signal() {
        if own_process::is_child() {
            prompt(Slow::First, |_| {
                std::thread::spawn(|| exit::exit_by_signal(libc::SIGTERM));
            });
        }
        check(
            "ca_signal_exit::while_the_exit_callbacks_run::a_thread_ends_the_process_by_a_signal",
            "leave",
            by_sigterm,
        );
    }

    /// An IOC with a record that exits, as softIoc's `exit` does.
    fn ioc() -> IocApplication {
        slow_at_exit();
        let leave = SubRecord {
            snam: "leave".into(),
            ..Default::default()
        };
        IocApplication::new()
            .port(0)
            .register_subroutine("leave", |_| {
                std::thread::spawn(|| exit::exit(3));
                Ok(0)
            })
            .record("LEAVE", leave)
    }

    #[test]
    fn a_record_exits_an_ioc() {
        if own_process::is_child() {
            child(async {
                epics_ca_rs::server::run_ca_ioc_app(ioc()).await.unwrap();
                println!("{RETURNED}");
            });
        }
        check(
            "ca_signal_exit::while_the_exit_callbacks_run::a_record_exits_an_ioc",
            "dbpf LEAVE.PROC 1",
            by_exit,
        );
    }

    #[test]
    fn a_record_exits_an_ioc_that_runs_a_shell_alone() {
        if own_process::is_child() {
            child(async {
                let ended = ioc().run(|config| async move {
                    epics_base_rs::server::db_server::announce_serving("probe");
                    config.run_shell(Vec::new()).await
                });
                ended.await.unwrap();
                println!("{RETURNED}");
            });
        }
        check(
            "ca_signal_exit::while_the_exit_callbacks_run::\
             a_record_exits_an_ioc_that_runs_a_shell_alone",
            "dbpf LEAVE.PROC 1",
            by_exit,
        );
    }

    /// Have a drain end the child, send `sig` once the exit callbacks have
    /// begun, and check that they end as if it had not come.
    fn check_signalled(test: &str, sig: i32) {
        let (mut child, rx) = spawn_child(test, Some("0"), None);
        wait_caught(&mut child, sig);
        kill(&mut child, libc::SIGTERM);
        wait_begun(&rx);
        kill(&mut child, sig);
        let status = ended_within_the_budget(&mut child);
        let rest: Vec<String> = rx.iter().collect();
        assert!(by_sigterm(status), "{status:?}: {rest:?}");
        assert!(has(&rest, DONE) && has(&rest, AT_EXIT), "{rest:?}");
    }

    /// As a gateway does, which waits for the signals beside its server and
    /// drops that one in an exit callback of its own.
    fn a_program_that_waits_for(sig: ShutdownSignal) -> ! {
        child(async move {
            slow_at_exit();
            let server = CaServer::builder().port(0).tcp_port(0).build().await;
            let server = server.unwrap();
            let (stop, mut stopped) = tokio::sync::mpsc::channel::<Infallible>(1);
            exit::at_exit("program", move || drop(stop));
            let serve = async {
                tokio::select! {
                    ended = server.run() => panic!("{ended:?}"),
                    _ = stopped.recv() => {}
                }
                std::future::pending::<()>().await;
            };
            tokio::select! {
                () = serve => {}
                () = shutdown_signal::recv(sig) => {}
            }
            shutdown_signal::exit_if_received();
        })
    }

    #[test]
    fn a_drained_program_gets_a_sigint() {
        if own_process::is_child() {
            a_program_that_waits_for(ShutdownSignal::Interrupt);
        }
        check_signalled(
            "ca_signal_exit::while_the_exit_callbacks_run::a_drained_program_gets_a_sigint",
            libc::SIGINT,
        );
    }

    /// The drain's own signal is the program's once the server is dropped.
    #[test]
    fn a_drained_program_gets_a_second_sigterm() {
        if own_process::is_child() {
            a_program_that_waits_for(ShutdownSignal::Terminate);
        }
        check_signalled(
            "ca_signal_exit::while_the_exit_callbacks_run::a_drained_program_gets_a_second_sigterm",
            libc::SIGTERM,
        );
    }

    #[test]
    fn a_drained_ioc_gets_a_sigint() {
        if own_process::is_child() {
            child(async {
                epics_ca_rs::server::run_ca_ioc_app(ioc()).await.unwrap();
            });
        }
        check_signalled(
            "ca_signal_exit::while_the_exit_callbacks_run::a_drained_ioc_gets_a_sigint",
            libc::SIGINT,
        );
    }

    /// A program may run the callbacks and go on.
    #[test]
    fn callbacks_run_without_an_exit_let_the_shell_return() {
        if own_process::is_child() {
            prompt(Slow::First, |_| {
                std::thread::spawn(exit::call_at_exits);
            });
        }
        let (status, rest) = ended_at_eof(
            "ca_signal_exit::while_the_exit_callbacks_run::\
             callbacks_run_without_an_exit_let_the_shell_return",
            "leave",
        );
        assert_eq!(status.code(), Some(0), "{rest:?}");
        assert!(has(&rest, RETURNED), "{rest:?}");
    }
}
