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

    /// The child: `server`, registered with the parent's DNS server. Its exit
    /// callback ends when the parent says so.
    async fn serve_registered(server: CaServerBuilder) -> epics_base_rs::error::CaResult<()> {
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
        run.await
    }

    /// End the child with SIGTERM, letting its exit callback end only once
    /// the records are deleted.
    fn stopped_by_sigterm(test: &str, drain: Option<&str>) {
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
        kill(&mut child, libc::SIGTERM);

        let mut left = vec![RecordType::SRV, RecordType::TXT, RecordType::PTR];
        while !left.is_empty() {
            let types = deleted
                .recv_timeout(fact_budget::FACT_BUDGET)
                .unwrap_or_else(|_| panic!("still registered after the signal: {left:?}"));
            left.retain(|t| !types.contains(t));
        }
        let stdin = child.0.process().stdin.as_mut().unwrap();
        writeln!(stdin).unwrap();
        killed_by(child, &rx, libc::SIGTERM, Duration::from_secs(5));
    }

    #[epics_base_rs::epics_test]
    async fn a_server_run_alone_unregisters() {
        if own_process::is_child() {
            serve_registered(CaServer::builder().port(0).tcp_port(0))
                .await
                .unwrap();
            unreachable!("the server never stops");
        }
        stopped_by_sigterm(
            "ca_signal_exit::registered_in_dns::a_server_run_alone_unregisters",
            None,
        );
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
                    serve_registered(server.port(0).tcp_port(0)).await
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

    /// The child: runs `serve` as an IOC's `main` does, on a runtime with
    /// more than one thread.
    fn child<F: Future<Output = ()>>(serve: F) -> ! {
        at_exit();
        tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .enable_all()
            .build()
            .unwrap()
            .block_on(serve);
        std::process::exit(0)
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

    /// Leave the child with a write open, `end` it, and check its audit log
    /// and how it ended.
    fn check(test: &str, end: fn(&mut Ioc), ended_by: fn(ExitStatus) -> bool) {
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
        let puts: Vec<_> = rest
            .iter()
            .filter(|line| line.contains("\"ev\":\"caput\""))
            .collect();
        assert!(
            matches!(&puts[..], [put] if put.contains("\"result\":\"unknown\"")),
            "{rest:?}"
        );
        assert!(rest.iter().any(|line| line.contains(AT_EXIT)), "{rest:?}");
    }

    fn ended_within_the_budget(child: &mut Ioc) -> ExitStatus {
        ended(child, FACT_BUDGET).expect("the IOC outlived its end")
    }

    fn sigterm(child: &mut Ioc) {
        wait_caught(child, libc::SIGTERM);
        kill(child, libc::SIGTERM);
    }

    fn by_sigterm(status: ExitStatus) -> bool {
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

    /// The IOC's exit code is the caller's, not that of a `main` that returns
    /// because its server stopped.
    #[test]
    fn a_thread_exits_the_process() {
        if own_process::is_child() {
            child(async {
                let server = auditing(CaServer::builder()).await;
                std::thread::spawn(|| {
                    let _ = std::io::stdin().read_line(&mut String::new());
                    exit::exit(3)
                });
                saving().await.run().await.unwrap();
            });
        }
        check(
            "ca_signal_exit::with_a_write_open::a_thread_exits_the_process",
            |child| writeln!(child.0.process().stdin.as_mut().unwrap()).unwrap(),
            |status| status.code() == Some(3),
        );
    }
}
