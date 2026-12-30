//! SIGTERM/SIGINT end a CA IOC killed by the signal, as they end C softIoc,
//! once the exit callbacks have run. The rust-only SIGTERM drain runs only
//! when `EPICS_CAS_DRAIN_GRACE_SECS` is set.
//!
//! One case per boundary: a server run alone or under `IocApplication`,
//! drain set or unset, SIGTERM or SIGINT, and an inherited `SIG_IGN`.
//!
//! The plain cases run on every unix. The modules, and what reads
//! `/proc/<pid>/status`, are Linux only. The CA server is `tokio_backend` only.
#![cfg(all(unix, tokio_backend))]

use std::io::{BufRead, BufReader};
use std::os::unix::process::ExitStatusExt;
use std::process::{ExitStatus, Stdio};
use std::sync::mpsc::Receiver;
use std::time::{Duration, Instant};

const DRAIN: &str = "EPICS_CAS_DRAIN_GRACE_SECS";
const AT_EXIT: &str = "ca-signal-exit: at exit";
const SERVING: &str = "ca-signal-exit: serving";
/// Less than the 30 s of a drain grace that does not parse, so that a drain
/// nobody asked for shows.
const SOON: Duration = Duration::from_secs(25);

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

/// Whether the process `pid`, or "self", catches `sig`.
#[cfg(target_os = "linux")]
fn catches(pid: &str, sig: i32) -> bool {
    let status = std::fs::read_to_string(format!("/proc/{pid}/status")).unwrap();
    let mask = status.lines().find_map(|l| l.strip_prefix("SigCgt:"));
    u64::from_str_radix(mask.unwrap().trim(), 16).unwrap() & (1 << (sig - 1)) != 0
}

/// The child: `run`, which says so once a server serves. It listens for its
/// signals by then. One that [`catches`] them may not yet: the handler is there
/// before the listener, and a signal between the two is lost.
async fn says_it_serves<T>(run: impl Future<Output = T>) -> T {
    use epics_base_rs::server::db_server::{serving_mark, serving_or_ended};
    let mark = serving_mark([]);
    let mut run = std::pin::pin!(run);
    if let Some(ended) = serving_or_ended(&mark, &mut run).await {
        return ended;
    }
    println!("{SERVING}");
    run.await
}

/// Wait until the child says it serves.
fn serves(rx: &Receiver<String>) {
    let line = || rx.recv_timeout(fact_budget::FACT_BUDGET);
    while !line().expect("the child never served").contains(SERVING) {}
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
    // Both readers of the ended child stop at its EOF, and with them `rx`.
    assert!(
        rx.iter().any(|l| l.contains(AT_EXIT)),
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
    let _ = says_it_serves(server.run()).await;
    unreachable!("the server never stops");
}

/// A server alone, drain unset: `sig` ends it at once.
fn standalone_stopped_by(test: &str, sig: i32) {
    let (mut child, rx) = spawn_child(test, None, None);
    serves(&rx);
    kill(&mut child, sig);
    killed_by(child, &rx, sig, SOON);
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

/// The IOC is over, and its handlers are not: only the server can answer.
#[epics_base_rs::epics_test]
async fn standalone_after_an_ioc_ends_at_once() {
    if own_process::is_child() {
        let ioc = epics_base_rs::server::ioc_app::IocApplication::new().port(0);
        let ended = ioc.run(|_config| async {
            epics_base_rs::server::db_server::announce_serving("probe");
            Ok(())
        });
        ended.await.unwrap();
        return standalone().await;
    }
    for sig in [libc::SIGTERM, libc::SIGINT] {
        let (mut child, rx) = spawn_child(
            "ca_signal_exit::standalone_after_an_ioc_ends_at_once",
            None,
            None,
        );
        serves(&rx);
        kill(&mut child, sig);
        killed_by(child, &rx, sig, SOON);
    }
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
    serves(&rx);
    kill(&mut child, libc::SIGTERM);
    killed_by(child, &rx, libc::SIGTERM, SOON);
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
    let asked = Instant::now();
    kill(&mut child, libc::SIGTERM);
    killed_by(child, &rx, libc::SIGTERM, SOON);
    assert!(asked.elapsed() >= Duration::from_secs(1), "no grace");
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
    serves(&rx);
    drains_then_ends(child, rx);
}

/// Longer than the clock goes: the server drains until something else ends it.
#[epics_base_rs::epics_test]
async fn standalone_sigterm_with_an_endless_drain_waits() {
    if own_process::is_child() {
        return standalone().await;
    }
    let (mut child, rx) = spawn_child(
        "ca_signal_exit::standalone_sigterm_with_an_endless_drain_waits",
        Some(&u64::MAX.to_string()),
        None,
    );
    serves(&rx);
    kill(&mut child, libc::SIGTERM);
    assert_eq!(ended(&mut child, Duration::from_millis(400)), None);
    kill(&mut child, libc::SIGINT);
    killed_by(child, &rx, libc::SIGINT, SOON);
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
    serves(&rx);
    kill(&mut child, libc::SIGINT);
    killed_by(child, &rx, libc::SIGINT, SOON);
}

#[cfg(target_os = "linux")]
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
    serves(&rx);
    assert!(!catches(&child.0.process().id().to_string(), libc::SIGINT));
    kill(&mut child, libc::SIGINT);
    assert_eq!(ended(&mut child, Duration::from_millis(500)), None);
    kill(&mut child, libc::SIGTERM);
    killed_by(child, &rx, libc::SIGTERM, SOON);
}

/// The child: a CA server that is a part of something else.
async fn part() {
    at_exit();
    let server = epics_ca_rs::server::CaServer::builder()
        .port(0)
        .tcp_port(0)
        .build()
        .await
        .unwrap();
    let at = ([127, 0, 0, 1], server.tcp_port()).into();
    let serving = async {
        let answered = tokio::task::spawn_blocking(move || {
            raw_ca::connect_and_handshake(at);
        });
        answered.await.unwrap();
        println!("{SERVING}");
        std::future::pending().await
    };
    tokio::select! {
        ended = server.run_without_signals() => unreachable!("it ended: {ended:?}"),
        () = serving => {}
    }
}

/// Neither signal is caught, so each has its default action.
#[epics_base_rs::epics_test]
async fn a_part_leaves_both_signals_alone() {
    if own_process::is_child() {
        return part().await;
    }
    for sig in [libc::SIGTERM, libc::SIGINT] {
        let test = "ca_signal_exit::a_part_leaves_both_signals_alone";
        let (mut child, rx) = spawn_child(test, None, None);
        serves(&rx);
        kill(&mut child, sig);
        let status = ended(&mut child, fact_budget::FACT_BUDGET).expect("it outlived the signal");
        assert_eq!(status.signal(), Some(sig), "{status:?}");
        assert!(!rx.iter().any(|line| line.contains(AT_EXIT)));
    }
}

#[epics_base_rs::epics_test]
async fn a_part_s_sigterm_with_drain_waits_the_grace() {
    if own_process::is_child() {
        return part().await;
    }
    let (child, rx) = spawn_child(
        "ca_signal_exit::a_part_s_sigterm_with_drain_waits_the_grace",
        Some("1"),
        None,
    );
    serves(&rx);
    drains_then_ends(child, rx);
}

/// The child: a CA IOC under `IocApplication`.
async fn ioc() {
    at_exit();
    epics_ca_rs::server::run_ca_ioc_app(
        epics_base_rs::server::ioc_app::IocApplication::new()
            .port(0)
            .startup_line("iocInit")
            .startup_line(&format!("echo \"{SERVING}\"")),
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
    serves(&rx);
    kill(&mut child, libc::SIGTERM);
    killed_by(child, &rx, libc::SIGTERM, SOON);
}

/// Before its `iocInit` the IOC has nothing to stop: it ends as a C one does.
#[epics_base_rs::epics_test]
async fn ioc_sigterm_before_ioc_init_runs_no_exit_callback() {
    const SCRIPT: &str = "the script runs";
    if own_process::is_child() {
        at_exit();
        let ioc = epics_base_rs::server::ioc_app::IocApplication::new()
            .startup_line(&format!("echo \"{SCRIPT}\""))
            .startup_line("epicsThreadSleep 1000");
        ioc.run(|_| async { Ok(()) }).await.unwrap();
        return;
    }
    let (mut child, rx) = spawn_child(
        "ca_signal_exit::ioc_sigterm_before_ioc_init_runs_no_exit_callback",
        None,
        None,
    );
    let line = || rx.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
    while !line().contains(SCRIPT) {}
    kill(&mut child, libc::SIGTERM);
    let status = ended(&mut child, fact_budget::FACT_BUDGET).expect("it outlived the signal");
    assert_eq!(status.signal(), Some(libc::SIGTERM), "{status:?}");
    assert!(!rx.iter().any(|line| line.contains(AT_EXIT)));
}

/// An IOC of `app` whose `iocInit` never returns, since its runner starts no
/// server, is ended by SIGTERM: the runner is gone before the exit callbacks
/// run.
async fn sigterm_during_ioc_init(
    test: &str,
    app: fn() -> epics_base_rs::server::ioc_app::IocApplication,
    stdin: &str,
) {
    const STARTS: &str = "the runner starts";
    const GONE: &str = "the runner is gone";
    struct Runner;
    impl Drop for Runner {
        fn drop(&mut self) {
            println!("{GONE}");
        }
    }
    if own_process::is_child() {
        at_exit();
        let runner = |_| async {
            let _runner = Runner;
            println!("{STARTS}");
            std::future::pending().await
        };
        return app().run(runner).await.unwrap();
    }
    let (mut child, rx) = spawn_child(test, None, None);
    let mut input = child.0.process().stdin.take().unwrap();
    std::io::Write::write_all(&mut input, stdin.as_bytes()).unwrap();
    let line = || rx.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
    while !line().contains(STARTS) {}
    kill(&mut child, libc::SIGTERM);
    let status = ended(&mut child, fact_budget::FACT_BUDGET).expect("it outlived the signal");
    assert_eq!(status.signal(), Some(libc::SIGTERM), "{status:?}");
    let ending: Vec<_> = rx
        .iter()
        .filter_map(|line| [GONE, AT_EXIT].into_iter().find(|end| line.contains(end)))
        .collect();
    assert_eq!(ending, [GONE, AT_EXIT]);
}

#[epics_base_rs::epics_test]
async fn sigterm_during_a_script_s_ioc_init_stops_the_runner_first() {
    sigterm_during_ioc_init(
        "ca_signal_exit::sigterm_during_a_script_s_ioc_init_stops_the_runner_first",
        || epics_base_rs::server::ioc_app::IocApplication::new().startup_line("iocInit"),
        "",
    )
    .await;
}

#[epics_base_rs::epics_test]
async fn sigterm_during_a_typed_ioc_init_stops_the_runner_first() {
    use epics_base_rs::server::ioc_app::{IocApplication, IocInitDecision};
    sigterm_during_ioc_init(
        "ca_signal_exit::sigterm_during_a_typed_ioc_init_stops_the_runner_first",
        || IocApplication::new().before_ioc_init(|| IocInitDecision::skip(true)),
        "iocInit\n",
    )
    .await;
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
    serves(&rx);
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
    serves(&rx);
    kill(&mut child, libc::SIGINT);
    killed_by(child, &rx, libc::SIGINT, SOON);
}

/// Whatever ends the process, the DNS records the server registered are
/// withdrawn first.
#[cfg(all(target_os = "linux", feature = "discovery-dns-update"))]
pub(crate) mod registered_in_dns {
    use super::with_a_save_under_way::{by_main, dropped_on_a_line, eof};
    use super::with_a_write_open::{
        a_line, a_line_comes_in, by_exit, by_sigterm, child, child_on, child_on_its_only_thread,
        exit_from_the_task_of, exit_on_a_line, sigterm,
    };
    use super::*;

    use std::io::{Read, Write};
    use std::net::{SocketAddr, TcpListener, TcpStream};
    use std::sync::mpsc::{Sender, channel};

    use epics_base_rs::runtime::exit;
    use epics_base_rs::server::ioc_app::IocApplication;
    use epics_ca_rs::server::{CaServer, CaServerBuilder};
    use fact_budget::FACT_BUDGET;
    use hickory_proto::op::{Message, ResponseCode};
    use hickory_proto::rr::{DNSClass, RecordType};

    const DNS: &str = "CA_SIGNAL_EXIT_DNS";

    /// When a [`Dns`] takes a message and says so.
    #[derive(Clone, Copy)]
    pub(crate) enum Answer {
        After(Duration),
        /// Just before the next message on the connection.
        WithTheNext,
        Never,
        /// Not taken: the answer is REFUSED.
        RefusedAfter(Duration),
        /// Not taken: the connection is closed.
        ClosedAfter(Duration),
    }

    /// A DNS server.
    pub(crate) struct Dns {
        pub(crate) addr: SocketAddr,
        arrived: Receiver<Message>,
        taken: Receiver<Message>,
    }

    impl Dns {
        pub(crate) fn start(answer: impl Fn(&Message) -> Answer + Copy + Send + 'static) -> Self {
            let listener = TcpListener::bind("127.0.0.1:0").unwrap();
            let addr = listener.local_addr().unwrap();
            let (arrived_tx, arrived) = channel();
            let (taken_tx, taken) = channel();
            std::thread::spawn(move || {
                for conn in listener.incoming().map_while(Result::ok) {
                    let (arrived, taken) = (arrived_tx.clone(), taken_tx.clone());
                    std::thread::spawn(move || serve(conn, arrived, taken, answer));
                }
            });
            Self {
                addr,
                arrived,
                taken,
            }
        }

        pub(crate) fn wait_for_an_add(&self) {
            while !is_an_add(&self.arrived.recv_timeout(FACT_BUDGET).unwrap()) {}
        }

        /// The records each UPDATE deleted after the last one that added any.
        pub(crate) fn withdrawn(&self) -> Vec<Vec<RecordType>> {
            let taken: Vec<_> = self.taken.try_iter().collect();
            let last_add = taken
                .iter()
                .rposition(is_an_add)
                .expect("no record was added");
            let deletes = taken[last_add..].iter();
            let deletes = deletes.map(|message| records(message, DNSClass::NONE));
            deletes.filter(|types| !types.is_empty()).collect()
        }
    }

    fn serve(
        mut conn: TcpStream,
        arrived: Sender<Message>,
        taken: Sender<Message>,
        answer: impl Fn(&Message) -> Answer,
    ) {
        let mut len = [0; 2];
        let mut held = Vec::new();
        while conn.read_exact(&mut len).is_ok() {
            let mut message = vec![0; usize::from(u16::from_be_bytes(len))];
            conn.read_exact(&mut message).unwrap();
            let message = Message::from_vec(&message).unwrap();
            let _ = arrived.send(message.clone());
            match answer(&message) {
                Answer::After(delay) => {
                    // not-a-wait: the time the server takes
                    std::thread::sleep(delay);
                    held.push(message);
                    for message in held.drain(..) {
                        let answer = answer_to(&message, ResponseCode::NoError);
                        // Before the answer, so all that a client had answered
                        // is here once it is gone.
                        let _ = taken.send(message);
                        let _ = conn.write_all(&answer);
                    }
                }
                Answer::WithTheNext => held.push(message),
                Answer::Never => {}
                Answer::RefusedAfter(delay) => {
                    // not-a-wait: the time the server takes
                    std::thread::sleep(delay);
                    let _ = conn.write_all(&answer_to(&message, ResponseCode::Refused));
                }
                Answer::ClosedAfter(delay) => {
                    // not-a-wait: the time the server takes
                    std::thread::sleep(delay);
                    return;
                }
            }
        }
    }

    fn answer_to(message: &Message, code: ResponseCode) -> Vec<u8> {
        let answer = Message::error_msg(message.id(), message.op_code(), code);
        let answer = answer.to_vec().unwrap();
        let len = u16::try_from(answer.len()).unwrap().to_be_bytes();
        [&len[..], &answer].concat()
    }

    /// The types of the records an UPDATE adds (`IN`) or deletes (`NONE`).
    pub(crate) fn is_an_add(message: &Message) -> bool {
        !records(message, DNSClass::IN).is_empty()
    }

    fn records(message: &Message, class: DNSClass) -> Vec<RecordType> {
        let updates = message.name_servers().iter();
        let updates = updates.filter(|record| record.dns_class() == class);
        updates.map(|record| record.record_type()).collect()
    }

    /// Prints what the child logs.
    struct Console;

    impl tracing::Subscriber for Console {
        fn enabled(&self, of: &tracing::Metadata<'_>) -> bool {
            *of.level() <= tracing::Level::INFO
        }
        fn event(&self, event: &tracing::Event<'_>) {
            let mut text = crate::discovery_dns_update::Text(event.metadata().level().to_string());
            event.record(&mut text);
            println!("{}", text.0);
        }
        fn new_span(&self, _: &tracing::span::Attributes<'_>) -> tracing::span::Id {
            tracing::span::Id::from_u64(1)
        }
        fn record(&self, _: &tracing::span::Id, _: &tracing::span::Record<'_>) {}
        fn record_follows_from(&self, _: &tracing::span::Id, _: &tracing::span::Id) {}
        fn enter(&self, _: &tracing::span::Id) {}
        fn exit(&self, _: &tracing::span::Id) {}
    }

    /// The child's server, which registers with the parent's DNS server.
    async fn registered(server: CaServerBuilder) -> CaServer {
        tracing::subscriber::set_global_default(Console).unwrap();
        let server = server.port(0).tcp_port(0);
        let server = server.register_dns_update(epics_ca_rs::discovery::DnsRegistration {
            server: std::env::var(DNS).unwrap().parse().unwrap(),
            zone: "test.local.".into(),
            instance: "ca-signal-exit".into(),
            ..Default::default()
        });
        server.build().await.unwrap()
    }

    async fn ioc() {
        run(IocApplication::new()).await;
    }

    async fn run(ioc: IocApplication) {
        let ioc = ioc.port(0).run(|config| async move {
            let server = CaServerBuilder::serving(
                config.db,
                config.autosave_config,
                config.autosave_manager,
            );
            registered(server).await.run().await
        });
        ioc.await.unwrap();
    }

    /// `end` the child with its server registered in `dns`, and return what it
    /// logged from then on.
    fn ended_registered(
        test: &str,
        drain: Option<&str>,
        dns: &Dns,
        end: fn(&mut Ioc),
        ended_by: fn(ExitStatus) -> bool,
    ) -> Vec<String> {
        let vars = [(DNS, dns.addr.to_string())];
        let (child, rx) = spawn_child_with(test, drain, None, &vars);
        ended_once_registered(child, rx, end, ended_by)
    }

    fn ended_once_registered(
        mut child: Ioc,
        rx: Receiver<String>,
        end: fn(&mut Ioc),
        ended_by: fn(ExitStatus) -> bool,
    ) -> Vec<String> {
        while !rx
            .recv_timeout(FACT_BUDGET)
            .expect("the server never registered")
            .contains("DNS UPDATE: registered")
        {}
        end(&mut child);
        let status = ended(&mut child, FACT_BUDGET).expect("the IOC outlived its end");
        assert!(ended_by(status), "{status:?}");
        rx.iter().collect()
    }

    fn check(test: &str, end: fn(&mut Ioc), ended_by: fn(ExitStatus) -> bool) {
        check_drained(test, None, end, ended_by);
    }

    fn check_drained(
        test: &str,
        drain: Option<&str>,
        end: fn(&mut Ioc),
        ended_by: fn(ExitStatus) -> bool,
    ) {
        // `exit` itself takes 100 ms.
        for delay in [0, 50, 200].map(Duration::from_millis) {
            let dns = Dns::start(move |_| Answer::After(delay));
            let log = ended_registered(test, drain, &dns, end, ended_by);
            assert_withdrawn(&dns, &format!("{delay:?} per answer: {log:?}"));
        }
    }

    #[track_caller]
    pub(crate) fn assert_withdrawn(dns: &Dns, context: &str) {
        let expected = [
            vec![RecordType::SRV, RecordType::TXT],
            vec![RecordType::PTR],
        ];
        assert_eq!(dns.withdrawn(), expected, "{context}");
    }

    fn sigint(child: &mut Ioc) {
        kill(child, libc::SIGINT);
    }

    fn by_sigint(status: ExitStatus) -> bool {
        status.signal() == Some(libc::SIGINT)
    }

    #[test]
    fn sigterm_ends_a_server_run_alone() {
        if own_process::is_child() {
            child(async { registered(CaServer::builder()).await.run().await.unwrap() });
        }
        check(
            "ca_signal_exit::registered_in_dns::sigterm_ends_a_server_run_alone",
            sigterm,
            by_sigterm,
        );
    }

    #[test]
    fn sigint_ends_a_server_run_alone() {
        if own_process::is_child() {
            child(async { registered(CaServer::builder()).await.run().await.unwrap() });
        }
        check(
            "ca_signal_exit::registered_in_dns::sigint_ends_a_server_run_alone",
            sigint,
            by_sigint,
        );
    }

    #[test]
    fn sigterm_ends_an_ioc() {
        if own_process::is_child() {
            child(ioc());
        }
        check(
            "ca_signal_exit::registered_in_dns::sigterm_ends_an_ioc",
            sigterm,
            by_sigterm,
        );
    }

    #[test]
    fn sigterm_ends_a_drained_ioc() {
        if own_process::is_child() {
            child(ioc());
        }
        check_drained(
            "ca_signal_exit::registered_in_dns::sigterm_ends_a_drained_ioc",
            Some("0"),
            sigterm,
            by_sigterm,
        );
    }

    /// An IOC whose startup never gets to its end.
    fn scripted() -> IocApplication {
        IocApplication::new()
            .startup_line("iocInit")
            .startup_line("epicsThreadSleep 1000")
    }

    #[test]
    fn sigterm_ends_an_ioc_whose_script_goes_on() {
        if own_process::is_child() {
            child(run(scripted()));
        }
        check(
            "ca_signal_exit::registered_in_dns::sigterm_ends_an_ioc_whose_script_goes_on",
            |child| kill(child, libc::SIGTERM),
            by_sigterm,
        );
    }

    #[test]
    fn sigint_ends_an_ioc_whose_script_goes_on() {
        if own_process::is_child() {
            child(run(scripted()));
        }
        check(
            "ca_signal_exit::registered_in_dns::sigint_ends_an_ioc_whose_script_goes_on",
            |child| kill(child, libc::SIGINT),
            by_sigint,
        );
    }

    #[test]
    fn sigterm_ends_a_drained_ioc_whose_script_goes_on() {
        if own_process::is_child() {
            child(run(scripted()));
        }
        check_drained(
            "ca_signal_exit::registered_in_dns::sigterm_ends_a_drained_ioc_whose_script_goes_on",
            Some("0"),
            |child| kill(child, libc::SIGTERM),
            by_sigterm,
        );
    }

    /// The `iocInit` is typed at the prompt, which stays open.
    #[test]
    fn sigterm_ends_an_ioc_started_at_its_prompt() {
        use epics_base_rs::server::ioc_app::IocInitDecision;
        if own_process::is_child() {
            child(run(
                IocApplication::new().before_ioc_init(|| IocInitDecision::skip(true))
            ));
        }
        let test = "ca_signal_exit::registered_in_dns::sigterm_ends_an_ioc_started_at_its_prompt";
        let dns = Dns::start(|_| Answer::After(Duration::ZERO));
        let (mut child, rx) = spawn_child_with(test, None, None, &[(DNS, dns.addr.to_string())]);
        writeln!(child.0.process().stdin.as_mut().unwrap(), "iocInit").unwrap();
        let log = ended_once_registered(child, rx, |child| kill(child, libc::SIGTERM), by_sigterm);
        assert_withdrawn(&dns, &format!("{log:?}"));
    }

    async fn at_a_prompt() {
        let server = registered(CaServer::builder()).await;
        server.run_with_shell(|_| {}).await.unwrap();
    }

    #[test]
    fn the_shell_ends() {
        if own_process::is_child() {
            child(at_a_prompt());
        }
        check(
            "ca_signal_exit::registered_in_dns::the_shell_ends",
            eof,
            by_main,
        );
    }

    #[test]
    fn exit_ends_the_shell() {
        if own_process::is_child() {
            child(at_a_prompt());
        }
        check(
            "ca_signal_exit::registered_in_dns::exit_ends_the_shell",
            |child| writeln!(child.0.process().stdin.as_mut().unwrap(), "exit").unwrap(),
            by_main,
        );
    }

    #[test]
    fn a_thread_exits_the_process() {
        if own_process::is_child() {
            child(async {
                std::thread::spawn(|| exit_on_a_line());
                registered(CaServer::builder()).await.run().await.unwrap();
            });
        }
        check(
            "ca_signal_exit::registered_in_dns::a_thread_exits_the_process",
            a_line,
            by_exit,
        );
    }

    /// The callbacks are run by a program that ends in its own way.
    #[test]
    fn a_thread_runs_the_exit_callbacks() {
        if own_process::is_child() {
            child(async {
                std::thread::spawn(|| {
                    let _ = std::io::stdin().read_line(&mut String::new());
                    exit::call_at_exits();
                    std::process::exit(3);
                });
                registered(CaServer::builder()).await.run().await.unwrap();
            });
        }
        check(
            "ca_signal_exit::registered_in_dns::a_thread_runs_the_exit_callbacks",
            a_line,
            by_exit,
        );
    }

    #[test]
    fn the_only_worker_exits_the_process() {
        if own_process::is_child() {
            child_on(1, async {
                tokio::spawn(async {
                    a_line_comes_in().await;
                    exit::exit(3)
                });
                registered(CaServer::builder()).await.run().await.unwrap();
            });
        }
        check(
            "ca_signal_exit::registered_in_dns::the_only_worker_exits_the_process",
            a_line,
            by_exit,
        );
    }

    #[test]
    fn the_task_of_the_server_exits_the_process() {
        if own_process::is_child() {
            child(async {
                exit_from_the_task_of(registered(CaServer::builder()).await).await;
            });
        }
        check(
            "ca_signal_exit::registered_in_dns::the_task_of_the_server_exits_the_process",
            a_line,
            by_exit,
        );
    }

    #[test]
    fn a_local_set_exits_the_process() {
        if own_process::is_child() {
            child(async {
                let server = registered(CaServer::builder()).await;
                tokio::task::LocalSet::new()
                    .run_until(exit_from_the_task_of(server))
                    .await;
            });
        }
        check(
            "ca_signal_exit::registered_in_dns::a_local_set_exits_the_process",
            a_line,
            by_exit,
        );
    }

    #[test]
    fn the_only_thread_exits_the_process() {
        if own_process::is_child() {
            child_on_its_only_thread(async {
                exit_from_the_task_of(registered(CaServer::builder()).await).await;
            });
        }
        check(
            "ca_signal_exit::registered_in_dns::the_only_thread_exits_the_process",
            a_line,
            by_exit,
        );
    }

    /// The server is run once the exit callbacks have.
    #[test]
    fn a_process_that_exits_starts_no_server() {
        if own_process::is_child() {
            child(async {
                let server = registered(CaServer::builder()).await;
                let (tx, rx) = tokio::sync::oneshot::channel::<()>();
                exit::at_exit("ca_signal_exit", || drop(tx));
                std::thread::spawn(|| exit::exit(3));
                let _ = rx.await;
                server.run().await.unwrap();
            });
        }
        let test = "ca_signal_exit::registered_in_dns::a_process_that_exits_starts_no_server";
        let dns = Dns::start(|_| Answer::After(Duration::ZERO));
        let (mut child, rx) = spawn_child_with(test, None, None, &[(DNS, dns.addr.to_string())]);
        let status = ended(&mut child, FACT_BUDGET).expect("the process outlived its exit");
        assert!(by_exit(status), "{status:?}");
        let log: Vec<String> = rx.iter().collect();
        assert_eq!(dns.arrived.try_iter().count(), 0, "{log:?}");
    }

    /// `main` gives up on its server and returns: no exit callback runs.
    #[test]
    fn main_drops_its_run() {
        if own_process::is_child() {
            child(async { dropped_on_a_line(registered(CaServer::builder()).await).await });
        }
        check(
            "ca_signal_exit::registered_in_dns::main_drops_its_run",
            a_line,
            by_main,
        );
    }

    #[test]
    fn an_only_thread_drops_its_run() {
        if own_process::is_child() {
            child_on_its_only_thread(async {
                dropped_on_a_line(registered(CaServer::builder()).await).await;
            });
        }
        check(
            "ca_signal_exit::registered_in_dns::an_only_thread_drops_its_run",
            a_line,
            by_main,
        );
    }

    #[test]
    fn main_aborts_the_task_of_its_run() {
        if own_process::is_child() {
            child(async {
                let server = registered(CaServer::builder()).await;
                let run = tokio::spawn(async move { server.run().await });
                a_line_comes_in().await;
                run.abort();
                assert!(run.await.unwrap_err().is_cancelled());
            });
        }
        check(
            "ca_signal_exit::registered_in_dns::main_aborts_the_task_of_its_run",
            a_line,
            by_main,
        );
    }

    /// `main` returns, and its runtime drops the IOC with its other tasks.
    #[test]
    fn a_runtime_drops_an_ioc() {
        if own_process::is_child() {
            child(async {
                tokio::spawn(ioc());
                a_line_comes_in().await;
            });
        }
        check(
            "ca_signal_exit::registered_in_dns::a_runtime_drops_an_ioc",
            a_line,
            by_main,
        );
    }

    /// The wait has a bound, and the log says once that it was reached.
    fn check_left(test: &str, end: fn(&mut Ioc), ended_by: fn(ExitStatus) -> bool) {
        let dns = Dns::start(|message| {
            if records(message, DNSClass::NONE).is_empty() {
                Answer::After(Duration::ZERO)
            } else {
                Answer::Never
            }
        });
        let log = ended_registered(test, None, &dns, end, ended_by);
        assert_given_up_once(&log);
    }

    #[track_caller]
    fn assert_given_up_once(log: &[String]) {
        let said = |what| log.iter().filter(|line| line.contains(what)).count();
        assert_eq!(said("DNS UPDATE delete on shutdown failed"), 1, "{log:?}");
        assert_eq!(said("DNS UPDATE: unregistered"), 0, "{log:?}");
    }

    #[test]
    fn a_silent_dns_server_is_left_by_sigterm() {
        if own_process::is_child() {
            child(async { registered(CaServer::builder()).await.run().await.unwrap() });
        }
        check_left(
            "ca_signal_exit::registered_in_dns::a_silent_dns_server_is_left_by_sigterm",
            sigterm,
            by_sigterm,
        );
    }

    #[test]
    fn a_silent_dns_server_is_left_by_the_only_thread() {
        if own_process::is_child() {
            child_on_its_only_thread(async {
                exit_from_the_task_of(registered(CaServer::builder()).await).await;
            });
        }
        check_left(
            "ca_signal_exit::registered_in_dns::a_silent_dns_server_is_left_by_the_only_thread",
            a_line,
            by_exit,
        );
    }

    #[test]
    fn a_silent_dns_server_is_left_by_a_dropped_run() {
        if own_process::is_child() {
            child(async { dropped_on_a_line(registered(CaServer::builder()).await).await });
        }
        check_left(
            "ca_signal_exit::registered_in_dns::a_silent_dns_server_is_left_by_a_dropped_run",
            a_line,
            by_main,
        );
    }

    /// `end` the child while its first UPDATE is unanswered, by a server that
    /// answers that one late or none at all.
    fn check_while_registering(test: &str, end: fn(&mut Ioc), ended_by: fn(ExitStatus) -> bool) {
        for late in [true, false] {
            let dns = Dns::start(move |message| match late {
                true if !is_an_add(message) => Answer::After(Duration::ZERO),
                true => Answer::WithTheNext,
                false => Answer::Never,
            });
            let vars = [(DNS, dns.addr.to_string())];
            let (mut child, rx) = spawn_child_with(test, None, None, &vars);
            dns.wait_for_an_add();
            end(&mut child);
            let status = ended(&mut child, FACT_BUDGET).expect("the IOC outlived its end");
            assert!(ended_by(status), "{status:?}");
            let log: Vec<_> = rx.iter().collect();
            if late {
                // Sent on a second connection too, which may be served first.
                let withdrawn = dns.withdrawn().concat();
                for of in [RecordType::SRV, RecordType::TXT, RecordType::PTR] {
                    assert!(withdrawn.contains(&of), "{of} in {withdrawn:?}: {log:?}");
                }
            } else {
                assert_given_up_once(&log);
            }
        }
    }

    #[test]
    fn sigterm_comes_while_it_registers() {
        if own_process::is_child() {
            child(async { registered(CaServer::builder()).await.run().await.unwrap() });
        }
        check_while_registering(
            "ca_signal_exit::registered_in_dns::sigterm_comes_while_it_registers",
            sigterm,
            by_sigterm,
        );
    }

    #[test]
    fn a_thread_exits_while_it_registers() {
        if own_process::is_child() {
            child(async {
                std::thread::spawn(|| exit_on_a_line());
                registered(CaServer::builder()).await.run().await.unwrap();
            });
        }
        check_while_registering(
            "ca_signal_exit::registered_in_dns::a_thread_exits_while_it_registers",
            a_line,
            by_exit,
        );
    }

    #[test]
    fn main_drops_its_run_while_it_registers() {
        if own_process::is_child() {
            child(async { dropped_on_a_line(registered(CaServer::builder()).await).await });
        }
        check_while_registering(
            "ca_signal_exit::registered_in_dns::main_drops_its_run_while_it_registers",
            a_line,
            by_main,
        );
    }
}

/// Whatever ends the process, the audit log says first what the server knows
/// of the writes it leaves behind.
#[cfg(target_os = "linux")]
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
            says_it_serves(serve).await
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
            .block_on(says_it_serves(serve));
        std::process::exit(0)
    }

    /// [`child`] on a runtime of the one thread that runs `serve`.
    pub(super) fn child_on_its_only_thread<F: Future<Output = ()>>(serve: F) -> ! {
        at_exit();
        tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap()
            .block_on(says_it_serves(serve));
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
#[cfg(target_os = "linux")]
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
        /// The pipe goes before that: the backup is written next, and to a pipe
        /// that waits for a reader, as in C.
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
            std::fs::remove_file(&self.0).unwrap();
            drop((both, held));
        }
    }

    /// `end` the child with its one set's first save under way.
    fn check(test: &str, end: fn(&mut Ioc), ended_by: fn(ExitStatus) -> bool) {
        // absence-window: an IOC that does not wait for the save ends at once
        check_held(test, end, ended_by, Duration::from_millis(500));
    }

    /// [`check`] with the save `held` up for so long: what the child printed.
    fn check_held(
        test: &str,
        end: fn(&mut Ioc),
        ended_by: fn(ExitStatus) -> bool,
        held_for: Duration,
    ) -> Vec<String> {
        let dir = tempfile::tempdir().unwrap();
        let disk = DeadDisk::new(dir.path());
        let vars = [(DIR, dir.path().to_str().unwrap().to_owned())];
        let (mut child, rx) = spawn_child_with(test, None, None, &vars);
        let held = disk.holds_the_save();
        serves(&rx);

        end(&mut child);
        assert_eq!(ended(&mut child, held_for), None);
        disk.answers(held);
        let status = ended_within_the_budget(&mut child);
        assert!(ended_by(status), "{status:?}");
        let saved = std::fs::read_to_string(dir.path().join("x.sav")).unwrap();
        assert!(saved.lines().any(|line| line == "X 1"), "{saved:?}");
        assert!(saved.ends_with("<END>\n"), "{saved:?}");
        rx.iter().collect()
    }

    pub(super) fn eof(child: &mut Ioc) {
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
    pub(super) async fn dropped_on_a_line(server: CaServer) {
        tokio::select! {
            ended = server.run() => panic!("{ended:?}"),
            () = a_line_comes_in() => {}
        }
    }

    pub(super) fn by_main(status: ExitStatus) -> bool {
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

    /// The limit for a stuck call does not cut a save: the exit says what it
    /// waits for, and no more.
    fn check_past_the_limit(test: &str, end: fn(&mut Ioc), ended_by: fn(ExitStatus) -> bool) {
        let held_for = exit::CALL_LIMIT + Duration::from_secs(2);
        let printed = check_held(test, end, ended_by, held_for);
        // A thread that ends late on a loaded machine is not the save.
        let waits: Vec<_> = (printed.iter())
            .filter(|l| l.contains("waiting for") && !l.starts_with("exit: waiting for thread '"))
            .collect();
        assert!(!waits.is_empty(), "{printed:?}");
        for wait in waits {
            assert!(
                wait.starts_with("exit: still waiting for save file '")
                    && wait.contains("/x.sav' to close; ")
                    && wait.contains("SIGINT or SIGTERM ends the process "),
                "{printed:?}"
            );
        }
    }

    #[test]
    fn of_more_than_ten_seconds_is_finished() {
        if own_process::is_child() {
            child(async { saving().await.run_with_shell(|_| {}).await.unwrap() });
        }
        check_past_the_limit(
            "ca_signal_exit::with_a_save_under_way::of_more_than_ten_seconds_is_finished",
            eof,
            |status| status.code() == Some(0),
        );
    }

    /// The wait needs nothing of the runtime, whose one worker waits.
    #[test]
    fn of_more_than_ten_seconds_is_finished_beside_an_only_worker() {
        if own_process::is_child() {
            child_on(1, async {
                let ioc = tokio::spawn(async { exit_from_the_task_of(saving().await).await });
                ioc.await.unwrap();
            });
        }
        check_past_the_limit(
            "ca_signal_exit::with_a_save_under_way::of_more_than_ten_seconds_is_finished_beside_an_only_worker",
            a_line,
            by_exit,
        );
    }

    /// The drop and the exit callbacks wait for it together.
    #[test]
    fn of_more_than_ten_seconds_is_finished_for_a_dropped_run() {
        if own_process::is_child() {
            child(async {
                dropped_on_a_line(saving().await).await;
                exit::call_at_exits();
            });
        }
        check_past_the_limit(
            "ca_signal_exit::with_a_save_under_way::of_more_than_ten_seconds_is_finished_for_a_dropped_run",
            a_line,
            by_main,
        );
    }
}

/// A program that runs the exit callbacks and goes on, as `call_at_exits`
/// lets it, still ends by a signal.
#[cfg(target_os = "linux")]
mod after_the_exit_callbacks {
    use super::once_the_run_has_gone::inside_a_grace;
    use super::with_a_write_open::{a_line, a_line_comes_in, child};
    use super::*;

    use std::io::Write;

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

    /// `asks_to_end` once the callbacks have run.
    fn check(test: &str, asks_to_end: fn(&mut Ioc, &dyn Fn()), sig: i32) {
        let (mut child, rx) = spawn_child(test, None, None);
        serves(&rx);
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
        let test = "ca_signal_exit::after_the_exit_callbacks::a_drain_still_ends_the_program";
        inside_a_grace(|grace| {
            let (mut child, rx) = spawn_child(test, Some(&grace.to_string()), None);
            serves(&rx);
            kill(&mut child, libc::SIGTERM);
            // Fails once the grace is over.
            let _ = writeln!(child.0.process().stdin.as_mut().unwrap());
            let gone_on = rx.iter().any(|line| line.contains(GONE_ON));
            let st = ended(&mut child, fact_budget::FACT_BUDGET).expect("the program outlived it");
            assert_eq!(st.signal(), Some(libc::SIGTERM), "{st:?}");
            gone_on
        });
    }
}

/// `main` cannot end the process while another thread is ending it.
#[cfg(target_os = "linux")]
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
        serves(&rx);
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
            let (stop, mut stopped) = epics_base_rs::runtime::sync::mpsc::channel::<Infallible>(1);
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

/// A signal ends the process once the server's run has gone too, and is the
/// caller's if that dropped the run for it.
#[expect(clippy::disallowed_methods, reason = "a program's own listener")]
#[cfg(target_os = "linux")]
mod once_the_run_has_gone {
    use super::with_a_write_open::{a_line_comes_in, child};
    use super::*;

    use epics_base_rs::server::shutdown_signal::received;
    use epics_ca_rs::server::CaServer;
    use std::pin::Pin;
    use tokio::signal::unix::{Signal, SignalKind, signal};

    pub(super) const BOTH: [i32; 2] = [libc::SIGTERM, libc::SIGINT];
    pub(super) const GONE: &str = "ca-signal-exit: the run has gone";
    pub(super) const HOW: &str = "CA_SIGNAL_EXIT_HOW";

    pub(super) fn how() -> String {
        std::env::var(HOW).unwrap()
    }

    pub(super) async fn server() -> CaServer {
        let server = CaServer::builder().port(0).tcp_port(0).build();
        server.await.unwrap()
    }

    pub(super) async fn once(there: impl Fn() -> bool) {
        while !there() {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }

    /// Whether `server` takes a new client, as it does until it drains.
    async fn greets_a_client(server: &CaServer) -> bool {
        use tokio::{io::AsyncReadExt, net::TcpStream};
        let client = TcpStream::connect(("127.0.0.1", server.tcp_port()));
        client.await.unwrap().read_u8().await.is_ok()
    }

    /// Returns once this process catches both signals.
    pub(super) async fn caught() {
        once(|| BOTH.iter().all(|&sig| catches("self", sig))).await;
    }

    /// Run a server until its run has gone in the way named.
    pub(super) async fn gone(how: &str) {
        let server = server().await;
        match how {
            "dropped" => tokio::select! {
                ended = server.run() => panic!("{ended:?}"),
                () = caught() => {}
            },
            "aborted" => {
                let run = tokio::spawn(async move { server.run().await });
                caught().await;
                run.abort();
                assert!(run.await.unwrap_err().is_cancelled());
            }
            "returned" => server.run_with_shell(|_| {}).await.unwrap(),
            // It finds no descriptor for its beacons.
            "failed" => {
                let was = descriptors(None);
                descriptors(Some(libc::rlimit { rlim_cur: 0, ..was }));
                let ended = server.run().await;
                descriptors(Some(was));
                ended.unwrap_err();
            }
            _ => unreachable!("{how}"),
        }
    }

    /// The limit on this process's descriptors, once it is `to`.
    fn descriptors(to: Option<libc::rlimit>) -> libc::rlimit {
        let mut now = libc::rlimit {
            rlim_cur: 0,
            rlim_max: 0,
        };
        // SAFETY: both take a pointer to a `rlimit` that outlives the call.
        unsafe {
            if let Some(to) = to {
                assert_eq!(libc::setrlimit(libc::RLIMIT_NOFILE, &to), 0);
            }
            assert_eq!(libc::getrlimit(libc::RLIMIT_NOFILE, &mut now), 0);
        }
        now
    }

    fn spawn(test: &str, how: &str, drain: Option<&str>, ignore: Option<i32>) -> (Ioc, Lines) {
        let test = format!("ca_signal_exit::once_the_run_has_gone::{test}");
        let (mut child, rx) = spawn_child_with(&test, drain, ignore, &[(HOW, how.to_string())]);
        if how == "returned" {
            drop(child.0.process().stdin.take());
        }
        (child, rx)
    }

    pub(super) type Lines = Receiver<String>;

    /// Asks `shows` what a child does inside its grace, given in seconds: again
    /// with a longer one when the child was held up until that was over.
    pub(super) fn inside_a_grace(shows: impl FnMut(u64) -> bool) {
        assert!([1, 6, 36].into_iter().any(shows), "not inside its grace");
    }

    pub(super) fn has_gone(rx: &Lines) {
        assert!(rx.iter().any(|line| line.contains(GONE)), "it never went");
    }

    #[test]
    fn a_signal_ends_the_process() {
        const TEST: &str = "a_signal_ends_the_process";
        if own_process::is_child() {
            match how().as_str() {
                "beside a wait elsewhere" => child(async {
                    gone("dropped").await;
                    for kind in [SignalKind::terminate(), SignalKind::interrupt()] {
                        let mut own = signal(kind).unwrap();
                        tokio::spawn(async move { own.recv().await });
                    }
                    println!("{GONE}");
                    std::future::pending().await
                }),
                how => child(async {
                    gone(how).await;
                    println!("{GONE}");
                    std::future::pending().await
                }),
            }
        }
        std::thread::scope(|all| {
            for how in [
                "dropped",
                "aborted",
                "returned",
                "failed",
                "beside a wait elsewhere",
            ] {
                for sig in BOTH {
                    all.spawn(move || {
                        let (mut child, rx) = spawn(TEST, how, None, None);
                        has_gone(&rx);
                        kill(&mut child, sig);
                        killed_by(child, &rx, sig, fact_budget::FACT_BUDGET);
                    });
                }
            }
        });
    }

    /// Nothing of the run's is left to end the process in the middle of what
    /// it does for a signal.
    #[test]
    fn a_signal_after_its_runtime_is_the_programs() {
        const TEST: &str = "a_signal_after_its_runtime_is_the_programs";
        const SAVING: &str = "ca-signal-exit: saving";
        if own_process::is_child() {
            let runtime = tokio::runtime::Runtime::new().unwrap();
            let handle = runtime.handle().clone();
            match how().as_str() {
                "with its runtime" => runtime.block_on(async {
                    let server = server().await;
                    tokio::spawn(async move { server.run().await });
                    caught().await;
                }),
                "as its runtime went" => {
                    std::thread::spawn(move || {
                        let _ = handle.block_on(async { server().await.run().await });
                    });
                    runtime.block_on(caught());
                }
                "before its runtime" => runtime.block_on(gone("dropped")),
                how => unreachable!("{how}"),
            }
            drop(runtime);
            child(async {
                let mut terminate = signal(SignalKind::terminate()).unwrap();
                let mut interrupt = signal(SignalKind::interrupt()).unwrap();
                println!("{GONE}");
                tokio::select! {
                    _ = terminate.recv() => {}
                    _ = interrupt.recv() => {}
                }
                println!("{SAVING}");
                a_line_comes_in().await;
            });
        }
        std::thread::scope(|all| {
            for how in [
                "with its runtime",
                "as its runtime went",
                "before its runtime",
            ] {
                for sig in BOTH {
                    all.spawn(move || {
                        let (mut child, rx) = spawn(TEST, how, None, None);
                        has_gone(&rx);
                        kill(&mut child, sig);
                        assert!(rx.iter().any(|line| line.contains(SAVING)), "{how} {sig}");
                        saves_then_exits(child, &format!("{how} {sig}"));
                    });
                }
            }
        });
    }

    /// `child` goes on until its stdin ends, and exits 0 then.
    pub(super) fn saves_then_exits(mut child: Ioc, what: &str) {
        let saving = ended(&mut child, Duration::from_millis(400));
        assert_eq!(saving, None, "{what}");
        drop(child.0.process().stdin.take());
        let ended = ended(&mut child, fact_budget::FACT_BUDGET);
        assert_eq!(ended.expect("it goes on").code(), Some(0), "{what}");
    }

    #[test]
    fn the_signal_a_caller_dropped_it_for_is_the_callers() {
        const TEST: &str = "the_signal_a_caller_dropped_it_for_is_the_callers";
        const ANOTHER: &str = "another";
        const SHELL: &str = "shell";
        if own_process::is_child() {
            child(async {
                let own = |kind| -> Signal { signal(kind).unwrap() };
                let mut terminate = own(SignalKind::terminate());
                let mut interrupt = own(SignalKind::interrupt());
                let server = server().await;
                type Run<'a> =
                    Pin<Box<dyn Future<Output = epics_base_rs::error::CaResult<()>> + 'a>>;
                let run: Run = if how().contains(SHELL) {
                    Box::pin(server.run_with_shell(|_| {}))
                } else {
                    Box::pin(async move { server.run().await })
                };
                tokio::select! {
                    ended = run => panic!("{ended:?}"),
                    _ = terminate.recv() => {}
                    _ = interrupt.recv() => {}
                }
                println!("{GONE}");
                a_line_comes_in().await;
            });
        }
        std::thread::scope(|all| {
            for how in ["", ANOTHER, SHELL, "shell, another"] {
                for sig in BOTH {
                    all.spawn(move || {
                        let (mut child, rx) = spawn(TEST, how, None, None);
                        serves(&rx);
                        kill(&mut child, sig);
                        has_gone(&rx);
                        if !how.contains(ANOTHER) {
                            return saves_then_exits(child, &format!("{how} {sig}"));
                        }
                        let saving = ended(&mut child, Duration::from_millis(400));
                        assert_eq!(saving, None, "{how} {sig}");
                        kill(&mut child, sig);
                        killed_by(child, &rx, sig, fact_budget::FACT_BUDGET);
                    });
                }
            }
        });
    }

    /// Its drain is what tells its answer from the process's own.
    #[test]
    fn a_second_server_answers_for_itself() {
        if own_process::is_child() {
            child(async {
                gone("dropped").await;
                let server = server().await;
                let mark = epics_base_rs::server::db_server::serving_mark([
                    epics_ca_rs::server::RSRV_SERVER,
                ]);
                let mut run = tokio::spawn(async move { server.run().await });
                let failed =
                    epics_base_rs::server::db_server::serving_or_ended(&mark, &mut run).await;
                assert!(failed.is_none());
                println!("{GONE}");
                std::future::pending().await
            });
        }
        let test = "a_second_server_answers_for_itself";
        let (child, rx) = spawn(test, "", Some("1"), None);
        has_gone(&rx);
        drains_then_ends(child, rx);
    }

    #[test]
    fn a_later_ioc_answers_for_itself() {
        const STOPPED: &str = "ca-signal-exit: the IOC stopped its runner";
        struct Runner;
        impl Drop for Runner {
            fn drop(&mut self) {
                println!("{STOPPED}");
            }
        }
        if own_process::is_child() {
            child(async {
                gone("dropped").await;
                let ioc = epics_base_rs::server::ioc_app::IocApplication::new().port(0);
                let ended = ioc.run(|_config| async {
                    let _runner = Runner;
                    epics_base_rs::server::db_server::announce_serving("probe");
                    println!("{GONE}");
                    std::future::pending().await
                });
                ended.await.unwrap();
            });
        }
        for sig in BOTH {
            let (mut child, rx) = spawn("a_later_ioc_answers_for_itself", "", None, None);
            has_gone(&rx);
            kill(&mut child, sig);
            assert!(rx.iter().any(|line| line.contains(STOPPED)), "{sig}");
            killed_by(child, &rx, sig, fact_budget::FACT_BUDGET);
        }
    }

    #[test]
    fn a_run_dropped_in_its_drain_ends_the_process_after_the_grace() {
        if own_process::is_child() {
            child(async {
                let server = server().await;
                let draining = async {
                    once(|| received().is_some()).await;
                    while greets_a_client(&server).await {}
                };
                tokio::select! {
                    biased;
                    ended = server.run() => panic!("{ended:?}"),
                    () = draining => {}
                }
                println!("{GONE}");
                std::future::pending().await
            });
        }
        let test = "a_run_dropped_in_its_drain_ends_the_process_after_the_grace";
        inside_a_grace(|grace| {
            let (mut child, rx) = spawn(test, "", Some(&grace.to_string()), None);
            serves(&rx);
            let asked = Instant::now();
            kill(&mut child, libc::SIGTERM);
            // Held up until the grace is over, it may exit ahead of saying it.
            let mut says = rx
                .iter()
                .filter(|l| l.contains(GONE) || l.contains(AT_EXIT));
            if !says.next().is_some_and(|l| l.contains(GONE)) {
                return false;
            }
            killed_by(child, &rx, libc::SIGTERM, fact_budget::FACT_BUDGET);
            assert!(asked.elapsed() >= Duration::from_secs(grace), "no grace");
            true
        });
    }

    #[test]
    fn an_inherited_sig_ign_stays() {
        if own_process::is_child() {
            child(async {
                let server = server().await;
                tokio::select! {
                    ended = server.run() => panic!("{ended:?}"),
                    () = a_line_comes_in() => {}
                }
                println!("{GONE}");
                std::future::pending().await
            });
        }
        let test = "an_inherited_sig_ign_stays";
        let (mut child, rx) = spawn(test, "", None, Some(libc::SIGINT));
        serves(&rx);
        use std::io::Write as _;
        writeln!(child.0.process().stdin.as_mut().unwrap()).unwrap();
        has_gone(&rx);
        kill(&mut child, libc::SIGINT);
        assert_eq!(ended(&mut child, Duration::from_millis(500)), None);
        kill(&mut child, libc::SIGTERM);
        killed_by(child, &rx, libc::SIGTERM, fact_budget::FACT_BUDGET);
    }
}

/// A run that its caller holds and does not poll: a signal ends the process all
/// the same, unless the caller goes on with the run or drops it in time.
#[expect(clippy::disallowed_methods, reason = "a program's own listener")]
#[cfg(target_os = "linux")]
mod while_the_run_is_held {
    use super::once_the_run_has_gone::{
        BOTH, GONE, HOW, Lines, caught, gone, has_gone, how, once, saves_then_exits, server,
    };
    use super::with_a_write_open::{a_line_comes_in, child, child_on};
    use super::*;

    use std::future::{pending, ready};
    use std::pin::pin;

    use epics_base_rs::server::ioc_app::IocApplication;
    use epics_base_rs::server::shutdown_signal::{ShutdownSignal, TAKES_UP, received, recv};
    use epics_ca_rs::server::CaServerBuilder;
    use fact_budget::FACT_BUDGET;
    use tokio::signal::unix::{SignalKind, signal};

    const HELD: &str = "ca-signal-exit: the run is held";
    const IN_ITS_DRAIN: &str = "in its drain";
    const BESIDE_A_CALL: &str = "its only worker in a call";

    /// Poll `run` until `then`, and hold it from there on, during what `begin`
    /// begins.
    async fn hold<T: std::fmt::Debug, W: Future<Output = ()>>(
        run: impl Future<Output = T>,
        then: impl Future<Output = ()>,
        begin: impl FnOnce() -> W,
    ) {
        let mut run = pin!(run);
        tokio::select! {
            biased;
            ended = &mut run => panic!("{ended:?}"),
            () = then => {}
        }
        let what = begin();
        println!("{HELD}");
        what.await
    }

    /// The first of both signals from here on, of which the program is told
    /// itself.
    fn told() -> impl Future<Output = ()> {
        let mut terminate = signal(SignalKind::terminate()).unwrap();
        let mut interrupt = signal(SignalKind::interrupt()).unwrap();
        async move {
            tokio::select! {
                _ = terminate.recv() => {}
                _ = interrupt.recv() => {}
            }
        }
    }

    async fn holds(how: &str) {
        match how {
            "" => hold(server().await.run(), caught(), pending).await,
            "told itself" => {
                let goes_on = || {
                    let told = told();
                    async {
                        told.await;
                        pending().await
                    }
                };
                hold(server().await.run(), caught(), goes_on).await
            }
            IN_ITS_DRAIN => {
                let draining = once(|| received().is_some());
                hold(server().await.run(), draining, pending).await
            }
            "another after it" => {
                gone("dropped").await;
                let waits = async {
                    tokio::join!(
                        recv(ShutdownSignal::Terminate),
                        recv(ShutdownSignal::Interrupt)
                    )
                };
                hold(waits, ready(()), pending).await
            }
            BESIDE_A_CALL => {
                let server = server().await;
                tokio::spawn(async move { server.run().await });
                caught().await;
                tokio::spawn(async {
                    println!("{HELD}");
                    loop {
                        std::thread::park();
                    }
                });
                pending().await
            }
            "an IOC's" => {
                let ioc = IocApplication::new().port(0);
                let ended = ioc.run(|config| async move {
                    let server = CaServerBuilder::serving(config.db, None, None);
                    let server = server.port(0).tcp_port(0).build().await?;
                    let caught = once(|| catches("self", libc::SIGTERM));
                    hold(server.run_without_signals(), caught, pending).await;
                    Ok(())
                });
                ended.await.unwrap()
            }
            how => unreachable!("{how}"),
        }
    }

    fn spawn(test: &str, how: &str, drain: Option<&str>) -> (Ioc, Lines) {
        let test = format!("ca_signal_exit::while_the_run_is_held::{test}");
        spawn_child_with(&test, drain, None, &[(HOW, how.to_string())])
    }

    fn is_held(rx: &Lines) {
        assert!(rx.iter().any(|line| line.contains(HELD)), "it is not held");
    }

    #[test]
    fn a_signal_ends_the_process_once() {
        if own_process::is_child() {
            let workers = if how() == BESIDE_A_CALL { 1 } else { 2 };
            child_on(workers, async { holds(&how()).await });
        }
        std::thread::scope(|all| {
            for (how, drain, signals) in [
                ("", None, &BOTH[..]),
                (BESIDE_A_CALL, None, &BOTH),
                ("", Some("1"), &BOTH),
                ("told itself", None, &BOTH),
                ("another after it", None, &BOTH),
                (IN_ITS_DRAIN, Some("1"), &[libc::SIGTERM]),
                ("an IOC's", Some("1"), &[libc::SIGTERM]),
            ] {
                for &sig in signals {
                    all.spawn(move || ends_once(how, drain, sig));
                }
            }
        });
    }

    fn ends_once(how: &str, drain: Option<&str>, sig: i32) {
        let what = format!("{how} {drain:?} {sig}");
        let (mut child, rx) = spawn("a_signal_ends_the_process_once", how, drain);
        if how == IN_ITS_DRAIN {
            serves(&rx);
            kill(&mut child, sig);
        }
        is_held(&rx);
        kill(&mut child, sig);
        if ended(&mut child, Duration::from_millis(500)).is_none() {
            kill(&mut child, sig);
        }
        let status = ended(&mut child, FACT_BUDGET);
        let status = status.unwrap_or_else(|| panic!("{what}: it outlived the signal"));
        assert_eq!(status.signal(), Some(sig), "{what}: {status:?}");
        let at_exit = rx.iter().filter(|line| line.contains(AT_EXIT)).count();
        assert_eq!(at_exit, 1, "{what}");
    }

    #[test]
    fn one_dropped_in_time_leaves_the_signal_to_its_caller() {
        if own_process::is_child() {
            child(async {
                let busy = || {
                    let told = told();
                    async {
                        told.await;
                        // not-a-wait: what the program is busy with
                        tokio::time::sleep(TAKES_UP / 3).await;
                    }
                };
                hold(server().await.run(), caught(), busy).await;
                println!("{GONE}");
                a_line_comes_in().await;
            });
        }
        std::thread::scope(|all| {
            for sig in BOTH {
                all.spawn(move || {
                    let test = "one_dropped_in_time_leaves_the_signal_to_its_caller";
                    let (mut child, rx) = spawn(test, "", None);
                    is_held(&rx);
                    kill(&mut child, sig);
                    has_gone(&rx);
                    assert_eq!(ended(&mut child, TAKES_UP), None, "{sig}");
                    saves_then_exits(child, &sig.to_string());
                });
            }
        });
    }
}
