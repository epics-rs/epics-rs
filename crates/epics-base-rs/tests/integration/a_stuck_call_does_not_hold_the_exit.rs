//! A device call that does not return holds the end of its IOC no longer than
//! the bound of the way out; its record is then named and left as it is. While
//! something of the way out is waited for, a second signal ends the process.

use std::io::{BufRead, BufReader, Read, Write};
use std::process::{ExitStatus, Stdio};
use std::sync::mpsc::{Receiver, RecvTimeoutError, Sender, channel};
use std::sync::{Arc, OnceLock};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::exit::{self, Closer};
use epics_base_rs::server::ioc_app::IocApplication;
use epics_base_rs::types::EpicsValue;
use fact_budget::FACT_BUDGET;

const NAME: &str = "STUCK_CALL_TEST";
const DIR: &str = "STUCK_CALL_DIR";
/// Set for an IOC with an exit callback that runs after `iocShutdown` and
/// closes until the call of `S` has returned.
const CLOSES: &str = "STUCK_CALL_CLOSES";
/// Set for an IOC whose server goes on.
const SERVES: &str = "STUCK_CALL_SERVES";
const IN_ITS_CALL: &str = "S is in its call";
const FILES_CLOSE: &str = "the files begin to close";
const HAS_RETURNED: &str = "the call has returned";

mod one_worker {
    #[epics_base_rs::epics_main(worker_threads = 1)]
    pub async fn main() {
        super::ioc().await
    }
}

mod four_workers {
    #[epics_base_rs::epics_main(worker_threads = 4)]
    pub async fn main() {
        super::ioc().await
    }
}

/// A client's put runs on a task of the runtime, and without one on the
/// client's own thread.
fn as_a_server(put: impl Future<Output = ()> + Send + 'static) {
    use epics_base_rs::runtime::task;
    #[cfg(tokio_backend)]
    task::Reactor::current().unwrap().spawn(put);
    #[cfg(exec_backend)]
    std::thread::spawn(move || task::block_on_sync(put).unwrap());
}

/// Returns once a signal would not end this process by its default action.
async fn signals_are_caught() {
    #[cfg(all(target_os = "linux", tokio_backend))]
    loop {
        let status = std::fs::read_to_string("/proc/self/status").unwrap();
        let caught = status.lines().find_map(|l| l.strip_prefix("SigCgt:"));
        let caught = u64::from_str_radix(caught.unwrap().trim(), 16).unwrap();
        if [libc::SIGTERM, libc::SIGINT].map(|sig| caught >> (sig - 1) & 1) == [1, 1] {
            return;
        }
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
}

/// An IOC whose shell reads `exit` once `S` is in its device call, which
/// returns when the parent test writes a line.
async fn ioc() {
    static RETURNED: OnceLock<()> = OnceLock::new();
    exit::at_exit("files", || {
        let closing = Closer::new("the files").begin();
        println!("{FILES_CLOSE}");
        if std::env::var_os(CLOSES).is_some() {
            RETURNED.wait();
        }
        drop(closing);
        println!("the files are closed");
    });
    let (called, call) = epics_base_rs::runtime::sync::oneshot::channel();
    let called = Arc::new(std::sync::Mutex::new(Some(called)));
    let script = std::path::Path::new(&std::env::var(DIR).unwrap()).join("st.cmd");
    IocApplication::new()
        .register_subroutine("slow", move |_| {
            called.lock().unwrap().take().unwrap().send(()).unwrap();
            std::io::stdin().read_line(&mut String::new()).unwrap();
            println!("{HAS_RETURNED}");
            RETURNED.set(()).unwrap();
            Ok(0)
        })
        .startup_script(script.to_str().unwrap())
        .run(move |config| async move {
            signals_are_caught().await;
            as_a_server(async move {
                let put = config
                    .db
                    .put_record_field_from_ca("S", "PROC", EpicsValue::Long(1));
                let _ = put.await;
            });
            call.await.unwrap();
            println!("{IN_ITS_CALL}");
            if std::env::var_os(SERVES).is_some() {
                let (_keep, never) = epics_base_rs::runtime::sync::oneshot::channel::<()>();
                let _ = never.await;
            }
            Ok(())
        })
        .await
        .unwrap();
}

/// A started IOC and what it says, on both its streams.
struct Ioc {
    process: own_process::Running,
    lines: Receiver<String>,
    said: Vec<String>,
}

impl Ioc {
    fn start(mut child: own_process::Child) -> Self {
        child.command().stdin(Stdio::piped());
        let mut process = child.spawn();
        let (lines, said) = channel();
        forward(process.stdout(), lines.clone());
        forward(process.process().stderr.take().unwrap(), lines);
        Self {
            process,
            lines: said,
            said: Vec::new(),
        }
    }

    fn has_said(&self, what: &str) -> bool {
        self.said.iter().any(|l| l.contains(what))
    }

    /// Returns once each of `lines` has been said.
    fn until(&mut self, lines: &[&str]) {
        while !lines.iter().all(|line| self.has_said(line)) {
            let line = self.lines.recv_timeout(FACT_BUDGET);
            let said = &self.said;
            let line = line.unwrap_or_else(|e| panic!("{lines:?}: {e}, {said:#?}"));
            self.said.push(line);
        }
    }

    fn let_the_call_return(&mut self) {
        let stdin = self.process.process().stdin.as_mut();
        stdin.unwrap().write_all(b"\n").unwrap();
    }

    fn end(&mut self) -> ExitStatus {
        // Both readers end with the process.
        loop {
            match self.lines.recv_timeout(FACT_BUDGET) {
                Ok(line) => self.said.push(line),
                Err(RecvTimeoutError::Disconnected) => break,
                Err(e) => {
                    let _ = self.process.process().kill();
                    panic!("it goes on: {e}, {:#?}", self.said);
                }
            }
        }
        let status = self.process.process().wait().unwrap();
        println!("{status:?} {:#?}", self.said);
        status
    }

    /// What the way out says of `S`.
    fn of_the_record(&self) -> Vec<&str> {
        let said = self.said.iter().map(String::as_str);
        said.filter(|l| l.starts_with("exit: ") && l.contains("record"))
            .collect()
    }
}

fn forward(out: impl Read + Send + 'static, lines: Sender<String>) {
    std::thread::spawn(move || {
        for line in BufReader::new(out).lines().map_while(Result::ok) {
            let _ = lines.send(line);
        }
    });
}

/// `test` run again as an IOC of `records` with its files in `dir`.
fn child(
    test: &str,
    workers: &str,
    dir: &std::path::Path,
    records: &str,
    closes: bool,
) -> own_process::Child {
    let db = dir.join("t.db");
    std::fs::write(&db, records).unwrap();
    let script = format!("dbLoadRecords(\"{}\")\niocInit\n", db.display());
    std::fs::write(dir.join("st.cmd"), script).unwrap();
    let name = format!("a_stuck_call_does_not_hold_the_exit::{test}");
    let mut child = own_process::Child::new(&name);
    child.command().env(NAME, workers).env(DIR, dir);
    if closes {
        child.command().env(CLOSES, "");
    }
    child
}

fn on_one_and_on_four(case: impl Fn(&str) + Sync) {
    std::thread::scope(|all| {
        for workers in ["one", "four"] {
            let case = &case;
            all.spawn(move || case(workers));
        }
    });
}

/// `test` run again as an IOC of `records`, on one worker and on four, whose
/// call returns once `returns_after` is said: `then` sees it after its end,
/// with the time that took from the call's begin.
fn ended(
    test: &str,
    records: &str,
    returns_after: Option<&str>,
    closes: bool,
    then: impl Fn(&Ioc, Duration) + Sync,
) {
    on_one_and_on_four(|workers| {
        let dir = tempfile::tempdir().unwrap();
        let mut ioc = Ioc::start(child(test, workers, dir.path(), records, closes));
        ioc.until(&[IN_ITS_CALL]);
        let begun = Instant::now();
        if let Some(line) = returns_after {
            ioc.until(&[line]);
            ioc.let_the_call_return();
        }
        let status = ioc.end();
        assert!(status.success(), "{workers}: {status:?}");
        then(&ioc, begun.elapsed());
    });
}

fn is_the_ioc() -> bool {
    let child = own_process::is_child();
    if child {
        match std::env::var(NAME).unwrap().as_str() {
            "one" => one_worker::main(),
            _ => four_workers::main(),
        }
    }
    child
}

/// `S` has nothing to close; `N`, of its lock set, has.
const LINKED: &str = r#"
record(sub, "S") {field(SNAM, "slow") field(FLNK, "N")}
record(calc, "N") {field(INPA, "ELSEWHERE CA")}
"#;

const WAITS: &str = "exit: waiting for a call of record 'S', ";
const LEFT: &str = "exit: a call of record 'S' has not ended, not waiting for it";

/// Whether `line` is the way out's word on the call of `S`: of the eight
/// seconds, two stay for the others, and of six some may be over.
fn waits(line: &str) -> bool {
    let left = line.strip_prefix(WAITS);
    let left =
        left.and_then(|l| l.strip_suffix(" s at most, then 2 s at most for all other calls"));
    left.is_some_and(|left| (1..=6).contains(&left.parse().unwrap()))
}

/// When `docker stop` kills.
const KILLED: Duration = Duration::from_secs(10);

#[test]
fn one_that_returns_in_time_is_waited_for() {
    if is_the_ioc() {
        return;
    }
    let test = "one_that_returns_in_time_is_waited_for";
    ended(test, LINKED, Some(WAITS), false, |ioc, _| {
        let of_it = ioc.of_the_record();
        assert!(of_it.len() == 1 && waits(of_it[0]), "{of_it:?}");
        let in_order = [HAS_RETURNED, FILES_CLOSE, "the files are closed"];
        let said = ioc.said.iter().map(String::as_str);
        let said: Vec<_> = said.filter(|l| in_order.contains(l)).collect();
        assert_eq!(said, in_order);
    });
}

/// Passed by once, whether it returns while the exit goes on or never.
#[test]
fn one_past_the_bound_is_named_and_left() {
    if is_the_ioc() {
        return;
    }
    let test = "one_past_the_bound_is_named_and_left";
    std::thread::scope(|all| {
        for returns_after in [Some(LEFT), None] {
            all.spawn(move || {
                let returns = returns_after.is_some();
                ended(test, LINKED, returns_after, returns, |ioc, took| {
                    let of_it = ioc.of_the_record();
                    let as_said = of_it.len() == 2 && waits(of_it[0]) && of_it[1] == LEFT;
                    assert!(as_said, "{of_it:?}");
                    assert_eq!(ioc.has_said(HAS_RETURNED), returns);
                    assert!(ioc.has_said("the files are closed"));
                    assert!(returns || took < KILLED, "{took:?}");
                });
            });
        }
    });
}

/// C `doCloseLinks` locks no record that has nothing to close.
#[test]
fn one_with_nothing_to_close_is_not_waited_for() {
    if is_the_ioc() {
        return;
    }
    let test = "one_with_nothing_to_close_is_not_waited_for";
    let records = r#"record(sub, "S") {field(SNAM, "slow")}"#;
    ended(test, records, None, false, |ioc, _| {
        let of_it = ioc.of_the_record();
        assert!(of_it.is_empty(), "{of_it:?}");
        assert!(ioc.has_said("the files are closed"));
    });
}

#[cfg(target_os = "linux")]
mod told_by_a_signal {
    use super::*;

    use std::os::unix::process::ExitStatusExt;

    use libc::SIGTERM;

    const SECOND: &str = "exit: a second SIGINT or SIGTERM ends the process at once, \
                          and what is not saved or closed by then is lost";

    /// The IOC after its end, the signal it ended by, and the time that took
    /// from the first of `signals`. Each is sent once the lines before it have
    /// been said.
    fn ended_by(child: own_process::Child, signals: &[(&[&str], i32)]) -> (Ioc, i32, Duration) {
        let mut ioc = Ioc::start(child);
        let mut begun = None;
        for (after, sig) in signals {
            ioc.until(after);
            begun.get_or_insert_with(Instant::now);
            // SAFETY: a signal to our own child's pid.
            let sent = unsafe { libc::kill(ioc.process.process().id() as i32, *sig) };
            assert_eq!(sent, 0);
        }
        let status = ioc.end();
        let by = status.signal().unwrap_or_else(|| panic!("{status:?}"));
        (ioc, by, begun.unwrap().elapsed())
    }

    #[test]
    fn once_it_ends_within_the_bound() {
        if is_the_ioc() {
            return;
        }
        on_one_and_on_four(|workers| {
            let dir = tempfile::tempdir().unwrap();
            let test = "told_by_a_signal::once_it_ends_within_the_bound";
            let mut child = child(test, workers, dir.path(), LINKED, false);
            child.command().env(SERVES, "");
            let (ioc, by, took) = ended_by(child, &[(&[IN_ITS_CALL], SIGTERM)]);
            assert_eq!(by, SIGTERM);
            let count = |line: &str| ioc.said.iter().filter(|l| l.contains(line)).count();
            let caught = usize::from(cfg!(tokio_backend));
            assert_eq!(count(SECOND), caught);
            assert_eq!(count("a call of record 'S' has not ended"), caught);
            assert_eq!(count("the files are closed"), caught);
            assert!(took < KILLED, "{took:?}");
        });
    }

    /// Wherever the way out is, and whatever it was begun by.
    #[cfg(tokio_backend)]
    #[test]
    fn twice_it_ends_at_once() {
        if is_the_ioc() {
            return;
        }
        let alone = r#"record(sub, "S") {field(SNAM, "slow")}"#;
        std::thread::scope(|all| {
            for (serves, records, closes, first, second) in [
                (true, LINKED, false, IN_ITS_CALL, WAITS),
                (true, alone, true, IN_ITS_CALL, FILES_CLOSE),
                (false, LINKED, false, WAITS, WAITS),
                (false, alone, true, FILES_CLOSE, FILES_CLOSE),
            ] {
                all.spawn(move || {
                    on_one_and_on_four(|workers| {
                        let dir = tempfile::tempdir().unwrap();
                        let test = "told_by_a_signal::twice_it_ends_at_once";
                        let mut child = child(test, workers, dir.path(), records, closes);
                        if serves {
                            child.command().env(SERVES, "");
                        }
                        let signals: [(&[&str], _); 2] =
                            [(&[first], SIGTERM), (&[SECOND, second], libc::SIGINT)];
                        let (ioc, by, _) = ended_by(child, &signals);
                        assert_eq!(by, libc::SIGINT);
                        let ended = ["has not ended", "the files are closed"];
                        assert!(!ended.iter().any(|line| ioc.has_said(line)));
                    })
                });
            }
        });
    }
}
