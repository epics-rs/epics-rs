//! A device call that does not return holds the end of its IOC no longer than
//! the bound of the way out; its record is then named and left as it is. While
//! something of the way out is waited for, a second signal ends the process.

use std::process::Output;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::exit::{self, Closer};
use epics_base_rs::server::ioc_app::IocApplication;
use epics_base_rs::types::EpicsValue;

const NAME: &str = "STUCK_CALL_TEST";
const DIR: &str = "STUCK_CALL_DIR";
const TAKES: &str = "STUCK_CALL_TAKES";
/// How long an exit callback that runs after `iocShutdown` closes for.
const CLOSES: &str = "STUCK_CALL_CLOSES";
/// Set for an IOC whose server goes on.
const SERVES: &str = "STUCK_CALL_SERVES";
const IN_ITS_CALL: &str = "S is in its call";
const FILES_CLOSE: &str = "the files begin to close";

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

fn seconds(name: &str) -> Duration {
    Duration::from_secs(std::env::var(name).unwrap().parse().unwrap())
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

/// An IOC whose shell reads `exit` once `S` is in its device call.
async fn ioc() {
    exit::at_exit("files", || {
        let closing = Closer::new("the files").begin();
        println!("{FILES_CLOSE}");
        // absence-window: the end must not come in it
        std::thread::sleep(seconds(CLOSES));
        drop(closing);
        println!("the files are closed");
    });
    let (called, call) = epics_base_rs::runtime::sync::oneshot::channel();
    let called = Arc::new(std::sync::Mutex::new(Some(called)));
    let script = std::path::Path::new(&std::env::var(DIR).unwrap()).join("st.cmd");
    IocApplication::new()
        .register_subroutine("slow", move |_| {
            called.lock().unwrap().take().unwrap().send(()).unwrap();
            // not-a-wait: the device's own time
            std::thread::sleep(seconds(TAKES));
            println!("the call has returned");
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

struct Ended {
    took: Duration,
    out: Vec<String>,
    err: Vec<String>,
}

impl Ended {
    /// What the way out says of `S`.
    /// The time counts from the first look: if that comes late, a bit more than
    /// 5 s are left when the wait is named.
    fn of_the_record(&self) -> Vec<String> {
        let err = self.err.iter();
        err.filter(|l| l.starts_with("exit: ") && l.contains("record"))
            .map(|l| l.replace("'S', 6 s at most", "'S', 5 s at most"))
            .collect()
    }
}

/// `test` run again as an IOC of `records` with its files in `dir`.
fn child(
    test: &str,
    workers: &str,
    dir: &std::path::Path,
    records: &str,
    [takes, closes]: [u64; 2],
) -> own_process::Child {
    let db = dir.join("t.db");
    std::fs::write(&db, records).unwrap();
    let script = format!("dbLoadRecords(\"{}\")\niocInit\n", db.display());
    std::fs::write(dir.join("st.cmd"), script).unwrap();
    let name = format!("a_stuck_call_does_not_hold_the_exit::{test}");
    let mut child = own_process::Child::new(&name);
    (child.command().env(NAME, workers).env(DIR, dir))
        .env(TAKES, takes.to_string())
        .env(CLOSES, closes.to_string());
    child
}

/// `test` run again as an IOC of `records`, on one worker and on four.
fn ended(test: &str, records: &str, takes: u64, closes: u64) -> Vec<Ended> {
    std::thread::scope(|all| {
        let iocs = ["one", "four"].map(|workers| {
            all.spawn(move || {
                let dir = tempfile::tempdir().unwrap();
                let child = child(test, workers, dir.path(), records, [takes, closes]);
                let begun = Instant::now();
                let output = child.output();
                let took = begun.elapsed();
                let Output { status, .. } = output;
                let [out, err] = [output.stdout, output.stderr].map(|out| {
                    let out = String::from_utf8_lossy(&out);
                    out.lines().map(str::to_owned).collect::<Vec<_>>()
                });
                assert!(status.success(), "{workers}: {status:?} {out:#?} {err:#?}");
                println!("{test}, {workers}: {took:?} {out:#?} {err:#?}");
                Ended { took, out, err }
            })
        });
        iocs.map(|ioc| ioc.join().unwrap()).into()
    })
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

const FOREVER: u64 = 1_000_000;

const WAITS: &str = "exit: waiting for a call of record 'S', 5 s at most, \
                     then 2 s at most for all other calls";

/// When `docker stop` kills.
const KILLED: Duration = Duration::from_secs(10);

#[test]
fn one_that_returns_in_time_is_waited_for() {
    if is_the_ioc() {
        return;
    }
    for ioc in ended("one_that_returns_in_time_is_waited_for", LINKED, 3, 0) {
        assert_eq!(ioc.of_the_record(), [WAITS]);
        let last = &ioc.out[ioc.out.len() - 3..];
        assert_eq!(
            last,
            ["the call has returned", FILES_CLOSE, "the files are closed"]
        );
    }
}

/// Passed by once, whether it returns while the exit goes on or never.
#[test]
fn one_past_the_bound_is_named_and_left() {
    if is_the_ioc() {
        return;
    }
    let test = "one_past_the_bound_is_named_and_left";
    let [late, never] = std::thread::scope(|all| {
        [(8, 4), (FOREVER, 0)]
            .map(|(takes, closes)| all.spawn(move || ended(test, LINKED, takes, closes)))
            .map(|iocs| iocs.join().unwrap())
    });
    for (iocs, returns) in [(late, true), (never, false)] {
        for ioc in iocs {
            assert_eq!(
                ioc.of_the_record(),
                [
                    WAITS,
                    "exit: a call of record 'S' has not ended, not waiting for it",
                ]
            );
            let returned = ioc.out.iter().any(|l| l == "the call has returned");
            assert_eq!(returned, returns);
            assert!(ioc.out.iter().any(|l| l == "the files are closed"));
            assert!(returns || ioc.took < KILLED, "{:?}", ioc.took);
        }
    }
}

/// C `doCloseLinks` locks no record that has nothing to close.
#[test]
fn one_with_nothing_to_close_is_not_waited_for() {
    if is_the_ioc() {
        return;
    }
    let test = "one_with_nothing_to_close_is_not_waited_for";
    let records = r#"record(sub, "S") {field(SNAM, "slow")}"#;
    for ioc in ended(test, records, FOREVER, 0) {
        assert!(ioc.of_the_record().is_empty(), "{:?}", ioc.err);
        assert!(ioc.out.iter().any(|l| l == "the files are closed"));
    }
}

#[cfg(target_os = "linux")]
mod told_by_a_signal {
    use super::*;

    use std::io::{BufRead, BufReader, Read};
    use std::os::unix::process::ExitStatusExt;
    use std::sync::mpsc::{Sender, channel};

    use fact_budget::FACT_BUDGET;
    use libc::SIGTERM;

    const SECOND: &str = "exit: a second SIGINT or SIGTERM ends the process at once, \
                          and what is not saved or closed by then is lost";

    fn forward(out: impl Read + Send + 'static, lines: Sender<String>) {
        std::thread::spawn(move || {
            for line in BufReader::new(out).lines().map_while(Result::ok) {
                let _ = lines.send(line);
            }
        });
    }

    /// The IOC's lines, and the signal it ended by. Each of `signals` is sent
    /// once the lines before it have been said.
    fn ended_by(mut child: own_process::Child, signals: &[(&[&str], i32)]) -> (Vec<String>, i32) {
        child.command().stdin(std::process::Stdio::piped());
        let mut ioc = child.spawn();
        let (lines, said) = channel();
        forward(ioc.stdout(), lines.clone());
        forward(ioc.process().stderr.take().unwrap(), lines);
        let mut all: Vec<String> = Vec::new();
        for (after, sig) in signals {
            while !after
                .iter()
                .all(|line| all.iter().any(|l| l.contains(line)))
            {
                let line = said.recv_timeout(FACT_BUDGET);
                all.push(line.unwrap_or_else(|e| panic!("{after:?}: {e}, {all:#?}")));
            }
            // SAFETY: a signal to our own child's pid.
            assert_eq!(unsafe { libc::kill(ioc.process().id() as i32, *sig) }, 0);
        }
        // Both readers end with the process.
        loop {
            match said.recv_timeout(FACT_BUDGET) {
                Ok(line) => all.push(line),
                Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => break,
                Err(e) => {
                    let _ = ioc.process().kill();
                    panic!("it outlived {signals:?}: {e}, {all:#?}");
                }
            }
        }
        let status = ioc.process().wait().unwrap();
        println!("{status:?} {all:#?}");
        (all, status.signal().unwrap_or_else(|| panic!("{status:?}")))
    }

    fn on_one_and_on_four(case: impl Fn(&str) + Sync) {
        std::thread::scope(|all| {
            for workers in ["one", "four"] {
                let case = &case;
                all.spawn(move || case(workers));
            }
        });
    }

    #[test]
    fn once_it_ends_within_the_bound() {
        if is_the_ioc() {
            return;
        }
        on_one_and_on_four(|workers| {
            let dir = tempfile::tempdir().unwrap();
            let test = "told_by_a_signal::once_it_ends_within_the_bound";
            let mut child = child(test, workers, dir.path(), LINKED, [FOREVER, 0]);
            child.command().env(SERVES, "");
            let begun = Instant::now();
            let (said, by) = ended_by(child, &[(&[IN_ITS_CALL], SIGTERM)]);
            assert_eq!(by, SIGTERM);
            let count = |line: &str| said.iter().filter(|l| l.contains(line)).count();
            let caught = usize::from(cfg!(tokio_backend));
            assert_eq!(count(SECOND), caught);
            assert_eq!(count("a call of record 'S' has not ended"), caught);
            assert_eq!(count("the files are closed"), caught);
            assert!(begun.elapsed() < KILLED);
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
        let waits = "exit: waiting for a call of record 'S'";
        let [stuck, closing] = [[FOREVER, 0], [FOREVER, FOREVER]];
        std::thread::scope(|all| {
            for (serves, records, times, first, second) in [
                (true, LINKED, stuck, IN_ITS_CALL, waits),
                (true, alone, closing, IN_ITS_CALL, FILES_CLOSE),
                (false, LINKED, stuck, waits, waits),
                (false, alone, closing, FILES_CLOSE, FILES_CLOSE),
            ] {
                all.spawn(move || {
                    on_one_and_on_four(|workers| {
                        let dir = tempfile::tempdir().unwrap();
                        let test = "told_by_a_signal::twice_it_ends_at_once";
                        let mut child = child(test, workers, dir.path(), records, times);
                        if serves {
                            child.command().env(SERVES, "");
                        }
                        let signals: [(&[&str], _); 2] =
                            [(&[first], SIGTERM), (&[SECOND, second], libc::SIGINT)];
                        let (said, by) = ended_by(child, &signals);
                        assert_eq!(by, libc::SIGINT);
                        let ended = ["has not ended", "the files are closed"];
                        assert!(!said.iter().any(|l| ended.iter().any(|e| l.contains(e))));
                    })
                });
            }
        });
    }
}
