//! A device call that does not return holds the end of its IOC no longer than
//! the bound of the way out; its record is then named and left as it is.

use std::process::Output;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::exit::{self, CALL_LIMIT, Closer};
use epics_base_rs::server::ioc_app::IocApplication;
use epics_base_rs::types::EpicsValue;

const NAME: &str = "STUCK_CALL_TEST";
const DIR: &str = "STUCK_CALL_DIR";
const TAKES: &str = "STUCK_CALL_TAKES";
/// How long an exit callback that runs after `iocShutdown` closes for.
const CLOSES: &str = "STUCK_CALL_CLOSES";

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

/// An IOC whose shell reads `exit` once `S` is in its device call.
async fn ioc() {
    exit::at_exit("files", || {
        let closing = Closer::new("the files").begin();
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
            as_a_server(async move {
                let put = config
                    .db
                    .put_record_field_from_ca("S", "PROC", EpicsValue::Long(1));
                let _ = put.await;
            });
            call.await.unwrap();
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
    fn of_the_record(&self) -> Vec<&str> {
        let err = self.err.iter().map(String::as_str);
        err.filter(|l| l.starts_with("exit: ") && l.contains("record"))
            .collect()
    }
}

/// `test` run again as an IOC of `records`, on one worker and on four.
fn ended(test: &str, records: &str, takes: u64, closes: u64) -> Vec<Ended> {
    std::thread::scope(|all| {
        let iocs = ["one", "four"].map(|workers| {
            all.spawn(move || {
                let dir = tempfile::tempdir().unwrap();
                let db = dir.path().join("t.db");
                std::fs::write(&db, records).unwrap();
                let script = format!("dbLoadRecords(\"{}\")\niocInit\n", db.display());
                std::fs::write(dir.path().join("st.cmd"), script).unwrap();
                let name = format!("a_stuck_call_does_not_hold_the_exit::{test}");
                let mut child = own_process::Child::new(&name);
                (child.command().env(NAME, workers).env(DIR, dir.path()))
                    .env(TAKES, takes.to_string())
                    .env(CLOSES, closes.to_string());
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

#[test]
fn one_that_returns_in_time_is_waited_for() {
    if is_the_ioc() {
        return;
    }
    for ioc in ended("one_that_returns_in_time_is_waited_for", LINKED, 3, 0) {
        assert_eq!(
            ioc.of_the_record(),
            ["exit: waiting for a call of record 'S', 9 s at most, \
              then 10 s at most for each of 2 exit callbacks"]
        );
        let last = &ioc.out[ioc.out.len() - 2..];
        assert_eq!(last, ["the call has returned", "the files are closed"]);
        assert!(ioc.took < CALL_LIMIT, "{:?}", ioc.took);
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
        [(12, 4), (FOREVER, 0)]
            .map(|(takes, closes)| all.spawn(move || ended(test, LINKED, takes, closes)))
            .map(|iocs| iocs.join().unwrap())
    });
    for (iocs, returns) in [(late, true), (never, false)] {
        for ioc in iocs {
            assert_eq!(
                ioc.of_the_record(),
                [
                    "exit: waiting for a call of record 'S', 9 s at most, \
                     then 10 s at most for each of 2 exit callbacks",
                    "exit: a call of record 'S' has not ended, not waiting for it",
                ]
            );
            let returned = ioc.out.iter().any(|l| l == "the call has returned");
            assert_eq!(returned, returns);
            assert!(ioc.out.iter().any(|l| l == "the files are closed"));
            assert!(ioc.took >= CALL_LIMIT, "{:?}", ioc.took);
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
