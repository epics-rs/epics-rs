//! B70: a panic that `run_isolated` catches leaves its thread running, yet
//! the panic hook announced it at FATAL as "that thread is gone and nothing
//! restarts it".

use std::process::Command;
use std::sync::{Arc, Mutex};

use epics_libcom_rs::runtime::background::facility::{contain, run_isolated};
use epics_libcom_rs::runtime::log::{errlog_add_listener, errlog_flush, install_panic_hook};
use epics_libcom_rs::runtime::offload::OffloadPool;
use epics_libcom_rs::runtime::task::{ThreadPriority, test_block_on};

const CHILD: &str = "B70_CAUGHT_PANIC_CHILD";

#[test]
fn a_caught_callback_panic_is_not_announced_as_a_lost_thread() {
    if std::env::var_os(CHILD).is_some() {
        install_panic_hook();
        let lines = Arc::new(Mutex::new(Vec::<String>::new()));
        let sink = Arc::clone(&lines);
        errlog_add_listener(move |line| {
            sink.lock()
                .unwrap_or_else(|e| e.into_inner())
                .push(line.to_string())
        });
        let survived = std::thread::Builder::new()
            .name("cbLow".into())
            .spawn(|| {
                let ok = run_isolated("callback", || panic!("b70 probe"));
                // Still running: the thread outlived the panic.
                !ok
            })
            .unwrap()
            .join()
            .unwrap();
        errlog_flush();
        // A snapshot, and no assert! here: a panic in the child would run the
        // hook under test and post through the listener again.
        let lines = lines.lock().unwrap_or_else(|e| e.into_inner()).clone();
        let fail = if !survived {
            Some("run_isolated did not report the panic")
        } else if !lines.iter().any(|l| l.contains("a callback panicked")) {
            Some("run_isolated's own line never reached the listener")
        } else if lines.iter().any(|l| l.contains("that thread is gone")) {
            Some("a caught panic was announced as a lost thread")
        } else {
            None
        };
        if let Some(why) = fail {
            epics_libcom_rs::stderr_println!("{why}: {lines:?}");
            std::process::exit(1);
        }
        std::process::exit(0);
    }
    let out = Command::new(std::env::current_exe().unwrap())
        .args([
            "--exact",
            "b70_caught_panic_is_not_a_lost_thread::a_caught_callback_panic_is_not_announced_as_a_lost_thread",
            "--nocapture",
        ])
        .env(CHILD, "1")
        .output()
        .expect("run the child");
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
}

const NESTED: &str = "B70_NESTED_PANIC_CHILD";

/// A destructor that panics while a contained panic unwinds aborts the
/// process, so that second panic is not contained, and the hook must not say
/// it is.
#[test]
fn a_destructor_panic_during_a_contained_unwind_is_not_contained() {
    if std::env::var_os(NESTED).is_some() {
        install_panic_hook();
        struct PanicsInDrop;
        impl Drop for PanicsInDrop {
            fn drop(&mut self) {
                panic!("b70 nested probe");
            }
        }
        let _ = contain(|| {
            let _armed = PanicsInDrop;
            panic!("b70 first probe");
        });
        // Not reached: the nested panic aborts.
        std::process::exit(0);
    }
    let out = Command::new(std::env::current_exe().unwrap())
        .args([
            "--exact",
            "b70_caught_panic_is_not_a_lost_thread::a_destructor_panic_during_a_contained_unwind_is_not_contained",
            "--nocapture",
        ])
        .env(NESTED, "1")
        .output()
        .expect("run the child");
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(!out.status.success(), "the child did not abort: {stderr}");
    let line = |probe: &str| {
        stderr
            .lines()
            .find(|l| l.contains(probe))
            .unwrap_or_else(|| panic!("no line for {probe}: {stderr}"))
    };
    assert!(
        line("b70 first probe").starts_with("sevr=major"),
        "{stderr}"
    );
    assert!(
        line("b70 nested probe").starts_with("sevr=fatal"),
        "{stderr}"
    );
    let contained = stderr
        .lines()
        .filter(|l| l.contains("-- contained"))
        .count();
    assert_eq!(contained, 1, "only the first panic is contained: {stderr}");
}

/// Run test `name` again in a child that installs the panic hook, does
/// `work`, and fails with its `Err` or `check`'s over the errlog lines.
fn in_child(
    env: &str,
    name: &str,
    work: impl FnOnce() -> Result<(), String>,
    check: impl FnOnce(&[String]) -> Result<(), String>,
) {
    if std::env::var_os(env).is_some() {
        install_panic_hook();
        let lines = Arc::new(Mutex::new(Vec::<String>::new()));
        let sink = Arc::clone(&lines);
        errlog_add_listener(move |line| {
            sink.lock()
                .unwrap_or_else(|e| e.into_inner())
                .push(line.to_string())
        });
        let worked = work();
        errlog_flush();
        let lines = lines.lock().unwrap_or_else(|e| e.into_inner()).clone();
        // No assert! in the child: a panic there would run the hook under test.
        if let Err(why) = worked.and_then(|()| check(&lines)) {
            epics_libcom_rs::stderr_println!("{why}: {lines:?}");
            std::process::exit(1);
        }
        std::process::exit(0);
    }
    let out = Command::new(std::env::current_exe().unwrap())
        .args([
            "--exact",
            &format!("b70_caught_panic_is_not_a_lost_thread::{name}"),
            "--nocapture",
        ])
        .env(env, "1")
        .output()
        .expect("run the child");
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
}

static POOL: OffloadPool = OffloadPool::new("b70-offload", ThreadPriority::Low);

/// The line naming `thread`, which must be the only one that does.
fn line_of<'a>(lines: &'a [String], thread: &str) -> Result<&'a str, String> {
    let named = format!("thread `{thread}`");
    match &lines
        .iter()
        .filter(|l| l.contains(&named))
        .collect::<Vec<_>>()[..]
    {
        [one] => Ok(one),
        many => Err(format!("{} lines name {named}", many.len())),
    }
}

/// A panic an offload worker contains goes on in the task awaiting it, and
/// ends that task's thread: the line for that thread says so.
#[test]
fn a_resumed_panic_that_ends_its_thread_is_announced_there() {
    in_child(
        "B70_RESUMED_FATAL_CHILD",
        "a_resumed_panic_that_ends_its_thread_is_announced_there",
        || {
            let ended = std::thread::Builder::new()
                .name("b70-awaiter".into())
                .spawn(|| test_block_on(POOL.run(|| panic!("b70 offload probe")).unwrap()))
                .unwrap()
                .join()
                .is_err();
            ended
                .then_some(())
                .ok_or("the awaiting thread went on".into())
        },
        |lines| {
            let worker = line_of(lines, "b70-offload 0")?;
            let awaiter = line_of(lines, "b70-awaiter")?;
            if !worker.starts_with("sevr=major") || !worker.contains("-- contained") {
                Err("the worker that contained the panic was not told so".into())
            } else if !awaiter.starts_with("sevr=fatal") || !awaiter.contains("that thread is gone")
            {
                Err("the thread the panic ended was not announced lost".into())
            } else {
                Ok(())
            }
        },
    );
}

/// The same resumed panic stopped by a `contain` on the awaiting thread is
/// contained there too, and no thread is announced lost.
#[test]
fn a_resumed_panic_that_a_boundary_stops_is_contained_there() {
    in_child(
        "B70_RESUMED_CONTAINED_CHILD",
        "a_resumed_panic_that_a_boundary_stops_is_contained_there",
        || {
            let survived = std::thread::Builder::new()
                .name("b70-awaiter".into())
                .spawn(|| {
                    contain(|| test_block_on(POOL.run(|| panic!("b70 offload probe")).unwrap()))
                        .is_err()
                })
                .unwrap()
                .join()
                .map_err(|_| "the boundary did not stop the panic")?;
            survived.then_some(()).ok_or("the job did not panic".into())
        },
        |lines| {
            let awaiter = line_of(lines, "b70-awaiter")?;
            if lines.iter().any(|l| l.contains("that thread is gone")) {
                Err("a thread that went on was announced lost".into())
            } else if !awaiter.starts_with("sevr=major") || !awaiter.contains("-- contained") {
                Err("the awaiting thread's boundary was not named".into())
            } else {
                Ok(())
            }
        },
    );
}

/// A destructor that panics while a resumed panic unwinds to its boundary
/// aborts the process, so that second panic is not contained either.
#[test]
fn a_destructor_panic_during_a_resumed_unwind_is_not_contained() {
    const CHILD: &str = "B70_RESUMED_NESTED_CHILD";
    if std::env::var_os(CHILD).is_some() {
        install_panic_hook();
        struct PanicsInDrop;
        impl Drop for PanicsInDrop {
            fn drop(&mut self) {
                panic!("b70 resumed nested probe");
            }
        }
        let _ = contain(|| {
            let _armed = PanicsInDrop;
            test_block_on(POOL.run(|| panic!("b70 offload probe")).unwrap())
        });
        // Not reached: the nested panic aborts.
        std::process::exit(0);
    }
    let out = Command::new(std::env::current_exe().unwrap())
        .args([
            "--exact",
            "b70_caught_panic_is_not_a_lost_thread::a_destructor_panic_during_a_resumed_unwind_is_not_contained",
            "--nocapture",
        ])
        .env(CHILD, "1")
        .output()
        .expect("run the child");
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(!out.status.success(), "the child did not abort: {stderr}");
    let nested = stderr
        .lines()
        .find(|l| l.contains("b70 resumed nested probe"))
        .unwrap_or_else(|| panic!("no line for the nested panic: {stderr}"));
    assert!(nested.starts_with("sevr=fatal"), "{stderr}");
}
