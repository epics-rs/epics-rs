//! A `map_indices` body that panics on a pool worker is contained there and
//! raised again on the caller, which it ends: the caller's line says so.

#![cfg(feature = "parallel")]

use std::process::Command;
use std::sync::{Arc, Condvar, Mutex};
use std::time::Instant;

use ad_plugins_rs::par_util::map_indices;
use epics_libcom_rs::runtime::log::{errlog_add_listener, errlog_flush, install_panic_hook};

const CHILD: &str = "PAR_UTIL_RESUMED_PANIC_CHILD";

#[test]
fn a_worker_panic_that_ends_the_caller_is_announced_there() {
    if std::env::var_os(CHILD).is_some() {
        install_panic_hook();
        let lines = Arc::new(Mutex::new(Vec::<String>::new()));
        let sink = Arc::clone(&lines);
        errlog_add_listener(move |line| {
            sink.lock()
                .unwrap_or_else(|e| e.into_inner())
                .push(line.to_string())
        });
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        let ended = std::thread::Builder::new()
            .name("par-caller".into())
            .spawn(move || {
                let claimed = (Mutex::new(false), Condvar::new());
                map_indices(64, |i| {
                    let (worker_claimed, wake) = &claimed;
                    if std::thread::current().name() != Some("par-caller") {
                        *worker_claimed.lock().unwrap_or_else(|e| e.into_inner()) = true;
                        wake.notify_all();
                        panic!("par_util probe");
                    }
                    // The caller keeps its index until a pool worker claims one.
                    let seen = worker_claimed.lock().unwrap_or_else(|e| e.into_inner());
                    let remaining = deadline.saturating_duration_since(Instant::now());
                    let _ = wake.wait_timeout_while(seen, remaining, |claimed| !*claimed);
                    i
                })
            })
            .unwrap()
            .join()
            .is_err();
        errlog_flush();
        // No assert! in the child: a panic there would run the hook under test.
        let lines = lines.lock().unwrap_or_else(|e| e.into_inner()).clone();
        let caller: Vec<_> = lines
            .iter()
            .filter(|l| l.contains("thread `par-caller`"))
            .collect();
        let fail = if !ended {
            Some("no worker ran the body, so nothing panicked")
        } else if !lines.iter().any(|l| l.contains("-- contained")) {
            Some("the worker that contained the panic was not told so")
        } else if caller.len() != 1 {
            Some("the caller's thread is not named by exactly one line")
        } else if !caller[0].starts_with("sevr=fatal") || !caller[0].contains("that thread is gone")
        {
            Some("the caller the panic ended was not announced lost")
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
            "a_pool_panic_is_announced_on_its_caller::a_worker_panic_that_ends_the_caller_is_announced_there",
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
