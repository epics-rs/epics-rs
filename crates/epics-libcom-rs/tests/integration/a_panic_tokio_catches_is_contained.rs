//! A panic in a tokio task or blocking job, outside any `contain`, is caught
//! by tokio's harness and the thread runs the next job: the panic hook says
//! contained, not that the thread is gone.

#![cfg(tokio_backend)]

use std::process::Command;
use std::sync::mpsc::{Receiver, channel};
use std::sync::{Arc, Mutex};
use std::thread::ThreadId;

use epics_libcom_rs::runtime::log::{errlog_add_listener, errlog_flush, install_panic_hook};
use epics_libcom_rs::runtime::task::{Reactor, TaskHandle};

/// Rerun test `name` in a child with the panic hook installed; the child's
/// stderr and exit status are what the parent checks.
fn child(env: &str, name: &str) -> std::process::Output {
    Command::new(std::env::current_exe().unwrap())
        .args([
            "--exact",
            &format!("a_panic_tokio_catches_is_contained::{name}"),
            "--nocapture",
        ])
        .env(env, "1")
        .output()
        .expect("run the child")
}

/// `panicked` must fail and `next`, spawned after it, must run on the thread
/// that `ran` says the panic was on: that thread outlived it.
async fn the_thread_goes_on(
    panicked: TaskHandle<()>,
    ran: &Receiver<ThreadId>,
    next: impl FnOnce() -> TaskHandle<ThreadId>,
) -> Result<(), String> {
    if panicked.await.is_ok() {
        return Err("a probe did not panic".into());
    }
    let on = ran.recv().unwrap();
    if next().await.unwrap() == on {
        Ok(())
    } else {
        Err("another thread ran the next job, so the probe proves nothing".into())
    }
}

#[test]
fn a_panic_tokio_catches_is_contained() {
    const CHILD: &str = "TOKIO_CATCH_CHILD";
    if std::env::var_os(CHILD).is_some() {
        install_panic_hook();
        let lines = Arc::new(Mutex::new(Vec::<String>::new()));
        let sink = Arc::clone(&lines);
        errlog_add_listener(move |line| {
            sink.lock()
                .unwrap_or_else(|e| e.into_inner())
                .push(line.to_string())
        });
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(1)
            .max_blocking_threads(1)
            .thread_name("tokio-probe")
            .build()
            .unwrap();
        let id = || std::thread::current().id();
        let ran = rt.block_on(async move {
            let reactor = Reactor::current().unwrap();
            let (tx, rx) = channel::<ThreadId>();
            let t = tx.clone();
            let task = reactor.spawn(async move {
                t.send(id()).unwrap();
                panic!("tokio probe: Reactor::spawn");
            });
            the_thread_goes_on(task, &rx, || reactor.spawn(async move { id() })).await?;
            let t = tx.clone();
            let job = reactor.spawn_blocking(move || {
                t.send(id()).unwrap();
                panic!("tokio probe: Reactor::spawn_blocking");
            });
            the_thread_goes_on(job, &rx, || reactor.spawn_blocking(id)).await?;
            let t = tx.clone();
            let task = tokio::spawn(async move {
                t.send(id()).unwrap();
                panic!("tokio probe: tokio::spawn");
            });
            the_thread_goes_on(task, &rx, || tokio::spawn(async move { id() })).await
        });
        errlog_flush();
        // No assert! in the child: a panic there would run the hook under test.
        let lines = lines.lock().unwrap_or_else(|e| e.into_inner()).clone();
        let probes: Vec<_> = lines.iter().filter(|l| l.contains("tokio probe")).collect();
        let fail = if let Err(why) = ran {
            Some(why)
        } else if probes.len() != 3 {
            Some("a panic was not announced".into())
        } else if !probes
            .iter()
            .all(|l| l.starts_with("sevr=major") && l.contains("-- contained"))
        {
            Some("a panic tokio caught was announced as a lost thread".into())
        } else {
            None
        };
        if let Some(why) = fail {
            epics_libcom_rs::stderr_println!("{why}: {lines:?}");
            std::process::exit(1);
        }
        std::process::exit(0);
    }
    let out = child(CHILD, "a_panic_tokio_catches_is_contained");
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
}

/// A destructor that panics while a task's panic unwinds aborts the process,
/// and both panics reach the console first.
#[test]
fn a_destructor_panic_during_a_task_unwind_is_announced() {
    const CHILD: &str = "TOKIO_NESTED_CHILD";
    if std::env::var_os(CHILD).is_some() {
        install_panic_hook();
        struct PanicsInDrop;
        impl Drop for PanicsInDrop {
            fn drop(&mut self) {
                panic!("tokio nested probe");
            }
        }
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(1)
            .build()
            .unwrap();
        let _ = rt.block_on(async {
            Reactor::current()
                .unwrap()
                .spawn(async {
                    let _armed = PanicsInDrop;
                    panic!("tokio first probe");
                })
                .await
        });
        // Not reached: the nested panic aborts.
        std::process::exit(0);
    }
    let out = child(
        CHILD,
        "a_destructor_panic_during_a_task_unwind_is_announced",
    );
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(!out.status.success(), "the child did not abort: {stderr}");
    let line = |probe: &str| {
        stderr
            .lines()
            .find(|l| l.contains(probe))
            .unwrap_or_else(|| panic!("no line for {probe}: {stderr}"))
    };
    assert!(
        line("tokio first probe").starts_with("sevr=major"),
        "{stderr}"
    );
    line("tokio nested probe");
}

/// A bare `catch_unwind` in a task catches its first panic; the next one,
/// which tokio's harness catches, is contained too.
#[test]
fn a_panic_after_a_bare_catch_in_a_task_is_contained() {
    const CHILD: &str = "TOKIO_BARE_CATCH_CHILD";
    if std::env::var_os(CHILD).is_some() {
        install_panic_hook();
        let lines = Arc::new(Mutex::new(Vec::<String>::new()));
        let sink = Arc::clone(&lines);
        errlog_add_listener(move |line| {
            sink.lock()
                .unwrap_or_else(|e| e.into_inner())
                .push(line.to_string())
        });
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(1)
            .build()
            .unwrap();
        let panicked = rt.block_on(async {
            Reactor::current()
                .unwrap()
                .spawn(async {
                    #[expect(clippy::disallowed_methods, reason = "the catch under test")]
                    let _ = std::panic::catch_unwind(|| panic!("tokio bare-catch inner probe"));
                    panic!("tokio bare-catch outer probe");
                })
                .await
                .is_err()
        });
        errlog_flush();
        // No assert! in the child: a panic there would run the hook under test.
        let lines = lines.lock().unwrap_or_else(|e| e.into_inner()).clone();
        let outer = lines.iter().find(|l| l.contains("outer probe"));
        let fail = if !panicked {
            Some("the task did not panic")
        } else if outer.is_none() {
            Some("the outer panic was not announced")
        } else if !outer.is_some_and(|l| l.starts_with("sevr=major") && l.contains("-- contained"))
        {
            Some("a panic tokio caught was announced as a lost thread")
        } else {
            None
        };
        if let Some(why) = fail {
            epics_libcom_rs::stderr_println!("{why}: {lines:?}");
            std::process::exit(1);
        }
        std::process::exit(0);
    }
    let out = child(CHILD, "a_panic_after_a_bare_catch_in_a_task_is_contained");
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
}
