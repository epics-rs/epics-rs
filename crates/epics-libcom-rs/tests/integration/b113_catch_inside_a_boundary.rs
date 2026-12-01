//! B113: a panic caught by a `catch_unwind` the panic hook cannot see, inside
//! a `run_isolated` boundary, leaves that boundary claimed (on main: every
//! caught panic is FATAL), so the next panic, which `run_isolated` does catch,
//! is announced as the loss of a thread that goes on.

use std::process::Command;
use std::sync::{Arc, Mutex};

use epics_libcom_rs::runtime::background::facility::run_isolated;
use epics_libcom_rs::runtime::log::{errlog_add_listener, errlog_flush, install_panic_hook};

const CHILD: &str = "B113_CHILD";

#[test]
fn a_panic_after_a_hidden_catch_is_not_a_lost_thread() {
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
                let ok = run_isolated("callback", || {
                    // A library's own catch, as a third-party crate would make.
                    #[expect(clippy::disallowed_methods, reason = "the catch under test")]
                    let _ = std::panic::catch_unwind(|| panic!("b113 inner probe"));
                    panic!("b113 outer probe");
                });
                // Still running: the thread outlived both panics.
                !ok
            })
            .unwrap()
            .join()
            .unwrap();
        errlog_flush();
        // No assert! in the child: a panic there would run the hook under test.
        let lines = lines.lock().unwrap_or_else(|e| e.into_inner()).clone();
        let outer = lines.iter().find(|l| l.contains("b113 outer probe"));
        let fail = if !survived {
            Some("run_isolated did not report the panic")
        } else if outer.is_none() {
            Some("the outer panic was not announced")
        } else if outer.is_some_and(|l| l.contains("that thread is gone")) {
            Some("a panic run_isolated caught was announced as a lost thread")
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
            "b113_catch_inside_a_boundary::a_panic_after_a_hidden_catch_is_not_a_lost_thread",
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
