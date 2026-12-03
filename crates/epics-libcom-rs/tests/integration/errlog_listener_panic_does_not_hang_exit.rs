//! A listener that panicked ended the errlog worker before it marked itself
//! stopped, and the exit handler then waited for it for good: the process
//! could not exit.

use std::process::Command;
use std::time::{Duration, Instant};

use epics_libcom_rs::runtime::log::{errlog_add_listener, errlog_printf};

const CHILD: &str = "ERRLOG_LISTENER_PANIC_CHILD";

#[test]
fn a_panicking_listener_does_not_hang_process_exit() {
    if std::env::var_os(CHILD).is_some() {
        errlog_add_listener(|line| {
            if line.contains("listener panic probe") {
                panic!("a listener's own failure");
            }
        });
        errlog_printf("listener panic probe\n");
        // C `errlogExitHandler` joins the worker (`errlog.c:523-531`); the
        // atexit hook here runs from this exit.
        std::process::exit(0);
    }
    let mut child = Command::new(std::env::current_exe().unwrap())
        .args([
            "--exact",
            "errlog_listener_panic_does_not_hang_exit::a_panicking_listener_does_not_hang_process_exit",
            "--nocapture",
        ])
        .env(CHILD, "1")
        .spawn()
        .expect("spawn the child");
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while Instant::now() < deadline {
        if let Some(status) = child.try_wait().expect("try_wait") {
            assert!(status.success(), "the child failed: {status}");
            return;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    let _ = child.kill();
    let _ = child.wait();
    panic!(
        "the child still runs {:?} after exit",
        fact_budget::FACT_BUDGET
    );
}
