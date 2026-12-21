//! A listener that panicked ended the errlog worker before it marked itself
//! stopped, and the exit handler then waited for it for good: the process
//! could not exit.

use std::process::Stdio;
use std::time::{Duration, Instant};

use epics_libcom_rs::runtime::log::{errlog_add_listener, errlog_printf};

#[test]
fn a_panicking_listener_does_not_hang_process_exit() {
    if own_process::is_child() {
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
    let mut child = own_process::Child::of_this_test();
    child
        .command()
        .stdout(Stdio::inherit())
        .stderr(Stdio::inherit());
    let mut child = child.spawn();
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while Instant::now() < deadline {
        if child.process().try_wait().expect("try_wait").is_some() {
            let status = child.wait_with_output().status;
            assert!(status.success(), "the child failed: {status}");
            return;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    let _ = child.process().kill();
    let _ = child.process().wait();
    panic!(
        "the child still runs {:?} after exit",
        fact_budget::FACT_BUDGET
    );
}
