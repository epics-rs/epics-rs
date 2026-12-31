//! A full CPU keeps errlog's worker from its turn for seconds. The shell, which
//! may block, writes its log lines itself and so stands in none of them.
#![cfg(unix)]

use epics_libcom_rs::runtime::log::{
    errlog_add_listener, errlog_flush, errlog_printf, install_console_subscriber,
    queue_stderr_line, queued_stdout,
};
use epics_libcom_rs::runtime::task::set_thread_ok_to_block;
use fact_budget::FACT_BUDGET;
use own_process::FdCapture;
use std::io::Write;
use std::sync::Mutex;
use std::sync::mpsc::{Receiver, Sender, channel};
use std::thread::JoinHandle;

const LINES: [fn(&str); 3] = [
    |by| tracing::warn!(target: "a", "{by}"),
    |by| assert!(queue_stderr_line(format_args!("audit {by}"))),
    |by| queued_stdout().write_all(by.as_bytes()).unwrap(),
];

/// Keeps errlog's worker in a listener until the sender goes.
fn hold_the_worker() -> Sender<()> {
    let (open, gate) = channel::<()>();
    let (entered, in_the_listener) = channel();
    let gate = Mutex::new(gate);
    errlog_add_listener(move |_| {
        let _ = entered.send(());
        let _ = gate.lock().unwrap().recv();
    });
    errlog_printf("held\n");
    in_the_listener
        .recv_timeout(FACT_BUDGET)
        .expect("errlog's worker reaches the listener");
    open
}

/// The three lines from a thread of its own, which tells when it is through.
fn logs(by: &'static str, may_block: bool) -> (Receiver<()>, JoinHandle<()>) {
    let (through, done) = channel();
    let thread = std::thread::spawn(move || {
        set_thread_ok_to_block(may_block);
        for line in LINES {
            line(by);
        }
        let _ = through.send(());
    });
    (done, thread)
}

#[test]
fn a_thread_that_may_block_waits_for_no_worker() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    assert!(install_console_subscriber());
    let (out, err) = (FdCapture::new(1), FdCapture::new(2));
    let open = hold_the_worker();
    let written = || (out.text(), err.text());

    let (done, server) = logs("server", false);
    let server_goes_on = done.recv_timeout(FACT_BUDGET).is_ok();
    let by_the_server = written();
    let (done, shell) = logs("shell", true);
    let shell_goes_on = done.recv_timeout(FACT_BUDGET).is_ok();
    let by_the_shell = written();
    drop(open);
    server.join().unwrap();
    shell.join().unwrap();
    errlog_flush();
    let (out, err) = (out.finish(), err.finish());

    assert!(server_goes_on, "a thread that may not block waits");
    let held = "held\n";
    assert_eq!(by_the_server, (String::new(), held.into()));
    assert!(shell_goes_on, "a thread that may block waits");
    let shell_s = "WARN  a: shell\naudit shell\n";
    assert_eq!(by_the_shell, ("shell".into(), format!("{held}{shell_s}")));
    let server_s = "WARN  a: server\naudit server\n";
    let all = ("shellserver".into(), format!("{held}{shell_s}{server_s}"));
    assert_eq!((out, err), all);
}
