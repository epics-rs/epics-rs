//! A thread that prints may hold a record a scan waits for, so no print waits
//! for errlog's worker, not even one of a thread that may block.

use epics_libcom_rs::runtime::log::{errlog_add_listener, errlog_printf};
use epics_libcom_rs::runtime::stdio::{with_stderr, with_stdout};
use epics_libcom_rs::runtime::task::set_thread_ok_to_block;
use epics_libcom_rs::{epics_println, stderr_println, stdout_println};
use fact_budget::FACT_BUDGET;
use std::sync::{Mutex, mpsc};

const PRINTS: [(&str, fn()); 5] = [
    ("with_stdout", || {
        with_stdout(|out| out.write_all(b"a\n")).unwrap()
    }),
    ("with_stderr", || {
        with_stderr(|err| err.write_all(b"b\n")).unwrap()
    }),
    ("epics_println", || epics_println!("c")),
    ("stdout_println", || stdout_println!("d")),
    ("stderr_println", || stderr_println!("e")),
];

#[test]
fn a_print_waits_for_no_thread() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (open, gate) = mpsc::channel::<()>();
    let (entered, in_the_listener) = mpsc::channel();
    let gate = Mutex::new(gate);
    errlog_add_listener(move |_| {
        let _ = entered.send(());
        let _ = gate.lock().unwrap().recv();
    });
    errlog_printf("held\n");
    in_the_listener
        .recv_timeout(FACT_BUDGET)
        .expect("errlog's worker reaches the listener");

    let (printed, prints) = mpsc::channel();
    let shell = std::thread::spawn(move || {
        set_thread_ok_to_block(true);
        for (name, print) in PRINTS {
            print();
            let _ = printed.send(name);
        }
    });
    let seen: Vec<_> = PRINTS
        .iter()
        .map_while(|_| prints.recv_timeout(FACT_BUDGET).ok())
        .collect();
    drop(open);
    shell.join().unwrap();
    assert_eq!(seen, PRINTS.map(|(name, _)| name));
}
