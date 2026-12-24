//! A `streamReload` that waits for `@init` is ended by the next one of the
//! same record, as in C, whose `finishProtocol(Abort)` signals the first's
//! `initDone` (StreamEpics.cc:542, 1028), and holds up no other record's.

use std::sync::atomic::Ordering;
use std::sync::mpsc::channel;

use epics_base_rs::runtime::task::test_block_on;
use fact_budget::FACT_BUDGET;
use stream_rs::epics::{stream_reload, stream_report_record};
use stream_rs::error::STREAM_ERROR;

use super::a_bus_lock_has_one_owner::Debug;
use super::a_driver_callback_waits_for_no_record::{Ioc, ioc, wait_until};
use super::the_end_of_init_brings_io_intr_back::{
    INIT, LASTS, PLAIN, RECORDS, WAITS, driver, event, polls, takes_input, wrote,
};

/// The text of the protocol file from here on.
fn protocol(text: &str) {
    let dir = std::env::var_os("STREAM_PROTOCOL_PATH").unwrap();
    std::fs::write(std::path::Path::new(&dir).join("p.proto"), text).unwrap();
}

/// The sub record `S` reloads.
fn sub(ioc: &Ioc, text: &str) {
    protocol(text);
    ioc.put("S", "PROC", "1");
}

#[test]
fn from_the_shell() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc(PLAIN, RECORDS, true, |_| {}).await;
        let first = ioc.reload("REC", LASTS, WAITS);
        let second = ioc.reload("REC", INIT, "");
        assert_eq!(first.output(), "");
        assert_eq!(second.output(), "REC: Protocol reloaded\n");
        takes_input(&ioc).await;
        wrote(&ioc, &["I", "I"]);
    });
}

/// The second's own `@init` is the one that goes on.
#[test]
fn and_waits_itself() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc(PLAIN, RECORDS, true, |_| {}).await;
        let first = ioc.reload("REC", LASTS, WAITS);
        let second = ioc.reload("REC", LASTS, "");
        assert_eq!(first.output(), "");
        wrote(&ioc, &["I", "I"]);
        wait_until("the second @init", || ioc.report("REC", WAITS));
        assert!(!polls(&ioc));
        driver(&ioc, event);
        assert_eq!(second.output(), "REC: Protocol reloaded\n");
        takes_input(&ioc).await;
        wrote(&ioc, &["I", "I", "J"]);
    });
}

#[test]
fn from_a_sub_record() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc(PLAIN, RECORDS, true, |_| {}).await;
        let first = ioc.reload("REC", LASTS, WAITS);
        sub(&ioc, INIT);
        assert_eq!(first.output(), "");
        ioc.until("S.PACT", "0").await;
        takes_input(&ioc).await;
        wrote(&ioc, &["I", "I"]);
    });
}

#[test]
fn from_two_sub_records() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = format!("{RECORDS}record(sub, \"T\") {{ field(SNAM, \"streamReload\") }}\n");
    test_block_on(async {
        let ioc = ioc(PLAIN, &records, true, |_| {}).await;
        sub(&ioc, LASTS);
        wait_until("the first @init", || ioc.report("REC", WAITS));
        protocol(INIT);
        ioc.put("T", "PROC", "1");
        for sub in ["S.PACT", "T.PACT"] {
            ioc.until(sub, "0").await;
        }
        takes_input(&ioc).await;
        wrote(&ioc, &["I", "I"]);
    });
}

/// iocInit's `@init` goes on to its end, and the reload's comes after it.
#[test]
fn but_not_the_init_of_ioc_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let debug = Debug::on();
    let (done, reloaded) = channel();
    STREAM_ERROR.store(0, Ordering::Relaxed);
    test_block_on(async {
        let ioc = ioc(LASTS, RECORDS, true, |port| {
            let port = port.clone();
            std::thread::spawn(move || {
                wait_until("the @init of iocInit", || {
                    let mut report = Vec::new();
                    stream_report_record(Some("REC"), &mut report);
                    String::from_utf8_lossy(&report).contains(WAITS)
                });
                std::thread::spawn(move || {
                    let mut out = Vec::new();
                    stream_reload(Some("REC"), &mut out);
                    let _ = done.send(String::from_utf8(out).unwrap());
                });
                wait_until("the reload", || debug.count("streamReload(REC)") == 1);
                event(&port);
            });
        })
        .await;
        wait_until("the second @init", || ioc.report("REC", WAITS));
        driver(&ioc, event);
        let output = reloaded.recv_timeout(FACT_BUDGET).unwrap();
        assert_eq!(output, "REC: Protocol reloaded\n");
        assert_eq!(STREAM_ERROR.load(Ordering::Relaxed), 0);
        assert_eq!(ioc.get("REC.SCAN"), "2", "I/O Intr");
        takes_input(&ioc).await;
        wrote(&ioc, &["I", "J", "I", "J"]);
    });
}

/// `REC`'s goes on while `B` is reloaded.
#[test]
fn but_not_the_one_of_another_record() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = format!(
        "{RECORDS}record(stringin, \"B\") {{ field(DTYP, \"stream\") field(INP, \"@p.proto b DEV 0\") }}\n"
    );
    test_block_on(async {
        let ioc = ioc(
            &format!("{PLAIN} b {{ out \"old\"; }}"),
            &records,
            true,
            |_| {},
        )
        .await;
        let first = ioc.reload("REC", &format!("{LASTS} b {{ out \"old\"; }}"), WAITS);
        let other = ioc.reload("B", &format!("{PLAIN} b {{ out \"new\"; }}"), "\"new\"");
        assert_eq!(other.output(), "B: Protocol reloaded\n");
        assert!(ioc.report("REC", WAITS));
        driver(&ioc, event);
        assert_eq!(first.output(), "REC: Protocol reloaded\n");
        takes_input(&ioc).await;
        wrote(&ioc, &["I", "J"]);
    });
}
