//! An I/O Intr record runs one protocol at a time: its `@init` handler, and
//! at the end of that the run that waits for input, whatever started the
//! handler. C's `streamReload` starts the second first and is refused the
//! handler (StreamEpics.cc:785-816).

use std::sync::mpsc::channel;

use asyn_rs::interfaces::InterfaceType;
use asyn_rs::interpose::EomReason;
use asyn_rs::interrupt::InterruptValue;
use asyn_rs::param::ParamValue;
use asyn_rs::port_handle::PortHandle;
use epics_base_rs::runtime::task::test_block_on;
use fact_budget::FACT_BUDGET;

use super::a_driver_callback_waits_for_no_record::{Ioc, PORT, ioc, wait_until};

/// `REC` running protocol `p`, `N` counting its cycles, and `S` reloading.
pub(super) const RECORDS: &str = r#"
record(stringin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
record(sub, "S") { field(SNAM, "streamReload") }
"#;
pub(super) const PLAIN: &str = "p { in \"%5c\"; }";
pub(super) const INIT: &str = "p { @init { out \"I\"; } in \"%5c\"; }";
/// Its `@init` handler lasts until event 4.
pub(super) const LASTS: &str = "p { @init { out \"I\"; event(4); out \"J\"; } in \"%5c\"; }";
/// A report's sign that `event(4)` waits. `AcceptEvent` alone shows during
/// the output before it, which discards the events that came before.
pub(super) const WAITS: &str = "active command=event ";

/// `callback` made on a driver's thread.
pub(super) fn driver(ioc: &Ioc, callback: impl FnOnce(&PortHandle) + Send + 'static) {
    let (done, returned) = channel();
    let port = ioc.port.clone();
    std::thread::spawn(move || {
        callback(&port);
        let _ = done.send(());
    });
    returned.recv_timeout(FACT_BUDGET).unwrap();
}

pub(super) fn input(port: &PortHandle, text: &str) {
    port.interrupts().notify(InterruptValue {
        value: ParamValue::Octet(text.as_bytes().into()),
        iface: Some(InterfaceType::Octet),
        eom_reason: EomReason::empty(),
        ..Default::default()
    });
}

pub(super) fn event(port: &PortHandle) {
    port.interrupts().notify(InterruptValue {
        reason: -1i32 as usize,
        value: ParamValue::Int32(4),
        iface: Some(InterfaceType::Int32),
        ..Default::default()
    });
}

/// The device connects again after `REC`'s input and before its cycle.
fn input_then_reconnect(ioc: &Ioc) {
    wait_until("the I/O Intr run", || polls(ioc));
    ioc.while_held("REC", || {
        driver(ioc, |port| {
            input(port, "HELLO");
            stream_rs::asyn::stream_reinit(Some(PORT), 0, &mut Vec::new());
        });
    });
}

/// Whether the I/O Intr run goes on. The report's `AsyncMode` alone stays
/// after its end.
pub(super) fn polls(ioc: &Ioc) -> bool {
    ioc.report("REC", "active command=in ")
}

fn cycles(ioc: &Ioc) -> u32 {
    ioc.get("N").parse().unwrap()
}

/// Each input is one more cycle. A reload is one as well: the end of the run
/// it aborts.
pub(super) async fn takes_input(ioc: &Ioc) {
    for text in ["ONE..", "TWO..", "THREE"] {
        wait_until("the I/O Intr run", || polls(ioc));
        let next = cycles(ioc) + 1;
        driver(ioc, |port| input(port, text));
        ioc.until("N", &next.to_string()).await;
        assert_eq!(ioc.get("REC"), text);
    }
}

pub(super) fn wrote(ioc: &Ioc, lines: &[&str]) {
    wait_until("the handler's output", || {
        ioc.writes.lock().unwrap().len() >= lines.len()
    });
    let writes = ioc.writes.lock().unwrap();
    let writes: Vec<_> = writes.iter().map(|w| String::from_utf8_lossy(w)).collect();
    assert_eq!(writes, lines);
}

#[test]
fn at_ioc_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc(INIT, RECORDS, true, |_| {}).await;
        takes_input(&ioc).await;
        wrote(&ioc, &["I"]);
    });
}

#[test]
fn at_a_reload_from_the_shell() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc(PLAIN, RECORDS, true, |_| {}).await;
        takes_input(&ioc).await;
        let reload = ioc.reload("REC", LASTS, WAITS);
        assert!(!polls(&ioc));
        driver(&ioc, event);
        assert_eq!(reload.output(), "REC: Protocol reloaded\n");
        takes_input(&ioc).await;
        wrote(&ioc, &["I", "J"]);
    });
}

#[test]
fn at_a_reload_from_a_sub_record() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc(INIT, RECORDS, true, |_| {}).await;
        takes_input(&ioc).await;
        ioc.put("S", "PROC", "1");
        wrote(&ioc, &["I", "I"]);
        takes_input(&ioc).await;
        wrote(&ioc, &["I", "I"]);
    });
}

/// What a connection made between two of its runs starts.
#[test]
fn at_a_reconnect() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc(PLAIN, RECORDS, true, |_| {}).await;
        let reload = ioc.reload("REC", LASTS, WAITS);
        driver(&ioc, event);
        reload.output();
        wait_until("the I/O Intr run", || polls(&ioc));
        let before = cycles(&ioc);
        input_then_reconnect(&ioc);
        wait_until("@init", || ioc.report("REC", WAITS));
        ioc.until("REC", "HELLO").await;
        ioc.until("N", &(before + 1).to_string()).await;
        driver(&ioc, event);
        wait_until("the I/O Intr run", || polls(&ioc));
        wrote(&ioc, &["I", "J", "I", "J"]);
        assert_eq!(cycles(&ioc), before + 1);
        takes_input(&ioc).await;
    });
}

/// The reload tells of the failure, and the record goes on.
#[test]
fn after_a_handler_that_fails() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc(PLAIN, RECORDS, true, |_| {}).await;
        let fails = "p { @init { out \"I\"; event(4) 10; } in \"%5c\"; }";
        let reload = ioc.reload("REC", fails, "");
        assert_eq!(reload.output(), "");
        takes_input(&ioc).await;
        wrote(&ioc, &["I"]);
        input_then_reconnect(&ioc);
        wrote(&ioc, &["I", "I"]);
        takes_input(&ioc).await;
    });
}

/// The handler's first command is refused, by its format.
#[test]
fn after_a_handler_that_cannot_start() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let init = "p { @init { out \"%(L){a|b}\"; } in \"%5c\"; }";
        let records = format!("{RECORDS} record(longin, \"L\") {{ field(VAL, \"9\") }}");
        let ioc = ioc(PLAIN, &records, true, |_| {}).await;
        takes_input(&ioc).await;
        for _ in 0..2 {
            assert_eq!(ioc.reload("REC", init, "").output(), "");
            takes_input(&ioc).await;
        }
        wrote(&ioc, &[]);
    });
}

/// SCAN put away in the handler: nothing comes back until it is I/O Intr
/// again.
#[test]
fn not_for_a_record_no_longer_on_io_intr() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc(PLAIN, RECORDS, true, |_| {}).await;
        let reload = ioc.reload("REC", LASTS, WAITS);
        ioc.put("REC", "SCAN", "Passive");
        assert_eq!(reload.output(), "");
        assert!(!polls(&ioc));
        ioc.put("REC", "SCAN", "I/O Intr");
        takes_input(&ioc).await;
    });
}
