//! The record's cycle that the end of a run asks for shows how that run
//! ended: no later run is started before it.

use std::sync::Mutex;
use std::sync::mpsc::{Receiver, Sender, channel};

use epics_base_rs::runtime::background::{CallbackBody, CallbackCell};
use epics_base_rs::runtime::task::{CallbackPriority, request_cell, test_block_on};
use fact_budget::FACT_BUDGET;

use super::a_driver_callback_waits_for_no_record::{Ioc, ioc, wait_until};
use super::the_end_of_init_brings_io_intr_back::{WAITS, driver, event, input, polls};

/// `N` counts `REC`'s cycles, `AL` those with an INVALID alarm.
const RECORDS: &str = r#"
record(longin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") field(FLNK, "AL") }
record(calc, "AL") { field(INPA, "REC.SEVR") field(CALC, "VAL+(A=3)") field(FLNK, "SLOW") }
record(longout, "SLOW") { field(DTYP, "asynInt32") field(OUT, "@asyn(DEV,0)X") field(VAL, "3") }
"#;

/// The low band's one worker, busy from its turn on until dropped.
struct LowBand {
    runs: Receiver<()>,
    _release: Sender<()>,
}

struct Holder(Mutex<Option<(Sender<()>, Receiver<()>)>>);

impl CallbackBody for Holder {
    fn run(&self) {
        if let Some((runs, released)) = self.0.lock().unwrap().take() {
            let _ = runs.send(());
            let _ = released.recv();
        }
    }
}

impl LowBand {
    fn queue() -> Self {
        let (runs, running) = channel();
        let (release, released) = channel();
        let holder = CallbackCell::new(Holder(Mutex::new(Some((runs, released)))));
        request_cell(CallbackPriority::Low, &holder).unwrap();
        LowBand {
            runs: running,
            _release: release,
        }
    }
    fn wait(self) -> Self {
        self.runs.recv_timeout(FACT_BUDGET).unwrap();
        self
    }
}

fn passive() -> String {
    RECORDS.replace("field(SCAN, \"I/O Intr\") ", "")
}

fn counts(ioc: &Ioc) -> (String, String) {
    (ioc.get("N"), ioc.get("AL"))
}

#[test]
fn a_loss_in_the_records_own_chain() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc("Terminator = LF; p { in \"%d\"; }", RECORDS, false, |_| {}).await;
        wait_until("the I/O Intr run", || polls(&ioc));
        let (go, waits) = channel();
        *ioc.go.lock().unwrap() = Some(waits);
        driver(&ioc, |port| input(port, "1\n"));
        wait_until("SLOW", || ioc.go.lock().unwrap().is_none());
        driver(&ioc, |port| {
            for _ in 0..17 {
                input(port, &"0".repeat(1 << 16));
            }
        });
        let band = LowBand::queue();
        go.send(()).unwrap();
        let band = band.wait();
        driver(&ioc, |port| input(port, "8\n"));
        drop(band);
        ioc.until("REC", "8").await;
        ioc.until("REC.SEVR", "0").await;
        ioc.until("N", "3").await;
        assert_eq!(counts(&ioc), ("3".into(), "1".into()));
    });
}

#[test]
fn before_the_run_of_a_new_scan() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "Terminator = LF; p { event(4); in \"%d\"; }";
        let ioc = ioc(protocol, &passive(), false, |_| {}).await;
        ioc.put("REC", "PROC", "1");
        wait_until("the event's wait", || ioc.report("REC", WAITS));
        let band = LowBand::queue().wait();
        driver(&ioc, event);
        wait_until("the timeout", || !ioc.report("REC", WAITS));
        ioc.db_put("REC", "SCAN", "I/O Intr");
        driver(&ioc, |port| {
            event(port);
            input(port, "8\n");
        });
        drop(band);
        ioc.until("N", "2").await;
        ioc.until("REC", "8").await;
        assert_eq!(counts(&ioc), ("2".into(), "1".into()));
    });
}

/// The writes after a reload to `commands`, with a run begun after its abort
/// that it has to abort too.
async fn reload_over_a_run(commands: &str) -> Vec<Vec<u8>> {
    // an ai's set comes before the calcs' that REC is in, so a join of the
    // two waits for OTHER with REC free
    let records = format!("record(ai, \"OTHER\") {{}}{}", passive());
    let ioc = ioc("p { event(4); }", &records, true, |_| {}).await;
    let waits = || ioc.report("REC", WAITS);
    ioc.put("REC", "PROC", "1");
    wait_until("the event's wait", waits);
    let mut reload = None;
    std::thread::scope(|threads| {
        let (held, holds) = channel();
        let (release, released) = channel::<()>();
        let ioc = &ioc;
        threads.spawn(move || {
            ioc.while_held("OTHER", || {
                held.send(()).unwrap();
                let _ = released.recv();
            });
        });
        holds.recv_timeout(FACT_BUDGET).unwrap();
        let protocol = format!("p {{ {commands} in \"%(OTHER.VAL)f\"; }}");
        reload = Some(ioc.reload("REC", &protocol, "REC"));
        wait_until("the reload's abort", || ioc.get("REC.PACT") == "0");
        ioc.put("REC", "PROC", "1");
        wait_until("the event's wait", waits);
        drop(release);
    });
    reload.unwrap().output();
    ioc.until("REC.PACT", "0").await;
    assert_eq!(counts(&ioc), ("2".into(), "2".into()));
    ioc.writes.lock().unwrap().clone()
}

#[test]
fn before_the_protocol_of_a_reload() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        reload_over_a_run("event(4);").await;
    });
}

#[test]
fn before_the_init_run_of_a_reload() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let writes = reload_over_a_run("@init { out \"I\"; } event(4);").await;
        assert_eq!(writes, [b"I"]);
    });
}

#[test]
fn before_the_init_run_of_ioc_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "Terminator = LF; p { @init { out \"I\"; } event(4); }";
        let ioc = ioc(protocol, &passive(), false, |_| {}).await;
        ioc.put("REC", "PROC", "1");
        wait_until("the event's wait", || ioc.report("REC", WAITS));
        assert_eq!(epics_base_rs::server::ioc_app::ioc_pause(), 0);
        assert_eq!(epics_base_rs::server::ioc_app::ioc_run(), 0);
        ioc.until("REC.PACT", "0").await;
        assert_eq!(counts(&ioc), ("1".into(), "1".into()));
    });
}

/// `again` takes the record out of "I/O Intr" and back while the cycle of a
/// run that ended by itself is owed.
async fn input_after(again: impl FnOnce(&Ioc)) {
    let ioc = ioc("Terminator = LF; p { in \"%d\"; }", RECORDS, false, |_| {}).await;
    wait_until("the I/O Intr run", || polls(&ioc));
    let band = LowBand::queue().wait();
    driver(&ioc, |port| input(port, "5\n"));
    again(&ioc);
    driver(&ioc, |port| input(port, "8\n"));
    drop(band);
    ioc.until("REC", "8").await;
    ioc.until("N", "2").await;
    assert_eq!(counts(&ioc), ("2".into(), "0".into()));
}

#[test]
fn takes_no_input_from_the_run_of_a_new_scan() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(input_after(|ioc| {
        ioc.db_put("REC", "SCAN", "Passive");
        ioc.db_put("REC", "SCAN", "I/O Intr");
    }));
}

#[test]
fn takes_no_input_from_the_run_of_ioc_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(input_after(|_| {
        assert_eq!(epics_base_rs::server::ioc_app::ioc_pause(), 0);
        assert_eq!(epics_base_rs::server::ioc_app::ioc_run(), 0);
    }));
}

/// A put of `value` to `field` with the cycle of a failed I/O Intr run owed
/// and SCAN Passive: the run it starts, written as `written`, ends the pass,
/// which shows how that one ended.
async fn begun_after_it(records: &str, field: &str, value: &str, written: &[u8]) {
    let protocol = "p { event(4); out \"%d%(N.A){a|b}\"; }";
    let ioc = ioc(protocol, records, true, |_| {}).await;
    let waits = || ioc.report("REC", WAITS);
    wait_until("the event's wait", waits);
    ioc.db_put("N", "A", "9");
    let band = LowBand::queue().wait();
    driver(&ioc, event);
    wait_until("the failed format", || !waits());
    ioc.db_put("N", "A", "0");
    ioc.db_put("REC", "SCAN", "Passive");
    ioc.put("REC", field, value);
    wait_until("the event's wait", waits);
    let after = LowBand::queue();
    drop(band);
    drop(after.wait());
    assert_eq!(
        (ioc.get("REC.PACT"), ioc.get("N")),
        ("1".into(), "0".into())
    );
    driver(&ioc, event);
    ioc.until("REC.PACT", "0").await;
    assert_eq!(ioc.get("REC.SEVR"), "0");
    assert_eq!(counts(&ioc), ("1".into(), "0".into()));
    assert_eq!(*ioc.writes.lock().unwrap(), [written]);
}

fn output() -> String {
    RECORDS
        .replace("longin, \"REC\"", "longout, \"REC\"")
        .replace("INP, \"@p.proto", "OUT, \"@p.proto")
}

#[test]
fn ends_no_run_started_after_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(begun_after_it(RECORDS, "PROC", "1", b"0a"));
}

#[test]
fn ends_no_output_begun_after_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(begun_after_it(&output(), "VAL", "5", b"5a"));
}

#[test]
fn starts_no_run_of_its_own() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc("p { event(4); out \"%d\"; }", &output(), true, |_| {}).await;
        wait_until("the event's wait", || ioc.report("REC", WAITS));
        let band = LowBand::queue().wait();
        driver(&ioc, event);
        wait_until("the end", || ioc.report("REC", "AcceptInput"));
        ioc.db_put("REC", "SCAN", "Passive");
        let after = LowBand::queue();
        drop(band);
        drop(after.wait());
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC.PACT"), "0");
        assert!(!ioc.report("REC", WAITS));
    });
}
