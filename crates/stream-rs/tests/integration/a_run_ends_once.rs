//! An abort (a reload here, or iocPause) and the end of a record's run come
//! together: the record has one cycle for the two. C's second end asks for a
//! second one (StreamEpics.cc:463).

use std::time::Duration;

use epics_base_rs::runtime::task::test_block_on;

use super::a_driver_callback_waits_for_no_record::{Ioc, Reload, ioc, wait_until};
use super::the_end_of_init_brings_io_intr_back::{WAITS, driver, event, wrote};

/// A run that sends the value and lasts until event 4.
const OUTPUT: &str = "p { out \"%d\"; event(4); }";
const OUTPUT_RECORDS: &str = r#"
record(longout, "REC") { field(DTYP, "stream") field(OUT, "@p.proto p DEV 0")
    field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
"#;

/// Puts `round` to `REC` and brings its run's end and a reload together by
/// `meet`: whichever is first, the record has the one cycle and has sent
/// each value once. Returns the cycle's severity.
async fn one_cycle(ioc: &Ioc, round: u32, meet: impl FnOnce() -> Reload) -> String {
    let value = round.to_string();
    ioc.put("REC", "VAL", &value);
    wait_until("the event", || ioc.report("REC", WAITS));
    assert_eq!(meet().output(), "REC: Protocol reloaded\n");
    ioc.until("N", &value).await;
    let writes: Vec<_> = (1..=round).map(|n| n.to_string()).collect();
    wrote(ioc, &writes.iter().map(String::as_str).collect::<Vec<_>>());
    ioc.get("REC.SEVR")
}

/// The abort asks for no second cycle, which would send the output again.
#[test]
fn an_abort_after_the_end_of_a_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc(OUTPUT, OUTPUT_RECORDS, true, |_| {}).await;
        for round in 1..=20 {
            let severity = one_cycle(&ioc, round, || {
                let mut reload = None;
                ioc.while_held("REC", || {
                    driver(&ioc, event);
                    reload = Some(ioc.reload("REC", OUTPUT, ""));
                    // not-a-wait: pacing, so the reload is at the record's lock.
                    std::thread::sleep(Duration::from_millis(2));
                });
                reload.unwrap()
            });
            assert_eq!(severity.await, "0");
        }
    });
}

/// The abort is the run's one end, and the event finds none to go on.
#[test]
fn an_abort_before_the_end_of_a_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc(OUTPUT, OUTPUT_RECORDS, true, |_| {}).await;
        for round in 1..=20 {
            let severity = one_cycle(&ioc, round, || {
                let reload = ioc.reload("REC", OUTPUT, "");
                wait_until("the abort", || !ioc.report("REC", WAITS));
                driver(&ioc, event);
                reload
            });
            assert_eq!(severity.await, "3");
            assert_eq!(ioc.get("REC.STAT"), "17");
        }
    });
}

/// The two at once.
#[test]
fn an_abort_as_a_run_ends() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc(OUTPUT, OUTPUT_RECORDS, true, |_| {}).await;
        for round in 1..=60 {
            let severity = one_cycle(&ioc, round, || {
                let reload = ioc.reload("REC", OUTPUT, "");
                // not-a-wait: pacing, the event earlier or later in the abort.
                std::thread::sleep(Duration::from_micros(10 * u64::from(round)));
                driver(&ioc, event);
                reload
            });
            assert!(["0", "3"].contains(&severity.await.as_str()));
        }
    });
}
