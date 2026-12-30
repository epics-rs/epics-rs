//! Input that comes between the end of an I/O Intr record's run and the
//! record's cycle: 1 MiB of it is kept. When more is lost the cycle shows it,
//! and the record listens on.

use asyn_rs::port_handle::PortHandle;
use epics_base_rs::runtime::task::test_block_on;

use super::a_driver_callback_waits_for_no_record::{Ioc, PORT, ioc, wait_until};
use super::the_end_of_init_brings_io_intr_back::{WAITS, driver, event, input, polls};

const RECORDS: &str = r#"
record(longin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
"#;
const LINE: &str = "Terminator = LF; ReadTimeout = 100000; p { in \"%d\"; }";
/// What is kept of a driver's input while the record is held.
const KEPT: usize = 1 << 20;

async fn takes(ioc: &Ioc, value: &str) {
    let line = format!("{value}\n");
    driver(ioc, move |port| input(port, &line));
    ioc.until("REC", value).await;
    ioc.until("REC.SEVR", "0").await;
}

/// `flood` calls back a line, which ends the run, and with it more than is
/// kept while the record is held.
fn listens_on(flood: impl FnOnce(&PortHandle) + Send + 'static) {
    test_block_on(async {
        let ioc = ioc(LINE, RECORDS, false, |_| {}).await;
        wait_until("the I/O Intr run", || polls(&ioc));
        takes(&ioc, "7").await;
        ioc.while_held("REC", || driver(&ioc, flood));
        ioc.until("REC.SEVR", "3").await;
        assert_eq!(ioc.get("REC"), "1");
        takes(&ioc, "8").await;
        takes(&ioc, "9").await;
    });
}

/// As C and its asyn, which keep each line until the record takes it.
#[test]
fn every_short_line_is_taken() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc(LINE, RECORDS, false, |_| {}).await;
        wait_until("the I/O Intr run", || polls(&ioc));
        ioc.while_held("REC", || {
            driver(&ioc, |port| {
                (1..=3000).for_each(|n| input(port, &format!("{n}\n")));
            });
        });
        ioc.until("N", "3000").await;
        assert_eq!(
            (ioc.get("REC"), ioc.get("REC.SEVR")),
            ("3000".into(), "0".into())
        );
    });
}

#[test]
fn more_short_lines_than_are_kept() {
    if crate::common::ran_in_own_process() {
        return;
    }
    listens_on(|port| {
        for _ in 0..KEPT / 32 {
            input(port, "1\n");
        }
    });
}

/// The gap goes on to the next input taken: neither the end of the line it
/// cuts nor the lines behind it are values.
#[test]
fn a_line_and_more_of_the_next_than_is_kept() {
    if crate::common::ran_in_own_process() {
        return;
    }
    listens_on(|port| {
        input(port, "1\n");
        for _ in 0..16 {
            input(port, &"0".repeat(KEPT / 16));
        }
        for end in ["5\n", "6\n"] {
            input(port, end);
        }
    });
}

/// The run whose end comes before the loss is the `@init` handler's, of a
/// device that connects again.
#[test]
fn after_the_init_handler() {
    if crate::common::ran_in_own_process() {
        return;
    }
    listens_on_after_init("", ("REC.SEVR", "3"));
}

/// A whole line before the loss is still read; the cut one is not joined with
/// what comes after.
#[test]
fn a_line_kept_after_the_init_handler() {
    if crate::common::ran_in_own_process() {
        return;
    }
    listens_on_after_init("5\n", ("REC", "5"));
}

fn listens_on_after_init(kept: &'static str, (field, value): (&str, &str)) {
    test_block_on(async {
        let ioc = loses_after_init("in \"%d\";", "7\n", kept).await;
        ioc.until(field, value).await;
        takes(&ioc, "8").await;
        takes(&ioc, "9").await;
    });
}

/// `commands`' record read 7 of `first` before the device connected again, and
/// has lost what came behind `kept` and the end of the `@init`.
async fn loses_after_init(commands: &str, first: &'static str, kept: &'static str) -> Ioc {
    let ioc = ioc(LINE, RECORDS, true, |_| {}).await;
    let init = format!("Terminator = LF; p {{ @init {{ out \"I\"; event(4); }} {commands} }}");
    let reload = ioc.reload("REC", &init, WAITS);
    driver(&ioc, event);
    assert_eq!(reload.output(), "REC: Protocol reloaded\n");
    wait_until("the I/O Intr run", || polls(&ioc));
    ioc.while_held("REC", || {
        driver(&ioc, move |port| {
            input(port, first);
            stream_rs::asyn::stream_reinit(Some(PORT), 0, &mut Vec::new());
        });
    });
    wait_until("@init", || ioc.report("REC", WAITS));
    ioc.until("REC", "7").await;
    ioc.until("REC.SEVR", "0").await;
    ioc.while_held("REC", || {
        driver(&ioc, move |port| {
            event(port);
            input(port, kept);
            for _ in 0..17 {
                input(port, &"1".repeat(KEPT / 16));
            }
            input(port, "\n");
        });
    });
    ioc
}

/// The run that had the first line of a pair ends at the loss of the second:
/// the pairs behind it are read in step.
#[test]
fn a_loss_between_the_lines_of_a_pair() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let pair = "in \"%*d\"; in \"%d\";";
        let ioc = loses_after_init(pair, "600\n7\n", "500\n").await;
        ioc.until("REC.SEVR", "3").await;
        assert_eq!(ioc.get("REC"), "7");
        for (lines, value) in [("901\n1\n", "1"), ("902\n2\n", "2"), ("903\n3\n", "3")] {
            driver(&ioc, |port| input(port, lines));
            ioc.until("REC", value).await;
            ioc.until("REC.SEVR", "0").await;
        }
    });
}

/// What an earlier run left is read after a loss that no `in` waits for: the
/// lost input would have been refused.
fn outlives_a_loss(protocol: &'static str, first: &'static str, last: &'static str) {
    test_block_on(async {
        let ioc = ioc(protocol, RECORDS, false, |_| {}).await;
        let waits = || wait_until("the event's wait", || ioc.report("REC", WAITS));
        waits();
        driver(&ioc, move |port| {
            event(port);
            input(port, first);
        });
        ioc.until("REC", "7").await;
        waits();
        ioc.while_held("REC", || {
            driver(&ioc, |port| {
                for _ in 0..17 {
                    input(port, &"1".repeat(KEPT / 16));
                }
            });
        });
        for value in ["8", "9"] {
            driver(&ioc, event);
            ioc.until("REC", value).await;
            waits();
        }
        driver(&ioc, move |port| {
            event(port);
            input(port, last);
        });
        ioc.until("N", "4").await;
        assert_eq!(
            (ioc.get("REC"), ioc.get("REC.SEVR")),
            ("6".into(), "0".into())
        );
    });
}

#[test]
fn lines_outlive_a_loss_that_no_in_waits_for() {
    if crate::common::ran_in_own_process() {
        return;
    }
    outlives_a_loss(
        "Terminator = LF; p { event(4); in \"%d\"; }",
        "7\n8\n9\n",
        "6\n",
    );
}

#[test]
fn messages_of_max_input_outlive_a_loss_that_no_in_waits_for() {
    if crate::common::ran_in_own_process() {
        return;
    }
    outlives_a_loss("MaxInput = 2; p { event(4); in \"%2d\"; }", "070809", "06");
}

/// Input lost behind an event is another run's than what was lost before it:
/// that run ends with an alarm, and reads no older piece as the start of a
/// later line.
#[test]
fn a_loss_on_both_sides_of_an_event() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "Terminator = LF; p { event(4); in \"%d\"; }";
        let ioc = ioc(protocol, RECORDS, false, |_| {}).await;
        let waits = || wait_until("the event's wait", || ioc.report("REC", WAITS));
        waits();
        driver(&ioc, |port| {
            event(port);
            input(port, "7\n1");
        });
        ioc.until("REC", "7").await;
        waits();
        ioc.while_held("REC", || {
            driver(&ioc, |port| {
                for _ in 0..17 {
                    input(port, &"1".repeat(KEPT / 16));
                }
                event(port);
                input(port, "5\n");
            });
        });
        ioc.until("REC.SEVR", "3").await;
        assert_eq!(ioc.get("REC"), "7");
        waits();
        driver(&ioc, |port| {
            event(port);
            input(port, "8\n");
        });
        ioc.until("REC", "8").await;
        ioc.until("REC.SEVR", "0").await;
    });
}

/// The end of a line whose start is lost is no value, however late it comes.
#[test]
fn the_end_of_a_cut_line_is_no_value() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc(LINE, RECORDS, false, |_| {}).await;
        wait_until("the I/O Intr run", || polls(&ioc));
        ioc.while_held("REC", || {
            driver(&ioc, |port| {
                input(port, "1\n");
                for _ in 0..16 {
                    input(port, &"0".repeat(KEPT / 16));
                }
                input(port, "12");
            });
        });
        ioc.until("N", "2").await;
        assert_eq!(
            (ioc.get("REC"), ioc.get("REC.SEVR")),
            ("1".into(), "3".into())
        );
        wait_until("the I/O Intr run", || polls(&ioc));
        driver(&ioc, |port| input(port, "34\n8\n"));
        ioc.until("REC", "8").await;
        wait_until("the I/O Intr run", || polls(&ioc));
        assert_eq!(ioc.get("REC.SEVR"), "0");
        assert_eq!(ioc.get("N"), "3", "the end of 1234 is read");
    });
}

/// Input lost before the `@init` of a reconnect has sent its command does not
/// keep the command from the device.
#[test]
fn a_loss_before_the_init_handlers_output() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let init = "Terminator = LF; p { @init { out \"I\"; } in \"%d\"; }";
        let ioc = ioc(init, RECORDS, true, |_| {}).await;
        let written = || ioc.writes.lock().unwrap().len();
        wait_until("the first @init", || written() == 1 && polls(&ioc));
        ioc.while_held("REC", || {
            driver(&ioc, |port| {
                stream_rs::asyn::stream_reinit(Some(PORT), 0, &mut Vec::new());
                for _ in 0..17 {
                    input(port, &"1".repeat(KEPT / 16));
                }
                input(port, "\n");
            });
        });
        wait_until("the second @init", || written() == 2);
        // what comes before all that was kept is read is lost too
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC.SEVR"), "3");
        takes(&ioc, "8").await;
        takes(&ioc, "9").await;
    });
}

/// Lines an earlier run left are read, one at each event, before the loss
/// behind the first of them is shown.
#[test]
fn lines_left_before_an_event_outlive_the_loss_behind_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "Terminator = LF; p { event(4); in \"%d\"; }";
        let ioc = ioc(protocol, RECORDS, false, |_| {}).await;
        let waits = || wait_until("the event's wait", || ioc.report("REC", WAITS));
        waits();
        driver(&ioc, |port| {
            event(port);
            input(port, "7\n8\n9\n");
        });
        ioc.until("REC", "7").await;
        waits();
        ioc.while_held("REC", || {
            driver(&ioc, |port| {
                for _ in 0..17 {
                    input(port, &"1".repeat(KEPT / 16));
                }
                event(port);
                input(port, "5\n");
            });
        });
        for (value, cycles) in [("8", "2"), ("9", "3")] {
            ioc.until("N", cycles).await;
            assert_eq!(
                (ioc.get("REC"), ioc.get("REC.SEVR")),
                (value.into(), "0".into())
            );
            waits();
            driver(&ioc, event);
        }
        ioc.until("REC.SEVR", "3").await;
        waits();
        driver(&ioc, |port| {
            event(port);
            input(port, "6\n");
        });
        ioc.until("REC", "6").await;
        ioc.until("REC.SEVR", "0").await;
    });
}
