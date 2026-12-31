//! A connection that no run of the record made owes the record one `@init`: it
//! runs before any other run starts, and what was to start instead follows at
//! its end.
//!
//! `F` has its event at once the first time only, so an `@init` with it lets
//! iocInit through, and after a reconnect it waits for [`go_on`].

use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc::{Sender, channel};
use std::time::{Duration, Instant};

use asyn_rs::interpose::EomReason;
use asyn_rs::interrupt::InterruptValue;
use asyn_rs::port_handle::PortHandle;
use asyn_rs::request::RequestOp;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::{
    CallbackPriority, spawn_background, spawn_background_after, test_block_on,
};
use epics_base_rs::server::iocsh::register_command;
use epics_base_rs::server::iocsh::registry::*;
use epics_libcom_rs::runtime::time::deadline_from_now;
use fact_budget::FACT_BUDGET;

use super::a_bus_lock_has_one_owner::Debug;
use super::a_driver_callback_waits_for_no_record::{
    Ioc, NO_EOS, Reload, event, in_the_cycle, ioc, octet, reconnect, suspended_at_a_link_put,
    wait_until,
};
use super::a_loss_of_input_waits_its_turn::too_much;
use super::an_init_waits_for_the_next_poll::in_the_pause;
use super::an_owed_cycle_comes_first::LowBand;

/// Records of protocol `p`; `N` counts the cycles of `REC`.
const IO_INTR: &str = r#"
record(stringin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
record(ai, "T") { }
record(ao, "TO") { }
"#;
/// Counts the cycles of `REC` that showed a line.
const LINES: &str = r#"
record(calc, "N") { field(FLNK, "LINES") }
record(calc, "LINES") { field(INPA, "REC.SEVR") field(CALC, "VAL+!A") }
"#;
/// The value of `REC` whose cycle `N` has counted.
const SEEN: &str = r#"
record(calc, "N") { field(FLNK, "SEEN") }
record(stringin, "SEEN") { field(INP, "REC") }
"#;
const H: &str = r#"
record(stringin, "H") { field(DTYP, "stream") field(INP, "@p.proto h DEV 0") }
"#;
const CYCLE: &str = r#"
record(stringin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(FLNK, "S") }
record(sub, "S") { field(SNAM, "driver") field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
record(ai, "T") { field(FLNK, "PUTS") }
record(calc, "PUTS") { field(CALC, "VAL+1") }
"#;
const PASSIVE: &str = r#"
record(stringin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
"#;
const OUTPUT: &str = r#"
record(longout, "REC") { field(DTYP, "stream") field(OUT, "@p.proto p DEV 0")
    field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
record(ai, "T") { }
"#;

const WAITS: &str = "@init { out \"F\"; event(4) 100000; }";

fn with_ioc(records: &str, protocol: &str, go: impl AsyncFnOnce(&Ioc)) {
    test_block_on(async {
        go(&ioc(&with_settings(protocol), records, true, |_| {}).await).await;
    });
}

fn with_settings(protocol: &str) -> String {
    format!("Terminator = LF; {TIMES} {protocol}")
}

/// None runs out unless the scene says its own.
const TIMES: &str = "PollPeriod = 100000; LockTimeout = 100000; \
    WriteTimeout = 100000; ReplyTimeout = 100000; ReadTimeout = 100000;";

/// What the device has got.
pub(super) fn wire(ioc: &Ioc) -> String {
    let writes = ioc.writes.lock().unwrap().concat();
    String::from_utf8(writes).unwrap().replace('\n', " ")
}

pub(super) fn sent(ioc: &Ioc, what: &str) {
    let what = format!("{what} ");
    wait_until(&what, || {
        let now = wire(ioc);
        assert!(what.starts_with(&now), "sent {now}, not {what}");
        now == what
    });
}

pub(super) fn piece(ioc: &Ioc, text: &'static str) {
    ioc.driver(move |port| port.interrupts().notify(octet(text)));
}

/// The I/O Intr run is at its `in`.
pub(super) fn polls(ioc: &Ioc) {
    wait_until("the poll", || ioc.report("REC", "AsyncMode"));
}

/// `what` in one hold of the record, whose run waits for the port no more.
fn held(ioc: &Ioc, what: impl FnOnce()) {
    wait_until("the answer to the output", || {
        !ioc.report("REC", "WritePending")
    });
    ioc.while_held("REC", what);
}

pub(super) fn go_on(ioc: &Ioc) {
    ioc.driver(|port| port.interrupts().notify(event(4)));
}

fn asks(ioc: &Ioc, ops: impl IntoIterator<Item = RequestOp>) {
    for op in ops {
        ioc.port.submit_blocking(op, AsynUser::new(0)).unwrap();
    }
}

/// The device closes the idle connection, which the next output finds.
fn closes_idle(ioc: &Ioc) {
    asks(ioc, [RequestOp::Int32Write { value: 7 }]);
}

fn no_auto_connect(ioc: &Ioc) {
    asks(ioc, [RequestOp::SetAutoConnect { yes: false }]);
}

#[test]
fn a_run_that_only_reads() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(
        IO_INTR,
        "p { in \"%s\"; @init { out \"I\"; } }",
        async |ioc| {
            sent(ioc, "I");
            ioc.driver(reconnect);
            sent(ioc, "I I");
            piece(ioc, "5\n");
            ioc.until("REC", "5").await;
            ioc.until("N", "1").await;
            sent(ioc, "I I");
        },
    );
}

/// The run's output is sent once more, behind the `@init`.
#[test]
fn a_run_that_waits_for_its_reply() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"S\"; in \"%s\"; @init { out \"I\"; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "I S");
        ioc.driver(reconnect);
        sent(ioc, "I S I S");
        piece(ioc, "5\n");
        sent(ioc, "I S I S S");
        ioc.until("REC", "5").await;
        ioc.until("N", "1").await;
    });
}

/// It keeps its wait, as in C.
#[test]
fn a_run_of_a_record_without_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(IO_INTR, "p { out \"S\"; in \"%s\"; }", async |ioc| {
        sent(ioc, "S");
        polls(ioc);
        let debug = Debug::on();
        stream_rs::error::set_stream_debug(2);
        ioc.driver(reconnect);
        assert_eq!(debug.count("startProtocol(REC"), 0);
        piece(ioc, "5\n");
        sent(ioc, "S S");
        ioc.until("REC", "5").await;
        ioc.until("N", "1").await;
    });
}

#[test]
fn a_run_that_has_read_its_first_value() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%(T)f\"; in \"%s\"; @init { out \"I\"; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "I");
        piece(ioc, "3\n");
        ioc.until("T", "3").await;
        ioc.driver(reconnect);
        sent(ioc, "I");
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        ioc.until("N", "1").await;
        sent(ioc, "I I");
    });
}

/// A run stopped at a link's put has read its input.
#[test]
fn a_run_stopped_at_a_link_put() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%(T.FLNK)s\"; in \"%s\"; @init { out \"I\"; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        let put = suspended_at_a_link_put(ioc);
        ioc.driver(reconnect);
        sent(ioc, "I");
        drop(put);
        ioc.until("T.FLNK", "TO").await;
        sent(ioc, "I");
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        ioc.until("N", "1").await;
        sent(ioc, "I I");
    });
}

#[test]
fn a_loss_while_the_output_is_sent() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"LOST\"; in \"%s\"; @init { out \"I\"; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "I LOST I LOST");
        assert_eq!(ioc.get("REC.SEVR"), "3");
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        ioc.until("REC.SEVR", "0").await;
    });
}

/// Lines that came before the `@init` wait for its end.
#[test]
fn lines_before_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = format!("p {{ in \"%s\"; {WAITS} }}");
    with_ioc(IO_INTR, &protocol, async |ioc| {
        keeps(ioc, "1\n2\n");
        sent(ioc, "F F");
        shows(ioc, "1", "1").await;
        go_on(ioc);
        shows(ioc, "2", "2").await;
        polls(ioc);
        piece(ioc, "4\n");
        shows(ioc, "4", "3").await;
    });
}

/// The record has `text` and then a new connection, in one hold.
fn keeps(ioc: &Ioc, text: &'static str) {
    held(ioc, || {
        piece(ioc, text);
        ioc.driver(reconnect);
    });
}

async fn shows(ioc: &Ioc, value: &str, cycles: &str) {
    ioc.until("N", cycles).await;
    assert_eq!(ioc.get("REC"), value);
}

/// [`shows`] for the last line, the only one with this value. Records:
/// [`SEEN`].
async fn shows_last(ioc: &Ioc, value: &str, cycles: &str) {
    ioc.until("SEEN", value).await;
    if ioc.get("N").parse::<usize>().unwrap() < cycles.parse().unwrap() {
        ioc.has_skipped("a line");
    }
    shows(ioc, value, cycles).await;
}

/// Each of the `lines` that `scene` brings, whose last is "4", has its own
/// cycle. Those that wait for a second, less the time of the `@init`, may be
/// skipped: the scene is made again when it took that long. Records: [`SEEN`].
async fn shows_each(ioc: &Ioc, lines: usize, init: Duration, scene: impl Fn()) -> usize {
    let end = deadline_from_now(FACT_BUDGET);
    let cycles = || ioc.get("N").parse::<usize>().unwrap();
    let mut scenes = 0;
    loop {
        scenes += 1;
        polls(ioc);
        let before = cycles();
        let begin = Instant::now();
        scene();
        ioc.until("SEEN", "4").await;
        let late = begin.elapsed() >= init + Duration::from_secs(1);
        let skipped = late && cycles() < before + lines && Instant::now() < end;
        polls(ioc);
        piece(ioc, "5\n");
        ioc.until("SEEN", "5").await;
        if !skipped {
            assert_eq!(cycles(), before + lines + 1);
            return scenes;
        }
    }
}

/// `text` is kept over a reconnect, and `callback` made in the cycle that
/// shows its first line.
fn keeps_and(ioc: &Ioc, text: &'static str, callback: impl FnOnce(&PortHandle) + Send + 'static) {
    in_the_cycle(callback);
    keeps(ioc, text);
}

fn comes(port: &PortHandle, text: &str) {
    port.interrupts().notify(octet(text));
}

fn listens(ioc: &Ioc) {
    ioc.db_put("REC", "SCAN", "I/O Intr");
    polls(ioc);
}

/// No line is lost to the output of the `@init`, whatever ends the lines.
fn a_line_in_the_cycle_behind_a_reconnect(protocol: &str, eos: &[u8]) {
    let protocol = format!("{TIMES} {protocol}");
    test_block_on(async {
        let ioc = ioc(&protocol, &[CYCLE, SEEN].concat(), true, |_| {}).await;
        ioc.driver(Ioc::port_idle);
        asks(&ioc, [RequestOp::SetInputEos { eos: eos.into() }]);
        listens(&ioc);
        keeps_and(&ioc, "1\n2\n", |port| comes(port, "3\n"));
        shows_last(&ioc, "3", "3").await;
        sent(&ioc, "I I");
        polls(&ioc);
    });
}

macro_rules! a_line_in_the_cycle_behind_a_reconnect {
    ($($name:ident: $protocol:expr, $eos:expr;)*) => { mod in_the_cycle_behind_a_reconnect {$(
        #[test]
        fn $name() {
            if crate::common::ran_in_own_process() {
                return;
            }
            super::a_line_in_the_cycle_behind_a_reconnect($protocol, $eos);
        }
    )*} };
}

a_line_in_the_cycle_behind_a_reconnect! {
    a_line_with_a_terminator:
        "Terminator = LF; p { in \"%s\"; @init { out \"I\"; } }", b"";
    a_line_of_the_port:
        "OutTerminator = LF; p { in \"%s\"; @init { out \"I\"; } }", b"\n";
    a_line_within_max_input:
        "Terminator = LF; MaxInput = 9; p { in \"%s\"; @init { out \"I\"; } }", b"";
}

#[test]
fn a_line_in_the_cycle_without_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(CYCLE, "p { in \"%s\"; }", async |ioc| {
        listens(ioc);
        keeps_and(ioc, "1\n2\n", |port| comes(port, "3\n"));
        shows(ioc, "3", "3").await;
    });
}

/// Its lines wait for the record over a reconnect too.
#[test]
fn old_lines_in_the_cycle_without_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = format!("{TIMES} p {{ in \"%s\"; }}");
        let ioc = ioc(&protocol, CYCLE, true, |_| {}).await;
        ioc.driver(Ioc::port_idle);
        asks(&ioc, [RequestOp::SetInputEos { eos: b"\n".into() }]);
        listens(&ioc);
        keeps_and(&ioc, "1\n2\n3\n4\n", |_| {
            // not-a-wait: how long the record does not keep up
            std::thread::sleep(Duration::from_millis(1200));
        });
        shows(&ioc, "4", "2").await;
    });
}

/// The lines are shown while there is no connection for the `@init`.
#[test]
fn a_connection_lost_before_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%s\"; @init { out \"I\"; } }";
    with_ioc(CYCLE, protocol, async |ioc| {
        no_auto_connect(ioc);
        listens(ioc);
        keeps_and(ioc, "1\n2\n", |port| {
            port.submit_blocking(RequestOp::Disconnect, AsynUser::new(0))
                .unwrap();
        });
        ioc.until("REC", "2").await;
        ioc.until("REC.SEVR", "0").await;
        sent(ioc, "I");
        asks(ioc, [RequestOp::Connect]);
        sent(ioc, "I I");
        // an `@init` that starts before the record is told of the loss is
        // refused, which has a cycle of its own
        let cycles = ioc.get("N");
        assert!(["2", "3"].contains(&cycles.as_str()), "{cycles} cycles");
    });
}

/// The next line comes once the run has ended, with a line left.
#[test]
fn a_reconnect_during_a_run_that_leaves_a_line() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%s\"; event(4) 100000; @init { out \"I\"; } }";
    with_ioc(CYCLE, protocol, async |ioc| {
        let waits = || wait_until("the event", || ioc.report("REC", "active command=event "));
        listens(ioc);
        piece(ioc, "1\n2\n");
        waits();
        ioc.driver(reconnect);
        in_the_cycle(|port| comes(port, "3\n"));
        go_on(ioc);
        sent(ioc, "I I");
        waits();
        go_on(ioc);
        ioc.until("N", "2").await;
        waits();
        go_on(ioc);
        shows(ioc, "3", "3").await;
    });
}

/// The `@init` goes ahead of the run under way, which has a line left to read.
#[test]
fn a_reconnect_before_a_run_reads_the_line_left() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { event(4) 100000; in \"%s\"; @init { out \"I\"; } }";
    with_ioc(CYCLE, protocol, async |ioc| {
        let waits = || wait_until("the event", || ioc.report("REC", "active command=event "));
        ioc.db_put("REC", "SCAN", "I/O Intr");
        waits();
        go_on(ioc);
        polls(ioc);
        piece(ioc, "1\n2\n");
        shows(ioc, "1", "1").await;
        waits();
        ioc.driver(reconnect);
        sent(ioc, "I I");
        waits();
        go_on(ioc);
        shows(ioc, "2", "2").await;
    });
}

#[test]
fn a_second_reconnect_before_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(
        CYCLE,
        "p { in \"%s\"; @init { out \"I\"; } }",
        async |ioc| {
            listens(ioc);
            keeps_and(ioc, "1\n2\n", |port| {
                comes(port, "3\n");
                reconnect(port);
            });
            shows(ioc, "3", "3").await;
            sent(ioc, "I I");
            polls(ioc);
        },
    );
}

/// Nor does the one of a new connection take what the first has left.
#[test]
fn a_second_reconnect_during_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%s\"; \
        @init { out \"QOK\\nX\\nF\"; in \"OK\"; event(4) 100000; out \"B\"; } }";
    NO_EOS.store(true, Ordering::Relaxed);
    with_ioc(CYCLE, protocol, async |ioc| {
        listens(ioc);
        keeps(ioc, "1\n2\n");
        wait_until("the event", || ioc.report("REC", "active command=event "));
        ioc.driver(reconnect);
        sent(ioc, "QOK X F B QOK X F QOK X F");
        wait_until("the event", || ioc.report("REC", "active command=event "));
        go_on(ioc);
        shows(ioc, "F", "6").await;
        polls(ioc);
    });
}

/// The `@init` takes no more than its answer.
#[test]
fn what_is_behind_the_answer_is_the_records() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%s\"; \
        @init { out \"QOK\\nX\"; in \"OK\"; out \"B\"; } }";
    NO_EOS.store(true, Ordering::Relaxed);
    with_ioc(CYCLE, protocol, async |ioc| {
        listens(ioc);
        keeps(ioc, "1\n2\n");
        sent(ioc, "QOK X B QOK X B");
        shows(ioc, "X", "3").await;
        polls(ioc);
        piece(ioc, "4\n");
        shows(ioc, "4", "4").await;
    });
}

/// The device calls `GOOD` back while the output is written.
fn answered_in_the_write(init: &str, go: impl AsyncFnOnce(&Ioc)) {
    let protocol = "p { in \"%s\"; @init { out \"A\"; } }";
    with_ioc(CYCLE, protocol, async |ioc| {
        let protocol = format!("p {{ in \"%s\"; {init} }}");
        ioc.reload("REC", &with_settings(&protocol), "").output();
        listens(ioc);
        go(ioc).await;
    });
}

#[test]
fn an_answer_in_the_write_is_no_value() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "@init { out \"?\"; in \"GOOD\"; }";
    answered_in_the_write(init, async |ioc| {
        ioc.driver(reconnect);
        sent(ioc, "A ? ?");
        polls(ioc);
        piece(ioc, "3\n");
        shows(ioc, "3", "1").await;
        polls(ioc);
        keeps(ioc, "4\n5\n");
        sent(ioc, "A ? ? ?");
        shows(ioc, "5", "3").await;
        polls(ioc);
        piece(ioc, "6\n");
        shows(ioc, "6", "4").await;
    });
}

/// An `@init` that reads nothing leaves it to the record.
#[test]
fn a_line_in_the_write_is_a_value_once() {
    if crate::common::ran_in_own_process() {
        return;
    }
    answered_in_the_write("@init { out \"?\"; }", async |ioc| {
        polls(ioc);
        let before: usize = ioc.get("N").parse().unwrap();
        keeps(ioc, "1\n2\n");
        sent(ioc, "A ? ?");
        shows(ioc, "GOOD", &format!("{}", before + 3)).await;
        polls(ioc);
        piece(ioc, "4\n");
        shows(ioc, "4", &format!("{}", before + 4)).await;
    });
}

/// The `@init` hears its own connection, not the lines of the last one, and
/// what comes behind the greeting is the record's.
#[test]
fn an_init_that_reads_a_greeting() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%s\"; @init { out \"QHELLO\"; } }";
    with_ioc(CYCLE, protocol, async |ioc| {
        let protocol = "p { in \"%s\"; @init { in \"HELLO\"; out \"S\"; } }";
        ioc.reload("REC", &with_settings(protocol), "").output();
        listens(ioc);
        keeps_and(ioc, "1\n2\n", |port| comes(port, "HELLO\n3\n4"));
        sent(ioc, "QHELLO S S");
        shows(ioc, "3", "3").await;
        polls(ioc);
        piece(ioc, "5\n");
        shows(ioc, "45", "4").await;
    });
}

/// A line behind the greeting is no answer to what the `@init` sends.
#[test]
fn an_init_that_reads_a_greeting_and_an_answer() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "@init { in \"HELLO\"; out \"QA\"; in \"A\"; }";
    hears(Ends::OfProtocol, "in \"%s\";", init, async |ioc, reload| {
        reload.output();
        listens(ioc);
        keeps_and(ioc, "1\n2\n", |port| comes(port, "HELLO\n3\n4"));
        sent(ioc, "QHELLO QA QA");
        shows(ioc, "3", "3").await;
        polls(ioc);
        piece(ioc, "5\n");
        shows(ioc, "5", "4").await;
    });
}

/// Also when the rest of it comes in an `@init` that asks for no more.
fn lines_around_the_output_of_the_init(ends: Ends) {
    let init = "@init { in \"HELLO\"; event(4) 100000; out \"S\"; event(4) 100000; }";
    hears(
        ends,
        "ReadTimeout = 100000; in \"%s\";",
        init,
        async |ioc, reload| {
            at_the_event(ioc);
            go_on(ioc);
            sent(ioc, "QHELLO S");
            at_the_event(ioc);
            go_on(ioc);
            reload.output();
            listens(ioc);
            keeps_and(ioc, "1\n2\n", |port| comes(port, "HELLO\n"));
            at_the_event(ioc);
            piece(ioc, "3\n4\n5");
            go_on(ioc);
            sent(ioc, "QHELLO S S");
            at_the_event(ioc);
            piece(ioc, "6\n");
            go_on(ioc);
            shows_last(ioc, "56", "5").await;
            assert_eq!(ioc.get("REC.SEVR"), "0");
        },
    );
}

/// The record hears of the end of the connection only with the next one up,
/// and its `@init` has sent nothing yet.
fn a_line_during_an_init_and_a_reconnect(ends: Ends) {
    let init = "@init { in \"HELLO\"; event(4) 100000; out \"S\"; }";
    hears(ends, "in \"%s\";", init, async |ioc, reload| {
        at_the_event(ioc);
        go_on(ioc);
        reload.output();
        listens(ioc);
        keeps_and(ioc, "1\n2\n", |port| comes(port, "HELLO\n"));
        at_the_event(ioc);
        let (go, wait) = channel();
        *ioc.go.lock().unwrap() = Some(wait);
        held(ioc, || {
            piece(ioc, "3\n");
            ioc.driver(|port| {
                reconnect(port);
                greets(port);
            });
        });
        wait_until("the read", || ioc.go.lock().unwrap().is_none());
        go.send(()).unwrap();
        at_the_event(ioc);
        piece(ioc, "4\n");
        go_on(ioc);
        sent(ioc, "QHELLO S QHELLO S");
        shows_last(ioc, "4", "4").await;
    });
}

/// Input lost while the `@init` reads is lost to the record, behind the lines it
/// had before. The `@init` reads on.
fn a_loss_during_an_init_that_reads(ends: Ends) {
    let run = format!("{SLOW} in \"%[0-9]\"; event(4) 100000;");
    let init = "@init { event(4) 100000; in \"HELLO\"; }";
    behind_the_first(ends, &run, init, async |ioc| {
        piece(ioc, "1\n");
        ioc.driver(reconnect);
        go_on(ioc);
        ioc.until("N", "1").await;
        at_the_init(ioc);
        let data = b"QHELLO\n|TIMEOUT|HELLO\n".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        let (go, wait) = channel();
        *ioc.go.lock().unwrap() = Some(wait);
        go_on(ioc);
        wait_until("the read", || ioc.go.lock().unwrap().is_none());
        held(ioc, || ioc.driver(|port| too_much(port, "x", "x\n")));
        go.send(()).unwrap();
        shows_all(ioc, 2, &["1", "LOST"]).await;
        polls(ioc);
        piece(ioc, "4\n");
        shows_all(ioc, 4, &["4"]).await;
    });
}

/// `REC` with `Terminator`, or with a port that ends its lines itself.
fn with_lines(ends: Ends, protocol: &str, go: impl AsyncFnOnce(&Ioc)) {
    with_lines_and(ends, CYCLE, protocol, go);
}

fn with_lines_and(ends: Ends, records: &str, protocol: &str, go: impl AsyncFnOnce(&Ioc)) {
    let of_port = matches!(ends, Ends::OfPort);
    test_block_on(async {
        let ioc = ioc(&ends.settings(protocol), records, true, |_| {}).await;
        ioc.driver(Ioc::port_idle);
        let eos = if of_port { b"\n".into() } else { Vec::new() };
        asks(&ioc, [RequestOp::SetInputEos { eos }]);
        go(&ioc).await;
    });
}

#[derive(Clone, Copy)]
enum Ends {
    OfProtocol,
    OfPort,
}

impl Ends {
    fn settings(self, protocol: &str) -> String {
        match self {
            Ends::OfProtocol => with_settings(protocol),
            Ends::OfPort => format!("OutTerminator = LF; {TIMES} {protocol}"),
        }
    }
}

macro_rules! both_ends {
    ($($name:ident)*) => { $(mod $name {
        #[test]
        fn of_the_protocol() {
            if crate::common::ran_in_own_process() {
                return;
            }
            super::$name(super::Ends::OfProtocol);
        }
        #[test]
        fn of_the_port() {
            if crate::common::ran_in_own_process() {
                return;
            }
            super::$name(super::Ends::OfPort);
        }
    })* };
}

both_ends! {
    a_greeting_during_a_run_with_a_line_left
    a_greeting_behind_a_run_with_a_line_left
    a_greeting_with_no_line_left
    a_greeting_after_a_run_with_a_line_left
    a_greeting_before_a_run_reads_the_line_left
    lines_in_two_pieces_before_the_output_of_the_init
    lines_of_two_connections
    lines_around_the_output_of_the_init
    a_line_during_an_init_and_a_reconnect
    a_loss_during_an_init_that_reads
    old_lines_in_two_pieces_before_a_greeting
    an_open_line_alone_before_a_greeting
    an_open_line_before_a_line_during_the_init
    an_open_line_before_a_line_during_an_init_without_an_output
    an_open_line_before_a_loss
    an_open_line_before_two_reconnects
    a_line_before_the_open_one_at_an_output
    an_open_line_before_a_poll_that_brings_nothing
    a_line_behind_the_open_one_of_the_old_connection
    two_lines_behind_the_open_one_of_the_old_connection
}

const GREETED: &str = "@init { in \"HELLO\"; out \"S\"; }";

/// `run` with [`GREETED`].
fn greeted(ends: Ends, run: &str, go: impl AsyncFnOnce(&Ioc)) {
    hears(ends, run, GREETED, async |ioc, reload| {
        reload.output();
        go(ioc).await;
    });
}

/// `run` with an `init` that hears the device first.
fn hears(ends: Ends, run: &str, init: &str, go: impl AsyncFnOnce(&Ioc, Reload)) {
    let first = format!("p {{ {run} @init {{ out \"QHELLO\"; }} }}");
    with_lines_and(ends, &[CYCLE, SEEN].concat(), &first, async |ioc| {
        let protocol = ends.settings(&format!("p {{ {run} {init} }}"));
        go(ioc, ioc.reload("REC", &protocol, "")).await;
    });
}

/// An event that comes before the output in front of the wait is none.
fn waits_for_the_event(ioc: &Ioc) {
    // not the wait that ends by an event under way
    drop(LowBand::all(1));
    wait_until("the event's wait", || {
        ioc.report("REC", "active command=event ")
    });
}

fn at_the_event(ioc: &Ioc) {
    wait_until("the event", || ioc.report("REC", "active command=event "));
}

/// The run at its event has read `value`, and ends as cycle `n`.
async fn ends_with(ioc: &Ioc, value: &str, n: &str) {
    ioc.until("REC", value).await;
    at_the_event(ioc);
    go_on(ioc);
    ioc.until("N", n).await;
}

/// The run has shown "1", waits for its event and has "2" left when `new`
/// comes with a new connection.
fn a_greeting(ends: Ends, new: impl FnOnce(&Ioc)) {
    let run = "in \"%s\"; event(4) 100000;";
    greeted(ends, run, async |ioc| {
        listens(ioc);
        piece(ioc, "1\n2\n");
        at_the_event(ioc);
        ioc.driver(reconnect);
        new(ioc);
        go_on(ioc);
        sent(ioc, "QHELLO S S");
        at_the_event(ioc);
        go_on(ioc);
        shows(ioc, "2", "2").await;
        polls(ioc);
        piece(ioc, "3\n");
        at_the_event(ioc);
        go_on(ioc);
        shows(ioc, "3", "3").await;
    });
}

fn a_greeting_during_a_run_with_a_line_left(ends: Ends) {
    a_greeting(ends, |ioc| piece(ioc, "HELLO\n"));
}

fn a_greeting_behind_a_run_with_a_line_left(ends: Ends) {
    a_greeting(ends, |_| in_the_cycle(|port| comes(port, "HELLO\n")));
}

fn a_greeting_with_no_line_left(ends: Ends) {
    let run = "in \"%s\"; event(4) 100000;";
    greeted(ends, run, async |ioc| {
        listens(ioc);
        piece(ioc, "1\n");
        at_the_event(ioc);
        ioc.driver(reconnect);
        piece(ioc, "HELLO\n");
        piece(ioc, "2\n");
        go_on(ioc);
        sent(ioc, "QHELLO S S");
        at_the_event(ioc);
        go_on(ioc);
        shows(ioc, "2", "2").await;
    });
}

/// The device's queue has the greeting for the `@init`'s own read.
fn device_greets(ioc: &Ioc) {
    greets(&ioc.port);
}

fn greets(port: &PortHandle) {
    let data = b"QHELLO\n".to_vec();
    let greeting = RequestOp::OctetWrite { data };
    port.submit_blocking(greeting, AsynUser::new(0)).unwrap();
}

fn a_greeting_after_a_run_with_a_line_left(ends: Ends) {
    let run = "in \"%s\"; event(4) 100000;";
    greeted(ends, run, async |ioc| {
        listens(ioc);
        piece(ioc, "1\n2\n");
        at_the_event(ioc);
        device_greets(ioc);
        ioc.driver(reconnect);
        go_on(ioc);
        sent(ioc, "QHELLO S QHELLO S");
        at_the_event(ioc);
        go_on(ioc);
        shows(ioc, "2", "2").await;
    });
}

fn a_greeting_before_a_run_reads_the_line_left(ends: Ends) {
    let run = "event(4) 100000; in \"%s\";";
    greeted(ends, run, async |ioc| {
        ioc.db_put("REC", "SCAN", "I/O Intr");
        at_the_event(ioc);
        go_on(ioc);
        polls(ioc);
        piece(ioc, "1\n2\n");
        shows(ioc, "1", "1").await;
        at_the_event(ioc);
        device_greets(ioc);
        ioc.driver(reconnect);
        sent(ioc, "QHELLO S QHELLO S");
        at_the_event(ioc);
        go_on(ioc);
        shows(ioc, "2", "2").await;
    });
}

/// A line that comes around the `@init`'s output is one line.
fn lines_in_two_pieces_before_the_output_of_the_init(ends: Ends) {
    let init = "@init { in \"HELLO\"; event(4) 100000; out \"S\"; }";
    hears(
        ends,
        "ReadTimeout = 100000; in \"%s\";",
        init,
        async |ioc, reload| {
            at_the_event(ioc);
            go_on(ioc);
            reload.output();
            sent(ioc, "QHELLO S");
            listens(ioc);
            keeps_and(ioc, "1\n2\n", |port| comes(port, "HELLO\n"));
            at_the_event(ioc);
            piece(ioc, "3\n");
            piece(ioc, "4\n5");
            go_on(ioc);
            sent(ioc, "QHELLO S S");
            polls(ioc);
            piece(ioc, "6\n");
            shows_last(ioc, "56", "5").await;
        },
    );
}

/// An `in` that takes whatever comes has no line of two connections at once.
fn lines_of_two_connections(ends: Ends) {
    let run = "p { in \"%39c\"; event(4) 100000; }";
    with_lines(ends, run, async |ioc| {
        ioc.db_put("REC", "SCAN", "I/O Intr");
        polls(ioc);
        piece(ioc, "0\n");
        at_the_event(ioc);
        piece(ioc, "1\n2");
        ioc.driver(reconnect);
        piece(ioc, "3\n");
        shows_all(ioc, 1, &["0", "1", "3"]).await;
    });
}

/// The run has read "0" and is at its event.
fn behind_a_line(ends: Ends, init: &str, go: impl AsyncFnOnce(&Ioc)) {
    behind_the_first(ends, "in \"%s\"; event(4) 100000;", init, go);
}

fn behind_the_first(ends: Ends, run: &str, init: &str, go: impl AsyncFnOnce(&Ioc)) {
    hears(ends, run, init, async |ioc, reload| {
        // behind `F` it comes by itself
        for _ in init.matches("event").skip(init.matches("\"F\"").count()) {
            waits_for_the_event(ioc);
            go_on(ioc);
        }
        reload.output();
        listens(ioc);
        piece(ioc, "0\n");
        at_the_event(ioc);
        go(ioc).await;
    });
}

fn pieces(ioc: &Ioc, texts: &[&'static str]) {
    for text in texts {
        piece(ioc, text);
    }
}

fn loses(ioc: &Ioc) {
    held(ioc, || ioc.driver(|port| too_much(port, "x", "x\n")));
}

/// Cycle `n` and those behind it; "LOST" is one that a loss of input ends.
async fn shows_all(ioc: &Ioc, n: usize, values: &[&str]) {
    let mut before = "";
    for (i, value) in values.iter().enumerate() {
        if *value != "LOST" {
            wait_until(value, || {
                let now = &*ioc.get("REC");
                let other = if before.is_empty() {
                    !now.is_empty() && values.contains(&now)
                } else {
                    now != before
                };
                if now != *value && other {
                    ioc.has_skipped(value);
                }
                now == *value
            });
            before = value;
            at_the_event(ioc);
            go_on(ioc);
        }
        // the cycle of a loss waits for no event
        if values.get(i + 1) != Some(&"LOST") {
            let n = n + i;
            let cycles = || ioc.get("N").parse::<usize>().unwrap();
            wait_until("the cycle", || cycles() >= n);
            assert_eq!(cycles(), n, "cycles behind {value}");
            let severity = if *value == "LOST" { "3" } else { "0" };
            assert_eq!(ioc.get("REC.SEVR"), severity, "cycle {n}");
        }
    }
}

/// `old` comes before the connection ends, `new` by the next one.
fn old_and_new(
    ends: Ends,
    init: &str,
    old: &[&'static str],
    new: &[&'static str],
    values: &[&str],
) {
    behind_a_line(ends, init, async |ioc| {
        pieces(ioc, old);
        ioc.driver(reconnect);
        pieces(ioc, new);
        shows_all(ioc, 1, values).await;
    });
}

fn old_lines_in_two_pieces_before_a_greeting(ends: Ends) {
    old_and_new(
        ends,
        GREETED,
        &["1\n", "2\n"],
        &["HELLO\n"],
        &["0", "1", "2"],
    );
}

fn an_open_line_alone_before_a_greeting(ends: Ends) {
    old_and_new(ends, GREETED, &["1"], &["HELLO\n", "2\n"], &["0", "2"]);
}

fn an_open_line_before_a_line_during(ends: Ends, init: &str) {
    behind_a_line(ends, init, async |ioc| {
        piece(ioc, "1\n2");
        device_greets(ioc);
        ioc.driver(reconnect);
        ends_with(ioc, "0", "1").await;
        at_the_init(ioc);
        piece(ioc, "3\n");
        go_on(ioc);
        shows_all(ioc, 2, &["1", "3"]).await;
    });
}

/// Its `in` has read the greeting.
fn at_the_init(ioc: &Ioc) {
    at_the_event(ioc);
    assert!(ioc.report("REC", "InitRun"));
}

fn an_open_line_before_a_line_during_the_init(ends: Ends) {
    let init = "@init { in \"HELLO\"; event(4) 100000; out \"S\"; }";
    an_open_line_before_a_line_during(ends, init);
}

fn an_open_line_before_a_line_during_an_init_without_an_output(ends: Ends) {
    let init = "@init { in \"HELLO\"; event(4) 100000; }";
    an_open_line_before_a_line_during(ends, init);
}

/// Nor is the port's terminator a part of the line before the open one.
fn a_line_before_the_open_one_at_an_output(ends: Ends) {
    let run = "ReadTimeout = 100000; in \"%39c\"; event(4) 100000;";
    let init = "@init { in \"HELLO\"; event(4) 100000; out \"S\"; }";
    behind_the_first(ends, run, init, async |ioc| {
        device_greets(ioc);
        ioc.driver(reconnect);
        go_on(ioc);
        ioc.until("N", "1").await;
        at_the_init(ioc);
        piece(ioc, "3\n5");
        go_on(ioc);
        sent(ioc, "QHELLO S QHELLO S");
        piece(ioc, "6\n");
        let values: &[_] = match ends {
            Ends::OfProtocol => &["3", "56"],
            Ends::OfPort => &["3\n56"],
        };
        shows_all(ioc, 2, values).await;
    });
}

fn an_open_line_before_two_reconnects(ends: Ends) {
    behind_a_line(ends, "", async |ioc| {
        piece(ioc, "1\n2");
        ioc.driver(reconnect);
        ioc.driver(reconnect);
        piece(ioc, "3\n");
        shows_all(ioc, 1, &["0", "1", "3"]).await;
    });
}

fn an_open_line_before_a_loss(ends: Ends) {
    let init = "@init { out \"S\"; }";
    behind_a_line(ends, init, async |ioc| {
        piece(ioc, "1\n2");
        ioc.driver(reconnect);
        loses(ioc);
        shows_all(ioc, 1, &["0", "1", "LOST"]).await;
        polls(ioc);
        piece(ioc, "3\n");
        shows_all(ioc, 4, &["3"]).await;
    });
}

fn an_open_line_before_a_poll_that_brings_nothing(ends: Ends) {
    let values: &[_] = match ends {
        Ends::OfProtocol => &["0", "1"],
        Ends::OfPort => &["0", "1", "2"],
    };
    old_and_new(ends, "", &["1\n2"], &[""], values);
}

/// A connection that has lost input ends as the record shows "1", and `new`
/// comes by the next. (With the port's terminator what is kept of a line that
/// long leaves no room.)
fn behind_a_loss(init: &str, new: fn(&Ioc), go: impl AsyncFnOnce(&Ioc)) {
    behind_a_line(Ends::OfProtocol, init, async |ioc| {
        piece(ioc, "1\n");
        loses(ioc);
        ends_with(ioc, "0", "1").await;
        ioc.until("REC", "1").await;
        at_the_event(ioc);
        ioc.driver(reconnect);
        new(ioc);
        go_on(ioc);
        go(ioc).await;
        polls(ioc);
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
    });
}

#[test]
fn a_loss_before_a_greeting() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let new = |ioc: &Ioc| piece(ioc, "HELLO\n");
    behind_a_loss(GREETED, new, async |ioc| {
        sent(ioc, "QHELLO S S");
        shows_all(ioc, 3, &["LOST"]).await;
    });
}

#[test]
fn a_loss_before_a_line_during_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "@init { in \"HELLO\"; event(4) 100000; out \"S\"; }";
    let new = |ioc: &Ioc| piece(ioc, "HELLO\n");
    behind_a_loss(init, new, async |ioc| {
        ioc.until("N", "2").await;
        at_the_init(ioc);
        piece(ioc, "3\n");
        go_on(ioc);
        sent(ioc, "QHELLO S S");
        shows_all(ioc, 3, &["LOST", "3"]).await;
    });
}

/// The new one's fails its `@init`, and the other is the record's.
#[test]
fn a_loss_by_each_connection() {
    if crate::common::ran_in_own_process() {
        return;
    }
    behind_a_line(Ends::OfProtocol, GREETED, async |ioc| {
        piece(ioc, "1\n");
        held(ioc, || {
            ioc.driver(|port| {
                too_much(port, "x", "x\n");
                reconnect(port);
                comes(port, "2\n");
            })
        });
        shows_all(ioc, 1, &["0", "LOST", "1", "LOST"]).await;
        polls(ioc);
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
    });
}

/// What is kept leaves no room for a line of the new connection.
#[test]
fn an_open_line_before_a_line_there_is_no_room_for() {
    if crate::common::ran_in_own_process() {
        return;
    }
    behind_a_line(Ends::OfPort, "", async |ioc| {
        let zeros = "0".repeat(1 << 20);
        let text = format!("1\n{zeros}\n2");
        ioc.driver(move |port| comes(port, &text));
        ioc.driver(reconnect);
        piece(ioc, "3\n");
        shows_all(ioc, 1, &["0", "1", &zeros[..39], "LOST"]).await;
        polls(ioc);
        piece(ioc, "5\n");
        shows_all(ioc, 5, &["5"]).await;
    });
}

/// A pause ends the line, as ever where a pause ends lines.
#[test]
fn a_pause_behind_a_line_the_init_refuses() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let run = "ReadTimeout = 100; in \"%s\"; event(4) 100000;";
    let init = "@init { event(4) 100000; in \"HELLO\"; out \"S\"; }";
    behind_the_first(Ends::OfPort, run, init, async |ioc| {
        let data = b"QTIMEOUT|HELLO\n".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        ioc.driver(reconnect);
        let begun = Instant::now();
        piece(ioc, "3");
        go_on(ioc);
        ioc.until("N", "1").await;
        at_the_init(ioc);
        pieces(ioc, &["4", "5"]);
        in_the_pause(begun, Duration::from_millis(100));
        go_on(ioc);
        sent(ioc, "QHELLO S QTIMEOUT|HELLO S");
        polls(ioc);
        piece(ioc, "6\n");
        shows_all(ioc, 2, &["345", "6"]).await;
    });
}

/// The record has read all of the old connection, and the new one's lines are
/// joined as ever.
fn a_line_behind_the_open_one_of_the_old_connection(ends: Ends) {
    behind_a_line(ends, "", async |ioc| {
        piece(ioc, "1\n");
        ioc.driver(reconnect);
        shows_all(ioc, 1, &["0", "1"]).await;
        pieces(ioc, &["2\n3", "4\n"]);
        shows_all(ioc, 3, &["2", "34"]).await;
        piece(ioc, "5\n");
        shows_all(ioc, 5, &["5"]).await;
    });
}

fn two_lines_behind_the_open_one_of_the_old_connection(ends: Ends) {
    behind_a_line(ends, "", async |ioc| {
        piece(ioc, "1\n2");
        ioc.driver(reconnect);
        let read: &[_] = match ends {
            Ends::OfProtocol => &["0", "1"],
            Ends::OfPort => &["0", "1", "2"],
        };
        shows_all(ioc, 1, read).await;
        piece(ioc, "3\n4\n");
        at_the_event(ioc);
        pieces(ioc, &["5\n", "6\n"]);
        shows_all(ioc, read.len() + 1, &["3", "4", "5", "6"]).await;
    });
}

/// The port ends the lines, so the last one is an input as it stands, unless
/// more comes for it.
#[test]
fn a_line_left_open_during_a_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let run = "p { in \"%s\"; event(4) 100000; @init { out \"I\"; } }";
    with_lines(Ends::OfPort, run, async |ioc| {
        listens(ioc);
        piece(ioc, "1\n");
        at_the_event(ioc);
        piece(ioc, "2\n3");
        ioc.driver(reconnect);
        shows_all(ioc, 1, &["1", "2", "3"]).await;
        sent(ioc, "I I");
    });
}

#[test]
fn a_line_left_open_during_a_run_and_a_new_one() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let run = "p { ReadTimeout = 2000; in \"%s\"; event(4) 100000; @init { out \"I\"; } }";
    with_lines(Ends::OfPort, run, async |ioc| {
        listens(ioc);
        piece(ioc, "1\n");
        at_the_event(ioc);
        piece(ioc, "2\n3");
        ioc.driver(reconnect);
        in_the_cycle(|port| comes(port, "4\n5"));
        shows_all(ioc, 1, &["1", "2"]).await;
        piece(ioc, "\n");
        shows_all(ioc, 3, &["4", "5"]).await;
        sent(ioc, "I I");
    });
}

/// The new connection ends the read of the `in` that waits for the end of "3".
#[test]
fn a_greeting_behind_lines_the_in_waits_with() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let run = "in \"%s\"; event(4) 100000;";
    greeted(Ends::OfPort, run, async |ioc| {
        listens(ioc);
        piece(ioc, "1\n2\n3");
        ioc.driver(reconnect);
        at_the_event(ioc);
        piece(ioc, "HELLO\n");
        ends_with(ioc, "1", "1").await;
        sent(ioc, "QHELLO S S");
        shows_all(ioc, 2, &["2", "3"]).await;
    });
}

#[test]
fn an_init_that_fails_loses_no_line() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%s\"; @init { out \"F\"; event(4) 500; } }";
    with_ioc(CYCLE, protocol, async |ioc| {
        listens(ioc);
        keeps(ioc, "1\n2\n");
        sent(ioc, "F F");
        ioc.until("REC", "2").await;
        ioc.until("REC.SEVR", "0").await;
        polls(ioc);
    });
}

#[test]
fn lines_of_a_disabled_record_hold_no_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%s\"; @init { out \"I\"; } }";
    with_ioc(CYCLE, protocol, async |ioc| {
        listens(ioc);
        ioc.db_put("REC", "DISA", "1");
        keeps(ioc, "1\n2\n");
        sent(ioc, "I I");
        polls(ioc);
        ioc.db_put("REC", "DISA", "0");
        piece(ioc, "4\n");
        shows(ioc, "4", "3").await;
    });
}

/// The time of the `@init` is not that of a record that does not keep up.
#[test]
fn lines_before_an_init_that_takes_long() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = Ends::OfPort.settings("p { in \"%s\"; @init { out \"I\"; wait 1500; } }");
    let init = Duration::from_millis(1500);
    test_block_on(async {
        let ioc = ioc(&protocol, &format!("{IO_INTR} {SEEN}"), true, |_| {}).await;
        polls(&ioc);
        ioc.driver(Ioc::port_idle);
        asks(&ioc, [RequestOp::SetInputEos { eos: b"\n".into() }]);
        let scenes = shows_each(&ioc, 4, init, || keeps(&ioc, "1\n2\n3\n4\n")).await;
        sent(&ioc, &format!("I{}", " I".repeat(scenes)));
    });
}

/// Each piece is half of what is kept at most: the last two of five are lost.
/// Lines that wait for a second may be skipped: the scene is made again then.
#[test]
fn a_new_connection_makes_no_room_for_more() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = Ends::OfPort.settings("p { in \"%s%*s\"; @init { out \"I\"; } }");
    test_block_on(async {
        let ioc = ioc(&protocol, &format!("{IO_INTR}{LINES}"), true, |_| {}).await;
        polls(&ioc);
        ioc.driver(Ioc::port_idle);
        asks(&ioc, [RequestOp::SetInputEos { eos: b"\n".into() }]);
        let lines = format!("1 {}\n", "x".repeat(200_000)).repeat(2);
        let lines_shown = || ioc.get("LINES").parse::<u32>().unwrap();
        let end = deadline_from_now(FACT_BUDGET);
        loop {
            let before = lines_shown() + 1;
            piece(&ioc, "0 x\n");
            ioc.until("LINES", &before.to_string()).await;
            polls(&ioc);
            let begun = Instant::now();
            let band = LowBand::all(1);
            for _ in 0..5 {
                let lines = lines.clone();
                ioc.driver(move |port| comes(port, &lines));
                ioc.driver(reconnect);
            }
            drop(band);
            ioc.until("REC.SEVR", "3").await;
            // not-a-wait: the age from which a line may be skipped
            let late = begun.elapsed() >= Duration::from_secs(1);
            polls(&ioc);
            piece(&ioc, "2 x\n");
            ioc.until("REC", "2").await;
            ioc.until("REC.SEVR", "0").await;
            drop(LowBand::all(1));
            let skipped = late && lines_shown() < before + 7 && Instant::now() < end;
            if !skipped {
                assert_eq!(lines_shown(), before + 7);
                return;
            }
        }
    });
}

#[test]
fn lines_that_match_nothing_hold_no_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"V%s\"; @init { out \"I\"; } }";
    with_ioc(CYCLE, protocol, async |ioc| {
        listens(ioc);
        keeps(ioc, "x\ny\n");
        sent(ioc, "I I");
        polls(ioc);
        piece(ioc, "V4\n");
        shows(ioc, "4", "1").await;
    });
}

/// The line the old connection left open is none.
#[test]
fn a_line_left_open_before_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(
        CYCLE,
        "p { in \"%s\"; @init { out \"I\"; } }",
        async |ioc| {
            listens(ioc);
            keeps_and(ioc, "1\n2\n3", |port| comes(port, "4\n"));
            shows(ioc, "4", "3").await;
            sent(ioc, "I I");
        },
    );
}

#[test]
fn lines_of_a_record_that_leaves_io_intr() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = format!("p {{ in \"%s\"; {WAITS} }}");
    with_ioc(IO_INTR, &protocol, async |ioc| {
        keeps(ioc, "1\n2\n");
        sent(ioc, "F F");
        shows(ioc, "1", "1").await;
        ioc.db_put("REC", "SCAN", "Passive");
        sent(ioc, "F F F");
        ioc.db_put("REC", "SCAN", "I/O Intr");
        go_on(ioc);
        polls(ioc);
        ioc.db_put("N", "VAL", "0");
        piece(ioc, "4\n");
        ioc.until("REC", "4").await;
        ioc.until("N", "1").await;
    });
}

/// The `@init` starts again behind the change, and sends nothing.
#[test]
fn lines_before_a_silent_init_of_a_record_that_leaves_io_intr() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = format!("p {{ in \"%s\"; {WAITS} }}");
    with_ioc(CYCLE, &protocol, async |ioc| {
        let waits = || wait_until("the event", || ioc.report("REC", "active command=event "));
        let protocol = "p { in \"%s\"; @init { event(4) 100000; } }";
        let reload = ioc.reload("REC", &with_settings(protocol), "");
        waits();
        go_on(ioc);
        reload.output();
        listens(ioc);
        keeps(ioc, "1\n2\n");
        shows(ioc, "1", "1").await;
        waits();
        ioc.db_put("REC", "SCAN", "Passive");
        waits();
        ioc.db_put("REC", "SCAN", "I/O Intr");
        go_on(ioc);
        polls(ioc);
        piece(ioc, "4\n");
        shows(ioc, "4", "2").await;
    });
}

/// It has no run that would take what is kept from before.
#[test]
fn what_a_passive_record_has_left_is_no_value_behind_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "Terminator = LF; \
        p { in \"%s\"; @init { out \"Q1\\n2\"; in \"%*d\"; } }";
    NO_EOS.store(true, Ordering::Relaxed);
    test_block_on(async {
        let ioc = ioc(protocol, PASSIVE, true, |_| {}).await;
        let cycle = async |n: &str| {
            ioc.put("REC", "PROC", "1");
            ioc.until("N", n).await;
            ioc.until("REC.PACT", "0").await;
            ioc.get("REC.SEVR")
        };
        ioc.driver(reconnect);
        wait_until("the @init", || ioc.writes.lock().unwrap().len() == 2);
        assert_eq!(cycle("1").await, "0");
        assert_eq!(ioc.get("REC"), "2");
        let data = b"Q5\n".to_vec();
        asks(&ioc, [RequestOp::OctetWrite { data }]);
        assert_eq!(cycle("2").await, "0");
        assert_eq!(ioc.get("REC"), "5");
    });
}

/// Its output would drop them, so they do not go ahead of the `@init`.
#[test]
fn lines_before_the_init_of_a_run_that_sends() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = format!("p {{ out \"S\"; in \"%s\"; {WAITS} }}");
    with_ioc(IO_INTR, &protocol, async |ioc| {
        sent(ioc, "F S");
        polls(ioc);
        held(ioc, || {
            piece(ioc, "1\n2\n");
            ioc.driver(reconnect);
        });
        ioc.until("N", "1").await;
        sent(ioc, "F S F");
        go_on(ioc);
        sent(ioc, "F S F S");
    });
}

/// `SCAN` becomes I/O Intr while the `@init` has input left: at a terminator of
/// three bytes the port reads on.
#[test]
fn a_poll_behind_an_init_with_input_left() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "@init { out \"P1;;;2;;;\"; in \"%*d\"; event(4) 100000; }";
    with_ioc(PASSIVE, "p { in \"%s\"; }", async |ioc| {
        let protocol = with_settings(&format!(
            "InTerminator = \";;;\"; OutTerminator = \"\"; p {{ in \"%s\"; {init} }}"
        ));
        let reload = ioc.reload("REC", &protocol, "active command=event ");
        go_on(ioc);
        reload.output();
        ioc.driver(reconnect);
        wait_until("the event", || ioc.report("REC", "active command=event "));
        ioc.db_put("REC", "SCAN", "I/O Intr");
        assert!(!ioc.report("REC", "AsyncMode"));
        go_on(ioc);
        polls(ioc);
    });
}

/// The reload's `@init` has the bus only for the new connection.
#[test]
fn a_reconnect_while_an_init_waits_for_the_bus() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"G\"; @init { out \"I\"; } }";
    with_ioc(PASSIVE, protocol, async |ioc| {
        sent(ioc, "I");
        let (go, wait) = channel();
        *ioc.go.lock().unwrap() = Some(wait);
        let port = ioc.port.clone();
        let reconnects = std::thread::spawn(move || port.write_int32_blocking(0, 0, 6));
        wait_until("the port busy", || ioc.go.lock().unwrap().is_none());
        let reload = ioc.reload("REC", &with_settings(protocol), "LockPending");
        drop(go);
        reconnects.join().unwrap().unwrap();
        reload.output();
        ioc.put("REC", "PROC", "1");
        ioc.until("N", "1").await;
        sent(ioc, "I I G");
    });
}

#[test]
fn a_reconnect_during_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = format!("p {{ out \"S\"; in \"%s\"; {WAITS} }}");
    with_ioc(IO_INTR, &protocol, async |ioc| {
        sent(ioc, "F S");
        ioc.driver(reconnect);
        sent(ioc, "F S F");
        ioc.driver(reconnect);
        sent(ioc, "F S F F");
        go_on(ioc);
        sent(ioc, "F S F F S");
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
    });
}

#[test]
fn two_reconnects_before_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"S\"; in \"%s\"; @init { out \"I\"; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "I S");
        held(ioc, || {
            ioc.driver(reconnect);
            ioc.driver(reconnect);
        });
        sent(ioc, "I S I S");
        piece(ioc, "5\n");
        sent(ioc, "I S I S S");
        ioc.until("N", "1").await;
    });
}

/// A record behind the `@init` of a connection that is lost shows it once, and
/// the next connection has its own.
#[test]
fn a_loss_during_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = format!("p {{ out \"P5\"; in \"%s\"; {WAITS} }}");
    with_ioc(PASSIVE, &protocol, async |ioc| {
        no_auto_connect(ioc);
        ioc.driver(reconnect);
        sent(ioc, "F F");
        ioc.put("REC", "PROC", "1");
        assert_eq!(ioc.get("REC.PACT"), "1");
        asks(ioc, [RequestOp::Disconnect]);
        ioc.until("N", "1").await;
        ioc.until("REC.PACT", "0").await;
        assert_eq!((&*ioc.get("REC.SEVR"), &*ioc.get("REC.STAT")), ("3", "9"));
        asks(ioc, [RequestOp::Connect]);
        sent(ioc, "F F F");
        assert_eq!(ioc.get("N"), "1");
        ioc.put("REC", "PROC", "1");
        go_on(ioc);
        ioc.until("REC", "5").await;
        ioc.until("N", "2").await;
        ioc.until("REC.SEVR", "0").await;
        sent(ioc, "F F F P5");
    });
}

/// A scanned run ends first, and not as good: the `@init` behind it undoes what
/// it sent. That of a connection lost before the end keeps nothing waiting.
fn a_reconnect_during_a_scanned_run(lost: bool) {
    let protocol = "p { out \"G\"; event(4) 100000; out \"E\"; @init { out \"I\"; } }";
    with_ioc(PASSIVE, protocol, async |ioc| {
        no_auto_connect(ioc);
        let debug = Debug::on();
        stream_rs::error::set_stream_debug(2);
        ioc.put("REC", "PROC", "1");
        sent(ioc, "I G");
        ioc.driver(reconnect);
        if lost {
            asks(ioc, [RequestOp::Disconnect]);
        }
        sent(ioc, "I G");
        go_on(ioc);
        ioc.until("N", "1").await;
        if lost {
            assert_eq!(ioc.get("REC.SEVR"), "3");
            ioc.put("REC", "PROC", "1");
            ioc.until("N", "2").await;
            assert_eq!(debug.count("startMode=StartInit"), 0);
            asks(ioc, [RequestOp::Connect]);
            sent(ioc, "I G I");
        } else {
            assert_eq!((&*ioc.get("REC.SEVR"), &*ioc.get("REC.STAT")), ("3", "9"));
            sent(ioc, "I G E I");
            ioc.put("REC", "PROC", "1");
            sent(ioc, "I G E I G");
            go_on(ioc);
            ioc.until("N", "2").await;
            assert_eq!(ioc.get("REC.SEVR"), "0");
        }
    });
}

#[test]
fn a_reconnect_during_a_scanned_run_that_goes_on() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_reconnect_during_a_scanned_run(false);
}

#[test]
fn a_reconnect_and_a_loss_during_a_scanned_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_reconnect_during_a_scanned_run(true);
}

/// A new value put during an `@init` that ends in `init` is sent once, ahead
/// of an `@init` that reads into the record and behind any other.
fn a_new_value(init: &str, reply: &str, order: &str, value: &str) {
    let protocol = format!(
        "p {{ out \"S%d\"; {reply} @init {{ out \"F\"; event(4) 100000; out \"P7\"; {init} }} }}"
    );
    with_ioc(OUTPUT, &protocol, async |ioc| {
        sent(ioc, "F P7");
        ioc.driver(reconnect);
        sent(ioc, "F P7 F");
        ioc.db_put("REC", "VAL", "9");
        ioc.put("REC", "PROC", "1");
        if order.starts_with("S9") {
            sent(ioc, "F P7 F S9 F");
            ioc.until("N", "1").await;
            let sevr = if reply.is_empty() { "0" } else { "3" };
            ioc.until("REC.SEVR", sevr).await;
        }
        go_on(ioc);
        sent(ioc, &format!("F P7 F {order}"));
        ioc.until("N", "1").await;
        ioc.until("REC.PACT", "0").await;
        ioc.until("REC", value).await;
        assert_eq!(wire(ioc), format!("F P7 F {order} "));
    });
}

#[test]
fn a_new_value_and_an_init_that_reads_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_new_value("in \"%d\";", "", "S9 F P7", "7");
}

#[test]
fn a_new_value_and_an_init_that_reads_its_field() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_new_value("in \"%(VAL)d\";", "", "S9 F P7", "7");
}

#[test]
fn a_new_value_whose_run_fails() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_new_value("in \"%d\";", "in \"OK\";", "S9 F P7", "7");
}

#[test]
fn a_new_value_and_an_init_that_skips_its_reply() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_new_value("in \"%*d\";", "", "P7 S9", "9");
}

#[test]
fn a_new_value_and_an_init_that_reads_another_record() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_new_value("in \"%(T)f\";", "", "P7 S9", "9");
}

/// A connection the `@init` itself makes owes nothing.
#[test]
fn an_init_that_reconnects() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "@init { out \"I\"; disconnect; connect 100000; out \"J\"; }";
    with_ioc(
        IO_INTR,
        &format!("p {{ in \"%s\"; {init} }}"),
        async |ioc| {
            sent(ioc, "I J");
            ioc.driver(reconnect);
            sent(ioc, "I J I J");
            polls(ioc);
            piece(ioc, "5\n");
            ioc.until("REC", "5").await;
            sent(ioc, "I J I J");
        },
    );
}

/// A run that reconnects before the `@init` was run leaves it owed, and one
/// that leaves the port closed has nothing wait for it.
/// `autoConnect` answers its `disconnect`.
#[test]
fn an_init_that_disconnects() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%s\"; @init { out \"I\"; disconnect; event(8) 100000; out \"J\"; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "I J");
        ioc.driver(reconnect);
        sent(ioc, "I J I J");
        polls(ioc);
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        sent(ioc, "I J I J");
    });
}

#[test]
fn a_run_that_reconnects_before_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let run = "connect 100000; out \"G\"; event(4) 100000; disconnect;";
    let closed = format!("p {{ {run} @init {{ out \"I\"; }} }}");
    with_ioc(PASSIVE, &closed, async |ioc| {
        no_auto_connect(ioc);
        ioc.put("REC", "PROC", "1");
        sent(ioc, "I G");
        ioc.driver(reconnect);
        go_on(ioc);
        ioc.until("N", "1").await;
        ioc.put("REC", "PROC", "1");
        sent(ioc, "I G I G");
        let open = format!("p {{ {run} connect 100000; out \"E\"; @init {{ out \"I\"; }} }}");
        ioc.reload("REC", &with_settings(&open), "").output();
        sent(ioc, "I G I G I");
        ioc.put("REC", "PROC", "1");
        sent(ioc, "I G I G I G");
        ioc.driver(reconnect);
        go_on(ioc);
        sent(ioc, "I G I G I G E I");
    });
}

#[test]
fn an_init_that_fails() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%s\"; @init { out \"F\"; event(4) 100; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "F");
        ioc.driver(reconnect);
        sent(ioc, "F F");
        shows_timeout(ioc, "1").await;
        polls(ioc);
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        ioc.until("REC.SEVR", "0").await;
        ioc.until("N", "2").await;
        sent(ioc, "F F");
    });
}

/// streamReload and `PROC` = 2 run the `@init` the connection is owed.
#[test]
fn an_init_run_for_another_reason() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"G\"; event(4) 100000; @init { out \"I\"; } }";
    with_ioc(PASSIVE, protocol, async |ioc| {
        ioc.put("REC", "PROC", "1");
        sent(ioc, "I G");
        ioc.driver(reconnect);
        ioc.reload("REC", &with_settings(protocol), "").output();
        sent(ioc, "I G I");
        ioc.put("REC", "PROC", "1");
        sent(ioc, "I G I G");
        go_on(ioc);
        ioc.until("REC.PACT", "0").await;
        sent(ioc, "I G I G");
        let waits = format!("p {{ out \"G\"; {WAITS} }}");
        ioc.reload("REC", &with_settings(&waits), "").output();
        ioc.driver(reconnect);
        sent(ioc, "I G I G F F");
        ioc.db_put("N", "VAL", "0");
        ioc.put("REC", "PROC", "2");
        sent(ioc, "I G I G F F F");
        go_on(ioc);
        ioc.until("N", "1").await;
        ioc.until("REC.PACT", "0").await;
        sent(ioc, "I G I G F F F");
    });
}

/// SCAN set aside and back during the `@init`: the connection still owes it.
/// The reload ends the run that waits as well.
#[test]
fn a_reload_with_a_new_value_behind_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = format!("p {{ out \"S%d\"; {WAITS} }}");
    with_ioc(OUTPUT, &protocol, async |ioc| {
        sent(ioc, "F");
        ioc.driver(reconnect);
        sent(ioc, "F F");
        ioc.put("REC", "VAL", "7");
        assert_eq!(ioc.get("REC.PACT"), "1");
        let reload = ioc.reload("REC", &with_settings(&protocol), "");
        sent(ioc, "F F F");
        go_on(ioc);
        reload.output();
        ioc.until("REC.PACT", "0").await;
        ioc.put("REC", "VAL", "8");
        sent(ioc, "F F F S8");
    });
}

#[test]
fn an_init_stopped_by_a_scan_change() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = format!("p {{ out \"S\"; in \"%s\"; {WAITS} }}");
    with_ioc(IO_INTR, &protocol, async |ioc| {
        no_auto_connect(ioc);
        sent(ioc, "F S");
        ioc.driver(reconnect);
        sent(ioc, "F S F");
        ioc.db_put("REC", "SCAN", "Passive");
        ioc.db_put("REC", "SCAN", "I/O Intr");
        sent(ioc, "F S F F");
        go_on(ioc);
        sent(ioc, "F S F F S");
        ioc.driver(reconnect);
        sent(ioc, "F S F F S F");
        // lost while the record is set aside: its process waits for nothing
        let low = LowBand::all(1);
        ioc.db_put("REC", "SCAN", "Passive");
        asks(ioc, [RequestOp::Disconnect]);
        drop(low);
        // the cycle the change asks for, a run of its own
        drop(LowBand::all(1));
        ioc.db_put("N", "VAL", "0");
        ioc.put("REC", "PROC", "1");
        drop(LowBand::all(1));
        assert_eq!((&*ioc.get("N"), &*ioc.get("REC.SEVR")), ("1", "3"));
    });
}

#[test]
fn a_scan_change_back_during_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = format!("p {{ out \"S\"; in \"%s\"; {WAITS} }}");
    with_ioc(IO_INTR, &protocol, async |ioc| {
        no_auto_connect(ioc);
        sent(ioc, "F S");
        ioc.driver(reconnect);
        sent(ioc, "F S F");
        ioc.db_put("REC", "SCAN", "Passive");
        // of the process that shows the end of the run
        sent(ioc, "F S F F");
        ioc.db_put("REC", "SCAN", "I/O Intr");
        go_on(ioc);
        sent(ioc, "F S F F S");
        piece(ioc, "x\n");
        ioc.until("REC", "x").await;
        sent(ioc, "F S F F S S");
    });
}

#[test]
fn a_device_that_comes_after_ioc_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = with_settings("p { out \"G\"; @init { out \"I\"; } }");
        let ioc = ioc(&protocol, PASSIVE, true, |port| {
            for op in [
                RequestOp::SetAutoConnect { yes: false },
                RequestOp::Disconnect,
            ] {
                port.submit_blocking(op, AsynUser::new(0)).unwrap();
            }
        })
        .await;
        assert_eq!(wire(&ioc), "");
        asks(&ioc, [RequestOp::Connect]);
        sent(&ioc, "I");
        ioc.put("REC", "PROC", "1");
        ioc.until("N", "1").await;
        assert_eq!(wire(&ioc), "I G ");
    });
}

/// The record's own value is there for the `@init` behind its run.
#[test]
fn an_init_that_sends_the_value() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"S%d\"; event(4) 100000; @init { out \"I%d\"; } }";
    with_ioc(OUTPUT, protocol, async |ioc| {
        ioc.db_put("REC", "VAL", "9");
        ioc.put("REC", "PROC", "1");
        sent(ioc, "I0 S9");
        ioc.driver(reconnect);
        go_on(ioc);
        sent(ioc, "I0 S9 I9");
    });
}

/// `REC` with `H`, whose run has the bus until [`release`].
fn with_h(protocol: &str, go: impl AsyncFnOnce(&Ioc)) {
    let records = format!(
        "{PASSIVE} record(stringin, \"H\") {{ field(DTYP, \"stream\")
            field(INP, \"@p.proto h DEV 0\") }}"
    );
    let holds = "h { out \"H\"; event(5) 100000; }";
    with_ioc(&records, &format!("{holds} {protocol}"), async |ioc| {
        no_auto_connect(ioc);
        go(ioc).await;
    });
}

fn beside_a_bus_owner(protocol: &str, go: impl AsyncFnOnce(&Ioc)) {
    with_h(protocol, async |ioc| {
        ioc.put("H", "PROC", "1");
        sent(ioc, "I H");
        ioc.driver(reconnect);
        wait_until("the @init", || ioc.report("REC", "LockPending"));
        go(ioc).await;
    });
}

fn release(ioc: &Ioc) {
    ioc.driver(|port| port.interrupts().notify(event(5)));
}

#[test]
fn a_loss_while_the_init_waits_for_the_bus() {
    if crate::common::ran_in_own_process() {
        return;
    }
    beside_a_bus_owner("p { out \"G\"; @init { out \"I\"; } }", async |ioc| {
        asks(ioc, [RequestOp::Disconnect]);
        wait_until("the loss", || !ioc.report("REC", "LockPending"));
        asks(ioc, [RequestOp::Connect]);
        release(ioc);
        sent(ioc, "I H I");
    });
}

/// `REC` listens beside `H`, which has the bus over a reconnect; `w` is what
/// the `@init` sends then.
fn listens_beside_a_bus_owner(w: &str, go: impl AsyncFnOnce(&Ioc)) {
    let protocol = "h { out \"H\"; event(5) 100000; } p { in \"%s\"; @init { out \"%(W)s\"; } }";
    let w_is = "record(stringin, \"W\") { field(VAL, \"I\") }";
    let records = [IO_INTR, H, SEEN, w_is].concat();
    with_lines_and(Ends::OfPort, &records, protocol, async |ioc| {
        polls(ioc);
        ioc.put("W", "VAL", w);
        ioc.put("H", "PROC", "1");
        sent(ioc, "I H");
        ioc.driver(reconnect);
        wait_until("the @init", || ioc.report("REC", "LockPending"));
        go(ioc).await;
    });
}

/// The time behind the `@init` is not the record's: none of the lines is old.
#[test]
fn lines_that_wait_long_behind_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    listens_beside_a_bus_owner("I", async |ioc| {
        for line in ["1\n", "2\n", "3\n"] {
            piece(ioc, line);
        }
        // not-a-wait: longer than input may wait for the record
        std::thread::sleep(Duration::from_millis(1100));
        let begun = Instant::now();
        release(ioc);
        sent(ioc, "I H I");
        ioc.until("SEEN", "3").await;
        // not-a-wait: the age from which a line may be skipped
        let late = begun.elapsed() >= Duration::from_secs(1);
        let cycles = ioc.get("N");
        assert!(cycles == "3" || !late, "{}", crate::common::TOO_LATE);
        assert_eq!(cycles, "3");
    });
}

/// None is lost with the device.
#[test]
fn lines_behind_an_init_whose_write_fails() {
    if crate::common::ran_in_own_process() {
        return;
    }
    listens_beside_a_bus_owner("LOST", async |ioc| {
        piece(ioc, "1\n");
        piece(ioc, "2\n");
        release(ioc);
        sent(ioc, "I H LOST LOST");
        // the loss has its own cycle
        shows_last(ioc, "2", "3").await;
    });
}

/// The `@init` gave the bus back for its `exec` and waits for it once more:
/// the new device has got nothing of it.
#[test]
fn a_loss_while_a_begun_init_waits_for_the_bus() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "@init { out \"A\"; exec \"epicsEnvSet A 1\"; out \"B\"; }";
    with_h(&format!("p {{ out \"G\"; {init} }}"), async |ioc| {
        sent(ioc, "A B");
        let band = LowBand::all(1);
        ioc.driver(reconnect);
        wait_until("the exec", || ioc.report("REC", "active command=exec "));
        ioc.put("H", "PROC", "1");
        sent(ioc, "A B A H");
        drop(band);
        wait_until("the second wait", || ioc.report("REC", "LockPending"));
        held(ioc, || ioc.driver(reconnect));
        release(ioc);
        sent(ioc, "A B A H A B");
    });
}

/// A process behind the `@init` is told that the bus is busy, and the `@init`
/// is still owed.
#[test]
fn a_process_while_the_init_waits_for_the_bus() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { LockTimeout = 500; out \"G\"; @init { out \"I\"; } }";
    beside_a_bus_owner(protocol, async |ioc| {
        for cycle in ["1", "2"] {
            ioc.put("REC", "PROC", "1");
            ioc.until("N", cycle).await;
            ioc.until("REC.PACT", "0").await;
            assert_eq!((&*ioc.get("REC.SEVR"), &*ioc.get("REC.STAT")), ("3", "10"));
        }
        release(ioc);
        sent(ioc, "I H I");
        ioc.put("REC", "PROC", "1");
        ioc.until("N", "3").await;
        assert_eq!(wire(ioc), "I H I G ");
    });
}

/// It waits its LockTimeout once, and its value is not sent ahead of the
/// `@init` when the bus is free soon after.
#[test]
fn a_process_whose_lock_timeout_ends_behind_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { LockTimeout = 500; out \"G\"; @init { out \"I\"; } }";
    beside_a_bus_owner(protocol, async |ioc| {
        let debug = Debug::on();
        stream_rs::error::set_stream_debug(2);
        ioc.put("REC", "PROC", "1");
        ioc.until("N", "1").await;
        assert_eq!((&*ioc.get("REC.SEVR"), &*ioc.get("REC.STAT")), ("3", "10"));
        assert_eq!(debug.count("lockRequest(500)"), 1);
        assert_eq!(debug.count("startMode=StartNormal"), 0);
        release(ioc);
        sent(ioc, "I H I");
    });
}

/// `autoConnect` answers the run's `disconnect` before the `@init` was run.
#[test]
fn a_run_that_disconnects_before_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let run = "out \"G\"; event(4) 100000; disconnect; event(8) 100000; out \"E\";";
    let protocol = format!("p {{ {run} @init {{ out \"I\"; }} }}");
    with_ioc(PASSIVE, &protocol, async |ioc| {
        ioc.put("REC", "PROC", "1");
        sent(ioc, "I G");
        waits_for_the_event(ioc);
        ioc.driver(reconnect);
        go_on(ioc);
        sent(ioc, "I G E I");
    });
}

/// A connection lost before the record could be told of it owes nothing.
#[test]
fn a_connection_that_did_not_last() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { connect 100000; out \"G\"; @init { out \"I\"; } }";
    with_ioc(PASSIVE, protocol, async |ioc| {
        no_auto_connect(ioc);
        sent(ioc, "I");
        held(ioc, || {
            ioc.driver(reconnect);
            ioc.driver(|port| {
                let user = AsynUser::new(0);
                port.submit_blocking(RequestOp::Disconnect, user).unwrap();
            });
        });
        for cycle in ["1", "2"] {
            ioc.put("REC", "PROC", "1");
            ioc.until("N", cycle).await;
        }
        assert_eq!(wire(ioc), "I G G ");
    });
}

/// The record hears of the loss and of the next connection at once.
#[test]
fn a_loss_and_a_reconnect_during_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(
        IO_INTR,
        &format!("p {{ in \"%s\"; {WAITS} }}"),
        async |ioc| {
            sent(ioc, "F");
            ioc.driver(reconnect);
            sent(ioc, "F F");
            held(ioc, || ioc.driver(reconnect));
            sent(ioc, "F F F");
        },
    );
}

/// The record hears of each only after the last: what it starts for the first
/// runs on the last connection already.
#[test]
fn two_reconnects_with_input_between() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%s\"; @init { out \"F\"; event(4) 100000; out \"J\"; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "F J");
        polls(ioc);
        held(ioc, || {
            for text in ["1\n", "2\n"] {
                ioc.driver(reconnect);
                piece(ioc, text);
            }
        });
        sent(ioc, "F J F");
        go_on(ioc);
        sent(ioc, "F J F J");
        polls(ioc);
    });
}

/// The record hears of the loss only with the new connection up: a process that
/// waits for the cut `@init` goes on waiting for the next.
#[test]
fn a_process_behind_a_loss_heard_late() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let times = "LockTimeout = 100000; WriteTimeout = 100000;";
    let protocol = format!("p {{ {times} out \"S\"; in \"%s\"; {WAITS} }}");
    with_ioc(IO_INTR, &protocol, async |ioc| {
        no_auto_connect(ioc);
        sent(ioc, "F S");
        // it still hears a piece that no read of its own has asked for
        ioc.db_put("REC", "SCAN", "Passive");
        sent(ioc, "F S S");
        shows_timeout(ioc, "1").await;
        ioc.until("REC.PACT", "0").await;
        ioc.driver(reconnect);
        sent(ioc, "F S S F");
        ioc.put("REC", "PROC", "1");
        held(ioc, || {
            ioc.driver(|port| {
                let ask = |op| port.submit_blocking(op, AsynUser::new(0)).unwrap();
                ask(RequestOp::Disconnect);
                port.interrupts().notify(octet("1\n"));
                ask(RequestOp::Connect);
            });
        });
        sent(ioc, "F S S F F");
        go_on(ioc);
        sent(ioc, "F S S F F S");
    });
}

/// The device drops the link for what the `@init` sends: it is not reset for
/// ever.
#[test]
fn an_init_that_resets_the_device() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%s\"; @init { out \"DROP\"; event(8) 100000; out \"J\"; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "DROP J DROP J");
        polls(ioc);
        ioc.driver(reconnect);
        sent(ioc, "DROP J DROP J DROP DROP J");
        polls(ioc);
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        sent(ioc, "DROP J DROP J DROP DROP J");
    });
}

/// Nor when the rest of that `@init` always fails.
#[test]
fn an_init_that_resets_the_device_and_fails() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "@init { out \"DROP\"; event(8) 100000; out \"F\"; event(4) 300; }";
    let protocol = format!("p {{ PollPeriod = 50; in \"%s\"; {init} }}");
    with_ioc(IO_INTR, &protocol, async |ioc| {
        sent(ioc, "DROP F DROP F");
        shows_timeout(ioc, "1").await;
        polls_for_seconds(ioc);
        assert_eq!(wire(ioc), "DROP F DROP F ");
        assert_eq!(ioc.get("N"), "1");
        ioc.driver(reconnect);
        sent(ioc, "DROP F DROP F DROP DROP F");
        shows_timeout(ioc, "2").await;
        polls_for_seconds(ioc);
        assert_eq!(wire(ioc), "DROP F DROP F DROP DROP F ");
        assert_eq!(ioc.get("N"), "2");
    });
}

/// 50 ms are between two polls.
fn polls_for_seconds(ioc: &Ioc) {
    polls(ioc);
    let polled = ioc.reads.load(Ordering::Relaxed);
    wait_until("the polls", || {
        ioc.reads.load(Ordering::Relaxed) >= polled + 20
    });
}

/// The thread that is in the init of `REC`, to stop at its next debug line.
static INIT_THREAD: std::sync::Mutex<
    Option<(std::thread::ThreadId, std::sync::mpsc::Receiver<()>)>,
> = std::sync::Mutex::new(None);

/// A debug line's time stamp, taken before the output is locked.
fn stops() -> String {
    let stopped = INIT_THREAD
        .lock()
        .unwrap()
        .take_if(|(thread, _)| *thread == std::thread::current().id());
    if let Some((_, go)) = stopped {
        let _ = go.recv();
    }
    String::new()
}

/// StreamDevice's debug output, which holds the init of `REC` from the end of
/// its own `@init` until the pass is over that a failed later one asks for.
struct HoldsTheInit(Option<Sender<()>>);

impl std::io::Write for HoldsTheInit {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        let line = String::from_utf8_lossy(bytes);
        if line.contains("initRecord REC: waiting for initDone") {
            let (go, waits) = channel();
            self.0 = Some(go);
            *INIT_THREAD.lock().unwrap() = Some((std::thread::current().id(), waits));
            stream_rs::error::set_print_timestamp_function(stops);
        }
        if line.contains("protocolFinishHook(REC, ReplyTimeout)")
            && let Some(go) = self.0.take()
        {
            std::thread::spawn(move || {
                // the first may run before the pass is asked for
                drop(LowBand::all(1));
                drop(LowBand::all(1));
                let _ = go.send(());
            });
        }
        Ok(bytes.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

/// `sends` is what the `@init` of iocInit and that of the new connection send;
/// the second fails while the record is still in its init.
fn the_next_init_fails_in_the_init_of_the_record(init: &str, sends: &str) {
    let protocol = format!(
        "LockTimeout = 100000; WriteTimeout = 100000; ReplyTimeout = 100000; \
         ReadTimeout = 100000; p {{ in \"%s\"; @init {{ {init} }} }}"
    );
    stream_rs::error::set_stream_debug_file(Some(Box::new(HoldsTheInit(None))));
    stream_rs::error::set_stream_debug(1);
    with_ioc(IO_INTR, &protocol, async |ioc| {
        stream_rs::error::set_stream_debug(0);
        sent(ioc, sends);
        shows_timeout(ioc, "1").await;
    });
}

/// The `@init` of a new connection fails while iocInit is still in the init of
/// the record.
#[test]
fn an_init_that_fails_before_iocinit_goes_on() {
    if crate::common::ran_in_own_process() {
        return;
    }
    the_next_init_fails_in_the_init_of_the_record(
        "out \"DROP\"; event(8) 100000; out \"F\"; event(4) 300;",
        "DROP F DROP F",
    );
}

/// Nor is the value of the lost connection shown as a good one.
#[test]
fn an_init_that_fails_behind_a_value_before_iocinit_goes_on() {
    if crate::common::ran_in_own_process() {
        return;
    }
    the_next_init_fails_in_the_init_of_the_record(
        "out \"DROP\"; event(8) 100000; out \"F\"; event(4) 300; out \"P7\"; in \"%s\";",
        "DROP F P7 DROP F",
    );
}

async fn shows_timeout(ioc: &Ioc, cycle: &str) {
    ioc.until("N", cycle).await;
    ioc.until("REC.STAT", "10").await;
    ioc.until("REC.SEVR", "3").await;
}

/// The `@init` after a cut one goes on when its connection is lost as well, and
/// a later connection has a whole one.
#[test]
fn two_losses_during_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%s\"; @init { out \"F\"; event(4) 100000; out \"J\"; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        for wire in ["F J", "F J F", "F J F F"] {
            sent(ioc, wire);
            ioc.driver(reconnect);
        }
        go_on(ioc);
        sent(ioc, "F J F F J");
        polls(ioc);
        ioc.driver(reconnect);
        sent(ioc, "F J F F J F");
        go_on(ioc);
        sent(ioc, "F J F F J F J");
        polls(ioc);
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        ioc.until("N", "1").await;
    });
}

/// A new value ends it: the next connection has a whole one.
#[test]
fn a_new_value_after_two_losses() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { event(4) 100000; out \"S%d\"; \
                    @init { out \"F\"; event(4) 100000; out \"P7\"; in \"%d\"; } }";
    with_ioc(OUTPUT, protocol, async |ioc| {
        no_auto_connect(ioc);
        sent(ioc, "F P7");
        ioc.driver(reconnect);
        sent(ioc, "F P7 F");
        ioc.driver(reconnect);
        sent(ioc, "F P7 F F");
        asks(ioc, [RequestOp::Disconnect]);
        ioc.db_put("REC", "VAL", "9");
        ioc.put("REC", "PROC", "1");
        ioc.until("REC.PACT", "1").await;
        asks(ioc, [RequestOp::Connect]);
        go_on(ioc);
        sent(ioc, "F P7 F F S9 F");
        ioc.until("N", "1").await;
        go_on(ioc);
        ioc.until("REC", "7").await;
        sent(ioc, "F P7 F F S9 F P7");
    });
}

/// It fails: the record shows it, and the next connection has its own.
#[test]
fn an_init_that_fails_after_two_losses() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%s\"; @init { out \"F\"; event(4) 1500; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        for wire in ["F", "F F", "F F F"] {
            sent(ioc, wire);
            ioc.driver(reconnect);
        }
        shows_timeout(ioc, "1").await;
        polls(ioc);
        sent(ioc, "F F F");
        ioc.driver(reconnect);
        sent(ioc, "F F F F");
        shows_timeout(ioc, "2").await;
        polls(ioc);
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        sent(ioc, "F F F F");
    });
}

/// An I/O Intr record whose run sends first shows the failed `@init`, and then
/// its run goes on.
#[test]
fn an_init_that_fails_before_a_run_that_sends() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"S\"; in \"%s\"; @init { out \"F\"; event(4) 100; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "F S");
        ioc.driver(reconnect);
        sent(ioc, "F S F S");
        shows_timeout(ioc, "1").await;
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        sent(ioc, "F S F S S");
        piece(ioc, "6\n");
        ioc.until("REC", "6").await;
        ioc.until("N", "3").await;
        ioc.until("REC.SEVR", "0").await;
        sent(ioc, "F S F S S S");
    });
}

/// The process that shows the failed `@init` starts the run, nothing before it.
#[test]
fn a_process_that_shows_a_failed_init_late() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"S\"; in \"%s\"; @init { out \"F\"; event(4) 100; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "F S");
        ioc.db_put("REC", "PRIO", "HIGH");
        let (let_go, held) = channel::<()>();
        drop(spawn_background(CallbackPriority::High, async move {
            let _ = held.recv();
        }));
        ioc.driver(reconnect);
        sent(ioc, "F S F");
        let port_is_through = || asks(ioc, [RequestOp::SetAutoConnect { yes: true }]);
        port_is_through();
        wait_until("the end of @init", || !ioc.report("REC", "AcceptEvent"));
        for _ in 0..4 {
            port_is_through();
        }
        drop(let_go);
        shows_timeout(ioc, "1").await;
        sent(ioc, "F S F S");
        piece(ioc, "5\n");
        ioc.until("N", "2").await;
        sent(ioc, "F S F S S");
    });
}

fn ai(fields: &str) -> String {
    format!(
        r#"
record(ai, "REC") {{ field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    {fields} field(FLNK, "N") }}
record(calc, "N") {{ field(CALC, "VAL+1") }}
"#
    )
}

/// An I/O Intr run without a value leaves the one its `@init` read.
#[test]
fn a_run_without_a_value_behind_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%*d\"; \
                    @init { out \"F\"; event(4) 100000; out \"P7\"; in \"%f\"; } }";
    with_ioc(&ai("field(SCAN, \"I/O Intr\")"), protocol, async |ioc| {
        polls(ioc);
        assert_eq!(ioc.get("REC"), "7");
        ioc.driver(reconnect);
        sent(ioc, "F P7 F");
        go_on(ioc);
        sent(ioc, "F P7 F P7");
        polls(ioc);
        piece(ioc, "5\n");
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC"), "7");
    });
}

/// A process converts, whatever the `@init` it waited for has read.
#[test]
fn a_process_without_a_value_behind_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"S\"; \
                    @init { out \"F\"; event(4) 100000; out \"P7\"; in \"%f\"; } }";
    with_ioc(&ai(""), protocol, async |ioc| {
        sent(ioc, "F P7");
        ioc.until("REC", "7").await;
        ioc.driver(reconnect);
        sent(ioc, "F P7 F");
        ioc.put("REC", "PROC", "1");
        go_on(ioc);
        sent(ioc, "F P7 F P7 S");
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC"), "0");
    });
}

/// The `@init` behind a run that is over at once has the record too.
#[test]
fn an_init_behind_a_run_with_nothing_to_do() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { @init { out \"P%d\"; in \"%d\"; out \"F\"; event(4) 100000; } }";
    with_ioc(OUTPUT, protocol, async |ioc| {
        sent(ioc, "P0 F");
        ioc.driver(reconnect);
        sent(ioc, "P0 F P0 F");
        ioc.db_put("REC", "VAL", "9");
        ioc.put("REC", "PROC", "1");
        sent(ioc, "P0 F P0 F P9 F");
        ioc.until("N", "1").await;
    });
}

/// As in C: the device would get its `@init` before every value otherwise.
#[test]
fn an_output_that_reconnects() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"S%d\"; @init { out \"I\"; } }";
    with_ioc(OUTPUT, protocol, async |ioc| {
        sent(ioc, "I");
        let mut wire = "I".to_string();
        for value in ["4", "5"] {
            closes_idle(ioc);
            ioc.put("REC", "VAL", value);
            wire += &format!(" S{value}");
            sent(ioc, &wire);
            ioc.until("REC.PACT", "0").await;
            assert_eq!(ioc.get("REC.SEVR"), "0");
        }
        ioc.put("REC", "VAL", "6");
        sent(ioc, "I S4 S5 S6");
        ioc.until("N", "3").await;
        ioc.driver(reconnect);
        sent(ioc, "I S4 S5 S6 I");
    });
}

/// The value stays the reply to its own output, not to the `@init`'s.
#[test]
fn an_output_with_a_reply_that_reconnects() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"Q5\"; in \"%s\"; @init { out \"Q7\"; in \"%s\"; } }";
    with_ioc(PASSIVE, protocol, async |ioc| {
        ioc.until("REC", "7").await;
        for (cycle, wire) in [("1", "Q7 Q5"), ("2", "Q7 Q5 Q5")] {
            closes_idle(ioc);
            ioc.put("REC", "PROC", "1");
            sent(ioc, wire);
            ioc.until("N", cycle).await;
            ioc.until("REC.PACT", "0").await;
            assert_eq!((&*ioc.get("REC"), &*ioc.get("REC.SEVR")), ("5", "0"));
        }
        ioc.driver(reconnect);
        sent(ioc, "Q7 Q5 Q5 Q7");
        ioc.until("REC", "7").await;
    });
}

/// `QEOF|` has the device close the connection, which the next output finds.
/// With `owed`, on a connection made by others before.
fn a_second_output_that_reconnects(owed: bool) {
    let run = "out \"QEOF|\"; event(4) 100000; out \"H\"; event(4) 100000; out \"E\";";
    let protocol = format!("p {{ {run} @init {{ out \"I\"; }} }}");
    with_ioc(PASSIVE, &protocol, async |ioc| {
        ioc.put("REC", "PROC", "1");
        sent(ioc, "I QEOF|");
        if owed {
            ioc.driver(reconnect);
        }
        go_on(ioc);
        sent(ioc, "I QEOF| H");
        wait_until("the event", || ioc.report("REC", "active command=event "));
        go_on(ioc);
        ioc.until("N", "1").await;
        let (init, sevr) = if owed { (" I", "3") } else { ("", "0") };
        assert_eq!(ioc.get("REC.SEVR"), sevr);
        sent(ioc, &format!("I QEOF| H E{init}"));
        ioc.put("REC", "PROC", "1");
        sent(ioc, &format!("I QEOF| H E{init} QEOF|"));
    });
}

#[test]
fn the_second_output_of_a_run_that_reconnects() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_second_output_that_reconnects(false);
}

#[test]
fn an_output_that_reconnects_before_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_second_output_that_reconnects(true);
}

/// The next connection is not the run's.
#[test]
fn an_output_that_does_not_reconnect() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"S%d\"; @init { out \"I\"; } }";
    with_ioc(OUTPUT, protocol, async |ioc| {
        no_auto_connect(ioc);
        sent(ioc, "I");
        asks(ioc, [RequestOp::Int32Write { value: 8 }]);
        ioc.put("REC", "VAL", "4");
        ioc.until("N", "1").await;
        assert_eq!((&*ioc.get("REC.SEVR"), &*ioc.get("REC.STAT")), ("3", "9"));
        sent(ioc, "I");
        asks(ioc, [RequestOp::Connect]);
        sent(ioc, "I I");
        ioc.put("REC", "VAL", "5");
        sent(ioc, "I I S5");
    });
}

/// It goes on there, as in C.
#[test]
fn an_init_whose_output_reconnects() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"S%d\"; @init { out \"QEOF|\"; out \"J\"; } }";
    with_ioc(OUTPUT, protocol, async |ioc| {
        sent(ioc, "QEOF| J");
        ioc.driver(reconnect);
        sent(ioc, "QEOF| J QEOF| J");
        ioc.put("REC", "VAL", "4");
        sent(ioc, "QEOF| J QEOF| J S4");
    });
}

/// The connection is none of `H`'s runs.
#[test]
fn an_output_of_another_record_that_reconnects() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = format!(
        "{PASSIVE} record(longout, \"H\") {{ field(DTYP, \"stream\")
            field(OUT, \"@p.proto h DEV 0\") }}"
    );
    let protocol = "h { out \"S%d\"; } p { out \"G\"; @init { out \"I\"; } }";
    with_ioc(&records, protocol, async |ioc| {
        sent(ioc, "I");
        closes_idle(ioc);
        ioc.put("H", "VAL", "4");
        sent(ioc, "I S4 I");
    });
}

/// A value whose output waits for the bus as the connection comes up goes
/// behind an `@init` that could wipe it, one the `@init` reads over ahead.
/// `value` is what the device has at the end.
fn a_new_connection_before_the_first_output(reply: &str, init: &str, order: &str, value: &str) {
    let sends = format!("out \"Q%d\"; {reply}");
    a_new_connection_before_the_first_output_of(&sends, init, order, value);
}

fn a_new_connection_before_the_first_output_of(sends: &str, init: &str, order: &str, value: &str) {
    let records = format!(
        "{OUTPUT} record(stringin, \"H\") {{ field(DTYP, \"stream\")
            field(INP, \"@p.proto h DEV 0\") }}"
    );
    let protocol = format!(
        "h {{ out \"H\"; event(5) 100000; }}
         p {{ LockTimeout = 100000; {sends} @init {{ out \"Q7\"; {init} }} }}"
    );
    with_ioc(&records, &protocol, async |ioc| {
        no_auto_connect(ioc);
        ioc.put("H", "PROC", "1");
        sent(ioc, "Q7 H");
        ioc.put("REC", "VAL", "4");
        wait_until("the output", || ioc.report("REC", "LockPending"));
        ioc.driver(reconnect);
        release(ioc);
        sent(ioc, &format!("Q7 H {order}"));
        ioc.until("N", "1").await;
        ioc.until("REC", value).await;
        assert_eq!(ioc.get("REC.SEVR"), "0");
        assert_eq!(wire(ioc), format!("Q7 H {order} "));
    });
}

#[test]
fn a_new_connection_before_the_first_output_of_a_value() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_new_connection_before_the_first_output("", "", "Q7 Q4", "4");
}

#[test]
fn a_new_connection_before_the_first_output_of_a_value_with_a_reply() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_new_connection_before_the_first_output("in \"%*d\";", "in \"%*d\";", "Q7 Q4", "4");
}

#[test]
fn a_new_connection_before_the_first_output_of_a_value_that_is_read_over() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_new_connection_before_the_first_output("", "in \"%d\";", "Q4 Q7", "7");
}

#[test]
fn a_new_connection_before_the_first_output_with_a_reply_that_is_read_over() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_new_connection_before_the_first_output("in \"%*d\";", "in \"%d\";", "Q4 Q7", "7");
}

/// The shell commands `count` run so far, by a protocol's `exec`.
fn counted() -> impl Fn() -> usize {
    let runs = Arc::new(AtomicUsize::new(0));
    register_command(CommandDef::new("count", vec![], "count", {
        let runs = runs.clone();
        move |_: &[ArgValue], _: &CommandContext| {
            runs.fetch_add(1, Ordering::Relaxed);
            Ok(CommandOutcome::Continue)
        }
    }));
    move || runs.load(Ordering::Relaxed)
}

/// The run goes on behind the `@init` where it waited: a command before that
/// runs once.
#[test]
fn a_new_connection_before_the_first_output_behind_an_exec() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let count = counted();
    a_new_connection_before_the_first_output_of("exec \"count\"; out \"Q%d\";", "", "Q7 Q4", "4");
    assert_eq!(count(), 1);
}

#[test]
fn a_new_connection_before_the_first_input_behind_an_exec() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let count = counted();
    let protocol = "p { exec \"count\"; in \"%s\"; @init { out \"I\"; } }";
    with_h(protocol, async |ioc| {
        ioc.put("H", "PROC", "1");
        sent(ioc, "I H");
        ioc.put("REC", "PROC", "1");
        wait_until("the input", || ioc.report("REC", "active command=in "));
        ioc.driver(reconnect);
        release(ioc);
        sent(ioc, "I H I");
        ioc.until("N", "1").await;
        assert_eq!(count(), 1);
    });
}

#[test]
fn a_new_connection_before_the_first_event_behind_an_exec() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let count = counted();
    let protocol = "p { exec \"count\"; event(5) 100000; @init { out \"I\"; } }";
    with_ioc(PASSIVE, protocol, async |ioc| {
        sent(ioc, "I");
        ioc.put("REC", "PROC", "1");
        wait_until("the event", || ioc.report("REC", "active command=event "));
        ioc.driver(reconnect);
        sent(ioc, "I I");
        wait_until("the event again", || {
            ioc.report("REC", "active command=event ")
        });
        release(ioc);
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC.SEVR"), "0");
        assert_eq!(count(), 1);
    });
}

#[test]
fn a_new_connection_before_an_io_intr_input_behind_an_exec() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let count = counted();
    let protocol = "p { exec \"count\"; in \"%s\"; @init { out \"I\"; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "I");
        polls(ioc);
        ioc.driver(reconnect);
        sent(ioc, "I I");
        polls(ioc);
        assert_eq!(count(), 1);
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        ioc.until("N", "1").await;
    });
}

/// A value sent on the old connection is not good, though the device answers on
/// the new one: the `@init` of that wipes it.
#[test]
fn a_new_connection_before_the_reply_to_a_value() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"Q%(D)s%d|\"; in \"%*d\"; @init { out \"I\"; } }";
    let records = format!("{OUTPUT} record(stringin, \"D\") {{ field(VAL, \"AGAIN\") }}");
    with_ioc(&records, protocol, async |ioc| {
        sent(ioc, "I");
        ioc.put("REC", "VAL", "4");
        sent(ioc, "I QAGAIN4| I");
        ioc.until("N", "1").await;
        assert_eq!((&*ioc.get("REC.SEVR"), &*ioc.get("REC.STAT")), ("3", "9"));
        ioc.db_put("D", "VAL", "");
        ioc.put("REC", "VAL", "5");
        sent(ioc, "I QAGAIN4| I Q5|");
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC.SEVR"), "0");
        assert_eq!(wire(ioc), "I QAGAIN4| I Q5| ");
    });
}

/// A run that has sent nothing goes behind the `@init` while it waits, too.
#[test]
fn a_new_connection_before_the_event_ahead_of_the_first_output() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { event(4) 100000; out \"S%d\"; @init { out \"I\"; } }";
    with_ioc(OUTPUT, protocol, async |ioc| {
        sent(ioc, "I");
        ioc.put("REC", "VAL", "4");
        wait_until("the event", || ioc.report("REC", "active command=event "));
        ioc.driver(reconnect);
        sent(ioc, "I I");
        wait_until("the event", || ioc.report("REC", "active command=event "));
        go_on(ioc);
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC.SEVR"), "0");
        assert_eq!(wire(ioc), "I I S4 ");
    });
}

/// A run that has had an event does not start over.
#[test]
fn a_new_connection_between_an_event_and_the_first_output() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = format!(
        "{OUTPUT} record(stringin, \"H\") {{ field(DTYP, \"stream\")
            field(INP, \"@p.proto h DEV 0\") }}"
    );
    let protocol = "h { out \"H\"; event(1) 100000; }
         p { LockTimeout = 100000; event(4) 100000; out \"S%d\"; @init { out \"I\"; } }";
    with_ioc(&records, protocol, async |ioc| {
        no_auto_connect(ioc);
        ioc.put("H", "PROC", "1");
        sent(ioc, "I H");
        ioc.put("REC", "VAL", "4");
        wait_until("the event", || ioc.report("REC", "active command=event "));
        go_on(ioc);
        wait_until("the output", || ioc.report("REC", "LockPending"));
        ioc.driver(reconnect);
        release(ioc);
        ioc.until("N", "1").await;
        assert_eq!((&*ioc.get("REC.SEVR"), &*ioc.get("REC.STAT")), ("3", "9"));
        sent(ioc, "I H S4 I");
    });
}

/// A connection of the record's own pays what a lost one of others left owed.
#[test]
fn a_run_that_connects_after_a_loss_before_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let run = "connect 100000; out \"S%d\"; event(4) 100000;";
    let protocol = format!("p {{ {run} @init {{ out \"I\"; }} }}");
    with_ioc(OUTPUT, &protocol, async |ioc| {
        no_auto_connect(ioc);
        sent(ioc, "I");
        ioc.put("REC", "VAL", "4");
        sent(ioc, "I S4");
        ioc.driver(reconnect);
        asks(ioc, [RequestOp::Disconnect]);
        go_on(ioc);
        ioc.until("N", "1").await;
        ioc.until("REC.PACT", "0").await;
        ioc.put("REC", "VAL", "5");
        sent(ioc, "I S4 I S5");
        wait_until("the event", || ioc.report("REC", "active command=event "));
        go_on(ioc);
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC.SEVR"), "0");
        assert_eq!(wire(ioc), "I S4 I S5 ");
    });
}

/// A pass that takes SCAN away and back has the next run started once, and no
/// other pass behind it.
#[test]
fn a_pass_that_changes_scan() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = r#"
record(longin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "OFF") }
record(stringout, "OFF") { field(VAL, "Passive") field(OUT, "REC.SCAN")
    field(SDIS, "N") field(FLNK, "ON") }
record(stringout, "ON") { field(VAL, "I/O Intr") field(OUT, "REC.SCAN")
    field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
"#;
    with_ioc(records, "p { out \"S\"; in \"%d\"; }", async |ioc| {
        sent(ioc, "S");
        let debug = Debug::on();
        piece(ioc, "1\n");
        ioc.until("N", "1").await;
        wait_until("the restart", || ioc.report("REC", "active command=in "));
        piece(ioc, "2\n");
        ioc.until("REC", "2").await;
        let done = "processing record done";
        wait_until(done, || debug.count(done) > 1);
        assert_eq!(debug.count(done), 2);
        assert_eq!(ioc.get("N"), "1");
    });
}

/// The late answer to a poll is behind an empty line in the port at the next.
#[test]
fn a_late_answer_behind_an_empty_line() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = &ioc(
            &Ends::OfPort.settings("p { out \"Q7\"; in \"%s\"; }"),
            PASSIVE,
            true,
            |port| {
                port.submit_blocking(
                    RequestOp::SetInputEos { eos: b"\n".into() },
                    AsynUser::new(0),
                )
                .unwrap();
            },
        )
        .await;
        for n in ["1", "2", "3"] {
            let data = b"Q\n5\n".to_vec();
            asks(ioc, [RequestOp::OctetWrite { data }]);
            ioc.put("REC", "PROC", "1");
            ioc.until("N", n).await;
            assert_eq!(
                (ioc.get("REC"), ioc.get("REC.SEVR")),
                ("7".into(), "0".into())
            );
        }
    });
}

/// Lines the device sent before the `@init`'s output, still in the port when
/// that is written, are the record's and no answer to the `@init`.
fn unread_lines(ends: Ends, init: &str, kept: &'static str, unread: &str) {
    let of_port = matches!(ends, Ends::OfPort);
    let submit = |port: &PortHandle, op| port.submit_blocking(op, AsynUser::new(0)).unwrap();
    let protocol = ends.settings(&format!("p {{ in \"%s\"; {init} }}"));
    test_block_on(async {
        let ioc = &ioc(&protocol, &format!("{IO_INTR} {SEEN}"), true, |port| {
            let eos = if of_port { b"\n".into() } else { Vec::new() };
            submit(port, RequestOp::SetInputEos { eos });
        })
        .await;
        let lines = format!("{kept}{unread}").matches('\n').count();
        shows_each(ioc, lines, Duration::ZERO, || {
            let data = format!("P{unread}").into_bytes();
            held(ioc, || {
                if !kept.is_empty() {
                    piece(ioc, kept);
                }
                ioc.driver(move |port| {
                    reconnect(port);
                    submit(port, RequestOp::OctetWrite { data });
                });
            });
        })
        .await;
        assert_eq!(ioc.get("REC.SEVR"), "0");
    });
}

const ASKS: &str = "@init { out \"QOK\"; in \"OK\"; }";
const TELLS: &str = "@init { out \"I\"; }";

fn unread_behind_kept_lines(ends: Ends) {
    unread_lines(ends, ASKS, "1\n2\n", "3\n4\n");
}
fn unread_lines_alone(ends: Ends) {
    unread_lines(ends, ASKS, "", "3\n4\n");
}
fn unread_behind_kept_lines_and_no_answer(ends: Ends) {
    unread_lines(ends, TELLS, "1\n2\n", "3\n4\n");
}
fn unread_lines_alone_and_no_answer(ends: Ends) {
    unread_lines(ends, TELLS, "", "3\n4\n");
}
fn unread_behind_a_blank_line(ends: Ends) {
    unread_lines(ends, ASKS, "1\n2\n", "3\n\n4\n");
}
fn unread_behind_a_blank_line_and_no_answer(ends: Ends) {
    unread_lines(ends, TELLS, "1\n2\n", "3\n\n4\n");
}
fn unread_lines_without_an_init(ends: Ends) {
    unread_lines(ends, "", "1\n2\n", "3\n\n4\n");
}

both_ends! {
    unread_behind_kept_lines
    unread_lines_alone
    unread_behind_kept_lines_and_no_answer
    unread_lines_alone_and_no_answer
    unread_behind_a_blank_line
    unread_behind_a_blank_line_and_no_answer
    unread_lines_without_an_init
}

/// The reads of an owed `@init`, whose `in` waits for `HELLO`, give `pieces`.
fn answered(ends: Ends, run: &str, init: &str, pieces: &str, go: impl AsyncFnOnce(&Ioc)) {
    let run = format!("{run} in \"%s\"; event(4) 100000;");
    let init = format!("@init {{ event(4) 100000; {init} }}");
    behind_the_first(ends, &run, &init, async |ioc| {
        ioc.driver(reconnect);
        go_on(ioc);
        ioc.until("N", "1").await;
        at_the_init(ioc);
        // the look for what came before would take a piece ahead of the `in`
        silence(ioc);
        let data = format!("P{pieces}").into_bytes();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        go_on(ioc);
        go(ioc).await;
    });
}

const SLOW: &str = "WriteTimeout = 100000; ReplyTimeout = 100000; ReadTimeout = 100000;";

fn gives(ends: Ends, init: &str, pieces: &str, values: &[&str]) {
    answered(ends, SLOW, init, pieces, async |ioc| {
        shows_all(ioc, 2, values).await;
        polls(ioc);
        piece(ioc, "last\n");
        shows_all(ioc, 2 + values.len(), &["last"]).await;
    });
}

fn lines_ahead_of_the_answer(ends: Ends) {
    gives(ends, "in \"HELLO\";", "1\n|2\n|HELLO\n", &["1", "2"]);
}

fn an_answer_among_lines(ends: Ends) {
    let lines = "1\n2\nHELLO\n3\n4\n";
    gives(ends, "in \"HELLO\";", lines, &["1", "2", "3", "4"]);
}

/// A port that ends the lines gives a record none for a blank line at either
/// end of a piece.
fn blank_lines_ahead_of_the_answer(ends: Ends) {
    let values: &[&str] = match ends {
        Ends::OfProtocol => &["", "1", "", "", "2"],
        Ends::OfPort => &["1", "2"],
    };
    gives(ends, "in \"HELLO\";", "\n|1\n\nHELLO\n\n2\n", values);
}

fn lines_ahead_of_each_of_two_answers(ends: Ends) {
    let init = "in \"HELLO\"; out \"P3\\n4\\nDONE\\n5\"; in \"DONE\";";
    gives(ends, init, "1\nHELLO\n2\n", &["1", "2", "3", "4", "5"]);
}

/// The new connection's `@init` hears the greeting, and the lines of the old
/// one are the record's.
fn lines_ahead_of_an_answer_that_never_comes(ends: Ends) {
    let run = format!("{SLOW} in \"%s\"; event(4) 100000;");
    let init = "@init { event(4) 100000; in \"HELLO\"; }";
    behind_the_first(ends, &run, init, async |ioc| {
        no_auto_connect(ioc);
        ioc.driver(reconnect);
        go_on(ioc);
        ioc.until("N", "1").await;
        at_the_init(ioc);
        let data = b"P1\n2\n|EOF".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        go_on(ioc);
        ioc.until("REC", "1").await;
        at_the_event(ioc);
        asks(ioc, [RequestOp::Connect]);
        go_on(ioc);
        wait_until("the init", || {
            ioc.report("REC", "active command=event ") && ioc.report("REC", "InitRun")
        });
        let cycles: usize = ioc.get("N").parse().unwrap();
        let data = b"PHELLO\n3\n".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        go_on(ioc);
        shows_all(ioc, cycles + 1, &["2", "3"]).await;
    });
}

/// A line the `@init` can take in part puts nothing: "T" is processed by the
/// `@init` of the reload, which fails, and by the line that fits.
fn a_line_that_fits_in_part(ends: Ends) {
    let init = "in \"%(T)d;%(T.PREC)d\";";
    answered(ends, SLOW, init, "5;x\n|7;8\n|", async |ioc| {
        shows_all(ioc, 2, &["5;x"]).await;
        assert_eq!(ioc.get("T"), "7");
        assert_eq!(ioc.get("PUTS"), "2");
    });
}

async fn fails(ioc: &Ioc, stat: &str) {
    ioc.until("N", "2").await;
    assert_eq!(ioc.get("REC.STAT"), stat);
    assert_eq!(ioc.get("REC.SEVR"), "3");
}

const CALC: &str = "12";
const TIMEOUT: &str = "10";
const READ: &str = "1";

/// Its time over, what was no answer to it is the record's.
fn lines_and_no_answer(ends: Ends) {
    let init = "in \"HELLO\";";
    answered(ends, SLOW, init, "1\n|2\n|TIMEOUT", async |ioc| {
        fails(ioc, CALC).await;
        shows_all(ioc, 3, &["1", "2"]).await;
    });
}

fn no_line_and_no_answer(ends: Ends) {
    let init = "in \"HELLO\";";
    answered(ends, SLOW, init, "TIMEOUT", async |ioc| {
        fails(ioc, TIMEOUT).await;
    });
}

/// Lines that are no answer do not start its time again.
fn lines_without_end(ends: Ends) {
    let run = "ReplyTimeout = 500;";
    answered(ends, run, "in \"HELLO\";", "TALKno", async |ioc| {
        fails(ioc, CALC).await;
        shows_all(ioc, 3, &["no", "no"]).await;
    });
}

/// Nor do they where it has no time of its own.
fn lines_without_end_and_no_reply_timeout(ends: Ends) {
    let times = "ReplyTimeout = 0; ReadTimeout = 500;";
    answered(ends, times, "in \"HELLO\";", "COUNT1", async |ioc| {
        fails(ioc, CALC).await;
        shows_all(ioc, 3, &["1", "2", "3"]).await;
    });
}

/// An answer that is there needs no time.
fn an_answer_at_hand(ends: Ends) {
    let times = "ReplyTimeout = 0; ReadTimeout = 0;";
    let pieces = "HELLO\n|1\n|";
    answered(ends, times, "in \"HELLO\";", pieces, async |ioc| {
        shows_all(ioc, 2, &["1"]).await;
    });
}

fn blank_lines_without_end(ends: Ends) {
    let run = "ReplyTimeout = 500;";
    answered(ends, run, "in \"HELLO\";", "TALK", async |ioc| {
        fails(ioc, CALC).await;
    });
}

/// Only where lines come unasked is one that does not match no answer.
fn a_wrong_answer_to_the_init_of_a_polled_record(ends: Ends) {
    let run = "out \"QX\"; in \"%s\";";
    let init = "@init { event(4) 100000; in \"HELLO\"; }";
    hears(ends, run, init, async |ioc, reload| {
        at_the_event(ioc);
        go_on(ioc);
        reload.output();
        ioc.driver(reconnect);
        at_the_event(ioc);
        let data = b"P1\n|HELLO\n".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        go_on(ioc);
        wait_until("the end", || ioc.report("REC", "active command=none"));
        ioc.put("REC", "PROC", "1");
        ioc.until("REC", "X").await;
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC.SEVR"), "0");
    });
}

/// The device sends without pause when the owed `@init` is to write.
fn never_pauses(ends: Ends, write_timeout: &str, lines: impl Fn(usize) -> bool) {
    let run = format!("{SLOW} WriteTimeout = {write_timeout}; in \"%s\"; event(4) 100000;");
    let init = "@init { event(4) 100000; out \"QHELLO\\n\"; in \"HELLO\"; }";
    behind_the_first(ends, &run, init, async |ioc| {
        ioc.driver(reconnect);
        go_on(ioc);
        ioc.until("N", "1").await;
        at_the_init(ioc);
        let data = b"PCOUNT1".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        go_on(ioc);
        ioc.until("REC", "1").await;
        polls(ioc);
        piece(ioc, "last\n");
        let mut counted = 0;
        loop {
            at_the_event(ioc);
            let line = ioc.get("REC");
            go_on(ioc);
            ioc.until("N", &(counted + 2).to_string()).await;
            if line == "last" {
                break;
            }
            counted += 1;
            assert_eq!(line, counted.to_string());
        }
        assert!(lines(counted), "{counted} lines before the output");
    });
}

fn lines_without_a_pause_before_the_output(ends: Ends) {
    never_pauses(ends, "200", |lines| lines >= 1);
}

/// The output does not come between a line and its end.
fn a_line_without_a_pause_before_the_output(ends: Ends) {
    never_pauses(ends, "0", |lines| lines == 1);
}

/// But for a time only.
fn a_line_without_end_before_the_output(ends: Ends) {
    let run = format!("{SLOW} WriteTimeout = 500; in \"%s\"; event(4) 100000;");
    let init = "@init { event(4) 100000; out \"QHELLO\\n\"; in \"HELLO\"; }";
    behind_the_first(ends, &run, init, async |ioc| {
        ioc.driver(reconnect);
        go_on(ioc);
        ioc.until("N", "1").await;
        at_the_init(ioc);
        let data = b"PENDLESS".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        go_on(ioc);
        wait_until("the end", || !ioc.report("REC", "InitRun"));
        polls(ioc);
        piece(ioc, "last\n");
        ioc.until("REC", "last").await;
    });
}

both_ends! {
    a_line_without_end_before_the_output
    lines_without_a_pause_before_the_output
    a_line_without_a_pause_before_the_output
}

/// The device has sent `unread` when the owed `@init` writes, and then `reply`.
fn written(ends: Ends, unread: &str, reply: &str, values: &[&str]) {
    let run = format!("{SLOW} in \"%s\"; event(4) 100000;");
    let init = format!("@init {{ event(4) 100000; out \"Q{reply}\"; in \"HELLO\"; }}");
    behind_the_first(ends, &run, &init, async |ioc| {
        ioc.driver(reconnect);
        go_on(ioc);
        ioc.until("N", "1").await;
        at_the_init(ioc);
        let data = format!("P{unread}").into_bytes();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        go_on(ioc);
        shows_all(ioc, 2, values).await;
        polls(ioc);
        piece(ioc, "last\n");
        shows_all(ioc, 2 + values.len(), &["last"]).await;
    });
}

fn a_line_begun_before_the_output(ends: Ends) {
    written(ends, "1", "2\\nHELLO", &["12"]);
}

/// What the answer ends is no begin of the record's next line.
fn a_prompt_before_the_output(ends: Ends) {
    written(ends, "1\n> ", "HELLO", &["1"]);
}

/// A pause ends a line where the port tells the ends.
fn a_line_ended_by_a_pause(ends: Ends) {
    let run = "ReplyTimeout = 100000; ReadTimeout = 100;";
    let values: &[&str] = match ends {
        Ends::OfProtocol => &["2"],
        Ends::OfPort => &["1", "2"],
    };
    let pieces = "1|PAUSE|HELLO\n2\n";
    answered(ends, run, "in \"HELLO\";", pieces, async |ioc| {
        shows_all(ioc, 2, values).await;
    });
}

fn many_lines_ahead_of_the_answer(ends: Ends) {
    let lines = "1\n".repeat(1 << 15) + "HELLO\n";
    answered(ends, SLOW, "in \"HELLO\";", &lines, async |ioc| {
        shows_all(ioc, 2, &["1", "1"]).await;
    });
}

/// More than is kept for the record is lost for it, not the answer.
fn too_much_ahead_of_the_answer(ends: Ends) {
    let run = format!("{SLOW} ExtraInput = Ignore; in \"%1c\"; event(4) 100000;");
    let init = "@init { event(4) 100000; in \"HELLO\"; }";
    let values: &[&str] = match ends {
        Ends::OfProtocol => &["1", "2", "3", "4"],
        Ends::OfPort => &["1", "2", "LOST"],
    };
    behind_the_first(ends, &run, init, async |ioc| {
        ioc.driver(reconnect);
        go_on(ioc);
        ioc.until("N", "1").await;
        at_the_init(ioc);
        let mut data = b"P".to_vec();
        for line in ["1", "2", "3", "4"] {
            data.extend(line.repeat(600 << 10).bytes());
            data.extend(b"\n|HEARD|");
        }
        data.extend(b"HELLO\n");
        asks(ioc, [RequestOp::OctetWrite { data }]);
        go_on(ioc);
        shows_all(ioc, 2, values).await;
        polls(ioc);
        piece(ioc, "last\n");
        shows_all(ioc, 2 + values.len(), &["l"]).await;
    });
}

/// The `@init` of iocInit is asked before lines are: its first answer counts.
fn a_wrong_answer_at_ioc_init(ends: Ends) {
    let init = "@init { out \"QNO\\n|HELLO\"; in \"HELLO\"; }";
    let protocol = format!("p {{ {SLOW} in \"%s\"; {init} }}");
    test_block_on(async {
        let ioc = ioc(&ends.settings(&protocol), IO_INTR, true, |_| {}).await;
        assert!(ioc.report("REC", "active command=none"));
    });
}

both_ends! {
    lines_ahead_of_the_answer
    an_answer_among_lines
    blank_lines_ahead_of_the_answer
    lines_ahead_of_each_of_two_answers
    lines_ahead_of_an_answer_that_never_comes
    a_line_that_fits_in_part
    lines_and_no_answer
    no_line_and_no_answer
    lines_without_end
    lines_without_end_and_no_reply_timeout
    an_answer_at_hand
    blank_lines_without_end
    a_wrong_answer_to_the_init_of_a_polled_record
    a_line_begun_before_the_output
    a_prompt_before_the_output
    a_line_ended_by_a_pause
    many_lines_ahead_of_the_answer
    too_much_ahead_of_the_answer
    a_wrong_answer_at_ioc_init
}

/// The owed `@init` is at its first event, behind the cycle of "0".
fn at_an_owed_init(ends: Ends, init: &str, go: impl AsyncFnOnce(&Ioc)) {
    at_an_owed_init_with(ends, SLOW, init, go);
}

fn at_an_owed_init_with(ends: Ends, times: &str, init: &str, go: impl AsyncFnOnce(&Ioc)) {
    let run = format!("{times} in \"%s\"; event(4) 100000;");
    let init = format!("@init {{ event(4) 100000; {init} }}");
    behind_the_first(ends, &run, &init, async |ioc| {
        ioc.driver(reconnect);
        go_on(ioc);
        ioc.until("N", "1").await;
        at_the_init(ioc);
        go(ioc).await;
    });
}

/// The next read of a piece waits for it.
fn holds_read(ioc: &Ioc) -> Sender<()> {
    let (go, wait) = channel();
    *ioc.go.lock().unwrap() = Some(wait);
    go
}

/// The lines in front of the one a loss breaks off are the record's.
fn a_loss_behind_a_line_begun(ends: Ends) {
    at_an_owed_init(ends, "in \"HELLO\";", async |ioc| {
        let data = b"P4\n5|TIMEOUT|HELLO\n".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        let read = holds_read(ioc);
        go_on(ioc);
        ioc.in_a_read();
        let next = holds_read(ioc);
        read.send(()).unwrap();
        ioc.in_a_read();
        loses(ioc);
        next.send(()).unwrap();
        shows_all(ioc, 2, &["4", "LOST"]).await;
        polls(ioc);
        piece(ioc, "6\n");
        shows_all(ioc, 4, &["6"]).await;
    });
}

fn an_error_behind_a_line_begun(ends: Ends) {
    at_an_owed_init(ends, "in \"HELLO\";", async |ioc| {
        piece(ioc, "4\n5");
        let data = b"PFAULT".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        go_on(ioc);
        shows_all(ioc, 2, &["LOST", "4"]).await;
        polls(ioc);
        piece(ioc, "last\n");
        shows_all(ioc, 4, &["last"]).await;
    });
}

/// The connection ends behind a line begun; the `@init` of the next reads `then`.
fn reconnects_behind_a_line_begun(ends: Ends, then: &str, go: impl AsyncFnOnce(&Ioc)) {
    at_an_owed_init(ends, "in \"HELLO\";", async |ioc| {
        let data = b"P4\n5|TIMEOUT".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        let read = holds_read(ioc);
        go_on(ioc);
        ioc.in_a_read();
        held(ioc, || {
            read.send(()).unwrap();
            ioc.driver(reconnect);
        });
        at_the_init(ioc);
        let data = format!("P{then}").into_bytes();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        go_on(ioc);
        go(ioc).await;
    });
}

/// A line begun in one connection does not go on in the next.
fn a_reconnect_behind_a_line_begun(ends: Ends) {
    reconnects_behind_a_line_begun(ends, "HELLO\n6\n", async |ioc| {
        shows_all(ioc, 2, &["4", "6"]).await;
    });
}

fn no_answer_after_a_reconnect_behind_a_line_begun(ends: Ends) {
    reconnects_behind_a_line_begun(ends, "6\n|TIMEOUT|TIMEOUT", async |ioc| {
        fails(ioc, CALC).await;
        shows_all(ioc, 3, &["4", "6"]).await;
    });
}

/// An output of the `@init` comes between the begin of a lost line and its end.
#[test]
fn a_lost_line_around_an_output() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "out \"F\"; event(4) 100000; out \"C\";";
    at_an_owed_init(Ends::OfProtocol, init, async |ioc| {
        held(ioc, || ioc.driver(|port| too_much(port, "x", "x")));
        go_on(ioc);
        sent(ioc, "QHELLO F C F");
        at_the_init(ioc);
        piece(ioc, "9\n5\n");
        go_on(ioc);
        shows_all(ioc, 2, &["LOST", "5"]).await;
    });
}

/// A loss ends what an earlier one has cut.
#[test]
fn a_loss_behind_a_lost_line() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "out \"B\"; event(4) 100000; in \"HELLO\";";
    at_an_owed_init(Ends::OfProtocol, init, async |ioc| {
        held(ioc, || ioc.driver(|port| too_much(port, "x", "x")));
        // the first is for the read before the output
        let data = b"PTIMEOUT|5\n|".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        go_on(ioc);
        sent(ioc, "QHELLO B PTIMEOUT|5 |B");
        waits_for_the_event(ioc);
        loses(ioc);
        go_on(ioc);
        shows_all(ioc, 2, &["LOST", "5"]).await;
    });
}

/// What waits for the record is counted as one, also when an output of the
/// `@init` parts it.
fn too_much_around_an_output(ends: Ends) {
    let values: &[&str] = match ends {
        Ends::OfProtocol => &["1", "2"],
        Ends::OfPort => &["1", "LOST"],
    };
    let run = format!("{SLOW} ExtraInput = Ignore; in \"%1c\"; event(4) 100000;");
    let init = "@init { event(4) 100000; out \"F\"; event(4) 100000; }";
    behind_the_first(ends, &run, init, async |ioc| {
        let long = |line: &str| {
            let line = line.repeat(600 << 10) + "\n";
            ioc.driver(move |port| comes(port, &line));
        };
        ioc.driver(reconnect);
        go_on(ioc);
        ioc.until("N", "1").await;
        at_the_init(ioc);
        long("1");
        go_on(ioc);
        sent(ioc, "QHELLO F F");
        at_the_init(ioc);
        long("2");
        go_on(ioc);
        shows_all(ioc, 2, values).await;
    });
}

/// The begin of a line is no answer, and its end no line of its own.
#[test]
fn a_line_that_begins_like_the_answer() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let run = "ReplyTimeout = 100000; ReadTimeout = 100;";
    let pieces = "HEL|PAUSE|LO\n|HEL\n";
    answered(Ends::OfProtocol, run, "in \"HEL\";", pieces, async |ioc| {
        shows_all(ioc, 2, &["HELLO"]).await;
        polls(ioc);
        piece(ioc, "last\n");
        shows_all(ioc, 3, &["last"]).await;
    });
}

/// So it is where the `@init` goes on with the next connection; `answer` is
/// what its `in` waits for.
fn goes_on_behind_a_line_begun(ends: Ends, answer: &str) {
    let init = format!("out \"G\"; event(4) 100000; in \"{answer}\";");
    at_an_owed_init(ends, &init, async |ioc| {
        go_on(ioc);
        sent(ioc, "QHELLO G G");
        waits_for_the_event(ioc);
        ioc.driver(reconnect);
        at_the_init(ioc);
        let data = b"PTIMEOUT|4\n5|AGAINTIMEOUT|HELLO\n6\n".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        go_on(ioc);
        sent(ioc, "QHELLO G G PTIMEOUT|4 5|AGAINTIMEOUT|HELLO 6 G");
        waits_for_the_event(ioc);
        let read = holds_read(ioc);
        go_on(ioc);
        ioc.in_a_read();
        let next = holds_read(ioc);
        read.send(()).unwrap();
        ioc.in_a_read();
        // the `in` asks for more, which a port without a connection refuses
        drop(LowBand::all(1));
        next.send(()).unwrap();
        shows_all(ioc, 2, &["4", "6"]).await;
        polls(ioc);
    });
}

/// What has `begun` before the output is no part of the answer, whose end the
/// port may tell alone.
fn an_answer_before_its_end(ends: Ends, begun: &'static str, values: &[&str]) {
    let init = "out \"G\"; event(4) 100000; in \"HELLO\";";
    at_an_owed_init(ends, init, async |ioc| {
        piece(ioc, begun);
        go_on(ioc);
        sent(ioc, "QHELLO G G");
        waits_for_the_event(ioc);
        pieces(ioc, &["HELLO", "\n"]);
        go_on(ioc);
        shows_all(ioc, 2, values).await;
        polls(ioc);
        piece(ioc, "5\n");
        shows_all(ioc, 2 + values.len(), &["5"]).await;
    });
}

fn an_answer_before_its_end_behind_a_prompt(ends: Ends) {
    an_answer_before_its_end(ends, ">", &[]);
}

fn an_answer_before_its_end_behind_a_line_begun(ends: Ends) {
    an_answer_before_its_end(ends, "3\n4", &["3"]);
}

fn a_line_begun_in_an_init_that_goes_on(ends: Ends) {
    goes_on_behind_a_line_begun(ends, "HELLO");
}

/// The read of an `in` brings no more than the end of the line begun.
fn a_read_of_the_end_of_a_line_begun(ends: Ends) {
    let pieces = "4\n5|\n|HELLO\n6\n";
    gives(ends, "in \"HELLO\";", pieces, &["4", "5", "6"]);
}

/// The time of the line begun ends without an input, not with an empty one.
#[test]
fn a_line_begun_is_no_empty_answer() {
    if crate::common::ran_in_own_process() {
        return;
    }
    goes_on_behind_a_line_begun(Ends::OfPort, "%*s");
}

/// With no time to wait for an answer a line begun still has its own.
#[test]
fn a_line_begun_with_no_reply_timeout() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let times = "ReplyTimeout = 0; ReadTimeout = 100000;";
    let init = "event(4) 100000; in \"HELLO\";";
    let pieces = "PAUSE|2\n|HELLO\n";
    answered(Ends::OfPort, times, init, pieces, async |ioc| {
        at_the_init(ioc);
        piece(ioc, "1");
        go_on(ioc);
        shows_all(ioc, 2, &["12"]).await;
    });
}

/// `H` has the bus as the `@init` is owed; `begin` comes before its output.
fn begun_before_the_lock(ends: Ends, init: &str, go: impl AsyncFnOnce(&Ioc)) {
    let records = format!("{IO_INTR} {H}");
    let protocol = format!(
        "h {{ out \"H\"; event(5) 100000; }}
         p {{ {SLOW} in \"%s\"; @init {{ out \"F\"; {init} }} }}"
    );
    with_lines_and(ends, &records, &protocol, async |ioc| {
        no_auto_connect(ioc);
        polls(ioc);
        ioc.put("H", "PROC", "1");
        sent(ioc, "F H");
        ioc.driver(reconnect);
        wait_until("the @init", || ioc.report("REC", "LockPending"));
        piece(ioc, "3\n4");
        go(ioc).await;
        ioc.until("REC", "4").await;
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC.SEVR"), "0");
    });
}

fn a_line_before_the_lock(ends: Ends) {
    begun_before_the_lock(ends, "", async |ioc| {
        piece(ioc, "\n");
        release(ioc);
    });
}

/// Only the end of the line comes while the `@init` waits for the bus.
fn a_line_that_ends_before_the_lock(ends: Ends) {
    let records = format!("{IO_INTR} {H}");
    let protocol = "h { out \"H\"; event(2) 100000; }
        p { in \"%s\"; event(4) 100000; @init { out \"F\"; event(4) 100000; } }";
    with_lines_and(ends, &records, protocol, async |ioc| {
        no_auto_connect(ioc);
        polls(ioc);
        piece(ioc, "0\n");
        at_the_event(ioc);
        ioc.put("H", "PROC", "1");
        sent(ioc, "F H");
        ioc.driver(reconnect);
        piece(ioc, "3\n4");
        go_on(ioc);
        wait_until("the @init", || ioc.report("REC", "LockPending"));
        piece(ioc, "\n");
        ioc.driver(|port| port.interrupts().notify(event(2)));
        sent(ioc, "F H F");
        ioc.until("N", "1").await;
        at_the_init(ioc);
        piece(ioc, "5\n");
        go_on(ioc);
        shows_all(ioc, 2, &["3", "4", "5"]).await;
    });
}

fn a_line_that_ends_behind_the_output(ends: Ends) {
    begun_before_the_lock(ends, "event(4) 100000;", async |ioc| {
        release(ioc);
        sent(ioc, "F H F");
        at_the_init(ioc);
        piece(ioc, "\n");
        go_on(ioc);
    });
}

/// `begun` comes before the output of the `@init`, `last` behind it: with an
/// end of its own, which is no input of that and no part of the next line.
fn ends_behind_the_output(
    ends: Ends,
    init: &str,
    begun: impl FnOnce(&Ioc),
    last: &[&'static str],
    values: &[&str],
) {
    ends_behind_the_output_with(ends, SLOW, init, begun, last, values);
}

fn ends_behind_the_output_with(
    ends: Ends,
    times: &str,
    init: &str,
    begun: impl FnOnce(&Ioc),
    last: &[&'static str],
    values: &[&str],
) {
    let init = format!("out \"F\"; event(4) 100000; {init}");
    at_an_owed_init_with(ends, times, &init, async |ioc| {
        begun(ioc);
        go_on(ioc);
        sent(ioc, "QHELLO F F");
        at_the_init(ioc);
        pieces(ioc, last);
        go_on(ioc);
        shows_all(ioc, 2, values).await;
    });
}

fn a_line_behind_one_that_ends_behind_the_output(ends: Ends) {
    let begun = |ioc: &Ioc| piece(ioc, "3\n4");
    ends_behind_the_output(ends, "", begun, &["\n", "5\n"], &["3", "4", "5"]);
}

fn an_answer_behind_the_end_of_a_line_begun(ends: Ends) {
    let begun = |ioc: &Ioc| piece(ioc, "3\n4");
    let last = ["\n", "HELLO\n", "5\n"];
    ends_behind_the_output(ends, "in \"HELLO\";", begun, &last, &["3", "4", "5"]);
}

/// A device with a prompt: `prompts[i]` comes before output `i` of the
/// `@init`, an empty line behind it, and that line answers an `in` that takes
/// an empty one.
fn prompts(ends: Ends, prompts: &[&'static str], any: &str) {
    let run = format!("{SLOW} in \"%s\"; event(4) 100000;");
    let steps = vec![format!("out \"P\"; in \"{any}\";"); prompts.len()];
    let init = format!("@init {{ {} }}", steps.join(" event(4) 100000; "));
    behind_the_first(ends, &run, &init, async |ioc| {
        ioc.driver(reconnect);
        let mut wire = format!("QHELLO{}", " P".repeat(prompts.len()));
        for prompt in prompts {
            at_the_event(ioc);
            if !prompt.is_empty() {
                piece(ioc, prompt);
            }
            go_on(ioc);
            wire += " P";
            sent(ioc, &wire);
        }
        polls(ioc);
        piece(ioc, "5\n");
        shows_all(ioc, 2, &["5"]).await;
    });
}

fn a_greeting_in_front_of_what_takes_any_text(ends: Ends) {
    prompts(ends, &[">"], "%*s");
}

fn a_greeting_in_front_of_what_reads_any_text(ends: Ends) {
    prompts(ends, &[">"], "%s");
}

fn a_greeting_in_front_of_what_matches_any_text(ends: Ends) {
    prompts(ends, &[">"], "%*/.*/");
}

fn a_greeting_in_front_of_two_steps(ends: Ends) {
    prompts(ends, &[">", ">"], "%*s");
}

/// Without a greeting only the second answer finds a line begun.
fn a_prompt_in_front_of_the_second_step(ends: Ends) {
    prompts(ends, &["", ">"], "%*s");
}

/// Lines that the port ends are lost all together, which leaves no line begun.
#[test]
fn a_line_behind_the_end_of_one_too_long() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let begun = |ioc: &Ioc| held(ioc, || ioc.driver(|port| too_much(port, "3\n4", "x")));
    let values = ["3", "LOST", "5"];
    ends_behind_the_output(Ends::OfProtocol, "", begun, &["\n", "5\n"], &values);
}

fn a_line_in_three_pieces_around_the_output(ends: Ends) {
    let begun = |ioc: &Ioc| piece(ioc, "3\n4");
    let last = ["5", "\n", "HELLO\n", "6\n"];
    ends_behind_the_output(ends, "in \"HELLO\";", begun, &last, &["3", "45", "6"]);
}

/// With no line begun an end alone ends none: that before it has its own.
fn an_end_behind_a_line_that_has_one(ends: Ends) {
    let begun = |ioc: &Ioc| piece(ioc, "3\n4\n");
    let values: &[&str] = match ends {
        Ends::OfProtocol => &["3", "4", "", "5"],
        Ends::OfPort => &["3", "4", "5"],
    };
    ends_behind_the_output(ends, "", begun, &["\n", "5\n"], values);
}

const SHORT: &str = "ReplyTimeout = 100000; ReadTimeout = 100;";

/// The ReadTimeout of [`SHORT`] goes by with no input.
fn silence(ioc: &Ioc) {
    silence_of(Duration::from_millis(100));
    ioc.driver(Ioc::port_idle);
}

/// The look for what came before is due before this timer, on the same band.
/// It is not waited for: an `@init` may hold the port.
pub(super) fn silence_of(age: Duration) {
    let (over, is_over) = channel();
    let timer = async move { over.send(()).unwrap() };
    drop(spawn_background_after(CallbackPriority::Low, age, timer));
    is_over.recv_timeout(FACT_BUDGET).unwrap();
}

/// A line cut is over with the device's silence, so an end alone that comes
/// later is not its end.
fn an_end_behind_a_cut_line_and_silence(ends: Ends) {
    let protocol = "p { ReplyTimeout = 100000; ReadTimeout = 2000; in \"%s\"; event(4) 100000; }";
    with_lines_and(ends, IO_INTR, protocol, async |ioc| {
        polls(ioc);
        held(ioc, || ioc.driver(|port| too_much(port, "x", "x")));
        ioc.until("N", "1").await;
        polls(ioc);
        silence_of(Duration::from_millis(2000));
        ioc.driver(Ioc::port_idle);
        pieces(ioc, &["\n", "5\n"]);
        shows_all(ioc, 2, &["5"]).await;
    });
}

fn an_end_behind_a_line_begun_and_silence(ends: Ends) {
    let begun = |ioc: &Ioc| {
        piece(ioc, "3\n4");
        silence(ioc);
    };
    let last = ["\n", "5\n"];
    ends_behind_the_output_with(ends, SHORT, "", begun, &last, &["3", "4", "5"]);
}

fn a_line_behind_a_line_begun_and_silence(ends: Ends) {
    let begun = |ioc: &Ioc| {
        piece(ioc, "3\n4");
        silence(ioc);
    };
    // where the port ends the lines a silence alone ends the input
    let seen: &[&str] = match ends {
        Ends::OfProtocol => &["3", "45"],
        Ends::OfPort => &["3", "4", "5"],
    };
    ends_behind_the_output_with(ends, SHORT, "", begun, &["5\n"], seen);
}

/// The rest came at once, but nobody read the port.
fn the_rest_of_a_line_that_waits_in_the_port(ends: Ends) {
    let init = "out \"F\"; event(4) 100000; out \"QHELLO\"; in \"HELLO\";";
    at_an_owed_init_with(ends, SHORT, init, async |ioc| {
        let begun = Instant::now();
        piece(ioc, "3\n4");
        let data = b"P5\n".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        in_the_pause(begun, Duration::from_millis(100));
        silence(ioc);
        go_on(ioc);
        sent(ioc, "QHELLO F QHELLO P5 F");
        at_the_init(ioc);
        go_on(ioc);
        shows_all(ioc, 2, &["3", "45"]).await;
        polls(ioc);
        piece(ioc, "6\n");
        shows_all(ioc, 4, &["6"]).await;
    });
}

/// `begun`, silence, and an end alone, called back while the `@init` waits
/// with a read held.
fn an_end_behind_silence(init: &str, begun: &'static str, then: impl AsyncFnOnce(&Ioc)) {
    at_an_owed_init_with(Ends::OfPort, SHORT, init, async |ioc| {
        piece(ioc, begun);
        silence(ioc);
        let read = holds_read(ioc);
        go_on(ioc);
        ioc.in_a_read();
        ioc.driver(|port| {
            port.interrupts().notify(InterruptValue {
                eom_reason: EomReason::END,
                ..octet("")
            })
        });
        read.send(()).unwrap();
        then(ioc).await;
    });
}

/// The end comes late, while the `@init` waits for an answer that may be empty.
#[test]
fn an_end_behind_silence_ahead_of_the_answer() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "out \"PHELLO\"; in \"%*s\";";
    an_end_behind_silence(init, "3\n4", async |ioc| {
        shows_all(ioc, 2, &["3", "4"]).await;
        polls(ioc);
        piece(ioc, "5\n");
        shows_all(ioc, 4, &["5"]).await;
    });
}

/// The `in` asks for an empty line, so the end is its answer.
#[test]
fn an_end_behind_a_prompt_and_silence() {
    if crate::common::ran_in_own_process() {
        return;
    }
    an_end_behind_silence("out \"Q\"; in \"\";", ">", async |ioc| {
        polls(ioc);
        piece(ioc, "5\n");
        shows_all(ioc, 2, &["5"]).await;
    });
}

/// The answer without text comes behind a prompt without an end: the `in` asks
/// for an empty line.
fn an_empty_answer_behind_a_prompt(ends: Ends) {
    at_an_owed_init(ends, "out \"P\"; in \"\";", async |ioc| {
        piece(ioc, ">");
        go_on(ioc);
        polls(ioc);
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        assert_eq!(ioc.get("REC.SEVR"), "0");
    });
}

fn an_empty_answer_behind_a_prompt_and_silence(ends: Ends) {
    let init = "out \"Q\"; in \"\";";
    at_an_owed_init_with(ends, SHORT, init, async |ioc| {
        piece(ioc, ">");
        silence(ioc);
        go_on(ioc);
        polls(ioc);
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        assert_eq!(ioc.get("REC.SEVR"), "0");
    });
}

/// The end came at once and stands in front of the answer. `ReadTimeout` is
/// long, as the `@init` gets to its `event` in between.
#[test]
fn an_end_and_silence_and_an_answer() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let times = "ReplyTimeout = 100000; ReadTimeout = 5000;";
    let init = "out \"F\"; event(4) 100000; in \"%*s\";";
    at_an_owed_init_with(Ends::OfPort, times, init, async |ioc| {
        piece(ioc, "3\n4");
        go_on(ioc);
        sent(ioc, "QHELLO F F");
        at_the_init(ioc);
        piece(ioc, "\n");
        silence_of(Duration::from_millis(5000));
        pieces(ioc, &["HELLO\n", "5\n"]);
        go_on(ioc);
        shows_all(ioc, 2, &["3", "4", "5"]).await;
    });
}

/// What came behind the output may be asked for: it stays one input, and the
/// line begun before it is not over.
fn a_line_with_silence_in_its_rest(ends: Ends) {
    let init = "out \"F\"; event(4) 100000;";
    at_an_owed_init_with(ends, SHORT, init, async |ioc| {
        let begun = Instant::now();
        piece(ioc, "3\n4");
        go_on(ioc);
        sent(ioc, "QHELLO F F");
        at_the_init(ioc);
        piece(ioc, "5");
        in_the_pause(begun, Duration::from_millis(100));
        silence_of(Duration::from_millis(100));
        piece(ioc, "6\n");
        go_on(ioc);
        shows_all(ioc, 2, &["3", "456"]).await;
    });
}

fn a_line_that_ends_behind_the_init(ends: Ends) {
    begun_before_the_lock(ends, "", async |ioc| {
        release(ioc);
        sent(ioc, "F H F");
        polls(ioc);
        piece(ioc, "\n");
    });
}

/// What is old and what is new are no one input.
fn a_line_begun_behind_an_old_one(ends: Ends) {
    let init = "@init { event(4) 100000; out \"F\"; event(4) 100000; }";
    behind_a_line(ends, init, async |ioc| {
        piece(ioc, "1\n2\n");
        ioc.driver(reconnect);
        go_on(ioc);
        ioc.until("N", "1").await;
        at_the_init(ioc);
        piece(ioc, "3\n4");
        let data = b"P5\n|".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        go_on(ioc);
        sent(ioc, "QHELLO F P5 |F");
        at_the_init(ioc);
        go_on(ioc);
        shows_all(ioc, 2, &["1", "2", "3", "45"]).await;
    });
}

/// To a record that asks, all that is unread is old.
fn a_poll_behind_unread_lines(ends: Ends) {
    let protocol = "WriteTimeout = 0; p { out \"B\"; in \"%s\"; }";
    with_lines(ends, protocol, async |ioc| {
        let data = b"P1\n|2\n|3\n".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        ioc.put("REC", "PROC", "1");
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC"), "HELLO");
    });
}

both_ends! {
    a_loss_behind_a_line_begun
    an_error_behind_a_line_begun
    a_reconnect_behind_a_line_begun
    no_answer_after_a_reconnect_behind_a_line_begun
    a_line_begun_in_an_init_that_goes_on
    an_answer_before_its_end_behind_a_prompt
    an_answer_before_its_end_behind_a_line_begun
    a_read_of_the_end_of_a_line_begun
    too_much_around_an_output
    a_line_before_the_lock
    a_line_that_ends_before_the_lock
    a_line_that_ends_behind_the_output
    a_line_behind_one_that_ends_behind_the_output
    an_answer_behind_the_end_of_a_line_begun
    a_greeting_in_front_of_what_takes_any_text
    a_greeting_in_front_of_what_reads_any_text
    a_greeting_in_front_of_what_matches_any_text
    a_greeting_in_front_of_two_steps
    a_prompt_in_front_of_the_second_step
    a_line_in_three_pieces_around_the_output
    an_end_behind_a_line_that_has_one
    an_end_behind_a_cut_line_and_silence
    an_end_behind_a_line_begun_and_silence
    a_line_behind_a_line_begun_and_silence
    the_rest_of_a_line_that_waits_in_the_port
    an_empty_answer_behind_a_prompt
    an_empty_answer_behind_a_prompt_and_silence
    a_line_with_silence_in_its_rest
    a_line_that_ends_behind_the_init
    a_line_begun_behind_an_old_one
    a_poll_behind_unread_lines
}

/// Another protocol reads `pieces` as the new connection comes: the record has
/// each piece by callback, and its `@init` finds the lines that one left.
fn another_protocol_leaves(ends: Ends, pieces: &str, init: &str, go: impl AsyncFnOnce(&Ioc)) {
    let run = "in \"%s\"; event(4) 100000;";
    let h = format!("h {{ ExtraInput = Ignore; out \"{pieces}\"; in \"%s\"; }}");
    let first = format!("{h} p {{ {run} @init {{ out \"QHELLO\"; }} }}");
    with_lines_and(ends, &[CYCLE, H].concat(), &first, async |ioc| {
        let protocol = ends.settings(&format!("{h} p {{ {run} {init} }}"));
        ioc.reload("REC", &protocol, "").output();
        listens(ioc);
        ioc.put("H", "PROC", "1");
        go(ioc).await;
    });
}

fn what_another_protocol_leaves(ends: Ends, pieces: &str, init: &str, values: &[&str]) {
    another_protocol_leaves(ends, pieces, init, async |ioc| {
        shows_all(ioc, 1, values).await;
    });
}

fn lines_that_another_protocol_leaves(ends: Ends) {
    let pieces = "PAGAIN1\\n|2\\n3\\n4\\n|HELLO\\n5";
    what_another_protocol_leaves(ends, pieces, GREETED, &["1", "2", "3", "4", "5"]);
}

fn an_open_line_that_another_protocol_leaves(ends: Ends) {
    let pieces = "PAGAIN1\\n|2\\n3\\n4|5\\nHELLO\\n6";
    what_another_protocol_leaves(ends, pieces, GREETED, &["1", "2", "3", "45", "6"]);
}

/// The emptying before the `@init`'s output ends between two of the lines.
fn a_line_that_the_emptying_leaves(ends: Ends) {
    let init = "WriteTimeout = 0; @init { out \"PHELLO\\n5\"; in \"HELLO\"; }";
    let pieces = "PAGAIN1\\n|2\\n3\\n\\n4";
    what_another_protocol_leaves(ends, pieces, init, &["1", "2", "3", "", "4", "5"]);
}

/// They take none of the answer's time.
fn an_answer_long_after_what_the_emptying_leaves(ends: Ends) {
    let init = "WriteTimeout = 0; ReplyTimeout = 100000; ReadTimeout = 500;
        @init { out \"PPAUSE|HELLO\\n5\"; in \"HELLO\"; }";
    let pieces = "PAGAIN1\\n|2\\n3\\n4";
    what_another_protocol_leaves(ends, pieces, init, &["1", "2", "3", "4", "5"]);
}

/// A time-out gives what is left of a line again. The line is no answer.
fn no_answer_behind_what_the_emptying_leaves(ends: Ends) {
    let init = format!("{SLOW} WriteTimeout = 0; @init {{ out \"S\"; in \"HELLO\"; }}");
    let pieces = "PAGAIN1\\n|2\\n3\\n45|TIMEOUT|6";
    another_protocol_leaves(ends, pieces, &init, async |ioc| {
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC.STAT"), CALC);
        shows_all(ioc, 2, &["1", "2", "3", "456"]).await;
    });
}

/// A driver that calls its input back itself may do so behind the read.
fn lines_read_before_their_callback(ends: Ends) {
    let run = "in \"%s\"; event(4) 100000;";
    hears(ends, run, GREETED, async |ioc, reload| {
        reload.output();
        listens(ioc);
        ioc.driver(Ioc::port_idle);
        let data = b"UHELLO\n5\n|NOTHING".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        ioc.driver(reconnect);
        shows_all(ioc, 1, &["5"]).await;
        piece(ioc, "6\n");
        shows_all(ioc, 2, &["6"]).await;
        ioc.driver(Ioc::port_idle);
    });
}

/// Reads of nothing, each called a success, come before the answer.
fn a_late_answer_from_a_driver_that_never_times_out(ends: Ends) {
    let run = "in \"%s\"; event(4) 100000;";
    hears(ends, run, GREETED, async |ioc, reload| {
        reload.output();
        listens(ioc);
        ioc.driver(Ioc::port_idle);
        let data = b"UNOTHING|NOTHING|HELLO\n5\n|NOTHING".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        ioc.driver(reconnect);
        shows_all(ioc, 1, &["5"]).await;
        ioc.driver(Ioc::port_idle);
    });
}

/// A poll ends behind its input, too.
fn a_poll_of_a_driver_that_never_times_out(ends: Ends) {
    let run = "PollPeriod = 10; in \"%s\"; event(4) 100000;";
    hears(ends, run, "", async |ioc, reload| {
        reload.output();
        listens(ioc);
        ioc.driver(Ioc::port_idle);
        let data = b"P7\n|NOTHING".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        shows_all(ioc, 1, &["7"]).await;
        ioc.driver(Ioc::port_idle);
    });
}

/// Nothing at all comes, and the driver never calls that a time-out.
fn no_answer_from_a_driver_that_never_times_out(ends: Ends) {
    let run = "in \"%s\"; event(4) 100000;";
    let init = "ReplyTimeout = 500; @init { in \"HELLO\"; }";
    hears(ends, run, init, async |ioc, reload| {
        reload.output();
        listens(ioc);
        ioc.driver(Ioc::port_idle);
        let data = b"UNOTHING".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        let begun = Instant::now();
        ioc.driver(reconnect);
        in_the_pause(begun, Duration::from_millis(500));
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC.STAT"), TIMEOUT);
        piece(ioc, "1\n");
        shows_all(ioc, 2, &["1"]).await;
        ioc.driver(Ioc::port_idle);
    });
}

/// The `in` of H alone hears `pieces`.
fn h_reads(ends: Ends, settings: &str, pieces: &str, go: impl AsyncFnOnce(&Ioc)) {
    let protocol = format!("h {{ {settings} in \"%s\"; }} p {{ in \"%s\"; }}");
    with_lines_and(ends, &[PASSIVE, H].concat(), &protocol, async |ioc| {
        let data = format!("Q{pieces}").into_bytes();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        go(ioc).await;
    });
}

async fn h_is(ioc: &Ioc, value: &str) {
    ioc.put("H", "PROC", "1");
    ioc.until("H", value).await;
    ioc.until("H.SEVR", "0").await;
}

/// The ReplyTimeout begins with the `in`, and only input ends it.
fn no_read_timeout_at_a_driver_that_never_times_out(ends: Ends) {
    let settings = "ReplyTimeout = 100000; ReadTimeout = 0;";
    let pieces = "NOTHING|NOTHING|NOTHING|5\n";
    h_reads(ends, settings, pieces, async |ioc| {
        h_is(ioc, "5").await;
        assert!(*ioc.read_time.lock().unwrap() < Duration::from_secs(100));
    });
}

/// What comes after the end is the next `in`'s.
fn no_reply_timeout_at_a_driver_that_never_times_out(ends: Ends) {
    h_reads(ends, "ReplyTimeout = 0;", "NOTHING|5\n", async |ioc| {
        ioc.put("H", "PROC", "1");
        ioc.until("H.STAT", TIMEOUT).await;
        assert_eq!(ioc.get("H"), "");
        h_is(ioc, "5").await;
    });
}

/// The read began in time.
fn an_answer_at_the_end_of_its_time_from_a_driver_that_never_times_out(ends: Ends) {
    h_reads(ends, "ReplyTimeout = 500;", "5\n", async |ioc| {
        let read = holds_read(ioc);
        let begun = || ioc.go.lock().unwrap().is_none();
        // under load the port may have no turn for it in time
        while !begun() {
            ioc.put("H", "PROC", "1");
            wait_until("the read", || begun() || ioc.get("H.PACT") == "0");
        }
        let since = Instant::now();
        // not-a-wait: how long the read takes, past the ReplyTimeout
        wait_until("the end", || since.elapsed() >= Duration::from_millis(600));
        read.send(()).unwrap();
        ioc.until("H", "5").await;
        ioc.until("H.SEVR", "0").await;
    });
}

/// Then the ReadTimeout counts, from the input on. Each `NOTHING` takes 1 ms.
fn the_rest_of_a_line_from_a_driver_that_never_times_out(ends: Ends) {
    let settings = "ReplyTimeout = 500; ReadTimeout = 100000;";
    let pieces = format!("1|{}2\n", "NOTHING|".repeat(700));
    h_reads(ends, settings, &pieces, async |ioc| h_is(ioc, "12").await);
}

/// The port's own terminator lets `5` be a whole input.
fn no_rest_of_a_line_from_a_driver_that_never_times_out(ends: Ends) {
    let settings = "ReplyTimeout = 100000; ReadTimeout = 50;";
    h_reads(ends, settings, "5|NOTHING", async |ioc| match ends {
        Ends::OfProtocol => {
            ioc.put("H", "PROC", "1");
            ioc.until("H.STAT", READ).await;
        }
        Ends::OfPort => h_is(ioc, "5").await,
    });
}

fn max_input_from_a_driver_that_never_times_out(ends: Ends) {
    let settings = "MaxInput = 3; ReplyTimeout = 100000; ReadTimeout = 100000;";
    let pieces = "NOTHING|1|NOTHING|23|NOTHING";
    h_reads(ends, settings, pieces, async |ioc| h_is(ioc, "123").await);
}

/// `asks_it` makes the record read; the driver's thread calls `text` back then.
fn hears_in_a_read_without_end(
    ends: Ends,
    asks_it: fn(&Ioc),
    text: &'static str,
    then: impl AsyncFnOnce(&Ioc),
) {
    let (run, init) = ("in \"%s\";", "@init { in \"HELLO\"; }");
    let run = format!("{SHORT} {run}");
    hears(ends, &run, init, async |ioc, reload| {
        reload.output();
        listens(ioc);
        ioc.driver(Ioc::port_idle);
        silence(ioc);
        let data = b"UNOTHING".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        let before = ioc.reads.load(Ordering::Relaxed);
        asks_it(ioc);
        let reads = || ioc.reads.load(Ordering::Relaxed) > before;
        wait_until("a read of the record", reads);
        piece(ioc, text);
        then(ioc).await;
        ioc.driver(Ioc::port_idle);
    });
}

/// The end of its I/O Intr run processes the record.
fn asks_as_it_hears(ioc: &Ioc) {
    ioc.db_put("REC", "SCAN", "Passive");
}

fn a_line_at_a_driver_that_never_times_out(ends: Ends) {
    hears_in_a_read_without_end(ends, asks_as_it_hears, "5\n", async |ioc| {
        ioc.until("REC", "5").await;
    });
}

/// The time of the line begun ends the read. The port's own terminator lets
/// `5` be a whole input.
#[test]
fn a_line_begun_at_a_driver_that_never_times_out() {
    if crate::common::ran_in_own_process() {
        return;
    }
    hears_in_a_read_without_end(Ends::OfProtocol, asks_as_it_hears, "5", async |ioc| {
        ioc.until("REC.STAT", READ).await;
    });
}

/// The first read gives nothing while a line is on its way to the record.
fn an_answer_behind_a_line_from_a_driver_that_never_times_out(ends: Ends) {
    at_an_owed_init(ends, "in \"HELLO\";", async |ioc| {
        let data = b"U|NOTHING".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        let read = holds_read(ioc);
        go_on(ioc);
        ioc.in_a_read();
        held(ioc, || {
            piece(ioc, "4\n");
            read.send(()).unwrap();
            ioc.driver(Ioc::port_idle);
        });
        piece(ioc, "HELLO\n");
        shows_all(ioc, 2, &["4"]).await;
        ioc.driver(Ioc::port_idle);
    });
}

/// The next run's poll is queued behind the read of the `@init`.
fn only_an_answer_from_a_driver_that_never_times_out(ends: Ends) {
    // held, as the port connects by itself too: the read of that `@init` would
    // keep the port from our Connect
    let go = |ioc: &Ioc| ioc.while_held("REC", || ioc.driver(reconnect));
    hears_in_a_read_without_end(ends, go, "HELLO\n", async |ioc| {
        ioc.driver(Ioc::port_idle);
        piece(ioc, "1\n");
        ioc.until("REC", "1").await;
    });
}

both_ends! {
    lines_read_before_their_callback
    a_late_answer_from_a_driver_that_never_times_out
    a_poll_of_a_driver_that_never_times_out
    no_answer_from_a_driver_that_never_times_out
    no_read_timeout_at_a_driver_that_never_times_out
    no_reply_timeout_at_a_driver_that_never_times_out
    an_answer_at_the_end_of_its_time_from_a_driver_that_never_times_out
    the_rest_of_a_line_from_a_driver_that_never_times_out
    no_rest_of_a_line_from_a_driver_that_never_times_out
    max_input_from_a_driver_that_never_times_out
    a_line_at_a_driver_that_never_times_out
    an_answer_behind_a_line_from_a_driver_that_never_times_out
    only_an_answer_from_a_driver_that_never_times_out
    lines_that_another_protocol_leaves
    an_open_line_that_another_protocol_leaves
    a_line_that_the_emptying_leaves
    an_answer_long_after_what_the_emptying_leaves
    no_answer_behind_what_the_emptying_leaves
}

/// A read of the `@init`'s `in` is under way as `comes` has an `in` begin anew,
/// and gives `pieces` while the record is `held`, or once it is past that. The
/// device sends them only once.
fn begun_anew(
    ends: Ends,
    init: &str,
    comes: fn(&Ioc),
    while_held: bool,
    pieces: &str,
    values: &[&str],
) {
    at_an_init(ends, SLOW, init, two_lines, async |ioc| {
        answers(ioc, pieces);
        let read = holds_read(ioc);
        go_on(ioc);
        ioc.in_a_read();
        finds_the_read(ioc, comes, while_held, read);
        both_end(ioc, TWO_LINES, pieces);
        goes_on(ioc, values).await;
    });
}

/// The `@init` a reconnect owes; `first` answers that of the reload.
fn at_an_init(ends: Ends, settings: &str, init: &str, first: fn(&Ioc), go: impl AsyncFnOnce(&Ioc)) {
    let run = format!("{settings} in \"%s\"; event(4) 100000;");
    let init = format!("@init {{ event(4) 100000; {init} out \"S\"; }}");
    hears(ends, &run, &init, async |ioc, reload| {
        waits_for_the_event(ioc);
        first(ioc);
        reload.output();
        listens(ioc);
        ioc.driver(reconnect);
        at_the_init(ioc);
        go(ioc).await;
    });
}

/// `pieces` for the reads to bring.
fn answers(ioc: &Ioc, pieces: &str) {
    let data = format!("Q{pieces}").into_bytes();
    asks(ioc, [RequestOp::OctetWrite { data }]);
}

const TWO_LINES: &str = "HELLO\n|WORLD\n";

fn two_lines(ioc: &Ioc) {
    answers(ioc, TWO_LINES);
    go_on(ioc);
}

/// `comes`, and then what `read` brings, before the record has had it if
/// `while_held`.
fn finds_the_read(ioc: &Ioc, comes: fn(&Ioc), while_held: bool, read: Sender<()>) {
    if while_held {
        held(ioc, || {
            comes(ioc);
            read.send(()).unwrap();
            ioc.driver(Ioc::port_idle);
        });
    } else {
        held(ioc, || comes(ioc));
        // the record has had it, and its `in` waits anew
        drop(LowBand::all(1));
        read.send(()).unwrap();
    }
}

/// Both `@init`s are over, the answers to them `first` and `pieces`.
fn both_end(ioc: &Ioc, first: &str, pieces: &str) {
    let wire = format!("QHELLO\nQ{first}S\nQ{pieces}S");
    sent(ioc, &wire.replace('\n', " "));
}

/// The record has the `values`, and then its next line.
async fn goes_on(ioc: &Ioc, values: &[&str]) {
    shows_all(ioc, 1, values).await;
    polls(ioc);
    piece(ioc, "last\n");
    shows_all(ioc, 1 + values.len(), &["last"]).await;
}

const HEARS: &str = "in \"HELLO\";";
const HEARS_TWO: &str = "in \"HELLO\"; in \"WORLD\";";

fn a_line(ioc: &Ioc) {
    piece(ioc, "9\n");
}

fn the_answer(ioc: &Ioc) {
    piece(ioc, "HELLO\n");
}

fn a_loss(ioc: &Ioc) {
    ioc.driver(|port| too_much(port, "x", "x\n"));
}

fn an_answer_behind_a_line_that_began_the_in_anew(ends: Ends) {
    begun_anew(ends, HEARS, a_line, false, "HELLO\n", &["9"]);
}

fn an_answer_as_a_line_begins_the_in_anew(ends: Ends) {
    begun_anew(ends, HEARS, a_line, true, "HELLO\n", &["9"]);
}

fn an_answer_behind_a_loss_that_began_the_in_anew(ends: Ends) {
    begun_anew(ends, HEARS, a_loss, false, "HELLO\n", &["LOST"]);
}

fn an_answer_as_a_loss_begins_the_in_anew(ends: Ends) {
    begun_anew(ends, HEARS, a_loss, true, "HELLO\n", &["LOST"]);
}

/// The rest of the answer comes to the read of the `in` begun anew.
fn an_answer_in_two_pieces_to_an_in_begun_anew(ends: Ends) {
    begun_anew(ends, HEARS, a_line, false, "HEL|PAUSE|LO\n", &["9"]);
}

fn an_answer_in_two_pieces_as_the_in_begins_anew(ends: Ends) {
    begun_anew(ends, HEARS, a_line, true, "H|PAUSE|ELLO\n", &["9"]);
}

/// The driver calls the first answer back, and the read brings the second.
fn an_answer_to_the_next_in(ends: Ends) {
    begun_anew(ends, HEARS_TWO, the_answer, false, "WORLD\n", &[]);
}

fn an_answer_as_the_next_in_begins(ends: Ends) {
    begun_anew(ends, HEARS_TWO, the_answer, true, "WORLD\n", &[]);
}

/// No `in` waits any more.
fn a_line_behind_the_answer_of_the_driver(ends: Ends) {
    begun_anew(ends, HEARS, the_answer, false, "WORLD\n", &[]);
}

fn a_line_as_the_driver_gives_the_answer(ends: Ends) {
    begun_anew(ends, HEARS, the_answer, true, "WORLD\n", &[]);
}

/// The stream's input is the port's first parameter.
fn a_line_of_another_parameter(ends: Ends) {
    let comes = |ioc: &Ioc| {
        let line = InterruptValue {
            reason: 1,
            ..octet("9\n")
        };
        ioc.driver(move |port| port.interrupts().notify(line));
    };
    begun_anew(ends, HEARS, comes, false, "HELLO\n", &[]);
}

/// The loss has the beginning of the first answer, and none has its rest.
fn begun_behind_a_beginning(ends: Ends, while_held: bool) {
    const PIECES: &str = "H|ELLO\n|HELLO\n";
    at_an_init(ends, SLOW, HEARS, two_lines, async |ioc| {
        answers(ioc, PIECES);
        let beginning = holds_read(ioc);
        go_on(ioc);
        ioc.in_a_read();
        let read = holds_read(ioc);
        beginning.send(()).unwrap();
        ioc.in_a_read();
        finds_the_read(ioc, a_loss, while_held, read);
        both_end(ioc, TWO_LINES, PIECES);
        goes_on(ioc, &["LOST"]).await;
    });
}

fn an_answer_behind_the_rest_of_one_that_a_loss_broke_off(ends: Ends) {
    begun_behind_a_beginning(ends, false);
}

fn an_answer_as_a_loss_breaks_one_off(ends: Ends) {
    begun_behind_a_beginning(ends, true);
}

/// A loss begins the third `in` between the two pieces of the second's answer.
fn begun_anew_between_two_pieces(ends: Ends, while_held: bool, pieces: &str) {
    at_an_init(ends, SLOW, HEARS_TWO, two_lines, async |ioc| {
        answers(ioc, pieces);
        let beginning = holds_read(ioc);
        go_on(ioc);
        ioc.in_a_read();
        let begins = || {
            the_answer(ioc);
            let rest = holds_read(ioc);
            beginning.send(()).unwrap();
            ioc.in_a_read();
            rest
        };
        if while_held {
            held(ioc, || finds_the_read(ioc, a_loss, true, begins()));
        } else {
            let rest = begins();
            finds_the_read(ioc, a_loss, false, rest);
        }
        both_end(ioc, TWO_LINES, pieces);
        goes_on(ioc, &["LOST"]).await;
    });
}

/// The second `in` had the beginning, and none has its rest.
fn an_answer_behind_the_rest_of_one_begun_anew(ends: Ends) {
    begun_anew_between_two_pieces(ends, false, "WOR|LD\n|WORLD\n");
}

/// The record has not had the beginning when the rest is there.
fn an_answer_in_two_pieces_around_a_loss(ends: Ends) {
    begun_anew_between_two_pieces(ends, true, "WOR|LD\n");
}

/// The read has a line, then the port's connection opens anew inside it: the
/// line is no input of the new one, whose `@init` begins with an `in`.
fn a_line_of_the_connection_before(ends: Ends) {
    let run = format!("{SLOW} in \"%s\"; event(4) 100000;");
    greeted(ends, &run, async |ioc| {
        listens(ioc);
        // the first poll is over, so that it is not the read held
        ioc.driver(Ioc::port_idle);
        let pieces = "8\n|AGAINTIMEOUT|HELLO\n";
        answers(ioc, pieces);
        let read = holds_read(ioc);
        // held, as the port connects by itself too: the `in` would be ahead of ours
        ioc.while_held("REC", || ioc.driver(reconnect));
        ioc.in_a_read();
        finds_the_read(ioc, a_line, true, read);
        sent(ioc, &format!("QHELLO\nS\nQ{pieces}S").replace('\n', " "));
        goes_on(ioc, &["9"]).await;
    });
}

/// Of the lines in front of the answer as many bytes as are kept.
fn an_answer_behind_more_than_is_kept(ends: Ends) {
    let lines = format!("{}\n", "x".repeat(128)).repeat(8192);
    let pieces = format!("{lines}|WORLD\n");
    begun_anew(ends, HEARS_TWO, the_answer, true, &pieces, &[]);
}

/// The driver gives the answer, and no `in` waits for what the read finds in
/// the port: the next answer is not behind it.
fn nobody_waits_for_two_lines(ends: Ends, while_held: bool) {
    const FIRST: &str = "HELLO\n|THEN\n";
    const PIECES: &str = "WORLD\n|MORE\n|TIMEOUT|THEN\n";
    let init = "in \"HELLO\"; event(4) 100000; in \"THEN\";";
    let first = |ioc: &Ioc| {
        answers(ioc, FIRST);
        let read = holds_read(ioc);
        go_on(ioc);
        ioc.in_a_read();
        // an early event, for the second wait
        go_on(ioc);
        read.send(()).unwrap();
    };
    at_an_init(ends, SLOW, init, first, async |ioc| {
        answers(ioc, PIECES);
        let read = holds_read(ioc);
        go_on(ioc);
        ioc.in_a_read();
        finds_the_read(ioc, the_answer, while_held, read);
        ioc.driver(Ioc::port_idle);
        at_the_init(ioc);
        go_on(ioc);
        both_end(ioc, FIRST, PIECES);
        goes_on(ioc, &[]).await;
    });
}

fn an_answer_behind_lines_after_the_answer_of_the_driver(ends: Ends) {
    nobody_waits_for_two_lines(ends, false);
}

fn an_answer_behind_lines_as_the_driver_gives_the_answer(ends: Ends) {
    nobody_waits_for_two_lines(ends, true);
}

/// The first byte of the line's end is read alone, and taken back.
fn an_empty_answer(while_held: bool) {
    const FIRST: &str = "HELLO\r\n|\r\n";
    let settings = format!("{SLOW} InTerminator = CR LF;");
    let init = "in \"HELLO\"; in \"\";";
    let first = |ioc: &Ioc| {
        answers(ioc, FIRST);
        go_on(ioc);
    };
    at_an_init(Ends::OfProtocol, &settings, init, first, async |ioc| {
        answers(ioc, "\r\n");
        let read = holds_read(ioc);
        go_on(ioc);
        ioc.in_a_read();
        finds_the_read(ioc, |ioc| piece(ioc, "HELLO\r\n"), while_held, read);
        both_end(ioc, FIRST, "\r\n");
        polls(ioc);
        piece(ioc, "last\r\n");
        shows_all(ioc, 1, &["last"]).await;
    });
}

/// The port ends its reads at the last two bytes of the line's end.
fn an_answer_with_a_long_end(while_held: bool) {
    const FIRST: &str = "HELLO!\r\n|WORLD!\r\n";
    const PIECES: &str = "H|ELLO!\r\n|HELLO!\r\n";
    let settings = format!("{SLOW} InTerminator = \"!\" CR LF;");
    let first = |ioc: &Ioc| {
        answers(ioc, FIRST);
        go_on(ioc);
    };
    at_an_init(Ends::OfProtocol, &settings, HEARS, first, async |ioc| {
        answers(ioc, PIECES);
        let beginning = holds_read(ioc);
        go_on(ioc);
        ioc.in_a_read();
        let read = holds_read(ioc);
        beginning.send(()).unwrap();
        ioc.in_a_read();
        let a_loss = |ioc: &Ioc| ioc.driver(|port| too_much(port, "x", "x!\r\n"));
        finds_the_read(ioc, a_loss, while_held, read);
        both_end(ioc, FIRST, PIECES);
        shows_all(ioc, 1, &["LOST"]).await;
        polls(ioc);
        piece(ioc, "last!\r\n");
        shows_all(ioc, 2, &["last"]).await;
    });
}

#[test]
fn an_answer_with_a_long_end_behind_a_loss() {
    if crate::common::ran_in_own_process() {
        return;
    }
    an_answer_with_a_long_end(false);
}

#[test]
fn an_answer_with_a_long_end_as_a_loss_breaks_one_off() {
    if crate::common::ran_in_own_process() {
        return;
    }
    an_answer_with_a_long_end(true);
}

#[test]
fn an_empty_answer_to_the_next_in() {
    if crate::common::ran_in_own_process() {
        return;
    }
    an_empty_answer(false);
}

#[test]
fn an_empty_answer_as_the_next_in_begins() {
    if crate::common::ran_in_own_process() {
        return;
    }
    an_empty_answer(true);
}

/// `OLD` is put back with the answer in front of it.
fn an_output_drops_what_was_put_back(ends: Ends) {
    let first = |ioc: &Ioc| {
        answers(ioc, "HELLO\n|TIMEOUT|THEN\n");
        go_on(ioc);
    };
    let init = "in \"HELLO\"; out \"T\"; in \"THEN\";";
    at_an_init(ends, SLOW, init, first, async |ioc| {
        let pieces = "HELLO\n|OLD\n|TIMEOUT|TIMEOUT|THEN\n";
        answers(ioc, pieces);
        let read = holds_read(ioc);
        go_on(ioc);
        ioc.in_a_read();
        finds_the_read(ioc, a_line, true, read);
        goes_on(ioc, &["9"]).await;
    });
}

both_ends! {
    a_line_of_another_parameter
    a_line_of_the_connection_before
    an_answer_behind_the_rest_of_one_begun_anew
    an_answer_in_two_pieces_around_a_loss
    an_answer_behind_more_than_is_kept
    an_answer_behind_a_line_that_began_the_in_anew
    an_answer_as_a_line_begins_the_in_anew
    an_answer_behind_a_loss_that_began_the_in_anew
    an_answer_as_a_loss_begins_the_in_anew
    an_answer_in_two_pieces_to_an_in_begun_anew
    an_answer_in_two_pieces_as_the_in_begins_anew
    an_answer_to_the_next_in
    an_answer_as_the_next_in_begins
    a_line_behind_the_answer_of_the_driver
    a_line_as_the_driver_gives_the_answer
    an_answer_behind_the_rest_of_one_that_a_loss_broke_off
    an_answer_as_a_loss_breaks_one_off
    an_answer_behind_lines_after_the_answer_of_the_driver
    an_answer_behind_lines_as_the_driver_gives_the_answer
    an_output_drops_what_was_put_back
}

/// The line begun goes on past the read it came in, which gives nothing.
fn a_read_that_ends_as_the_line_is_asked_for(ends: Ends) {
    let protocol = "p { ReplyTimeout = 100000; ReadTimeout = 300; in \"%s\"; }";
    with_lines_and(ends, IO_INTR, protocol, async |ioc| {
        polls(ioc);
        ioc.driver(Ioc::port_idle);
        let data = b"UTIMEOUT".to_vec();
        asks(ioc, [RequestOp::OctetWrite { data }]);
        let read = holds_read(ioc);
        asks_as_it_hears(ioc);
        ioc.in_a_read();
        piece(ioc, "5");
        silence_of(Duration::from_millis(450));
        read.send(()).unwrap();
        match ends {
            Ends::OfProtocol => ioc.until("REC.STAT", READ).await,
            Ends::OfPort => ioc.until("REC", "5").await,
        }
    });
}

both_ends! { a_read_that_ends_as_the_line_is_asked_for }
