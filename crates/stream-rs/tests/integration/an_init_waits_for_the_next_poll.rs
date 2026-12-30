//! A device that closes each connection for what the `@init` sends has it at
//! the pace of a poll, not at the one asyn connects at: a record that asks the
//! device for nothing but input is told of one connection in that time.

use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::test_block_on;

use asyn_rs::port::PortFlags;
use asyn_rs::request::RequestOp;
use asyn_rs::user::AsynUser;

use super::a_driver_callback_waits_for_no_record::{
    Ioc, event, ioc, ioc_on, reconnect, wait_until,
};
use super::a_reconnect_owes_an_init::{piece, sent, wire};

/// `N` counts the cycles of `REC`.
const LISTENS: &str = r#"
record(stringin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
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
"#;

const POLL: Duration = Duration::from_millis(300);
const POLLS: &str = "PollPeriod = 300; ReplyTimeout = 300;";
/// No poll of its own ends the pause, which is a second then.
const LONG: Duration = Duration::from_secs(1);
const SELDOM: &str = "PollPeriod = 100000; ReplyTimeout = 100000;";

fn with_ioc(records: &str, times: &str, protocol: &str, go: impl AsyncFnOnce(&Ioc)) {
    let protocol = format!("Terminator = LF; {times} p {{ {protocol} }}");
    test_block_on(async {
        go(&ioc(&protocol, records, true, |_| {}).await).await;
    });
}

/// The first is iocInit's, the second behind a connection that lived. Where
/// that one ends before iocInit is through with the record, the pass it asks
/// for comes late, and as no poll it takes a third along.
fn has_each_at_a_poll(records: &str, protocol: &str) {
    let begun = Instant::now();
    with_ioc(records, POLLS, protocol, async |ioc| {
        wait_until("the seventh", || wire(ioc).matches("DROP").count() >= 7);
        assert!(begun.elapsed() >= 4 * POLL, "after {:?}", begun.elapsed());
    });
}

#[test]
fn of_a_record_that_listens() {
    if crate::common::ran_in_own_process() {
        return;
    }
    has_each_at_a_poll(LISTENS, "in \"%s\"; @init { out \"DROP\"; }");
}

#[test]
fn of_a_record_that_listens_with_an_answer() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "in \"%s\"; @init { out \"DROP\"; in \"%s\"; }";
    has_each_at_a_poll(LISTENS, protocol);
}

#[test]
fn of_a_record_at_rest() {
    if crate::common::ran_in_own_process() {
        return;
    }
    has_each_at_a_poll(PASSIVE, "in \"%s\"; @init { out \"DROP\"; }");
}

#[test]
fn of_a_record_at_rest_with_an_answer() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "in \"%s\"; @init { out \"DROP\"; in \"%s\"; }";
    has_each_at_a_poll(PASSIVE, protocol);
}

/// The record has the `@init` of one connection, and the one of a second is
/// still to come.
fn is_put_off(ioc: &Ioc) {
    sent(ioc, "I");
    ioc.driver(reconnect);
    sent(ioc, "I I");
    ioc.driver(reconnect);
}

/// It is sent once, whatever came meanwhile.
fn is_sent_at_the_next(records: &str, times: &str, pause: Duration, meanwhile: fn(&Ioc)) {
    let begun = Instant::now();
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    with_ioc(records, times, protocol, async |ioc| {
        is_put_off(ioc);
        meanwhile(ioc);
        sent(ioc, "I I I");
        assert!(begun.elapsed() >= pause, "after {:?}", begun.elapsed());
        ioc.db_put("REC", "SCAN", "I/O Intr");
        wait_until("the poll", || ioc.report("REC", "AsyncMode"));
        piece(ioc, "last\n");
        ioc.until("REC", "last").await;
        sent(ioc, "I I I");
    });
}

#[test]
fn of_the_second_connection_is_sent_once() {
    if crate::common::ran_in_own_process() {
        return;
    }
    is_sent_at_the_next(LISTENS, POLLS, POLL, |_| ());
}

#[test]
fn of_the_second_connection_is_sent_once_at_rest() {
    if crate::common::ran_in_own_process() {
        return;
    }
    is_sent_at_the_next(PASSIVE, POLLS, POLL, |_| ());
}

/// Each loss takes its connection's `@init` with it.
#[test]
fn of_many_connections_is_sent_once() {
    if crate::common::ran_in_own_process() {
        return;
    }
    is_sent_at_the_next(LISTENS, SELDOM, LONG, |ioc| {
        (0..5).for_each(|_| ioc.driver(reconnect))
    });
}

#[test]
fn of_many_connections_is_sent_once_at_rest() {
    if crate::common::ran_in_own_process() {
        return;
    }
    is_sent_at_the_next(PASSIVE, SELDOM, LONG, |ioc| {
        (0..5).for_each(|_| ioc.driver(reconnect))
    });
}

fn asks(ioc: &Ioc, op: RequestOp) {
    ioc.port.submit_blocking(op, AsynUser::new(0)).unwrap();
}

/// Nothing goes out, though the pause of `is_put_off` is over.
fn sends_no_more(ioc: &Ioc) {
    // absence-window: a timer that still held the `@init` would go off in it.
    std::thread::sleep(LONG + LONG / 2);
    assert_eq!(wire(ioc), "I I ");
}

/// The record is told of the loss at once, and nothing is sent until the
/// device is back.
#[test]
fn is_not_sent_to_a_device_that_is_away() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    with_ioc(LISTENS, SELDOM, protocol, async |ioc| {
        is_put_off(ioc);
        asks(ioc, RequestOp::SetAutoConnect { yes: false });
        let begun = Instant::now();
        asks(ioc, RequestOp::Disconnect);
        wait_until("the loss", || ioc.get("REC.SEVR") == "3");
        let told = begun.elapsed();
        sends_no_more(ioc);
        asks(ioc, RequestOp::Connect);
        sent(ioc, "I I I");
        assert!(told < LONG, "the loss was told after {told:?}");
    });
}

#[test]
fn is_not_sent_to_a_port_that_is_shut_down() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let flags = PortFlags {
        can_block: true,
        destructible: true,
        ..PortFlags::default()
    };
    let protocol = format!("Terminator = LF; {SELDOM} p {{ in \"%s\"; @init {{ out \"I\"; }} }}");
    test_block_on(async {
        let ioc = &ioc_on(flags, &protocol, LISTENS, |_| {}).await;
        is_put_off(ioc);
        asks(ioc, RequestOp::ShutdownPort);
        sends_no_more(ioc);
        let cycles = ioc.get("N");
        // absence-window: a run that started itself anew would show it.
        std::thread::sleep(LONG);
        assert_eq!((ioc.get("N"), wire(ioc)), (cycles, "I I ".to_string()));
    });
}

/// The protocol's reload lets the port go, and the pause with it.
#[test]
fn is_not_sent_by_a_protocol_that_is_gone() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    with_ioc(LISTENS, SELDOM, protocol, async |ioc| {
        is_put_off(ioc);
        let next = format!("Terminator = LF; {SELDOM} p {{ in \"%s\"; }}");
        ioc.reload("REC", &next, "").output();
        sends_no_more(ioc);
        piece(ioc, "last\n");
        ioc.until("REC", "last").await;
    });
}

#[test]
fn waits_no_longer_than_a_second() {
    if crate::common::ran_in_own_process() {
        return;
    }
    is_sent_at_the_next(LISTENS, SELDOM, LONG, |_| ());
}

#[test]
fn waits_a_second_where_no_poll_is() {
    if crate::common::ran_in_own_process() {
        return;
    }
    is_sent_at_the_next(LISTENS, "PollPeriod = 0;", LONG, |_| ());
}

#[test]
fn is_sent_to_a_record_that_begins_to_listen() {
    if crate::common::ran_in_own_process() {
        return;
    }
    is_sent_at_the_next(PASSIVE, SELDOM, LONG, |ioc| {
        ioc.db_put("REC", "SCAN", "I/O Intr")
    });
}

/// Input that sets the timer anew each time does not put it off.
#[test]
fn is_sent_between_lines_without_a_pause() {
    if crate::common::ran_in_own_process() {
        return;
    }
    is_sent_at_the_next(LISTENS, SELDOM, LONG, |ioc| {
        wait_until("the third", || {
            piece(ioc, "4\n");
            wire(ioc) != "I I "
        })
    });
}

/// The line has the timer first, and the `@init` its own time behind it.
fn is_sent_behind_a_break(times: &str) {
    is_sent_at_the_next(LISTENS, times, LONG, |ioc| {
        piece(ioc, "4");
        wait_until("the line's end", || ioc.get("REC.SEVR") == "3");
    });
}

#[test]
fn is_sent_behind_a_line_that_breaks_off() {
    if crate::common::ran_in_own_process() {
        return;
    }
    is_sent_behind_a_break("PollPeriod = 100000; ReadTimeout = 100;");
}

#[test]
fn is_sent_behind_a_line_that_breaks_off_where_no_poll_is() {
    if crate::common::ran_in_own_process() {
        return;
    }
    is_sent_behind_a_break("PollPeriod = 0; ReadTimeout = 100;");
}

/// The time of the line runs out behind its end, and starts none anew.
#[test]
fn is_sent_behind_a_line_in_two_pieces_where_no_poll_is() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let times = "PollPeriod = 0; ReadTimeout = 400;";
    is_sent_at_the_next(LISTENS, times, LONG, |ioc| {
        piece(ioc, "par");
        piece(ioc, "t\n");
        wait_until("the line", || ioc.get("REC") == "part");
    });
}

/// The run asks nothing of the device, and its end leaves the pause as it is.
#[test]
fn is_sent_behind_a_run_that_only_waits() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "wait 10; @init { out \"I\"; }";
    with_ioc(PASSIVE, SELDOM, protocol, async |ioc| {
        is_put_off(ioc);
        ioc.put("REC", "PROC", "1");
        ioc.until("N", "1").await;
        sent(ioc, "I I I");
    });
}

/// What the record asks of the device follows the `@init`, without the pause.
fn goes_before(records: &str, protocol: &str, init: &str, sends: &str, asks: fn(&Ioc, &str)) {
    let protocol = format!("{protocol} @init {{ out \"{init}\"; }}");
    with_ioc(records, SELDOM, &protocol, async |ioc| {
        let mut all = init.to_string();
        for cycles in 1..=20 {
            sent(ioc, &all);
            ioc.driver(reconnect);
            all += &format!(" {init}");
            sent(ioc, &all);
            let begun = Instant::now();
            ioc.driver(reconnect);
            all += &format!(" {init}");
            asks(ioc, &all);
            all += sends;
            sent(ioc, &all);
            let took = begun.elapsed();
            ioc.until("N", &cycles.to_string()).await;
            assert_eq!(ioc.get("REC"), "5");
            // a loaded host may stand still for longer, but not each time
            if took < LONG / 2 {
                return;
            }
        }
        panic!("held for {LONG:?} each time");
    });
}

#[test]
fn goes_before_an_output() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let put = |ioc: &Ioc, _: &str| ioc.put("REC", "VAL", "5");
    goes_before(OUTPUT, "out \"%d\";", "I", " 5", put);
}

/// The device answers `Q5` with 5.
#[test]
fn goes_before_a_question() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let put = |ioc: &Ioc, _: &str| ioc.put("REC", "PROC", "1");
    let protocol = "out \"Q5\"; in \"%s\";";
    goes_before(PASSIVE, protocol, "I", " Q5", put);
}

#[test]
fn goes_before_an_awaited_input() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let put = |ioc: &Ioc, _: &str| ioc.put("REC", "PROC", "1");
    goes_before(PASSIVE, "in \"%s\";", "Q5", "", put);
}

#[test]
fn goes_before_a_wait_for_an_event() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "event(4) 100000; out \"Q5\"; in \"%s\";";
    goes_before(PASSIVE, protocol, "I", " Q5", |ioc, all| {
        ioc.put("REC", "PROC", "1");
        sent(ioc, all);
        ioc.driver(|port| port.interrupts().notify(event(4)));
    });
}

/// The pass of the change asks the device itself.
#[test]
fn goes_before_the_run_of_a_scan_change() {
    if crate::common::ran_in_own_process() {
        return;
    }
    goes_before(LISTENS, "in \"%s\";", "Q5", "", |ioc, _| {
        if ioc.get("REC.SCAN") == "Passive" {
            ioc.put("REC", "PROC", "1");
        } else {
            ioc.db_put("REC", "SCAN", "Passive");
        }
    });
}
