//! A device that closes each connection for what the `@init` sends has it at
//! the pace of a poll, not at the one asyn connects at: a record that asks the
//! device for nothing but input is told of one connection in that time.

use std::sync::atomic::Ordering;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::test_block_on;

use asyn_rs::interpose::EomReason;
use asyn_rs::interrupt::InterruptValue;
use asyn_rs::port::PortFlags;
use asyn_rs::request::RequestOp;
use asyn_rs::user::AsynUser;
use stream_rs::core::{StartMode, StreamCoreLock};

use super::a_bus_lock_has_one_owner::Debug;
use super::a_driver_callback_waits_for_no_record::{
    Ioc, PORT, event, ioc, ioc_on, octet, reconnect, wait_until,
};
use super::a_reconnect_owes_an_init::{piece, sent, wire};
use super::silence_parts_messages::look_over;
use crate::common::TestHooks;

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
/// The lines `REC` has shown, a digit each.
const SHOWN: &str = r#"
record(calc, "N") { field(FLNK, "SHOWN") }
record(calc, "SHOWN") { field(INPA, "REC") field(INPB, "SHOWN") field(INPC, "REC.SEVR")
    field(CALC, "C?B:B*10+A") }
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

/// What the device sends by itself makes the pace no faster.
#[test]
fn of_a_record_that_listens_to_a_busy_device() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let begun = Instant::now();
    let protocol = "in \"%s\"; @init { out \"DROP\"; }";
    with_ioc(LISTENS, POLLS, protocol, async |ioc| {
        wait_until("the seventh", || {
            piece(ioc, "4\n");
            wire(ioc).matches("DROP").count() >= 7
        });
        assert!(begun.elapsed() >= 4 * POLL, "after {:?}", begun.elapsed());
    });
}

/// The record has the `@init` of one connection, and the one of a second is
/// still to come.
///
/// The pause has not begun before the time returned.
fn is_put_off(ioc: &Ioc) -> Instant {
    sent(ioc, "I");
    let begun = Instant::now();
    ioc.driver(reconnect);
    sent(ioc, "I I");
    ioc.driver(reconnect);
    begun
}

/// What the scene did by now it did in the pause.
#[track_caller]
pub(super) fn in_the_pause(begun: Instant, pause: Duration) {
    // not-a-wait: the pause goes by the clock
    let took = begun.elapsed();
    if took >= pause {
        let late = crate::common::TOO_LATE;
        panic!("the pause of {pause:?} is over at {took:?}: {late}");
    }
}

/// It is sent once, whatever came meanwhile.
fn is_sent_at_the_next(records: &str, times: &str, pause: Duration, meanwhile: fn(&Ioc)) {
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    with_ioc(records, times, protocol, async |ioc| {
        let begun = is_put_off(ioc);
        meanwhile(ioc);
        is_sent_once(ioc, begun, pause).await;
    });
}

async fn is_sent_once(ioc: &Ioc, begun: Instant, pause: Duration) {
    sent(ioc, "I I I");
    assert!(begun.elapsed() >= pause, "after {:?}", begun.elapsed());
    ioc.db_put("REC", "SCAN", "I/O Intr");
    wait_until("the poll", || ioc.report("REC", "AsyncMode"));
    piece(ioc, "last\n");
    ioc.until("REC", "last").await;
    sent(ioc, "I I I");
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
fn of_many_connections(records: &str) {
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    with_ioc(records, SELDOM, protocol, async |ioc| {
        let begun = is_put_off(ioc);
        (0..5).for_each(|_| ioc.driver(reconnect));
        in_the_pause(begun, LONG);
        is_sent_once(ioc, begun, LONG).await;
    });
}

#[test]
fn of_many_connections_is_sent_once() {
    if crate::common::ran_in_own_process() {
        return;
    }
    of_many_connections(LISTENS);
}

#[test]
fn of_many_connections_is_sent_once_at_rest() {
    if crate::common::ran_in_own_process() {
        return;
    }
    of_many_connections(PASSIVE);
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
        let put_off = is_put_off(ioc);
        asks(ioc, RequestOp::SetAutoConnect { yes: false });
        let begun = Instant::now();
        asks(ioc, RequestOp::Disconnect);
        in_the_pause(put_off, LONG);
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
        let put_off = is_put_off(ioc);
        asks(ioc, RequestOp::ShutdownPort);
        in_the_pause(put_off, LONG);
        sends_no_more(ioc);
        ioc.until("N", "1").await;
        // absence-window: a run that started itself anew would show it.
        std::thread::sleep(LONG);
        assert_eq!((&*ioc.get("N"), &*wire(ioc)), ("1", "I I "));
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
        let put_off = is_put_off(ioc);
        let next = format!("Terminator = LF; {SELDOM} p {{ in \"%s\"; }}");
        ioc.reload("REC", &next, "").output();
        in_the_pause(put_off, LONG);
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
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    with_ioc(LISTENS, times, protocol, async |ioc| {
        let begun = is_put_off(ioc);
        piece(ioc, "4");
        std::thread::sleep(Duration::from_millis(200)); // not-a-wait: the silence the line breaks off in
        in_the_pause(begun, LONG);
        is_sent_once(ioc, begun, LONG).await;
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
        let begun = Instant::now();
        piece(ioc, "par");
        piece(ioc, "t\n");
        in_the_pause(begun, Duration::from_millis(400));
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
        sent(ioc, init);
        let put_off = Instant::now();
        ioc.driver(reconnect);
        sent(ioc, &[init; 2].join(" "));
        ioc.driver(reconnect);
        let all = [init; 3].join(" ");
        asks(ioc, &all);
        sent(ioc, &(all + sends));
        in_the_pause(put_off, LONG);
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC"), "5");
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
    let scan = |ioc: &Ioc, _: &str| ioc.db_put("REC", "SCAN", "Passive");
    goes_before(LISTENS, "in \"%s\";", "Q5", "", scan);
}

/// The event came on the connection whose `@init` is held.
#[test]
fn goes_before_an_output_behind_an_early_event() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "event(4) 100000; out \"%d\"; @init { out \"I\"; }";
    with_ioc(OUTPUT, SELDOM, protocol, async |ioc| {
        is_put_off(ioc);
        ioc.driver(|port| port.interrupts().notify(event(4)));
        ioc.put("REC", "VAL", "5");
        sent(ioc, "I I I 5");
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC.SEVR"), "0");
    });
}

/// One came while it was held, the other behind its output.
#[test]
fn leaves_the_newer_of_two_events() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "event(4) 100000; out \"%d\"; @init { out \"I\"; wait 300; }";
    with_ioc(OUTPUT, SELDOM, protocol, async |ioc| {
        is_put_off(ioc);
        notifies(ioc, 4);
        sent(ioc, "I I I");
        notifies(ioc, 4);
        ioc.put("REC", "VAL", "5");
        ioc.until("N", "1").await;
        ioc.put("REC", "VAL", "6");
        wait_until("its wait", || {
            ioc.report("REC", "active command=event ") || wire(ioc).contains('6')
        });
        assert_eq!(wire(ioc), "I I I 5 ");
        notifies(ioc, 4);
        sent(ioc, "I I I 5 6");
    });
}

/// `init` meets a second connection behind its `wait` and begins anew, for
/// which `comes` is; the device has had `all` then.
fn begins_anew(init: &str, all: &str, comes: fn(&Ioc)) {
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    with_ioc(LISTENS, SELDOM, protocol, async |ioc| {
        sent(ioc, "I");
        let waits = || ioc.report("REC", "active command=wait ");
        let next = format!("Terminator = LF; {SELDOM} p {{ in \"%s\"; @init {{ {init} }} }}");
        let reload = ioc.reload("REC", &next, "active command=wait ");
        // not-a-wait: the first of them is no part of the scene
        std::thread::sleep(Duration::from_millis(600));
        comes(ioc);
        reload.output();
        wait_until("its end", || ioc.report("REC", "active command=in "));
        let debug = Debug::on();
        stream_rs::error::set_stream_debug(2);
        let begun = || debug.count("startMode=StartInit");
        // the device is back before the record hears of the loss
        let connects = || ioc.while_held("REC", || ioc.driver(reconnect));
        let before = Instant::now();
        connects();
        wait_until("its wait", || begun() == 1 && waits());
        connects();
        let late = before.elapsed() >= Duration::from_millis(500);
        assert!(!late, "{}", crate::common::TOO_LATE);
        wait_until("the next", || begun() == 2);
        // not-a-wait: the one that was lost goes on until its request
        std::thread::sleep(Duration::from_millis(100));
        comes(ioc);
        sent(ioc, all);
        assert_eq!(begun(), 2);
    });
}

#[test]
fn begins_anew_at_its_event() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "wait 500; event(4) 100000; out \"J\";";
    begins_anew(init, "I J J", |ioc| notifies(ioc, 4));
}

#[test]
fn begins_anew_at_its_disconnect() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "wait 500; disconnect; connect 100000; out \"J\";";
    begins_anew(init, "I J J", |_| {});
}

/// Nothing keeps what the driver calls back for a core with no gate for it.
#[test]
fn keeps_no_event_from_a_core_without_a_gate() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "event(4) 100000; @init { wait 1; }";
    with_ioc(OUTPUT, SELDOM, protocol, async |ioc| {
        let core = StreamCoreLock::new("bare", |_| TestHooks::default());
        assert!(core.attach_bus(PORT, 0, "").0);
        assert!(crate::common::parse(&core, "p.proto", b"p"));
        let runs = || core.lock().running();
        assert!(core.start_protocol(StartMode::StartInit));
        crate::common::timer_callback(&core);
        assert!(!runs());
        ioc.driver(reconnect);
        wait_until("the @init", runs);
        crate::common::timer_callback(&core);
        wait_until("its end", || !runs());
        assert!(core.start_protocol(StartMode::StartNormal));
        notifies(ioc, 4);
        wait_until("the event", || !runs());
    });
}

/// The line came on the connection whose `@init` is held.
#[test]
fn goes_before_an_output_behind_a_line() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "in \"%s\"; out \"Q\"; @init { out \"I\"; }";
    with_ioc(LISTENS, SELDOM, protocol, async |ioc| {
        is_put_off(ioc);
        piece(ioc, "5\n");
        sent(ioc, "I I I Q");
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC"), "5");
    });
}

/// The run has heard one line and waits for the next without a limit.
#[test]
fn is_sent_to_a_run_that_waits_for_its_second_line() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "in \"hello\"; in \"%s\"; @init { out \"I\"; }";
    with_ioc(LISTENS, SELDOM, protocol, async |ioc| {
        is_put_off(ioc);
        piece(ioc, "hello\n");
        sent(ioc, "I I I");
        piece(ioc, "5\n");
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC"), "5");
    });
}

fn notifies(ioc: &Ioc, value: i32) {
    ioc.driver(move |port| port.interrupts().notify(event(value)));
}

/// `comes` with a connection whose `@init` is sent at once, and with one whose
/// `@init` is held: the record sends and shows the same.
fn keeps_the_order(protocol: &str, sends: &str, comes: fn(&Ioc), shows: &str) {
    with_ioc(&[LISTENS, SHOWN].concat(), SELDOM, protocol, async |ioc| {
        wait_until("the first", || !wire(ioc).is_empty());
        let mut wired = wire(ioc).trim_end().to_string();
        let mut shown = String::new();
        for at_once in [true, false] {
            let new = || {
                ioc.driver(reconnect);
                comes(ioc);
            };
            if at_once {
                ioc.while_held("REC", new);
            } else {
                new();
            }
            wired += sends;
            sent(ioc, &wired);
            shown += shows;
            ioc.until("SHOWN", &shown).await;
        }
        assert_eq!(ioc.get("REC.SEVR"), "0");
    });
}

#[test]
fn keeps_the_order_of_lines() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let comes = |ioc: &Ioc| {
        piece(ioc, "1\n2\n");
        piece(ioc, "3\n");
    };
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    keeps_the_order(protocol, " I", comes, "123");
}

#[test]
fn keeps_the_order_of_a_line_and_an_answer() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "in \"%s\"; @init { out \"Q5\"; in \"5\"; }";
    keeps_the_order(protocol, " Q5", |ioc| piece(ioc, "1\n"), "1");
}

#[test]
fn keeps_the_order_of_an_event_and_a_line() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "event(4); in \"%s\"; out \"Q\"; @init { out \"I\"; }";
    let comes = |ioc: &Ioc| {
        notifies(ioc, 4);
        piece(ioc, "1\n");
    };
    keeps_the_order(protocol, " I Q", comes, "1");
}

/// Each is shown once and in its order, and none of the connection that lives
/// ahead of its `@init`.
#[test]
fn goes_before_the_lines_of_each_connection() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = [LISTENS, SHOWN].concat();
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    with_ioc(&records, SELDOM, protocol, async |ioc| {
        let put_off = is_put_off(ioc);
        piece(ioc, "1\n2\n");
        ioc.driver(reconnect);
        piece(ioc, "3\n");
        ioc.driver(reconnect);
        piece(ioc, "4\n5\n");
        in_the_pause(put_off, LONG);
        wait_until("the third", || {
            let shown = ioc.get("SHOWN");
            let is_sent = wire(ioc) != "I I ";
            assert!(
                is_sent || !shown.contains('4'),
                "{shown} before the `@init`"
            );
            is_sent
        });
        sent(ioc, "I I I");
        ioc.until("SHOWN", "12345").await;
    });
}

/// The run has heard its device and goes on, with the event that came in the
/// time its `@init` was held for.
#[test]
fn hands_an_event_to_the_run_that_goes_on() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "in \"%*s\"; event(4) 100000; in \"%s\"; @init { out \"I\"; }";
    with_ioc(LISTENS, SELDOM, protocol, async |ioc| {
        sent(ioc, "I");
        piece(ioc, "1\n");
        wait_until("its wait", || ioc.report("REC", "active command=event "));
        ioc.while_held("REC", || {
            ioc.driver(reconnect);
            notifies(ioc, 4);
        });
        wait_until("the event", || ioc.report("REC", "active command=in "));
        assert_eq!(wire(ioc), "I ");
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        sent(ioc, "I I");
    });
}

/// The run behind an `@init` that fails before it has sent anything takes the
/// event that came in front of it.
#[test]
fn hands_an_event_to_the_run_behind_one_that_fails() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    with_ioc(LISTENS, SELDOM, protocol, async |ioc| {
        sent(ioc, "I");
        let init = "@init { in \"OK\"; out \"J\"; }";
        let next = format!("Terminator = LF; {SELDOM} p {{ event(4) 100000; in \"%s\"; {init} }}");
        answers(ioc, b"PPAUSE|OK\n");
        ioc.reload("REC", &next, "").output();
        sent(ioc, "I PPAUSE|OK J");
        wait_until("its wait", || ioc.report("REC", "active command=event "));
        let debug = Debug::on();
        stream_rs::error::set_stream_debug(2);
        ioc.while_held("REC", || {
            ioc.driver(reconnect);
            notifies(ioc, 4);
        });
        wait_until("the event", || ioc.report("REC", "active command=in "));
        assert_eq!(debug.count("startMode=StartInit"), 1);
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        sent(ioc, "I PPAUSE|OK J");
    });
}

/// What comes in the pause is kept up to the megabyte that a record's inbox
/// has.
#[test]
fn loses_no_line_of_a_megabyte() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "ExtraInput = Ignore; in \"%1c\"; @init { out \"I\"; }";
    with_ioc(LISTENS, SELDOM, protocol, async |ioc| {
        let put_off = is_put_off(ioc);
        let line = format!("7{}\n", "x".repeat((1 << 16) - 2)).leak();
        for _ in 0..15 {
            piece(ioc, line);
        }
        piece(ioc, "8\n");
        let seen = wire(ioc);
        in_the_pause(put_off, LONG);
        assert_eq!(seen, "I I ");
        sent(ioc, "I I I");
        ioc.until("N", "16").await;
        assert_eq!((&*ioc.get("REC"), &*ioc.get("REC.SEVR")), ("8", "0"));
    });
}

/// The port is asked no more often for a line that waits behind the `@init`.
#[test]
fn polls_at_its_pace_meanwhile() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    with_ioc(LISTENS, POLLS, protocol, async |ioc| {
        let put_off = is_put_off(ioc);
        let (begun, before) = (Instant::now(), ioc.reads.load(Ordering::Relaxed));
        let data = b"P4\n|5\n|6\n".to_vec();
        asks(ioc, RequestOp::OctetWrite { data });
        in_the_pause(put_off, POLL);
        sent(ioc, "I I P4 |5 |6 I");
        ioc.until("REC", "6").await;
        let reads = ioc.reads.load(Ordering::Relaxed) - before;
        let polls = (begun.elapsed().as_millis() / POLL.as_millis()) as usize + 1;
        // a poll ends with a read of nothing and the look at the silence; the
        // `@init` reads before its output, and its end begins a poll
        let most = 3 + 2 * polls + 2;
        assert!(reads <= most, "{reads} reads in {polls} polls");
    });
}

/// The rest of a line that broke off is not the head of the next, though the
/// record hears both at once.
#[test]
fn parts_the_lines_that_came_before_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let times = "PollPeriod = 100000; ReadTimeout = 100;";
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    with_ioc(LISTENS, times, protocol, async |ioc| {
        is_put_off(ioc);
        piece(ioc, "4");
        std::thread::sleep(Duration::from_millis(400)); // not-a-wait: the silence that ends the line
        piece(ioc, "5\n");
        sent(ioc, "I I I");
        ioc.until("REC", "5").await;
    });
}

/// Nor are two values one, where a silence alone ends them.
#[test]
fn parts_the_values_that_came_before_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "OutTerminator = LF; ReadTimeout = 100; PollPeriod = 100000; \
                    p { in \"%s\"; @init { out \"I\"; } }";
    test_block_on(async {
        let ioc = &ioc(protocol, LISTENS, true, |_| {}).await;
        let put_off = is_put_off(ioc);
        piece(ioc, "12");
        std::thread::sleep(Duration::from_millis(300)); // not-a-wait: the silence that ends the value
        piece(ioc, "34");
        let seen = wire(ioc);
        in_the_pause(put_off, LONG);
        assert_eq!(seen, "I I ");
        sent(ioc, "I I I");
        ioc.until("N", "2").await;
        assert_eq!((&*ioc.get("REC"), &*ioc.get("REC.SEVR")), ("34", "0"));
    });
}

/// Nor in the `wait` of an `@init` put off, whether the connection before that
/// lived until its own `@init` was over or not.
fn parts_the_values_before_its_wait(lived: bool) {
    let protocol = "OutTerminator = LF; ReadTimeout = 100; PollPeriod = 100000; \
                    p { in \"%s\"; @init { out \"I\"; wait 50; } }";
    test_block_on(async {
        let ioc = &ioc(protocol, &format!("{LISTENS}{SHOWN}"), true, |_| {}).await;
        let listens = || ioc.report("REC", "active command=in ");
        sent(ioc, "I");
        wait_until("the I/O Intr run", listens);
        // as a socket: a line ends at LF, and a read brings what is there
        asks(ioc, RequestOp::SetInputEos { eos: b"\n".into() });
        answers(ioc, b"PTIMEOUT\n");
        let put_off = Instant::now();
        ioc.driver(reconnect);
        sent(ioc, "I PTIMEOUT I");
        if lived {
            wait_until("the end of the @init", listens);
        }
        ioc.driver(reconnect);
        let came = Instant::now();
        piece(ioc, "1");
        // the run reads at once, and the look a ReadTimeout later
        wait_until("the look that proves the silence", || {
            ioc.read_at.lock().unwrap().saturating_duration_since(came)
                >= Duration::from_millis(100)
        });
        // which marks it behind its read, on the port's thread
        asks(ioc, RequestOp::GetInputEos);
        piece(ioc, "2");
        in_the_pause(put_off, LONG);
        ioc.until("REC", "2").await;
        ioc.until("SHOWN", "12").await;
        sent(ioc, "I PTIMEOUT I I");
        assert_eq!(ioc.get("REC.SEVR"), "0");
    });
}

#[test]
fn parts_the_values_before_its_wait_behind_a_connection_broken_off() {
    if crate::common::ran_in_own_process() {
        return;
    }
    parts_the_values_before_its_wait(false);
}

#[test]
fn parts_the_values_before_its_wait_behind_a_connection_that_lived() {
    if crate::common::ran_in_own_process() {
        return;
    }
    parts_the_values_before_its_wait(true);
}

/// `begun`, a silence and `34` come while the `@init` stands in its `wait`, and
/// the record shows what of it is `seen` before the next line.
fn hears_in_its_wait(line: &str, init: &str, begun: &[&'static str], seen: &[&str]) {
    let times = "PollPeriod = 100000; ReplyTimeout = 100000; ReadTimeout = 100;";
    let protocol = format!("{line} {times} p {{ in \"%s\"; @init {{ {init} }} }}");
    let ends = if line == LINES {
        ["34\n", "5\n"]
    } else {
        ["34", "5678"]
    };
    test_block_on(async {
        let ioc = &ioc(&protocol, LISTENS, true, |_| {}).await;
        let eos = RequestOp::SetInputEos { eos: b"\n".into() };
        asks(ioc, eos);
        let stands = |command: &str| ioc.report("REC", &format!("active command={command} "));
        wait_until("the I/O Intr run", || wire(ioc) == "I " && stands("in"));
        let (since, pause) = (Instant::now(), Duration::from_secs(1));
        ioc.driver(reconnect);
        wait_until("the wait of the @init", || {
            stands("wait") || since.elapsed() >= pause
        });
        let silence = Duration::from_millis(300);
        for part in begun {
            piece(ioc, part);
        }
        std::thread::sleep(silence); // not-a-wait: the device's own
        piece(ioc, ends[0]);
        if !stands("wait") {
            in_the_pause(since, pause);
            panic!("the @init is over");
        }
        wait_until("the next run", || wire(ioc) == "I I " && stands("in"));
        std::thread::sleep(silence); // not-a-wait: the device's own
        assert_eq!(ioc.get("REC"), *seen.last().unwrap_or(&""));
        piece(ioc, ends[1]);
        ioc.until("N", &(seen.len() + 1).to_string()).await;
        assert_eq!(ioc.get("REC"), ends[1].trim_end());
        assert_eq!(ioc.get("REC.SEVR"), "0");
    });
}

const LINES: &str = "Terminator = LF;";
/// `MaxInput` and the end of the port's own lines.
const LENGTHS: &str = "MaxInput = 4; OutTerminator = LF;";
const BEFORE: &str = "wait 1000; out \"I\";";
/// The port is the `@init`'s own from its output on: no silence is seen there.
const BEHIND: &str = "out \"I\"; wait 1000;";

#[test]
fn parts_the_lines_that_come_before_its_output() {
    if crate::common::ran_in_own_process() {
        return;
    }
    hears_in_its_wait(LINES, BEFORE, &["12"], &["34"]);
}

#[test]
fn parts_a_line_begun_in_a_piece_of_its_own() {
    if crate::common::ran_in_own_process() {
        return;
    }
    hears_in_its_wait(LINES, BEFORE, &["1\n", "2"], &["1", "34"]);
}

#[test]
fn joins_the_lines_that_come_behind_its_output() {
    if crate::common::ran_in_own_process() {
        return;
    }
    hears_in_its_wait(LINES, BEHIND, &["12"], &["1234"]);
}

#[test]
fn parts_the_lengths_that_come_before_its_output() {
    if crate::common::ran_in_own_process() {
        return;
    }
    hears_in_its_wait(LENGTHS, BEFORE, &["12"], &[]);
}

#[test]
fn joins_the_lengths_that_come_behind_its_output() {
    if crate::common::ran_in_own_process() {
        return;
    }
    hears_in_its_wait(LENGTHS, BEHIND, &["12"], &["1234"]);
}

/// As in C: a silence alone ends a value.
#[test]
fn parts_the_values_that_come_before_its_output() {
    if crate::common::ran_in_own_process() {
        return;
    }
    hears_in_its_wait("OutTerminator = LF;", BEFORE, &["12"], &["12", "34"]);
}

/// The silence stays in what the `@init`'s own `in` has refused.
#[test]
fn parts_the_lines_that_its_in_refuses() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let times = "PollPeriod = 100000; ReplyTimeout = 100000; ReadTimeout = 100;";
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    with_ioc(LISTENS, times, protocol, async |ioc| {
        sent(ioc, "I");
        let init = "@init { wait 1000; in \"OK\"; out \"J\"; }";
        let next = format!("Terminator = LF; {times} p {{ in \"%s\"; {init} }}");
        answers(ioc, b"PPAUSE|OK\n");
        ioc.reload("REC", &next, "").output();
        sent(ioc, "I PPAUSE|OK J");
        let begun = Instant::now();
        ioc.driver(reconnect);
        wait_until("the wait of the @init", || {
            ioc.report("REC", "active command=wait ")
        });
        piece(ioc, "12");
        std::thread::sleep(Duration::from_millis(300)); // not-a-wait: the device's own
        piece(ioc, "34\n");
        piece(ioc, "OK\n");
        in_the_pause(begun, Duration::from_millis(1000));
        sent(ioc, "I PPAUSE|OK J J");
        ioc.until("REC", "34").await;
        ioc.until("REC.SEVR", "0").await;
    });
}

/// The port has `1234` unread.
fn look_finds_it(ioc: &Ioc) {
    answers(ioc, b"<1234\n");
}

const WAIT: Duration = Duration::from_millis(1000);

/// `comes` brings the answer of the `@init` while that stands in its `wait`:
/// it is for the `in` behind, whoever read it.
fn takes_its_answer(init: &str, sends: &str, comes: fn(&Ioc)) {
    let times = "PollPeriod = 100000; ReplyTimeout = 100000; ReadTimeout = 100;";
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    let records = [LISTENS, SHOWN].concat();
    with_ioc(&records, times, protocol, async |ioc| {
        sent(ioc, "I");
        let next = format!("Terminator = LF; {times} p {{ in \"%s\"; @init {{ {init} }} }}");
        let waits = |begun| {
            wait_until("the wait of the @init", || {
                in_the_pause(begun, WAIT);
                ioc.report("REC", "active command=wait ")
            })
        };
        let begun = Instant::now();
        let reload = ioc.reload("REC", &next, "");
        waits(begun);
        if init.starts_with("wait") {
            look_finds_it(ioc);
            in_the_pause(begun, WAIT);
        }
        reload.output();
        let sends = |times: usize| format!("I {}", sends.repeat(times));
        let wired = || wire(ioc).replace("<1234 ", "");
        assert_eq!(wired(), sends(1));
        let begun = Instant::now();
        ioc.driver(reconnect);
        waits(begun);
        comes(ioc);
        in_the_pause(begun, WAIT);
        wait_until("its output", || wired() == sends(2));
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        ioc.until("SHOWN", "5").await;
        assert_eq!(ioc.get("REC.SEVR"), "0");
    });
}

#[test]
fn takes_an_answer_that_a_look_has_found() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "wait 1000; in \"1234\"; out \"J\";";
    takes_its_answer(init, "J ", look_finds_it);
}

#[test]
fn takes_an_answer_that_came_in_two_parts() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "wait 1000; in \"1234\"; out \"J\";";
    takes_its_answer(init, "J ", |ioc| {
        piece(ioc, "12");
        std::thread::sleep(Duration::from_millis(300)); // not-a-wait: the device's own
        piece(ioc, "34\n");
    });
}

#[test]
fn takes_an_answer_that_came_behind_its_output() {
    if crate::common::ran_in_own_process() {
        return;
    }
    // the port answers `1234`
    let init = "out \"P1234\"; wait 1000; in \"1234\"; out \"J\";";
    takes_its_answer(init, "P1234 J ", |_| ());
}

/// What the `@init` waits for comes behind the connection it is owed to, and
/// the cycle of the run before is still to come as the record is told of it.
fn waits_for_its_own(command: &str, sends: &str, comes: fn(&Ioc)) {
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    with_ioc(LISTENS, SELDOM, protocol, async |ioc| {
        sent(ioc, "I");
        let init = format!("@init {{ {command}; out \"J\"; }}");
        let next = format!("Terminator = LF; {SELDOM} p {{ in \"%s\"; {init} }}");
        if command.starts_with("in") {
            comes(ioc);
        }
        let reload = ioc.reload("REC", &next, "");
        if command.starts_with("event") {
            wait_until("its wait", || ioc.report("REC", "active command=event "));
            comes(ioc);
        }
        reload.output();
        let mut wired = format!("I{sends}");
        sent(ioc, &wired);
        for (line, shown) in [("5\n", "5"), ("6\n", "6")] {
            // its answer to the output waits for the record
            ioc.driver(Ioc::port_idle);
            ioc.while_held("REC", || {
                piece(ioc, line);
                ioc.driver(reconnect);
                comes(ioc);
            });
            wired += sends;
            sent(ioc, &wired);
            ioc.until("REC", shown).await;
        }
        assert_eq!(ioc.get("REC.SEVR"), "0");
    });
}

/// The next read of the device finds `data`.
fn answers(ioc: &Ioc, data: &[u8]) {
    let answer = RequestOp::OctetWrite { data: data.into() };
    ioc.driver(|port| drop(port.submit_blocking(answer, AsynUser::new(0)).unwrap()));
}

#[test]
fn waits_for_a_line_of_its_own() {
    if crate::common::ran_in_own_process() {
        return;
    }
    waits_for_its_own("in \"HELLO\"", " PPAUSE|HELLO J", |ioc| {
        answers(ioc, b"PPAUSE|HELLO\n");
    });
}

#[test]
fn waits_for_an_event_of_its_own() {
    if crate::common::ran_in_own_process() {
        return;
    }
    waits_for_its_own("event(4) 100000", " J", |ioc| notifies(ioc, 4));
}

/// The driver has called it back while the `@init` was held, and the port is
/// too busy to be read.
#[test]
fn takes_a_line_of_its_own_that_came_before_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    with_ioc(LISTENS, SELDOM, protocol, async |ioc| {
        sent(ioc, "I");
        let init = "@init { in \"HELLO\"; out \"J\"; }";
        let next = format!("Terminator = LF; {SELDOM} p {{ in \"%s\"; {init} }}");
        answers(ioc, b"PPAUSE|HELLO\n");
        ioc.reload("REC", &next, "").output();
        sent(ioc, "I PPAUSE|HELLO J");
        let mut go = None;
        ioc.while_held("REC", || {
            ioc.driver(reconnect);
            go = Some(ioc.busy());
            piece(ioc, "HELLO\n");
        });
        wait_until("its output", || ioc.report("REC", "active command=out "));
        drop(go);
        sent(ioc, "I PPAUSE|HELLO J J");
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        ioc.until("REC.SEVR", "0").await;
    });
}

/// The device has closed the connection, which only the `@init`'s output finds.
#[test]
fn is_sent_to_the_device_behind_one_that_is_gone() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    with_ioc(LISTENS, SELDOM, protocol, async |ioc| {
        let put_off = is_put_off(ioc);
        piece(ioc, "4\n");
        asks(ioc, RequestOp::Int32Write { value: 7 });
        in_the_pause(put_off, LONG);
        sent(ioc, "I I I");
        ioc.until("REC", "4").await;
        piece(ioc, "last\n");
        ioc.until("REC", "last").await;
        sent(ioc, "I I I");
    });
}

/// A read that finds the device gone does not say that the port is.
#[test]
fn is_sent_behind_a_read_that_finds_no_device() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    let times = "PollPeriod = 100000;";
    with_ioc(LISTENS, times, protocol, async |ioc| {
        let put_off = is_put_off(ioc);
        let data = b"QGONE".to_vec();
        asks(ioc, RequestOp::OctetWrite { data });
        piece(ioc, "4\n");
        in_the_pause(put_off, LONG);
        sent(ioc, "I I QGONEI");
        ioc.until("REC", "4").await;
    });
}

/// The first read of a record that begins to listen finds that in the pause.
#[test]
fn is_sent_behind_a_read_in_its_pause_that_finds_no_device() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    with_ioc(PASSIVE, SELDOM, protocol, async |ioc| {
        let begun = is_put_off(ioc);
        let data = b"QGONE".to_vec();
        asks(ioc, RequestOp::OctetWrite { data });
        ioc.db_put("REC", "SCAN", "I/O Intr");
        ioc.until("REC.SEVR", "3").await;
        let seen = wire(ioc);
        in_the_pause(begun, LONG);
        assert_eq!(seen, "I I QGONE");
        sent(ioc, "I I QGONEI");
        piece(ioc, "4\n");
        ioc.until("REC", "4").await;
        sent(ioc, "I I QGONEI");
    });
}

/// The listening record hears nothing of what its poll reads there.
#[test]
fn is_sent_to_a_port_that_calls_nothing_back() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    with_ioc(LISTENS, POLLS, protocol, async |ioc| {
        let put_off = is_put_off(ioc);
        let data = b"Q4\n|5\n".to_vec();
        asks(ioc, RequestOp::OctetWrite { data });
        in_the_pause(put_off, POLL);
        sent(ioc, "I I Q4 |5 I");
        piece(ioc, "6\n");
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC"), "6");
    });
}

/// An event is a state: the second changes nothing.
#[test]
fn takes_two_events_that_came_before_it_for_one() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "event(4); out \"Q\"; in \"%s\"; @init { out \"I\"; }";
    with_ioc(LISTENS, SELDOM, protocol, async |ioc| {
        sent(ioc, "I");
        let mut wired = "I".to_string();
        for shown in ["1", "2"] {
            ioc.while_held("REC", || {
                ioc.driver(reconnect);
                notifies(ioc, 4);
                notifies(ioc, 4);
            });
            wired += " I Q";
            sent(ioc, &wired);
            piece(ioc, if shown == "1" { "1\n" } else { "2\n" });
            ioc.until("REC", shown).await;
            wait_until("the wait of the next run", || {
                ioc.report("REC", "active command=event ")
            });
            sent(ioc, &wired);
        }
    });
}

/// A line that finds the record at rest is nobody's, also where the `@init`
/// is held.
#[test]
fn hands_no_line_to_the_run_that_begins_behind_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    with_ioc(PASSIVE, SELDOM, protocol, async |ioc| {
        let put_off = is_put_off(ioc);
        piece(ioc, "4\n");
        answers(ioc, b"PPAUSE|5\n");
        ioc.put("REC", "PROC", "1");
        in_the_pause(put_off, LONG);
        sent(ioc, "I I PPAUSE|5 I");
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC"), "5");
    });
}

/// Nothing is held for a record that owes no `@init`.
#[test]
fn holds_no_line_of_a_record_without_one() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(LISTENS, SELDOM, "in \"%s\";", async |ioc| {
        let took_long = ["1\n", "2\n", "3\n", "4\n", "5\n"].map(|line| {
            (0..2).for_each(|_| ioc.driver(reconnect));
            let begun = Instant::now();
            piece(ioc, line);
            wait_until(line, || ioc.get("REC") == line.trim_end());
            begun.elapsed() >= LONG / 2
        });
        // a loaded host may stand still for longer, but not each time
        assert!(took_long.contains(&false), "each line was held");
    });
}

/// `text` breaks off: the port has nothing behind it as the `@init` asks.
fn breaks_off(ioc: &Ioc, text: &'static str) {
    piece(ioc, text);
    std::thread::sleep(3 * BREAK); // not-a-wait: the silence it breaks off in
}

fn is_handed_over(ioc: &Ioc) {
    wait_until("the hand-over", || {
        wire(ioc).matches('I').count() >= 3 && ioc.report("REC", "active command=in ")
    });
}

/// `comes` in the pause and `then` in the time of the `in` behind it, which
/// takes no silence of the pause for its own. Each of the `values` is a digit
/// of `shown`.
fn hands_over(
    line: &str,
    init: &str,
    comes: fn(&Ioc),
    then: &'static str,
    (values, shown): (&str, &str),
) {
    let protocol = format!(
        "{line} OutTerminator = LF; ReadTimeout = 100; p {{ in \"%s\"; @init {{ out \"I\"; {init} }} }}"
    );
    test_block_on(async {
        let ioc = &ioc(&protocol, &[LISTENS, SHOWN].concat(), true, |_| {}).await;
        let begun = is_put_off(ioc);
        comes(ioc);
        in_the_pause(begun, LONG);
        is_handed_over(ioc);
        piece(ioc, then);
        ioc.until("N", values).await;
        ioc.until("SHOWN", shown).await;
    });
}

const BREAK: Duration = Duration::from_millis(100);
const LINES_POLLED: &str = "Terminator = LF; PollPeriod = 100000;";

#[test]
fn hands_over_no_line_that_broke_off() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let comes = |ioc: &Ioc| breaks_off(ioc, "4");
    hands_over(LINES_POLLED, "wait 50;", comes, "7\n", ("1", "7"));
}

#[test]
fn hands_over_no_line_that_broke_off_at_its_output() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let comes = |ioc: &Ioc| breaks_off(ioc, "4");
    hands_over(LINES_POLLED, "", comes, "7\n", ("1", "7"));
}

#[test]
fn hands_over_no_line_that_broke_off_where_no_poll_is() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let line = "Terminator = LF; PollPeriod = 0;";
    let comes = |ioc: &Ioc| breaks_off(ioc, "4");
    hands_over(line, "wait 50;", comes, "7\n", ("1", "7"));
}

/// The silence is over behind `4` only: `7` goes on.
#[test]
fn hands_over_the_line_begun_behind_one_that_broke_off() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let times = "PollPeriod = 100000; ReadTimeout = 400;";
    let silence = Duration::from_millis(400);
    let protocol = "in \"%s\"; @init { out \"I\"; }";
    with_ioc(&[LISTENS, SHOWN].concat(), times, protocol, async |ioc| {
        let begun = is_put_off(ioc);
        piece(ioc, "4");
        look_over(ioc, silence); // it has broken off
        let end = LONG - Duration::from_millis(150);
        // not-a-wait: `7` comes as the pause ends
        crate::common::sleep(end.saturating_sub(begun.elapsed()));
        let came = Instant::now();
        piece(ioc, "7");
        in_the_pause(begun, LONG);
        is_handed_over(ioc);
        piece(ioc, "8\n");
        if came.elapsed() >= silence {
            panic!("the line broke off: {}", crate::common::TOO_LATE);
        }
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC"), "78");
    });
}

/// C's record listens in the pause: its `in` takes `1` and gives up `2`.
#[test]
fn hands_over_no_line_that_broke_off_behind_another() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let comes = |ioc: &Ioc| breaks_off(ioc, "1\n2");
    hands_over(LINES_POLLED, "wait 50;", comes, "7\n", ("2", "17"));
}

#[test]
fn parts_a_line_that_broke_off_behind_another() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let comes = |ioc: &Ioc| {
        breaks_off(ioc, "1\n2");
        piece(ioc, "3\n");
    };
    hands_over(LINES_POLLED, "wait 50;", comes, "7\n", ("3", "137"));
}

/// `1` is taken and the next run still to begin as the `4` is handed over.
#[test]
fn hands_over_no_line_that_broke_off_behind_a_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let comes = |ioc: &Ioc| {
        piece(ioc, "1\n");
        breaks_off(ioc, "4");
    };
    hands_over(LINES_POLLED, "", comes, "7\n", ("2", "17"));
}

/// The port cuts the terminator off, which comes behind the line's text.
#[test]
fn hands_over_a_line_whose_end_came_alone() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let comes = |ioc: &Ioc| {
        ioc.driver(|port| {
            let eos = b"\n".into();
            port.submit_blocking(RequestOp::SetInputEos { eos }, AsynUser::new(0))
                .unwrap();
            port.interrupts().notify(octet("4"));
            port.interrupts().notify(InterruptValue {
                eom_reason: EomReason::EOS,
                ..octet("")
            });
        });
        std::thread::sleep(3 * BREAK); // not-a-wait: the silence behind it
    };
    hands_over(LINES_POLLED, "wait 50;", comes, "7\n", ("2", "47"));
}

/// The silence began before the loss and is over behind it.
#[test]
fn hands_over_the_lines_of_a_device_that_was_away() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let comes = |ioc: &Ioc| {
        let part = Duration::from_millis(60);
        piece(ioc, "4");
        std::thread::sleep(part); // not-a-wait: less than ReadTimeout
        ioc.driver(reconnect);
        std::thread::sleep(part); // not-a-wait: with the other more than it
        piece(ioc, "5\n");
    };
    hands_over(LINES_POLLED, "wait 50;", comes, "7\n", ("2", "57"));
}

/// A silence ends the message, once.
#[test]
fn hands_over_a_message_that_a_silence_ends() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let comes = |ioc: &Ioc| breaks_off(ioc, "4");
    hands_over("PollPeriod = 100000;", "wait 50;", comes, "7", ("2", "47"));
}
