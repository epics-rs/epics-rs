//! The port of an I/O Intr record is looked at beside the record: `ReadTimeout`
//! behind the last input, or behind the next poll. The look waits for a busy
//! port, until what it was for may be over.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Sender, channel};
use std::time::{Duration, Instant};

use asyn_rs::interrupt::InterruptFilter;
use asyn_rs::port::{PortFlags, QueuePriority};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::request::{OctetReadOp, RequestOp};
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::test_block_on;

use super::a_driver_callback_waits_for_no_record::{
    Ioc, NO_EOS, event, ioc, ioc_on, octet, reconnect, wait_until,
};
use super::an_init_waits_for_the_next_poll::in_the_pause;
use super::an_owed_cycle_comes_first::{LowBand, timers_due};
use super::the_end_of_init_brings_io_intr_back::{WAITS, polls};

/// `REC` runs while the low band is busy.
const RECORDS: &str = r#"
record(stringin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(PRIO, "HIGH") field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
"#;
const POLLS: &str = "Terminator = LF; PollPeriod = 500; ReadTimeout = 300; p { in \"%s\"; }";
const NO_POLLS: &str = "PollPeriod = 100000; ReadTimeout = 300; p { in \"%s\"; }";
/// Longer than both before a look.
const LOOK: Duration = Duration::from_millis(900);
const LINE_LOOK: Duration = Duration::from_millis(400);

fn reads(ioc: &Ioc) -> usize {
    ioc.reads.load(Ordering::Relaxed)
}

fn submit(port: &PortHandle, op: RequestOp) {
    port.submit_blocking(op, AsynUser::new(0)).unwrap();
}

fn write(ioc: &Ioc, data: &'static [u8]) {
    let data = data.to_vec();
    ioc.driver(|port| submit(port, RequestOp::OctetWrite { data }));
}

fn piece(ioc: &Ioc, text: &'static str) {
    ioc.driver(move |port| port.interrupts().notify(octet(text)));
}

fn pause(time: Duration) {
    // not-a-wait: the look's own time
    std::thread::sleep(time);
}

pub(super) fn busy(ioc: &Ioc) -> Sender<()> {
    let (go, wait) = channel();
    *ioc.go.lock().unwrap() = Some(wait);
    let port = ioc.port.clone();
    std::thread::spawn(move || port.write_int32_blocking(0, 0, 3));
    ioc.in_a_read();
    go
}

pub(super) fn another_reads(ioc: &Ioc) {
    ioc.driver(|port| {
        let read = OctetReadOp::Read { buf_size: 10 };
        drop(port.submit_octet_read_blocking(read, AsynUser::new(0)));
    });
}

/// The port has come to a request of the last priority, which it refuses.
fn idle(ioc: &Ioc) {
    ioc.driver(|port| {
        let last = AsynUser::new(0).with_priority(QueuePriority::Low);
        drop(port.submit_blocking(RequestOp::GetInputEos, last));
    });
}

/// Nothing of the script is left for a read to wait with.
fn read_out(ioc: &Ioc) {
    let before = reads(ioc);
    wait_until("the script's read", || reads(ioc) > before);
    idle(ioc);
}

/// The first read of `script`, which ends with what is returned.
fn held(ioc: &Ioc, script: &'static [u8]) -> Sender<()> {
    read_out(ioc);
    let (go, wait) = channel();
    *ioc.go.lock().unwrap() = Some(wait);
    write(ioc, script);
    ioc.in_a_read();
    go
}

/// `test` on `REC`, whose run has polled the port, which calls its reads back.
fn with(protocol: &str, test: impl FnOnce(&Ioc)) {
    with_devices(false, protocol, test);
}

fn with_devices(multi_device: bool, protocol: &str, test: impl FnOnce(&Ioc)) {
    let flags = PortFlags {
        multi_device,
        can_block: true,
        ..PortFlags::default()
    };
    test_block_on(async {
        NO_EOS.store(true, Ordering::Relaxed);
        let ioc = &ioc_on(flags, protocol, RECORDS, |_| {}).await;
        wait_until("a poll", || reads(ioc) > 0 && polls(ioc));
        idle(ioc);
        write(ioc, b"PTIMEOUT");
        idle(ioc);
        test(ioc);
    });
}

/// The rest is read `ReadTimeout` behind the first piece, whenever a poll asked
/// for before it ends.
fn a_poll_ends(behind: u64) {
    with(
        "PollPeriod = 500; ReadTimeout = 1000; p { in \"%s\"; }",
        |ioc| {
            let go = held(ioc, b"PTIMEOUT|2");
            ioc.while_held("REC", || {
                piece(ioc, "1");
                pause(Duration::from_millis(behind));
                drop(go);
                let over = Instant::now();
                wait_until("the rest", || ioc.left.load(Ordering::Relaxed) == 0);
                assert!(over.elapsed() < Duration::from_millis(900));
            });
            wait_until("the line", || ioc.get("N") == "1");
            assert_eq!(ioc.get("REC"), "12");
        },
    );
}

/// The port stayed open when an earlier read found no device, and is busy when
/// the line begins, whose rest comes `behind` it.
fn a_line_begun_behind_no_device(behind: Duration, line: &str) {
    with(POLLS, |ioc| {
        write(ioc, b"PGONE");
        wait_until("the next run", || ioc.get("N") == "1" && polls(ioc));
        let go = busy(ioc);
        let begun = Instant::now();
        piece(ioc, "12");
        pause(behind);
        piece(ioc, "3\n");
        in_the_pause(begun, behind + Duration::from_millis(200));
        drop(go);
        wait_until("the line", || ioc.get("N") == "2");
        assert_eq!(ioc.get("REC"), line);
    });
}

/// `2` comes while the look for the line of `1` is in the port, which then says
/// `found`: that is nothing of the time behind `2`.
fn a_piece_comes_during_the_look(found: &'static str) {
    with(
        "PollPeriod = 100000; ReadTimeout = 1000; p { in \"%s\"; }",
        |ioc| {
            let data = format!("P{found}").into_bytes();
            ioc.driver(|port| submit(port, RequestOp::OctetWrite { data }));
            let go = holds_the_next(ioc);
            piece(ioc, "1");
            ioc.in_a_read();
            let since = Instant::now();
            piece(ioc, "2");
            pause(Duration::from_millis(200));
            drop(go);
            idle(ioc);
            pause(Duration::from_millis(200));
            piece(ioc, "3");
            in_the_pause(since, Duration::from_secs(1));
            wait_until("the line", || ioc.get("REC").ends_with('3'));
            // the end of the line of `1` is due with the look
            let line = ioc.get("REC");
            assert!(["123", "23"].contains(&line.as_str()), "{line}");
        },
    );
}

/// The run ends while its look waits for the port: the cycle's own reads.
fn a_run_ends(begun: bool) {
    with(NO_POLLS, |ioc| {
        let go = busy(ioc);
        if begun {
            piece(ioc, "1");
            wait_until("the line", || ioc.get("N") == "1");
            pause(LINE_LOOK);
        }
        ioc.db_put("REC", "SCAN", "Passive");
        let before = reads(ioc);
        drop(go);
        let cycle = if begun { "2" } else { "1" };
        wait_until("the cycle", || ioc.get("N") == cycle);
        idle(ioc);
        assert_eq!(reads(ioc) - before, 1);
    });
}

/// The run polls again once the port is back.
fn a_port_closes(close: impl Fn(&PortHandle) + Copy + Send + 'static) {
    with(POLLS, |ioc| {
        ioc.driver(close);
        // not-a-wait: asyn connects for no request in the first 2 s
        std::thread::sleep(Duration::from_millis(2100));
        let before = reads(ioc);
        pause(LOOK);
        assert_eq!(reads(ioc), before);
        assert!(!ioc.port.is_connected_blocking(0).unwrap());
        ioc.driver(|port| submit(port, RequestOp::Connect));
        wait_until("a poll", || reads(ioc) > before);
    });
}

/// The run behind the one whose read, or write, finds the device gone: its
/// cycle, the second, has the loss.
fn hears_of_the_loss(ioc: &Ioc, low: Vec<LowBand>) {
    wait_until("the next run", || ioc.get("N") == "1" && polls(ioc));
    pause(LOOK);
    drop(low);
    wait_until("the loss", || ioc.get("N") == "2");
    write(ioc, b"P2\n");
    wait_until("the line", || ioc.get("N") == "3");
    assert_eq!(ioc.get("REC"), "2");
}

/// `REC` has taken `1`; its next run has found `2` begun behind that, and the
/// port with no more.
fn with_a_line_found(poll_period: u32, test: impl FnOnce(&Ioc)) {
    let protocol = format!(
        "Terminator = LF; PollPeriod = {poll_period}; ReadTimeout = 2000; p {{ in \"%s\"; }}"
    );
    with(&protocol, |ioc| {
        let before = reads(ioc);
        piece(ioc, "1\n2");
        wait_until("the next run", || {
            ioc.get("N") == "1" && polls(ioc) && reads(ioc) > before
        });
        idle(ioc);
        test(ioc);
    });
}

/// The port's next read, or `busy`'s request, ends with what is returned.
fn holds_the_next(ioc: &Ioc) -> Sender<()> {
    let (go, wait) = channel();
    *ioc.go.lock().unwrap() = Some(wait);
    go
}

/// `rest` comes when the time of the line that `begun` began is over, called
/// back with the port still in the record's own look (`looks`) or in another's
/// request, or as what the next read finds: it is none of that line's.
fn a_line_ends_in_its_time(
    ends: &str,
    (begun, rest): (&'static str, &'static str),
    looks: bool,
    called_back: bool,
) {
    let protocol = format!("{ends}; PollPeriod = 100000; ReadTimeout = 300; p {{ in \"%s\"; }}");
    with(&protocol, |ioc| {
        let script = if called_back { "TIMEOUT" } else { rest };
        let data = format!("P{script}").into_bytes();
        ioc.driver(|port| submit(port, RequestOp::OctetWrite { data }));
        let go = if looks {
            holds_the_next(ioc)
        } else {
            busy(ioc)
        };
        piece(ioc, begun);
        ioc.in_a_read();
        timers_due(LINE_LOOK);
        if called_back {
            piece(ioc, rest);
        } else {
            drop(go);
        }
        wait_until("the line", || ioc.get("N") == "1");
        assert_eq!(ioc.get("REC"), rest.trim_end());
    });
}

const SET_LENGTH: &str = "Terminator = ''; MaxInput = 3";

fn a_line_found_is_asked_for_once(poll_period: u32) {
    with_a_line_found(poll_period, |ioc| {
        let before = reads(ioc);
        let mut held = Instant::now();
        ioc.while_held("REC", || {
            wait_until("the look", || reads(ioc) > before);
            pause(Duration::from_millis(2200));
            assert_eq!(reads(ioc) - before, 1);
            held = Instant::now();
        });
        wait_until("the next run's first", || reads(ioc) > before + 1);
        pause(LINE_LOOK);
        if reads(ioc) > before + 2 {
            // `PollPeriod = 0` polls once a second
            in_the_pause(held, Duration::from_secs(1));
        }
        assert_eq!(reads(ioc) - before, 2);
        piece(ioc, "3\n");
        wait_until("the next line", || ioc.get("N") == "2");
        assert_eq!(ioc.get("REC"), "3");
    });
}

macro_rules! tests {
    ($($(#[$doc:meta])* $name:ident $test:block)*) => {$(
        $(#[$doc])*
        #[test]
        fn $name() {
            if crate::common::ran_in_own_process() {
                return;
            }
            $test
        }
    )*};
}

tests! {
    a_held_records_poll_is_asked_for_once_in_its_time {
        with(POLLS, |ioc| ioc.while_held("REC", || {
            let (since, before) = (Instant::now(), reads(ioc));
            wait_until("two looks", || reads(ioc) > before + 1);
            let looks = since.elapsed().as_millis() / 800 + 1;
            assert!((reads(ioc) - before) as u128 <= looks + 1);
        }));
    }
    the_rest_of_a_line_is_asked_for_once {
        with(NO_POLLS, |ioc| {
            let before = reads(ioc);
            piece(ioc, "1");
            wait_until("the line", || ioc.get("REC") == "1" && polls(ioc));
            idle(ioc);
            // for the line, and the next run's first
            assert_eq!(reads(ioc) - before, 2);
        });
    }
    the_rest_of_a_line_is_asked_for_once_for_a_held_record {
        with(NO_POLLS, |ioc| {
            let before = reads(ioc);
            let begun = Instant::now();
            piece(ioc, "1");
            ioc.while_held("REC", || {
                in_the_pause(begun, Duration::from_millis(300));
                wait_until("the look", || reads(ioc) > before);
                pause(LOOK);
                assert_eq!(reads(ioc) - before, 1);
            });
        });
    }
    the_rest_of_a_line_found_is_asked_for_once_for_a_held_record {
        a_line_found_is_asked_for_once(100_000);
    }
    the_rest_of_a_line_found_is_asked_for_once_where_no_poll_is {
        a_line_found_is_asked_for_once(0);
    }
    a_line_found_goes_on_with_what_the_looks_read {
        with_a_line_found(100_000, |ioc| {
            write(ioc, b"P3|4\n");
            ioc.while_held("REC", || {
                wait_until("the rest", || ioc.left.load(Ordering::Relaxed) == 0);
            });
            wait_until("the line", || ioc.get("N") == "2");
            assert_eq!(ioc.get("REC"), "234");
        });
    }
    a_line_ends_in_its_time_beside_a_look {
        a_line_ends_in_its_time(SET_LENGTH, ("34", "567"), true, true);
    }
    a_terminated_line_ends_in_its_time_beside_a_look {
        a_line_ends_in_its_time("Terminator = LF", ("2", "3\n"), true, true);
    }
    a_line_ends_in_its_time_at_a_busy_port {
        a_line_ends_in_its_time(SET_LENGTH, ("34", "567"), false, true);
    }
    a_line_ends_in_its_time_with_nobody_to_read {
        a_line_ends_in_its_time(SET_LENGTH, ("34", "567"), false, false);
    }
    /// What it reads begins the next one.
    a_line_ends_in_its_time_before_the_look_does {
        with(NO_POLLS, |ioc| {
            write(ioc, b"P2");
            let go = holds_the_next(ioc);
            piece(ioc, "1");
            ioc.in_a_read();
            wait_until("the line", || ioc.get("N") == "1");
            assert_eq!(ioc.get("REC"), "1");
            drop(go);
            wait_until("the next line", || ioc.get("N") == "2");
            assert_eq!(ioc.get("REC"), "2");
        });
    }
    /// The held record keeps the next run from its first poll.
    a_look_that_takes_long_is_the_only_question {
        with(NO_POLLS, |ioc| {
            write(ioc, b"P2");
            let go = holds_the_next(ioc);
            let before = reads(ioc);
            ioc.while_held("REC", || {
                piece(ioc, "1");
                ioc.in_a_read();
                pause(LOOK);
                drop(go);
                idle(ioc);
                assert_eq!(reads(ioc) - before, 1);
            });
            wait_until("the line", || ioc.get("N") == "1");
            assert_eq!(ioc.get("REC"), "12");
        });
    }
    /// It says nothing of the time behind the newer line, whose rest comes.
    a_look_for_the_line_before {
        with("PollPeriod = 100000; ReadTimeout = 1000; p { in \"%s\"; }", |ioc| {
            let go = busy(ioc);
            piece(ioc, "1");
            wait_until("the line's end", || ioc.get("REC") == "1" && polls(ioc));
            piece(ioc, "2");
            let before = reads(ioc);
            drop(go);
            wait_until("the look", || reads(ioc) > before);
            idle(ioc);
            write(ioc, b"P3");
            another_reads(ioc);
            wait_until("the line", || ioc.get("N") == "2");
            assert_eq!(ioc.get("REC"), "23");
        });
    }
    a_piece_that_comes_during_the_look {
        a_piece_comes_during_the_look("TIMEOUT");
    }
    a_look_that_fails_ends_no_line {
        a_piece_comes_during_the_look("FAULT");
    }
    a_line_begun_behind_a_read_that_found_no_device {
        a_line_begun_behind_no_device(Duration::from_millis(100), "123");
    }
    a_line_that_ends_behind_a_read_that_found_no_device {
        a_line_begun_behind_no_device(LINE_LOOK, "3");
    }
    /// What the record hears first when it is free again is the rest.
    a_line_whose_rest_waits_for_the_record {
        with(NO_POLLS, |ioc| {
            let begun = Instant::now();
            piece(ioc, "1");
            ioc.while_held("REC", || {
                piece(ioc, "2");
                in_the_pause(begun, Duration::from_millis(300));
                pause(LINE_LOOK);
            });
            wait_until("the line", || ioc.get("N") == "1");
            assert_eq!(ioc.get("REC"), "12");
        });
    }
    /// The port was asked before the line began, and answers in its time.
    a_poll_that_ends_in_a_line {
        a_poll_ends(500);
    }
    /// Or behind it.
    a_poll_that_takes_long {
        a_poll_ends(1100);
    }
    // `2` behind the look that found nothing more than `ReadTimeout` behind `1`:
    // two lines, though the poll that read `1` ended just before the look.
    a_piece_another_listener_holds {
        with("PollPeriod = 500; ReadTimeout = 1000; p { in \"%s\"; }", |ioc| {
            let go = held(ioc, b"P1");
            ioc.while_held("REC", || {
                let (told, called) = channel();
                let all = InterruptFilter::default();
                let interrupts = ioc.port.interrupts();
                let slow = interrupts.register_sync_callback(all, move |_| {
                    told.send(()).unwrap();
                    pause(Duration::from_millis(1100));
                });
                drop(go);
                called.recv().unwrap();
                drop(slow);
                idle(ioc);
                piece(ioc, "2");
            });
            wait_until("two lines", || ioc.get("N") == "2");
            assert_eq!(ioc.get("REC"), "2");
        });
    }
    a_port_that_answers_with_errors {
        with(NO_POLLS, |ioc| {
            ioc.while_held("REC", || {
                write(ioc, b"PFAULT|FAULT|FAULT|FAULT|FAULT");
                let before = reads(ioc);
                piece(ioc, "1");
                wait_until("a look", || reads(ioc) > before);
                pause(LOOK);
                assert_eq!(reads(ioc) - before, 1);
            });
        });
    }
    a_port_that_answers_with_nothing {
        with("PollPeriod = 0; ReadTimeout = 100; p { in \"%s\"; }", |ioc| {
            ioc.while_held("REC", || {
                write(ioc, b"PNOTHING");
                piece(ioc, "1");
                let before = reads(ioc);
                pause(LOOK);
                // the first puts its own proof off
                let asked = reads(ioc) - before;
                assert!((1..=2).contains(&asked), "{asked}");
            });
        });
    }
    /// Nobody asks, but for the end of a silence.
    a_port_that_is_not_polled {
        with("Terminator = LF; PollPeriod = 100000; ReadTimeout = 100; p { in \"%s\"; }", |ioc| {
            piece(ioc, "1\n");
            wait_until("the line", || ioc.get("REC") == "1" && polls(ioc));
            pause(LOOK);
            let before = reads(ioc);
            pause(LOOK);
            assert_eq!(reads(ioc) - before, 0);
        });
    }
    a_run_that_waits_for_an_event {
        let times = "Terminator = LF; PollPeriod = 200; ReadTimeout = 100;";
        with(&format!("{times} p {{ in \"%s\"; event(4); }}"), |ioc| {
            piece(ioc, "1\n");
            wait_until("the event's wait", || ioc.report("REC", WAITS));
            let before = reads(ioc);
            pause(2 * LOOK);
            assert!(reads(ioc) - before <= 1);
        });
    }
    a_run_that_asks_for_its_input {
        let own = "ReadTimeout = 300; p { in \"%s\"; wait 1500; in \"%s\"; }";
        with(&format!("Terminator = LF; PollPeriod = 100000; {own}"), |ioc| {
            let (begun, wait) = (Instant::now(), Duration::from_millis(1500));
            write(ioc, b"P1\n");
            ioc.db_put("REC", "SCAN", "Passive");
            wait_until("the wait", || {
                ioc.report("REC", "active command=wait ") || begun.elapsed() >= wait
            });
            write(ioc, b"P2\n");
            let before = reads(ioc);
            pause(LOOK);
            let read = reads(ioc) - before;
            if read > 0 {
                in_the_pause(begun, wait);
            }
            assert_eq!(read, 0);
            wait_until("the cycle", || ioc.get("N") == "1");
            assert_eq!(["REC", "REC.SEVR"].map(|pv| ioc.get(pv)), ["2", "0"]);
        });
    }
    a_run_that_ended {
        a_run_ends(false);
    }
    a_run_that_ended_in_a_line {
        a_run_ends(true);
    }
    /// The record hears of the connection first, and the run goes on.
    a_loss_over_before_it_was_seen {
        with(POLLS, |ioc| {
            ioc.while_held("REC", || {
                ioc.driver(reconnect);
                pause(LOOK);
            });
            write(ioc, b"P1\n");
            let line = || ["REC", "REC.SEVR"].map(|pv| ioc.get(pv)) == ["1", "0"];
            wait_until("the line", line);
        });
    }
    /// The look is due as the port tells of its connection.
    a_port_that_connects_again_and_again {
        let protocol = "PollPeriod = 100000; ReadTimeout = 0; p { in \"%s\"; }";
        with(protocol, |ioc| {
            let over = AtomicBool::new(false);
            std::thread::scope(|threads| {
                threads.spawn(|| {
                    while !over.load(Ordering::Relaxed) {
                        piece(ioc, "1");
                    }
                });
                for _ in 0..3000 {
                    ioc.driver(reconnect);
                }
                over.store(true, Ordering::Relaxed);
            });
        });
    }
    /// The first message's silence is over while nobody can ask.
    a_port_that_is_disabled_as_the_look_is_due {
        with(NO_POLLS, |ioc| {
            ioc.while_held("REC", || {
                piece(ioc, "1");
                ioc.driver(|port| submit(port, RequestOp::SetEnable { yes: false }));
                pause(LOOK);
                ioc.driver(|port| submit(port, RequestOp::SetEnable { yes: true }));
                pause(LOOK);
                piece(ioc, "2");
            });
            wait_until("two messages", || ioc.get("N") == "2");
        });
    }
    a_held_record_whose_port_connects_again {
        with(POLLS, |ioc| {
            ioc.driver(|port| submit(port, RequestOp::SetAutoConnect { yes: false }));
            ioc.while_held("REC", || {
                ioc.driver(|port| submit(port, RequestOp::Disconnect));
                pause(2 * LOOK);
                ioc.driver(|port| submit(port, RequestOp::Connect));
                let before = reads(ioc);
                wait_until("the polls", || reads(ioc) > before + 1);
            });
        });
    }
    /// The look reads what the device says first on a new connection, but the
    /// record has heard of that before.
    a_greeting_for_the_init_of_a_held_record {
        test_block_on(async {
            NO_EOS.store(true, Ordering::Relaxed);
            let greets = |port: &PortHandle, data: &[u8]| {
                submit(port, RequestOp::OctetWrite { data: data.into() });
            };
            let protocol = "PollPeriod = 500; ReadTimeout = 300; \
                            @init { in \"HELLO%(X)d\"; } p { in \"%s\"; }";
            let records = format!("{RECORDS} record(longin, \"X\") {{}}");
            let ioc = &ioc(protocol, &records, true, |port| greets(port, b"PHELLO1")).await;
            ioc.until("X", "1").await;
            wait_until("a poll", || polls(ioc));
            // the look for the end of that one is over
            pause(LOOK);
            idle(ioc);
            ioc.while_held("REC", || {
                ioc.driver(move |port| {
                    reconnect(port);
                    greets(port, b"PHELLO2");
                });
                wait_until("the look", || ioc.left.load(Ordering::Relaxed) == 0);
            });
            ioc.until("X", "2").await;
            wait_until("a poll", || polls(ioc));
            write(ioc, b"P5");
            ioc.until("REC", "5").await;
            ioc.until("N", "1").await;
        });
    }
    a_port_disconnected {
        a_port_closes(|port| {
            submit(port, RequestOp::SetAutoConnect { yes: false });
            submit(port, RequestOp::Disconnect);
        });
    }
    /// A request would have asyn connect the device again, and read it.
    a_device_disconnected_on_a_port_of_many {
        with_devices(true, POLLS, |ioc| {
            ioc.driver(|port| {
                let device = AsynUser::new(0).with_addr(0);
                port.submit_blocking(RequestOp::Disconnect, device).unwrap();
            });
            let before = reads(ioc);
            ioc.while_held("REC", || {
                // asyn connects for no request in the first 2 s
                pause(Duration::from_millis(2100));
                piece(ioc, "1");
                pause(LOOK);
            });
            assert_eq!(reads(ioc) - before, 0);
        });
    }
    /// The next poll would have asyn try again, whose own attempt has failed.
    a_port_that_connects_by_itself {
        a_port_closes(|port| {
            port.write_int32_blocking(0, 0, 8).unwrap();
            submit(port, RequestOp::Disconnect);
        });
    }
    a_port_closed_by_its_driver {
        a_port_closes(|port| {
            submit(port, RequestOp::SetAutoConnect { yes: false });
            port.write_int32_blocking(0, 0, 5).unwrap();
        });
    }
    /// The read of the run before finds the device gone.
    a_loss_the_run_is_still_to_be_told {
        with(POLLS, |ioc| {
            let go = held(ioc, b"PGONE");
            let low = LowBand::all(1);
            ioc.while_held("REC", || {
                piece(ioc, "1\n");
                drop(go);
                idle(ioc);
            });
            hears_of_the_loss(ioc, low);
        });
    }
    /// The same found by the write of a run that is over, on a port that stays
    /// connected.
    a_loss_by_a_write_the_run_is_still_to_be_told {
        let times = "Terminator = LF; PollPeriod = 500; ReadTimeout = 300;";
        with(&format!("{times} p {{ wait 300; in \"%s\"; out \"GONE\"; }}"), |ioc| {
            read_out(ioc);
            let low = LowBand::all(1);
            let (go, wait) = channel();
            *ioc.go.lock().unwrap() = Some(wait);
            piece(ioc, "1\n");
            wait_until("the write", || ioc.go.lock().unwrap().is_none());
            ioc.while_held("REC", || {
                ioc.db_put("REC", "SCAN", "Passive");
                let begun = Instant::now();
                ioc.db_put("REC", "SCAN", "I/O Intr");
                drop(go);
                idle(ioc);
                let waits = ioc.report("REC", "active command=wait ");
                in_the_pause(begun, Duration::from_millis(300));
                assert!(waits);
            });
            hears_of_the_loss(ioc, low);
        });
    }
    /// The port says it never lost the device, and is looked at on.
    a_device_gone_from_a_port_that_stays {
        with(POLLS, |ioc| {
            write(ioc, b"PGONE");
            wait_until("the next run", || ioc.get("N") == "1" && polls(ioc));
            assert!(ioc.port.is_connected_blocking(0).unwrap());
            ioc.while_held("REC", || {
                let before = reads(ioc);
                wait_until("two looks", || reads(ioc) > before + 1);
            });
        });
    }
    /// The next look is due again, and has not been asked for.
    a_look_the_port_is_long_at {
        with(POLLS, |ioc| {
            ioc.while_held("REC", || {
                let go = held(ioc, b"PTIMEOUT");
                let before = reads(ioc);
                pause(2 * LOOK);
                let since = Instant::now();
                drop(go);
                idle(ioc);
                let more = reads(ioc) - before;
                assert!(more == 0 || since.elapsed() >= LOOK - Duration::from_millis(100));
            });
        });
    }
    the_records_own_write_and_in_wait_for_the_port {
        let own = "Terminator = LF; ReadTimeout = 1000; p { in \"%s\"; out \"B\"; in \"HELLO\"; event(4); }";
        with(&format!("PollPeriod = 100000; {own}"), |ioc| {
            write(ioc, b"P");
            let go = busy(ioc);
            piece(ioc, "2\n");
            wait_until("the output", || ioc.report("REC", "active command=out "));
            let before = reads(ioc);
            pause(LINE_LOOK + Duration::from_secs(1));
            drop(go);
            wait_until("the event's wait", || ioc.report("REC", WAITS));
            idle(ioc);
            // for old input, for the line and for more
            assert_eq!(reads(ioc) - before, 3);
            ioc.driver(|port| port.interrupts().notify(event(4)));
            wait_until("the cycle", || ioc.get("N") == "1");
            assert_eq!(["REC", "REC.SEVR"].map(|pv| ioc.get(pv)), ["2", "0"]);
        });
    }
}
