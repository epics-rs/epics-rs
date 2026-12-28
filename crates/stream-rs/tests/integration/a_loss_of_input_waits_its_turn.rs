//! Input lost because too much came while the record was held is met where it
//! is missing: the lines before it are read first, the record shows it once,
//! and what is left of the line it cut is no value.

use std::sync::mpsc::channel;

use asyn_rs::interpose::EomReason;
use asyn_rs::interrupt::InterruptValue;
use asyn_rs::port_handle::PortHandle;
use asyn_rs::request::RequestOp;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::test_block_on;

use super::a_driver_callback_waits_for_no_record::{Ioc, event, ioc, octet, reconnect, wait_until};
use super::an_owed_cycle_comes_first::LowBand;

/// `LOG` gets two digits of each cycle of `REC`: its value and its `SEVR`.
const RECORDS: &str = r#"
record(longin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "SHOWN") }
record(calc, "SHOWN") { field(INPA, "REC") field(INPB, "REC.SEVR")
    field(CALC, "VAL*100+A*10+B") field(FLNK, "LOG") }
record(int64out, "LOG") { field(DOL, "SHOWN") field(OMSL, "closed_loop") }
record(longin, "T") { }
record(stringin, "CMD") { field(VAL, "P1\n") }
"#;

fn with_ioc(protocol: &str, go: impl AsyncFnOnce(&Ioc)) {
    let protocol =
        format!("Terminator = LF; ReadTimeout = 100000; PollPeriod = 100000; {protocol}");
    test_block_on(async {
        go(&ioc(&protocol, RECORDS, true, |_| {}).await).await;
    });
}

fn waits_in(ioc: &Ioc, state: &str) {
    wait_until(state, || ioc.report("REC", state));
    if state == "AsyncMode" {
        // the end of the first read is an event, which would part the pieces
        ioc.driver(Ioc::port_idle);
    }
}

/// `first`, more zeros than are kept, and `last`, which is lost.
pub(super) fn too_much(port: &PortHandle, first: &str, last: &str) {
    piece(port, first);
    let zeros = "0".repeat(1024);
    for _ in 0..2100 {
        piece(port, &zeros);
    }
    piece(port, last);
}

fn piece(port: &PortHandle, text: &str) {
    port.interrupts().notify(octet(text));
}

pub(super) fn held(ioc: &Ioc, input: impl FnOnce(&PortHandle) + Send + 'static) {
    ioc.while_held("REC", || ioc.driver(input));
}

fn give(ioc: &Ioc, text: &'static str) {
    ioc.driver(move |port| piece(port, text));
}

fn go_on(ioc: &Ioc) {
    waits_in(ioc, "active command=event ");
    ioc.driver(|port| port.interrupts().notify(event(4)));
}

/// The cycles of `REC` so far are `cycles` and no others.
fn shows(ioc: &Ioc, cycles: &str) {
    let cycles = cycles.replace(' ', "");
    let cycles = cycles.trim_start_matches('0');
    wait_until(cycles, || {
        let now = ioc.get("LOG");
        assert!(
            now == "0" || cycles.starts_with(&now),
            "{now}, not {cycles}"
        );
        now == cycles
    });
}

const LINES: &str = "p { in \"%d\"; }";

#[test]
fn inside_a_line() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(LINES, async |ioc| {
        waits_in(ioc, "AsyncMode");
        held(ioc, |port| too_much(port, "1\n2\n3", "4"));
        shows(ioc, "10 20 23");
        give(ioc, "5\n9\n");
        shows(ioc, "10 20 23 90");
    });
}

#[test]
fn up_to_the_end_of_a_line() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(LINES, async |ioc| {
        waits_in(ioc, "AsyncMode");
        held(ioc, |port| too_much(port, "1\n2\n", "4\n"));
        shows(ioc, "10 20 23");
        give(ioc, "9\n");
        shows(ioc, "10 20 23 90");
    });
}

/// The last piece that is lost has whole lines behind the one that is cut.
#[test]
fn up_to_the_middle_of_a_piece() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(LINES, async |ioc| {
        waits_in(ioc, "AsyncMode");
        held(ioc, |port| too_much(port, "1\n", "4\n5\n6\n0"));
        shows(ioc, "10 13 50 60");
        give(ioc, "9\n");
        shows(ioc, "10 13 50 60 90");
    });
}

/// The driver told that the line ends here.
#[test]
fn a_cut_line_with_an_end() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(LINES, async |ioc| {
        waits_in(ioc, "AsyncMode");
        held(ioc, |port| too_much(port, "1\n2\n3", "4"));
        shows(ioc, "10 20 23");
        ioc.driver(|port| {
            port.interrupts().notify(InterruptValue {
                eom_reason: EomReason::END,
                ..octet("5")
            });
        });
        give(ioc, "9\n");
        shows(ioc, "10 20 23 90");
    });
}

#[test]
fn inside_a_terminator() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc("Terminator = CR LF; p { in \"%d\"; }", async |ioc| {
        waits_in(ioc, "AsyncMode");
        held(ioc, |port| too_much(port, "1\r\n2", "3\r"));
        shows(ioc, "10 13");
        give(ioc, "\n5\r\n");
        shows(ioc, "10 13 50");
        held(ioc, |port| too_much(port, "6\r\n", "7"));
        shows(ioc, "10 13 50 60 63");
        for text in ["8\n\r", "8", "\r", "\n9\r\n"] {
            give(ioc, text);
        }
        shows(ioc, "10 13 50 60 63 90");
    });
}

/// Without a terminator nothing tells where the next message begins.
#[test]
fn without_a_terminator() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(
        "Terminator = \"\"; ReadTimeout = 100; p { in \"%d\"; }",
        async |ioc| {
            waits_in(ioc, "AsyncMode");
            held(ioc, |port| too_much(port, "1", "2"));
            shows(ioc, "03");
            give(ioc, "9");
            shows(ioc, "03 90");
        },
    );
}

/// No run pairs a line before a loss with one behind it.
#[test]
fn between_the_lines_of_a_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc("p { in \"%(T)d\"; in \"%d\"; }", async |ioc| {
        waits_in(ioc, "AsyncMode");
        held(ioc, |port| too_much(port, "1\n2\n3\n", "4\n"));
        shows(ioc, "20 23");
        assert_eq!(ioc.get("T"), "3");
        give(ioc, "8\n9\n");
        shows(ioc, "20 23 90");
        assert_eq!(ioc.get("T"), "8");
    });
}

const AT_AN_EVENT: &str = "p { in \"%(T)d\"; event(4) 100000; in \"%d\"; }";

#[test]
fn twice_before_an_in() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(AT_AN_EVENT, async |ioc| {
        waits_in(ioc, "AsyncMode");
        give(ioc, "1\n");
        waits_in(ioc, "active command=event ");
        held(ioc, |port| too_much(port, "2\n", "0\n"));
        drop(LowBand::all(1));
        held(ioc, |port| too_much(port, "3\n", "0"));
        go_on(ioc);
        // the next run meets the first loss at its first `in`, the one after
        // that the second at its second
        shows(ioc, "20 23");
        go_on(ioc);
        shows(ioc, "20 23 23");
        assert_eq!(ioc.get("T"), "3");
        give(ioc, "0\n4\n5\n");
        go_on(ioc);
        shows(ioc, "20 23 23 50");
    });
}

/// Losses with nothing between them are one.
#[test]
fn twice_with_nothing_between() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(AT_AN_EVENT, async |ioc| {
        waits_in(ioc, "AsyncMode");
        give(ioc, "1\n");
        waits_in(ioc, "active command=event ");
        held(ioc, |port| too_much(port, "2\n", "0"));
        held(ioc, |port| too_much(port, "0", "0\n"));
        go_on(ioc);
        shows(ioc, "20 23");
        give(ioc, "4\n5\n");
        go_on(ioc);
        shows(ioc, "20 23 50");
    });
}

/// The record shows it after an `@init` that does not meet it.
#[test]
fn during_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "@init { out \"P1\"; in \"%(T)d\"; out \"F\"; event(4) 100000; }";
    with_ioc(&format!("p {{ {init} in \"%d\"; }}"), async |ioc| {
        waits_in(ioc, "AsyncMode");
        ioc.driver(reconnect);
        waits_in(ioc, "active command=event ");
        held(ioc, |port| too_much(port, "2\n3", "0"));
        go_on(ioc);
        shows(ioc, "20 23");
        give(ioc, "5\n9\n");
        shows(ioc, "20 23 90");
    });
}

/// A read that fails is a loss too.
#[test]
fn a_fault_in_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = r#"OutTerminator = ""; p { @init { out "%(CMD)s"; in "%(T)d"; } in "%d"; }"#;
    with_ioc(protocol, async |ioc| {
        waits_in(ioc, "AsyncMode");
        ioc.put("CMD", "VAL", "P12|FAULT");
        ioc.driver(reconnect);
        shows(ioc, "03");
        give(ioc, "8\n");
        shows(ioc, "03 80");
    });
}

/// A run of the record's own skips the rest of the line too, and a read that
/// failed is told though all there was before it is skipped.
fn before_a_read_of_its_own(terminator: &str, whole: &'static str) {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol =
        format!(r#"InTerminator = {terminator}; p {{ in "%*d"; event(4) 100000; in "%d"; }}"#);
    let pieces = |ioc: &Ioc, pieces: &'static str| {
        ioc.driver(|port| {
            let write = RequestOp::OctetWrite {
                data: pieces.into(),
            };
            port.submit_blocking(write, AsynUser::new(0)).unwrap();
        });
    };
    with_ioc(&protocol, async |ioc| {
        waits_in(ioc, "AsyncMode");
        // the pass its aborted run asked for starts one of its own
        ioc.put("REC", "SCAN", "Passive");
        shows(ioc, "03");
        pieces(ioc, whole);
        ioc.put("REC", "PROC", "1");
        waits_in(ioc, "active command=event ");
        held(ioc, |port| too_much(port, "2", "3"));
        go_on(ioc);
        shows(ioc, "03 03");
        pieces(ioc, "Q4|FAULT");
        ioc.put("REC", "PROC", "1");
        shows(ioc, "03 03 03");
        assert_eq!(ioc.get("REC.STAT"), "17");
        pieces(ioc, whole);
        ioc.put("REC", "PROC", "1");
        go_on(ioc);
        shows(ioc, "03 03 03 80");
    });
}

#[test]
fn before_a_read_that_cuts_the_terminator_off() {
    before_a_read_of_its_own("LF", "Q5\n|7\n|8\n");
}

#[test]
fn before_a_read_that_takes_half_a_terminator_back() {
    before_a_read_of_its_own("CR LF", "Q5\r|\n|7\r|\n|8\r|\n");
}

/// The end of the cut line is one for the protocol that was cut.
#[test]
fn before_a_reload() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(LINES, async |ioc| {
        waits_in(ioc, "AsyncMode");
        held(ioc, |port| too_much(port, "1\n2\n3", "4"));
        shows(ioc, "10 20 23");
        let protocol = "Terminator = ';'; PollPeriod = 100000; p { in \"%d\"; }";
        ioc.reload("REC", protocol, "AsyncMode").output();
        shows(ioc, "10 20 23 23");
        give(ioc, "5;9;");
        shows(ioc, "10 20 23 23 50 90");
    });
}

/// A handler that runs is no other case.
#[test]
fn before_a_reload_of_a_handler() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%d\"; event(4) 100; @replytimeout { wait 100000; } }";
    with_ioc(protocol, async |ioc| {
        waits_in(ioc, "AsyncMode");
        held(ioc, |port| too_much(port, "1\n2", "4"));
        waits_in(ioc, "WaitPending");
        let protocol = "Terminator = ';'; PollPeriod = 100000; p { in \"%d\"; }";
        ioc.reload("REC", protocol, "AsyncMode").output();
        give(ioc, "5;9;");
        wait_until("the 9", || ioc.get("LOG").ends_with("90"));
        assert!(ioc.get("LOG").ends_with("5090"), "{}", ioc.get("LOG"));
    });
}

/// The rest of a frame ends where it is full: a device need not send the
/// terminator then.
const FRAME: usize = 2_200_000;

/// `next` comes behind the loss.
fn inside_a_frame(terminator: &str, next: Vec<String>) {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = format!("Terminator = {terminator}; MaxInput = {FRAME}; p {{ in \"%d\"; }}");
    with_ioc(&protocol, async |ioc| {
        waits_in(ioc, "AsyncMode");
        held(ioc, |port| too_much(port, "0", "0"));
        shows(ioc, "03");
        for next in next {
            // two frames at once are more than is kept for a record
            drop(LowBand::all(1));
            ioc.driver(move |port| piece(port, &next));
        }
        shows(ioc, "03 50");
    });
}

fn a_frame_and_a_good_one() -> Vec<String> {
    vec!["0".repeat(FRAME - 1), " ".repeat(FRAME - 1) + "5"]
}

#[test]
fn inside_a_frame_that_may_have_a_terminator() {
    inside_a_frame("LF", a_frame_and_a_good_one());
}

/// How much of the frame was lost is not known, where the line ends is.
#[test]
fn inside_a_frame_before_a_terminator() {
    inside_a_frame("LF", vec![" ".repeat(FRAME) + "7\n5\n"]);
}

#[test]
fn inside_a_frame_without_a_terminator() {
    inside_a_frame("''", a_frame_and_a_good_one());
}

/// It does not end the `@init` of a reconnect that waits for input.
#[test]
fn in_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "ReplyTimeout = 100000; ReadTimeout = 100000;
        p { @init { out \"QHELLO\\n|TIMEOUT|HELLO\"; in \"HELLO\"; } in \"%d\"; }";
    with_ioc(protocol, async |ioc| {
        waits_in(ioc, "AsyncMode");
        ioc.driver(Ioc::port_idle);
        let (go, wait) = channel();
        *ioc.go.lock().unwrap() = Some(wait);
        // the port connects again by itself
        ioc.driver(|port| {
            port.submit_blocking(RequestOp::Disconnect, AsynUser::new(0))
                .unwrap();
        });
        wait_until("the read", || ioc.go.lock().unwrap().is_none());
        held(ioc, |port| too_much(port, "HELL", "O\n1\n"));
        // the read under way is behind the loss, the next one has the answer
        go.send(()).unwrap();
        shows(ioc, "03 10");
        give(ioc, "5\n9\n");
        shows(ioc, "03 10 50 90");
    });
}

/// What is lost is no reply to the run behind the `@init`, which reads the
/// late one to the `@init`.
#[test]
fn in_an_init_before_a_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    an_init_before_a_run("B", "", "10 20");
}

/// The run takes no input yet where the lost line ends: neither what comes of
/// the late reply nor its own is skipped with that.
#[test]
fn in_an_init_before_a_run_that_does_not_listen_yet() {
    if crate::common::ran_in_own_process() {
        return;
    }
    an_init_before_a_run("QHELLO|", "out \"X\";", "10 10");
}

/// The lost line ends while the run behind the `@init` waits for an event: the
/// next one is whole.
#[test]
fn in_an_init_before_a_run_that_waits_for_an_event() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "ReplyTimeout = 100000;
        p { @init { out \"B\"; in \"HELLO\"; } event(4) 100000; in \"%d\"; }";
    with_ioc(protocol, async |ioc| {
        waits_in(ioc, "active command=event ");
        // it still hears a piece that no read of its own has asked for
        ioc.db_put("REC", "SCAN", "Passive");
        go_on(ioc);
        shows(ioc, "03");
        let (_go, wait) = channel();
        *ioc.go.lock().unwrap() = Some(wait);
        ioc.driver(|port| {
            port.submit_blocking(RequestOp::Disconnect, AsynUser::new(0))
                .unwrap();
        });
        ioc.in_a_read();
        ioc.put("REC", "PROC", "1");
        held(ioc, |port| too_much(port, "HELL", "4\n"));
        go_on(ioc);
        waits_in(ioc, "AcceptInput");
        give(ioc, "7\n");
        shows(ioc, "03 70");
    });
}

fn an_init_before_a_run(asks: &str, first: &str, cycles: &str) {
    let protocol = format!(
        "ReplyTimeout = 100000; ReadTimeout = 100000;
        p {{ @init {{ out \"{asks}\"; in \"HELLO\"; }}
            {first} out \"P7\"; in \"%{{4|7|HELLO}}\"; event(4); }}"
    );
    with_ioc(&protocol, async |ioc| {
        waits_in(ioc, "active command=event ");
        // it still hears a piece that no read of its own has asked for
        ioc.db_put("REC", "SCAN", "Passive");
        go_on(ioc);
        shows(ioc, "10");
        let (go, wait) = channel();
        *ioc.go.lock().unwrap() = Some(wait);
        ioc.driver(|port| {
            port.submit_blocking(RequestOp::Disconnect, AsynUser::new(0))
                .unwrap();
        });
        ioc.in_a_read();
        ioc.put("REC", "PROC", "1");
        held(ioc, |port| too_much(port, "HELL", "4\n"));
        waits_in(ioc, "LockPending");
        go.send(()).unwrap();
        go_on(ioc);
        shows(ioc, cycles);
    });
}

/// The line that comes by a new connection is whole.
#[test]
fn before_a_reconnect() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(LINES, async |ioc| {
        waits_in(ioc, "AsyncMode");
        held(ioc, |port| too_much(port, "1\n", "0"));
        shows(ioc, "10 13");
        ioc.driver(reconnect);
        give(ioc, "9\n");
        shows(ioc, "10 13 90");
    });
}

/// So is the answer to an output, which drops all input before it.
#[test]
fn before_an_output() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%(T)d\"; event(4) 100000; out \"Q\"; in \"%d\"; }";
    with_ioc(protocol, async |ioc| {
        waits_in(ioc, "AsyncMode");
        give(ioc, "1\n");
        waits_in(ioc, "active command=event ");
        held(ioc, |port| too_much(port, "2\n", "0"));
        go_on(ioc);
        waits_in(ioc, "active command=in ");
        give(ioc, "9\n");
        shows(ioc, "90");
    });
}

/// So is one that comes by a connection made with the record still held.
#[test]
fn before_a_reconnect_in_one_hold() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(LINES, async |ioc| {
        waits_in(ioc, "AsyncMode");
        held(ioc, |port| {
            too_much(port, "1\n", "0");
            reconnect(port);
        });
        shows(ioc, "10 13");
        give(ioc, "9\n");
        shows(ioc, "10 13 90");
    });
}

/// Unless its start is lost as well: its end is no line then.
#[test]
fn on_both_sides_of_a_reconnect() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(LINES, async |ioc| {
        waits_in(ioc, "AsyncMode");
        held(ioc, |port| {
            too_much(port, "1\n", "0");
            reconnect(port);
            piece(port, "12");
        });
        shows(ioc, "10 13");
        give(ioc, "34\n");
        give(ioc, "9\n");
        shows(ioc, "10 13 90");
    });
}
