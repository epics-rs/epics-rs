//! An I/O Intr record whose protocol is slower than its device takes what
//! has come in order, until the next input is a second old: it goes on at the
//! newest then, until it has waited for the device again. C is as current,
//! for it joins what comes during a run and drops that when it matches as
//! nothing.

use std::io::Write;
use std::sync::mpsc::channel;
use std::time::{Duration, Instant};

use asyn_rs::request::RequestOp;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::test_block_on;

use super::a_driver_callback_waits_for_no_record::{Ioc, ioc, wait_until};
use super::a_piece_of_many_lines::{RECORDS, S, piece, with_ioc};
use super::asyn::ip_port;
use super::the_end_of_init_brings_io_intr_back::{WAITS, event, polls};

const OLD: Duration = Duration::from_secs(1);
/// Its run takes an input and lasts until the event.
const P: &str = "p { in 'E%d'; event(4); }";

fn waits(ioc: &Ioc) {
    wait_until("the event's wait", || ioc.report("REC", WAITS));
}

/// The runs that take what is kept, and the one that waits for more.
fn caught_up(ioc: &Ioc) {
    loop {
        let at_in = std::cell::Cell::new(false);
        wait_until("the next wait", || {
            at_in.set(polls(ioc));
            at_in.get() || ioc.report("REC", WAITS)
        });
        if !at_in.get() {
            ioc.driver(event);
            continue;
        }
        ioc.driver(Ioc::port_idle);
        if polls(ioc) {
            return;
        }
    }
}

/// The device's next read finds `text` there.
fn in_the_device(ioc: &Ioc, text: &str) {
    let write = RequestOp::OctetWrite {
        data: format!("P{text}").into_bytes(),
    };
    ioc.port.submit_blocking(write, AsynUser::new(0)).unwrap();
}

/// The first of `pieces` begins a run, which the others come in and which
/// lasts until they are old.
async fn old(ioc: &Ioc, pieces: &[&'static str], seen: &str) {
    piece(ioc, pieces[0]);
    waits(ioc);
    for text in &pieces[1..] {
        piece(ioc, text);
    }
    let since = Instant::now();
    wait_until("a second", || since.elapsed() >= OLD);
    caught_up(ioc);
    ioc.until("SEEN", seen).await;
    assert_eq!(ioc.get("AL"), "0");
}

macro_rules! old {
    ($($name:ident: $protocol:expr, $pieces:expr, $seen:expr;)*) => {$(
        #[test]
        fn $name() {
            if crate::common::ran_in_own_process() {
                return;
            }
            super::with_ioc($protocol, "", async |ioc| {
                super::old(ioc, &$pieces, $seen).await;
            });
        }
    )*};
}

mod goes_on_at_the_newest {
    use super::P;

    old! {
        line_of_its_piece: P, ["E11\nE12\nE13\n"], "1113";
        piece: P, ["E11\n", "E12\n", "E13\n", "E14\n"], "1114";
        line_of_the_last_piece: P, ["E11\nE12\n", "E13\nE14\n"], "1114";
        line_it_can_take: P, ["E11\nE12\n", "OK\nE13\nOK\n", "OK\n"], "1113";
        line_with_extra_input:
            "ExtraInput = Ignore; p { in 'E%d'; event(4); }",
            ["E11 a\nE12 b\n", "E13 c\nOK\n"], "1113";
        block_of_two_lines:
            "p { in 'A%*d\\nE%d'; event(4); }",
            ["A1\nE11\nA2\nE12\nA3\nE13\nA4\n"], "1113";
        input_of_its_first_in:
            "p { in 'A%*d'; in 'E%d'; event(4); }",
            ["A1\nE11\nA2\nE12\nA3\nE13\n"], "1113";
    }
}

mod keeps_every_line {
    old! {
        up_to_an_in_terminator:
            "InTerminator = LF; p { in 'E%d'; event(4); }",
            ["E11\nE12\n", "E13\nE14\n"], "11121314";
        of_a_length:
            "MaxInput = 4; p { in 'E%d%*?1/\\n/'; event(4); }",
            ["E11\nE12\nE13\nE14\n"], "11121314";
    }
}

#[test]
fn a_line_begun_waits_for_its_rest() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(P, "", async |ioc| {
        old(ioc, &["E11\n", "E12\n", "E13\n", "E1"], "1113").await;
        piece(ioc, "4\n");
        caught_up(ioc);
        ioc.until("SEEN", "111314").await;
    });
}

#[test]
fn where_none_is_its_own_it_waits() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(P, "", async |ioc| {
        old(ioc, &["E11\n", "OK\n", "OK\nOK\n"], "11").await;
        piece(ioc, "E12\n");
        caught_up(ioc);
        ioc.until("SEEN", "1112").await;
        assert_eq!(ioc.get("AL"), "0");
    });
}

#[test]
fn on_a_port_without_a_terminator() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(P, "", async |ioc| {
        let eos = RequestOp::SetInputEos { eos: b"".into() };
        ioc.port.submit_blocking(eos, AsynUser::new(0)).unwrap();
        old(ioc, &["E11", "E12", "E13", "OK"], "1113").await;
    });
}

/// Each of two records on the port looks for the newest of its own.
#[test]
fn of_several_kinds_of_lines() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in 'E%d'; event(4); } s { in 'B%39[0-9]'; event(4); }";
    with_ioc(protocol, S, async |ioc| {
        let lines = "E11\nB21\nE12\nB22\nE13\nB23\n";
        old(ioc, &[lines, "B24\n"], "1113").await;
        ioc.until("SSEEN", "2124").await;
    });
}

/// Young input is left out as well, until the record has waited.
#[test]
fn until_it_has_waited() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(P, "", async |ioc| {
        piece(ioc, "E11\nE12\nE13\n");
        waits(ioc);
        let since = Instant::now();
        wait_until("a second", || since.elapsed() >= OLD);
        ioc.driver(event);
        ioc.until("SEEN", "11").await;
        waits(ioc);
        piece(ioc, "E14\nE15\n");
        piece(ioc, "E16\n");
        ioc.driver(event);
        ioc.until("SEEN", "1113").await;
        waits(ioc);
        // nothing is kept, but the first look at the device finds it
        in_the_device(ioc, "E17\nE18\n");
        ioc.driver(event);
        ioc.until("SEEN", "111316").await;
        caught_up(ioc);
        ioc.until("SEEN", "11131618").await;
        within_a_second(ioc, &["E21\n", "E22\nE23\n", "E24\n"], "21222324").await;
    });
}

/// `pieces` come as in [`old`], but the runs that take them are over within
/// the second; a try that took longer tells nothing.
async fn within_a_second(ioc: &Ioc, pieces: &[&'static str], seen: &str) {
    loop {
        ioc.db_put("JOIN", "VAL", "0");
        let begun = Instant::now();
        piece(ioc, pieces[0]);
        waits(ioc);
        for text in &pieces[1..] {
            piece(ioc, text);
        }
        wait_until("a while", || begun.elapsed() >= OLD * 7 / 10);
        caught_up(ioc);
        if begun.elapsed() < OLD {
            ioc.until("SEEN", seen).await;
            return;
        }
    }
}

#[test]
fn loses_nothing_within_a_second() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(P, "", async |ioc| {
        within_a_second(ioc, &["E11\nE12\nE13\n"], "111213").await;
        within_a_second(ioc, &["E11\n", "E12\n", "E13\nE14\n"], "11121314").await;
    });
}

/// The record never waits for a line, and is one behind for longer than a
/// second.
#[test]
fn loses_nothing_one_line_behind() {
    if crate::common::ran_in_own_process() {
        return;
    }
    const LINES: [&str; 7] = [
        "E12\n", "E13\n", "E14\n", "E15\n", "E16\n", "E17\n", "E18\n",
    ];
    with_ioc(P, "", async |ioc| {
        loop {
            caught_up(ioc);
            ioc.db_put("JOIN", "VAL", "0");
            piece(ioc, "E11\n");
            let mut longest = Duration::ZERO;
            for (seen, line) in (11..).zip(LINES) {
                waits(ioc);
                let begun = Instant::now();
                piece(ioc, line);
                wait_until("a while", || begun.elapsed() >= OLD / 5);
                ioc.driver(event);
                wait_until("the run's value", || {
                    ioc.get("SEEN").ends_with(&seen.to_string())
                });
                longest = longest.max(begun.elapsed());
            }
            caught_up(ioc);
            if longest < OLD {
                ioc.until("SEEN", "1112131415161718").await;
                return;
            }
        }
    });
}

/// Each run finds its line in the device at the first look.
#[test]
fn loses_nothing_with_a_line_at_every_look() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(P, "", async |ioc| {
        piece(ioc, "E11\n");
        for (line, seen) in [("E12\n", "11"), ("E13\n", "1112"), ("E14\n", "111213")] {
            waits(ioc);
            in_the_device(ioc, line);
            let since = Instant::now();
            wait_until("half a second", || since.elapsed() >= OLD / 2);
            ioc.driver(event);
            ioc.until("SEEN", seen).await;
        }
        caught_up(ioc);
        ioc.until("SEEN", "11121314").await;
    });
}

/// What comes while nobody reads the port is in its socket. A thousand runs
/// of 50 ms would take all the lines.
#[test]
fn is_current_on_a_real_port() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap().to_string();
        let (send, sends) = channel();
        std::thread::spawn(move || {
            let (mut device, _) = listener.accept().unwrap();
            let lines: String = (1001..=2000).map(|n| format!("E{n}\n")).collect();
            for () in sends {
                device.write_all(lines.as_bytes()).unwrap();
            }
        });
        let records = r#"
record(longin, "R") { field(DTYP, "stream") field(INP, "@p.proto r TCP 0")
    field(SCAN, "I/O Intr") field(FLNK, "CYCLES") }
record(calc, "CYCLES") { field(CALC, "VAL+1") }
"#;
        let protocol =
            "ReadTimeout = 100000; PollPeriod = 10; r { in 'E%d'; wait 50; } p { in 'E%d'; }";
        let ioc = ioc(protocol, &format!("{RECORDS}{records}"), true, |_| {
            let eos = RequestOp::SetInputEos { eos: b"\n".into() };
            let port = ip_port("TCP", &addr);
            port.submit_blocking(eos, AsynUser::new(0)).unwrap();
        })
        .await;
        wait_until("the I/O Intr run", || ioc.report("R", "active command=in "));
        send.send(()).unwrap();
        ioc.until("R", "2000").await;
        let cycles: u32 = ioc.get("CYCLES").parse().unwrap();
        assert!((2..100).contains(&cycles), "{cycles} cycles");
    });
}
