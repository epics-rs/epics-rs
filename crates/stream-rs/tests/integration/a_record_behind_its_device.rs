//! An I/O Intr record whose protocol is slower than its device takes what
//! has come in order, until the next input is a second old: it goes on at the
//! newest then, until it has waited for the device again. C is as current,
//! for it joins what comes during a run and drops that when it matches as
//! nothing.

use std::io::{Read, Write};
use std::sync::atomic::Ordering;
use std::sync::mpsc::channel;
use std::time::{Duration, Instant};

use asyn_rs::request::RequestOp;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::test_block_on;
use epics_libcom_rs::runtime::time::deadline_from_now;
use fact_budget::FACT_BUDGET;

use super::a_driver_callback_waits_for_no_record::{Ioc, ioc, reconnect, wait_until};
use super::a_piece_of_many_lines::{RECORDS, S, piece, with_ioc};
use super::an_owed_cycle_comes_first::LowBand;
use super::asyn::ip_port;
use super::the_end_of_init_brings_io_intr_back::{WAITS, event, polls};

const OLD: Duration = Duration::from_secs(1);
/// Its run takes an input and lasts until the event.
const P: &str = "p { in 'E%d'; event(4); }";

/// The record has taken what the port has given it: an event or a piece under
/// way ends the wait it still reports.
fn handed_over(ioc: &Ioc) {
    ioc.driver(Ioc::port_idle);
    drop(LowBand::all(1));
}

fn waits(ioc: &Ioc) {
    handed_over(ioc);
    wait_until("the event's wait", || ioc.report("REC", WAITS));
}

/// The runs that take what is kept, and the one that waits for more.
fn caught_up(ioc: &Ioc) {
    wait_until("the wait for more", || {
        handed_over(ioc);
        if ioc.report("REC", WAITS) {
            ioc.driver(event);
            return false;
        }
        polls(ioc) && {
            handed_over(ioc);
            polls(ioc)
        }
    });
}

fn takes(ioc: &Ioc, seen: &str) {
    caught_up(ioc);
    assert_eq!(ioc.get("SEEN"), seen);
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
    a_second();
    takes(ioc, seen);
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
        text_of_two_lines:
            "p { in '%d%*39[^;];'; event(4); }",
            ["11\n21;\n12\n22;\n13\n23;\n"], "1113";
        text_before_one_without_an_end:
            "p { in '%d%*39[^;];'; event(4); }",
            ["11\n21;\n12\n22;\n", "13\n23;\n14\n24;\n15\n25\n"], "1114";
        text_before_one_too_long:
            "p { in '%d%*4[^;];'; event(4); }",
            ["11\n21;\n", "12\n22;\n13\n23\n33;\n14\n24;\n"], "1112";
        line_behind_one_it_cannot_take:
            "p { in 'E%d%*?39[^;]'; event(4); }", ["E11\n", "OK\nE12\nE13\n"], "1113";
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
        takes(ioc, "111314");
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
        takes(ioc, "1112");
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

/// What goes on with a line makes the lines before it no younger.
#[test]
fn at_a_line_whose_rest_is_young() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(P, "", async |ioc| {
        piece(ioc, "E11\n");
        waits(ioc);
        piece(ioc, "E12\nE1");
        a_second();
        piece(ioc, "3\n");
        takes(ioc, "1113");
        assert_eq!(ioc.get("AL"), "0");
    });
}

/// The record has waited for the rest of an old line.
#[test]
fn loses_nothing_behind_an_old_line_it_waited_for() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(P, "", async |ioc| {
        old(ioc, &["E11\n", "E1"], "11").await;
        piece(ioc, "2\nE13\n");
        takes(ioc, "111213");
        assert_eq!(ioc.get("AL"), "0");
    });
}

/// Gives each run its event.
fn until_the_line(ioc: &Ioc, last: &str) {
    wait_until("the last line", || {
        if ioc.report("REC", WAITS) {
            ioc.driver(event);
            drop(LowBand::all(1));
        }
        ioc.get("SEEN").ends_with(last)
    });
}

#[test]
fn at_a_line_that_time_ends() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "ReadTimeout = 100; p { in 'E%d'; event(4); }";
    with_ioc(protocol, "", async |ioc| {
        piece(ioc, "E11\n");
        waits(ioc);
        piece(ioc, "E12\nE13\nE14");
        a_second();
        until_the_line(ioc, "14");
        assert_eq!(ioc.get("SEEN"), "1114");
        assert_eq!(ioc.get("AL"), "0");
    });
}

/// The `in` waits for the end of the last line longer than a second.
#[test]
fn loses_nothing_while_it_waits_for_an_end() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "ReadTimeout = 1100; p { in 'E%d'; event(4); }";
    with_ioc(protocol, "", async |ioc| {
        piece(ioc, "E11\n");
        waits(ioc);
        piece(ioc, "E12\nE13");
        until_the_line(ioc, "13");
        if ioc.get("SEEN") == "1113" {
            ioc.has_skipped("12");
        }
        assert_eq!(ioc.get("SEEN"), "111213");
        assert_eq!(ioc.get("AL"), "0");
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
        a_second();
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
        takes(ioc, "11131618");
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
            takes(ioc, seen);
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

#[test]
fn takes_no_part_of_a_text_within_a_second() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc("p { in '%d%*39[^;];'; event(4); }", "", async |ioc| {
        within_a_second(ioc, &["11\n21;\n12\n22;\n", "13\n23;\n"], "111213").await;
        within_a_second(ioc, &["11\n21;\n12\n22\n", "13\n23;\n"], "1113").await;
    });
}

/// A line that came in two parts is no older than the second, nor are those
/// behind it; a try as in [`within_a_second`].
#[test]
fn loses_nothing_behind_a_line_cut_in_two() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(P, "", async |ioc| {
        let end = deadline_from_now(FACT_BUDGET);
        loop {
            caught_up(ioc);
            ioc.db_put("JOIN", "VAL", "0");
            piece(ioc, "E11\n");
            waits(ioc);
            let begun = Instant::now();
            piece(ioc, "E12\nE1");
            wait_until("a while", || begun.elapsed() >= OLD * 7 / 10);
            let ended = Instant::now();
            piece(ioc, "3\nE14\n");
            ioc.driver(event);
            ioc.until("SEEN", "11").await;
            waits(ioc);
            let in_time = begun.elapsed() < OLD;
            wait_until("more than a second", || begun.elapsed() >= OLD * 11 / 10);
            caught_up(ioc);
            if in_time && ended.elapsed() < OLD {
                takes(ioc, "11121314");
                return;
            }
            assert!(Instant::now() < end, "no try was over within a second");
        }
    });
}

fn a_second() {
    let since = Instant::now();
    wait_until("a second", || since.elapsed() >= OLD);
}

/// What is old is there when `lines` come, which are not: a try that took
/// longer tells nothing.
async fn takes_what_is_young(
    ioc: &Ioc,
    first: &'static str,
    old: impl Fn(&Ioc),
    lines: &[&'static str],
) {
    loop {
        caught_up(ioc);
        ioc.db_put("JOIN", "VAL", "0");
        piece(ioc, first);
        waits(ioc);
        old(ioc);
        a_second();
        let begun = Instant::now();
        for text in lines {
            piece(ioc, text);
        }
        caught_up(ioc);
        if begun.elapsed() < OLD {
            takes(ioc, "111213");
            return;
        }
    }
}

macro_rules! young {
    ($($name:ident: $protocol:expr, $first:expr, $old:expr, $lines:expr;)*) => {$(
        #[test]
        fn $name() {
            if crate::common::ran_in_own_process() {
                return;
            }
            super::with_ioc($protocol, "", async |ioc| {
                super::takes_what_is_young(ioc, $first, $old, &$lines).await;
            });
        }
    )*};
}

mod takes_every_young_line {
    use super::{P, a_second, caught_up, piece, reconnect};

    const BLOCK: &str = "p { in 'A%*d\\nE%d'; event(4); }";

    young! {
        of_a_new_connection: P, "E11\n", |ioc| {
            piece(ioc, "E1");
            ioc.driver(reconnect);
        }, ["E12\nE13\n"];
        behind_a_foreign_piece: P, "E11\n", |ioc| piece(ioc, "OK\n"), ["E12\nE13\n"];
        behind_a_foreign_line: P, "E11\n", |ioc| piece(ioc, "OK\nE1"), ["2\nE13\n"];
        behind_a_foreign_line_it_waited_at: P, "E11\n", |ioc| {
            piece(ioc, "OK\nE1");
            a_second();
            caught_up(ioc);
        }, ["2\nE13\n"];
        whose_terminator_comes_alone: P, "E11\n", |ioc| piece(ioc, "E12"), ["\n", "E13\n"];
        of_a_block_begun: BLOCK, "A1\nE11\n", |ioc| piece(ioc, "A2\nE1"),
            ["2\nA3\nE13\n"];
        of_a_block_it_waited_for: BLOCK, "A1\nE11\n", |ioc| {
            piece(ioc, "A2\nE1");
            a_second();
            caught_up(ioc);
        }, ["2\nA3\nE13\n"];
    }
}

/// The time an `in` waits for the end of the last line is not the record's,
/// what the lines have waited before it is.
#[test]
fn counts_on_behind_a_line_that_time_ends() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "ReadTimeout = 100; p { in 'E%d'; event(4); }";
    with_ioc(protocol, "", async |ioc| {
        loop {
            caught_up(ioc);
            ioc.db_put("JOIN", "VAL", "0");
            piece(ioc, "E11\n");
            waits(ioc);
            let begun = Instant::now();
            piece(ioc, "E12\nE13\nE14");
            let came = Instant::now();
            wait_until("a while", || begun.elapsed() >= OLD * 6 / 10);
            let asked = Instant::now();
            ioc.driver(event);
            ioc.until("SEEN", "11").await;
            waits(ioc);
            let in_time = begun.elapsed() < OLD;
            let old = OLD * 11 / 10 + asked.elapsed(); // its `in` waited in this time
            wait_until("more than a second", || came.elapsed() >= old);
            caught_up(ioc);
            if in_time {
                takes(ioc, "111214");
                return;
            }
        }
    });
}

/// `pieces` come while the record is held, for longer than a second.
fn held(ioc: &Ioc, pieces: &[&'static str]) {
    ioc.while_held("REC", || {
        for text in pieces {
            piece(ioc, text);
        }
        a_second();
    });
}

#[test]
fn counts_the_time_it_is_held_behind_a_line_begun() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(P, "", async |ioc| {
        caught_up(ioc);
        piece(ioc, "E12\nE1");
        held(ioc, &["3\nE14\n"]);
        takes(ioc, "14");
    });
}

#[test]
fn counts_the_time_it_is_held_before_it_waits() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(P, "", async |ioc| {
        caught_up(ioc);
        held(ioc, &["E12\nE1"]);
        caught_up(ioc);
        piece(ioc, "3\nE14\n");
        takes(ioc, "14");
    });
}

#[test]
fn counts_the_time_it_is_held_in_a_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(P, "", async |ioc| {
        piece(ioc, "E11\n");
        waits(ioc);
        held(ioc, &["E12\n", "E13\nE14\n"]);
        takes(ioc, "1114");
    });
}

/// The first look at the device finds a line begun, and the record waits for
/// the rest.
#[test]
fn until_it_has_waited_for_the_rest_of_a_line() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = format!("ReadTimeout = 100000; {P}");
    with_ioc(&protocol, "", async |ioc| {
        loop {
            caught_up(ioc);
            ioc.db_put("JOIN", "VAL", "0");
            piece(ioc, "E11\nE12\nE13\n");
            waits(ioc);
            a_second();
            ioc.driver(event);
            ioc.until("SEEN", "11").await;
            waits(ioc);
            in_the_device(ioc, "OK\nE1");
            let before = ioc.reads.load(Ordering::Relaxed);
            ioc.driver(event);
            ioc.until("SEEN", "1113").await;
            caught_up(ioc);
            // the read behind `E1` has time only once the record has taken
            // that, else another follows then
            wait_until("a wait for the rest of the line", || {
                match ioc.reads.load(Ordering::Relaxed) - before {
                    0 | 1 => false,
                    2 => !ioc.read_time.lock().unwrap().is_zero(),
                    _ => true,
                }
            });
            ioc.driver(Ioc::port_idle);
            let begun = Instant::now();
            piece(ioc, "4\nE15\nE16\n");
            caught_up(ioc);
            if begun.elapsed() < OLD {
                takes(ioc, "1113141516");
                return;
            }
        }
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
                takes(ioc, "1112131415161718");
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
        takes(ioc, "11121314");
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

/// `PollPeriod = 0` polls once a second, also where the port has no connection
/// yet and where its first poll finds nothing.
#[test]
fn reads_a_new_connection_without_a_poll_period() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap().to_string();
        let (send, sends) = channel::<&str>();
        std::thread::spawn(move || {
            while let Ok((mut device, _)) = listener.accept() {
                let Ok(line) = sends.recv() else { return };
                // not-a-wait: the first poll comes before the line
                std::thread::sleep(Duration::from_millis(300));
                device.write_all(line.as_bytes()).unwrap();
                let Ok(_) = sends.recv() else { return };
            }
        });
        let records = r#"
record(longin, "R") { field(DTYP, "stream") field(INP, "@p.proto r TCP 0")
    field(SCAN, "I/O Intr") }
"#;
        let protocol = "ReadTimeout = 100000; PollPeriod = 0; r { in 'E%d'; } p { in 'E%d'; }";
        let ioc = ioc(protocol, &format!("{RECORDS}{records}"), true, |_| {
            let eos = RequestOp::SetInputEos { eos: b"\n".into() };
            let port = ip_port("TCP", &addr);
            port.submit_blocking(eos, AsynUser::new(0)).unwrap();
        })
        .await;
        for (line, value) in [("E1\n", "1"), ("E2\n", "2"), ("E3\n", "3")] {
            send.send(line).unwrap();
            ioc.until("R", value).await;
            send.send("close").unwrap();
        }
    });
}

/// Each loss is shown, also that of a connection whose `@init` went out.
#[test]
fn shows_the_loss_of_each_connection() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap().to_string();
        std::thread::spawn(move || {
            for n in 1..=10 {
                let (mut device, _) = listener.accept().unwrap();
                let mut init = [0; 2];
                device.read_exact(&mut init).unwrap();
                assert_eq!(&init, b"I\n");
                device.write_all(format!("{n}\n").as_bytes()).unwrap();
                // not-a-wait: the device closes between two polls of the record
                std::thread::sleep(Duration::from_millis(5));
                if n == 10 {
                    std::thread::park();
                }
            }
        });
        let records = r#"
record(longin, "R") { field(DTYP, "stream") field(INP, "@p.proto r TCP 0")
    field(SCAN, "I/O Intr") field(FLNK, "LOSSES") }
record(calc, "LOSSES") { field(INPA, "R.SEVR") field(CALC, "VAL+(A=3)") }
"#;
        let protocol = "PollPeriod = 100; Terminator = LF; r { in '%d'; @init { out 'I'; } } \
                        p { in 'E%d'; }";
        let ioc = ioc(protocol, &format!("{RECORDS}{records}"), true, |_| {
            ip_port("TCP", &addr);
        })
        .await;
        ioc.until("R", "10").await;
        ioc.until("LOSSES", "9").await;
    });
}

/// The first poll behind the `@init` of a reconnect finds a port that the
/// `@init` has just read empty.
#[test]
fn listens_on_behind_an_init_without_a_poll_period() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap().to_string();
        let (close, closes) = channel::<()>();
        std::thread::spawn(move || {
            for n in 1.. {
                let Ok((mut device, _)) = listener.accept() else {
                    return;
                };
                let mut init = [0; 2];
                device.read_exact(&mut init).unwrap();
                assert_eq!(&init, b"I\n");
                // not-a-wait: the first poll comes before the line
                std::thread::sleep(Duration::from_millis(50));
                device.write_all(format!("E{n}\n").as_bytes()).unwrap();
                let Ok(()) = closes.recv() else { return };
            }
        });
        let records = r#"
record(longin, "R") { field(DTYP, "stream") field(INP, "@p.proto r TCP 0")
    field(SCAN, "I/O Intr") }
"#;
        let protocol = "ReadTimeout = 2000; PollPeriod = 0; OutTerminator = LF; \
                        r { in 'E%d'; @init { out 'I'; } } p { in 'E%d'; }";
        let ioc = ioc(protocol, &format!("{RECORDS}{records}"), true, |_| {
            let eos = RequestOp::SetInputEos { eos: b"\n".into() };
            let port = ip_port("TCP", &addr);
            port.submit_blocking(eos, AsynUser::new(0)).unwrap();
        })
        .await;
        for value in ["1", "2", "3"] {
            ioc.until("R", value).await;
            close.send(()).unwrap();
        }
    });
}

/// What comes while the `@init` of a new connection runs is not old, though
/// the record was behind before.
#[test]
fn loses_nothing_during_the_init_of_a_record_that_was_behind() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "@init { out 'F\\n'; event(4) 100000; }";
    let protocol = format!("p {{ in 'E%d'; event(4); {init} }}");
    with_ioc(&protocol, "", async |ioc| {
        caught_up(ioc);
        for text in ["E11\n", "E12\n", "E13\n"] {
            piece(ioc, text);
        }
        waits(ioc);
        a_second();
        ioc.driver(event);
        ioc.until("SEEN", "11").await;
        waits(ioc);
        ioc.driver(reconnect);
        ioc.driver(event);
        ioc.until("SEEN", "1113").await;
        wait_until("the @init", || {
            ioc.report("REC", "InitRun") && ioc.report("REC", "active command=event ")
        });
        piece(ioc, "E14\n");
        piece(ioc, "E15\n");
        ioc.driver(event);
        takes(ioc, "11131415");
    });
}
