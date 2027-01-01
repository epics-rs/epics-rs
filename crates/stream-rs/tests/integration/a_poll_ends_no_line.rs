//! What an I/O Intr record's poll reads, the record has had by the driver's
//! callback: a timeout behind it ends the line the record has begun, and
//! nothing when it has begun none. C ends an empty line there.

use std::sync::atomic::Ordering;
use std::time::{Duration, Instant};

use asyn_rs::request::RequestOp;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::test_block_on;

use super::a_driver_callback_waits_for_no_record::{Ioc, ioc, reconnect, wait_until};
use super::an_init_waits_for_the_next_poll::in_the_pause;
use super::the_end_of_init_brings_io_intr_back::{RECORDS, input, polls, takes_input};
use super::the_port_is_looked_at_beside_the_record::{another_reads, busy};

const ASK: &str = r#"
record(stringin, "ASK") { field(DTYP, "stream") field(INP, "@p.proto ask DEV 0") }
record(calc, "N") { field(FLNK, "BEFORE") }
record(stringin, "BEFORE") { field(INP, "LAST") field(FLNK, "LAST") }
record(stringin, "LAST") { field(INP, "REC") }
"#;

/// `ASK` sends `out`, with whose pieces the device answers, and `REC` hears
/// it: `go` with the port's terminator set to `eos`.
fn with_ioc(eos: &'static [u8], timeouts: &str, out: &str, go: impl AsyncFnOnce(&Ioc)) {
    let protocol = format!(
        "PollPeriod = 5; {timeouts} p {{ in '%39[ -~]'; }} ask {{ out '{out}'; in '%(DESC)39[ -~]'; }}"
    );
    test_block_on(async {
        let ioc = ioc(&protocol, &format!("{RECORDS}{ASK}"), true, |_| {}).await;
        wait_until("the I/O Intr run", || polls(&ioc));
        let eos = RequestOp::SetInputEos { eos: eos.into() };
        ioc.port.submit_blocking(eos, AsynUser::new(0)).unwrap();
        go(&ioc).await;
    });
}

/// `REC` polled some times more and has had `cycles`, the last `value`.
async fn polled(ioc: &Ioc, cycles: &str, value: &str) {
    ioc.until("N", cycles).await;
    let reads = ioc.reads.load(Ordering::Relaxed);
    wait_until("the polls", || {
        ioc.reads.load(Ordering::Relaxed) > reads + 5
    });
    let rec = ["N", "REC", "REC.SEVR"].map(|pv| ioc.get(pv));
    assert_eq!(rec, [cycles, value, "0"]);
}

fn asked(ioc: &Ioc, severity: &str, value: &str) {
    ioc.put("ASK", "PROC", "1");
    wait_until("the answer", || ioc.get("ASK.PACT") == "0");
    let ask = ["ASK.SEVR", "ASK.DESC"].map(|pv| ioc.get(pv));
    assert_eq!(ask, [severity, value]);
}

#[test]
fn behind_a_whole_line() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(b"\n", "", "POK\\nE1003\\n", async |ioc| {
        asked(ioc, "0", "OK");
        polled(ioc, "2", "E1003").await;
        asked(ioc, "0", "OK");
        polled(ioc, "4", "E1003").await;
    });
}

/// The rest of a line whose first half came in `ASK`'s read is in the device
/// until `rest` or `REC` reads.
fn halves(timeouts: &str, rest: fn(&Ioc)) {
    with_ioc(b"\n", timeouts, "POK\\nE10|0|3\\nE11\\n", async |ioc| {
        asked(ioc, "0", "OK");
        rest(ioc);
        ioc.until("BEFORE", "E1003").await;
        let rec = ["N", "REC", "REC.SEVR"].map(|pv| ioc.get(pv));
        assert_eq!(rec, ["3", "E11", "0"]);
    });
}

#[test]
fn behind_the_half_of_a_line_whose_rest_comes() {
    if crate::common::ran_in_own_process() {
        return;
    }
    halves("ReadTimeout = 500;", |ioc| {
        let begun = Instant::now();
        another_reads(ioc);
        another_reads(ioc);
        in_the_pause(begun, Duration::from_millis(500));
    });
}

#[test]
fn behind_the_half_of_a_line_with_an_in_terminator() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let timeouts = "InTerminator = LF; PollPeriod = 3600000; ReadTimeout = 20;";
    halves(timeouts, |_| {});
}

/// No poll comes within `ReadTimeout` and the port is busy: the first half is a
/// line, as in C, and the next poll has the rest.
#[test]
fn behind_the_half_of_a_line_with_the_next_poll_far_away() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let timeouts = "PollPeriod = 3600000; ReadTimeout = 500;";
    with_ioc(b"\n", timeouts, "POK\\nE10|03\\nE11\\n", async |ioc| {
        asked(ioc, "0", "OK");
        let go = busy(ioc);
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC"), "E10");
        drop(go);
        ioc.until("N", "4").await;
        let rec = ["BEFORE", "REC", "REC.SEVR"].map(|pv| ioc.get(pv));
        assert_eq!(rec, ["03", "E11", "0"]);
    });
}

#[test]
fn that_a_port_locked_by_another_record_does_not_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "PollPeriod = 5; ReadTimeout = 20;
        p { in '%39[ -~]'; } ask { out 'X'; wait 3600000; }";
    test_block_on(async {
        let ioc = ioc(protocol, &format!("{RECORDS}{ASK}"), true, |_| {}).await;
        wait_until("the I/O Intr run", || polls(&ioc));
        let eos = RequestOp::SetInputEos { eos: b"\n".into() };
        ioc.port.submit_blocking(eos, AsynUser::new(0)).unwrap();
        ioc.put("ASK", "PROC", "1");
        wait_until("the wait", || ioc.report("ASK", "active command=wait "));
        let sent = Instant::now();
        ioc.driver(|port| input(port, "E10"));
        ioc.until("N", "1").await;
        assert!(sent.elapsed() >= Duration::from_millis(20));
        assert_eq!(ioc.get("REC"), "E10");
    });
}

#[test]
fn but_the_line_begun() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(b"\n", "", "POK\\nE10", async |ioc| {
        asked(ioc, "0", "OK");
        polled(ioc, "2", "E10").await;
    });
}

#[test]
fn when_the_port_is_gone() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(b"\n", "", "POK\\nE1003\\n|GONE", async |ioc| {
        asked(ioc, "0", "OK");
        ioc.until("N", "3").await;
        assert_eq!(ioc.get("REC.SEVR"), "3");
        reconnect(&ioc.port);
        wait_until("the I/O Intr run", || polls(ioc));
        ioc.driver(|port| input(port, "E12\n"));
        polled(ioc, "4", "E12").await;
    });
}

#[test]
fn of_a_record_alone_without_a_terminator() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(b"", "ReadTimeout = 20;", "", async |ioc| {
        for (n, (text, value)) in [("PABC|TIMEOUT", "ABC"), ("PDEF", "DEF"), ("PGH", "GH")]
            .into_iter()
            .enumerate()
        {
            let data = text.into();
            ioc.port
                .submit_blocking(RequestOp::OctetWrite { data }, AsynUser::new(0))
                .unwrap();
            polled(ioc, &(n + 1).to_string(), value).await;
        }
    });
}

/// Lines without the port's terminator that the driver calls back, with polls
/// every `period` ms: each ends no sooner than `ReadTimeout` after it.
fn lines_end_after_the_read_timeout(period: u32) {
    let timeouts = format!("PollPeriod = {period}; ReadTimeout = 20;");
    with_ioc(b"\n", &timeouts, "", async |ioc| {
        for (cycles, text) in [("1", "ABC"), ("2", "DEF"), ("3", "GH")] {
            let sent = Instant::now();
            ioc.driver(move |port| input(port, text));
            ioc.until("N", cycles).await;
            assert!(sent.elapsed() >= Duration::from_millis(20));
            assert_eq!(ioc.get("REC"), text);
        }
    });
}

#[test]
fn with_no_poll_behind_the_first() {
    if crate::common::ran_in_own_process() {
        return;
    }
    lines_end_after_the_read_timeout(0);
}

#[test]
fn with_the_next_poll_far_away() {
    if crate::common::ran_in_own_process() {
        return;
    }
    lines_end_after_the_read_timeout(3_600_000);
}

/// As in C, whose line behind such a read is empty.
#[test]
fn of_a_driver_that_does_not_call_back() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(b"", "ReadTimeout = 20;", "", async |ioc| {
        ioc.driver(|port| input(port, "OK"));
        ioc.until("N", "1").await;
        let data = b"QABC|TIMEOUT|DEF".to_vec();
        ioc.port
            .submit_blocking(RequestOp::OctetWrite { data }, AsynUser::new(0))
            .unwrap();
        polled(ioc, "1", "OK").await;
    });
}

#[test]
fn before_the_second_in_of_a_protocol() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "PollPeriod = 5;
        p { PollPeriod = 5; in 'A%39[0-9]'; in 'B%*d'; }
        ask { out 'POK\\nA1\\nA2\\n'; in '%(DESC)39[A-Z]'; in 'B%*d'; }";
    test_block_on(async {
        let ioc = ioc(protocol, &format!("{RECORDS}{ASK}"), true, |_| {}).await;
        wait_until("the I/O Intr run", || polls(&ioc));
        let eos = RequestOp::SetInputEos {
            eos: b"\n".to_vec(),
        };
        ioc.port.submit_blocking(eos, AsynUser::new(0)).unwrap();
        ioc.driver(|port| input(port, "A0\nB0\n"));
        ioc.until("N", "1").await;
        asked(&ioc, "3", "OK");
        polled(&ioc, "1", "1").await;
        ioc.driver(|port| input(port, "B1\n"));
        polled(&ioc, "2", "1").await;
    });
}

#[test]
fn of_a_record_that_waits_for_a_silent_device() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(b"\n", "ReplyTimeout = 500;", "X", async |ioc| {
        asked(ioc, "3", "");
        assert_eq!(ioc.get("ASK.STAT"), "10");
        takes_input(ioc).await;
    });
}
