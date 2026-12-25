//! What an I/O Intr record's poll reads, the record has had by the driver's
//! callback: a timeout behind it ends the line the record has begun, and
//! nothing when it has begun none. C ends an empty line there.

use std::sync::atomic::Ordering;

use asyn_rs::request::RequestOp;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::test_block_on;

use super::a_driver_callback_waits_for_no_record::{Ioc, ioc, reconnect, wait_until};
use super::the_end_of_init_brings_io_intr_back::{RECORDS, input, polls, takes_input};

const ASK: &str = r#"
record(stringin, "ASK") { field(DTYP, "stream") field(INP, "@p.proto ask DEV 0") }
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

#[test]
fn behind_the_half_of_a_line_whose_rest_comes() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(b"\n", "", "POK\\nE10|03\\nE11\\n", async |ioc| {
        asked(ioc, "0", "OK");
        // the read timeout ends `E10`, as in C
        polled(ioc, "4", "E11").await;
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

/// Lines the driver calls back, with polls every `period` ms.
fn lines_end_after_the_read_timeout(period: u32) {
    let timeouts = format!("PollPeriod = {period}; ReadTimeout = 20;");
    with_ioc(b"", &timeouts, "", async |ioc| {
        for (cycles, text) in [("1", "ABC"), ("2", "DEF"), ("3", "GH")] {
            ioc.driver(move |port| input(port, text));
            ioc.until("N", cycles).await;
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
    let protocol = "PollPeriod = 5; ReplyTimeout = 20;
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
    with_ioc(b"\n", "ReplyTimeout = 20;", "X", async |ioc| {
        asked(ioc, "3", "");
        assert_eq!(ioc.get("ASK.STAT"), "10");
        takes_input(ioc).await;
    });
}
