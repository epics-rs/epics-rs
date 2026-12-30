//! Nothing that came before a connection was lost waits for its rest from the
//! next one, as C lets it: with a terminator the line begun is dropped, without
//! one the input is whole.

use std::sync::mpsc::channel;
use std::time::Duration;

use asyn_rs::request::{OctetReadOp, PortCalls, RequestOp};
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::{sleep, test_block_on};
use stream_rs::bus::StreamIoStatus::{StreamIoEnd, StreamIoSuccess, StreamIoTimeout};
use stream_rs::bus::{Client, ReadInput, StreamIoStatus};
use stream_rs::core::{ProtocolResult, StartMode};
use stream_rs::protocol;

use super::a_driver_callback_waits_for_no_record::{
    Ioc, event, ioc, octet, reconnect, suspended_at_a_link_put, wait_until,
};
use super::common::{self, MOCK};

/// Three records of protocol `p`; `N` counts the cycles of the first.
const RECORDS: &str = r#"
record(stringin, "R1") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "N") }
record(stringin, "R2") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") }
record(stringin, "R3") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") }
record(calc, "N") { field(CALC, "VAL+1") }
"#;

/// A ReadTimeout that does not end what a test begins.
const LONG: u32 = 100_000;

fn with_ioc(read_timeout: u32, protocol: &str, go: impl AsyncFnOnce(&Ioc)) {
    test_block_on(async {
        let protocol = format!("ReadTimeout = {read_timeout}; PollPeriod = 100000; {protocol}");
        go(&ioc(&protocol, RECORDS, true, |_| {}).await).await;
    });
}

/// `text` as one piece of input.
fn piece(ioc: &Ioc, text: &'static str) {
    ioc.driver(move |port| port.interrupts().notify(octet(text)));
}

/// Reads of a client on a new connection, a piece each. It holds the port: the
/// look of a record would tell the loss as its own.
fn read(ioc: &Ioc, pieces: &'static str) {
    ioc.driver(move |port| {
        let reads = move |port: &mut dyn PortCalls| {
            let data = format!("P{pieces}").into();
            for mut op in [RequestOp::Connect, RequestOp::OctetWrite { data }] {
                port.call(&mut op, AsynUser::new(0)).unwrap();
            }
            for _ in pieces.split('|') {
                let read = OctetReadOp::Read { buf_size: 16 };
                let _ = port.octet_read(read, AsynUser::new(0));
            }
        };
        port.lock_port_blocking(AsynUser::new(0), reads).unwrap();
    });
}

/// The event that every record waits for.
fn go_on(ioc: &Ioc) {
    for record in ["R1", "R2", "R3"] {
        wait_until("the event's wait", || {
            ioc.report(record, "active command=event ")
        });
    }
    ioc.driver(|port| port.interrupts().notify(event(4)));
}

/// Every record has `value`, the first after `cycles`.
async fn every(ioc: &Ioc, value: &str, cycles: &str) {
    for record in ["R1", "R2", "R3"] {
        ioc.until(record, value).await;
        ioc.until(&format!("{record}.SEVR"), "0").await;
    }
    ioc.until("N", cycles).await;
}

fn a_line_begun(read_timeout: u32) {
    let protocol = "Terminator = LF; p { in \"%s\"; }";
    with_ioc(read_timeout, protocol, async |ioc| {
        piece(ioc, "12");
        ioc.driver(reconnect);
        piece(ioc, "34\n");
        every(ioc, "34", "1").await;
        // the next run's `in` waits with what is left of the last one's input
        piece(ioc, "5\n12");
        every(ioc, "5", "2").await;
        ioc.driver(reconnect);
        piece(ioc, "34\n");
        every(ioc, "34", "3").await;
    });
}

#[test]
fn a_line_begun_within_the_read_timeout() {
    if !crate::common::ran_in_own_process() {
        a_line_begun(LONG);
    }
}

#[test]
fn a_line_begun_beyond_the_read_timeout() {
    if !crate::common::ran_in_own_process() {
        a_line_begun(1);
    }
}

/// The lines before the one begun have come whole.
#[test]
fn a_line_begun_behind_others_during_another_command() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "Terminator = LF; p { in \"A\"; event(4); in \"%s\"; }";
    with_ioc(LONG, protocol, async |ioc| {
        for (input, value, cycles) in [("A\n5\n12", "5", "1"), ("A\n12", "34", "2")] {
            piece(ioc, input);
            ioc.driver(reconnect);
            go_on(ioc);
            piece(ioc, "34\n");
            every(ioc, value, cycles).await;
        }
    });
}

/// The device closes the connection: asynOctetBase calls the read that finds
/// it gone back too, with nothing, which is no empty line.
#[test]
fn input_without_a_terminator() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(20, "InTerminator = ''; p { in '%s'; }", async |ioc| {
        for (pieces, input, cycles) in [("12|EOF", "12", "1"), ("34|EOF", "34", "2")] {
            read(ioc, pieces);
            every(ioc, input, cycles).await;
            read(ioc, "EOF");
            // absence-window: an empty line would come after the ReadTimeout
            sleep(Duration::from_millis(200)).await;
            every(ioc, input, cycles).await;
        }
    });
}

/// The read is the poll of the one record there is.
#[test]
fn a_poll_that_finds_the_connection_closed() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = r#"
record(stringin, "R") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
"#;
        let protocol = "InTerminator = ''; ReadTimeout = 20; PollPeriod = 10; p { in '%s'; }";
        let ioc = ioc(protocol, records, true, |_| {}).await;
        let write = |data: &'static str| {
            ioc.driver(move |port| {
                let data = data.into();
                for op in [RequestOp::Connect, RequestOp::OctetWrite { data }] {
                    port.submit_blocking(op, AsynUser::new(0)).unwrap();
                }
            });
        };
        let (go, wait) = channel();
        *ioc.go.lock().unwrap() = Some(wait);
        write("PEOF");
        ioc.in_a_read();
        drop(go);
        write("P34");
        ioc.until("R", "34").await;
        ioc.until("N", "1").await;
    });
}

/// The read that finds the connection closed may bring the last of a line:
/// asyn tells the loss before it.
#[test]
fn the_last_input_of_a_connection() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "Terminator = LF; p { in \"%s\"; }";
    with_ioc(LONG, protocol, async |ioc| {
        for (pieces, input, cycles) in [("1|2EOF", "12", "1"), ("34\n", "34", "2")] {
            read(ioc, pieces);
            every(ioc, input, cycles).await;
        }
    });
}

#[test]
fn the_last_input_of_a_connection_without_a_terminator() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(LONG, "InTerminator = ''; p { in '%s'; }", async |ioc| {
        for (pieces, input, cycles) in [("1|2EOF", "12", "1"), ("34|5EOF", "345", "2")] {
            read(ioc, pieces);
            every(ioc, input, cycles).await;
        }
    });
}

#[test]
fn the_last_input_of_a_connection_during_another_command() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "Terminator = LF; p { in \"A\"; event(4); in \"%s\"; }";
    with_ioc(LONG, protocol, async |ioc| {
        read(ioc, "A\n1|2EOF");
        read(ioc, "34\n");
        go_on(ioc);
        every(ioc, "34", "1").await;
    });
}

/// An `in` waits with what came during the `out`.
#[test]
fn input_without_a_terminator_during_an_output() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let record = r#"
record(stringin, "R") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") }
"#;
        let protocol = "InTerminator = ''; ReadTimeout = 100000; PollPeriod = 100000;
            p { out '\\n'; out '?\\n'; in '%s\\n'; }";
        let ioc = ioc(protocol, record, true, |_| {}).await;
        wait_until("both outputs", || ioc.writes.lock().unwrap().len() == 2);
        ioc.driver(reconnect);
        // no alarm to check: the next run's `out` may find the port gone
        ioc.until("R", "GOOD").await;
    });
}

/// The read of a passive record that finds the connection gone ends the line
/// itself, as in C.
#[test]
fn a_line_begun_in_the_record_s_own_read() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let record = r#"
record(stringin, "R") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0") }
"#;
        let protocol = "InTerminator = LF; p { out \"P12|EOF\"; in \"%s\"; }";
        let ioc = ioc(protocol, record, true, |_| {}).await;
        ioc.put("R", "PROC", "1");
        ioc.until("R", "12").await;
        ioc.until("R.SEVR", "0").await;
    });
}

#[test]
fn a_line_begun_during_a_link_put() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = r#"
record(stringin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") }
record(ao, "T") { }
record(ao, "TO") { }
"#;
        let protocol = "Terminator = LF; ReadTimeout = 100000; PollPeriod = 100000;
            p { in '%(T.FLNK)s'; in '%s'; }";
        let ioc = ioc(protocol, records, true, |_| {}).await;
        let put = suspended_at_a_link_put(&ioc);
        piece(&ioc, "12");
        ioc.driver(reconnect);
        piece(&ioc, "34\n");
        put.send(()).unwrap();
        ioc.until("REC", "34").await;
        ioc.until("REC.SEVR", "0").await;
    });
}

/// Input that came during the `out` with its status, what comes after the
/// loss, and the `in`s that match what is kept of them.
const EARLY: [(&str, StreamIoStatus, &str, &str, &[&str]); 11] = [
    ("", StreamIoSuccess, "12", "", &["12"]),
    ("", StreamIoSuccess, "12", "34", &["34"]),
    ("Terminator = LF;", StreamIoSuccess, "12", "34\n", &["34"]),
    (
        "Terminator = LF;",
        StreamIoSuccess,
        "1\n2\n3",
        "45\n",
        &["1", "2", "45"],
    ),
    (
        "Terminator = LF;",
        StreamIoSuccess,
        "1\n2\n",
        "",
        &["1", "2"],
    ),
    ("Terminator = LF;", StreamIoEnd, "1\n23", "", &["1", "23"]),
    ("Terminator = LF;", StreamIoEnd, "1\n23", "4\n", &["1", "4"]),
    ("MaxInput = 2;", StreamIoSuccess, "123", "45", &["12", "45"]),
    ("MaxInput = 2;", StreamIoSuccess, "12", "45", &["12", "45"]),
    ("MaxInput = 2;", StreamIoEnd, "123", "", &["12", "3"]),
    (
        "MaxInput = 2; Terminator = LF;",
        StreamIoSuccess,
        "1\n234",
        "56",
        &["1", "23", "56"],
    ),
];

#[test]
fn input_during_an_output() {
    if crate::common::ran_in_own_process() {
        return;
    }
    common::setup();
    let dir = tempfile::tempdir().unwrap();
    protocol::set_path(Some(dir.path().to_str().unwrap()));
    MOCK.lock().async_read = true;
    for (n, (variables, status, before, after, kept)) in EARLY.into_iter().enumerate() {
        for mode in [StartMode::StartNormal, StartMode::StartAsync] {
            let ins: String = kept.iter().map(|line| format!("in \"{line}\"; ")).collect();
            let case = format!("{variables} p {{ out \"a\"; {ins}}}");
            let file = format!("{n}.proto");
            std::fs::write(dir.path().join(&file), &case).unwrap();
            let (core, _) = common::load(&file, "p", "rec", &[]);
            assert!(core.attach_bus("P", 0, "").0);
            assert!(common::parse(&core, &file, b"p"), "{case}");
            core.start_protocol(mode);
            core.lock_callback(StreamIoSuccess);
            core.read_callback(status, ReadInput::Bytes(before.as_bytes()));
            assert!(!core.input_ends(), "{case}");
            if !after.is_empty() {
                core.read_callback(StreamIoSuccess, ReadInput::Bytes(after.as_bytes()));
            }
            core.write_callback(StreamIoSuccess);
            if after == "34" {
                assert!(core.input_ends(), "{case}");
                core.read_callback(StreamIoTimeout, ReadInput::Bytes(b""));
            }
            let core = core.lock();
            let ends = core.hooks.ends.borrow();
            assert_eq!(*ends, [ProtocolResult::Success], "{case} {mode:?}");
        }
    }
}
