//! An `in` waits for 64 MiB, or for `MaxInput` where that is more. A line that
//! goes on beyond is lost up to its end: the run ends with one alarm, which
//! gives the port back, and the line behind it is read. C keeps all of it.

use std::sync::atomic::Ordering;
use std::time::{Duration, Instant};

use asyn_rs::request::RequestOp;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::test_block_on;
use fact_budget::FACT_BUDGET;
use stream_rs::bus::StreamIoStatus::{StreamIoEnd, StreamIoSuccess};
use stream_rs::bus::{Client, ReadInput};
use stream_rs::core::ProtocolResult::{self, Fault, Success};
use stream_rs::core::StartMode::{self, StartAsync, StartNormal};
use stream_rs::error::{capture_stderr, take_captured};
use stream_rs::protocol;

use super::a_driver_callback_waits_for_no_record::{Ioc, LONG, ioc, wait_until};
use super::a_piece_of_many_lines::{RECORDS, piece, with_ioc};
use super::common::{self, Core, MOCK};
use super::the_end_of_init_brings_io_intr_back::{WAITS, event, input, polls};

const MIB: usize = 1 << 20;
const LONGEST: usize = 64 * MIB;

struct Device {
    core: Core,
    mode: StartMode,
    _dir: tempfile::TempDir,
}

impl Device {
    /// The device of a record whose first run of `p` in `protocol` waits.
    fn new(protocol: &str, mode: StartMode, bus_terminator: &'static str) -> Self {
        common::setup();
        *MOCK.lock() = common::MockConfig {
            events: true,
            async_read: true,
            refused: "",
            input_terminator: bus_terminator,
        };
        let dir = tempfile::tempdir().unwrap();
        protocol::set_path(Some(dir.path().to_str().unwrap()));
        // a file is read once in a process
        let file = dir.path().file_name().unwrap().to_str().unwrap();
        std::fs::write(dir.path().join(file), protocol).unwrap();
        let (core, _) = common::load(file, "p", "rec", &[]);
        assert!(core.attach_bus("P", 0, "").0);
        assert!(common::parse(&core, file, b"p"));
        capture_stderr();
        let device = Device {
            core,
            mode,
            _dir: dir,
        };
        device.start();
        device
    }

    fn start(&self) {
        self.core.start_protocol(self.mode);
        self.core.lock_callback(StreamIoSuccess);
        self.core.write_callback(StreamIoSuccess);
    }

    fn open(&self, input: &[u8]) {
        self.core
            .read_callback(StreamIoSuccess, ReadInput::Bytes(input));
    }

    fn whole(&self, input: &[u8]) {
        self.core
            .read_callback(StreamIoEnd, ReadInput::Bytes(input));
    }

    fn event(&self) {
        self.core.event_callback(StreamIoSuccess);
    }

    /// `length` bytes of a line, 1 MiB at a time.
    fn floods(&self, length: usize) {
        let part = vec![b'x'; MIB];
        (0..length / MIB).for_each(|_| self.open(&part));
        self.open(&part[..length % MIB]);
    }

    fn ends(&self) -> Vec<ProtocolResult> {
        self.core.lock().hooks.ends.borrow().clone()
    }

    /// How often the record has said that input of `p` was too long.
    fn messages(self, limit: usize) -> usize {
        let said = String::from_utf8(take_captured()).unwrap();
        let message = format!("rec: Input lost, protocol 'p' keeps no more than {limit} bytes");
        assert_eq!(
            said.matches("Input lost").count(),
            said.matches(&message).count()
        );
        assert_eq!(
            said.matches("MaxInput").count(),
            said.matches(&message).count()
        );
        said.matches(&message).count()
    }
}

/// As the last bytes of its terminator tell, together or not.
#[test]
fn a_line_is_as_long_as_the_bound() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let ends: [&[&[u8]]; 3] = [&[b"\r\n"], &[b"\r", b"\n"], &[b"", b"\r", b"", b"\n"]];
    let unasked = (StartAsync, "InTerminator = CR LF; p { in '%*s'; }");
    let asked = (
        StartNormal,
        "InTerminator = CR LF; p { out 'a'; in '%*s'; }",
    );
    for ((mode, protocol), more, end) in [
        (asked, 0, ends[0]),
        (unasked, 0, ends[1]),
        (asked, 1, ends[1]),
        (unasked, 1, ends[2]),
    ] {
        let device = Device::new(protocol, mode, "");
        device.floods(LONGEST - 1 + more);
        assert_eq!(device.ends(), []);
        device.open(b"x");
        end.iter().for_each(|part| device.open(part));
        let first = if more == 0 { Success } else { Fault };
        assert_eq!(device.ends(), [first], "{more} more");
        device.start();
        device.open(b"5\r\n");
        assert_eq!(device.ends(), [first, Success], "{more} more");
        assert_eq!(device.messages(LONGEST), more);
    }
}

/// The begin of the next line comes with the end of the one lost.
#[test]
fn the_line_behind_one_lost_is_read() {
    if crate::common::ran_in_own_process() {
        return;
    }
    // the end of the line comes in the piece that makes it too long, or later
    for later in [0, 3 * MIB] {
        let device = Device::new("InTerminator = CR LF; p { in '%*d'; }", StartAsync, "");
        device.floods(LONGEST);
        if later > 0 {
            device.floods(later);
            assert_eq!(device.ends(), [Fault]);
            device.start();
            device.open(b"\r");
            device.open(b"\n1");
        } else {
            device.open(b"xx\r\n1");
            assert_eq!(device.ends(), [Fault]);
            device.start();
        }
        assert_eq!(device.ends(), [Fault]);
        device.open(b"2\r\n");
        assert_eq!(device.ends(), [Fault, Success]);
        assert_eq!(device.messages(LONGEST), 1);
    }
}

/// The port's own terminator, or a time without input, is what ends the line.
#[test]
fn a_line_that_only_the_port_can_end() {
    if crate::common::ran_in_own_process() {
        return;
    }
    for (mode, protocol, terminator) in [
        (StartAsync, "ReadTimeout = 100000; p { in '%*s'; }", "\n"),
        (StartNormal, "p { out 'a'; in '%*s'; }", "\n"),
        (StartNormal, "p { out 'a'; in '%*s'; }", ""),
    ] {
        let device = Device::new(protocol, mode, terminator);
        device.floods(LONGEST);
        device.whole(b"");
        assert_eq!(device.ends(), [Success]);
        device.start();
        device.floods(LONGEST + 1);
        assert_eq!(device.ends(), [Success, Fault]);
        if mode == StartAsync {
            device.start();
            device.floods(2 * MIB);
            device.whole(b"x");
            assert_eq!(device.ends(), [Success, Fault]);
        } else {
            device.start();
        }
        device.whole(b"5");
        assert_eq!(
            device.ends(),
            [Success, Fault, Success],
            "{protocol} {terminator:?}"
        );
        assert_eq!(device.messages(LONGEST), 1);
    }
}

/// A run without an output does not hold the port for good either.
#[test]
fn a_run_that_reads_the_rest_ends_too() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let device = Device::new("InTerminator = LF; p { in '%*d'; }", StartNormal, "");
    for n in 1..=2 {
        device.floods(LONGEST);
        assert_eq!(device.ends().len(), n - 1);
        device.floods(1 + (n - 1));
        assert_eq!(device.ends(), vec![Fault; n]);
        device.start();
    }
    device.open(b"xx\n5\n");
    assert_eq!(device.ends(), [Fault, Fault, Success]);
    assert_eq!(device.messages(LONGEST), 2);
}

/// `MaxInput` above the bound is the bound.
#[test]
fn max_input_can_be_more() {
    if crate::common::ran_in_own_process() {
        return;
    }
    const MORE: usize = 80 * MIB;
    let protocol = format!("MaxInput = {MORE}; p {{ in '%*s'; event(4); }}");
    let device = Device::new(&protocol, StartAsync, "");
    device.floods(MORE);
    // the next comes before its `in`
    device.floods(MORE);
    device.event();
    device.start();
    device.event();
    assert_eq!(device.ends(), [Success, Success]);
    assert_eq!(device.messages(MORE), 0);
}

/// The lines before one without end are read, then its loss is met.
#[test]
fn a_line_that_begins_before_its_in() {
    if crate::common::ran_in_own_process() {
        return;
    }
    for (protocol, terminator) in [
        ("InTerminator = LF; p { in '%*s'; event(4); }", ""),
        ("ReadTimeout = 100000; p { in '%*s'; event(4); }", "\n"),
    ] {
        let device = Device::new(protocol, StartAsync, terminator);
        // the bus takes its own off
        let lines = |lines: &[u8]| match lines.strip_suffix(terminator.as_bytes()) {
            Some(lines) if !terminator.is_empty() => device.whole(lines),
            _ => device.open(lines),
        };
        lines(b"1\n");
        lines(b"2\n3\nx");
        device.floods(LONGEST + 5 * MIB);
        lines(b"x\n4\n");
        // the bus's lines may be a second old by now, the first left out then
        let mut lines = 0;
        while device.ends().last() != Some(&Fault) {
            assert_eq!(device.ends(), vec![Success; lines]);
            lines += 1;
            device.event();
            device.start();
        }
        device.start();
        assert!(
            lines == 3 || lines == 2 && !terminator.is_empty(),
            "{lines}"
        );
        device.event();
        let mut ends = vec![Success; lines];
        ends.extend([Fault, Success]);
        assert_eq!(device.ends(), ends);
        assert_eq!(device.messages(LONGEST), 1);
    }
}

/// Lines a protocol has to read in order, and more than are kept.
#[test]
fn lines_that_wait_for_their_in() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let device = Device::new(
        "InTerminator = LF; p { in '%*s'; event(4); }",
        StartAsync,
        "",
    );
    let line = [&vec![b'x'; MIB - 1][..], b"\n"].concat();
    (0..90).for_each(|_| device.open(&line));
    let runs = |n| {
        (0..n).for_each(|_| {
            device.event();
            device.start();
        })
    };
    runs(1);
    // 64 are kept with that of the first run, and one that goes beyond
    device.open(&line);
    runs(65);
    let mut ends = vec![Success; 66];
    ends.push(Fault);
    assert_eq!(device.ends(), ends);
    device.start();
    device.open(b"5\n");
    device.event();
    ends.push(Success);
    assert_eq!(device.ends(), ends);
    assert_eq!(device.messages(LONGEST), 1);
}

/// Each is a piece of its own, and what is kept beside its text is small.
#[test]
fn many_short_lines_are_kept() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let device = Device::new("p { in '%*s'; event(4); }", StartAsync, "\n");
    (0..6000).for_each(|_| device.whole(b"E1"));
    let said = String::from_utf8(take_captured()).unwrap();
    assert_eq!(said.matches("Input lost").count(), 0, "{said}");
}

/// 4 MiB in pieces of 1000 bytes; the first comes before its `in`.
#[test]
fn a_line_is_searched_once() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "InTerminator = LF; p { in '%*s'; event(4); }";
    let device = Device::new(protocol, StartAsync, "");
    let part = [b'x'; 1000];
    device.open(b"1\n");
    device.open(&part);
    device.event();
    device.start();
    let begin = Instant::now();
    (0..4 * MIB / part.len()).for_each(|_| device.open(&part));
    let time = begin.elapsed();
    device.open(b"\n");
    device.event();
    assert_eq!(device.ends(), [Success, Success]);
    assert!(time < Duration::from_secs(20), "{time:?}");
}

/// `length` bytes of a line, called back by the port's driver, each part once
/// the record has taken the one before.
fn flood(ioc: &Ioc, length: usize) {
    for from in (0..length).step_by(MIB / 2) {
        ioc.while_held("REC", || {});
        let part = "x".repeat((length - from).min(MIB / 2));
        ioc.driver(move |port| input(port, &part));
    }
}

#[test]
fn an_io_intr_record_shows_it_once() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "InTerminator = LF; p { in 'E%d'; }";
    with_ioc(protocol, RECORDS, async |ioc| {
        piece(ioc, "E11\n");
        ioc.until("SEEN", "11").await;
        wait_until("the I/O Intr run", || polls(ioc));
        flood(ioc, LONGEST + 1);
        ioc.until("SEEN", "1111").await;
        wait_until("the I/O Intr run", || polls(ioc));
        flood(ioc, LONGEST + 1);
        piece(ioc, "x\nE12\n");
        ioc.until("SEEN", "111112").await;
        assert_eq!(
            (ioc.get("AL"), ioc.get("REC.SEVR")),
            ("1".into(), "0".into())
        );
    });
}

/// The record is behind its device when the line without end comes.
#[test]
fn a_record_behind_its_device_shows_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc("p { in 'E%d'; event(4); }", RECORDS, async |ioc| {
        let waits = || wait_until("the event's wait", || ioc.report("REC", WAITS));
        piece(ioc, "E11\n");
        waits();
        piece(ioc, "E12\n");
        flood(ioc, LONGEST + 1);
        let since = Instant::now();
        // not-a-wait: the age at which input is left out
        wait_until("a second", || since.elapsed() >= Duration::from_secs(1));
        piece(ioc, "x\nE13\n");
        ioc.driver(event);
        wait_until("the loss or a wait", || {
            if ioc.report("REC", WAITS) {
                ioc.driver(event);
            }
            ioc.get("AL") == "1"
        });
        wait_until("the last", || {
            if ioc.report("REC", WAITS) {
                ioc.driver(event);
            }
            ioc.get("SEEN").ends_with("13")
        });
        assert_eq!(
            (ioc.get("AL"), ioc.get("REC.SEVR")),
            ("1".into(), "0".into())
        );
    });
}

/// The device answers a request and talks on: the port is free for others.
#[test]
fn an_answer_without_end_gives_the_port_back() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = r#"
record(longin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0") field(FLNK, "DONE") }
record(calc, "DONE") { field(INPA, "REC.STAT") field(INPB, "DONE") field(CALC, "B*100+A") }
record(longin, "NEXT") { field(DTYP, "stream") field(INP, "@p.proto next DEV 0") }
"#;
    // NEXT waits for the port while each MiB takes the time it is given below
    let turn = FACT_BUDGET.as_millis() * (LONG / MIB) as u128;
    let protocol = format!(
        "ReplyTimeout = 100000; ReadTimeout = 1000; LockTimeout = {turn};
        p {{ out 'QLONG|6\\n'; in '%d'; }} next {{ out 'Q12\\n'; in '%d'; }}"
    );
    test_block_on(async {
        let ioc = ioc(&protocol, records, true, |_| {}).await;
        let eos = RequestOp::SetInputEos { eos: b"\n".into() };
        ioc.port.submit_blocking(eos, AsynUser::new(0)).unwrap();
        ioc.put("REC", "PROC", "1");
        ioc.put("NEXT", "PROC", "1");
        for read in (MIB..=LONG).step_by(MIB) {
            wait_until("the next MiB of the answer", || {
                ioc.long.load(Ordering::Relaxed) >= read
            });
        }
        ioc.until("NEXT", "12").await;
        ioc.until("NEXT.SEVR", "0").await;
        // UDF_ALARM, not that of the value
        ioc.until("DONE", "17").await;
    });
}
