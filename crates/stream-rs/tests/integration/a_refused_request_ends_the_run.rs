//! A run whose request the port refuses is over: nothing calls back for it. C
//! ends it only for the requests of an `out`, else the record stays active and
//! iocInit waits for its `@init` for good. The record starts an I/O Intr
//! run over as soon as one ends, so one refused before it heard its device ends
//! a second later, or as the port connects.

use std::sync::mpsc::channel;
use std::time::{Duration, Instant};

use asyn_rs::port_handle::PortHandle;
use epics_base_rs::runtime::task::test_block_on;
use stream_rs::bus::{Client, ReadInput, StreamIoStatus};
use stream_rs::core::{ProtocolResult, StartMode};
use stream_rs::protocol;

use super::a_bus_lock_has_one_owner::Debug;
use super::a_driver_callback_waits_for_no_record::{Ioc, event, ioc, octet, wait_until};
use super::common::{self, MOCK};

/// Each command that asks for something, the request refused, and the end.
const COMMANDS: [(&str, &str, ProtocolResult); 7] = [
    ("out \"a\";", "lock", ProtocolResult::Offline),
    ("out \"a\";", "write", ProtocolResult::Fault),
    ("in \"a\";", "read", ProtocolResult::Fault),
    ("event(1);", "event", ProtocolResult::Fault),
    ("exec \"a\";", "exec", ProtocolResult::Fault),
    ("connect 1;", "connect", ProtocolResult::Fault),
    ("disconnect;", "disconnect", ProtocolResult::Fault),
];

/// The command is the run's first, one in the middle, and one of a handler; a
/// handler's first `in` takes the old input and asks for none.
const PROTOCOLS: [(&str, StartMode); 9] = [
    ("p { COMMAND }", StartMode::StartNormal),
    ("p { COMMAND }", StartMode::StartAsync),
    ("p { wait 1; COMMAND }", StartMode::StartNormal),
    ("p { wait 1; COMMAND }", StartMode::StartAsync),
    ("p { in \"y\"; wait 1; COMMAND }", StartMode::StartAsync),
    ("p { event(1); wait 1; COMMAND }", StartMode::StartAsync),
    ("p { @init { COMMAND } }", StartMode::StartInit),
    ("p { @init { wait 1; COMMAND } }", StartMode::StartInit),
    (
        "p { in \"x\"; @mismatch { wait 1; COMMAND } }",
        StartMode::StartNormal,
    ),
];

#[test]
fn every_command_refused_in_every_place() {
    if crate::common::ran_in_own_process() {
        return;
    }
    common::setup();
    let dir = tempfile::tempdir().unwrap();
    protocol::set_path(Some(dir.path().to_str().unwrap()));
    MOCK.lock().events = true;
    MOCK.lock().async_read = true;
    for (n, (command, refused, end)) in COMMANDS.into_iter().enumerate() {
        for (m, (protocol, mode)) in PROTOCOLS.into_iter().enumerate() {
            let case = protocol.replace("COMMAND", command);
            let file = format!("{n}-{m}.proto");
            std::fs::write(dir.path().join(&file), &case).unwrap();
            let (core, _) = common::load(&file, "p", "rec", &[]);
            assert!(core.attach_bus("P", 0, "").0);
            assert!(common::parse(&core, &file, b"p"), "{case}");
            for run in 1..=2 {
                MOCK.lock().refused = "";
                let heard = ["p { in", "p { event"].map(|start| protocol.starts_with(start));
                if heard != [false; 2] {
                    core.start_protocol(mode);
                    if heard[0] {
                        core.read_callback(StreamIoStatus::StreamIoEnd, ReadInput::Bytes(b"y"));
                    } else {
                        core.event_callback(StreamIoStatus::StreamIoSuccess);
                    }
                    MOCK.lock().refused = refused;
                } else {
                    MOCK.lock().refused = refused;
                    core.start_protocol(mode);
                }
                if protocol.contains("wait") {
                    common::timer_callback(&core);
                }
                if refused == "write" {
                    core.lock_callback(StreamIoStatus::StreamIoSuccess);
                }
                if mode == StartMode::StartAsync && heard == [false; 2] {
                    assert_eq!(core.lock().hooks.ends.borrow().len(), run - 1, "{case}");
                    if run == 1 {
                        common::timer_callback(&core);
                    } else {
                        core.async_connect_callback(StreamIoStatus::StreamIoSuccess);
                    }
                }
                let core = core.lock();
                assert_eq!(
                    *core.hooks.ends.borrow(),
                    vec![end; run],
                    "{case} {refused}"
                );
                assert!(!core.running(), "{case} {refused}");
            }
        }
    }
}

/// The `@init` a reconnect starts is not kept off by a refused start.
#[test]
fn a_reconnect_after_a_refused_start() {
    if crate::common::ran_in_own_process() {
        return;
    }
    common::setup();
    let dir = tempfile::tempdir().unwrap();
    protocol::set_path(Some(dir.path().to_str().unwrap()));
    let text = "p { out \"a\"; @init { wait 1; } }";
    std::fs::write(dir.path().join("p.proto"), text).unwrap();
    let (core, _) = common::load("p.proto", "p", "rec", &[]);
    assert!(core.attach_bus("P", 0, "").0);
    assert!(common::parse(&core, "p.proto", b"p"));
    MOCK.lock().async_read = true;
    MOCK.lock().refused = "lock";
    core.start_protocol(StartMode::StartAsync);
    core.async_connect_callback(StreamIoStatus::StreamIoSuccess);
    assert_eq!(*core.lock().hooks.ends.borrow(), [ProtocolResult::Offline]);
    assert!(core.lock().running());
    common::timer_callback(&core);
    let ends = [ProtocolResult::Offline, ProtocolResult::Success];
    assert_eq!(*core.lock().hooks.ends.borrow(), ends);
}

/// A timer's end goes to the run that started it, not to the next.
#[test]
fn a_wait_whose_run_ended_before_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let record = |name: &str| {
            format!(
                r#"record(stringin, "{name}") {{ field(DTYP, "stream") field(INP, "@p.proto w DEV 0")
    field(FLNK, "N{name}") }}
record(calc, "N{name}") {{ field(CALC, "VAL+1") }}
"#
            )
        };
        let records = record("REC") + &record("LATER");
        let ioc = ioc("w { wait 2000; }", &records, true, |_| {}).await;
        let debug = Debug::on();
        ioc.put("REC", "PROC", "1");
        wait_until("the wait", || {
            debug.count("Stream::startTimer(stream=REC,") == 1
        });
        let next = "w { event(4) 100000; @init { event(4) 100000; } }";
        let reload = ioc.reload("REC", next, "InitRun");
        ioc.put("LATER", "PROC", "1");
        ioc.until("NLATER", "1").await;
        assert_eq!(debug.count("StreamCore::timerCallback(LATER)"), 1);
        assert_eq!(debug.count("StreamCore::timerCallback(REC)"), 0);
        ioc.port.interrupts().notify(event(4));
        reload.output();
    });
}

/// What the port refuses after the event, the run having exclusive access.
const REFUSED: [&str; 3] = ["out \"B\";", "in \"%d\";", "connect 1000;"];

const COMM_ALARM: &str = "9";
const UDF_ALARM: &str = "17";

/// Event 4 to `record`'s run, which waits for it on the port disabled since.
fn event_on_a_disabled_port(ioc: &Ioc, record: &str) {
    const WAITS: &str = "active command=event ";
    wait_until(WAITS, || ioc.report(record, WAITS));
    ioc.port.set_enable(0, false).unwrap();
    ioc.port.interrupts().notify(event(4));
}

#[test]
fn a_port_disabled_during_a_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let (mut protocols, mut records) = (String::new(), String::new());
        for (n, command) in REFUSED.into_iter().enumerate() {
            protocols += &format!("p{n} {{ out \"A\"; event(4) 100000; {command} }}\n");
            records += &format!(
                r#"record(stringin, "R{n}") {{ field(DTYP, "stream") field(INP, "@p.proto p{n} DEV 0")
    field(FLNK, "N{n}") }}
record(calc, "N{n}") {{ field(CALC, "VAL+1") }}
"#
            );
        }
        let ioc = ioc(&protocols, &records, true, |_| {}).await;
        for run in ["1", "2"] {
            for (n, command) in REFUSED.into_iter().enumerate() {
                let record = format!("R{n}");
                ioc.put(&record, "PROC", "1");
                event_on_a_disabled_port(&ioc, &record);
                ioc.until(&format!("N{n}"), run).await;
                assert_eq!(ioc.get(&format!("{record}.STAT")), UDF_ALARM, "{command}");
                ioc.port.set_enable(0, true).unwrap();
            }
        }
    });
}

/// The alarms are those C shows for it.
#[test]
fn a_port_disabled_before_a_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        const ALARMS: [&str; 3] = [COMM_ALARM, UDF_ALARM, UDF_ALARM];
        let protocols: String = REFUSED
            .into_iter()
            .enumerate()
            .map(|(n, command)| format!("p{n} {{ {command} }}\n"))
            .collect();
        let records: String = (0..3)
            .map(|n| {
                format!(
                    r#"record(stringin, "R{n}") {{ field(DTYP, "stream") field(INP, "@p.proto p{n} DEV 0") }}
"#
                )
            })
            .collect();
        let off = |port: &PortHandle| port.set_enable(0, false).unwrap();
        let ioc = ioc(&protocols, &records, true, off).await;
        for (n, (command, alarm)) in REFUSED.into_iter().zip(ALARMS).enumerate() {
            ioc.put(&format!("R{n}"), "PROC", "1");
            ioc.until(&format!("R{n}.PACT"), "0").await;
            assert_eq!(ioc.get(&format!("R{n}.STAT")), alarm, "{command}");
            assert_eq!(ioc.get(&format!("R{n}.SEVR")), "3", "{command}");
        }
    });
}

#[test]
fn a_port_disabled_during_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = r#"
record(stringin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0") }
"#;
        let ioc = ioc("p { out \"A\"; }", records, true, |_| {}).await;
        for command in REFUSED {
            let protocol = format!("p {{ @init {{ out \"I\"; event(4) 100000; {command} }} }}");
            let reload = ioc.reload("REC", &protocol, "InitRun");
            event_on_a_disabled_port(&ioc, "REC");
            let output = reload.output();
            assert!(!output.contains("reloaded"), "{command}: {output}");
            ioc.port.set_enable(0, true).unwrap();
        }
    });
}

/// An I/O Intr record hears its device again.
#[test]
fn a_port_disabled_during_an_io_intr_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "Terminator = LF; p { in \"%d\"; out \"A\"; event(4) 100000; out \"B\"; }";
        let records = r#"
record(longin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
"#;
        let ioc = ioc(protocol, records, true, |_| {}).await;
        for run in ["1", "2"] {
            ioc.port.interrupts().notify(octet("5\n"));
            event_on_a_disabled_port(&ioc, "REC");
            ioc.until("N", run).await;
            assert_eq!(ioc.get("REC.STAT"), UDF_ALARM);
            ioc.port.set_enable(0, true).unwrap();
        }
    });
}

/// The poll period, for the reads, has no part in it.
#[test]
fn an_io_intr_run_refused_again_and_again() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        const PAUSE: Duration = Duration::from_millis(1000);
        let protocols = "Terminator = LF;
p0 { PollPeriod = 0; out \"A\"; in \"%d\"; }
p1 { PollPeriod = 100000; connect 1000; out \"B\"; in \"%d\"; }
p2 { wait 0; out \"C\"; in \"%d\"; }";
        let records: String = (0..3)
            .map(|n| {
                format!(
                    r#"record(longin, "R{n}") {{ field(DTYP, "stream") field(INP, "@p.proto p{n} DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "N{n}") }}
record(calc, "N{n}") {{ field(CALC, "VAL+1") }}
"#
                )
            })
            .collect();
        let start = Instant::now();
        let off = |port: &PortHandle| port.set_enable(0, false).unwrap();
        let ioc = ioc(protocols, &records, true, off).await;
        for n in 0..3 {
            let runs = || ioc.get(&format!("N{n}")).parse::<u32>().unwrap();
            wait_until("a second run", || runs() >= 2);
            let runs = runs();
            assert!(start.elapsed() >= PAUSE * runs, "{runs} runs of R{n}");
            let alarm = [COMM_ALARM, UDF_ALARM, COMM_ALARM][n];
            assert_eq!(ioc.get(&format!("R{n}.STAT")), alarm);
        }
        ioc.port.set_enable(0, true).unwrap();
        for line in [b"A\n", b"B\n", b"C\n"] {
            wait_until("the port back", || {
                ioc.writes.lock().unwrap().iter().any(|w| w == line)
            });
        }
    });
}

/// Its end comes to no run started since.
#[test]
fn an_init_after_a_refused_io_intr_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = r#"
record(longin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(VAL, "5") }
"#;
        let ioc = ioc("p { in \"%d\"; }", records, true, |_| {}).await;
        let (go, wait) = channel();
        *ioc.go.lock().unwrap() = Some(wait);
        // 5 is out of the enum: the first `out` is refused, not the port
        let protocol = "Terminator = LF; ReplyTimeout = 100000;
p { out \"%{A|B}\"; in \"%d\"; @init { out \"P7\"; in \"%d\"; } }";
        let reload = ioc.reload("REC", protocol, "InitRun");
        ioc.in_a_read();
        go.send(()).unwrap();
        let output = reload.output();
        assert_eq!(ioc.get("REC"), "7", "{output}");
    });
}
