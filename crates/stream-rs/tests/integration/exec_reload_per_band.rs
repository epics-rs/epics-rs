//! A record whose protocol reloads itself through `exec "streamReload"`. In
//! C the command makes the reload on the callback thread of the record's own
//! band, so the record's process callback finds the status that `initRecord`
//! has reset (StreamEpics.cc:783).

use crate::redirect;

use std::path::Path;
use std::sync::mpsc::channel;

use epics_base_rs::runtime::background::callback_executor::set_parallel_threads;
use epics_base_rs::runtime::task::{sleep, test_block_on, timeout};
use epics_base_rs::server::iocsh::register_command;
use epics_base_rs::server::iocsh::registry::*;
use epics_base_rs::types::EpicsValue;
use epics_libcom_rs::runtime::task::on_callback_thread;
use fact_budget::FACT_BUDGET;
use redirect::{db_path, process};
use stream_rs::epics::{iocsh_commands, stream_report_record};

use super::a_bus_lock_has_one_owner::Debug;
use super::a_driver_callback_waits_for_no_record::{Ioc, ioc, wait_until};
use super::an_owed_cycle_comes_first::{ENDED, LowBand};
use super::the_end_of_init_brings_io_intr_back::{WAITS, driver, input};

/// A report's sign that an I/O Intr run waits for its input.
const POLLS: &str = "active command=in ";

/// `<name>N` counts `name`'s cycles, `<name>A` those with an INVALID alarm.
fn record(name: &str, record_type: &str, protocol: &str, more: &str) -> String {
    let link = if record_type == "longin" {
        "INP"
    } else {
        "OUT"
    };
    format!(
        "record({record_type}, \"{name}\") {{ field(DTYP, \"stream\") field(VAL, \"1\")
             field({link}, \"@p.proto {protocol} DEV 0\") field(FLNK, \"{name}A\") {more} }}
         record(calc, \"{name}A\") {{ field(INPA, \"{name}.SEVR\") field(CALC, \"VAL+(A=3)\")
             field(FLNK, \"{name}N\") }}
         record(calc, \"{name}N\") {{ field(CALC, \"VAL+1\") }}\n"
    )
}

fn commands() {
    for command in iocsh_commands() {
        register_command(command);
    }
}

/// The protocol file's text from here on.
fn protocol(text: &str) {
    let dir = std::env::var_os("STREAM_PROTOCOL_PATH").unwrap();
    std::fs::write(Path::new(&dir).join("p.proto"), text).unwrap();
}

/// `count` cycles of `name`, `invalid` of them with the alarm.
async fn cycles(ioc: &Ioc, name: &str, count: &str, invalid: &str) {
    ioc.until(&format!("{name}N"), count).await;
    assert_eq!(ioc.get(&format!("{name}A")), invalid, "{name}");
}

fn writes(ioc: &Ioc) -> Vec<String> {
    let writes = ioc.writes.lock().unwrap();
    let text = |w: &Vec<u8>| String::from_utf8_lossy(w).into_owned();
    writes.iter().map(text).collect()
}

/// `REC` as a `record_type` of the protocol `p { commands }`, processed.
async fn processed(record_type: &str, commands_of_p: &str) -> Ioc {
    commands();
    let text = format!("Terminator = LF; p {{ {commands_of_p} }}");
    let ioc = ioc(&text, &record("REC", record_type, "p", ""), true, |_| {}).await;
    ioc.put("REC", "PROC", "1");
    ioc
}

/// What follows the command is not sent, as in C, where the reload is over
/// before the run could go on.
#[test]
fn ends_the_run_without_an_alarm() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let commands = "out \"%d\"; exec \"streamReload REC\"; out \"after\";";
        let ioc = processed("longout", commands).await;
        cycles(&ioc, "REC", "1", "0").await;
        ioc.put("REC", "VAL", "2");
        cycles(&ioc, "REC", "2", "0").await;
        assert_eq!(writes(&ioc), ["1\n", "2\n"]);
    });
}

#[test]
fn keeps_what_the_run_has_read() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let commands = "out \"P7|\"; in \"%d\"; exec \"streamReload REC\";";
        let ioc = processed("longin", commands).await;
        cycles(&ioc, "REC", "1", "0").await;
        assert_eq!(ioc.get("REC"), "7");
    });
}

#[test]
fn from_an_io_intr_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    commands();
    test_block_on(async {
        let text = "Terminator = LF; p { in \"%d\"; exec \"streamReload REC\"; }";
        let records = record("REC", "longin", "p", "field(SCAN, \"I/O Intr\")");
        let ioc = ioc(text, &records, false, |_| {}).await;
        for (value, count) in [("5", "1"), ("6", "2")] {
            wait_until("the I/O Intr run", || ioc.report("REC", POLLS));
            driver(&ioc, move |port| input(port, &format!("{value}\n")));
            cycles(&ioc, "REC", count, "0").await;
            assert_eq!(ioc.get("REC"), value);
        }
    });
}

/// C loses this alarm with the abort's.
#[test]
fn from_an_exception_handler_keeps_the_alarm() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let commands = "out \"A\"; in \"%d\"; @replytimeout { exec \"streamReload REC\"; }";
        let ioc = processed("longin", commands).await;
        cycles(&ioc, "REC", "1", "1").await;
        assert_eq!(ioc.get("REC.STAT"), "10", "TIMEOUT");
    });
}

#[test]
fn a_protocol_that_does_not_parse_shows_the_alarm() {
    if crate::common::ran_in_own_process() {
        return;
    }
    commands();
    test_block_on(async {
        let text = "Terminator = LF; p { exec \"streamReload REC\"; }";
        let ioc = ioc(text, &record("REC", "longout", "p", ""), true, |_| {}).await;
        protocol("p {\n");
        ioc.put("REC", "PROC", "1");
        cycles(&ioc, "REC", "1", "1").await;
        assert_eq!(ioc.get("REC.STAT"), "17", "UDF");
    });
}

/// `OTHER`, stopped in `waits` by `REC`'s exec or by the shell, has gone
/// through one cycle.
async fn stops_another(shell: bool, scan: &str, commands_of_o: &str, waits: &str, invalid: &str) {
    commands();
    let text = format!(
        "Terminator = LF; o {{ {commands_of_o} }}
         p {{ exec \"streamReload OTHER\"; out \"after\"; }}"
    );
    let scan = format!("field(SCAN, \"{scan}\")");
    let records = record("REC", "longout", "p", "") + &record("OTHER", "longin", "o", &scan);
    let ioc = ioc(&text, &records, true, |_| {}).await;
    if scan.contains("Passive") {
        ioc.put("OTHER", "PROC", "1");
    }
    wait_until("the other's wait", || ioc.report("OTHER", waits));
    if shell {
        let reload = ioc.reload("OTHER", &text, "");
        assert_eq!(reload.output(), "OTHER: Protocol reloaded\n");
    } else {
        ioc.put("REC", "PROC", "1");
        cycles(&ioc, "REC", "1", "0").await;
        assert_eq!(writes(&ioc), ["after\n"]);
    }
    cycles(&ioc, "OTHER", "1", invalid).await;
}

/// What the other's run was to do is not done.
#[test]
fn stops_the_run_of_another_with_the_alarm() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(stops_another(false, "Passive", "event(4);", WAITS, "1"));
}

#[test]
fn stops_the_io_intr_run_of_another_without() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(stops_another(false, "I/O Intr", "in \"%d\";", POLLS, "0"));
}

#[test]
fn from_the_shell_stops_a_run_with_the_alarm() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(stops_another(true, "Passive", "event(4);", WAITS, "1"));
}

#[test]
fn from_the_shell_stops_an_io_intr_run_with_the_alarm() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(stops_another(true, "I/O Intr", "in \"%d\";", POLLS, "1"));
}

/// `OTHER`'s run has failed, and the callback that shows it waits for its
/// thread.
#[test]
fn of_another_leaves_the_alarm_of_a_run_that_failed() {
    if crate::common::ran_in_own_process() {
        return;
    }
    commands();
    test_block_on(async {
        let text = "Terminator = LF; o { out \"A\"; in \"%d\"; }
                    p { exec \"streamReload OTHER\"; }";
        let records = record("REC", "longout", "p", "field(PRIO, \"HIGH\")")
            + &record("OTHER", "longin", "o", "");
        let ioc = ioc(text, &records, true, |_| {}).await;
        let debug = Debug::on();
        let busy = LowBand::all(1);
        ioc.put("OTHER", "PROC", "1");
        wait_until("the timeout", || ioc.report("OTHER", ENDED));
        ioc.put("REC", "PROC", "1");
        wait_until("the reload", || {
            debug.count("streamInitRecord(OTHER): stop running protocol") == 1
        });
        assert_eq!(ioc.get("OTHER.PACT"), "1");
        drop(busy);
        cycles(&ioc, "OTHER", "1", "1").await;
        assert_eq!(ioc.get("OTHER.STAT"), "10", "TIMEOUT");
    });
}

/// `put` made while the reload has stopped `REC` and not yet its new protocol,
/// which writes it.
async fn written_after_the_reload<T: Send>(put: impl FnOnce(&Ioc) -> T + Send) {
    commands();
    // an ai's set comes before the calcs' that REC is in, so a join of the
    // two waits for LINK with REC free
    let records = "record(ai, \"LINK\") {}\n".to_string() + &record("REC", "longout", "p", "");
    let text = "Terminator = LF; p { out \"%d\"; exec \"streamReload REC\"; }";
    let ioc = ioc(text, &records, true, |_| {}).await;
    protocol("Terminator = LF; p { out \"%d %(LINK.PREC)d\"; }");
    let debug = Debug::on();
    let _put = std::thread::scope(|threads| {
        let (held, holds) = channel();
        let (release, released) = channel::<()>();
        let ioc = &ioc;
        threads.spawn(move || {
            ioc.while_held("LINK", || {
                held.send(()).unwrap();
                let _ = released.recv();
            });
        });
        holds.recv_timeout(FACT_BUDGET).unwrap();
        ioc.put("REC", "PROC", "1");
        wait_until("the reload", || {
            debug.count("streamInitRecord(REC): stop running protocol") == 1
        });
        let put = threads.spawn(move || put(ioc)).join().unwrap();
        drop(release);
        put
    });
    cycles(&ioc, "REC", "2", "0").await;
    assert_eq!(writes(&ioc), ["1\n", "2 0\n"]);
}

#[test]
fn a_put_during_the_reload_is_written() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(written_after_the_reload(|ioc| {
        let value = EpicsValue::String("2".into());
        let put = ioc
            .db
            .put_record_field_from_ca_no_notify("REC", "VAL", value);
        test_block_on(put).unwrap()
    }));
}

#[test]
fn a_put_callback_during_the_reload_is_written() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(written_after_the_reload(|ioc| {
        let value = EpicsValue::String("2".into());
        test_block_on(ioc.db.put_record_field_from_ca("REC", "VAL", value)).unwrap()
    }));
}

/// `A`, loaded before the record that asks, needs the port that one has.
#[test]
fn of_all_gives_the_port_to_another_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    commands();
    test_block_on(async {
        let text = "Terminator = LF; w { @init { out \"I\"; } out \"%d\"; }
                    p { out \"%d\"; exec \"streamReload\"; }";
        let records = record("A", "longout", "w", "") + &record("REC", "longout", "p", "");
        let ioc = ioc(text, &records, true, |_| {}).await;
        ioc.put("REC", "PROC", "1");
        cycles(&ioc, "REC", "1", "0").await;
        wait_until("the second @init", || writes(&ioc).len() == 3);
        assert_eq!(writes(&ioc), ["I\n", "1\n", "I\n"]);
        ioc.put("A", "VAL", "2");
        cycles(&ioc, "A", "1", "0").await;
        assert_eq!(writes(&ioc)[3..], ["2\n"]);
    });
}

fn bands_protocol(file: &Path, exec: &str, says: &str) {
    let text = format!(
        "Terminator = LF;\np {{ out \"{says}\"; }}\n\
         w {{ @init {{ wait 20; }} out \"{says}\"; }}\n\
         v {{ @init {{ exec \"epicsEnvSet V {says}\"; }} out \"{says}\"; }}\n\
         e {{ {exec} }}\n"
    );
    std::fs::write(file, text).unwrap();
}

fn stream(file: &Path, name: &str, protocol: &str, prio: &str) -> String {
    let file = db_path(file);
    format!(
        "record(longout, \"{name}\") {{ field(DTYP, \"stream\") field(OUT, \"@{file} {protocol} R\") field(VAL, \"1\") field(PRIO, \"{prio}\") }}\n"
    )
}

fn shows(name: &str, says: &str) -> bool {
    let mut out = Vec::new();
    stream_report_record(Some(name), &mut out);
    String::from_utf8_lossy(&out).contains(says)
}

/// `x` reloads all of its band's records, which has one callback thread.
fn rounds(prio: &str, exec: &str) {
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("p.proto");
    let load = dir.path().join("load.cmd");
    let exec = &exec.replace("LOAD", &load.display().to_string());
    bands_protocol(&file, exec, "old");
    std::fs::write(&load, "streamReload\nbusy\n").unwrap();
    set_parallel_threads(1, None);
    commands();
    let debug = Debug::on();
    let stops = move || debug.count("streamInitRecord(x): stop running protocol");
    let mut stopped = 0;
    // keeps its callback thread until the reload has stopped `x`
    register_command(CommandDef::new("busy", vec![], "busy", {
        let stops = stops.clone();
        let seen = std::sync::atomic::AtomicUsize::new(0);
        move |_: &[ArgValue], _: &CommandContext| {
            assert!(on_callback_thread());
            let next = seen.fetch_add(1, std::sync::atomic::Ordering::Relaxed) + 1;
            wait_until("the stop", || stops() >= next);
            Ok(CommandOutcome::Continue)
        }
    }));
    test_block_on(async {
        let text = ["x", "w", "v", "z"]
            .iter()
            .zip(["e", "w", "v", "p"])
            .map(|(name, p)| stream(&file, name, p, prio))
            .collect::<String>();
        let db = redirect::ioc(&text).await;
        for round in 0..10 {
            let says = format!("r{round}.");
            bands_protocol(&file, exec, &says);
            process(&db, "x").await;
            wait_until("the new protocols", || {
                ["w", "v", "z"].iter().all(|name| shows(name, &says))
            });
            wait_until("v's @init", || std::env::var("V").as_deref() == Ok(&says));
            for field in ["STAT", "SEVR"] {
                let alarm = redirect::get(&db, &format!("x.{field}")).to_f64();
                assert_eq!(alarm, Some(0.0), "round {round}: x.{field}");
            }
            stopped += 1;
            assert_eq!(stops(), stopped);
            for name in ["z", "w", "v"] {
                timeout(FACT_BUDGET, process(&db, name))
                    .await
                    .unwrap_or_else(|_| panic!("round {round}: {name} hangs"));
            }
        }
    });
}

macro_rules! bands {
    ($($name:ident: $prio:literal, $exec:literal;)*) => {$(
        #[test]
        fn $name() {
            if redirect::ran_in_own_process() {
                return;
            }
            rounds($prio, $exec);
        }
    )*};
}

bands! {
    on_the_low_band: "LOW", r#"exec "streamReload";"#;
    on_the_medium_band: "MEDIUM", r#"exec "streamReload";"#;
    on_the_high_band: "HIGH", r#"exec "streamReload";"#;
    on_a_busy_low_band: "LOW", r#"exec "iocshLoad LOAD";"#;
    on_a_busy_medium_band: "MEDIUM", r#"exec "iocshLoad LOAD";"#;
    on_a_busy_high_band: "HIGH", r#"exec "iocshLoad LOAD";"#;
}

/// More records than the reload has threads ask at once.
#[test]
fn many_at_once_end() {
    if redirect::ran_in_own_process() {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("p.proto");
    let exec = "exec \"streamReload\";";
    bands_protocol(&file, exec, "old");
    set_parallel_threads(1, None);
    commands();
    test_block_on(async {
        let prio = |i: usize| ["LOW", "MEDIUM", "HIGH"][i % 3];
        let mut text = String::new();
        for i in 0..8 {
            text += &stream(&file, &format!("x{i}"), "e", prio(i));
            text += &stream(&file, &format!("w{i}"), ["w", "v"][i % 2], prio(i));
        }
        text += &stream(&file, "z", "p", "LOW");
        let db = redirect::ioc(&text).await;
        for round in 0..10 {
            let says = format!("r{round}.");
            bands_protocol(&file, exec, &says);
            for i in 0..8 {
                db.put_record_field_from_ca_no_notify(
                    &format!("x{i}"),
                    "PROC",
                    EpicsValue::Long(1),
                )
                .await
                .unwrap();
            }
            wait_until("the new protocols", || shows("z", &says));
        }
        for name in (0..8).flat_map(|i| [format!("x{i}"), format!("w{i}")]) {
            let active = || db.get_record(&name).unwrap().read().is_processing();
            timeout(FACT_BUDGET, async {
                while active() {
                    sleep(std::time::Duration::from_millis(1)).await;
                }
            })
            .await
            .unwrap_or_else(|_| panic!("{name} hangs"));
        }
    });
}
