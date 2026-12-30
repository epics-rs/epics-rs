//! A connection lost behind a line of an I/O Intr record. The read that finds it
//! closed is often the one of the run the line ended: the loss is for the run
//! begun since if that waits for input or an event, as C's `disconnectCallback`
//! ends whichever it finds, once, and for none begun on the next connection.

use std::sync::atomic::Ordering;
use std::sync::mpsc::{Sender, channel};
use std::time::Duration;

use asyn_rs::port_handle::PortHandle;
use asyn_rs::request::{OctetReadOp, RequestOp};
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::test_block_on;

use super::a_driver_callback_waits_for_no_record::{Ioc, event, ioc, octet, wait_until};
use super::an_owed_cycle_comes_first::LowBand;
use super::the_end_of_init_brings_io_intr_back::polls;

/// `N` counts the cycles of `REC`, which runs while the low band is busy.
const RECORDS: &str = r#"
record(stringin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(PRIO, "HIGH") field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
"#;
/// A line's rest, and a read behind it, have as long as they need.
const READ: &str = "Terminator = LF; ReadTimeout = 100000; p { in \"%s\"; }";
const OK: [&str; 2] = ["0", "0"];
/// COMM INVALID
const LOST: [&str; 2] = ["9", "3"];

fn with_ioc(poll_period: u32, can_block: bool, go: impl AsyncFnOnce(&Ioc)) {
    with_protocol(
        &format!("PollPeriod = {poll_period}; {READ}"),
        can_block,
        go,
    );
}

fn with_protocol(protocol: &str, can_block: bool, go: impl AsyncFnOnce(&Ioc)) {
    test_block_on(async {
        go(&ioc(protocol, RECORDS, can_block, |_| {}).await).await;
    });
}

fn submit(port: &PortHandle, op: RequestOp) {
    port.submit_blocking(op, AsynUser::new(0)).unwrap();
}

/// The port's next reads give `pieces`.
fn pieces(ioc: &Ioc, pieces: String) {
    let data = format!("P{pieces}").into_bytes();
    ioc.driver(move |port| submit(port, RequestOp::OctetWrite { data }));
}

/// The record's poll in the driver, which goes on to find the port closed once
/// the sender is dropped.
fn poll_until_the_loss(ioc: &Ioc) -> Sender<()> {
    poll_until(ioc, "SHUT")
}

fn poll_until(ioc: &Ioc, piece: &str) -> Sender<()> {
    let go = the_next_read(ioc, piece);
    ioc.in_a_read();
    go
}

/// `piece` comes once the sender is dropped.
fn the_next_read(ioc: &Ioc, piece: &str) -> Sender<()> {
    let (go, wait) = channel();
    *ioc.go.lock().unwrap() = Some(wait);
    pieces(ioc, piece.into());
    go
}

fn line(port: &PortHandle, text: &str) {
    port.interrupts().notify(octet(text));
}

/// What the port was doing is done, also where it is closed by now.
fn read_is_over(ioc: &Ioc) {
    ioc.driver(|port| {
        let last = AsynUser::new(0).queue_even_if_not_connected();
        port.submit_blocking(RequestOp::GetInputEos, last).unwrap();
    });
}

fn connect(ioc: &Ioc) {
    ioc.shut.store(false, Ordering::Relaxed);
    ioc.driver(|port| submit(port, RequestOp::Connect));
}

/// The device is back, and sends `value`.
fn back(ioc: &Ioc, value: &'static str) {
    connect(ioc);
    ioc.driver(move |port| line(port, &format!("{value}\n")));
}

/// `REC` has `value` and the alarm, in its `cycles`th cycle.
async fn shows(ioc: &Ioc, value: &str, alarm: [&str; 2], cycles: usize) {
    ioc.until("N", &cycles.to_string()).await;
    let shown = ["REC", "REC.STAT", "REC.SEVR"].map(|pv| ioc.get(pv));
    assert_eq!(shown, [value, alarm[0], alarm[1]]);
}

/// The port has closed, and nothing the driver called back is still to come.
fn closed(ioc: &Ioc) {
    wait_until("the loss", || ioc.shut.load(Ordering::Relaxed));
    read_is_over(ioc);
}

/// `lines` read one behind the other, and the loss behind the last.
fn lines_and_the_loss(lines: usize, can_block: bool) {
    with_ioc(1, can_block, async |ioc| {
        let sent: String = (1..=lines).map(|n| format!("{n}\n|")).collect();
        pieces(ioc, sent + "SHUT");
        shows(ioc, &lines.to_string(), LOST, lines + 1).await;
        back(ioc, "back");
        shows(ioc, "back", OK, lines + 2).await;
    });
}

#[test]
fn a_line_and_the_loss() {
    if crate::common::ran_in_own_process() {
        return;
    }
    lines_and_the_loss(1, true);
}

#[test]
fn a_line_and_the_loss_of_a_port_that_does_not_block() {
    if crate::common::ran_in_own_process() {
        return;
    }
    lines_and_the_loss(1, false);
}

#[test]
fn steady_lines_and_the_loss() {
    if crate::common::ran_in_own_process() {
        return;
    }
    lines_and_the_loss(50, true);
}

/// The next run waits for its line by then.
#[test]
fn a_loss_found_by_the_read_of_the_run_before() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(1, true, async |ioc| {
        let loss = poll_until_the_loss(ioc);
        ioc.driver(|port| line(port, "1\n"));
        shows(ioc, "1", OK, 1).await;
        wait_until("the next run", || polls(ioc));
        drop(loss);
        shows(ioc, "1", LOST, 2).await;
        back(ioc, "2");
        shows(ioc, "2", OK, 3).await;
    });
}

/// The next run has not begun by then.
#[test]
fn a_loss_found_between_two_runs() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(1, true, async |ioc| {
        let loss = poll_until_the_loss(ioc);
        ioc.while_held("REC", || {
            ioc.driver(|port| line(port, "1\n"));
            drop(loss);
            closed(ioc);
        });
        shows(ioc, "1", LOST, 2).await;
        back(ioc, "2");
        shows(ioc, "2", OK, 3).await;
    });
}

/// The next run begins on the new connection.
#[test]
fn a_loss_and_a_reconnect_between_two_runs() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(1, true, async |ioc| {
        let loss = poll_until_the_loss(ioc);
        ioc.while_held("REC", || {
            ioc.driver(|port| line(port, "1\n"));
            drop(loss);
            closed(ioc);
            ioc.shut.store(false, Ordering::Relaxed);
            ioc.driver(|port| submit(port, RequestOp::Connect));
        });
        shows(ioc, "1", OK, 1).await;
        wait_until("the next run", || polls(ioc));
        back(ioc, "2");
        shows(ioc, "2", OK, 2).await;
    });
}

/// The next run has the beginning of its line by then, and waits for the rest.
#[test]
fn a_loss_behind_a_line_begun() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(1, true, async |ioc| {
        let loss = poll_until_the_loss(ioc);
        ioc.while_held("REC", || {
            ioc.driver(|port| {
                line(port, "1\n");
                line(port, "5");
            });
            drop(loss);
            closed(ioc);
        });
        shows(ioc, "1", LOST, 2).await;
        back(ioc, "2");
        shows(ioc, "2", OK, 3).await;
    });
}

/// The look beside the held record is the read that finds it, and the next
/// run's poll comes behind.
#[test]
fn a_loss_that_the_look_finds_before_the_poll() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_protocol(&looks(100), true, async |ioc| {
        let mut loss = None;
        ioc.while_held("REC", || {
            ioc.driver(|port| line(port, "1\n"));
            loss = Some(poll_until_the_loss(ioc));
        });
        shows(ioc, "1", OK, 1).await;
        wait_until("the next run", || polls(ioc));
        // not-a-wait: the poll is asked for behind the look
        std::thread::sleep(PERIODS);
        drop(loss);
        is_told_once(ioc).await;
    });
}

/// That read ends its run as a loss does, but the port stays open.
#[test]
fn a_loss_that_the_look_finds_behind_a_read_that_found_no_device() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_protocol(&looks(100), true, async |ioc| {
        drop(poll_until(ioc, "GONE"));
        shows(ioc, "", LOST, 1).await;
        ioc.driver(|port| line(port, "0\n"));
        shows(ioc, "0", OK, 2).await;
        ioc.while_held("REC", || {
            ioc.driver(|port| line(port, "1\n"));
            drop(poll_until_the_loss(ioc));
            closed(ioc);
        });
        shows(ioc, "1", LOST, 4).await;
        back(ioc, "2");
        shows(ioc, "2", OK, 5).await;
    });
}

/// The record still has its line to take then.
#[test]
fn a_loss_that_the_look_finds_before_the_line_is_taken() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_protocol(&looks(100), true, async |ioc| {
        ioc.while_held("REC", || {
            ioc.driver(|port| line(port, "1\n"));
            drop(poll_until_the_loss(ioc));
            closed(ioc);
        });
        is_told_once(ioc).await;
    });
}

/// The look for the rest of a line waits behind the run's own read, which finds
/// it.
#[test]
fn a_loss_that_the_run_finds_before_the_look() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_protocol(&looks(100_000), true, async |ioc| {
        // not-a-wait: the first run's read, and the look behind it
        std::thread::sleep(PERIODS);
        let loss = the_next_read(ioc, "SHUT");
        ioc.driver(|port| line(port, "1\n"));
        ioc.in_a_read();
        shows(ioc, "1", OK, 1).await;
        ioc.driver(|port| line(port, "5"));
        // not-a-wait: the look is asked for behind the poll
        std::thread::sleep(PERIODS);
        drop(loss);
        is_told_once(ioc).await;
    });
}

fn looks(poll_period: u32) -> String {
    format!(
        "PollPeriod = {poll_period}; ReplyTimeout = 100000; Terminator = LF;
        ReadTimeout = 100; p {{ in \"%s\"; }}"
    )
}

/// Longer than a look, and a poll, takes to come.
const PERIODS: Duration = Duration::from_millis(400);

/// The loss behind `1` ends one run.
async fn is_told_once(ioc: &Ioc) {
    closed(ioc);
    shows(ioc, "1", LOST, 2).await;
    // absence-window: another cycle
    std::thread::sleep(PERIODS);
    assert_eq!(ioc.get("N"), "2");
    back(ioc, "2");
    shows(ioc, "2", OK, 3).await;
}

/// The next run waits for an answer by then.
#[test]
fn a_loss_found_while_the_next_run_asks() {
    if crate::common::ran_in_own_process() {
        return;
    }
    found_while_the_next_run_asks("SHUT");
}

#[test]
fn an_error_that_closes_the_port_while_the_next_run_asks() {
    if crate::common::ran_in_own_process() {
        return;
    }
    found_while_the_next_run_asks("BREAK");
}

fn found_while_the_next_run_asks(loss: &str) {
    let protocol = format!("PollPeriod = 1; ReplyTimeout = 100000; {READ}");
    with_protocol(&protocol, true, async |ioc| {
        let loss = poll_until(ioc, loss);
        ioc.driver(|port| line(port, "1\n"));
        shows(ioc, "1", OK, 1).await;
        asks(ioc);
        wait_until("the next run", || polls(ioc));
        drop(loss);
        shows(ioc, "1", LOST, 2).await;
    });
}

/// The next run's own request waits for the device by then.
#[test]
fn a_loss_found_while_the_next_run_writes() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "PollPeriod = 1; Terminator = LF; ReadTimeout = 100000;
        LockTimeout = 100000; WriteTimeout = 100000; p { out \"%s\"; in \"%s\"; }";
    with_protocol(protocol, true, async |ioc| {
        wait_until("the listening run", || polls(ioc));
        let loss = poll_until_the_loss(ioc);
        ioc.driver(|port| line(port, "1\n"));
        shows(ioc, "1", OK, 1).await;
        wait_until("the write", || ioc.report("REC", "active command=out "));
        drop(loss);
        closed(ioc);
        connect(ioc);
        wait_until("the next poll", || polls(ioc));
        assert_eq!(ioc.writes.lock().unwrap().last().unwrap(), b"1\n");
        pieces(ioc, "2\n".into());
        shows(ioc, "2", OK, 2).await;
    });
}

/// It is the write of a run that a change of SCAN ended meanwhile.
#[test]
fn a_loss_found_by_the_write_of_the_run_before() {
    if crate::common::ran_in_own_process() {
        return;
    }
    found_by_the_write_of_the_run_before("LOST");
}

#[test]
fn an_error_that_closes_the_port_in_the_write_of_the_run_before() {
    if crate::common::ran_in_own_process() {
        return;
    }
    found_by_the_write_of_the_run_before("BREAK");
}

fn found_by_the_write_of_the_run_before(output: &str) {
    let protocol = format!(
        "PollPeriod = 1; Terminator = LF; ReadTimeout = 100000;
        WriteTimeout = 100000; p {{ in \"%s\"; out \"{output}\"; }}"
    );
    with_protocol(&protocol, true, async |ioc| {
        wait_until("the run", || polls(ioc));
        let (loss, wait) = channel();
        *ioc.go.lock().unwrap() = Some(wait);
        ioc.driver(|port| line(port, "1\n"));
        wait_until("the write", || ioc.go.lock().unwrap().is_none());
        // the aborted run is processed once the record listens again
        ioc.while_held("REC", || {
            ioc.db_put("REC", "SCAN", "Passive");
            ioc.db_put("REC", "SCAN", "I/O Intr");
        });
        wait_until("the next run", || polls(ioc));
        ioc.until("N", "1").await;
        ioc.shut.store(true, Ordering::Relaxed);
        drop::<Sender<()>>(loss);
        shows(ioc, "1", LOST, 2).await;
        back(ioc, "2");
        shows(ioc, "2", OK, 3).await;
    });
}

/// The record listens no more: the run it had is aborted, which processes it.
fn asks(ioc: &Ioc) {
    wait_until("the run", || polls(ioc));
    ioc.db_put("REC", "SCAN", "Passive");
    wait_until("the request", || ioc.get("REC.PACT") == "1");
}

/// The device is back before the run that `waits` could be told.
async fn a_loss_that_is_over(ioc: &Ioc, waits: fn(&Ioc) -> bool) {
    let loss = poll_until_the_loss(ioc);
    let low = LowBand::all(1);
    ioc.while_held("REC", || {
        ioc.driver(|port| line(port, "1\n"));
        drop(loss);
        closed(ioc);
    });
    shows(ioc, "1", OK, 1).await;
    wait_until("the next run", || waits(ioc));
    connect(ioc);
    drop(low);
    // behind the run's timer
    drop(LowBand::all(1));
    assert!(waits(ioc));
    assert_eq!(ioc.get("N"), "1");
}

#[test]
fn a_reconnect_before_the_next_run_is_told() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(1, true, async |ioc| {
        a_loss_that_is_over(ioc, polls).await;
        // the run still polls
        pieces(ioc, "2\n".into());
        shows(ioc, "2", OK, 2).await;
    });
}

#[test]
fn a_reconnect_before_the_next_run_that_waits_for_an_event_is_told() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_protocol(EVENT, true, async |ioc| {
        wait_until("the event", || waits_for_the_event(ioc));
        ioc.driver(comes);
        wait_until("the read", || polls(ioc));
        a_loss_that_is_over(ioc, waits_for_the_event).await;
        ioc.driver(comes);
        wait_until("the next read", || polls(ioc));
        ioc.driver(|port| line(port, "2\n"));
        shows(ioc, "2", OK, 2).await;
    });
}

/// The one read a run has without polls finds nothing before the run is told.
#[test]
fn a_loss_behind_the_read_of_the_next_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(0, true, async |ioc| {
        let loss = the_next_read(ioc, "GONE");
        ioc.driver(|port| line(port, "1\n"));
        ioc.in_a_read();
        let low = LowBand::all(1);
        ioc.while_held("REC", || {
            ioc.driver(|port| line(port, "2\n"));
            drop(loss);
            read_is_over(ioc);
        });
        shows(ioc, "2", OK, 2).await;
        wait_until("the next run", || polls(ioc));
        ioc.driver(Ioc::port_idle);
        drop(low);
        shows(ioc, "2", LOST, 3).await;
    });
}

/// The device is heard again before the run that waits could be told.
#[test]
fn a_line_before_the_next_run_is_told() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(1, true, async |ioc| {
        let loss = poll_until(ioc, "GONE");
        let low = LowBand::all(1);
        ioc.while_held("REC", || {
            ioc.driver(|port| line(port, "1\n"));
            drop(loss);
            read_is_over(ioc);
        });
        shows(ioc, "1", OK, 1).await;
        wait_until("the next run", || polls(ioc));
        ioc.driver(|port| line(port, "2\n"));
        shows(ioc, "2", OK, 2).await;
        wait_until("the run behind it", || polls(ioc));
        drop(low);
        // behind the run's timer
        drop(LowBand::all(1));
        ioc.driver(|port| line(port, "3\n"));
        shows(ioc, "3", OK, 3).await;
    });
}

/// As where the port is gone and the device's own state says nothing of it.
#[test]
fn a_loss_the_connection_does_not_show() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(1, true, async |ioc| {
        let loss = poll_until(ioc, "GONE");
        ioc.while_held("REC", || {
            ioc.driver(|port| line(port, "1\n"));
            drop(loss);
            read_is_over(ioc);
        });
        shows(ioc, "1", LOST, 2).await;
        ioc.driver(|port| line(port, "2\n"));
        shows(ioc, "2", OK, 3).await;
    });
}

const EVENT: &str =
    "PollPeriod = 1; Terminator = LF; ReadTimeout = 100000; p { event(4); in \"%s\"; }";

fn comes(port: &PortHandle) {
    port.interrupts().notify(event(4));
}

/// A run that waits for an event first, and has it for its first line.
fn at_the_next_event(lose: impl AsyncFnOnce(&Ioc, Sender<()>)) {
    with_protocol(EVENT, true, async |ioc| {
        wait_until("the event", || waits_for_the_event(ioc));
        ioc.driver(comes);
        wait_until("the read", || polls(ioc));
        let loss = poll_until_the_loss(ioc);
        lose(ioc, loss).await;
        shows(ioc, "1", LOST, 2).await;
        connect(ioc);
        wait_until("the next event", || waits_for_the_event(ioc));
        ioc.driver(comes);
        wait_until("the next read", || polls(ioc));
        ioc.driver(|port| line(port, "2\n"));
        shows(ioc, "2", OK, 3).await;
    });
}

fn waits_for_the_event(ioc: &Ioc) -> bool {
    ioc.report("REC", "active command=event ")
}

#[test]
fn a_loss_found_while_the_next_run_waits_for_an_event() {
    if crate::common::ran_in_own_process() {
        return;
    }
    at_the_next_event(async |ioc, loss| {
        ioc.driver(|port| line(port, "1\n"));
        wait_until("the next run", || waits_for_the_event(ioc));
        drop(loss);
    });
}

#[test]
fn a_loss_before_the_next_run_waits_for_an_event() {
    if crate::common::ran_in_own_process() {
        return;
    }
    at_the_next_event(async |ioc, loss| {
        ioc.while_held("REC", || {
            ioc.driver(|port| line(port, "1\n"));
            drop(loss);
            closed(ioc);
        });
    });
}

/// The run is at its `disconnect` by then, and wants it: the loss is the answer,
/// and the only one.
#[test]
fn a_loss_found_at_a_disconnect() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "PollPeriod = 1; Terminator = LF; ReadTimeout = 100000;
        p { in \"%s\"; disconnect; wait 100000; }";
    with_protocol(protocol, true, async |ioc| {
        let loss = poll_until_the_loss(ioc);
        ioc.driver(|port| line(port, "1\n"));
        wait_until("the disconnect", || {
            ioc.report("REC", "active command=disconnect ")
        });
        drop(loss);
        closed(ioc);
        let waits = || ioc.report("REC", "active command=wait ");
        wait_until("the wait", waits);
        read_is_over(ioc);
        assert!(waits());
        assert_eq!(ioc.get("N"), "0");
    });
}

#[test]
fn a_loss_found_by_the_read_of_the_run_that_waits() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(1, true, async |ioc| {
        drop(poll_until_the_loss(ioc));
        shows(ioc, "", LOST, 1).await;
        back(ioc, "1");
        shows(ioc, "1", OK, 2).await;
    });
}

/// No read of the record finds the port closed: as in C, it waits for the next
/// connection as for a line.
fn a_loss_the_record_does_not_find(lose: impl FnOnce(&Ioc)) {
    with_ioc(100_000, true, async |ioc| {
        // each run's own read is behind it: the next one is `lose`'s
        wait_until("the first run's read", || {
            ioc.reads.load(Ordering::Relaxed) == 1
        });
        ioc.driver(|port| line(port, "1\n"));
        shows(ioc, "1", OK, 1).await;
        wait_until("the next run's", || ioc.reads.load(Ordering::Relaxed) == 2);
        lose(ioc);
        shows(ioc, "1", OK, 1).await;
        back(ioc, "2");
        shows(ioc, "2", OK, 2).await;
    });
}

#[test]
fn a_loss_no_read_finds() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_loss_the_record_does_not_find(|ioc| {
        ioc.driver(|port| submit(port, RequestOp::Disconnect));
    });
}

#[test]
fn a_loss_another_client_s_read_finds() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_loss_the_record_does_not_find(|ioc| {
        pieces(ioc, "SHUT".into());
        ioc.driver(|port| {
            let read = OctetReadOp::Read { buf_size: 16 };
            let _ = port.submit_octet_read_blocking(read, AsynUser::new(0));
        });
        closed(ioc);
    });
}

/// The event runs out behind all a scene does during its wait.
const TIMED: &str = "PollPeriod = 1; Terminator = LF; ReadTimeout = 100000;
    p { event(4) 10000; in \"%s\"; }";

/// The timer the loss set off early goes on for the event's own timeout.
#[test]
fn a_timed_event_behind_a_loss_that_is_over() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_protocol(TIMED, true, async |ioc| {
        wait_until("the event", || waits_for_the_event(ioc));
        ioc.driver(comes);
        wait_until("the read", || polls(ioc));
        a_loss_that_is_over(ioc, waits_for_the_event).await;
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC.STAT"), "10");
    });
}

/// The timer went off for the loss, and the device is back before the run is told.
#[test]
fn a_timed_event_told_behind_the_reconnect() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_protocol(TIMED, true, async |ioc| {
        wait_until("the event", || waits_for_the_event(ioc));
        ioc.driver(comes);
        wait_until("the read", || polls(ioc));
        let loss = poll_until_the_loss(ioc);
        let low = LowBand::all(1);
        ioc.while_held("REC", || {
            ioc.driver(|port| line(port, "1\n"));
            drop(loss);
            closed(ioc);
        });
        shows(ioc, "1", OK, 1).await;
        wait_until("the next run", || waits_for_the_event(ioc));
        ioc.while_held("REC", || {
            drop(low);
            // absence-window: the timer's worker waits for the record by then
            std::thread::sleep(std::time::Duration::from_millis(200));
            connect(ioc);
        });
        assert!(waits_for_the_event(ioc));
        assert_eq!(ioc.get("N"), "1");
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC.STAT"), "10");
    });
}
