//! Where only a timeout ends the input of an I/O Intr record, a piece that
//! comes later than ReadTimeout behind the one before it is a new message,
//! whatever the record did meanwhile. C joins them while its run waits for
//! something else. A line begun that a terminator or a length ends is given up
//! behind such a pause, the record held or not.

use std::cell::Cell;
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Sender, channel};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use asyn_rs::interpose::EomReason;
use asyn_rs::interrupt::{InterruptFilter, InterruptValue};
use asyn_rs::param::ParamValue;
use asyn_rs::port::QueuePriority;
use asyn_rs::port_handle::PortHandle;
use asyn_rs::request::RequestOp;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::background::callback_executor::set_parallel_threads;
use epics_base_rs::runtime::background::{CallbackBody, CallbackCell};
use epics_base_rs::runtime::task::{CallbackPriority, start_cell_background, test_block_on};
use epics_base_rs::types::EpicsValue;
use epics_libcom_rs::runtime::time::deadline_from_now;
use fact_budget::FACT_BUDGET;
use stream_rs::error::capture_process_stderr;

use super::a_driver_callback_waits_for_no_record::{
    Ioc, NO_EOS, in_the_cycle, ioc, octet, reconnect, wait_until,
};
use super::a_piece_of_many_lines::{RECORDS, piece};
use super::an_init_waits_for_the_next_poll::in_the_pause;
use super::an_owed_cycle_comes_first::LowBand;
use super::the_end_of_init_brings_io_intr_back::{WAITS, event, input, polls};
use super::the_port_is_looked_at_beside_the_record::busy;
use Step::*;

/// Only a pause of more than 100 ms ends an input.
const IN: &str = "ReadTimeout = 100; p { in '%d'; }";
/// The run waits for an event behind each.
const EVENT: &str = "ReadTimeout = 100; p { in '%d'; event(4); }";
/// The run is suspended at the put to a link field of each.
const PUT: &str = "ReadTimeout = 100; p { in '%(LINK.OUT)[^,],%d'; }";
const READ_TIMEOUT: Duration = Duration::from_millis(100);
const LINK: &str = r#"
record(ao, "T1") {}
record(ao, "T2") {}
record(ao, "LINK") { field(OUT, "T1") }
"#;
/// A kept input that has waited longer may be left out.
const OLD: Duration = Duration::from_secs(1);

#[derive(Clone, Copy)]
enum Step {
    Comes(&'static str),
    Ends(&'static str),
    Pause(u64),
    /// A pause until so long behind the scene's begin.
    Until(u64),
    /// A pause the port is asked at the end of `READ_TIMEOUT` in, or the scene
    /// is taken again.
    Silence(u64),
    /// These values and alarms are there: the record has read so far.
    Taken(&'static str, u32),
    Hold,
    /// The put to the link field waits.
    HoldLink,
    Release,
    /// The run is behind this input and waits for its event.
    Runs(&'static str),
    Event,
    Reconnect,
    /// So many MiB, and no end of a line.
    Flood(usize),
    /// All that came did within this time, or the scene is taken again.
    Within(u64),
}

/// `text` with the end of a message, as over GPIB.
fn ended(port: &PortHandle, text: &'static str) {
    port.interrupts().notify(InterruptValue {
        eom_reason: EomReason::END,
        ..octet(text)
    });
}

/// `steps` on a port whose lines end with `eos`, `None` for one that knows no
/// terminator, give `seen` and `alarms`, the last value `last`, and `behind`
/// them is one more value.
fn scene(
    protocol: &str,
    eos: Option<&'static str>,
    steps: &[Step],
    left: (&str, &str, u32),
    behind: &'static str,
) {
    one_by_one(protocol, eos, &[steps], left, behind);
}

/// Each of `scenes` gives the same.
fn one_by_one(
    protocol: &str,
    eos: Option<&'static str>,
    scenes: &[&[Step]],
    left: (&str, &str, u32),
    behind: &'static str,
) {
    test_block_on(async {
        let ioc = &started(&format!("PollPeriod = 100000; {protocol}"), eos).await;
        for steps in scenes {
            in_time(|| {
                let taken = taken(ioc, steps, left, behind);
                run_out(ioc);
                cleared(ioc);
                taken
            });
        }
    });
}

/// Runs `round` again until it was in time, which [`FACT_BUDGET`] is for; it
/// says itself what was late.
fn in_time(mut round: impl FnMut() -> Result<(), String>) {
    let deadline = deadline_from_now(FACT_BUDGET);
    while let Err(late) = round() {
        println!("again: {late}");
        assert!(Instant::now() < deadline, "never in time, the last: {late}");
    }
}

fn within(what: &str, time: Duration, limit: Duration) -> Result<(), String> {
    if time < limit {
        return Ok(());
    }
    Err(format!("{what} took {time:?}, the limit is {limit:?}"))
}

fn cleared(ioc: &Ioc) {
    for pv in ["REC", "JOIN", "SEEN", "AL"] {
        ioc.db_put(pv, "VAL", "0");
    }
}

/// What comes next is not read by the poll that begins the run.
fn first_poll_over(ioc: &Ioc) {
    wait_until("the I/O Intr run", || polls(ioc));
    ioc.driver(port_idle);
}

fn port_idle(port: &PortHandle) {
    let last = AsynUser::new(0).with_priority(QueuePriority::Low);
    // a port that knows no terminator answers as well
    drop(port.submit_blocking(RequestOp::GetInputEos, last));
}

async fn started(protocol: &str, eos: Option<&'static str>) -> Ioc {
    started_beside(protocol, eos, "").await
}

async fn started_beside(protocol: &str, eos: Option<&'static str>, others: &str) -> Ioc {
    NO_EOS.store(eos.is_none(), Ordering::Relaxed);
    let records = format!("{RECORDS}{LINK}{others}");
    let ioc = ioc(protocol, &records, true, |_| {}).await;
    first_poll_over(&ioc);
    if let Some(eos) = eos {
        let eos = RequestOp::SetInputEos { eos: eos.into() };
        ioc.port.submit_blocking(eos, AsynUser::new(0)).unwrap();
    }
    // from here on it calls back what it reads
    socket(&ioc, "PTIMEOUT");
    ioc
}

/// The last value of `seen` has come; each run has its event.
fn sees(ioc: &Ioc, seen: &str, alarms: u32) {
    let last = &seen[seen.len().saturating_sub(2)..];
    has_seen(ioc, last, alarms, |all| all.ends_with(last));
}

fn has_seen(ioc: &Ioc, what: &str, alarms: u32, met: impl Fn(&str) -> bool) {
    wait_until(what, || {
        if ioc.report("REC", WAITS) {
            ioc.driver(event);
        }
        met(&ioc.get("SEEN")) && ioc.get("AL") == alarms.to_string()
    });
}

fn value(behind: &'static str) -> &'static str {
    behind.trim_matches(['0', '\n']).trim_start_matches("T1,")
}

fn run_out(ioc: &Ioc) {
    wait_until("the end of the last run", || {
        if ioc.report("REC", WAITS) {
            ioc.driver(event);
        }
        polls(ioc)
    });
}

fn pause(ms: u64) {
    // not-a-wait: the device's own pause
    std::thread::sleep(Duration::from_millis(ms));
}

/// A pause that what comes behind it is not to be late for.
fn pause_at_most(time: Duration) {
    // not-a-wait: the device's own pause
    crate::common::sleep(time);
}

struct Due(Mutex<Sender<()>>);

impl CallbackBody for Due {
    fn run(&self) {
        let _ = self.0.lock().unwrap().send(());
    }
}

/// A silence of 300 ms the port was asked in.
fn silence(ioc: &Ioc) {
    pause(200);
    look_over(ioc, READ_TIMEOUT);
}

/// A look due within `time` is over: a timer due behind it has run, and the
/// port's queue is empty.
pub(super) fn look_over(ioc: &Ioc, time: Duration) {
    let (due, is_due) = channel();
    let timer = CallbackCell::new(Due(Mutex::new(due)));
    start_cell_background(CallbackPriority::High, time, &timer);
    is_due.recv_timeout(FACT_BUDGET).unwrap();
    ioc.driver(port_idle);
}

/// Sends `behind` until it is the record's value: nothing is left before it.
fn out_of_the_way(ioc: &Ioc, behind: &'static str) {
    let sent = Cell::new(None::<Instant>);
    wait_until("nothing left", || {
        // one that is still to be read is not sent twice
        if sent
            .get()
            .is_none_or(|sent| sent.elapsed() > Duration::from_secs(5))
        {
            // none can be seen behind a value below 0
            cleared(ioc);
            piece(ioc, behind);
            sent.set(Some(Instant::now()));
        }
        run_out(ioc);
        ioc.get("REC") == value(behind) && ioc.get("SEEN").ends_with(value(behind))
    });
}

/// What this machine was too slow for, of the times of the scene.
fn taken(
    ioc: &Ioc,
    steps: &[Step],
    (last, seen, alarms): (&str, &str, u32),
    behind: &'static str,
) -> Result<(), String> {
    let (begun, mut hold, mut in_time) = (Instant::now(), None, Ok(()));
    let (mut before, mut came): (Option<Instant>, Instant) = (None, begun);
    let held = |record| ioc.db.lock_for_put(record, "PROC", &EpicsValue::Char(1));
    for step in steps {
        if in_time.is_err() {
            break;
        }
        match *step {
            Comes(text) => {
                let at = Instant::now();
                if !text.is_empty() {
                    came = at;
                }
                piece(ioc, text);
                let took = before.map_or(Duration::ZERO, |before| before.elapsed());
                in_time = within("a piece", took, READ_TIMEOUT);
                before = Some(at);
                continue;
            }
            Ends(text) => ioc.driver(move |port| ended(port, text)),
            Pause(ms) => pause_at_most(Duration::from_millis(ms)),
            Until(ms) => pause_at_most(Duration::from_millis(ms).saturating_sub(begun.elapsed())),
            Silence(ms) => {
                pause(ms);
                let read = *ioc.read_at.lock().unwrap();
                let silent = read.saturating_duration_since(came);
                if silent < READ_TIMEOUT {
                    in_time = Err(format!("the last read is {silent:?} behind the piece"));
                }
            }
            Taken(seen, alarms) => {
                // it may have read on by now
                has_seen(ioc, seen, alarms, |all| all.starts_with(seen));
                run_out(ioc);
            }
            Hold => hold = Some(held("REC")),
            HoldLink => hold = Some(held("LINK")),
            Release => drop(hold.take()),
            Runs(text) => {
                piece(ioc, text);
                wait_until("the event's wait", || ioc.report("REC", WAITS));
            }
            Event => ioc.driver(event),
            Reconnect => ioc.driver(reconnect),
            Flood(times) => {
                came = Instant::now();
                ioc.driver(move |port| {
                    (0..times).for_each(|_| input(port, &"0".repeat(1 << 20)));
                });
                in_time = within("a flood", before.unwrap_or(came).elapsed(), READ_TIMEOUT);
            }
            Within(ms) => {
                in_time = within("what came", begun.elapsed(), Duration::from_millis(ms));
            }
        }
        before = None;
    }
    drop(hold);
    if in_time.is_err() {
        out_of_the_way(ioc, behind);
        return in_time;
    }
    sees(ioc, seen, alarms);
    let in_time = within("the scene", begun.elapsed(), OLD);
    let got = ["REC", "SEEN", "AL"].map(|pv| ioc.get(pv));
    run_out(ioc);
    pause(250);
    piece(ioc, behind);
    let all = format!("{seen}{}", value(behind));
    sees(ioc, &all, alarms);
    if in_time.is_ok() {
        assert_eq!(got, [last, seen, &alarms.to_string()]);
        assert_eq!(ioc.get("SEEN"), all);
        assert_eq!(ioc.get("AL"), alarms.to_string());
    }
    in_time
}

/// The timer can ask for the rest of `12` beside `34`, which is still to be
/// taken: `56` is no answer to that.
#[test]
fn a_third_while_the_rest_of_the_first_is_asked_for() {
    if crate::common::ran_in_own_process() {
        return;
    }
    set_parallel_threads(2, Some(CallbackPriority::Low));
    let steps = [
        Comes("12"),
        Pause(30),
        Hold,
        Comes("34"),
        Within(100),
        Silence(300),
        Comes("56"),
        Release,
    ];
    scene(IN, Some("\n"), &steps, ("56", "123456", 0), "77");
}

macro_rules! scenes {
    ($($name:ident: $protocol:expr, $eos:expr, $steps:expr => $seen:expr, $behind:expr;)*) => {$(
        #[test]
        fn $name() {
            if crate::common::ran_in_own_process() {
                return;
            }
            scene($protocol, $eos, &$steps, $seen, $behind);
        }
    )*};
}

scenes! {
    two_to_a_free_record: IN, Some("\n"),
        [Comes("12"), Taken("12", 0), Comes("34")] => ("34", "1234", 0), "77";
    two_to_a_held_record: IN, Some("\n"),
        [Hold, Comes("12"), Silence(300), Comes("34"), Release] => ("34", "1234", 0), "77";
    two_to_a_held_record_and_an_event: EVENT, Some("\n"),
        [Hold, Comes("12"), Silence(300), Comes("34"), Release] => ("34", "1234", 0), "77";
    two_to_a_run_that_waits: EVENT, Some("\n"),
        [Runs("9"), Comes("12"), Silence(300), Comes("34")] => ("34", "91234", 0), "77";
    three_to_a_held_record: IN, Some("\n"),
        [Hold, Comes("12"), Silence(150), Comes("34"), Silence(150), Comes("56"), Release]
        => ("56", "123456", 0), "77";
    three_to_a_run_that_waits: EVENT, Some("\n"),
        [Runs("9"), Comes("12"), Silence(150), Comes("34"), Silence(150), Comes("56")]
        => ("56", "9123456", 0), "77";
    two_from_a_port_that_knows_no_terminator: IN, None,
        [Hold, Comes("12"), Silence(300), Comes("34"), Release] => ("34", "1234", 0), "77";
    two_to_a_waiting_run_from_a_port_that_knows_no_terminator: EVENT, None,
        [Runs("9"), Comes("12"), Silence(300), Comes("34")] => ("34", "91234", 0), "77";
    just_above_the_time_held: IN, Some("\n"),
        [Hold, Comes("12"), Silence(150), Comes("34"), Release] => ("34", "1234", 0), "77";
    just_above_the_time_waiting: EVENT, Some("\n"),
        [Runs("9"), Comes("12"), Silence(150), Comes("34")] => ("34", "91234", 0), "77";
    just_below_the_time_held: "ReadTimeout = 200; p { in '%d'; }", Some("\n"),
        [Hold, Comes("12"), Pause(180), Comes("34"), Within(200), Release]
        => ("1234", "1234", 0), "77";
    just_below_the_time_waiting: "ReadTimeout = 200; p { in '%d'; event(4); }", Some("\n"),
        [Comes("12"), Pause(180), Comes("34"), Within(200)] => ("1234", "1234", 0), "77";
    a_message_in_two_pieces_held: IN, Some("\n"),
        [Hold, Comes("1"), Comes("2"), Silence(300), Comes("3"), Comes("4"), Release]
        => ("34", "1234", 0), "77";
    the_silence_is_behind_the_second_piece_held: IN, Some("\n"),
        [Hold, Comes("1"), Comes("2"), Silence(300), Release] => ("12", "12", 0), "77";
    the_time_ends_while_the_record_is_held: IN, Some("\n"),
        [Comes("12"), Hold, Silence(300), Comes("34"), Release] => ("34", "1234", 0), "77";
    the_time_of_a_line_begun_ends_with_more_kept: IN, Some("\n"),
        [Comes("12"), Pause(30), Hold, Comes("34"), Within(100), Silence(300), Comes("56"), Release]
        => ("56", "123456", 0), "77";
    the_second_is_the_first_to_find_the_record_free: IN, Some("\n"),
        [Hold, Comes("12"), Silence(300), Release, Comes("34")] => ("34", "1234", 0), "77";
    the_second_is_the_first_to_find_an_in: EVENT, Some("\n"),
        [Runs("9"), Comes("12"), Silence(300), Event, Comes("34")] => ("34", "91234", 0), "77";
    a_terminator_waiting: "InTerminator = LF; ReadTimeout = 100; p { in '%d'; event(4); }", Some(""),
        [Runs("9\n"), Comes("12"), Silence(300), Comes("34\n")] => ("1234", "2134", 0), "77\n";
    a_line_begun_while_the_run_waits:
        "InTerminator = LF; ReadTimeout = 400; p { in '%d'; event(4); }", Some(""),
        [Runs("9\n"), Comes("12"), Silence(450), Event, Taken("9", 0), Pause(50), Comes("34\n"),
        Within(800)]
        => ("1234", "2134", 0), "77\n";
    a_line_begun_and_nothing_while_the_run_waits:
        "InTerminator = LF; ReadTimeout = 400; p { in '%d'; event(4); }", Some(""),
        [Runs("9\n"), Comes("12"), Silence(450), Comes(""), Event, Taken("9", 0), Pause(50),
        Comes("34\n"), Within(800)]
        => ("1234", "2134", 0), "77\n";
    a_line_begun_while_the_record_is_held:
        "InTerminator = LF; ReadTimeout = 400; p { in '%d'; }", Some(""),
        [Hold, Comes("12\n3"), Silence(450), Release, Taken("12", 0), Pause(50), Comes("45\n"),
        Within(800)]
        => ("345", "1545", 0), "77\n";
    a_line_begun_behind_a_run_held: LINES, Some(""),
        [Hold, Comes("12\n"), Comes("3"), Silence(300), Comes("45\n"), Release]
        => ("45", "1245", 0), "77\n";
    a_line_begun_behind_a_run_held_and_released: LINES, Some(""),
        [Hold, Comes("12\n"), Comes("3"), Silence(300), Release, Comes("45\n")]
        => ("45", "1245", 0), "77\n";
    begun_as_the_run_ends: IN, Some("\n"),
        [Hold, Comes("9"), Silence(300), Comes("12"), Release, Taken("9", 0), Hold,
        Silence(300), Comes("34"), Release] => ("34", "91234", 0), "77";
    begun_as_the_run_ends_without_polls:
        "PollPeriod = 0; ReadTimeout = 100; p { in '%d'; }", Some("\n"),
        [Hold, Comes("9"), Silence(300), Comes("12"), Release, Taken("9", 0), Hold,
        Silence(300), Comes("34"), Release] => ("34", "91234", 0), "77";
    broken_off_and_begun_as_the_run_ends: LINES, Some(""),
        [Hold, Comes("9\n1"), Release, Taken("9", 0), Hold, Comes("2"), Within(90), Silence(300),
        Comes("34\n"), Release] => ("34", "934", 0), "77\n";
    begun_as_the_run_ends_and_nothing: LINES, Some(""),
        [Hold, Comes("9\n12"), Release, Taken("9", 0), Hold, Comes(""), Within(90), Silence(300),
        Comes("34\n"), Release] => ("1234", "2134", 0), "77\n";
    begun_as_the_run_ends_and_in_its_time:
        "InTerminator = LF; ReadTimeout = 400; p { in '%d'; }", Some(""),
        [Hold, Comes("9\n1"), Release, Taken("9", 0), Hold, Until(200), Comes("2"), Within(390),
        Until(450), Comes("34\n"), Within(600), Release] => ("1234", "2134", 0), "77\n";
    whole_lines_of_the_port_held: IN, Some("\n"),
        [Hold, Comes("12\n"), Silence(300), Comes("34\n"), Release] => ("34", "1234", 0), "77";
    an_empty_piece_between_held: IN, Some("\n"),
        [Hold, Comes("12"), Silence(300), Comes(""), Comes("34"), Release]
        => ("34", "1234", 0), "77";
    an_empty_piece_in_the_pause_held: IN, Some("\n"),
        [Hold, Comes("12"), Pause(60), Comes(""), Pause(60), Comes("34"), Release,
        Within(150)]
        => ("1234", "1234", 0), "77";
    an_empty_piece_goes_on_with_a_line: "ReadTimeout = 300; p { in '%d'; }", Some("\n"),
        [Comes("12"), Pause(200), Comes(""), Pause(200), Comes("34"), Within(480)]
        => ("1234", "1234", 0), "77";
    an_empty_piece_goes_on_with_a_line_held: "ReadTimeout = 300; p { in '%d'; }", Some("\n"),
        [Hold, Comes("12"), Pause(200), Comes(""), Pause(200), Comes("34"), Within(480), Release]
        => ("1234", "1234", 0), "77";
    an_empty_piece_behind_a_line_begun_held: IN, Some("\n"),
        [Comes("12"), Hold, Comes(""), Silence(300), Release] => ("12", "12", 0), "77";
    a_new_connection_behind_a_line_begun_held: IN, Some("\n"),
        [Comes("12"), Hold, Reconnect, Silence(300), Release] => ("12", "12", 0), "77";
    an_end_alone_held: IN, Some("\n"),
        [Hold, Comes("12"), Silence(300), Ends(""), Comes("34"), Release]
        => ("34", "1234", 0), "77";
    more_than_is_kept_behind_the_first_waiting: EVENT, Some("\n"),
        [Runs("9"), Comes("12"), Silence(150), Flood(2), Silence(150), Comes("34")]
        => ("0", "9120000", 1), "77";
    a_cut_line_ends_with_the_silence: IN, Some("\n"),
        [Hold, Comes("12"), Flood(2), Release, Taken("", 1), Silence(150),
        Comes("34")]
        => ("34", "34", 1), "77";
    an_empty_piece_behind_a_cut_line: IN, Some("\n"),
        [Hold, Comes("12"), Flood(2), Release, Taken("", 1), Silence(150), Comes(""),
        Comes("34")]
        => ("34", "34", 1), "77";
    an_end_behind_a_cut_line: IN, Some("\n"),
        [Hold, Comes("12"), Flood(2), Release, Taken("", 1), Silence(150), Ends(""),
        Comes("34")]
        => ("34", "34", 1), "77";
    an_end_in_a_cut_line: IN, Some("\n"),
        [Hold, Comes("12"), Flood(2), Release, Taken("", 1), Ends(""), Comes("34")]
        => ("34", "34", 1), "77";
    more_than_is_kept_behind_the_first_held: IN, Some("\n"),
        [Hold, Comes("12"), Silence(150), Flood(2), Silence(150), Comes("34"), Release]
        => ("12", "1212", 1), "77";
    no_time_held: "ReadTimeout = 0; p { in '%d'; }", Some("\n"),
        [Hold, Comes("12"), Pause(150), Comes("34"), Release] => ("34", "1234", 0), "77";
    a_new_connection_behind_the_pause_held: IN, Some("\n"),
        [Hold, Comes("12"), Silence(300), Reconnect, Comes("34"), Release]
        => ("34", "1234", 0), "77";
    each_with_a_put_to_a_link_held: PUT, Some("\n"),
        [Hold, Comes("T2,12"), Silence(150), Comes("T1,34"), Silence(150), Comes("T2,56"), Release]
        => ("56", "123456", 0), "T1,77";
    a_put_to_a_link_with_the_next_in_two_pieces: PUT, Some("\n"),
        [Hold, Comes("T2,12"), Silence(300), Comes("T1,"), Comes("34"), Release]
        => ("34", "1234", 0), "T1,77";
    while_a_put_to_a_link_waits: PUT, Some("\n"),
        [HoldLink, Comes("T2,12"), Silence(300), Comes("T1,34"), Silence(150), Comes("T2,56"), Release]
        => ("56", "123456", 0), "T1,77";
    a_new_connection_in_the_message_held: IN, Some("\n"),
        [Hold, Comes("12"), Reconnect, Comes("34"), Release] => ("34", "1234", 0), "77";
}

const LINES: &str = "InTerminator = LF; ReadTimeout = 100; p { in '%d'; }";
const LENGTH: &str = "MaxInput = 4; ReadTimeout = 100; p { in '%d'; }";

/// What a held record is left with by `steps`, a free one is as well: the
/// value, the alarms and the passes, which `SEEN` joins behind the first.
macro_rules! held_as_free {
    ($($name:ident: $protocol:expr, $eos:expr, $steps:expr => $seen:expr, $behind:expr;)*) => {$(
        #[test]
        fn $name() {
            if crate::common::ran_in_own_process() {
                return;
            }
            let is_free = |step: &Step| !matches!(step, Hold | Release);
            let free: Vec<Step> = $steps.into_iter().filter(is_free).collect();
            one_by_one($protocol, $eos, &[&free, &$steps], $seen, $behind);
        }
    )*};
}

held_as_free! {
    a_line_broken_off: LINES, Some(""),
        [Comes("9\n"), Taken("9", 0), Hold, Comes("12"), Silence(300), Comes("34\n"), Release]
        => ("34", "934", 0), "77\n";
    a_length_not_reached: LENGTH, Some("\n"),
        [Comes("0009"), Taken("9", 0), Hold, Comes("12"), Silence(300), Comes("34"), Release]
        => ("9", "9", 0), "0077";
    a_line_with_a_short_pause: LINES, Some(""),
        [Hold, Comes("12"), Pause(50), Comes("34\n"), Within(100), Release]
        => ("1234", "1234", 0), "77\n";
    whole_lines: LINES, Some(""),
        [Hold, Comes("12\n"), Silence(300), Comes("34\n"), Release] => ("34", "1234", 0), "77\n";
}

fn socket(ioc: &Ioc, data: impl Into<Vec<u8>>) {
    let data = data.into();
    ioc.driver(|port| {
        let write = RequestOp::OctetWrite { data };
        port.submit_blocking(write, AsynUser::new(0)).unwrap();
    });
}

/// Only the record's own polls read, and two messages between two reads are
/// one: the port is read while the record is held, which has `taken` the first.
/// A read is over so many ms `behind` the call back of its bytes.
fn polled(eos: Option<&'static str>, taken: bool, behind: u64) {
    test_block_on(async {
        let protocol = "PollPeriod = 20; ReadTimeout = 200; p { in '%d'; }";
        let ioc = &started(protocol, eos).await;
        let interrupts = ioc.port.interrupts();
        let _behind = interrupts.register_sync_callback(InterruptFilter::default(), move |_| {
            pause_at_most(Duration::from_millis(behind))
        });
        let read_at = || *ioc.read_at.lock().unwrap();
        // the read that brings `12`, and how long it took
        let comes = || {
            socket(ioc, b"<12");
            wait_until("the port's read", || ioc.reads.load(Ordering::Relaxed) > 0);
            let at = read_at();
            ioc.driver(port_idle);
            (at, at.elapsed())
        };
        // whether the port was asked behind the silence
        let silent = |(at, took): (Instant, Duration)| {
            pause(400);
            within("the read", took, Duration::from_millis(behind + 20))?;
            let next = read_at().duration_since(at);
            if next < Duration::from_millis(behind + 200) {
                return Err(format!("the last read is {next:?} behind the one before"));
            }
            Ok(())
        };
        in_time(|| {
            let begun = Instant::now();
            let came = taken.then(comes);
            if taken {
                drop(LowBand::all(1));
            }
            let mut asked = Ok(());
            ioc.while_held("REC", || {
                asked = silent(came.unwrap_or_else(comes));
                socket(ioc, b"<34");
            });
            wait_until("the first", || ioc.get("SEEN") != "0");
            let in_time = asked.and_then(|()| within("the scene", begun.elapsed(), OLD));
            wait_until("34", || ioc.get("SEEN").ends_with("34"));
            let got = ["REC", "SEEN", "AL"].map(|pv| ioc.get(pv));
            if in_time.is_ok() {
                assert_eq!(got, ["34", "1234", "0"]);
            }
            run_out(ioc);
            cleared(ioc);
            in_time
        });
    });
}

macro_rules! polls_of_a_held_record {
    ($($name:ident: $eos:expr, $taken:expr, $behind:expr;)*) => {$(
        #[test]
        fn $name() {
            if crate::common::ran_in_own_process() {
                return;
            }
            polled($eos, $taken, $behind);
        }
    )*};
}

polls_of_a_held_record! {
    two_polled_in_one_hold: None, false, 0;
    two_polled_in_one_hold_with_a_terminator_not_sent: Some("\n"), false, 0;
    a_second_polled_in_a_hold: None, true, 0;
    a_second_polled_in_a_hold_with_a_terminator_not_sent: Some("\n"), true, 0;
    // the first look comes before the end of the silence
    two_polled_in_one_hold_by_long_reads: Some("\n"), false, 50;
    a_second_polled_in_a_hold_by_long_reads: Some("\n"), true, 50;
}

/// The same as `RECORDS` for `B`, which reads by protocol `b`.
const SECOND: &str = r#"
record(longin, "B") { field(DTYP, "stream") field(INP, "@p.proto b DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "BJOIN") }
record(calc, "BJOIN") { field(INPA, "B") field(CALC, "VAL*100+A") field(FLNK, "BSEEN") }
record(int64in, "BSEEN") { field(INP, "BJOIN") }
"#;

/// Who has the pieces from the port.
#[derive(Clone, Copy, PartialEq)]
enum From {
    /// The poll of `REC`.
    ItsPoll,
    /// That of `B`, which hears `REC`'s and has it hear its own.
    TheOthersPoll,
    /// Nobody asks: the driver calls back.
    Driver,
}

/// The pause between the halves of `1234`.
#[derive(Clone, Copy, PartialEq)]
enum Between {
    Below,
    /// The time of the read ends as the second comes.
    Edge,
    Above,
}

/// One message, or two for `Above`, is what each record has of `12`, a pause
/// and `34`, and either at the `Edge`, where C's timer and its poll race: with
/// a `second` record on the port or alone, and with `REC` `held`
/// while they come or free.
fn halves(from: From, second: bool, held: bool, between: Between) {
    test_block_on(async {
        // a slow machine keeps to 50 ms of 1000 and not to 50 of 100
        let (read_timeout, poll_period) = match between {
            Between::Below => (1000, 1200),
            _ => (200, 400),
        };
        let polls_at = |own| if own { poll_period } else { 100000 };
        let protocol = format!(
            "ReadTimeout = {read_timeout}; \
             p {{ PollPeriod = {}; in '%d'; }} b {{ PollPeriod = {}; in '%d'; }}",
            polls_at(from == From::ItsPoll),
            polls_at(from == From::TheOthersPoll),
        );
        let ioc = &started_beside(&protocol, None, if second { SECOND } else { "" }).await;
        let come = || {
            if from != From::Driver {
                socket(
                    ioc,
                    match between {
                        Between::Below => "P12|AFTER50 34",
                        // a held record's port is only looked at, with no wait
                        Between::Edge if held => "P12|AFTER200 34",
                        Between::Edge => "P12|EDGE34",
                        Between::Above => "P12|AFTER1200 34",
                    },
                );
            } else {
                let begun = Instant::now();
                piece(ioc, "12");
                pause(if between == Between::Above { 1200 } else { 50 });
                piece(ioc, "34");
                if between == Between::Below {
                    in_the_pause(begun, Duration::from_millis(read_timeout));
                }
            }
            // long enough for all that is done for a held record
            pause(if held {
                read_timeout + poll_period + 1200
            } else {
                0
            });
        };
        if held {
            ioc.while_held("REC", come);
        } else {
            come();
        }
        let last = match between {
            Between::Below => &["1234"][..],
            Between::Edge => &["1234", "34"],
            Between::Above => &["34"],
        };
        for pvs in [["REC", "SEEN"], ["B", "BSEEN"]]
            .iter()
            .take(1 + usize::from(second))
        {
            wait_until("the second half", || ioc.get(pvs[1]).ends_with("34"));
            assert_eq!(ioc.get(pvs[1]), "1234", "{}", pvs[1]);
            let value = ioc.get(pvs[0]);
            assert!(last.contains(&value.as_str()), "{}: {value}", pvs[0]);
        }
    });
}

macro_rules! halves {
    ($($name:ident: $from:ident, $second:expr, $held:expr, $between:ident;)*) => {$(
        #[test]
        fn $name() {
            if !crate::common::ran_in_own_process() {
                halves(From::$from, $second, $held, Between::$between);
            }
        }
    )*};
}

halves! {
    halves_polled_by_a_free_one: ItsPoll, false, false, Below;
    halves_polled_by_a_held_one: ItsPoll, false, true, Below;
    halves_polled_by_a_free_one_of_two: ItsPoll, true, false, Below;
    halves_polled_by_the_held_one_of_two: ItsPoll, true, true, Below;
    halves_polled_beside_a_held_one: TheOthersPoll, true, true, Below;
    halves_called_back_to_a_free_one: Driver, false, false, Below;
    halves_called_back_to_a_held_one: Driver, false, true, Below;
    halves_called_back_to_two: Driver, true, false, Below;
    halves_called_back_to_two_one_held: Driver, true, true, Below;
    halves_at_the_edge_of_a_free_one: ItsPoll, false, false, Edge;
    halves_at_the_edge_of_a_held_one: ItsPoll, false, true, Edge;
    halves_at_the_edge_of_a_free_one_of_two: ItsPoll, true, false, Edge;
    halves_at_the_edge_of_the_held_one_of_two: ItsPoll, true, true, Edge;
    halves_at_the_edge_beside_a_held_one: TheOthersPoll, true, true, Edge;
    apart_polled_by_a_free_one: ItsPoll, false, false, Above;
    apart_polled_by_a_held_one: ItsPoll, false, true, Above;
    apart_polled_by_a_free_one_of_two: ItsPoll, true, false, Above;
    apart_polled_by_the_held_one_of_two: ItsPoll, true, true, Above;
    apart_polled_beside_a_held_one: TheOthersPoll, true, true, Above;
    apart_called_back_to_a_free_one: Driver, false, false, Above;
    apart_called_back_to_a_held_one: Driver, false, true, Above;
    apart_called_back_to_two: Driver, true, false, Above;
    apart_called_back_to_two_one_held: Driver, true, true, Above;
}

/// `ms` have gone since `begun`.
fn until(begun: Instant, ms: u64) {
    pause_at_most(Duration::from_millis(ms).saturating_sub(begun.elapsed()));
}

/// `34` comes while the port is another's, from before it can be asked whether
/// the device is silent until after that: nobody has seen a silence, however
/// long the pause was. The poll of a free record has the port until it has.
fn beside_another(from: From, second: bool, held: bool, between: Between) {
    test_block_on(async {
        let polls_at = |own| if own { 1200 } else { 100000 };
        let protocol = format!(
            "ReadTimeout = 1000; \
             p {{ PollPeriod = {}; in '%d'; }} b {{ PollPeriod = 100000; in '%d'; }}",
            polls_at(from == From::ItsPoll),
        );
        let ioc = &started_beside(&protocol, None, if second { SECOND } else { "" }).await;
        let comes = if between == Between::Below { 500 } else { 1200 };
        let come = || {
            let begun = if from == From::Driver {
                let begun = Instant::now();
                piece(ioc, "12");
                begun
            } else {
                socket(ioc, format!("P12|AFTER{comes} 34"));
                wait_until("the poll", || ioc.left.load(Ordering::Relaxed) == 1);
                *ioc.read_at.lock().unwrap()
            };
            let (go, goes) = channel();
            *ioc.go.lock().unwrap() = Some(goes);
            let port = ioc.port.clone();
            let write = std::thread::spawn(move || port.write_int32_blocking(0, 0, 3));
            wait_until("the other's write", || ioc.go.lock().unwrap().is_none());
            in_the_pause(begun, Duration::from_millis(1000));
            until(begun, comes);
            if from == From::Driver {
                piece(ioc, "34");
            }
            until(begun, 1400);
            drop(go);
            write.join().unwrap().unwrap();
            // the look waits as long again for the port
            in_the_pause(begun, Duration::from_millis(2000));
            // the port is asked before the record is free
            pause(if held { 300 } else { 0 });
        };
        if held {
            ioc.while_held("REC", come);
        } else {
            come();
        }
        for pvs in [["REC", "SEEN"], ["B", "BSEEN"]]
            .iter()
            .take(1 + usize::from(second))
        {
            wait_until("the second half", || ioc.get(pvs[1]).ends_with("34"));
            assert_eq!(pvs.map(|pv| ioc.get(pv)), ["1234", "1234"], "{}", pvs[0]);
        }
    });
}

/// The record's poll stands in the queue of the port as the driver calls `12`
/// back, and `34` is unread when the time of the line is over.
#[test]
fn halves_while_the_poll_waits_for_the_port() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "ReadTimeout = 1000; p { PollPeriod = 300; in '%d'; }";
        let ioc = &started(protocol, None).await;
        socket(ioc, "PAT600 34");
        let (go, goes) = channel();
        *ioc.go.lock().unwrap() = Some(goes);
        let port = ioc.port.clone();
        let write = std::thread::spawn(move || port.write_int32_blocking(0, 0, 3));
        pause(400);
        piece(ioc, "12");
        pause(1300);
        drop(go);
        write.join().unwrap().unwrap();
        wait_until("the second half", || ioc.get("SEEN").ends_with("34"));
        assert_eq!(["REC", "SEEN"].map(|pv| ioc.get(pv)), ["1234", "1234"]);
    });
}

macro_rules! beside_another {
    ($($name:ident: $from:ident, $second:expr, $held:expr, $between:ident;)*) => {$(
        #[test]
        fn $name() {
            if !crate::common::ran_in_own_process() {
                beside_another(From::$from, $second, $held, Between::$between);
            }
        }
    )*};
}

beside_another! {
    halves_polled_by_a_free_one_beside_another: ItsPoll, false, false, Below;
    halves_polled_by_a_held_one_beside_another: ItsPoll, false, true, Below;
    halves_polled_by_a_free_one_of_two_beside_another: ItsPoll, true, false, Below;
    halves_polled_by_the_held_one_of_two_beside_another: ItsPoll, true, true, Below;
    halves_called_back_to_a_free_one_beside_another: Driver, false, false, Below;
    halves_called_back_to_a_held_one_beside_another: Driver, false, true, Below;
    halves_called_back_to_two_beside_another: Driver, true, false, Below;
    halves_called_back_to_two_one_held_beside_another: Driver, true, true, Below;
    unseen_polled_by_a_held_one: ItsPoll, false, true, Above;
    unseen_polled_by_the_held_one_of_two: ItsPoll, true, true, Above;
    unseen_called_back_to_a_free_one: Driver, false, false, Above;
    unseen_called_back_to_a_held_one: Driver, false, true, Above;
    unseen_called_back_to_two_one_held: Driver, true, true, Above;
}

/// `PARTED` has a digit behind which `n` others are for each message `1n2n`
/// of which `1n` ended a value: how often. `HALVES` counts the halves.
const HALVES: &str = r#"
record(ai, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "PARTED") }
record(calc, "PARTED") { field(INPA, "REC") field(FLNK, "HALVES")
    field(CALC, "VAL+(FLOOR(A/10)-10*FLOOR(A/100)=1?10**(A-10*FLOOR(A/10)):0)") }
record(calc, "HALVES") { field(INPA, "REC") field(CALC, "VAL+(FLOOR(LOG(A))+1)/2") }
"#;
const HALVES_OF_B: &str = r#"
record(ai, "B") { field(DTYP, "stream") field(INP, "@p.proto b DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "BPARTED") }
record(calc, "BPARTED") { field(INPA, "B") field(FLNK, "BHALVES")
    field(CALC, "VAL+(FLOOR(A/10)-10*FLOOR(A/100)=1?10**(A-10*FLOOR(A/10)):0)") }
record(calc, "BHALVES") { field(INPA, "B") field(CALC, "VAL+(FLOOR(LOG(A))+1)/2") }
"#;
const MESSAGES: u64 = 8;

/// `from..to` out of `seed`, the next time another (Marsaglia's xorshift).
fn dice(seed: &Mutex<u64>, from: u64, to: u64) -> u64 {
    let mut seed = seed.lock().unwrap();
    *seed ^= *seed << 13;
    *seed ^= *seed >> 7;
    *seed ^= *seed << 17;
    from + *seed % (to - from)
}

/// Messages of two halves, less than ReadTimeout between these on the wire:
/// whenever the port is read, by whom, and whatever the records do, none is
/// two values. One whose second half was with the records ReadTimeout after the
/// first was read, as this machine was late, comes again in the next round.
fn at_random(from: From, second: bool, held: bool, seed: u64) {
    const TIMEOUT: u64 = 300;
    // A line that waits for a second is skipped, and one may wait for its end
    // before the hold.
    const MAY_BE_HELD: Duration = Duration::from_millis(1000 - TIMEOUT);
    test_block_on(async {
        println!("seed {seed}");
        let seed = &Mutex::new(seed);
        let polls_at = |own| {
            let period = dice(seed, 50, 2 * TIMEOUT);
            if own { period } else { 100000 }
        };
        let protocol = format!(
            "ReadTimeout = {TIMEOUT}; \
             p {{ PollPeriod = {}; in '%f'; }} b {{ PollPeriod = {}; in '%f'; }}",
            polls_at(from != From::Driver),
            polls_at(from == From::TheOthersPoll),
        );
        println!("{protocol}");
        let records = [HALVES, if second { HALVES_OF_B } else { "" }].concat();
        NO_EOS.store(true, Ordering::Relaxed);
        let ioc = &ioc(&protocol, &records, true, |_| {}).await;
        first_poll_over(ioc);
        // a driver's halves go by this machine's steps, not by the device's clock
        let most = TIMEOUT - if from == From::Driver { 50 } else { 0 };
        // the times before a message and between its halves
        let mut messages: Vec<(u64, [u64; 2])> = (1..=MESSAGES)
            .map(|n| {
                let before = dice(seed, TIMEOUT, 3 * TIMEOUT);
                (n, [before, dice(seed, 1, most)])
            })
            .collect();
        let [parted, halves] = [["PARTED", "BPARTED"], ["HALVES", "BHALVES"]];
        let [parted, halves] = [&parted, &halves].map(|sums| &sums[..1 + second as usize]);
        let sum_of = |sum: &str| ioc.db.get_pv(sum).unwrap().to_f64().unwrap();
        let late = Arc::new(Mutex::new(BTreeMap::new()));
        let interrupts = ioc.port.interrupts();
        let _hears = interrupts.register_sync_callback(InterruptFilter::default(), {
            let (gave, late) = (ioc.gave.clone(), late.clone());
            let (read_time, longest_hold) = (ioc.read_time.clone(), ioc.longest_hold.clone());
            let firsts = Mutex::new(BTreeMap::new());
            move |input| {
                let ParamValue::Octet(input) = &input.value else {
                    return;
                };
                let mut firsts = firsts.lock().unwrap();
                for half in input.chunks(2) {
                    let n = u64::from(half[1] - b'0');
                    if half[0] == b'1' {
                        firsts.insert(n, *gave.lock().unwrap());
                        *longest_hold.lock().unwrap() = Duration::ZERO;
                        continue;
                    }
                    let waits = from == From::Driver || !read_time.lock().unwrap().is_zero();
                    // only a port held so long lets a line end without a look at it
                    let time = if waits {
                        firsts[&n].elapsed()
                    } else {
                        *longest_hold.lock().unwrap()
                    };
                    let limit = Duration::from_millis(TIMEOUT);
                    if let Err(why) = within("both halves", time, limit) {
                        late.lock().unwrap().insert(n, why);
                    }
                }
            }
        });
        in_time(|| {
            for sum in [parted, halves].concat() {
                ioc.db_put(sum, "VAL", "0");
            }
            let begun = Instant::now();
            let mut comes = 50;
            let wire: Vec<String> = messages
                .iter()
                .flat_map(|(n, times)| [(1, times[0], n), (2, times[1], n)])
                .map(|(half, time, n)| {
                    comes += time;
                    format!("AT{comes} {half}{n}")
                })
                .collect();
            let over = || begun.elapsed() > Duration::from_millis(comes + 2 * TIMEOUT);
            let held_too_long = AtomicBool::new(false);
            std::thread::scope(|threads| {
                threads.spawn(|| {
                    while held && !over() {
                        ioc.while_held("REC", || {
                            let held = Instant::now();
                            pause_at_most(Duration::from_millis(dice(seed, 1, 2 * TIMEOUT)));
                            let too_long = held.elapsed() >= MAY_BE_HELD;
                            held_too_long.fetch_or(too_long, Ordering::Relaxed);
                        });
                        pause(dice(seed, 1, TIMEOUT));
                    }
                });
                threads.spawn(|| {
                    while !over() {
                        pause(dice(seed, 1, TIMEOUT));
                        let (go, goes) = channel();
                        *ioc.go.lock().unwrap() = Some(goes);
                        let port = ioc.port.clone();
                        let write = std::thread::spawn(move || port.write_int32_blocking(0, 0, 3));
                        pause_at_most(Duration::from_millis(dice(seed, 1, TIMEOUT / 3)));
                        drop(go);
                        write.join().unwrap().unwrap();
                    }
                });
                if from != From::Driver {
                    socket(ioc, format!("P{}", wire.join("|")));
                    return;
                }
                pause(50);
                for (n, [before, between]) in &messages {
                    let half = |half: String| {
                        let gave = ioc.gave.clone();
                        ioc.driver(move |port| {
                            *gave.lock().unwrap() = Instant::now();
                            input(port, &half);
                        });
                    };
                    pause_at_most(Duration::from_millis(*before));
                    let first = Instant::now();
                    half(format!("1{n}"));
                    let between = Duration::from_millis(*between);
                    pause_at_most(between.saturating_sub(first.elapsed()));
                    half(format!("2{n}"));
                }
            });
            let came = 2.0 * messages.len() as f64;
            let last = 20.0 + messages.last().unwrap().0 as f64;
            wait_until("all halves", || {
                let at_the_last = sum_of("REC") % 100.0 == last;
                let all = sum_of("HALVES") == came;
                if held_too_long.load(Ordering::Relaxed) && at_the_last && !all {
                    ioc.has_skipped("a half");
                }
                all
            });
            if second {
                wait_until("all halves of B", || sum_of("BHALVES") == came);
            }
            // the records hear a half before `_hears` does
            ioc.driver(port_idle);
            let late = std::mem::take(&mut *late.lock().unwrap());
            for sum in parted {
                let parted = sum_of(sum) as u64;
                for (n, _) in messages.iter().filter(|(n, _)| !late.contains_key(n)) {
                    let times = parted / 10u64.pow(*n as u32) % 10;
                    assert_eq!(times, 0, "{sum}: message {n} of {parted}");
                }
            }
            messages.retain(|(n, _)| late.contains_key(n));
            if late.is_empty() {
                return Ok(());
            }
            Err(format!("by message: {late:?}"))
        });
    });
}

macro_rules! at_random {
    ($($name:ident: $from:ident, $second:expr, $held:expr, $seed:expr;)*) => {$(
        #[test]
        fn $name() {
            if !crate::common::ran_in_own_process() {
                let seed = std::env::var("SEED").map_or($seed, |seed| seed.parse().unwrap());
                at_random(From::$from, $second, $held, seed);
            }
        }
    )*};
}

at_random! {
    at_random_polled_by_a_free_one: ItsPoll, false, false, 1;
    at_random_polled_by_a_held_one: ItsPoll, false, true, 2;
    at_random_polled_by_a_free_one_of_two: ItsPoll, true, false, 3;
    at_random_polled_by_two: TheOthersPoll, true, false, 4;
    at_random_polled_by_the_held_one_of_two: ItsPoll, true, true, 5;
    at_random_polled_by_two_one_held: TheOthersPoll, true, true, 6;
    at_random_called_back_to_a_free_one: Driver, false, false, 7;
    at_random_called_back_to_a_held_one: Driver, false, true, 8;
    at_random_called_back_to_two: Driver, true, false, 9;
    at_random_called_back_to_two_one_held: Driver, true, true, 10;
}

/// The rest of a line cut by a loss comes in time and is read late, as the port
/// is another's until then: it is no message of its own.
fn the_rest_of_a_cut_line(rest: &'static str, alarms: u32) {
    test_block_on(async {
        let protocol = "PollPeriod = 100; ReadTimeout = 1000; p { in '%d'; }";
        let ioc = &started(protocol, Some("\n")).await;
        let (go, goes) = channel();
        let mut write = None;
        ioc.while_held("REC", || {
            let begun = Instant::now();
            socket(ioc, rest);
            piece(ioc, "12");
            ioc.driver(|port| (0..2).for_each(|_| input(port, &"0".repeat(1 << 20))));
            *ioc.go.lock().unwrap() = Some(goes);
            let port = ioc.port.clone();
            write = Some(std::thread::spawn(move || {
                port.write_int32_blocking(0, 0, 3)
            }));
            wait_until("another at the port", || ioc.go.lock().unwrap().is_none());
            in_the_pause(begun, Duration::from_millis(600));
        });
        sees(ioc, "", 1);
        pause(1500);
        drop(go);
        write.unwrap().join().unwrap().unwrap();
        wait_until("the late read", || ioc.left.load(Ordering::Relaxed) == 0);
        pause(1500);
        piece(ioc, "77");
        sees(ioc, "77", alarms);
        assert_eq!(ioc.get("SEEN"), "77");
    });
}

#[test]
fn the_rest_of_a_cut_line_read_late() {
    if !crate::common::ran_in_own_process() {
        the_rest_of_a_cut_line("PAT600 34", 1);
    }
}

#[test]
fn the_rest_of_a_cut_line_read_late_behind_a_fault() {
    if !crate::common::ran_in_own_process() {
        the_rest_of_a_cut_line("PAT600 FAULT|34", 2);
    }
}

/// The record's own processing takes long: two messages come in it.
#[test]
fn two_while_the_record_processes_the_one_before() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let slow = r#"
record(calc, "AL") { field(FLNK, "SLOW") }
record(sub, "SLOW") { field(SNAM, "driver") }
"#;
        let ioc = &started_beside(IN, None, slow).await;
        in_time(|| {
            cleared(ioc);
            in_the_cycle(|port| {
                input(port, "34");
                pause(300);
                input(port, "56");
            });
            let begun = Instant::now();
            piece(ioc, "12");
            sees(ioc, "123456", 0);
            let in_time = within("the cycle", begun.elapsed(), OLD);
            assert!(in_time.is_err() || ioc.get("SEEN") == "123456");
            in_time
        });
    });
}

/// The poll that finds nothing has no time, and says nothing of the silence
/// behind what the driver has called back with.
#[test]
fn a_half_called_back_and_the_other_polled() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = &started("PollPeriod = 20; ReadTimeout = 1000; p { in '%d'; }", None).await;
        ioc.while_held("REC", || {
            let begun = Instant::now();
            piece(ioc, "12");
            pause(60);
            socket(ioc, b"P34");
            in_the_pause(begun, Duration::from_millis(1000));
            pause(1300);
        });
        ioc.until("SEEN", "1234").await;
        assert_eq!(ioc.get("REC"), "1234");
    });
}

/// The rest came in time. No other client reads it: the timer of the read asks
/// for it, and finds the record held or free.
fn a_rest_asked_for(held: bool) {
    test_block_on(async {
        let protocol = "PollPeriod = 100000; ReadTimeout = 300; p { in '%d'; }";
        let ioc = &started(protocol, None).await;
        let reads = || ioc.reads.load(Ordering::Relaxed);
        in_time(|| {
            cleared(ioc);
            first_poll_over(ioc);
            socket(ioc, "P34");
            ioc.reads.store(0, Ordering::Relaxed);
            piece(ioc, "12");
            // the record has taken it
            drop(LowBand::all(1));
            let mut in_time = Ok(());
            let mut asked = || {
                if held && reads() > 0 {
                    in_time = Err("the question came before the hold".into());
                }
                wait_until("the question", || reads() > 0);
                ioc.driver(|port| drop(port.is_connected_blocking(0)));
            };
            if held {
                ioc.while_held("REC", asked);
            } else {
                asked();
            }
            sees(ioc, "34", 0);
            assert_eq!(ioc.get("SEEN"), "1234");
            assert_eq!(ioc.get("REC"), "1234");
            in_time
        });
    });
}

#[test]
fn a_rest_asked_for_by_a_free_record() {
    if !crate::common::ran_in_own_process() {
        a_rest_asked_for(false);
    }
}

#[test]
fn a_rest_asked_for_while_the_record_is_held() {
    if !crate::common::ran_in_own_process() {
        a_rest_asked_for(true);
    }
}

/// The poll that waited for the port reads `second`, which the port calls back
/// to nobody and so nobody gets; `3` comes to a held record within `ReadTimeout`
/// of it, but later than that behind the `1` before.
fn a_half_read(second: &'static [u8], [last, seen]: [&str; 2]) {
    test_block_on(async {
        let protocol = "ReadTimeout = 1000; p { PollPeriod = 300; in '%d'; }";
        let ioc = &started(protocol, None).await;
        in_time(|| {
            socket(ioc, second);
            let busy = busy(ioc);
            pause(400);
            let sent = ioc.reads.load(Ordering::Relaxed);
            let first = Instant::now();
            piece(ioc, "1");
            pause(600);
            let read = Instant::now();
            drop(busy);
            wait_until("the second half read", || {
                ioc.reads.load(Ordering::Relaxed) > sent
            });
            let [second, mut third] = [first.elapsed(), Duration::ZERO];
            ioc.while_held("REC", || {
                look_over(ioc, Duration::from_millis(700));
                piece(ioc, "3");
                third = read.elapsed();
            });
            wait_until("3", || ioc.get("SEEN").ends_with('3'));
            let in_time = within("the second", second, OLD).and(within("the third", third, OLD));
            if in_time.is_ok() {
                assert_eq!(["REC", "SEEN"].map(|pv| ioc.get(pv)), [last, seen]);
            }
            run_out(ioc);
            cleared(ioc);
            in_time
        });
    });
}

#[test]
fn a_half_read_before_one_called_back() {
    if !crate::common::ran_in_own_process() {
        a_half_read(b"QAT600 2", ["13", "13"]);
    }
}

#[test]
fn a_half_of_a_read_over_by_its_time() {
    if !crate::common::ran_in_own_process() {
        a_half_read(b"PAT600 OVER2", ["13", "13"]);
    }
}

#[test]
fn nothing_read_between_two_called_back() {
    if !crate::common::ran_in_own_process() {
        a_half_read(b"QAT600 NOTHING", ["3", "103"]);
    }
}

/// The timer's question has found the port empty, and the record is taken
/// before it is told.
#[test]
fn a_record_taken_behind_the_end_of_its_line() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "PollPeriod = 100000; ReadTimeout = 1000; p { in '%d'; }";
        let ioc = &started(protocol, Some("\n")).await;
        let begun = Instant::now();
        piece(ioc, "12");
        pause(600);
        let (go, wait) = std::sync::mpsc::channel();
        *ioc.go.lock().unwrap() = Some(wait);
        let port = ioc.port.clone();
        std::thread::spawn(move || port.write_int32_blocking(0, 0, 3));
        ioc.in_a_read();
        in_the_pause(begun, Duration::from_millis(1000));
        // the question is asked at 1000 and waits for the port until 2000
        pause(700);
        ioc.while_held("REC", || {
            let before = ioc.reads.load(Ordering::Relaxed);
            drop(go);
            wait_until("the question", || {
                let asked = ioc.reads.load(Ordering::Relaxed) > before;
                if !asked {
                    in_the_pause(begun, Duration::from_millis(2000));
                }
                asked
            });
            pause(50);
            piece(ioc, "34");
        });
        ioc.until("SEEN", "1234").await;
        assert_eq!(ioc.get("REC"), "34");
    });
}

/// A look that fails has not found the port empty.
#[test]
fn a_fault_between_the_halves_held() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "PollPeriod = 100000; ReadTimeout = 100; p { in '%d'; }";
        let ioc = &started(protocol, Some("\n")).await;
        ioc.while_held("REC", || {
            socket(ioc, "PFAULT");
            ioc.reads.store(0, Ordering::Relaxed);
            piece(ioc, "12");
            wait_until("the look", || ioc.reads.load(Ordering::Relaxed) > 0);
            pause(100);
            piece(ioc, "34");
        });
        ioc.until("SEEN", "1234").await;
        assert_eq!(ioc.get("REC"), "1234");
    });
}

/// The event behind the pause finds the first message taken and the run
/// waiting for it: no other is given.
#[test]
fn an_event_behind_the_pause_held() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = &started(&format!("PollPeriod = 100000; {EVENT}"), Some("\n")).await;
        ioc.while_held("REC", || {
            piece(ioc, "12");
            silence(ioc);
            ioc.driver(event);
        });
        ioc.until("SEEN", "12").await;
        assert_eq!(ioc.get("AL"), "0");
    });
}

/// The message before the pause stays one when the connection is lost.
#[test]
fn a_connection_lost_behind_the_pause_held() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = &started(&format!("PollPeriod = 100000; {IN}"), Some("\n")).await;
        ioc.while_held("REC", || {
            piece(ioc, "12");
            silence(ioc);
            ioc.driver(|port| {
                let lost = RequestOp::Disconnect;
                port.submit_blocking(lost, AsynUser::new(0)).unwrap();
            });
        });
        sees(ioc, "12", 0);
        assert_eq!(ioc.get("REC"), "12");
    });
}

/// A port that cannot block is asked from the Low band, which has no thread for
/// it here, so nobody has seen the pause. It calls back within the entry that asks it: here that of the
/// `wait`'s end, whose `in` asks for the rest of the first message.
fn brought_within_an_entry(command: &str, first: &'static str) {
    test_block_on(async {
        NO_EOS.store(true, Ordering::Relaxed);
        let protocol = format!(
            "PollPeriod = 100000; ReadTimeout = 100; p {{ in '%(X)d'; wait 100; {command} }}"
        );
        let records = format!("{RECORDS}{LINK} record(longin, \"X\") {{}}");
        let ioc = &ioc(&protocol, &records, false, |_| {}).await;
        wait_until("the I/O Intr run", || polls(ioc));
        let low = LowBand::all(1);
        ioc.driver(|port| ended(port, "9"));
        assert!(ioc.report("REC", "active command=wait "));
        piece(ioc, first);
        socket(ioc, b"<34");
        pause(150);
        drop(low);
        sees(ioc, "1234", 0);
        assert_eq!(["REC", "X"].map(|pv| ioc.get(pv)), ["1234", "9"]);
    });
}

#[test]
fn the_second_within_the_entry_that_asks() {
    if crate::common::ran_in_own_process() {
        return;
    }
    brought_within_an_entry("in '%d';", "12");
}

#[test]
fn the_second_within_the_entry_that_asks_with_a_put_to_a_link() {
    if crate::common::ran_in_own_process() {
        return;
    }
    brought_within_an_entry("in '%(LINK.OUT)[^,],%d';", "T2,12");
}

/// The run has no use for either, and says so of the second alone.
#[test]
fn two_to_a_run_that_takes_no_input_yet() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        NO_EOS.store(true, Ordering::Relaxed);
        let protocol = "PollPeriod = 100000; ReadTimeout = 100; p { event(4); in '%d'; }";
        let ioc = &ioc(protocol, RECORDS, true, |_| {}).await;
        let printed = capture_process_stderr();
        wait_until("the event's wait", || ioc.report("REC", WAITS));
        ioc.driver(event);
        wait_until("the `in`", || polls(ioc));
        let low = LowBand::all(1);
        ioc.driver(|port| ended(port, "9"));
        piece(ioc, "12");
        drop(low);
        wait_until("the next run", || {
            ioc.get("SEEN") == "9" && ioc.report("REC", WAITS)
        });
        silence(ioc);
        piece(ioc, "34");
        let printed = String::from_utf8_lossy(&printed.take()).into_owned();
        assert_eq!(
            printed.matches("called unexpectedly").count(),
            1,
            "{printed}"
        );
    });
}

/// What an `@init` has asked for comes in pieces as before, whatever waits for
/// the run behind it.
#[test]
fn an_answer_to_an_init_held() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        NO_EOS.store(true, Ordering::Relaxed);
        let protocol = "PollPeriod = 100000; ReadTimeout = 100; \
                        p { @init { out 'Q1'; in '%(X)d'; } in '%d'; event(4); }";
        let records = format!("{RECORDS} record(longin, \"X\") {{}}");
        let ioc = &ioc(protocol, &records, true, |_| {}).await;
        wait_until("the I/O Intr run", || polls(ioc));
        assert_eq!(ioc.get("X"), "1");
        piece(ioc, "9");
        wait_until("the event's wait", || ioc.report("REC", WAITS));
        piece(ioc, "56");
        let (go, wait) = channel();
        *ioc.go.lock().unwrap() = Some(wait);
        ioc.driver(reconnect);
        ioc.driver(event);
        ioc.in_a_read();
        ioc.while_held("REC", || {
            piece(ioc, "12");
            pause(300);
            piece(ioc, "34");
        });
        go.send(()).unwrap();
        sees(ioc, "56", 0);
        assert_eq!(ioc.get("X"), "1234");
    });
}

const FIRST: &str = "PollPeriod = 100000; p { event(4); in '%d'; }";

/// The run whose `in` takes both has asked the port for nothing yet.
async fn before_the_first_read(ioc: &Ioc, seen: &str) {
    wait_until("the event's wait", || ioc.report("REC", WAITS));
    ioc.while_held("REC", || {
        ioc.driver(event);
        piece(ioc, "1");
        silence(ioc);
        piece(ioc, "2");
    });
    if seen != "12" {
        ioc.until("SEEN", "1").await;
        wait_until("the event's wait", || ioc.report("REC", WAITS));
        ioc.driver(event);
    }
    ioc.until("SEEN", seen).await;
}

fn a_first_read(protocol: &str, seen: &str) {
    test_block_on(async {
        NO_EOS.store(true, Ordering::Relaxed);
        let ioc = &ioc(protocol, RECORDS, true, |_| {}).await;
        before_the_first_read(ioc, seen).await;
    });
}

#[test]
fn a_pause_before_the_first_read() {
    if !crate::common::ran_in_own_process() {
        a_first_read(&format!("ReadTimeout = 2000; {FIRST}"), "12");
    }
}

#[test]
fn a_silence_before_the_first_read() {
    if !crate::common::ran_in_own_process() {
        a_first_read(&format!("ReadTimeout = 100; {FIRST}"), "102");
    }
}

#[test]
fn a_pause_behind_an_init_that_has_read() {
    if !crate::common::ran_in_own_process() {
        let init = "@init { out \"Q7|TIMEOUT\"; in \"%*d\"; }";
        let run = "p { event(4); in '%d'; }";
        let protocol = format!("PollPeriod = 100000; ReadTimeout = 2000; {init} {run}");
        a_first_read(&protocol, "12");
    }
}

/// The time of the protocol before is over with it.
fn a_reload_changes_the_time(old: u32, new: u32, seen: &'static str) {
    test_block_on(async {
        NO_EOS.store(true, Ordering::Relaxed);
        let protocol = |time| format!("ReadTimeout = {time}; {FIRST}");
        let ioc = &ioc(&protocol(old), RECORDS, true, |_| {}).await;
        wait_until("the event's wait", || ioc.report("REC", WAITS));
        ioc.driver(event);
        wait_until("the `in`", || polls(ioc));
        ioc.reload("REC", &protocol(new), "").output();
        before_the_first_read(ioc, seen).await;
    });
}

#[test]
fn a_pause_behind_a_reload() {
    if !crate::common::ran_in_own_process() {
        a_reload_changes_the_time(100, 2000, "12");
    }
}

#[test]
fn a_silence_behind_a_reload() {
    if !crate::common::ran_in_own_process() {
        a_reload_changes_the_time(2000, 100, "102");
    }
}

/// What the driver has is the run's from its `in` on.
#[test]
fn a_message_unread_before_the_in() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        NO_EOS.store(true, Ordering::Relaxed);
        let protocol = "PollPeriod = 100000; ReadTimeout = 100; p { event(4); in '%d'; }";
        let ioc = &ioc(protocol, RECORDS, true, |_| {}).await;
        wait_until("the event's wait", || ioc.report("REC", WAITS));
        ioc.driver(event);
        wait_until("the `in`", || polls(ioc));
        ioc.driver(|port| ended(port, "9"));
        wait_until("the next run", || {
            ioc.get("SEEN") == "9" && ioc.report("REC", WAITS)
        });
        piece(ioc, "1");
        socket(ioc, "P2");
        silence(ioc);
        ioc.driver(event);
        ioc.until("SEEN", "902").await;
    });
}

/// The run is in its `wait` as they come.
#[test]
fn two_in_a_wait() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "PollPeriod = 100000; ReadTimeout = 100; p { in '%d'; wait 3000; }";
        let ioc = &started(protocol, Some("\n")).await;
        piece(ioc, "9");
        wait_until("the `wait`", || ioc.report("REC", "active command=wait "));
        piece(ioc, "12");
        silence(ioc);
        piece(ioc, "34");
        ioc.until("SEEN", "91234").await;
        assert_eq!(["REC", "AL"].map(|pv| ioc.get(pv)), ["34", "0"]);
    });
}

fn cut_line(ioc: &Ioc) {
    ioc.while_held("REC", || {
        let begun = Instant::now();
        piece(ioc, "12");
        ioc.driver(|port| (0..2).for_each(|_| input(port, &"0".repeat(1 << 20))));
        in_the_pause(begun, READ_TIMEOUT);
    });
}

/// A read that answers with nothing is no silence of the device, and no byte
/// of it either.
fn from_a_port_that_never_times_out(answers: &'static str, cut: bool) {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = &started(&format!("PollPeriod = 100000; {IN}"), None).await;
        socket(ioc, answers);
        let two = || {
            silence(ioc);
            piece(ioc, "34");
        };
        if cut {
            cut_line(ioc);
            sees(ioc, "", 1);
            two();
            sees(ioc, "34", 1);
        } else {
            ioc.while_held("REC", || {
                piece(ioc, "12");
                two();
            });
            sees(ioc, "1234", 0);
        }
        assert_eq!(ioc.get("REC"), "34");
    });
}

macro_rules! never_times_out {
    ($($name:ident: $answers:expr, $cut:expr;)*) => {$(
        #[test]
        fn $name() {
            from_a_port_that_never_times_out($answers, $cut);
        }
    )*};
}

never_times_out! {
    two_beside_empty_reads_called_back: "PNOTHING", false;
    two_beside_empty_reads: "QNOTHING", false;
    // as a UDP server port's
    two_beside_empty_reads_called_back_to_nobody: "UNOTHING", false;
    a_cut_line_beside_empty_reads_called_back: "PNOTHING", true;
    a_cut_line_beside_empty_reads: "QNOTHING", true;
    a_cut_line_beside_empty_reads_called_back_to_nobody: "UNOTHING", true;
}

/// A message the port says is over has no silence to prove: one look and no
/// more, its record held or not.
fn asks_no_more(period: u64, eos: Option<&'static str>, message: fn(&PortHandle, &'static str)) {
    test_block_on(async {
        let protocol = format!("PollPeriod = {period}; ReadTimeout = 100; p {{ in '%d'; }}");
        let ioc = &started(&protocol, eos).await;
        let reads = || ioc.reads.load(Ordering::Relaxed);
        let before = reads();
        // a run without a period polls each second
        let polled = |begun, times| {
            let reads = reads() - before;
            in_the_pause(begun, Duration::from_secs(1));
            assert_eq!(reads, times);
        };
        let mut begun = Instant::now();
        ioc.while_held("REC", || {
            // the first asks for a look
            ioc.driver(move |port| {
                port.interrupts().notify(octet("1"));
                message(port, "2");
            });
            in_the_pause(begun, READ_TIMEOUT);
            pause(400);
            polled(begun, 1);
            begun = Instant::now();
        });
        sees(ioc, "12", 0);
        pause(400);
        polled(begun, 2);
        ioc.driver(move |port| message(port, "34"));
        in_the_pause(begun, Duration::from_secs(1));
        begun = Instant::now();
        sees(ioc, "1234", 0);
        pause(400);
        polled(begun, 3);
    });
}

fn terminated(port: &PortHandle, text: &'static str) {
    port.interrupts().notify(octet(&format!("{text}\n")));
}

macro_rules! one_look {
    ($($name:ident: $period:expr, $eos:expr, $message:expr;)*) => {$(
        #[test]
        fn $name() {
            if !crate::common::ran_in_own_process() {
                asks_no_more($period, $eos, $message);
            }
        }
    )*};
}

one_look! {
    one_look_behind_a_message_the_device_ends: 100_000, None, ended;
    one_look_behind_a_message_the_device_ends_without_a_period: 0, None, ended;
    one_look_behind_the_terminator_of_the_port: 100_000, Some("\n"), terminated;
    one_look_behind_the_terminator_of_the_port_without_a_period: 0, Some("\n"), terminated;
}

/// The first half of the port's terminator is input as well, though no line
/// comes of it.
#[test]
fn a_terminator_in_halves_around_the_look() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "PollPeriod = 100000; ReadTimeout = 400; p { in '%d%*[^x]'; }";
        let ioc = &started(protocol, Some("\r\n")).await;
        ioc.while_held("REC", || {
            piece(ioc, "12");
            pause(300);
            socket(ioc, "<\r");
            pause(300);
            socket(ioc, "<\n");
            pause(800);
        });
        sees(ioc, "12", 0);
        piece(ioc, "34\r\n");
        sees(ioc, "1234", 0);
    });
}
