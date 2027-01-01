//! The record's cycle that the end of a run asks for shows how that run
//! ended: no later run is started before it.

use std::io::Write;
use std::sync::Mutex;
use std::sync::mpsc::{Receiver, Sender, channel};
use std::time::Duration;

use asyn_rs::interpose::EomReason;
use asyn_rs::interrupt::InterruptValue;
use asyn_rs::request::RequestOp;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::background::callback_executor::set_parallel_threads;
use epics_base_rs::runtime::background::{CallbackBody, CallbackCell};
use epics_base_rs::runtime::task::{
    CallbackPriority, request_cell, start_cell_background, test_block_on,
};
use fact_budget::FACT_BUDGET;
use stream_rs::error::{set_stream_debug, set_stream_debug_file, set_stream_error};

use super::a_bus_lock_has_one_owner::Debug;
use super::a_driver_callback_waits_for_no_record::{Ioc, ioc, octet, reconnect, wait_until};
use super::the_end_of_init_brings_io_intr_back::{WAITS, driver, event, input, polls, wrote};

/// A report's sign that no run goes on.
pub(super) const ENDED: &str = "active command=none ";

/// `N` counts `REC`'s cycles, `AL` those with an INVALID alarm.
const RECORDS: &str = r#"
record(longin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") field(FLNK, "AL") }
record(calc, "AL") { field(INPA, "REC.SEVR") field(CALC, "VAL+(A=3)") field(FLNK, "SLOW") }
record(longout, "SLOW") { field(DTYP, "asynInt32") field(OUT, "@asyn(DEV,0)X") field(VAL, "3") }
"#;

/// A worker of the low band, busy from its turn on until dropped.
pub(super) struct LowBand {
    runs: Receiver<()>,
    _release: Sender<()>,
}

/// Returns after every timer of the low band that is due before `delay`.
pub(super) fn timers_due(delay: Duration) {
    let (runs, running) = channel();
    let holder = CallbackCell::new(Holder(Mutex::new(Some((runs, channel().1)))));
    start_cell_background(CallbackPriority::Low, delay, &holder);
    running.recv_timeout(FACT_BUDGET).unwrap();
}

struct Holder(Mutex<Option<(Sender<()>, Receiver<()>)>>);

impl CallbackBody for Holder {
    fn run(&self) {
        if let Some((runs, released)) = self.0.lock().unwrap().take() {
            let _ = runs.send(());
            let _ = released.recv();
        }
    }
}

impl LowBand {
    pub(super) fn queue() -> Self {
        let (runs, running) = channel();
        let (release, released) = channel();
        let holder = CallbackCell::new(Holder(Mutex::new(Some((runs, released)))));
        request_cell(CallbackPriority::Low, &holder).unwrap();
        LowBand {
            runs: running,
            _release: release,
        }
    }
    pub(super) fn wait(self) -> Self {
        self.runs.recv_timeout(FACT_BUDGET).unwrap();
        self
    }
    /// The worker that goes on to process `REC` as its process callback,
    /// stopped before it has the record; `busy` lets it go that far.
    fn at_the_pass(busy: Vec<Self>) -> Vec<Self> {
        let (runs, running) = channel();
        let (release, released) = channel();
        set_stream_debug_file(Some(Box::new(Stop { runs, released })));
        set_stream_debug(1);
        drop(busy);
        let stopped = LowBand {
            runs: running,
            _release: release,
        };
        vec![stopped.wait()]
    }
    /// All `workers` of the band, each busy.
    pub(super) fn all(workers: usize) -> Vec<Self> {
        let queued: Vec<_> = (0..workers).map(|_| Self::queue()).collect();
        queued.into_iter().map(Self::wait).collect()
    }
}

/// StreamDevice's debug output, which stops the thread that writes the line.
struct Stop {
    runs: Sender<()>,
    released: Receiver<()>,
}

impl Write for Stop {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        if String::from_utf8_lossy(bytes).contains("recordProcessCallback(REC) processing record") {
            set_stream_debug(0);
            let _ = self.runs.send(());
            let _ = self.released.recv();
        }
        Ok(bytes.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

fn passive() -> String {
    RECORDS.replace("field(SCAN, \"I/O Intr\") ", "")
}

fn counts(ioc: &Ioc) -> (String, String) {
    (ioc.get("N"), ioc.get("AL"))
}

#[test]
fn a_loss_in_the_records_own_chain() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc("Terminator = LF; p { in \"%d\"; }", RECORDS, false, |_| {}).await;
        wait_until("the I/O Intr run", || polls(&ioc));
        let (go, waits) = channel();
        *ioc.go.lock().unwrap() = Some(waits);
        driver(&ioc, |port| input(port, "1\n"));
        wait_until("SLOW", || ioc.go.lock().unwrap().is_none());
        driver(&ioc, |port| {
            for _ in 0..17 {
                input(port, &"0".repeat(1 << 16));
            }
        });
        let band = LowBand::queue();
        go.send(()).unwrap();
        let band = band.wait();
        driver(&ioc, |port| input(port, "\n8\n"));
        drop(band);
        ioc.until("REC", "8").await;
        ioc.until("REC.SEVR", "0").await;
        ioc.until("N", "3").await;
        assert_eq!(counts(&ioc), ("3".into(), "1".into()));
    });
}

fn whole(text: &str) -> InterruptValue {
    InterruptValue {
        eom_reason: EomReason::END,
        ..octet(text)
    }
}

/// C asks for a poll there, and the line goes on with the next one.
#[test]
fn before_the_end_of_a_line_that_only_a_timeout_ends() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "Terminator = ''; PollPeriod = 100000; p { in \"%d\"; }";
        let ioc = ioc(protocol, RECORDS, true, |_| {}).await;
        wait_until("the I/O Intr run", || polls(&ioc));
        let band = LowBand::queue().wait();
        driver(&ioc, move |port| {
            port.interrupts().notify(whole("12"));
            input(port, "34");
        });
        drop(band);
        ioc.until("REC", "34").await;
        ioc.until("N", "2").await;
        driver(&ioc, move |port| port.interrupts().notify(whole("56")));
        ioc.until("REC", "56").await;
        ioc.until("N", "3").await;
        assert_eq!(ioc.get("AL"), "0");
    });
}

#[test]
fn before_the_end_of_a_line_the_port_has_no_read_for() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "Terminator = ''; PollPeriod = 100000; p { in \"%d\"; }";
        let ioc = ioc(protocol, RECORDS, true, |_| {}).await;
        wait_until("the I/O Intr run", || polls(&ioc));
        driver(&ioc, Ioc::port_idle);
        let band = LowBand::queue().wait();
        driver(&ioc, |port| {
            port.interrupts().notify(whole("12"));
            input(port, "34");
        });
        for op in [
            RequestOp::SetAutoConnect { yes: false },
            RequestOp::Disconnect,
        ] {
            let user = AsynUser::new(0).with_addr(0);
            ioc.port.submit_blocking(op, user).unwrap();
        }
        drop(band);
        ioc.until("REC", "34").await;
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("AL"), "0");
    });
}

const NO_END: &str = "Terminator = ''";
const LF: &str = "Terminator = LF";
/// The port's own.
const PORTS_LF: &str = "Separator = ''";

/// `REC` begins a line with 34, its last cycle's `SLOW` at the port, which
/// goes on at the sender's word and has `rest` to read.
async fn begun_behind_slow(ends: &str, read_timeout: u32, rest: &str) -> (Ioc, Sender<()>) {
    let protocol =
        format!("{ends}; PollPeriod = 100000; ReadTimeout = {read_timeout}; p {{ in \"%d\"; }}");
    let ioc = ioc(&protocol, RECORDS, true, |_| {}).await;
    wait_until("the I/O Intr run", || polls(&ioc));
    driver(&ioc, Ioc::port_idle);
    if ends == PORTS_LF {
        let eos = RequestOp::SetInputEos { eos: b"\n".into() };
        ioc.port.submit_blocking(eos, AsynUser::new(0)).unwrap();
    }
    let data = format!("P{rest}").into_bytes();
    let write = RequestOp::OctetWrite { data };
    ioc.port.submit_blocking(write, AsynUser::new(0)).unwrap();
    let (go, waits) = channel();
    *ioc.go.lock().unwrap() = Some(waits);
    let band = LowBand::queue().wait();
    let line = if ends == LF { "12\n" } else { "12" };
    driver(&ioc, move |port| {
        port.interrupts().notify(whole(line));
        input(port, "34");
    });
    drop(band);
    wait_until("SLOW", || ioc.go.lock().unwrap().is_none());
    (ioc, go)
}

/// `begun_behind_slow`, the read for the rest asked for.
async fn asked_behind_slow(ends: &str, read_timeout: u32, rest: &str) -> (Ioc, Sender<()>) {
    let (ioc, go) = begun_behind_slow(ends, read_timeout, rest).await;
    ioc.until("N", "1").await;
    wait_until("the next run", || polls(&ioc));
    (ioc, go)
}

#[test]
fn before_the_end_of_a_line_while_the_port_is_busy() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let (ioc, _go) = begun_behind_slow(NO_END, 100, "TIMEOUT").await;
        ioc.until("REC", "34").await;
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("AL"), "0");
    });
}

/// The port's read takes none of the time that went by before it.
fn before_a_line_begun_that_waited(ends: &'static str) {
    test_block_on(async {
        let (ioc, go) = asked_behind_slow(ends, 100_000, "TIMEOUT").await;
        timers_due(Duration::from_millis(100));
        go.send(()).unwrap();
        driver(&ioc, Ioc::port_idle);
        let time = *ioc.read_time.lock().unwrap();
        assert!(time < Duration::from_millis(99_950), "{time:?}");
        assert!(!time.is_zero());
    });
}

#[test]
fn before_a_line_begun_that_waited_for_the_port() {
    if !crate::common::ran_in_own_process() {
        before_a_line_begun_that_waited(NO_END);
    }
}

#[test]
fn before_a_terminated_line_begun_that_waited_for_the_port() {
    if !crate::common::ran_in_own_process() {
        before_a_line_begun_that_waited(LF);
    }
}

/// The `rest` is what the port reads when it goes on, though it was busy for
/// longer than a `read_timeout` of 20 ms.
fn before_the_end_that_the_port_has(ends: &str, read_timeout: u32, rest: &str) {
    test_block_on(async {
        let (ioc, go) = asked_behind_slow(ends, read_timeout, rest).await;
        timers_due(Duration::from_millis(100));
        go.send(()).unwrap();
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC"), "3456");
        assert_eq!(ioc.get("AL"), "0");
    });
}

#[test]
fn before_the_end_of_a_line_that_comes_while_the_port_reads() {
    if !crate::common::ran_in_own_process() {
        before_the_end_that_the_port_has(LF, 100_000, "LATE56\n");
    }
}

#[test]
fn before_the_end_of_a_line_that_waits_in_a_busy_port() {
    if !crate::common::ran_in_own_process() {
        before_the_end_that_the_port_has(LF, 20, "56\n");
    }
}

#[test]
fn before_the_end_of_a_line_that_the_port_ends() {
    if !crate::common::ran_in_own_process() {
        before_the_end_that_the_port_has(PORTS_LF, 20, "56\n");
    }
}

/// `REC` begins a line with 34 while the port is in the read of a record with
/// the terminator `others`, and has `own` for itself. `REC` and `N` are `begun`
/// once the line had time to end, and `ended` after `then`.
fn before_a_line_begun_in_the_read_of_another_record(
    others: &str,
    own: &[u8],
    begun: [&str; 2],
    then: &'static str,
    ended: [&str; 2],
) {
    test_block_on(async {
        let protocol = format!(
            "PollPeriod = 100000; ReadTimeout = 100; p {{ in \"%d\"; }} \
             other {{ InTerminator = {others}; out \"QTIMEOUT\"; in \"%s\"; }}"
        );
        let other = r#"record(stringin, "OTHER") { field(DTYP, "stream")
            field(INP, "@p.proto other DEV 0") }"#;
        let ioc = ioc(&protocol, &format!("{RECORDS}{other}"), true, |_| {}).await;
        wait_until("the I/O Intr run", || polls(&ioc));
        driver(&ioc, Ioc::port_idle);
        let eos = RequestOp::SetInputEos { eos: own.into() };
        ioc.port.submit_blocking(eos, AsynUser::new(0)).unwrap();
        let (_go, waits) = channel();
        *ioc.go.lock().unwrap() = Some(waits);
        ioc.put("OTHER", "PROC", "1");
        wait_until("OTHER's read", || ioc.go.lock().unwrap().is_none());
        let band = LowBand::queue().wait();
        driver(&ioc, |port| {
            port.interrupts().notify(whole("12"));
            input(port, "34");
        });
        drop(band);
        ioc.until("N", begun[1]).await;
        timers_due(Duration::from_millis(400));
        assert_eq!([ioc.get("REC"), ioc.get("N")], begun);
        driver(&ioc, move |port| input(port, then));
        ioc.until("N", ended[1]).await;
        assert_eq!([ioc.get("REC"), ioc.get("N")], ended);
        assert_eq!(ioc.get("AL"), "0");
    });
}

#[test]
fn before_the_end_of_a_line_that_only_the_terminator_of_another_record_ends() {
    if !crate::common::ran_in_own_process() {
        let (begun, ended) = (["34", "2"], ["78", "3"]);
        before_a_line_begun_in_the_read_of_another_record("LF", b"", begun, "78", ended);
    }
}

#[test]
fn before_the_end_of_a_line_that_only_the_ports_own_terminator_ends() {
    if !crate::common::ran_in_own_process() {
        let (begun, ended) = (["12", "1"], ["3478", "2"]);
        before_a_line_begun_in_the_read_of_another_record("';'", b"\n", begun, "78\n", ended);
    }
}

/// C takes it for a line of its own, too.
#[test]
fn before_a_piece_that_comes_in_a_read_without_a_terminator() {
    if !crate::common::ran_in_own_process() {
        let (begun, ended) = (["34", "2"], ["78", "3"]);
        before_a_line_begun_in_the_read_of_another_record("''", b"\n", begun, "78\n", ended);
    }
}

/// `REC` with the `format`, on a port whose lines end with LF. Each value of
/// `OTHER` is what it then reads, without a terminator; `READS` counts them.
async fn beside_reads_without_a_terminator(format: &str) -> Ioc {
    let protocol = format!(
        "PollPeriod = 100000; ReadTimeout = 100000; p {{ in \"{format}\"; }} \
         other {{ InTerminator = ''; out \"P%s\"; in \"%*s\"; }}"
    );
    let other = r#"record(stringout, "OTHER") { field(DTYP, "stream")
        field(OUT, "@p.proto other DEV 0") field(FLNK, "READS") }
        record(calc, "READS") { field(CALC, "VAL+1") }"#;
    let ioc = ioc(&protocol, &format!("{RECORDS}{other}"), true, |_| {}).await;
    wait_until("the I/O Intr run", || polls(&ioc));
    driver(&ioc, Ioc::port_idle);
    let eos = RequestOp::SetInputEos { eos: b"\n".into() };
    ioc.port.submit_blocking(eos, AsynUser::new(0)).unwrap();
    ioc
}

#[test]
fn before_an_event_that_follows_the_answer_to_another_record() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = beside_reads_without_a_terminator("E%d").await;
        ioc.put("OTHER", "VAL", "ABCD");
        ioc.until("READS", "1").await;
        driver(&ioc, |port| input(port, "E1005\n"));
        ioc.until("REC", "1005").await;
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("AL"), "0");
    });
}

/// They come faster than `ReadTimeout`, which would end one open line of all.
#[test]
fn before_the_next_of_many_answers_to_another_record() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = beside_reads_without_a_terminator("%d").await;
        for answer in ["1", "2", "3"] {
            ioc.put("OTHER", "VAL", answer);
            ioc.until("READS", answer).await;
            ioc.until("REC", answer).await;
            ioc.until("N", answer).await;
        }
        driver(&ioc, |port| input(port, "4\n"));
        ioc.until("REC", "4").await;
        ioc.until("N", "4").await;
        assert_eq!(ioc.get("AL"), "0");
    });
}

/// The port layer that looks for the terminator waits for each piece as long
/// as for the first.
#[test]
fn before_the_end_of_a_line_that_comes_in_pieces() {
    if !crate::common::ran_in_own_process() {
        before_the_end_that_the_port_has(LF, 100_000, "5|TIMEOUT|6\n");
    }
}

/// The time the port waited for more counts, too.
#[test]
fn before_a_line_that_comes_to_a_halt() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let (ioc, go) = asked_behind_slow(LF, 100_000, "5|TIMEOUT|TIMEOUT").await;
        timers_due(Duration::from_millis(100));
        let (read, waits) = channel();
        *ioc.go.lock().unwrap() = Some(waits);
        go.send(()).unwrap();
        // REC takes the 5 within the port's read only while no cycle holds it
        ioc.until("SLOW.PACT", "0").await;
        ioc.while_held("REC", || ());
        read.send(()).unwrap();
        driver(&ioc, Ioc::port_idle);
        let time = *ioc.read_time.lock().unwrap();
        assert!(time < Duration::from_secs(50), "{time:?}");
    });
}

/// Or every later message is cut at a wrong place, for good.
#[test]
fn before_the_rest_of_a_message_of_a_set_length_is_lost() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ends = "Terminator = ''; MaxInput = 3";
        let (ioc, go) = asked_behind_slow(ends, 20, "TIMEOUT").await;
        go.send(()).unwrap();
        driver(&ioc, Ioc::port_idle);
        timers_due(Duration::from_millis(100));
        driver(&ioc, |port| input(port, "567"));
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC"), "567");
        assert_eq!(ioc.get("AL"), "0");
    });
}

/// Nobody else reads the rest of a line only a timeout ends.
#[test]
fn before_the_rest_of_a_line_that_only_a_timeout_ends() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let (ioc, go) = asked_behind_slow(NO_END, 100_000, "LATE56").await;
        go.send(()).unwrap();
        driver(&ioc, Ioc::port_idle);
        driver(&ioc, |port| port.interrupts().notify(whole("78")));
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC"), "345678");
        assert_eq!(ioc.get("AL"), "0");
    });
}

/// `REC` begins the line of its next cycle, whose rest is `read` by the port
/// or comes by itself after the port's read ended at once.
async fn before_a_line_begun(read: bool, read_timeout: u32, value: &str) {
    let protocol = format!(
        "Terminator = LF; PollPeriod = 100000; ReadTimeout = {read_timeout}; p {{ in \"%d\"; }}"
    );
    let ioc = ioc(&protocol, RECORDS, true, |_| {}).await;
    wait_until("the I/O Intr run", || polls(&ioc));
    driver(&ioc, Ioc::port_idle);
    if read {
        let data = b"P3\n".to_vec();
        let write = RequestOp::OctetWrite { data };
        ioc.port.submit_blocking(write, AsynUser::new(0)).unwrap();
    }
    driver(&ioc, |port| input(port, "1\n2"));
    if !read {
        ioc.until("N", "1").await;
        wait_until("the next run", || polls(&ioc));
        driver(&ioc, Ioc::port_idle);
        timers_due(Duration::from_millis(100));
        driver(&ioc, |port| input(port, "3\n"));
    }
    ioc.until("N", "2").await;
    assert_eq!(ioc.get("REC"), value);
    assert_eq!(ioc.get("AL"), "0");
}

#[test]
fn before_the_rest_of_a_line_comes_by_itself() {
    if !crate::common::ran_in_own_process() {
        test_block_on(before_a_line_begun(false, 100_000, "23"));
    }
}

/// The start of a line is lost with its end, whatever ends it.
#[test]
fn before_the_rest_of_a_line_comes_after_the_read_timeout() {
    if !crate::common::ran_in_own_process() {
        test_block_on(before_a_line_begun(false, 20, "3"));
    }
}

#[test]
fn before_the_rest_of_a_line_is_read() {
    if !crate::common::ran_in_own_process() {
        test_block_on(before_a_line_begun(true, 100_000, "23"));
    }
}

#[test]
fn before_the_run_of_a_new_scan() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "Terminator = LF; p { event(4); in \"%d\"; }";
        let ioc = ioc(protocol, &passive(), false, |_| {}).await;
        ioc.put("REC", "PROC", "1");
        wait_until("the event's wait", || ioc.report("REC", WAITS));
        let band = LowBand::queue().wait();
        driver(&ioc, event);
        wait_until("the timeout", || !ioc.report("REC", WAITS));
        ioc.db_put("REC", "SCAN", "I/O Intr");
        driver(&ioc, |port| {
            event(port);
            input(port, "8\n");
        });
        drop(band);
        ioc.until("N", "2").await;
        ioc.until("REC", "8").await;
        assert_eq!(counts(&ioc), ("2".into(), "1".into()));
    });
}

/// The writes after a reload to `commands`, with a run begun before they are
/// in, which it has to abort.
async fn reload_over_a_run(commands: &str) -> Vec<Vec<u8>> {
    // an ai's set comes before the calcs' that REC is in, so a join of the
    // two waits for OTHER with REC free
    let records = format!("record(ai, \"OTHER\") {{}}{}", passive());
    let ioc = ioc("p { event(4); }", &records, true, |_| {}).await;
    let debug = Debug::on();
    let mut reload = None;
    std::thread::scope(|threads| {
        let (held, holds) = channel();
        let (release, released) = channel::<()>();
        let ioc = &ioc;
        threads.spawn(move || {
            ioc.while_held("OTHER", || {
                held.send(()).unwrap();
                let _ = released.recv();
            });
        });
        holds.recv_timeout(FACT_BUDGET).unwrap();
        let protocol = format!("p {{ {commands} in \"%(OTHER.VAL)f\"; }}");
        reload = Some(ioc.reload("REC", &protocol, "REC"));
        wait_until("the reload", || {
            debug.count("streamInitRecord(REC): stop running protocol") == 1
        });
        ioc.put("REC", "PROC", "1");
        wait_until("the event's wait", || ioc.report("REC", WAITS));
        drop(release);
    });
    reload.unwrap().output();
    ioc.until("REC.PACT", "0").await;
    assert_eq!(counts(&ioc), ("1".into(), "1".into()));
    ioc.writes.lock().unwrap().clone()
}

#[test]
fn before_the_protocol_of_a_reload() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        reload_over_a_run("event(4);").await;
    });
}

#[test]
fn before_the_init_run_of_a_reload() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let writes = reload_over_a_run("@init { out \"I\"; } event(4);").await;
        assert_eq!(writes, [b"I"]);
    });
}

#[test]
fn before_the_init_run_of_ioc_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "Terminator = LF; p { @init { out \"I\"; } event(4); }";
        let ioc = ioc(protocol, &passive(), false, |_| {}).await;
        ioc.put("REC", "PROC", "1");
        wait_until("the event's wait", || ioc.report("REC", WAITS));
        assert_eq!(epics_base_rs::server::ioc_app::ioc_pause(), 0);
        assert_eq!(epics_base_rs::server::ioc_app::ioc_run(), 0);
        ioc.until("REC.PACT", "0").await;
        assert_eq!(counts(&ioc), ("1".into(), "1".into()));
    });
}

/// The first command of the `@init` is refused, by its format.
#[test]
fn before_an_init_run_that_is_refused() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let records = RECORDS.replace("\"VAL+1\")", "\"VAL+1\") field(A, \"9\")");
        let ioc = ioc("Terminator = LF; p { in \"%d\"; }", &records, true, |_| {}).await;
        wait_until("the I/O Intr run", || polls(&ioc));
        let band = LowBand::all(1);
        driver(&ioc, |port| input(port, "5\n"));
        wait_until("the end", || ioc.report("REC", ENDED));
        let init = "Terminator = LF; p { @init { out \"%(N.A){a|b}\"; } in \"%d\"; }";
        let reload = ioc.reload("REC", init, "");
        wait_until("the new protocol", || ioc.report("REC", "@Init {"));
        assert_eq!(counts(&ioc), ("0".into(), "0".into()));
        drop(band);
        let output = reload.output();
        assert!(!output.contains("reloaded"), "{output}");
        ioc.until("N", "1").await;
        wait_until("the I/O Intr run", || polls(&ioc));
        driver(&ioc, |port| input(port, "8\n"));
        ioc.until("REC", "8").await;
        ioc.until("REC.SEVR", "0").await;
        assert_eq!(*ioc.writes.lock().unwrap(), [b""; 0]);
    });
}

/// The device connects again behind a run that failed, its cycle's callback
/// waiting for its turn or `at_the_pass`.
async fn before_the_init_run_of_a_reconnect(workers: usize, at_the_pass: bool) {
    let init = "@init { out \"I\"; }";
    let protocol = format!("Terminator = LF; p {{ {init} in \"%d\"; out \"%(N.A){{a|b}}\"; }}");
    let ioc = ioc(&protocol, RECORDS, true, |_| {}).await;
    wait_until("the I/O Intr run", || polls(&ioc));
    ioc.db_put("N", "A", "9");
    let mut band = LowBand::all(workers);
    driver(&ioc, |port| input(port, "5\n"));
    wait_until("the end", || ioc.report("REC", ENDED));
    ioc.db_put("N", "A", "0");
    if at_the_pass {
        band = LowBand::at_the_pass(band);
    }
    driver(&ioc, reconnect);
    assert!(ioc.report("REC", ENDED));
    drop(band);
    wrote(&ioc, &["I\n", "I\n"]);
    wait_until("the I/O Intr run", || polls(&ioc));
    assert_eq!(counts(&ioc), ("1".into(), "1".into()));
    driver(&ioc, |port| input(port, "8\n"));
    ioc.until("REC", "8").await;
    ioc.until("N", "2").await;
    assert_eq!(counts(&ioc), ("2".into(), "1".into()));
    wrote(&ioc, &["I\n", "I\n", "a\n"]);
}

#[test]
fn before_the_init_run_of_a_new_connection() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(before_the_init_run_of_a_reconnect(1, false));
}

#[test]
fn before_the_init_run_of_a_new_connection_with_two_callback_threads() {
    if crate::common::ran_in_own_process() {
        return;
    }
    set_parallel_threads(2, None);
    test_block_on(before_the_init_run_of_a_reconnect(2, true));
}

/// `again` takes the record out of "I/O Intr" and back while the cycle of a
/// run that ended by itself is owed.
async fn input_after(again: impl FnOnce(&Ioc)) {
    let ioc = ioc("Terminator = LF; p { in \"%d\"; }", RECORDS, false, |_| {}).await;
    wait_until("the I/O Intr run", || polls(&ioc));
    let band = LowBand::queue().wait();
    driver(&ioc, |port| input(port, "5\n"));
    again(&ioc);
    driver(&ioc, |port| input(port, "8\n"));
    drop(band);
    ioc.until("REC", "8").await;
    ioc.until("N", "2").await;
    assert_eq!(counts(&ioc), ("2".into(), "0".into()));
}

#[test]
fn takes_no_input_from_the_run_of_a_new_scan() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(input_after(|ioc| {
        ioc.db_put("REC", "SCAN", "Passive");
        ioc.db_put("REC", "SCAN", "I/O Intr");
    }));
}

#[test]
fn takes_no_input_from_the_run_of_ioc_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(input_after(|_| {
        assert_eq!(epics_base_rs::server::ioc_app::ioc_pause(), 0);
        assert_eq!(epics_base_rs::server::ioc_app::ioc_run(), 0);
    }));
}

/// The start that waited is given up before its run.
#[test]
fn leaves_no_input_of_a_start_given_up() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc("Terminator = LF; p { in \"%d\"; }", RECORDS, false, |_| {}).await;
        wait_until("the I/O Intr run", || polls(&ioc));
        let band = LowBand::all(1);
        driver(&ioc, |port| input(port, "5\n"));
        ioc.db_put("REC", "SCAN", "Passive");
        ioc.db_put("REC", "SCAN", "I/O Intr");
        driver(&ioc, |port| input(port, "8\n"));
        ioc.db_put("REC", "SCAN", "Passive");
        drop(band);
        ioc.until("N", "1").await;
        ioc.put("REC", "PROC", "1");
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC"), "5");
        assert_eq!(ioc.get("REC.SEVR"), "3");
    });
}

/// `REC`, Passive, with the cycle of a failed I/O Intr run owed behind the
/// busy `workers`. A run waits for event 4 to write its value and `a`.
async fn failed(records: &str, workers: usize) -> (Ioc, Vec<LowBand>) {
    let protocol = "p { event(4); out \"%d%(N.A){a|b}\"; }";
    let ioc = ioc(protocol, records, true, |_| {}).await;
    let waits = || ioc.report("REC", WAITS);
    wait_until("the event's wait", waits);
    ioc.db_put("N", "A", "9");
    let bands = LowBand::all(workers);
    driver(&ioc, event);
    wait_until("the failed format", || !waits());
    ioc.db_put("N", "A", "0");
    ioc.db_put("REC", "SCAN", "Passive");
    (ioc, bands)
}

/// A put of `value` to `field` after that, before the callback or once it is
/// `at_the_pass`: the run it starts, written as `written`, ends the pass,
/// which shows how that one ended.
async fn begun_after_it(records: &str, put: [&str; 2], written: &[u8], at_the_pass: bool) {
    let (ioc, mut band) = failed(records, 1).await;
    if at_the_pass {
        band = LowBand::at_the_pass(band);
    }
    let [field, value] = put;
    ioc.put("REC", field, value);
    let after = LowBand::queue();
    drop(band);
    drop(after.wait());
    wait_until("the event's wait", || ioc.report("REC", WAITS));
    assert_eq!(
        (ioc.get("REC.PACT"), ioc.get("N")),
        ("1".into(), "0".into())
    );
    driver(&ioc, event);
    ioc.until("REC.PACT", "0").await;
    assert_eq!(ioc.get("REC.SEVR"), "0");
    assert_eq!(counts(&ioc), ("1".into(), "0".into()));
    assert_eq!(*ioc.writes.lock().unwrap(), [written]);
}

fn output() -> String {
    RECORDS
        .replace("longin, \"REC\"", "longout, \"REC\"")
        .replace("INP, \"@p.proto", "OUT, \"@p.proto")
}

#[test]
fn ends_no_run_started_after_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(begun_after_it(RECORDS, ["PROC", "1"], b"0a", false));
}

#[test]
fn ends_no_output_begun_after_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(begun_after_it(&output(), ["VAL", "5"], b"5a", false));
}

#[test]
fn ends_no_run_begun_before_its_pass() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(begun_after_it(RECORDS, ["PROC", "1"], b"0a", true));
}

#[test]
fn ends_no_output_begun_before_its_pass() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(begun_after_it(&output(), ["VAL", "5"], b"5a", true));
}

/// The run of a put that comes before the callback's pass ends before it too,
/// which asks for a second callback, on `workers` threads.
async fn ended_before_its_pass(workers: usize) {
    let (ioc, band) = failed(&output(), workers).await;
    let band = LowBand::at_the_pass(band);
    ioc.put("REC", "VAL", "5");
    driver(&ioc, event);
    wait_until("the end", || ioc.report("REC", ENDED));
    drop(band);
    ioc.until("REC.PACT", "0").await;
    drop(LowBand::all(workers));
    assert_eq!(*ioc.writes.lock().unwrap(), [b"5a"]);
    assert_eq!(ioc.get("REC.PACT"), "0");
    assert_eq!(ioc.get("REC.SEVR"), "0");
    assert_eq!(counts(&ioc), ("1".into(), "0".into()));
}

#[test]
fn makes_one_cycle_of_a_run_that_ended_meanwhile() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(ended_before_its_pass(1));
}

#[test]
fn makes_one_cycle_with_two_callback_threads() {
    if crate::common::ran_in_own_process() {
        return;
    }
    set_parallel_threads(2, None);
    test_block_on(ended_before_its_pass(2));
}

/// The run of a put that comes before the callback's pass fails at once.
#[test]
fn starts_no_run_after_one_over_at_once() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        set_stream_error(0);
        let records = output().replace("\"VAL+1\")", "\"VAL+1\") field(A, \"9\")");
        let ioc = ioc("p { out \"%d%(N.A){a|b}\"; }", &records, true, |_| {}).await;
        let band = LowBand::all(1);
        ioc.db_put("REC", "SCAN", "Passive");
        let band = LowBand::at_the_pass(band);
        ioc.put("REC", "VAL", "5");
        assert_eq!(ioc.get("REC.PACT"), "0");
        ioc.db_put("N", "A", "0");
        let after = LowBand::queue();
        drop(band);
        let after = after.wait();
        assert_eq!(ioc.get("REC.PACT"), "0");
        drop(after);
        ioc.put("REC", "VAL", "6");
        ioc.until("REC.PACT", "0").await;
        assert_eq!(*ioc.writes.lock().unwrap(), [b"6a"]);
    });
}

#[test]
fn starts_no_run_of_its_own() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let ioc = ioc("p { event(4); out \"%d\"; }", &output(), true, |_| {}).await;
        wait_until("the event's wait", || ioc.report("REC", WAITS));
        let band = LowBand::queue().wait();
        driver(&ioc, event);
        wait_until("the end", || ioc.report("REC", "AcceptInput"));
        ioc.db_put("REC", "SCAN", "Passive");
        let after = LowBand::queue();
        drop(band);
        drop(after.wait());
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC.PACT"), "0");
        assert!(!ioc.report("REC", WAITS));
    });
}
