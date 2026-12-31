//! An `@init` after iocInit that has read a value clears the record's alarm,
//! and the record's next cycle tells its monitors. One that has read none
//! leaves the alarm to that cycle.

use std::time::{Duration, Instant};

use asyn_rs::port_handle::PortHandle;
use asyn_rs::request::RequestOp;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::{sleep, test_block_on};
use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::pv::MonitorEvent;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::types::WallTime;
use epics_libcom_rs::runtime::time::deadline_from_now;
use fact_budget::FACT_BUDGET;

use super::a_driver_callback_waits_for_no_record::{Ioc, ioc, reconnect, wait_until};
use super::a_reconnect_owes_an_init::{go_on, piece, polls, sent};

/// The device answers what is behind `Q`: `S` to the record, whose `in` takes
/// what begins with 5, and `I` to its `@init`.
const COMMON: &str = r#"
record(calc, "N") { field(CALC, "VAL+1") }
record(calc, "T") { }
record(longin, "L") { field(VAL, "2") }
record(stringin, "S") { field(VAL, "9") }
record(stringin, "I") { field(VAL, "7") }
"#;
const PASSIVE: &str = r#"
record(stringin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(FLNK, "N") }
"#;
const IO_INTR: &str = r#"
record(stringin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "N") }
"#;
const READS: &str = "@init { out \"Q%(I)s\"; in \"%s\"; }";
const SENDS: &str = "@init { out \"I\"; }";
/// There is no output for the first line's `L`.
const LISTENS: &str = "in \"%s\"; out \"%(L){A|B}\";";
const ALARM: EventMask = EventMask::ALARM;

fn with_settings(protocol: &str) -> String {
    let times = "Terminator = LF; PollPeriod = 100000; LockTimeout = 100000; \
        WriteTimeout = 100000; ReplyTimeout = 100000; ReadTimeout = 100000;";
    format!("{times} p {{ {protocol} }}")
}

fn with_ioc(record: &str, protocol: &str, go: impl AsyncFnOnce(&Ioc)) {
    let protocol = with_settings(protocol);
    test_block_on(async {
        go(&ioc(&protocol, &format!("{COMMON}{record}"), true, |_| {}).await).await;
    });
}

/// The events of one field from now on.
struct Monitor(DbSubscription);

impl Monitor {
    async fn of(ioc: &Ioc, pv: &str) -> Self {
        let mask = (EventMask::VALUE | EventMask::LOG | ALARM).bits();
        let events = DbSubscription::subscribe_with_mask(&ioc.db, pv, 0, mask);
        let mut monitor = Self(events.await.unwrap());
        monitor.others().await;
        monitor
    }

    async fn event(&mut self) -> MonitorEvent {
        let end = deadline_from_now(FACT_BUDGET);
        loop {
            if let Ok(event) = self.0.try_recv_event() {
                return event;
            }
            assert!(Instant::now() < end, "no event came");
            sleep(Duration::from_millis(1)).await;
        }
    }

    async fn next(&mut self) -> (String, EventMask) {
        let event = self.event().await;
        (text(&event), event.mask())
    }

    async fn is_told(&mut self, value: &str) {
        assert_eq!(self.next().await.0, value);
    }

    /// What there is without a wait for it.
    async fn others(&mut self) -> Vec<String> {
        // absence-window: the posts of what the caller has seen are out
        sleep(Duration::from_millis(50)).await;
        std::iter::from_fn(|| self.0.try_recv_event().ok())
            .map(|event| text(&event))
            .collect()
    }
}

fn text(event: &MonitorEvent) -> String {
    event.value().as_value().unwrap().text_g()
}

fn time(ioc: &Ioc, record: &str) -> WallTime {
    ioc.db.get_record(record).unwrap().read().common.time
}

fn is_over(ioc: &Ioc) {
    wait_until("the end of the run", || {
        ioc.report("REC", "active command=none ")
    });
}

/// `REC` is INVALID by a reply that is not to be: its first cycle.
async fn is_refused(ioc: &Ioc) {
    ioc.put("REC", "PROC", "1");
    ioc.until("N", "1").await;
    assert_eq!(ioc.get("REC.SEVR"), "3");
}

/// `REC` hears lines and is INVALID by the first.
async fn is_refused_at_a_line(ioc: &Ioc) {
    piece(ioc, "7\n");
    ioc.until("N", "1").await;
    assert_eq!(ioc.get("REC.SEVR"), "3");
    ioc.put("L", "VAL", "0");
}

/// `REC` is INVALID, its device lost and back, and the same line comes.
fn is_away_and_back(init: &str, sends: &str, before: &str) {
    with_ioc(IO_INTR, &format!("{LISTENS} {init}"), async |ioc| {
        is_refused_at_a_line(ioc).await;
        let (mut value, mut severity) = (
            Monitor::of(ioc, "REC").await,
            Monitor::of(ioc, "REC.SEVR").await,
        );
        ioc.driver(reconnect);
        sent(ioc, &format!("{sends} {sends}"));
        polls(ioc);
        assert_eq!(ioc.get("REC.SEVR"), before);
        piece(ioc, "7\n");
        ioc.until("N", "2").await;
        severity.is_told("0").await;
        assert_eq!(value.next().await, ("7".into(), ALARM));
        assert_eq!(
            (severity.others().await, value.others().await),
            (vec![], vec![])
        );
    });
}

#[test]
fn a_device_that_was_away() {
    if crate::common::ran_in_own_process() {
        return;
    }
    is_away_and_back(READS, "Q7", "0");
}

#[test]
fn a_device_that_was_away_and_is_only_told() {
    if crate::common::ran_in_own_process() {
        return;
    }
    is_away_and_back(SENDS, "I", "3");
}

/// Its cycles have the same value and no alarm left to show the end of.
#[test]
fn a_scanned_record() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let run = format!("out \"Q%(S)s\"; in \"5%s\"; {READS}");
    with_ioc(PASSIVE, &run, async |ioc| {
        is_refused(ioc).await;
        let mut severity = Monitor::of(ioc, "REC.SEVR").await;
        ioc.put("S", "VAL", "57");
        ioc.put("REC", "SCAN", "1 second");
        ioc.driver(reconnect);
        severity.is_told("0").await;
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC"), "7");
        assert_eq!(severity.others().await, [""; 0]);
    });
}

/// The records' own `@init` runs before there is a client.
#[test]
fn the_records_start_with_no_alarm() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(PASSIVE, &format!("out \"%s\"; {READS}"), async |ioc| {
        let fields = ["REC", "REC.SEVR", "REC.UDF", "N"].map(|field| ioc.get(field));
        assert_eq!(fields, ["7", "0", "0", "0"]);
        assert_eq!(time(ioc, "REC"), time(ioc, "S"));
        let mut severity = Monitor::of(ioc, "REC.SEVR").await;
        ioc.put("REC", "PROC", "1");
        ioc.until("N", "1").await;
        assert_eq!(severity.others().await, [""; 0]);
    });
}

/// A cycle of the record begun meanwhile shows the end itself.
#[test]
fn a_cycle_begun_in_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let run = "out \"Q%(S)s\"; in \"5%s\";";
    with_ioc(PASSIVE, run, async |ioc| {
        is_refused(ioc).await;
        let mut severity = Monitor::of(ioc, "REC.SEVR").await;
        ioc.put("S", "VAL", "57");
        let init = "@init { out \"Q%(I)s\"; in \"%s\"; event(4) 100000; }";
        let protocol = with_settings(&format!("{run} {init}"));
        let reload = ioc.reload("REC", &protocol, "active command=event ");
        ioc.put("REC", "PROC", "1");
        assert_eq!((&*ioc.get("REC.SEVR"), &*ioc.get("N")), ("3", "1"));
        go_on(ioc);
        reload.output();
        ioc.until("N", "2").await;
        sent(ioc, "Q9 Q7 Q57");
        assert_eq!(ioc.get("REC"), "7");
        severity.is_told("0").await;
        assert_eq!(severity.others().await, [""; 0]);
    });
}

/// `REC` of the type and with the fields of `record` is in alarm as `raise`
/// has made it, and its `@init` reads `reply` into `field`: nobody is told.
/// The answer to its next cycle is `next`, and what that tells is the value
/// and the severity of `told`.
fn is_told_by_its_next_cycle(
    record: &str,
    [format, reply, field]: [&str; 3],
    raise: impl AsyncFnOnce(&Ioc),
    next: &str,
    told: [&str; 2],
) {
    let record = format!(
        "record({record} field(DTYP, \"stream\") field(FLNK, \"N\")
            field(INP, \"@p.proto p DEV 0\") }}"
    );
    let init = format!("@init {{ out \"Q%(I)s\"; in \"{format}\"; }}");
    let protocol = format!("out \"Q%(S)s\"; in \"5{format}\"; {init}");
    with_ioc(&record, &protocol, async |ioc| {
        raise(ioc).await;
        let (mut value, mut severity) = (
            Monitor::of(ioc, "REC").await,
            Monitor::of(ioc, "REC.SEVR").await,
        );
        let (cycles, processed) = (ioc.get("N"), time(ioc, "REC"));
        ioc.put("I", "VAL", reply);
        ioc.driver(reconnect);
        ioc.until(field, reply).await;
        is_over(ioc);
        assert_eq!(ioc.get("REC.SEVR"), "0");
        assert_eq!(
            (severity.others().await, value.others().await),
            (vec![], vec![])
        );
        assert_eq!((ioc.get("N"), time(ioc, "REC")), (cycles, processed));
        ioc.put("REC", "DISA", "0");
        ioc.put("S", "VAL", next);
        ioc.put("REC", "PROC", "1");
        assert_eq!(value.next().await.0, told[0]);
        severity.is_told(told[1]).await;
        assert_eq!(
            (severity.others().await, value.others().await),
            (vec![], vec![])
        );
    });
}

#[test]
fn a_passive_record() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let read = ["%s", "8", "REC"];
    is_told_by_its_next_cycle("stringin, \"REC\") {", read, is_refused, "58", ["8", "0"]);
}

/// The alarm is there again, and so it is told again.
#[test]
fn a_cycle_that_fails() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let read = ["%s", "8", "REC"];
    is_told_by_its_next_cycle("stringin, \"REC\") {", read, is_refused, "9", ["8", "3"]);
}

/// Only its cycle looks at the limits.
#[test]
fn a_value_beyond_a_limit() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let record = "ai, \"REC\") { field(HIHI, \"100\") field(HHSV, \"MAJOR\")";
    let read = ["%f", "200", "REC"];
    is_told_by_its_next_cycle(record, read, is_refused, "5200", ["200", "2"]);
}

/// Until its cycle converts what was read, VAL is the old one.
#[test]
fn a_value_to_convert() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let record = "ai, \"REC\") { field(LINR, \"SLOPE\") field(ESLO, \"0.1\")";
    let read = ["%d", "100", "REC.RVAL"];
    is_told_by_its_next_cycle(record, read, is_refused, "5100", ["10", "0"]);
}

/// Its device does not end this alarm.
#[test]
fn a_disabled_record() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let is_disabled = async |ioc: &Ioc| {
        ioc.put("REC", "DISA", "1");
        ioc.put("REC", "PROC", "1");
        ioc.until("REC.SEVR", "2").await;
    };
    let record = "stringin, \"REC\") { field(DISS, \"MAJOR\")";
    let read = ["%s", "8", "REC"];
    is_told_by_its_next_cycle(record, read, is_disabled, "58", ["8", "0"]);
}

#[test]
fn a_passive_record_whose_init_reads_nothing() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "@init { out \"Q%(I)s\"; in \"%*s\"; }";
    let protocol = format!("out \"Q%(S)s\"; in \"5%s\"; {init}");
    with_ioc(PASSIVE, &protocol, async |ioc| {
        ioc.put("S", "VAL", "57");
        ioc.put("REC", "PROC", "1");
        ioc.until("N", "1").await;
        ioc.put("S", "VAL", "9");
        ioc.put("REC", "PROC", "1");
        ioc.until("REC.SEVR", "3").await;
        let mut severity = Monitor::of(ioc, "REC.SEVR").await;
        ioc.driver(reconnect);
        sent(ioc, "Q7 Q57 Q9 Q7");
        is_over(ioc);
        assert_eq!((&*ioc.get("REC.SEVR"), &*ioc.get("REC.UDF")), ("3", "0"));
        ioc.put("S", "VAL", "57");
        ioc.put("REC", "PROC", "1");
        ioc.until("N", "3").await;
        severity.is_told("0").await;
        assert_eq!(severity.others().await, [""; 0]);
    });
}

#[test]
fn an_init_that_fails() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "@init { out \"Q%(I)s\"; in \"7%s\"; }";
    let protocol = format!("out \"Q%(S)s\"; in \"5%s\"; {init}");
    with_ioc(PASSIVE, &protocol, async |ioc| {
        is_refused(ioc).await;
        let mut severity = Monitor::of(ioc, "REC.SEVR").await;
        ioc.put("I", "VAL", "8");
        ioc.driver(reconnect);
        sent(ioc, "Q7 Q9 Q8");
        is_over(ioc);
        assert_eq!(ioc.get("REC.SEVR"), "3");
        assert_eq!(severity.others().await, [""; 0]);
    });
}

/// The value goes to another record, which its processing clears.
#[test]
fn a_value_for_another_record() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let other = r#"record(ao, "OTHER") { field(HIHI, "8") field(HHSV, "INVALID") }"#;
    let init = "@init { out \"Q%(I)s\"; in \"%(OTHER)f\"; }";
    let protocol = format!("out \"Q57\"; in \"%s\"; {init}");
    with_ioc(&format!("{PASSIVE}{other}"), &protocol, async |ioc| {
        ioc.put("OTHER", "VAL", "9");
        ioc.until("OTHER.SEVR", "3").await;
        let mut severity = Monitor::of(ioc, "OTHER.SEVR").await;
        ioc.driver(reconnect);
        severity.is_told("0").await;
        assert_eq!(severity.others().await, [""; 0]);
    });
}

/// Its read has cleared the alarm already.
#[test]
fn an_output_record() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let output = r#"
record(ao, "REC") { field(DTYP, "stream") field(OUT, "@p.proto p DEV 0")
    field(FLNK, "N") }
"#;
    let init = "@init { out \"Q%(I)s\"; in \"%f\"; }";
    let protocol = format!("out \"Q%(S)s\"; in \"5\"; {init}");
    with_ioc(output, &protocol, async |ioc| {
        is_refused(ioc).await;
        let (mut value, mut severity) = (
            Monitor::of(ioc, "REC").await,
            Monitor::of(ioc, "REC.SEVR").await,
        );
        ioc.driver(reconnect);
        severity.is_told("0").await;
        value.is_told("7").await;
        assert_eq!(
            (severity.others().await, value.others().await),
            (vec![], vec![])
        );
        assert_eq!(ioc.get("N"), "1");
    });
}

/// `REC` tells nothing until its next cycle, which tells the alarm's end
/// once; the one after has nothing to tell.
async fn is_told_once(ioc: &Ioc, severity: &mut Monitor) {
    ioc.until("REC.SEVR", "0").await;
    is_over(ioc);
    assert_eq!(severity.others().await, [""; 0]);
    let cycles: i32 = ioc.get("N").parse().unwrap();
    ioc.put("S", "VAL", "Q57");
    ioc.put("REC", "PROC", "1");
    severity.is_told("0").await;
    ioc.until("N", &(cycles + 1).to_string()).await;
    is_over(ioc);
    ioc.put("REC", "PROC", "1");
    ioc.until("N", &(cycles + 2).to_string()).await;
    assert_eq!(severity.others().await, [""; 0]);
}

/// `then` goes on once an `@init` has cleared the alarm of `REC`.
fn is_cleared(record: &str, then: impl AsyncFnOnce(&Ioc, &mut Monitor)) {
    let protocol = format!("out \"%(S)s\"; in \"5%s\"; {READS}");
    with_ioc(record, &protocol, async |ioc| {
        ioc.put("S", "VAL", "Q9");
        is_refused(ioc).await;
        let mut severity = Monitor::of(ioc, "REC.SEVR").await;
        ioc.driver(reconnect);
        ioc.until("REC.SEVR", "0").await;
        is_over(ioc);
        then(ioc, &mut severity).await;
    });
}

/// The next cycle but `between` tells it.
fn is_told_behind(record: &str, between: impl AsyncFnOnce(&Ioc, &mut Monitor)) {
    is_cleared(record, async |ioc, severity| {
        between(ioc, severity).await;
        is_told_once(ioc, severity).await;
    });
}

#[test]
fn a_second_init_before_a_cycle() {
    if crate::common::ran_in_own_process() {
        return;
    }
    is_told_behind(PASSIVE, async |ioc, _| {
        ioc.put("I", "VAL", "8");
        ioc.driver(reconnect);
        ioc.until("REC", "8").await;
    });
}

#[test]
fn a_device_lost_again_in_the_next_cycle() {
    if crate::common::ran_in_own_process() {
        return;
    }
    is_told_behind(PASSIVE, async |ioc, severity| {
        ioc.put("S", "VAL", "W");
        ioc.put("REC", "PROC", "1");
        sent(ioc, "Q7 Q9 Q7 W");
        ioc.driver(reconnect);
        severity.is_told("3").await;
    });
}

#[test]
fn a_record_disabled_before_its_next_cycle() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let record = PASSIVE.replace("field(FLNK", "field(DISS, \"MAJOR\") field(FLNK");
    is_told_behind(&record, async |ioc, severity| {
        ioc.put("REC", "DISA", "1");
        ioc.put("REC", "PROC", "1");
        severity.is_told("2").await;
        ioc.put("REC", "DISA", "0");
        ioc.driver(reconnect);
    });
}

/// The disabled cycle has told it.
#[test]
fn a_record_disabled_without_an_alarm() {
    if crate::common::ran_in_own_process() {
        return;
    }
    is_cleared(PASSIVE, async |ioc, severity| {
        ioc.put("REC", "DISA", "1");
        ioc.put("REC", "PROC", "1");
        severity.is_told("0").await;
        ioc.put("REC", "DISA", "0");
        ioc.put("S", "VAL", "Q57");
        ioc.put("REC", "PROC", "1");
        ioc.until("REC", "7").await;
        is_over(ioc);
        assert_eq!(severity.others().await, [""; 0]);
    });
}

/// The `@init` is the cycle's own run, on a port that answers in it.
#[test]
fn an_alarm_of_the_same_cycle() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let link = r#"
record(longin, "Z") { field(HIHI, "0") field(HHSV, "MAJOR") field(PINI, "YES") }
"#;
    let record = PASSIVE.replace("field(FLNK", "field(SDIS, \"Z MS\") field(FLNK");
    let records = format!("{COMMON}{link}{record}");
    let protocol = with_settings("in \"5%s\"; @init { in \"%s\"; }");
    let answers = |data: &'static [u8]| {
        move |port: &PortHandle| {
            let data = data.to_vec();
            port.submit_blocking(RequestOp::OctetWrite { data }, AsynUser::new(0))
                .unwrap();
        }
    };
    test_block_on(async {
        let ioc = &ioc(&protocol, &records, false, |port| answers(b"Q7\n")(port)).await;
        ioc.until("Z.SEVR", "2").await;
        ioc.driver(answers(b"Q9\n"));
        is_refused(ioc).await;
        let mut severity = Monitor::of(ioc, "REC.SEVR").await;
        ioc.driver(answers(b"Q8\n"));
        ioc.put("REC", "PROC", "2");
        severity.is_told("2").await;
        assert_eq!((&*ioc.get("REC"), &*ioc.get("REC.SEVR")), ("8", "2"));
        assert_eq!(severity.others().await, [""; 0]);
    });
}

#[test]
fn a_record_with_no_alarm() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = format!("out \"Q%(S)s\"; in \"5%s\"; {READS}");
    with_ioc(PASSIVE, &protocol, async |ioc| {
        ioc.put("S", "VAL", "57");
        ioc.put("REC", "PROC", "1");
        ioc.until("N", "1").await;
        let mut severity = Monitor::of(ioc, "REC.SEVR").await;
        ioc.put("I", "VAL", "8");
        ioc.driver(reconnect);
        ioc.until("REC", "8").await;
        is_over(ioc);
        ioc.put("REC", "PROC", "1");
        ioc.until("N", "2").await;
        assert_eq!(severity.others().await, [""; 0]);
    });
}
