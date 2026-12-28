//! A record's dynamic links are called in the order their circuit delivered
//! what they are called with, a put's completion behind the values its
//! processing posted: libca runs both on the circuit's thread as it reads.

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::mpsc::{Sender, channel};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::background::CallbackPriority;
use epics_base_rs::runtime::task::{
    Reactor, ioc_runtime_builder, sleep, spawn_blocking_background, timeout,
};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::swait::SwaitRecord;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::calink::install_calink_resolver;
use epics_ca_rs::protocol::ECA_NORMAL;
use epics_libcom_rs::runtime::time::deadline_from_now;
use fact_budget::FACT_BUDGET;
use raw_ca::scripted::Server;

struct Ioc {
    server: Arc<Server>,
    db: Arc<PvDatabase>,
}

impl Ioc {
    async fn new(server: Arc<Server>, records: &str) -> Self {
        let reactor = Reactor::current().expect("test runtime");
        let (sscan, make_sscan) = sscan_rs::sscan_record_factory();
        let (db, _) = IocBuilder::new()
            .register_record_type("swait", || Box::new(SwaitRecord::default()))
            .register_record_type(sscan, make_sscan)
            .register_link_type("ca", move |db| async move {
                install_calink_resolver(&db, reactor).await;
                Vec::new()
            })
            .db_string(records, &HashMap::new())
            .expect("the records")
            .build()
            .await
            .expect("an IOC");
        Self { server, db }
    }

    async fn put(&self, record: &str, field: &str) {
        self.write(record, field, EpicsValue::Short(1)).await;
    }

    async fn write(&self, record: &str, field: &str, value: EpicsValue) {
        let put = self
            .db
            .put_record_field_from_ca_no_notify(record, field, value);
        put.await.expect("a put");
    }

    async fn monitor(&self, field: &str) -> DbSubscription {
        let monitor = DbSubscription::subscribe(&self.db, field).await;
        monitor.expect("a monitor")
    }

    fn get(&self, field: &str) -> f64 {
        let value = self.db.get_pv(field).expect("a field");
        value.to_f64().expect("a number")
    }

    /// Answers the put to `P`, in one segment behind values of `name` up to
    /// `last`: many, so that a completion not behind them comes among them.
    async fn put_posts(&self, name: &str, last: f64) {
        let mut circuit = self.server.written("P").await;
        let put = circuit.written("P", ECA_NORMAL);
        let values = (0..200).rev().map(|ahead| last + f64::from(ahead));
        let values = values.map(|value| circuit.event(name, value));
        circuit.segment(values.chain([put]));
    }

    /// Answers a read of each of `names`, which are of one letter, behind an
    /// event with the value.
    async fn reads(&self, names: &str, value: f64) {
        let mut circuit = self.server.read(names).await;
        for name in names.chars().map(String::from) {
            let event = circuit.event(&name, value);
            let read = circuit.read(&name, value);
            circuit.segment([event, read]);
        }
    }

    async fn until(&self, field: &str, is: impl Fn(f64) -> bool) {
        let deadline = deadline_from_now(FACT_BUDGET);
        while !is(self.get(field)) {
            assert!(Instant::now() < deadline, "{field}={}", self.get(field));
            sleep(Duration::from_millis(1)).await;
        }
    }
}

/// The next values `monitor` brings.
async fn next<const N: usize>(monitor: &mut DbSubscription) -> [f64; N] {
    let mut values = [0.0; N];
    for value in &mut values {
        let event = timeout(FACT_BUDGET, monitor.recv_f64()).await;
        *value = event.expect("an event").expect("a value");
    }
    values
}

/// Holds the callbacks of every record of `PRIO` LOW until dropped.
fn hold_low_band() -> Sender<()> {
    let (running_tx, running) = channel();
    let (hold, held) = channel();
    drop(spawn_blocking_background(
        CallbackPriority::Low,
        move |_| {
            running_tx.send(()).unwrap();
            let _ = held.recv();
        },
    ));
    running.recv_timeout(FACT_BUDGET).unwrap();
    hold
}

/// Runs `body` with an IOC of `records`, in a process of its own.
fn with_ioc(records: &str, body: impl AsyncFnOnce(&Ioc)) {
    with_server(async |server| body(&Ioc::new(server, records).await).await);
}

fn with_server(body: impl AsyncFnOnce(Arc<Server>)) {
    with_reconnect(None, body);
}

/// [`with_server`], which sends `value` behind a channel's reconnect.
fn with_reconnect(value: Option<(&'static str, f64)>, body: impl AsyncFnOnce(Arc<Server>)) {
    with_started(Server::start(value), body);
}

fn with_started(server: Option<Arc<Server>>, body: impl AsyncFnOnce(Arc<Server>)) {
    let Some(server) = server else {
        return;
    };
    let runtime = ioc_runtime_builder().build().expect("the IOC's runtime");
    runtime.block_on(body(server));
}

/// The record behind a wait record's output reads what the put's processing
/// posted.
#[test]
fn a_wait_records_output_is_done_behind_the_values_it_posted() {
    const RECORDS: &str = r#"
        record(swait, "SW") {
          field(CALC, "1") field(OUTN, "P") field(OOPT, "Every Time") field(FLNK, "BEHIND")
        }
        record(swait, "BEHIND") { field(CALC, "A") field(INAN, "A") field(FLNK, "RUNS") }
        record(calc, "RUNS") { field(CALC, "VAL+1") }
    "#;
    const PV_OK: f64 = 0.0;
    with_ioc(RECORDS, async |ioc| {
        ioc.until("SW.OUTV", |v| v == PV_OK).await;
        ioc.until("BEHIND.INAV", |v| v == PV_OK).await;
        drop(ioc.server.monitored("A").await);
        ioc.put("SW", "PROC").await;
        ioc.put_posts("A", 5.0).await;
        ioc.until("RUNS", |runs| runs == 1.0).await;
        assert_eq!(ioc.get("BEHIND"), 5.0);
    });
}

/// The same with the completion of a higher `PRIO` than the record behind it,
/// whose own callbacks are all still to come.
#[test]
fn a_record_of_a_lower_priority_reads_what_came_before_the_completion() {
    const RECORDS: &str = r#"
        record(swait, "SW") {
          field(CALC, "1") field(OUTN, "P") field(OOPT, "Every Time") field(FLNK, "BEHIND")
          field(PRIO, "HIGH")
        }
        record(swait, "BEHIND") { field(CALC, "A") field(INAN, "A") field(FLNK, "RUNS") }
        record(calc, "RUNS") { field(CALC, "VAL+1") }
    "#;
    const PV_OK: f64 = 0.0;
    with_ioc(RECORDS, async |ioc| {
        ioc.until("SW.OUTV", |v| v == PV_OK).await;
        ioc.until("BEHIND.INAV", |v| v == PV_OK).await;
        drop(ioc.server.monitored("A").await);
        let held = hold_low_band();
        ioc.put("SW", "PROC").await;
        ioc.put_posts("A", 5.0).await;
        ioc.until("RUNS", |runs| runs == 1.0).await;
        assert_eq!(ioc.get("BEHIND"), 5.0);
        drop(held);
    });
}

/// A positioner's readback is the last its circuit delivered, for whoever
/// reads it behind another record's completion.
#[test]
fn a_scan_of_a_lower_priority_holds_the_position_from_before_the_completion() {
    const RECORDS: &str = r#"
        record(swait, "SW") {
          field(CALC, "1") field(OUTN, "P") field(OOPT, "Every Time") field(FLNK, "BEHIND")
          field(PRIO, "HIGH")
        }
        record(sscan, "S") { field(MPTS, "10") field(P1PV, "A") }
        record(calc, "BEHIND") { field(CALC, "A") field(INPA, "S.P1CV") field(FLNK, "RUNS") }
        record(calc, "RUNS") { field(CALC, "VAL+1") }
    "#;
    const PV_OK: f64 = 0.0;
    with_ioc(RECORDS, async |ioc| {
        ioc.until("SW.OUTV", |v| v == PV_OK).await;
        ioc.until("S.P1NV", |v| v == PV_OK).await;
        drop(ioc.server.monitored("A").await);
        let held = hold_low_band();
        ioc.put("SW", "PROC").await;
        ioc.put_posts("A", 5.0).await;
        ioc.until("RUNS", |runs| runs == 1.0).await;
        assert_eq!(ioc.get("BEHIND"), 5.0);
        drop(held);
    });
}

/// A scan whose last positioner put is done holds the position it posted.
#[test]
fn a_scans_positioner_is_done_behind_the_position_it_posted() {
    const RECORDS: &str = r#"
        record(sscan, "S") {
          field(MPTS, "10") field(NPTS, "2") field(P1PV, "P") field(P1SP, "1") field(P1EP, "3")
          field(FLNK, "ENDS")
        }
        record(calc, "ENDS") { field(CALC, "A") field(INPA, "S.P1CV") }
    "#;
    with_ioc(RECORDS, async |ioc| {
        ioc.put("S", "EXSC").await;
        {
            let mut circuit = ioc.server.read("P").await;
            let read = circuit.read("P", 0.0);
            circuit.segment([read]);
        }
        ioc.put_posts("P", 1.0).await;
        ioc.put_posts("P", 3.0).await;
        ioc.until("ENDS", |ends| ends != 0.0).await;
        assert_eq!(ioc.get("ENDS"), 3.0);
    });
}

/// A scan that puts to a link whose disconnect it has not been told of ends
/// with that put's failure: it does not go on without the put.
#[test]
fn a_put_before_the_disconnect_is_announced_ends_the_scan() {
    const RECORDS: &str = r#"
        record(sscan, "S") {
          field(MPTS, "10") field(NPTS, "1") field(BSPV, "b") field(T1PV, "P")
        }
    "#;
    // On the circuit of `b`, which the name server's is not.
    let last = LAST.replace(r#""L""#, r#""l""#);
    const PV_OK: f64 = 0.0;
    const BEFORE_SCAN: f64 = 2.0;
    with_ioc(&[RECORDS, &last].concat(), async |ioc| {
        for field in ["S.BSNV", "S.T1NV", "LAST.INAV"] {
            ioc.until(field, |v| v == PV_OK).await;
        }
        let held = hold_low_band();
        ioc.put("S", "EXSC").await;
        ioc.until("S.FAZE", |faze| faze == BEFORE_SCAN).await;
        // Asked for behind the connect that `INAV` tells of; the stall holds it.
        drop(ioc.server.monitored("l").await);
        // `b` stays without a connection.
        let _stall = ioc.server.stall('b');
        {
            let circuit = ioc.server.monitored("l").await;
            circuit.segment([circuit.disconnect("b"), circuit.event("l", 1.0)]);
        }
        ioc.until("LAST", |last| last == 1.0).await;
        drop(held);
        ioc.until("S.EXSC", |exsc| exsc == 0.0).await;
        assert_eq!((ioc.get("S.ALRT"), ioc.get("S.CPT")), (1.0, 0.0));
    });
}

/// A scan started in an outage runs once each of its links has said that it
/// is back, not at the first that says so, and has the value of each.
#[test]
fn a_scan_started_in_an_outage_waits_for_each_of_its_links() {
    with_server(async |server| _ = scan_from_an_outage(server, |_| ()).await);
}

/// A trigger whose server leaves its connect's control get unanswered is
/// waited for until its client would have given up a dead one, and no longer.
#[test]
fn a_scan_started_in_an_outage_runs_with_a_trigger_that_is_not_answered() {
    let server = Server::start_with(&[("EPICS_CA_CONN_TMO", "1")], None);
    with_started(server, async |server| {
        let waited = scan_from_an_outage(server, |server| server.mute("P")).await;
        assert!(waited > Duration::from_secs(6), "{waited:?}");
    });
}

/// The last link to say that it is back may be one that is never `PV_OK`.
#[test]
fn a_scan_started_in_an_outage_runs_with_a_last_trigger_it_may_only_write() {
    const RECORDS: &str = r#"
        record(sscan, "S") { field(NPTS, "1") field(D01PV, "A") field(T1PV, "p") }
        record(swait, "UP") { field(INAN, "q") }
    "#;
    const PV_OK: f64 = 0.0;
    const PV_NO_WRITE: f64 = 4.0;
    const SCAN_PENDING: f64 = 13.0;
    with_server(async |server| {
        server.deny("p");
        let ioc = Ioc::new(server, RECORDS).await;
        ioc.until("S.D01NV", |v| v == PV_OK).await;
        ioc.until("S.T1NV", |v| v < PV_NO_WRITE).await;
        for name in ["A", "q"] {
            drop(ioc.server.monitored(name).await);
        }
        let [first, second] = ['A', 'q'].map(|name| ioc.server.stall(name));
        for (monitored, names) in [("A", ["A"].as_slice()), ("q", &["p", "q"])] {
            let circuit = ioc.server.monitored(monitored).await;
            circuit.segment(names.iter().map(|name| circuit.disconnect(name)));
        }
        ioc.until("S.D01NV", |v| v != PV_OK).await;
        ioc.until("S.T1NV", |v| v >= PV_NO_WRITE).await;
        ioc.put("S", "EXSC").await;
        ioc.until("S.FAZE", |faze| faze == SCAN_PENDING).await;

        drop(first);
        drop(ioc.server.reconnected("A").await);
        ioc.reads("A", 5.0).await;
        ioc.until("S.D01NV", |v| v == PV_OK).await;
        assert_eq!(ioc.get("S.FAZE"), SCAN_PENDING);
        drop(second);
        let mut circuit = ioc.server.written("p").await;
        let put = circuit.written("p", ECA_NORMAL);
        circuit.segment([put]);
    });
}

/// A server that dies behind its connects starts no scan.
#[test]
fn a_scan_started_in_an_outage_waits_for_a_server_that_dies_at_once() {
    const RECORDS: &str = r#"
        record(sscan, "S") { field(NPTS, "1") field(D01PV, "a") field(T1PV, "P") }
        record(swait, "UP") { field(INAN, "L") }
    "#;
    const PV_OK: f64 = 0.0;
    const SCAN_PENDING: f64 = 13.0;
    const UP: [&str; 3] = ["S.D01NV", "S.T1NV", "UP.INAV"];
    let server = Server::start_with(&[("EPICS_CA_CONN_TMO", "1")], None);
    with_started(server, async |server| {
        let ioc = Ioc::new(server, RECORDS).await;
        for link in UP {
            ioc.until(link, |v| v == PV_OK).await;
        }
        for name in ["L", "a"] {
            drop(ioc.server.monitored(name).await);
        }
        let stalls = ['L', 'a'].map(|name| ioc.server.stall(name));
        for (monitored, names) in [("L", ["P", "L"].as_slice()), ("a", &["a"])] {
            let circuit = ioc.server.monitored(monitored).await;
            circuit.segment(names.iter().map(|name| circuit.disconnect(name)));
        }
        for link in UP {
            ioc.until(link, |v| v != PV_OK).await;
        }
        ioc.put("S", "EXSC").await;
        ioc.until("S.FAZE", |faze| faze == SCAN_PENDING).await;

        ioc.server.mute("P");
        drop(stalls);
        for names in ["L", "a"] {
            drop(ioc.server.reconnected(names).await);
            ioc.reads(names, 5.0).await;
        }
        for link in ["UP.INAV", "S.D01NV"] {
            ioc.until(link, |v| v == PV_OK).await;
        }
        let _dead = ioc.server.stall('P');
        ioc.until("UP.INAV", |v| v != PV_OK).await;
        assert_eq!(ioc.get("S.FAZE"), SCAN_PENDING);
    });
}

/// Starts a scan while both servers are away, which come back as `back` makes
/// them, and returns how long after that its trigger `P` came.
async fn scan_from_an_outage(server: Arc<Server>, back: impl FnOnce(&Server)) -> Duration {
    const RECORDS: &str = r#"
        record(sscan, "S") {
          field(MPTS, "10") field(NPTS, "1") field(T1PV, "P") field(FLNK, "RUNS")
          field(D01PV, "A") field(D02PV, "B") field(D03PV, "D") field(D04PV, "a")
        }
        record(calc, "RUNS") { field(CALC, "VAL+1") }
    "#;
    const DETECTORS: [&str; 4] = ["S.D01NV", "S.D02NV", "S.D03NV", "S.D04NV"];
    const PV_OK: f64 = 0.0;
    const PV_NO_WRITE: f64 = 4.0;
    const SCAN_PENDING: f64 = 13.0;
    let ioc = Ioc::new(server, &[RECORDS, LAST].concat()).await;
    for field in DETECTORS.iter().chain(&["LAST.INAV"]) {
        ioc.until(field, |v| v == PV_OK).await;
    }
    ioc.until("S.T1NV", |v| v < PV_NO_WRITE).await;
    for names in ["ABD", "a"] {
        drop(ioc.server.monitored(names).await);
    }
    let stalls = ['A', 'a'].map(|name| ioc.server.stall(name));
    for (monitored, names) in [("ABD", &["A", "B", "D", "P"][..]), ("a", &["a"])] {
        let circuit = ioc.server.monitored(monitored).await;
        circuit.segment(names.iter().map(|name| circuit.disconnect(name)));
    }
    for field in DETECTORS {
        ioc.until(field, |v| v != PV_OK).await;
    }
    ioc.until("S.T1NV", |v| v >= PV_NO_WRITE).await;
    ioc.put("S", "EXSC").await;
    ioc.until("S.FAZE", |faze| faze == SCAN_PENDING).await;

    let held = hold_low_band();
    back(&ioc.server);
    let up = Instant::now();
    drop(stalls);
    for names in ["a", "ABD"] {
        drop(ioc.server.reconnected(names).await);
        ioc.reads(names, 5.0).await;
    }
    {
        let circuit = ioc.server.monitored("L").await;
        circuit.segment([circuit.event("L", 1.0)]);
    }
    ioc.until("LAST", |last| last == 1.0).await;
    drop(held);
    let triggered = {
        let mut circuit = ioc.server.written("P").await;
        let put = circuit.written("P", ECA_NORMAL);
        circuit.segment([put]);
        up.elapsed()
    };
    for names in ["ABD", "a"] {
        ioc.reads(names, 5.0).await;
    }
    ioc.until("RUNS", |runs| runs == 1.0).await;
    assert_eq!(
        ["S.D01CV", "S.D02CV", "S.D03CV", "S.D04CV"].map(|value| ioc.get(value)),
        [5.0; 4]
    );
    triggered
}

/// Of a higher `PRIO` than the records under test: `LAST` is 1 once the
/// circuit delivered `L`, and all that came before it.
const LAST: &str = r#"
    record(swait, "LAST") {
      field(CALC, "A") field(INAN, "L") field(INAP, "1") field(SCAN, "I/O Intr") field(PRIO, "HIGH")
    }
"#;

/// Each callback has the value it was called for, not the link's latest: a
/// record of I/O Intr processes with each, and a positioner posts each.
#[test]
fn callbacks_that_waited_bring_their_own_values() {
    const RECORDS: &str = r#"
        record(swait, "SW") {
          field(CALC, "VAL*10+A") field(INAN, "A") field(INAP, "1") field(SCAN, "I/O Intr")
        }
        record(sscan, "S") { field(MPTS, "10") field(P1PV, "B") }
    "#;
    const PV_OK: f64 = 0.0;
    with_ioc(&[RECORDS, LAST].concat(), async |ioc| {
        for field in ["SW.INAV", "S.P1NV", "LAST.INAV"] {
            ioc.until(field, |v| v == PV_OK).await;
        }
        let mut position = ioc.monitor("S.P1CV").await;
        {
            let circuit = ioc.server.monitored("AB").await;
            circuit.segment(["A", "B"].map(|name| circuit.event(name, 9.0)));
        }
        while next(&mut position).await != [9.0] {}
        ioc.until("SW", |v| v == 9.0).await;
        let held = hold_low_band();
        {
            let circuit = ioc.server.monitored("ABL").await;
            let values = [1.0, 2.0, 3.0].map(|value| {
                let both = ["A", "B"].map(|name| circuit.event(name, value));
                both.concat()
            });
            circuit.segment(values.into_iter().chain([circuit.event("L", 1.0)]));
        }
        ioc.until("LAST", |last| last == 1.0).await;
        drop(held);
        ioc.until("SW", |v| v >= 9000.0).await;
        assert_eq!(ioc.get("SW"), 9123.0);
        assert_eq!(next(&mut position).await, [1.0, 2.0, 3.0]);
    });
}

/// An outage that is over when its callback has its turn is announced.
#[test]
fn an_outage_shows_after_its_end() {
    const RECORDS: &str = r#"
        record(swait, "SW") { field(CALC, "A") field(INAN, "A") }
        record(sscan, "S") { field(MPTS, "10") field(P1PV, "B") }
    "#;
    const PV_OK: f64 = 0.0;
    const SWAIT_PV_NC: f64 = 1.0;
    with_ioc(&[RECORDS, LAST].concat(), async |ioc| {
        for field in ["SW.INAV", "S.P1NV", "LAST.INAV"] {
            ioc.until(field, |v| v == PV_OK).await;
        }
        let mut input = ioc.monitor("SW.INAV").await;
        let mut positioner = ioc.monitor("S.P1NV").await;
        let held = hold_low_band();
        {
            let circuit = ioc.server.monitored("AB").await;
            circuit.segment(["A", "B"].map(|name| circuit.disconnect(name)));
        }
        {
            let circuit = ioc.server.reconnected("AB").await;
            circuit.segment([circuit.event("L", 1.0)]);
        }
        ioc.until("LAST", |last| last == 1.0).await;
        drop(held);
        assert_eq!(next(&mut input).await, [SWAIT_PV_NC, PV_OK]);
        assert_ne!(next(&mut positioner).await, [PV_OK]);
        ioc.until("S.P1NV", |v| v == PV_OK).await;
    });
}

/// A record its input scans reads the input again after a restart of its
/// server, though the value is the old one and comes ahead of the connect's
/// announcement: once told as it happens, once with every callback waiting.
#[test]
fn a_restarts_first_value_scans_the_record_behind_the_connect() {
    const RECORDS: &str = r#"
        record(swait, "SW") {
          field(CALC, "A") field(INAN, "A") field(INAP, "1") field(SCAN, "I/O Intr")
        }
    "#;
    const INVALID: f64 = 3.0;
    with_reconnect(Some(("A", 5.0)), async |server| {
        let ioc = Ioc::new(server, &[RECORDS, LAST].concat()).await;
        {
            let circuit = ioc.server.monitored("A").await;
            circuit.segment([circuit.event("A", 5.0)]);
        }
        ioc.until("SW", |v| v == 5.0).await;
        ioc.until("LAST.INAV", |v| v == 0.0).await;
        let mut severity = ioc.monitor("SW.SEVR").await;
        for (round, waiting) in [(1.0, false), (2.0, true)] {
            let held = waiting.then(hold_low_band);
            {
                let circuit = ioc.server.monitored("A").await;
                circuit.segment([circuit.disconnect("A")]);
            }
            {
                let mut circuit = ioc.server.read("A").await;
                let behind = [circuit.read("A", 9.0), circuit.event("L", round)];
                circuit.segment(behind);
            }
            ioc.until("LAST", |v| v == round).await;
            drop(held);
            assert_eq!(next(&mut severity).await, [INVALID, 0.0]);
            assert_eq!(ioc.get("SW"), 5.0);
        }
    });
}

/// A channel that comes back with no right to read scans its record when the
/// right is back.
#[test]
fn a_restart_without_the_right_to_read_scans_the_record_when_it_is_back() {
    const RECORDS: &str = r#"
        record(swait, "SW") {
          field(CALC, "A") field(INAN, "A") field(INAP, "1") field(SCAN, "I/O Intr")
        }
    "#;
    with_ioc(RECORDS, async |ioc| {
        ioc.until("SW.INAV", |v| v == 0.0).await;
        let mut input = ioc.monitor("SW.INAV").await;
        ioc.server.deny("A");
        {
            let circuit = ioc.server.monitored("A").await;
            circuit.segment([circuit.disconnect("A")]);
        }
        assert_ne!(next(&mut input).await, [0.0]);
        ioc.until("SW.INAV", |v| v == 0.0).await;
        {
            let circuit = ioc.server.reconnected("A").await;
            circuit.segment([circuit.rights("A", 3), circuit.event("A", 6.0)]);
        }
        ioc.until("SW", |v| v == 6.0).await;
        assert_eq!(ioc.get("SW.SEVR"), 0.0);
    });
}

/// A pass at the start of the IOC that read its input's first value puts,
/// though the input's callback still waits.
#[test]
fn a_first_value_is_put_before_its_callback() {
    const RECORDS: &str = r#"
        record(swait, "SW") {
          field(CALC, "A") field(INAN, "a") field(OUTN, "P") field(OOPT, "Every Time")
        }
    "#;
    const PV_OK: f64 = 0.0;
    with_server(async |server| {
        let stall = server.stall('a');
        let ioc = Ioc::new(
            server.clone(),
            &[RECORDS, &LAST.replace("\"L\"", "\"l\"")].concat(),
        )
        .await;
        ioc.until("SW.OUTV", |v| v == PV_OK).await;
        let held = hold_low_band();
        drop(stall);
        {
            let circuit = ioc.server.monitored("al").await;
            circuit.segment([circuit.event("l", 1.0)]);
        }
        ioc.until("LAST", |last| last == 1.0).await;
        ioc.put("SW", "PROC").await;
        drop(ioc.server.written("P").await);
        drop(held);
    });
}

/// A link that has connected is read and written before the record's search
/// callback had its turn.
#[test]
fn a_link_is_used_before_its_connection_is_announced() {
    const RECORDS: &str = r#"
        record(swait, "SW") {
          field(CALC, "1") field(OUTN, "P") field(OOPT, "Every Time") field(FLNK, "BEHIND")
          field(PRIO, "HIGH")
        }
        record(swait, "BEHIND") { field(CALC, "A") field(FLNK, "RUNS") }
        record(calc, "RUNS") { field(CALC, "VAL+1") }
        record(swait, "OUT") { field(CALC, "1") field(OOPT, "Every Time") field(FLNK, "NOPUT") }
        record(calc, "NOPUT") { field(CALC, "VAL+1") }
    "#;
    const PV_OK: f64 = 0.0;
    with_ioc(RECORDS, async |ioc| {
        ioc.until("SW.OUTV", |v| v == PV_OK).await;
        let held = hold_low_band();
        let name = |name: &str| EpicsValue::String(name.into());
        ioc.write("BEHIND", "INAN", name("A")).await;
        drop(ioc.server.monitored("A").await);
        ioc.put("SW", "PROC").await;
        ioc.put_posts("A", 5.0).await;
        ioc.until("RUNS", |runs| runs == 1.0).await;
        assert_eq!(ioc.get("BEHIND"), 5.0);

        ioc.write("OUT", "OUTN", name("Q")).await;
        // Forwards at once while it has no connection to put to.
        let deadline = deadline_from_now(FACT_BUDGET);
        let mut without = -1.0;
        while ioc.get("NOPUT") != without {
            assert!(Instant::now() < deadline, "OUT puts nothing");
            without = ioc.get("NOPUT");
            sleep(Duration::from_millis(1)).await;
            ioc.put("OUT", "PROC").await;
        }
        drop(ioc.server.written("Q").await);
        drop(held);
    });
}
