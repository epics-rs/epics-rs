//! A record's dynamic links are called in the order their circuit delivered
//! what they are called with, a put's completion behind the values its
//! processing posted: libca runs both on the circuit's thread as it reads.

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering::SeqCst};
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
use epics_libcom_rs::runtime::log::{errlog_add_listener, errlog_flush};
use epics_libcom_rs::runtime::time::deadline_from_now;
use fact_budget::FACT_BUDGET;
use raw_ca::scripted::{Server, Stall};

pub(super) const PV_OK: f64 = 0.0;
const NO_PV: f64 = 1.0;
const PV_NC: f64 = 6.0;
const IDLE: f64 = 0.0;
const INIT_SCAN: f64 = 1.0;
const SCAN_PENDING: f64 = 13.0;

pub(super) struct Ioc {
    pub(super) server: Arc<Server>,
    pub(super) db: Arc<PvDatabase>,
}

impl Ioc {
    pub(super) async fn new(server: Arc<Server>, records: &str) -> Self {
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

    pub(super) async fn put(&self, record: &str, field: &str) {
        self.write(record, field, EpicsValue::Short(1)).await;
    }

    async fn name(&self, record: &str, field: &str, pv: &str) {
        let value = EpicsValue::String(pv.into());
        self.write(record, field, value).await;
    }

    pub(super) async fn write(&self, record: &str, field: &str, value: EpicsValue) {
        let put = self
            .db
            .put_record_field_from_ca_no_notify(record, field, value);
        put.await.expect("a put");
    }

    async fn monitor(&self, field: &str) -> DbSubscription {
        let monitor = DbSubscription::subscribe(&self.db, field).await;
        monitor.expect("a monitor")
    }

    pub(super) fn get(&self, field: &str) -> f64 {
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
    pub(super) async fn reads(&self, names: &str, value: f64) {
        let mut circuit = self.server.read(names).await;
        for name in names.chars().map(String::from) {
            let event = circuit.event(&name, value);
            let read = circuit.read(&name, value);
            circuit.segment([event, read]);
        }
    }

    /// Answers a read of each of `names`, which are of one letter.
    pub(super) async fn answers(&self, names: &str, value: f64) {
        let mut circuit = self.server.read(names).await;
        for name in names.chars().map(String::from) {
            let read = circuit.read(&name, value);
            circuit.segment([read]);
        }
    }

    pub(super) fn message(&self, record: &str) -> String {
        let message = self.db.get_pv(format!("{record}.SMSG"));
        let EpicsValue::String(message) = message.expect("a message") else {
            panic!("no message");
        };
        message.to_string()
    }

    pub(super) async fn says(&self, record: &str, message: &str) {
        let deadline = deadline_from_now(FACT_BUDGET);
        while self.message(record) != message {
            assert!(Instant::now() < deadline, "{}", self.message(record));
            sleep(Duration::from_millis(1)).await;
        }
    }

    /// Answers a put to each of `names`, which are of one letter.
    pub(super) async fn moves(&self, names: &str) {
        let mut circuit = self.server.written(names).await;
        for name in names.chars().map(String::from) {
            let put = circuit.written(&name, ECA_NORMAL);
            circuit.segment([put]);
        }
    }

    /// Each of `positions`, a scan's positioner and the PV of one letter it
    /// moves, stood at 500 when their server went, which is away until the
    /// [`Stall`] drops.
    async fn positions_then_an_outage(&self, positions: &[(&str, &str)]) -> Stall<'_> {
        let names: String = positions.iter().map(|(_, name)| *name).collect();
        self.reads(&names, 500.0).await;
        for (positioner, _) in positions {
            let position = format!("{positioner}CV");
            self.until(&position, |v| v == 500.0).await;
        }
        self.outage(positions).await
    }

    /// The server of `positions` goes, until the [`Stall`] drops. Both links
    /// of each were connected and are told: with one still connecting, its
    /// state is not `PV_OK` ahead of the outage too.
    async fn outage(&self, positions: &[(&str, &str)]) -> Stall<'_> {
        let names: String = positions.iter().map(|(_, name)| *name).collect();
        let all_are = async |state: f64| {
            for (positioner, _) in positions {
                self.until(&format!("{positioner}NV"), |nv| nv == state)
                    .await;
            }
        };
        all_are(PV_OK).await;
        let stall = self.server.stall('A');
        {
            let circuit = self.server.monitored(&names).await;
            circuit.segment(positions.iter().map(|(_, name)| circuit.disconnect(name)));
        }
        all_are(PV_NC).await;
        stall
    }

    pub(super) async fn until(&self, field: &str, is: impl Fn(f64) -> bool) {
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
pub(super) fn with_ioc(records: &str, body: impl AsyncFnOnce(&Ioc)) {
    with_server(async |server| body(&Ioc::new(server, records).await).await);
}

fn with_server(body: impl AsyncFnOnce(Arc<Server>)) {
    with_reconnect(None, body);
}

/// [`with_server`], which sends `value` behind a channel's reconnect.
fn with_reconnect(value: Option<(&'static str, f64)>, body: impl AsyncFnOnce(Arc<Server>)) {
    with_started(Server::start(value), body);
}

pub(super) fn with_started(server: Option<Arc<Server>>, body: impl AsyncFnOnce(Arc<Server>)) {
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
    let server = Server::start_with(&[("EPICS_CA_CONN_TMO", "1")], None);
    with_started(server, async |server| {
        let ioc = Ioc::new(server, &[RECORDS, &last].concat()).await;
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

/// The put that sends a flying motor off tells of no failure: a scan ends
/// there though it has yet to hear of the disconnect.
#[test]
fn a_flying_scan_ends_at_the_take_off_its_motor_is_gone_from() {
    const RECORDS: &str = r#"
        record(sscan, "S") {
          field(MPTS, "10") field(NPTS, "3") field(P1PV, "a") field(P1SM, "FLY") field(P1EP, "2")
          field(P2PV, "b") field(P2SP, "1") field(P2EP, "3") field(PDLY, "1") field(PRIO, "HIGH")
        }
    "#;
    let last = LAST.replace(r#""L""#, r#""l""#);
    const PV_OK: f64 = 0.0;
    const LOW: EpicsValue = EpicsValue::Enum(0);
    const HIGH: EpicsValue = EpicsValue::Enum(2);
    let server = Server::start_with(&[("EPICS_CA_CONN_TMO", "1")], None);
    with_started(server, async |server| {
        let ioc = Ioc::new(server, &[RECORDS, &last].concat()).await;
        for field in ["S.P1NV", "S.P2NV", "LAST.INAV"] {
            ioc.until(field, |v| v == PV_OK).await;
        }
        drop(ioc.server.monitored("l").await);
        ioc.put("S", "EXSC").await;
        ioc.moves("a").await;
        {
            let mut circuit = ioc.server.written("b").await;
            let put = circuit.written("b", ECA_NORMAL);
            circuit.segment([put, circuit.event("l", 0.5)]);
        }
        ioc.until("LAST", |last| last == 0.5).await;
        // The positioners' delay ends in the band of its start, the
        // disconnect waits in the one held.
        let held = hold_low_band();
        ioc.write("S", "PRIO", LOW).await;
        let stall = ioc.server.stall('a');
        {
            let circuit = ioc.server.made('a', 1).await;
            circuit.segment([circuit.disconnect("a"), circuit.event("l", 1.0)]);
        }
        ioc.until("LAST", |last| last == 1.0).await;
        ioc.write("S", "PRIO", HIGH).await;
        ioc.until("S.EXSC", |exsc| exsc == 0.0).await;
        drop(held);
        assert_eq!(ioc.message("S"), "Scan ended at point 1: P1PV lost");
        assert_eq!((ioc.get("S.ALRT"), ioc.get("S.CPT")), (1.0, 0.0));
        drop(stall);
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
        server.leave("p", 2);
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

/// A relative scan starts, moves, flies and returns from where its positioners
/// stand on the connection they have, not from where they stood before it.
#[test]
fn a_relative_scan_after_an_outage_starts_from_the_positions_of_the_new_connection() {
    const RECORDS: &str = r#"
        record(sscan, "S") {
          field(MPTS, "10") field(NPTS, "2") field(PASM, "PRIOR POS") field(FLNK, "RUNS")
          field(P1PV, "A") field(P1AR, "RELATIVE") field(P1SP, "1") field(P1EP, "3")
          field(P2PV, "B") field(P2AR, "RELATIVE") field(P2SM, "FLY") field(P2SP, "1") field(P2EP, "2")
          field(P3PV, "D") field(P3AR, "RELATIVE") field(P3SM, "TABLE")
        }
        record(calc, "RUNS") { field(CALC, "VAL+1") }
    "#;
    const CHECK_LIMITS: i16 = 1;
    const PREVIEW_SCAN: i16 = 2;
    with_ioc(RECORDS, async |ioc| {
        let table = EpicsValue::DoubleArray(vec![1.0, 4.0].into());
        ioc.write("S", "P3PA", table).await;
        let positions = [("S.P1", "A"), ("S.P2", "B"), ("S.P3", "D")];
        let stall = ioc.positions_then_an_outage(&positions).await;
        // One aborted in the outage.
        ioc.put("S", "EXSC").await;
        ioc.until("S.FAZE", |faze| faze == SCAN_PENDING).await;
        ioc.write("S", "EXSC", EpicsValue::Short(0)).await;
        drop(stall);
        ioc.until("S.FAZE", |faze| faze == IDLE).await;
        for positioner in ["S.P1NV", "S.P2NV", "S.P3NV"] {
            ioc.until(positioner, |nv| nv == PV_OK).await;
        }

        for command in [CHECK_LIMITS, PREVIEW_SCAN] {
            ioc.write("S", "SMSG", EpicsValue::String("".into())).await;
            ioc.write("S", "CMND", EpicsValue::Short(command)).await;
            assert_eq!(ioc.message("S"), "P1's position is not known");
        }

        ioc.put("S", "EXSC").await;
        assert_eq!(ioc.get("S.FAZE"), SCAN_PENDING);
        // The reads of the reconnect bring no position, the monitors do.
        ioc.answers("ABD", 30.0).await;
        {
            let circuit = ioc.server.reconnected("ABD").await;
            circuit.segment(["A", "B"].map(|name| circuit.event(name, 30.0)));
        }
        ioc.until("S.P2CV", |v| v == 30.0).await;
        assert_eq!(ioc.get("S.FAZE"), SCAN_PENDING);
        {
            let circuit = ioc.server.monitored("D").await;
            circuit.segment([circuit.event("D", 30.0)]);
        }
        let first = ("ABD", [31.0, 31.0, 31.0]);
        let last = ("AD", [33.0, 32.0, 34.0]);
        let back = ("ABD", [30.0, 30.0, 30.0]);
        for (moved, to) in [first, last, back] {
            for name in moved.chars() {
                drop(ioc.server.written(&name.to_string()).await);
            }
            assert_eq!(["S.P1DV", "S.P2DV", "S.P3DV"].map(|dv| ioc.get(dv)), to);
            ioc.moves(moved).await;
        }
        ioc.until("RUNS", |runs| runs == 1.0).await;
    });
}

/// PxCV is the new connection's value once that has come, though it is ahead of
/// the answers to the connects of the positioner's input and of its output,
/// which has none here.
#[test]
fn a_position_ahead_of_its_links_connects_is_shown_and_posted() {
    const RECORDS: &str = r#"record(sscan, "S") { field(P1PV, "A") }"#;
    const PV_NO_WRITE: f64 = 4.0;
    with_reconnect(Some(("A", 30.0)), async |server| {
        let ioc = Ioc::new(server, RECORDS).await;
        ioc.until("S.P1NV", |nv| nv == PV_OK).await;
        let stall = ioc.positions_then_an_outage(&[("S.P1", "A")]).await;
        let mut position = ioc.monitor("S.P1CV").await;
        drop(stall);
        drop(ioc.server.read("A").await);
        ioc.until("S.P1CV", |v| v == 30.0).await;
        ioc.answers("A", 30.0).await;
        assert_eq!(next(&mut position).await, [30.0]);
        ioc.until("S.P1NV", |nv| nv == PV_NO_WRITE).await;
    });
}

/// Once the wait for a position is over, no scan moves by it: a relative one
/// stays busy with the message, as one its limits refuse, until it is
/// aborted, and an absolute one runs and does not go back. A connect that is
/// told of as late as that starts the wait.
#[test]
fn a_position_that_does_not_come_ends_a_relative_scan_and_holds_no_absolute_one() {
    const RECORDS: &str = r#"
        record(sscan, "R") {
          field(MPTS, "10") field(NPTS, "1") field(PASM, "PRIOR POS") field(FLNK, "RUNS")
          field(P1PV, "A") field(P1AR, "RELATIVE") field(P1SP, "1") field(P1EP, "1")
        }
        record(sscan, "S") {
          field(MPTS, "10") field(NPTS, "1") field(PASM, "PRIOR POS") field(FLNK, "RUNS")
          field(P1PV, "B") field(P1SP, "1") field(P1EP, "1")
        }
        record(sscan, "L") {
          field(MPTS, "10") field(NPTS, "1") field(P1PV, "D") field(P1AR, "RELATIVE")
        }
        record(calc, "RUNS") { field(CALC, "VAL+1") }
    "#;
    let server = Server::start_with(&[("EPICS_CA_CONN_TMO", "1")], None);
    with_started(server, async |server| {
        server.mute("D");
        let ioc = Ioc::new(server, RECORDS).await;
        let positions = [("R.P1", "A"), ("S.P1", "B")];
        let stall = ioc.positions_then_an_outage(&positions).await;
        for scan in ["R", "S", "L"] {
            ioc.put(scan, "EXSC").await;
        }
        let up = Instant::now();
        drop(stall);
        ioc.reads("D", 30.0).await;
        ioc.moves("D").await;
        assert_eq!(ioc.get("L.P1PP"), 30.0);

        ioc.moves("B").await;
        assert!(up.elapsed() > Duration::from_secs(6), "{:?}", up.elapsed());
        ioc.until("RUNS", |runs| runs == 1.0).await;
        ioc.says("R", "P1's position is not known").await;
        for (field, relative, absolute) in [
            ("ALRT", 1.0, 1.0),
            ("EXSC", 0.0, 0.0),
            ("FAZE", INIT_SCAN, IDLE),
            ("BUSY", 1.0, 0.0),
            ("CPT", 0.0, 1.0),
            ("P1DV", 0.0, 1.0),
        ] {
            let of = |scan: &str| ioc.get(&format!("{scan}.{field}"));
            assert_eq!((of("R"), of("S")), (relative, absolute), "{field}");
        }

        let mut position = ioc.monitor("R.P1CV").await;
        ioc.reads("A", 30.0).await;
        assert_eq!(next(&mut position).await, [30.0]);
        ioc.write("R", "EXSC", EpicsValue::Short(0)).await;
        ioc.until("RUNS", |runs| runs == 2.0).await;
        assert_eq!(ioc.get("R.FAZE"), IDLE);
        ioc.put("R", "EXSC").await;
        for to in [31.0, 30.0] {
            drop(ioc.server.written("A").await);
            assert_eq!(ioc.get("R.P1DV"), to);
            ioc.moves("A").await;
        }
        ioc.until("RUNS", |runs| runs == 3.0).await;
    });
}

/// A relative scan whose positioner was away during the before-scan link's put
/// moves it once it stands there again, though it goes a second time.
#[test]
fn a_relative_scan_waits_for_the_position_behind_its_before_scan_link() {
    const RECORDS: &str = r#"
        record(sscan, "S") {
          field(MPTS, "10") field(NPTS, "1") field(BSPV, "b") field(FLNK, "RUNS")
          field(P1PV, "A") field(P1AR, "RELATIVE") field(P1SP, "1") field(P1EP, "1")
        }
        record(calc, "RUNS") { field(CALC, "VAL+1") }
    "#;
    const BEFORE_SCAN_WAIT: f64 = 3.0;
    with_ioc(RECORDS, async |ioc| {
        ioc.until("S.BSNV", |nv| nv == PV_OK).await;
        ioc.answers("A", 500.0).await;
        ioc.until("S.P1NV", |nv| nv == PV_OK).await;
        {
            let circuit = ioc.server.monitored("A").await;
            circuit.segment([circuit.event("A", 500.0)]);
        }
        ioc.until("S.P1CV", |v| v == 500.0).await;
        ioc.put("S", "EXSC").await;
        ioc.until("S.FAZE", |faze| faze == BEFORE_SCAN_WAIT).await;
        let back = async |stall| {
            drop(stall);
            drop(ioc.server.reconnected("A").await);
            ioc.answers("A", 30.0).await;
            ioc.until("S.P1NV", |nv| nv == PV_OK).await;
        };
        back(ioc.outage(&[("S.P1", "A")]).await).await;
        ioc.moves("b").await;
        ioc.says("S", "Waiting for P1's position").await;
        let stall = ioc.outage(&[("S.P1", "A")]).await;
        ioc.says("S", "Waiting for P1PV to connect").await;
        back(stall).await;
        {
            let circuit = ioc.server.monitored("A").await;
            circuit.segment([circuit.event("A", 30.0)]);
        }
        ioc.moves("A").await;
        ioc.until("RUNS", |runs| runs == 1.0).await;
        assert_eq!((ioc.get("S.CPT"), ioc.get("S.P1DV")), (1.0, 31.0));
    });
}

/// A readback set to `time` has no link whose loss holds a scan.
#[test]
fn a_readback_set_to_time_gives_its_link_up() {
    const RECORDS: &str = r#"
        record(sscan, "S") { field(NPTS, "1") field(R1PV, "b") field(FLNK, "RUNS") }
        record(sscan, "WITNESS") { field(NPTS, "1") field(R1PV, "b") }
        record(calc, "RUNS") { field(CALC, "VAL+1") }
    "#;
    with_ioc(RECORDS, async |ioc| {
        for field in ["S.R1NV", "WITNESS.R1NV"] {
            ioc.until(field, |nv| nv == PV_OK).await;
        }
        ioc.name("S", "R1PV", "time").await;
        drop(ioc.server.monitored("b").await);
        let stall = ioc.server.stall('b');
        {
            let circuit = ioc.server.monitored("b").await;
            circuit.segment([circuit.disconnect("b")]);
        }
        ioc.until("WITNESS.R1NV", |nv| nv != PV_OK).await;
        ioc.put("S", "EXSC").await;
        ioc.until("RUNS", |runs| runs == 1.0).await;
        assert_eq!(ioc.get("S.R1NV"), NO_PV);
        drop(stall);
    });
}

/// The names of a new scan, written over one that waits for a PV, start it
/// once, with all of them. The clear before them starts nothing; `CMND` clears
/// no names then.
#[test]
fn a_waiting_scan_takes_the_names_of_a_new_one() {
    const RECORDS: &str = r#"
        record(sscan, "S") {
          field(NPTS, "1") field(P1PV, "Q") field(P1SP, "5") field(P1EP, "5") field(FLNK, "RUNS")
        }
        record(sscan, "BEHIND") { field(NPTS, "1") field(FLNK, "PASSED") }
        record(calc, "RUNS") { field(CALC, "VAL+1") }
        record(calc, "PASSED") { field(CALC, "VAL+1") }
    "#;
    with_server(async |server| {
        server.mute("Q");
        let ioc = Ioc::new(server, RECORDS).await;
        ioc.put("S", "EXSC").await;
        ioc.says("S", "Waiting for PV's to connect").await;
        let stall = ioc.server.stall('A');
        ioc.name("S", "P1PV", "").await;
        // A pass the clear asked for is over once a later one is.
        ioc.put("BEHIND", "EXSC").await;
        ioc.until("PASSED", |passed| passed == 1.0).await;
        let names = [
            ("P1PV", "A"),
            ("R1PV", "time"),
            ("D01PV", "D"),
            ("T1PV", "T"),
        ];
        for (field, pv) in names {
            ioc.name("S", field, pv).await;
        }
        assert_eq!(ioc.get("RUNS"), 0.0);
        drop(stall);
        ioc.answers("A", 30.0).await;
        ioc.moves("A").await;
        ioc.moves("T").await;
        ioc.answers("D", 7.0).await;
        ioc.until("RUNS", |runs| runs == 1.0).await;
        assert_eq!((ioc.get("S.P1DV"), ioc.get("S.D01CV")), (5.0, 7.0));
    });
}

/// A scan that waits for a PV waits for the one its name is changed to.
#[test]
fn a_waiting_scan_waits_for_the_pv_of_its_new_name() {
    const RECORDS: &str = r#"
        record(sscan, "S") {
          field(NPTS, "1") field(P1PV, "A") field(R1PV, "B") field(FLNK, "RUNS")
          field(P1SP, "5") field(P1EP, "5")
        }
        record(sscan, "WITNESS") { field(NPTS, "1") field(P1PV, "W") }
        record(calc, "RUNS") { field(CALC, "VAL+1") }
    "#;
    with_ioc(RECORDS, async |ioc| {
        ioc.until("S.R1NV", |nv| nv == PV_OK).await;
        let new = ioc.server.stall('c');
        let positions = [("S.P1", "A"), ("WITNESS.P1", "W")];
        let old = ioc.positions_then_an_outage(&positions).await;
        ioc.put("S", "EXSC").await;
        ioc.says("S", "Waiting for PV's to connect").await;
        ioc.name("S", "P1PV", "c").await;
        ioc.name("S", "R1PV", "e").await;
        drop(old);
        ioc.until("WITNESS.P1NV", |nv| nv == PV_OK).await;
        assert_eq!((ioc.get("S.FAZE"), ioc.get("RUNS")), (SCAN_PENDING, 0.0));
        drop(new);
        ioc.answers("c", 30.0).await;
        ioc.moves("c").await;
        ioc.answers("e", 31.0).await;
        ioc.until("RUNS", |runs| runs == 1.0).await;
        assert_eq!(ioc.get("S.R1CV"), 31.0);
    });
}

/// A readback of before the outage says nothing of where the motor is now.
#[test]
fn a_readback_from_before_an_outage_ends_no_scan() {
    const RECORDS: &str = r#"
        record(sscan, "S") {
          field(MPTS, "10") field(NPTS, "1") field(FLNK, "RUNS")
          field(P1PV, "A") field(P1SP, "1") field(P1EP, "1") field(R1PV, "b") field(R1DL, "0.5")
        }
        record(calc, "RUNS") { field(CALC, "VAL+1") }
    "#;
    with_ioc(RECORDS, async |ioc| {
        ioc.until("S.R1NV", |nv| nv == PV_OK).await;
        ioc.answers("A", 0.0).await;
        drop(ioc.server.monitored("b").await);
        let stall = ioc.server.stall('b');
        {
            let circuit = ioc.server.monitored("b").await;
            circuit.segment([circuit.event("b", 500.0), circuit.disconnect("b")]);
        }
        ioc.until("S.R1NV", |nv| nv != PV_OK).await;
        drop(stall);
        drop(ioc.server.reconnected("b").await);
        ioc.until("S.R1NV", |nv| nv == PV_OK).await;
        ioc.put("S", "EXSC").await;
        ioc.moves("A").await;
        for _ in ["reconnected", "checked", "recorded"] {
            ioc.answers("b", 1.0).await;
        }
        ioc.until("RUNS", |runs| runs == 1.0).await;
        assert_eq!((ioc.get("S.CPT"), ioc.get("S.R1CV")), (1.0, 1.0));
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
        drop(ioc.server.monitored("L").await);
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
/// Each pass has a value: one without would count for four in `RUNS`.
#[test]
fn a_restarts_first_value_scans_the_record_behind_the_connect() {
    const RECORDS: &str = r#"
        record(swait, "SW") {
          field(CALC, "A") field(INAN, "A") field(INAP, "1") field(SCAN, "I/O Intr")
          field(FLNK, "RUNS")
        }
        record(calc, "RUNS") { field(CALC, "VAL+1+A") field(INPA, "SW.SEVR") }
    "#;
    with_reconnect(Some(("A", 5.0)), async |server| {
        let ioc = Ioc::new(server, &[RECORDS, LAST].concat()).await;
        {
            let circuit = ioc.server.monitored("A").await;
            circuit.segment([circuit.event("A", 5.0)]);
        }
        ioc.until("SW", |v| v == 5.0).await;
        ioc.until("RUNS", |runs| runs == 2.0).await;
        ioc.until("LAST.INAV", |v| v == 0.0).await;
        drop(ioc.server.monitored("L").await);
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
            ioc.until("RUNS", |runs| runs > round + 1.0).await;
            assert_eq!([ioc.get("SW"), ioc.get("RUNS")], [5.0, round + 2.0]);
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
        ioc.server.leave("A", 2);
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

/// Give each channel its rights, in one segment.
async fn change_rights(ioc: &Ioc, rights: &[(&str, u32)]) {
    let circuit = ioc.server.monitored("L").await;
    let each = rights
        .iter()
        .map(|(name, bits)| circuit.rights(name, *bits));
    circuit.segment(each);
}

/// How the channels of a record lack a right.
enum Lacking {
    FromTheStart,
    AfterAReconnect,
    TakenAway,
}

/// A scan whose detector it may not read, whose positioner it may not read
/// back and whose trigger it may not write waits for the rights, shows each as
/// it comes, and runs with the last one.
fn a_scan_waits_for_its_rights(lacking: Lacking) {
    const RECORDS: &str = r#"
        record(sscan, "S") {
          field(NPTS, "1") field(D01PV, "A") field(P1PV, "B") field(T1PV, "P")
          field(P1AR, "RELATIVE") field(P1SP, "1") field(P1EP, "1") field(P2PV, "D")
        }
    "#;
    const RIGHTS: [(&str, u32); 3] = [("A", 2), ("B", 2), ("P", 1)];
    const FIELDS: [&str; 3] = ["S.D01NV", "S.P1NV", "S.T1NV"];
    const PV_OK: f64 = 0.0;
    const PV_NO_READ: f64 = 2.0;
    const PV_NO_WRITE: f64 = 4.0;
    const SCAN_PENDING: f64 = 13.0;
    with_server(async |server| {
        let leave = || RIGHTS.map(|(name, bits)| server.leave(name, bits));
        let from_the_start = matches!(lacking, Lacking::FromTheStart);
        if from_the_start {
            leave();
        }
        let ioc = Ioc::new(server.clone(), &[RECORDS, LAST].concat()).await;
        ioc.until("LAST.INAV", |v| v == PV_OK).await;
        ioc.reads("D", 0.0).await;
        if !from_the_start {
            for field in FIELDS {
                ioc.until(field, |v| v == PV_OK).await;
            }
            drop(ioc.server.monitored("AB").await);
            ioc.reads("B", 0.0).await;
        }
        match lacking {
            Lacking::FromTheStart => {}
            Lacking::AfterAReconnect => {
                leave();
                {
                    let circuit = ioc.server.monitored("L").await;
                    circuit.segment(RIGHTS.map(|(name, _)| circuit.disconnect(name)));
                }
                // Theirs show the same when lost and when back: links that go
                // behind them are back when they are.
                drop(ioc.server.made('D', 7 + 4).await);
                drop(ioc.outage(&[("S.P2", "D")]).await);
                ioc.until("S.P2NV", |v| v == PV_OK).await;
                ioc.reads("D", 0.0).await;
            }
            Lacking::TakenAway => change_rights(&ioc, &RIGHTS).await,
        }
        {
            // A, L, P and both of each positioner's, and all but L again.
            let made = 7 + 6 * u32::from(matches!(lacking, Lacking::AfterAReconnect));
            drop(ioc.server.made('L', made).await);
            let circuit = ioc.server.monitored("L").await;
            circuit.segment([circuit.event("L", 1.0)]);
        }
        ioc.until("LAST", |last| last == 1.0).await;
        // As in C, a detector says no more than that it is not usable.
        let of_a = if from_the_start { PV_NC } else { PV_NO_READ };
        let states = [of_a, PV_NO_READ, PV_NO_WRITE];
        for (field, state) in FIELDS.into_iter().zip(states) {
            ioc.until(field, |v| v == state).await;
        }
        ioc.put("S", "EXSC").await;
        ioc.until("S.FAZE", |faze| faze == SCAN_PENDING).await;
        // A lost link shows the same until the start finds it `PV_NC`.
        for (field, state) in FIELDS.into_iter().zip(states) {
            ioc.until(field, |v| v == state).await;
        }

        for (field, (name, _)) in FIELDS.into_iter().zip(RIGHTS) {
            assert_eq!(ioc.get("S.FAZE"), SCAN_PENDING, "ahead of {name}");
            {
                let circuit = ioc.server.monitored("L").await;
                // RSRV sends the value with the right; not every server does.
                let value = (name != "P" && !from_the_start).then(|| circuit.event(name, 5.0));
                circuit.segment(value.into_iter().chain([circuit.rights(name, 3)]));
            }
            if from_the_start && name != "P" {
                ioc.answers(name, 5.0).await;
            }
            if from_the_start && name == "B" {
                ioc.answers(name, 5.0).await;
            }
            ioc.until(field, |v| v == PV_OK).await;
        }
        for name in ["B", "D", "P"] {
            let mut circuit = ioc.server.written(name).await;
            let put = circuit.written(name, ECA_NORMAL);
            circuit.segment([put]);
        }
        ioc.reads("A", 7.0).await;
        ioc.until("S.EXSC", |exsc| exsc == 0.0).await;
        assert_eq!([ioc.get("S.P1DV"), ioc.get("S.D01CV")], [6.0, 7.0]);
    });
}

#[test]
fn a_scan_waits_for_the_rights_its_links_never_had() {
    a_scan_waits_for_its_rights(Lacking::FromTheStart);
}

#[test]
fn a_scan_waits_for_the_rights_its_links_came_back_without() {
    a_scan_waits_for_its_rights(Lacking::AfterAReconnect);
}

#[test]
fn a_scan_waits_for_the_rights_its_links_lost() {
    a_scan_waits_for_its_rights(Lacking::TakenAway);
}

/// A right to read that comes back with no value starts the scan that waits
/// for it, from where the motor is then: neither the position nor the readback
/// from before the right went counts.
fn a_scan_goes_on_with_the_right_to_read_alone(taken_in_the_start: bool) {
    const RECORDS: &str = r#"
        record(sscan, "S") {
          field(MPTS, "10") field(NPTS, "1") field(BSPV, "b") field(FLNK, "RUNS")
          field(P1PV, "A") field(P1AR, "RELATIVE") field(P1SP, "1") field(P1EP, "1")
          field(R1PV, "B") field(R1DL, "0.5")
        }
        record(calc, "RUNS") { field(CALC, "VAL+1") }
    "#;
    const BEFORE_SCAN_WAIT: f64 = 3.0;
    with_ioc(RECORDS, async |ioc| {
        for link in ["S.BSNV", "S.P1NV", "S.R1NV"] {
            ioc.until(link, |nv| nv == PV_OK).await;
        }
        ioc.answers("A", 500.0).await;
        ioc.until("S.P1CV", |v| v == 500.0).await;
        {
            let circuit = ioc.server.monitored("B").await;
            circuit.segment([circuit.event("B", 500.0)]);
        }
        let rights = async |bits| {
            let circuit = ioc.server.monitored("AB").await;
            circuit.segment(["A", "B"].map(|name| circuit.rights(name, bits)));
        };
        let start = async |faze| {
            ioc.put("S", "EXSC").await;
            ioc.until("S.FAZE", |now| now == faze).await;
        };
        if taken_in_the_start {
            start(BEFORE_SCAN_WAIT).await;
        }
        rights(2).await;
        for link in ["S.P1NV", "S.R1NV"] {
            ioc.until(link, |nv| nv != PV_OK).await;
        }
        if taken_in_the_start {
            ioc.moves("b").await;
            ioc.says("S", "Waiting for P1's position").await;
        } else {
            start(SCAN_PENDING).await;
        }
        rights(3).await;
        ioc.answers("A", 30.0).await;
        ioc.answers("B", 31.0).await;
        if !taken_in_the_start {
            ioc.moves("b").await;
        }
        drop(ioc.server.written("A").await);
        assert_eq!((ioc.get("S.P1CV"), ioc.get("S.P1DV")), (30.0, 31.0));
        ioc.moves("A").await;
        ioc.answers("B", 31.0).await;
        ioc.until("RUNS", |runs| runs == 1.0).await;
        assert_eq!((ioc.get("S.CPT"), ioc.get("S.R1CV")), (1.0, 31.0));
        // With no scan it is shown all the same.
        rights(2).await;
        ioc.until("S.P1NV", |nv| nv != PV_OK).await;
        let mut shown = ioc.monitor("S.P1CV").await;
        rights(3).await;
        ioc.answers("A", 40.0).await;
        while next(&mut shown).await != [40.0] {}
    });
}

#[test]
fn a_pending_scan_goes_on_with_the_right_to_read_alone() {
    a_scan_goes_on_with_the_right_to_read_alone(false);
}

#[test]
fn a_scan_in_its_start_goes_on_with_the_right_to_read_alone() {
    a_scan_goes_on_with_the_right_to_read_alone(true);
}

/// The right to read a positioner goes in a move that ends beside its goal: no
/// point is taken there.
#[test]
fn a_read_back_is_checked_without_the_right_to_read_its_positioner() {
    const RECORDS: &str = r#"
        record(sscan, "S") {
          field(NPTS, "1") field(P1PV, "A") field(P1SP, "1") field(P1EP, "1")
          field(R1PV, "B") field(R1DL, "0.5")
        }
    "#;
    with_ioc(RECORDS, async |ioc| {
        ioc.reads("A", 0.0).await;
        scan(ioc, &["S.P1NV", "S.R1NV"]).await;
        drop(ioc.server.monitored("B").await);
        {
            let mut circuit = ioc.server.written("A").await;
            let put = circuit.written("A", ECA_NORMAL);
            circuit.segment([circuit.event("B", 5.0), circuit.rights("A", 2), put]);
        }
        ioc.until("S.EXSC", |exsc| exsc == 0.0).await;
        let ended = ["S.R1CV", "S.CPT", "S.ALRT"].map(|field| ioc.get(field));
        assert_eq!(ended, [5.0, 0.0, 1.0]);
    });
}

/// The right to read a read-back goes in the move to 2, the second of two
/// points: the trigger waits until it is back, and is written if the
/// positioner stands `at` its goal.
fn a_point_waits_for_the_right_to_read_a_read_back(at: f64) {
    const RECORDS: &str = r#"
        record(sscan, "S") {
          field(NPTS, "2") field(P1PV, "A") field(P1SP, "1") field(P1EP, "2")
          field(R1PV, "B") field(R1DL, "0.5") field(T1PV, "P")
        }
    "#;
    with_ioc(RECORDS, async |ioc| {
        ioc.reads("A", 0.0).await;
        scan(ioc, &["S.P1NV", "S.R1NV", "S.T1NV"]).await;
        drop(ioc.server.monitored("B").await);
        {
            let mut circuit = ioc.server.written("A").await;
            let put = circuit.written("A", ECA_NORMAL);
            circuit.segment([circuit.event("B", 1.0), put]);
        }
        ioc.moves("P").await;
        ioc.answers("B", 1.0).await;
        {
            let mut circuit = ioc.server.written("A").await;
            let put = circuit.written("A", ECA_NORMAL);
            circuit.segment([circuit.rights("B", 2), put]);
        }
        ioc.says("S", "Waiting for R1's value").await;
        assert_eq!(ioc.get("S.CPT"), 1.0);
        {
            let circuit = ioc.server.monitored("B").await;
            circuit.segment([circuit.rights("B", 3)]);
        }
        for _ in ["the scan's", "the link's"] {
            ioc.answers("B", at).await;
        }
        let right = at == 2.0;
        if right {
            ioc.moves("P").await;
            ioc.answers("B", at).await;
        }
        ioc.until("S.EXSC", |exsc| exsc == 0.0).await;
        let ended = ["S.R1CV", "S.CPT", "S.ALRT"].map(|field| ioc.get(field));
        assert_eq!(
            ended,
            if right {
                [2.0, 2.0, 0.0]
            } else {
                [at, 1.0, 1.0]
            }
        );
    });
}

#[test]
fn a_point_is_taken_when_a_read_back_may_be_read_again() {
    a_point_waits_for_the_right_to_read_a_read_back(2.0);
}

#[test]
fn no_point_is_taken_beside_the_goal_a_read_back_shows_late() {
    a_point_waits_for_the_right_to_read_a_read_back(9.0);
}

/// The right to read a relative scan's positioner goes while its before-scan
/// link is waited for, which answers when the wait for a position is over, as
/// a second scan says of its own: no move from the place of before.
#[test]
fn a_relative_scan_ends_without_the_right_to_read_its_positioner() {
    const RECORDS: &str = r#"
        record(sscan, "S") {
          field(NPTS, "2") field(BSPV, "b")
          field(P1PV, "A") field(P1AR, "RELATIVE") field(P1SP, "1") field(P1EP, "2")
        }
        record(sscan, "R") { field(P1PV, "B") field(P1AR, "RELATIVE") }
    "#;
    let server = Server::start_with(&[("EPICS_CA_CONN_TMO", "1")], None);
    with_started(server, async |server| {
        let ioc = Ioc::new(server, RECORDS).await;
        let positions = [("S.P1", "A"), ("R.P1", "B")];
        ioc.reads("AB", 500.0).await;
        for (positioner, _) in positions {
            ioc.until(&format!("{positioner}CV"), |v| v == 500.0).await;
        }
        scan(&ioc, &["S.BSNV", "S.P1NV"]).await;
        drop(ioc.server.written("b").await);
        {
            let circuit = ioc.server.monitored("A").await;
            circuit.segment([circuit.rights("A", 2)]);
        }
        ioc.until("S.P1NV", |nv| nv != PV_OK).await;
        drop(ioc.outage(&[("R.P1", "B")]).await);
        ioc.put("R", "EXSC").await;
        ioc.says("R", "P1's position is not known").await;
        ioc.moves("b").await;
        ioc.says("S", "P1's position is not known").await;
        let ended = ["S.EXSC", "S.CPT", "S.ALRT"].map(|field| ioc.get(field));
        assert_eq!(ended, [0.0, 0.0, 1.0]);
    });
}

/// A relative scan's limits are not said to hold for a start from before the
/// right to read its positioner went.
#[test]
fn a_relative_start_is_not_known_without_the_right_to_read() {
    const RECORDS: &str = r#"
        record(sscan, "S") { field(NPTS, "2") field(P1PV, "A") field(P1AR, "RELATIVE") }
    "#;
    const CHECK_LIMITS: i16 = 1;
    const PREVIEW_SCAN: i16 = 2;
    with_ioc(RECORDS, async |ioc| {
        ioc.until("S.P1NV", |nv| nv == PV_OK).await;
        ioc.reads("A", 500.0).await;
        ioc.until("S.P1CV", |v| v == 500.0).await;
        {
            let circuit = ioc.server.monitored("A").await;
            circuit.segment([circuit.rights("A", 2)]);
        }
        ioc.until("S.P1NV", |nv| nv != PV_OK).await;
        for command in [CHECK_LIMITS, PREVIEW_SCAN] {
            ioc.write("S", "SMSG", EpicsValue::String("".into())).await;
            ioc.write("S", "CMND", EpicsValue::Short(command)).await;
            assert_eq!(ioc.message("S"), "P1's position is not known");
        }
    });
}

/// A detector that may be read again is waited for until its metadata are in,
/// or would have been.
#[test]
fn a_scan_waits_for_what_comes_with_the_right_to_read() {
    const RECORDS: &str = r#"
        record(sscan, "S") { field(NPTS, "1") field(D01PV, "A") field(T1PV, "P") }
    "#;
    const PV_OK: f64 = 0.0;
    const PV_NO_READ: f64 = 2.0;
    const SCAN_PENDING: f64 = 13.0;
    let server = Server::start_with(&[("EPICS_CA_CONN_TMO", "1")], None);
    with_started(server, async |server| {
        let ioc = Ioc::new(server, &[RECORDS, LAST].concat()).await;
        for field in ["S.D01NV", "S.T1NV", "LAST.INAV"] {
            ioc.until(field, |v| v == PV_OK).await;
        }
        ioc.server.mute("A");
        change_rights(&ioc, &[("A", 2)]).await;
        ioc.until("S.D01NV", |v| v == PV_NO_READ).await;
        let given = {
            let circuit = ioc.server.monitored("L").await;
            circuit.segment([circuit.rights("A", 3), circuit.event("L", 1.0)]);
            Instant::now()
        };
        ioc.until("LAST", |last| last == 1.0).await;
        ioc.put("S", "EXSC").await;
        ioc.until("S.FAZE", |faze| faze == SCAN_PENDING).await;
        assert_eq!(ioc.get("S.D01NV"), PV_NO_READ);
        let mut circuit = ioc.server.written("P").await;
        assert!(given.elapsed() > Duration::from_secs(6));
        let put = circuit.written("P", ECA_NORMAL);
        circuit.segment([put]);
    });
}

/// A read-back that is now the time follows neither the value nor the rights
/// of the PV it was.
#[test]
fn a_read_back_of_the_time_has_left_its_pv() {
    const RECORDS: &str = r#"
        record(sscan, "S") {
          field(NPTS, "1") field(R1PV, "B") field(D01PV, "A") field(T1PV, "P")
        }
    "#;
    const PV_OK: f64 = 0.0;
    const NO_PV: f64 = 1.0;
    with_ioc(&[RECORDS, LAST].concat(), async |ioc| {
        for field in ["S.R1NV", "S.D01NV", "S.T1NV", "LAST.INAV"] {
            ioc.until(field, |v| v == PV_OK).await;
        }
        let time = EpicsValue::String("time".into());
        ioc.write("S", "R1PV", time).await;
        {
            let circuit = ioc.server.monitored("L").await;
            circuit.segment([circuit.rights("B", 1), circuit.event("L", 1.0)]);
        }
        ioc.until("LAST", |last| last == 1.0).await;
        assert_eq!(ioc.get("S.R1NV"), NO_PV);
        ioc.put("S", "EXSC").await;
        point(ioc).await;
        ioc.until("S.EXSC", |exsc| exsc == 0.0).await;
        assert!(ioc.get("S.R1CV") > 0.0);
    });
}

/// A positioner that never could be read has no position to check or to
/// preview the scan from.
#[test]
fn a_positioner_never_read_keeps_its_previous_position() {
    const RECORDS: &str = r#"
        record(sscan, "S") {
          field(NPTS, "3") field(P1PV, "B") field(P1AR, "RELATIVE") field(P1PP, "4")
        }
    "#;
    const PV_NO_READ: f64 = 2.0;
    const CHECK_LIMITS: i16 = 1;
    const PREVIEW_SCAN: i16 = 2;
    with_server(async |server| {
        server.leave("B", 2);
        let ioc = Ioc::new(server, RECORDS).await;
        ioc.until("S.P1NV", |v| v == PV_NO_READ).await;
        for command in [CHECK_LIMITS, PREVIEW_SCAN] {
            ioc.write("S", "CMND", EpicsValue::Short(command)).await;
            assert_eq!(ioc.get("S.P1PP"), 4.0, "{command}");
        }
    });
}

/// What was written over a PV's limits stays when its rights change, and goes
/// when it connects again.
#[test]
fn limits_written_over_a_pvs_stay_through_a_change_of_its_rights() {
    const RECORDS: &str = r#"
        record(sscan, "S") { field(P1PV, "B") field(D01PV, "A") }
    "#;
    const PV_OK: f64 = 0.0;
    const PV_NO_READ: f64 = 2.0;
    with_ioc(&[RECORDS, LAST].concat(), async |ioc| {
        let states = async |state| {
            for field in ["S.P1NV", "S.D01NV"] {
                ioc.until(field, |v| v == state).await;
            }
        };
        states(PV_OK).await;
        for field in ["P1HR", "D01HR"] {
            ioc.write("S", field, EpicsValue::Double(9.0)).await;
        }
        for (rights, state) in [(2, PV_NO_READ), (3, PV_OK)] {
            change_rights(ioc, &[("A", rights), ("B", rights)]).await;
            states(state).await;
        }
        assert_eq!(["S.P1HR", "S.D01HR"].map(|field| ioc.get(field)), [9.0; 2]);

        {
            let circuit = ioc.server.monitored("AB").await;
            circuit.segment(["A", "B"].map(|name| circuit.disconnect(name)));
        }
        for field in ["S.P1HR", "S.D01HR"] {
            ioc.until(field, |limit| limit == 0.0).await;
        }
    });
}

/// A trigger it may no longer write ends the scan as in C, which its next
/// point would else go on without.
#[test]
fn a_right_to_write_taken_away_ends_the_scan_that_needs_it() {
    const RECORDS: &str = r#"
        record(sscan, "S") { field(NPTS, "3") field(D01PV, "A") field(T1PV, "P") }
    "#;
    const PV_OK: f64 = 0.0;
    const PV_NO_WRITE: f64 = 4.0;
    with_ioc(RECORDS, async |ioc| {
        for field in ["S.D01NV", "S.T1NV"] {
            ioc.until(field, |v| v == PV_OK).await;
        }
        ioc.put("S", "EXSC").await;
        {
            let mut circuit = ioc.server.written("P").await;
            let put = circuit.written("P", ECA_NORMAL);
            circuit.segment([circuit.rights("P", 1), put]);
        }
        ioc.reads("A", 5.0).await;
        ioc.until("S.EXSC", |exsc| exsc == 0.0).await;
        assert_eq!(
            ["S.ALRT", "S.CPT", "S.T1NV"].map(|field| ioc.get(field)),
            [1.0, 1.0, PV_NO_WRITE]
        );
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

const HELD: &str = r#"
    record(sscan, "S") { field(NPTS, "3") field(D01PV, "A") field(T1PV, "P") }
"#;

/// How many refused gets the log has a line for.
fn logged_refusals() -> Arc<AtomicU32> {
    let refusals = Arc::new(AtomicU32::new(0));
    let count = refusals.clone();
    errlog_add_listener(move |line| {
        count.fetch_add(line.matches("userGetCallback").count() as u32, SeqCst);
    });
    refusals
}

/// Start `S`, whose links' states are `links`.
async fn scan(ioc: &Ioc, links: &[&str]) {
    for field in links {
        ioc.until(field, |v| v == PV_OK).await;
    }
    ioc.put("S", "EXSC").await;
}

/// Start `S` and take the right to read `A` away before its first point is
/// read: the scan is held there and does not ask until something changes.
async fn hold_at_the_first_point(ioc: &Ioc) {
    const PV_NO_READ: f64 = 2.0;
    let refusals = logged_refusals();
    scan(ioc, &["S.D01NV", "S.T1NV"]).await;
    drop(ioc.server.monitored("A").await);
    {
        let mut circuit = ioc.server.written("P").await;
        let put = circuit.written("P", ECA_NORMAL);
        circuit.segment([circuit.rights("A", 2), put]);
    }
    ioc.until("S.D01NV", |nv| nv == PV_NO_READ).await;
    ioc.says("S", "Waiting for D01's value").await;
    // Time for a scan that asks again at once.
    for round in 1..=50i16 {
        {
            let circuit = ioc.server.monitored("L").await;
            circuit.segment([circuit.event("L", f64::from(round))]);
        }
        ioc.until("LAST", |last| last == f64::from(round)).await;
    }
    errlog_flush();
    assert_eq!((ioc.get("S.CPT"), refusals.load(SeqCst)), (0.0, 1));
}

/// Its trigger's put and its detector's get are answered.
async fn point(ioc: &Ioc) {
    {
        let mut circuit = ioc.server.written("P").await;
        let put = circuit.written("P", ECA_NORMAL);
        circuit.segment([put]);
    }
    ioc.reads("A", 5.0).await;
}

const ENDED: [&str; 4] = ["S.ALRT", "S.CPT", "S.D01NV", "S.D01CV"];

#[test]
fn a_right_to_read_taken_away_holds_the_scan_until_it_is_back() {
    with_ioc(&[HELD, LAST].concat(), async |ioc| {
        hold_at_the_first_point(ioc).await;
        asks_no_more(ioc).await;
        change_rights(ioc, &[("A", 3)]).await;
        for _ in ["the scan's", "the link's"] {
            ioc.answers("A", 5.0).await;
        }
        point(ioc).await;
        point(ioc).await;
        ioc.until("S.EXSC", |exsc| exsc == 0.0).await;
        assert_eq!(ENDED.map(|field| ioc.get(field)), [0.0, 3.0, 0.0, 5.0]);
    });
}

/// An aborted scan leaves no get behind that the next one waits for.
#[test]
fn a_scan_held_for_a_right_to_read_ends_at_one_abort() {
    with_ioc(&[HELD, LAST].concat(), async |ioc| {
        hold_at_the_first_point(ioc).await;
        abort(ioc).await;
        ioc.until("S.BUSY", |busy| busy == 0.0).await;
        change_rights(ioc, &[("A", 3)]).await;
        ioc.answers("A", 5.0).await;
        scan(ioc, &["S.D01NV"]).await;
        for _ in 0..3 {
            point(ioc).await;
        }
        ioc.until("S.EXSC", |exsc| exsc == 0.0).await;
        assert_eq!(ENDED.map(|field| ioc.get(field)), [0.0, 3.0, 0.0, 5.0]);
    });
}

/// The scan goes on without a detector whose channel is lost and not back in
/// time, as it does where the right was there.
#[test]
fn a_scan_held_for_a_right_to_read_goes_on_when_the_channel_is_lost() {
    // On a circuit of its own, or its trigger goes with it.
    let records = HELD.replace("\"3\"", "\"1\"").replace("\"A\"", "\"a\"");
    let server = Server::start_with(&[("EPICS_CA_CONN_TMO", "1")], None);
    with_started(server, async |server| {
        let ioc = Ioc::new(server, &records).await;
        scan(&ioc, &["S.D01NV", "S.T1NV"]).await;
        {
            let circuit = ioc.server.monitored("a").await;
            circuit.segment([circuit.rights("a", 2)]);
        }
        ioc.until("S.D01NV", |nv| nv != PV_OK).await;
        ioc.moves("P").await;
        ioc.says("S", "Waiting for D01's value").await;
        let stall = ioc.server.stall('a');
        {
            let circuit = ioc.server.monitored("a").await;
            circuit.segment([circuit.disconnect("a")]);
        }
        ioc.says("S", "Waiting for D01PV to connect").await;
        ioc.until("S.EXSC", |exsc| exsc == 0.0).await;
        assert_eq!(["S.ALRT", "S.CPT"].map(|field| ioc.get(field)), [1.0, 1.0]);
        drop(stall);
    });
}

#[test]
fn a_link_renamed_without_its_right_to_read_gives_its_channel_back() {
    with_ioc(&[HELD, LAST].concat(), async |ioc| {
        hold_at_the_first_point(ioc).await;
        abort(ioc).await;
        ioc.until("S.BUSY", |busy| busy == 0.0).await;
        ioc.name("S", "D01PV", "B").await;
        drop(ioc.server.cleared("A").await);
        ioc.until("S.D01NV", |nv| nv == PV_OK).await;
    });
}

async fn abort(ioc: &Ioc) {
    ioc.write("S", "EXSC", EpicsValue::Short(0)).await;
}

/// What rsrv answers a get of a text that is no number with.
const ECA_GETFAIL: u32 = 152;

/// Refuses the get of `A`.
async fn refuse(ioc: &Ioc) {
    let mut circuit = ioc.server.read("A").await;
    let refusal = circuit.refused("A", ECA_GETFAIL);
    circuit.segment([refusal]);
}

/// No get of `A` comes for longer than the pause between two tries.
async fn asks_no_more(ioc: &Ioc) {
    // absence-window: a get too many shows nothing else to wait for.
    let asked = timeout(Duration::from_millis(1500), ioc.server.read("A")).await;
    assert!(asked.is_err(), "a get too many");
}

/// The scan holds at a get the server refuses, here of its last point, and
/// sends it again after a pause.
#[test]
fn a_get_the_server_refuses_is_sent_again_after_a_pause() {
    const RECORDS: &str = r#"
        record(sscan, "S") {
          field(NPTS, "2") field(D01PV, "A") field(D02PV, "B") field(T1PV, "P")
        }
    "#;
    with_ioc(RECORDS, async |ioc| {
        let refusals = logged_refusals();
        scan(ioc, &["S.D01NV", "S.D02NV", "S.T1NV"]).await;
        ioc.moves("P").await;
        ioc.answers("AB", 4.0).await;
        ioc.moves("P").await;
        ioc.answers("B", 6.0).await;
        for _ in 0..2 {
            drop(ioc.server.read("A").await);
            let refused = Instant::now();
            refuse(ioc).await;
            ioc.says("S", "Waiting for D01's value").await;
            drop(ioc.server.read("A").await);
            assert!(refused.elapsed() >= Duration::from_secs(1));
        }
        for name in ["B", ""] {
            let name = EpicsValue::String(name.into());
            let put = ioc
                .db
                .put_record_field_from_ca_no_notify("S", "D01PV", name);
            assert!(put.await.is_err(), "a PV name changes in a scan");
        }
        ioc.answers("A", 5.0).await;
        ioc.until("S.EXSC", |exsc| exsc == 0.0).await;
        errlog_flush();
        assert_eq!(refusals.load(SeqCst), 1);
        assert_eq!(ENDED.map(|field| ioc.get(field)), [0.0, 2.0, 0.0, 5.0]);
        assert_eq!(ioc.get("S.D02CV"), 6.0);
    });
}

/// A change of its link sends a refused get at once, and the end of the pause
/// no second one: not while the first is out, nor once it is answered and the
/// scan waits for its after-scan link.
#[test]
fn a_refused_get_is_sent_once_at_a_change_of_its_link() {
    const RECORDS: &str = r#"
        record(sscan, "S") {
          field(NPTS, "2") field(D01PV, "A") field(T1PV, "P") field(ASPV, "Q") field(ASWAIT, "Wait")
        }
    "#;
    with_ioc(&[RECORDS, LAST].concat(), async |ioc| {
        let refusals = logged_refusals();
        scan(ioc, &["S.D01NV", "S.T1NV", "S.ASNV"]).await;
        ioc.moves("P").await;
        refuse(ioc).await;
        change_rights(ioc, &[("A", 1)]).await;
        let answer = ioc.server.read("A").await.read("A", 5.0);
        change_rights(ioc, &[("A", 3)]).await;
        asks_no_more(ioc).await;
        ioc.server.monitored("A").await.segment([answer]);

        drop(ioc.server.written("P").await);
        assert_eq!(ioc.message("S"), "Scanning ...");
        ioc.moves("P").await;
        refuse(ioc).await;
        change_rights(ioc, &[("A", 1)]).await;
        ioc.answers("A", 6.0).await;
        drop(ioc.server.written("Q").await);
        asks_no_more(ioc).await;
        ioc.moves("Q").await;
        ioc.until("S.BUSY", |busy| busy == 0.0).await;
        errlog_flush();
        assert_eq!(refusals.load(SeqCst), 2);
        assert_eq!(ENDED.map(|field| ioc.get(field)), [0.0, 2.0, 0.0, 6.0]);
    });
}

/// A paused scan sends no get; the end of the pause does.
#[test]
fn a_refused_get_waits_for_the_end_of_a_pause() {
    const RECORDS: &str = r#"
        record(sscan, "S") { field(NPTS, "1") field(R1PV, "A") field(D01PV, "B") }
    "#;
    with_ioc(RECORDS, async |ioc| {
        scan(ioc, &["S.R1NV", "S.D01NV"]).await;
        ioc.answers("B", 4.0).await;
        drop(ioc.server.read("A").await);
        ioc.put("S", "PAUS").await;
        refuse(ioc).await;
        asks_no_more(ioc).await;
        assert_eq!(ioc.message("S"), "Scan pause asserted");
        ioc.write("S", "PAUS", EpicsValue::Short(0)).await;
        ioc.says("S", "Waiting for R1's value").await;
        ioc.answers("A", 5.0).await;
        ioc.until("S.EXSC", |exsc| exsc == 0.0).await;
        assert_eq!(
            ["S.ALRT", "S.CPT", "S.R1CV", "S.D01CV"].map(|field| ioc.get(field)),
            [0.0, 1.0, 5.0, 4.0]
        );
    });
}

/// An abort waits for the get that is out, but asks no more.
#[test]
fn an_abort_ends_at_a_refused_get() {
    with_ioc(HELD, async |ioc| {
        scan(ioc, &["S.D01NV", "S.T1NV"]).await;
        ioc.moves("P").await;
        drop(ioc.server.read("A").await);
        abort(ioc).await;
        ioc.says("S", "Abort: waiting for callback(s)").await;
        refuse(ioc).await;
        ioc.until("S.BUSY", |busy| busy == 0.0).await;
        assert_eq!(ioc.get("S.CPT"), 0.0);
    });
}

/// What answers a killed scan's refused get is no value of the next scan.
#[test]
fn a_late_answer_to_a_refused_get_counts_for_no_later_point() {
    const RECORD_SCALAR_DATA: f64 = 15.0;
    with_ioc(&[HELD, LAST].concat(), async |ioc| {
        scan(ioc, &["S.D01NV", "S.T1NV"]).await;
        ioc.moves("P").await;
        refuse(ioc).await;
        change_rights(ioc, &[("A", 1)]).await;
        let late = ioc.server.read("A").await.read("A", 9.0);
        while ioc.get("S.BUSY") != 0.0 {
            abort(ioc).await;
        }
        ioc.put("S", "EXSC").await;
        ioc.moves("P").await;
        ioc.until("S.FAZE", |faze| faze == RECORD_SCALAR_DATA).await;
        ioc.server.monitored("A").await.segment([late]);
        ioc.answers("A", 5.0).await;
        drop(ioc.server.written("P").await);
        assert_eq!(["S.CPT", "S.D01CV"].map(|field| ioc.get(field)), [1.0, 5.0]);
        for _ in 0..2 {
            point(ioc).await;
        }
        ioc.until("S.EXSC", |exsc| exsc == 0.0).await;
        assert_eq!(ENDED.map(|field| ioc.get(field)), [0.0, 3.0, 0.0, 5.0]);
    });
}

/// Runs `body` with a scan of `records`, whose detectors `A` and `B` are
/// arrays, got whole behind the points.
fn with_arrays(records: &str, body: impl AsyncFnOnce(&Ioc)) {
    with_server(async |server| {
        server.array("A", 2);
        server.array("B", 2);
        body(&Ioc::new(server, records).await).await;
    });
}

/// Answers the gets of one element all points of `S` have, up to those of its
/// `arrays`.
async fn points_before(ioc: &Ioc, arrays: &str) {
    const ARRAY_GET_CALLBACK_WAIT: f64 = 3.0;
    ioc.answers(arrays, 1.0).await;
    ioc.until("S.DSTATE", |dstate| dstate == ARRAY_GET_CALLBACK_WAIT)
        .await;
}

/// The array `S` read last from a detector.
fn array_read(ioc: &Ioc, detector: &str) -> Vec<f32> {
    let array = ioc.db.get_pv(format!("S.{detector}DA"));
    match array.expect("a field") {
        EpicsValue::FloatArray(read) => read[..2].to_vec(),
        read => panic!("{read:?}"),
    }
}

/// The gets of whole arrays behind the points are held for as well, when all
/// others are answered too.
#[test]
fn a_refused_array_is_waited_for() {
    const RECORDS: &str = r#"
        record(sscan, "S") {
          field(NPTS, "2") field(D01PV, "A") field(D02PV, "B") field(ACQT, "1D ARRAY")
        }
    "#;
    with_arrays(RECORDS, async |ioc| {
        let refusals = logged_refusals();
        scan(ioc, &["S.D01NV", "S.D02NV"]).await;
        points_before(ioc, "AB").await;
        refuse(ioc).await;
        ioc.says("S", "Waiting for D01's value").await;
        ioc.answers("B", 7.0).await;
        ioc.answers("A", 5.0).await;
        ioc.until("S.BUSY", |busy| busy == 0.0).await;
        errlog_flush();
        assert_eq!(refusals.load(SeqCst), 1);
        assert_eq!(ioc.get("S.ALRT"), 0.0);
        let read = ["D01", "D02"].map(|detector| array_read(ioc, detector));
        assert_eq!(read, [[5.0; 2], [7.0; 2]]);
    });
}

/// The next scan's gets are its own, not what answers a killed one's.
#[test]
fn a_late_answer_to_a_refused_array_is_not_the_next_scans() {
    const RECORD_SCALAR_DATA: f64 = 15.0;
    const RECORDS: &str = r#"
        record(sscan, "S") { field(NPTS, "2") field(D01PV, "A") field(ACQT, "1D ARRAY") }
    "#;
    with_arrays(RECORDS, async |ioc| {
        scan(ioc, &["S.D01NV"]).await;
        points_before(ioc, "A").await;
        refuse(ioc).await;
        let late = ioc.server.read("A").await.read("A", 9.0);
        while ioc.get("S.BUSY") != 0.0 {
            abort(ioc).await;
        }
        ioc.put("S", "EXSC").await;
        ioc.until("S.FAZE", |faze| faze == RECORD_SCALAR_DATA).await;
        ioc.server.monitored("A").await.segment([late]);
        points_before(ioc, "A").await;
        ioc.answers("A", 5.0).await;
        ioc.until("S.BUSY", |busy| busy == 0.0).await;
        assert_eq!(array_read(ioc, "D01"), [5.0; 2]);
    });
}

const INVALID: f64 = 3.0;

/// A wait record for each of the inputs A to L. It puts the sum of the input,
/// of a second one without a link, and of a third from the local `LOCAL`, and
/// its forward link counts its passes.
fn sums() -> String {
    const LOCAL: &str = r#"record(ao, "LOCAL") { field(VAL, "1000") field(PINI, "YES") }"#;
    let sums = ('A'..='L').map(|input| {
        let [plain, local] = [1, 2].map(|by| letter_after(input, by));
        format!(
            r#"
            record(swait, "W{input}") {{
              field(CALC, "{input}+{plain}+{local}") field(IN{input}N, "{input}")
              field(IN{local}N, "LOCAL") field(OUTN, "TO{input}") field(FLNK, "RUNS{input}")
            }}
            record(ao, "TO{input}") {{ }}
            record(calc, "RUNS{input}") {{ field(CALC, "VAL+1") }}
            "#
        )
    });
    sums.chain([LOCAL.to_owned()]).collect()
}

fn letter_after(input: char, by: u8) -> char {
    char::from(b'A' + (input as u8 - b'A' + by) % 12)
}

impl Ioc {
    /// Each of [`sums`] after a pass with `plain` in its second input: the
    /// put to its output, and its alarm.
    async fn sums_with(&self, plain: f64) -> [(f64, f64); 12] {
        let mut sums = [(0.0, 0.0); 12];
        for (input, sum) in ('A'..='L').zip(&mut sums) {
            let [record, runs] = ["W", "RUNS"].map(|name| format!("{name}{input}"));
            let before = self.get(&runs);
            let field = letter_after(input, 1).to_string();
            self.write(&record, &field, EpicsValue::Double(plain)).await;
            self.until(&runs, |runs| runs > before).await;
            *sum = (
                self.get(&format!("TO{input}")),
                self.get(&format!("{record}.SEVR")),
            );
        }
        sums
    }

    /// `value` to the monitors of `names`, which are of one letter, and the
    /// client has it when this returns.
    async fn brings(&self, names: &str, value: f64) {
        let circuit = self.server.monitored(names).await;
        let names = names.chars().map(String::from);
        circuit.segment(names.map(|name| circuit.event(&name, value)));
    }

    /// Names `out` as `record`'s output, which had none: no pass before this
    /// has a put open, behind which the next one's is plain and brings no
    /// FLNK of its own.
    async fn puts_to(&self, record: &str, out: &str) {
        let name = EpicsValue::String(out.into());
        self.write(record, "OUTN", name).await;
        self.until(&format!("{record}.OUTV"), |v| v == PV_OK).await;
    }

    /// The server of `names` goes, `links` tell so, and comes back. No value
    /// came since.
    async fn restart(&self, names: &str, links: &[String]) {
        drop(self.goes(names, links).await);
        for link in links {
            self.until(link, |v| v == PV_OK).await;
        }
    }

    /// The server of `names` goes until the [`Stall`] drops; `links` tell so.
    async fn goes(&self, names: &str, links: &[String]) -> Stall<'_> {
        let stall = self.server.stall('A');
        {
            let circuit = self.server.monitored(names).await;
            let names = names.chars().map(String::from);
            circuit.segment(names.map(|name| circuit.disconnect(&name)));
        }
        for link in links {
            self.until(link, |v| v != PV_OK).await;
        }
        stall
    }

    async fn passes(&self, sums: [(f64, f64); 12], plain: f64) {
        let deadline = deadline_from_now(FACT_BUDGET);
        while self.sums_with(plain).await != sums {
            assert!(Instant::now() < deadline, "not {sums:?}");
        }
    }
}

const INPUTS: &str = "ABCDEFGHIJKL";

/// The status of the link of each of [`INPUTS`].
fn links() -> Vec<String> {
    let link = |input| format!("W{input}.IN{input}V");
    INPUTS.chars().map(link).collect()
}

/// [`sums`] with the 5 its server has before a restart.
async fn with_fives(server: Arc<Server>) -> Ioc {
    let ioc = Ioc::new(server, &sums()).await;
    for link in links() {
        ioc.until(&link, |v| v == PV_OK).await;
    }
    ioc.brings(INPUTS, 5.0).await;
    ioc.passes([(1015.0, 0.0); 12], 10.0).await;
    ioc
}

/// A pass between a link's reconnect and the connection's first value has no
/// input: it puts what it put in the outage, in alarm, and not a sum with the
/// value of the connection before.
#[test]
fn a_wait_record_computes_with_no_value_from_before_a_restart() {
    with_server(async |server| {
        let ioc = with_fives(server).await;
        ioc.restart(INPUTS, &links()).await;
        assert_eq!(ioc.sums_with(20.0).await, [(1015.0, INVALID); 12]);
        drop(ioc.server.reconnected(INPUTS).await);
        ioc.brings(INPUTS, 7.0).await;
        ioc.passes([(1027.0, 0.0); 12], 20.0).await;
    });
}

/// The same for as long as the server that came back denies READ.
#[test]
fn a_wait_record_computes_with_no_value_it_may_not_read_any_more() {
    with_server(async |server| {
        let ioc = with_fives(server).await;
        for name in ["A", "B", "C", "D", "E", "F", "G", "H", "I", "J", "K", "L"] {
            ioc.server.leave(name, 2);
        }
        ioc.restart(INPUTS, &links()).await;
        drop(ioc.server.reconnected(INPUTS).await);
        for plain in [20.0, 30.0] {
            assert_eq!(ioc.sums_with(plain).await, [(1015.0, INVALID); 12]);
        }
        {
            let circuit = ioc.server.monitored(INPUTS).await;
            let names = INPUTS.chars().map(String::from);
            circuit.segment(
                names.flat_map(|name| [circuit.rights(&name, 3), circuit.event(&name, 7.0)]),
            );
        }
        ioc.passes([(1027.0, 0.0); 12], 20.0).await;
    });
}

/// Nor with one from before the right to read went away. The next comes with
/// the right, or is asked for where the server sends none.
fn a_wait_record_waits_for_a_value_with_its_right_to_read(sent: bool) {
    with_server(async |server| {
        let ioc = with_fives(server).await;
        let rights = async |bits| {
            let circuit = ioc.server.monitored(INPUTS).await;
            let names = INPUTS.chars().map(String::from);
            circuit.segment(names.map(|name| circuit.rights(&name, bits)));
        };
        rights(2).await;
        ioc.passes([(1015.0, INVALID); 12], 10.0).await;
        rights(3).await;
        drop(ioc.server.read(INPUTS).await);
        assert_eq!(ioc.sums_with(30.0).await, [(1015.0, INVALID); 12]);
        if sent {
            ioc.brings(INPUTS, 7.0).await;
        } else {
            ioc.answers(INPUTS, 7.0).await;
        }
        ioc.passes([(1027.0, 0.0); 12], 20.0).await;
    });
}

#[test]
fn a_wait_record_waits_for_the_value_sent_with_its_right_to_read() {
    a_wait_record_waits_for_a_value_with_its_right_to_read(true);
}

#[test]
fn a_wait_record_asks_for_a_value_with_its_right_to_read() {
    a_wait_record_waits_for_a_value_with_its_right_to_read(false);
}

/// Nor with a value of its first connection, which brought none.
#[test]
fn a_wait_record_computes_with_no_value_it_never_could_read() {
    with_server(async |server| {
        server.leave("A", 2);
        let ioc = Ioc::new(server, &sums()).await;
        ioc.until("WA.INAV", |v| v == PV_OK).await;
        assert_eq!(ioc.sums_with(20.0).await[0].1, INVALID);
        {
            let circuit = ioc.server.monitored("A").await;
            circuit.segment([circuit.rights("A", 3), circuit.event("A", 7.0)]);
        }
        let deadline = deadline_from_now(FACT_BUDGET);
        while ioc.sums_with(20.0).await[0] != (1027.0, 0.0) {
            assert!(Instant::now() < deadline, "no sum");
        }
    });
}

/// A value that comes ahead of its link's connect is the connection's.
#[test]
fn a_wait_record_computes_with_a_value_ahead_of_its_links_connect() {
    with_reconnect(Some(("A", 30.0)), async |server| {
        let ioc = with_fives(server).await;
        ioc.restart("A", &links()[..1]).await;
        assert_eq!(ioc.sums_with(20.0).await[0], (1050.0, 0.0));
    });
}

/// A link whose server says nothing of its connect is given up on, and its
/// value is as little the present connection's.
#[test]
fn a_wait_record_computes_with_no_old_value_on_a_connect_that_is_not_answered() {
    let server = Server::start_with(&[("EPICS_CA_CONN_TMO", "1")], None);
    with_started(server, async |server| {
        let ioc = with_fives(server).await;
        ioc.server.mute("A");
        ioc.restart("A", &links()[..1]).await;
        assert_eq!(ioc.sums_with(20.0).await[0], (1015.0, INVALID));
        drop(ioc.server.reconnected("A").await);
        ioc.brings("A", 7.0).await;
        let deadline = deadline_from_now(FACT_BUDGET);
        while ioc.sums_with(20.0).await[0] != (1027.0, 0.0) {
            assert!(Instant::now() < deadline, "no sum");
        }
    });
}

/// Without a value of the connection DOL has, the output gets the one of the
/// last pass, as in the outage.
#[test]
fn a_wait_record_puts_no_dol_value_from_before_a_restart() {
    const RECORDS: &str = r#"
        record(swait, "W") {
          field(CALC, "1") field(DOPT, "Use DOL") field(DOLN, "A") field(OUTN, "TO")
          field(FLNK, "RUNS")
        }
        record(ao, "TO") { }
        record(calc, "RUNS") { field(CALC, "VAL+1") }
    "#;
    async fn pass(ioc: &Ioc) -> f64 {
        let before = ioc.get("RUNS");
        ioc.put("W", "PROC").await;
        ioc.until("RUNS", |runs| runs > before).await;
        ioc.get("TO")
    }
    async fn puts(ioc: &Ioc, value: f64) {
        let deadline = deadline_from_now(FACT_BUDGET);
        while pass(ioc).await != value {
            assert!(Instant::now() < deadline, "not {value}");
        }
    }
    with_ioc(&[RECORDS, LAST].concat(), async |ioc| {
        for link in ["W.DOLV", "W.OUTV", "LAST.INAV"] {
            ioc.until(link, |v| v == PV_OK).await;
        }
        ioc.brings("A", 3.0).await;
        puts(ioc, 3.0).await;
        {
            let circuit = ioc.server.monitored("AL").await;
            circuit.segment([circuit.event("A", 5.0), circuit.event("L", 1.0)]);
        }
        ioc.until("LAST", |last| last == 1.0).await;
        ioc.restart("A", &["W.DOLV".into()]).await;
        assert_eq!(pass(ioc).await, 3.0);
        drop(ioc.server.reconnected("A").await);
        ioc.brings("A", 7.0).await;
        puts(ioc, 7.0).await;
    });
}

/// A pass by one input takes no value another one had before a restart.
#[test]
fn a_wait_record_scanned_by_an_input_has_no_other_from_before_a_restart() {
    const RECORDS: &str = r#"
        record(swait, "W") {
          field(CALC, "A+B") field(INAN, "A") field(INAP, "1") field(INBN, "B") field(INBP, "1")
          field(SCAN, "I/O Intr") field(FLNK, "RUNS")
        }
        record(ao, "TO") { }
        record(calc, "RUNS") { field(CALC, "VAL+1") field(FLNK, "SEEN") }
        record(calc, "SEEN") { field(CALC, "A") field(INPA, "TO") }
    "#;
    with_ioc(RECORDS, async |ioc| {
        for link in ["W.INAV", "W.INBV"] {
            ioc.until(link, |v| v == PV_OK).await;
        }
        ioc.brings("A", 5.0).await;
        ioc.brings("B", 10.0).await;
        ioc.until("W.VAL", |sum| sum == 15.0).await;
        ioc.puts_to("W", "TO").await;
        ioc.brings("B", 11.0).await;
        ioc.until("SEEN", |sum| sum == 16.0).await;
        ioc.restart("A", &["W.INAV".into()]).await;
        let before = ioc.get("RUNS");
        ioc.brings("B", 20.0).await;
        ioc.until("RUNS", |runs| runs > before).await;
        assert_eq!((ioc.get("TO"), ioc.get("W.SEVR")), (16.0, INVALID));
        drop(ioc.server.reconnected("A").await);
        ioc.brings("A", 7.0).await;
        ioc.until("SEEN", |sum| sum == 27.0).await;
        assert_eq!(ioc.get("W.SEVR"), 0.0);
    });
}

/// An input that does not scan the record brings the pass it was missing in,
/// and no other.
#[test]
fn a_wait_record_passes_again_with_the_value_it_was_missing() {
    const RECORDS: &str = r#"
        record(swait, "W") {
          field(CALC, "A+B") field(INAN, "A") field(INAP, "1") field(INBN, "B") field(INBP, "0")
          field(SCAN, "I/O Intr") field(FLNK, "RUNS")
        }
        record(ao, "TO") { }
        record(calc, "RUNS") { field(CALC, "VAL+1") field(FLNK, "SEEN") }
        record(calc, "SEEN") { field(CALC, "A") field(INPA, "TO") }
    "#;
    with_ioc(RECORDS, async |ioc| {
        let runs = async |count: f64| ioc.until("RUNS", |runs| runs == count).await;
        for link in ["W.INAV", "W.INBV"] {
            ioc.until(link, |v| v == PV_OK).await;
        }
        ioc.brings("B", 10.0).await;
        ioc.brings("A", 5.0).await;
        ioc.until("W.VAL", |sum| sum == 15.0).await;
        ioc.puts_to("W", "TO").await;
        ioc.brings("A", 6.0).await;
        ioc.until("SEEN", |sum| sum == 16.0).await;
        ioc.restart("AB", &["W.INAV".into(), "W.INBV".into()]).await;
        let before = ioc.get("RUNS");
        ioc.brings("A", 7.0).await;
        runs(before + 1.0).await;
        assert_eq!((ioc.get("TO"), ioc.get("W.SEVR")), (16.0, INVALID));
        ioc.brings("B", 20.0).await;
        runs(before + 2.0).await;
        assert_eq!((ioc.get("TO"), ioc.get("W.SEVR")), (27.0, 0.0));
        ioc.brings("B", 30.0).await;
        ioc.brings("A", 8.0).await;
        ioc.until("SEEN", |sum| sum == 38.0).await;
        assert_eq!(ioc.get("RUNS"), before + 3.0);
    });
}

/// A value ahead of its link's connect passes the record behind it, and once:
/// a pass ahead of it has no input, and puts what the last one put.
#[test]
fn a_wait_record_passes_once_with_a_value_ahead_of_its_links_connect() {
    const CASES: [(u8, f32); 4] = [(0, 0.0), (0, 0.1), (1, 0.0), (1, 0.1)];
    const MISSED: [&str; 4] = ["A", "B", "C", "D"];
    const SCANNING: &str = "EFGH";
    /// `SERVED` is 1 once each record had what came ahead of `L`.
    const SERVED: &str = r#"
        record(swait, "SERVED") {
          field(CALC, "A") field(INAN, "L") field(INAP, "1") field(SCAN, "I/O Intr")
        }
    "#;
    let mut records = SERVED.to_string();
    for (((inap, _), a), b) in CASES.iter().zip(MISSED).zip(SCANNING.chars()) {
        records += &format!(
            r#"
            record(swait, "W{a}") {{
              field(CALC, "A+B") field(INAN, "{a}") field(INAP, "{inap}")
              field(INBN, "{b}") field(INBP, "1") field(SCAN, "I/O Intr") field(FLNK, "RUNS{a}")
            }}
            record(ao, "TO{a}") {{ }}
            record(calc, "RUNS{a}") {{ field(CALC, "VAL+1") field(FLNK, "SEEN{a}") }}
            record(calc, "SEEN{a}") {{ field(CALC, "A") field(INPA, "TO{a}") }}
            "#
        );
    }
    with_ioc(&records, async |ioc| {
        let missed = MISSED.concat();
        let each = |field: &str| MISSED.map(|a| field.replace('*', a));
        let all = async |field: &str, value: f64| {
            for field in each(field) {
                ioc.until(&field, |v| v == value).await;
            }
        };
        let get = |field: &str| each(field).map(|field| ioc.get(&field));
        for link in ["W*.INAV", "W*.INBV", "SERVED.INAV"] {
            all(link, PV_OK).await;
        }
        drop(ioc.server.monitored("L").await);
        ioc.brings(&missed, 5.0).await;
        ioc.brings(SCANNING, 10.0).await;
        all("W*.VAL", 15.0).await;
        for ((_, odly), a) in CASES.iter().zip(MISSED) {
            let record = format!("W{a}");
            ioc.write(&record, "ODLY", EpicsValue::Float(*odly)).await;
            ioc.puts_to(&record, &format!("TO{a}")).await;
        }
        ioc.brings(SCANNING, 11.0).await;
        all("SEEN*", 16.0).await;
        let before = get("RUNS*");
        let passed = async |passes: f64, to: f64, severity: f64| {
            let passed = before.map(|runs| runs + passes);
            for (runs, count) in each("RUNS*").iter().zip(passed) {
                ioc.until(runs, |runs| runs >= count).await;
            }
            assert_eq!(
                (get("RUNS*"), get("TO*"), get("W*.SEVR")),
                (passed, [to; 4], [severity; 4])
            );
        };

        for name in MISSED {
            ioc.server.mute(name);
        }
        drop(ioc.goes(&missed, &each("W*.INAV")).await);
        drop(ioc.server.asked(&missed).await);
        ioc.brings(SCANNING, 20.0).await;
        passed(1.0, 16.0, INVALID).await;

        {
            let circuit = ioc.server.reconnected(&missed).await;
            let ahead = MISSED.map(|name| circuit.event(name, 30.0));
            circuit.segment(ahead.into_iter().chain([circuit.event("L", 1.0)]));
        }
        all("SERVED", 1.0).await;
        {
            let mut circuit = ioc.server.asked(&missed).await;
            let connects = MISSED.map(|name| circuit.control(name));
            circuit.segment(connects);
        }
        ioc.answers(&missed, 30.0).await;
        passed(2.0, 50.0, 0.0).await;
        ioc.brings(SCANNING, 21.0).await;
        passed(3.0, 51.0, 0.0).await;
    });
}
