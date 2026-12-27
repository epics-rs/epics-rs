//! What a client is told of PUTs that wait for their processing
//! (`record[block=true]`), over every driver.

use std::collections::HashMap;
use std::net::SocketAddr;
use std::sync::{Arc, mpsc};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::background::callback_executor::set_parallel_threads;
use epics_base_rs::runtime::task::{CallbackPriority, callbacks_drained, request_callback};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::busy::BusyRecord;
use epics_base_rs::types::EpicsValue;
use fact_budget::FACT_BUDGET;

use super::crossed_exec::op;
#[cfg(tokio_backend)]
use super::read_race::driven_by_tokio;
use super::read_race::{Client, driven_by, op_reply};
use crate::codec::PvaCodec;
use crate::proto::Command;
use crate::pv_request::{PvRequestExpr, build_pv_request_value_only};
use crate::server::native_source::PvDatabaseSource;
use crate::server_native::blocking::tests::harness_reactor;
use crate::server_native::driver::DriverKind;
use crate::server_native::source::DynSource;

const DB: &str = r#"
record(ao, "dut") {}
record(ao, "NEXT") {}
record(ao, "W1") {}
record(ao, "W2") {}
record(ao, "W3") {}
record(ao, "W4") {}
record(ao, "W5") {}
record(ao, "W6") {}
record(ao, "W7") {}
record(ao, "W8") {}
"#;

fn wait_until(what: &str, done: impl Fn() -> bool) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    while !done() {
        assert!(Instant::now() < deadline, "timed out waiting for {what}");
        std::thread::sleep(Duration::from_micros(50));
    }
}

/// Keeps the low band's one worker in a callback until the sender drops.
fn hold_low_band() -> mpsc::Sender<()> {
    let (running_tx, running) = mpsc::channel();
    let (hold, held) = mpsc::channel::<()>();
    request_callback(CallbackPriority::Low, move || {
        running_tx.send(()).unwrap();
        let _ = held.recv();
    })
    .unwrap();
    running.recv_timeout(FACT_BUDGET).unwrap();
    hold
}

struct Ioc<S> {
    _server: S,
    db: Arc<PvDatabase>,
    addr: SocketAddr,
}

impl<S> Ioc<S> {
    fn start(serve: impl FnOnce(DynSource) -> (S, SocketAddr)) -> Self {
        set_parallel_threads(1, Some(CallbackPriority::Low));
        let (tx, rx) = mpsc::channel();
        let _build = harness_reactor().spawn(async move {
            let ioc = IocBuilder::new()
                .db_string(DB, &HashMap::new())
                .unwrap()
                .record("BUSY", BusyRecord::default());
            let _ = tx.send(ioc.build().await.unwrap().0);
        });
        let db = rx.recv_timeout(FACT_BUDGET).expect("the database");
        let (server, addr) = serve(Arc::new(PvDatabaseSource::new(db.clone())));
        Ioc {
            _server: server,
            db,
            addr,
        }
    }

    fn holds(&self, record: &str, value: f64) -> bool {
        let record = self.db.get_record(record).unwrap();
        let held = record.read().record.get_field("VAL");
        held == Some(EpicsValue::Double(value))
    }
}

/// The op `ioid` of a waiting PUT on `sid`, ready for its EXECs.
fn init_put(client: &mut Client, sid: u32, ioid: u32) {
    let req = PvRequestExpr::parse("record[block=true]field(value)")
        .unwrap()
        .encode(false);
    client.send(&PvaCodec::new().build_put_init(sid, ioid, &req));
    assert_eq!(op_reply(&client.reply(Command::Put)), (ioid, 0x08, true));
}

fn put(client: &mut Client, sid: u32, ioid: u32, value: f64) {
    let value = value.to_le_bytes();
    client.send(&op(Command::Put, sid, ioid, 0, &[&[1, 0b10], &value]));
}

/// The `index` of `BUSY`'s `enum_t`.
fn put_busy(client: &mut Client, sid: u32, ioid: u32, value: i32) {
    let value = value.to_le_bytes();
    client.send(&op(Command::Put, sid, ioid, 0, &[&[1, 0b100], &value]));
}

/// The last PUT ends in its own pass once the band has given the answers of
/// those before it.
fn a_later_put_is_answered_behind_the_earlier_ones<S>(
    serve: impl FnOnce(DynSource) -> (S, SocketAddr),
) {
    const WAITING: u32 = 8;
    let ioc = Ioc::start(serve);
    let mut client = Client::connect(ioc.addr);
    let channels: Vec<(u32, u32)> = (1..=WAITING + 1)
        .map(|ioid| {
            let name = if ioid > WAITING {
                "NEXT".to_string()
            } else {
                format!("W{ioid}")
            };
            let sid = client.create(1 + ioid, &name);
            init_put(&mut client, sid, ioid);
            (sid, ioid)
        })
        .collect();
    let (&(last_sid, last), waiting) = channels.split_last().unwrap();
    let expected: Vec<_> = (1..=last).map(|ioid| (ioid, 0, true)).collect();
    for round in 1..=100 {
        let value = f64::from(round);
        let hold = hold_low_band();
        for &(sid, ioid) in waiting {
            put(&mut client, sid, ioid, value);
        }
        wait_until("the waiting PUTs", || {
            ioc.holds(&format!("W{WAITING}"), value)
        });
        client.race(move |mut client| {
            put(&mut client, last_sid, last, value);
            drop(hold);
            wait_until("the waiting PUTs' answers", callbacks_drained);
        });
        let replies: Vec<_> = (1..=last)
            .map(|_| op_reply(&client.reply(Command::Put)))
            .collect();
        assert_eq!(replies, expected, "round {round}");
    }
}

fn a_get_passes_a_waiting_put<S>(serve: impl FnOnce(DynSource) -> (S, SocketAddr)) {
    let ioc = Ioc::start(serve);
    let mut client = Client::connect(ioc.addr);
    let first = client.sid;
    let second = client.create(2, "NEXT");
    init_put(&mut client, first, 1);
    let codec = PvaCodec::new();
    client.send(&codec.build_get_init(second, 2, &build_pv_request_value_only(false)));
    assert_eq!(op_reply(&client.reply(Command::Get)), (2, 0x08, true));

    let hold = hold_low_band();
    put(&mut client, first, 1, 1.0);
    client.send(&codec.build_get(second, 2));
    let (command, body) = client.next();
    assert_eq!(command, Command::Get.code());
    assert_eq!(op_reply(&body), (2, 0, true));
    drop(hold);
    assert_eq!(op_reply(&client.reply(Command::Put)), (1, 0, true));
}

/// C queues the put's monitor events before `callDone` queues its answer.
fn an_update_comes_before_the_answer_of_its_put<S>(
    serve: impl FnOnce(DynSource) -> (S, SocketAddr),
) {
    let ioc = Ioc::start(serve);
    let mut client = Client::connect(ioc.addr);
    let sid = client.sid;
    init_put(&mut client, sid, 1);
    let (codec, req) = (PvaCodec::new(), build_pv_request_value_only(false));
    client.send(&codec.build_monitor_init(sid, 2, &req, None));
    assert_eq!(op_reply(&client.reply(Command::Monitor)), (2, 0x08, true));
    client.send(&codec.build_monitor_start(sid, 2));
    client.reply(Command::Monitor);
    for round in 1..=200 {
        let hold = (round % 2 == 0).then(hold_low_band);
        put(&mut client, sid, 1, f64::from(round));
        drop(hold);
        let commands = [(); 2].map(|()| client.next().0);
        let expected = [Command::Monitor, Command::Put].map(|c| c.code());
        assert_eq!(commands, expected, "round {round}");
    }
}

/// `busy` keeps the first client's PUT open; whatever ends that PUT hands the
/// record to the second client's.
fn an_ended_put_hands_its_record_on<S>(serve: impl FnOnce(DynSource) -> (S, SocketAddr)) {
    let ioc = Ioc::start(serve);
    let codec = PvaCodec::new();
    let ends: [(&str, fn(&PvaCodec, u32) -> Option<Vec<u8>>); 4] = [
        ("DESTROY_REQUEST", |codec, sid| {
            Some(codec.build_destroy_request(sid, 1))
        }),
        ("DESTROY_CHANNEL", |codec, sid| {
            Some(codec.build_destroy_channel(sid, 2))
        }),
        ("CANCEL_REQUEST", |_, sid| {
            let body = [sid.to_le_bytes(), 1u32.to_le_bytes()].concat();
            Some(message(Command::CancelRequest, &body))
        }),
        ("disconnect", |_, _| None),
    ];
    for (end, frame) in ends {
        let mut first = Client::connect(ioc.addr);
        let busy = first.create(2, "BUSY");
        init_put(&mut first, busy, 1);
        put_busy(&mut first, busy, 1, 1);
        let record = ioc.db.get_record("BUSY").unwrap();
        wait_until("the first PUT", || record.read().has_notify());

        let mut second = Client::connect(ioc.addr);
        let sid = second.create(2, "BUSY");
        init_put(&mut second, sid, 1);
        put_busy(&mut second, sid, 1, 0);
        // The connection reads this one after it started the PUT.
        second.create(3, "NEXT");

        match frame(&codec, busy) {
            Some(frame) => first.send(&frame),
            None => drop(first),
        }
        let answer = op_reply(&second.reply(Command::Put));
        assert_eq!(answer, (1, 0, true), "after the first client's {end}");
        wait_until("the record", || !record.read().has_notify());
    }
}

fn message(command: Command, body: &[u8]) -> Vec<u8> {
    use crate::proto::{ByteOrder, PvaHeader};
    let mut frame = Vec::new();
    PvaHeader::application(false, ByteOrder::Little, command.code(), body.len() as u32)
        .write_into(&mut frame);
    frame.extend(body);
    frame
}

#[test]
fn the_blocking_driver_answers_puts_in_their_order() {
    a_later_put_is_answered_behind_the_earlier_ones(driven_by(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_answers_puts_in_their_order() {
    a_later_put_is_answered_behind_the_earlier_ones(driven_by(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_answers_puts_in_their_order() {
    a_later_put_is_answered_behind_the_earlier_ones(driven_by_tokio);
}

#[test]
fn the_blocking_driver_answers_a_get_beside_a_waiting_put() {
    a_get_passes_a_waiting_put(driven_by(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_answers_a_get_beside_a_waiting_put() {
    a_get_passes_a_waiting_put(driven_by(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_answers_a_get_beside_a_waiting_put() {
    a_get_passes_a_waiting_put(driven_by_tokio);
}

#[test]
fn the_blocking_driver_sends_an_update_before_its_put_s_answer() {
    an_update_comes_before_the_answer_of_its_put(driven_by(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_sends_an_update_before_its_put_s_answer() {
    an_update_comes_before_the_answer_of_its_put(driven_by(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_sends_an_update_before_its_put_s_answer() {
    an_update_comes_before_the_answer_of_its_put(driven_by_tokio);
}

#[test]
fn the_blocking_driver_hands_on_the_record_of_an_ended_put() {
    an_ended_put_hands_its_record_on(driven_by(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_hands_on_the_record_of_an_ended_put() {
    an_ended_put_hands_its_record_on(driven_by(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_hands_on_the_record_of_an_ended_put() {
    an_ended_put_hands_its_record_on(driven_by_tokio);
}
