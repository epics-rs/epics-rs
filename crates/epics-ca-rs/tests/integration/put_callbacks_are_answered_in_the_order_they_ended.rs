//! **Put-callbacks of one circuit are answered in the order they were given
//! their answers, whichever thread gave them.**
//!
//! A put-callback's answer follows the passes already on the Low band
//! (`dbNotify.c`, `restartCheck` queues `userCallback` there), so it is given
//! on a callback thread, or by the circuit's own thread when the put is
//! refused. C appends both to `putNotifyQue` (`write_notify_done_callback`,
//! `rsrv/camessage.c:1342`) and one task drains it. An answer of the second
//! kind that goes straight to the circuit overtakes one of the first that
//! still waits to be sent.
//!
//! **Answers that wait for their turn count as owed**: once they are more than
//! a send, no request is taken until some have gone, as C's `camsgtask` stands
//! in `cas_send_bs_msg` when its send buffer is full.

use std::collections::HashMap;
use std::io::Write;
use std::net::SocketAddr;
use std::sync::{Arc, Mutex, mpsc};
use std::time::Duration;

use epics_base_rs::runtime::background::callback_executor::set_parallel_threads;
use epics_base_rs::runtime::task::{CallbackPriority, request_callback};
use epics_base_rs::server::access_security::{parse_acf, serve_acf};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_ca_rs::protocol::{CA_PROTO_ECHO, CA_PROTO_WRITE, CA_PROTO_WRITE_NOTIFY, CaHeader};
use fact_budget::FACT_BUDGET;
use raw_ca::{Circuit, connect_and_handshake, create_channel, write_frame};

const ACF: &str = "ASG(DEFAULT) { RULE(1, WRITE) }\nASG(RO) { RULE(1, READ) }\n";

/// Keeps the Low band's one worker in a callback until the sender drops.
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

/// The routine of `ORDER:HOLD`, which keeps the thread that serves a write to
/// it until `release` drops, and tells of each write.
struct Hold {
    running: mpsc::Receiver<()>,
    release: mpsc::Sender<()>,
}

/// `banded` records whose puts end on the Low band, one that refuses its put
/// and one that ends its own.
async fn database(banded: u32) -> (Arc<PvDatabase>, Hold) {
    set_parallel_threads(1, Some(CallbackPriority::Low));
    let mut records: String = (0..banded)
        .map(|n| format!("record(ao, \"ORDER:BANDED{n}\") {{}}\n"))
        .collect();
    records.push_str(
        "record(sub, \"ORDER:HOLD\") { field(SNAM, \"hold\") }\n\
         record(ao, \"ORDER:REFUSED\") { field(ASG, \"RO\") }\n\
         record(ao, \"ORDER:LAST\") {}\n",
    );
    let (running_tx, running) = mpsc::channel();
    let (release, released) = mpsc::channel::<()>();
    let released = Mutex::new(released);
    let ioc = IocBuilder::new()
        .register_subroutine("hold", move |_| {
            let _ = running_tx.send(());
            let _ = released.lock().unwrap().recv();
            Ok(0)
        })
        .db_string(&records, &HashMap::new())
        .expect("load db string");
    let db = ioc.build().await.expect("iocInit").0;
    serve_acf(&db, Some(parse_acf(ACF).expect("parse ACF")));
    (db, Hold { running, release })
}

/// A circuit that was sent puts with a callback to every record, numbered
/// from 0.
struct Puts {
    circuit: Circuit,
    banded: u32,
    held: u32,
    refused: u32,
    /// The writes to `ORDER:HOLD` served since.
    served: mpsc::Receiver<()>,
}

/// The first `banded` puts are given their answers while the circuit's reader
/// stands in `ORDER:HOLD`; it then finds the last two behind it, and an ECHO.
fn put_past_answers_in_the_queue(addr: SocketAddr, banded: u32, hold: Hold) -> Puts {
    let mut c = connect_and_handshake(addr);
    let sids: Vec<u32> = (0..banded)
        .map(|n| create_channel(&mut c, n, &format!("ORDER:BANDED{n}")))
        .collect();
    let held = create_channel(&mut c, banded, "ORDER:HOLD");
    let refused = create_channel(&mut c, banded + 1, "ORDER:REFUSED");
    let last = create_channel(&mut c, banded + 2, "ORDER:LAST");
    let echo = CaHeader::new(CA_PROTO_ECHO).to_bytes();
    let put = |ioid: u32, sid: u32| write_frame(CA_PROTO_WRITE_NOTIFY, sid, ioid, 1.0);

    let band = hold_low_band();
    let puts = (0..).zip(sids).flat_map(|(ioid, sid)| put(ioid, sid));
    c.send(&puts.chain(echo).collect::<Vec<u8>>());
    c.expect_only(CA_PROTO_ECHO, "ECHO behind puts the Low band has to end");
    c.send(
        &[
            write_frame(CA_PROTO_WRITE, held, 0, 1.0),
            put(banded, refused),
            put(banded + 1, last),
            echo.to_vec(),
        ]
        .concat(),
    );
    hold.running.recv_timeout(FACT_BUDGET).unwrap();
    drop(band);
    // The band takes its callbacks in turn, so this one runs behind them.
    let (ended_tx, ended) = mpsc::channel();
    request_callback(CallbackPriority::Low, move || ended_tx.send(()).unwrap()).unwrap();
    ended.recv_timeout(FACT_BUDGET).unwrap();
    drop(hold.release);
    Puts {
        circuit: c,
        banded,
        held,
        refused,
        served: hold.running,
    }
}

fn assert_answered_in_order(c: &mut Circuit, puts: u32) {
    let answered: Vec<u32> = (0..puts)
        .map(|_| {
            let reply = c.expect(CA_PROTO_WRITE_NOTIFY, "a put-callback's answer");
            u32::from_be_bytes([reply[12], reply[13], reply[14], reply[15]])
        })
        .collect();
    assert_eq!(answered, (0..puts).collect::<Vec<u32>>());
}

/// Runs `test` on what [`put_past_answers_in_the_queue`] sent a blocking
/// server that sends no waiting answer until the guard drops.
fn with_the_blocking_server(test: impl FnOnce(Puts, raw_ca::HeldEventThreads)) {
    let (db, hold) = epics_base_rs::runtime::task::block_on_sync(database(1)).expect("may block");
    let events = raw_ca::hold_event_threads();
    let (server, addr, accept) = raw_ca::start_server(db);
    let mut puts = put_past_answers_in_the_queue(addr, 1, hold);
    puts.circuit
        .expect_only(CA_PROTO_ECHO, "ECHO behind answers that wait to be sent");
    test(puts, events);
    server.shutdown();
    accept.join().unwrap();
}

#[test]
fn the_blocking_server_answers_put_callbacks_in_order() {
    with_the_blocking_server(|mut puts, events| {
        drop(events);
        assert_answered_in_order(&mut puts.circuit, puts.banded + 2);
    });
}

#[test]
fn answers_waiting_in_the_queue_hold_the_blocking_reader() {
    /// Their answers of 16 bytes are four times what the server sends at once.
    const MORE: u32 = 4096;

    with_the_blocking_server(|mut puts, events| {
        let first = puts.banded + 2;
        let flood: Vec<u8> = (first..first + MORE)
            .flat_map(|ioid| {
                [
                    write_frame(CA_PROTO_WRITE_NOTIFY, puts.refused, ioid, 1.0),
                    write_frame(CA_PROTO_WRITE, puts.held, 0, 1.0),
                ]
            })
            .flatten()
            .collect();
        let mut sock = puts.circuit.stream().try_clone().expect("clone the socket");
        let sending = std::thread::spawn(move || sock.write_all(&flood).expect("send the puts"));
        let served = &puts.served;
        served.recv_timeout(FACT_BUDGET).expect("the first write");
        let mut passed = 1;
        // absence-window: the reader stands once it serves no write in it.
        while served.recv_timeout(Duration::from_millis(500)).is_ok() {
            passed += 1;
        }
        assert!(passed < MORE, "{MORE} more puts were taken, none answered");

        drop(events);
        assert_answered_in_order(&mut puts.circuit, first + MORE);
        for _ in passed..MORE {
            served.recv_timeout(FACT_BUDGET).expect("the writes left");
        }
        sending.join().unwrap();
    });
}

/// The one thread of the server's runtime reads the circuit and sends its
/// answers, so what the reader does without waiting comes before any sending.
/// More is owed by then than the reader goes past, so it waits on the way.
#[cfg(tokio_backend)]
#[test]
fn the_async_server_answers_put_callbacks_in_order() {
    use epics_ca_rs::server::CaServer;

    const BANDED: u32 = 1100;

    let Some([udp, tcp]) = named_port::rerun_holding_ports(
        [named_port::HeldPort::udp, named_port::HeldPort::tcp],
        |_| Vec::new(),
    ) else {
        return;
    };
    let (up_tx, up) = mpsc::channel();
    let (stop, stopped) = tokio::sync::oneshot::channel::<()>();
    let serving = std::thread::spawn(move || {
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .expect("build runtime");
        rt.block_on(async {
            let (db, hold) = database(BANDED).await;
            let server = CaServer::from_parts(db, udp, Some(tcp), None, None)
                .await
                .expect("build CA server");
            up_tx.send((server.tcp_port(), hold)).unwrap();
            tokio::select! {
                ended = server.run() => ended.expect("CA server"),
                _ = stopped => {}
            }
        });
    });
    let (port, hold) = up.recv_timeout(FACT_BUDGET).unwrap();
    let addr = SocketAddr::from(([127, 0, 0, 1], port));
    let mut puts = put_past_answers_in_the_queue(addr, BANDED, hold);
    assert_answered_in_order(&mut puts.circuit, BANDED + 2);
    drop(stop);
    serving.join().unwrap();
}
