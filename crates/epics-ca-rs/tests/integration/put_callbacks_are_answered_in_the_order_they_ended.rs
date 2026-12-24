//! **Put-callbacks of one circuit are answered in the order they were given
//! their answers, whichever thread gave them.**
//!
//! A put-callback's answer follows the passes already on the Low band
//! (`dbNotify.c`, `restartCheck` queues `userCallback` there), so it is given
//! on a callback thread, or by the put's own pass once that band is empty. C
//! appends both to `putNotifyQue` (`write_notify_done_callback`,
//! `rsrv/camessage.c:1342`) and one task drains it. An answer of the second
//! kind that goes straight to the circuit overtakes one of the first that is
//! still on its way there.

use std::collections::HashMap;
use std::net::SocketAddr;
use std::sync::{Arc, mpsc};

use epics_base_rs::runtime::background::callback_executor::set_parallel_threads;
use epics_base_rs::runtime::task::{CallbackPriority, request_callback};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_ca_rs::protocol::CA_PROTO_WRITE_NOTIFY;
use fact_budget::FACT_BUDGET;
use raw_ca::{connect_and_handshake, create_channel, write_frame};

/// Puts sent while the band is held, and as many while it runs empty.
const HELD: u32 = 8;
const PUTS: u32 = 2 * HELD;
const ROUNDS: u32 = 200;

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

async fn database() -> Arc<PvDatabase> {
    set_parallel_threads(1, Some(CallbackPriority::Low));
    let records: String = (0..PUTS)
        .map(|n| format!("record(ao, \"ORDER{n}\") {{}}\n"))
        .collect();
    let ioc = IocBuilder::new()
        .db_string(&records, &HashMap::new())
        .expect("load db string");
    ioc.build().await.expect("iocInit").0
}

fn assert_answered_in_order(addr: SocketAddr) {
    let mut c = connect_and_handshake(addr);
    let sids: Vec<u32> = (0..PUTS)
        .map(|n| create_channel(&mut c, n, &format!("ORDER{n}")))
        .collect();
    let expected: Vec<u32> = (0..PUTS).collect();
    let put = |ioid: u32| {
        let sid = sids[ioid as usize];
        write_frame(CA_PROTO_WRITE_NOTIFY, sid, ioid, f64::from(ioid))
    };
    for round in 0..ROUNDS {
        let hold = hold_low_band();
        c.send(&(0..HELD).flat_map(put).collect::<Vec<u8>>());
        drop(hold);
        for ioid in HELD..PUTS {
            c.send(&put(ioid));
        }
        let answered: Vec<u32> = (0..PUTS)
            .map(|_| {
                let reply = c.expect(CA_PROTO_WRITE_NOTIFY, "a put-callback's answer");
                u32::from_be_bytes([reply[12], reply[13], reply[14], reply[15]])
            })
            .collect();
        assert_eq!(answered, expected, "round {round}");
    }
}

#[test]
fn the_blocking_server_answers_put_callbacks_in_order() {
    let db = epics_base_rs::runtime::task::block_on_sync(database()).expect("block_on_sync");
    let (server, addr, accept) = raw_ca::start_server(db);
    assert_answered_in_order(addr);
    server.shutdown();
    accept.join().unwrap();
}

#[cfg(tokio_backend)]
#[test]
fn the_async_server_answers_put_callbacks_in_order() {
    use epics_ca_rs::server::CaServer;

    let Some([udp, tcp]) = named_port::rerun_holding_ports(
        [named_port::HeldPort::udp, named_port::HeldPort::tcp],
        |_| Vec::new(),
    ) else {
        return;
    };
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .expect("build runtime");
    let (run, port) = rt.block_on(async {
        let server = CaServer::from_parts(database().await, udp, Some(tcp), None, None)
            .await
            .expect("build CA server");
        let port = server.tcp_port();
        let run = rt.spawn(async move {
            let _ = server.run().await;
        });
        (run, port)
    });
    assert_answered_in_order(SocketAddr::from(([127, 0, 0, 1], port)));
    run.abort();
}
