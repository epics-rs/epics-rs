//! **While a put-log listener works, its client waits and the others are
//! served.**
//!
//! In C each client has a thread of its own (`rsrv/caservertask.c:112`), so a
//! listener that blocks there holds nobody else.

use std::net::SocketAddr;
use std::sync::{Arc, Mutex, mpsc};

use epics_base_rs::server::access_security::{
    TrapWriteOp, parse_acf, register_trap_write_listener,
};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::{CA_PROTO_EVENT_ADD, CA_PROTO_READ_NOTIFY, CA_PROTO_WRITE_NOTIFY};
use fact_budget::FACT_BUDGET;
use raw_ca::{
    connect_and_handshake, create_channel, event_add_frame, read_notify_frame, write_frame,
};

async fn database(pv: &str) -> Arc<PvDatabase> {
    let db = Arc::new(PvDatabase::new());
    for name in [pv, "HELD:NEWS"] {
        db.add_pv(name, EpicsValue::Double(1.0)).await.unwrap();
    }
    db.acf().store(Some(Arc::new(
        parse_acf("ASG(DEFAULT) { RULE(1, READ) RULE(1, WRITE, TRAPWRITE) }").unwrap(),
    )));
    db
}

/// `pv` is one test's own: the registry is the process's.
fn check(db: &PvDatabase, addr: SocketAddr, pv: &'static str) {
    let news = db.find_pv("HELD:NEWS").unwrap();
    let (began, begins) = mpsc::channel();
    let (hear, heard) = mpsc::channel::<()>();
    let heard = Mutex::new(heard);
    let alone = Arc::new(Mutex::new(None));
    let ended = alone.clone();
    let _listener = register_trap_write_listener(Arc::new(move |msg| {
        if msg.pv_name == pv.as_bytes() && msg.op == TrapWriteOp::BeforeWrite {
            news.set(EpicsValue::Double(2.0)).unwrap();
            began.send(()).unwrap();
            let heard = heard.lock().unwrap().recv_timeout(FACT_BUDGET);
            *ended.lock().unwrap() = Some(heard.is_ok());
        }
    }));

    let mut other = connect_and_handshake(addr);
    let sid = create_channel(&mut other, 1, "HELD:NEWS");
    other.send(&event_add_frame(sid, 7));
    other.expect(CA_PROTO_EVENT_ADD, "the first event");

    let mut putting = connect_and_handshake(addr);
    let held = create_channel(&mut putting, 2, pv);
    putting.send(&write_frame(CA_PROTO_WRITE_NOTIFY, held, 3, 5.0));
    begins
        .recv_timeout(FACT_BUDGET)
        .expect("the listener is told");

    other.expect(CA_PROTO_EVENT_ADD, "the news");
    assert_eq!(*alone.lock().unwrap(), None, "the news waited");
    other.send(&read_notify_frame(sid, 9));
    other.expect(CA_PROTO_READ_NOTIFY, "the value");
    assert_eq!(*alone.lock().unwrap(), None, "a read waited");
    hear.send(()).unwrap();
    putting.expect(CA_PROTO_WRITE_NOTIFY, "the put's answer");
}

#[cfg(tokio_backend)]
mod on_tokio {
    use super::*;

    fn check_on(workers: usize, pv: &'static str) {
        if own_process::rerun_on_loopback() {
            return;
        }
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(workers)
            .enable_all()
            .build()
            .unwrap();
        let (db, addr) = rt.block_on(async {
            let db = database(pv).await;
            let server = epics_ca_rs::server::CaServerBuilder::serving(db.clone(), None, None)
                .port(0)
                .tcp_port(0)
                .build()
                .await
                .unwrap();
            let addr = ([127, 0, 0, 1], server.tcp_port()).into();
            tokio::spawn(async move { server.run().await });
            (db, addr)
        });
        check(&db, addr, pv);
    }

    #[test]
    fn one_worker() {
        check_on(1, "HELD:ONE");
    }

    #[test]
    fn four_workers() {
        check_on(4, "HELD:FOUR");
    }
}

#[test]
fn on_the_blocking_server() {
    let pv = "HELD:BLOCKING";
    let db = epics_base_rs::runtime::task::block_on_sync(database(pv)).expect("block_on_sync");
    let (server, addr, accept) = raw_ca::start_server(db.clone());
    check(&db, addr, pv);
    server.shutdown();
    accept.join().unwrap();
}
