//! **The put log says how a PV's write ended, also when the client that sent it
//! has left.** Only a server that stops gives up on it, and says "unknown".

use std::sync::Arc;
use std::sync::mpsc::{Receiver, channel};
use std::time::SystemTime;

use epics_base_rs::error::CaError;
use epics_base_rs::server::access_security::{
    TrapWriteOp, parse_acf, register_trap_write_listener,
};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::pv::{ProcessVariable, forward_at_once};
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::{CA_PROTO_WRITE, ECA_PUTFAIL};
use fact_budget::FACT_BUDGET;
use raw_ca::{Circuit, connect_and_handshake, create_channel, write_frame};

const PV: &str = "LEFT:BLOCKING";

/// How upstream ends a write.
type End = fn() -> Result<(), CaError>;

/// A PV that is not ready, whose forwarded writes `end` as told, and the
/// statuses the put log gets for them.
fn held(end: End) -> (Arc<PvDatabase>, impl Drop, Receiver<String>) {
    let db = Arc::new(PvDatabase::new());
    db.add_simple_pv(ProcessVariable::new(PV, EpicsValue::Double(0.0)).pending())
        .expect("a new PV");
    db.find_pv(PV)
        .expect("the PV")
        .set_write_hook(Arc::new(move |_value, _ctx| {
            Box::pin(async move { Ok(forward_at_once(move |_| end())) })
        }));
    db.acf().store(Some(Arc::new(
        parse_acf("ASG(DEFAULT) { RULE(1, READ) RULE(1, WRITE, TRAPWRITE) }").expect("policy"),
    )));
    let (tx, puts) = channel();
    let listener = register_trap_write_listener(Arc::new(move |msg| {
        if msg.pv_name == PV.as_bytes() && msg.op == TrapWriteOp::AfterWrite {
            let _ = tx.send(msg.status.expect("a status").to_owned());
        }
    }));
    (db, listener, puts)
}

/// Write to [`PV`], leave, and wait until the server has let the client go.
fn write_and_leave(server: &epics_ca_rs::server::blocking::BlockingCaServer, mut c: Circuit) {
    let sid = create_channel(&mut c, 1, PV);
    c.send(&write_frame(CA_PROTO_WRITE, sid, 0, 1.0));
    // Answered behind the write, so the server holds it.
    create_channel(&mut c, 2, PV);
    drop(c);
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    while !server.stats().peers().is_empty() {
        assert!(
            std::time::Instant::now() < deadline,
            "the client never left"
        );
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
}

#[epics_base_rs::epics_test]
async fn a_write_is_logged_by_its_own_end() {
    let cases: [(End, String); 2] = [
        (|| Ok(()), "ok".into()),
        (
            || Err(CaError::Disconnected),
            format!("eca:0x{ECA_PUTFAIL:04x}"),
        ),
    ];
    for (end, status) in cases {
        let (db, _listener, puts) = held(end);
        let (server, addr, accept) = raw_ca::start_server(db.clone());
        write_and_leave(&server, connect_and_handshake(addr));
        assert!(puts.try_recv().is_err(), "the PV still holds the write");

        db.find_pv(PV).expect("the PV").make_ready(
            Snapshot::new(EpicsValue::Double(9.0), 0, 0, SystemTime::now()),
            &epics_base_rs::runtime::task::Reactor::current().expect("a runtime"),
        );
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
        let logged = loop {
            if let Ok(logged) = puts.try_recv() {
                break logged;
            }
            assert!(std::time::Instant::now() < deadline, "never logged");
            epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(5)).await;
        };
        assert_eq!(logged, status);
        server.shutdown();
        accept.join().unwrap();
    }
}

#[test]
fn a_server_that_stops_does_not_know_how_it_ends() {
    let (db, _listener, puts) = held(|| Ok(()));
    let (server, addr, accept) = raw_ca::start_server(db);
    write_and_leave(&server, connect_and_handshake(addr));
    assert!(puts.try_recv().is_err(), "the PV still holds the write");

    server.shutdown();
    accept.join().unwrap();
    assert_eq!(puts.recv_timeout(FACT_BUDGET).as_deref(), Ok("unknown"));
}
