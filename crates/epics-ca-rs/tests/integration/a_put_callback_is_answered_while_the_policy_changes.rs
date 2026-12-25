//! **A put-callback is answered, behind its update, however often the access
//! policy is loaded meanwhile.**
//!
//! After a load the read check of an update asks for its record, and the
//! circuit's send buffer is held for that check. The put ends holding the
//! record.

use std::net::SocketAddr;
use std::sync::{Arc, mpsc};
use std::thread;

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::task::block_on_sync;
use epics_base_rs::server::access_security::parse_acf;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::record::{FieldDesc, ProcessOutcome, Record, RecordProcessResult};
use epics_base_rs::types::{DbFieldType, EpicsValue};
use epics_ca_rs::protocol::{CA_PROTO_ECHO, CA_PROTO_EVENT_ADD, CA_PROTO_WRITE_NOTIFY, CaHeader};
use raw_ca::{
    Circuit, cmmd_of, connect_and_handshake, create_channel, event_add_frame, payload_double,
    write_frame,
};

const PV: &str = "POLICY:ASYNC";
const PUTS: u32 = 1000;
/// Loads waiting. An update makes them up, so the server sets their pace.
const LOADS: usize = 64;

static FIELDS: &[FieldDesc] = &[FieldDesc::new("VAL", DbFieldType::Double, false)];

/// Every process waits for `complete_async_record`.
#[derive(Default)]
struct AsyncRecord {
    val: f64,
}

impl Record for AsyncRecord {
    fn record_type(&self) -> &'static str {
        "async_policy"
    }

    fn process(&mut self) -> CaResult<ProcessOutcome> {
        let mut outcome = ProcessOutcome::complete();
        outcome.result = RecordProcessResult::AsyncPending;
        Ok(outcome)
    }

    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        (name == "VAL").then_some(EpicsValue::Double(self.val))
    }

    fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        match (name, value) {
            ("VAL", EpicsValue::Double(v)) => self.val = v,
            _ => return Err(CaError::FieldNotFound(name.to_string())),
        }
        Ok(())
    }

    fn declared_fields(&self) -> &'static [FieldDesc] {
        FIELDS
    }

    fn process_passive_fields(&self) -> &'static [&'static str] {
        &["VAL"]
    }
}

fn database() -> Arc<PvDatabase> {
    let db = Arc::new(PvDatabase::new());
    block_on_sync(db.add_record(PV, Box::new(AsyncRecord::default())))
        .expect("no runtime on this thread")
        .expect("add_record");
    db
}

fn next_frame(c: &mut Circuit) -> Vec<u8> {
    c.expect_absent_before(|_| false, |_| true, "a frame")
}

fn puts_are_answered(addr: SocketAddr, db: &Arc<PvDatabase>) {
    let (load, loads) = mpsc::sync_channel(LOADS);
    let operator = {
        let db = db.clone();
        let policy = Arc::new(parse_acf("ASG(DEFAULT) { RULE(1, WRITE) }\n").expect("parse ACF"));
        thread::spawn(move || {
            for () in loads {
                db.acf().store(Some(policy.clone()));
            }
        })
    };
    let (end, ends) = mpsc::channel::<()>();
    let device = {
        let db = db.clone();
        thread::spawn(move || {
            for () in ends {
                block_on_sync(db.complete_async_record(PV))
                    .expect("no runtime on this thread")
                    .expect("completed");
            }
        })
    };

    let mut c = connect_and_handshake(addr);
    let sid = create_channel(&mut c, 1, PV);
    c.send(&event_add_frame(sid, 1));
    c.expect(CA_PROTO_EVENT_ADD, "the first event");
    for ioid in 1..=PUTS {
        c.send(
            &[
                write_frame(CA_PROTO_WRITE_NOTIFY, sid, ioid, f64::from(ioid)),
                CaHeader::new(CA_PROTO_ECHO).to_bytes().to_vec(),
            ]
            .concat(),
        );
        // A load posts the value too.
        let mut seen = None;
        let mut until = |last: u16| {
            loop {
                let frame = next_frame(&mut c);
                match cmmd_of(&frame) {
                    CA_PROTO_EVENT_ADD => {
                        seen = Some(payload_double(&frame));
                        for _ in 0..LOADS {
                            let _ = load.try_send(());
                        }
                    }
                    cmmd if cmmd == last => break frame,
                    other => panic!("command {other} for the put of {ioid}"),
                }
            }
        };
        until(CA_PROTO_ECHO);
        end.send(()).unwrap();
        let answer = until(CA_PROTO_WRITE_NOTIFY);
        assert_eq!(answer[12..16], ioid.to_be_bytes());
        assert_eq!(seen, Some(f64::from(ioid)), "the update behind the answer");
    }
    drop((load, end));
    device.join().unwrap();
    operator.join().unwrap();
}

#[test]
fn on_the_blocking_server() {
    let db = database();
    let (server, addr, accept) = raw_ca::start_server(db.clone());
    puts_are_answered(addr, &db);
    server.shutdown();
    accept.join().expect("the server's thread");
}

#[cfg(tokio_backend)]
#[test]
fn on_the_async_server() {
    let db = database();
    let runtime = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .expect("runtime");
    let server = runtime
        .block_on(epics_ca_rs::server::CaServer::from_parts(
            db.clone(),
            0,
            Some(0),
            None,
            None,
        ))
        .expect("server");
    let addr = SocketAddr::from(([127, 0, 0, 1], server.tcp_port()));
    runtime.spawn(async move { server.run().await });
    puts_are_answered(addr, &db);
}
