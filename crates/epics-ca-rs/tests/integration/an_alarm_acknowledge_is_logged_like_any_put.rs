//! **A `DBR_PUT_ACKT`/`DBR_PUT_ACKS` put to a record reaches the put loggers
//! and the audit log as any other put does.**
//!
//! C brackets every put with `asTrapWriteWithData`/`asTrapWriteAfter`,
//! whatever its request type (`camessage.c:799`, `:1795`): acknowledging an
//! alarm is a write that put logging has to show.

#![cfg(tokio_backend)]

use std::net::SocketAddr;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use epics_base_rs::server::access_security::{
    TrapWriteOp, parse_acf, register_trap_write_listener,
};
use epics_base_rs::server::records::ai::AiRecord;
use epics_base_rs::types::{DBR_PUT_ACKS, DBR_PUT_ACKT, EpicsValue};
use epics_ca_rs::audit::{AuditLogger, AuditSink, AuditWriter};
use epics_ca_rs::protocol::{
    CA_PROTO_WRITE, CA_PROTO_WRITE_NOTIFY, CaHeader, ECA_NORMAL, ECA_NOWTACCESS, ECA_PUTFAIL,
};
use epics_ca_rs::server::CaServer;
use raw_ca::{connect_and_handshake, create_channel};

const PV: &str = "LOGGED:ACK";

#[derive(Clone, Default)]
struct Lines(Arc<Mutex<Vec<String>>>);

#[async_trait::async_trait]
impl AuditWriter for Lines {
    async fn write_line(&self, line: &str) {
        self.0.lock().unwrap().push(line.to_string());
    }
}

fn ack_frame(cmmd: u16, dbr_type: u16, sid: u32, ioid: u32, level: u16) -> Vec<u8> {
    let mut hdr = CaHeader::new(cmmd);
    hdr.data_type = dbr_type;
    hdr.count = 1;
    hdr.cid = sid;
    hdr.available = ioid;
    hdr.postsize = 8;
    let mut frame = hdr.to_bytes().to_vec();
    frame.extend(level.to_be_bytes());
    frame.extend([0; 6]);
    frame
}

#[test]
fn an_alarm_acknowledge_is_logged_like_any_put() {
    let puts = Arc::new(Mutex::new(Vec::new()));
    let sink = puts.clone();
    // The registry is process-global: keep to this test's record.
    let _listener = register_trap_write_listener(Arc::new(move |msg| {
        if msg.pv_name == PV.as_bytes() {
            sink.lock().unwrap().push((
                msg.op,
                msg.dbr_type,
                msg.value_str.to_string(),
                msg.status.map(str::to_owned),
            ));
        }
    }));
    let lines = Lines::default();

    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .expect("build runtime");
    let server = rt.block_on(async {
        let reactor = epics_base_rs::runtime::task::Reactor::current().expect("a runtime");
        CaServer::builder()
            .port(0)
            .tcp_port(0)
            .audit(AuditLogger::new(
                &reactor,
                AuditSink::Custom(Box::new(lines.clone())),
            ))
            .record(PV, AiRecord::new(0.0))
            .build()
            .await
            .expect("build CA server")
    });
    let addr = SocketAddr::from(([127, 0, 0, 1], server.tcp_port()));
    let db = server.database().clone();
    let run = rt.spawn(async move {
        let _ = server.run().await;
    });

    let mut c = connect_and_handshake(addr);
    let sid = create_channel(&mut c, 1, PV);
    let mut put_callback = |level| {
        c.send(&ack_frame(
            CA_PROTO_WRITE_NOTIFY,
            DBR_PUT_ACKS,
            sid,
            9,
            level,
        ));
        let reply = c.expect(CA_PROTO_WRITE_NOTIFY, "the put callback");
        u32::from_be_bytes(reply[8..12].try_into().unwrap())
    };
    assert_eq!(put_callback(2), ECA_NORMAL);
    rt.block_on(db.put_pv(&format!("{PV}.DISP"), EpicsValue::Char(1)))
        .expect("set DISP");
    assert_eq!(put_callback(1), ECA_PUTFAIL);
    c.send(&ack_frame(CA_PROTO_WRITE, DBR_PUT_ACKT, sid, 0, 0));
    assert_eq!(c.expect_error("the refused plain write"), ECA_PUTFAIL);

    let step = |op, dbr_type, value: &str, status: Option<&str>| {
        (op, dbr_type, value.to_string(), status.map(str::to_owned))
    };
    let (before, after) = (TrapWriteOp::BeforeWrite, TrapWriteOp::AfterWrite);
    assert_eq!(
        *puts.lock().unwrap(),
        [
            step(before, DBR_PUT_ACKS, "2", None),
            step(after, DBR_PUT_ACKS, "2", Some("ok")),
            step(before, DBR_PUT_ACKS, "1", None),
            step(after, DBR_PUT_ACKS, "1", Some("fail")),
            step(before, DBR_PUT_ACKT, "0", None),
            step(after, DBR_PUT_ACKT, "0", Some("fail")),
        ]
    );

    // Denied: audited, and no write for a put logger to see.
    db.acf()
        .install(parse_acf("ASG(DEFAULT) { RULE(1, READ) }").unwrap());
    c.send(&ack_frame(CA_PROTO_WRITE_NOTIFY, DBR_PUT_ACKS, sid, 9, 2));
    let reply = c.expect(CA_PROTO_WRITE_NOTIFY, "the denied put callback");
    let status = u32::from_be_bytes(reply[8..12].try_into().unwrap());
    assert_eq!(status, ECA_NOWTACCESS);
    assert_eq!(puts.lock().unwrap().len(), 6);

    let results = || -> Vec<String> {
        let lines = lines.0.lock().unwrap();
        lines
            .iter()
            .filter(|l| l.contains("\"ev\":\"caput\"") && l.contains(PV))
            .map(|l| {
                let at = l.find("\"result\":\"").expect("a result") + 10;
                l[at..].split('"').next().unwrap().to_string()
            })
            .collect()
    };
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while results().len() < 4 {
        assert!(
            std::time::Instant::now() < deadline,
            "audited: {:?}",
            results()
        );
        std::thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(results(), ["ok", "fail", "fail", "denied"]);
    run.abort();
}
