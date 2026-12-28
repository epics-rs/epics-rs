//! **A change of the write right alone is answered as one of the read right:
//! the notice, then one event with the current value for each monitor of the
//! channel.**
//!
//! C `casAccessRightsCB` posts to every monitor whatever moved
//! (`rsrv/camessage.c:1083-1091`). A client whose put was refused waits for
//! that event to show again what the record holds.

use std::net::SocketAddr;
use std::sync::Arc;

use epics_base_rs::server::access_security::parse_acf;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ai::AiRecord;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::{
    CA_PROTO_ACCESS_RIGHTS, CA_PROTO_ECHO, CA_PROTO_EVENT_ADD, CaHeader, ECA_NORMAL,
};
use raw_ca::{cmmd_of, connect_and_handshake, create_channel, event_add_frame, payload_double};

const READ: &str = "ASG(DEFAULT) { RULE(1, READ) }";
const WRITE: &str = "ASG(DEFAULT) { RULE(1, WRITE) }";

async fn database() -> Arc<PvDatabase> {
    let db = Arc::new(PvDatabase::new());
    db.add_pv("WR:PV", EpicsValue::Double(1.5)).await.unwrap();
    db.add_record("WR:AI", Box::new(AiRecord::new(1.5)))
        .await
        .unwrap();
    db.acf().store(Some(Arc::new(parse_acf(WRITE).unwrap())));
    db
}

fn check(db: &PvDatabase, addr: SocketAddr) {
    let word = |f: &[u8], at: usize| u32::from_be_bytes(f[at..at + 4].try_into().unwrap());
    let acf = db.acf().clone();
    for (cid, name) in [(1, "WR:PV"), (2, "WR:AI")] {
        let mut c = connect_and_handshake(addr);
        let sid = create_channel(&mut c, cid, name);
        for sub in [7, 8] {
            c.send(&event_add_frame(sid, sub));
            c.expect(CA_PROTO_EVENT_ADD, "the first event");
        }
        for (policy, rights) in [(READ, 1), (WRITE, 3), (READ, 1), (WRITE, 3)] {
            acf.install(parse_acf(policy).unwrap());
            let notice = c.expect_only(CA_PROTO_ACCESS_RIGHTS, "the notice, before any event");
            assert_eq!((word(&notice, 8), word(&notice, 12)), (cid, rights));
            let mut told = [7, 8].map(|_| {
                let event = c.expect_only(CA_PROTO_EVENT_ADD, "an event for each monitor");
                assert_eq!(word(&event, 8), ECA_NORMAL, "{name}");
                assert_eq!(payload_double(&event), 1.5, "{name}");
                word(&event, 12)
            });
            told.sort_unstable();
            assert_eq!(told, [7, 8], "{name}");
        }
        // The same rights under another policy, then one that ends the wait.
        acf.install(parse_acf(WRITE).unwrap());
        acf.install(parse_acf(READ).unwrap());
        c.expect_absent_before(
            |f| cmmd_of(f) == CA_PROTO_EVENT_ADD,
            |f| cmmd_of(f) == CA_PROTO_ACCESS_RIGHTS,
            "an event for rights that did not change",
        );
        for _ in [7, 8] {
            c.expect_only(CA_PROTO_EVENT_ADD, "the events of the change");
        }
        c.send(&CaHeader::new(CA_PROTO_ECHO).to_bytes());
        c.expect_only(CA_PROTO_ECHO, "nothing more");
        acf.install(parse_acf(WRITE).unwrap());
    }
}

#[cfg(tokio_backend)]
#[epics_macros_rs::epics_test]
async fn on_the_async_server() {
    if own_process::rerun_on_loopback() {
        return;
    }
    let db = database().await;
    let server = epics_ca_rs::server::CaServerBuilder::serving(db.clone(), None, None)
        .port(0)
        .tcp_port(0)
        .build()
        .await
        .unwrap();
    let addr = ([127, 0, 0, 1], server.tcp_port()).into();
    let mut running = tokio::task::JoinSet::new();
    running.spawn(async move { server.run().await });
    tokio::task::spawn_blocking(move || check(&db, addr))
        .await
        .unwrap();
}

#[test]
fn on_the_blocking_server() {
    let db = epics_base_rs::runtime::task::block_on_sync(database()).expect("block_on_sync");
    let (server, addr, accept) = raw_ca::start_server(db.clone());
    check(&db, addr);
    server.shutdown();
    accept.join().unwrap();
}
