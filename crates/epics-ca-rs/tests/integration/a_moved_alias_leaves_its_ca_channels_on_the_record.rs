//! A CA channel holds the record its name found when it was created, as C's
//! holds its `dbChannel`: get, put and monitor stay on that record after the
//! alias is given to another, on both servers.

use std::net::SocketAddr;
use std::sync::Arc;

use epics_base_rs::runtime::task::block_on_sync;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ao::AoRecord;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::{CA_PROTO_EVENT_ADD, CA_PROTO_READ_NOTIFY, CA_PROTO_WRITE_NOTIFY};
use raw_ca::*;

const ALIAS: &str = "AL";

fn two_records() -> Arc<PvDatabase> {
    let db = Arc::new(PvDatabase::new());
    block_on_sync(async {
        for (name, val) in [("R", 1.0), ("S", 2.0)] {
            db.add_record(name, Box::new(AoRecord::new(val)))
                .await
                .expect("record");
        }
        db.add_alias(ALIAS, "R").await.expect("alias");
    })
    .expect("no runtime on this thread");
    db
}

fn read(c: &mut Circuit, sid: u32, ioid: u32) -> f64 {
    c.send(&read_notify_frame(sid, ioid));
    payload_double(&c.expect(CA_PROTO_READ_NOTIFY, "a read"))
}

fn moved_under_a_monitor(addr: SocketAddr, db: &PvDatabase) {
    let mut c = connect_and_handshake(addr);
    let sid = create_channel(&mut c, 0x11, ALIAS);
    c.send(&event_add_frame(sid, 1));
    let first = c.expect(CA_PROTO_EVENT_ADD, "the initial value");
    assert_eq!(payload_double(&first), 1.0);

    block_on_sync(async {
        assert!(db.remove_record(ALIAS).await);
        db.add_alias(ALIAS, "S").await.expect("alias");
    })
    .expect("no runtime on this thread");

    c.send(&write_frame(CA_PROTO_WRITE_NOTIFY, sid, 2, 5.0));
    let update = c.expect(CA_PROTO_EVENT_ADD, "the put's update");
    assert_eq!(payload_double(&update), 5.0);
    c.expect(CA_PROTO_WRITE_NOTIFY, "the put's answer");
    assert_eq!(read(&mut c, sid, 3), 5.0);
    let value = |name| db.get_pv(name).expect("the record is there");
    assert_eq!(value("R"), EpicsValue::Double(5.0));
    assert_eq!(value("S"), EpicsValue::Double(2.0));

    let sid = create_channel(&mut c, 0x12, ALIAS);
    assert_eq!(
        read(&mut c, sid, 4),
        2.0,
        "a new channel is on the new record"
    );
}

#[test]
fn a_moved_alias_leaves_its_channels_on_the_blocking_server() {
    let db = two_records();
    let (server, addr, accept) = start_server(db.clone());
    moved_under_a_monitor(addr, &db);
    server.shutdown();
    accept.join().expect("the server's thread");
}

#[cfg(tokio_backend)]
#[test]
fn a_moved_alias_leaves_its_channels_on_the_async_server() {
    let db = two_records();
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
    moved_under_a_monitor(addr, &db);
}
