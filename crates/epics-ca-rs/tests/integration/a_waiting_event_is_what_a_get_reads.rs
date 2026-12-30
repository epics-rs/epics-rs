//! An array or string event that waits under EVENTS_OFF is read at its
//! delivery: value, alarm and time are those a get reads then, whatever posts
//! went into it.

use std::net::SocketAddr;
use std::sync::Arc;

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::{DBR_TIME_DOUBLE, DBR_TIME_STRING};
use epics_ca_rs::protocol::{
    CA_PROTO_EVENT_ADD, CA_PROTO_EVENTS_OFF, CA_PROTO_EVENTS_ON, CA_PROTO_READ_NOTIFY,
    CA_PROTO_WRITE_NOTIFY, CaHeader,
};
use raw_ca::*;

const DB: &str = r#"
    record(ai, "SRC") { field(HIHI, "8") field(HHSV, "MAJOR") field(FLNK, "WAVE") }
    record(waveform, "WAVE") {
        field(INP, "SRC NPP MSS") field(FTVL, "DOUBLE") field(NELM, "1") field(FLNK, "TEXT")
    }
    record(stringin, "TEXT") { field(INP, "SRC NPP MSS") }
"#;

fn ioc() -> IocBuilder {
    let builder = IocBuilder::new().db_string(DB, &Default::default());
    builder.expect("the records load")
}

#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread")]
async fn on_the_async_loop() {
    let (db, _) = ioc().build().await.expect("the records start");
    let server = epics_ca_rs::server::CaServer::from_parts(db, 0, Some(0), None, None);
    let server = server.await.expect("build CA server");
    let addr = SocketAddr::from(([127, 0, 0, 1], server.tcp_port()));
    let run = tokio::spawn(async move { server.run().await });
    let client = tokio::task::spawn_blocking(move || assert_a_waiting_event_is_a_get(addr));
    client.await.expect("the client's checks");
    run.abort();
}

#[test]
fn on_the_blocking_loop() {
    let built = epics_base_rs::runtime::task::block_on_sync(ioc().build());
    let (db, _) = built
        .expect("no async runtime on this thread")
        .expect("the records start");
    let (server, addr, accept) = start_server(Arc::clone(&db));
    assert_a_waiting_event_is_a_get(addr);
    server.shutdown();
    let _ = accept.join();
}

fn bare(cmmd: u16) -> Vec<u8> {
    CaHeader::new(cmmd).to_bytes().to_vec()
}

/// `frame`, asking for `dbr`.
fn typed(mut frame: Vec<u8>, dbr: u16) -> Vec<u8> {
    frame[4..6].copy_from_slice(&dbr.to_be_bytes());
    frame
}

fn assert_a_waiting_event_is_a_get(addr: SocketAddr) {
    let mut c = connect_and_handshake(addr);
    let source = create_channel(&mut c, 1, "SRC");
    for (cid, (name, dbr)) in (2..).zip([("WAVE", DBR_TIME_DOUBLE), ("TEXT", DBR_TIME_STRING)]) {
        let sid = create_channel(&mut c, cid, name);
        c.send(&typed(event_add_frame(sid, cid), dbr));
        c.expect(CA_PROTO_EVENT_ADD, "the initial value");
        for (posts, severity) in [([9.0, 2.0], 0), ([3.0, 10.0], 2), ([11.0, 12.0], 2)] {
            c.send(&bare(CA_PROTO_EVENTS_OFF));
            for value in posts {
                c.send(&write_frame(CA_PROTO_WRITE_NOTIFY, source, 7, value));
                c.expect(CA_PROTO_WRITE_NOTIFY, "put callback");
            }
            c.send(&typed(read_notify_frame(sid, 8), dbr));
            let get = c.expect(CA_PROTO_READ_NOTIFY, "the get");
            assert_eq!(get[18..20], u16::to_be_bytes(severity), "{name} {posts:?}");
            c.send(&bare(CA_PROTO_EVENTS_ON));
            let event = c.expect(CA_PROTO_EVENT_ADD, "the waiting event");
            assert_eq!(event[16..], get[16..], "{name} {posts:?}");
        }
        c.send(&event_cancel_frame(sid, cid));
        c.expect_cancel_ack(cid);
    }
}
