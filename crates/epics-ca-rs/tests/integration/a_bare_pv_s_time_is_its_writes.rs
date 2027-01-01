//! Two GETs of a bare PV, a monitor opened between them and the write's own
//! event carry one time: no reader is given the time of its reading.

use std::net::SocketAddr;
use std::sync::Arc;

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::{DBR_TIME_DOUBLE, EpicsValue};
use epics_ca_rs::protocol::{CA_PROTO_EVENT_ADD, CA_PROTO_READ_NOTIFY, CA_PROTO_WRITE_NOTIFY};
use raw_ca::*;

const PV: &str = "BARE";
/// Of a `DBR_TIME_*` payload behind its header: status, severity, time.
const ALARM_AND_TIME: std::ops::Range<usize> = 16..28;

fn ioc() -> IocBuilder {
    IocBuilder::new().pv(PV, EpicsValue::Double(0.0))
}

#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread")]
async fn on_the_async_loop() {
    let (db, _) = ioc().build().await.expect("the IOC");
    let server = epics_ca_rs::server::CaServer::from_parts(db.clone(), 0, Some(0), None, None);
    let server = server.await.expect("build CA server");
    let addr = SocketAddr::from(([127, 0, 0, 1], server.tcp_port()));
    let run = tokio::spawn(async move { server.run().await });
    let pv = db.find_pv(PV).expect("the PV");
    let client = tokio::task::spawn_blocking(move || {
        assert_one_time_per_write(addr, |value| pv.set(value).expect("set"));
    });
    client.await.expect("the client's checks");
    run.abort();
}

#[test]
fn on_the_blocking_loop() {
    let built = epics_base_rs::runtime::task::block_on_sync(ioc().build());
    let (db, _) = built
        .expect("no async runtime on this thread")
        .expect("the IOC");
    let pv = db.find_pv(PV).expect("the PV");
    let (server, addr, accept) = start_server(Arc::clone(&db));
    assert_one_time_per_write(addr, |value| pv.set(value).expect("set"));
    server.shutdown();
    let _ = accept.join();
}

/// `frame`, asking for `DBR_TIME_DOUBLE`.
fn timed(mut frame: Vec<u8>) -> Vec<u8> {
    frame[4..6].copy_from_slice(&DBR_TIME_DOUBLE.to_be_bytes());
    frame
}

fn assert_one_time_per_write(addr: SocketAddr, set: impl Fn(EpicsValue)) {
    let mut c = connect_and_handshake(addr);
    let sid = create_channel(&mut c, 1, PV);
    let late = |c: &mut Circuit, sub_id| {
        c.send(&timed(event_add_frame(sid, sub_id)));
        c.expect(CA_PROTO_EVENT_ADD, "the first event")
    };
    let get = |c: &mut Circuit| {
        c.send(&timed(read_notify_frame(sid, 2)));
        c.expect(CA_PROTO_READ_NOTIFY, "the get")
    };
    let first = late(&mut c, 1);
    assert_eq!(get(&mut c)[16..], first[16..], "before any write");
    let mut before = first;
    for (sub_id, value, by_client) in [(2, 1.0, false), (3, 2.0, true)] {
        if by_client {
            c.send(&write_frame(CA_PROTO_WRITE_NOTIFY, sid, 3, value));
        } else {
            set(EpicsValue::Double(value));
        }
        let event = c.expect(CA_PROTO_EVENT_ADD, "the write's event");
        assert_ne!(event[ALARM_AND_TIME], before[ALARM_AND_TIME], "{value}");
        for read in [get(&mut c), late(&mut c, sub_id), get(&mut c)] {
            assert_eq!(read[16..], event[16..], "{value}");
        }
        c.send(&event_cancel_frame(sid, sub_id));
        c.expect_cancel_ack(sub_id);
        before = event;
    }
}
