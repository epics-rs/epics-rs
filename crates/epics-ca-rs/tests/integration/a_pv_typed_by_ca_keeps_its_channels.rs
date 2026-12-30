//! A PV that is `typed_by_ca` gives every number its program posts or a client
//! writes to the channels and monitors it has, in the type they were told.

use std::net::SocketAddr;
use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::pv::ProcessVariable;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::{
    CA_PROTO_CREATE_CHAN, CA_PROTO_EVENT_ADD, CA_PROTO_READ_NOTIFY, CA_PROTO_WRITE_NOTIFY, CaHeader,
};
use raw_ca::*;

const INT: &str = "TYPED:INT";
const U16S: &str = "TYPED:U16S";
const DBR_STRING: u16 = 0;
const DBR_LONG: u16 = 5;

/// [`INT`] made of a 5, and [`U16S`] of a 1 and a 2.
fn db() -> Arc<PvDatabase> {
    let db = Arc::new(PvDatabase::new());
    let shorts = EpicsValue::UShortArray(vec![1, 2].into());
    for (name, value) in [(INT, EpicsValue::Int64(5)), (U16S, shorts)] {
        db.add_simple_pv(ProcessVariable::new(name, value).typed_by_ca())
            .expect("a new name");
    }
    db
}

/// Create a channel of `pv`: its native type, count and sid.
fn opened(c: &mut Circuit, cid: u32, pv: &str) -> (u16, u16, u32) {
    c.send(&create_chan_frame(cid, pv));
    let f = c.expect(CA_PROTO_CREATE_CHAN, "CREATE_CHAN");
    (
        u16::from_be_bytes([f[4], f[5]]),
        u16::from_be_bytes([f[6], f[7]]),
        u32::from_be_bytes([f[12], f[13], f[14], f[15]]),
    )
}

/// `frame`, a request for one DBR_DOUBLE, asking for `count` of `dbr`.
fn of_type(mut frame: Vec<u8>, dbr: u16, count: u16) -> Vec<u8> {
    frame[4..6].copy_from_slice(&dbr.to_be_bytes());
    frame[6..8].copy_from_slice(&count.to_be_bytes());
    frame
}

fn text_put_frame(sid: u32, ioid: u32, text: &str) -> Vec<u8> {
    let mut h = CaHeader::new(CA_PROTO_WRITE_NOTIFY);
    h.data_type = DBR_STRING;
    h.count = 1;
    h.cid = sid;
    h.available = ioid;
    h.set_payload_size(40, 1, 13).expect("modern peer");
    let mut f = h.to_bytes().to_vec();
    f.extend_from_slice(text.as_bytes());
    f.resize(f.len() + 40 - text.len(), 0);
    f
}

fn text_of(frame: &[u8]) -> &str {
    let text = frame[16..].split(|&b| b == 0).next().expect("one part");
    std::str::from_utf8(text).expect("text")
}

fn longs_of(frame: &[u8]) -> [i32; 2] {
    [16, 20].map(|at| i32::from_be_bytes(frame[at..at + 4].try_into().expect("4 bytes")))
}

fn an_int_pv_keeps_its_monitor(addr: SocketAddr, db: &PvDatabase) {
    let mut c = connect_and_handshake(addr);
    let (native, count, sid) = opened(&mut c, 0x11, INT);
    assert_eq!((native, count), (DBR_DOUBLE, 1));
    c.send(&of_type(read_notify_frame(sid, 1), DBR_STRING, 1));
    let read = c.expect(CA_PROTO_READ_NOTIFY, "the int as text");
    assert_eq!(text_of(&read), "5");

    c.send(&event_add_frame(sid, 2));
    let event = |c: &mut Circuit, what: &str| {
        let f = c.expect(CA_PROTO_EVENT_ADD, what);
        assert_eq!(f[4..8], [0, 6, 0, 1], "{what}: one DBR_DOUBLE");
        payload_double(&f)
    };
    assert_eq!(event(&mut c, "the initial value"), 5.0);
    let pv = db.find_pv(INT).expect("the PV");
    for (posted, seen) in [
        (EpicsValue::Int64(0), 0.0),
        (EpicsValue::Double(4.7), 4.7),
        (EpicsValue::Double(f64::NAN), f64::NAN),
        (EpicsValue::Double(1e300), 1e300),
        (EpicsValue::Int64(7), 7.0),
    ] {
        let what = format!("{posted:?}");
        pv.set(posted).expect("a number");
        // By their bits, in which a NaN is equal to itself.
        assert_eq!(event(&mut c, &what).to_bits(), seen.to_bits(), "{what}");
    }
    c.send(&text_put_frame(sid, 3, "1e3"));
    // The event and the put's reply come in either order.
    let both = [CA_PROTO_EVENT_ADD, CA_PROTO_WRITE_NOTIFY];
    let frames = c.expect_all(&both, "the text's event and reply");
    let of = |cmmd| frames.iter().find(|f| cmmd_of(f) == cmmd).expect("found");
    assert_eq!(payload_double(of(CA_PROTO_EVENT_ADD)), 1000.0);
    let status = &of(CA_PROTO_WRITE_NOTIFY)[8..12];
    assert_eq!(status, 1u32.to_be_bytes(), "ECA_NORMAL");
    c.send(&read_notify_frame(sid, 4));
    let read = c.expect(CA_PROTO_READ_NOTIFY, "a read on the same channel");
    assert_eq!(payload_double(&read), 1000.0);
}

fn a_uint16_pv_is_told_as_long(addr: SocketAddr, db: &PvDatabase) {
    let mut c = connect_and_handshake(addr);
    let (native, count, sid) = opened(&mut c, 0x21, U16S);
    assert_eq!((native, count), (DBR_LONG, 2));
    let pv = db.find_pv(U16S).expect("the PV");
    for (ioid, posted, seen) in [
        (
            1,
            EpicsValue::LongArray(vec![70_000, -5].into()),
            [70_000, -5],
        ),
        (2, EpicsValue::DoubleArray(vec![4.7, 5.2].into()), [4, 5]),
        (3, EpicsValue::UShortArray(vec![8, 9].into()), [8, 9]),
    ] {
        pv.set(posted).expect("numbers");
        c.send(&of_type(read_notify_frame(sid, ioid), DBR_LONG, 2));
        let read = c.expect(CA_PROTO_READ_NOTIFY, "a read on the same channel");
        assert_eq!(longs_of(&read), seen);
    }
}

#[test]
fn on_the_blocking_server() {
    let db = db();
    let (server, addr, accept) = start_server(db.clone());
    an_int_pv_keeps_its_monitor(addr, &db);
    a_uint16_pv_is_told_as_long(addr, &db);
    server.shutdown();
    accept.join().expect("the server's thread");
}

#[cfg(tokio_backend)]
#[test]
fn on_the_async_server() {
    let db = db();
    let runtime = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .expect("runtime");
    let parts = epics_ca_rs::server::CaServer::from_parts(db.clone(), 0, Some(0), None, None);
    let server = runtime.block_on(parts).expect("server");
    let addr = SocketAddr::from(([127, 0, 0, 1], server.tcp_port()));
    runtime.spawn(async move { server.run().await });
    an_int_pv_keeps_its_monitor(addr, &db);
    a_uint16_pv_is_told_as_long(addr, &db);
}
