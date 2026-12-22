//! `PvDatabase::reopen_simple_pv` ends the CA channels of the PV it replaces,
//! on both servers: the client gets `CA_PROTO_SERVER_DISCONN` for its cid, and
//! the channel it creates next has the new native type.

use std::net::SocketAddr;
use std::sync::Arc;

use epics_base_rs::runtime::task::block_on_sync;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::pv::ProcessVariable;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::{
    CA_PROTO_CREATE_CHAN, CA_PROTO_EVENT_ADD, CA_PROTO_READ_NOTIFY, CA_PROTO_SERVER_DISCONN,
};
use raw_ca::*;

const PV: &str = "REOPEN";
const DBR_LONG: u16 = 5;

fn double_pv() -> Arc<PvDatabase> {
    let db = Arc::new(PvDatabase::new());
    block_on_sync(db.add_pv(PV, EpicsValue::Double(1.5)))
        .expect("no runtime on this thread")
        .expect("add_pv");
    db
}

/// Create a channel of [`PV`]: its native type and its sid.
fn opened(c: &mut Circuit, cid: u32) -> (u16, u32) {
    c.send(&create_chan_frame(cid, PV));
    let f = c.expect(CA_PROTO_CREATE_CHAN, "CREATE_CHAN");
    (
        u16::from_be_bytes([f[4], f[5]]),
        u32::from_be_bytes([f[12], f[13], f[14], f[15]]),
    )
}

fn reopened_under_a_monitor(addr: SocketAddr, db: &PvDatabase) {
    let mut c = connect_and_handshake(addr);
    let (native, sid) = opened(&mut c, 0x11);
    assert_eq!(native, DBR_DOUBLE);
    c.send(&event_add_frame(sid, 1));
    let first = c.expect(CA_PROTO_EVENT_ADD, "the initial value");
    assert_eq!(payload_double(&first), 1.5);

    db.reopen_simple_pv(ProcessVariable::new(PV, EpicsValue::Long(7)))
        .expect("the PV is there");
    let gone = c.expect(CA_PROTO_SERVER_DISCONN, "the channel's end");
    assert_eq!(gone[8..12], 0x11u32.to_be_bytes(), "the client's cid");

    let (native, sid) = opened(&mut c, 0x12);
    assert_eq!(native, DBR_LONG);
    c.send(&read_notify_frame(sid, 2));
    let read = c.expect(CA_PROTO_READ_NOTIFY, "a read of the new PV");
    assert_eq!(payload_double(&read), 7.0);
}

#[test]
fn a_reopened_pv_ends_its_channels_on_the_blocking_server() {
    let db = double_pv();
    let (server, addr, accept) = start_server(db.clone());
    reopened_under_a_monitor(addr, &db);
    server.shutdown();
    accept.join().expect("the server's thread");
}

#[cfg(tokio_backend)]
#[test]
fn a_reopened_pv_ends_its_channels_on_the_async_server() {
    let db = double_pv();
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
    reopened_under_a_monitor(addr, &db);
}
