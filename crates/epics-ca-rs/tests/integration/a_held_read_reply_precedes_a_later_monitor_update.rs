//! **A read reply the blocking server holds while it serves the rest of the
//! batch reaches the client ahead of a monitor update posted after the read.**
//!
//! C has one `client->send`, which `read_notify_action` and the event task
//! both append to under `SEND_LOCK`. An update that overtook the reply would
//! leave a client that keeps the last value it was sent with the older one.

use std::sync::{Arc, Mutex, mpsc};

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::pv::forward_at_once;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::{CA_PROTO_EVENT_ADD, CA_PROTO_READ_NOTIFY, CA_PROTO_WRITE};
use raw_ca::{
    cmmd_of, connect_and_handshake, create_channel, event_add_frame, payload_double,
    read_notify_frame, write_frame,
};

#[test]
fn a_held_read_reply_precedes_a_later_monitor_update() {
    let db = Arc::new(PvDatabase::new());
    for name in ["HELD:VALUE", "HELD:BUSY"] {
        epics_base_rs::runtime::task::block_on_sync(db.add_pv(name, EpicsValue::Double(1.0)))
            .expect("block_on_sync")
            .expect("add PV");
    }
    let value = db.find_pv("HELD:VALUE").unwrap();
    // The write behind the read holds the client thread until it is let go.
    let (entered, writing) = mpsc::channel();
    let (go, let_go) = mpsc::channel::<()>();
    let let_go = Mutex::new(let_go);
    db.find_pv("HELD:BUSY")
        .unwrap()
        .set_write_hook(Arc::new(move |_value, _ctx| {
            entered.send(()).unwrap();
            let _ = let_go.lock().unwrap().recv();
            Box::pin(async { Ok(forward_at_once(|_done| Ok(()))) })
        }));

    let (server, addr, accept) = raw_ca::start_server(db);
    let mut c = connect_and_handshake(addr);
    let sid = create_channel(&mut c, 1, "HELD:VALUE");
    let busy = create_channel(&mut c, 2, "HELD:BUSY");
    c.send(&event_add_frame(sid, 7));
    let first = c.expect(CA_PROTO_EVENT_ADD, "the initial value");
    assert_eq!(payload_double(&first), 1.0);

    let mut batch = read_notify_frame(sid, 0x51);
    batch.extend(write_frame(CA_PROTO_WRITE, busy, 0x52, 0.0));
    c.send(&batch);
    writing
        .recv_timeout(fact_budget::FACT_BUDGET)
        .expect("the write behind the read is being served");
    value
        .set(EpicsValue::Double(2.0))
        .expect("a value of the PV's type");

    let reply = c.expect_absent_before(
        |f| cmmd_of(f) == CA_PROTO_EVENT_ADD,
        |f| cmmd_of(f) == CA_PROTO_READ_NOTIFY,
        "the update overtook the reply to the read before it",
    );
    assert_eq!(payload_double(&reply), 1.0);
    let update = c.expect(CA_PROTO_EVENT_ADD, "the update");
    assert_eq!(payload_double(&update), 2.0);

    drop(go);
    server.shutdown();
    accept.join().unwrap();
}
