//! **What a PV's access hook decides is what its clients may do: read, read and
//! write, or nothing.** Write without read is no access level, so it grants
//! nothing.

use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::pv::AccessDecision;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::{
    CA_PROTO_ACCESS_RIGHTS, CA_PROTO_CREATE_CHAN, CA_PROTO_EVENT_ADD, CA_PROTO_READ_NOTIFY,
    CA_PROTO_WRITE_NOTIFY, ECA_NORDACCESS, ECA_NORMAL, ECA_NOWTACCESS,
};
use raw_ca::{
    connect_and_handshake, create_chan_frame, event_add_frame, payload_double, read_notify_frame,
    write_frame,
};

const PV: &str = "HOOKED:PV";

fn word(frame: &[u8], at: usize) -> u32 {
    u32::from_be_bytes(frame[at..at + 4].try_into().unwrap())
}

fn check(read: bool, write: bool, (may_read, may_write): (bool, bool)) {
    let case = format!("hook says read {read}, write {write}");
    let db = Arc::new(PvDatabase::new());
    epics_base_rs::runtime::task::block_on_sync(async {
        db.add_pv(PV, EpicsValue::Double(1.0)).await.unwrap();
        let pv = db.find_pv(PV).unwrap();
        pv.set_access_hook(Arc::new(move |_user, _host| AccessDecision { read, write }));
    })
    .unwrap();
    let (server, addr, accept) = raw_ca::start_server(db);
    let mut c = connect_and_handshake(addr);

    c.send(&create_chan_frame(1, PV));
    let rights = c.expect(CA_PROTO_ACCESS_RIGHTS, "the access rights");
    assert_eq!(
        word(&rights, 12),
        u32::from(may_read) | u32::from(may_write) << 1,
        "{case}: rights"
    );
    let sid = word(&c.expect(CA_PROTO_CREATE_CHAN, "the channel"), 12);

    let read_status = if may_read { ECA_NORMAL } else { ECA_NORDACCESS };
    c.send(&read_notify_frame(sid, 5));
    let got = c.expect(CA_PROTO_READ_NOTIFY, "the get's answer");
    assert_eq!(word(&got, 8), read_status, "{case}: get");
    if may_read {
        assert_eq!(payload_double(&got), 1.0, "{case}: get");
    }

    c.send(&event_add_frame(sid, 7));
    let event = c.expect(CA_PROTO_EVENT_ADD, "the monitor's first event");
    assert_eq!(word(&event, 8), read_status, "{case}: monitor");
    if may_read {
        assert_eq!(payload_double(&event), 1.0, "{case}: monitor");
    }

    c.send(&write_frame(CA_PROTO_WRITE_NOTIFY, sid, 9, 2.0));
    let put = c.expect(CA_PROTO_WRITE_NOTIFY, "the put's answer");
    let put_status = if may_write {
        ECA_NORMAL
    } else {
        ECA_NOWTACCESS
    };
    assert_eq!(word(&put, 8), put_status, "{case}: put");

    server.shutdown();
    accept.join().unwrap();
}

#[test]
fn neither_grants_nothing() {
    check(false, false, (false, false));
}

#[test]
fn read_alone_grants_read() {
    check(true, false, (true, false));
}

#[test]
fn both_grant_both() {
    check(true, true, (true, true));
}

#[test]
fn write_alone_grants_nothing() {
    check(false, true, (false, false));
}
