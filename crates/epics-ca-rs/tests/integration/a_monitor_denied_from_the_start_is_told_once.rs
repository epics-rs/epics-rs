//! **A monitor opened on a channel the client may not read gets one
//! `ECA_NORDACCESS` event, not one per post, and starts to update once an ACF
//! change grants read.**
//!
//! C `event_add_action` posts the first event and calls `db_event_enable` only
//! when `asCheckGet` allows the read (`camessage.c:1907-1913`).

use std::sync::Arc;

use epics_base_rs::error::CaResult;
use epics_base_rs::server::access_security::parse_acf;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ai::AiRecord;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::{
    CA_PROTO_ACCESS_RIGHTS, CA_PROTO_ECHO, CA_PROTO_EVENT_ADD, CaHeader, ECA_NORDACCESS, ECA_NORMAL,
};
use raw_ca::{cmmd_of, connect_and_handshake, create_channel, event_add_frame, payload_double};

const DENIED: &str = "UAG(nobody) { nosuchuser }\nASG(DEFAULT) { RULE(1, READ) { UAG(nobody) } }";
const GRANTED: &str = "ASG(DEFAULT) { RULE(1, READ) }";

fn status(event: &[u8]) -> u32 {
    u32::from_be_bytes(event[8..12].try_into().unwrap())
}

fn done(fut: impl Future<Output = CaResult<()>>) {
    epics_base_rs::runtime::task::block_on_sync(fut)
        .expect("block_on_sync")
        .expect("database call");
}

#[test]
fn a_monitor_denied_from_the_start_is_told_once() {
    let db = Arc::new(PvDatabase::new());
    done(db.add_pv("DENIED:PV", EpicsValue::Double(1.0)));
    done(db.add_record("DENIED:AI", Box::new(AiRecord::new(1.0))));
    let acf = db.acf().clone();
    acf.store(Some(Arc::new(parse_acf(DENIED).unwrap())));
    let (server, addr, accept) = raw_ca::start_server(db.clone());

    for (cid, name) in [(1, "DENIED:PV"), (2, "DENIED:AI")] {
        let mut c = connect_and_handshake(addr);
        let sid = create_channel(&mut c, cid, name);
        c.send(&event_add_frame(sid, 7));
        let first = c.expect(CA_PROTO_EVENT_ADD, "the denial");
        assert_eq!(status(&first), ECA_NORDACCESS, "{name}");
        // The server is past the EVENT_ADD.
        c.send(&CaHeader::new(CA_PROTO_ECHO).to_bytes());
        c.expect(CA_PROTO_ECHO, "the echo");

        for value in [2.0, 3.0, 4.0] {
            done(db.put_pv_and_post(name, EpicsValue::Double(value)));
        }
        acf.install(parse_acf(GRANTED).unwrap());
        c.expect_absent_before(
            |f| cmmd_of(f) == CA_PROTO_EVENT_ADD,
            |f| cmmd_of(f) == CA_PROTO_ACCESS_RIGHTS,
            "a post reached a monitor without read access",
        );
        let granted = c.expect(CA_PROTO_EVENT_ADD, "the value once granted");
        assert_eq!(status(&granted), ECA_NORMAL, "{name}");
        assert_eq!(payload_double(&granted), 4.0, "{name}");
        done(db.put_pv_and_post(name, EpicsValue::Double(5.0)));
        let update = c.expect(CA_PROTO_EVENT_ADD, "an update once granted");
        assert_eq!(payload_double(&update), 5.0, "{name}");
        acf.install(parse_acf(DENIED).unwrap());
    }

    server.shutdown();
    accept.join().unwrap();
}
