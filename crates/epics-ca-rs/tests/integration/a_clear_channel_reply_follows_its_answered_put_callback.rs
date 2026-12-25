//! **A put-callback answered before its channel is cleared reaches the wire
//! ahead of the CLEAR_CHANNEL reply.**
//!
//! C `clear_channel_reply` commits its reply only after `rsrvFreePutNotify`
//! and `db_flush_extra_labor_event` (`rsrv/camessage.c:1889`, `:1906`), and a
//! put-callback's reply is that extra labor (`write_notify_reply`), so the
//! cleared channel's WRITE_NOTIFY goes out before the CLEAR_CHANNEL reply or
//! not at all. A record's put-callback reply waits in the circuit's event
//! queue here as well, which a CLEAR_CHANNEL reply written straight to the
//! circuit overtook.
//!
//! An `ai` record completes the put at once, and with no callback pending it is
//! answered at once, so the order is the whole check. Both receive loops are
//! driven: each runs its event queue's consumer differently.

use std::net::SocketAddr;
use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ai::AiRecord;
use epics_ca_rs::protocol::{CA_PROTO_CLEAR_CHANNEL, CA_PROTO_WRITE_NOTIFY};
use raw_ca::{
    clear_channel_frame, cmmd_of, connect_and_handshake, create_channel, wait_for_callbacks,
    write_frame,
};

const PV: &str = "CLEAR:AI";
const ROUNDS: u32 = 200;

fn id_of(frame: &[u8]) -> u32 {
    u32::from_be_bytes([frame[12], frame[13], frame[14], frame[15]])
}

/// A WRITE_NOTIFY and the CLEAR_CHANNEL of its channel in one segment, so both
/// replies are owed at once.
fn clear_behind_an_answered_put(addr: SocketAddr) {
    let mut c = connect_and_handshake(addr);
    // The async server's access security requests some as it is built.
    wait_for_callbacks();
    for round in 0..ROUNDS {
        let cid = 0x100 + round;
        let ioid = 0x10_0000 + round;
        let sid = create_channel(&mut c, cid, PV);
        let mut segment = write_frame(CA_PROTO_WRITE_NOTIFY, sid, ioid, f64::from(round));
        segment.extend(clear_channel_frame(sid, cid));
        c.send(&segment);
        c.expect_absent_before(
            |f| cmmd_of(f) == CA_PROTO_CLEAR_CHANNEL,
            |f| cmmd_of(f) == CA_PROTO_WRITE_NOTIFY && id_of(f) == ioid,
            &format!("round {round}: the CLEAR_CHANNEL reply overtook the put-callback's"),
        );
        let clear = c.expect(CA_PROTO_CLEAR_CHANNEL, "the CLEAR_CHANNEL reply");
        assert_eq!(id_of(&clear), cid, "round {round}");
    }
}

fn database() -> Arc<PvDatabase> {
    let db = Arc::new(PvDatabase::new());
    epics_base_rs::runtime::task::block_on_sync(db.add_record(PV, Box::new(AiRecord::new(0.0))))
        .expect("block_on_sync")
        .expect("add record");
    db
}

#[test]
fn the_blocking_driver_sends_the_clear_behind_the_put_callback() {
    let (server, addr, accept) = raw_ca::start_server(database());
    clear_behind_an_answered_put(addr);
    server.shutdown();
    accept.join().unwrap();
}

#[cfg(tokio_backend)]
#[test]
fn the_async_server_sends_the_clear_behind_the_put_callback() {
    use epics_ca_rs::server::CaServer;

    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .expect("build runtime");
    let (server, port) = rt.block_on(async {
        let server = CaServer::builder()
            .port(0)
            .tcp_port(0)
            .record(PV, AiRecord::new(0.0))
            .build()
            .await
            .expect("build CA server");
        let port = server.tcp_port();
        (server, port)
    });
    let run = rt.spawn(async move {
        let _ = server.run().await;
    });
    clear_behind_an_answered_put(SocketAddr::from(([127, 0, 0, 1], port)));
    run.abort();
}
