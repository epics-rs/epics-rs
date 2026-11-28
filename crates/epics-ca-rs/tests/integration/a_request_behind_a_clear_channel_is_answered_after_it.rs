//! **A request read after a CLEAR_CHANNEL is answered after its reply.**
//!
//! C `clear_channel_reply` commits the CLEAR_CHANNEL reply on the receive
//! thread, after freeing the put-callback and flushing the event task's extra
//! labor, before the next request is read (`rsrv/camessage.c:1943`, `:1960`,
//! `:1965`). An ECHO is the probe: C `tcp_echo_action` commits it on that same
//! thread (`camessage.c:410-425`).
//!
//! A put-callback is pipelined ahead of the clear on both records: `ai`
//! answers it at once, so its reply is owed when the CLEAR_CHANNEL is read;
//! `busy` leaves it outstanding.

use std::net::SocketAddr;
use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ai::AiRecord;
use epics_base_rs::server::records::busy::BusyRecord;
use epics_ca_rs::protocol::{
    CA_PROTO_CLEAR_CHANNEL, CA_PROTO_ECHO, CA_PROTO_WRITE_NOTIFY, CaHeader,
};
use raw_ca::{clear_channel_frame, cmmd_of, connect_and_handshake, create_channel, write_frame};

const AI: &str = "CLEARECHO:AI";
const BUSY: &str = "CLEARECHO:BUSY";
const ROUNDS: u32 = 200;

fn id_of(frame: &[u8]) -> u32 {
    u32::from_be_bytes([frame[12], frame[13], frame[14], frame[15]])
}

/// WRITE_NOTIFY, CLEAR_CHANNEL and ECHO in one segment.
fn echo_behind_a_clear(addr: SocketAddr, pv: &str) {
    let mut c = connect_and_handshake(addr);
    for round in 0..ROUNDS {
        let cid = 0x100 + round;
        let ioid = 0x10_0000 + round;
        let sid = create_channel(&mut c, cid, pv);
        let mut segment = write_frame(CA_PROTO_WRITE_NOTIFY, sid, ioid, 1.0);
        segment.extend(clear_channel_frame(sid, cid));
        segment.extend(CaHeader::new(CA_PROTO_ECHO).to_bytes());
        c.send(&segment);
        let clear = c.expect_absent_before(
            |f| cmmd_of(f) == CA_PROTO_ECHO,
            |f| cmmd_of(f) == CA_PROTO_CLEAR_CHANNEL,
            &format!("{pv} round {round}: the ECHO sent behind CLEAR_CHANNEL was answered first"),
        );
        assert_eq!(id_of(&clear), cid, "round {round}");
        c.expect(CA_PROTO_ECHO, "the ECHO reply");
    }
}

fn database() -> Arc<PvDatabase> {
    let db = Arc::new(PvDatabase::new());
    epics_base_rs::runtime::task::block_on_sync(async {
        db.add_record(AI, Box::new(AiRecord::new(0.0)))
            .await
            .expect("add ai");
        db.add_record(BUSY, Box::new(BusyRecord::default()))
            .await
            .expect("add busy");
    })
    .expect("block_on_sync");
    db
}

fn on_blocking(pv: &str) {
    let (server, addr, accept) = raw_ca::start_server(database());
    echo_behind_a_clear(addr, pv);
    server.shutdown();
    accept.join().unwrap();
}

#[test]
fn the_blocking_driver_answers_an_echo_behind_an_answered_puts_clear() {
    on_blocking(AI);
}

#[test]
fn the_blocking_driver_answers_an_echo_behind_a_busy_puts_clear() {
    on_blocking(BUSY);
}

/// Runs on a runtime its test builds: the exec-backend census counts that
/// build as the reactor site, and a per-test gate covers it only in the body.
#[cfg(tokio_backend)]
fn on_async(rt: &tokio::runtime::Runtime, pv: &str) {
    use epics_ca_rs::server::CaServer;

    let (server, port) = rt.block_on(async {
        let server = CaServer::builder()
            .port(0)
            .tcp_port(0)
            .record(AI, AiRecord::new(0.0))
            .record(BUSY, BusyRecord::default())
            .build()
            .await
            .expect("build CA server");
        let port = server.tcp_port();
        (server, port)
    });
    let run = rt.spawn(async move {
        let _ = server.run().await;
    });
    echo_behind_a_clear(SocketAddr::from(([127, 0, 0, 1], port)), pv);
    run.abort();
}

#[cfg(tokio_backend)]
#[test]
fn the_async_server_answers_an_echo_behind_an_answered_puts_clear() {
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .expect("build runtime");
    on_async(&rt, AI);
}

#[cfg(tokio_backend)]
#[test]
fn the_async_server_answers_an_echo_behind_a_busy_puts_clear() {
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .expect("build runtime");
    on_async(&rt, BUSY);
}
