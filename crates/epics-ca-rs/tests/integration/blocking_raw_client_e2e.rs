//! End-to-end proof that [`BlockingCaServer`] serves a **real CA client over
//! real sockets** with no async client anywhere — the coverage gap left when
//! `blocking_rtems_e2e` had to be gated off under `exec_backend` (its client
//! side is the async `CaClient`, which needs a tokio reactor the executor
//! backend does not start).
//!
//! The client here is hand-rolled wire frames on a `std::net::TcpStream` /
//! `UdpSocket`. That is exactly the shape an RTEMS deployment faces: the
//! blocking front-end talking CA to a peer that this process does not drive
//! with tokio.
//!
//! **Feature-neutral by design.** Every test is a plain `#[test]` with no
//! runtime of any kind, and `BlockingCaServer` is compiled in both feature
//! states, so this file runs identically on both backends. It therefore
//! raises BOTH suite counts rather than only the exec-backend one: the
//! tokio-backend suite gains the same tests. That is deliberate — it means the
//! blocking front-end is guarded on the hosted default too, and any
//! divergence between the two execution backends shows up as this file
//! passing in one state and failing in the other.
//!
//! Coverage: VERSION handshake, CLIENT_NAME / HOST_NAME, CREATE_CHAN,
//! READ_NOTIFY, fire-and-forget WRITE, WRITE_NOTIFY (put-callback),
//! EVENT_ADD with a delivered monitor update, EVENT_CANCEL, CLEAR_CHANNEL,
//! and the UDP name-search responder. The full local command set landed in
//! S1c-a/S1c-b, so none of these may answer `ECA_UNAVAILINSERV`; every read
//! helper below fails the test on a `CA_PROTO_ERROR` frame, which is what
//! makes that a checked property rather than an assumption.
//!
//! Waits go through [`Circuit`], which never discards a frame — see the
//! `raw-ca` crate docs for why that matters when one write produces
//! two replies whose order the server does not fix.
//!
//! Ports are always ephemeral (`:0`) — never the real 5064, per the
//! `build() ⟹ listening` port-ownership rule.

use std::io::{Read, Write};
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4, TcpListener, TcpStream, UdpSocket};
use std::sync::Arc;
use std::thread;

use epics_base_rs::runtime::task::block_on_sync;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::pv::forward_at_once;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::{
    CA_MINOR_VERSION, CA_PROTO_CLEAR_CHANNEL, CA_PROTO_ECHO, CA_PROTO_EVENT_ADD,
    CA_PROTO_READ_NOTIFY, CA_PROTO_SEARCH, CA_PROTO_VERSION, CA_PROTO_WRITE, CA_PROTO_WRITE_NOTIFY,
    CaHeader, ECA_DEFUNCT, ECA_INTERNAL, ECA_TOLARGE, pad_string,
};
use epics_ca_rs::server::blocking::{BlockingCaServer, bind_udp_search};
use raw_ca::*;

// ---------------------------------------------------------------------------
// Fixture
// ---------------------------------------------------------------------------

/// A `PvDatabase` seeded on the calling thread. `block_on_sync` with no async
/// runtime entered selects `park_on`, so this works on a bare test thread
/// under either backend.
fn seed_db(pvs: &[(&str, EpicsValue)]) -> Arc<PvDatabase> {
    let db = Arc::new(PvDatabase::new());
    for (name, value) in pvs {
        block_on_sync(db.add_pv(name, value.clone()))
            .expect("no async runtime on this test thread")
            .expect("add_pv");
    }
    db
}

/// The ioid a reply echoes, at bytes 12..16.
fn ioid_of(frame: &[u8]) -> u32 {
    u32::from_be_bytes([frame[12], frame[13], frame[14], frame[15]])
}

#[test]
fn blocking_server_serves_a_raw_socket_client_end_to_end() {
    let db = seed_db(&[("RAW:E2E", EpicsValue::Double(1.5))]);
    let (server, addr, accept) = start_server(db);

    let mut c = connect_and_handshake(addr);
    let sid = create_channel(&mut c, 0x1234, "RAW:E2E");

    // READ_NOTIFY sees the seeded value.
    c.send(&read_notify_frame(sid, 0x01));
    let r = c.expect(CA_PROTO_READ_NOTIFY, "READ_NOTIFY");
    assert_eq!(ioid_of(&r), 0x01, "READ_NOTIFY reply echoes our ioid");
    assert_eq!(
        payload_double(&r),
        1.5,
        "READ_NOTIFY returns the seeded VAL"
    );

    // Fire-and-forget WRITE: no reply frame, but the value must land. Both
    // messages are served by the one message thread in arrival order, so the
    // READ_NOTIFY reply is a barrier for any reply the WRITE was not supposed
    // to draw — it cannot overtake one.
    c.send(&write_frame(CA_PROTO_WRITE, sid, 0, 4.25));
    c.send(&read_notify_frame(sid, 0x02));
    let r = c.expect_only(
        CA_PROTO_READ_NOTIFY,
        "fire-and-forget WRITE must draw no reply: the READ_NOTIFY probe's \
         reply is the next frame on the circuit",
    );
    assert_eq!(
        payload_double(&r),
        4.25,
        "fire-and-forget WRITE took effect"
    );

    // WRITE_NOTIFY (put-callback): a synchronous record replies immediately.
    c.send(&write_frame(CA_PROTO_WRITE_NOTIFY, sid, 0x03, 7.5));
    let wn = c.expect(CA_PROTO_WRITE_NOTIFY, "WRITE_NOTIFY");
    assert_eq!(ioid_of(&wn), 0x03, "WRITE_NOTIFY reply echoes our ioid");
    c.send(&read_notify_frame(sid, 0x04));
    let r = c.expect(CA_PROTO_READ_NOTIFY, "READ_NOTIFY after WRITE_NOTIFY");
    assert_eq!(payload_double(&r), 7.5, "WRITE_NOTIFY took effect");

    // EVENT_ADD: initial snapshot, then a real update delivered over the
    // socket by the server's event path when the value changes.
    let sub_id = 0xAB;
    c.send(&event_add_frame(sid, sub_id));
    let initial = c.expect(CA_PROTO_EVENT_ADD, "EVENT_ADD initial");
    assert_eq!(
        ioid_of(&initial),
        sub_id,
        "monitor frame carries our subscription id"
    );
    assert_eq!(
        payload_double(&initial),
        7.5,
        "initial monitor update is the current VAL"
    );

    // One write, two replies: the put-callback acknowledgement and the monitor
    // update it fans out. The server fixes no order between them, so claim both
    // rather than waiting on one and destroying the other.
    c.send(&write_frame(CA_PROTO_WRITE_NOTIFY, sid, 0x05, 99.0));
    let pair = c.expect_all(
        &[CA_PROTO_WRITE_NOTIFY, CA_PROTO_EVENT_ADD],
        "WRITE_NOTIFY and the monitor update it fans out",
    );
    assert_eq!(
        ioid_of(&pair[0]),
        0x05,
        "the fanning-out write is acknowledged, echoing our ioid"
    );
    assert_eq!(
        payload_double(&pair[1]),
        99.0,
        "a write fans out to the subscription as a monitor update"
    );

    // EVENT_CANCEL: the subscription stops delivering. A second, live
    // subscription is what makes that checkable — both ride the one per-client
    // event queue (`blocking.rs:1206` `run_event_task`), so an update the
    // cancelled id leaks from the earlier put is strictly ahead of the live
    // id's update from the later one.
    let live_id = 0xAC;
    c.send(&event_add_frame(sid, live_id));
    let live_initial = c.expect_absent_before(
        |_| false,
        |f| cmmd_of(f) == CA_PROTO_EVENT_ADD && ioid_of(f) == live_id,
        "the barrier subscription's initial update",
    );
    assert_eq!(
        payload_double(&live_initial),
        99.0,
        "the barrier subscription starts from the current VAL"
    );

    c.send(&event_cancel_frame(sid, sub_id));
    let _ = c.expect_cancel_ack(sub_id);

    c.send(&write_frame(CA_PROTO_WRITE, sid, 0, 123.0));
    let _ = c.expect_absent_before(
        |f| cmmd_of(f) == CA_PROTO_EVENT_ADD && ioid_of(f) == sub_id,
        |f| cmmd_of(f) == CA_PROTO_EVENT_ADD && ioid_of(f) == live_id,
        "the cancelled id must not ride the put that the live id does",
    );
    c.send(&write_frame(CA_PROTO_WRITE, sid, 0, 124.0));
    let _ = c.expect_absent_before(
        |f| cmmd_of(f) == CA_PROTO_EVENT_ADD && ioid_of(f) == sub_id,
        |f| cmmd_of(f) == CA_PROTO_EVENT_ADD && ioid_of(f) == live_id && payload_double(f) == 124.0,
        "a cancelled subscription must deliver nothing: no update carrying the \
         cancelled id reaches the circuit before the live id's update from the \
         following put",
    );

    // CLEAR_CHANNEL closes the channel; the circuit itself stays up.
    c.send(&clear_channel_frame(sid, 0x1234));
    let cl = c.expect(CA_PROTO_CLEAR_CHANNEL, "CLEAR_CHANNEL");
    assert_eq!(
        u32::from_be_bytes([cl[8], cl[9], cl[10], cl[11]]),
        sid,
        "CLEAR_CHANNEL reply echoes the sid"
    );

    drop(c);
    server.shutdown();
    accept.join().unwrap();
}

/// The wait helper must not depend on which of two racing replies lands first.
///
/// Against a real server that order is not fixed: measured over 25 rounds, the
/// `SimplePv` path sent the WRITE_NOTIFY acknowledgement first 25/25 times,
/// while the real-record path sent it first only 10/25 times and the monitor
/// update first the other 15. A test written against whichever order happens to
/// occur is therefore a test that passes by luck.
///
/// A fake peer here sends the pair in the *opposite* order to the one the e2e
/// above waits in — precisely the case a discarding reader gets wrong. Such a
/// reader consumes and throws away the monitor update while looking for the
/// acknowledgement, and then blocks forever on an update that no longer exists.
#[test]
fn a_racing_reply_pair_is_delivered_whichever_order_it_arrives_in() {
    /// A zero-payload reply, the shape a WRITE_NOTIFY acknowledgement takes.
    fn ack_frame(cmmd: u16, sid: u32, ioid: u32) -> Vec<u8> {
        let mut h = CaHeader::new(cmmd);
        h.data_type = DBR_DOUBLE;
        h.count = 1;
        h.cid = sid;
        h.available = ioid;
        h.to_bytes().to_vec()
    }

    let listener = TcpListener::bind("127.0.0.1:0").expect("bind ephemeral loopback port");
    let addr = listener.local_addr().unwrap();
    let peer = thread::spawn(move || {
        let (mut s, _) = listener.accept().expect("accept");
        // Monitor update FIRST, acknowledgement second — the order the tests
        // above do not wait in.
        s.write_all(&write_frame(CA_PROTO_EVENT_ADD, 1, 0xAB, 99.0))
            .unwrap();
        s.write_all(&ack_frame(CA_PROTO_WRITE_NOTIFY, 1, 0x05))
            .unwrap();
        // A sentinel behind the pair: the client claims both, then requires
        // this to be the next frame it sees. On one socket written by one
        // thread that is an order, where "read for 100 ms and hope" was only
        // ever a guess about scheduling.
        s.write_all(&ack_frame(CA_PROTO_CLEAR_CHANNEL, 1, 0x06))
            .unwrap();
        // Hold the connection open until the client hangs up, so the reads
        // above cannot succeed merely because the socket closed.
        let mut sink = [0u8; 1];
        let _ = s.read(&mut sink);
    });

    let mut c = Circuit::new(TcpStream::connect(addr).expect("connect to fake peer"));
    let wn = c.expect(CA_PROTO_WRITE_NOTIFY, "acknowledgement sent second");
    assert_eq!(ioid_of(&wn), 0x05, "the acknowledgement echoes our ioid");
    let update = c.expect(CA_PROTO_EVENT_ADD, "monitor update sent first");
    assert_eq!(
        payload_double(&update),
        99.0,
        "the update survived a wait that was looking for the acknowledgement"
    );
    let sentinel = c.expect_only(
        CA_PROTO_CLEAR_CHANNEL,
        "both frames were claimed, so the sentinel is the next frame left",
    );
    assert_eq!(ioid_of(&sentinel), 0x06, "the sentinel echoes its own ioid");

    drop(c);
    peer.join().unwrap();
}

/// A second circuit opened after the first closed proves the accept loop
/// keeps serving — the per-client thread teardown does not wedge the server.
#[test]
fn blocking_server_accepts_a_second_circuit_after_the_first_closes() {
    let db = seed_db(&[("RAW:SEQ", EpicsValue::Double(10.0))]);
    let (server, addr, accept) = start_server(db);

    {
        let mut c = connect_and_handshake(addr);
        let sid = create_channel(&mut c, 1, "RAW:SEQ");
        c.send(&write_frame(CA_PROTO_WRITE_NOTIFY, sid, 1, 20.0));
        let _ = c.expect(CA_PROTO_WRITE_NOTIFY, "first circuit WRITE_NOTIFY");
    }

    let mut c2 = connect_and_handshake(addr);
    let sid2 = create_channel(&mut c2, 2, "RAW:SEQ");
    c2.send(&read_notify_frame(sid2, 1));
    let r = c2.expect(CA_PROTO_READ_NOTIFY, "second circuit READ_NOTIFY");
    assert_eq!(
        payload_double(&r),
        20.0,
        "the second circuit observes the first circuit's write"
    );

    drop(c2);
    server.shutdown();
    accept.join().unwrap();
}

/// The SEARCH-reply cids a reply datagram carries. One datagram can hold
/// several — that is what the responder's batch-up coalescing does — so this
/// walks the whole datagram rather than reading a single header.
fn search_reply_cids(dg: &[u8]) -> Vec<u32> {
    let mut cids = Vec::new();
    let mut off = 0usize;
    while off + CaHeader::SIZE <= dg.len() {
        let cmmd = u16::from_be_bytes([dg[off], dg[off + 1]]);
        let postsize = u16::from_be_bytes([dg[off + 2], dg[off + 3]]) as usize;
        if cmmd == CA_PROTO_SEARCH {
            cids.push(u32::from_be_bytes([
                dg[off + 12],
                dg[off + 13],
                dg[off + 14],
                dg[off + 15],
            ]));
        }
        off += CaHeader::SIZE + postsize;
    }
    cids
}

/// The UDP name-search responder over a real datagram socket: a
/// VERSION+SEARCH datagram for a seeded PV draws a reply advertising the
/// server's TCP port, and an unknown PV draws nothing.
#[test]
fn blocking_server_answers_a_raw_udp_search() {
    let db = seed_db(&[("RAW:UDP", EpicsValue::Double(1.0))]);
    let server =
        Arc::new(BlockingCaServer::bind("127.0.0.1:0", db).expect("bind ephemeral loopback port"));
    let tcp_port = server.tcp_port();

    // Ephemeral responder port — never the real 5064.
    let resp = bind_udp_search(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).expect("bind responder");
    let resp_addr = resp.local_addr().unwrap();
    let srv = server.clone();
    let udp_thread = thread::spawn(move || srv.serve_udp_search(resp));

    let client = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
    client
        .set_read_timeout(Some(fact_budget::FACT_BUDGET))
        .unwrap();

    // VERSION prelude + SEARCH, the shape a real CA client broadcasts.
    let mut dg = {
        let mut h = CaHeader::new(CA_PROTO_VERSION);
        h.count = CA_MINOR_VERSION;
        h.data_type = 1; // sequenceNoIsValid
        h.cid = 0xABCD;
        h.to_bytes().to_vec()
    };
    dg.extend_from_slice(&{
        let padded = pad_string("RAW:UDP");
        let mut h = CaHeader::new(CA_PROTO_SEARCH);
        h.data_type = 5; // DO_REPLY
        h.cid = 0x42;
        h.available = 0x42;
        h.set_payload_size(padded.len(), CA_MINOR_VERSION as u32, CA_MINOR_VERSION)
            .expect("modern peer");
        let mut f = h.to_bytes().to_vec();
        f.extend_from_slice(&padded);
        f
    });
    client.send_to(&dg, resp_addr).unwrap();

    let mut rbuf = vec![0u8; 64 * 1024];
    let (n, from) = client.recv_from(&mut rbuf).expect("SEARCH reply");
    assert_eq!(from, resp_addr, "reply comes from the responder socket");
    let reply = &rbuf[..n];

    assert_eq!(
        cmmd_of(reply),
        CA_PROTO_VERSION,
        "reply leads with a VERSION echo"
    );
    let s = &reply[CaHeader::SIZE..];
    assert_eq!(
        cmmd_of(s),
        CA_PROTO_SEARCH,
        "second message is the SEARCH reply"
    );
    assert_eq!(
        u16::from_be_bytes([s[4], s[5]]),
        tcp_port,
        "SEARCH reply advertises the server's real TCP port"
    );
    assert_eq!(
        u32::from_be_bytes([s[12], s[13], s[14], s[15]]),
        0x42,
        "SEARCH reply echoes our cid"
    );

    // An unknown PV draws no reply at all (C has no UDP NOT_FOUND branch).
    let mut miss = {
        let mut h = CaHeader::new(CA_PROTO_VERSION);
        h.count = CA_MINOR_VERSION;
        h.data_type = 1;
        h.cid = 1;
        h.to_bytes().to_vec()
    };
    miss.extend_from_slice(&{
        let padded = pad_string("RAW:NOPE");
        let mut h = CaHeader::new(CA_PROTO_SEARCH);
        h.data_type = 5;
        h.cid = 0x43;
        h.available = 0x43;
        h.set_payload_size(padded.len(), CA_MINOR_VERSION as u32, CA_MINOR_VERSION)
            .expect("modern peer");
        let mut f = h.to_bytes().to_vec();
        f.extend_from_slice(&padded);
        f
    });
    client.send_to(&miss, resp_addr).unwrap();
    // The barrier is a name the responder MUST answer, sent after the one it
    // must not. One responder thread reads both from one socket in arrival
    // order, so a reply for cid 0x43 cannot overtake this one — which is what
    // a read window could never establish.
    let mut probe = {
        let mut h = CaHeader::new(CA_PROTO_VERSION);
        h.count = CA_MINOR_VERSION;
        h.data_type = 1;
        h.cid = 1;
        h.to_bytes().to_vec()
    };
    probe.extend_from_slice(&{
        let padded = pad_string("RAW:UDP");
        let mut h = CaHeader::new(CA_PROTO_SEARCH);
        h.data_type = 5;
        h.cid = 0x44;
        h.available = 0x44;
        h.set_payload_size(padded.len(), CA_MINOR_VERSION as u32, CA_MINOR_VERSION)
            .expect("modern peer");
        let mut f = h.to_bytes().to_vec();
        f.extend_from_slice(&padded);
        f
    });
    client.send_to(&probe, resp_addr).unwrap();

    fact_budget::barrier::until(
        "an unknown PV must draw no UDP reply",
        // Nothing may precede the barrier datagram, and the batch-up path can
        // coalesce replies, so a datagram carrying cid 0x43 is denied even
        // when it also carries the barrier.
        |dg: &Vec<u8>| {
            search_reply_cids(dg).contains(&0x43) || !search_reply_cids(dg).contains(&0x44)
        },
        |dg: &Vec<u8>| search_reply_cids(dg).contains(&0x44),
        |remaining| {
            client.set_read_timeout(Some(remaining)).ok()?;
            let mut buf = vec![0u8; 64 * 1024];
            match client.recv_from(&mut buf) {
                Ok((n, _)) => Some(buf[..n].to_vec()),
                Err(e) if epics_base_rs::runtime::blocking_io::is_socket_timeout(e.kind()) => None,
                Err(e) => panic!("recv_from on the search socket: {e}"),
            }
        },
    );

    server.shutdown();
    udp_thread.join().unwrap().expect("responder exits cleanly");
}

/// The circuit that the UDP search advertises is real: search for the port
/// over UDP, then open a TCP circuit to exactly that port and read the PV —
/// the full client sequence a CA client performs, with no async anywhere.
#[test]
fn a_udp_search_leads_to_a_working_tcp_circuit() {
    let db = seed_db(&[("RAW:BOTH", EpicsValue::Double(3.25))]);
    let server =
        Arc::new(BlockingCaServer::bind("127.0.0.1:0", db).expect("bind ephemeral loopback port"));
    let resp = bind_udp_search(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).expect("bind responder");
    let resp_addr = resp.local_addr().unwrap();

    let srv_udp = server.clone();
    let udp_thread = thread::spawn(move || srv_udp.serve_udp_search(resp));
    let srv_tcp = server.clone();
    let accept = thread::spawn(move || srv_tcp.serve());

    let client = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
    client
        .set_read_timeout(Some(fact_budget::FACT_BUDGET))
        .unwrap();
    let mut dg = {
        let mut h = CaHeader::new(CA_PROTO_VERSION);
        h.count = CA_MINOR_VERSION;
        h.data_type = 1;
        h.cid = 7;
        h.to_bytes().to_vec()
    };
    dg.extend_from_slice(&{
        let padded = pad_string("RAW:BOTH");
        let mut h = CaHeader::new(CA_PROTO_SEARCH);
        h.data_type = 5;
        h.cid = 0x99;
        h.available = 0x99;
        h.set_payload_size(padded.len(), CA_MINOR_VERSION as u32, CA_MINOR_VERSION)
            .expect("modern peer");
        let mut f = h.to_bytes().to_vec();
        f.extend_from_slice(&padded);
        f
    });
    client.send_to(&dg, resp_addr).unwrap();

    let mut rbuf = vec![0u8; 64 * 1024];
    let (n, _) = client.recv_from(&mut rbuf).expect("SEARCH reply");
    let s = &rbuf[CaHeader::SIZE..n];
    let advertised = u16::from_be_bytes([s[4], s[5]]);

    // Dial exactly the advertised port — not `local_addr()`.
    let mut c = connect_and_handshake(SocketAddr::from((Ipv4Addr::LOCALHOST, advertised)));
    let sid = create_channel(&mut c, 0x99, "RAW:BOTH");
    c.send(&read_notify_frame(sid, 1));
    let r = c.expect(CA_PROTO_READ_NOTIFY, "READ_NOTIFY on searched port");
    assert_eq!(
        payload_double(&r),
        3.25,
        "the port the UDP search advertised serves the PV"
    );

    drop(c);
    server.shutdown();
    accept.join().unwrap().unwrap();
    udp_thread.join().unwrap().expect("responder exits cleanly");
}

/// A DBR_ENUM subscription on a stringin gets a zeroed ECA_GETFAIL update for
/// every value change and stays subscribed: the record has no `put_enum_str`,
/// so C's `cvt_st_e` (`dbFastLinkConv.c:247`) fails each `read_reply`
/// (`camessage.c:540-557`). softIoc R7.0.10-146-g8f5015b66 answers both
/// writes below this way.
#[test]
fn a_dbr_enum_monitor_on_a_stringin_is_getfail_per_update() {
    use epics_base_rs::server::records::stringin::StringinRecord;
    const DBR_ENUM: u16 = 3;
    const ECA_GETFAIL: u32 = epics_ca_rs::protocol::ECA_GETFAIL;

    let db = Arc::new(PvDatabase::new());
    block_on_sync(db.add_record("SI", Box::new(StringinRecord::new("abc"))))
        .expect("no async runtime on this test thread")
        .expect("add_record");
    let (server, addr, accept) = start_server(db);
    let mut c = connect_and_handshake(addr);
    let sid = create_channel(&mut c, 1, "SI");

    let mut add = event_add_frame(sid, 0x51);
    add[4..6].copy_from_slice(&DBR_ENUM.to_be_bytes());
    c.send(&add);
    let mut frames = vec![c.expect(CA_PROTO_EVENT_ADD, "initial")];
    for text in [&b"xyz"[..], b"uvw"] {
        let mut h = CaHeader::new(CA_PROTO_WRITE);
        h.cid = sid;
        h.set_payload_size(40, 1, CA_MINOR_VERSION).unwrap();
        let mut w = h.to_bytes().to_vec();
        w.extend_from_slice(text);
        w.resize(16 + 40, 0);
        c.send(&w);
        frames.push(c.expect(CA_PROTO_EVENT_ADD, "update"));
    }
    for f in frames {
        let hdr = CaHeader::from_bytes(&f).unwrap();
        assert_eq!(
            (hdr.data_type, hdr.cid, ioid_of(&f), &f[16..]),
            (DBR_ENUM, ECA_GETFAIL, 0x51, &[0u8; 8][..])
        );
    }

    drop(c);
    server.shutdown();
    accept.join().unwrap();
}

/// A misaligned frame is refused by the receive gate with `log_header`'s
/// three lines before the disconnect (camessage.c:2452-2463, 272-302).
/// softIoc 8f5015b66 prints these for the same frame sent on its own after
/// the handshake, which is why N is 0.
#[test]
fn a_misaligned_frame_prints_log_header_before_the_disconnect() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }

    let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
    let db = seed_db(&[("RAW:MIS", EpicsValue::Double(0.0))]);
    let (server, addr, accept) = start_server(db);
    let mut c = connect_and_handshake(addr);
    let peer = c.local_addr();
    let mut h = CaHeader::new(CA_PROTO_ECHO);
    h.postsize = 4;
    h.data_type = 7;
    h.count = 3;
    h.cid = 0x1234;
    h.available = 0x55;
    let mut w = h.to_bytes().to_vec();
    w.extend_from_slice(b"abcd");
    c.send(&w);
    assert_eq!(
        c.expect_error("the gate answers the frame"),
        0x8e,
        "ECA_INTERNAL"
    );
    c.expect_closed("RSRV_ERROR ends the circuit");
    let lines: Vec<String> = errlog
        .finish()
        .into_iter()
        .filter(|l| l.starts_with("CAS: ") && l.contains(&peer.to_string()))
        .collect();
    assert_eq!(
        lines,
        [
            format!("CAS: request from {peer} => CAS: Missaligned protocol rejected\n"),
            format!("CAS: Request from {peer} => cmmd=23 cid=0x1234 type=7 count=3 postsize=4\n"),
            format!("CAS: Request from {peer} =>   available=0x55 \tN=0 paddr=(nil)\n"),
            format!("CAS: forcing disconnect from {peer}\n"),
        ]
    );

    server.shutdown();
    accept.join().unwrap();
}

/// The `CAS: ` console lines naming `peer` that `send` provokes.
fn cas_lines_for(peer: impl Fn() -> SocketAddr, send: impl FnOnce()) -> Vec<String> {
    own_process::assert_alone("an errlog capture");
    let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
    send();
    let lines = errlog.finish();
    let peer = peer().to_string();
    lines
        .into_iter()
        .filter(|l| l.starts_with("CAS: ") && l.contains(&peer))
        .collect()
}

/// The circuit still answers. The refusal before it is then logged too: its
/// reply alone can overtake the lines, because the event thread sends what is
/// staged when it goes to wait.
fn expect_kept(c: &mut Circuit) {
    c.send(&CaHeader::new(CA_PROTO_ECHO).to_bytes());
    c.expect(CA_PROTO_ECHO, "the ECHO behind the refusal");
}

/// A peer that sends anything before its VERSION is a pre-4 client: RSRV
/// answers `ECA_DEFUNCT`, logs the header and keeps the circuit
/// (camessage.c:2491-2508). Lines are softIoc 8f5015b66's for this frame.
#[test]
fn a_frame_before_version_prints_log_header_and_keeps_the_circuit() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }

    let db = seed_db(&[("RAW:OLD", EpicsValue::Double(0.0))]);
    let (server, addr, accept) = start_server(db);
    let mut c = Circuit::new(std::net::TcpStream::connect(addr).expect("connect"));
    let peer = c.local_addr();
    let lines = cas_lines_for(
        || peer,
        || {
            c.expect(CA_PROTO_VERSION, "unsolicited VERSION greeting");
            let mut h = CaHeader::new(CA_PROTO_ECHO);
            h.data_type = 5;
            h.count = 6;
            h.cid = 0x77;
            h.available = 0x88;
            c.send(&h.to_bytes());
            assert_eq!(c.expect_error("the gate answers"), ECA_DEFUNCT);
            let mut version = CaHeader::new(CA_PROTO_VERSION);
            version.count = CA_MINOR_VERSION;
            c.send(&version.to_bytes());
            expect_kept(&mut c);
        },
    );
    assert_eq!(
        lines,
        [
            format!("CAS: request from {peer} => CAS: Client version too old\n"),
            format!("CAS: Request from {peer} => cmmd=23 cid=0x77 type=5 count=6 postsize=0\n"),
            format!("CAS: Request from {peer} =>   available=0x88 \tN=0 paddr=(nil)\n"),
        ]
    );
    server.shutdown();
    accept.join().unwrap();
}

/// A declared body past the receive ceiling is `ECA_TOLARGE` and a drain,
/// not a disconnect (camessage.c:2539-2556). Lines are softIoc 8f5015b66
/// with `EPICS_CA_AUTO_ARRAY_BYTES=NO`, the mode in which C has a ceiling.
#[test]
fn a_body_past_the_ceiling_prints_log_header_and_keeps_the_circuit() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }

    let db = seed_db(&[("RAW:BIG", EpicsValue::Double(0.0))]);
    let (server, addr, accept) = start_server(db);
    let mut c = connect_and_handshake(addr);
    let peer = c.local_addr();
    let lines = cas_lines_for(
        || peer,
        || {
            let mut w = Vec::new();
            for v in [CA_PROTO_EVENT_ADD, 0xffff, 6, 0] {
                w.extend_from_slice(&u16::to_be_bytes(v));
            }
            for v in [0x55u32, 0x66, 0x0200_0000, 1] {
                w.extend_from_slice(&v.to_be_bytes());
            }
            w.extend_from_slice(&[0; 64]);
            c.send(&w);
            assert_eq!(c.expect_error("the gate answers"), ECA_TOLARGE);
            c.send(&vec![0; 0x0200_0000 - 64]);
            expect_kept(&mut c);
        },
    );
    assert_eq!(
        lines,
        [
            format!(
                "CAS: request from {peer} => CAS: server unable to load large request message\n"
            ),
            format!(
                "CAS: Request from {peer} => cmmd=1 cid=0x55 type=6 count=1 postsize=33554432\n"
            ),
            format!("CAS: Request from {peer} =>   available=0x66 \tN=0 paddr=(nil)\n"),
        ]
    );
    server.shutdown();
    accept.join().unwrap();
}

/// A command past the dispatch table is `bad_tcp_cmd_action`'s log_header
/// and then RSRV_ERROR's disconnect (camessage.c:341-352, camsgtask.c:151).
/// Lines are softIoc 8f5015b66's for this frame.
#[test]
fn a_bad_command_prints_log_header_before_the_disconnect() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }

    let db = seed_db(&[("RAW:BAD", EpicsValue::Double(0.0))]);
    let (server, addr, accept) = start_server(db);
    let mut c = connect_and_handshake(addr);
    let peer = c.local_addr();
    let lines = cas_lines_for(
        || peer,
        || {
            let mut h = CaHeader::new(99);
            h.data_type = 5;
            h.count = 6;
            h.cid = 0x77;
            h.available = 0x88;
            c.send(&h.to_bytes());
            assert_eq!(c.expect_error("the handler answers"), ECA_INTERNAL);
            c.expect_closed("RSRV_ERROR ends the circuit");
        },
    );
    assert_eq!(
        lines,
        [
            format!("CAS: request from {peer} => invalid (damaged?) request code from TCP\n"),
            format!("CAS: Request from {peer} => cmmd=99 cid=0x77 type=5 count=6 postsize=0\n"),
            format!("CAS: Request from {peer} =>   available=0x88 \tN=0 paddr=(nil)\n"),
            format!("CAS: forcing disconnect from {peer}\n"),
        ]
    );
    server.shutdown();
    accept.join().unwrap();
}

/// A scalar DBR_STRING put with no NUL is RSRV_ERROR (camessage.c:764
/// @8f5015b66), and
/// RSRV ends every such circuit with `CAS: forcing disconnect from <peer>`
/// (camsgtask.c:151), as softIoc 8f5015b66 prints for this put.
#[test]
fn a_string_put_without_a_nul_forces_the_disconnect() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }

    let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
    let db = seed_db(&[("RAW:STR", EpicsValue::String("x".into()))]);
    let (server, addr, accept) = start_server(db.clone());
    let mut c = connect_and_handshake(addr);
    let sid = create_channel(&mut c, 1, "RAW:STR");
    let mut h = CaHeader::new(CA_PROTO_WRITE);
    h.cid = sid;
    h.set_payload_size(40, 1, CA_MINOR_VERSION).unwrap();
    let mut w = h.to_bytes().to_vec();
    w.extend_from_slice(&b"abcdefghij".repeat(4));
    c.send(&w);
    c.expect_closed("RSRV_ERROR ends the circuit");
    let mut lines = errlog.finish();
    lines.retain(|l| l.starts_with("CAS: forcing"));
    assert_eq!(lines.len(), 1, "{lines:?}");
    assert!(
        lines[0].starts_with("CAS: forcing disconnect from 127.0.0.1:"),
        "{lines:?}"
    );

    server.shutdown();
    accept.join().unwrap();
}

/// C `cas_copy_in_header` (`caserverio.c:280-286`): with a send's worth of
/// replies buffered the message thread waits for the socket before it serves
/// another request, so a client that sends GETs and reads nothing cannot make
/// the server hold every reply. A GET is answered with the value it finds when
/// it is served, so the last of a batch far past what the socket buffers hold
/// sees a change made after the first reply came.
#[test]
fn a_get_waits_for_a_client_that_does_not_read() {
    const COUNT: usize = 8000;
    const GETS: u32 = 500;
    let db = seed_db(&[
        ("RAW:BIG", EpicsValue::DoubleArray(vec![0.0; COUNT].into())),
        ("RAW:LAST", EpicsValue::Double(1.0)),
    ]);
    let (server, addr, accept) = start_server(db.clone());
    let mut c = connect_and_handshake(addr);
    let big = create_channel(&mut c, 1, "RAW:BIG");
    let last = create_channel(&mut c, 2, "RAW:LAST");

    let mut get_big = CaHeader::new(CA_PROTO_READ_NOTIFY);
    get_big.data_type = epics_base_rs::types::DBR_DOUBLE;
    get_big.count = COUNT as u16;
    get_big.cid = big;
    let mut batch = Vec::new();
    for ioid in 1..=GETS {
        get_big.available = ioid;
        batch.extend(get_big.to_bytes());
    }
    batch.extend(read_notify_frame(last, 0));
    c.send(&batch);

    assert_eq!(c.stream().peek(&mut [0]).expect("the first reply"), 1);
    db.find_pv("RAW:LAST")
        .expect("pv")
        .set(EpicsValue::Double(2.0))
        .expect("a value of the PV's type");
    for ioid in 1..=GETS {
        let r = c.expect(CA_PROTO_READ_NOTIFY, "GET of the array");
        assert_eq!(ioid_of(&r), ioid);
    }
    let r = c.expect(CA_PROTO_READ_NOTIFY, "the last GET");
    assert_eq!((ioid_of(&r), payload_double(&r)), (0, 2.0));

    server.shutdown();
    accept.join().unwrap();
}

/// A put may stop the server, and its answer still comes: a stop ends no
/// circuit.
#[test]
fn a_put_that_stops_the_server_is_answered() {
    let db = seed_db(&[("RAW:QUIT", EpicsValue::Double(0.0))]);
    let (server, addr, accept) = start_server(db.clone());
    let stop = server.clone();
    db.find_pv("RAW:QUIT")
        .expect("pv")
        .set_write_hook(Arc::new(move |_value, _ctx| {
            let stop = stop.clone();
            Box::pin(async move {
                Ok(forward_at_once(move |done| {
                    stop.shutdown();
                    done.expect("a put callback").succeed();
                    Ok(())
                }))
            })
        }));
    let mut c = connect_and_handshake(addr);
    let sid = create_channel(&mut c, 1, "RAW:QUIT");
    c.send(&write_frame(CA_PROTO_WRITE_NOTIFY, sid, 9, 1.0));
    let answer = c.expect(CA_PROTO_WRITE_NOTIFY, "the put that stops the server");
    assert_eq!(ioid_of(&answer), 9);
    accept.join().unwrap();
}

/// A client that hangs up behind its requests, and reads only then, gets
/// every answer.
#[test]
fn a_client_that_hangs_up_behind_its_gets_has_them_answered() {
    const COUNT: usize = 8000;
    const GETS: u32 = 500;
    let db = seed_db(&[("RAW:BIG", EpicsValue::DoubleArray(vec![0.0; COUNT].into()))]);
    let (server, addr, accept) = start_server(db);
    let mut c = connect_and_handshake(addr);
    let mut get = CaHeader::new(CA_PROTO_READ_NOTIFY);
    get.data_type = epics_base_rs::types::DBR_DOUBLE;
    get.count = COUNT as u16;
    get.cid = create_channel(&mut c, 1, "RAW:BIG");
    let gets = (1..=GETS).flat_map(|ioid| {
        get.available = ioid;
        get.to_bytes()
    });
    c.send(&gets.collect::<Vec<_>>());
    c.stream().shutdown(std::net::Shutdown::Write).unwrap();
    for ioid in 1..=GETS {
        let answer = c.expect(CA_PROTO_READ_NOTIFY, "GET of the array");
        assert_eq!(ioid_of(&answer), ioid);
    }
    c.expect_closed("after the last answer");
    server.shutdown();
    accept.join().unwrap();
}
