//! One client opens, starts and drops 10,000 monitors, the requests on the wire
//! at once, beside another's GETs, on a runtime of one worker as in an IOC. The
//! server gives the worker back between the requests it has at hand, and takes
//! them in their order.

#![cfg(all(feature = "client", tokio_backend))]

use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::sync::Arc;

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::codec::PvaCodec;
use epics_pva_rs::nt::NTScalar;
use epics_pva_rs::proto::{ByteOrder, Command, PvaHeader};
use epics_pva_rs::pv_request::build_pv_request;
use epics_pva_rs::pvdata::ScalarType;
use epics_pva_rs::pvdata::encode::default_value_for;
use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;

use crate::interop_helpers_raw_client::message;

const PV: &str = "FLOOD:PV";
const MONITORS: u32 = 10_000;
/// A GET op follows every so many requests, its answer the mark of its place.
const MARK_EVERY: u32 = 1_000;

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn a_flood_of_requests_is_read_beside_a_get() {
    let desc = NTScalar::new(ScalarType::Double).build();
    let pv = SharedPV::build_mailbox();
    pv.open(desc.clone(), default_value_for(&desc))
        .expect("open the PV");
    let source = SharedSource::new();
    source.add(PV, pv);
    let server = PvaServer::isolated(Arc::new(source)).expect("the server starts");
    let addr = SocketAddr::from(([127, 0, 0, 1], server.report().tcp_port));
    let client = PvaClient::builder()
        .timeout(FACT_BUDGET)
        .server_addr(addr)
        .build();
    client.pvget(PV).await.expect("GET before the flood");

    let (mut sock, sid) = tokio::task::spawn_blocking(move || login(addr))
        .await
        .expect("the flood's client");
    let me = sock.local_addr().expect("the flood's address");
    let requests = requests(sid);
    let longest = requests.iter().map(Vec::len).max().expect("requests");
    let flood = tokio::task::spawn_blocking(move || {
        let mut writer = sock.try_clone().expect("a second handle");
        let writer = std::thread::spawn(move || writer.write_all(&requests.concat()));
        for mark in 1..=3 * MONITORS / MARK_EVERY {
            let answered = u32_at(&next(&mut sock, Command::Get), 0);
            assert_eq!(answered, MONITORS + mark, "the answers' order");
        }
        writer.join().expect("the writer").expect("write");
        sock
    });
    // On the runtime's one worker, as the server: nothing goes on beside a report.
    let most = tokio::spawn(async move {
        let read_from_me = || {
            let peers = server.report().peers;
            let of_me = peers.iter().find(|(peer, _)| *peer == me);
            of_me.expect("the flood's connection").1.bytes_in
        };
        let (mut read, mut most) = (read_from_me(), 0);
        while !flood.is_finished() {
            client.pvget(PV).await.expect("GET beside the flood");
            let now = read_from_me();
            (most, read) = (most.max(now - read), now);
        }
        flood.await.expect("the flood's client");
        server.stop();
        most
    })
    .await
    .expect("the GETs");
    assert!(
        most <= (500 * longest) as u64,
        "{most} bytes of requests of at most {longest} were taken during one GET"
    );
}

fn login(addr: SocketAddr) -> (TcpStream, u32) {
    let mut sock = TcpStream::connect(addr).expect("connect");
    sock.set_read_timeout(Some(FACT_BUDGET))
        .expect("read timeout");
    next(&mut sock, Command::ConnectionValidation);
    let login = [&[0, 0, 1, 0, 0xff, 0x7f, 0, 0, 9][..], b"anonymous"].concat();
    sock.write_all(&message(Command::ConnectionValidation, &login))
        .expect("log in");
    next(&mut sock, Command::ConnectionValidated);
    sock.write_all(&PvaCodec::new().build_create_channel(1, PV))
        .expect("create the channel");
    let sid = u32_at(&next(&mut sock, Command::CreateChannel), 4);
    (sock, sid)
}

/// Every monitor opened, then every one started, then every one dropped.
fn requests(sid: u32) -> Vec<Vec<u8>> {
    let codec = PvaCodec::new();
    let request = build_pv_request(false);
    let mut requests = Vec::new();
    let mut mark = MONITORS;
    let phases: [&dyn Fn(u32) -> Vec<u8>; 3] = [
        &|ioid| codec.build_monitor_init(sid, ioid, &request, None),
        &|ioid| codec.build_monitor_start(sid, ioid),
        &|ioid| codec.build_destroy_request(sid, ioid),
    ];
    for of_monitor in phases {
        for ioid in 1..=MONITORS {
            requests.push(of_monitor(ioid));
            if ioid % MARK_EVERY == 0 {
                mark += 1;
                requests.push(codec.build_get_init(sid, mark, &request));
            }
        }
    }
    requests
}

fn u32_at(payload: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(payload[at..at + 4].try_into().expect("four bytes"))
}

/// The payload of the next `command` from the server.
fn next(sock: &mut TcpStream, command: Command) -> Vec<u8> {
    loop {
        let mut head = [0; PvaHeader::SIZE];
        sock.read_exact(&mut head).expect("a header");
        let head = PvaHeader::decode(&mut std::io::Cursor::new(&head[..])).expect("a header");
        if head.flags.is_control() {
            continue;
        }
        assert_eq!(head.flags.byte_order(), ByteOrder::Little);
        let mut payload = vec![0; head.payload_length as usize];
        sock.read_exact(&mut payload).expect("a payload");
        if head.command == command.code() {
            return payload;
        }
    }
}
