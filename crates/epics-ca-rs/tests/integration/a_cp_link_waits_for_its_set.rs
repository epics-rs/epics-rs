//! The EVENT_ADD of a CP link waits for the links opened with it: the record
//! it processes may forward to one whose own link is still being created, and
//! that one's write would be refused.

#![cfg(feature = "client-core")]

use std::collections::HashMap;
use std::io::{ErrorKind, Read, Write};
use std::net::{Ipv4Addr, TcpListener, TcpStream, UdpSocket};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::Reactor;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_ca_rs::calink::install_calink_resolver;
use epics_ca_rs::protocol::{
    CA_PROTO_ACCESS_RIGHTS, CA_PROTO_CREATE_CHAN, CA_PROTO_EVENT_ADD, CA_PROTO_SEARCH,
    CA_PROTO_VERSION, CaHeader,
};

const DBR_DOUBLE: u16 = 6;
/// Below the second a set holds a link at most.
const TIMELY: Duration = Duration::from_millis(800);

/// The messages of `rest`: command, cid and payload.
fn messages(mut rest: &[u8]) -> (Vec<(u16, u32, Vec<u8>)>, usize) {
    let all = rest.len();
    let mut out = Vec::new();
    while let Some((header, body)) = rest.split_at_checked(CaHeader::SIZE) {
        let size = usize::from(u16::from_be_bytes([header[2], header[3]]));
        let Some((body, next)) = body.split_at_checked(size) else {
            break;
        };
        let cid = u32::from_be_bytes(header[8..12].try_into().unwrap());
        out.push((
            u16::from_be_bytes([header[0], header[1]]),
            cid,
            body.to_vec(),
        ));
        rest = next;
    }
    (out, all - rest.len())
}

fn answer_searches(udp: UdpSocket, port: u16) {
    let mut buf = [0u8; 4096];
    while let Ok((n, client)) = udp.recv_from(&mut buf) {
        let mut reply = buf[..CaHeader::SIZE].to_vec();
        for (cmmd, cid, _) in messages(&buf[..n]).0 {
            if cmmd == CA_PROTO_SEARCH {
                let mut found = CaHeader::new(CA_PROTO_SEARCH);
                found.postsize = 8;
                found.data_type = port;
                found.cid = u32::MAX;
                found.available = cid;
                reply.extend_from_slice(&found.to_bytes());
                reply.extend_from_slice(&[0, 13, 0, 0, 0, 0, 0, 0]);
            }
        }
        let _ = udp.send_to(&reply, client);
    }
}

fn create(circuit: &mut TcpStream, cid: u32) {
    let mut rights = CaHeader::new(CA_PROTO_ACCESS_RIGHTS);
    rights.cid = cid;
    rights.available = 3;
    let mut created = CaHeader::new(CA_PROTO_CREATE_CHAN);
    created.data_type = DBR_DOUBLE;
    created.count = 1;
    created.cid = cid;
    created.available = cid;
    circuit
        .write_all(&[rights.to_bytes(), created.to_bytes()].concat())
        .unwrap();
}

/// Creates `SET:IN` at once and `SET:OUT` only after the client has been
/// silent for a while. Whether `SET:IN` was subscribed by then, and how long
/// after the circuit came up that was.
fn serve(tcp: TcpListener) -> (bool, Duration) {
    let (mut circuit, _) = tcp.accept().unwrap();
    let up = Instant::now();
    circuit
        // absence-window: SET:IN is not subscribed while SET:OUT is not created.
        .set_read_timeout(Some(Duration::from_millis(100)))
        .unwrap();
    let mut version = CaHeader::new(CA_PROTO_VERSION);
    version.count = 13;
    circuit.write_all(&version.to_bytes()).unwrap();
    let (mut buf, mut chunk) = (Vec::new(), [0u8; 4096]);
    let (mut input, mut output, mut subscribed) = (None, None, false);
    loop {
        match circuit.read(&mut chunk) {
            Ok(0) => panic!("the client closed the circuit"),
            Ok(n) => buf.extend_from_slice(&chunk[..n]),
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {
                if let (Some(_), Some(output)) = (input, output.take()) {
                    let held = (subscribed, up.elapsed());
                    create(&mut circuit, output);
                    // The client's requests are read on until it subscribes.
                    circuit
                        .set_read_timeout(Some(fact_budget::FACT_BUDGET))
                        .unwrap();
                    while !subscribed {
                        let n = circuit.read(&mut chunk).expect("SET:IN is subscribed");
                        buf.extend_from_slice(&chunk[..n]);
                        subscribed = messages(&buf).0.iter().any(|m| m.0 == CA_PROTO_EVENT_ADD);
                    }
                    return held;
                }
            }
            Err(e) => panic!("{e}"),
        }
        let (now, taken) = messages(&buf);
        buf.drain(..taken);
        for (cmmd, cid, body) in now {
            match cmmd {
                CA_PROTO_CREATE_CHAN if body.starts_with(b"SET:IN\0") => {
                    input = Some(cid);
                    create(&mut circuit, cid);
                }
                CA_PROTO_CREATE_CHAN => output = Some(cid),
                CA_PROTO_EVENT_ADD => subscribed = true,
                _ => {}
            }
        }
    }
}

async fn held_until_the_output_is_created() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let udp = UdpSocket::bind((Ipv4Addr::LOCALHOST, port)).unwrap();
    let tcp = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    let circuit_port = tcp.local_addr().unwrap().port();
    std::thread::spawn(move || answer_searches(udp, circuit_port));

    loop {
        let (db, _) = IocBuilder::new()
            .db_string(
                r#"record(ai, "IN") { field(INP, "SET:IN CP") field(FLNK, "OUT") }
                   record(longout, "OUT") { field(OUT, "SET:OUT CA") }"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let _resolver =
            install_calink_resolver(&db, Reactor::current().expect("the test's reactor")).await;
        db.initialize_link_locality().await;
        db.setup_cp_links().await;
        let tcp = tcp.try_clone().unwrap();
        let server = std::thread::spawn(move || serve(tcp));
        db.process_cp_links_on_connect().await;
        while !server.is_finished() {
            epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
        }
        let (subscribed, after) = server.join().unwrap();
        if after < TIMELY {
            assert!(!subscribed, "SET:IN was subscribed before SET:OUT was up");
            return;
        }
    }
}

#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread")]
async fn a_cp_link_waits_for_its_set() {
    held_until_the_output_is_created().await;
}

#[cfg(not(tokio_backend))]
#[epics_macros_rs::epics_test]
async fn a_cp_link_waits_for_its_set() {
    held_until_the_output_is_created().await;
}
