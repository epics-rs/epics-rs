//! **A search flood takes nothing from the circuits.** C reads the search
//! socket on a thread of its own (`cast_server.c`), so a client that floods it
//! costs that thread and nothing else. Read by a task of the server's runtime
//! it cost everything: a queue that never empties never let the worker go.
//!
//! The runtime here has one worker, so whatever holds one shows.
#![cfg(tokio_backend)]

use std::net::{Ipv4Addr, SocketAddr, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::{
    CA_MINOR_VERSION, CA_PROTO_READ_NOTIFY, CA_PROTO_SEARCH, CA_PROTO_VERSION, CaHeader, pad_string,
};
use epics_ca_rs::server::CaServer;
use raw_ca::{connect_and_handshake, create_channel, read_notify_frame};

/// Senders enough that the server's queue is never empty.
const SENDERS: usize = 8;
const GETS: u32 = 200;
/// For all of them. They take 0.02 s, and took 20 s and more on that worker.
const SERVED_IN: Duration = Duration::from_secs(10);

fn search_for_nobody() -> Vec<u8> {
    let mut version = CaHeader::new(CA_PROTO_VERSION);
    version.count = CA_MINOR_VERSION;
    let name = pad_string("NOBODY:HAS:THIS");
    let mut search = CaHeader::new(CA_PROTO_SEARCH);
    search.postsize = name.len() as u16;
    search.count = CA_MINOR_VERSION;
    [&version.to_bytes()[..], &search.to_bytes(), &name].concat()
}

/// Flood the server's search port, and have a client read a value and the
/// server end while the flood goes on.
fn served_through_a_flood() {
    let (told, end) = tokio::sync::oneshot::channel::<()>();
    let (serving, ports) = std::sync::mpsc::channel();
    let server = std::thread::spawn(move || {
        tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .expect("build runtime")
            .block_on(async {
                let server = CaServer::builder()
                    .port(0)
                    .tcp_port(0)
                    .pv("FLOOD:PV", EpicsValue::Double(1.0))
                    .build()
                    .await
                    .expect("build CA server");
                serving
                    .send((server.tcp_port(), server.udp_port()))
                    .expect("the test waits for the ports");
                tokio::select! {
                    ended = server.run() => panic!("the server ended by itself: {ended:?}"),
                    _ = end => {}
                }
            })
    });
    let (tcp_port, udp_port) = ports.recv().expect("the server's ports");
    let mut circuit = connect_and_handshake(SocketAddr::from((Ipv4Addr::LOCALHOST, tcp_port)));
    let sid = create_channel(&mut circuit, 1, "FLOOD:PV");

    let datagram = search_for_nobody();
    let over = AtomicBool::new(false);
    std::thread::scope(|s| {
        struct Over<'a>(&'a AtomicBool);
        impl Drop for Over<'_> {
            fn drop(&mut self) {
                self.0.store(true, Ordering::Relaxed);
            }
        }
        let _over = Over(&over);
        for _ in 0..SENDERS {
            s.spawn(|| {
                let sender = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("bind a sender");
                while !over.load(Ordering::Relaxed) {
                    // Refused once the server is gone.
                    let _ = sender.send_to(&datagram, (Ipv4Addr::LOCALHOST, udp_port));
                }
            });
        }
        let begun = Instant::now();
        for ioid in 0..GETS {
            circuit.send(&read_notify_frame(sid, ioid));
            circuit.expect(CA_PROTO_READ_NOTIFY, "a value read during the flood");
        }
        let took = begun.elapsed();
        assert!(took < SERVED_IN, "{GETS} gets took {took:?}");
        told.send(()).expect("the server still runs");
        circuit.expect_closed("the circuit of a server told to end during the flood");
        server.join().expect("the server ends");
    });
}

#[test]
fn a_flood_of_unknown_names() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    served_through_a_flood();
}

#[test]
fn a_flood_from_an_ignored_address() {
    if own_process::rerun_with_env(&[("EPICS_CAS_IGNORE_ADDR_LIST", "127.0.0.1")]) {
        return;
    }
    served_through_a_flood();
}
