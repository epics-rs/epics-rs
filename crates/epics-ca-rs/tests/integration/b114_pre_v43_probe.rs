//! Below CA 4.3 the receive watchdog never marks a circuit unresponsive. On
//! such a circuit `tcpiiu::setEchoRequestPending` sends a READ_SYNC in place
//! of the ECHO and returns false (`tcpiiu.cpp:1122-1137`), so
//! `tcpRecvWatchdog::expire` leaves `probeResponsePending` clear and only
//! sends another READ_SYNC every `CA_ECHO_TIMEOUT` (`tcpRecvWatchdog.cpp:83-89`).
//!
//! It sets `EPICS_CA_CONN_TMO`, which the client reads once per process, so
//! run it under nextest.

#![cfg(feature = "client-core")]

use std::io::{Read, Write};
use std::net::{Ipv4Addr, TcpListener, UdpSocket};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use epics_ca_rs::DbFieldType;
use epics_ca_rs::client::{CaClient, ConnectionEvent};
use epics_ca_rs::protocol::{CA_PROTO_CREATE_CHAN, CA_PROTO_READ_SYNC, CA_PROTO_SEARCH, CaHeader};
use serial_test::serial;

const MINOR: u16 = 2;
/// The sid in the search reply's `m_cid`. It reads as 127.0.0.1, so a client
/// that takes `m_cid` for an address (B89) still reaches the server.
const SID: u32 = 0x7F00_0001;

/// A minor-2 server that answers searches and claims and nothing else,
/// counting the READ_SYNCs it reads.
struct Mock {
    search_port: u16,
    circuit_port: u16,
    read_syncs: Arc<AtomicUsize>,
    stop: Arc<AtomicBool>,
    threads: Vec<JoinHandle<()>>,
}

impl Mock {
    fn start() -> Self {
        let udp = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("bind UDP");
        let tcp = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).expect("bind TCP");
        let search_port = udp.local_addr().unwrap().port();
        let circuit_port = tcp.local_addr().unwrap().port();
        let stop = Arc::new(AtomicBool::new(false));
        let read_syncs = Arc::new(AtomicUsize::new(0));
        let cid = Arc::new(AtomicU32::new(0));
        let mut threads = Vec::new();

        // `m_dataType` is the circuit port, as EPICS_CA_SERVER_PORT is (B90).
        // A pre-4.4 server sets the channel up here, keeping the client's
        // cid for its claim reply (`camessage.c:2240-2245`).
        let halt = stop.clone();
        let searched = cid.clone();
        threads.push(thread::spawn(move || {
            udp.set_read_timeout(Some(Duration::from_millis(100)))
                .unwrap();
            let mut buf = [0u8; 4096];
            while !halt.load(Ordering::SeqCst) {
                let Ok((n, client)) = udp.recv_from(&mut buf) else {
                    continue;
                };
                let mut off = 0;
                while off + CaHeader::SIZE <= n {
                    let Ok(req) = CaHeader::from_bytes(&buf[off..n]) else {
                        break;
                    };
                    if req.cmmd == CA_PROTO_SEARCH {
                        let mut reply = CaHeader::new(CA_PROTO_SEARCH);
                        reply.postsize = 8;
                        reply.data_type = circuit_port;
                        reply.cid = SID;
                        reply.available = req.available;
                        searched.store(req.available, Ordering::SeqCst);
                        let mut dg = reply.to_bytes().to_vec();
                        let mut payload = [0u8; 8];
                        payload[..2].copy_from_slice(&MINOR.to_be_bytes());
                        dg.extend_from_slice(&payload);
                        let _ = udp.send_to(&dg, client);
                    }
                    off += CaHeader::SIZE + req.postsize as usize;
                }
            }
        }));

        let halt = stop.clone();
        let counted = read_syncs.clone();
        threads.push(thread::spawn(move || {
            tcp.set_nonblocking(true).unwrap();
            let mut circuits = Vec::new();
            while !halt.load(Ordering::SeqCst) {
                match tcp.accept() {
                    Ok((stream, _)) => {
                        let halt = halt.clone();
                        let counted = counted.clone();
                        let cid = cid.clone();
                        circuits.push(thread::spawn(move || serve(stream, &halt, &counted, &cid)));
                    }
                    Err(_) => thread::sleep(Duration::from_millis(20)),
                }
            }
            for c in circuits {
                c.join().expect("a mock circuit panicked");
            }
        }));

        Mock {
            search_port,
            circuit_port,
            read_syncs,
            stop,
            threads,
        }
    }

    fn stop(self) {
        self.stop.store(true, Ordering::SeqCst);
        for t in self.threads {
            t.join().expect("a mock thread panicked");
        }
    }
}

/// Answer each claim with a one-element DOUBLE for the searched `cid`; read
/// every other request and answer none.
fn serve(
    mut stream: std::net::TcpStream,
    halt: &AtomicBool,
    read_syncs: &AtomicUsize,
    cid: &AtomicU32,
) {
    stream
        .set_read_timeout(Some(Duration::from_millis(100)))
        .unwrap();
    let mut pending = Vec::new();
    let mut chunk = [0u8; 4096];
    while !halt.load(Ordering::SeqCst) {
        match stream.read(&mut chunk) {
            Ok(0) => return,
            Ok(n) => pending.extend_from_slice(&chunk[..n]),
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) =>
            {
                continue;
            }
            Err(_) => return,
        }
        // The client sends only standard headers on this circuit.
        while pending.len() >= CaHeader::SIZE {
            let req = CaHeader::from_bytes(&pending).expect("a request header");
            let len = CaHeader::SIZE + req.postsize as usize;
            if pending.len() < len {
                break;
            }
            pending.drain(..len);
            match req.cmmd {
                CA_PROTO_CREATE_CHAN => {
                    let mut reply = CaHeader::new(CA_PROTO_CREATE_CHAN);
                    reply.data_type = DbFieldType::Double as u16;
                    reply.count = 1;
                    reply.cid = cid.load(Ordering::SeqCst);
                    reply.available = SID;
                    if stream.write_all(&reply.to_bytes()).is_err() {
                        return;
                    }
                }
                CA_PROTO_READ_SYNC => {
                    read_syncs.fetch_add(1, Ordering::SeqCst);
                }
                _ => {}
            }
        }
    }
}

/// A minor-2 circuit whose server never answers its READ_SYNC probe keeps
/// its channel through two echo windows past the idle period.
#[epics_macros_rs::epics_test]
#[serial(epics_env)]
async fn a_minor_2_circuit_outlives_its_unanswered_probe() {
    let mock = Mock::start();
    // SAFETY: `#[serial(epics_env)]` keeps every env-touching test apart, and
    // `CaClient::new` snapshots its configuration.
    unsafe {
        std::env::set_var(
            "EPICS_CA_ADDR_LIST",
            format!("127.0.0.1:{}", mock.search_port),
        );
        std::env::set_var("EPICS_CA_AUTO_ADDR_LIST", "NO");
        std::env::set_var("EPICS_CA_SERVER_PORT", mock.circuit_port.to_string());
        std::env::set_var("EPICS_CA_CONN_TMO", "1");
    }
    let client = CaClient::new().await.expect("CA client");
    let ch = client.create_channel("LEGACY:V42");
    let connected = ch.wait_connected(Duration::from_secs(5)).await;
    let mut events = ch.connection_events();
    // Idle period 1 s, then two 5 s echo windows (`CA_ECHO_TIMEOUT`).
    epics_base_rs::runtime::task::sleep(Duration::from_secs(12)).await;
    let probes = mock.read_syncs.load(Ordering::SeqCst);
    // An unresponsive channel still answers `info`, so watch its events.
    let mut kept = true;
    while let Ok(event) = events.try_recv() {
        kept &= !matches!(event, ConnectionEvent::Disconnected);
    }

    // SAFETY: `#[serial(epics_env)]`.
    unsafe {
        std::env::remove_var("EPICS_CA_ADDR_LIST");
        std::env::remove_var("EPICS_CA_AUTO_ADDR_LIST");
        std::env::remove_var("EPICS_CA_SERVER_PORT");
        std::env::remove_var("EPICS_CA_CONN_TMO");
    }
    drop(ch);
    client.shutdown().await;
    mock.stop();

    connected.expect("the minor-2 channel connects on its CREATE_CHAN reply");
    assert!(probes >= 1, "the client never probed the minor-2 circuit");
    assert!(
        kept,
        "the minor-2 circuit was marked unresponsive when its READ_SYNC probe went unanswered"
    );
    // C sends a READ_SYNC at the idle expiry and each echo window after it.
    assert!(probes >= 3, "READ_SYNC probes sent: {probes}");
}
