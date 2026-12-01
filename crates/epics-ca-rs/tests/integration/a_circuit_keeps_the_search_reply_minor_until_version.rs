//! A circuit frames its requests by the minor of the search reply that found
//! its server until the server's `CA_PROTO_VERSION` arrives, as libca seeds
//! `tcpiiu::minorProtocolVersion` from it (`tcpiiu.cpp:697`).
//!
//! A proxy in front of a real server drops the server's VERSION, so the
//! search reply's minor, 13, is all the client learns of it. A read of a
//! 4096-double waveform needs CA_V49: 32 KiB is past what a pre-V49 circuit
//! carries (`MAX_TCP`), so a circuit left at minor 0 refuses it.

#![cfg(feature = "client-core")]

use std::collections::HashMap;
use std::io::{Read, Write};
use std::net::{Ipv4Addr, Shutdown, SocketAddrV4, TcpListener, TcpStream, UdpSocket};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::thread::{self, JoinHandle};

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_ca_rs::EpicsValue;
use epics_ca_rs::client::CaClient;
use epics_ca_rs::protocol::{CA_MINOR_VERSION, CA_PROTO_SEARCH, CA_PROTO_VERSION, CaHeader};
use epics_ca_rs::server::blocking::{BlockingCaServer, bind_udp_search};

const PV: &str = "SEEDMINOR:WF";
const NELM: usize = 4096;

/// Relay the server's side of a circuit to the client frame by frame, less
/// every `CA_PROTO_VERSION`, counting those in `dropped`.
fn relay_without_version(mut from: TcpStream, mut to: TcpStream, dropped: Arc<AtomicUsize>) {
    let mut buf = Vec::new();
    let mut chunk = [0u8; 8192];
    'relay: loop {
        let n = match from.read(&mut chunk) {
            Ok(0) | Err(_) => break,
            Ok(n) => n,
        };
        buf.extend_from_slice(&chunk[..n]);
        loop {
            if buf.len() < CaHeader::SIZE {
                break;
            }
            let postsize = u16::from_be_bytes([buf[2], buf[3]]) as usize;
            let (hdr_size, body) = if postsize == 0xFFFF {
                if buf.len() < CaHeader::SIZE + 8 {
                    break;
                }
                let annex = u32::from_be_bytes([buf[16], buf[17], buf[18], buf[19]]);
                (CaHeader::SIZE + 8, annex as usize)
            } else {
                (CaHeader::SIZE, postsize)
            };
            if buf.len() < hdr_size + body {
                break;
            }
            let frame: Vec<u8> = buf.drain(..hdr_size + body).collect();
            if u16::from_be_bytes([frame[0], frame[1]]) == CA_PROTO_VERSION {
                dropped.fetch_add(1, Ordering::SeqCst);
                continue;
            }
            if to.write_all(&frame).is_err() {
                break 'relay;
            }
        }
    }
    let _ = to.shutdown(Shutdown::Write);
}

/// The waveform, filled with 0, 1, 2, …, served behind a proxy that hides
/// the server's VERSION.
struct Served {
    server: Arc<BlockingCaServer>,
    search_port: u16,
    circuit_port: u16,
    dropped: Arc<AtomicUsize>,
    stop: Arc<AtomicBool>,
    threads: Vec<JoinHandle<()>>,
}

impl Served {
    async fn start() -> Self {
        let (db, _autosave) = IocBuilder::new()
            .db_string(
                &format!(
                    "record(waveform, \"{PV}\") {{ field(FTVL, \"DOUBLE\") field(NELM, \"{NELM}\") }}\n"
                ),
                &HashMap::new(),
            )
            .expect("load db string")
            .build()
            .await
            .expect("iocInit");
        let ramp: Vec<f64> = (0..NELM).map(|i| i as f64).collect();
        db.put_pv(PV, EpicsValue::DoubleArray(ramp.into()))
            .await
            .expect("fill the waveform");

        let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db).expect("bind server"));
        let circuit = SocketAddrV4::new(Ipv4Addr::LOCALHOST, server.tcp_port());
        let server_udp =
            bind_udp_search(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).expect("bind search");
        let search = server_udp.local_addr().unwrap();
        let mut threads = Vec::new();
        let s = server.clone();
        threads.push(thread::spawn(move || {
            s.serve().expect("the accept loop starts")
        }));
        let s = server.clone();
        threads.push(thread::spawn(move || {
            s.serve_udp_search(server_udp)
                .expect("the search responder exits cleanly")
        }));

        let udp = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("bind proxy UDP");
        let tcp = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).expect("bind proxy TCP");
        let search_port = udp.local_addr().unwrap().port();
        let circuit_port = tcp.local_addr().unwrap().port();
        let stop = Arc::new(AtomicBool::new(false));

        // Relay searches, pointing each SEARCH reply's TCP port (its
        // `data_type`) at the proxy so the circuit comes through it. The
        // reply's payload, the server's minor, passes untouched. A datagram
        // from the server's responder is a reply, for the client that sent
        // the last search; any other is a search to forward.
        let halt = stop.clone();
        threads.push(thread::spawn(move || {
            let mut client = None;
            let mut buf = [0u8; 4096];
            loop {
                let got = udp.recv_from(&mut buf);
                if halt.load(Ordering::SeqCst) {
                    return;
                }
                let Ok((n, from)) = got else { continue };
                if from != search {
                    client = Some(from);
                    let _ = udp.send_to(&buf[..n], search);
                    continue;
                }
                let Some(client) = client else { continue };
                let mut off = 0usize;
                while off + CaHeader::SIZE <= n {
                    let cmmd = u16::from_be_bytes([buf[off], buf[off + 1]]);
                    let postsize = u16::from_be_bytes([buf[off + 2], buf[off + 3]]) as usize;
                    if cmmd == CA_PROTO_SEARCH {
                        buf[off + 4..off + 6].copy_from_slice(&circuit_port.to_be_bytes());
                    }
                    off += CaHeader::SIZE + postsize;
                }
                let _ = udp.send_to(&buf[..n], client);
            }
        }));

        let dropped = Arc::new(AtomicUsize::new(0));
        let shared = dropped.clone();
        let halt = stop.clone();
        threads.push(thread::spawn(move || {
            for client in tcp.incoming() {
                if halt.load(Ordering::SeqCst) {
                    return;
                }
                let Ok(client) = client else { continue };
                let Ok(upstream) = TcpStream::connect(circuit) else {
                    continue;
                };
                let (mut cr, cw) = (client.try_clone().unwrap(), client);
                let (sr, mut sw) = (upstream.try_clone().unwrap(), upstream);
                thread::spawn(move || {
                    let _ = std::io::copy(&mut cr, &mut sw);
                    let _ = sw.shutdown(Shutdown::Write);
                });
                let shared = shared.clone();
                thread::spawn(move || relay_without_version(sr, cw, shared));
            }
        }));

        Served {
            server,
            search_port,
            circuit_port,
            dropped,
            stop,
            threads,
        }
    }

    fn stop(self) {
        self.stop.store(true, Ordering::SeqCst);
        // Wake the proxy's accept and its search relay so they see the stop.
        let _ = TcpStream::connect((Ipv4Addr::LOCALHOST, self.circuit_port));
        UdpSocket::bind((Ipv4Addr::LOCALHOST, 0))
            .expect("bind the relay's waker")
            .send_to(&[], (Ipv4Addr::LOCALHOST, self.search_port))
            .expect("wake the search relay");
        self.server.shutdown();
        for t in self.threads {
            t.join().expect("a server or proxy thread panicked");
        }
    }
}

/// With the server's VERSION lost, the channel reports the search reply's
/// minor and reads the whole 32 KiB waveform.
#[epics_macros_rs::epics_test]
async fn a_circuit_whose_version_is_lost_frames_by_the_search_reply_minor() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let served = Served::start().await;
    let search_port = served.search_port;
    // SAFETY: the process reads its environment only through `std::env`.
    unsafe {
        own_process::set_in_own_process("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{search_port}"));
        own_process::set_in_own_process("EPICS_CA_AUTO_ADDR_LIST", "NO");
        own_process::set_in_own_process("EPICS_CA_SERVER_PORT", search_port.to_string());
    }
    let client = CaClient::new().await.expect("CA client");
    let ch = client.create_channel(PV);
    ch.wait_connected(fact_budget::FACT_BUDGET)
        .await
        .expect("the channel connects");
    assert!(
        served.dropped.load(Ordering::SeqCst) >= 1,
        "the server sent no VERSION to drop"
    );

    let minor = ch.host_minor_protocol().await;
    let read = ch.get_with_timeout(fact_budget::FACT_BUDGET).await;

    drop(ch);
    client.shutdown().await;
    served.stop();

    assert_eq!(minor, Some(CA_MINOR_VERSION), "the search reply's minor");
    match read {
        Ok((_, EpicsValue::DoubleArray(values))) => {
            assert_eq!(values.len(), NELM);
            assert_eq!(values[NELM - 1], (NELM - 1) as f64);
        }
        other => panic!("the 32 KiB read failed: {other:?}"),
    }
}
