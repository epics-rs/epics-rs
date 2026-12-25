//! A CA link whose circuit cannot carry its subscription reads LINK/INVALID
//! and is subscribed by the next connect that can: an array past 16 KiB on a
//! server below CA 4.9 (`tcpiiu.cpp:1572-1585`).

#![cfg(feature = "client-core")]

use std::collections::HashMap;
use std::io::{Read, Write};
use std::net::{Ipv4Addr, Shutdown, TcpListener, TcpStream, UdpSocket};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use epics_base_rs::runtime::task::{Reactor, sleep};
use epics_base_rs::runtime::time::deadline_from_now;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_ca_rs::calink::install_calink_resolver;
use epics_ca_rs::protocol::{
    CA_PROTO_ACCESS_RIGHTS, CA_PROTO_CREATE_CHAN, CA_PROTO_EVENT_ADD, CA_PROTO_SEARCH,
    CA_PROTO_VERSION, CaHeader, ECA_NORMAL,
};

const DBR_DOUBLE: u16 = 6;
const LINKS: [&str; 2] = ["CP", "CA"];

/// A server the links' channels meet in turn.
struct Connect {
    minor: u16,
    count: u32,
    /// Its circuit carries an EVENT_ADD of `count` doubles.
    carries: bool,
}

const CONNECTS: [Connect; 5] = [
    connect(8, 20_000, false),
    connect(8, 20_000, false),
    connect(13, 20_000, true),
    connect(8, 20_000, false),
    connect(8, 2, true),
];

const fn connect(minor: u16, count: u32, carries: bool) -> Connect {
    Connect {
        minor,
        count,
        carries,
    }
}

fn value(connect: usize) -> f64 {
    connect as f64 + 1.0
}

/// The circuit of each connect so far, and the EVENT_ADDs read there.
type Circuits = Arc<Mutex<Vec<(TcpStream, usize)>>>;

fn answer_searches(udp: UdpSocket, port: u16) {
    let mut buf = [0u8; 4096];
    while let Ok((n, client)) = udp.recv_from(&mut buf) {
        let mut reply = buf[..CaHeader::SIZE].to_vec();
        let mut rest = &buf[..n];
        while let Ok(request) = CaHeader::from_bytes(rest) {
            rest = &rest[CaHeader::SIZE + usize::from(request.postsize)..];
            if request.cmmd == CA_PROTO_SEARCH {
                let mut found = CaHeader::new(CA_PROTO_SEARCH);
                found.postsize = 8;
                found.data_type = port;
                found.cid = u32::MAX;
                found.available = request.available;
                reply.extend_from_slice(&found.to_bytes());
                reply.extend_from_slice(&[0, 13, 0, 0, 0, 0, 0, 0]);
            }
        }
        let _ = udp.send_to(&reply, client);
    }
}

fn serve(tcp: TcpListener, circuits: Circuits) {
    for (at, connect) in CONNECTS.iter().enumerate() {
        let (mut circuit, _) = tcp.accept().unwrap();
        let shared = circuit.try_clone().unwrap();
        circuits.lock().unwrap().push((shared, 0));
        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = connect.minor;
        circuit.write_all(&version.to_bytes()).unwrap();
        let mut head = [0u8; CaHeader::SIZE];
        while circuit.read_exact(&mut head).is_ok() {
            let request = CaHeader::from_bytes(&head).unwrap();
            let mut body = vec![0u8; request.postsize.into()];
            circuit.read_exact(&mut body).unwrap();
            let reply = match request.cmmd {
                CA_PROTO_CREATE_CHAN => created(&request, connect.count),
                CA_PROTO_EVENT_ADD => {
                    circuits.lock().unwrap()[at].1 += 1;
                    event(&request, value(at))
                }
                _ => continue,
            };
            if circuit.write_all(&reply).is_err() {
                break;
            }
        }
    }
}

fn created(request: &CaHeader, count: u32) -> Vec<u8> {
    let mut rights = CaHeader::new(CA_PROTO_ACCESS_RIGHTS);
    rights.cid = request.cid;
    rights.available = 3;
    let mut created = CaHeader::new(CA_PROTO_CREATE_CHAN);
    created.data_type = DBR_DOUBLE;
    created.count = count as u16;
    created.cid = request.cid;
    created.available = request.cid;
    [rights.to_bytes(), created.to_bytes()].concat()
}

/// `value` in every element asked for, of DBR_TIME_DOUBLE.
fn event(request: &CaHeader, value: f64) -> Vec<u8> {
    let count = request.count.max(1);
    let mut body = vec![0u8; 16];
    for _ in 0..count {
        body.extend_from_slice(&value.to_be_bytes());
    }
    let mut head = *request;
    head.postsize = body.len() as u16;
    head.count = count;
    head.cid = ECA_NORMAL;
    [&head.to_bytes()[..], &body].concat()
}

/// Counts the requests the client says it could not send.
struct Refusals(Arc<AtomicUsize>);

impl tracing::Subscriber for Refusals {
    fn enabled(&self, of: &tracing::Metadata<'_>) -> bool {
        *of.level() == tracing::Level::ERROR
    }
    fn event(&self, event: &tracing::Event<'_>) {
        struct Message<'a>(&'a AtomicUsize);
        impl tracing::field::Visit for Message<'_> {
            fn record_debug(&mut self, _: &tracing::field::Field, value: &dyn std::fmt::Debug) {
                if format!("{value:?}").contains("failed to send subscription request") {
                    self.0.fetch_add(1, Ordering::SeqCst);
                }
            }
        }
        event.record(&mut Message(&self.0));
    }
    fn new_span(&self, _: &tracing::span::Attributes<'_>) -> tracing::span::Id {
        tracing::span::Id::from_u64(1)
    }
    fn record(&self, _: &tracing::span::Id, _: &tracing::span::Record<'_>) {}
    fn record_follows_from(&self, _: &tracing::span::Id, _: &tracing::span::Id) {}
    fn enter(&self, _: &tracing::span::Id) {}
    fn exit(&self, _: &tracing::span::Id) {}
}

/// `VAL`, `STAT` and `SEVR` of each link's record, processed now.
async fn read(db: &PvDatabase) -> [(f64, f64, f64); 2] {
    let mut read = [(0.0, 0.0, 0.0); 2];
    for (record, read) in LINKS.iter().zip(&mut read) {
        let _ = db.process_record(record).await;
        let field = |name| db.get_pv(format!("{record}.{name}")).unwrap().to_f64();
        *read = (
            field("VAL").unwrap(),
            field("STAT").unwrap(),
            field("SEVR").unwrap(),
        );
    }
    read
}

async fn asked_again_at_each_connect() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let refused = Arc::new(AtomicUsize::new(0));
    tracing::subscriber::set_global_default(Refusals(refused.clone())).unwrap();
    let udp = UdpSocket::bind((Ipv4Addr::LOCALHOST, port)).unwrap();
    let tcp = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    let circuit_port = tcp.local_addr().unwrap().port();
    let circuits = Circuits::default();
    let serving = circuits.clone();
    std::thread::spawn(move || answer_searches(udp, circuit_port));
    std::thread::spawn(move || serve(tcp, serving));

    let (db, _) = IocBuilder::new()
        .db_string(
            r#"record(ai, "CP") { field(INP, "BIG:CP CP") }
               record(ai, "CA") { field(INP, "BIG:CA CA") }"#,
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
    db.process_cp_links_on_connect().await;

    let mut refusals = 0;
    for (at, connect) in CONNECTS.iter().enumerate() {
        let good = [(value(at), 0.0, 0.0); 2];
        refusals += if connect.carries { 0 } else { LINKS.len() };
        let deadline = deadline_from_now(fact_budget::FACT_BUDGET);
        loop {
            let read = read(&db).await;
            if circuits.lock().unwrap().len() > at
                && refused.load(Ordering::SeqCst) >= refusals
                && (read == good || !connect.carries)
            {
                break;
            }
            assert!(
                std::time::Instant::now() < deadline,
                "connect {at}: {read:?}, refused {refused:?} of {refusals}"
            );
            // not-a-wait: pacing of the reads that see the connect applied.
            sleep(Duration::from_millis(5)).await;
        }
        if !connect.carries {
            for (_, stat, sevr) in read(&db).await {
                assert_eq!((stat, sevr), (14.0, 3.0), "connect {at}: LINK, INVALID");
            }
        }
        let (circuit, asked) = {
            let circuits = circuits.lock().unwrap();
            (circuits[at].0.try_clone().unwrap(), circuits[at].1)
        };
        assert_eq!(asked, if connect.carries { LINKS.len() } else { 0 });
        assert_eq!(refused.load(Ordering::SeqCst), refusals, "connect {at}");
        circuit.shutdown(Shutdown::Both).unwrap();
    }
}

#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread")]
async fn a_ca_link_is_asked_again_at_each_connect() {
    asked_again_at_each_connect().await;
}

#[cfg(not(tokio_backend))]
#[epics_macros_rs::epics_test]
async fn a_ca_link_is_asked_again_at_each_connect() {
    asked_again_at_each_connect().await;
}
