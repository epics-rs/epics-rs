//! Once a circuit is marked unresponsive its channels refuse gets and puts
//! at once, and nothing written in the outage reaches the server when it
//! resumes. libca moves the channels to `cs_unrespCircuit`
//! (`tcpiiu.cpp:899-941`), which `channelNode::isConnected` does not count
//! (`nciu.h:362-368`), so `nciu::read` and `nciu::write` return ECA_DISCONN
//! (`nciu.cpp:279,326,348`).

#![cfg(feature = "client-core")]

use std::io::{Read, Write};
use std::net::{Ipv4Addr, TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use epics_base_rs::types::{DBR_DOUBLE, EpicsValue};
use epics_ca_rs::client::{CaClient, ConnectionEvent, DbrType};
use epics_ca_rs::protocol::{
    CA_PROTO_ACCESS_RIGHTS, CA_PROTO_CREATE_CHAN, CA_PROTO_ECHO, CA_PROTO_EVENT_ADD,
    CA_PROTO_READ_NOTIFY, CA_PROTO_SEARCH, CA_PROTO_VERSION, CA_PROTO_WRITE, CA_PROTO_WRITE_NOTIFY,
    CaHeader, DBE_VALUE, ECA_NORMAL,
};
use epics_ca_rs::{CaError, DbFieldType};

const MINOR: u16 = 13;
const SID: u32 = 7;
const VALUE: f64 = 2.5;

/// A server for one DOUBLE channel with read and write rights, which stops
/// reading its circuit while `answering` is clear, as a stopped IOC does, and
/// keeps the value of every write it reads, in order.
struct Mock {
    answering: Arc<AtomicBool>,
    writes: Arc<Mutex<Vec<f64>>>,
    stop: Arc<AtomicBool>,
    threads: Vec<JoinHandle<()>>,
}

impl Mock {
    fn start([search_port, circuit_port]: [u16; 2]) -> Self {
        let udp = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, search_port)).expect("bind UDP");
        let tcp = TcpListener::bind((Ipv4Addr::LOCALHOST, circuit_port)).expect("bind TCP");
        let stop = Arc::new(AtomicBool::new(false));
        let answering = Arc::new(AtomicBool::new(true));
        let writes = Arc::new(Mutex::new(Vec::new()));
        let mut threads = Vec::new();

        let halt = stop.clone();
        threads.push(thread::spawn(move || {
            // not-a-wait: how often the mock re-reads `halt`; expiry only loops.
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
                        reply.cid = u32::MAX;
                        reply.available = req.available;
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
        let gate = answering.clone();
        let counted = writes.clone();
        threads.push(thread::spawn(move || {
            tcp.set_nonblocking(true).unwrap();
            let mut circuits = Vec::new();
            while !halt.load(Ordering::SeqCst) {
                match tcp.accept() {
                    Ok((stream, _)) => {
                        // macOS and Windows hand it over non-blocking, as the
                        // listener is.
                        stream.set_nonblocking(false).expect("a blocking circuit");
                        let (halt, gate, counted) = (halt.clone(), gate.clone(), counted.clone());
                        circuits.push(thread::spawn(move || serve(stream, &halt, &gate, &counted)));
                    }
                    Err(_) => thread::sleep(Duration::from_millis(20)),
                }
            }
            for c in circuits {
                c.join().expect("a mock circuit panicked");
            }
        }));

        Mock {
            answering,
            writes,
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

fn serve(
    mut stream: TcpStream,
    halt: &AtomicBool,
    answering: &AtomicBool,
    writes: &Mutex<Vec<f64>>,
) {
    stream
        // not-a-wait: how often the mock re-reads `halt`; expiry only loops.
        .set_read_timeout(Some(Duration::from_millis(50)))
        .unwrap();
    let mut pending = Vec::new();
    let mut chunk = [0u8; 4096];
    let mut was_answering = true;
    while !halt.load(Ordering::SeqCst) {
        if !answering.load(Ordering::SeqCst) {
            was_answering = false;
            thread::sleep(Duration::from_millis(20));
            continue;
        }
        if !was_answering {
            // Anything read off a resumed circuit tells the client it lives.
            was_answering = true;
            if stream
                .write_all(&CaHeader::new(CA_PROTO_ECHO).to_bytes())
                .is_err()
            {
                return;
            }
        }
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
        while pending.len() >= CaHeader::SIZE {
            let req = CaHeader::from_bytes(&pending).expect("a request header");
            let len = CaHeader::SIZE + req.postsize as usize;
            if pending.len() < len {
                break;
            }
            let body: Vec<u8> = pending.drain(..len).skip(CaHeader::SIZE).collect();
            let mut reply = Vec::new();
            match req.cmmd {
                CA_PROTO_VERSION => {
                    let mut v = CaHeader::new(CA_PROTO_VERSION);
                    v.count = MINOR;
                    reply.extend_from_slice(&v.to_bytes());
                }
                CA_PROTO_CREATE_CHAN => {
                    let mut rights = CaHeader::new(CA_PROTO_ACCESS_RIGHTS);
                    rights.cid = req.cid;
                    rights.available = 3;
                    reply.extend_from_slice(&rights.to_bytes());
                    let mut created = CaHeader::new(CA_PROTO_CREATE_CHAN);
                    created.data_type = DbFieldType::Double as u16;
                    created.count = 1;
                    created.cid = req.cid;
                    created.available = SID;
                    reply.extend_from_slice(&created.to_bytes());
                }
                CA_PROTO_ECHO => reply.extend_from_slice(&CaHeader::new(CA_PROTO_ECHO).to_bytes()),
                CA_PROTO_WRITE | CA_PROTO_WRITE_NOTIFY => {
                    let value = body[..8].try_into().expect("a DOUBLE");
                    writes.lock().unwrap().push(f64::from_be_bytes(value));
                }
                // rsrv zero-pads the record's one element to the count asked
                // (`camessage.c:515-520`).
                CA_PROTO_EVENT_ADD | CA_PROTO_READ_NOTIFY => {
                    let mut update = req;
                    update.cid = ECA_NORMAL;
                    let mut body = VALUE.to_be_bytes().to_vec();
                    body.resize(8 * usize::from(req.count.max(1)), 0);
                    update.postsize = body.len() as u16;
                    reply.extend_from_slice(&update.to_bytes());
                    reply.extend_from_slice(&body);
                }
                _ => {}
            }
            if stream.write_all(&reply).is_err() {
                return;
            }
        }
    }
}

fn ports() -> Option<[u16; 2]> {
    named_port::rerun_holding_ports(
        [named_port::HeldPort::udp, named_port::HeldPort::tcp],
        |[search, circuit]| {
            vec![
                ("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{search}")),
                ("EPICS_CA_SERVER_PORT", circuit.to_string()),
                // The echo goes out after CONN_TMO of silence and times out 5 s later.
                ("EPICS_CA_CONN_TMO", "1".into()),
            ]
        },
    )
}

/// A subscription's count is a cap, so the re-read a recovery sends for it
/// asks for no more elements than the PV has, as its EVENT_ADD did.
#[epics_macros_rs::epics_test]
async fn a_recovery_re_read_delivers_no_more_elements_than_the_pv_has() {
    let Some(ports) = ports() else {
        return;
    };
    let mock = Mock::start(ports);
    let client = CaClient::new().await.expect("CA client");
    let ch = client.create_channel("UNRESP:PV");
    ch.wait_connected(fact_budget::FACT_BUDGET)
        .await
        .expect("connected");
    let double = DbrType::new(DBR_DOUBLE).expect("DBR_DOUBLE");
    let mut monitor = ch
        .subscribe_with_mask_dbr_type(DBE_VALUE, double, 20)
        .await
        .expect("a subscription");
    let mut next = async || {
        epics_libcom_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, monitor.recv())
            .await
            .expect("an update inside the budget")
            .expect("the subscription is live")
            .map(|update| update.value)
    };
    let first = next().await;
    mock.answering.store(false, Ordering::SeqCst);
    let stalled = next().await;
    mock.answering.store(true, Ordering::SeqCst);
    let reread = next().await;

    drop(monitor);
    drop(ch);
    client.shutdown().await;
    mock.stop();

    assert_eq!(first.ok(), Some(EpicsValue::Double(VALUE)));
    assert!(matches!(stalled, Err(CaError::Disconnected)), "{stalled:?}");
    assert_eq!(reread.ok(), Some(EpicsValue::Double(VALUE)));
}

#[epics_macros_rs::epics_test]
async fn an_unresponsive_circuit_refuses_gets_and_puts() {
    let Some(ports) = ports() else {
        return;
    };
    let mock = Mock::start(ports);
    let client = CaClient::new().await.expect("CA client");
    let (ch, mut rx) = client.create_channel_with_events("UNRESP:PV", 0);
    let mut next = async || {
        epics_libcom_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, rx.recv())
            .await
            .expect("a connection event inside the budget")
            .expect("receiver open, not lagged")
    };
    let granted = ConnectionEvent::AccessRightsChanged {
        read: true,
        write: true,
    };
    assert_eq!(next().await, granted);
    assert_eq!(next().await, ConnectionEvent::Connected);

    mock.answering.store(false, Ordering::SeqCst);
    assert_eq!(next().await, ConnectionEvent::Disconnected);
    assert_eq!(
        next().await,
        ConnectionEvent::AccessRightsChanged {
            read: false,
            write: false
        }
    );

    let rights = ch
        .info()
        .await
        .map(|i| (i.access_rights.read, i.access_rights.write));
    let native = ch.native_field_type();
    let bound = Duration::from_secs(5);
    let started = Instant::now();
    let put = ch.put_no_callback(&EpicsValue::Double(42.0));
    let put_callback = ch.put_with_timeout(&EpicsValue::Double(43.0), bound).await;
    let get = ch.get_with_timeout(bound).await.map(|_| ());
    let refused_in = started.elapsed();
    let written = mock.writes.lock().unwrap().clone();

    mock.answering.store(true, Ordering::SeqCst);
    assert_eq!(
        next().await,
        granted,
        "recovery restores the granted rights"
    );
    assert_eq!(next().await, ConnectionEvent::Connected);
    // Once the resumed server has read a put sent now, it has read anything
    // the outage queued ahead of it.
    ch.put_no_callback(&EpicsValue::Double(44.0))
        .expect("a put on the resumed circuit");
    let deadline = epics_libcom_rs::runtime::task::deadline_from_now(fact_budget::FACT_BUDGET);
    while !mock.writes.lock().unwrap().contains(&44.0)
        && epics_libcom_rs::runtime::task::Instant::now() < deadline
    {
        epics_libcom_rs::runtime::task::sleep(Duration::from_millis(20)).await;
    }
    let written_by_recovery = mock.writes.lock().unwrap().clone();

    drop(ch);
    client.shutdown().await;
    mock.stop();

    assert!(
        matches!(put, Err(CaError::Disconnected)),
        "put_no_callback: {put:?}"
    );
    assert!(
        matches!(put_callback, Err(CaError::Disconnected)),
        "put_with_timeout: {put_callback:?}"
    );
    assert!(
        matches!(get, Err(CaError::Disconnected)),
        "get_with_timeout: {get:?}"
    );
    assert!(
        refused_in < bound,
        "refused at once, not at a timeout: {refused_in:?}"
    );
    assert_eq!(
        (written, written_by_recovery),
        (vec![], vec![44.0]),
        "the server read, by the outage's end and by the put after it"
    );
    assert_eq!(
        rights.expect("an unresponsive channel stays installed"),
        (false, false),
        "the stored rights say what the down edge's event said"
    );
    assert_eq!(native.ok(), Some(DbFieldType::Double));
}
