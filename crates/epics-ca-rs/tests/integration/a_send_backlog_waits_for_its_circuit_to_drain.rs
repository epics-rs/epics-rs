//! A request finding its circuit's send backlog past libca's bound waits for
//! the server to drain it, and fails only on a lost circuit: libca blocks it
//! in `ca_client_context::eliminateExcessiveSendBacklog`
//! (`ca_client_context.cpp:798-820`) until `tcpiiu::flush` sees the queue
//! back under 256 KiB (`tcpiiu.cpp:1710-1744`). A request from a client
//! callback does not wait, as `tcpiiu::flush` does not on libca's callback
//! thread. No request is refused for how many are queued: a client that
//! counted frames refused reads past 4096 queued, which `caget` of 10k PVs
//! printed as "not connected".

#![cfg(feature = "client-core")]

use std::future::Future;
use std::io::{Read, Write};
use std::net::{Ipv4Addr, TcpListener, TcpStream, UdpSocket};
use std::pin::Pin;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::task::{Context, Poll, Waker};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use epics_base_rs::runtime::sync::oneshot;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::client::{CaChannel, CaClient, DbrType};
use epics_ca_rs::protocol::{
    CA_PROTO_ACCESS_RIGHTS, CA_PROTO_CREATE_CHAN, CA_PROTO_ECHO, CA_PROTO_EVENT_ADD,
    CA_PROTO_READ_NOTIFY, CA_PROTO_SEARCH, CA_PROTO_VERSION, CA_PROTO_WRITE, CA_PROTO_WRITE_NOTIFY,
    CaHeader,
};
use epics_ca_rs::{CaResult, DbFieldType};
use epics_libcom_rs::runtime::task::timeout;
use fact_budget::FACT_BUDGET;

const MINOR: u16 = 13;
const ECA_NORMAL: u32 = 1;
const DBR_DOUBLE: u16 = 6;
const ARRAY: &str = "BACKLOG:ARRAY";
const SCALAR: &str = "BACKLOG:SCALAR";
const ELEMENTS: usize = 2000;
const SCALAR_VALUE: f64 = 3.0;
/// One `CA_PROTO_WRITE` of `ARRAY`.
const FRAME: usize = CaHeader::SIZE + 8 * ELEMENTS;
/// C `ca_client_context::flushBlockThreshold`.
const WAIT_ABOVE: usize = 0x58000;

enum Ask {
    /// The bytes the circuit holds unread.
    Unread(oneshot::Sender<usize>),
    /// An update for the subscription.
    Post,
}

/// A server for `ARRAY` (DOUBLE × `ELEMENTS`) and `SCALAR` (DOUBLE, read as
/// `SCALAR_VALUE`), which reads nothing while `answering` is clear, as a
/// stopped IOC does, and counts the writes it reads.
struct Mock {
    search_port: u16,
    circuit_port: u16,
    answering: Arc<AtomicBool>,
    writes: Arc<AtomicUsize>,
    asks: std::sync::mpsc::Sender<Ask>,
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
        let answering = Arc::new(AtomicBool::new(true));
        let writes = Arc::new(AtomicUsize::new(0));
        let (asks, asked) = std::sync::mpsc::channel();
        let asked = Arc::new(Mutex::new(asked));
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
                        let circuit = Circuit {
                            halt: halt.clone(),
                            answering: gate.clone(),
                            writes: counted.clone(),
                            asked: asked.clone(),
                        };
                        circuits.push(thread::spawn(move || circuit.serve(stream)));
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
            answering,
            writes,
            asks,
            stop,
            threads,
        }
    }

    async fn unread(&self) -> usize {
        let (tx, rx) = oneshot::channel();
        self.asks.send(Ask::Unread(tx)).expect("mock running");
        timeout(FACT_BUDGET, rx)
            .await
            .expect("the mock measures inside the budget")
            .expect("the mock answers")
    }

    async fn writes_reach(&self, n: usize) -> usize {
        let deadline = epics_libcom_rs::runtime::task::deadline_from_now(FACT_BUDGET);
        loop {
            let seen = self.writes.load(Ordering::SeqCst);
            if seen >= n || epics_libcom_rs::runtime::task::Instant::now() >= deadline {
                return seen;
            }
            epics_libcom_rs::runtime::task::sleep(Duration::from_millis(20)).await;
        }
    }

    fn stop(self) {
        self.stop.store(true, Ordering::SeqCst);
        for t in self.threads {
            t.join().expect("a mock thread panicked");
        }
    }
}

struct Circuit {
    halt: Arc<AtomicBool>,
    answering: Arc<AtomicBool>,
    writes: Arc<AtomicUsize>,
    asked: Arc<Mutex<std::sync::mpsc::Receiver<Ask>>>,
}

impl Circuit {
    fn serve(self, mut stream: TcpStream) {
        stream
            // not-a-wait: how often the mock re-reads `halt`; expiry only loops.
            .set_read_timeout(Some(Duration::from_millis(50)))
            .unwrap();
        let mut pending = Vec::new();
        let mut chunk = vec![0u8; 1 << 16];
        let mut subscription = None;
        while !self.halt.load(Ordering::SeqCst) {
            if !self.answering.load(Ordering::SeqCst) {
                let ask = self.asked.lock().unwrap().try_recv();
                match ask {
                    Ok(Ask::Unread(tx)) => {
                        let mut all = vec![0u8; 64 << 20];
                        let _ = tx.send(stream.peek(&mut all).unwrap_or(0));
                    }
                    Ok(Ask::Post) => {
                        let subid = subscription.expect("subscribed before the post");
                        if stream.write_all(&update(subid, 2.0)).is_err() {
                            return;
                        }
                    }
                    Err(_) => thread::sleep(Duration::from_millis(20)),
                }
                continue;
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
            let mut off = 0;
            let mut reply = Vec::new();
            while pending.len() - off >= CaHeader::SIZE {
                let req = CaHeader::from_bytes(&pending[off..]).expect("a request header");
                let len = CaHeader::SIZE + req.postsize as usize;
                if pending.len() - off < len {
                    break;
                }
                let body = &pending[off + CaHeader::SIZE..off + len];
                match req.cmmd {
                    CA_PROTO_VERSION => {
                        let mut v = CaHeader::new(CA_PROTO_VERSION);
                        v.count = MINOR;
                        reply.extend_from_slice(&v.to_bytes());
                    }
                    CA_PROTO_CREATE_CHAN => {
                        let name = body.split(|b| *b == 0).next().unwrap_or_default();
                        let (sid, count) = match name {
                            n if n == ARRAY.as_bytes() => (7, ELEMENTS as u32),
                            n if n == SCALAR.as_bytes() => (8, 1),
                            n => panic!("unknown channel {:?}", String::from_utf8_lossy(n)),
                        };
                        let mut rights = CaHeader::new(CA_PROTO_ACCESS_RIGHTS);
                        rights.cid = req.cid;
                        rights.available = 3;
                        reply.extend_from_slice(&rights.to_bytes());
                        let mut created = CaHeader::new(CA_PROTO_CREATE_CHAN);
                        created.data_type = DbFieldType::Double as u16;
                        created.count = count as u16;
                        created.cid = req.cid;
                        created.available = sid;
                        reply.extend_from_slice(&created.to_bytes());
                    }
                    CA_PROTO_EVENT_ADD => {
                        assert_eq!(
                            (req.data_type, req.count),
                            (DBR_DOUBLE, 1),
                            "the test subscribes SCALAR as one DBR_DOUBLE"
                        );
                        subscription = Some(req.available);
                        reply.extend_from_slice(&update(req.available, 1.0));
                    }
                    CA_PROTO_ECHO => {
                        reply.extend_from_slice(&CaHeader::new(CA_PROTO_ECHO).to_bytes())
                    }
                    CA_PROTO_READ_NOTIFY => {
                        assert_eq!(
                            (req.cid, req.data_type, req.count),
                            (8, DBR_DOUBLE, 1),
                            "the test reads SCALAR as one DBR_DOUBLE"
                        );
                        let mut h = CaHeader::new(CA_PROTO_READ_NOTIFY);
                        h.data_type = DBR_DOUBLE;
                        h.count = 1;
                        h.postsize = 8;
                        h.cid = ECA_NORMAL;
                        h.available = req.available;
                        reply.extend_from_slice(&h.to_bytes());
                        reply.extend_from_slice(&SCALAR_VALUE.to_be_bytes());
                    }
                    CA_PROTO_WRITE | CA_PROTO_WRITE_NOTIFY => {
                        self.writes.fetch_add(1, Ordering::SeqCst);
                    }
                    _ => {}
                }
                off += len;
            }
            pending.drain(..off);
            if stream.write_all(&reply).is_err() {
                return;
            }
        }
    }
}

/// A `DBR_DOUBLE` update of `value` for subscription `subid`.
fn update(subid: u32, value: f64) -> Vec<u8> {
    let mut h = CaHeader::new(CA_PROTO_EVENT_ADD);
    h.data_type = DBR_DOUBLE;
    h.count = 1;
    h.postsize = 8;
    h.cid = ECA_NORMAL;
    h.available = subid;
    let mut f = h.to_bytes().to_vec();
    f.extend_from_slice(&value.to_be_bytes());
    f
}

/// A loopback socket buffer's autotuning ceiling, from `tcp_wmem` or
/// `tcp_rmem`.
fn ceiling(path: &str) -> Option<usize> {
    std::fs::read_to_string(path)
        .ok()
        .and_then(|s| s.split_whitespace().nth(2)?.parse::<usize>().ok())
}

/// The most the kernel holds of a loopback stream nobody reads: the
/// sender's and the receiver's socket buffers at their autotuning ceilings.
fn kernel_holds_at_most() -> usize {
    ceiling("/proc/sys/net/ipv4/tcp_wmem").unwrap_or(16 << 20)
        + ceiling("/proc/sys/net/ipv4/tcp_rmem").unwrap_or(16 << 20)
}

/// The most of it the sender's buffer holds. Without `/proc` no ceiling is
/// known, so it is all the kernel holds.
fn sender_holds_at_most() -> usize {
    ceiling("/proc/sys/net/ipv4/tcp_wmem").unwrap_or_else(kernel_holds_at_most)
}

fn array() -> EpicsValue {
    EpicsValue::DoubleArray(vec![1.0; ELEMENTS].into())
}

/// The result of one poll of `fut`, `None` while it waits.
fn poll_once<T>(fut: Pin<&mut (impl Future<Output = T> + ?Sized)>) -> Option<T> {
    match fut.poll(&mut Context::from_waker(Waker::noop())) {
        Poll::Ready(out) => Some(out),
        Poll::Pending => None,
    }
}

type Put<'a> = Pin<Box<dyn Future<Output = CaResult<()>> + 'a>>;

/// Async puts of `value` until one waits for the backlog; how many were
/// queued, and the one waiting.
fn fill<'a>(ch: &'a CaChannel, value: &'a EpicsValue) -> (usize, Put<'a>) {
    for queued in 0..100_000 {
        let mut put: Put<'a> = Box::pin(ch.put_nowait(value));
        match poll_once(put.as_mut()) {
            Some(Ok(())) => {}
            Some(Err(e)) => panic!("put {queued} refused on a live circuit: {e:?}"),
            None => return (queued, put),
        }
    }
    panic!("100000 puts queued and none waited for the backlog");
}

async fn connected(mock: &Mock) -> (CaClient, CaChannel) {
    // SAFETY: nothing reads the environment before `CaClient::new` below.
    unsafe {
        own_process::set_in_own_process(
            "EPICS_CA_ADDR_LIST",
            format!("127.0.0.1:{}", mock.search_port),
        );
        own_process::set_in_own_process("EPICS_CA_SERVER_PORT", mock.circuit_port.to_string());
    }
    let client = CaClient::new().await.expect("CA client");
    let ch = client.create_channel(ARRAY);
    ch.wait_connected(FACT_BUDGET)
        .await
        .expect("ARRAY connects");
    (client, ch)
}

fn rerun() -> bool {
    own_process::rerun_with_env(&[
        ("EPICS_CA_AUTO_ADDR_LIST", Some("NO")),
        // Longer than the test, so the stalled circuit stays connected.
        ("EPICS_CA_CONN_TMO", Some("300")),
        ("EPICS_CA_NAME_SERVERS", None),
    ])
}

#[epics_macros_rs::epics_test]
async fn async_puts_to_a_stopped_server_wait_with_the_backlog_bounded() {
    if rerun() {
        return;
    }
    let mock = Mock::start();
    let (client, ch) = connected(&mock).await;
    mock.answering.store(false, Ordering::SeqCst);
    // The mock reads what is already in flight before it stops.
    let _ = mock.unread().await;

    let value = array();
    let (queued, mut waiting) = fill(&ch, &value);
    // Each queued put found at most WAIT_ABOVE ahead of it in the client;
    // the rest is in the kernel, which holds outside the server's socket
    // only what the sender's buffer does.
    let in_client = (queued * FRAME).saturating_sub(mock.unread().await);
    let bound = WAIT_ABOVE + FRAME + sender_holds_at_most();

    mock.answering.store(true, Ordering::SeqCst);
    let drained = timeout(FACT_BUDGET, waiting.as_mut()).await;
    let written = mock.writes_reach(queued + 1).await;

    drop(waiting);
    drop(ch);
    client.shutdown().await;
    mock.stop();

    assert!(
        in_client <= bound,
        "{queued} puts of {FRAME} bytes left {in_client} bytes outside the server's socket, past {bound}"
    );
    assert!(
        matches!(drained, Ok(Ok(()))),
        "the waiting put once the server reads: {drained:?}"
    );
    assert_eq!(written, queued + 1, "every queued put reaches the server");
}

#[epics_macros_rs::epics_test]
async fn a_put_from_a_callback_does_not_wait_for_the_backlog() {
    if rerun() {
        return;
    }
    let mock = Mock::start();
    let (client, ch) = connected(&mock).await;
    let scalar = client.create_channel(SCALAR);
    scalar
        .wait_connected(FACT_BUDGET)
        .await
        .expect("SCALAR connects");

    type Polled = Option<CaResult<()>>;
    let armed: Arc<Mutex<Option<oneshot::Sender<Polled>>>> = Arc::default();
    let (first_tx, first) = oneshot::channel::<()>();
    let mut first_tx = Some(first_tx);
    let (from_callback, value) = (ch.clone(), array());
    let trigger = armed.clone();
    let _monitor = scalar
        .subscribe_callback_dbr_type(
            epics_ca_rs::protocol::DBE_VALUE,
            DbrType::new(DBR_DOUBLE).unwrap(),
            1,
            move |_| {
                if let Some(tx) = first_tx.take() {
                    let _ = tx.send(());
                }
                if let Some(tx) = trigger.lock().unwrap().take() {
                    let put = std::pin::pin!(from_callback.put_nowait(&value));
                    let _ = tx.send(poll_once(put));
                }
            },
        )
        .await
        .expect("subscribe SCALAR");
    timeout(FACT_BUDGET, first)
        .await
        .expect("the first update inside the budget")
        .expect("the callback runs");

    mock.answering.store(false, Ordering::SeqCst);
    let _ = mock.unread().await;
    // More than the kernel can hold, queued by puts that never wait, leaves
    // the backlog past WAIT_ABOVE whatever the kernel took.
    let value = array();
    let mut queued = 0;
    while queued * FRAME <= WAIT_ABOVE + kernel_holds_at_most() {
        ch.put_no_callback(&value).expect("a put on a live circuit");
        queued += 1;
    }
    let mut waiting: Put<'_> = Box::pin(ch.put_nowait(&value));
    let first_poll = poll_once(waiting.as_mut());
    let waits = first_poll.is_none();

    let (tx, polled) = oneshot::channel();
    *armed.lock().unwrap() = Some(tx);
    mock.asks.send(Ask::Post).expect("mock running");
    let callback_put = timeout(FACT_BUDGET, polled).await;

    mock.answering.store(true, Ordering::SeqCst);
    let drained = match first_poll {
        Some(done) => Ok(done),
        None => timeout(FACT_BUDGET, waiting.as_mut()).await,
    };
    let written = mock.writes_reach(queued + 2).await;

    drop(waiting);
    drop((ch, scalar));
    client.shutdown().await;
    mock.stop();

    assert!(waits, "an async put off the callback thread waits here");
    assert!(
        matches!(callback_put, Ok(Ok(Some(Ok(()))))),
        "polled once on the callback thread, the put is queued: {callback_put:?}"
    );
    assert!(matches!(drained, Ok(Ok(()))), "{drained:?}");
    assert_eq!(written, queued + 2, "every put reaches the server");
}

#[epics_macros_rs::epics_test]
async fn ten_thousand_reads_issued_at_once_are_all_answered() {
    const READS: usize = 10_000;
    if rerun() {
        return;
    }
    let mock = Mock::start();
    let (client, ch) = connected(&mock).await;
    let scalar = client.create_channel(SCALAR);
    scalar
        .wait_connected(FACT_BUDGET)
        .await
        .expect("SCALAR connects");

    type Read<'a> = Pin<Box<dyn Future<Output = CaResult<(DbFieldType, EpicsValue)>> + 'a>>;
    // A read is sent by its first poll; every one is sent before any is
    // awaited, so all of them are queued on the circuit at once. The server
    // may answer one inside that poll.
    let mut ended = Vec::new();
    let mut sent: Vec<(usize, Read<'_>)> = Vec::with_capacity(READS);
    for i in 0..READS {
        let mut read: Read<'_> = Box::pin(scalar.get_with_timeout(FACT_BUDGET));
        match poll_once(read.as_mut()) {
            None => sent.push((i, read)),
            Some(result) => ended.push((i, result)),
        }
    }
    let answers = timeout(
        FACT_BUDGET,
        futures_util::future::join_all(
            sent.into_iter()
                .map(|(i, read)| async move { (i, read.await) }),
        ),
    )
    .await;

    drop((ch, scalar));
    client.shutdown().await;
    mock.stop();

    let answers = answers.expect("every read answered inside the budget");
    let (refused, answered): (Vec<_>, Vec<_>) = ended
        .into_iter()
        .chain(answers)
        .partition(|(_, result)| result.is_err());
    assert!(
        refused.is_empty(),
        "{} of {READS} reads refused, the first {:?}",
        refused.len(),
        refused.first()
    );
    let wrong: Vec<_> = answered
        .iter()
        .filter(|(_, a)| {
            !matches!(a, Ok((DbFieldType::Double, EpicsValue::Double(v))) if *v == SCALAR_VALUE)
        })
        .collect();
    assert!(
        wrong.is_empty(),
        "{} of {READS} reads not answered with the value, the first {:?}",
        wrong.len(),
        wrong.first()
    );
}
