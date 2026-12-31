//! A request finding its circuit's send backlog past libca's bound waits for
//! the server to drain it, and fails only on a lost circuit: libca blocks it
//! in `ca_client_context::eliminateExcessiveSendBacklog`
//! (`ca_client_context.cpp:798-820`) until `tcpiiu::flush` sees the queue
//! back under 256 KiB (`tcpiiu.cpp:1710-1744`). A request from a client
//! callback does not wait, as `tcpiiu::flush` does not on libca's callback
//! thread, and is refused `ECA_ALLOCMEM` only past the circuit's cap, twice
//! the sum of `WAIT_ABOVE` and its largest frame, at least
//! `EPICS_CA_MAX_ARRAY_BYTES`. No request that waits is refused for how many
//! are queued. A caller's timeout bounds the wait too: a request still
//! waiting when it runs out fails with `Timeout`, unsent. A client shut down
//! or dropped still sends the backlog, and refuses what waits behind it.

#![cfg(feature = "client-core")]

use std::collections::HashMap;
use std::ffi::OsString;
use std::future::Future;
use std::io::{Read, Write};
use std::net::{Ipv4Addr, TcpListener, TcpStream};
use std::pin::Pin;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, RwLock};
use std::task::{Context, Poll, Waker};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use epics_base_rs::runtime::sync::oneshot;
use epics_base_rs::server::snapshot::DbrClass;
use epics_base_rs::types::EpicsValue;
#[cfg(all(target_os = "linux", feature = "experimental-rust-tls"))]
use epics_ca_rs::client::CaClientConfig;
use epics_ca_rs::client::{CaChannel, CaClient, DbrType};
use epics_ca_rs::protocol::{
    CA_PROTO_ACCESS_RIGHTS, CA_PROTO_CREATE_CHAN, CA_PROTO_ECHO, CA_PROTO_EVENT_ADD,
    CA_PROTO_READ_NOTIFY, CA_PROTO_SEARCH, CA_PROTO_VERSION, CA_PROTO_WRITE, CA_PROTO_WRITE_NOTIFY,
    CaHeader,
};
use epics_ca_rs::{CaError, CaResult, DbFieldType};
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
const HEALTHY: u8 = 99;
/// What [`Mock::holding_little`] and [`hold_little`] ask for each socket
/// buffer. Linux doubles it, and the two still hold less than a `FRAME`.
#[cfg(target_os = "linux")]
const LITTLE: usize = FRAME / 8;

enum Ask {
    /// The bytes the circuit holds unread.
    Unread(oneshot::Sender<usize>),
    /// An update for the subscription, answered once it is sent. A circuit
    /// that cannot send it is dropped, as RSRV drops it, unread requests and
    /// all.
    Post(oneshot::Sender<()>),
}

/// A server for `ARRAY` (DOUBLE × `ELEMENTS`) and `SCALAR` (DOUBLE, read as
/// `SCALAR_VALUE`), which reads nothing while `answering` is clear, as a
/// stopped IOC does, and counts the writes and reads it reads. A circuit of
/// priority `HEALTHY` reads on, and has its writes counted apart and its end
/// noted.
struct Mock {
    answering: Arc<AtomicBool>,
    /// Held by a circuit through each read. It does not hold `answering`
    /// itself: a circuit takes it again at once, and could keep a writer out
    /// for good.
    reading: Arc<RwLock<()>>,
    writes: Arc<AtomicUsize>,
    healthy_writes: Arc<AtomicUsize>,
    healthy_end: Arc<Mutex<Option<Duration>>>,
    reads: Arc<AtomicUsize>,
    asks: std::sync::mpsc::Sender<Ask>,
    circuit_port: u16,
    stop: Arc<AtomicBool>,
    threads: Vec<JoinHandle<()>>,
}

impl Mock {
    fn start(ports: [u16; 2]) -> Self {
        Self::start_with(ports, |_| (), Circuit::serve)
    }

    /// One whose circuits outlast `EPICS_CA_CONN_TMO` with nothing read: they
    /// send on, as those of an IOC with only its receive threads held up do.
    fn holding_little(ports: [u16; 2]) -> Self {
        let set_up = |_tcp: &TcpListener| {
            #[cfg(target_os = "linux")]
            socket2::SockRef::from(_tcp)
                .set_recv_buffer_size(LITTLE)
                .expect("set SO_RCVBUF");
        };
        Self::start_with(ports, set_up, |mut circuit, socket| {
            circuit.sends_on = true;
            circuit.serve(socket);
        })
    }

    fn start_with(
        [search_port, circuit_port]: [u16; 2],
        set_up: impl FnOnce(&TcpListener),
        serve: impl Fn(Circuit, TcpStream) + Clone + Send + 'static,
    ) -> Self {
        let udp = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, search_port)).expect("bind UDP");
        let tcp = TcpListener::bind((Ipv4Addr::LOCALHOST, circuit_port)).expect("bind TCP");
        set_up(&tcp);
        let stop = Arc::new(AtomicBool::new(false));
        let answering = Arc::new(AtomicBool::new(true));
        let reading = Arc::new(RwLock::new(()));
        let writes = Arc::new(AtomicUsize::new(0));
        let healthy_writes = Arc::new(AtomicUsize::new(0));
        let healthy_end = Arc::new(Mutex::new(None));
        let reads = Arc::new(AtomicUsize::new(0));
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
        let read_under = reading.clone();
        let counted = writes.clone();
        let healthy_counted = healthy_writes.clone();
        let end_noted = healthy_end.clone();
        let read_counted = reads.clone();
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
                            reading: read_under.clone(),
                            writes: counted.clone(),
                            healthy_writes: healthy_counted.clone(),
                            healthy_end: end_noted.clone(),
                            reads: read_counted.clone(),
                            asked: asked.clone(),
                            sends_on: false,
                        };
                        let serve = serve.clone();
                        circuits.push(thread::spawn(move || serve(circuit, stream)));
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
            reading,
            writes,
            healthy_writes,
            healthy_end,
            reads,
            asks,
            circuit_port,
            stop,
            threads,
        }
    }

    /// Clears or sets `answering`; once it is cleared, no circuit it stops
    /// still reads.
    fn answer(&self, on: bool) {
        self.answering.store(on, Ordering::SeqCst);
        if !on {
            drop(self.reading.write().unwrap());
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
        Self::reaches(&self.writes, n).await
    }

    async fn reaches(count: &AtomicUsize, n: usize) -> usize {
        let deadline = epics_libcom_rs::runtime::task::deadline_from_now(FACT_BUDGET);
        loop {
            let seen = count.load(Ordering::SeqCst);
            if seen >= n || epics_libcom_rs::runtime::task::Instant::now() >= deadline {
                return seen;
            }
            epics_libcom_rs::runtime::task::sleep(Duration::from_millis(20)).await;
        }
    }

    /// The writes of the healthy circuit and the longest its server stood
    /// between two passes, once it has ended.
    async fn healthy_ended(&self) -> (usize, Duration) {
        timeout(FACT_BUDGET, async {
            loop {
                if let Some(held_up) = *self.healthy_end.lock().unwrap() {
                    return (self.healthy_writes.load(Ordering::SeqCst), held_up);
                }
                epics_libcom_rs::runtime::task::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("the healthy circuit ends inside the budget")
    }

    fn stop(self) {
        self.stop.store(true, Ordering::SeqCst);
        for t in self.threads {
            t.join().expect("a mock thread panicked");
        }
    }
}

fn polled(socket: &TcpStream) -> impl Read + Write {
    // not-a-wait: how often the mock re-reads `halt`; expiry only loops.
    fact_budget::with_read_timeout(socket, Duration::from_millis(50))
}

struct Circuit {
    halt: Arc<AtomicBool>,
    answering: Arc<AtomicBool>,
    reading: Arc<RwLock<()>>,
    writes: Arc<AtomicUsize>,
    healthy_writes: Arc<AtomicUsize>,
    healthy_end: Arc<Mutex<Option<Duration>>>,
    reads: Arc<AtomicUsize>,
    asked: Arc<Mutex<std::sync::mpsc::Receiver<Ask>>>,
    /// Sends an echo, which answers a probe, on each pass that reads nothing.
    sends_on: bool,
}

impl Circuit {
    fn serve(self, socket: TcpStream) {
        self.serve_over(&socket, polled(&socket));
    }

    /// The circuit read and written through `stream`, which runs on
    /// [`polled`] `socket`.
    fn serve_over(self, socket: &TcpStream, stream: impl Read + Write) {
        let mut held_up = Duration::ZERO;
        if self.serve_to_its_end(socket, stream, &mut held_up) {
            *self.healthy_end.lock().unwrap() = Some(held_up);
        }
    }

    /// Whether the circuit that ended was the healthy one.
    fn serve_to_its_end(
        &self,
        socket: &TcpStream,
        mut stream: impl Read + Write,
        held_up: &mut Duration,
    ) -> bool {
        let mut passed = std::time::Instant::now();
        let mut pending = Vec::new();
        let mut chunk = vec![0u8; 1 << 16];
        let mut subscription = None;
        let mut healthy = false;
        while !self.halt.load(Ordering::SeqCst) {
            *held_up = passed.elapsed().max(*held_up);
            passed = std::time::Instant::now();
            let reading = (!healthy).then(|| self.reading.read().unwrap());
            if !healthy && !self.answering.load(Ordering::SeqCst) {
                drop(reading);
                let echo = CaHeader::new(CA_PROTO_ECHO).to_bytes();
                if self.sends_on && stream.write_all(&echo).is_err() {
                    return healthy;
                }
                let ask = self.asked.lock().unwrap().try_recv();
                match ask {
                    Ok(Ask::Unread(tx)) => {
                        let mut all = vec![0u8; 64 << 20];
                        socket.set_nonblocking(true).unwrap();
                        let unread = socket.peek(&mut all).unwrap_or(0);
                        socket.set_nonblocking(false).unwrap();
                        let _ = tx.send(unread);
                    }
                    Ok(Ask::Post(tx)) => {
                        let subid = subscription.expect("subscribed before the post");
                        if stream.write_all(&update(subid, 2.0)).is_err() {
                            return healthy;
                        }
                        let _ = tx.send(());
                    }
                    Err(_) => thread::sleep(Duration::from_millis(20)),
                }
                continue;
            }
            match stream.read(&mut chunk) {
                Ok(0) => return healthy,
                Ok(n) => pending.extend_from_slice(&chunk[..n]),
                Err(e)
                    if matches!(
                        e.kind(),
                        std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                    ) =>
                {
                    continue;
                }
                Err(_) => return healthy,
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
                        healthy = req.data_type == u16::from(HEALTHY);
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
                        self.reads.fetch_add(1, Ordering::SeqCst);
                        let mut h = CaHeader::new(CA_PROTO_READ_NOTIFY);
                        h.data_type = DBR_DOUBLE;
                        h.count = 1;
                        h.postsize = 8;
                        h.cid = ECA_NORMAL;
                        h.available = req.available;
                        reply.extend_from_slice(&h.to_bytes());
                        reply.extend_from_slice(&SCALAR_VALUE.to_be_bytes());
                    }
                    CA_PROTO_WRITE => {
                        let count = if healthy {
                            &self.healthy_writes
                        } else {
                            &self.writes
                        };
                        count.fetch_add(1, Ordering::SeqCst);
                    }
                    CA_PROTO_WRITE_NOTIFY => {
                        self.writes.fetch_add(1, Ordering::SeqCst);
                        let mut done = CaHeader::new(CA_PROTO_WRITE_NOTIFY);
                        done.data_type = req.data_type;
                        done.count = req.count;
                        done.cid = ECA_NORMAL;
                        done.available = req.available;
                        reply.extend_from_slice(&done.to_bytes());
                    }
                    _ => {}
                }
                off += len;
            }
            pending.drain(..off);
            if stream.write_all(&reply).is_err() {
                return healthy;
            }
        }
        healthy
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

/// What `job` returns, run as a client callback of `ch`'s client: the
/// completion of a get refused before it is sent runs on the callback thread,
/// be it for the count or for a circuit that has timed out.
async fn as_a_callback<T: Send + 'static>(
    ch: &CaChannel,
    job: impl FnOnce() -> T + Send + 'static,
) -> T {
    let (tx, ran) = oneshot::channel();
    ch.get_ordered(DBR_DOUBLE, ELEMENTS as u32 + 1, move |refused| {
        assert!(
            matches!(refused, Err(CaError::BadCount | CaError::Disconnected)),
            "{refused:?}"
        );
        let _ = tx.send(job());
    })
    .await;
    timeout(FACT_BUDGET, ran)
        .await
        .expect("the callback runs inside the budget")
        .expect("the callback ran")
}

/// Puts from a client callback, which never wait, of more than the kernel
/// can hold, so the backlog stays past `WAIT_ABOVE` whatever the kernel
/// took; how many were queued. [`rerun`] puts the cap past them.
async fn overfill(ch: &CaChannel, value: &EpicsValue) -> usize {
    overfill_past(kernel_holds_at_most(), ch, value).await
}

/// [`overfill`] where at most `held` leaves the client's queue. A circuit
/// whose send waits `EPICS_CA_CONN_TMO` refuses puts until its server's next
/// echo. The retry stays in the one callback: past `WAIT_ABOVE` another
/// `get_ordered` would wait for a backlog that never drains.
async fn overfill_past(held: usize, ch: &CaChannel, value: &EpicsValue) -> usize {
    let (to, value) = (ch.clone(), value.clone());
    as_a_callback(ch, move || {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
        let mut queued = 0;
        while queued * FRAME <= WAIT_ABOVE + held {
            match to.put_no_callback(&value) {
                Err(CaError::Disconnected) if std::time::Instant::now() < deadline => {
                    thread::sleep(Duration::from_millis(1));
                }
                put => {
                    put.expect("a put on a live circuit");
                    queued += 1;
                }
            }
        }
        queued
    })
    .await
}

/// The most that leaves the client's queue for a [`Mock::holding_little`]
/// circuit after [`hold_little`]: less than a put for the kernel, and two for
/// the thread backend's writer pump and its channel.
fn little_held() -> usize {
    if cfg!(target_os = "linux") {
        3 * FRAME
    } else {
        kernel_holds_at_most()
    }
}

/// Leaves the client's circuits to `port` a send buffer of `LITTLE`.
fn hold_little(_port: u16) {
    #[cfg(target_os = "linux")]
    for_each_circuit(_port, |sock| {
        sock.set_send_buffer_size(LITTLE).expect("set SO_SNDBUF");
    });
}

/// Hands `f` each socket of this process connected to `port`. It asks the
/// process's own descriptors: `/proc/net/tcp` lists the whole machine's
/// sockets, and takes long to read with many of them.
#[cfg(target_os = "linux")]
fn for_each_circuit(port: u16, mut f: impl FnMut(&socket2::Socket)) {
    use std::os::fd::{BorrowedFd, RawFd};

    let mut seen = std::collections::HashSet::new();
    for entry in std::fs::read_dir("/proc/self/fd").expect("list our descriptors") {
        let path = entry.expect("a descriptor").path();
        // Two descriptors of one socket name the same inode.
        let Ok(inode) = std::fs::read_link(&path) else {
            continue;
        };
        let fd = path
            .file_name()
            .and_then(|n| n.to_str()?.parse::<RawFd>().ok());
        let Some(fd) = fd.filter(|_| seen.insert(inode)) else {
            continue;
        };
        // SAFETY: used within this pass, and one closed by now says EBADF.
        let borrowed = unsafe { BorrowedFd::borrow_raw(fd) };
        let sock = socket2::SockRef::from(&borrowed);
        let peer = sock.peer_addr().ok().and_then(|a| a.as_socket());
        if peer.is_some_and(|a| a.port() == port) {
            f(&sock);
        }
    }
}

async fn connected() -> (CaClient, CaChannel) {
    connected_with(CaClient::new().await.expect("CA client")).await
}

async fn connected_with(client: CaClient) -> (CaClient, CaChannel) {
    let ch = client.create_channel(ARRAY);
    ch.wait_connected(FACT_BUDGET)
        .await
        .expect("ARRAY connects");
    (client, ch)
}

/// The child's search and circuit ports, `None` in the parent, which held
/// them for it.
#[must_use = "the test returns on None: its body already ran in the child"]
fn rerun() -> Option<[u16; 2]> {
    // Longer than the test, so the stalled circuit stays connected.
    rerun_with_conn_tmo("300")
}

#[must_use = "the test returns on None: its body already ran in the child"]
fn rerun_with_conn_tmo(conn_tmo: &'static str) -> Option<[u16; 2]> {
    named_port::rerun_holding_ports(
        [named_port::HeldPort::udp, named_port::HeldPort::tcp],
        |[search, circuit]| {
            vec![
                ("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{search}")),
                ("EPICS_CA_SERVER_PORT", circuit.to_string()),
                ("EPICS_CA_CONN_TMO", conn_tmo.into()),
                (
                    "EPICS_CA_MAX_ARRAY_BYTES",
                    kernel_holds_at_most().to_string(),
                ),
            ]
        },
    )
}

#[epics_macros_rs::epics_test]
async fn async_puts_to_a_stopped_server_wait_with_the_backlog_bounded() {
    let Some(ports) = rerun() else {
        return;
    };
    let mock = Mock::start(ports);
    let (client, ch) = connected().await;
    mock.answer(false);
    // The mock reads what is already in flight before it stops.
    let _ = mock.unread().await;

    let value = array();
    let (queued, mut waiting) = fill(&ch, &value);
    // Each queued put found at most WAIT_ABOVE ahead of it in the client;
    // the rest is in the kernel, which holds outside the server's socket
    // only what the sender's buffer does.
    let in_client = (queued * FRAME).saturating_sub(mock.unread().await);
    let bound = WAIT_ABOVE + FRAME + sender_holds_at_most();

    mock.answer(true);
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
async fn a_shutdown_sends_every_queued_put_and_refuses_the_waiting_one() {
    let Some(ports) = rerun() else {
        return;
    };
    let mock = Mock::start(ports);
    let (client, ch) = connected().await;
    mock.answer(false);
    let _ = mock.unread().await;

    let value = array();
    let queued = overfill(&ch, &value).await;
    let mut waiting: Put<'_> = Box::pin(ch.put_nowait(&value));
    let waits = poll_once(waiting.as_mut()).is_none();
    let mut shutdown = Box::pin(client.shutdown());
    let early = poll_once(shutdown.as_mut());
    let refused = timeout(FACT_BUDGET, waiting).await;
    let later = ch.put_nowait(&value).await;

    mock.answer(true);
    let ended = timeout(FACT_BUDGET, shutdown).await;
    drop(client);
    let written = mock.writes_reach(queued).await;
    mock.stop();

    assert!(waits, "the put waits while the backlog is past its bound");
    assert!(early.is_none(), "returned with the puts still queued");
    assert!(
        matches!(refused, Ok(Err(CaError::Disconnected))),
        "the put waiting at the shutdown: {refused:?}"
    );
    assert!(
        matches!(later, Err(CaError::Disconnected)),
        "a put after the shutdown: {later:?}"
    );
    assert!(ended.is_ok(), "still shutting down with the backlog sent");
    assert_eq!(written, queued, "every queued put reaches the server");
}

/// Whether a socket connected to `port` is in one of `states`, as
/// `/proc/net/tcp` writes them: ESTABLISHED is 01, FIN_WAIT1 and FIN_WAIT2,
/// which have closed their own half, 04 and 05.
#[cfg(target_os = "linux")]
fn any_towards(port: u16, states: &[&str]) -> bool {
    let remote = format!(":{port:04X}");
    proc_net_tcp()
        .iter()
        .any(|f| f[2].ends_with(&remote) && states.contains(&f[3].as_str()))
}

/// The fields of every socket in `/proc/net/tcp`.
#[cfg(target_os = "linux")]
fn proc_net_tcp() -> Vec<Vec<String>> {
    std::fs::read_to_string("/proc/net/tcp")
        .expect("read /proc/net/tcp")
        .lines()
        .skip(1)
        .map(|line| line.split_whitespace().map(str::to_owned).collect())
        .collect()
}

/// Updates that arrive once the client has closed its half must not reset the
/// circuit: the server would drop the puts it has yet to read.
#[cfg(target_os = "linux")]
#[epics_macros_rs::epics_test]
async fn a_shutdown_leaves_its_puts_to_a_server_that_posts_before_it_reads_them() {
    let Some(ports) = rerun() else {
        return;
    };
    let mock = Mock::start(ports);
    posts_then_reads(mock, connected().await, Duration::ZERO).await;
}

/// How long the server of the two tests below is busy before it posts.
#[cfg(target_os = "linux")]
const BUSY: Duration = Duration::from_secs(5);

#[cfg(target_os = "linux")]
#[epics_macros_rs::epics_test]
async fn a_shutdown_leaves_its_puts_to_a_server_busy_for_seconds() {
    let Some(ports) = rerun() else {
        return;
    };
    let mock = Mock::start(ports);
    posts_then_reads(mock, connected().await, BUSY).await;
}

#[cfg(all(target_os = "linux", feature = "experimental-rust-tls"))]
#[epics_macros_rs::epics_test]
async fn a_shutdown_leaves_its_puts_to_a_tls_server_busy_for_seconds() {
    use epics_ca_rs::tls::{Roots, TlsConfig};
    use tokio_rustls::rustls::{ServerConnection, StreamOwned};

    let Some(ports) = rerun() else {
        return;
    };
    let made = rcgen::generate_simple_self_signed(vec!["127.0.0.1".into()]).expect("rcgen");
    let cert = made.cert.der().clone();
    let key = rustls_pki_types::PrivatePkcs8KeyDer::from(made.key_pair.serialize_der());
    let Ok(TlsConfig::Server(config)) = TlsConfig::server_from_pem(vec![cert.clone()], key.into())
    else {
        panic!("a server config");
    };
    let mut roots = Roots::empty();
    roots.add(cert).expect("a trusted certificate");
    let mock = Mock::start_with(
        ports,
        |_| (),
        move |circuit, socket| {
            let tls = ServerConnection::new(config.clone()).expect("a TLS server");
            circuit.serve_over(&socket, StreamOwned::new(tls, polled(&socket)));
        },
    );
    let client = CaClient::new_with_config(CaClientConfig {
        tls: Some(TlsConfig::client_from_roots(roots)),
        ..Default::default()
    });
    let connected = connected_with(client.await.expect("CA client")).await;
    posts_then_reads(mock, connected, BUSY).await;
}

/// A server that reads nothing when its client shuts down, posts `busy` after
/// the client has closed its half, and then reads.
#[cfg(target_os = "linux")]
async fn posts_then_reads(mock: Mock, (client, ch): (CaClient, CaChannel), busy: Duration) {
    const PUTS: usize = 3;
    let scalar = client.create_channel(SCALAR);
    scalar
        .wait_connected(FACT_BUDGET)
        .await
        .expect("SCALAR connects");
    let (first_tx, first) = oneshot::channel::<()>();
    let mut first_tx = Some(first_tx);
    let _monitor = scalar
        .subscribe_callback_dbr_type(
            epics_ca_rs::protocol::DBE_VALUE,
            DbrType::new(DBR_DOUBLE).unwrap(),
            1,
            move |_| {
                if let Some(tx) = first_tx.take() {
                    let _ = tx.send(());
                }
            },
        )
        .await
        .expect("subscribe SCALAR");
    timeout(FACT_BUDGET, first)
        .await
        .expect("the first update inside the budget")
        .expect("the callback runs");
    mock.answer(false);
    let _ = mock.unread().await;

    let value = array();
    for _ in 0..PUTS {
        ch.put_nowait(&value)
            .await
            .expect("a put on a live circuit");
    }
    let mut shutdown = Box::pin(client.shutdown());
    let early = poll_once(shutdown.as_mut());
    let deadline = epics_libcom_rs::runtime::task::deadline_from_now(FACT_BUDGET);
    while !any_towards(mock.circuit_port, &["04", "05"]) {
        assert!(
            epics_libcom_rs::runtime::task::Instant::now() < deadline,
            "the client never closed its half"
        );
        epics_libcom_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
    // not-a-wait: the time the server reads nothing, which is the case tested.
    epics_libcom_rs::runtime::task::sleep(busy).await;
    // A reset the first one draws is the second one's error.
    for _ in 0..2 {
        let (posted, sent) = oneshot::channel();
        mock.asks.send(Ask::Post(posted)).expect("mock running");
        let _ = timeout(FACT_BUDGET, sent).await;
    }
    mock.answer(true);
    let ended = timeout(FACT_BUDGET, shutdown).await;
    let written = mock.writes.load(Ordering::SeqCst);
    drop(client);
    mock.stop();

    assert!(early.is_none(), "returned with the puts unread");
    assert!(ended.is_ok(), "still shutting down with the puts read");
    assert_eq!(written, PUTS, "every put reaches the server");
}

#[epics_macros_rs::epics_test]
async fn a_dropped_client_sends_every_queued_put() {
    let Some(ports) = rerun() else {
        return;
    };
    let mock = Mock::start(ports);
    let (client, ch) = connected().await;
    mock.answer(false);
    let _ = mock.unread().await;

    let value = array();
    let queued = overfill(&ch, &value).await;
    let mut waiting: Put<'_> = Box::pin(ch.put_nowait(&value));
    let waits = poll_once(waiting.as_mut()).is_none();
    drop(client);
    let refused = timeout(FACT_BUDGET, waiting).await;
    mock.answer(true);
    let written = mock.writes_reach(queued).await;
    mock.stop();

    assert!(waits, "the put waits while the backlog is past its bound");
    assert!(
        matches!(refused, Ok(Err(CaError::Disconnected))),
        "the put waiting at the drop: {refused:?}"
    );
    assert_eq!(written, queued, "every queued put reaches the server");
}

#[epics_macros_rs::epics_test]
async fn a_shutdown_gives_up_on_a_server_that_takes_no_more() {
    let Some(ports) = rerun_with_conn_tmo("1") else {
        return;
    };
    let mock = Mock::holding_little(ports);
    let (client, ch) = connected().await;
    hold_little(mock.circuit_port);
    let bound = client.shutdown_bound();
    mock.answer(false);
    let _ = mock.unread().await;

    let value = array();
    overfill_past(little_held(), &ch, &value).await;
    let mut waiting: Put<'_> = Box::pin(ch.put_nowait(&value));
    let waits = poll_once(waiting.as_mut()).is_none();
    let ended = timeout(FACT_BUDGET, client.shutdown()).await;
    let refused = timeout(FACT_BUDGET, waiting).await;
    drop(client);
    mock.stop();

    assert!(
        (Duration::from_secs(1)..Duration::from_secs(60)).contains(&bound),
        "not of the client's own EPICS_CA_CONN_TMO: {bound:?}"
    );
    assert!(waits, "the put waits while the backlog is past its bound");
    assert!(
        ended.is_ok(),
        "still waiting for a server that reads nothing"
    );
    assert!(
        matches!(refused, Ok(Err(CaError::Disconnected))),
        "the put waiting at the shutdown: {refused:?}"
    );
}

/// A client's circuits to a server that stopped reading, and a healthy one.
async fn stuck_and_healthy(mock: &Mock, stuck: u8) -> (CaClient, Vec<CaChannel>, CaChannel) {
    let client = CaClient::new().await.expect("CA client");
    let circuits: Vec<_> = (0..stuck)
        .map(|priority| client.create_channel_with_priority(ARRAY, priority))
        .collect();
    let healthy = client.create_channel_with_priority(ARRAY, HEALTHY);
    for ch in circuits.iter().chain([&healthy]) {
        ch.wait_connected(FACT_BUDGET)
            .await
            .expect("ARRAY connects");
    }
    hold_little(mock.circuit_port);
    mock.answer(false);
    (client, circuits, healthy)
}

/// The longest [`CaClient::shutdown`] waits past servers that take no more. It
/// waits 30 s for the close of one that took everything, and of no other.
fn bound_past_stuck_servers(client: &CaClient) -> Duration {
    client.shutdown_bound() - Duration::from_secs(30)
}

/// Overfills the healthy circuit; how many puts it was given. The `stuck` ones
/// are live again by then: the client drops one that has timed out at once,
/// and waits for none of its puts.
async fn overfill_healthy(healthy: &CaChannel, stuck: &[CaChannel]) -> usize {
    let given = overfill_past(little_held(), healthy, &array()).await;
    for ch in stuck {
        ch.wait_connected(FACT_BUDGET)
            .await
            .expect("the circuit's server answers");
    }
    given
}

/// `EPICS_CA_CONN_TMO` of the clients below, and as the time it is.
const SHORT_TMO: &str = "2";
const LIMIT: Duration = Duration::from_secs(2);

/// How long each thread of this process has waited for a processor so far.
/// Only Linux tells, and of a wait only once it is over.
fn waits_for_a_processor() -> HashMap<OsString, Duration> {
    std::fs::read_dir("/proc/self/task")
        .into_iter()
        .flatten()
        .flatten()
        .filter_map(|thread| {
            let stat = std::fs::read_to_string(thread.path().join("schedstat")).ok()?;
            let nanos = stat.split_whitespace().nth(1)?.parse().ok()?;
            Some((thread.file_name(), Duration::from_nanos(nanos)))
        })
        .collect()
}

/// Whether another thread of this process has a processor or waits for one.
fn another_runs() -> bool {
    let own = std::fs::read_link("/proc/thread-self").unwrap_or_default();
    std::fs::read_dir("/proc/self/task")
        .into_iter()
        .flatten()
        .flatten()
        .filter(|thread| Some(thread.file_name().as_os_str()) != own.file_name())
        .filter_map(|thread| std::fs::read_to_string(thread.path().join("stat")).ok())
        .any(|stat| stat.rsplit(") ").next().is_some_and(|s| s.starts_with('R')))
}

/// What one circuit waits for must not be added to what another does, and
/// must not take a healthy one's puts. `stick` has the servers of `stuck`
/// circuits take no more; `end` ends the client, `false` if that never ends.
///
/// The client gives up a healthy circuit too, puts and all, once a send on it
/// has waited `LIMIT`, which a machine that holds the test up can make it do.
/// Either end can be what stood, so a run that loses puts is taken again only
/// if one of them was seen to stand for half of that: the circuit's server
/// between two passes, or a thread without a processor.
async fn ends_inside_its_bound(
    ports: [u16; 2],
    stuck: u8,
    stick: impl AsyncFn(&[CaChannel], u16),
    end: impl AsyncFn(CaClient, u16) -> bool,
) {
    let begun = std::time::Instant::now();
    loop {
        let mock = Mock::holding_little(ports);
        let port = mock.circuit_port;
        let (client, circuits, healthy) = stuck_and_healthy(&mock, stuck).await;
        stick(&circuits, port).await;
        let before = waits_for_a_processor();
        let given = overfill_healthy(&healthy, &circuits).await;
        let bound = bound_past_stuck_servers(&client);
        let started = epics_libcom_rs::runtime::task::Instant::now();
        let ended = end(client, port).await;
        let took = started.elapsed();
        assert!(ended && took < bound, "{took:?} of {bound:?}");
        let (arrived, held_up) = mock.healthy_ended().await;
        mock.stop();

        if arrived == given {
            return;
        }
        timeout(FACT_BUDGET, async {
            while another_runs() {
                epics_libcom_rs::runtime::task::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("every thread gets a processor inside the budget");
        let starved = waits_for_a_processor()
            .into_iter()
            .map(|(thread, wait)| {
                wait.saturating_sub(before.get(&thread).copied().unwrap_or_default())
            })
            .max()
            .unwrap_or_default();
        let stood = format!("its server stood {held_up:?}, a thread {starved:?}");
        assert!(
            arrived < given && held_up.max(starved) >= LIMIT / 2,
            "{arrived} of {given} puts of the healthy circuit arrive, {stood}"
        );
        println!("taken again: {arrived} of {given} puts arrive, {stood}");
        // Ends before the runner does, which would lose the lines above.
        assert!(
            begun.elapsed() < FACT_BUDGET,
            "every run is held up and loses puts of the healthy circuit"
        );
    }
}

/// Gives each circuit more than leaves the client, one after the other.
async fn stick_at_once(circuits: &[CaChannel], _port: u16) {
    for ch in circuits {
        overfill_past(little_held(), ch, &array()).await;
    }
}

async fn shuts_down(client: CaClient, _port: u16) -> bool {
    timeout(FACT_BUDGET, client.shutdown()).await.is_ok()
}

#[epics_macros_rs::epics_test]
async fn a_shutdown_past_one_stuck_server_ends_inside_its_bound() {
    let Some(ports) = rerun_with_conn_tmo(SHORT_TMO) else {
        return;
    };
    ends_inside_its_bound(ports, 1, stick_at_once, shuts_down).await;
}

#[epics_macros_rs::epics_test]
async fn a_shutdown_past_servers_stuck_at_once_ends_inside_its_bound() {
    let Some(ports) = rerun_with_conn_tmo(SHORT_TMO) else {
        return;
    };
    ends_inside_its_bound(ports, 8, stick_at_once, shuts_down).await;
}

/// Circuits whose writer pumps, on the thread backend, started to wait in the
/// reverse of the order in which their send watches did.
#[cfg(target_os = "linux")]
mod stuck_in_turn {
    use super::*;
    use std::os::fd::AsRawFd;

    /// The last of `circuits` gets stuck first, each in a put with none behind
    /// it; and once all are, each is given more, the first one first. The
    /// kernel holds less than a put, so a circuit it has taken any of one from
    /// is stuck with the rest.
    async fn stick_in_turn(circuits: &[CaChannel], port: u16) {
        let value = array();
        for (stuck, ch) in circuits.iter().rev().enumerate() {
            ch.put_nowait(&value)
                .await
                .expect("a put on a live circuit");
            timeout(FACT_BUDGET, async {
                while sending(port) <= stuck {
                    epics_libcom_rs::runtime::task::sleep(Duration::from_millis(1)).await;
                }
            })
            .await
            .expect("the circuit starts to send its put");
        }
        for ch in circuits {
            overfill_past(little_held(), ch, &value).await;
        }
    }

    /// How many circuits to `port` have more than a probe on its way.
    fn sending(port: u16) -> usize {
        let mut sending = 0;
        for_each_circuit(port, |sock| {
            let mut bytes: libc::c_int = 0;
            // SAFETY: the request writes one `c_int`.
            unsafe { libc::ioctl(sock.as_raw_fd(), libc::TIOCOUTQ, &mut bytes) };
            sending += usize::from(bytes as usize > CaHeader::SIZE);
        });
        sending
    }

    /// Whether this process still has a socket connected to `port`.
    fn holds_any(port: u16) -> bool {
        let mut any = false;
        for_each_circuit(port, |_| any = true);
        any
    }

    async fn drops(client: CaClient, port: u16) -> bool {
        drop(client);
        timeout(FACT_BUDGET, async {
            while holds_any(port) {
                epics_libcom_rs::runtime::task::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .is_ok()
    }

    #[epics_macros_rs::epics_test]
    async fn a_shutdown_past_servers_stuck_in_turn_ends_inside_its_bound() {
        let Some(ports) = rerun_with_conn_tmo(SHORT_TMO) else {
            return;
        };
        ends_inside_its_bound(ports, 8, stick_in_turn, shuts_down).await;
    }

    #[epics_macros_rs::epics_test]
    async fn a_dropped_client_lets_go_of_stuck_servers_inside_the_shutdown_bound() {
        let Some(ports) = rerun_with_conn_tmo(SHORT_TMO) else {
            return;
        };
        ends_inside_its_bound(ports, 8, stick_in_turn, drops).await;
    }
}

#[epics_macros_rs::epics_test]
async fn a_shutdown_does_not_wait_out_a_server_that_never_closes() {
    let Some(ports) = rerun() else {
        return;
    };
    let mock = Mock::start(ports);
    let (client, _ch) = connected().await;
    mock.answer(false);
    let _ = mock.unread().await;

    let ended = timeout(FACT_BUDGET, client.shutdown()).await;
    drop(client);
    mock.stop();

    assert!(ended.is_ok(), "still waiting for the server's close");
}

#[epics_macros_rs::epics_test]
async fn a_put_from_a_callback_does_not_wait_for_the_backlog() {
    let Some(ports) = rerun() else {
        return;
    };
    let mock = Mock::start(ports);
    let (client, ch) = connected().await;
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

    mock.answer(false);
    let _ = mock.unread().await;
    let value = array();
    let queued = overfill(&ch, &value).await;
    let mut waiting: Put<'_> = Box::pin(ch.put_nowait(&value));
    let first_poll = poll_once(waiting.as_mut());
    let waits = first_poll.is_none();

    let (tx, polled) = oneshot::channel();
    *armed.lock().unwrap() = Some(tx);
    let (posted, _) = oneshot::channel();
    mock.asks.send(Ask::Post(posted)).expect("mock running");
    let callback_put = timeout(FACT_BUDGET, polled).await;

    mock.answer(true);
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
async fn an_async_put_callback_waits_for_the_backlog_and_completes_when_it_lands() {
    let Some(ports) = rerun() else {
        return;
    };
    let mock = Mock::start(ports);
    let (client, ch) = connected().await;
    mock.answer(false);
    let _ = mock.unread().await;

    let value = array();
    let queued = overfill(&ch, &value).await;
    let mut put = Box::pin(ch.put_with_completion(&value));
    let first_poll = poll_once(put.as_mut());
    let waits = first_poll.is_none();

    mock.answer(true);
    let sent = match first_poll {
        Some(sent) => Ok(sent),
        None => timeout(FACT_BUDGET, put.as_mut()).await,
    };
    let completed = match sent {
        Ok(Ok(done)) => Ok(timeout(FACT_BUDGET, done).await),
        Ok(Err(e)) => Err(format!("refused: {e:?}")),
        Err(_) => Err("still waiting at the budget".to_string()),
    };
    let written = mock.writes.load(Ordering::SeqCst);

    drop(put);
    drop(ch);
    client.shutdown().await;
    mock.stop();

    assert!(waits, "the put waits while the backlog is past its bound");
    assert!(
        matches!(completed, Ok(Ok(Ok(())))),
        "the put once the server reads: {completed:?}"
    );
    assert_eq!(
        written,
        queued + 1,
        "the completion resolves once the server has read the put"
    );
}

type Call<'a> = Pin<Box<dyn Future<Output = CaResult<()>> + 'a>>;

#[epics_macros_rs::epics_test]
async fn a_timeout_bounds_the_backlog_wait_and_what_outlasts_it_is_never_sent() {
    // not-a-wait: the callers' deadline under test, which the stopped server outlasts.
    const BOUND: Duration = Duration::from_millis(100);
    let Some(ports) = rerun() else {
        return;
    };
    let mock = Mock::start(ports);
    let (client, ch) = connected().await;
    let scalar = client.create_channel(SCALAR);
    scalar
        .wait_connected(FACT_BUDGET)
        .await
        .expect("SCALAR connects");
    // Another priority rides another circuit, which nothing backs up.
    let free = client.create_channel_with_priority(SCALAR, 1);
    free.wait_connected(FACT_BUDGET)
        .await
        .expect("SCALAR connects at priority 1");
    mock.answer(false);
    let _ = mock.unread().await;

    let value = array();
    let queued = overfill(&ch, &value).await;
    // The free circuit's read goes out though the other's wait outlasts the
    // bound; the stopped server leaves it unanswered.
    let scalars = [free.clone(), scalar.clone()];
    let one = ["1".to_string()];
    let calls: Vec<(&str, Call<'_>)> = vec![
        (
            "get_with_timeout",
            Box::pin(async { scalar.get_with_timeout(BOUND).await.map(drop) }),
        ),
        (
            "get_with_timeout_count",
            Box::pin(async { scalar.get_with_timeout_count(BOUND, 1).await.map(drop) }),
        ),
        (
            "get_with_metadata",
            Box::pin(async {
                let read = scalar.get_with_metadata(DbrClass::Plain, BOUND).await;
                read.map(drop)
            }),
        ),
        (
            "get_with_metadata_count",
            Box::pin(async {
                let read = scalar
                    .get_with_metadata_count(DbrClass::Plain, 1, BOUND)
                    .await;
                read.map(drop)
            }),
        ),
        (
            "get_with_dbr_type",
            Box::pin(async {
                let read = scalar.get_with_dbr_type(DBR_DOUBLE, 1, BOUND).await;
                read.map(drop)
            }),
        ),
        (
            "get_many_with_timeout",
            Box::pin(async {
                let reads = client.get_many_with_timeout(&scalars, BOUND).await;
                match reads
                    .into_iter()
                    .find(|r| !matches!(r, Err(CaError::Timeout)))
                {
                    Some(read) => read.map(drop),
                    None => Err(CaError::Timeout),
                }
            }),
        ),
        (
            "put_with_timeout",
            Box::pin(ch.put_with_timeout(&value, BOUND)),
        ),
        (
            "put_as_dbr_with_timeout",
            Box::pin(ch.put_as_dbr_with_timeout(DBR_DOUBLE, &value, BOUND)),
        ),
        ("put_string", Box::pin(scalar.put_string("1", BOUND))),
        (
            "put_string_array",
            Box::pin(scalar.put_string_array(&one, BOUND)),
        ),
    ];
    let ended = futures_util::future::join_all(
        calls
            .into_iter()
            .map(|(name, call)| async move { (name, timeout(FACT_BUDGET, call).await) }),
    )
    .await;

    mock.answer(true);
    // Each answered once the server has read everything queued ahead of it
    // on its circuit.
    let markers = [
        timeout(FACT_BUDGET, scalar.get_with_timeout(FACT_BUDGET)).await,
        timeout(FACT_BUDGET, free.get_with_timeout(FACT_BUDGET)).await,
    ];
    let (writes, reads) = (
        mock.writes.load(Ordering::SeqCst),
        mock.reads.load(Ordering::SeqCst),
    );

    drop((ch, scalar, free));
    client.shutdown().await;
    mock.stop();

    let wrong: Vec<_> = ended
        .iter()
        .filter(|(_, r)| !matches!(r, Ok(Err(CaError::Timeout))))
        .collect();
    assert!(
        wrong.is_empty(),
        "calls that did not time out inside their bound: {wrong:?}"
    );
    assert!(
        markers
            .iter()
            .all(|m| matches!(m, Ok(Ok((DbFieldType::Double, _))))),
        "the reads after the server resumed: {markers:?}"
    );
    assert_eq!(
        (writes, reads),
        (queued, 3),
        "the server read only the queued puts, the free circuit's read and the reads after them"
    );
}

#[epics_macros_rs::epics_test]
async fn ten_thousand_reads_issued_at_once_are_all_answered() {
    const READS: usize = 10_000;
    let Some(ports) = rerun() else {
        return;
    };
    let mock = Mock::start(ports);
    let (client, ch) = connected().await;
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
