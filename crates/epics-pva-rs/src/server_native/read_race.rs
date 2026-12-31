//! What a client sends on a reply, read in the pass of the connection loop
//! that began before the reply: over every driver, forced by the reader.

use std::collections::HashMap;
use std::io::{Cursor, Read, Write};
use std::net::{Ipv4Addr, SocketAddr, TcpStream};
use std::pin::Pin;
use std::sync::{Arc, LazyLock};
use std::task::{Context, Poll, Waker};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::sync::mpsc;
use parking_lot::Mutex;
use tokio::io::{AsyncRead, ReadBuf};
use tokio::sync::Semaphore;

use crate::codec::PvaCodec;
use crate::proto::{Command, PvaHeader};
use crate::pv_request::build_pv_request_value_only;
use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use crate::server_native::blocking::tests::isolated_config;
use crate::server_native::config::PvaServerConfig;
use crate::server_native::source::{ChannelSource, DynSource, MonitorStream, OpError};
use fact_budget::FACT_BUDGET;

type Race = Box<dyn FnOnce() + Send>;

#[derive(Default)]
struct Reads {
    race: Option<Race>,
    waker: Option<Waker>,
}

/// The reads of each connection, by the client's address.
static READS: LazyLock<Mutex<HashMap<SocketAddr, Arc<Mutex<Reads>>>>> =
    LazyLock::new(Default::default);

fn reads_of(client: SocketAddr) -> Arc<Mutex<Reads>> {
    READS.lock().entry(client).or_default().clone()
}

/// A connection's reader, which can run a [`Race`] on the loop's own thread:
/// after the loop polled its other arms and before it reads the socket.
pub(super) struct RacedRead {
    inner: Box<dyn AsyncRead + Unpin + Send>,
    reads: Arc<Mutex<Reads>>,
}

impl RacedRead {
    pub(super) fn new(peer: SocketAddr, inner: Box<dyn AsyncRead + Unpin + Send>) -> Self {
        Self {
            inner,
            reads: reads_of(peer),
        }
    }
}

impl AsyncRead for RacedRead {
    fn poll_read(
        self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        buf: &mut ReadBuf<'_>,
    ) -> Poll<std::io::Result<()>> {
        let this = self.get_mut();
        let race = {
            let mut reads = this.reads.lock();
            // Ahead of the read, for a race set during it.
            reads.waker = Some(cx.waker().clone());
            reads.race.take()
        };
        let Some(race) = race else {
            return Pin::new(&mut this.inner).poll_read(cx, buf);
        };
        tokio::task::block_in_place(|| {
            race();
            let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
            loop {
                let read = Pin::new(&mut this.inner).poll_read(cx, buf);
                if read.is_ready() || Instant::now() > deadline {
                    return read;
                }
                std::thread::sleep(Duration::from_millis(1));
            }
        })
    }
}

/// `dut`, whose value is there once `gets` has a permit and whose monitor
/// ends when `updates` is dropped.
#[derive(Clone)]
struct Held {
    asked: Arc<Semaphore>,
    gets: Arc<Semaphore>,
    updates: Arc<Mutex<Option<mpsc::Receiver<PvField>>>>,
}

pub(super) fn nt_scalar(v: f64) -> PvField {
    let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
    s.fields
        .push(("value".into(), PvField::Scalar(ScalarValue::Double(v))));
    PvField::Structure(s)
}

impl ChannelSource for Held {
    fn list_pvs(&self) -> Vec<epics_base_rs::types::RecordName> {
        vec!["dut".into()]
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        name == b"dut"
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        })
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        self.asked.add_permits(1);
        let _open = self.gets.acquire().await.ok()?;
        Some(nt_scalar(1.0))
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Err("read-only".into())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        false
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        self.updates.lock().take().map(Into::into)
    }
}

pub(super) struct Client {
    pub(super) stream: TcpStream,
    pub(super) sid: u32,
}

impl Client {
    pub(super) fn connect(addr: SocketAddr) -> Client {
        Self::over(TcpStream::connect(addr).expect("connect"))
    }

    /// One that takes few bytes it has not read.
    pub(super) fn connect_small(addr: SocketAddr) -> Client {
        use socket2::{Domain, Socket, Type};
        let socket = Socket::new(Domain::for_address(addr), Type::STREAM, None).expect("socket");
        socket.set_recv_buffer_size(4096).expect("SO_RCVBUF");
        socket.connect(&addr.into()).expect("connect");
        Self::over(socket.into())
    }

    fn over(stream: TcpStream) -> Client {
        stream.set_nodelay(true).expect("nodelay");
        stream
            .set_read_timeout(Some(FACT_BUDGET))
            .expect("read timeout");
        let mut client = Client { stream, sid: 0 };
        client.sid = client.create(1, "dut");
        client
    }

    pub(super) fn create(&mut self, cid: u32, name: &str) -> u32 {
        self.send(&PvaCodec::new().build_create_channel(cid, name));
        let created = self.reply(Command::CreateChannel);
        u32::from_le_bytes(created[4..8].try_into().unwrap())
    }

    pub(super) fn send(&mut self, frame: &[u8]) {
        self.stream.write_all(frame).expect("send");
    }

    /// The next message, as its command and its body.
    pub(super) fn next(&mut self) -> (u8, Vec<u8>) {
        self.next_with(|_| ())
    }

    /// [`Self::next`], told ahead of each read how many bytes it takes.
    pub(super) fn next_with(&mut self, reads: impl Fn(usize)) -> (u8, Vec<u8>) {
        loop {
            let mut head = [0u8; PvaHeader::SIZE];
            reads(head.len());
            self.stream.read_exact(&mut head).expect("a reply's header");
            let head = PvaHeader::decode(&mut Cursor::new(&head[..])).expect("header");
            if head.flags.is_control() {
                continue;
            }
            let mut body = vec![0u8; head.payload_length as usize];
            reads(body.len());
            self.stream.read_exact(&mut body).expect("a reply's body");
            return (head.command, body);
        }
    }

    /// The body of the next `command` message.
    pub(super) fn reply(&mut self, command: Command) -> Vec<u8> {
        loop {
            let (next, body) = self.next();
            if next == command.code() {
                return body;
            }
        }
    }

    /// Run `race` where the connection's loop has polled its other arms and
    /// is about to read, then let it read what `race` sent.
    pub(super) fn race(&self, race: impl FnOnce(Client) + Send + 'static) {
        let racer = Client {
            stream: self.stream.try_clone().expect("clone"),
            sid: self.sid,
        };
        let reads = reads_of(self.stream.local_addr().expect("local addr"));
        let waker = {
            let mut reads = reads.lock();
            reads.race = Some(Box::new(move || race(racer)));
            reads.waker.take()
        };
        if let Some(waker) = waker {
            waker.wake();
        }
    }
}

/// `(ioid, subcmd, status ok)` of an op reply.
pub(super) fn op_reply(body: &[u8]) -> (u32, u8, bool) {
    (
        u32::from_le_bytes(body[..4].try_into().unwrap()),
        body[4],
        body.get(5) == Some(&0xFF),
    )
}

/// The second EXEC of a GET, sent on the reply to the first.
fn a_get_on_a_reply(addr: SocketAddr, held: &Held) {
    let mut client = Client::connect(addr);
    let codec = PvaCodec::new();
    let (sid, req) = (client.sid, build_pv_request_value_only(false));
    client.send(&codec.build_get_init(sid, 7, &req));
    assert_eq!(op_reply(&client.reply(Command::Get)), (7, 0x08, true));
    client.send(&codec.build_get(sid, 7));
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    while held.asked.available_permits() == 0 {
        assert!(
            Instant::now() < deadline,
            "the GET never reached its source"
        );
        std::thread::sleep(Duration::from_millis(1));
    }
    let gets = held.gets.clone();
    let (answered, first) = std::sync::mpsc::channel();
    client.race(move |mut client| {
        gets.add_permits(1);
        let _ = answered.send(op_reply(&client.reply(Command::Get)));
        client.send(&PvaCodec::new().build_get(sid, 7));
    });
    assert_eq!(first.recv_timeout(FACT_BUDGET), Ok((7, 0x00, true)));
    assert_eq!(op_reply(&client.reply(Command::Get)), (7, 0x00, true));
}

/// A GET's INIT under the IOID a monitor's FINISH has just freed.
fn an_init_on_a_finish(addr: SocketAddr, updates: mpsc::Sender<PvField>) {
    let mut client = Client::connect(addr);
    let codec = PvaCodec::new();
    let (sid, req) = (client.sid, build_pv_request_value_only(false));
    client.send(&codec.build_monitor_init(sid, 7, &req, None));
    assert_eq!(op_reply(&client.reply(Command::Monitor)), (7, 0x08, true));
    client.send(&codec.build_monitor_start(sid, 7));
    assert_eq!(client.reply(Command::Monitor)[4], 0x00, "the first value");
    let (finished, finish) = std::sync::mpsc::channel();
    client.race(move |mut client| {
        drop(updates);
        let _ = finished.send(client.reply(Command::Monitor)[4]);
        client.send(&PvaCodec::new().build_get_init(sid, 7, &req));
    });
    assert_eq!(finish.recv_timeout(FACT_BUDGET), Ok(0x10), "the FINISH");
    assert_eq!(op_reply(&client.reply(Command::Get)), (7, 0x08, true));
}

/// A server on a source, and what its source is waiting for.
struct Served<S> {
    _server: S,
    addr: SocketAddr,
    held: Held,
    updates: mpsc::Sender<PvField>,
}

impl<S> Served<S> {
    fn start(serve: impl FnOnce(DynSource) -> (S, SocketAddr)) -> Self {
        let (updates, rx) = mpsc::channel(4);
        let held = Held {
            asked: Arc::new(Semaphore::new(0)),
            gets: Arc::new(Semaphore::new(0)),
            updates: Arc::new(Mutex::new(Some(rx))),
        };
        let (server, addr) = serve(Arc::new(held.clone()));
        Served {
            _server: server,
            addr,
            held,
            updates,
        }
    }

    fn answers_a_get_sent_on_a_reply(&self) {
        a_get_on_a_reply(self.addr, &self.held);
    }

    fn answers_an_init_sent_on_a_finish(self) {
        self.held.gets.add_permits(1);
        an_init_on_a_finish(self.addr, self.updates);
    }
}

pub(super) struct Driven(Arc<dyn crate::server_native::driver::PvaServerDriver>);

impl Driven {
    pub(super) fn peers(&self) -> Arc<crate::server_native::peers::PeerRegistry> {
        self.0.peers().clone()
    }
}

impl Drop for Driven {
    fn drop(&mut self) {
        self.0.shutdown();
    }
}

pub(super) fn driven_by(
    kind: crate::server_native::driver::DriverKind,
) -> impl Fn(DynSource) -> (Driven, SocketAddr) {
    move |source| driven_with(kind)(source, isolated_config())
}

pub(super) fn driven_with(
    kind: crate::server_native::driver::DriverKind,
) -> impl Fn(DynSource, PvaServerConfig) -> (Driven, SocketAddr) {
    move |source, config| driven_with_buffers(kind)(source, config, None)
}

/// With a size, the send buffer of each connection.
pub(super) fn driven_with_buffers(
    kind: crate::server_native::driver::DriverKind,
) -> impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (Driven, SocketAddr) {
    use crate::server_native::blocking::tests::harness_reactor;
    use crate::server_native::{SharedSource, driver, serv_iface::ServListeners};
    move |source, mut config, send_buffer| {
        let listeners = ServListeners::bind((Ipv4Addr::LOCALHOST, 0), &mut config).expect("bind");
        if let Some(size) = send_buffer {
            listeners.set_send_buffer_size(size);
        }
        let (server, _) = driver::from_listeners(
            kind,
            listeners,
            source,
            Arc::new(SharedSource::new()),
            config,
        )
        .expect("driver");
        let addr = (Ipv4Addr::LOCALHOST, server.tcp_port()).into();
        let (serving, reactor) = (server.clone(), harness_reactor());
        std::thread::spawn(move || serving.serve(&reactor, Box::new(|| true)));
        (Driven(server), addr)
    }
}

#[cfg(tokio_backend)]
pub(super) fn driven_by_tokio(source: DynSource) -> (tokio::runtime::Runtime, SocketAddr) {
    driven_by_tokio_with(source, isolated_config())
}

#[cfg(tokio_backend)]
pub(super) fn driven_by_tokio_with(
    source: DynSource,
    config: PvaServerConfig,
) -> (tokio::runtime::Runtime, SocketAddr) {
    driven_by_tokio_with_buffers(source, config, None)
}

#[cfg(tokio_backend)]
pub(super) fn driven_by_tokio_with_buffers(
    source: DynSource,
    config: PvaServerConfig,
    send_buffer: Option<usize>,
) -> (tokio::runtime::Runtime, SocketAddr) {
    let (server, addr, _) = tokio_and_peers(source, config, send_buffer);
    (server, addr)
}

#[cfg(tokio_backend)]
pub(super) fn tokio_and_peers(
    source: DynSource,
    config: PvaServerConfig,
    send_buffer: Option<usize>,
) -> (
    tokio::runtime::Runtime,
    SocketAddr,
    Arc<crate::server_native::peers::PeerRegistry>,
) {
    let runtime = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(4)
        .enable_all()
        .build()
        .expect("runtime");
    let listener = runtime
        .block_on(tokio::net::TcpListener::bind((Ipv4Addr::LOCALHOST, 0)))
        .expect("bind");
    if let Some(size) = send_buffer {
        socket2::SockRef::from(&listener)
            .set_send_buffer_size(size)
            .expect("SO_SNDBUF");
    }
    let addr = listener.local_addr().expect("addr");
    let peers = crate::server_native::peers::PeerRegistry::new();
    let invalidator = crate::server_native::source::ChannelInvalidator::new();
    source.set_channel_invalidator(invalidator.clone());
    runtime.spawn(crate::server_native::accept::run_tcp_server_on_listener(
        source,
        listener,
        config,
        peers.clone(),
        invalidator,
    ));
    (runtime, addr, peers)
}

#[test]
fn the_blocking_driver_answers_what_a_reply_provokes() {
    let served = Served::start(driven_by(
        crate::server_native::driver::DriverKind::Blocking,
    ));
    served.answers_a_get_sent_on_a_reply();
    served.answers_an_init_sent_on_a_finish();
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_answers_what_a_reply_provokes() {
    let served = Served::start(driven_by(crate::server_native::driver::DriverKind::Reactor));
    // On `exec_backend` one thread runs this driver's loop and its sources'
    // calls, so no GET ends during a pass; monitors run on the writer's.
    #[cfg(tokio_backend)]
    served.answers_a_get_sent_on_a_reply();
    served.answers_an_init_sent_on_a_finish();
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_answers_what_a_reply_provokes() {
    let served = Served::start(driven_by_tokio);
    served.answers_a_get_sent_on_a_reply();
    served.answers_an_init_sent_on_a_finish();
}
