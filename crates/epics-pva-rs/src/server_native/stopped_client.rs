//! What a connection holds encoded for a client, over every driver: no more
//! than its send budget and the frame being encoded, however many monitors
//! and requests the client has.

use std::collections::BTreeSet;
use std::io::Cursor;
use std::net::SocketAddr;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::time::deadline_from_now;
use epics_base_rs::server::access_security::AccessChecked;
use epics_base_rs::types::RecordName;
use fact_budget::FACT_BUDGET;
use parking_lot::Mutex;

use super::blocking::tests::isolated_config;
use super::crossed_exec::op as op_frame;
use super::read_race::{Client, driven_with, op_reply};
use crate::codec::PvaCodec;
use crate::proto::{BitSet, ByteOrder, Command, PvaHeader, WriteExt};
use crate::pv_request::build_pv_request_fields;
use crate::pvdata::encode::{decode_pv_field_with_bitset, encode_pv_field};
use crate::pvdata::{
    FieldDesc, PvArray, PvField, PvStructure, RpcReply, ScalarType, ScalarValue, TypedScalarArray,
};
use crate::server_native::config::PvaServerConfig;
use crate::server_native::driver::DriverKind;
use crate::server_native::shared_pv::{MonitorRing, SquashTail};
use crate::server_native::source::{
    ChannelContext, ChannelControl, ChannelSource, DynSource, MonitorStream, OpError,
    RawMonitorEvent,
};
use crate::test_alloc::large;

/// The bytes of the source's array, so its values and the frames encoded from
/// them are the large blocks.
const ARRAY: usize = large::SIZE;
const OPS: u32 = 64;

fn desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "array_t".into(),
        fields: vec![
            ("value".into(), FieldDesc::ScalarArray(ScalarType::Double)),
            ("post".into(), FieldDesc::Scalar(ScalarType::Double)),
        ]
        .into(),
    }
}

fn array(post: f64) -> PvField {
    array_of(vec![post; ARRAY / 8].into(), post)
}

fn array_of(elements: PvArray<f64>, post: f64) -> PvField {
    let elements = TypedScalarArray::Double(elements);
    let mut value = PvStructure::new("array_t");
    value.set("value", PvField::ScalarArrayTyped(elements));
    value.set("post", PvField::Scalar(ScalarValue::Double(post)));
    PvField::Structure(value)
}

/// What a source posts, decoded and as an upstream of the other byte order
/// sent it, so that each monitor encodes it again.
struct Post {
    decoded: PvField,
    raw: RawMonitorEvent,
}

impl Post {
    fn whole(post: f64) -> Self {
        let decoded = array(post);
        let mut body = Vec::with_capacity(ARRAY + 64);
        body.extend([1, 1]);
        encode_pv_field(&decoded, &desc(), ByteOrder::Big, &mut body).unwrap();
        body.put_u8(0);
        Post {
            decoded,
            raw: Self::sent(body),
        }
    }

    /// The raw update has `post` alone.
    fn number(post: f64) -> Self {
        let mut body = vec![1, 1 << 2];
        body.extend(post.to_be_bytes());
        body.put_u8(0);
        Post {
            decoded: array(post),
            raw: Self::sent(body),
        }
    }

    fn sent(body: Vec<u8>) -> RawMonitorEvent {
        RawMonitorEvent {
            body_bytes: body.into(),
            byte_order: ByteOrder::Big,
            type_changed: false,
            rights_changed: false,
            intro: Some(Arc::new(desc())),
        }
    }
}

/// `(ioid, post)` of a MONITOR update that carries the whole value.
fn whole_update(body: &[u8]) -> (u32, f64) {
    let mut cur = Cursor::new(&body[5..]);
    let marks = BitSet::decode(&mut cur, ByteOrder::Little).expect("marks");
    assert!(marks.get(0) || (marks.get(1) && marks.get(2)), "{marks:?}");
    let value = decode_pv_field_with_bitset(&desc(), &marks, 0, &mut cur, ByteOrder::Little)
        .expect("value");
    let PvField::Structure(value) = value else {
        panic!("not a structure");
    };
    let Some(PvField::ScalarArrayTyped(elements)) = value.get_field("value") else {
        panic!("no array");
    };
    assert_eq!(elements.len(), ARRAY / 8);
    let Some(PvField::Scalar(ScalarValue::Double(post))) = value.get_field("post") else {
        panic!("no post");
    };
    (u32::from_le_bytes(body[..4].try_into().unwrap()), *post)
}

/// One array under four names: a `raw` one has its updates encoded already,
/// and a `ring` one keeps each monitor's queue, of one update, itself.
struct Arrays {
    now: PvField,
    monitors: Mutex<Vec<Box<dyn Fn(&Post) + Send>>>,
    /// The channel of the PV [`ENDS`], and the RPCs it has served.
    ends: Mutex<(Option<ChannelControl>, u32)>,
    /// The RPC to [`HOLDS`] has its thread.
    holds: std::sync::mpsc::Sender<()>,
    closed: std::sync::mpsc::Sender<()>,
}

/// Its source closes its channel as it serves the last of `OPS` RPCs.
const ENDS: &str = "ends";

/// An RPC to it keeps its thread until half of the `GETS` its client sent
/// before it are gone.
const HOLDS: &str = "holds";
const GETS: u32 = 4 * 1024;

const NAMES: [&str; 4] = ["ring", "raw ring", "stream", "raw stream"];

impl ChannelSource for Arrays {
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }
    async fn has_pv(&self, _: &[u8]) -> bool {
        true
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(desc())
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(self.now.clone())
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Err(OpError::failed("read only"))
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        false
    }
    async fn subscribe(&self, name: &[u8]) -> Option<MonitorStream<PvField>> {
        Some(self.monitor(name, |post| post.decoded.clone()))
    }
    async fn subscribe_raw(&self, name: &[u8]) -> Option<MonitorStream<RawMonitorEvent>> {
        name.starts_with(b"raw")
            .then(|| self.monitor(name, |post| post.raw.clone()))
    }
    async fn rpc_checked(
        &self,
        checked: AccessChecked,
        _: FieldDesc,
        _: PvField,
        ctx: ChannelContext,
    ) -> Result<RpcReply, OpError> {
        if checked.pv_name().as_ref() == HOLDS.as_bytes() {
            // Each GET that waits has its context.
            let waiting = || Arc::strong_count(&ctx.creds);
            assert!(waiting() > GETS as usize / 4 * 3, "{} wait", waiting());
            let _ = self.holds.send(());
            let by = deadline_from_now(FACT_BUDGET);
            while waiting() > GETS as usize / 2 {
                assert!(Instant::now() < by, "the GETs are not gone");
                std::thread::yield_now();
            }
        }
        ctx.log.warn("served");
        let mut ends = self.ends.lock();
        ends.1 += 1;
        if let (Some(channel), OPS) = &*ends {
            channel.close();
        }
        Ok(RpcReply::Value(desc(), self.now.clone()))
    }
    fn notify_channel_open(&self, name: &[u8], _: &ChannelContext, channel: &ChannelControl) {
        if name == ENDS.as_bytes() {
            self.ends.lock().0 = Some(channel.clone());
        }
    }
    fn notify_channel_close(&self, _: &[u8], _: &ChannelContext, _: &ChannelControl) {
        let _ = self.closed.send(());
    }
}

impl Arrays {
    fn monitor<T: SquashTail + Send + 'static>(
        &self,
        name: &[u8],
        update: fn(&Post) -> T,
    ) -> MonitorStream<T> {
        let (monitor, stream): (Box<dyn Fn(&Post) + Send>, _) = if name.ends_with(b"ring") {
            let (tx, ring) = MonitorRing::bounded(1);
            let post = move |post: &Post| assert!(tx.post(update(post), false));
            (Box::new(post), MonitorStream::Ring(ring))
        } else {
            let (tx, rx) = mpsc::channel(4);
            let post = move |post: &Post| assert!(tx.try_send(update(post)).is_ok());
            (Box::new(post), rx.into())
        };
        self.monitors.lock().push(monitor);
        stream
    }

    fn post(&self, post: &Post) {
        self.monitors
            .lock()
            .iter()
            .for_each(|monitor| monitor(post));
    }
}

/// The send budget of a connection this host accepts.
fn send_budget() -> usize {
    let listener = std::net::TcpListener::bind((std::net::Ipv4Addr::LOCALHOST, 0)).expect("bind");
    let _client = std::net::TcpStream::connect(listener.local_addr().unwrap()).expect("connect");
    let (accepted, _) = listener.accept().expect("accept");
    super::accepted::set_options(&accepted).bytes()
}

struct Served<S> {
    _server: S,
    addr: SocketAddr,
    source: Arc<Arrays>,
    holds: std::sync::mpsc::Receiver<()>,
    closed: std::sync::mpsc::Receiver<()>,
}

impl<S> Served<S> {
    fn start(
        serve: impl FnOnce(DynSource, PvaServerConfig) -> (S, SocketAddr),
        send_timeout: Duration,
    ) -> Self {
        Self::start_of(serve, send_timeout, ARRAY)
    }

    /// The source's array has `bytes`, until the first post.
    fn start_of(
        serve: impl FnOnce(DynSource, PvaServerConfig) -> (S, SocketAddr),
        send_timeout: Duration,
        bytes: usize,
    ) -> Self {
        let (holds_tx, holds) = std::sync::mpsc::channel();
        let (tx, closed) = std::sync::mpsc::channel();
        let source = Arc::new(Arrays {
            now: array_of(vec![0.0; bytes / 8].into(), 0.0),
            monitors: Mutex::default(),
            ends: Mutex::default(),
            holds: holds_tx,
            closed: tx,
        });
        let config = PvaServerConfig {
            send_timeout,
            ..isolated_config()
        };
        let (server, addr) = serve(source.clone(), config);
        Served {
            _server: server,
            addr,
            source,
            holds,
            closed,
        }
    }

    /// A client with `OPS` monitors of `pv` open.
    fn client(&self, pv: &str) -> Client {
        let mut client = Client::connect(self.addr);
        client.sid = client.create(2, pv);
        let request = build_pv_request_fields(&["value", "post"], false);
        for ioid in 0..OPS {
            client.send(&PvaCodec::new().build_monitor_init(client.sid, ioid, &request, None));
            let init = op_reply(&client.reply(Command::Monitor));
            assert_eq!(init, (ioid, 0x08, true));
        }
        client
    }

    fn start_all(client: &mut Client) {
        for ioid in 0..OPS {
            client.send(&PvaCodec::new().build_monitor_start(client.sid, ioid));
        }
    }

    /// `OPS` monitors of `pv` that `client` has read the first value of.
    fn monitors(&self, pv: &str) -> Client {
        let mut client = self.client(pv);
        Self::start_all(&mut client);
        for _ in 0..OPS {
            client.reply(Command::Monitor);
        }
        client
    }

    fn assert_held(&self, client: Client, since: &large::Since, limit: usize) {
        self.closed
            .recv_timeout(FACT_BUDGET)
            .expect("the server gives the client up");
        drop(client);
        let held = since.most();
        assert!(held <= limit, "{held} bytes held, not {limit}");
    }

    fn first_values_nobody_reads(&self, pv: &str) {
        let mut client = self.client(pv);
        let since = large::since_now();
        Self::start_all(&mut client);
        self.assert_held(client, &since, send_budget() + 2 * ARRAY);
    }

    fn updates_nobody_reads(&self, pv: &str) {
        let client = self.monitors(pv);
        let post = Post::whole(1.0);
        let since = large::since_now();
        self.source.post(&post);
        // A raw one is encoded again from its decoded value.
        let decoded = if pv.starts_with("raw") { ARRAY } else { 0 };
        self.assert_held(client, &since, send_budget() + 2 * ARRAY + decoded);
    }

    /// `ops` operations of `command` open on `pv`, and an EXEC of each.
    fn execs(&self, command: Command, subcmd: u8, pv: &str, ops: u32) -> (Client, Vec<u8>) {
        let mut client = Client::connect(self.addr);
        client.sid = client.create(2, pv);
        let request = build_pv_request_fields(&["value", "post"], false);
        let argument: &[u8] = match command {
            Command::Rpc => &request,
            _ => &[],
        };
        let mut execs = Vec::new();
        for ioid in 0..ops {
            client.send(&op_frame(command, client.sid, ioid, 0x08, &[&request]));
            let init = op_reply(&client.reply(command));
            assert_eq!(init, (ioid, 0x08, true));
            execs.extend(op_frame(command, client.sid, ioid, subcmd, &[argument]));
        }
        (client, execs)
    }

    fn replies_nobody_reads(&self, command: Command, subcmd: u8, bytes: usize) {
        let (mut client, execs) = self.execs(command, subcmd, "ring", OPS);
        let since = large::since_now();
        client.send(&execs);
        // A block is up to twice the frame that grew it.
        self.assert_held(client, &since, 2 * (send_budget() + 2 * bytes));
    }

    /// The server is stopped while thousands of GETs wait for a client that
    /// reads no reply, and the thread that would end them is taken. No reply is
    /// encoded any more.
    fn a_stop_behind_replies_nobody_reads(self, command: Command, subcmd: u8) {
        let (mut client, execs) = self.execs(command, subcmd, "ring", GETS);
        let holds = client.create(3, HOLDS);
        let request = build_pv_request_fields(&["value"], false);
        client.send(&op_frame(Command::Rpc, holds, GETS, 0x08, &[&request]));
        client.reply(Command::Rpc);
        let since = large::since_now();
        client.send(&execs);
        client.send(&op_frame(Command::Rpc, holds, GETS, 0x00, &[&request]));
        self.holds.recv_timeout(FACT_BUDGET).expect("the RPC runs");
        let source = Arc::downgrade(&self.source);
        drop(self);
        let by = deadline_from_now(FACT_BUDGET);
        while source.strong_count() > 0 {
            assert!(Instant::now() < by, "the server is not gone");
            std::thread::yield_now();
        }
        let taken = since.taken();
        assert!(taken < OPS as usize, "{taken} blocks taken");
    }

    /// Every RPC is served when the channel closes, and few are answered.
    fn a_close_leaves_every_served_rpc_its_answer(&self) {
        let (mut client, execs) = self.execs(Command::Rpc, 0x00, ENDS, OPS);
        client.send(&execs);
        let mut logged = BTreeSet::new();
        let mut answered = BTreeSet::new();
        loop {
            let (command, body) = client.next();
            let ioid = u32::from_le_bytes(body[..4].try_into().unwrap());
            if command == Command::Message.code() {
                assert!(logged.insert(ioid));
            } else if command == Command::Rpc.code() {
                assert_eq!(op_reply(&body), (ioid, 0x00, true));
                assert!(logged.contains(&ioid), "{ioid} before its message");
                assert!(answered.insert(ioid));
            } else {
                assert_eq!(command, Command::DestroyChannel.code());
                break;
            }
        }
        assert_eq!(answered, (0..OPS).collect());
    }

    /// The echo reply leaves right behind what was written when the server
    /// read the echo, which the closing of a channel after it shows.
    fn an_echo_passes_the_updates_that_wait(&self, pv: &str) {
        let mut client = self.monitors(pv);
        let other = client.create(3, "other");
        self.source.post(&Post::whole(1.0));
        client.send(&echo());
        client.send(&PvaCodec::new().build_destroy_channel(other, 3));
        self.closed
            .recv_timeout(FACT_BUDGET)
            .expect("the server reads on");
        let mut updates = 0;
        while client.next().0 != Command::Echo.code() {
            updates += 1;
        }
        assert!(updates <= OPS / 2, "{updates} updates before it");
    }

    /// A monitor whose turn comes after later posts sends the last of them.
    /// The update read after each shows that the monitors ran.
    fn a_turn_sends_the_newest(&self, pv: &str) {
        let mut client = self.monitors(pv);
        let mut last = [0.0; OPS as usize];
        let mut updates = 0;
        let mut read = || {
            let (ioid, post) = whole_update(&client.reply(Command::Monitor));
            let before = std::mem::replace(&mut last[ioid as usize], post);
            assert!(post > before, "{ioid}: {post} after {before}");
            updates += 1;
            last == [3.0; OPS as usize]
        };
        for post in 1..=3 {
            self.source.post(&Post::whole(post.into()));
            read();
        }
        while !read() {}
        assert!(updates <= OPS + OPS / 2, "{updates} updates");
    }

    /// The posts before START fold into the first value, which stays whole.
    fn a_first_value_takes_the_posts_before_it(&self, pv: &str) {
        let mut client = self.client(pv);
        for post in 1..=3 {
            self.source.post(&Post::number(post.into()));
        }
        Self::start_all(&mut client);
        for _ in 0..OPS {
            let (_, post) = whole_update(&client.reply(Command::Monitor));
            assert_eq!(post, 3.0);
        }
    }
}

fn echo() -> Vec<u8> {
    let mut frame = Vec::new();
    PvaHeader::application(false, ByteOrder::Little, Command::Echo.code(), 0)
        .write_into(&mut frame);
    frame
}

fn holds_one_send_budget_for_a_stopped_client<S>(
    serve: impl Fn(DynSource, PvaServerConfig) -> (S, SocketAddr),
) {
    // The server before this one ends on its own threads. What it still encodes
    // it encodes from a large block, so with none live there is none to come.
    let start = |send_timeout| {
        large::wait_for_none();
        Served::start(&serve, send_timeout)
    };
    for pv in NAMES {
        start(Duration::from_secs(1)).first_values_nobody_reads(pv);
        // The first values fit in the sockets, so that a client slow to read
        // them is not taken for a stopped one.
        large::wait_for_none();
        Served::start_of(&serve, Duration::from_secs(1), 8).updates_nobody_reads(pv);
        start(FACT_BUDGET).an_echo_passes_the_updates_that_wait(pv);
    }
    for (command, subcmd) in [
        (Command::Get, 0x00),
        (Command::Put, 0x40),
        (Command::Rpc, 0x00),
    ] {
        // The second fills the budget alone, however much the system buffers.
        for bytes in [ARRAY, ARRAY.max(2 * send_budget().next_power_of_two())] {
            large::wait_for_none();
            Served::start_of(&serve, Duration::from_secs(1), bytes)
                .replies_nobody_reads(command, subcmd, bytes);
        }
    }
}

fn stops_behind_replies_nobody_reads<S>(
    serve: impl Fn(DynSource, PvaServerConfig) -> (S, SocketAddr),
) {
    for (command, subcmd) in [(Command::Get, 0x00), (Command::Put, 0x40)] {
        large::wait_for_none();
        Served::start(&serve, FACT_BUDGET).a_stop_behind_replies_nobody_reads(command, subcmd);
    }
}

fn encodes_an_update_at_its_turn<S>(serve: impl Fn(DynSource, PvaServerConfig) -> (S, SocketAddr)) {
    for pv in ["ring", "raw ring"] {
        Served::start(&serve, FACT_BUDGET).a_turn_sends_the_newest(pv);
        Served::start(&serve, FACT_BUDGET).a_first_value_takes_the_posts_before_it(pv);
    }
}

#[test]
fn the_blocking_driver_holds_one_send_budget_for_a_stopped_client() {
    holds_one_send_budget_for_a_stopped_client(|source, config| {
        driven_with(DriverKind::Blocking)(source, config)
    });
}

#[test]
fn the_blocking_driver_encodes_an_update_at_its_turn() {
    encodes_an_update_at_its_turn(|source, config| {
        driven_with(DriverKind::Blocking)(source, config)
    });
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_holds_one_send_budget_for_a_stopped_client() {
    holds_one_send_budget_for_a_stopped_client(|source, config| {
        driven_with(DriverKind::Reactor)(source, config)
    });
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_encodes_an_update_at_its_turn() {
    encodes_an_update_at_its_turn(|source, config| {
        driven_with(DriverKind::Reactor)(source, config)
    });
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_holds_one_send_budget_for_a_stopped_client() {
    holds_one_send_budget_for_a_stopped_client(super::read_race::driven_by_tokio_with);
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_encodes_an_update_at_its_turn() {
    encodes_an_update_at_its_turn(super::read_race::driven_by_tokio_with);
}

#[test]
fn the_blocking_driver_answers_every_served_rpc_of_a_closed_channel() {
    Served::start(driven_with(DriverKind::Blocking), FACT_BUDGET)
        .a_close_leaves_every_served_rpc_its_answer();
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_answers_every_served_rpc_of_a_closed_channel() {
    Served::start(driven_with(DriverKind::Reactor), FACT_BUDGET)
        .a_close_leaves_every_served_rpc_its_answer();
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_answers_every_served_rpc_of_a_closed_channel() {
    Served::start(super::read_race::driven_by_tokio_with, FACT_BUDGET)
        .a_close_leaves_every_served_rpc_its_answer();
}

#[test]
fn the_blocking_driver_stops_behind_replies_nobody_reads() {
    if own_process::rerun_on_loopback() {
        return;
    }
    stops_behind_replies_nobody_reads(|source, config| {
        driven_with(DriverKind::Blocking)(source, config)
    });
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_stops_behind_replies_nobody_reads() {
    if own_process::rerun_on_loopback() {
        return;
    }
    stops_behind_replies_nobody_reads(|source, config| {
        driven_with(DriverKind::Reactor)(source, config)
    });
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_stops_behind_replies_nobody_reads() {
    if own_process::rerun_on_loopback() {
        return;
    }
    stops_behind_replies_nobody_reads(super::read_race::driven_by_tokio_with);
}
