//! A connection reads on while the replies to a client's requests wait behind
//! large ones the client has not read, up to a limit, over every driver.

use std::net::SocketAddr;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc::{Receiver, Sender, TryRecvError, channel};
use std::sync::{Arc, OnceLock};
use std::time::{Duration, Instant};

use epics_base_rs::types::RecordName;
use epics_libcom_rs::runtime::time::deadline_from_now;
use fact_budget::FACT_BUDGET;

use super::read_race::{Client, Driven, driven_with_buffers, nt_scalar, op_reply};
use crate::codec::PvaCodec;
use crate::proto::{BitSet, Command, PvaHeader};
use crate::pv_request::{PvRequestExpr, build_pv_request_value_only};
use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, TypedScalarArray};
use crate::server_native::blocking::tests::isolated_config;
use crate::server_native::config::PvaServerConfig;
use crate::server_native::driver::DriverKind;
use crate::server_native::peers::PeerRegistry;
use crate::server_native::source::{
    AccessChecked, ChannelContext, ChannelControl, ChannelInvalidator, ChannelSource, DynSource,
    MonitorStream, OpError, PutSink,
};
use crate::server_native::tcp::{
    CREATE_CHANNEL_QUEUE_DEPTH, CREATE_CHANNEL_RESOLVE_CONCURRENCY, LOOP_REPLIES_BYTES,
    LOOP_REPLY_COST,
};
use crate::server_native::{SharedPV, SharedSource};

/// Of the array "large": each of its replies is more than the connection's send
/// budget. The sockets of a client that reads nothing may still take one whole.
const WIDTH: usize = 16_000;

fn array_desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalarArray:1.0".into(),
        fields: vec![("value".into(), FieldDesc::ScalarArray(ScalarType::Double))].into(),
    }
}

fn array() -> PvField {
    let mut array = PvStructure::new("epics:nt/NTScalarArray:1.0");
    let value = TypedScalarArray::Double(vec![0.0; WIDTH].into());
    array
        .fields
        .push(("value".into(), PvField::ScalarArrayTyped(value)));
    PvField::Structure(array)
}

/// What the client sends behind its GETs of the array.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Asked {
    GetInit,
    PutInit,
    MonitorInit,
    CreateChannel,
    Search,
    GetField,
    DestroyChannel,
    DestroyMonitored,
}

const ASKED: [Asked; 8] = [
    Asked::GetInit,
    Asked::PutInit,
    Asked::MonitorInit,
    Asked::CreateChannel,
    Asked::Search,
    Asked::GetField,
    Asked::DestroyChannel,
    Asked::DestroyMonitored,
];

/// The IOIDs behind those of the GETs of the array, the CIDs and what a
/// SEARCH is known by.
const SMALL_GET: u32 = 50;
const PUT: u32 = 51;
const NEW: u32 = 52;
const MONITOR: u32 = 53;
const LARGE: u32 = 2;
const OTHER: u32 = 3;
const CREATED: u32 = 4;
const SEARCHED: u32 = 5;

/// After which the server gives a client up that takes nothing.
const STALL: Duration = Duration::from_secs(3);

/// A reply as its command, the id of its request and whether it grants it.
fn told((command, body): (u8, Vec<u8>)) -> (u8, u32, bool) {
    let id = |at: usize| u32::from_le_bytes(body[at..at + 4].try_into().expect("an id"));
    let granted = |at: usize| body[at] == 0xff;
    if command == Command::SearchResponse.code() {
        // The one name it found is its last.
        (command, id(body.len() - 4), true)
    } else if command == Command::CreateChannel.code() {
        (command, id(0), granted(8))
    } else if command == Command::GetField.code() {
        (command, id(0), granted(4))
    } else if command == Command::DestroyChannel.code() {
        (command, id(4), true)
    } else if command == Command::Message.code() {
        (command, id(0), true)
    } else {
        let (ioid, _, ok) = op_reply(&body);
        (command, ioid, ok)
    }
}

/// The client sends `asked` and a PUT behind `ahead` GETs of the array and
/// reads nothing until the PUT is carried out.
fn reads_on(addr: SocketAddr, puts: &Receiver<()>, ahead: u32, small_get: bool, asked: Asked) {
    let case = format!("{ahead} large replies, a small GET {small_get}, {asked:?}");
    let mut client = Client::connect_small(addr);
    let (large, other) = (client.create(LARGE, "large"), client.create(OTHER, "other"));
    let (codec, req, dut) = (
        PvaCodec::new(),
        build_pv_request_value_only(false),
        client.sid,
    );
    let mut opens = vec![
        codec.build_get_init(dut, SMALL_GET, &req),
        codec.build_put_init(dut, PUT, &req),
    ];
    opens.extend((1..=ahead).map(|ioid| codec.build_get_init(large, ioid, &req)));
    if asked == Asked::DestroyMonitored {
        opens.push(codec.build_monitor_init(other, MONITOR, &req, None));
    }
    for open in opens {
        client.send(&open);
        assert!(told(client.next()).2, "{case}");
    }
    if asked == Asked::DestroyMonitored {
        client.send(&codec.build_monitor_start(other, MONITOR));
        assert_eq!(client.next().0, Command::Monitor.code(), "{case}");
    }

    (1..=ahead).for_each(|ioid| client.send(&codec.build_get(large, ioid)));
    // The first is being written.
    client.stream.peek(&mut [0]).expect("a reply");
    if small_get {
        client.send(&codec.build_get(dut, SMALL_GET));
    }
    client.send(&match asked {
        Asked::GetInit => codec.build_get_init(dut, NEW, &req),
        Asked::PutInit => codec.build_put_init(dut, NEW, &req),
        Asked::MonitorInit => codec.build_monitor_init(dut, NEW, &req, None),
        Asked::CreateChannel => codec.build_create_channel(CREATED, "dut"),
        Asked::Search => codec.build_search(1, SEARCHED, "dut", [0; 4], 0, true),
        Asked::GetField => codec.build_get_field(dut, NEW, ""),
        Asked::DestroyChannel | Asked::DestroyMonitored => {
            codec.build_destroy_channel(other, OTHER)
        }
    });
    let value = [&[1, 0b10][..], &2f64.to_le_bytes()].concat();
    client.send(&codec.build_put(dut, PUT, &value));
    assert_eq!(puts.recv_timeout(FACT_BUDGET), Ok(()), "{case}");

    let (reply, in_line) = match asked {
        Asked::GetInit => ((Command::Get, NEW), true),
        Asked::PutInit => ((Command::Put, NEW), true),
        Asked::MonitorInit => ((Command::Monitor, NEW), true),
        Asked::CreateChannel => ((Command::CreateChannel, CREATED), false),
        Asked::Search => ((Command::SearchResponse, SEARCHED), false),
        Asked::GetField => ((Command::GetField, NEW), false),
        Asked::DestroyChannel | Asked::DestroyMonitored => ((Command::DestroyChannel, OTHER), true),
    };
    let coded = |(command, id): (Command, u32)| (command.code(), id, true);
    // A GET takes its place once there is room to read: the later may go ahead.
    let small_get = small_get.then_some(SMALL_GET);
    let gets: Vec<_> = (1..=ahead)
        .chain(small_get)
        .map(|ioid| coded((Command::Get, ioid)))
        .collect();
    let mut rest = [reply, (Command::Put, PUT)].map(coded);
    let replies: Vec<_> = (0..gets.len() + rest.len())
        .map(|_| told(client.next()))
        .collect();
    assert_eq!(replies[0], gets[0], "{case}");
    let (answers, mut others): (Vec<_>, Vec<_>) =
        replies.into_iter().partition(|told| gets.contains(told));
    assert_eq!(answers, gets, "{case}");
    if !in_line {
        rest.sort();
        others.sort();
    }
    assert_eq!(others, rest, "{case}");
    if asked == Asked::MonitorInit {
        client.send(&codec.build_monitor_start(dut, NEW));
        let (command, event) = client.next();
        assert_eq!(command, Command::Monitor.code(), "{case}");
        assert_eq!(op_reply(&event).0, NEW, "{case}");
        assert_eq!(event[4], 0, "{case}: no event");
    }
}

fn a_put_is_read_behind_replies_that_wait<S>(
    serve: impl FnOnce(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    let (put, puts) = channel();
    let source = SharedSource::new();
    let large = SharedPV::build_mailbox();
    large.open(array_desc(), array()).expect("open");
    source.add("large", large);
    let small = FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    };
    for name in ["dut", "other"] {
        let pv = SharedPV::new();
        pv.open(small.clone(), nt_scalar(1.0)).expect("open");
        let put = put.clone();
        pv.on_put(move |_, _| put.send(()).map_err(|gone| gone.to_string()));
        source.add(name, pv);
    }
    let (_server, addr) = serve(Arc::new(source), isolated_config(), Some(4096));
    for ahead in [1, 2, 3, 5] {
        for small_get in [false, true] {
            for asked in ASKED {
                reads_on(addr, &puts, ahead, small_get, asked);
            }
        }
    }
}

/// "large", and "wide", whose type takes 20 KB of a reply to an INIT. "absent"
/// is not served, "untyped" has no type and "stuck" opens no PUT or MONITOR.
struct Wide {
    /// The PUT INITs, each of which leaves a message.
    opened: AtomicUsize,
    /// The questions for "absent", and for the type of "untyped".
    asked: AtomicUsize,
    /// From when on neither is counted: once the server gives its writer up, the
    /// read loop may still answer what it has got.
    until: OnceLock<Instant>,
    put: parking_lot::Mutex<Sender<()>>,
    peers: OnceLock<Arc<PeerRegistry>>,
    closed: parking_lot::Mutex<Sender<u64>>,
}

fn wide_desc() -> FieldDesc {
    let field = |at| {
        let name = format!("a_member_with_a_rather_long_name_{at:04}");
        (name, FieldDesc::Scalar(ScalarType::Double))
    };
    FieldDesc::Structure {
        struct_id: "wide_t".into(),
        fields: [("value".into(), FieldDesc::Scalar(ScalarType::Double))]
            .into_iter()
            .chain((0..500).map(field))
            .collect::<Vec<_>>()
            .into(),
    }
}

impl Wide {
    /// It, its PUTs and, as a channel to "wide" ends, the bytes that the writer of
    /// the one peer has got rid of.
    fn new() -> (Arc<Self>, Receiver<()>, Receiver<u64>) {
        let ((put, puts), (closed, over)) = (channel(), channel());
        let source = Self {
            opened: AtomicUsize::new(0),
            asked: AtomicUsize::new(0),
            until: OnceLock::new(),
            put: parking_lot::Mutex::new(put),
            peers: OnceLock::new(),
            closed: parking_lot::Mutex::new(closed),
        };
        (Arc::new(source), puts, over)
    }

    fn count(&self, one: &AtomicUsize) -> usize {
        let over = |until: &Instant| Instant::now() >= *until;
        let counts = !self.until.get().is_some_and(over);
        one.fetch_add(counts.into(), Ordering::Relaxed)
    }
}

impl ChannelSource for Wide {
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        let absent = name == b"absent";
        if absent {
            self.count(&self.asked);
        }
        !absent
    }
    async fn get_introspection(&self, name: &[u8]) -> Option<FieldDesc> {
        match name {
            b"large" => Some(array_desc()),
            b"untyped" => {
                self.count(&self.asked);
                None
            }
            _ => Some(wide_desc()),
        }
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(array())
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Ok(())
    }
    async fn put_delta_checked(
        &self,
        _: AccessChecked,
        _: Arc<FieldDesc>,
        _: BitSet,
        _: &PvField,
        _: ChannelContext,
    ) -> Result<(), OpError> {
        let _ = self.put.lock().send(());
        Ok(())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn subscribe(&self, name: &[u8]) -> Option<MonitorStream<PvField>> {
        if name == b"stuck" {
            std::future::pending::<()>().await;
        }
        None
    }
    async fn open_put(
        &self,
        checked: AccessChecked,
        _: Arc<FieldDesc>,
        ctx: ChannelContext,
    ) -> Result<Option<Box<dyn PutSink>>, OpError> {
        let nth = self.count(&self.opened);
        ctx.log.warn(format!("opened {nth}"));
        if checked.pv_name().as_ref() == b"stuck" {
            std::future::pending::<()>().await;
        }
        Ok(None)
    }
    fn notify_channel_close(&self, name: &[u8], _: &ChannelContext, _: &ChannelControl) {
        if name == b"wide" {
            let peers = self.peers.get().map(|peers| peers.snapshot());
            let written = peers.map_or(0, |peers| peers[0].1.bytes_out);
            let _ = self.closed.lock().send(written);
        }
    }
}

/// What the server and what the source have to say of an INIT comes with its
/// reply: nothing between them, also not of another request of its IOID, and no
/// word of an INIT that gets none.
fn a_message_comes_with_its_init<S>(
    serve: impl FnOnce(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    let (_server, addr) = serve(Wide::new().0, isolated_config(), Some(4096));
    let mut client = Client::connect_small(addr);
    let (large, wide) = (client.create(LARGE, "large"), client.create(OTHER, "wide"));
    let stuck = client.create(CREATED, "stuck");
    let (codec, req) = (PvaCodec::new(), build_pv_request_value_only(false));
    let expr = PvRequestExpr::parse("record[queueSize=none]").expect("a pvRequest");
    let unusable = expr.encode(false);
    client.send(&codec.build_get_init(large, 1, &req));
    assert!(told(client.next()).2);
    client.send(&codec.build_get(large, 1));
    client.stream.peek(&mut [0]).expect("a reply");
    for frame in [
        codec.build_put_init(stuck, 2, &req),
        codec.build_destroy_request(stuck, 2),
        codec.build_monitor_init(stuck, 2, &unusable, None),
        codec.build_destroy_request(stuck, 2),
        codec.build_put_init(wide, 2, &req),
        codec.build_destroy_request(wide, 2),
        codec.build_get_field(wide, 2, ""),
        codec.build_put_init(wide, 2, &req),
        codec.build_monitor_init(wide, 3, &unusable, None),
        codec.build_put_init(wide, 4, &req),
    ] {
        client.send(&frame);
    }
    let mut got = Vec::new();
    for _ in 0..10 {
        let (command, body) = client.next();
        let text = (command == Command::Message.code() && body[4] == 1)
            .then(|| String::from_utf8_lossy(&body[6..]).into_owned())
            .filter(|text| text.starts_with("opened"));
        got.push((command, told((command, body)).1, text));
    }
    let field = got
        .iter()
        .position(|(command, ..)| *command == Command::GetField.code());
    let field = field.expect("the type");
    assert_ne!(got[field - 1].0, Command::Message.code(), "{got:?}");
    got.remove(field);
    let all = [
        (Command::Get, 1, None),
        (Command::Message, 2, Some("opened 1")),
        (Command::Put, 2, None),
        (Command::Message, 2, Some("opened 2")),
        (Command::Put, 2, None),
        (Command::Message, 3, None),
        (Command::Monitor, 3, None),
        (Command::Message, 4, Some("opened 3")),
        (Command::Put, 4, None),
    ];
    let all = all.map(|(command, id, text)| (command.code(), id, text.map(String::from)));
    assert_eq!(got, all);
}

/// A reply behind no read that found the writer's queue full waits in the line.
/// One of a later request finds room there, and leaves after it.
fn a_reply_leaves_after_those_that_wait<S>(
    serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    const TYPES: std::ops::Range<u32> = 10..16;
    const PUTS: [u32; 2] = [20, 21];
    for asked in [
        Asked::GetInit,
        Asked::CreateChannel,
        Asked::Search,
        Asked::GetField,
        Asked::DestroyChannel,
    ] {
        let config = PvaServerConfig {
            write_queue_depth: 1,
            ..isolated_config()
        };
        let (source, puts, _over) = Wide::new();
        let (_server, addr) = serve(source, config, Some(4096));
        let mut client = Client::connect_small(addr);
        let (large, wide) = (client.create(LARGE, "large"), client.create(OTHER, "wide"));
        let other = client.create(CREATED, "wide");
        let (codec, req) = (PvaCodec::new(), build_pv_request_value_only(false));
        client.send(&codec.build_get_init(large, 1, &req));
        assert!(told(client.next()).2);
        for ioid in PUTS {
            client.send(&codec.build_put_init(wide, ioid, &req));
            assert_eq!(told(client.next()).0, Command::Message.code());
            assert!(told(client.next()).2);
        }
        let put = |client: &mut Client, ioid| {
            client.send(&codec.build_put(wide, ioid, &[0]));
            assert_eq!(puts.recv_timeout(FACT_BUDGET), Ok(()), "{asked:?}");
        };

        client.send(&codec.build_get(large, 1));
        client.stream.peek(&mut [0]).expect("a reply");
        TYPES.for_each(|ioid| client.send(&codec.build_get_field(wide, ioid, "")));
        put(&mut client, PUTS[0]);
        assert_eq!(told(client.next()), (Command::Get.code(), 1, true));
        // The writer has taken the first of them, and its queue is empty.
        client.stream.peek(&mut [0]).expect("a type");
        let (request, reply) = match asked {
            Asked::GetInit => (
                codec.build_get_init(large, NEW, &req),
                (Command::Get.code(), NEW, true),
            ),
            Asked::CreateChannel => (
                codec.build_create_channel(SEARCHED, "large"),
                (Command::CreateChannel.code(), SEARCHED, true),
            ),
            Asked::Search => (
                codec.build_search(1, SEARCHED, "large", [0; 4], 0, true),
                (Command::SearchResponse.code(), SEARCHED, true),
            ),
            Asked::GetField => (
                codec.build_get_field(large, NEW, ""),
                (Command::GetField.code(), NEW, true),
            ),
            _ => (
                codec.build_destroy_channel(other, CREATED),
                (Command::DestroyChannel.code(), CREATED, true),
            ),
        };
        client.send(&request);
        put(&mut client, PUTS[1]);

        let mut owed: Vec<_> = TYPES
            .map(|ioid| (Command::GetField.code(), ioid, true))
            .collect();
        owed.push(reply);
        let mut got: Vec<_> = (0..owed.len() + 2).map(|_| told(client.next())).collect();
        got.retain(|(command, ..)| *command != Command::Put.code());
        assert_eq!(got, owed, "{asked:?}");
    }
}

/// The most replies of `size` bytes that a client which reads nothing can have
/// asked for: those among the `written` bytes, which the sockets and the pump of
/// the blocking driver have taken, those in the room, and the one that waits.
fn most_asked_for(written: u64, size: usize) -> usize {
    written as usize / size + LOOP_REPLIES_BYTES / (size + LOOP_REPLY_COST) + 1
}

/// A client asks without end for what gets the smallest replies and reads none:
/// each takes room for what it is beside its bytes too.
fn a_flood_of_small_replies_is_read_up_to_the_limit<S>(
    serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr, Arc<PeerRegistry>)
    + Sync,
) {
    const REQUESTS: u32 = 40_000;
    let flooded = |asked| {
        let config = PvaServerConfig {
            send_timeout: STALL,
            ..isolated_config()
        };
        let (source, _puts, over) = Wide::new();
        let (_server, addr, peers) = serve(source.clone(), config, Some(4096));
        assert!(source.peers.set(peers).is_ok());
        let mut client = Client::connect_small(addr);
        client.create(OTHER, "wide");
        let untyped = client.create(CREATED, "untyped");
        let codec = PvaCodec::new();
        let request = |id| match asked {
            Asked::GetField => codec.build_get_field(untyped, id, ""),
            Asked::CreateChannel => codec.build_create_channel(id, "absent"),
            _ => {
                let mut search = codec.build_search(id, id, "absent", [0; 4], 0, true);
                // It wants an answer also for a name that is not served.
                search[PvaHeader::SIZE + 4] |= 1;
                search
            }
        };
        client.send(&request(9));
        let size = PvaHeader::SIZE + client.next().1.len();
        let before = source.asked.load(Ordering::Relaxed);
        let flood: Vec<u8> = (10..10 + REQUESTS).flat_map(request).collect();
        source.until.set(deadline_from_now(STALL)).expect("once");
        // The server ends the connection under it.
        let _ = std::io::Write::write_all(&mut client.stream, &flood);
        let written = over.recv_timeout(FACT_BUDGET).expect("the end");
        let read = source.asked.load(Ordering::Relaxed) - before;
        // A name is asked for by a resolver, and its answer waits in a queue of
        // theirs before its reply asks for room.
        let resolved = match asked {
            Asked::CreateChannel => CREATE_CHANNEL_RESOLVE_CONCURRENCY + CREATE_CHANNEL_QUEUE_DEPTH,
            _ => 0,
        };
        let most = most_asked_for(written, size) + resolved;
        assert!(read < REQUESTS as usize, "{asked:?}: all are read");
        assert!(read <= most, "{asked:?}: {read} read, {most} at most");
        assert!(read > most / 2, "{asked:?}: {read} read of {most}");
    };
    std::thread::scope(|scope| {
        for asked in [Asked::GetField, Asked::CreateChannel, Asked::Search] {
            scope.spawn(move || flooded(asked));
        }
    });
}

/// The client sends INITs without end and reads no reply: the server's
/// `send_timeout` ends the connection with no more opened than the limit has
/// room for. The writer's queue holds one, so the others wait in the line.
fn a_flood_of_inits_is_read_up_to_the_limit<S>(
    serve: impl FnOnce(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr, Arc<PeerRegistry>),
) {
    const INITS: u32 = 400;
    let (source, _puts, over) = Wide::new();
    let config = PvaServerConfig {
        send_timeout: STALL,
        write_queue_depth: 1,
        ..isolated_config()
    };
    let (_server, addr, peers) = serve(source.clone(), config, Some(4096));
    assert!(source.peers.set(peers).is_ok());
    let mut client = Client::connect_small(addr);
    let wide = client.create(OTHER, "wide");
    let (codec, req) = (PvaCodec::new(), build_pv_request_value_only(false));
    client.send(&codec.build_put_init(wide, 1, &req));
    // What the source says of an INIT goes with its reply.
    let (_, message) = client.next();
    let (command, body) = client.next();
    let size = 2 * PvaHeader::SIZE + message.len() + body.len();
    assert_eq!(told((command, body)), (Command::Put.code(), 1, true));
    assert!(size > 19_000, "{size} bytes");

    let flood: Vec<u8> = (10..10 + INITS)
        .flat_map(|ioid| codec.build_put_init(wide, ioid, &req))
        .collect();
    source.until.set(deadline_from_now(STALL)).expect("once");
    // The server ends the connection under it.
    let _ = std::io::Write::write_all(&mut client.stream, &flood);
    let written = over.recv_timeout(FACT_BUDGET).expect("the end");
    // The first, whose reply the client has read, is among the written.
    let opened = source.opened.load(Ordering::Relaxed);
    let most = most_asked_for(written, size);
    assert!(opened < INITS as usize, "all are opened");
    assert!(opened <= most, "{opened} opened, {most} at most");
    assert!(opened > most / 2, "{opened} opened of {most}");
}

/// Counts the peers the server reports as each of its channels closes. A PUT is
/// in its hands until `go` says so.
struct Closes {
    peers: OnceLock<Arc<PeerRegistry>>,
    /// The values the server has read.
    values: AtomicUsize,
    closed: parking_lot::Mutex<Sender<(String, usize)>>,
    put: parking_lot::Mutex<Sender<()>>,
    go: parking_lot::Mutex<Receiver<()>>,
    invalidator: OnceLock<ChannelInvalidator>,
}

impl ChannelSource for Closes {
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }
    async fn has_pv(&self, _: &[u8]) -> bool {
        true
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(array_desc())
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        self.values.fetch_add(1, Ordering::Relaxed);
        Some(array())
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Ok(())
    }
    async fn put_delta_checked(
        &self,
        _: AccessChecked,
        _: Arc<FieldDesc>,
        _: BitSet,
        _: &PvField,
        _: ChannelContext,
    ) -> Result<(), OpError> {
        let _ = self.put.lock().send(());
        let _ = self.go.lock().recv_timeout(FACT_BUDGET);
        Ok(())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
    fn set_channel_invalidator(&self, invalidator: ChannelInvalidator) {
        let _ = self.invalidator.set(invalidator);
    }
    fn notify_channel_close(&self, name: &[u8], _: &ChannelContext, _: &ChannelControl) {
        let name = String::from_utf8_lossy(name).into_owned();
        let peers = self.peers.get().map_or(0, |peers| peers.snapshot().len());
        let _ = self.closed.lock().send((name, peers));
    }
}

/// How the channel ends whose connection is dropped over it.
#[derive(Clone, Copy, Debug, PartialEq)]
enum End {
    /// By its client, with an answer waiting for room.
    Asked,
    /// By its server, with an answer waiting for room.
    Revoked,
    /// By its client, with a PUT in the hands of the source.
    AskedOverAPut,
}

/// The IOIDs of the array's GETs over a connection that is dropped.
const GETS: std::ops::Range<u32> = 100..164;

/// The client asks for the array until the server leaves a value unread: that
/// answer waits for room, whatever the sockets and the pump have taken.
fn ask_until_an_answer_waits(client: &mut Client, sid: u32, values: &AtomicUsize) {
    let codec = PvaCodec::new();
    for (ioid, asked) in GETS.zip(1..) {
        client.send(&codec.build_get(sid, ioid));
        let still = deadline_from_now(Duration::from_millis(500));
        while values.load(Ordering::Relaxed) < asked {
            if Instant::now() > still {
                return;
            }
            std::thread::sleep(Duration::from_millis(1));
        }
    }
    panic!("no answer waits: {} values are read", GETS.len());
}

/// A connection dropped while the end of a channel is under way: the source
/// hears of each channel's end once, and of one its client asked for before the
/// report loses the peer.
fn a_dropped_connection_ends_each_channel_once<S>(
    serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr, Arc<PeerRegistry>),
) {
    for end in [End::Asked, End::Revoked, End::AskedOverAPut] {
        let ((closed, closes), (put, puts), (goes, go)) = (channel(), channel(), channel());
        let source = Arc::new(Closes {
            peers: OnceLock::new(),
            values: AtomicUsize::new(0),
            closed: parking_lot::Mutex::new(closed),
            put: parking_lot::Mutex::new(put),
            go: parking_lot::Mutex::new(go),
            invalidator: OnceLock::new(),
        });
        let (_server, addr, peers) = serve(source.clone(), isolated_config(), Some(4096));
        assert!(source.peers.set(peers.clone()).is_ok());
        let mut client = Client::connect_small(addr);
        let ended = client.create(LARGE, "ended");
        let (codec, req) = (PvaCodec::new(), build_pv_request_value_only(false));
        let mut asks = vec![codec.build_put_init(ended, PUT, &req)];
        asks.extend(GETS.map(|ioid| codec.build_get_init(ended, ioid, &req)));
        for ask in asks {
            client.send(&ask);
            assert!(told(client.next()).2, "{end:?}");
        }
        if end == End::AskedOverAPut {
            client.send(&codec.build_put(ended, PUT, &[0]));
            assert_eq!(puts.recv_timeout(FACT_BUDGET), Ok(()));
        } else {
            ask_until_an_answer_waits(&mut client, ended, &source.values);
        }
        if end == End::Revoked {
            let invalidator = source.invalidator.get().expect("the server's");
            invalidator.publish(["ended".into()].into());
        } else {
            client.send(&codec.build_destroy_channel(ended, LARGE));
        }
        drop(client);
        let _ = goes.send(());
        let mut told = [(); 2].map(|_| closes.recv_timeout(FACT_BUDGET).expect("a close"));
        let deadline = deadline_from_now(FACT_BUDGET);
        while !peers.snapshot().is_empty() {
            assert!(Instant::now() < deadline, "{end:?}: the peer stays");
            std::thread::sleep(Duration::from_millis(1));
        }
        assert_eq!(closes.try_recv(), Err(TryRecvError::Empty), "{end:?}");
        told.sort();
        // The connection does not wait for the end of a channel that its server
        // took away.
        if end == End::Revoked {
            told[1].1 = 1;
        }
        let once = ["dut", "ended"].map(|name| (String::from(name), 1));
        assert_eq!(told, once, "{end:?}");
    }
}

#[test]
fn the_blocking_driver_reads_on_behind_replies_that_wait() {
    a_put_is_read_behind_replies_that_wait(driven_with_buffers(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_reads_on_behind_replies_that_wait() {
    a_put_is_read_behind_replies_that_wait(driven_with_buffers(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_reads_on_behind_replies_that_wait() {
    a_put_is_read_behind_replies_that_wait(super::read_race::driven_by_tokio_with_buffers);
}

fn driven_and_peers(
    kind: DriverKind,
) -> impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (Driven, SocketAddr, Arc<PeerRegistry>) {
    move |source, config, buffer| {
        let (server, addr) = driven_with_buffers(kind)(source, config, buffer);
        let peers = server.peers();
        (server, addr, peers)
    }
}

#[test]
fn the_blocking_driver_ends_each_channel_of_a_dropped_connection_once() {
    a_dropped_connection_ends_each_channel_once(driven_and_peers(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_ends_each_channel_of_a_dropped_connection_once() {
    a_dropped_connection_ends_each_channel_once(driven_and_peers(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_ends_each_channel_of_a_dropped_connection_once() {
    a_dropped_connection_ends_each_channel_once(super::read_race::tokio_and_peers);
}

#[test]
fn the_blocking_driver_reads_a_flood_of_inits_up_to_the_limit() {
    a_flood_of_inits_is_read_up_to_the_limit(driven_and_peers(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_reads_a_flood_of_inits_up_to_the_limit() {
    a_flood_of_inits_is_read_up_to_the_limit(driven_and_peers(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_reads_a_flood_of_inits_up_to_the_limit() {
    a_flood_of_inits_is_read_up_to_the_limit(super::read_race::tokio_and_peers);
}

#[test]
fn the_blocking_driver_keeps_a_message_with_its_init() {
    a_message_comes_with_its_init(driven_with_buffers(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_keeps_a_message_with_its_init() {
    a_message_comes_with_its_init(driven_with_buffers(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_keeps_a_message_with_its_init() {
    a_message_comes_with_its_init(super::read_race::driven_by_tokio_with_buffers);
}

#[test]
fn the_blocking_driver_lets_no_reply_pass_those_that_wait() {
    a_reply_leaves_after_those_that_wait(driven_with_buffers(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_lets_no_reply_pass_those_that_wait() {
    a_reply_leaves_after_those_that_wait(driven_with_buffers(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_lets_no_reply_pass_those_that_wait() {
    a_reply_leaves_after_those_that_wait(super::read_race::driven_by_tokio_with_buffers);
}

#[test]
fn the_blocking_driver_reads_a_flood_of_small_requests_up_to_the_limit() {
    a_flood_of_small_replies_is_read_up_to_the_limit(driven_and_peers(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_reads_a_flood_of_small_requests_up_to_the_limit() {
    a_flood_of_small_replies_is_read_up_to_the_limit(driven_and_peers(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_reads_a_flood_of_small_requests_up_to_the_limit() {
    a_flood_of_small_replies_is_read_up_to_the_limit(super::read_race::tokio_and_peers);
}
