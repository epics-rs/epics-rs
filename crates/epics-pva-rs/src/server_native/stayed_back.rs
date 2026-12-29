//! A large update that stays back for an answer, over every driver: the client
//! gets what it would have got without the answer.

use std::io::Cursor;
use std::net::SocketAddr;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::time::Instant;

use epics_base_rs::server::access_security::{AccessChecked, AccessGate};
use epics_base_rs::types::RecordName;
use epics_libcom_rs::runtime::time::deadline_from_now;
use fact_budget::FACT_BUDGET;
use parking_lot::Mutex;
use tokio::sync::mpsc;

use super::blocking::tests::isolated_config;
use super::crossed_exec::op;
use super::generated_orders::any_of;
use super::read_race::{Client, driven_with_buffers, op_reply};
use crate::codec::PvaCodec;
use crate::proto::{BitSet, ByteOrder, Command};
use crate::pv_request::{PvRequestBuilder, build_pv_request_fields, build_pv_request_pipeline};
use crate::pvdata::encode::{
    TypeCache, decode_pv_field_with_bitset_cached, encode_pv_field_with_bitset,
};
use crate::pvdata::{
    FieldDesc, PvField, PvStructure, RpcReply, ScalarType, ScalarValue, TypedScalarArray,
};
use crate::server_native::config::PvaServerConfig;
use crate::server_native::driver::DriverKind;
use crate::server_native::shared_pv::{MonitorRing, SquashTail};
use crate::server_native::source::{
    ChannelContext, ChannelSource, DynSource, MonitorStream, OpError, RawMonitorEvent,
};
use crate::test_alloc::large;

const LE: ByteOrder = ByteOrder::Little;
/// The PVs of one large update and of `TICKS` small ones, which together may go
/// ahead of an answer.
const FRAME: &str = "frame";
const TICK: &str = "tick";
const TICKS: u32 = 10;
/// The large one that stays back: a `raw` one has its updates encoded already,
/// and a `ring` one keeps each monitor's queue, of `QUEUE`, itself.
const IMAGES: [&str; 4] = ["ring", "raw ring", "stream", "raw stream"];
const QUEUE: usize = 4;
/// Those of them whose updates the server encodes.
const DECODED: [&str; 2] = ["ring", "stream"];
/// The ioids: of the monitors of `FRAME`, the image and `TICK`, and of the RPCs.
/// An op with an answer in the line may run no other.
const IOIDS: [u32; 3] = [1, 2, 3];
const IMAGE: u32 = IOIDS[1];
const FILLS: [u32; 2] = [4, 5];
const CALL: u32 = 6;
const LATER: u32 = 7;
/// The bytes of an answer, first and at most.
const ANSWER: [usize; 2] = [256 << 10, 16 << 20];
/// The rounds of a test in which the image stayed back.
const STAYS: usize = 3;

fn desc() -> FieldDesc {
    let fields = vec![
        ("value".into(), FieldDesc::ScalarArray(ScalarType::Double)),
        ("any".into(), FieldDesc::Variant),
        ("still".into(), FieldDesc::Scalar(ScalarType::Double)),
    ];
    FieldDesc::Structure {
        struct_id: "image_t".into(),
        fields: fields.into(),
    }
}

/// `any` has a type of its own in each.
fn image(bytes: usize, post: f64) -> PvField {
    let elements = TypedScalarArray::Double(vec![post; bytes / 8].into());
    let mut value = PvStructure::new("image_t");
    value.set("value", PvField::ScalarArrayTyped(elements));
    value.set("any", any_of(post));
    value.set("still", PvField::Scalar(ScalarValue::Double(0.0)));
    PvField::Structure(value)
}

fn posted(name: &[u8], post: f64) -> PvField {
    let bytes = if name == TICK.as_bytes() {
        20_000
    } else {
        large::SIZE
    };
    image(bytes, post)
}

/// `value` and `any` as an upstream sent them, which had lost one of `value`.
fn posted_raw(name: &[u8], post: f64) -> RawMonitorEvent {
    let byte_order = match name.ends_with(b"ring") {
        true => ByteOrder::Big,
        false => LE,
    };
    let [mut changed, mut overrun] = [BitSet::new(), BitSet::new()];
    [1, 2].into_iter().for_each(|bit| changed.set(bit));
    overrun.set(1);
    let mut body = changed.encode(byte_order);
    let value = posted(name, post);
    encode_pv_field_with_bitset(&value, &desc(), &changed, 0, byte_order, &mut body)
        .expect("it fits");
    body.extend(overrun.encode(byte_order));
    RawMonitorEvent {
        body_bytes: body.into(),
        byte_order,
        type_changed: false,
        rights_changed: false,
        intro: Some(Arc::new(desc())),
    }
}

struct Monitor {
    name: Vec<u8>,
    post: Box<dyn Fn(f64) + Send>,
    queued: Box<dyn Fn() -> usize + Send>,
}

struct Images {
    monitors: Mutex<Vec<Monitor>>,
    served: std::sync::mpsc::Sender<()>,
    gate: AccessGate,
    denies_images: AtomicBool,
    fill: AtomicUsize,
}

impl ChannelSource for Images {
    fn access(&self) -> &AccessGate {
        &self.gate
    }
    async fn revalidate_read(&self, name: &[u8], _: ChannelContext) -> Option<AccessChecked> {
        let is_image = IMAGES.iter().any(|image| image.as_bytes() == name);
        if is_image && self.denies_images.load(Ordering::Relaxed) {
            return None;
        }
        Some(self.gate.check(name, "", "", "", "").await)
    }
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
        Some(image(8, 0.0))
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Err(OpError::failed("read only"))
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        false
    }
    async fn subscribe(&self, name: &[u8]) -> Option<MonitorStream<PvField>> {
        Some(self.monitor(name, posted))
    }
    async fn subscribe_raw(&self, name: &[u8]) -> Option<MonitorStream<RawMonitorEvent>> {
        name.starts_with(b"raw")
            .then(|| self.monitor(name, posted_raw))
    }
    async fn rpc_checked(
        &self,
        _: AccessChecked,
        _: FieldDesc,
        _: PvField,
        _: ChannelContext,
    ) -> Result<RpcReply, OpError> {
        let _ = self.served.send(());
        let fill = self.fill.load(Ordering::Relaxed);
        Ok(RpcReply::Value(desc(), image(fill, 0.0)))
    }
}

impl Images {
    fn monitor<T: SquashTail + Send + 'static>(
        &self,
        name: &[u8],
        update: fn(&[u8], f64) -> T,
    ) -> MonitorStream<T> {
        let of = name.to_vec();
        let (monitor, stream) = if name.ends_with(b"stream") {
            let (tx, rx) = mpsc::channel(2 * QUEUE);
            let post = {
                let tx = tx.clone();
                Box::new(move |post| assert!(tx.try_send(update(&of, post)).is_ok()))
                    as Box<dyn Fn(f64) + Send>
            };
            let queued = Box::new(move || tx.max_capacity() - tx.capacity())
                as Box<dyn Fn() -> usize + Send>;
            ((post, queued), rx.into())
        } else {
            let limit = if name == TICK.as_bytes() { 64 } else { QUEUE };
            let (tx, ring) = MonitorRing::bounded(limit);
            let tx = Arc::new(tx);
            let post = {
                let tx = tx.clone();
                Box::new(move |post| assert!(tx.post(update(&of, post), false)))
                    as Box<dyn Fn(f64) + Send>
            };
            let queued = Box::new(move || tx.queued()) as Box<dyn Fn() -> usize + Send>;
            ((post, queued), MonitorStream::Ring(ring))
        };
        let (post, queued) = monitor;
        self.monitors.lock().push(Monitor {
            name: name.to_vec(),
            post,
            queued,
        });
        stream
    }

    fn post(&self, name: &str, post: f64) {
        for monitor in self.monitors.lock().iter() {
            if monitor.name == name.as_bytes() {
                (monitor.post)(post);
            }
        }
    }

    /// Wait until no monitor of `name` has one queued.
    fn taken(&self, name: &str) {
        let deadline = deadline_from_now(FACT_BUDGET);
        let queued = |monitor: &Monitor| monitor.name == name.as_bytes() && (monitor.queued)() > 0;
        while self.monitors.lock().iter().any(queued) {
            assert!(Instant::now() < deadline, "{name} has no turn");
            std::thread::yield_now();
        }
    }

    fn end(&self, name: &str) {
        let mut monitors = self.monitors.lock();
        monitors.retain(|monitor| monitor.name != name.as_bytes());
    }

    fn deny_images(&self, denies: bool) {
        self.denies_images.store(denies, Ordering::Relaxed);
        self.gate.bump_acl_version();
    }
}

/// What the monitor of the image asks for.
#[derive(Clone, Copy)]
enum Asks {
    Every,
    Window(u32),
    /// Every other one.
    Filtered,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Got {
    Update(u32, f64),
    End(u32),
    Closed,
    Answer,
}

/// A client that takes few bytes it has not read, with a monitor of `FRAME`, one
/// of an image and one of `TICK`, each past its first value.
struct Viewer {
    client: Client,
    image: &'static str,
    sids: [u32; 3],
    types: TypeCache,
}

impl Viewer {
    fn open(addr: SocketAddr, image: &'static str, asks: Asks) -> Self {
        let (mut client, codec) = (Client::connect_small(addr), PvaCodec::new());
        let sids = [(2, FRAME), (3, image), (4, TICK)].map(|(cid, pv)| client.create(cid, pv));
        let fields = ["value", "any", "still"];
        let req = build_pv_request_fields(&fields, false);
        for (ioid, sid) in IOIDS.into_iter().zip(sids) {
            let asks = if ioid == IMAGE { asks } else { Asks::Every };
            let (req, window) = match asks {
                Asks::Every => (req.clone(), None),
                Asks::Window(window) => {
                    let req = build_pv_request_pipeline(&fields, QUEUE as u32, false);
                    (req, Some(window))
                }
                Asks::Filtered => {
                    let all = PvRequestBuilder::new().record("_filter", r#"{"dec":{"n":2}}"#);
                    let req = fields.iter().fold(all, |req, field| req.field(*field));
                    (req.build().encode(false), None)
                }
            };
            client.send(&codec.build_monitor_init(sid, ioid, &req, window));
            let init = op_reply(&client.reply(Command::Monitor));
            assert_eq!(init, (ioid, 0x08, true));
        }
        for call in FILLS.into_iter().chain([CALL, LATER]) {
            client.send(&op(Command::Rpc, client.sid, call, 0x08, &[&req]));
            assert_eq!(op_reply(&client.reply(Command::Rpc)), (call, 0x08, true));
        }
        for (ioid, sid) in IOIDS.into_iter().zip(sids) {
            client.send(&codec.build_monitor_start(sid, ioid));
        }
        let mut viewer = Viewer {
            client,
            image,
            sids,
            types: TypeCache::default(),
        };
        let mut firsts = [0; 3].map(|_| viewer.next().0);
        firsts.sort_by_key(|got| match got {
            Got::Update(ioid, _) => *ioid,
            _ => 0,
        });
        assert_eq!(firsts, [1, 2, 3].map(|ioid| Got::Update(ioid, 0.0)));
        viewer
    }

    /// The next message but an answer of `FILLS`, and its body.
    fn next(&mut self) -> (Got, Vec<u8>) {
        let (command, body) = self.client.next();
        let (ioid, subcmd, ok) = op_reply(&body);
        if command == Command::Rpc.code() {
            assert_eq!((subcmd, ok), (0, true));
            return match FILLS.contains(&ioid) {
                true => self.next(),
                false => (Got::Answer, body),
            };
        }
        if command == Command::DestroyChannel.code() {
            return (Got::Closed, body);
        }
        assert_eq!(command, Command::Monitor.code());
        if subcmd == 0x10 {
            return (Got::End(ioid), body);
        }
        let mut rest = Cursor::new(&body[5..]);
        let changed = BitSet::decode(&mut rest, LE).expect("a bitset");
        let (desc, types) = (desc(), &mut self.types);
        let value = decode_pv_field_with_bitset_cached(&desc, &changed, 0, &mut rest, LE, types);
        let PvField::Structure(value) = value.expect("a value") else {
            panic!("no structure");
        };
        let Some(PvField::ScalarArrayTyped(TypedScalarArray::Double(elements))) =
            value.get_field("value")
        else {
            panic!("no array");
        };
        let post = elements[0];
        assert!(elements.iter().all(|element| *element == post));
        assert_eq!(value.get_field("any"), Some(&any_of(post)));
        BitSet::decode(&mut rest, LE).expect("a bitset");
        assert_eq!(rest.position(), rest.get_ref().len() as u64);
        (Got::Update(ioid, post), body)
    }

    fn call(&mut self, call: u32) {
        let request = build_pv_request_fields(&["value"], false);
        let sid = self.client.sid;
        self.client
            .send(&op(Command::Rpc, sid, call, 0x00, &[&request]));
    }

    /// Up to the answer of one more RPC.
    fn rest(&mut self) -> Vec<Got> {
        self.call(CALL);
        let mut got = Vec::new();
        while got.last() != Some(&Got::Answer) {
            got.push(self.next().0);
        }
        got
    }
}

struct Scene<S> {
    _server: S,
    addr: SocketAddr,
    source: Arc<Images>,
    served: std::sync::mpsc::Receiver<()>,
    deadline: Instant,
}

impl<S> Scene<S> {
    fn start(
        serve: &impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
    ) -> Self {
        let (tx, served) = std::sync::mpsc::channel();
        let source = Arc::new(Images {
            monitors: Mutex::default(),
            served: tx,
            gate: AccessGate::open(),
            denies_images: AtomicBool::new(false),
            fill: AtomicUsize::new(ANSWER[0]),
        });
        let (server, addr) = serve(source.clone(), isolated_config(), Some(4096));
        Scene {
            _server: server,
            addr,
            source,
            served,
            deadline: deadline_from_now(FACT_BUDGET),
        }
    }

    /// An RPC that has run.
    fn call(&self, viewer: &mut Viewer, call: u32) {
        viewer.call(call);
        self.served.recv_timeout(FACT_BUDGET).expect("an RPC runs");
    }

    /// Whether the image stayed back, as `seen` by the test. If not, the sockets
    /// have taken what was to fill the line.
    fn stays(&self, seen: bool) -> usize {
        if !seen {
            let fill = self.source.fill.load(Ordering::Relaxed);
            let more = ANSWER[1].min(2 * fill);
            self.source.fill.store(more, Ordering::Relaxed);
        }
        usize::from(seen)
    }

    /// An update of `FRAME`, those of the image and the ones of `TICK`, then an RPC
    /// that has run. The client has read none of them. One answer fills the line ahead
    /// of `FRAME`. Another holds it behind the small ones: some sockets take whatever
    /// is written at once as long as they are not full.
    fn ask(&self, viewer: &mut Viewer, round: u32, images: &[f64]) {
        assert!(Instant::now() < self.deadline, "the image never stays back");
        self.call(viewer, FILLS[0]);
        let begun = viewer.client.stream.peek(&mut [0]);
        assert_eq!(begun.expect("an answer"), 1);
        self.source.post(FRAME, round.into());
        images
            .iter()
            .for_each(|post| self.source.post(viewer.image, *post));
        for tick in 1..=TICKS {
            self.source.post(TICK, (round * TICKS + tick).into());
        }
        self.call(viewer, FILLS[1]);
        self.call(viewer, CALL);
    }

    /// The same with `image` alone, up to where the client has read `FRAME` and
    /// the image has had its turn, while the answers hold the line up.
    fn ask_and_take(&self, viewer: &mut Viewer, round: u32, image: f64) {
        self.ask(viewer, round, &[image]);
        assert_eq!(viewer.next().0, Got::Update(IOIDS[0], round.into()));
        self.source.taken(viewer.image);
    }
}

/// The images in `got`, and whether the first of them stayed back. The answer
/// has all the small ones ahead of it.
fn images(got: &[Got]) -> (Vec<f64>, bool) {
    let answer = got.iter().position(|got| *got == Got::Answer);
    let answer = answer.expect("an answer");
    let of = |ioid: u32| move |got: &Got| matches!(got, Got::Update(of, _) if *of == ioid);
    assert!(!got[answer..].iter().any(of(IOIDS[2])), "{got:?}");
    let first = got.iter().position(of(IMAGE));
    let posts = got.iter().filter_map(|got| match got {
        Got::Update(IMAGE, post) => Some(*post),
        _ => None,
    });
    (posts.collect(), first.is_none_or(|first| first > answer))
}

/// Byte for byte what a client without RPCs gets.
fn it_is_what_it_was<S>(
    serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    for image in IMAGES {
        let scene = Scene::start(&serve);
        let [mut viewer, mut other] = [0; 2].map(|_| Viewer::open(scene.addr, image, Asks::Every));
        let (mut round, mut stays) = (0, 0);
        while stays < STAYS {
            round += 1;
            scene.ask(&mut viewer, round, &[round.into()]);
            let count = 3 + TICKS as usize;
            let (got, bodies): (Vec<_>, Vec<_>) = (0..count).map(|_| viewer.next()).unzip();
            let (shown, stayed) = images(&got);
            assert_eq!(shown, [f64::from(round)], "{image}: {got:?}");
            stays += scene.stays(stayed);
            for _ in 1..count {
                let (update, body) = other.next();
                let same = got.iter().position(|got| *got == update).expect("the same");
                assert!(bodies[same] == body, "{image}: {update:?} is another");
            }
        }
    }
}

/// One use of the window an update, and none beyond it.
fn it_uses_its_window_once<S>(
    serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    for image in IMAGES {
        let scene = Scene::start(&serve);
        let mut viewer = Viewer::open(scene.addr, image, Asks::Window(3));
        let (mut round, mut stays) = (0, 0);
        while stays < STAYS {
            round += 1;
            let posts = [2, 1, 0].map(|before| f64::from(3 * round - before));
            scene.ask(&mut viewer, round, &posts);
            let count = 4 + TICKS as usize;
            let got: Vec<_> = (0..count).map(|_| viewer.next().0).collect();
            let (shown, stayed) = images(&got);
            assert_eq!(shown, posts[..2], "{image}: {got:?}");
            stays += scene.stays(stayed);
            assert_eq!(viewer.rest(), [Got::Answer], "{image}");
            scene.served.recv_timeout(FACT_BUDGET).expect("it has run");
            let ack = PvaCodec::new().build_monitor_ack(viewer.sids[1], IMAGE, 3);
            viewer.client.send(&ack);
            assert_eq!(viewer.next().0, Got::Update(IMAGE, posts[2]), "{image}");
        }
    }
}

/// Those posted while it stays back queue up behind it, and the last of them
/// takes the place of what the queue has no room for.
fn newer_ones_queue_behind_it<S>(
    serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    const NEWER: u32 = QUEUE as u32 + 2;
    for image in IMAGES {
        let scene = Scene::start(&serve);
        let mut viewer = Viewer::open(scene.addr, image, Asks::Every);
        let (mut round, mut stays) = (0, 0);
        while stays < STAYS {
            round += 1;
            let first = 100 * round;
            scene.ask_and_take(&mut viewer, round, first.into());
            for newer in 1..=NEWER {
                scene.source.post(image, (first + newer).into());
            }
            let last = f64::from(first + NEWER);
            let mut got = Vec::new();
            let done =
                |got: &[Got]| got.contains(&Got::Answer) && got.contains(&Got::Update(IMAGE, last));
            while !done(&got) {
                got.push(viewer.next().0);
            }
            let (shown, stayed) = images(&got);
            assert!(
                shown.is_sorted() && shown.len() > QUEUE,
                "{image}: {shown:?}"
            );
            // With more of them it had left before the newer ones were posted.
            let seen = stayed && shown.len() == QUEUE + 1;
            stays += scene.stays(seen);
            if seen {
                let queued = (first..first + QUEUE as u32).map(f64::from);
                assert_eq!(shown, queued.chain([last]).collect::<Vec<_>>(), "{image}");
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum End {
    Monitor,
    Channel,
    Source,
    Client,
}

/// Whatever ends the monitor meanwhile, nothing of the update is left, and the
/// connection goes on.
fn it_goes_with_its_monitor<S>(
    serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    let ends = [End::Monitor, End::Channel, End::Source, End::Client];
    for (image, end) in IMAGES
        .iter()
        .flat_map(|image| ends.map(|end| (*image, end)))
    {
        let scene = Scene::start(&serve);
        let mut stayed = false;
        while !stayed {
            let (mut viewer, codec) = (
                Viewer::open(scene.addr, image, Asks::Every),
                PvaCodec::new(),
            );
            scene.ask_and_take(&mut viewer, 1, 1.0);
            let [_, sid, _] = viewer.sids;
            let mut awaited = vec![Got::Answer];
            match end {
                End::Monitor => viewer.client.send(&codec.build_destroy_request(sid, IMAGE)),
                End::Channel => {
                    viewer.client.send(&codec.build_destroy_channel(sid, 3));
                    awaited.push(Got::Closed);
                }
                End::Source => {
                    scene.source.end(image);
                    awaited.push(Got::End(IMAGE));
                }
                End::Client => {
                    drop(viewer);
                    large::wait_for_none();
                    break;
                }
            }
            let mut got = Vec::new();
            while !awaited.iter().all(|awaited| got.contains(awaited)) {
                got.push(viewer.next().0);
            }
            let closed = got.iter().position(|got| *got == Got::Closed);
            // Behind this answer the server has read the end.
            got.extend(viewer.rest());
            let update = |got: &Got| matches!(got, Got::Update(IMAGE, _));
            assert!(!got[closed.unwrap_or(got.len())..].iter().any(update));
            let shown;
            (shown, stayed) = images(&got);
            if end == End::Source {
                assert_eq!(shown, [1.0], "{image}: {got:?}");
            } else {
                stayed = shown.is_empty();
            }
            scene.stays(stayed);
            assert_eq!(viewer.rest(), [Got::Answer], "{image}, {end:?}");
            large::wait_for_none();
            for name in [FRAME, image, TICK] {
                scene.source.end(name);
            }
            while scene.served.try_recv().is_ok() {}
        }
    }
}

/// Its reply was due before a STOP, so it still goes, once and with no newer one
/// until the START.
fn a_stop_holds_none_but_newer_ones<S>(
    serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    for image in IMAGES {
        let scene = Scene::start(&serve);
        let codec = PvaCodec::new();
        let mut viewer = Viewer::open(scene.addr, image, Asks::Every);
        let sid = viewer.sids[1];
        let (mut round, mut stays) = (0, 0);
        while stays < STAYS {
            round += 1;
            let [due, newer] = [2 * round - 1, 2 * round].map(f64::from);
            scene.ask_and_take(&mut viewer, round, due);
            viewer.client.send(&codec.build_monitor_pause(sid, IMAGE));
            // It runs once the server has read the STOP.
            scene.call(&mut viewer, LATER);
            scene.source.post(image, newer);
            let mut got = Vec::new();
            while got.iter().filter(|got| **got == Got::Answer).count() < 2 {
                got.push(viewer.next().0);
            }
            for _ in 0..2 {
                got.extend(viewer.rest());
                scene.served.recv_timeout(FACT_BUDGET).expect("it has run");
            }
            let (shown, stayed) = images(&got);
            assert_eq!(shown, [due], "{image}: {got:?}");
            stays += scene.stays(stayed);
            viewer.client.send(&codec.build_monitor_resume(sid, IMAGE));
            assert_eq!(viewer.next().0, Got::Update(IMAGE, newer), "{image}");
        }
    }
}

/// It keeps its place ahead of an answer begun after it, whatever is posted then.
fn it_keeps_its_place<S>(
    serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    for image in IMAGES {
        let scene = Scene::start(&serve);
        let mut viewer = Viewer::open(scene.addr, image, Asks::Every);
        let (mut round, mut stays) = (0, 0);
        while stays < STAYS {
            round += 1;
            let [older, newer] = [2 * round - 1, 2 * round].map(f64::from);
            scene.ask_and_take(&mut viewer, round, older);
            scene.call(&mut viewer, LATER);
            scene.source.post(image, newer);
            let mut got = Vec::new();
            while got.iter().filter(|got| **got == Got::Answer).count() < 2 {
                got.push(viewer.next().0);
            }
            got.extend(viewer.rest());
            scene.served.recv_timeout(FACT_BUDGET).expect("it has run");
            let (shown, stayed) = images(&got);
            assert_eq!(shown, [older, newer], "{image}: {got:?}");
            let later = got
                .iter()
                .rposition(|got| *got == Got::Update(IMAGE, older));
            let answers = got[..later.expect("it is shown")].iter();
            let answers = answers.filter(|got| **got == Got::Answer).count();
            assert!(answers <= 1, "{image}: {got:?}");
            stays += scene.stays(stayed);
        }
    }
}

/// Who may not read any more is not told what was posted before.
fn it_is_not_told_once_denied<S>(
    serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    for image in IMAGES {
        let scene = Scene::start(&serve);
        let mut stays = 0;
        while stays < STAYS {
            let mut viewer = Viewer::open(scene.addr, image, Asks::Every);
            scene.ask_and_take(&mut viewer, 1, 1.0);
            scene.source.deny_images(true);
            let mut got = Vec::new();
            while ![Got::Answer, Got::End(IMAGE)]
                .iter()
                .all(|awaited| got.contains(awaited))
            {
                got.push(viewer.next().0);
                // What went before the denial is followed by no other.
                if got.contains(&Got::Answer) && images(&got).0 == [1.0] {
                    break;
                }
            }
            stays += scene.stays(images(&got).0.is_empty());
            scene.source.deny_images(false);
            for name in [FRAME, image, TICK] {
                scene.source.end(name);
            }
        }
    }
}

/// Its filter has judged it already.
fn it_passes_its_filter_once<S>(
    serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    for image in DECODED {
        let scene = Scene::start(&serve);
        let mut viewer = Viewer::open(scene.addr, image, Asks::Filtered);
        let (mut round, mut stays) = (0, 0);
        while stays < STAYS {
            round += 1;
            let [dropped, passed] = [2 * round - 1, 2 * round].map(f64::from);
            scene.ask(&mut viewer, round, &[dropped, passed]);
            let count = 3 + TICKS as usize;
            let got: Vec<_> = (0..count).map(|_| viewer.next().0).collect();
            let (shown, stayed) = images(&got);
            assert_eq!(shown, [passed], "{image}: {got:?}");
            stays += scene.stays(stayed);
        }
    }
}

/// The eight over one driver.
macro_rules! over {
    ($($(#[$cfg:meta])* $driver:ident: $serve:expr;)*) => {$(
        $(#[$cfg])*
        mod $driver {
            use super::*;

            #[test]
            fn an_update_that_stayed_back_is_what_it_was() {
                it_is_what_it_was($serve);
            }

            #[test]
            fn an_update_that_stays_back_uses_its_window_once() {
                it_uses_its_window_once($serve);
            }

            #[test]
            fn newer_updates_queue_behind_one_that_stays_back() {
                newer_ones_queue_behind_it($serve);
            }

            #[test]
            fn an_update_that_stays_back_goes_with_its_monitor() {
                it_goes_with_its_monitor($serve);
            }

            #[test]
            fn a_stop_holds_no_update_that_stays_back() {
                a_stop_holds_none_but_newer_ones($serve);
            }

            #[test]
            fn an_update_that_stays_back_keeps_its_place() {
                it_keeps_its_place($serve);
            }

            #[test]
            fn an_update_that_stays_back_is_not_told_once_denied() {
                it_is_not_told_once_denied($serve);
            }

            #[test]
            fn an_update_that_stays_back_passes_its_filter_once() {
                it_passes_its_filter_once($serve);
            }
        }
    )*};
}

over! {
    blocking: driven_with_buffers(DriverKind::Blocking);
    #[cfg(unix)]
    reactor: driven_with_buffers(DriverKind::Reactor);
    #[cfg(tokio_backend)]
    tokio_driver: super::super::read_race::driven_by_tokio_with_buffers;
}
